#!/usr/bin/env python3
"""
Décodeur LoRa-MAVLink temps réel depuis une clé SDR avec visualisation cascade (waterfall) rapide.

Basé sur decode_mavlink.py :
- Acquisition temps réel multi-backends :
    1. SoapySDR (RTL-SDR, HackRF, Airspy, PlutoSDR, LimeSDR...)
    2. pyrtlsdr (clé RTL-SDR directe)
    3. Outils CLI natifs (rtl_sdr / hackrf_transfer via pipe binaire)
    4. Serveur réseau rtl_tcp (ex: 127.0.0.1:1234)
    5. Replay temps réel d'un fichier IQ (.cs8 / .cu8 / .cf32) pour test sans matériel
- Cascade (waterfall) + spectre PSD haute performance (PyQtGraph accéléré Qt, avec repli Tkinter)
- Décodage continu par détection de salves LoRa, estimation rapide de f_offset, alignement
  du préambule (8 up-chirps) et extraction des trames MAVLink.


python live_sdr_decoder.py
python live_sdr_decoder.py --source rtlsdr --freq 868.0e6 --f-offset 100000 --gain 32
python live_sdr_decoder.py --source hackrf --freq 868.0e6 --f-offset 100000
python live_sdr_decoder.py --source replay --file mavlink_lora_hackrf_2msps.cs8
"""

from __future__ import annotations

import argparse
import os
import queue
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Tuple

# ---------------------------------------------------------------------------
# Auto-configuration de l'environnement Windows (radioconda / bibliothèques SDR)
# ---------------------------------------------------------------------------
RADIOCONDA_ROOT = r"C:\ProgramData\radioconda"
RADIOCONDA_BIN = os.path.join(RADIOCONDA_ROOT, "Library", "bin")
RADIOCONDA_PY = os.path.join(RADIOCONDA_ROOT, "python.exe")
PYTHON38_SITE = r"C:\Python38\Lib\site-packages"


def _setup_native_paths() -> None:
    extra_bins = [
        RADIOCONDA_BIN,
        r"C:\Program Files\SDRangel",
        r"C:\Program Files\PothosSDR\bin",
    ]
    path_parts = os.environ.get("PATH", "").split(os.pathsep)
    for b in extra_bins:
        if os.path.isdir(b) and b not in path_parts:
            os.environ["PATH"] = b + os.pathsep + os.environ.get("PATH", "")
            if hasattr(os, "add_dll_directory"):
                try:
                    os.add_dll_directory(b)
                except OSError:
                    pass

    extra_sites = [s for s in os.environ.get("_LIVE_SDR_FALLBACK_SITES", "").split(os.pathsep) if s]
    if os.path.isdir(PYTHON38_SITE):
        extra_sites.append(PYTHON38_SITE)
    for site_dir in extra_sites:
        if os.path.isdir(site_dir) and site_dir not in sys.path:
            # Toujours ajouté en FIN de sys.path pour ne jamais masquer numpy/scipy de radioconda
            sys.path.append(site_dir)


_setup_native_paths()


def _maybe_reexec_radioconda(argv: List[str]) -> None:
    """Si lancé avec un Python sans PyQtGraph mais que radioconda est présent, relance dedans."""
    if os.environ.get("_LIVE_SDR_NO_REEXEC") == "1":
        return
    if "--headless" in argv or "--no-reexec" in argv:
        return
    if "--gui" in argv:
        idx = argv.index("--gui")
        if idx + 1 < len(argv) and argv[idx + 1].lower() == "tk":
            return

    try:
        import pyqtgraph  # noqa: F401
        return
    except ImportError:
        pass

    if os.path.isfile(RADIOCONDA_PY) and os.path.normcase(sys.executable) != os.path.normcase(RADIOCONDA_PY):
        env = os.environ.copy()
        env["_LIVE_SDR_NO_REEXEC"] = "1"
        cur_sites = [p for p in sys.path if "site-packages" in p.lower() and os.path.isdir(p)]
        if cur_sites:
            env["_LIVE_SDR_FALLBACK_SITES"] = os.pathsep.join(cur_sites)
        print(f"[Info] Relance via radioconda pour PyQtGraph + SoapySDR ({RADIOCONDA_PY})...")
        sys.exit(subprocess.call([RADIOCONDA_PY, os.path.abspath(__file__), *argv], env=env))


if __name__ == "__main__":
    _maybe_reexec_radioconda(sys.argv[1:])

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

# Importation directe des briques du décodeur existant (decode_mavlink.py)
try:
    import decode_mavlink as base_dec

    DEFAULT_FS = float(base_dec.fs)
    DEFAULT_BW = float(base_dec.bw)
    DEFAULT_SF = int(base_dec.sf)
    DEFAULT_FILE = str(base_dec.filepath)
    build_down_chirp = base_dec.build_down_chirp
    detect_symbol = base_dec.detect_symbol
    symbols_to_bytes_4bit = base_dec.symbols_to_bytes_4bit
    decode_mavlink_bytes = base_dec.decode_mavlink_bytes
except Exception:
    DEFAULT_FS = 2_000_000.0
    DEFAULT_BW = 125_000.0
    DEFAULT_SF = 7
    DEFAULT_FILE = "mavlink_lora_hackrf_2msps.cs8"

    def build_down_chirp(n_chips: int) -> np.ndarray:
        k = np.arange(n_chips, dtype=np.float64)
        up_chirp = np.exp(1j * np.pi * ((k ** 2) / n_chips - k))
        return np.conj(up_chirp)

    def detect_symbol(window_iq: np.ndarray, down_chirp: np.ndarray, n_chips: int) -> Tuple[int, float]:
        spec = np.abs(np.fft.fft(window_iq * down_chirp, n=n_chips))
        idx = int(np.argmax(spec))
        return idx, float(spec[idx])

    def symbols_to_bytes_4bit(symbols: List[int]) -> bytes:
        out = bytearray()
        for i in range(0, len(symbols) - 1, 2):
            out.append(((symbols[i] & 0x0F) << 4) | (symbols[i + 1] & 0x0F))
        return bytes(out)

    def decode_mavlink_bytes(raw_bytes: bytes) -> List[dict]:
        from pymavlink import mavutil

        mav = mavutil.mavlink.MAVLink(None)
        messages: List[dict] = []
        for b in raw_bytes:
            msg = mav.parse_char(bytes([b]))
            if msg is not None:
                messages.append(
                    {
                        "type": msg.get_type(),
                        "sysid": msg.get_srcSystem(),
                        "compid": msg.get_srcComponent(),
                        "data": msg.to_dict(),
                    }
                )
        return messages


# ---------------------------------------------------------------------------
# Structures de données
# ---------------------------------------------------------------------------
@dataclass
class DecodedBurst:
    timestamp: float
    f_offset_hz: float
    peak: float
    snr_db: float
    sym_ref: int
    symbols: List[int]
    raw_bytes: bytes
    messages: List[dict] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Sources SDR temps réel (SoapySDR, pyrtlsdr, rtl_sdr, hackrf_transfer, rtl_tcp, Replay)
# ---------------------------------------------------------------------------
class SDRSourceBase:
    name: str = "SDR"

    def start(self) -> None:
        raise NotImplementedError

    def read_samples(self, num_samples: int) -> np.ndarray:
        raise NotImplementedError

    def set_center_freq(self, freq_hz: float) -> None:
        pass

    def set_gain(self, gain_db: Optional[float]) -> None:
        pass

    def close(self) -> None:
        pass


class SoapySDRSource(SDRSourceBase):
    """Source universelle SoapySDR (RTL-SDR, HackRF, Airspy, PlutoSDR, LimeSDR...)."""

    def __init__(
        self,
        center_freq: float,
        fs: float,
        gain_db: Optional[float] = None,
        driver: Optional[str] = None,
    ) -> None:
        import SoapySDR

        self._soapy = SoapySDR
        self.center_freq = float(center_freq)
        self.fs = float(fs)
        self.gain_db = gain_db
        self.driver = driver
        self.sdr = None
        self.stream = None
        self._lock = threading.Lock()

    def start(self) -> None:
        SoapySDR = self._soapy
        if self.driver:
            results = SoapySDR.Device.enumerate({"driver": self.driver})
        else:
            all_devs = SoapySDR.Device.enumerate()
            # Exclure les périphériques audio virtuels (ex: Voicemeeter ASIO)
            results = [d for d in all_devs if dict(d).get("driver", "").lower() not in ("audio", "")]

        if not results:
            drv_msg = f" (driver={self.driver})" if self.driver else ""
            raise RuntimeError(f"Aucune clé SDR détectée via SoapySDR{drv_msg}.")

        dev_args = dict(results[0])
        drv = dev_args.get("driver", "soapy")
        lbl = dev_args.get("label", drv)
        self.name = f"SoapySDR ({lbl})"

        self.sdr = SoapySDR.Device(dev_args)
        self.sdr.setSampleRate(SoapySDR.SOAPY_SDR_RX, 0, self.fs)
        self.sdr.setFrequency(SoapySDR.SOAPY_SDR_RX, 0, self.center_freq)
        self.set_gain(self.gain_db)
        self.stream = self.sdr.setupStream(SoapySDR.SOAPY_SDR_RX, SoapySDR.SOAPY_SDR_CF32)
        self.sdr.activateStream(self.stream)

    def set_center_freq(self, freq_hz: float) -> None:
        self.center_freq = float(freq_hz)
        with self._lock:
            if self.sdr is not None:
                self.sdr.setFrequency(self._soapy.SOAPY_SDR_RX, 0, self.center_freq)

    def set_gain(self, gain_db: Optional[float]) -> None:
        self.gain_db = gain_db
        with self._lock:
            if self.sdr is None:
                return
            rx = self._soapy.SOAPY_SDR_RX
            if gain_db is None:
                if self.sdr.hasGainMode(rx, 0):
                    self.sdr.setGainMode(rx, 0, True)
            else:
                if self.sdr.hasGainMode(rx, 0):
                    self.sdr.setGainMode(rx, 0, False)
                self.sdr.setGain(rx, 0, float(gain_db))

    def read_samples(self, num_samples: int) -> np.ndarray:
        out = np.empty(num_samples, dtype=np.complex64)
        got = 0
        while got < num_samples:
            view = out[got:]
            with self._lock:
                if self.sdr is None or self.stream is None:
                    break
                sr = self.sdr.readStream(self.stream, [view], len(view), timeoutUs=250_000)
            if sr.ret > 0:
                got += sr.ret
            elif sr.ret == self._soapy.SOAPY_SDR_OVERFLOW:
                continue
            else:
                break
        return out[:got]

    def close(self) -> None:
        with self._lock:
            if self.sdr is not None and self.stream is not None:
                try:
                    self.sdr.deactivateStream(self.stream)
                    self.sdr.closeStream(self.stream)
                except Exception:
                    pass
            self.stream = None
            self.sdr = None


class PyRtlSdrSource(SDRSourceBase):
    """Source directe pyrtlsdr (si installée)."""

    def __init__(self, center_freq: float, fs: float, gain_db: Optional[float] = None) -> None:
        from rtlsdr import RtlSdr

        self._cls = RtlSdr
        self.center_freq = float(center_freq)
        self.fs = float(fs)
        self.gain_db = gain_db
        self.sdr = None
        self.name = "RTL-SDR (pyrtlsdr)"

    def start(self) -> None:
        self.sdr = self._cls()
        self.sdr.sample_rate = self.fs
        self.sdr.center_freq = self.center_freq
        self.sdr.gain = "auto" if self.gain_db is None else float(self.gain_db)

    def set_center_freq(self, freq_hz: float) -> None:
        self.center_freq = float(freq_hz)
        if self.sdr is not None:
            self.sdr.center_freq = self.center_freq

    def set_gain(self, gain_db: Optional[float]) -> None:
        self.gain_db = gain_db
        if self.sdr is not None:
            self.sdr.gain = "auto" if gain_db is None else float(gain_db)

    def read_samples(self, num_samples: int) -> np.ndarray:
        if self.sdr is None:
            return np.empty(0, dtype=np.complex64)
        return self.sdr.read_samples(num_samples).astype(np.complex64, copy=False)

    def close(self) -> None:
        if self.sdr is not None:
            try:
                self.sdr.close()
            except Exception:
                pass
            self.sdr = None


class CliPipeSDRSource(SDRSourceBase):
    """Source SDR via utilitaire CLI natif (rtl_sdr ou hackrf_transfer)."""

    def __init__(
        self,
        tool: str,
        center_freq: float,
        fs: float,
        gain_db: Optional[float] = None,
    ) -> None:
        self.tool = tool  # "rtl_sdr" ou "hackrf_transfer"
        self.center_freq = float(center_freq)
        self.fs = float(fs)
        self.gain_db = gain_db
        self.proc: Optional[subprocess.Popen] = None
        self._lock = threading.Lock()
        # Table de conversion rapide uint8/int8 -> float32
        self._lut_cu8 = ((np.arange(256, dtype=np.float32) - 127.5) / 127.5).astype(np.float32)
        self._lut_cs8 = (np.arange(-128, 128, dtype=np.float32) / 128.0).astype(np.float32)

    def _find_exe(self) -> str:
        exe = shutil.which(self.tool)
        if exe:
            return exe
        candidate = os.path.join(RADIOCONDA_BIN, f"{self.tool}.exe")
        if os.path.isfile(candidate):
            return candidate
        raise RuntimeError(f"Exécutable {self.tool} introuvable dans le PATH.")

    def _build_cmd(self, exe: str) -> List[str]:
        f_int = int(round(self.center_freq))
        s_int = int(round(self.fs))
        if self.tool == "rtl_sdr":
            cmd = [exe, "-f", str(f_int), "-s", str(s_int)]
            if self.gain_db is not None:
                cmd += ["-g", f"{self.gain_db:.1f}"]
            cmd += ["-"]
            self.name = "RTL-SDR (rtl_sdr CLI)"
            return cmd
        else:
            g = 32 if self.gain_db is None else int(np.clip(round(self.gain_db), 0, 62))
            lna = min(40, (g // 2 // 8) * 8)
            vga = min(62, ((g - lna // 2) // 2) * 2)
            self.name = "HackRF (hackrf_transfer CLI)"
            return [exe, "-r", "-", "-f", str(f_int), "-s", str(s_int), "-l", str(lna), "-g", str(vga)]

    def start(self) -> None:
        exe = self._find_exe()
        cmd = self._build_cmd(exe)
        self.proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=262_144,
        )
        time.sleep(0.15)
        if self.proc.poll() is not None:
            err = (self.proc.stderr.read() if self.proc.stderr else b"").decode("utf-8", errors="ignore").strip()
            self.proc = None
            raise RuntimeError(f"{self.tool} s'est arrêté immédiatement : {err or 'aucune clé connectée'}")

    def _restart(self) -> None:
        with self._lock:
            self.close()
            try:
                self.start()
            except Exception:
                pass

    def set_center_freq(self, freq_hz: float) -> None:
        self.center_freq = float(freq_hz)
        if self.proc is not None:
            threading.Thread(target=self._restart, daemon=True).start()

    def set_gain(self, gain_db: Optional[float]) -> None:
        self.gain_db = gain_db
        if self.proc is not None:
            threading.Thread(target=self._restart, daemon=True).start()

    def read_samples(self, num_samples: int) -> np.ndarray:
        proc = self.proc
        if proc is None or proc.stdout is None:
            time.sleep(0.02)
            return np.empty(0, dtype=np.complex64)
        n_bytes = num_samples * 2
        buf = bytearray()
        while len(buf) < n_bytes:
            chunk = proc.stdout.read(n_bytes - len(buf))
            if not chunk:
                break
            buf.extend(chunk)
        if len(buf) < 2:
            return np.empty(0, dtype=np.complex64)
        if len(buf) % 2 == 1:
            buf = buf[:-1]
        if self.tool == "rtl_sdr":
            u8 = np.frombuffer(buf, dtype=np.uint8)
            flt = self._lut_cu8[u8]
        else:
            i8 = np.frombuffer(buf, dtype=np.int8)
            flt = self._lut_cs8[i8.astype(np.int16) + 128]
        out = np.empty(len(flt) // 2, dtype=np.complex64)
        out.real = flt[0::2]
        out.imag = flt[1::2]
        return out

    def close(self) -> None:
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=1.0)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
            self.proc = None


class RtlTcpSource(SDRSourceBase):
    """Client réseau rtl_tcp (ex: rtl_tcp -a 127.0.0.1 -p 1234)."""

    def __init__(
        self,
        center_freq: float,
        fs: float,
        gain_db: Optional[float] = None,
        host: str = "127.0.0.1",
        port: int = 1234,
    ) -> None:
        self.center_freq = float(center_freq)
        self.fs = float(fs)
        self.gain_db = gain_db
        self.host = host
        self.port = int(port)
        self.sock: Optional[socket.socket] = None
        self._lut = ((np.arange(256, dtype=np.float32) - 127.5) / 127.5).astype(np.float32)
        self.name = f"rtl_tcp ({host}:{port})"

    def _send_cmd(self, cmd_id: int, param: int) -> None:
        if self.sock is not None:
            try:
                self.sock.sendall(struct.pack(">BI", cmd_id, int(param) & 0xFFFFFFFF))
            except OSError:
                pass

    def start(self) -> None:
        s = socket.create_connection((self.host, self.port), timeout=2.0)
        s.recv(12)  # En-tête "RTL0" (12 octets)
        s.settimeout(0.5)
        self.sock = s
        self._send_cmd(0x02, int(round(self.fs)))
        self.set_center_freq(self.center_freq)
        self.set_gain(self.gain_db)

    def set_center_freq(self, freq_hz: float) -> None:
        self.center_freq = float(freq_hz)
        self._send_cmd(0x01, int(round(self.center_freq)))

    def set_gain(self, gain_db: Optional[float]) -> None:
        self.gain_db = gain_db
        if gain_db is None:
            self._send_cmd(0x03, 0)  # AGC tuner auto
        else:
            self._send_cmd(0x03, 1)  # Gain manuel (dixièmes de dB)
            self._send_cmd(0x04, int(round(gain_db * 10.0)))

    def read_samples(self, num_samples: int) -> np.ndarray:
        if self.sock is None:
            return np.empty(0, dtype=np.complex64)
        n_bytes = num_samples * 2
        buf = bytearray()
        while len(buf) < n_bytes:
            try:
                chunk = self.sock.recv(min(65536, n_bytes - len(buf)))
            except socket.timeout:
                break
            if not chunk:
                break
            buf.extend(chunk)
        if len(buf) < 2:
            return np.empty(0, dtype=np.complex64)
        if len(buf) % 2 == 1:
            buf = buf[:-1]
        u8 = np.frombuffer(buf, dtype=np.uint8)
        flt = self._lut[u8]
        out = np.empty(len(flt) // 2, dtype=np.complex64)
        out.real = flt[0::2]
        out.imag = flt[1::2]
        return out

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


class FileReplaySource(SDRSourceBase):
    """
    Rejoue un fichier IQ (.cs8, .cu8, .cf32) à la cadence réelle Fs avec un intervalle
    de bruit thermique réaliste entre les trames pour tester la cascade et le décodeur.
    """

    def __init__(self, filepath: str, fs: float, loop_gap_sec: float = 0.35) -> None:
        self.filepath = filepath
        self.fs = float(fs)
        self.loop_gap_sec = float(loop_gap_sec)
        self.iq_stream: np.ndarray = np.empty(0, dtype=np.complex64)
        self.pos: int = 0
        self._next_t: float = 0.0
        self.name = f"Replay ({os.path.basename(filepath)})"

    def start(self) -> None:
        if not os.path.isfile(self.filepath):
            raise FileNotFoundError(f"Fichier IQ introuvable : {self.filepath}")
        ext = os.path.splitext(self.filepath)[1].lower()
        if ext in (".cf32", ".fc32", ".cfile"):
            iq = np.fromfile(self.filepath, dtype=np.complex64)
        elif ext in (".cu8", ".u8"):
            raw = np.fromfile(self.filepath, dtype=np.uint8)
            iq = ((raw[0::2].astype(np.float32) - 127.5) + 1j * (raw[1::2].astype(np.float32) - 127.5)) / 127.5
        else:
            raw = np.fromfile(self.filepath, dtype=np.int8)
            iq = (raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)) / 128.0

        gap_n = max(0, int(round(self.loop_gap_sec * self.fs)))
        if gap_n > 0:
            rng = np.random.default_rng(42)
            noise = (
                0.025
                * (rng.standard_normal(gap_n, dtype=np.float32) + 1j * rng.standard_normal(gap_n, dtype=np.float32))
                / np.float32(np.sqrt(2.0))
            )
            self.iq_stream = np.concatenate([iq.astype(np.complex64), noise.astype(np.complex64)])
        else:
            self.iq_stream = iq.astype(np.complex64)

        self.pos = 0
        self._next_t = time.perf_counter()

    def read_samples(self, num_samples: int) -> np.ndarray:
        if self.iq_stream.size == 0:
            return np.empty(0, dtype=np.complex64)

        # Cadencement temps réel fidèle à Fs
        now = time.perf_counter()
        if self._next_t > now:
            time.sleep(self._next_t - now)
        elif now - self._next_t > 0.25:
            self._next_t = now
        self._next_t += num_samples / self.fs

        total = len(self.iq_stream)
        out = np.empty(num_samples, dtype=np.complex64)
        filled = 0
        while filled < num_samples:
            take = min(num_samples - filled, total - self.pos)
            out[filled : filled + take] = self.iq_stream[self.pos : self.pos + take]
            self.pos = (self.pos + take) % total
            filled += take
        return out


def open_sdr_source(
    source_mode: str,
    center_freq: float,
    fs: float,
    gain_db: Optional[float],
    replay_file: str,
    rtl_tcp_addr: str = "127.0.0.1:1234",
    allow_replay_fallback: bool = True,
) -> Tuple[SDRSourceBase, Optional[str]]:
    """
    Ouvre la source SDR demandée (ou détecte automatiquement la clé SDR connectée).
    Retourne (source, message_avertissement_éventuel).
    """
    mode = source_mode.lower()
    errors: List[str] = []

    def _try(factory: Callable[[], SDRSourceBase]) -> Optional[SDRSourceBase]:
        try:
            src = factory()
            src.start()
            return src
        except Exception as exc:
            errors.append(str(exc))
            return None

    if mode == "replay":
        src = FileReplaySource(replay_file, fs)
        src.start()
        return src, None

    if mode == "rtl_tcp":
        host, _, port_s = rtl_tcp_addr.partition(":")
        src = RtlTcpSource(center_freq, fs, gain_db, host or "127.0.0.1", int(port_s or 1234))
        src.start()
        return src, None

    if mode == "auto":
        # Teste uniquement les clés SDR USB courantes pour éviter le scan réseau lent UHD
        for factory in (
            lambda: PyRtlSdrSource(center_freq, fs, gain_db),
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="rtlsdr"),
            lambda: CliPipeSDRSource("rtl_sdr", center_freq, fs, gain_db),
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="hackrf"),
            lambda: CliPipeSDRSource("hackrf_transfer", center_freq, fs, gain_db),
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="airspy"),
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="plutosdr"),
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="lime"),
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="bladerf"),
        ):
            s = _try(factory)
            if s is not None:
                return s, None

    if mode == "rtlsdr":
        for factory in (
            lambda: PyRtlSdrSource(center_freq, fs, gain_db),
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="rtlsdr"),
            lambda: CliPipeSDRSource("rtl_sdr", center_freq, fs, gain_db),
        ):
            s = _try(factory)
            if s is not None:
                return s, None
        raise RuntimeError("Impossible d'ouvrir la clé RTL-SDR : " + " | ".join(errors))

    if mode == "hackrf":
        for factory in (
            lambda: SoapySDRSource(center_freq, fs, gain_db, driver="hackrf"),
            lambda: CliPipeSDRSource("hackrf_transfer", center_freq, fs, gain_db),
        ):
            s = _try(factory)
            if s is not None:
                return s, None
        raise RuntimeError("Impossible d'ouvrir le HackRF : " + " | ".join(errors))

    if mode == "soapy":
        s = _try(lambda: SoapySDRSource(center_freq, fs, gain_db, driver=None))
        if s is not None:
            return s, None
        raise RuntimeError("Impossible d'ouvrir un périphérique SoapySDR : " + " | ".join(errors))

    if allow_replay_fallback and os.path.isfile(replay_file):
        src = FileReplaySource(replay_file, fs)
        src.start()
        warn = (
            f"Aucune clé SDR USB détectée — Bascule automatique sur le flux Replay "
            f"({os.path.basename(replay_file)}). Branchez votre clé puis cliquez sur Reconnecter SDR."
        )
        return src, warn

    raise RuntimeError("Aucune source SDR disponible : " + " | ".join(errors))


# ---------------------------------------------------------------------------
# Traitement du signal : Décimation polyphase continue & Décodeur temps réel
# ---------------------------------------------------------------------------
class StreamingPolyphaseDecimator:
    """
    Translation de fréquence à phase continue + filtre FIR passe-bas polyphase.
    Ne calcule le produit scalaire FIR que sur 1 échantillon tous les `decim` (gain ~16x).
    """

    def __init__(self, fs: float, decim: int, f_offset_hz: float) -> None:
        self.fs = float(fs)
        self.decim = int(decim)
        self.f_offset_hz = float(f_offset_hz)
        n_taps = max(9, 2 * self.decim + 1)
        taps = np.hanning(n_taps).astype(np.float64)
        taps /= np.sum(taps)
        self.taps_rev = taps[::-1].astype(np.float32)
        self.n_taps = n_taps
        self.reset()

    def reset(self) -> None:
        self.phase = 0.0
        self.tail = np.zeros(self.n_taps - 1, dtype=np.complex64)
        self.sample_offset = 0

    def set_freq_offset(self, f_offset_hz: float) -> None:
        self.f_offset_hz = float(f_offset_hz)

    def process(self, iq: np.ndarray) -> np.ndarray:
        n = len(iq)
        if n == 0:
            return np.empty(0, dtype=np.complex64)

        if abs(self.f_offset_hz) > 0.1:
            w = -2.0 * np.pi * self.f_offset_hz / self.fs
            ph = self.phase + w * np.arange(n, dtype=np.float64)
            self.phase = float((self.phase + w * n) % (2.0 * np.pi))
            osc = np.cos(ph).astype(np.float32) + 1j * np.sin(ph).astype(np.float32)
            iq_bb = iq * osc
        else:
            iq_bb = iq

        padded = np.concatenate((self.tail, iq_bb))
        if n >= self.n_taps - 1:
            self.tail = iq_bb[-(self.n_taps - 1) :].copy()
        else:
            self.tail = padded[-(self.n_taps - 1) :].copy()

        n_valid = len(padded) - self.n_taps + 1
        if self.sample_offset >= n_valid:
            self.sample_offset -= n_valid
            return np.empty(0, dtype=np.complex64)

        windows = sliding_window_view(padded, self.n_taps)[self.sample_offset :: self.decim]
        out = windows @ self.taps_rev
        consumed = self.sample_offset + len(out) * self.decim
        self.sample_offset = consumed - n_valid
        return out.astype(np.complex64, copy=False)


def _create_robust_mavlink_parser():
    from pymavlink import mavutil

    mav = mavutil.mavlink.MAVLink(None)
    mav.robust_parsing = True
    return mav


class _NibbleMavStream:
    """Reconstitue les octets 4-bits à la volée et extrait immédiatement chaque trame MAVLink valide."""

    def __init__(self, skip_first: bool = False) -> None:
        self.skip_first = skip_first
        self.skipped = False
        self.hi_nibble: Optional[int] = None
        self.raw_buf = bytearray()
        self.mav = _create_robust_mavlink_parser()

    def push_symbol(self, sym: int) -> Tuple[List[dict], bytes]:
        if self.skip_first and not self.skipped:
            self.skipped = True
            return [], b""

        nib = sym & 0x0F
        if self.hi_nibble is None:
            self.hi_nibble = nib
            return [], b""

        b_val = (self.hi_nibble << 4) | nib
        self.hi_nibble = None
        self.raw_buf.append(b_val)

        msgs: List[dict] = []
        try:
            msg = self.mav.parse_char(bytes([b_val]))
        except Exception:
            msg = None

        if msg is not None and msg.get_type() != "BAD_DATA":
            pkt_bytes = msg.get_msgbuf() if hasattr(msg, "get_msgbuf") else bytes(self.raw_buf)
            self.raw_buf.clear()
            msgs.append(
                {
                    "type": msg.get_type(),
                    "sysid": msg.get_srcSystem(),
                    "compid": msg.get_srcComponent(),
                    "data": msg.to_dict(),
                }
            )
            return msgs, bytes(pkt_bytes)
        return [], b""


class StreamingLoRaMavlinkDecoder:
    """
    Décodeur LoRa-MAVLink temps réel symbole par symbole (zéro latence, longueur de flux illimitée) :
    1. Pré-décime le flux 2 MSps vers 2*BW (ex: 250 kSps) à phase continue autour de f_offset.
    2. État IDLE : détecte le préambule LoRa (8 up-chirps), affine automatiquement f_offset
       (comme find_best_freq_offset) et verrouille exactement le chirp #0 + sym_ref.
    3. État STREAMING : démodule chaque symbole au fil de l'eau et émet immédiatement chaque
       paquet MAVLink dès son octet de CRC reçu (gère aussi bien un paquet court qu'un vol continu).
    """

    def __init__(
        self,
        fs: float = DEFAULT_FS,
        bw: float = DEFAULT_BW,
        sf: int = DEFAULT_SF,
        preamble_len: int = 8,
        f_offset_hz: float = 100_000.0,
        auto_cfo: bool = True,
        cfo_search_span_hz: float = 18_000.0,
        snr_trigger_linear: float = 5.5,
    ) -> None:
        self.fs = float(fs)
        self.bw = float(bw)
        self.sf = int(sf)
        self.n_chips = 2 ** self.sf
        self.preamble_len = int(preamble_len)
        self.f_offset_hz = float(f_offset_hz)
        self.auto_cfo = bool(auto_cfo)
        self.cfo_search_span_hz = float(cfo_search_span_hz)
        self.snr_trigger_linear = float(snr_trigger_linear)

        total_decim = max(1, int(round(self.fs / self.bw)))
        if total_decim >= 4 and total_decim % 2 == 0:
            self.stage1_decim = total_decim // 2
            self.stage2_decim = 2
        else:
            self.stage1_decim = total_decim
            self.stage2_decim = 1

        self.fs_mid = self.fs / self.stage1_decim
        self.stage1 = StreamingPolyphaseDecimator(self.fs, self.stage1_decim, self.f_offset_hz)

        n_taps2 = 5 if self.stage2_decim == 2 else max(5, 2 * self.stage2_decim + 1)
        taps2 = np.hanning(n_taps2).astype(np.float64)
        taps2 /= np.sum(taps2)
        self.taps2_rev = taps2[::-1].astype(np.float32)
        self.n_taps2 = n_taps2
        self.pad2_half = (n_taps2 - 1) // 2

        self.down_chirp = build_down_chirp(self.n_chips).astype(np.complex64)
        self._lock = threading.Lock()

        self.mid_buf = np.empty(0, dtype=np.complex64)
        self.last_snr_db = 0.0
        self._reset_packet_state()

    def _reset_packet_state(self) -> None:
        self.in_packet = False
        self.active_f_offset = self.f_offset_hz
        self.active_df = 0.0
        self.df_phase = 0.0
        self.sym_ref = 0
        self.ref_peak = 1.0
        self.low_sym_streak = 0
        self.stream_even: Optional[_NibbleMavStream] = None
        self.stream_odd: Optional[_NibbleMavStream] = None
        self.locked_parity: Optional[int] = None  # 0 = pair, 1 = impair

    def set_params(self, f_offset_hz: Optional[float] = None, auto_cfo: Optional[bool] = None) -> None:
        with self._lock:
            if f_offset_hz is not None and abs(f_offset_hz - self.f_offset_hz) > 1.0:
                self.f_offset_hz = float(f_offset_hz)
                self.stage1.set_freq_offset(self.f_offset_hz)
                self._reset_packet_state()
            if auto_cfo is not None:
                self.auto_cfo = bool(auto_cfo)

    def _batch_chirp_metrics(self, windows: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Calcule (sym_idx, peak, snr_linear) pour un lot de fenêtres (K, n_chips)."""
        specs = np.abs(np.fft.fft(windows * self.down_chirp[None, :], n=self.n_chips, axis=1))
        idxs = np.argmax(specs, axis=1)
        peaks = specs[np.arange(len(specs)), idxs]
        noise_mean = (np.sum(specs, axis=1) - peaks) / max(1, self.n_chips - 1)
        snr_lin = peaks / (noise_mean + 1e-9)
        return idxs, peaks, snr_lin

    def _decimate_mid_block(self, iq_mid: np.ndarray, df_hz: float) -> np.ndarray:
        if abs(df_hz) > 0.1:
            ph = (-2.0 * np.pi * df_hz / self.fs_mid) * np.arange(len(iq_mid), dtype=np.float64)
            iq_s = iq_mid * (np.cos(ph).astype(np.float32) + 1j * np.sin(ph).astype(np.float32))
        else:
            iq_s = iq_mid
        if self.stage2_decim == 1:
            return iq_s
        padded = np.pad(iq_s, (self.pad2_half, self.pad2_half), mode="edge")
        wins = sliding_window_view(padded, self.n_taps2)[:: self.stage2_decim]
        return (wins @ self.taps2_rev).astype(np.complex64, copy=False)

    def _try_acquire_preamble(self, f_nom: float, auto_cfo: bool) -> bool:
        """Cherche et verrouille un préambule de 8 up-chirps dans self.mid_buf."""
        n_chips = self.n_chips
        win_mid = n_chips * self.stage2_decim
        min_lock_mid = (self.preamble_len + 6) * win_mid
        if len(self.mid_buf) < min_lock_mid:
            return False

        # Scan rapide à 125 kSps (pas de 16 chips)
        quick_125 = self.mid_buf[:: self.stage2_decim]
        if len(quick_125) < n_chips:
            return False
        coarse_step = 16
        wins = sliding_window_view(quick_125, n_chips)[::coarse_step]
        _, _, snrs = self._batch_chirp_metrics(wins)
        if len(snrs) > 0:
            self.last_snr_db = 0.7 * self.last_snr_db + 0.3 * float(20.0 * np.log10(max(1.0, float(np.max(snrs)))))

        hits = np.flatnonzero(snrs >= self.snr_trigger_linear)
        if len(hits) == 0:
            # Conserve seulement la fin du buffer pour ne pas manquer un préambule naissant
            keep = 3 * win_mid
            if len(self.mid_buf) > keep:
                self.mid_buf = self.mid_buf[-keep:]
            return False

        hit_mid = int(hits[0] * coarse_step * self.stage2_decim)
        probe_start = max(0, hit_mid - 2 * win_mid)
        if len(self.mid_buf) - probe_start < min_lock_mid:
            # Le préambule vient tout juste d'entrer dans le buffer : on attend le prochain bloc USB (16 ms)
            if probe_start > 0:
                self.mid_buf = self.mid_buf[probe_start:]
            return False

        probe_end = min(len(self.mid_buf), probe_start + (self.preamble_len + 8) * win_mid)
        probe_mid = self.mid_buf[probe_start:probe_end]

        # 1. Estimation rapide et sans ambiguïté de df_offset :
        #    a) Corrélation spectrale sur le plateau rectangulaire LoRa (BW) pour le CFO grossier (±50 kHz)
        #    b) Affinage sous-bin (pas de 150 Hz sur ±600 Hz) pour annuler toute perte entre bins FFT
        best_df = 0.0
        if auto_cfo and self.stage2_decim >= 2:
            # Sonde uniquement la partie active (après hit_mid) pour un spectre propre
            active_slice = self.mid_buf[hit_mid : min(len(self.mid_buf), hit_mid + 10 * win_mid)]
            if len(active_slice) >= 4 * win_mid:
                n_fft_cfo = len(active_slice)
                psd_cfo = np.abs(np.fft.fftshift(np.fft.fft(active_slice))) ** 2
                freqs_cfo = np.fft.fftshift(np.fft.fftfreq(n_fft_cfo, 1.0 / self.fs_mid))
                bw_bins = max(4, int(round(self.bw / (self.fs_mid / n_fft_cfo))))
                box = np.ones(bw_bins, dtype=np.float64) / float(bw_bins)
                corr = np.convolve(psd_cfo, box, mode="same")
                # Limite la recherche à [-cfo_search_span_hz, +cfo_search_span_hz]
                valid_mask = np.abs(freqs_cfo) <= min(self.cfo_search_span_hz, 0.42 * self.fs_mid)
                if np.any(valid_mask):
                    corr_masked = np.where(valid_mask, corr, -1.0)
                    df_coarse = float(freqs_cfo[int(np.argmax(corr_masked))])
                else:
                    df_coarse = 0.0
            else:
                df_coarse = 0.0

            best_pk = -1.0
            best_df = df_coarse
            for df_delta in np.linspace(-600.0, 600.0, 9):
                df_try = df_coarse + float(df_delta)
                dec_try = self._decimate_mid_block(probe_mid, df_try)
                w_try = sliding_window_view(dec_try, n_chips)[::4]
                _, pks, _ = self._batch_chirp_metrics(w_try)
                mx = float(np.max(pks)) if len(pks) else 0.0
                if mx > best_pk:
                    best_pk = mx
                    best_df = df_try

        probe_125 = self._decimate_mid_block(probe_mid, best_df)
        w_coarse = sliding_window_view(probe_125, n_chips)[::16]
        _, c_pks, c_snr = self._batch_chirp_metrics(w_coarse)
        best_peak = float(np.max(c_pks))
        if float(np.max(c_snr)) < self.snr_trigger_linear or best_peak <= 1e-6:
            self.mid_buf = self.mid_buf[hit_mid + win_mid :]
            return False

        threshold = best_peak * 0.50
        c_hits = np.flatnonzero(c_pks >= threshold)
        if len(c_hits) == 0:
            self.mid_buf = self.mid_buf[hit_mid + win_mid :]
            return False
        first_hit_125 = int(c_hits[0] * 16)

        # 2. Affinage exact de l'alignement symbole sur le préambule
        s_lo = max(0, first_hit_125 - n_chips)
        s_hi = min(len(probe_125) - self.preamble_len * n_chips, first_hit_125 + n_chips)
        if s_hi <= s_lo:
            self.mid_buf = self.mid_buf[hit_mid + win_mid :]
            return False

        all_w = sliding_window_view(probe_125, n_chips)
        cands = np.arange(s_lo, s_hi)
        score = np.zeros(len(cands), dtype=np.float32)
        for k in range(min(6, self.preamble_len)):
            _, pk_k, _ = self._batch_chirp_metrics(all_w[cands + k * n_chips])
            score += pk_k
        best_off_125 = int(cands[int(np.argmax(score))])

        # Calage sur le tout premier chirp (#0) du préambule
        while best_off_125 >= n_chips:
            _, prev_pk = detect_symbol(probe_125[best_off_125 - n_chips : best_off_125], self.down_chirp, n_chips)
            if prev_pk >= threshold * 0.65:
                best_off_125 -= n_chips
            else:
                break
        while best_off_125 + (self.preamble_len + 1) * n_chips < len(probe_125):
            _, cur_pk = detect_symbol(probe_125[best_off_125 : best_off_125 + n_chips], self.down_chirp, n_chips)
            if cur_pk < threshold * 0.55:
                best_off_125 += n_chips
            else:
                break

        # Vérification de cohérence des 8 chirps du préambule (rejette les parasites impulsifs)
        pre_syms = []
        pre_pks = []
        for k in range(self.preamble_len):
            st = best_off_125 + k * n_chips
            if st + n_chips <= len(probe_125):
                s_k, p_k = detect_symbol(probe_125[st : st + n_chips], self.down_chirp, n_chips)
                pre_syms.append(s_k)
                pre_pks.append(p_k)

        if len(pre_syms) < self.preamble_len:
            return False

        vals, counts = np.unique(pre_syms, return_counts=True)
        sym_ref = int(vals[int(np.argmax(counts))])
        agree = sum(1 for s in pre_syms if min((s - sym_ref) % n_chips, (sym_ref - s) % n_chips) <= 1)
        if agree < max(4, self.preamble_len - 3):
            # Ce n'est pas un préambule LoRa valide : on avance
            self.mid_buf = self.mid_buf[probe_start + win_mid :]
            return False

        # 3. Positionnement exact au début du payload pour le décodage continu
        payload_mid_idx = probe_start + (best_off_125 + self.preamble_len * n_chips) * self.stage2_decim
        start_keep = max(0, payload_mid_idx - self.pad2_half)
        # Si payload_mid_idx < pad2_half, on complète à gauche pour préserver l'alignement exact
        if payload_mid_idx < self.pad2_half:
            left_pad = np.zeros(self.pad2_half - payload_mid_idx, dtype=np.complex64)
            self.mid_buf = np.concatenate((left_pad, self.mid_buf))
        else:
            self.mid_buf = self.mid_buf[start_keep:]

        self.in_packet = True
        self.active_f_offset = f_nom + best_df
        self.active_df = best_df
        # Phase initiale alignée avec probe_mid pour la cohérence exacte
        samples_from_probe = (best_off_125 + self.preamble_len * n_chips) * self.stage2_decim - self.pad2_half
        self.df_phase = float(((-2.0 * np.pi * best_df / self.fs_mid) * samples_from_probe) % (2.0 * np.pi))
        self.sym_ref = sym_ref
        self.ref_peak = float(np.mean(pre_pks))
        self.low_sym_streak = 0
        self.stream_even = _NibbleMavStream(skip_first=False)
        self.stream_odd = _NibbleMavStream(skip_first=True)
        self.locked_parity = None
        return True

    def _stream_payload_symbols(self) -> List[DecodedBurst]:
        """Décode les symboles disponibles dans self.mid_buf au fil de l'eau."""
        n_chips = self.n_chips
        win_mid = n_chips * self.stage2_decim
        need_len = win_mid + 2 * self.pad2_half
        emitted: List[DecodedBurst] = []

        while self.in_packet and len(self.mid_buf) >= need_len:
            seg_mid = self.mid_buf[:need_len]
            self.mid_buf = self.mid_buf[win_mid:]

            if abs(self.active_df) > 0.1:
                w = -2.0 * np.pi * self.active_df / self.fs_mid
                ph = self.df_phase + w * np.arange(need_len, dtype=np.float64)
                self.df_phase = float((self.df_phase + w * win_mid) % (2.0 * np.pi))
                seg_s = seg_mid * (np.cos(ph).astype(np.float32) + 1j * np.sin(ph).astype(np.float32))
            else:
                seg_s = seg_mid

            if self.stage2_decim == 1:
                sym_iq = seg_s[self.pad2_half : self.pad2_half + n_chips]
            else:
                wins = sliding_window_view(seg_s, self.n_taps2)[:: self.stage2_decim]
                sym_iq = (wins[:n_chips] @ self.taps2_rev).astype(np.complex64, copy=False)

            idxs, pks, snrs = self._batch_chirp_metrics(sym_iq[None, :])
            raw_sym = int(idxs[0])
            pk = float(pks[0])
            snr_lin = float(snrs[0])
            snr_db = float(20.0 * np.log10(max(1.0, snr_lin)))
            self.last_snr_db = 0.8 * self.last_snr_db + 0.2 * snr_db

            if pk < self.ref_peak * 0.35 and snr_lin < 3.8:
                self.low_sym_streak += 1
                if self.low_sym_streak >= 2:
                    self._reset_packet_state()
                    break
                continue

            self.low_sym_streak = 0
            rel_sym = (raw_sym - self.sym_ref) % n_chips

            if self.locked_parity in (None, 0) and self.stream_even is not None:
                msgs_e, raw_e = self.stream_even.push_symbol(rel_sym)
                if msgs_e:
                    self.locked_parity = 0
                    emitted.append(
                        DecodedBurst(
                            timestamp=time.time(),
                            f_offset_hz=self.active_f_offset,
                            peak=pk,
                            snr_db=snr_db,
                            sym_ref=self.sym_ref,
                            symbols=[],
                            raw_bytes=raw_e,
                            messages=msgs_e,
                        )
                    )
                    continue

            if self.locked_parity in (None, 1) and self.stream_odd is not None:
                msgs_o, raw_o = self.stream_odd.push_symbol(rel_sym)
                if msgs_o:
                    self.locked_parity = 1
                    emitted.append(
                        DecodedBurst(
                            timestamp=time.time(),
                            f_offset_hz=self.active_f_offset,
                            peak=pk,
                            snr_db=snr_db,
                            sym_ref=self.sym_ref,
                            symbols=[],
                            raw_bytes=raw_o,
                            messages=msgs_o,
                        )
                    )

        return emitted

    def feed_iq(self, iq_raw: np.ndarray) -> List[DecodedBurst]:
        """Alimente le décodeur avec un bloc IQ brut à Fs et retourne les paquets MAVLink décodés."""
        with self._lock:
            f_nom = self.f_offset_hz
            auto_cfo = self.auto_cfo
            iq_mid_new = self.stage1.process(iq_raw)

        if len(iq_mid_new) == 0:
            return []

        self.mid_buf = np.concatenate((self.mid_buf, iq_mid_new))
        out: List[DecodedBurst] = []

        # Boucle pour enchaîner fin d'une salve et acquisition éventuelle de la suivante
        for _ in range(4):
            if self.in_packet:
                out.extend(self._stream_payload_symbols())
                if self.in_packet:
                    break
            else:
                if not self._try_acquire_preamble(f_nom, auto_cfo):
                    break

        return out


# ---------------------------------------------------------------------------
# Calcul rapide de la PSD (Spectre + Cascade) & Palette de couleurs SDR
# ---------------------------------------------------------------------------
def make_sdr_colormap_lut() -> np.ndarray:
    """Génère une table RGBA (256x4 uint8) type SDR++/GQRX (bleu nuit -> cyan -> jaune -> rouge -> blanc)."""
    anchors_x = np.array([0.0, 0.20, 0.42, 0.65, 0.85, 1.0], dtype=np.float32)
    anchors_rgb = np.array(
        [
            [6, 10, 28],
            [18, 52, 135],
            [0, 175, 195],
            [240, 225, 45],
            [245, 75, 25],
            [255, 250, 250],
        ],
        dtype=np.float32,
    )
    x = np.linspace(0.0, 1.0, 256, dtype=np.float32)
    lut = np.empty((256, 4), dtype=np.uint8)
    for c in range(3):
        lut[:, c] = np.clip(np.interp(x, anchors_x, anchors_rgb[:, c]), 0, 255).astype(np.uint8)
    lut[:, 3] = 255
    return lut


class FastPSDComputer:
    """Calcul vectorisé de lignes FFT en dBFS avec maintien des crêtes sur salves courtes."""

    def __init__(self, fft_size: int = 1024) -> None:
        self.set_fft_size(fft_size)

    def set_fft_size(self, fft_size: int) -> None:
        self.fft_size = int(fft_size)
        win = np.blackman(self.fft_size).astype(np.float32)
        self.win = win
        self.scale = np.float32(1.0 / max(1e-9, float(np.sum(win))))

    def compute_rows(self, iq: np.ndarray, rows_out: int = 2) -> np.ndarray:
        """Retourne un tableau (rows_out, fft_size) en dBFS."""
        n_fft = self.fft_size
        n_seg = len(iq) // n_fft
        if n_seg == 0:
            padded = np.zeros(n_fft, dtype=np.complex64)
            padded[: len(iq)] = iq
            segs = padded[None, :]
            n_seg = 1
        else:
            segs = iq[: n_seg * n_fft].reshape(n_seg, n_fft)

        # Suppression rapide du biais DC moyen par bloc
        segs = segs - np.mean(segs, axis=1, keepdims=True)
        spec = np.fft.fftshift(np.fft.fft(segs * self.win[None, :], axis=1), axes=1)
        mag2 = (spec.real ** 2 + spec.imag ** 2) * (self.scale ** 2)

        rows_out = max(1, min(rows_out, n_seg))
        splits = np.array_split(mag2, rows_out, axis=0)
        # Combinaison 65% max-hold + 35% moyenne pour rendre les chirps courts (43 ms) ultra-visibles
        out = np.empty((len(splits), n_fft), dtype=np.float32)
        for i, grp in enumerate(splits):
            pwr = 0.65 * np.max(grp, axis=0) + 0.35 * np.mean(grp, axis=0)
            out[i] = 10.0 * np.log10(pwr + 1e-12)
        return out


# ---------------------------------------------------------------------------
# Moteur asynchrone (Thread Lecture SDR + Thread Décodeur)
# ---------------------------------------------------------------------------
class LiveSDREngine:
    def __init__(
        self,
        source_mode: str,
        center_freq: float,
        fs: float,
        bw: float,
        sf: int,
        f_offset_hz: float,
        gain_db: Optional[float],
        auto_cfo: bool,
        replay_file: str,
        rtl_tcp_addr: str = "127.0.0.1:1234",
        fft_size: int = 1024,
        chunk_samples: int = 32_768,
    ) -> None:
        self.source_mode = source_mode
        self.center_freq = float(center_freq)
        self.fs = float(fs)
        self.bw = float(bw)
        self.sf = int(sf)
        self.f_offset_hz = float(f_offset_hz)
        self.gain_db = gain_db
        self.auto_cfo = bool(auto_cfo)
        self.replay_file = replay_file
        self.rtl_tcp_addr = rtl_tcp_addr
        self.chunk_samples = int(chunk_samples)

        self.psd = FastPSDComputer(fft_size=fft_size)
        self.decoder = StreamingLoRaMavlinkDecoder(
            fs=self.fs,
            bw=self.bw,
            sf=self.sf,
            f_offset_hz=self.f_offset_hz,
            auto_cfo=self.auto_cfo,
        )

        self.iq_decode_q: "queue.Queue[np.ndarray]" = queue.Queue(maxsize=32)
        self.psd_q: "queue.Queue[np.ndarray]" = queue.Queue(maxsize=24)
        self.decoded_q: "queue.Queue[DecodedBurst]" = queue.Queue(maxsize=128)

        self.source: Optional[SDRSourceBase] = None
        self.status_text: str = "Initialisation..."
        self.warning_text: Optional[str] = None
        self.measured_msps: float = 0.0
        self.running = False
        self._rx_thread: Optional[threading.Thread] = None
        self._dec_thread: Optional[threading.Thread] = None

    def start(self, allow_replay_fallback: bool = True) -> None:
        self.stop()
        self.source, self.warning_text = open_sdr_source(
            source_mode=self.source_mode,
            center_freq=self.center_freq,
            fs=self.fs,
            gain_db=self.gain_db,
            replay_file=self.replay_file,
            rtl_tcp_addr=self.rtl_tcp_addr,
            allow_replay_fallback=allow_replay_fallback,
        )
        self.status_text = f"Actif : {self.source.name}"
        self.running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, name="SDRReader", daemon=True)
        self._dec_thread = threading.Thread(target=self._decode_loop, name="LoRaDecoder", daemon=True)
        self._rx_thread.start()
        self._dec_thread.start()

    def stop(self) -> None:
        self.running = False
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=1.2)
            self._rx_thread = None
        if self._dec_thread is not None:
            self._dec_thread.join(timeout=1.2)
            self._dec_thread = None
        if self.source is not None:
            self.source.close()
            self.source = None

    def set_center_freq(self, freq_hz: float) -> None:
        self.center_freq = float(freq_hz)
        if self.source is not None:
            self.source.set_center_freq(self.center_freq)

    def set_gain(self, gain_db: Optional[float]) -> None:
        self.gain_db = gain_db
        if self.source is not None:
            self.source.set_gain(gain_db)

    def set_f_offset(self, f_offset_hz: float) -> None:
        self.f_offset_hz = float(f_offset_hz)
        self.decoder.set_params(f_offset_hz=self.f_offset_hz)

    def set_auto_cfo(self, enabled: bool) -> None:
        self.auto_cfo = bool(enabled)
        self.decoder.set_params(auto_cfo=self.auto_cfo)

    def _rx_loop(self) -> None:
        samples_acc = 0
        t_stat = time.perf_counter()
        while self.running and self.source is not None:
            try:
                iq = self.source.read_samples(self.chunk_samples)
            except Exception as exc:
                self.status_text = f"Erreur lecture SDR : {exc}"
                time.sleep(0.1)
                continue

            if len(iq) == 0:
                continue

            samples_acc += len(iq)
            now = time.perf_counter()
            if now - t_stat >= 0.5:
                self.measured_msps = (samples_acc / (now - t_stat)) / 1e6
                samples_acc = 0
                t_stat = now

            # 1. Calcul immédiat des lignes de cascade (ne bloque jamais l'UI)
            rows = self.psd.compute_rows(iq, rows_out=2)
            if self.psd_q.full():
                try:
                    self.psd_q.get_nowait()
                except queue.Empty:
                    pass
            try:
                self.psd_q.put_nowait(rows)
            except queue.Full:
                pass

            # 2. Envoi au thread décodeur LoRa-MAVLink
            if self.iq_decode_q.full():
                try:
                    self.iq_decode_q.get_nowait()
                except queue.Empty:
                    pass
            try:
                self.iq_decode_q.put_nowait(iq)
            except queue.Full:
                pass

    def _decode_loop(self) -> None:
        while self.running:
            try:
                iq = self.iq_decode_q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                bursts = self.decoder.feed_iq(iq)
                for b in bursts:
                    print_burst_to_console(b)
                    if self.decoded_q.full():
                        try:
                            self.decoded_q.get_nowait()
                        except queue.Empty:
                            pass
                    self.decoded_q.put_nowait(b)
            except Exception as exc:
                print(f"[Erreur Décodeur] {exc}", file=sys.stderr)


def _format_gps_extra(msg_dict: dict) -> Optional[str]:
    if msg_dict.get("type") == "GLOBAL_POSITION_INT":
        d = msg_dict.get("data", {})
        if "lat" in d and "lon" in d:
            lat = d["lat"] / 1e7
            lon = d["lon"] / 1e7
            alt_r = d.get("relative_alt", 0) / 1000.0
            return f"GPS : {lat:.6f}°, {lon:.6f}° | Alt rel : {alt_r:.1f} m"
    return None


def print_burst_to_console(b: DecodedBurst) -> None:
    ts = time.strftime("%H:%M:%S", time.localtime(b.timestamp))
    print(
        f"\n[{ts}] Paquet LoRa-MAVLink | f_offset={b.f_offset_hz/1e3:+.2f} kHz | "
        f"SNR={b.snr_db:.1f} dB | pic={b.peak:.1f} | sym_ref={b.sym_ref}"
    )
    print(f"  Octets ({len(b.raw_bytes)} o) : {b.raw_bytes.hex()}")
    if b.messages:
        for m in b.messages:
            print(f"  -> MAVLink [{m['type']}] sysid={m['sysid']} compid={m['compid']} | {m['data']}")
            gps_info = _format_gps_extra(m)
            if gps_info:
                print(f"     {gps_info}")
    else:
        print("  -> Aucune trame MAVLink valide (CRC non vérifié sur cette salve)")
    sys.stdout.flush()


# ---------------------------------------------------------------------------
# Interface Graphique Rapide #1 : PyQtGraph (Recommandée - Haute Performance)
# ---------------------------------------------------------------------------
def run_pyqtgraph_gui(engine: LiveSDREngine, waterfall_rows: int = 240, auto_close_ms: int = 0) -> int:
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

    pg.setConfigOptions(antialias=False, imageAxisOrder="row-major")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")

    # Palette sombre SDR compatible PyQt5 & PyQt6
    pal = QtGui.QPalette()
    role = getattr(QtGui.QPalette, "ColorRole", QtGui.QPalette)
    pal.setColor(role.Window, QtGui.QColor(18, 22, 30))
    pal.setColor(role.WindowText, QtGui.QColor(230, 235, 245))
    pal.setColor(role.Base, QtGui.QColor(12, 15, 22))
    pal.setColor(role.AlternateBase, QtGui.QColor(24, 29, 40))
    pal.setColor(role.Text, QtGui.QColor(230, 235, 245))
    pal.setColor(role.Button, QtGui.QColor(30, 36, 48))
    pal.setColor(role.ButtonText, QtGui.QColor(230, 235, 245))
    pal.setColor(role.Highlight, QtGui.QColor(0, 165, 195))
    app.setPalette(pal)

    win = QtWidgets.QMainWindow()
    win.setWindowTitle("Décodeur LoRa-MAVLink Temps Réel & Cascade SDR")
    win.resize(1380, 820)

    central = QtWidgets.QWidget()
    win.setCentralWidget(central)
    root_layout = QtWidgets.QVBoxLayout(central)
    root_layout.setContentsMargins(8, 8, 8, 8)
    root_layout.setSpacing(6)

    # --- Barre d'outils supérieure ---
    ctrl_bar = QtWidgets.QHBoxLayout()
    ctrl_bar.setSpacing(10)

    ctrl_bar.addWidget(QtWidgets.QLabel("Source :"))
    combo_src = QtWidgets.QComboBox()
    src_items = ["auto", "rtlsdr", "hackrf", "soapy", "rtl_tcp", "replay"]
    combo_src.addItems(src_items)
    if engine.source_mode in src_items:
        combo_src.setCurrentText(engine.source_mode)
    ctrl_bar.addWidget(combo_src)

    btn_reconnect = QtWidgets.QPushButton("Reconnecter SDR")
    ctrl_bar.addWidget(btn_reconnect)

    ctrl_bar.addWidget(QtWidgets.QLabel("Fréq. Centrale (MHz) :"))
    spin_fc = QtWidgets.QDoubleSpinBox()
    spin_fc.setRange(1.0, 6000.0)
    spin_fc.setDecimals(4)
    spin_fc.setSingleStep(0.1)
    spin_fc.setValue(engine.center_freq / 1e6)
    ctrl_bar.addWidget(spin_fc)

    chk_agc = QtWidgets.QCheckBox("Gain Auto")
    chk_agc.setChecked(engine.gain_db is None)
    ctrl_bar.addWidget(chk_agc)

    spin_gain = QtWidgets.QDoubleSpinBox()
    spin_gain.setRange(0.0, 62.0)
    spin_gain.setDecimals(1)
    spin_gain.setSuffix(" dB")
    spin_gain.setValue(30.0 if engine.gain_db is None else engine.gain_db)
    spin_gain.setEnabled(engine.gain_db is not None)
    ctrl_bar.addWidget(spin_gain)

    ctrl_bar.addWidget(QtWidgets.QLabel("f_offset (kHz) :"))
    spin_foff = QtWidgets.QDoubleSpinBox()
    spin_foff.setRange(-engine.fs / 2e3, engine.fs / 2e3)
    spin_foff.setDecimals(1)
    spin_foff.setSingleStep(1.0)
    spin_foff.setValue(engine.f_offset_hz / 1e3)
    ctrl_bar.addWidget(spin_foff)

    chk_cfo = QtWidgets.QCheckBox("Auto-CFO")
    chk_cfo.setChecked(engine.auto_cfo)
    ctrl_bar.addWidget(chk_cfo)

    chk_autoscan = QtWidgets.QCheckBox("Auto-Scan Bande")
    chk_autoscan.setToolTip("Verrouille automatiquement f_offset sur la salve la plus forte de la bande")
    ctrl_bar.addWidget(chk_autoscan)

    ctrl_bar.addWidget(QtWidgets.QLabel("Plage dB :"))
    spin_db_min = QtWidgets.QSpinBox()
    spin_db_min.setRange(-140, 20)
    spin_db_min.setValue(-85)
    ctrl_bar.addWidget(spin_db_min)

    spin_db_max = QtWidgets.QSpinBox()
    spin_db_max.setRange(-130, 30)
    spin_db_max.setValue(-15)
    ctrl_bar.addWidget(spin_db_max)

    btn_autodb = QtWidgets.QPushButton("Auto dB")
    ctrl_bar.addWidget(btn_autodb)
    ctrl_bar.addStretch(1)
    root_layout.addLayout(ctrl_bar)

    # Bandeau d'avertissement éventuel (ex: bascule Replay)
    lbl_warn = QtWidgets.QLabel("")
    lbl_warn.setStyleSheet(
        "background-color: #3b2e10; color: #ffd666; padding: 5px 8px; border-radius: 4px; font-weight: bold;"
    )
    lbl_warn.setVisible(False)
    root_layout.addWidget(lbl_warn)

    # --- Zone centrale découpée : Gauche = Spectre + Cascade | Droite = Décodeur MAVLink ---
    qt_orient = getattr(QtCore.Qt, "Orientation", QtCore.Qt)
    qt_pen = getattr(QtCore.Qt, "PenStyle", QtCore.Qt)
    qt_btn = getattr(QtCore.Qt, "MouseButton", QtCore.Qt)
    sel_beh = getattr(QtWidgets.QAbstractItemView, "SelectionBehavior", QtWidgets.QAbstractItemView)
    edit_trig = getattr(QtWidgets.QAbstractItemView, "EditTrigger", QtWidgets.QAbstractItemView)

    splitter = QtWidgets.QSplitter(qt_orient.Horizontal)
    root_layout.addWidget(splitter, stretch=1)

    # Panneau Gauche : Graphiques RF PyQtGraph
    gfx = pg.GraphicsLayoutWidget()
    gfx.setBackground((10, 13, 20))
    splitter.addWidget(gfx)

    f_khz_min = -engine.fs / 2e3
    f_khz_max = +engine.fs / 2e3
    fft_n = engine.psd.fft_size
    freq_axis_khz = np.linspace(f_khz_min, f_khz_max, fft_n, endpoint=False, dtype=np.float32)

    # 1. Spectre instantané + maintien des crêtes
    p_spec = gfx.addPlot(row=0, col=0, title="Spectre RF Bande de Base (cliquez pour régler f_offset)")
    p_spec.setLabel("bottom", "Décalage fréquence", units="kHz")
    p_spec.setLabel("left", "Puissance", units="dBFS")
    p_spec.showGrid(x=True, y=True, alpha=0.25)
    p_spec.setXRange(f_khz_min, f_khz_max, padding=0.0)
    p_spec.setYRange(-90, -10)
    p_spec.setMaximumHeight(240)

    curve_max = p_spec.plot(freq_axis_khz, np.full(fft_n, -95.0), pen=pg.mkPen((90, 130, 180, 120), width=1))
    curve_live = p_spec.plot(freq_axis_khz, np.full(fft_n, -95.0), pen=pg.mkPen((0, 230, 255), width=1.4))

    bw_khz = engine.bw / 1e3
    foff_khz_init = engine.f_offset_hz / 1e3
    band_region = pg.LinearRegionItem(
        values=(foff_khz_init - bw_khz / 2.0, foff_khz_init + bw_khz / 2.0),
        brush=pg.mkBrush(0, 220, 120, 38),
        pen=pg.mkPen((0, 230, 130, 170), width=1.2),
        movable=True,
    )
    p_spec.addItem(band_region)

    # 2. Cascade (Waterfall) haute vitesse
    p_wf = gfx.addPlot(row=1, col=0, title="Cascade Temps Réel (Waterfall)")
    p_wf.setLabel("bottom", "Décalage fréquence", units="kHz")
    p_wf.setLabel("left", "Historique (trames)")
    p_wf.setXLink(p_spec)
    p_wf.invertY(True)

    wf_buffer = np.full((waterfall_rows, fft_n), -95.0, dtype=np.float32)
    wf_img = pg.ImageItem(wf_buffer, autoLevels=False)
    wf_img.setLookupTable(make_sdr_colormap_lut())
    wf_img.setLevels((spin_db_min.value(), spin_db_max.value()))
    # Mise à l'échelle des coordonnées X en kHz
    tr = QtGui.QTransform()
    tr.translate(f_khz_min, 0.0)
    tr.scale((f_khz_max - f_khz_min) / float(fft_n), 1.0)
    wf_img.setTransform(tr)
    p_wf.addItem(wf_img)

    wf_line_center = pg.InfiniteLine(pos=foff_khz_init, angle=90, pen=pg.mkPen((0, 255, 140, 180), width=1.2, style=qt_pen.DashLine))
    p_wf.addItem(wf_line_center)

    # Panneau Droit : Télémétrie & Trames MAVLink décodées
    right_panel = QtWidgets.QWidget()
    right_layout = QtWidgets.QVBoxLayout(right_panel)
    right_layout.setContentsMargins(4, 0, 0, 0)
    splitter.addWidget(right_panel)
    splitter.setSizes([920, 440])

    metrics_box = QtWidgets.QGroupBox("État Décodeur LoRa CSS + MAVLink")
    metrics_grid = QtWidgets.QGridLayout(metrics_box)
    lbl_src_state = QtWidgets.QLabel("-")
    lbl_rate = QtWidgets.QLabel("0.00 MSps")
    lbl_snr = QtWidgets.QLabel("0.0 dB")
    lbl_last_cfo = QtWidgets.QLabel(f"{foff_khz_init:+.1f} kHz")
    lbl_pkt_cnt = QtWidgets.QLabel("0 salve / 0 msg MAVLink")
    lbl_pkt_cnt.setStyleSheet("color: #4ef59c; font-weight: bold;")

    metrics_grid.addWidget(QtWidgets.QLabel("Source :"), 0, 0)
    metrics_grid.addWidget(lbl_src_state, 0, 1)
    metrics_grid.addWidget(QtWidgets.QLabel("Débit IQ :"), 1, 0)
    metrics_grid.addWidget(lbl_rate, 1, 1)
    metrics_grid.addWidget(QtWidgets.QLabel("SNR Chirp :"), 2, 0)
    metrics_grid.addWidget(lbl_snr, 2, 1)
    metrics_grid.addWidget(QtWidgets.QLabel("Dernier f_offset :"), 3, 0)
    metrics_grid.addWidget(lbl_last_cfo, 3, 1)
    metrics_grid.addWidget(QtWidgets.QLabel("Compteur :"), 4, 0)
    metrics_grid.addWidget(lbl_pkt_cnt, 4, 1)
    right_layout.addWidget(metrics_box)

    tbl = QtWidgets.QTableWidget(0, 5)
    tbl.setHorizontalHeaderLabels(["Heure", "Type MAVLink", "Sys/Comp", "f_offset", "SNR"])
    tbl.horizontalHeader().setStretchLastSection(True)
    tbl.setSelectionBehavior(sel_beh.SelectRows)
    tbl.setEditTriggers(edit_trig.NoEditTriggers)
    right_layout.addWidget(tbl, stretch=1)

    txt_detail = QtWidgets.QPlainTextEdit()
    txt_detail.setReadOnly(True)
    txt_detail.setPlaceholderText("En attente de trames LoRa-MAVLink...")
    txt_detail.setStyleSheet("font-family: Consolas, monospace; font-size: 11px;")
    right_layout.addWidget(txt_detail, stretch=1)

    btn_clear = QtWidgets.QPushButton("Effacer le journal / Réinitialiser Max-Hold")
    right_layout.addWidget(btn_clear)

    # --- État dynamique UI ---
    state = {
        "max_hold": np.full(fft_n, -110.0, dtype=np.float32),
        "auto_leveled": False,
        "burst_count": 0,
        "mav_count": 0,
        "updating_region": False,
    }

    def _refresh_warning() -> None:
        if engine.warning_text:
            lbl_warn.setText(engine.warning_text)
            lbl_warn.setVisible(True)
        else:
            lbl_warn.setVisible(False)

    _refresh_warning()

    def _apply_foff_khz(new_khz: float, from_region: bool = False) -> None:
        clamped = float(np.clip(new_khz, f_khz_min + bw_khz / 2.0, f_khz_max - bw_khz / 2.0))
        engine.set_f_offset(clamped * 1e3)
        state["updating_region"] = True
        try:
            spin_foff.blockSignals(True)
            spin_foff.setValue(clamped)
            spin_foff.blockSignals(False)
            wf_line_center.setPos(clamped)
            if not from_region:
                band_region.setRegion((clamped - bw_khz / 2.0, clamped + bw_khz / 2.0))
        finally:
            state["updating_region"] = False

    def _on_region_changed() -> None:
        if state["updating_region"]:
            return
        lo, hi = band_region.getRegion()
        center = 0.5 * (lo + hi)
        _apply_foff_khz(center, from_region=False)

    band_region.sigRegionChanged.connect(_on_region_changed)
    spin_foff.valueChanged.connect(lambda v: _apply_foff_khz(float(v), from_region=False))
    spin_fc.valueChanged.connect(lambda v: engine.set_center_freq(float(v) * 1e6))

    def _on_gain_changed() -> None:
        if chk_agc.isChecked():
            spin_gain.setEnabled(False)
            engine.set_gain(None)
        else:
            spin_gain.setEnabled(True)
            engine.set_gain(float(spin_gain.value()))

    chk_agc.toggled.connect(_on_gain_changed)
    spin_gain.valueChanged.connect(lambda _: _on_gain_changed())
    chk_cfo.toggled.connect(engine.set_auto_cfo)

    def _update_db_levels() -> None:
        lo = spin_db_min.value()
        hi = max(lo + 5, spin_db_max.value())
        wf_img.setLevels((lo, hi))
        p_spec.setYRange(lo - 5, hi + 8)

    spin_db_min.valueChanged.connect(_update_db_levels)
    spin_db_max.valueChanged.connect(_update_db_levels)

    def _auto_scale_db() -> None:
        recent = wf_buffer[: min(30, len(wf_buffer))]
        floor_db = float(np.percentile(recent, 22))
        peak_db = float(np.percentile(recent, 99.6))
        lo = int(np.clip(round(floor_db - 4.0), -130, 10))
        hi = int(np.clip(round(max(floor_db + 34.0, peak_db + 6.0)), lo + 15, 25))
        spin_db_min.setValue(lo)
        spin_db_max.setValue(hi)

    btn_autodb.clicked.connect(_auto_scale_db)

    def _on_reconnect() -> None:
        engine.source_mode = combo_src.currentText()
        try:
            engine.start(allow_replay_fallback=(engine.source_mode == "auto"))
            state["max_hold"].fill(-110.0)
            state["auto_leveled"] = False
            _refresh_warning()
        except Exception as exc:
            QtWidgets.QMessageBox.warning(win, "Erreur SDR", str(exc))

    btn_reconnect.clicked.connect(_on_reconnect)

    def _on_clear() -> None:
        state["max_hold"].fill(-110.0)
        tbl.setRowCount(0)
        txt_detail.clear()

    btn_clear.clicked.connect(_on_clear)

    # Clic direct sur le spectre ou la cascade pour régler f_offset
    def _on_scene_clicked(ev) -> None:
        if ev.button() != qt_btn.LeftButton:
            return
        pos = ev.scenePos()
        for plot in (p_spec, p_wf):
            if plot.sceneBoundingRect().contains(pos):
                mp = plot.vb.mapSceneToView(pos)
                _apply_foff_khz(float(mp.x()), from_region=False)
                break

    gfx.scene().sigMouseClicked.connect(_on_scene_clicked)

    # --- Boucle de rafraîchissement 60 FPS ---
    smooth_psd = np.full(fft_n, -90.0, dtype=np.float32)
    boxcar_bins = max(3, int(round((engine.bw / engine.fs) * fft_n)))
    boxcar_kernel = np.ones(boxcar_bins, dtype=np.float32) / float(boxcar_bins)

    def _tick() -> None:
        # 1. Dépile toutes les nouvelles lignes de cascade disponibles
        collected = []
        while True:
            try:
                collected.append(engine.psd_q.get_nowait())
            except queue.Empty:
                break

        if collected:
            new_rows = np.vstack(collected)
            k = min(len(new_rows), waterfall_rows)
            wf_buffer[k:] = wf_buffer[:-k]
            wf_buffer[:k] = new_rows[-k:][::-1]
            wf_img.setImage(wf_buffer, autoLevels=False)

            latest = new_rows[-1]
            smooth_psd[:] = 0.45 * smooth_psd + 0.55 * latest
            np.maximum(state["max_hold"], latest, out=state["max_hold"])
            curve_live.setData(freq_axis_khz, smooth_psd)
            curve_max.setData(freq_axis_khz, state["max_hold"])

            if not state["auto_leveled"]:
                state["auto_leveled"] = True
                _auto_scale_db()

            # Mode Auto-Scan Bande : détecte un plateau spectral fort hors pic DC
            if chk_autoscan.isChecked():
                band_pwr = np.convolve(latest, boxcar_kernel, mode="same")
                dc_mask = np.abs(freq_axis_khz) < 12.0
                band_pwr_masked = np.where(dc_mask, -150.0, band_pwr)
                idx_best = int(np.argmax(band_pwr_masked))
                med_floor = float(np.median(latest))
                if float(band_pwr_masked[idx_best]) > med_floor + 9.0:
                    cand_khz = float(freq_axis_khz[idx_best])
                    if abs(cand_khz - spin_foff.value()) > 12.0:
                        _apply_foff_khz(cand_khz, from_region=False)

        # 2. Dépile les salves LoRa-MAVLink décodées
        while True:
            try:
                b = engine.decoded_q.get_nowait()
            except queue.Empty:
                break

            state["burst_count"] += 1
            state["mav_count"] += len(b.messages)
            ts = time.strftime("%H:%M:%S", time.localtime(b.timestamp))
            lbl_last_cfo.setText(f"{b.f_offset_hz/1e3:+.2f} kHz (sym_ref={b.sym_ref})")

            if b.messages:
                for m in b.messages:
                    row = tbl.rowCount()
                    tbl.insertRow(row)
                    tbl.setItem(row, 0, QtWidgets.QTableWidgetItem(ts))
                    tbl.setItem(row, 1, QtWidgets.QTableWidgetItem(str(m["type"])))
                    tbl.setItem(row, 2, QtWidgets.QTableWidgetItem(f"{m['sysid']}/{m['compid']}"))
                    tbl.setItem(row, 3, QtWidgets.QTableWidgetItem(f"{b.f_offset_hz/1e3:+.1f} kHz"))
                    tbl.setItem(row, 4, QtWidgets.QTableWidgetItem(f"{b.snr_db:.1f} dB"))
                    tbl.scrollToBottom()

                    lines = [
                        f"[{ts}] {m['type']} (sysid={m['sysid']}, compid={m['compid']}) | "
                        f"f_offset={b.f_offset_hz/1e3:+.2f} kHz | SNR={b.snr_db:.1f} dB",
                        f"  Hex ({len(b.raw_bytes)} o) : {b.raw_bytes.hex()}",
                    ]
                    gps_info = _format_gps_extra(m)
                    if gps_info:
                        lines.append(f"  >> {gps_info}")
                    for k_field, v_field in m["data"].items():
                        if k_field != "mavpackettype":
                            lines.append(f"  {k_field}: {v_field}")
                    txt_detail.appendPlainText("\n".join(lines) + "\n")
            else:
                txt_detail.appendPlainText(
                    f"[{ts}] Salve brute ({len(b.raw_bytes)} o, CRC MAVLink non valide) : {b.raw_bytes.hex()}\n"
                )

        # 3. Indicateurs temps réel
        lbl_src_state.setText(engine.status_text)
        lbl_rate.setText(f"{engine.measured_msps:.2f} MSps")
        lbl_snr.setText(f"{engine.decoder.last_snr_db:.1f} dB")
        lbl_pkt_cnt.setText(f"{state['burst_count']} salve(s) / {state['mav_count']} msg MAVLink")

    timer = QtCore.QTimer()
    timer.timeout.connect(_tick)
    timer.start(16)  # ~60 FPS

    if auto_close_ms > 0:
        QtCore.QTimer.singleShot(auto_close_ms, app.quit)

    win.show()
    rc = app.exec_() if hasattr(app, "exec_") else app.exec()
    engine.stop()
    return int(rc)


# ---------------------------------------------------------------------------
# Interface Graphique Rapide #2 : Repli Tkinter pur NumPy (zéro dépendance GUI externe)
# ---------------------------------------------------------------------------
def run_tkinter_gui(engine: LiveSDREngine, waterfall_rows: int = 220, auto_close_ms: int = 0) -> int:
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title("Décodeur LoRa-MAVLink Temps Réel & Cascade SDR (Tkinter)")
    root.geometry("1180x700")
    root.configure(bg="#12161e")

    fft_n = engine.psd.fft_size
    lut_rgb = make_sdr_colormap_lut()[:, :3]  # (256, 3) uint8
    wf_buf = np.full((waterfall_rows, fft_n), -85.0, dtype=np.float32)

    top = tk.Frame(root, bg="#12161e")
    top.pack(fill=tk.X, padx=8, pady=6)
    lbl_info = tk.Label(top, text=engine.status_text, fg="#e6ebf5", bg="#12161e", font=("Consolas", 10, "bold"))
    lbl_info.pack(side=tk.LEFT)

    body = tk.Frame(root, bg="#12161e")
    body.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)

    canvas_w = min(768, fft_n)
    canvas = tk.Canvas(body, width=canvas_w, height=waterfall_rows, bg="#0a0d14", highlightthickness=1)
    canvas.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

    log_txt = tk.Text(body, bg="#0c0f16", fg="#4ef59c", font=("Consolas", 10))
    log_txt.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
    if engine.warning_text:
        log_txt.insert(tk.END, f"[Info] {engine.warning_text}\n\n")

    ppm_header = f"P6 {canvas_w} {waterfall_rows} 255\n".encode("ascii")
    x_idx = np.linspace(0, fft_n - 1, canvas_w).astype(np.int32)
    state_ref = {"photo": None, "db_lo": -85.0, "db_hi": -15.0, "auto_done": False, "cnt": 0}

    def _tick_tk() -> None:
        rows = []
        while True:
            try:
                rows.append(engine.psd_q.get_nowait())
            except queue.Empty:
                break
        if rows:
            new_r = np.vstack(rows)
            k = min(len(new_r), waterfall_rows)
            wf_buf[k:] = wf_buf[:-k]
            wf_buf[:k] = new_r[-k:][::-1]

            if not state_ref["auto_done"]:
                state_ref["auto_done"] = True
                fl = float(np.percentile(new_r, 25))
                state_ref["db_lo"] = fl - 4.0
                state_ref["db_hi"] = max(fl + 35.0, float(np.max(new_r)) + 5.0)

            sub = wf_buf[:, x_idx]
            norm = (sub - state_ref["db_lo"]) / max(5.0, state_ref["db_hi"] - state_ref["db_lo"])
            idx_u8 = np.clip(norm * 255.0, 0, 255).astype(np.uint8)
            rgb_bytes = lut_rgb[idx_u8].tobytes()
            photo = tk.PhotoImage(data=ppm_header + rgb_bytes, format="PPM")
            state_ref["photo"] = photo
            canvas.delete("all")
            canvas.create_image(0, 0, anchor=tk.NW, image=photo)

        while True:
            try:
                b = engine.decoded_q.get_nowait()
            except queue.Empty:
                break
            state_ref["cnt"] += len(b.messages)
            ts = time.strftime("%H:%M:%S", time.localtime(b.timestamp))
            for m in b.messages:
                log_txt.insert(
                    tk.END,
                    f"[{ts}] {m['type']} sys={m['sysid']} comp={m['compid']} "
                    f"f_off={b.f_offset_hz/1e3:+.1f}kHz SNR={b.snr_db:.1f}dB\n  {m['data']}\n\n",
                )
                log_txt.see(tk.END)

        lbl_info.config(
            text=f"{engine.status_text} | {engine.measured_msps:.2f} MSps | "
            f"f_offset={engine.f_offset_hz/1e3:+.1f} kHz | Messages MAVLink={state_ref['cnt']}"
        )
        root.after(25, _tick_tk)

    if auto_close_ms > 0:
        root.after(auto_close_ms, root.destroy)

    root.after(20, _tick_tk)
    try:
        root.mainloop()
    finally:
        engine.stop()
    return 0


# ---------------------------------------------------------------------------
# Point d'entrée CLI
# ---------------------------------------------------------------------------
def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Décodage LoRa-MAVLink en direct depuis une clé SDR avec cascade temps réel."
    )
    p.add_argument(
        "--source",
        choices=["auto", "rtlsdr", "hackrf", "soapy", "rtl_tcp", "replay"],
        default="auto",
        help="Source IQ : auto (détecte RTL-SDR/HackRF/Soapy puis repli replay), rtlsdr, hackrf, soapy, rtl_tcp, replay",
    )
    p.add_argument(
        "--freq",
        type=float,
        default=868.1e6,
        help="Fréquence centrale RF de la clé SDR en Hz (ex: 433e6, 868.1e6, 915e6). Défaut: 868.1 MHz",
    )
    p.add_argument("--fs", type=float, default=DEFAULT_FS, help=f"Fréquence d'échantillonnage Hz (défaut: {DEFAULT_FS:.0f})")
    p.add_argument("--bw", type=float, default=DEFAULT_BW, help=f"Bande passante LoRa Hz (défaut: {DEFAULT_BW:.0f})")
    p.add_argument("--sf", type=int, default=DEFAULT_SF, help=f"Spreading Factor LoRa (défaut: {DEFAULT_SF})")
    p.add_argument(
        "--f-offset",
        type=float,
        default=100_000.0,
        help="Décalage fréquentiel initial en bande de base en Hz (défaut: +100000 Hz)",
    )
    p.add_argument("--gain", type=float, default=None, help="Gain RF en dB (omis = AGC auto)")
    p.add_argument("--no-auto-cfo", action="store_true", help="Désactive l'affinage automatique de f_offset")
    p.add_argument("--file", default=DEFAULT_FILE, help=f"Fichier IQ pour le mode replay (défaut: {DEFAULT_FILE})")
    p.add_argument("--rtl-tcp", default="127.0.0.1:1234", help="Adresse hôte:port pour --source rtl_tcp")
    p.add_argument("--fft-size", type=int, default=1024, choices=[512, 1024, 2048, 4096], help="Taille FFT de la cascade")
    p.add_argument("--gui", choices=["auto", "qt", "tk"], default="auto", help="Moteur graphique (auto = PyQtGraph puis Tkinter)")
    p.add_argument("--headless", action="store_true", help="Mode console uniquement (sans fenêtre graphique)")
    p.add_argument("--duration", type=float, default=0.0, help="Arrêt automatique après N secondes (0 = infini)")
    p.add_argument("--no-reexec", action="store_true", help="Ne pas relancer automatiquement dans radioconda")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    engine = LiveSDREngine(
        source_mode=args.source,
        center_freq=args.freq,
        fs=args.fs,
        bw=args.bw,
        sf=args.sf,
        f_offset_hz=args.f_offset,
        gain_db=args.gain,
        auto_cfo=not args.no_auto_cfo,
        replay_file=args.file,
        rtl_tcp_addr=args.rtl_tcp,
        fft_size=args.fft_size,
    )

    engine.start(allow_replay_fallback=(args.source == "auto"))
    print(f"[Démarré] {engine.status_text} | fc={args.freq/1e6:.4f} MHz | fs={args.fs/1e6:.2f} MSps | f_offset={args.f_offset/1e3:+.1f} kHz")
    if engine.warning_text:
        print(f"[Info] {engine.warning_text}")

    auto_close_ms = int(round(args.duration * 1000.0)) if args.duration > 0 else 0

    if args.headless:
        t0 = time.perf_counter()
        try:
            while True:
                time.sleep(0.1)
                # Vide la file PSD en mode headless
                while not engine.psd_q.empty():
                    try:
                        engine.psd_q.get_nowait()
                    except queue.Empty:
                        break
                if args.duration > 0 and (time.perf_counter() - t0) >= args.duration:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            engine.stop()
        return 0

    if args.gui in ("auto", "qt"):
        try:
            import pyqtgraph  # noqa: F401

            return run_pyqtgraph_gui(engine, auto_close_ms=auto_close_ms)
        except ImportError:
            if args.gui == "qt":
                engine.stop()
                raise
            print("[Info] PyQtGraph non disponible, utilisation du mode rapide Tkinter...")

    return run_tkinter_gui(engine, auto_close_ms=auto_close_ms)


if __name__ == "__main__":
    sys.exit(main())
