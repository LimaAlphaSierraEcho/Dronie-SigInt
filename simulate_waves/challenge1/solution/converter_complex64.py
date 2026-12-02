from typing import Tuple
import numpy as np

raw = np.fromfile("mavlink_lora_hackrf_2msps.cs8", dtype=np.int8)
iq = (raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)) / 128.0

fs = 2_000_000
bw = 125_000
sf = 7
n_chips = 2 ** sf
f_offset = 100_000

# 1. Recentrage en bande de base + filtre passe-bas FIR simple + décimation
t = np.arange(len(iq)) / fs
iq_bb = iq * np.exp(-1j * 2 * np.pi * f_offset * t)

decim = int(round(fs / bw))  # 16
taps = np.hanning(33)
taps /= np.sum(taps)
iq_filt = np.convolve(iq_bb, taps, mode="same")
iq_decim = iq_filt[::decim]

# 2. Down-chirp de référence
k = np.arange(n_chips)
inst_freq_up = ((k / n_chips) - 0.5) * bw
up_chirp = np.exp(1j * 2 * np.pi * np.cumsum(inst_freq_up) / bw)
down_chirp = np.conj(up_chirp)

def detect_symbol(window_iq: np.ndarray) -> Tuple[int, float]:
    spec = np.abs(np.fft.fft(window_iq * down_chirp, n=n_chips))
    idx = int(np.argmax(spec))
    return idx, float(spec[idx])

# 3. Recherche du meilleur alignement de phase symbole (0..n_chips-1) sur le préambule
best_offset = 0
best_score = -1.0
for off in range(n_chips):
    peaks = [detect_symbol(iq_decim[off + i * n_chips : off + (i + 1) * n_chips])[1] for i in range(8)]
    score = float(np.mean(peaks))
    if score > best_score:
        best_score = score
        best_offset = off

# Référence de symbole sur le premier chirp du préambule
sym_ref, _ = detect_symbol(iq_decim[best_offset : best_offset + n_chips])
print(f"Meilleur alignement={best_offset}, pic moyen préambule={best_score:.1f}, offset sym={sym_ref}")

# 4. Lecture des symboles suivants (avec recalage relatif)
for i in range(16):
    start = best_offset + i * n_chips
    if start + n_chips <= len(iq_decim):
        raw_sym, peak = detect_symbol(iq_decim[start : start + n_chips])
        rel_sym = (raw_sym - sym_ref) % n_chips
        print(f"Symbole #{i:02d} (pos={start}) -> brut={raw_sym:2d}, relatif={rel_sym:2d} (pic={peak:.1f})")