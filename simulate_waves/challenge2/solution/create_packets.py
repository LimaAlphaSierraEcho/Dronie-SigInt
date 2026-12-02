import os
import struct
import zlib
from scapy.all import RadioTap, Dot11, Dot11WEP, wrpcap

# --- Paramètres de test ---
WEP_KEY = b"asdep"          # Clé WEP-64 (5 octets exacts) ou WEP-128 (13 octets)
NUM_PACKETS = 30000          # Augmenter à 30000+ pour une analyse statistique (PTW)
INCLUDE_WEAK_IVS = True     # Génère des IV faibles (format FMS)
OUT_FILE = "wep_packets.pcap"

AP_MAC = "00:11:22:33:44:55"
CLIENT_MAC = "aa:bb:cc:dd:ee:ff"

# Trame LLC/SNAP + ARP standard (le premier octet connu 0xAA facilite l'analyse)
PLAINTEXT_ARP = (
    b"\xaa\xaa\x03\x00\x00\x00\x08\x06"  # En-tête LLC/SNAP pour ARP
    b"\x00\x01\x08\x00\x06\x04\x00\x01"  # ARP Request
    + bytes.fromhex(CLIENT_MAC.replace(":", ""))
    + b"\xc0\xa8\x01\x0a"                # IP source : 192.168.1.10
    + b"\x00\x00\x00\x00\x00\x00"        # MAC cible
    + b"\xc0\xa8\x01\x01"                # IP cible : 192.168.1.1
)


def rc4_crypt(key: bytes, data: bytes) -> bytes:
    """Implémentation simple de RC4 (KSA + PRGA)."""
    s = list(range(256))
    j = 0
    for i in range(256):
        j = (j + s[i] + key[i % len(key)]) % 256
        s[i], s[j] = s[j], s[i]

    out = bytearray()
    i = j = 0
    for byte in data:
        i = (i + 1) % 256
        j = (j + s[i]) % 256
        s[i], s[j] = s[j], s[i]
        out.append(byte ^ s[(s[i] + s[j]) % 256])
    return bytes(out)


def build_wep_packet(iv: bytes, key: bytes, payload: bytes):
    """Construit une trame 802.11 Data chiffrée en WEP avec son ICV (CRC32)."""
    icv = struct.pack("<I", zlib.crc32(payload) & 0xFFFFFFFF)
    encrypted = rc4_crypt(iv + key, payload + icv)

    # Trame 802.11 Data (ToDS=1, Protected=1 -> FCfield=0x41)
    pkt = (
        RadioTap()
        / Dot11(
            type=2,
            subtype=0,
            FCfield=0x41,
            addr1=AP_MAC,
            addr2=CLIENT_MAC,
            addr3="ff:ff:ff:ff:ff:ff",
        )
        / Dot11WEP(
            iv=iv,
            keyid=0,
            wepdata=encrypted[:-4],
            icv=struct.unpack(">I", encrypted[-4:])[0],
        )
    )
    return pkt


def main():
    packets = []

    # 1. Génération d'IV faibles (FMS) : (key_idx + 3, 255, X)
    if INCLUDE_WEAK_IVS:
        for key_idx in range(len(WEP_KEY)):
            for x in range(256):
                iv = bytes([key_idx + 3, 255, x])
                packets.append(build_wep_packet(iv, WEP_KEY, PLAINTEXT_ARP))

    # 2. Complément avec des IV aléatoires
    remaining = max(0, NUM_PACKETS - len(packets))
    for _ in range(remaining):
        iv = os.urandom(3)
        packets.append(build_wep_packet(iv, WEP_KEY, PLAINTEXT_ARP))

    wrpcap(OUT_FILE, packets)
    print(f"Fichier '{OUT_FILE}' généré avec {len(packets)} paquets WEP (clé : {WEP_KEY.decode()}).")


if __name__ == "__main__":
    main()