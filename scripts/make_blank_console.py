#!/usr/bin/env python3
"""Creates the per-console files of a new, blank emulated Wii U: otp.bin and
seeprom.bin, plus empty SLC/SLCCMPT/MLC media. Nothing is taken from NAND
dumps; only the keys that are the same on every retail console come from a
donor OTP (any otp.bin) or from hex arguments.

Usage:
    make_blank_console.py <outdir> --donor-otp <otp.bin>
                          [--mlc-size 8|32] [--seed N] [--region eur]

<outdir> receives otp.bin, seeprom.bin, slc.bin, slccmpt.bin and mlc.bin.
Existing files are never overwritten.

OTP (layout from minute_minute source/crypto.h [R]):
  - security level (0x80) = 0, "factory": boot0 then skips the signature
    check and decryption of boot1 (boot0 stage 0x0B/0x1F [RE]), so an
    unsigned minute boot1 boots.
  - copied from the donor (common to all retail consoles [R]): Wii boot1
    hash, Wii common key, Starbuck ancast key, vWii common key, Wii U common
    key, boot1 key, SSL master key ([V] common, needed by NSSL).
  - random (console-unique): Wii NG id/private key, Wii NAND HMAC/key, Wii
    RNG key, SEEPROM key, RNG key, SLC (NAND) key and HMAC key, MLC (eMMC)
    key, DRH key, vWii NG private key, RNG seed, external master key,
    dev master key, external seed.
  - everything else is 0 [V].

SEEPROM (layout from crypto.h [R]): board config of a retail board as
emulated (it describes the emulated hardware), random board and lot
numbers, production timestamp and serial number, the chosen region, and hw_params/boot1_params encrypted with the new
SEEPROM key (AES-128-CBC, IV 0, one block each, as minute does it).

Media: slc.bin and slccmpt.bin are erased NAND (0xFF, 0x21000000 bytes:
0x40000 pages of 0x800 data + 0x40 spare). mlc.bin is a sparse file of the
eMMC size (MLC_SIZES) that only takes disk space
for what is written.

Needs the 'cryptography' package only if it is installed; otherwise AES is
done with a small pure Python implementation (single blocks only).
"""

import argparse
import binascii
import os
import random
import struct
import subprocess
import sys

OTP_SIZE = 0x400
SEEPROM_SIZE = 0x200
NAND_SIZE = 0x21000000

# Real eMMC sizes in bytes. 32 GB: the size of a retail console's dump
# (31268536320 bytes); 8 GB: [V].
MLC_SIZES = {"32": 31268536320, "8": 7818182656}

# (offset, size) in the OTP
OTP_COMMON = {
    "wii_boot1_hash": (0x000, 20),
    "wii_common_key": (0x014, 16),
    "fw_ancast_key": (0x090, 16),
    "vwii_common_key": (0x0D0, 16),
    "common_key": (0x0E0, 16),
    "boot1_key": (0x3A0, 16),
    # IOS-NSEC needs it for the NSSL client certificates: with a random key
    # NSSLSetClientPKI fails (0xFFD7FFD9), NIM cannot initialize and the Wii U
    # Menu hangs before its first title switch [RE]. Same on every retail console [V].
    "ssl_master_key": (0x120, 16),
}
OTP_RANDOM = {
    "wii_ng_id": (0x024, 4),
    "wii_ng_priv": (0x028, 30),
    "wii_nand_hmac": (0x044, 20),
    "wii_nand_key": (0x058, 16),
    "wii_rng_key": (0x068, 16),
    "seeprom_key": (0x0A0, 16),
    "external_master_key": (0x130, 16),
    "rng_key": (0x160, 16),
    "nand_key": (0x170, 16),
    "emmc_key": (0x180, 16),
    "dev_master_key": (0x190, 16),
    "drh_key": (0x1A0, 16),
    "nand_hmac": (0x1E0, 20),
    "external_seed": (0x21C, 4),
    "vwii_ng_priv": (0x220, 32),
    "rng_seed": (0x260, 4),
}
OTP_SECURITY_LEVEL = 0x080
OTP_WII_UNK2 = 0x07C  # 0x00000007 on retail consoles [R]

REGIONS = {
    # product_area, game_region, ntsc_pal, country, code_id, model_number.
    # Only EUR is known from a real SEEPROM; other regions would be guesses.
    # wafel_recovery_setup sets the region from the installed Wii U Menu.
    "eur": (4, 0, b"PAL", b"EU", b"FEM", b"WUP-101(03)"),
}


# --- AES-128 (encryption of single blocks) -------------------------------

def _xtime(a):
    return ((a << 1) ^ 0x1B) & 0xFF if a & 0x80 else a << 1


def _gmul(a, b):
    r = 0
    while b:
        if b & 1:
            r ^= a
        a = _xtime(a)
        b >>= 1
    return r


def _sbox():
    sbox = []
    for x in range(256):
        inv = 0
        if x:
            inv = next(y for y in range(1, 256) if _gmul(x, y) == 1)
        b = inv
        for i in range(1, 5):
            b ^= ((inv << i) | (inv >> (8 - i))) & 0xFF
        sbox.append(b ^ 0x63)
    return sbox


SBOX = _sbox()


def aes128_encrypt_block(key, block):
    try:
        from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
        enc = Cipher(algorithms.AES(key), modes.ECB()).encryptor()
        return enc.update(block) + enc.finalize()
    except ImportError:
        pass
    # Key expansion
    w = [list(key[i:i + 4]) for i in range(0, 16, 4)]
    rcon = 1
    for i in range(4, 44):
        t = list(w[i - 1])
        if i % 4 == 0:
            t = t[1:] + t[:1]
            t = [SBOX[b] for b in t]
            t[0] ^= rcon
            rcon = _xtime(rcon)
        w.append([a ^ b for a, b in zip(w[i - 4], t)])
    s = [b ^ k for b, k in zip(block, sum(w[0:4], []))]
    for rnd in range(1, 11):
        s = [SBOX[b] for b in s]
        # ShiftRows (state is column major)
        s = [s[(i + 4 * (i % 4)) % 16] for i in range(16)]
        if rnd != 10:
            out = []
            for c in range(4):
                a = s[4 * c:4 * c + 4]
                t = a[0] ^ a[1] ^ a[2] ^ a[3]
                out += [a[j] ^ t ^ _xtime(a[j] ^ a[(j + 1) % 4]) for j in range(4)]
            s = out
        s = [b ^ k for b, k in zip(s, sum(w[4 * rnd:4 * rnd + 4], []))]
    return bytes(s)


INV_SBOX = [SBOX.index(x) for x in range(256)]


def _expand_key(key):
    w = [list(key[i:i + 4]) for i in range(0, 16, 4)]
    rcon = 1
    for i in range(4, 44):
        t = list(w[i - 1])
        if i % 4 == 0:
            t = t[1:] + t[:1]
            t = [SBOX[b] for b in t]
            t[0] ^= rcon
            rcon = _xtime(rcon)
        w.append([a ^ b for a, b in zip(w[i - 4], t)])
    return [sum(w[4 * r:4 * r + 4], []) for r in range(11)]


def aes128_cbc_decrypt(key, iv, data):
    """AES-128-CBC decryption, with the 'cryptography' package if it is
    installed, otherwise in pure Python (slow, fine for some 100 KB)"""
    try:
        from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
        dec = Cipher(algorithms.AES(key), modes.CBC(iv)).decryptor()
        return dec.update(data) + dec.finalize()
    except ImportError:
        pass
    rk = _expand_key(key)
    mul = {m: [_gmul(x, m) for x in range(256)] for m in (9, 11, 13, 14)}
    out = bytearray()
    prev = iv
    for off in range(0, len(data), 16):
        block = data[off:off + 16]
        s = [b ^ k for b, k in zip(block, rk[10])]
        for rnd in range(9, -1, -1):
            # InvShiftRows (state is column major), InvSubBytes
            s = [INV_SBOX[s[(i - 4 * (i % 4)) % 16]] for i in range(16)]
            s = [b ^ k for b, k in zip(s, rk[rnd])]
            if rnd:
                o = []
                for c in range(4):
                    a = s[4 * c:4 * c + 4]
                    o += [mul[14][a[j]] ^ mul[11][a[(j + 1) % 4]] ^
                          mul[13][a[(j + 2) % 4]] ^ mul[9][a[(j + 3) % 4]] for j in range(4)]
                s = o
        out += bytes(b ^ p for b, p in zip(s, prev))
        prev = block
    return bytes(out)


def crc32(data):
    return binascii.crc32(data) & 0xFFFFFFFF


# --- OTP ------------------------------------------------------------------

def make_otp(donor, rng):
    otp = bytearray(OTP_SIZE)
    for off, size in OTP_COMMON.values():
        otp[off:off + size] = donor[off:off + size]
    for off, size in OTP_RANDOM.values():
        otp[off:off + size] = bytes(rng.getrandbits(8) for _ in range(size))
    struct.pack_into(">I", otp, OTP_SECURITY_LEVEL, 0)
    struct.pack_into(">I", otp, OTP_WII_UNK2, 7)
    return otp


# --- SEEPROM --------------------------------------------------------------

def random_text(rng, pattern):
    """A random string after pattern: A = letter, 9 = digit, else as is"""
    out = ""
    for ch in pattern:
        if ch == "A":
            out += chr(rng.randrange(ord("A"), ord("Z") + 1))
        elif ch == "9":
            out += chr(rng.randrange(ord("0"), ord("9") + 1))
        else:
            out += ch
    return out.encode()


def bcd(value, digits):
    text = "%0*d" % (digits, value)
    return bytes(int(text[i:i + 2], 16) for i in range(0, digits, 2))


def make_seeprom(seeprom_key, region, rng):
    s = bytearray(SEEPROM_SIZE)
    product_area, game_region, ntsc_pal, country, code_id, model = REGIONS[region]

    # The board config, the hardware parameters and the boot1 version
    # describe the emulated hardware (a retail board). The values that
    # identify a single console (board and lot numbers, production
    # timestamp, serial number, keys) are random. Offsets from minute's
    # seeprom_t [R].
    s[0x18:0x20] = struct.pack(">Q", rng.getrandbits(64))   # rng_seed
    s[0x20:0x38] = (bytes.fromhex("70010201") + random_text(rng, "AA9999")
                    + bytes.fromhex("0018009100") + random_text(rng, "A999AA999"))
    # 0x38: bc_crc32 over bc_size..end of bc, 0x3C: bc_size (0x24), bc
    s[0x3C:0x60] = bytes.fromhex(
        "00240004404d4346" "00174e3108000002" "0005000200015521"
        "000000f800030001" "00000000")
    struct.pack_into(">I", s, 0x38, crc32(bytes(s[0x3C:0x3C + 0x24 - 4])))

    # drive/factory/dev/external keys: random (console-unique)
    s[0x80:0x90] = bytes(rng.getrandbits(8) for _ in range(16))
    s[0xB0:0xC0] = bytes(rng.getrandbits(8) for _ in range(16))
    s[0xC0:0xC2] = b"\xff\xff"  # drive_key_status

    s[0x130:0x138] = bytes.fromhex("000000070438020a")
    # sys_prod at 0x140, laid out as on the EUR console (the field order in
    # minute's seeprom_t does not match it: ntsc_pal is a string there)
    serial = "%09d" % rng.randrange(10 ** 8, 10 ** 9)
    sys_prod = struct.pack(">IIII", 4, 0x00010000, product_area, game_region)
    sys_prod += ntsc_pal.ljust(4, b"\0") + country.ljust(3, b"\0") + b"\x18"
    sys_prod += code_id.ljust(8, b"\0") + serial.encode().ljust(16, b"\0")
    sys_prod += model.ljust(16, b"\0")
    s[0x140:0x180] = sys_prod

    # production timestamp (14 bytes: 8 bytes, then YYYYMMDDhhmm as BCD,
    # random) and its crc32
    stamp = (bytes.fromhex("0200") + bytes(rng.getrandbits(8) for _ in range(5)) + b"\0"
             + bcd(rng.randrange(2012, 2017), 4) + bcd(rng.randrange(1, 13), 2)
             + bcd(rng.randrange(1, 29), 2) + bcd(rng.randrange(0, 24), 2)
             + bcd(rng.randrange(0, 60), 2))
    s[0x180:0x18E] = stamp
    struct.pack_into(">I", s, 0x18E, crc32(bytes(s[0x180:0x18E])))
    # AA55 and BB66 markers with the bytes around them, ascii_tag2; the two
    # bytes before BB66 are random
    s[0x192:0x1B0] = (bytes.fromhex("aa550001000a0002000000005450")
                      + bytes(rng.getrandbits(8) for _ in range(2))
                      + bytes.fromhex("bb66002900056d615f6470363134"))
    s[0x1B0:0x1C0] = bytes.fromhex("b08203ff000000000000000000004000")

    # hw_params, boot1_params, boot1_copy_params: 12 bytes + crc32,
    # encrypted with the SEEPROM key
    blocks = [
        (0x1C0, bytes.fromhex("040084000000000000000000")),
        (0x1D0, bytes.fromhex("20b910000000000000000000")),
        (0x1E0, bytes.fromhex("20b910010000000000000000")),
    ]
    for off, data in blocks:
        plain = data + struct.pack(">I", crc32(data))
        s[off:off + 16] = aes128_encrypt_block(seeprom_key, plain)
    return s


# --- media ----------------------------------------------------------------

def make_erased_nand(path):
    chunk = b"\xff" * (1 << 20)
    with open(path, "wb") as f:
        for _ in range(NAND_SIZE // len(chunk)):
            f.write(chunk)


def make_sparse(path, size):
    with open(path, "wb"):
        pass
    if os.name == "nt":
        # truncate() would write the zeros (MSVC _chsize), seteof does not
        subprocess.run(["fsutil", "sparse", "setflag", path], check=True,
                       stdout=subprocess.DEVNULL)
        subprocess.run(["fsutil", "file", "seteof", path, str(size)],
                       check=True, stdout=subprocess.DEVNULL)
    else:
        with open(path, "r+b") as f:
            f.truncate(size)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("outdir")
    ap.add_argument("--donor-otp", required=True)
    ap.add_argument("--mlc-size", choices=sorted(MLC_SIZES), default="32")
    ap.add_argument("--region", choices=sorted(REGIONS), default="eur")
    ap.add_argument("--seed", type=int, default=None)
    args = ap.parse_args()

    names = ["otp.bin", "seeprom.bin", "slc.bin", "slccmpt.bin", "mlc.bin"]
    os.makedirs(args.outdir, exist_ok=True)
    for n in names:
        if os.path.exists(os.path.join(args.outdir, n)):
            sys.exit("%s already exists, not overwriting it" % os.path.join(args.outdir, n))

    donor = open(args.donor_otp, "rb").read()
    if len(donor) != OTP_SIZE:
        sys.exit("donor OTP must be 0x400 bytes")
    rng = random.Random(args.seed) if args.seed is not None else random.SystemRandom()

    otp = make_otp(donor, rng)
    seeprom = make_seeprom(bytes(otp[0xA0:0xB0]), args.region, rng)
    out = lambda n: os.path.join(args.outdir, n)
    open(out("otp.bin"), "wb").write(otp)
    open(out("seeprom.bin"), "wb").write(seeprom)
    make_erased_nand(out("slc.bin"))
    make_erased_nand(out("slccmpt.bin"))
    make_sparse(out("mlc.bin"), MLC_SIZES[args.mlc_size])
    for n in names:
        print("%-12s %d bytes" % (n, os.path.getsize(out(n))))


if __name__ == "__main__":
    main()
