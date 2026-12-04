#!/usr/bin/env python3
"""Builds the wafel_install folder of wafel_recovery_setup from titles as
they come from the NUS (title.tmd, title.tik, <ID>.app, <ID>.h3).

wafel_recovery_setup also wants a title.cert per title: on a blank SLC
there is no cert.sys, it is restored from the title.cert of a package. The
NUS has no title.cert, but the TMD and the ticket carry the certificate
chains (CP0000000b, XS0000000c, CA00000003) behind their signed data.
title.cert is the three certificates in the order CA, CP, XS.

Usage:
    make_wafel_install.py <out_dir> <title_dir>...

<title_dir> is a folder with title.tmd and title.tik, as NUS downloaders
save them. Each title is copied to
<out_dir>/<TID>/.
"""

import os
import shutil
import struct
import sys

# Signature types: length of the signature
SIG_LENGTHS = {0x10000: 0x200, 0x10001: 0x100, 0x10002: 0x3C,
               0x10003: 0x200, 0x10004: 0x100, 0x10005: 0x3C}
# Public key types: length of the key data
KEY_LENGTHS = {0: 0x200 + 4 + 0x34, 1: 0x100 + 4 + 0x34, 2: 0x3C + 0x3C}


def signed_size(sig_type):
    """Size of the signature block (type, signature, padding to 0x40)"""
    size = 4 + SIG_LENGTHS[sig_type]
    return (size + 0x3F) & ~0x3F


def parse_cert(data, offset):
    """Returns (name, issuer, size) of the certificate at offset, or None"""
    if offset + 4 > len(data):
        return None
    sig_type = struct.unpack_from(">I", data, offset)[0]
    if sig_type not in SIG_LENGTHS:
        return None
    body = offset + signed_size(sig_type)
    if body + 0x88 > len(data):
        return None
    issuer = data[body:body + 0x40].split(b"\0")[0]
    key_type = struct.unpack_from(">I", data, body + 0x40)[0]
    name = data[body + 0x44:body + 0x84].split(b"\0")[0]
    if key_type not in KEY_LENGTHS or not name or not issuer.startswith(b"Root"):
        return None
    if not all(32 < c < 127 for c in name + issuer):
        return None
    size = 0x88 + KEY_LENGTHS[key_type]
    size = (size + 0x3F) & ~0x3F
    end = body + size
    if end > len(data):
        return None
    return name.decode(), issuer.decode(), end - offset


def cert_chain(data, start):
    """All certificates from 'start' on, as {name: bytes}"""
    certs = {}
    offset = start
    while True:
        cert = parse_cert(data, offset)
        if cert is None:
            break
        name, _, size = cert
        certs[name] = data[offset:offset + size]
        offset += size
    return certs


def tmd_end(tmd):
    sig_type = struct.unpack_from(">I", tmd, 0)[0]
    header = signed_size(sig_type)
    count = struct.unpack_from(">H", tmd, header + 0x9E)[0]
    return header + 0xC4 + 0x24 * 64 + 0x30 * count


def find_chain(data, start):
    """The certificate chain behind the signed data, searched from start"""
    for offset in range(start, len(data) - 4, 4):
        certs = cert_chain(data, offset)
        if certs:
            return certs
    return {}


def title_id(tmd):
    sig_type = struct.unpack_from(">I", tmd, 0)[0]
    return "%016x" % struct.unpack_from(">Q", tmd, signed_size(sig_type) + 0x4C)[0]


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    out = sys.argv[1]
    for folder in sys.argv[2:]:
        with open(os.path.join(folder, "title.tmd"), "rb") as f:
            tmd = f.read()
        with open(os.path.join(folder, "title.tik"), "rb") as f:
            tik = f.read()

        certs = cert_chain(tmd, tmd_end(tmd))
        certs.update(find_chain(tik, signed_size(struct.unpack_from(">I", tik, 0)[0])))
        missing = [n for n in ("CA00000003", "CP0000000b", "XS0000000c") if n not in certs]
        if missing:
            print("%s: certificates missing: %s" % (folder, ", ".join(missing)))
            return 1

        tid = title_id(tmd)
        dest = os.path.join(out, tid)
        os.makedirs(dest, exist_ok=True)
        for name in os.listdir(folder):
            if name in ("title.tmd", "title.tik") or name.endswith((".app", ".h3")):
                shutil.copyfile(os.path.join(folder, name), os.path.join(dest, name))
        with open(os.path.join(dest, "title.cert"), "wb") as f:
            f.write(certs["CA00000003"] + certs["CP0000000b"] + certs["XS0000000c"])
        print("%s: %s" % (tid, dest))
    return 0


if __name__ == "__main__":
    sys.exit(main())
