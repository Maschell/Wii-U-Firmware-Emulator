#!/usr/bin/env python3
"""Writes a FAT32 SD card image without any external tool.

The image has an MBR with one FAT32 (LBA) partition that starts at 1 MiB,
as SD cards are formatted. Optionally a boot1 image is put in front of the
partition, where boot0 looks for it when the RTC lost its power (sector 0
and the sectors after it): its first 446 bytes
go into sector 0 before the partition table, the rest from sector 1 on.

Names that are not upper case 8.3 names get long file name entries, like
mtools and Windows write them. All files are stored in one run of clusters.
The data is written as it is read, so large title folders need no memory.

Library use:
    tree = {"minute.img": "/path/fw.img", "wafel_install": "/path/dir",
            "BOOT1_SLC.IMG": b"...bytes..."}
    write_image("sd.img", tree, boot1="/path/boot1.img")

Command line:
    fat32_image.py <image> [--boot1 <boot1.img>] [--size-mib N] sd_path=local_path...
"""

import argparse
import os
import struct
import subprocess
import sys

SECTOR = 512
PART_START = 2048            # sectors, 1 MiB
RESERVED = 32
FATS = 2
MIN_CLUSTERS = 65525         # fewer clusters would make it FAT16
FIXED_DATE = (2024 - 1980) << 9 | 1 << 5 | 1
FIXED_TIME = 12 << 11

ATTR_DIR = 0x10
ATTR_ARCHIVE = 0x20
ATTR_LFN = 0x0F


class Node:
    def __init__(self, name, source=None):
        self.name = name
        self.source = source      # path, bytes, or None for a directory
        self.children = {}
        self.cluster = 0
        self.clusters = 0

    @property
    def is_dir(self):
        return self.source is None

    def size(self):
        if isinstance(self.source, (bytes, bytearray)):
            return len(self.source)
        return os.path.getsize(self.source)


def build_tree(entries):
    """entries: {sd path: local file, local directory or bytes}"""
    root = Node("")
    for sd_path, source in entries.items():
        parts = [p for p in sd_path.replace("\\", "/").split("/") if p]
        node = root
        for part in parts[:-1]:
            node = node.children.setdefault(part.lower(), Node(part))
            if not node.is_dir:
                sys.exit("%s is a file and a directory" % sd_path)
        add(node, parts[-1], source)
    return root


def add(parent, name, source):
    if isinstance(source, str) and os.path.isdir(source):
        node = parent.children.setdefault(name.lower(), Node(name))
        for child in sorted(os.listdir(source)):
            add(node, child, os.path.join(source, child))
    else:
        if isinstance(source, str) and not os.path.isfile(source):
            sys.exit("missing file: %s" % source)
        if name.lower() in parent.children:
            sys.exit("duplicate name: %s" % name)
        parent.children[name.lower()] = Node(name, source)


# --- directory entries ---------------------------------------------------

VALID_83 = set("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789$%'-_@~`!(){}^#&")


def is_83(name):
    base, dot, ext = name.partition(".")
    return (0 < len(base) <= 8 and len(ext) <= 3 and "." not in ext
            and (ext or not dot) and all(c in VALID_83 for c in base + ext))


def short_alias(name, used):
    base, _, ext = name.rpartition(".") if "." in name[1:] else (name, "", "")
    clean = lambda s: "".join(c for c in s.upper() if c in VALID_83)
    base, ext = clean(base) or "X", clean(ext)[:3]
    for n in range(1, 1000000):
        tail = "~%d" % n
        alias = (base[:8 - len(tail)] + tail).ljust(8) + ext.ljust(3)
        if alias not in used:
            return alias
    sys.exit("no short name left for %s" % name)


def lfn_checksum(short):
    s = 0
    for c in short.encode("ascii"):
        s = (((s & 1) << 7) + (s >> 1) + c) & 0xFF
    return s


def dir_entries(name, attr, cluster, size, used):
    """The entries (LFN entries, then the short entry) of one name.

    A name that is an 8.3 name apart from case gets that name as short
    name, so that FAT drivers without long names find it (minute's boot1
    looks for MINUTE.IMG). If each part is all lower or all upper case,
    the NT case flags keep the case and no long name is needed, as
    Windows does it. Other names get a long name and a ~N short name."""
    upper = name.upper()
    base, _, ext = name.partition(".")
    case = 0
    if is_83(upper) and _short(upper) not in used:
        short = _short(upper)
        if base in (base.lower(), base.upper()) and ext in (ext.lower(), ext.upper()):
            case = (0x08 if base != base.upper() else 0) | (0x10 if ext != ext.upper() else 0)
            lfn_needed = False
        else:
            lfn_needed = True
    else:
        short = short_alias(name, used)
        lfn_needed = True
    lfn = []
    if lfn_needed:
        chars = name.encode("utf-16-le")
        chars += b"\0\0" if len(chars) % 26 else b""
        chars = chars.ljust((len(chars) + 25) // 26 * 26, b"\xff")
        parts = [chars[i:i + 26] for i in range(0, len(chars), 26)]
        checksum = lfn_checksum(short)
        for i, p in enumerate(parts):
            order = i + 1 | (0x40 if i == len(parts) - 1 else 0)
            lfn.append(struct.pack("<B10sBBB12sH4s", order, p[:10], ATTR_LFN, 0,
                                   checksum, p[10:22], 0, p[22:26]))
        lfn.reverse()
    used.add(short)
    entry = struct.pack("<11sBBBHHHHHHHI", short.encode("ascii"), attr, case, 0,
                        FIXED_TIME, FIXED_DATE, FIXED_DATE, cluster >> 16,
                        FIXED_TIME, FIXED_DATE, cluster & 0xFFFF, size)
    return lfn + [entry]


def _short(name83):
    base, _, ext = name83.partition(".")
    return base.ljust(8) + ext.ljust(3)


def dot_entry(name, cluster):
    return struct.pack("<11sBBBHHHHHHHI", name.ljust(11).encode(), ATTR_DIR, 0, 0,
                       FIXED_TIME, FIXED_DATE, FIXED_DATE, cluster >> 16,
                       FIXED_TIME, FIXED_DATE, cluster & 0xFFFF, 0)


def dir_entry_count(node, is_root):
    count = 0 if is_root else 2
    used = set()
    for child in node.children.values():
        count += len(dir_entries(child.name, 0, 0, 0, used))
    return count + 1  # end marker


# --- layout ---------------------------------------------------------------

def walk(node):
    yield node
    for child in node.children.values():
        yield from walk(child)


def layout(root, cluster_size):
    """Gives every node its first cluster; returns the clusters used"""
    next_cluster = 2
    for node in walk(root):
        if node.is_dir:
            size = dir_entry_count(node, node is root) * 32
        else:
            size = node.size()
        node.clusters = (size + cluster_size - 1) // cluster_size
        if node.is_dir:
            node.clusters = max(node.clusters, 1)
        if node.clusters:
            node.cluster = next_cluster
            next_cluster += node.clusters
    return next_cluster - 2


def geometry(total_sectors, spc):
    """(fat sectors, clusters) of a partition of total_sectors"""
    fat = 1
    while True:
        clusters = (total_sectors - RESERVED - FATS * fat) // spc
        need = ((clusters + 2) * 4 + SECTOR - 1) // SECTOR
        if need <= fat:
            return fat, clusters
        fat = need


def choose_size(root, size_mib, spc):
    used = layout(root, spc * SECTOR)
    if size_mib:
        return size_mib
    # The content, 64 MiB free space, at least the FAT32 minimum
    data = used * spc * SECTOR
    size_mib = max(512, (data >> 20) + 64)
    while True:
        part = (size_mib << 11) - PART_START
        fat, clusters = geometry(part, spc)
        if clusters >= MIN_CLUSTERS and clusters >= used + 1024:
            return size_mib
        size_mib += 64


# --- writing ----------------------------------------------------------------

def create_file(path, size):
    with open(path, "wb"):
        pass
    if os.name == "nt":
        # Without the sparse flag Windows writes all the zeros
        subprocess.run(["fsutil", "sparse", "setflag", path], check=True,
                       stdout=subprocess.DEVNULL)
        subprocess.run(["fsutil", "file", "seteof", path, str(size)], check=True,
                       stdout=subprocess.DEVNULL)
    else:
        with open(path, "r+b") as f:
            f.truncate(size)


def write_image(path, entries, boot1=None, size_mib=0, label="WIIU"):
    if os.path.exists(path):
        sys.exit("%s already exists, not overwriting it" % path)
    spc = 8                                   # 4 KiB clusters
    cluster_size = spc * SECTOR
    root = build_tree(entries)
    size_mib = choose_size(root, size_mib, spc)
    used = layout(root, cluster_size)
    part_sectors = (size_mib << 11) - PART_START
    fat_sectors, clusters = geometry(part_sectors, spc)
    if clusters < MIN_CLUSTERS or used > clusters:
        sys.exit("%d MiB are too small for the files" % size_mib)

    part = PART_START * SECTOR
    data_start = part + (RESERVED + FATS * fat_sectors) * SECTOR
    cluster_offset = lambda c: data_start + (c - 2) * cluster_size

    create_file(path, size_mib << 20)
    with open(path, "r+b") as f:
        # boot1 in front of the partition, then the MBR
        mbr = bytearray(SECTOR)
        if boot1:
            data = open(boot1, "rb").read()
            if len(data) > part:
                sys.exit("%s does not fit in front of the partition" % boot1)
            mbr[:446] = data[:446]
            f.seek(SECTOR)
            f.write(data[SECTOR:])
        mbr[446:462] = struct.pack("<B3sB3sII", 0, b"\xfe\xff\xff", 0x0C,
                                   b"\xfe\xff\xff", PART_START, part_sectors)
        mbr[510:512] = b"\x55\xaa"
        f.seek(0)
        f.write(mbr)

        # Boot sector, FS info, and their backups at sector 6
        bs = bytearray(SECTOR)
        bs[0:3] = b"\xeb\x58\x90"
        bs[3:11] = b"MSWIN4.1"
        struct.pack_into("<HBHBHHBHHHII", bs, 11, SECTOR, spc, RESERVED, FATS, 0, 0,
                         0xF8, 0, 63, 255, PART_START, part_sectors)
        struct.pack_into("<IHHIHH", bs, 36, fat_sectors, 0, 0, root.cluster, 1, 6)
        struct.pack_into("<BBBI11s8s", bs, 64, 0x80, 0, 0x29, 0x57495555,
                         label.ljust(11).encode(), b"FAT32   ")
        bs[510:512] = b"\x55\xaa"
        info = bytearray(SECTOR)
        struct.pack_into("<I", info, 0, 0x41615252)
        struct.pack_into("<III", info, 484, 0x61417272, clusters - used, used + 2)
        struct.pack_into("<I", info, 508, 0xAA550000)
        for base in (0, 6):
            f.seek(part + base * SECTOR)
            f.write(bs + info)

        # FAT: every node is one chain of consecutive clusters
        fat = [0] * (clusters + 2)
        fat[0] = 0x0FFFFFF8
        fat[1] = 0x0FFFFFFF
        for node in walk(root):
            for i in range(node.clusters):
                c = node.cluster + i
                fat[c] = c + 1 if i + 1 < node.clusters else 0x0FFFFFFF
        fat_bytes = struct.pack("<%dI" % len(fat), *fat)
        for i in range(FATS):
            f.seek(part + (RESERVED + i * fat_sectors) * SECTOR)
            f.write(fat_bytes)

        # Directories and files
        for node in walk(root):
            f.seek(cluster_offset(node.cluster) if node.clusters else 0)
            if node.is_dir:
                entries = []
                if node is not root:
                    entries.append(dot_entry(".", node.cluster))
                    entries.append(dot_entry("..", node.parent_cluster))
                used_names = set()
                for child in node.children.values():
                    child.parent_cluster = 0 if node is root else node.cluster
                    attr = ATTR_DIR if child.is_dir else ATTR_ARCHIVE
                    size = 0 if child.is_dir else child.size()
                    entries += dir_entries(child.name, attr, child.cluster, size, used_names)
                f.write(b"".join(entries))
            elif node.clusters:
                if isinstance(node.source, (bytes, bytearray)):
                    f.write(node.source)
                else:
                    with open(node.source, "rb") as src:
                        while True:
                            chunk = src.read(1 << 22)
                            if not chunk:
                                break
                            f.write(chunk)
    return size_mib


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("image")
    ap.add_argument("--boot1")
    ap.add_argument("--size-mib", type=int, default=0)
    ap.add_argument("files", nargs="+", metavar="sd_path=local_path")
    args = ap.parse_args()
    entries = {}
    for arg in args.files:
        dest, _, src = arg.partition("=")
        entries[dest] = src
    size = write_image(args.image, entries, args.boot1, args.size_mib)
    print("%s: %d MiB" % (args.image, size))


if __name__ == "__main__":
    main()
