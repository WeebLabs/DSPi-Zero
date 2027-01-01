#!/usr/bin/env python3
"""The update drive's disk and its UF2 collector (z4/uf2_drive.c), compiled for this Mac. macOS mounts the disk
as the board makes it and copies files onto it, and the collector gets the sectors that changed.

Usage: python3 firmware/PiZero/tests/uf2_drive_test.py
"""
import ctypes
import os
import random
import shutil
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
sys.dont_write_bytecode = True
import make_uf2  # noqa: E402

SECTORS, MAX = 64000, 8 * 1024 * 1024
IDLE, RECEIVING, COMPLETE, OTHER, BAD = range(5)
fails = 0


class Uf2(ctypes.Structure):
    _fields_ = [("image", ctypes.POINTER(ctypes.c_uint8))] + \
               [(n, ctypes.c_uint32) for n in ("state", "size", "crc", "blocks", "got")] + \
               [("seen", ctypes.c_uint32 * (MAX // 256 // 32))]


def check(what, ok):
    global fails
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    fails += not ok


def main():
    tmp = tempfile.mkdtemp()
    so = os.path.join(tmp, "uf2.so")
    subprocess.run(["cc", "-O2", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined", "-fno-sanitize-recover=all", "-shared",
                    "-o", so, os.path.join(HERE, "..", "z4", "uf2_drive.c")], check=True)
    lib = ctypes.CDLL(so)
    image = (ctypes.c_uint8 * MAX)()
    u = Uf2(image=ctypes.cast(image, ctypes.POINTER(ctypes.c_uint8)))

    def feed(blocks):
        for b in blocks:
            lib.uf2_sector(ctypes.byref(u), b)
        return u.state

    def split(data):
        return [data[i:i + 512] for i in range(0, len(data), 512)]

    def disk(failed=None):
        d = ctypes.create_string_buffer(b"\xAA" * (SECTORS * 512), SECTORS * 512)
        lib.uf2_disk_format(d, b"UF2 Bootloader v1.0\r\n", failed)
        return d.raw

    rng = random.Random(1)
    a, b = rng.randbytes(754721), rng.randbytes(754721)
    fa, fb = split(make_uf2.uf2(a)), split(make_uf2.uf2(b))

    def holds(img):
        return u.state == COMPLETE and u.size == len(img) and bytes(image[:len(img)]) == img

    print("== the collector")
    lib.uf2_reset(ctypes.byref(u))
    feed(fa)
    check("a file in order", holds(a))
    lib.uf2_reset(ctypes.byref(u))
    mixed = fa + fa[:99] + [os.urandom(512) for _ in range(99)]
    rng.shuffle(mixed)
    feed(mixed)
    check("in any order, with repeats and other sectors between", holds(a))
    lib.uf2_reset(ctypes.byref(u))
    check("one block short is not complete", feed(fa[:-1]) == RECEIVING)
    feed(fb)
    check("another build of the same size starts afresh", holds(b))
    feed(fa[:10])
    lib.uf2_reset(ctypes.byref(u))
    rp2350 = bytearray(fa[3])
    struct.pack_into("<I", rp2350, 28, 0xE48BFF59)
    check("an RP2350's file is refused", feed([bytes(rp2350)]) == OTHER)
    feed(fa)
    check("and the right one after it is taken", holds(a))
    for what, at, v in (("address", 12, 0x10000), ("payload size", 16, 476), ("block number", 20, len(fa)), ("count", 24, 7),
                        ("image size", 292, 0xFFFFFFFF), ("tag", 288, 0), ("flags", 8, 0x2000)):
        bad = bytearray(fa[3])
        struct.pack_into("<I", bad, at, v)
        lib.uf2_reset(ctypes.byref(u))
        check(f"a wrong {what} is refused", feed([bytes(bad)]) == BAD)

    if sys.platform == "darwin":
        print("== the disk, as macOS sees it")
        path = os.path.join(tmp, "disk.img")
        for failed in (None, b"why\r\n"):
            before = disk(failed)
            open(path, "wb").write(before)
            r = subprocess.run(["/sbin/fsck_msdos", "-n", path], capture_output=True, text=True)
            check("fsck_msdos finds nothing wrong", r.returncode == 0)
            out = subprocess.run(["hdiutil", "attach", "-nobrowse", "-imagekey", "diskimage-class=CRawDiskImage", path],
                                 capture_output=True, text=True, check=True).stdout.split(None, 1)
            dev, mnt = out[0], out[1].strip().split("\t")[-1].strip()
            try:
                names = sorted(n for n in os.listdir(mnt) if not n.startswith("."))
                check(f"it mounts as {mnt} with {names}", "DSPI-ZERO" in mnt and
                      names == (["FAILED.TXT"] if failed else []) + ["INFO_UF2.TXT"])
                src = os.path.join(tmp, "DSPi-Zero2W-v1.1.7.uf2")
                open(src, "wb").write(b"".join(fa))
                shutil.copy(src, mnt)
            finally:
                subprocess.run(["hdiutil", "detach", dev], capture_output=True, check=True)
            after = open(path, "rb").read()
            lib.uf2_reset(ctypes.byref(u))
            feed(after[i:i + 512] for i in range(0, len(after), 512) if after[i:i + 512] != before[i:i + 512])
            check("a file copied by macOS is found whole", holds(a))
    shutil.rmtree(tmp)
    print("FAIL" if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
