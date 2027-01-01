#!/usr/bin/env python3
"""Makes the UF2 file that goes onto the Pi's update drive (z4/update_drive.h) from a kernel image.

Usage: python3 firmware/PiZero/tools/make_uf2.py IMAGE.img OUT.uf2
"""
import struct
import sys
import zlib

BASE = 0x8000
FAMILY = 0x5A32D591     # z4/uf2_drive.h
TAG = 0x445350
MAX = 8 * 1024 * 1024
FLAGS = 0x2000 | 0x8000     # a family ID, and extension tags


def uf2(image):
    crc = zlib.crc32(image)
    count = (len(image) + 255) // 256
    tag = struct.pack("<3I", TAG << 8 | 12, len(image), crc)
    out = bytearray()
    for n in range(count):
        data = image[n * 256:n * 256 + 256].ljust(256, b"\0") + tag
        out += struct.pack("<8I", 0x0A324655, 0x9E5D5157, FLAGS, BASE + n * 256, 256, n, count, FAMILY)
        out += data.ljust(476, b"\0") + struct.pack("<I", 0x0AB16F30)
    return bytes(out)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    image = open(sys.argv[1], "rb").read()
    if not 4096 <= len(image) <= MAX:
        sys.exit(f"{sys.argv[1]}: {len(image)} bytes is no kernel image")
    with open(sys.argv[2], "wb") as f:
        f.write(uf2(image))


if __name__ == "__main__":
    main()
