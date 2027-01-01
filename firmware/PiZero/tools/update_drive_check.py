#!/usr/bin/env python3
"""The firmware update drive on the board, on a Mac and with no wiring. It writes the SD card: FILE.uf2 becomes
its kernel.img, twice.

  eject     SYS.ENTER_BOOTLOADER brings up the DSPI-ZERO drive, and ejecting it brings DSPi back
  refusal   a file for an RP2350 is not taken, and FAILED.TXT says why
  update    FILE.uf2 copied as Finder does, and in pieces as DSPi Console writes it. Each time DSPi comes back
            from the card, with its settings as they were

Usage: python3.14 firmware/PiZero/tools/update_drive_check.py FILE.uf2 [--in-drive]
--in-drive starts with the board already showing the drive, and stops after the first update.
"""
import argparse
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time

import dspi_vendor as vc
from uac2_stream_check import find_board

VOLUME = "/Volumes/DSPI-ZERO"
fails = []


def expect(what, ok, detail=""):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}{': ' + str(detail) if detail else ''}", flush=True)
    if not ok:
        fails.append(what)
    return ok


def wait(what, test, seconds):
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        try:
            got = test()
        except Exception:       # a device that is just leaving or coming
            got = None
        if got:
            expect(what, True, f"after {time.monotonic() - t0:.1f} s")
            return got
        time.sleep(0.2)
    expect(what, False, f"not within {seconds} s")
    sys.exit("FAIL")


def read(name):
    with open(os.path.join(VOLUME, name)) as f:
        return f.read()


def drive():
    return wait("the drive is there", lambda: "DSPi-Zero2W" in read("INFO_UF2.TXT"), 25)


def board():
    def answers():
        dev = find_board()
        return dev if dev and vc.get(dev, "SYS.PLATFORM") else None
    return wait("DSPi is back", answers, 30)


def enter():
    dev = find_board()
    try:
        vc.set_(dev, "SYS.ENTER_BOOTLOADER")
    except Exception:       # it may leave before the request ends
        pass
    drive()


def settings(dev):
    return bytes(vc.get(dev, "STORE.DIRECTORY")), bytes(vc.get(dev, "OUTPUT.PIN")), bytes(vc.get(dev, "SYS.DEVICE_NAME"))


def copy(path, piece):
    """In one go, or like Console in pieces. The board may restart under the last of them."""
    try:
        if not piece:
            shutil.copyfile(path, os.path.join(VOLUME, os.path.basename(path)))
            return
        with open(path, "rb") as a, open(os.path.join(VOLUME, os.path.basename(path)), "wb", 0) as b:
            while data := a.read(piece):
                b.write(data)
            os.fsync(b.fileno())
    except OSError as e:
        print(f"       the copy ended with: {e}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--in-drive", action="store_true")
    args = ap.parse_args()
    if args.in_drive:
        print("== an update")
        drive()
        copy(args.file, 0)
        board()
    else:
        dev = find_board()
        if dev is None:
            sys.exit("FAIL: no DSPi Zero")
        before = settings(dev)
        print("== in and out again")
        enter()
        subprocess.run(["diskutil", "eject", VOLUME], capture_output=True)
        board()
        print("== a file for an RP2350")
        enter()
        with tempfile.TemporaryDirectory() as tmp:
            data = bytearray(open(args.file, "rb").read(200 * 512))
            for i in range(0, len(data), 512):
                struct.pack_into("<I", data, i + 28, 0xE48BFF59)
            wrong = os.path.join(tmp, "wrong.uf2")
            open(wrong, "wb").write(data)
            copy(wrong, 0)
        wait("the drive comes back and says why", lambda: "another board" in read("FAILED.TXT"), 30)
        print("== an update, copied whole")
        copy(args.file, 0)
        board()
        print("== an update, in pieces")
        enter()
        copy(args.file, 16384)
        dev = board()
        expect("presets, pins and name are as before", settings(dev) == before)
    print("FAIL: " + "; ".join(fails) if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
