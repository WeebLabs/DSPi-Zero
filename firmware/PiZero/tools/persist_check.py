#!/usr/bin/env python3
"""Settings and presets over a restart from the SD card. Saves a preset with a moved output pin, an I2S slot,
a moved BCK pin and a gain into an empty slot, restarts the board as a power cycle does, and reads them back.
Then it goes back to the preset and start-up choice from before, empties the slot, restarts once more and
checks that too. Sound changes not saved in a preset are lost, as at any restart; device settings are saved first.

Usage: python3.14 firmware/PiZero/tools/persist_check.py [--power]
--power asks you to pull the power for the first restart.
"""
import argparse
import struct
import sys
import time

import card_store
import dspi_vendor as vc
from uac2_stream_check import find_board

NAME = b"Persistence check"
WIRING = [("OUTPUT.PIN", s) for s in range(4)] + [("OUTPUT.TYPE", s) for s in range(4)] + [
    ("OUTPUT.SLOT_COUNT", 0), ("CLOCK.I2S_BCK_PIN", 0), ("CLOCK.MCK_PIN", 0), ("CLOCK.MCK_ENABLE", 0)]


def wiring(dev):
    return {k: vc.get8(dev, *k) for k in WIRING}


def directory(dev):
    return struct.unpack("<H3B", vc.get(dev, "STORE.DIRECTORY"))


def present():
    try:
        return find_board() is not None
    except Exception:           # it left while it was being asked
        return False


def wait_board(gone_first, timeout=60):
    t0 = time.monotonic()
    while gone_first and present():
        if time.monotonic() - t0 > timeout:
            raise SystemExit("FAIL: the board did not restart")
        time.sleep(0.1)
    while time.monotonic() - t0 < timeout:
        try:
            dev = find_board()
            if dev is not None and card_store.status(dev):
                time.sleep(1.0)
                return dev
        except Exception:       # mid-enumeration
            pass
        time.sleep(0.25)
    raise SystemExit("FAIL: the board did not come back")


def restart(dev, by_hand=False):
    t0 = time.monotonic()
    if by_hand:
        print("Pull the power, wait a few seconds and plug it back in.", flush=True)
    else:
        card_store.restart(dev)
    dev = wait_board(True, 180 if by_hand else 60)
    print(f"  back after {time.monotonic() - t0:.1f} s; card: {card_store.describe(card_store.status(dev))}")
    return dev


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--power", action="store_true")
    args = ap.parse_args()
    dev = find_board()
    if dev is None:
        print("FAIL: no DSPi Zero")
        return 1
    s = card_store.status(dev)
    if not s or s["state"] != 1:
        print("FAIL: " + (card_store.describe(s) if s else "this image keeps nothing on the card"))
        return 1
    print("card: " + card_store.describe(s))
    failures = []

    def expect(what, got, want):
        print(f"  {'ok  ' if got == want else 'FAIL'} {what}: {got}" + ("" if got == want else f", expected {want}"))
        if got != want:
            failures.append(what)

    vc.set_(dev, "STORE.SAVE_NOW", b"")
    time.sleep(1.0)
    used, mode, slot0, active = directory(dev)
    startup, before = vc.get(dev, "STORE.STARTUP"), wiring(dev)
    free = next((n for n in range(9, -1, -1) if not used >> n & 1 and n != active), None)
    if free is None:
        print("FAIL: no empty preset slot to use")
        return 1
    print(f"preset {active + 1} active, presets saved {used:#05x}; using empty slot {free + 1}")
    gain = vc.get(dev, "ROUTE.OUTPUT_GAIN", 0)
    try:
        vc.set_(dev, "OUTPUT.SLOT_COUNT", 4)
        time.sleep(0.5)
        vc.set_(dev, "OUTPUT.PIN", 17, 1)
        time.sleep(0.5)
        vc.set_(dev, "CLOCK.I2S_BCK_PIN", 18)
        time.sleep(0.5)
        vc.set_(dev, "OUTPUT.TYPE", 1, 2)
        vc.set_(dev, "ROUTE.OUTPUT_GAIN", struct.pack("<f", -3.0), 0)
        vc.set_(dev, "STORE.PRESET_NAME", NAME, free)
        time.sleep(0.5)
        vc.set_(dev, "STORE.PRESET_SAVE", b"", free)
        time.sleep(1.0)
        vc.set_(dev, "STORE.STARTUP", bytes([1, 0]))    # start with the last one used
        vc.set_(dev, "STORE.SAVE_NOW", b"")
        time.sleep(1.0)
        changed = wiring(dev)
        print("restart with the preset saved:")
        dev = restart(dev, args.power)
        expect("active preset", directory(dev)[3] + 1, free + 1)
        expect("its name", vc.get(dev, "STORE.PRESET_NAME", free).rstrip(b"\0"), NAME)
        expect("its gain", round(struct.unpack("<f", vc.get(dev, "ROUTE.OUTPUT_GAIN", 0))[0], 3), -3.0)
        now = wiring(dev)
        for k in WIRING:
            expect(f"{k[0]}[{k[1]}]", now[k], changed[k])
    finally:
        # Types before pins: BCK moves only while no slot is I2S.
        for s in range(4):
            vc.try_set(dev, "OUTPUT.TYPE", 0, s)
            time.sleep(0.4)
        for k in ("OUTPUT.PIN", 1), ("CLOCK.I2S_BCK_PIN", 0):
            vc.set_(dev, k[0], before[k], k[1])
            time.sleep(0.5)
        for s in range(4):
            vc.set_(dev, "OUTPUT.TYPE", before[("OUTPUT.TYPE", s)], s)
            time.sleep(0.4)
        vc.set_(dev, "OUTPUT.SLOT_COUNT", before[("OUTPUT.SLOT_COUNT", 0)])
        time.sleep(0.5)
        vc.set_(dev, "STORE.PRESET_LOAD", b"", active)
        time.sleep(1.0)
        vc.set_(dev, "ROUTE.OUTPUT_GAIN", gain, 0)
        vc.set_(dev, "STORE.PRESET_DELETE", b"", free)
        vc.set_(dev, "STORE.STARTUP", startup)
        time.sleep(0.5)
        vc.set_(dev, "STORE.SAVE_NOW", b"")
        time.sleep(1.0)
    print("restart with everything put back:")
    dev = restart(dev)
    expect("active preset", directory(dev)[3] + 1, active + 1)
    expect("presets saved", directory(dev)[0], used)
    expect("wiring", wiring(dev) == before, True)
    s = card_store.status(dev)
    expect("failed writes", s["failures"], 0)
    print("FAIL: " + "; ".join(failures) if failures else "PASS")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
