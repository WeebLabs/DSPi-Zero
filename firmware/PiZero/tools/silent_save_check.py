#!/usr/bin/env python3
"""Saves while audio plays. At 48 and 96 kHz a tone plays straight to the Pi (the Mac's default output is not
changed) while a preset and a device setting are saved over and over. DSPi must not mute, no output may run
dry or be composed late, and everything must reach the SD card. An empty preset slot is used and emptied
again. Sound changes not saved in a preset are lost at the end, when the preset from before is loaded.

The 120 saves at each rate fill DSPi's settings log, so that its clean-up, the longest work a save can bring,
falls inside the run.

Usage: python3.14 firmware/PiZero/tools/silent_save_check.py [--saves 60]
"""
import argparse
import struct
import sys
import time

import card_store
import dspi_vendor as vc
from persist_check import directory
from smi_check import smi_stats
from uac2_stream_check import Tone, find_board, read_stats


def longest_gap(dev):
    """The longest time between two passes of the main loop since the last call, in us."""
    return struct.unpack("<14I", bytes(dev.ctrl_transfer(0xC0, 0x45, 1, 0, 56, timeout=1000)))[9]


def snapshot(dev):
    c, p, o = card_store.status(dev), read_stats(dev), smi_stats(dev)
    return dict(mutes=c["mutes"], saves=c["saves"], blocks=c["blocks_written"], failures=c["failures"],
                late=o["late"], dry=p["slot0_underrun_frames"], ring_drops=p["ring_drops"],
                usb_underruns=p["underruns"], frames=p["frames"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--saves", type=int, default=60, help="of each kind, at each rate")
    args = ap.parse_args()
    dev = find_board()
    if dev is None:
        print("FAIL: no DSPi Zero")
        return 1
    s = card_store.status(dev)
    if not s or s["state"] != 1:
        print("FAIL: " + (card_store.describe(s) if s else "this image has no SD card store"))
        return 1
    vc.set_(dev, "STORE.SAVE_NOW")
    time.sleep(1.0)
    used, _, _, active = directory(dev)
    free = next((n for n in range(9, -1, -1) if not used >> n & 1 and n != active), None)
    if free is None:
        print("FAIL: no empty preset slot to use")
        return 1
    name = vc.get(dev, "STORE.PRESET_NAME", free)
    failures = []
    try:
        for rate in 48000, 96000:
            tone = Tone("DSPi Zero", rate=rate, set_device_rate=True)
            try:
                tone.start()
                time.sleep(3.0)
                a = snapshot(dev)
                longest_gap(dev)
                low = 65535
                for i in range(args.saves):
                    vc.set_(dev, "STORE.PRESET_SAVE", b"", free)
                    time.sleep(0.12)
                    vc.set_(dev, "STORE.PRESET_NAME", b"Saving %d" % i, free)
                    vc.set_(dev, "STORE.SAVE_NOW")
                    time.sleep(0.12)
                    low = min(low, read_stats(dev)["peaks"][0])
                time.sleep(0.5)
                gap = longest_gap(dev)
                b = snapshot(dev)
            finally:
                tone.stop()
            d = {k: b[k] - a[k] & 0xFFFFFFFF for k in a}
            s = card_store.status(dev)
            ok = (not any(d[k] for k in ("mutes", "failures", "late", "dry", "ring_drops", "usb_underruns"))
                  and d["saves"] >= args.saves and s["queued"] == 0 and s["state"] == 1 and low > 3000
                  and d["frames"] > rate * 0.24 * args.saves)
            print(f"{'ok  ' if ok else 'FAIL'} {rate} Hz: {2 * args.saves} saves asked for, {d['saves']} on the card "
                  f"({d['blocks']} blocks), mutes {d['mutes']}, output dry {d['dry']} frames, composed late "
                  f"{d['late']}, ring drops {d['ring_drops']}, USB underruns {d['usb_underruns']}, card failures "
                  f"{d['failures']}, lowest input peak {low}, longest main loop pass {gap} us (card {s['step_max_us']} us), longest "
                  f"save {s['save_max_us'] / 1000:.1f} ms", flush=True)
            if not ok:
                failures.append(f"{rate} Hz")
            time.sleep(1.0)
    finally:
        vc.set_(dev, "STORE.PRESET_LOAD", b"", active)
        time.sleep(1.0)
        vc.set_(dev, "STORE.PRESET_DELETE", b"", free)
        vc.set_(dev, "STORE.PRESET_NAME", name, free)
        vc.set_(dev, "STORE.SAVE_NOW")
        time.sleep(1.0)
    back = directory(dev)
    if (back[0], back[3]) != (used, active):
        failures.append("the presets from before are not back")
    print("FAIL: " + "; ".join(failures) if failures else "PASS")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
