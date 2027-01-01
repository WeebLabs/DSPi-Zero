#!/usr/bin/env python3
"""Saves at DSPi's lowest output latency, 0.67 ms, which only a stream input gets. No wiring: DSPi's I2S input
runs on clocks the Pi makes itself (i2s_input_check.py), at 48 and 96 kHz as the clock master and at 44.1 kHz
on the PCM block as an external master. Each run plays for some seconds without saves, then saves a preset
and a device setting over and over. No output may run dry or be composed late, and DSPi must not mute.

Slot types, input, clock mode and latency are put back, and the empty preset slot it used is emptied again.
Sound changes not saved in a preset are lost at the end, when the preset from before is loaded.

Usage: python3.14 firmware/PiZero/tools/low_latency_save_check.py [--saves 60] [--latency 1]
--latency is DSPi's option number: 1 is 0.67 ms, 2 is 1 ms, 5 is 4 ms.
"""
import argparse
import struct
import sys
import time

import card_store
import dspi_vendor as vc
import i2s_input_check as i2s
from persist_check import directory
from silent_save_check import longest_gap, snapshot
from smi_check import get_type, set_type, smi_stats
from uac2_stream_check import find_board

BAD = ("mutes", "failures", "late", "dry", "ring_drops")


def measure(dev, what, action, seconds):
    longest_gap(dev)
    a, gaps, t0, n = snapshot(dev), [], time.monotonic(), 0
    while time.monotonic() - t0 < seconds:
        action(n)
        n += 1
        time.sleep(0.12)
        gaps.append(longest_gap(dev))
    time.sleep(0.3)
    b = snapshot(dev)
    d = {k: b[k] - a[k] & 0xFFFFFFFF for k in a}
    gaps.sort()
    ok = not any(d[k] for k in BAD)
    print(f"  {'ok  ' if ok else 'FAIL'} {what}: {n} times, {d['saves']} on the card, mutes {d['mutes']}, output dry "
          f"{d['dry']} frames, composed late {d['late']}, ring drops {d['ring_drops']}; main loop pass, longest "
          f"{gaps[-1]} us, median {gaps[len(gaps) // 2]} us", flush=True)
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--saves", type=int, default=60, help="of each kind, in each run")
    ap.add_argument("--latency", type=int, default=1)
    args = ap.parse_args()
    dev = find_board()
    if dev is None:
        print("FAIL: no DSPi Zero")
        return 1
    used, _, _, active = directory(dev)
    free = next((n for n in range(9, -1, -1) if not used >> n & 1 and n != active), None)
    if free is None:
        print("FAIL: no empty preset slot to use")
        return 1
    old = dict(types=[get_type(dev, s) for s in range(4)], source=i2s.get_source(dev), mode=i2s.get_clock_mode(dev),
               channels=i2s.get_channels(dev), rate=i2s.get_rate(dev), enable=i2s.get_i2s_enable(dev),
               latency=vc.get8(dev, "OUTPUT.LATENCY"), name=vc.get(dev, "STORE.PRESET_NAME", free))
    failures = []
    try:
        i2s.set_channels(dev, 8)
        i2s.set_i2s_enable(dev, 1)
        vc.set_(dev, "OUTPUT.LATENCY", args.latency)
        time.sleep(1)
        for role, rate in ("master", 48000), ("master", 96000), ("external", 44100):
            for s in range(4):
                set_type(dev, s, i2s.I2S if role == "external" else i2s.SPDIF)
            if role == "external":
                i2s.bench(dev, shift=12, data=21, ext_bck=18, flags=i2s.PCM_MASTER, check_lines=1, pcm_hz=rate,
                          hz=85 * rate / 4096, rate=rate, tol=200)
                i2s.set_clock_mode(dev, 1)
            else:
                i2s.set_rate(dev, rate)
            i2s.set_source(dev, i2s.SRC_I2S)
            running = i2s.wait_for(lambda: i2s.status(dev)["running"] and (
                role != "external" or i2s.slave_status(dev)["state"] == "locked"), 15, "the input running")
            time.sleep(3)
            raw = vc.get(dev, "OUTPUT.LATENCY_STATUS")
            fill, heard = smi_stats(dev)["frames"], i2s.status(dev)["frames"]
            print(f"I2S input, {role}, {rate} Hz, latency option {raw[1]} in force, status {raw.hex()}")
            ok = running and raw[1] == args.latency
            ok &= measure(dev, "playing", lambda n: None, 4)
            ok &= measure(dev, "preset saves", lambda n: vc.set_(dev, "STORE.PRESET_SAVE", b"", free), args.saves * 0.13)

            def setting(n):
                vc.set_(dev, "STORE.PRESET_NAME", b"Saving %d" % n, free)
                vc.set_(dev, "STORE.SAVE_NOW")
            ok &= measure(dev, "settings saves", setting, args.saves * 0.13)
            out = smi_stats(dev)["frames"] - fill & 0xFFFFFFFF
            taken = i2s.status(dev)["frames"] - heard & 0xFFFFFFFF
            peak = i2s.peaks(dev)[1][0]
            print(f"  {taken} frames in, {out} out, output 1 peak {peak}")
            if taken < rate * 10 or out < rate * 10 or (role == "external" and peak < 100):
                print("  FAIL: the audio did not go through")
                ok = False
            if not ok:
                failures.append(f"{role} {rate} Hz")
            i2s.set_source(dev, i2s.SRC_USB)
            i2s.set_clock_mode(dev, 0)
            i2s.bench(dev)
            time.sleep(1)
    finally:
        i2s.set_source(dev, old["source"])
        i2s.set_clock_mode(dev, old["mode"])
        i2s.bench(dev)
        time.sleep(0.5)
        i2s.set_i2s_enable(dev, old["enable"])
        i2s.set_channels(dev, old["channels"])
        i2s.set_rate(dev, old["rate"])
        for s in range(4):
            set_type(dev, s, old["types"][s])
        vc.set_(dev, "OUTPUT.LATENCY", old["latency"])
        time.sleep(1)
        vc.set_(dev, "STORE.PRESET_LOAD", b"", active)
        time.sleep(1)
        vc.set_(dev, "STORE.PRESET_DELETE", b"", free)
        vc.set_(dev, "STORE.PRESET_NAME", old["name"], free)
        vc.set_(dev, "STORE.SAVE_NOW")
        time.sleep(1)
    print("card: " + card_store.describe(card_store.status(dev)))
    print("FAIL: " + "; ".join(failures) if failures else "PASS")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
