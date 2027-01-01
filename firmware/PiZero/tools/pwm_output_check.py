#!/usr/bin/env python3
"""DSPi's PWM output slot on the Pi, with no wiring. Slot 1 becomes a PWM output on GPIO 18 and 19 and the
bench (request 0x56) reads the pins back while tones play straight to the Pi:

  pins      both are high half the time in silence, and each follows its own channel, also swapped
  in step   one marked frame goes low on the PWM pins and on slot 2's S/PDIF pin: how far apart they end, after
            several restarts and at each rate
  audio     no dry or late frames, and a stop leaves the pins low
  CPU       what the slot costs, playing and in silence

Nothing may be connected to GPIO 18 and 19. Slot 1's type and pins are put back at the end.

Usage: python3.14 firmware/PiZero/tools/pwm_output_check.py [--rates 48000,44100,96000]
"""
import argparse
import math
import statistics
import struct
import sys
import time

import dspi_vendor as vc
from smi_check import smi_stats
from uac2_stream_check import Tone, find_board

PWM = 2
LEFT, RIGHT = 18, 19
FIELDS = ("dma", "starts", "start_words", "retries", "failed", "sta", "running", "pins", "pulses", "underruns", "late", "cycles",
          "captures", "samples", "high_l", "high_r")
NOT_SEEN = -2**31


def status(dev):
    raw = bytes(dev.ctrl_transfer(0xC0, 0x56, 0, 0, 76, timeout=1000))
    s = dict(zip(FIELDS, struct.unpack_from("<16I", raw)))
    s["rise"] = struct.unpack_from("<2i", raw, 64)
    s["gap_ns"] = struct.unpack_from("<I", raw, 72)[0]
    return s


def capture(dev, pin):
    n = status(dev)["captures"]
    dev.ctrl_transfer(0x40, 0x56, pin, 0, None, timeout=1000)
    for _ in range(100):
        time.sleep(0.003)
        s = status(dev)
        if s["captures"] != n:
            return s
    raise SystemExit("FAIL: no capture")


class Check:
    def __init__(self, dev):
        self.dev, self.failures = dev, []

    def expect(self, what, ok, detail=""):
        print(f"  {'ok  ' if ok else 'FAIL'} {what}{': ' + detail if detail else ''}", flush=True)
        if not ok:
            self.failures.append(what)

    def set(self, name, value, addr=0):
        got = vc.try_set(self.dev, name, value, addr)
        self.expect(f"{name}[{addr}] = {value}", got == 0, vc.result_name(got))

    def wait(self, want, seconds=2.0):
        """Until slot 1's status has `want` in its low three bits and DSPi's RUN mode."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            s = status(self.dev)
            if s["running"] & 7 == want and (not want or s["running"] >> 8 == 1):
                return s
            time.sleep(0.02)
        return status(self.dev)


class Sides(Tone):
    """A 20 Hz tone on one side at -6 dBFS, and silence on the other."""

    def __init__(self, name, rate, side):
        super().__init__(name, rate=rate, set_device_rate=True)
        one = bytearray()
        for i in range(rate):
            v = int(16384 * math.sin(2 * math.pi * 20 * i / rate))
            one += struct.pack("<hh", *((v, 0) if side == 0 else (0, v)))
        self.buf = bytes(one)


def duties(dev, pin, n=40):
    got = [capture(dev, pin) for _ in range(n)]
    return [[100 * s[k] / s["samples"] for s in got if s["samples"] > 500] for k in ("high_l", "high_r")]


def sides(c, ref, what):
    for side, name in enumerate(("left", "right")):
        tone = Sides("DSPi Zero", 48000, side)
        tone.start()
        try:
            time.sleep(1.2)
            d = duties(c.dev, ref)
        finally:
            tone.stop()
        swing = [max(x) - min(x) for x in d]
        c.expect(f"{what}: the {name} channel moves only its own pin", swing[side] > 3 and swing[1 - side] < swing[side] / 3,
                 f"duty swings {swing[0]:.1f}% left, {swing[1]:.1f}% right")
        time.sleep(0.3)


def in_step(c, ref, rate):
    """The marked frame's end on each PWM pin against slot 2's, over restarts of the outputs."""
    medians = []
    pulses = status(c.dev)["pulses"]
    for restart in range(4):
        if restart:     # a level change and back costs no restart, but moving a pin does
            vc.set_(c.dev, "OUTPUT.PIN", 12 if restart % 2 else LEFT)
            time.sleep(0.6)
        c.wait(7)
        rises = [s["rise"] for s in (capture(c.dev, ref) for _ in range(12))]
        rises = [r for r in rises if NOT_SEEN not in r]
        if len(rises) < 6:
            c.expect(f"{rate} Hz: the marked frame is seen", False, f"{len(rises)} of 12")
            return
        medians.append([statistics.median(r[i] for r in rises) for i in (0, 1)])
    if vc.get8(c.dev, "OUTPUT.PIN") != LEFT:
        vc.set_(c.dev, "OUTPUT.PIN", LEFT)
        time.sleep(0.6)
    frame = 1e9 / rate
    flat = [v for m in medians for v in m]
    c.expect(f"{rate} Hz: in step with S/PDIF to a tenth of a frame, every time", max(abs(v) for v in flat) < frame / 10,
             f"{pulses} pulses a frame, PWM after S/PDIF by " + ", ".join(f"{v / 1000:+.2f}" for v in flat) +
             f" us; a frame is {frame / 1000:.1f} us")


def cost(c, rate, what):
    a, a0 = smi_stats(c.dev), status(c.dev)
    time.sleep(2)
    b, b0 = smi_stats(c.dev), status(c.dev)
    frames = (b["composed"] - a["composed"]) % 2**32
    cycles = ((b0["cycles"] - a0["cycles"]) % 2**32) / frames
    print(f"  {what} at {rate} Hz: {cycles:.0f} cycles a frame, {cycles * rate / 1e7:.2f}% of a 1 GHz core")
    dry, late = b0["underruns"] - a0["underruns"], b0["late"] - a0["late"]
    if what == "silence":       # nothing comes from the Mac, so every frame counts as dry, as in the other slots
        dry = 0
    c.expect(f"{what} at {rate} Hz: nothing dry or late", dry == 0 and late == 0 and a["late"] == b["late"] and
             not b0["sta"] & 0x10C, f"{dry} dry frames, {late} late writes, composer late {b['late'] - a['late']}, "
             f"PWM STA {b0['sta']:#x}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rates", default="48000,44100,96000")
    args = ap.parse_args()
    dev = find_board()
    if dev is None:
        print("FAIL: no DSPi Zero")
        return 1
    c = Check(dev)
    old_type, old_pin = vc.get8(dev, "OUTPUT.TYPE"), vc.get8(dev, "OUTPUT.PIN")
    old_r, ref = vc.get8(dev, "OUTPUT.PIN_R"), vc.get8(dev, "OUTPUT.PIN", 1)
    if old_type == PWM:
        print("FAIL: slot 1 is a PWM output already; make it S/PDIF first")
        return 1
    if vc.get8(dev, "OUTPUT.TYPE", 1) != 0:
        print("FAIL: slot 2 must be S/PDIF, to time the PWM against")
        return 1
    tone = None
    try:
        print("== slot 1 becomes a PWM output")
        c.set("OUTPUT.PIN", LEFT)
        time.sleep(0.5)
        c.set("OUTPUT.TYPE", PWM)
        s = c.wait(7)
        c.expect("it runs in step with the SMI", s["running"] & 7 == 7 and s["running"] >> 8 == 1, f"{s['running']:#x}, DMA "
                 f"channel {s['dma']}, started {s['start_words']} words late, {s['retries']} register writes repeated, last failure {s['failed']:#x}")
        c.expect("DSPi refuses a second", vc.try_set(dev, "OUTPUT.TYPE", PWM, 1) != 0)
        d = duties(dev, ref, 10)
        mean = [statistics.mean(x) for x in d]
        c.expect("in silence both pins are high half the time", all(abs(m - 50) < 2 for m in mean),
                 f"{mean[0]:.1f}% and {mean[1]:.1f}%")
        print("== the channels on the pins")
        sides(c, ref, "18 and 19")
        c.set("OUTPUT.PIN", RIGHT)
        time.sleep(0.6)
        c.wait(7)
        sides(c, ref, "left on 19")
        c.set("OUTPUT.PIN", LEFT)
        time.sleep(0.6)
        for rate in (int(r) for r in args.rates.split(",")):
            print(f"== {rate} Hz")
            tone = Tone("DSPi Zero", rate=rate, set_device_rate=True, hz=997)
            tone.start()
            time.sleep(1.5)
            c.wait(7)
            cost(c, rate, "playing")
            in_step(c, ref, rate)
            tone.stop()
            tone = None
            time.sleep(0.3)
        cost(c, rate, "silence")
        print("== and back")
        c.set("OUTPUT.TYPE", old_type)
        time.sleep(0.8)
        c.expect("the block is free", status(dev)["running"] == 0)
    finally:
        if tone:
            tone.stop()
        if vc.get8(dev, "OUTPUT.TYPE") != old_type:
            vc.set_(dev, "OUTPUT.TYPE", old_type)
            time.sleep(0.8)
        vc.set_(dev, "OUTPUT.PIN", old_pin)
        time.sleep(0.3)
        if vc.get8(dev, "OUTPUT.PIN_R") != old_r:
            vc.try_set(dev, "OUTPUT.PIN_R", old_r)
    print("FAIL: " + "; ".join(c.failures) if c.failures else "PASS")
    return 1 if c.failures else 0


if __name__ == "__main__":
    sys.exit(main())
