#!/usr/bin/env python3
"""Pin assignment on the Pi (PiZero_GPIO_plan.md, phase 8). Moves each output function to other pins through
DSPi's own pin commands, as DSPi Console sends them, and reads the pins with the toggle probe (bench request
0x4B, which samples GPLEV0), so no wiring is needed: the signal must appear on the new pin and leave the old
one. Pins the Pi cannot drive must be refused. A tone plays straight to the Pi throughout (the Mac's default
output is not changed), and every setting is put back at the end.

Usage: python3.14 firmware/PiZero/tools/pin_assign_check.py [--spare 17 18 19]
The spare pins must be SD lines (GPIO 8-23) that nothing else drives. The second must be the first plus one,
since BCK takes it for LRCLK. The defaults leave GPIO 14 and 15 (the UART) alone.
"""
import argparse
import struct
import sys
import time

import dspi_vendor as vc
from uac2_stream_check import Tone, find_board

OUTPUT_TYPE_I2S = 1
SETTLE = 0.4    # a slot pin change goes through a muted pipeline reset in the main loop


def toggles(dev, gpio, ms=20):
    return struct.unpack("<2I", bytes(dev.ctrl_transfer(0xC0, 0x4B, gpio, ms, 8)))[0]


class Check:
    def __init__(self, dev):
        self.dev, self.failures = dev, []

    def expect(self, what, ok, detail=""):
        print(f"  {'ok  ' if ok else 'FAIL'} {what}{': ' + detail if detail else ''}")
        if not ok:
            self.failures.append(what)

    def set(self, what, name, value, addr=0, want=vc.VC_OK):
        got = vc.try_set(self.dev, name, value, addr)
        self.expect(what + (" refused" if want else ""), got == want, vc.result_name(got))
        return got == vc.VC_OK

    def signal(self, what, on, off):
        """The function's signal on GPIO `on` and none on GPIO `off`."""
        time.sleep(SETTLE)
        a, b = toggles(self.dev, on), toggles(self.dev, off)
        self.expect(f"{what}: GPIO {on} carries it, GPIO {off} does not", a > 0 and b == 0,
                    f"{a} and {b} level changes in 20 ms")


def refusals(c):
    print("== pins the Pi cannot drive")
    bad = vc.VC_ERR_PIN_INVALID
    for pin in (4, 24, 26):
        c.set(f"output slot 1 on GPIO {pin}", "OUTPUT.PIN", pin, want=bad)
    mck_on = vc.get8(c.dev, "CLOCK.MCK_ENABLE")
    vc.set_(c.dev, "CLOCK.MCK_ENABLE", 0)       # while it is on, every move is refused
    for pin in (6, 13):
        c.set(f"MCK on GPIO {pin}", "CLOCK.MCK_PIN", pin, want=bad)
    vc.set_(c.dev, "CLOCK.MCK_ENABLE", mck_on)
    c.set("ADAT out on GPIO 24", "OUTPUT.ADAT_TX_PIN", 24, want=bad)
    c.set("ADAT in on GPIO 21", "INPUT.ADAT_RX_PIN", 21, want=bad)
    c.set("I2S input pair 1 on GPIO 1", "INPUT.I2S_RX_PIN", 1, want=bad)
    c.set("I2S BCK on GPIO 23 (LRCLK 24)", "CLOCK.I2S_BCK_PIN", 23, want=bad)


def outputs(c, spare):
    print("== output slot 1")
    old = vc.get8(c.dev, "OUTPUT.PIN")
    try:
        if c.set(f"output slot 1 to GPIO {spare[0]}", "OUTPUT.PIN", spare[0]):
            c.signal("slot 1 moved", spare[0], old)
    finally:
        vc.set_(c.dev, "OUTPUT.PIN", old)
    c.signal("slot 1 back", old, spare[0])


def clocks(c, spare):
    """DSPi refuses a BCK move while an I2S output uses the pair, so the pin moves first and an I2S slot
    then starts the clocks."""
    print("== I2S BCK and LRCLK")
    types = [vc.get8(c.dev, "OUTPUT.TYPE", s) for s in range(4)]
    if OUTPUT_TYPE_I2S in types:
        print("  skipped: an output is already I2S, and DSPi will not move its clocks")
        return
    slot, old_bck = 3, vc.get8(c.dev, "CLOCK.I2S_BCK_PIN")
    try:
        if c.set(f"BCK to GPIO {spare[0]}", "CLOCK.I2S_BCK_PIN", spare[0]):
            vc.set_(c.dev, "OUTPUT.TYPE", OUTPUT_TYPE_I2S, slot)
            c.signal("BCK moved", spare[0], old_bck)
            c.signal("LRCLK moved", spare[1], old_bck + 1)
            c.set("BCK move while I2S runs", "CLOCK.I2S_BCK_PIN", old_bck, want=vc.VC_ERR_STATE)
    finally:
        vc.set_(c.dev, "OUTPUT.TYPE", types[slot], slot)
        time.sleep(SETTLE)
        vc.set_(c.dev, "CLOCK.I2S_BCK_PIN", old_bck)


def adat(c, spare):
    print("== ADAT out")
    old_en, old_pin = vc.get8(c.dev, "OUTPUT.ADAT_TX_ENABLE"), vc.get8(c.dev, "OUTPUT.ADAT_TX_PIN")
    try:
        c.set("ADAT on", "OUTPUT.ADAT_TX_ENABLE", 1)
        c.signal("ADAT", old_pin, spare[2])
        if c.set(f"ADAT to GPIO {spare[2]}", "OUTPUT.ADAT_TX_PIN", spare[2]):
            c.signal("ADAT moved", spare[2], old_pin)
    finally:
        vc.set_(c.dev, "OUTPUT.ADAT_TX_PIN", old_pin)
        vc.set_(c.dev, "OUTPUT.ADAT_TX_ENABLE", old_en)


def mck(c):
    """DSPi refuses an MCK move while MCK is on, so each move is made with it off."""
    print("== MCK")
    old_en, old_pin = vc.get8(c.dev, "CLOCK.MCK_ENABLE"), vc.get8(c.dev, "CLOCK.MCK_PIN")
    try:
        for pin, other, name in ((5, 4, "GPCLK1"), (4, 5, "GPCLK0")):
            vc.set_(c.dev, "CLOCK.MCK_ENABLE", 0)
            if c.set(f"MCK to GPIO {pin}", "CLOCK.MCK_PIN", pin):
                c.set("MCK on", "CLOCK.MCK_ENABLE", 1)
                c.signal(f"MCK on {name}", pin, other)
    finally:
        vc.set_(c.dev, "CLOCK.MCK_ENABLE", 0)
        vc.set_(c.dev, "CLOCK.MCK_PIN", old_pin)
        vc.set_(c.dev, "CLOCK.MCK_ENABLE", old_en)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--spare", type=int, nargs=3, default=[17, 18, 19])
    args = ap.parse_args()
    s = args.spare
    if not all(8 <= p <= 23 for p in s) or s[1] != s[0] + 1 or len(set(s)) != 3:
        print("FAIL: --spare takes three different SD lines (8-23), the second the first plus one")
        return 1
    dev = find_board()
    if dev is None:
        print("FAIL: no DSPi Zero")
        return 1
    c = Check(dev)
    tone = Tone("DSPi Zero", rate=48000, set_device_rate=True)
    try:
        tone.start()
        time.sleep(2.0)
        refusals(c)
        outputs(c, s)
        clocks(c, s)
        adat(c, s)
        mck(c)
    finally:
        tone.stop()
    if c.failures:
        print("FAIL: " + ", ".join(c.failures))
        return 1
    print("PASS: every function moved to its new pin and left the old one, and invalid pins were refused")
    return 0


if __name__ == "__main__":
    sys.exit(main())
