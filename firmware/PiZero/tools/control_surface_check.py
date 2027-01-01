#!/usr/bin/env python3
"""DSPi's control surfaces on the Pi's pins, with no wiring. The bench (request 0x54) moves an unconnected
pin with its own pull resistor, as a button, an encoder or an IR receiver would move it, while a tone plays:

  button    GPIO 17: a press toggles loudness, a long press fires a macro that mutes, a second one unmutes
  switch    GPIO 27: crossfeed follows it
  encoder   GPIO 5 and 6: master volume moves 1 dB a detent, both ways
  LED       GPIO 26: lit while loudness is on, read back from the pin
  IR        GPIO 21: a NEC frame is learned, then toggles loudness, held or not
  dimmed    GPIO 18 and 19 on the PWM block at 20.35 kHz, GPIO 26 and 27 on the timer at 2.34 kHz: how long
            each is high, from many readings of the pin
  display   GPIO 2 and 3: with none connected DSPi must report it missing; with --display MODEL it must come up

Nothing may be connected to those pins, except a display with --display (DSPi's model number: 1 and 2 LCD
16x2 and 20x4, 3-5 character OLED, 6 and 7 SSD1306 128x64 and 128x32, 8 SH1106). The slots it uses and every
setting are put back at the end.

Usage: python3.14 firmware/PiZero/tools/control_surface_check.py [--display 6 [--address 0x3C]] [--load]
--load also measures what 16 controls, and dimming 1 to 8 pins on the timer, cost the CPU.
"""
import argparse
import struct
import sys
import time

import dspi_vendor as vc
from cpu_check import meter
from smi_check import smi_stats
from pll_check import measure
from uac2_stream_check import Tone, find_board

BUTTON, SWITCH, ENCODER, LED, IR, DISPLAY, AUX_PWM = 1, 2, 4, 5, 7, 8, 10
MASTER_VOLUME, USER_MUTE, LOUDNESS, CROSSFEED, MACRO = 1, 2, 3, 4, 52
STEP, TOGGLE, SET, FOLLOW, EQUALS = 1, 4, 5, 6, 8
LONG = 1
PIN = dict(button=17, switch=27, a=5, b=6, led=26, ir=21)
NONE = 0xFF


def binding(kind, noun=0, action=0, pins=(NONE, NONE), event=0, index=0, value=0, step=0):
    return struct.pack("<4B2BH4B4h2H", kind, noun, action, 0, *pins, 0, event, index, 0, 0, value, step, 0, 0, 0, 0)


EMPTY = binding(0)


class Check:
    def __init__(self, dev):
        self.dev, self.failures = dev, []

    def expect(self, what, ok, detail=""):
        print(f"  {'ok  ' if ok else 'FAIL'} {what}{': ' + detail if detail else ''}", flush=True)
        if not ok:
            self.failures.append(what)

    def bind(self, slot, b):
        got = vc.try_set(self.dev, "CS.BINDING", b, slot)
        time.sleep(0.05)
        last, last_slot = vc.get(self.dev, "CS.STATUS")[:2]
        live = struct.unpack_from("<H", vc.get(self.dev, "CS.STATUS"), 4)[0] >> slot & 1
        return got == 0 and (last, last_slot) == (0, slot) and live == (b[0] != 0)

    def pull(self, pin, high):
        self.dev.ctrl_transfer(0x40, 0x54, pin, 2 if high else 1, None, timeout=1000)

    def levels(self):
        """Pin levels, 6 I2C counters, then the PWM's periods, edges, latest edge in ns, pins on the block and CPU cycles."""
        return struct.unpack("<12I", bytes(self.dev.ctrl_transfer(0xC0, 0x54, 0, 0, 48, timeout=1000)))

    def press(self, pin, seconds=0.06):
        self.pull(pin, False)
        time.sleep(seconds)
        self.pull(pin, True)
        time.sleep(0.15)

    def play(self, pin, times):
        self.dev.ctrl_transfer(0x40, 0x54, pin, 0, struct.pack(f"<{len(times)}H", *times), timeout=1000)
        time.sleep(sum(times) / 1e6 + 0.05)


def volume(dev):
    return struct.unpack("<f", vc.get(dev, "ROUTE.MASTER_VOLUME"))[0]


def nec(code):
    """A NEC frame's marks and spaces in us."""
    t = [9000, 4500]
    for i in range(32):
        t += [560, 1690 if code >> i & 1 else 560]
    return t + [560]


NEC_REPEAT = [9000, 2250, 560]


def controls(c, slots):
    dev = c.dev
    loud = lambda: vc.get8(dev, "DYN.LOUDNESS_ENABLE")
    lit = lambda: c.levels()[0] >> PIN["led"] & 1
    print("== buttons, switch, encoder and LED")
    c.expect("button bound", c.bind(slots[0], binding(BUTTON, LOUDNESS, TOGGLE, (PIN["button"], NONE))))
    c.expect("LED bound", c.bind(slots[1], binding(LED, LOUDNESS, EQUALS, (PIN["led"], NONE), value=1)))
    c.expect("encoder bound", c.bind(slots[2], binding(ENCODER, MASTER_VOLUME, STEP, (PIN["a"], PIN["b"]), step=256)))
    c.expect("switch bound", c.bind(slots[3], binding(SWITCH, CROSSFEED, FOLLOW, (PIN["switch"], NONE))))
    time.sleep(0.2)
    vc.set_(dev, "DYN.LOUDNESS_ENABLE", 0)
    time.sleep(0.1)
    c.expect("LED off with loudness off", not lit())
    for on in (1, 0, 1, 0):
        c.press(PIN["button"])
        c.expect(f"a press turns loudness {'on' if on else 'off'}, and the LED", loud() == on and lit() == on,
                 f"loudness {loud()}, pin {lit()}")
    for on in (1, 0):
        c.pull(PIN["switch"], not on)
        time.sleep(0.15)
        c.expect(f"crossfeed follows the switch {'on' if on else 'off'}", vc.get8(dev, "FX.CROSSFEED_ENABLE") == on)
    vc.set_(dev, "ROUTE.MASTER_VOLUME", struct.pack("<f", -30.0))
    time.sleep(0.1)
    moved = []
    for turn in ((1, 0), (0, 1)):       # which pin falls first
        v0 = volume(dev)
        for _ in range(3):
            for pin, high in ((turn[0], False), (turn[1], False), (turn[0], True), (turn[1], True)):
                c.pull(PIN["b"] if pin else PIN["a"], high)
                time.sleep(0.008)
        time.sleep(0.15)
        moved.append(volume(dev) - v0)
    c.expect("three detents each way move the volume 3 dB", abs(abs(moved[0]) - 3) < 0.1 and abs(sum(moved)) < 0.1,
             f"{moved[0]:+.1f} and {moved[1]:+.1f} dB")


def macro(c, slots, slot):
    dev = c.dev
    print("== a macro on a long press")
    for i, mute in enumerate((1, 0)):       # mute, and after half a second unmute
        vc.set_(dev, "CS.MACRO_STEP", struct.pack("<4BHhhH", USER_MUTE, SET, 0, 0, 0, mute, 0, 50 * i), i << 8 | slot)
        time.sleep(0.05)
    vc.set_(dev, "CS.MACRO_HEADER", b"Bench".ljust(32, b"\0") + bytes([2, 0, 0, 0]), slot)
    time.sleep(0.05)
    c.expect("long press bound", c.bind(slots[4], binding(BUTTON, MACRO, SET, (PIN["button"], NONE), event=LONG,
                                                          value=slot)))
    time.sleep(0.1)
    c.press(PIN["button"], 0.65)
    during = vc.get8(dev, "ROUTE.USER_MUTE")
    time.sleep(0.6)
    c.expect("it mutes, then unmutes", during == 1 and vc.get8(dev, "ROUTE.USER_MUTE") == 0)


def remote(c, slots, sub):
    dev = c.dev
    print("== IR remote")
    c.expect("receiver bound", c.bind(slots[5], binding(IR, pins=(PIN["ir"], NONE))))
    time.sleep(0.2)
    code = 0xE51AFF00
    vc.set_(dev, "CS.IR_LEARN_ARM")
    time.sleep(0.05)
    c.play(PIN["ir"], nec(code))
    time.sleep(0.2)
    learn = vc.get(dev, "CS.IR_LEARN_STATUS")
    got = struct.unpack_from("<I", learn, 4)[0]
    c.expect("a NEC code is learned", learn[0] == 2 and learn[1] == 1 and got == code, f"{learn.hex()}")
    time.sleep(0.3)
    vc.set_(dev, "CS.IR_CMD", struct.pack("<4BHhhBBI", LOUDNESS, TOGGLE, 0, 0, 0, 0, 0, 1, 0, code), sub)
    time.sleep(0.05)
    good = 0
    for i in range(10):
        before = vc.get8(dev, "DYN.LOUDNESS_ENABLE")
        c.play(PIN["ir"], nec(code))
        if i % 2:       # held: two repeat frames must not toggle again
            time.sleep(0.03)
            c.play(PIN["ir"], NEC_REPEAT)
            time.sleep(0.05)
            c.play(PIN["ir"], NEC_REPEAT)
        time.sleep(0.3)
        good += vc.get8(dev, "DYN.LOUDNESS_ENABLE") != before
    c.expect("each of 10 frames toggles loudness once, held or not", good == 10, f"{good}")
    before = vc.get8(dev, "DYN.LOUDNESS_ENABLE")
    c.play(PIN["ir"], nec(code ^ 0x00FF0000 ^ 0xFF000000))
    time.sleep(0.3)
    c.expect("another button's code does nothing", vc.get8(dev, "DYN.LOUDNESS_ENABLE") == before)


def display(c, slots, args):
    dev = c.dev
    print("== display")
    a = c.levels()
    c.expect("display bound", c.bind(slots[6], binding(DISPLAY, pins=(2, 3), index=args.display or 6,
                                                       value=args.address if args.display else 0x77)))
    time.sleep(2.5)
    s, b = vc.get(dev, "CS.DISPLAY_STATUS"), c.levels()
    state = {0: "down", 1: "starting", 2: "live", 3: "error"}[s[0]]
    sent = f"{state}, {b[1] - a[1]} transfers, {b[2] - a[2]} bytes, {b[3] - a[3]} not acknowledged, core clock {b[5] / 1e6:.0f} MHz"
    if args.display:
        c.expect("it is live", state == "live" and b[3] == a[3] and b[2] > a[2], sent)
    else:
        c.expect("none connected, and DSPi says so", state in ("error", "starting") and b[3] > a[3] and b[1] == a[1], sent)


def dimmed(c, slots):
    print("== dimmed outputs")
    for s in (slots[1], slots[3]):      # the LED's and the switch's pins
        c.bind(s, EMPTY)
    want = {18: 30, 19: 70, 26: 25, 27: 90}
    for slot, (pin, percent) in zip((slots[1], slots[3], slots[7], slots[8]), want.items()):
        # On at start, linear, and the level in 8.8 percent.
        b = struct.pack("<4B2BH4B4h2H", AUX_PWM, 0, 0, 0, pin, NONE, 0, 0, 0, 0, 5, percent * 256, 0, 0, 0, 0, 0)
        c.expect(f"GPIO {pin} bound", c.bind(slot, b))
    time.sleep(0.1)
    a, t0, n = c.levels(), time.monotonic(), 4000
    high = dict.fromkeys(want, 0)
    for _ in range(n):
        b = c.levels()
        for pin in want:
            high[pin] += b[0] >> pin & 1
    hz = (b[7] - a[7]) / (time.monotonic() - t0)
    for pin, percent in want.items():
        got = 100 * high[pin] / n
        c.expect(f"GPIO {pin} is high {percent}% of the time", abs(got - percent) < 3, f"{got:.1f}%")
    c.expect("18 and 19 are on the PWM block", b[10] == 3 << 18, f"{b[10]:#x}")
    c.expect("the timer's pins run at 2344 Hz", abs(hz - 2344) < 24, f"{hz:.0f} Hz")
    clock = measure(c.dev, 24, 10)[0]       # the clock manager's counter, on the PWM clock
    c.expect("the block's run at 20.35 kHz", abs(clock / 2048 - 20345) < 50, f"{clock / 2048:.0f} Hz")


def load(c, slots):
    print("== CPU load")
    dev = c.dev
    meter(dev)
    time.sleep(2)
    a = meter(dev)
    made = 0
    pins = [p for p in (5, 6, 17, 18, 19, 21, 26, 27)]
    for i, slot in enumerate(slots):
        pin = pins[i % len(pins)]
        made += c.bind(slot, binding(BUTTON, LOUDNESS, TOGGLE, (pin, NONE), event=i // len(pins)))
    meter(dev)
    time.sleep(2)
    b = meter(dev)
    print(f"  {made} buttons of 16: {a['load']:.2f}% -> {b['load']:.2f}%, services' longest pass {b['longest'][1] / 1000:.0f} us")
    for s in slots:
        c.bind(s, EMPTY)
    for n, (slot, pin) in enumerate(zip(slots, (5, 6, 17, 21, 26, 27, 2, 3)), 1):
        level = 10 * n * 256
        made = c.bind(slot, struct.pack("<4B2BH4B4h2H", AUX_PWM, 0, 0, 0, pin, NONE, 0, 0, 0, 0, 5, level, 0, 0, 0, 0, 0))
        if not made:
            c.expect(f"GPIO {pin} dimmed beside the others", False)
        if n not in (1, 2, 4, 8):
            continue
        time.sleep(0.1)
        a, t0 = c.levels(), time.monotonic()
        time.sleep(1)
        b, dt = c.levels(), time.monotonic() - t0
        cycles = (b[11] - a[11]) % 2**32
        print(f"  {n} dimmed on the timer: {cycles / dt / 1e7:.2f}% of a 1 GHz core, {cycles / (b[8] - a[8]):.0f} cycles an edge, "
              f"latest edge {b[9]} ns")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--display", type=int, default=0)
    ap.add_argument("--address", type=lambda x: int(x, 0), default=0)
    ap.add_argument("--load", action="store_true")
    args = ap.parse_args()
    dev = find_board()
    if dev is None:
        print("FAIL: no DSPi Zero")
        return 1
    old = [vc.get(dev, "CS.BINDING", s) for s in range(16)]
    slots = [s for s in range(16) if old[s][0] == 0]
    macros = [m for m in range(8) if vc.get(dev, "CS.MACRO_HEADER", m)[32] == 0]
    subs = [i for i in range(16) if vc.get(dev, "CS.IR_CMD", i)[10] == 0]
    if len(slots) < 9 or not macros or not subs:
        print("FAIL: the check needs nine empty control slots, an empty macro and an empty IR command")
        return 1
    keep = [(n, vc.get(dev, n)) for n in ("DYN.LOUDNESS_ENABLE", "FX.CROSSFEED_ENABLE", "ROUTE.MASTER_VOLUME",
                                          "ROUTE.USER_MUTE")]
    steps = [vc.get(dev, "CS.MACRO_STEP", i << 8 | macros[0]) for i in range(2)]
    header = vc.get(dev, "CS.MACRO_HEADER", macros[0])
    command = vc.get(dev, "CS.IR_CMD", subs[0])
    c = Check(dev)
    tone = Tone("DSPi Zero")
    tone.start()
    try:
        time.sleep(1)
        for name, pin in PIN.items():
            if name != "led":
                c.pull(pin, True)
        a = smi_stats(dev)
        controls(c, slots)
        macro(c, slots, macros[0])
        remote(c, slots, subs[0])
        display(c, slots, args)
        dimmed(c, slots)
        b = smi_stats(dev)
        dry = b["s"]["slot0_underrun_frames"] - a["s"]["slot0_underrun_frames"]
        late = b["late"] - a["late"]
        c.expect("the tone played on through all of it", dry == 0 and late == 0, f"{dry} dry frames, {late} late")
        if args.load:
            for s in slots:
                c.bind(s, EMPTY)
            load(c, slots)
    finally:
        tone.stop()
        vc.set_(dev, "CS.IR_LEARN_CANCEL")
        vc.try_set(dev, "CS.IR_CMD", command, subs[0])
        time.sleep(0.05)
        for s in slots:
            c.bind(s, old[s])
        vc.set_(dev, "CS.MACRO_HEADER", header, macros[0])
        time.sleep(0.05)
        for i, step in enumerate(steps):
            vc.set_(dev, "CS.MACRO_STEP", step, i << 8 | macros[0])
            time.sleep(0.05)
        for name, value in keep:
            vc.set_(dev, name, value)
    print("FAIL: " + "; ".join(c.failures) if c.failures else "PASS")
    return 1 if c.failures else 0


if __name__ == "__main__":
    sys.exit(main())
