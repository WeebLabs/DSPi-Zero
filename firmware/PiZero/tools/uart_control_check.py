#!/usr/bin/env python3
"""DSPi's UART control interface on the Pi, with no wiring. The bench (request 0x55) loops the UART's output back
to its input inside the chip, sends requests through it as a controller would, and keeps what DSPi answers. At
9600, 115200 and 1000000 baud, while a tone plays:

  reads      every parameter in one 5692-byte reply, the same as over USB
  writes     loudness on and off, seen over USB
  errors     a damaged request is refused, half a request is dropped, and the next one works
  reports    a change made over USB arrives as a notification
  many       as many requests in a row as fit in three seconds, each answered

Then, at 1000000 baud, every parameter is written back in one request. Nothing may be connected to GPIO 14 and
15. The boot log on them stops meanwhile. The UART's settings and loudness are put back at the end.

--wired asks another DSPi instead, one on an RP2040 or RP2350, to test the pins themselves: GPIO 14 to its
UART RX, GPIO 15 to its UART TX (GPIO 17 and 16 unless its settings say otherwise), ground to ground, and both
boards on this computer's USB. It is only read, apart from its UART settings, which are put back.

Usage: python3.14 firmware/PiZero/tools/uart_control_check.py [--baud 9600,115200,1000000] [--wired]
"""
import argparse
import struct
import sys
import time

import usb.core

import dspi_vendor as vc
from smi_check import smi_stats
from uac2_stream_check import PID, VID, Tone, find_board

SET, GET, NOTE = 1, 2, 0x40


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = (c << 1 ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def frame(kind, name, data=b"", addr=0, spoil=0):
    page, cmd, _ = vc.command(name)
    body = struct.pack("<BBHHH", kind, cmd, addr, page << 8, len(data)) + data
    return b"\xA5" + body + struct.pack("<H", crc16(body) ^ spoil)


class Link:
    def __init__(self, dev, baud, wired=False):
        self.dev, self.baud, self.wired = dev, baud, wired

    def status(self):
        """taken, unsent, errors, baud, interrupts"""
        return struct.unpack("<5I", bytes(self.dev.ctrl_transfer(0xC0, 0x55, 0, 0, 20, timeout=1000)))

    def send(self, data):
        for at in range(0, len(data), 512):
            self.dev.ctrl_transfer(0x40, 0x55, 0, at, data[at:at + 512], timeout=1000)
        self.dev.ctrl_transfer(0x40, 0x55, 3 if self.wired else 1, len(data), None, timeout=1000)

    def take(self, n):
        out = b""
        while len(out) < n:
            out += bytes(self.dev.ctrl_transfer(0xC0, 0x55, 1, len(out), min(1024, n - len(out)), timeout=1000))
        return out

    def frames(self, sent=0, want=1, wait=0.3):
        """The whole frames that came back, as (kind, status, data), once `want` are here or time is up."""
        end = time.monotonic() + wait + sent * 10 / self.baud
        seen = 0
        while True:
            n = self.status()[0]
            if n != seen:
                end, seen = max(end, time.monotonic() + wait), n
            data, out, at = self.take(n), [], 0
            while at + 7 <= n and data[at] == 0xA5:
                size = struct.unpack_from("<H", data, at + 3)[0]
                if at + 7 + size > n:
                    break
                if crc16(data[at + 1:at + 5 + size]) != struct.unpack_from("<H", data, at + 5 + size)[0]:
                    return out + [("bad CRC", 0, b"")]
                out.append((data[at + 1], data[at + 2], data[at + 5:at + 5 + size]))
                at += 7 + size
            if len(out) >= want or time.monotonic() > end:
                return out
            time.sleep(0.02 if n > 1000 else 0.002)

    def ask(self, *a, **k):
        f = frame(*a, **k)
        self.send(f)
        for r in self.frames(len(f)):
            if r[0] != NOTE:
                return r
        # A notification can come first.
        return next((r for r in self.frames(len(f), 2) if r[0] != NOTE), None)


def wired(dev, bauds):
    """Another DSPi's answers over the wires, against its own over USB."""
    other = next((d for d in usb.core.find(find_all=True, idVendor=VID, idProduct=PID)
                  if "Zero" not in (d.product or "")), None)
    if other is None:
        print("FAIL: no other DSPi on USB")
        return 1
    print(f"the other DSPi: {other.product}, serial {other.serial_number}")
    failures = []

    def expect(what, ok, detail=""):
        print(f"  {'ok  ' if ok else 'FAIL'} {what}{': ' + str(detail) if detail != '' else ''}", flush=True)
        if not ok:
            failures.append(what)

    old, old_other = vc.get(dev, "XPORT.UART_CONFIG"), vc.get(other, "XPORT.UART_CONFIG")
    pins = old_other[1:3]
    print(f"its UART: TX GPIO {pins[0]}, RX GPIO {pins[1]}")
    tone = Tone("DSPi Zero")
    tone.start()
    try:
        time.sleep(1)
        a = smi_stats(dev)
        for baud in bauds:
            print(f"== {baud} baud")
            vc.set_(other, "XPORT.UART_CONFIG", struct.pack("<4BI", 1, *pins, 0, baud))
            vc.set_(dev, "XPORT.UART_CONFIG", struct.pack("<4BI", 1, 14, 15, 0, baud))
            time.sleep(0.2)
            up = [tuple(vc.get(d, "XPORT.STATUS")[:2]) for d in (dev, other)]
            expect("both interfaces are up", up == [(0, 1), (0, 1)], up)
            link = Link(dev, baud, wired=True)
            errors = link.status()[2]
            usb_says = vc.get(other, "STORE.ALL_PARAMS", timeout=3000)
            r = link.ask(GET, "STORE.ALL_PARAMS")
            expect("its parameters read as over its USB", r is not None and r[0] == 0x82 and r[1] == 0 and
                   r[2] == usb_says, f"{len(r[2]) if r else 0} bytes")
            r = link.ask(GET, "ROUTE.MASTER_VOLUME", spoil=1)
            expect("it refuses a damaged request", r == (0x82, 5, b""), r)
            want, n, bad, t0 = (0x82, 0, vc.get(other, "ROUTE.MASTER_VOLUME")), 0, 0, time.monotonic()
            while time.monotonic() - t0 < 3:
                bad += link.ask(GET, "ROUTE.MASTER_VOLUME") != want
                n += 1
            expect("requests in a row are all answered", bad == 0, f"{n}, {bad} wrong")
            expect("no framing or overrun errors", link.status()[2] == errors, link.status()[2] - errors)
        b = smi_stats(dev)
        dry, late = b["s"]["slot0_underrun_frames"] - a["s"]["slot0_underrun_frames"], b["late"] - a["late"]
        expect("the tone played on through all of it", dry == 0 and late == 0, f"{dry} dry frames, {late} late")
    finally:
        tone.stop()
        dev.ctrl_transfer(0x40, 0x55, 2, 0, None, timeout=1000)
        vc.set_(dev, "XPORT.UART_CONFIG", old)
        vc.set_(other, "XPORT.UART_CONFIG", old_other)
    print("FAIL: " + "; ".join(failures) if failures else "PASS")
    return 1 if failures else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--baud", default="9600,115200,1000000")
    ap.add_argument("--wired", action="store_true")
    args = ap.parse_args()
    dev = find_board()
    if dev is None:
        print("FAIL: no DSPi Zero")
        return 1
    if args.wired:
        return wired(dev, [int(b) for b in args.baud.split(",")])
    failures = []

    def expect(what, ok, detail=""):
        print(f"  {'ok  ' if ok else 'FAIL'} {what}{': ' + str(detail) if detail != '' else ''}", flush=True)
        if not ok:
            failures.append(what)

    old = vc.get(dev, "XPORT.UART_CONFIG")
    loudness = vc.get8(dev, "DYN.LOUDNESS_ENABLE")
    if old[0]:
        print("FAIL: the UART interface is in use; switch it off first")
        return 1
    tone = Tone("DSPi Zero")
    tone.start()
    try:
        time.sleep(1)
        a = smi_stats(dev)
        for baud in (int(b) for b in args.baud.split(",")):
            print(f"== {baud} baud")
            vc.set_(dev, "XPORT.UART_CONFIG", struct.pack("<4BI", 1, 14, 15, 0, baud))
            time.sleep(0.1)
            link = Link(dev, baud)
            link.send(b"")
            last, live = vc.get(dev, "XPORT.STATUS")[:2]
            real = link.status()[3]
            expect("the interface is up", (last, live) == (0, 1) and abs(real / baud - 1) < 0.005, f"{real} baud")
            usb = vc.get(dev, "STORE.ALL_PARAMS", timeout=3000)
            t0 = time.monotonic()
            r = link.ask(GET, "STORE.ALL_PARAMS")
            took = time.monotonic() - t0
            expect("every parameter reads as over USB", r is not None and r[0] == 0x82 and r[1] == 0 and r[2] == usb,
                   f"{len(r[2]) if r else 0} bytes in {took * 1000:.0f} ms, {len(usb) * 10000 / baud:.0f} on the wire")
            for on in (1, 0):
                r = link.ask(SET, "DYN.LOUDNESS_ENABLE", bytes([on]))
                time.sleep(0.05)
                expect(f"loudness {'on' if on else 'off'}", r == (0x81, 0, b"") and
                       vc.get8(dev, "DYN.LOUDNESS_ENABLE") == on, r)
            r = link.ask(SET, "DYN.LOUDNESS_ENABLE", b"\1", spoil=1)
            expect("a damaged request is refused", r == (0x81, 5, b"") and vc.get8(dev, "DYN.LOUDNESS_ENABLE") == 0, r)
            link.send(frame(GET, "DYN.LOUDNESS_ENABLE")[:6])
            time.sleep(0.25)
            expect("half a request is dropped", link.status()[0] == 0)
            expect("and the next one works", link.ask(GET, "DYN.LOUDNESS_ENABLE") == (0x82, 0, b"\0"))
            n, bad, t0 = 0, 0, time.monotonic()
            while time.monotonic() - t0 < 3:
                bad += link.ask(GET, "ROUTE.MASTER_VOLUME") != (0x82, 0, vc.get(dev, "ROUTE.MASTER_VOLUME"))
                n += 1
            expect("requests in a row are all answered", bad == 0, f"{n}, {bad} wrong")
            expect("no framing or overrun errors", link.status()[2] == 0, link.status()[2])
            vc.set_(dev, "XPORT.UART_CONFIG", struct.pack("<4BI", 1, 14, 15, 1, baud))
            time.sleep(0.1)
            link.send(b"")
            vc.set_(dev, "DYN.LOUDNESS_ENABLE", 1)
            notes = link.frames()
            expect("a change over USB is reported", bool(notes) and notes[0][0] == NOTE, len(notes))
            vc.set_(dev, "DYN.LOUDNESS_ENABLE", 0)
            time.sleep(0.1)
        b = smi_stats(dev)
        dry, late = b["s"]["slot0_underrun_frames"] - a["s"]["slot0_underrun_frames"], b["late"] - a["late"]
        expect("the tone played on through all of it", dry == 0 and late == 0, f"{dry} dry frames, {late} late")
        vc.set_(dev, "XPORT.UART_CONFIG", struct.pack("<4BI", 1, 14, 15, 0, 1000000))
        time.sleep(0.1)
        link = Link(dev, 1000000)
        r = link.ask(SET, "STORE.ALL_PARAMS", usb)
        time.sleep(0.5)
        expect("every parameter written in one request", r == (0x81, 0, b""), r)
        after = vc.get(dev, "STORE.ALL_PARAMS", timeout=3000)
        expect("and nothing changed by it", after == usb, sum(x != y for x, y in zip(after, usb)))
    finally:
        tone.stop()
        dev.ctrl_transfer(0x40, 0x55, 2, 0, None, timeout=1000)
        vc.set_(dev, "XPORT.UART_CONFIG", old)
        vc.set_(dev, "DYN.LOUDNESS_ENABLE", loudness)
        time.sleep(0.1)
    expect("the interface is off again", vc.get(dev, "XPORT.STATUS")[1] == 0)
    print("FAIL: " + "; ".join(failures) if failures else "PASS")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
