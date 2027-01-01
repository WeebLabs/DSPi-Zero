"""DSPi's paged vendor protocol (v1.1.7), for the bench tools. Commands go by the names in DSPi's own
catalog, Documentation/protocol/dspi_commands.json in the DSPi submodule: "OUTPUT.TYPE", "INPUT.SOURCE".

On the wire the page is wIndex's high byte, the command is bRequest and the address (a slot, an output, a
channel) is wValue. A refused request STALLs, and SYS.LAST_RESULT then gives the reason. The Pi's bench
requests (0x40 to 0x54) are the port's own, go to the device and do not pass through here.
"""
import json
import os
import struct
import time

import usb.core

VENDOR_IFACE = 2
VC_OK, VC_ERR_BUSY, VC_ERR_STATE, VC_ERR_PIN_INVALID, VC_ERR_PIN_IN_USE = 0x00, 0x17, 0x18, 0x19, 0x1A
RESULTS = {0x10: "unknown command", 0x11: "wrong direction", 0x12: "bad length", 0x13: "bad address",
           0x14: "bad value", 0x15: "unsupported", 0x16: "blocked", VC_ERR_BUSY: "busy", VC_ERR_STATE: "not in this state",
           VC_ERR_PIN_INVALID: "invalid pin", VC_ERR_PIN_IN_USE: "pin in use"}
CATALOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "DSPi", "Documentation",
                       "protocol", "dspi_commands.json")
_commands = {}
_checked = None     # the device whose protocol has been checked


def command(name):
    """(page, command, GET length or None when it varies) of "PAGE.NAME"."""
    if not _commands:
        try:
            with open(CATALOG) as f:
                catalog = json.load(f)
        except OSError as e:
            raise SystemExit(f"FAIL: no DSPi command catalog ({e}); check the DSPi submodule out")
        for page in catalog["pages"]:
            for c in page["commands"]:
                n = c["get_len"] if isinstance(c["get_len"], int) else None
                _commands[f"{page['mnemonic']}.{c['name']}"] = page["page"], c["cmd"], n
    return _commands[name]


def result_name(code):
    return "ok" if code == VC_OK else RESULTS.get(code, f"result {code:#x}")


def _get(dev, page, cmd, addr, n, timeout):
    return bytes(dev.ctrl_transfer(0xC1, cmd, addr, page << 8 | VENDOR_IFACE, n, timeout=timeout))


def _why(dev, page, cmd, is_get, timeout):
    """SYS.LAST_RESULT's reason for the request that just STALLed, or None if it is about another one."""
    ident, got_get, code = struct.unpack_from("<HBB", _get(dev, *command("SYS.LAST_RESULT")[:2], 0, 8, timeout))
    return code if (ident, bool(got_get)) == (page << 8 | cmd, is_get) and code else None


def _stalled(e):
    return e.errno == 32 or "pipe" in str(e).lower()


def get(dev, name, addr=0, n=None, timeout=1000):
    """The reply's bytes. Raises on a refusal."""
    page, cmd, length = command(name)
    check_protocol(dev)
    try:
        return _get(dev, page, cmd, addr, n or length or 512, timeout)
    except usb.core.USBError as e:
        if not _stalled(e):
            raise
        raise RuntimeError(f"{name}[{addr}]: {result_name(_why(dev, page, cmd, True, timeout))}") from e


def get8(dev, name, addr=0):
    return get(dev, name, addr)[0]


def try_set(dev, name, payload=b"", addr=0, timeout=1000):
    """Sends `payload` (bytes, or an int for one byte) and returns DSPi's result code, 0 for success. A busy
    DSPi is asked again for up to a second."""
    page, cmd, _ = command(name)
    check_protocol(dev)
    data = bytes([payload]) if isinstance(payload, int) else bytes(payload)
    end = time.monotonic() + 1.0
    while True:
        try:
            dev.ctrl_transfer(0x41, cmd, addr, page << 8 | VENDOR_IFACE, data, timeout=timeout)
            return VC_OK
        except usb.core.USBError as e:
            code = _why(dev, page, cmd, False, timeout) if _stalled(e) else None
            if code is None:
                raise
        if code != VC_ERR_BUSY or time.monotonic() > end:
            return code
        time.sleep(0.02)


def set_(dev, name, payload=b"", addr=0, timeout=1000):
    """As try_set, but a refusal raises."""
    code = try_set(dev, name, payload, addr, timeout)
    if code != VC_OK:
        raise RuntimeError(f"{name}[{addr}] = {payload!r}: {result_name(code)}")


def check_protocol(dev):
    """Stops a tool on an image older than v1.1.7, which would take a command number for one of its own
    opcodes. Every command here checks it once."""
    global _checked
    if dev is _checked:
        return
    try:
        magic = _get(dev, *command("SYS.PROTOCOL_INFO")[:2], 0, 16, 1000)[:4]
    except usb.core.USBError as e:
        if not _stalled(e):
            raise
        magic = b""
    if magic != b"DSPi":
        raise SystemExit("FAIL: this image does not speak DSPi v1.1.7's protocol (load the current pizero_z4.img)")
    _checked = dev
