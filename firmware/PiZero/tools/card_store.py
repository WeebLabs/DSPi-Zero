"""The Pi's SD card over USB: bench request 0x53 (z4/card_store.h)."""
import struct
import time
import zlib

import usb.core

REQ = 0x53
FIELDS = ("magic state created fat_result saves failures blocks_written save_max_us load_us install install_size "
          "install_received queued step_max_us mutes sd_ready sd_error sd_status sd_blocks sd_clock_hz sd_retries sd_init_us sd_write_max_us").split()
STATES = {0: "no usable card, settings last until the restart", 1: "ready", 2: "the last save failed"}
INSTALL = {0: "idle", 1: "receiving", 2: "writing", 3: "done", 4: "the image arrived damaged or is not a DSPi image",
           5: "no usable card, or its config.txt does not start kernel.img at 0x8000", 6: "the card refused it"}
BEGIN, DATA, COMMIT, RESTART = 1, 2, 3, 4


def status(dev):
    """The card's status, or None from an image without it."""
    try:
        raw = bytes(dev.ctrl_transfer(0xC0, REQ, 0, 0, 4 * len(FIELDS), timeout=1000))
    except usb.core.USBError:
        return None
    s = dict(zip(FIELDS, struct.unpack(f"<{len(FIELDS)}I", raw)))
    return s if s["magic"] == 0x44524143 else None


def describe(s):
    return (f"{STATES[s['state']]}; {s['sd_blocks'] * 512 / 1e9:.1f} GB at {s['sd_clock_hz'] / 1e6:.1f} MHz, start "
            f"{s['load_us'] / 1000:.0f} ms, {s['saves']} saves ({s['blocks_written']} blocks, longest "
            f"{s['save_max_us'] / 1000:.1f} ms, main loop held {s['step_max_us']} us at most), {s['queued']} blocks "
            f"waiting, {s['failures']} failed, {s['sd_retries']} retries, SD error "
            f"{s['sd_error']} ({s['sd_status']:#x}), FatFs {s['fat_result']}")


def install(dev, data):
    """Puts `data` on the card as kernel.img. The old one stays beside it as kernel.old."""
    dev.ctrl_transfer(0x40, REQ, BEGIN, 0, struct.pack("<II", len(data), zlib.crc32(data) & 0xFFFFFFFF), timeout=1000)
    for i in range(0, len(data), 4096):
        dev.ctrl_transfer(0x40, REQ, DATA, i // 4096, data[i:i + 4096], timeout=2000)
    dev.ctrl_transfer(0x40, REQ, COMMIT, 0, None, timeout=1000)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 30:
        time.sleep(0.2)
        s = status(dev)
        if s and s["install"] not in (1, 2):
            return s["install"] == 3, INSTALL[s["install"]]
    return False, "no answer from the board"


def restart(dev):
    """Starts the board from its card again, as a power cycle does."""
    dev.ctrl_transfer(0x40, REQ, RESTART, 0, None, timeout=1000)
