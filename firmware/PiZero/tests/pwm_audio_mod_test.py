#!/usr/bin/env python3
"""The sound of the PWM outputs' modulator (z4/pwm_audio_mod.c), compiled for this computer. Each case plays test
tones through it and works out the spectrum of the pulses' exact edges, as a perfect low-pass filter would pass
it, up to 20 kHz. Needs numpy and a NEON host (an Apple silicon Mac).

Usage: python3.14 firmware/PiZero/tests/pwm_audio_mod_test.py
"""
import ctypes
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
B, A, DEPTH, STEPS = 5, 6, 0.97, 192      # as in pwm_audio_mod.h


def build(tmp):
    so = os.path.join(tmp, "mod.so")
    subprocess.run(["cc", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-ffp-contract=off", "-o", so,
                    os.path.join(HERE, "../z4/pwm_audio_mod.c")], check=True)
    return ctypes.CDLL(so)


def modulate(lib, left, right, k, swap=False, blocks=(16,)):
    """left, right in -1..1, taken as one period of a repeating signal; returns widths [frames * k, 2]."""
    n = len(left)
    state = (ctypes.c_int32 * 6)()
    lib.pwm_audio_mod_reset(state)
    pad = [np.ascontiguousarray(np.concatenate([s[-B:], s, s[:A]]) * (DEPTH / 2), np.float32) for s in (left, right)]
    out = np.zeros((n * k, 2), np.uint32)
    f = i = 0
    while f < n:
        m = min(blocks[i % len(blocks)], n - f)
        i += 1
        ptr = (ctypes.c_void_p * 2)(*[p[f:].ctypes.data for p in pad])
        lib.pwm_audio_mod_run(state, ptr, m, k, ctypes.c_bool(swap), ctypes.c_void_p(out[f * k:].ctypes.data))
        f += m
    return out


def spectrum(widths, frames, fs):
    """Of pulses from t = j to j + width / rng: the exact Fourier series, to 20 kHz."""
    n = len(widths)
    bins = int(20000 * frames / fs)
    d = np.minimum(widths, STEPS) / STEPS
    e = np.arange(1, bins + 1)
    # exp(-i w d) in powers of w d, each power's sum an FFT; w d < 0.4, so 14 terms are exact.
    w = 2 * np.pi * e / n
    total, term = np.zeros((bins, widths.shape[1]), complex), np.ones(bins, complex)
    for p in range(1, 15):
        term = term * (-1j * w) / p
        total += term[:, None] * np.fft.fft(d ** p, axis=0)[1:bins + 1]
    return total / (-1j * w)[:, None] / n * 2     # amplitudes, a column a channel


def main():
    bad = []
    with tempfile.TemporaryDirectory() as tmp:
        lib = build(tmp)
        rand = np.random.default_rng(1)
        frames = 1 << 16
        print("  rate   K  tones              THD+N or IMD+N to 20 kHz, dB below full scale    gain, dB")
        for fs, k in ((44100, 8), (48000, 8), (96000, 4)):
            for tones, level in (((997,), 1.0), ((997,), 0.001), ((6001,), 0.9), ((9500,), 0.9), ((18000, 19000), 0.45)):
                at = [round(t * frames / fs) | 1 for t in tones]
                t = np.arange(frames) / frames
                s = sum(level * np.sin(2 * np.pi * a * t) for a in at)
                sp = spectrum(modulate(lib, s, -s * 0.5, k), frames, fs)
                c = sp[:, 0]
                gain = 20 * np.log10(abs(c[at[0] - 1]) / (level * DEPTH / 2))
                for a in at:
                    c[a - 1] = 0
                noise = 20 * np.log10(np.sqrt(np.sum(abs(c) ** 2)) / (DEPTH / 2))
                # The curve drops the top of the treble, as DSPi's does: 1.2 dB at 18 kHz and 48 kHz.
                ok = noise < (-95 if len(tones) == 1 else -91) and -2 < gain < 0.01
                print(f"{fs:6} {k:3}  {' + '.join(map(str, tones)):16} at {20 * np.log10(level):5.1f} {noise:8.1f}"
                      f"{gain:42.3f}{'' if ok else '   FAIL'}")
                if not ok:
                    bad.append((fs, k, tones))
        x = rand.uniform(-1, 1, (2, 4096))
        whole = modulate(lib, *x, 8)
        for name, same in (("any block sizes", np.array_equal(whole, modulate(lib, *x, 8, blocks=(1, 16, 3, 7)))),
                           ("swapped pins", np.array_equal(whole[:, ::-1], modulate(lib, *x, 8, swap=True))),
                           ("full-scale noise stays in range", whole.max() <= 255),
                           ("silence is exactly half", np.all(modulate(lib, x[0] * 0, x[1] * 0, 8) == STEPS // 2))):
            print(f"  {'ok  ' if same else 'FAIL'} {name}")
            if not same:
                bad.append(name)
    print("FAIL" if bad else "PASS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
