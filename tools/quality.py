#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Prints the signal quality of both boards' filter chains, from their C code. Requires numpy and `make lib`."""
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "tests"))
import iqb


def db(x):
    return 10 * np.log10(np.maximum(x, 1e-30))


def eight_bits(x):
    return np.round(x / 256) * 256


def spectrum(x, rate, span):
    w = np.blackman(len(x))
    p = np.abs(np.fft.fft(x * w)) ** 2 / (len(x) * np.sum(w ** 2))
    f = np.fft.fftfreq(len(x), 1 / rate)
    return f, p


def fit_error(y, rate, f):
    n = np.arange(len(y))
    e = np.exp(2j * np.pi * f * n / rate)
    a = np.vdot(e, y) / len(y)
    return a, y - a * e


def band_noise(n, rate, width, rng):
    x = np.fft.fft(rng.normal(size=n) + 1j * rng.normal(size=n))
    x[np.abs(np.fft.fftfreq(n, 1 / rate)) > width / 2] = 0
    x = np.fft.ifft(x)
    return x / np.sqrt(np.mean(np.abs(x) ** 2))


def tx_error(x, dac, wire_hz, width, slots, ppb, moved=0.0):
    """Against the band-limited interpolation of the wire samples."""
    k = np.arange(2 * iqb.SLOT_DAC, (slots - 2) * iqb.SLOT_DAC, 37)
    t = k / 40e6 / (1 + ppb * 1e-9)
    f = np.fft.fftfreq(len(x), 1 / wire_hz)
    keep = np.abs(f) <= width / 2
    ideal = np.exp(2j * np.pi * np.outer(t, f[keep])) @ (np.fft.fft(x)[keep] / len(x))
    ideal *= np.exp(2j * np.pi * moved * k / 40e6)
    g = np.vdot(ideal, dac[k]) / np.vdot(ideal, ideal)
    return db(np.mean(np.abs(dac[k] - g * ideal) ** 2) / np.mean(np.abs(g * ideal) ** 2)), np.degrees(np.angle(g))


def tx(wire_hz, rng, ppb, width=None, mix=0):
    slots = 40
    width = width or 0.8 * wire_hz
    moved = mix * 62_500
    x = band_noise(int(slots * 312.5e-6 * wire_hz) + 64, wire_hz, width, rng) * 32767 / 4.5
    clean = iqb.tx_board(x, wire_hz, slots, ppb, mix)
    dac = iqb.tx_board(eight_bits(x), wire_hz, slots, ppb, mix)
    filters, phase = tx_error(x, clean, wire_hz, width, slots, ppb, moved)
    f, p = spectrum(clean, 40e6, 0)
    total = p[np.abs(f - moved) <= width / 2].sum()
    images = [db(p[np.abs(np.abs(f - moved) - c) < width / 2].sum() / total) for c in (wire_hz, 1e6, 2e6, 20e6 - width)]
    print(f"tx {wire_hz / 1e3:5.0f} kS/s {width / 1e3:4.0f} kHz {moved / 1e3:+5.0f} kHz {ppb:7.0f} ppb: filters {filters:6.1f} dB, phase {phase:5.2f} deg, with 8 bits"
          f" {tx_error(x, dac, wire_hz, width, slots, ppb, moved)[0]:6.1f} dB, images {' '.join(f'{v:6.1f}' for v in images)} dBc")


def rx(wire_hz):
    count = 1200
    span = int((count + 200) / wire_hz * 16e6) + 4096
    n = np.arange(span)
    first = 4000 + 0.37
    ripple = []
    for f in np.linspace(-0.4, 0.4, 9) * wire_hz:
        x = 480 * np.exp(2j * np.pi * f * (n - first) / 16e6)
        a, e = fit_error(iqb.rx_board(iqb.adc_words(x), wire_hz, count, first), wire_hz, f)
        ripple.append((a, db(np.mean(np.abs(e) ** 2) / np.abs(a) ** 2)))
    gains = db(np.abs([a for a, _ in ripple]) ** 2) - db((480 * 64) ** 2)
    phase = np.degrees(np.angle([a for a, _ in ripple]))
    offsets = [0.62 * wire_hz, wire_hz, 1.37 * wire_hz, 1.1e6, 2e6 - 0.3 * wire_hz, 2e6 + 0.35 * wire_hz, 4e6 - 0.35 * wire_hz, 7.9e6]
    alias = []
    for f in offsets:
        y = iqb.rx_board(iqb.adc_words(480 * np.exp(2j * np.pi * f * n / 16e6)), wire_hz, count, first)
        inside = np.abs(np.fft.fftfreq(count, 1 / wire_hz)) <= 0.4 * wire_hz
        p = np.abs(np.fft.fft(y * np.blackman(count))) ** 2 / (count * np.sum(np.blackman(count) ** 2))
        alias.append(db(p[inside].sum() / (480 * 64) ** 2))
    print(f"rx {wire_hz / 1e3:5.0f} kS/s: ripple {gains.max() - gains.min():4.2f} dB, phase {np.abs(phase).max():4.2f} deg,"
          f" noise {max(e for _, e in ripple):6.1f} dBc, worst alias {max(alias):6.1f} dB ({' '.join(f'{a:.0f}' for a in alias)})")


rng = np.random.default_rng(1)
for rate in iqb.WIRE_RATES:
    tx(rate, rng, 0)
tx(500_000, rng, -8000)
tx(400_000, rng, 20_000)
tx(320_000, rng, -8000, 200e3, 2)
tx(320_000, rng, -8000, None, 2)
for rate in iqb.WIRE_RATES:
    rx(rate)
