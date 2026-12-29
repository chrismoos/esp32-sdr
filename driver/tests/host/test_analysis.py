# SPDX-License-Identifier: Apache-2.0
"""Checks the tone measurements on synthetic captures."""
import cmath
import math
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "boards"))
import analysis  # noqa: E402

COUNT = 8192


def capture(tones, noise, rng):
    words = []
    for i in range(COUNT):
        v = sum(a * cmath.exp(2j * math.pi * f * i / analysis.RATE) for f, a in tones) + 3 - 2j
        i_value, q_value = round(v.real + rng.gauss(0, noise)), round(v.imag + rng.gauss(0, noise))
        words.append((q_value & 1023) | (i_value & 1023) << 10)
    return analysis.samples(words)


def main():
    rng = random.Random(1)
    for frequency in (1.4e6, 1.4123457e6, 1.65e6, 1.1501e6):
        x = capture([(frequency, 40), (frequency - 400e3, 2)], 8, rng)
        measured = analysis.tone_frequency(x, frequency + 9000, 60e3)
        assert abs(measured - frequency) < 40, (frequency, measured)
        level = analysis.decibels(analysis.band_power(analysis.spectrum(x), frequency, 20e3))
        assert abs(level - 20 * math.log10(40)) < 0.5, level
    quiet = analysis.spectrum(capture([], 8, rng))
    assert analysis.decibels(analysis.band_power(quiet, 1.4e6, 20e3)) < 0
    print("analysis: tone frequency and level")


main()
