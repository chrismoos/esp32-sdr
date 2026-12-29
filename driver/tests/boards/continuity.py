# SPDX-License-Identifier: Apache-2.0
"""Looks for holes and phase steps in a received tone."""
import cmath
import math
import statistics

import analysis

BLOCK = 40  # samples, a whole number of periods of the carrier leak and of the image


def blocks(x, hz, search_hz=78e3):
    """The tone in short blocks as complex numbers relative to a perfect tone of constant level."""
    frequency = analysis.tone_frequency(x, hz, search_hz)
    turn = -2j * math.pi * frequency / analysis.RATE
    out = [sum(x[s + i] * cmath.exp(turn * (s + i)) for i in range(BLOCK)) / BLOCK
           for s in range(0, len(x) - BLOCK + 1, BLOCK)]
    level = statistics.median(abs(v) for v in out)
    return [v / level for v in out]


def worst(x, hz):
    """Lowest level of a block and largest phase step between two blocks in degrees."""
    b = blocks(x, hz)
    steps = [abs(math.degrees(cmath.phase(b[i + 2] / b[i]) - 2 * cmath.phase(median_turn(b))))
             for i in range(len(b) - 2)]
    return min(abs(v) for v in b), max(steps)


def median_turn(b):
    """Median rotation from block to block, for a frequency that a phase step in the capture has shifted."""
    return cmath.exp(1j * statistics.median(cmath.phase(b[i + 1] / b[i]) for i in range(len(b) - 1)))
