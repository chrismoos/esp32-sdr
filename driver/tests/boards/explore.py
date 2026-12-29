#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Measurements without a pass limit: stream against plain capture, phase over a bank change, offsets and spurs."""
import cmath
import math
import pathlib
import statistics
import sys

import analysis
import boards
import run

NOISE_HZ = (3e6, 7e6)
WINDOW = 4096
SPUR_OFFSETS_HZ = [-1000000, -750000, -500000, -250000, -100000, -50000, 0, 50000, 100000, 250000, 400000, 600000]
SPUR_CAPTURES = 5
NEAR_HZ = 300e3
SKIP_HZ = 14e3
CENTER_SKIP_HZ = 40e3  # includes the difference between the crystals
TONE = run.CENTER_HZ - run.RX_HZ + run.TONE_HZ


def levels(x):
    """Tone power and noise power per MHz in dB."""
    power = analysis.spectrum(x)
    low, high = NOISE_HZ
    noise = analysis.band_power(power, (low + high) / 2, (high - low) / 2) / ((high - low) / 1e6)
    return analysis.decibels(analysis.band_power(power, TONE, run.LEVEL_HALF_HZ)), analysis.decibels(noise)


def compare_plain(bench, step):
    def interleaved():
        found = {"plain": [], "capture": []}
        for _ in range(12):
            for mode in found:
                found[mode].append(levels(bench.capture(mode)[0]))
        return found
    found = bench.play(step, 0, interleaved, 20)[0]
    for mode, values in found.items():
        tone, noise = zip(*values)
        print(f"  step {step} {mode:8} tone {statistics.mean(tone):6.2f} +/- {statistics.stdev(tone):.2f} dB, "
              f"noise {statistics.mean(noise):6.2f} +/- {statistics.stdev(noise):.2f} dB per MHz")


def seam_phase(x):
    """Phase step in degrees over the middle of the capture, from tone fits on both sides."""
    n = len(x)
    frequency = analysis.tone_frequency(x[:n // 2], TONE, 40e3)
    block = 256

    def phases(first, last):
        out = []
        for start in range(first, last - block + 1, block):
            out.append((start + block / 2, sum(x[start + i] * cmath.exp(-2j * math.pi * frequency * (start + i) /
                                                                        analysis.RATE) for i in range(block))))
        return out

    def fit(points):
        reference = points[0][1]
        ys = [cmath.phase(p / reference) for _, p in points]
        xs = [t for t, _ in points]
        slope, base = statistics.linear_regression(xs, ys)
        return base + slope * n / 2 + cmath.phase(reference)
    step = fit(phases(n // 2, n)) - fit(phases(0, n // 2))
    return math.degrees((step + math.pi) % (2 * math.pi) - math.pi)


def seams(bench):
    found = bench.play(run.TOP_STEP, 0, lambda: [seam_phase(bench.capture("seam")[0]) for _ in range(12)], 15)[0]
    one = 360 * TONE / analysis.RATE
    print(f"  phase step over a bank change: mean {statistics.mean(found):+.2f}, largest "
          f"{max(found, key=abs):+.2f} degrees, one lost sample would be {one:.1f}")


def tone_window(x, offset):
    """Spectrum centered on the measured tone. Of all windows, the one with the least power outside the tone has no hole
    between slots."""
    frequency = analysis.tone_frequency(x, TONE + offset, run.CRYSTALS_PPM * run.CENTER_HZ / 1e6)
    x = [v * cmath.exp(-2j * math.pi * frequency * i / analysis.RATE) for i, v in enumerate(x)]
    mean = sum(x) / len(x)
    best = None
    for start in range(0, len(x) - WINDOW + 1, 512):
        power = analysis.spectrum([v - mean for v in x[start:start + WINDOW]])
        # spectrum removes the mean, which is the tone here, so the tone power is added again.
        rest = sum(power)
        if best is None or rest < best[0]:
            best = (rest, power)
    return abs(mean) ** 2, best[1]


def spurs(bench, offset):
    captures = bench.play(run.TOP_STEP, offset, lambda: [bench.capture()[0] for _ in range(SPUR_CAPTURES)], 3)[0]
    found = [tone_window(x, offset) for x in captures]
    level = statistics.mean(tone for tone, _ in found)
    mean = [sum(v) / len(found) for v in zip(*(power for _, power in found))]
    width = analysis.RATE / WINDOW

    def relative(power):
        return 10 * math.log10(power / level)

    def around(hz):
        k = round(hz / width)
        return relative(sum(mean[(k + d) % WINDOW] for d in (-2, -1, 0, 1, 2)))

    def strongest(first_hz, last_hz):
        lines = []
        for k in range(round(first_hz / width), round(last_hz / width) + 1):
            for side in (k, -k):
                at = side * width
                # The carrier and the image have their own columns. The offset at the center of the receiver is not a spur.
                if all(abs(at - known) > SKIP_HZ for known in (-run.TONE_HZ, -2 * run.TONE_HZ)) and \
                        abs(at + TONE + offset) > CENTER_SKIP_HZ:
                    lines.append((mean[side % WINDOW], at))
        power, at = max(lines)
        return f"{relative(power):6.1f} at {at / 1e3:+6.0f}"
    print(f"  {offset / 1e3:+6.0f} | {strongest(SKIP_HZ, 100e3)} | {strongest(100e3, NEAR_HZ)} | "
          f"{strongest(NEAR_HZ, 3e6)} | {around(-run.TONE_HZ):6.1f} | {around(-2 * run.TONE_HZ):6.1f}", flush=True)


def main():
    wanted = sys.argv[1:] or ["plain", "seams", "spurs"]
    ports = [boards.port_path(name) for name in ("rx", "tx")]
    boards.check_ports(*ports)
    with open(boards.BUILD / "explore.log", "w", buffering=1) as log:
        rx, tx = run.Board("rx", ports[0], log), run.Board("tx", ports[1], log)
        try:
            rx.ready()
            tx.ready()
            bench = run.Bench(rx, tx, 40, 0)
            bench.need_floor()
            if "plain" in wanted:
                print("plain capture against stream:")
                compare_plain(bench, 0)
                compare_plain(bench, run.TOP_STEP)
            if "seams" in wanted:
                print("bank changes:")
                seams(bench)
            if "spurs" in wanted:
                print("strongest line in dBc at kHz from the tone, in bins of 3.9 kHz:\n"
                      "  offset | 14 to 100 kHz    | 100 to 300 kHz   | 0.3 to 3 MHz     | carrier | image")
                for offset in SPUR_OFFSETS_HZ:
                    spurs(bench, offset)
            tx.reset()
            print("transmitter off:", "PASS" if bench.is_quiet("after the reset") else "FAIL")
        finally:
            tx.reset()
            rx.reset()


if __name__ == "__main__":
    main()
