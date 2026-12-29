# SPDX-License-Identifier: Apache-2.0
"""Tone measurements on captured samples, without other packages."""
import cmath
import math

RATE = 16e6


def samples(words):
    """Receive words hold Q in bits 9:0 and I in bits 19:10."""
    def signed(v):
        return (v & 1023 ^ 512) - 512
    return [complex(signed(w >> 10), signed(w)) for w in words]


def fft(x):
    n = len(x)
    if n == 1:
        return x
    even, odd = fft(x[::2]), fft(x[1::2])
    turned = [cmath.exp(-2j * math.pi * k / n) * odd[k] for k in range(n // 2)]
    return [a + b for a, b in zip(even, turned)] + [a - b for a, b in zip(even, turned)]


def spectrum(x):
    """Hann window. A tone of amplitude 1 has the power 1 when summed over its bins."""
    n = len(x)
    mean = sum(x) / n
    window = [0.5 - 0.5 * math.cos(2 * math.pi * i / n) for i in range(n)]
    scale = 1 / (n * n * 0.375)
    return [abs(v) ** 2 * scale for v in fft([(s - mean) * w for s, w in zip(x, window)])]


def band_power(power, center_hz, half_hz):
    n = len(power)
    first, last = (round((center_hz + d) * n / RATE) for d in (-half_hz, half_hz))
    return sum(power[k % n] for k in range(first, last + 1))


def decibels(power):
    return 10 * math.log10(max(power, 1e-12))


def tone_frequency(x, expected_hz, half_hz):
    """Strongest tone near expected_hz, refined with the phase step between two halves of the capture."""
    n = len(x)
    power = spectrum(x)
    first, last = (round((expected_hz + d) * n / RATE) for d in (-half_hz, half_hz))
    best = max(range(first, last + 1), key=lambda k: power[k % n])

    half = n // 2
    window = [0.5 - 0.5 * math.cos(2 * math.pi * i / half) for i in range(half)]

    def correlate(start, frequency):
        return sum(x[start + i] * window[i] * cmath.exp(-2j * math.pi * frequency * (start + i) / RATE)
                   for i in range(half))

    frequency = best * RATE / n
    for _ in range(2):
        step = cmath.phase(correlate(half, frequency) / correlate(0, frequency))
        frequency += step * RATE / (2 * math.pi * half)
    return frequency
