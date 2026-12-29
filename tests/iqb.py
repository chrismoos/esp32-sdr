# SPDX-License-Identifier: Apache-2.0
"""The boards' C code, called from Python."""
import ctypes
import os

import numpy as np

LIB = ctypes.CDLL(os.path.join(os.environ.get("IQB_BUILD", "/var/tmp/esp32-sdr-host"), "libiqb.so"))
WIRE_RATES = (500_000, 400_000, 320_000, 250_000, 125_000)
SLOT_DAC, TX_RING, DAC_HZ, ADC_HZ = 12500, 16384, 40e6, 16e6
TX1_TAPS, TX1_PHASES, TX2_HIST, TX2_HELD, TX2_BLOCKS, TX_MIX_ROW = 24, 200, 8, 336, 782, 144


class Position(ctypes.Structure):
    _fields_ = [("whole", ctypes.c_uint32), ("frac", ctypes.c_uint32)]


class FirJob(ctypes.Structure):
    _fields_ = [(n, ctypes.c_void_p) for n in ("i", "q", "out_i", "out_q", "table")] + [
        (n, ctypes.c_uint32) for n in ("nout", "groups", "phases")] + [("pos", Position), ("step", Position)]


class Size(ctypes.Structure):
    _fields_ = [("taps", ctypes.c_uint16), ("phases", ctypes.c_uint16)]


LIB.iqb_rx2_size.restype = Size


def aligned(n, dtype=np.int16):
    raw = np.zeros(n * np.dtype(dtype).itemsize + 16, np.uint8)
    at = -raw.ctypes.data % 16
    return raw[at:at + n * np.dtype(dtype).itemsize].view(dtype)


def fir(i, q, table, taps, phases, position, step, count):
    """Positions in input samples. The output has its center tap there."""
    before = taps // 2 - 1
    i, q = (np.pad(np.asarray(x, np.int16), (taps, taps + 16)) for x in (i, q))
    out = np.zeros((2, count), np.int16)
    job = FirJob(i.ctypes.data, q.ctypes.data, out[0].ctypes.data, out[1].ctypes.data, table.ctypes.data, count, taps // 8,
                 phases)
    at = round((position + taps - before) * 2**32)
    st = round(step * 2**32)
    job.pos, job.step = Position(at >> 32, at & 0xffffffff), Position(st >> 32, st & 0xffffffff)
    LIB.iqb_fir_c(ctypes.byref(job))
    return out


def tx_board(wire, wire_hz, slots, ppb=0.0, mix=0):
    """DAC samples in LSB of `slots` slots. wire: full-scale 16-bit I + jQ, sample 0 on air at the start of slot 0.
    The times are those of a perfect clock when the crystal is `ppb` fast."""
    t1 = aligned((TX1_PHASES + 1) * TX1_TAPS)
    LIB.iqb_tx1_design(ctypes.c_void_p(t1.ctypes.data))
    t2 = aligned(10 * 8 * 8)
    LIB.iqb_tx2_design(ctypes.c_void_p(t2.ctypes.data))
    plan = np.zeros((2, 2 * (TX2_BLOCKS + 1)), np.uint16)
    for half in (0, 1):
        LIB.iqb_tx2_plan(ctypes.c_void_p(plan[half].ctypes.data), half)
    mixer = aligned(8 * TX_MIX_ROW)
    LIB.iqb_tx_mix_design(ctypes.c_void_p(mixer.ctypes.data), mix)
    step = wire_hz / 1e6 / (1 + ppb * 1e-9)
    out = np.zeros((slots, SLOT_DAC), complex)
    for k in range(slots):
        first = k * SLOT_DAC // 40 - TX2_HIST
        count = SLOT_DAC // 40 + TX2_HIST + 8
        mid = fir(wire.real, wire.imag, t1, TX1_TAPS, TX1_PHASES, first * step, step, count)
        rails, words, tail = aligned(2 * TX2_HELD), aligned(TX2_BLOCKS * 16, np.uint32), aligned(16)
        rails[:count], rails[TX2_HELD:TX2_HELD + count] = mid
        if mix:
            turn = first % 16
            row = mixer[turn % 8 * TX_MIX_ROW + turn // 8 * 16:]
            for at in range(0, 328, 64):
                LIB.iqb_mix_c(ctypes.c_void_p(rails[at:].ctypes.data), ctypes.c_void_p(rails[TX2_HELD + at:].ctypes.data),
                              ctypes.c_void_p(row.ctypes.data), ctypes.c_size_t(min(8, (328 - at) // 8)))
        p, r, t = plan[k & 1], ctypes.c_void_p(rails.ctypes.data), ctypes.c_void_p(t2.ctypes.data)
        LIB.iqb_tx2_tail(ctypes.c_void_p(tail.ctypes.data), r, t, ctypes.c_void_p(p.ctypes.data))
        LIB.iqb_tx2_c(ctypes.c_void_p(words.ctypes.data), r, ctypes.c_void_p(p[2:].ctypes.data), ctypes.c_size_t(TX2_BLOCKS),
                      ctypes.c_void_p(tail.ctypes.data), t)
        w = words[:SLOT_DAC].astype(np.int64)
        i, q = ((w & 0x3ff) ^ 0x200) - 0x200, ((w >> 10 & 0x3ff) ^ 0x200) - 0x200
        out[k] = i + 1j * q
    return out.reshape(-1)


def adc_words(x):
    """x in ADC LSB, rounded to 10 bits."""
    i, q = (np.clip(np.round(v), -512, 511).astype(np.int64) & 0x3ff for v in (x.real, x.imag))
    return (i << 10 | q).astype(np.uint32)


def rx_front(words):
    """2 MS/s rails. Sample k has its center at ADC sample 8 k + 14.5."""
    n = len(words) // 128 * 128
    src = aligned(n, np.uint32)
    src[:] = words[:n]
    rails = [aligned(n), aligned(n)]
    LIB.iqb_unpack_c(ctypes.c_void_p(src.ctypes.data), *(ctypes.c_void_p(r.ctypes.data) for r in rails), ctypes.c_size_t(n))
    done = []
    for x in rails:
        for name in ("iqb_halve4_c", "iqb_halve4_c", "iqb_halve6_c"):
            groups = (len(x) - 16) // 32 * 2
            y = aligned(groups * 8)
            LIB[name](ctypes.c_void_p(x.ctypes.data), ctypes.c_void_p(y.ctypes.data), ctypes.c_size_t(groups))
            x = y
        done.append(x)
    return np.array(done)


FRONT_DELAY_ADC = 1.5 + 2 * 1.5 + 4 * 2.5


def rx_board(words, wire_hz, count, first_adc=0.0, ppb=0.0):
    """16-bit wire samples, sample 0 taken at ADC sample `first_adc`."""
    mid = rx_front(words)
    s = LIB.iqb_rx2_size(wire_hz)
    table = aligned((s.phases + 1) * s.taps)
    LIB.iqb_rx2_design(ctypes.c_void_p(table.ctypes.data), wire_hz)
    out = fir(mid[0], mid[1], table, s.taps, s.phases, (first_adc - FRONT_DELAY_ADC) / 8, 2e6 / wire_hz * (1 + ppb * 1e-9),
              count)
    return out[0] + 1j * out[1]
