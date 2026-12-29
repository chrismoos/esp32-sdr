# SPDX-License-Identifier: Apache-2.0
import ctypes

import numpy as np
import pytest

from iqb import LIB, SLOT_DAC, TX2_BLOCKS, TX2_HELD, TX_RING, WIRE_RATES, aligned
from pair import RESTARTING, ROLE_NONE, ROLE_RX, ROLE_TX, Pair, TICK_HZ

LOCK_S = 2.2


def burst(count):
    """Noise in 70 % of the band. A chirp would turn a carrier error into a delay."""
    noise = np.random.default_rng(1).normal(size=(2, count))
    spectrum = np.fft.fft(noise[0] + 1j * noise[1]) * (np.abs(np.fft.fftfreq(count)) < 0.35)
    x = np.fft.ifft(spectrum) * np.minimum(1, np.minimum(np.arange(count), np.arange(count)[::-1]) / 100)
    return 0.9 * x / np.max(np.abs(x))


def find(received, sent):
    """Position of `sent` in `received` in samples, its complex gain and the error after both are removed."""
    size = len(received) + len(sent)
    spectrum = np.fft.fft(received, size) * np.conj(np.fft.fft(sent, size))
    power = np.abs(np.fft.ifft(spectrum))
    peak = int(np.argmax(power[:len(received)]))
    frequency = np.fft.fftfreq(size)
    fine = np.linspace(-1, 1, 401)
    values = [abs(np.sum(spectrum * np.exp(2j * np.pi * frequency * (peak + d)))) for d in fine]
    best = int(np.argmax(values))
    best = min(max(best, 1), len(fine) - 2)
    a, b, c = values[best - 1:best + 2]
    at = peak + fine[best] + (a - c) / (a - 2 * b + c) / 2 * (fine[1] - fine[0])
    model = np.fft.ifft(np.fft.fft(sent, size) * np.exp(-2j * np.pi * frequency * at))[:len(received)]
    gain = np.vdot(model, received) / np.vdot(model, model)
    error = received - gain * model
    return at, gain, 10 * np.log10(np.mean(np.abs(error) ** 2) * len(received) / (np.vdot(model, model).real * abs(gain) ** 2))


def split_frequency(received, sent, wire_hz):
    """The carrier error in Hz of a received burst, and the samples without it."""
    best, peak = 0.0, 0.0
    size = 2 * len(received)
    n = np.arange(len(received)) / wire_hz
    reference = np.conj(np.fft.fft(sent, size))
    for hz in np.arange(-10, 10.1, 0.5):
        shifted = np.fft.fft(received * np.exp(-2j * np.pi * hz * n), size)
        level = np.max(np.abs(np.fft.ifft(shifted * reference)))
        if level > peak:
            best, peak = hz, level
    return best, received * np.exp(-2j * np.pi * best * n)


def loop(pair, wire_hz, tx_ppb, sent, lead_s=0.02):
    """Sends a burst and returns its delay in seconds, its carrier error in Hz and the residual in dB."""
    pair.run(0.02)
    first = int((pair.reports[-1]["now"] / (1 + tx_ppb * 1e-9) / TICK_HZ + lead_s) * wire_hz)
    pair.samples(first, sent)
    pair.blocks.clear()
    pair.run(lead_s + len(sent) / wire_hz + 0.02)
    begin, received = pair.received(wire_hz)
    hz, received = split_frequency(received, sent, wire_hz)
    at, _, residual = find(received, sent)
    return (begin + at - first) / wire_hz, hz, residual


@pytest.mark.parametrize("wire_hz", WIRE_RATES)
@pytest.mark.parametrize("tx_ppb,rx_ppb,delay_s", [(0, 0, 0), (-8000, 21_000, 3.3e-6), (30_000, -30_000, 60e-6)])
def test_a_burst_keeps_its_time_and_quality(wire_hz, tx_ppb, rx_ppb, delay_s):
    pair = Pair(tx_ppb, rx_ppb, delay_s, gain=1.0)
    assert pair.configure_tx(wire_hz, tx_ppb) == 0
    assert pair.configure_rx(wire_hz) == 0
    pair.run(LOCK_S)
    delay, hz, residual = loop(pair, wire_hz, tx_ppb, burst(2000))
    print(f"{wire_hz}: {(delay - delay_s) * 1e9:.1f} ns, {hz} Hz, {residual:.1f} dB")
    assert abs(delay - delay_s) < 30e-9
    assert abs(hz) < 6
    assert residual < -30
    tx, rx = pair.ask(0), pair.ask(1)
    assert (tx["underflows"], tx["late"], tx["refused"], tx["errors"]) == (0, 0, 0, 0)
    assert (rx["state"], rx["sync"], rx["restarts"]) == (2, 2, 0)
    assert abs(rx["ppb"] - rx_ppb) < 30


def test_the_reported_carrier_is_the_one_on_the_air():
    pair = Pair(-8000, 5000, gain=1.0)
    pair.configure_tx(500_000, -8000, hz=1_960_019_600)
    pair.configure_rx(500_000)
    pair.run(LOCK_S)
    n = 5000
    first = int((pair.reports[-1]["now"] / TICK_HZ + 0.03) * 500_000)
    pair.samples(first, np.full(n, 0.5 + 0j))
    pair.blocks.clear()
    pair.run(0.05)
    _, x = pair.received(500_000)
    x = x[np.flatnonzero(np.abs(x) > 0.5 * np.abs(x).max())[500]:][:3000]
    hz = np.angle(np.sum(x[1:] * np.conj(x[:-1]))) / 2 / np.pi * 500_000
    offset = pair.ask(0)["lo_offset_hz"]
    assert 0 < abs(offset) <= 191
    assert abs(hz - 19_600) < 6


@pytest.mark.parametrize("away_hz,mix", [(312_500, -5), (-312_500, 5), (1_000_000, -16)])
def test_the_mixer_receives_away_from_the_oscillator(away_hz, mix):
    wire_hz = 125_000
    pair = Pair(-8000, 21_000, gain=1.0)
    pair.configure_tx(wire_hz, -8000)
    assert pair.configure_rx(wire_hz, hz=1_960_000_000 + away_hz, mix=mix) == 0
    pair.run(LOCK_S)
    delay, hz, residual = loop(pair, wire_hz, -8000, burst(2000))
    print(f"{away_hz} Hz: {delay * 1e9:.1f} ns, {hz} Hz, {residual:.1f} dB")
    assert abs(delay) < 30e-9
    assert abs(hz) < 6
    assert residual < -28


@pytest.mark.parametrize("wire_hz,mix", [(320_000, 2), (320_000, -2), (125_000, 1)])
def test_the_transmit_mixer_moves_the_samples_from_the_oscillator(wire_hz, mix):
    pair = Pair(-8000, 21_000, gain=1.0)
    assert pair.configure_tx(wire_hz, -8000, hz=1_960_000_000 - mix * 62_500, mix=mix) == 0
    pair.configure_rx(wire_hz)
    pair.run(LOCK_S)
    delay, hz, residual = loop(pair, wire_hz, -8000, burst(2000))
    print(f"{mix}: {delay * 1e9:.1f} ns, {hz} Hz, {residual:.1f} dB")
    assert abs(delay) < 30e-9
    assert abs(hz) < 6
    assert residual < -30


def test_a_mixer_step_out_of_range_is_refused():
    assert Pair().configure_rx(500_000, mix=17) == 1
    assert Pair().configure_tx(500_000, mix=3) == 1


def test_late_short_and_far_blocks_are_counted():
    pair = Pair()
    pair.configure_tx(500_000)
    pair.run(0.05)
    limit = pair.ask(0)["limit"]
    pair.samples(limit - 1000, burst(500))
    pair.run(0.01)
    assert pair.ask(0)["late"] == 1
    status = pair.ask(0)
    pair.samples(status["room"], burst(200))
    assert pair.ask(0)["refused"] == 1
    from pair import TX_SAMPLES
    import struct
    pair.send(0, TX_SAMPLES, struct.pack("<QBB2x", pair.ask(0)["limit"] + 2000, 1, 1) + bytes(400))
    pair.run(0.05)
    status = pair.ask(0)
    assert (status["late"], status["refused"], status["underflows"]) == (1, 1, 1)


def test_a_block_of_another_stream_is_ignored():
    pair = Pair()
    pair.configure_tx(500_000, stream=2)
    pair.run(0.05)
    pair.samples(0, burst(500), stream=1)
    assert pair.ask(0)["late"] == 0


def test_reception_needs_the_pulse():
    pair = Pair(pulse_connected=False)
    pair.configure_tx(500_000)
    pair.configure_rx(500_000)
    pair.run(LOCK_S)
    status = pair.ask(1)
    assert (status["state"], status["sync"]) == (1, 0)
    assert not pair.blocks


@pytest.mark.parametrize("read", [True, False])
def test_boards_stop_without_a_host(read):
    pair = Pair()
    pair.configure_tx(500_000)
    pair.configure_rx(500_000)
    pair.run(LOCK_S)
    assert pair.ask(0)["state"] == 2 and pair.ask(1)["state"] == 2
    pair.run(2.5, keep_alive=False, read=read)
    assert pair.ask(0)["state"] == 0 and pair.ask(1)["state"] == 0


def test_boards_restart_to_exchange_their_roles():
    pair = Pair()
    pair.configure_tx(500_000)
    pair.configure_rx(500_000)
    pair.run(LOCK_S)
    for port, role in ((0, ROLE_RX), (1, ROLE_TX)):
        assert pair.set_role(port, 3 - role) == 0
        assert pair.set_role(port, role) == RESTARTING
        pair.run(0.01)
        assert pair.role(port) == ROLE_NONE
    assert pair.set_role(0, ROLE_RX) == 0 and pair.set_role(1, ROLE_TX) == 0
    assert [pair.role(port) for port in (0, 1)] == [ROLE_RX, ROLE_TX]


@pytest.mark.parametrize("role", [ROLE_NONE, 3, 255])
def test_a_board_only_takes_radio_roles(role):
    pair = Pair()
    assert pair.set_role(0, role) == 1
    assert pair.role(0) == ROLE_TX


@pytest.mark.parametrize("change", [{"wire_hz": 123_456}, {"hz": 900_000_000}, {"hz": 2_780_000_001}, {"power": 18}, {"ppb": 60_000}])
def test_invalid_configurations_are_refused(change):
    pair = Pair()
    assert pair.configure_tx(**{"wire_hz": 500_000, **change}) == 1
    assert pair.ask(0)["wanted"] == 0


@pytest.mark.parametrize("at", [0, 4, 3_876, 3_884, 16_380])
def test_a_slot_written_into_the_ring_equals_a_linear_one(at):
    pointer = lambda x: ctypes.c_void_p(x.ctypes.data)
    table, plan = aligned(10 * 8 * 8), np.zeros(2 * (TX2_BLOCKS + 1), np.uint16)
    LIB.iqb_tx2_design(pointer(table))
    LIB.iqb_tx2_plan(pointer(plan), 1)
    rails, tails = aligned(2 * TX2_HELD), [aligned(16) for _ in range(2)]
    rails[:] = np.random.default_rng(at).integers(-20_000, 20_000, len(rails))
    for tail in tails:
        LIB.iqb_tx2_tail(pointer(tail), pointer(rails), pointer(table), pointer(plan))
    linear, ring = aligned(TX2_BLOCKS * 16, np.uint32), aligned(TX_RING, np.uint32)
    LIB.iqb_tx2_c(pointer(linear), pointer(rails), pointer(plan[2:]), ctypes.c_size_t(TX2_BLOCKS), pointer(tails[0]),
                  pointer(table))
    untouched = 0xffffffff
    ring[:] = untouched
    LIB.iqb_tx2_ring(pointer(ring), at, pointer(rails), pointer(plan[2:]), SLOT_DAC, pointer(tails[1]), pointer(table))
    turned = np.roll(ring, -at)
    assert np.array_equal(turned[:SLOT_DAC], linear[:SLOT_DAC])
    assert np.all(turned[SLOT_DAC:] == untouched)
