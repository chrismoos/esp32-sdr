# SPDX-License-Identifier: Apache-2.0
"""Both simulated boards, driven one transmit slot at a time over the link protocol."""
import binascii
import ctypes
import struct

import numpy as np

from iqb import LIB, SLOT_DAC, DAC_HZ

TICK_HZ = 240_000_000
INFO, CONFIG, STOP, STATUS, SET_ROLE, TX_SAMPLES, RX_SAMPLES, TX_REPORT, RESULT, REPLY = 1, 2, 3, 4, 6, 0x61, 0x62, 0x63, 0x7F, 0x80
ROLE_NONE, ROLE_TX, ROLE_RX = range(3)
RESTARTING = 4
SLOT_S = SLOT_DAC / DAC_HZ


class Options(ctypes.Structure):
    _fields_ = [(n, ctypes.c_double) for n in ("tx_ppb", "rx_ppb", "delay_s", "gain", "noise")] + [
        ("pulse_connected", ctypes.c_uint8)]


LIB.pair_new.restype = ctypes.c_void_p
LIB.pair_take.restype = ctypes.c_size_t
TX_STATUS = struct.Struct("<QQQ4Bii8I")
TX_FIELDS = "now limit room state applied stream wanted lo_offset_hz result underflows late refused errors skipped missed w0 w1".split()
RX_STATUS = struct.Struct("<4BiIIIiII")
RX_FIELDS = "state sync request wanted result restarts dropped rejected ppb worst errors".split()


def frame(kind, sequence, payload):
    head = b"S1" + struct.pack("<BBH", kind, sequence, len(payload)) + payload
    return head + struct.pack("<I", binascii.crc32(head))


def messages(data):
    at = 0
    while at < len(data):
        assert data[at:at + 2] == b"S1"
        kind, sequence, size = struct.unpack_from("<BBH", data, at + 2)
        assert binascii.crc32(data[at:at + 6 + size]) == struct.unpack_from("<I", data, at + 6 + size)[0]
        yield kind, sequence, data[at + 6:at + 6 + size]
        at += size + 10


class Pair:
    def __init__(self, tx_ppb=0.0, rx_ppb=0.0, delay_s=0.0, gain=0.5, noise=0.0, pulse_connected=True):
        self.board = ctypes.c_void_p(LIB.pair_new(ctypes.byref(Options(tx_ppb, rx_ppb, delay_s, gain, noise, pulse_connected)), None))
        self.buffer = ctypes.create_string_buffer(64 * 1050)
        self.sequence, self.reports, self.replies, self.blocks = 0, [], [], []
        for port, role in enumerate((ROLE_TX, ROLE_RX)):
            assert self.set_role(port, role) == 0

    def __del__(self):
        LIB.pair_free(self.board)

    def send(self, to_rx, kind, payload=b""):
        self.sequence = self.sequence % 255 + 1
        data = frame(kind, self.sequence, payload)
        LIB.pair_feed(self.board, to_rx, data, ctypes.c_size_t(len(data)))
        self.collect()

    def collect(self):
        for rx in (0, 1):
            size = LIB.pair_take(self.board, rx, self.buffer)
            for kind, _, payload in messages(self.buffer.raw[:size]):
                if kind == TX_REPORT:
                    self.reports.append(dict(zip(TX_FIELDS, TX_STATUS.unpack(payload))))
                elif kind == RX_SAMPLES:
                    self.blocks.append(payload)
                else:
                    self.replies.append((kind & ~REPLY, payload))

    def set_role(self, port, role):
        self.replies.clear()
        self.send(port, SET_ROLE, bytes([role]))
        return self.replies[0][1][1]

    def role(self, port):
        self.replies.clear()
        self.send(port, INFO)
        return self.replies[0][1][1]

    def ask(self, rx):
        self.replies.clear()
        self.send(rx, STATUS)
        (kind, payload), = self.replies
        assert kind == STATUS
        record, fields = (RX_STATUS, RX_FIELDS) if rx else (TX_STATUS, TX_FIELDS)
        return dict(zip(fields, record.unpack(payload)))

    def run(self, seconds, keep_alive=True, read=True):
        for n in range(round(seconds / SLOT_S)):
            if keep_alive and n % 1600 == 1599:
                self.ask(0)
                self.ask(1)
            LIB.pair_slot(self.board)
            if read:
                self.collect()

    def configure_tx(self, wire_hz, ppb=0, hz=1_960_000_000, power=9, stream=1, on_air=True, mix=0):
        self.replies.clear()
        self.wire_hz = wire_hz
        self.send(0, CONFIG, struct.pack("<IiIBBBb", wire_hz, ppb, hz, power, stream, on_air, mix))
        return self.replies[0][1][1]

    def configure_rx(self, wire_hz, hz=1_960_000_000, gain=40, digital=0, stream=1, mix=0):
        self.replies.clear()
        self.mixer_hz = mix * 62_500
        self.send(1, CONFIG, struct.pack("<IIBBBb", wire_hz, hz, gain, digital, stream, mix))
        return self.replies[0][1][1]

    def samples(self, first, iq, stream=1, block=250):
        """Sends one burst of complex samples in units of full scale, moved to the configured carrier."""
        offset = self.ask(0)["lo_offset_hz"] / self.wire_hz
        iq = iq * np.exp(-2j * np.pi * offset * np.arange(len(iq)))
        data = np.clip(np.round(np.stack([iq.real, iq.imag], 1) * 127), -127, 127).astype(np.int8)
        for at in range(0, len(iq), block):
            flags = (at == 0) | (at + block >= len(iq)) << 1
            self.send(0, TX_SAMPLES, struct.pack("<QBB2x", first + at, flags, stream) + data[at:at + block].tobytes())

    def received(self, wire_hz):
        """Absolute number of the first sample, and the samples without the oscillator's offset. Fails when there is a gap."""
        first, out, phase = None, [], 0.0
        for block in self.blocks:
            at, offset, stream, digital = struct.unpack_from("<QiBB", block)
            offset = offset / 1e3 - self.mixer_hz
            iq = np.frombuffer(block, np.int8, offset=16).astype(float).view(complex)
            if first is None:
                first = at
            assert at == first + sum(map(len, out))
            turns = phase + offset / wire_hz * np.arange(len(iq))
            phase += offset / wire_hz * len(iq)
            out.append(iq * np.exp(2j * np.pi * turns))
        return first, np.concatenate(out)
