#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Runs the board tests and prints pass or fail for each. The transmit board is reset at the end unless it is quiet."""
import argparse
import os
import pathlib
import subprocess
import sys
import threading
import time

import serial

import analysis
import boards
import continuity

CENTER_HZ = 1960000000
RX_HZ = CENTER_HZ - 1000000  # keeps the carrier away from the offset at the center of the receiver
TONE_HZ = 400000
OFFSETS_HZ = [0, 50000, 98000, 250000, 500000, -250000]
RF_STEP_HZ = 30e6 / 65536 * 5 / 6
MEASURE_ERROR_HZ = 60
CRYSTALS_PPM = 40
CAPTURES = 3
LEVEL_HALF_HZ = 20e3
QUIET_MARGIN_DB = 3
CARRIER_MIN_DB = 15
LEVEL_TOLERANCE_DB = 1
BUS_DEFAULT = (15, 32)
BUS_CANDIDATES = [(15, 32), (15, 0), (1, 32), (1, 0)]
PLAY_SECONDS = 3
QUIET_SECONDS = 5
RESET_LOG = boards.BUILD / "resets.log"
RESET_PAUSE_S = 2
TOP_STEP = 8
CONTINUITY_CAPTURES = 8
CONTINUITY_SECONDS = 7  # twice the time of the captures
HOLE_LEVEL = 0.95  # the hole of the slot mode gives 0.85
PHASE_STEP_MAX = 6  # degrees, one lost transmit sample gives 12.6


class Failure(Exception):
    pass


def note(text):
    """Writes the time of a hazardous step to the disk before the step, so that a crash of the host can be matched to it."""
    with open(RESET_LOG, "a") as log:
        log.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}\n")
        log.flush()
        os.fsync(log.fileno())


class Board:
    last_reset = 0.0

    def __init__(self, name, port, log, reset=True):
        self.name, self.log = name, log
        self.port = serial.Serial(port, 115200, timeout=0.5)
        self.partial = b""
        note(f"open {name}")
        if reset:
            self.reset()

    def ready(self):
        line, _ = self.wait("READY", 15)
        boards.check_program(self.name, line)

    def attach(self):
        """Uses a board that already runs its test program, without a restart."""
        for _ in range(2):
            self.port.reset_input_buffer()
            self.partial = b""
            try:
                self.command("hello", 3)
                return
            except Failure:
                pass
        raise Failure(f"the {self.name} board does not answer, try --reset")

    def reset(self):
        """A restart turns the radio off. Two boards never restart at the same time."""
        time.sleep(max(0.0, Board.last_reset + RESET_PAUSE_S - time.monotonic()))
        note(f"reset {self.name}")
        self.port.dtr = False
        self.port.rts = True
        time.sleep(0.2)
        self.port.rts = False
        Board.last_reset = time.monotonic()

    def wait(self, prefix, seconds):
        end = time.monotonic() + seconds
        lines = []
        while time.monotonic() < end:
            # A pause of the board can split a line, so only complete lines count.
            self.partial += self.port.readline()
            if not self.partial.endswith(b"\n"):
                continue
            line = self.partial.decode("ascii", "replace").strip()
            self.partial = b""
            if not line:
                continue
            if not line.startswith("W "):
                self.log.write(f"{self.name}: {line}\n")
            lines.append(line)
            if line.startswith(prefix):
                return line, lines
            if line.startswith("READY") and prefix != "READY":
                raise Failure(f"{self.name} board restarted")
        self.log.write(f"{self.name}: gave up with {self.partial[:80]!r} after {len(lines)} lines\n")
        raise Failure(f"no '{prefix}' from the {self.name} board, {len(lines)} lines came")

    def send(self, command):
        self.log.write(f"{self.name}> {command}\n")
        self.port.write((command + "\n").encode())

    def done(self, seconds):
        line, lines = self.wait("DONE", seconds)
        return line.endswith("PASS"), lines

    def command(self, command, seconds):
        self.send(command)
        return self.done(seconds)


def find(lines, prefix):
    for line in lines:
        if line.startswith(prefix):
            return line
    raise Failure(f"no '{prefix}' line")


def field(line, name):
    words = line.split()
    return words[words.index(name) + 1]


class Bench:
    def __init__(self, rx, tx, gain, soak_seconds):
        self.rx, self.tx, self.gain, self.soak_seconds = rx, tx, gain, soak_seconds
        self.floor = None
        self.high_bits = 0

    def capture(self, mode="capture"):
        ok, lines = self.rx.command(f"{mode} {RX_HZ} {self.gain}", 20)
        if not ok:
            raise Failure("capture failed")
        head = find(lines, "CAPTURE")
        self.high_bits |= int(field(head, "unused"), 16)
        words = [int(x[2 + i:7 + i], 16) for x in lines if x.startswith("W ") for i in range(0, len(x) - 2, 5)]
        if len(words) != int(field(head, "words")):
            raise Failure("capture is incomplete")
        return analysis.samples(words), int(field(head, "error_hz"))

    def levels(self, offset=0):
        """Mean power at the tone and at the carrier in dB."""
        tone = carrier = 0
        for _ in range(CAPTURES):
            power = analysis.spectrum(self.capture()[0])
            tone += analysis.band_power(power, CENTER_HZ - RX_HZ + offset + TONE_HZ, LEVEL_HALF_HZ) / CAPTURES
            carrier += analysis.band_power(power, CENTER_HZ - RX_HZ + offset, LEVEL_HALF_HZ) / CAPTURES
        return analysis.decibels(tone), analysis.decibels(carrier)

    def play(self, step, offset, measure, seconds=PLAY_SECONDS):
        self.tx.send(f"play normal {CENTER_HZ + offset} {step} {seconds}")
        opened, _ = self.tx.wait("OPEN", 10)
        time.sleep(0.3)
        result = measure()
        ok, _ = self.tx.done(seconds + 10)
        if not ok:
            raise Failure("the transmit board reported a failure")
        return result, int(field(opened, "error_hz"))

    def need_floor(self):
        if self.floor is None:
            self.floor = self.levels()
            print(f"  floor: tone {self.floor[0]:.1f} dB, carrier {self.floor[1]:.1f} dB")

    def is_quiet(self, label):
        tone, carrier = self.levels()
        print(f"  {label}: tone {tone:.1f} dB, carrier {carrier:.1f} dB")
        return tone < self.floor[0] + QUIET_MARGIN_DB and carrier < self.floor[1] + QUIET_MARGIN_DB

    def test_pll(self):
        ok, lines = self.rx.command("pll", 180)
        print("  " + find(lines, "PLL count"))
        return ok

    def difference(self, offset):
        """Measured minus planned tone frequency, and the planned error."""
        expected = CENTER_HZ - RX_HZ + offset + TONE_HZ

        def measure():
            values = []
            for _ in range(CAPTURES):
                x, error = self.capture()
                values.append(analysis.tone_frequency(x, expected, CRYSTALS_PPM * CENTER_HZ / 1e6) + error)
            return sorted(values)[CAPTURES // 2]
        got, tx_error = self.play(TOP_STEP, offset, measure, 2)
        return got - expected - tx_error, tx_error

    def test_frequency(self):
        """The crystals drift apart while they warm up, so each point is compared with a reference before and after."""
        ok = True
        self.tx.command("direct 1", 5)
        before = first = self.difference(0)[0]
        for direct in (1, 0):
            for offset in OFFSETS_HZ:
                self.tx.command(f"direct {direct}", 5)
                found, tx_error = self.difference(offset)
                self.tx.command("direct 1", 5)
                after = self.difference(0)[0]
                rest = found - (before + after) / 2
                before = after
                good = abs(rest) < MEASURE_ERROR_HZ + RF_STEP_HZ / 2
                ok &= good
                print(f"  {'direct' if direct else 'whole kHz'} offset {offset:+d} Hz: planned error {tx_error:+d} Hz, "
                      f"unexplained {rest:+.0f} Hz{'' if good else '  FAIL'}")
        print(f"  crystal difference {first / CENTER_HZ * 1e9:.0f} ppb at the start, "
              f"{before / CENTER_HZ * 1e9:.0f} ppb at the end")
        return ok and abs(first) < CRYSTALS_PPM * CENTER_HZ / 1e6

    def test_level(self):
        self.need_floor()
        found = [self.play(step, 0, self.levels)[0][0] for step in range(TOP_STEP + 1)]
        print("  steps 0 to 8: " + " ".join(f"{x:.1f}" for x in found) + " dB")
        rises = all(b > a - LEVEL_TOLERANCE_DB for a, b in zip(found, found[1:]))
        seen = found[-1] > self.floor[0] + CARRIER_MIN_DB
        if not seen:
            print("  the tone at step 8 is too weak for a result")
        return rises and seen and found[-1] > found[0] + CARRIER_MIN_DB / 2

    def test_bus(self):
        self.need_floor()
        ok = True
        for first, second in BUS_CANDIDATES:
            self.tx.command(f"bus {first} {second}", 5)
            low, high = (self.play(step, 0, self.levels)[0] for step in (0, TOP_STEP))
            quiet = self.is_quiet(f"bus {first} {second} after the stop")
            print(f"  bus {first} {second}: step 0 tone {low[0]:.1f} carrier {low[1]:.1f} dB, "
                  f"step 8 tone {high[0]:.1f} carrier {high[1]:.1f} dB")
            ok &= quiet
            if (first, second) == BUS_DEFAULT:
                ok &= high[0] > self.floor[0] + CARRIER_MIN_DB
        self.tx.command("bus {} {}".format(*BUS_DEFAULT), 5)
        return ok

    def test_quiet(self):
        self.need_floor()
        ok = self.play(TOP_STEP, 0, self.levels)[0][0] > self.floor[0] + CARRIER_MIN_DB
        if not ok:
            print("  the tone at step 8 is too weak for a result")
        for mode in ("open", "stopped", "closed", "error"):
            self.tx.send(f"quiet {mode} {CENTER_HZ} {TOP_STEP} {QUIET_SECONDS}")
            self.tx.wait("QUIET", 10)
            ok &= self.is_quiet(mode)
            ok &= self.tx.done(QUIET_SECONDS + 10)[0]
        return ok

    def test_slots(self):
        ok = True
        for mode in ("normal", "silent", "late"):
            passed, lines = self.tx.command(f"play {mode} {CENTER_HZ} 0 5", 20)
            print("  " + mode + " " + find(lines, "SLOTS"))
            ok &= passed
        return ok

    def test_continuous(self):
        """The slot mode has a known hole, so it shows whether the measurement can see one."""
        def look(command):
            self.tx.send(command)
            self.tx.wait("OPEN", 10)
            time.sleep(0.5)
            found = [continuity.worst(self.capture()[0], CENTER_HZ - RX_HZ + TONE_HZ) for _ in range(CONTINUITY_CAPTURES)]
            passed, lines = self.tx.done(20)
            level, step = min(v[0] for v in found), max(v[1] for v in found)
            print(f"  {command.split()[0]}: lowest level {level:.3f}, largest phase step {step:.1f} degrees")
            return passed, lines, level, step
        _, _, hole, _ = look(f"play normal {CENTER_HZ} {TOP_STEP} {CONTINUITY_SECONDS}")
        passed, lines, level, step = look(f"continuous {CENTER_HZ} {TOP_STEP} {CONTINUITY_SECONDS}")
        print("  " + find(lines, "CONTINUOUS"))
        return passed and hole < HOLE_LEVEL < level and step < PHASE_STEP_MAX

    def test_soak(self):
        seconds = self.soak_seconds
        results = {}

        def run(board, command):
            try:
                results[board.name] = board.command(command, seconds + 60)
            except (Failure, serial.SerialException) as error:
                results[board.name] = (False, [str(error)])
        jobs = [threading.Thread(target=run, args=a) for a in
                ((self.rx, f"soak {seconds} {RX_HZ} {self.gain}"), (self.tx, f"play normal {CENTER_HZ} 0 {seconds}"))]
        for job in jobs:
            job.start()
        for job in jobs:
            job.join()
        for name, (passed, lines) in results.items():
            shown = [x for x in lines if x.startswith(("SOAK", "SLOTS", "ERROR", "no "))]
            print(f"  {name}: " + "\n    ".join(shown))
        return all(passed for passed, _ in results.values())


def flash(port, name, build):
    folder = build / name
    note(f"flash {name}")
    subprocess.run([sys.executable, "-m", "esptool", "--chip", "esp32s3", "-p", port, "write-flash", "@flash_args"],
                   cwd=folder, check=True)


def main():
    names = [n[5:] for n in dir(Bench) if n.startswith("test_")]
    order = ["pll", "slots", "quiet", "bus", "level", "frequency", "continuous", "soak"]
    assert sorted(names) == sorted(order)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rx-port", default=boards.port_path("rx"))
    parser.add_argument("--tx-port", default=boards.port_path("tx"))
    parser.add_argument("--reset", action="store_true", help="restart both boards first, one after the other")
    parser.add_argument("--flash", action="store_true", help="write the test programs first, which replaces the firmware")
    parser.add_argument("--build", type=pathlib.Path,
                        default=boards.BUILD)
    parser.add_argument("--gain", type=int, default=40, help="receive gain index")
    parser.add_argument("--soak-seconds", type=int, default=1800)
    parser.add_argument("--log", type=pathlib.Path, help="default: board-tests.log in the build directory")
    parser.add_argument("tests", nargs="*", help="any of: " + " ".join(order))
    args = parser.parse_args()
    if unknown := set(args.tests) - set(order):
        parser.error(f"unknown tests: {unknown}")
    build = pathlib.Path(args.build)
    try:
        boards.check_ports(args.rx_port, args.tx_port)
    except boards.WrongBoard as error:
        parser.error(str(error))
    if args.flash:
        flash(args.rx_port, "rx", build)
        flash(args.tx_port, "tx", build)

    failed = []
    with open(args.log or build / "board-tests.log", "w", buffering=1) as log:
        restart = args.reset or args.flash
        rx = Board("rx", args.rx_port, log, restart)
        tx = Board("tx", args.tx_port, log, restart)
        off = False
        try:
            for board in (rx, tx):
                board.ready() if restart else board.attach()
            bench = Bench(rx, tx, args.gain, args.soak_seconds)
            bench.need_floor()
            for name in args.tests or order:
                print(f"{name}:", flush=True)
                try:
                    ok = getattr(bench, "test_" + name)()
                except Failure as error:
                    print(f"  {error}")
                    ok = False
                    tx.reset()
                    tx.ready()
                print(f"{'PASS' if ok else 'FAIL'} {name}", flush=True)
                if not ok:
                    failed.append(name)
            off = bench.is_quiet("transmit board at the end")
            print(f"{'PASS' if off else 'FAIL'} transmitter off")
            print(f"bits above 19 seen in receive words: {bench.high_bits:08x}")
            if not off:
                failed.append("transmitter off")
        finally:
            if not off:
                tx.reset()
    print("board tests:", "FAIL " + " ".join(failed) if failed else "PASS")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
