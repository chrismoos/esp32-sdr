#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Checks a linked image: timed code and data in internal RAM, one path to the arming write, free sample banks."""
import bisect
import re
import subprocess
import sys

PREFIX = "xtensa-esp32s3-elf-"
# The timed functions behind each public function. A missing one was inlined, possibly into code in flash.
TIMED = {"s3r_rx_run": ["rx_interrupt", "engine_start", "_xt_medint3", "_Level3Vector"],
         "s3r_tx_run": ["play_slots", "exact_wait_measure", "wait_on", "done_seen", "arm_code", "arm_row", "arm_slot"],
         "s3r_tx_run_continuous": ["play_continuous", "unit_fill", "seam_fill", "arm_code", "arm_row", "arm_slot"]}
# These run only after a failed assertion or a crash.
COLD = {"__assert_func", "abort", "esp_system_abort", "panic_abort", "_esp_error_check_failed", "__stack_chk_fail"}
IRAM = (0x40370000, 0x403A0000)
ROM_TEXT = (0x40000000, 0x40060000)
FLASH = [(0x42000000, 0x44000000), (0x3C000000, 0x3E000000)]
ASSERT_SPAN = 9
# ARM_CODE_WORDS in tx_arm.h.
ARM_CODE_BYTES = 256
# EXACT_WAIT_MAX in tx_arm.c, and two one-cycle instructions as one word.
WAIT_ROW, NOP_PAIR = 32, 0xF03DF03D
BANK_START, BANK_END = 0x3FCB0000, 0x3FCE0000


def tool(name, *args):
    return subprocess.run([PREFIX + name, *args], check=True, capture_output=True, text=True).stdout


INSTRUCTION = re.compile(r"\s*([0-9a-f]+):\s+([0-9a-f]+)\s+(\S+)\s*(.*)")
BRANCH = re.compile(r"^(b[a-z0-9.]+|j|loop[a-z]*)$")


class Image:
    def __init__(self, path):
        self.path = path
        self.bodies = {}
        self.symbols = {}
        self.functions = []
        for line in tool("readelf", "-sW", path).splitlines():
            f = line.split()
            if len(f) < 8 or not re.fullmatch(r"\d+:", f[0]) or f[6] == "UND":
                continue
            address, size, kind, name = int(f[1], 16), int(f[2], 0), f[3], f[7]
            self.symbols.setdefault(name, address)
            if kind == "FUNC" and size:
                self.functions.append((address, size, name))
        self.functions.sort()
        self.starts = [f[0] for f in self.functions]
        self.words = {}
        section = None
        for line in tool("objdump", "-s", path).splitlines():
            m = re.match(r"\s([0-9a-f]{8}) ((?:[0-9a-f]{2,8} ){1,4})", line)
            if line.startswith("Contents of section"):
                section = line.split()[3].rstrip(":")
            elif m and section and (section.startswith((".iram", ".flash.text"))):
                data = bytes.fromhex(m[2].replace(" ", ""))
                for i in range(0, len(data) - 3, 4):
                    self.words[int(m[1], 16) + i] = int.from_bytes(data[i:i + 4], "little")

    def function_at(self, address):
        i = bisect.bisect_right(self.starts, address) - 1
        if i >= 0 and address < self.functions[i][0] + self.functions[i][1]:
            return self.functions[i]
        return None

    def decode(self, start, end):
        out = tool("objdump", "-d", "-z", f"--start-address={start}", f"--stop-address={end}", self.path)
        return {int(m[1], 16): (len(m[2]) // 2, m[3], m[4]) for m in map(INSTRUCTION.match, out.splitlines()) if m}

    def body(self, function):
        """Reachable instructions. Padding after a jump can mislead a linear decoder, so decoding restarts at targets."""
        address, size, _ = function
        if address in self.bodies:
            return self.bodies[address]
        end = address + size
        found, decoded, todo = {}, {}, [address]
        # The computed jump in arm_slot ends at this label.
        row_end = self.symbols.get("arm_row_end", 0)
        if address <= row_end < end:
            todo.append(row_end)
        while todo:
            at = todo.pop()
            if at not in decoded:
                decoded.update(self.decode(at, end))
            while at in decoded and at not in found and at < end:
                length, op, args = found[at] = decoded[at]
                target = re.search(r"([0-9a-f]{8}) <", args) if BRANCH.match(op) else None
                if target and address <= int(target[1], 16) < end:
                    todo.append(int(target[1], 16))
                if op in ("j", "jx", "ret", "ret.n", "retw", "retw.n"):
                    break
                if op.startswith("call") and any(f"<{name}>" in args for name in COLD):
                    break
                at += length
        self.bodies[address] = [(a, *found[a][1:]) for a in sorted(found)]
        return self.bodies[address]


def inside(address, area):
    return area[0] <= address < area[1]


def check_ram(image, errors):
    """Follows calls and literals from the timed functions."""
    todo, seen = [], set()
    for entry, names in TIMED.items():
        if entry not in image.symbols:
            continue
        for name in names:
            if name in image.symbols:
                todo.append((image.symbols[name], name))
            else:
                errors.append(f"timed function {name} is missing from the image")
    if not todo:
        errors.append("no timed function found")
    while todo:
        address, origin = todo.pop()
        function = image.function_at(address)
        key = function[0] if function else address
        if key in seen:
            continue
        seen.add(key)
        name = function[2] if function else origin
        if inside(address, ROM_TEXT):
            continue
        if not inside(address, IRAM):
            errors.append(f"{name} at {address:#x}, reached from {origin}, is outside internal RAM")
            continue
        if not function:
            continue
        body = image.body(function)
        for i, (_, op, args) in enumerate(body):
            target = None
            if op == "l32r":
                literal = int(args.split(",")[1].split()[0], 16)
                if not inside(literal, IRAM):
                    errors.append(f"{name} has a literal at {literal:#x} outside internal RAM")
                    continue
                target = image.words.get(literal)
            elif op.startswith(("call", "j")) and not op.startswith(("callx", "jx")):
                m = re.match(r"([0-9a-f]+)", args)
                target = int(m[1], 16) if m else None
            if target is None:
                continue
            called = image.function_at(target)
            if called and called[2] in COLD:
                continue
            if any(inside(target, area) for area in FLASH):
                # The texts of a failed assertion are loaded shortly before the call that reports it.
                following = next((x for x in body[i:i + ASSERT_SPAN] if x[1].startswith("call")), None)
                if inside(target, FLASH[1]) and following and "<__assert_func>" in following[2]:
                    continue
                errors.append(f"{name} refers to {target:#x} in flash" + (f" ({called[2]})" if called else ""))
            elif called and called[0] == target:
                todo.append((target, name))
    names = sorted(image.function_at(a)[2] for a in seen if image.function_at(a))
    print(f"timed functions checked: {', '.join(names)}")


def check_path(image, errors):
    """Between the end of the second wait loop and the arming write only the jump into the one-cycle row may branch."""
    players = [name for name in ("play_slots", "play_continuous") if name in image.symbols]
    if "arm_slot" not in image.symbols or not players:
        return
    body = image.body(image.function_at(image.symbols["arm_slot"]))
    branch = re.compile(r"^(b|j|call|loop|ret)")
    loops = [i for i, x in enumerate(body) if x[1].startswith("bgez")]
    first = loops[-1] if len(loops) == 2 else None
    stores = [i for i, x in enumerate(body) if x[1].startswith("s32i") and i > (first or 0)]
    if first is None or not stores:
        errors.append("arm_slot does not have the expected form")
        return
    arming = stores[0]
    path = body[first + 1:arming]
    jumps = [x for x in path if branch.match(x[1])]
    # A padding byte before the row can shift the decoder, so the row is compared as bytes.
    arm = body[arming][0]
    row = [image.words.get(a) for a in range(arm - 2 * WAIT_ROW, arm, 4)]
    if [x[1] for x in jumps] != ["jx"] or arm != image.symbols.get("arm_row_end") or arm % 4 or any(w != NOP_PAIR for w in row):
        errors.append(f"arm_slot has more than one path: {jumps}")
    function = image.function_at(image.symbols["arm_slot"])
    if function[1] + 3 > ARM_CODE_BYTES or any(x[1] == "l32r" for x in body):
        errors.append("arm_slot cannot run as a copy")
    print(f"arm_slot: {function[1]} bytes that can move, one path through one jx into {WAIT_ROW} one-cycle instructions")
    for name in players:
        calls = sum(1 for x in image.body(image.function_at(image.symbols[name]))
                    if x[1].startswith("call") and "<arm_code>" in x[2])
        if calls != 1:
            errors.append(f"{name} must reach the arming write through one copy")


def check_banks(image, path, errors):
    for line in tool("readelf", "-SW", path).splitlines():
        m = re.match(r"\s*\[\s*\d+\]\s+(\S+)\s+\S+\s+([0-9a-f]{8}) [0-9a-f]+ ([0-9a-f]+)\s+\S*\s*(\S*)", line)
        if not m:
            continue
        start, size = int(m[2], 16), int(m[3], 16)
        if size and start < BANK_END and start + size > BANK_START:
            errors.append(f"section {m[1]} lies in the sample banks")
    heap, iram = image.symbols["_heap_low_start"], image.symbols["_iram_end"]
    print(f"static data ends at {heap:#x}, {BANK_START - heap} bytes below the banks, code ends at {iram:#x}")
    start, end = image.symbols["soc_reserved_memory_region_start"], image.symbols["soc_reserved_memory_region_end"]
    if not any(s.startswith("reserved_region_s3r_sample_banks") and start <= a < end
               for s, a in image.symbols.items()):
        errors.append("the sample banks are not reserved from the heap")


def main():
    path = sys.argv[1]
    image, errors = Image(path), []
    check_ram(image, errors)
    check_path(image, errors)
    check_banks(image, path, errors)
    for error in errors:
        print("FAIL", error)
    print("image check:", "FAIL" if errors else "PASS", path)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
