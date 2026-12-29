# SPDX-License-Identifier: Apache-2.0
"""Checks that swapped, unknown and missing boards are refused, without any device."""
import os
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "boards"))
os.environ["RADIO_RX_MAC"] = "02:00:00:00:00:01"
os.environ["RADIO_TX_MAC"] = "02:00:00:00:00:02"
import boards  # noqa: E402

RX, TX = boards.port_path("rx"), boards.port_path("tx")
LINKS = {RX: "/dev/a", TX: "/dev/b"}
GOOD = {"/dev/a": boards.MAC["rx"], "/dev/b": boards.MAC["tx"]}


def refused(function, *args):
    try:
        function(*args)
    except boards.WrongBoard:
        return True
    return False


def main():
    def resolve(path):
        return LINKS.get(path, path)
    assert not refused(boards.check_ports, RX, TX, GOOD, resolve)
    assert refused(boards.check_ports, TX, RX, GOOD, resolve)
    assert refused(boards.check_ports, RX, RX, GOOD, resolve)
    assert refused(boards.check_ports, "/dev/a", "/dev/b", GOOD, resolve)
    assert refused(boards.check_ports, RX, TX, {"/dev/a": GOOD["/dev/b"], "/dev/b": GOOD["/dev/a"]}, resolve)
    assert refused(boards.check_ports, RX, TX, {}, resolve)
    line = "READY {} mac {} limit 3300"
    assert not refused(boards.check_program, "tx", line.format("tx", boards.MAC["tx"]))
    assert refused(boards.check_program, "tx", line.format("rx", boards.MAC["tx"]))
    assert refused(boards.check_program, "tx", line.format("tx", boards.MAC["rx"]))
    assert refused(boards.check_program, "tx", "READY tx limit 3300")
    boards.MAC["tx"] = ""
    assert refused(boards.check_ports, RX, TX, GOOD, resolve)
    print("boards: swapped, unknown and missing boards refused")


main()
