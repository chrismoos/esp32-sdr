#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Sends single commands to one board and prints the answers. The board is reset before and after."""
import sys

import boards
import run


def main():
    name, commands = sys.argv[1], sys.argv[2:]
    ports = {n: boards.port_path(n) for n in boards.MAC}
    boards.check_ports(ports["rx"], ports["tx"])
    board = run.Board(name, ports[name], open(boards.BUILD / "talk.log", "w", buffering=1))
    try:
        board.ready()
        for command in commands:
            print(">", command)
            _, lines = board.command(command, 60)
            print("\n".join(x for x in lines if not x.startswith("W ")))
    finally:
        board.reset()


if __name__ == "__main__":
    main()
