# SPDX-License-Identifier: Apache-2.0
"""The two test boards, and checks that refuse swapped or unknown ones.

RADIO_RX_MAC and RADIO_TX_MAC hold the MAC addresses of the boards.
"""
import os
import pathlib

BUILD = pathlib.Path(os.environ.get("RADIO_BUILD_DIR", "/var/tmp/esp32-sdr-driver"))
MAC = {name: os.environ.get(f"RADIO_{name.upper()}_MAC", "").upper() for name in ("rx", "tx")}


class WrongBoard(Exception):
    pass


def port_path(name):
    return f"/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_{MAC[name]}-if00"


def usb_serials():
    """USB serial numbers from sysfs. The chip reports its MAC address there, and no port is opened."""
    from serial.tools import list_ports
    return {p.device: p.serial_number for p in list_ports.comports()}


def check_ports(rx_port, tx_port, serials=None, resolve=os.path.realpath):
    serials = usb_serials() if serials is None else serials
    for name, port in (("rx", rx_port), ("tx", tx_port)):
        if not port.startswith("/dev/serial/by-id/"):
            raise WrongBoard(f"{name}: use a path in /dev/serial/by-id, not {port}")
        found = (serials.get(resolve(port)) or "none").upper()
        if not MAC[name]:
            raise WrongBoard(f"{name}: set RADIO_{name.upper()}_MAC to the MAC address of the board")
        if found != MAC[name]:
            raise WrongBoard(f"{name}: {port} has MAC address {found}, expected {MAC[name]}")


def check_program(name, line):
    """Checks the first line of a test program, which holds the program name and the MAC address from the fuses."""
    words = line.split()
    if len(words) < 4 or words[1] != name or words[3].upper() != MAC[name]:
        raise WrongBoard(f"{name}: unexpected program or board: {line}")
