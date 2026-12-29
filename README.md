# esp32-sdr

[![CI](https://github.com/chrismoos/esp32-sdr/actions/workflows/ci.yml/badge.svg)](https://github.com/chrismoos/esp32-sdr/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/chrismoos/esp32-sdr)](https://github.com/chrismoos/esp32-sdr/releases)
![ESP-IDF 6.1](https://img.shields.io/badge/ESP--IDF-6.1-red.svg)
![Rust 1.85+](https://img.shields.io/badge/rust-1.85%2B-orange.svg)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

esp32-sdr turns two ESP32-S3 boards into a software-defined radio. One board transmits and the other receives. Applications
use it with SoapySDR through the `esp32` driver.

TX and RX are timestamped. Received samples have a hardware time, and an application can set the time at which samples are
transmitted. The receive board follows the clock of the transmit board through a wire, so both directions use the same time.

This table shows the limits of the radio:

| Property | Value |
|---|---|
| Frequencies | 1845 to 2780 MHz |
| Signal width | up to 320 kHz |
| Sample rates | up to 1.2 MS/s |
| Samples | 8-bit I and Q |

## Applications

Below are some of the applications tested with this library:

- [136BTS](https://github.com/chrismoos/136-bts) runs a D-AMPS (IS-136) cell.
- [Osmocom](https://github.com/chrismoos/sdr-hal/blob/main/docs/applications.md#osmocom-gsm-and-edge) runs a GSM and EDGE
  cell with osmo-trx. The instructions are in the documentation of sdr-hal.

## Quick start

The radio requires two ESP32-S3 boards with a built-in USB port.

1. Connect GPIO 4 and GND of one board to GPIO 4 and GND of the other. Connect the built-in USB port of each board to the
   host, not a USB port behind a UART bridge. On Ubuntu, this command gives the user access to serial ports after the next
   login:

   ```
   sudo usermod -aG dialout $USER
   ```

2. Download `esp32-sdr.bin` from the [latest release](https://github.com/chrismoos/esp32-sdr/releases/latest), and write it
   to each board with the [web flasher](https://espressif.github.io/esptool-js/) from Espressif in Chrome or Edge. Select
   **Connect** and the serial port of the board, add the file with the flash address `0x0`, and select **Program**.
   [Firmware](docs/firmware.md) describes how to write the file from the command line.

3. Install the tools for the SoapySDR module. This command is for Ubuntu 24.04 and later:

   ```
   sudo apt install build-essential cmake git libsoapysdr-dev soapysdr-tools rustup
   ```

   This command is for macOS with Homebrew:

   ```
   brew install cmake rust soapysdr
   ```

4. Build and install the SoapySDR module. The source code must be from the same release as the firmware:

   ```
   git clone https://github.com/chrismoos/esp32-sdr
   cd esp32-sdr
   cmake -S soapy -B build/soapy
   cmake --build build/soapy
   sudo cmake --install build/soapy
   ```

5. Connect an antenna to the receive board and calibrate the radio against an LTE carrier. This takes about two minutes:

   ```
   cargo run --release -- crystal --scan
   ```

6. Open the radio:

   ```
   SoapySDRUtil --probe="driver=esp32"
   ```

Applications with SoapySDR support open the radio with the device arguments `driver=esp32`. The board with the lowest serial
number transmits, and `cargo run --release -- list` shows the role of each board.

A filter is recommended when transmitting below 2210 MHz. See [Unwanted copy](docs/soapy.md#unwanted-copy).

## Documentation

These pages describe the radio in detail:

- [Firmware](docs/firmware.md) describes how to update and build the firmware.
- [Calibration](docs/calibration.md) describes the crystal error and how to correct it.
- [SoapySDR module](docs/soapy.md) describes the device arguments, streams and gains.
- [Development](docs/development.md) describes the tests and the directories of the repository.

## License

esp32-sdr is available under the Apache License 2.0.
