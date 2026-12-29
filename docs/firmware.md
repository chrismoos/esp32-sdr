# Firmware

Both boards use the same firmware, and it must come from the same release as the SoapySDR module. A board with another
version is refused when the radio is opened. The host selects which board transmits.

## Prebuilt firmware

Each [release](https://github.com/chrismoos/esp32-sdr/releases) contains the firmware in `esp32-sdr.bin`. The
[quick start](../README.md#quick-start) describes how to write it with a browser.

The file can also be written with `esptool` 5. These commands install it on Ubuntu, where the second one takes effect in
the next terminal:

```
pipx install esptool
pipx ensurepath
```

This command installs it on macOS:

```
brew install esptool
```

This command writes the file, and it must be run once for each board. `PORT` is the serial port of the board, such as
`/dev/ttyACM0` on Ubuntu or `/dev/cu.usbmodem101` on macOS:

```
esptool --chip esp32s3 --port PORT write-flash 0x0 esp32-sdr.bin
```

The stored crystal error remains when the firmware is written again. The web flasher deletes it when **Erase all** is
selected.

This command lists the connected boards with their firmware:

```
cargo run --release -- list
```

## Building the firmware

These commands build the firmware with ESP-IDF 6.1 and write it to a board:

```
idf.py -C firmware/radio build
idf.py -C firmware/radio -p PORT flash
```
