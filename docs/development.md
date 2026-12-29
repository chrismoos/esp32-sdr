# Development

## Tests

`cargo test --release --workspace` tests the host software with two simulated boards. `make test` tests the firmware code on
the host and requires Python 3 with NumPy and pytest.

## Repository

This table shows the content of each directory:

| Directory | Content |
|---|---|
| `src` | Host library and the `esp32-sdr` command |
| `soapy` | SoapySDR module |
| `firmware` | Firmware of the boards |
| `dsp` | Signal processing and USB protocol of the firmware |
| `driver` | Radio driver for the ESP32-S3 |
| `sim` | Simulated boards for tests |
