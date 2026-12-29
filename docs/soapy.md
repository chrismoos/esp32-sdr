# SoapySDR module

The SoapySDR driver is `esp32`. The [quick start](../README.md#quick-start) describes how to install it.

## Choosing the boards

When two boards are connected, the one with the lowest serial number transmits. `tx_port` and `rx_port` select other boards
by serial port or USB serial number. When more than two boards are connected, both must be set.

## Device arguments

These arguments are optional:

| Argument | Default | Meaning |
|---|---|---|
| `tx_port`, `rx_port` | automatic | Select the boards by serial port or USB serial number. |
| `rate_error_ppb` | stored value | Sets the crystal error of the transmit board. |
| `lte_reference_hz` | none | Sets the center frequency of an LTE carrier. The radio measures the crystal error against it each time it is opened. |
| `tx_digital_gain_db` | 0 | Sets the gain of the TX samples from 0 to 20 dB. |
| `rx_digital_gain_db` | 12 | Sets the gain of the RX samples from 0 to 36 dB in steps of 6 dB. |
| `tx_lo_offset_hz` | automatic | Sets the distance of the TX oscillator from the carrier. |
| `usb_tx_limit_bytes_per_second` | 850000 | Limits the USB throughput to the transmit board. |
| `usb_rx_limit_bytes_per_second` | 850000 | Limits the USB throughput from the receive board. |

## Signal width

The USB limits set the width of the signal, and they must be lower than the throughput of the USB connection. This command
measures the throughput of a board that has the firmware in `firmware/speedtest`:

```
cargo run --release -- speed-test PORT
```

`tx_lo_offset_hz` reduces the width of the TX signal. At 125 kHz, the signal is 256 kHz wide.

## Log

The environment variable `ESP32_SDR_LOG` sets the log level to `error`, `warn`, `info`, `debug` or `trace`. The default is
`info`.

## Gain

The TX gain is from -37 to 12 dB, and the RX gain is from 0 to 82. Neither gain is calibrated.

The recommended TX gain for GSM and EDGE with osmo-trx is 10 dB, which is set with `dl-gain-override 10`. The highest gain
distorts the EDGE signal.

## Streams

The sample rate and the bandwidth cannot be changed while a stream in the same direction is active. The frequency and the
gain can be changed, but samples are lost during the change. RX reports an overflow, and TX sends nothing until the board is
ready.

The hardware information contains `rx_to_tx_delay_ns`. An application adds this number of nanoseconds to an RX time to get
the TX time that reaches the antenna at the same moment.

While the radio is open and TX is not active, the transmit board sends a weak carrier at 2440 MHz.

## Unwanted copy

Below 2210 MHz, the board makes the carrier by mixing two frequencies. Their difference is the carrier, and their sum is an
unwanted copy at 1.4 times the carrier frequency, for example at 2703 MHz for a carrier at 1931 MHz. A filter that
removes the copy is recommended.

## Use with sdr-hal

sdr-hal opens the radio with its SoapySDR backend. The SoapySDR module of sdr-hal selects the radio with these device
arguments, and it passes any other arguments to the `esp32` driver:

```
driver=sdrhal,kind=soapy,device=esp32
```
