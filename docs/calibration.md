# Calibration

The crystal of each board has a different frequency error, which moves the carrier frequency and the sample rate. The
transmit board must be calibrated before the radio is used, unless `rate_error_ppb` is set to a value that was measured in
another way. This command searches for an LTE downlink carrier, measures the error against it, and stores the result on the
transmit board:

```
cargo run --release -- crystal --scan
```

The search covers 1930 to 1995 MHz and 2110 to 2200 MHz, and it takes about two minutes. When the center frequency of a
carrier in the area is known, `--carrier-mhz` skips the search:

```
cargo run --release -- crystal --carrier-mhz 1962.5
```

The command does not transmit, and it requires an antenna on the receive board. The stored value is used each time the radio
is opened, and it remains when the firmware is flashed again.

The error changes by several parts per million while the boards warm up, and the radio does not correct the change while it
is open. An application that requires an accurate carrier must open the radio again after the boards have been in use for
several minutes, with a new calibration or with `lte_reference_hz`.

When `lte_reference_hz` is set to the center frequency of a carrier, for example `1962500000`, the radio measures the error
again each time it is opened. This takes about 15 s when a value is stored. Opening fails when the carrier cannot be
received.
