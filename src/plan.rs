//! Sample rates and carrier frequencies that the boards can produce.

use std::ops::RangeInclusive;

use crate::error::Error;
use crate::link::OVERHEAD_BYTES;

/// Ticks per second of the radio's time.
pub const TICK_HZ: u64 = 240_000_000;
pub(crate) const WIRE_RATES_HZ: [u32; 5] = [125_000, 250_000, 320_000, 400_000, 500_000];
pub(crate) const WIRE_PASSBAND: f64 = 0.4;
pub(crate) const RATE_PASSBAND: f64 = 0.45;
pub(crate) const RATE_MAX_HZ: f64 = 1.2e6;
pub(crate) const PPB: f64 = 1e9;
pub(crate) const MAX_RATE_ERROR_PPB: i32 = 25_000;
/// `IQB_RX_MIX_HZ` and `IQB_TX_MIX_HZ`, the steps in which the boards can move the center.
const MIXER_STEP_HZ: f64 = 62_500.0;
/// The receiver's oscillator leaks into its own output. At this distance the leak is outside every link rate.
const LEAK_DISTANCE_STEPS: i8 = 5;
/// `IQB_TX_MIX_MAX`.
const TX_MIXER_STEPS_MAX: i8 = 2;
/// The transmit board's last filter is flat up to this distance from the oscillator.
const TX_EDGE_MAX_HZ: f64 = 255e3;
pub(crate) const HZ_PER_MHZ: f64 = 1e6;
const HZ_PER_KHZ: f64 = 1e3;
const BYTES_PER_SAMPLE: f64 = 2.0;
const BLOCK_SECONDS: f64 = 0.002;
const BLOCK_SAMPLES_MAX: f64 = 512.0;
const BLOCK_HEADER_BYTES: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Rate {
    pub numerator: u64,
    pub denominator: u64,
}

const GSM_RATES: [Rate; 2] = [
    Rate {
        numerator: 1_625_000,
        denominator: 6,
    },
    Rate {
        numerator: 3_250_000,
        denominator: 3,
    },
];
const DENOMINATOR_MAX: u64 = 1000;
const RATE_TOLERANCE_HZ: f64 = 1e-3;

impl Rate {
    /// The simplest fraction within 1 mHz. 270833 Hz is taken as the GSM symbol rate, 1625000 / 6 Hz,
    /// and 1083333 Hz as four times that.
    pub fn from_hz(hz: f64) -> Result<Self, Error> {
        crate::check::positive_hz(hz, "sample rate")?;
        if let Some(rate) = GSM_RATES
            .into_iter()
            .find(|rate| (hz - rate.hz()).abs() < 0.5)
        {
            return Ok(rate);
        }
        (1..=DENOMINATOR_MAX)
            .map(|denominator| Self {
                numerator: (hz * denominator as f64).round() as u64,
                denominator,
            })
            .find(|rate| rate.numerator > 0 && (rate.hz() - hz).abs() < RATE_TOLERANCE_HZ)
            .ok_or_else(|| {
                Error::invalid_setting(format!("the sample rate {hz} Hz is not a simple fraction"))
            })
    }

    pub fn hz(self) -> f64 {
        self.numerator as f64 / self.denominator as f64
    }
}

pub(crate) fn ticks_per_wire_sample(wire_hz: u32) -> u64 {
    TICK_HZ / u64::from(wire_hz)
}

pub(crate) fn link_bytes_per_second(wire_hz: u32) -> f64 {
    let wire_hz = f64::from(wire_hz);
    let block = (wire_hz * BLOCK_SECONDS).min(BLOCK_SAMPLES_MAX);
    wire_hz * (BYTES_PER_SAMPLE + (OVERHEAD_BYTES + BLOCK_HEADER_BYTES) as f64 / block)
}

/// The highest rate in whole kHz that keeps its full bandwidth at a USB limit. The rounding leaves
/// room for the oscillator's tuning steps.
fn highest_rate_hz(link_limit_bytes_per_second: f64) -> Option<f64> {
    widest_wire_rate(link_limit_bytes_per_second).map(|wire_hz| {
        let rate_khz = f64::from(wire_hz) * WIRE_PASSBAND / RATE_PASSBAND / HZ_PER_KHZ;
        rate_khz.floor() * HZ_PER_KHZ
    })
}

fn widest_wire_rate(link_limit_bytes_per_second: f64) -> Option<u32> {
    WIRE_RATES_HZ
        .into_iter()
        .rev()
        .find(|&wire_hz| link_bytes_per_second(wire_hz) <= link_limit_bytes_per_second)
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Signal {
    pub rate: Rate,
    pub bandwidth_hz: Option<f64>,
    pub lo_offset_hz: Option<f64>,
    pub link_limit_bytes_per_second: f64,
}

struct Placement {
    wire_hz: u32,
    steps: i8,
    half_width_hz: f64,
}

/// The part of the transmit offset that the board's mixer does not cover.
fn host_shift_hz(distance_hz: f64, steps: i8) -> f64 {
    (distance_hz - f64::from(steps) * MIXER_STEP_HZ).abs()
}

impl Signal {
    fn wanted_half_width_hz(&self) -> f64 {
        let usable = self.rate.hz() * RATE_PASSBAND;
        self.bandwidth_hz.map_or(usable, |hz| usable.min(hz / 2.0))
    }

    fn half_width_hz(&self) -> f64 {
        let wanted = self.wanted_half_width_hz();
        highest_rate_hz(self.link_limit_bytes_per_second)
            .map_or(wanted, |hz| wanted.min(hz * RATE_PASSBAND))
    }

    pub fn warn_when_limited(&self, direction: &str) {
        let (wanted, held) = (self.wanted_half_width_hz(), self.half_width_hz());
        let warn = |held: f64, reason: String| {
            log::warn!(
                "{direction}: only the middle {:.0} kHz of {:.0} kHz contain signal, because {reason}",
                2.0 * held / 1e3,
                2.0 * wanted / 1e3
            );
        };
        let offset_hz = self.lo_offset_hz.unwrap_or(0.0);
        let narrowed = match self.place_offset(offset_hz.abs(), WIRE_RATES_HZ[0]) {
            Some(_) => None,
            None => self.narrow_for_offset(offset_hz.abs()),
        };
        if let Some(placement) = narrowed {
            warn(
                placement.half_width_hz,
                format!("the TX LO offset is {:.1} kHz", offset_hz / 1e3),
            );
        } else if held < wanted {
            let limit = self.link_limit_bytes_per_second / 1e3;
            warn(held, format!("the USB limit is {limit:.0} kB/s"));
        }
    }

    /// The lowest wire rate that works with the offset, where the board shifts as much as it can.
    fn place_offset(&self, distance_hz: f64, lowest_hz: u32) -> Option<Placement> {
        let half_width_hz = self.half_width_hz();
        WIRE_RATES_HZ
            .into_iter()
            .filter(|&wire_hz| wire_hz >= lowest_hz && self.fits_link(wire_hz))
            .find_map(|wire_hz| {
                (0..=TX_MIXER_STEPS_MAX)
                    .filter(|&steps| steps == 0 || half_width_hz + distance_hz <= TX_EDGE_MAX_HZ)
                    .filter(|&steps| {
                        let needed_hz = half_width_hz + host_shift_hz(distance_hz, steps);
                        f64::from(wire_hz) * WIRE_PASSBAND >= needed_hz
                    })
                    .min_by(|&a, &b| {
                        host_shift_hz(distance_hz, a).total_cmp(&host_shift_hz(distance_hz, b))
                    })
                    .map(|steps| Placement {
                        wire_hz,
                        steps,
                        half_width_hz,
                    })
            })
    }

    /// The placement that keeps the most signal, unless the application set a bandwidth that the
    /// link could hold.
    fn narrow_for_offset(&self, distance_hz: f64) -> Option<Placement> {
        if (self.bandwidth_hz).is_some_and(|hz| hz / 2.0 <= self.half_width_hz()) {
            return None;
        }
        (0..=TX_MIXER_STEPS_MAX)
            .flat_map(|steps| WIRE_RATES_HZ.map(|wire_hz| (steps, wire_hz)))
            .filter(|&(_, wire_hz)| self.fits_link(wire_hz))
            .map(|(steps, wire_hz)| Placement {
                wire_hz,
                steps,
                half_width_hz: f64::from(wire_hz) * WIRE_PASSBAND
                    - host_shift_hz(distance_hz, steps),
            })
            .filter(|placement| {
                placement.half_width_hz > 0.0
                    && (placement.steps == 0
                        || placement.half_width_hz + distance_hz <= TX_EDGE_MAX_HZ)
            })
            .max_by(|a, b| a.half_width_hz.total_cmp(&b.half_width_hz))
    }

    fn wire_rate(&self) -> Option<u32> {
        let above_link = f64::from(self.widest_wire_rate()?) < self.rate.hz();
        WIRE_RATES_HZ.into_iter().find(|&wire_hz| {
            self.fits_link(wire_hz)
                && (above_link || f64::from(wire_hz) >= self.rate.hz())
                && f64::from(wire_hz) * WIRE_PASSBAND >= self.half_width_hz()
        })
    }

    /// The transmit oscillator's offset from the carrier, the lowest wire rate from `lowest_hz` on
    /// that works with it, and the mixer steps for an oscillator below the carrier. The host moves
    /// the samples by what the board does not.
    fn transmit_offset(&self, lowest_hz: u32) -> Result<(f64, u32, i8), Error> {
        let half_width_hz = self.half_width_hz();
        let Some(offset_hz) = self.lo_offset_hz else {
            let board_hz = f64::from(TX_MIXER_STEPS_MAX) * MIXER_STEP_HZ;
            return Ok(if half_width_hz <= board_hz {
                (-board_hz, lowest_hz, TX_MIXER_STEPS_MAX)
            } else {
                (0.0, lowest_hz, 0)
            });
        };
        let distance_hz = offset_hz.abs();
        let placement = self
            .place_offset(distance_hz, lowest_hz)
            .or_else(|| self.narrow_for_offset(distance_hz))
            .ok_or_else(|| {
                Error::invalid_setting(format!(
                    "a TX LO offset of {offset_hz:.0} Hz does not fit a signal of {:.0} kHz at the USB limit of {:.0} kB/s. \
                     A smaller TX bandwidth leaves more room",
                    2.0 * half_width_hz / 1e3,
                    self.link_limit_bytes_per_second / 1e3
                ))
            })?;
        let below = if offset_hz < 0.0 { 1 } else { -1 };
        Ok((offset_hz, placement.wire_hz, below * placement.steps))
    }

    fn fits_link(&self, wire_hz: u32) -> bool {
        link_bytes_per_second(wire_hz) <= self.link_limit_bytes_per_second
    }

    fn widest_wire_rate(&self) -> Option<u32> {
        widest_wire_rate(self.link_limit_bytes_per_second)
    }

    pub fn check(&self, direction: &str) -> Result<(), Error> {
        if self.widest_wire_rate().is_none() {
            return Err(Error::invalid_setting(format!(
                "the USB limit allows {:.0} kB/s, and the lowest rate on the link needs {:.0} kB/s",
                self.link_limit_bytes_per_second / 1e3,
                link_bytes_per_second(WIRE_RATES_HZ[0]) / 1e3
            )));
        }
        if self.rate.hz() > RATE_MAX_HZ {
            return Err(Error::invalid_setting(format!(
                "{direction} sample rate {:.0} Hz is above the highest rate of {RATE_MAX_HZ:.0} Hz",
                self.rate.hz()
            )));
        }
        Ok(())
    }

    /// Chooses the local oscillator and the wire rate for a carrier. With `mixer`, the oscillator is
    /// kept `LEAK_DISTANCE_STEPS` away from the carrier, and the board moves the center back. Without
    /// it, the transmit offset applies.
    pub fn tune(
        &self,
        direction: &str,
        frequency_hz: f64,
        range_mhz: &RangeInclusive<u16>,
        mixer: bool,
    ) -> Result<Tuning, Error> {
        crate::check::positive_hz(frequency_hz, "frequency")?;
        self.check(direction)?;
        let range =
            f64::from(*range_mhz.start()) * HZ_PER_MHZ..=f64::from(*range_mhz.end()) * HZ_PER_MHZ;
        let nearest = frequency_hz.round();
        if !range.contains(&nearest) {
            return Err(Error::invalid_setting(format!(
                "{direction} frequency {frequency_hz:.0} Hz is outside {} to {} MHz",
                range_mhz.start(),
                range_mhz.end()
            )));
        }
        let lowest_hz = self.wire_rate().ok_or_else(|| {
            Error::invalid_setting(format!(
                "{direction}: no link rate holds {:.0} kHz at the USB limit of {:.0} kB/s",
                2.0 * self.half_width_hz() / 1e3,
                self.link_limit_bytes_per_second / 1e3
            ))
        })?;
        let (offset_hz, wire_hz, steps) = if mixer {
            let distance_hz = f64::from(LEAK_DISTANCE_STEPS) * MIXER_STEP_HZ;
            (-distance_hz, lowest_hz, LEAK_DISTANCE_STEPS)
        } else {
            self.transmit_offset(lowest_hz)?
        };
        let (lo_hz, mixer_steps) = if range.contains(&(nearest + offset_hz)) {
            (nearest + offset_hz, steps)
        } else if mixer || self.lo_offset_hz.is_none() {
            (nearest - offset_hz, -steps)
        } else {
            return Err(Error::invalid_setting(format!(
                "a TX LO offset of {offset_hz:.0} Hz from {frequency_hz:.0} Hz is outside {} to {} MHz",
                range_mhz.start(),
                range_mhz.end()
            )));
        };
        Ok(Tuning {
            frequency_hz,
            lo_hz: lo_hz as u32,
            mixer_steps,
            wire_hz,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Tuning {
    pub frequency_hz: f64,
    pub lo_hz: u32,
    pub mixer_steps: i8,
    pub wire_hz: u32,
}

impl Tuning {
    pub fn mixer_hz(&self) -> f64 {
        f64::from(self.mixer_steps) * MIXER_STEP_HZ
    }

    pub fn offset_hz(&self, lo_offset_hz: f64) -> f64 {
        self.frequency_hz - f64::from(self.lo_hz) - lo_offset_hz
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMIT: f64 = 850e3;
    const RANGE: RangeInclusive<u16> = 1845..=2780;
    fn signal(rate_hz: f64, bandwidth_hz: Option<f64>) -> Signal {
        Signal {
            rate: Rate::from_hz(rate_hz).unwrap(),
            bandwidth_hz,
            lo_offset_hz: None,
            link_limit_bytes_per_second: LIMIT,
        }
    }

    #[test]
    fn rates_are_exact_fractions() {
        let fraction = |hz| {
            let rate = Rate::from_hz(hz).unwrap();
            (rate.numerator, rate.denominator)
        };
        assert_eq!(fraction(48_600.0), (48_600, 1));
        assert_eq!(fraction(270_833.0), (1_625_000, 6));
        assert_eq!(fraction(1_625_000.0 / 6.0), (1_625_000, 6));
        assert_eq!(fraction(1_083_333.0), (3_250_000, 3));
        assert_eq!(fraction(6_500_000.0 / 6.0), (3_250_000, 3));
        assert_eq!(fraction(100_000.25), (400_001, 4));
        assert!(Rate::from_hz(0.0).is_err());
    }

    #[test]
    fn a_carrier_uses_the_lowest_wire_rate_that_holds_the_signal() {
        for (rate, bandwidth, wire_hz) in [
            (48_600.0, None, 125_000),
            (48_600.0, Some(30e3), 125_000),
            (270_833.0, None, 320_000),
            (270_833.0, Some(200e3), 320_000),
        ] {
            for hz in [1845e6, 1930.2e6, 1960.0314159e6, 2780e6] {
                let tuning = signal(rate, bandwidth)
                    .tune("TX", hz, &RANGE, false)
                    .unwrap();
                assert_eq!(tuning.wire_hz, wire_hz, "{rate} {hz}");
                let offset_hz = tuning.offset_hz(0.0).abs();
                assert!((offset_hz - 125e3).abs() <= 0.5, "{rate} {hz}");
            }
        }
        for hz in [900e6, 1844.9e6, 2780.1e6] {
            assert!(
                signal(48_600.0, None)
                    .tune("TX", hz, &RANGE, false)
                    .is_err(),
                "{hz}"
            );
        }
    }

    #[test]
    fn the_receive_oscillator_stays_away_from_the_carrier() {
        let signal = signal(highest_rate_hz(LIMIT).unwrap(), None);
        for (hz, lo_hz) in [
            (1845e6, 1_845_312_500),
            (1845.3e6, 1_845_612_500),
            (1851.96e6, 1_851_647_500),
            (2780e6, 2_779_687_500),
        ] {
            let tuning = signal.tune("RX", hz, &RANGE, true).unwrap();
            assert_eq!(tuning.lo_hz, lo_hz, "{hz}");
            assert!(tuning.offset_hz(tuning.mixer_hz()).abs() < 1.0, "{hz}");
        }
        assert!(signal.tune("RX", 1844e6, &RANGE, true).is_err());
    }

    #[test]
    fn the_transmit_oscillator_leaves_a_narrow_signal() {
        for (bandwidth_hz, hz, lo_hz, steps) in [
            (Some(50e3), 1939.53e6, 1_939_405_000, 2),
            (Some(50e3), 1845e6, 1_845_125_000, -2),
            (Some(200e3), 1939.53e6, 1_939_405_000, 2),
            (Some(200e3), 1845e6, 1_845_125_000, -2),
            (None, 1939.53e6, 1_939_530_000, 0),
        ] {
            let signal = signal(777_600.0, bandwidth_hz);
            let tuning = signal.tune("TX", hz, &RANGE, false).unwrap();
            assert_eq!(
                (tuning.lo_hz, tuning.mixer_steps),
                (lo_hz, steps),
                "{bandwidth_hz:?} {hz}"
            );
            assert_eq!(tuning.offset_hz(0.0), hz - f64::from(lo_hz));
            if bandwidth_hz == Some(50e3) {
                assert_eq!(tuning.wire_hz, 125_000);
            }
        }
    }

    #[test]
    fn a_configured_transmit_offset_is_used_or_refused() {
        let lo_hz = |bandwidth_hz, offset_hz| {
            Signal {
                lo_offset_hz: Some(offset_hz),
                ..signal(777_600.0, Some(bandwidth_hz))
            }
            .tune("TX", 1939.53e6, &RANGE, false)
            .map(|tuning| tuning.lo_hz)
        };
        assert_eq!(lo_hz(50e3, 60e3).unwrap(), 1_939_590_000);
        assert_eq!(lo_hz(50e3, -60e3).unwrap(), 1_939_470_000);
        assert_eq!(lo_hz(50e3, 0.0).unwrap(), 1_939_530_000);
        assert_eq!(lo_hz(200e3, 20e3).unwrap(), 1_939_550_000);
        assert_eq!(lo_hz(200e3, 100e3).unwrap(), 1_939_630_000);
        assert_eq!(lo_hz(320e3, -125e3).unwrap(), 1_939_405_000);
        assert!(lo_hz(300e3, -125e3).is_err());
        assert_eq!(lo_hz(250e3, -125e3).unwrap(), 1_939_405_000);
        assert!(lo_hz(200e3, 200e3).is_err());
        let near_a_board_step = Signal {
            lo_offset_hz: Some(-100e3),
            ..signal(777_600.0, Some(50e3))
        };
        let tuning = near_a_board_step
            .tune("TX", 1939.53e6, &RANGE, false)
            .unwrap();
        assert_eq!((tuning.wire_hz, tuning.mixer_steps), (125_000, 2));
        let below_the_range = Signal {
            lo_offset_hz: Some(-60e3),
            ..signal(777_600.0, Some(50e3))
        };
        assert!(below_the_range.tune("TX", 1845e6, &RANGE, false).is_err());
    }

    #[test]
    fn a_configured_transmit_offset_narrows_a_signal_without_a_bandwidth() {
        let place = |offset_hz| {
            Signal {
                lo_offset_hz: Some(offset_hz),
                ..signal(1_083_333.0, None)
            }
            .tune("TX", 1931e6, &RANGE, false)
            .map(|tuning| (tuning.lo_hz, tuning.wire_hz, tuning.mixer_steps))
        };
        assert_eq!(place(-62.5e3).unwrap(), (1_930_937_500, 400_000, 1));
        assert_eq!(place(-125e3).unwrap(), (1_930_875_000, 320_000, 2));
        assert_eq!(place(125e3).unwrap(), (1_931_125_000, 320_000, -2));
        assert!(place(-1e6).is_err());
    }

    #[test]
    fn a_rate_above_the_link_rate_keeps_what_the_link_holds() {
        let wire_hz = |rate, bandwidth| {
            let signal = signal(rate, bandwidth);
            signal.check("TX").unwrap();
            signal
                .tune("TX", 1931.005e6, &RANGE, false)
                .unwrap()
                .wire_hz
        };
        for rate in [400e3, 450e3, 1_083_333.0, 1.2e6] {
            assert_eq!(wire_hz(rate, None), 400_000, "{rate}");
        }
        assert_eq!(wire_hz(1_083_333.0, Some(1e6)), 400_000);
        assert_eq!(wire_hz(1_083_333.0, Some(250e3)), 320_000);
        assert_eq!(wire_hz(350e3, Some(100e3)), 400_000);
        assert!(2.0 * signal(1.2e6, None).half_width_hz() > 319e3);
    }

    #[test]
    fn rates_and_limits_that_cannot_work_are_refused() {
        let error = signal(1.3e6, Some(200e3)).check("TX").unwrap_err();
        assert!(error.to_string().contains("1200000"), "{error}");
        let slow = Signal {
            link_limit_bytes_per_second: 100e3,
            ..signal(48_600.0, None)
        };
        assert!(slow.check("TX").is_err());
    }
}
