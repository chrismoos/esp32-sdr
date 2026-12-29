//! Measures the transmit board's crystal against an LTE carrier.
//!
//! The receive board follows the frame pulse, so its recordings are on the transmit board's time,
//! and the error found in them is the transmit board's.

use std::ops::RangeInclusive;

use log::{debug, info};

use crate::dsp::RationalResampler;
use crate::error::{Error, ErrorKind};
use crate::lte::{self, Cell};
use crate::pair::{Pair, Recording, RxSettings};
use crate::plan::{MAX_RATE_ERROR_PPB, PPB, Tuning};
use crate::radio::RadioOptions;
use crate::rx::GAIN_MAX;

const HZ_PER_MHZ: f64 = 1e6;
/// `IQB_RX_MID_HZ` in iqb_dsp.h.
const RECORD_HZ: u32 = 2_000_000;
const RATE_RATIO: (usize, usize) = (24, 25);
const PASSBAND_HZ: f64 = 900_000.0;
const SEARCH_SAMPLES: u32 = 320_000;
/// `IQB_RECORD_SAMPLES_MAX` in iqb_rx.h.
const MEASURE_SAMPLES: u32 = 1_600_000;
/// LTE carrier frequencies are multiples of this.
const RASTER_HZ: f64 = 100_000.0;
/// Downlinks of bands 2 and 25, and of bands 4 and 66.
const SCAN_BANDS_MHZ: [RangeInclusive<u16>; 2] = [1931..=1994, 2111..=2199];
const SCAN_REACH_HZ: f64 = 550_000.0;
/// 30 parts per million at 2 GHz.
const TUNED_REACH_HZ: f64 = 60_000.0;
/// Error of the rate that the receive board gets from the 12.5 ns steps of the pulse times.
const PULSE_RATE_PPB: f64 = 2.0;
const AGREEMENT_PPB: f64 = 4_000.0;
const ROUNDS: usize = 4;
/// Below this, a measurement is accurate enough to correct the error without another one.
const SETTLED_PPB: f64 = 1_000.0;

const DIGITAL_STEPS: u8 = 2;
const GAIN_FIRST: u8 = 40;
const GAIN_STEP: u8 = 15;
const GAIN_TRIES: usize = 4;
const RECORD_TRIES: usize = 3;
const CLIPPED: u8 = 126;
const CLIPPED_MAX: f64 = 0.01;
const RMS_MIN: f32 = 6.0;

/// The LTE downlink carrier that [`measure_crystal_error`] compares the crystal with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LteCarrier {
    /// The carrier with this center frequency in Hz, a multiple of 100 kHz.
    Center(f64),
    /// The strongest carrier from 1930 to 1995 MHz, or from 2110 to 2200 MHz when there is none.
    /// The scan takes several minutes.
    Scan,
}

/// Result of [`measure_crystal_error`].
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct CrystalError {
    /// Error of the transmit board's crystal in parts per billion, positive when it runs fast. This
    /// is the value for [`RadioOptions::rate_error_ppb`].
    pub rate_error_ppb: f64,
    /// Standard error of `rate_error_ppb`. It does not include an error of the base station.
    pub uncertainty_ppb: f64,
    /// Center frequency of the carrier.
    pub carrier_hz: f64,
}

/// Measures the transmit board's crystal error, beginning with the one in the options, and stores
/// it on the board. The transmit board only sends frame pulses meanwhile, and the receive board requires an antenna.
pub fn measure_crystal_error(
    options: &RadioOptions,
    carrier: LteCarrier,
) -> Result<CrystalError, Error> {
    let pair = options.open_pair()?;
    measure(&pair, carrier)
}

pub(crate) fn measure(pair: &Pair, carrier: LteCarrier) -> Result<CrystalError, Error> {
    if let LteCarrier::Center(hz) = carrier {
        crate::check::positive_hz(hz, "LTE carrier frequency")?;
        if hz % RASTER_HZ != 0.0 {
            return Err(Error::invalid_setting(format!(
                "an LTE center frequency is a multiple of 100 kHz, got {hz} Hz"
            )));
        }
    }
    pair.wait_for_pulses()?;
    let mut recorder = Recorder {
        pair,
        gain: GAIN_FIRST,
    };
    let carrier_hz = match carrier {
        LteCarrier::Center(hz) => hz,
        LteCarrier::Scan => recorder.scan()?,
    };
    for _ in 0..ROUNDS {
        let residual = recorder.measure(carrier_hz)?;
        pair.log_temperatures();
        let applied = pair.rate_error_ppb();
        info!(
            "crystal: {:+.0} ppb remain with a correction of {applied} ppb (standard error {:.0} ppb)",
            residual.ppb, residual.uncertainty_ppb
        );
        let corrected = applied + residual.ppb.round() as i32;
        if corrected.abs() > MAX_RATE_ERROR_PPB {
            return Err(failed(format!(
                "a crystal error of {corrected} ppb is outside {MAX_RATE_ERROR_PPB} ppb"
            )));
        }
        let settled = residual.ppb.abs() <= SETTLED_PPB;
        pair.set_rate_error(corrected, settled)?;
        if settled {
            return Ok(CrystalError {
                rate_error_ppb: corrected.into(),
                uncertainty_ppb: residual.uncertainty_ppb,
                carrier_hz,
            });
        }
    }
    Err(failed(format!(
        "the crystal error did not settle within {SETTLED_PPB} ppb in {ROUNDS} measurements"
    )))
}

fn failed(reason: impl Into<String>) -> Error {
    Error::new(ErrorKind::Backend, reason.into())
}

struct Residual {
    ppb: f64,
    uncertainty_ppb: f64,
}

struct Samples {
    iq: Vec<num_complex::Complex32>,
    center_hz: f64,
    clock_ppb: f64,
}

impl Samples {
    fn new(recording: &Recording, lo_hz: u32) -> Self {
        let (up, down) = RATE_RATIO;
        let mut iq = Vec::new();
        RationalResampler::new(up, down, RECORD_HZ.into(), PASSBAND_HZ)
            .process_into(&lte::samples(&recording.iq), &mut iq);
        Self {
            iq,
            center_hz: f64::from(lo_hz) + recording.lo_offset_hz,
            clock_ppb: recording.clock_ppb,
        }
    }
}

fn residual(
    cells: &[Cell],
    samples: &Samples,
    known_hz: Option<f64>,
) -> Result<(f64, Residual), Error> {
    let measured = lte::measure(&samples.iq, cells).ok_or_else(|| {
        failed(format!(
            "no usable LTE carrier near {:.1} MHz",
            known_hz.unwrap_or(samples.center_hz) / HZ_PER_MHZ
        ))
    })?;
    let center_hz = samples.center_hz;
    let clock_ppb = measured.clock_ppb - samples.clock_ppb;
    let offset_hz = measured.offset_hz * (1.0 + samples.clock_ppb / PPB);
    let actual_hz = center_hz * (1.0 + clock_ppb / PPB);
    let carrier_hz =
        known_hz.unwrap_or_else(|| ((actual_hz + offset_hz) / RASTER_HZ).round() * RASTER_HZ);
    let ppb = (carrier_hz - center_hz - offset_hz) / center_hz * PPB;
    if (ppb - clock_ppb).abs() > AGREEMENT_PPB {
        return Err(failed(format!(
            "the signal near {:.1} MHz has a frequency error of {ppb:.0} ppb and a timing error of {clock_ppb:.0} ppb, \
             which do not belong to the same crystal",
            carrier_hz / HZ_PER_MHZ
        )));
    }
    Ok((
        carrier_hz,
        Residual {
            ppb,
            uncertainty_ppb: (measured.uncertainty_hz / center_hz * PPB).hypot(PULSE_RATE_PPB),
        },
    ))
}

struct Recorder<'a> {
    pair: &'a Pair,
    gain: u8,
}

impl Recorder<'_> {
    fn record(&self, tuning: Tuning, samples: u32) -> Result<Recording, Error> {
        let settings = RxSettings {
            tuning,
            gain: self.gain,
            digital_steps: DIGITAL_STEPS,
        };
        let mut tries = 1;
        loop {
            match self.pair.record(&settings, samples) {
                Err(error) if error.kind() == ErrorKind::Protocol && tries < RECORD_TRIES => {
                    debug!("crystal: {error}");
                    tries += 1;
                }
                recorded => return recorded,
            }
        }
    }

    fn record_adjusted(&mut self, tuning: Tuning, samples: u32) -> Result<Samples, Error> {
        let mut recorded = self.record(tuning, SEARCH_SAMPLES)?;
        for _ in 1..GAIN_TRIES {
            let gain = adjusted_gain(self.gain, &recorded.iq);
            if gain == self.gain {
                break;
            }
            self.gain = gain;
            recorded = self.record(tuning, SEARCH_SAMPLES)?;
        }
        if samples != SEARCH_SAMPLES {
            recorded = self.record(tuning, samples)?;
        }
        Ok(Samples::new(&recorded, tuning.lo_hz))
    }

    fn scan(&mut self) -> Result<f64, Error> {
        const REACH_HZ: RangeInclusive<f64> = -SCAN_REACH_HZ..=SCAN_REACH_HZ;
        for band in SCAN_BANDS_MHZ {
            info!(
                "crystal: scanning {} to {} MHz for LTE carriers",
                band.start(),
                band.end()
            );
            let mut found: Vec<(u16, Cell)> = Vec::new();
            for mhz in band {
                let samples =
                    self.record_adjusted(tuning(f64::from(mhz) * HZ_PER_MHZ), SEARCH_SAMPLES)?;
                if let Some(&cell) = lte::search(&samples.iq, REACH_HZ).first() {
                    info!(
                        "crystal: carrier near {:.1} MHz, strength {:.0}",
                        f64::from(mhz) + cell.offset_hz / HZ_PER_MHZ,
                        cell.strength
                    );
                    found.push((mhz, cell));
                }
            }
            found.sort_by(|a, b| b.1.strength.total_cmp(&a.1.strength));
            for (mhz, _) in found {
                let samples =
                    self.record_adjusted(tuning(f64::from(mhz) * HZ_PER_MHZ), MEASURE_SAMPLES)?;
                let cells = lte::search(&samples.iq, REACH_HZ);
                match residual(&cells, &samples, None) {
                    Ok((carrier_hz, _)) => {
                        info!(
                            "crystal: using the carrier at {:.1} MHz",
                            carrier_hz / HZ_PER_MHZ
                        );
                        return Ok(carrier_hz);
                    }
                    Err(error) => debug!("crystal: {error}"),
                }
            }
        }
        Err(failed("no LTE carrier was found"))
    }

    fn measure(&mut self, carrier_hz: f64) -> Result<Residual, Error> {
        let range = self.pair.mhz();
        if !(f64::from(*range.start())..=f64::from(*range.end()))
            .contains(&(carrier_hz / HZ_PER_MHZ))
        {
            return Err(Error::invalid_setting(format!(
                "the LTE carrier frequency {carrier_hz} Hz is outside {} to {} MHz",
                range.start(),
                range.end()
            )));
        }
        let samples = self.record_adjusted(tuning(carrier_hz), MEASURE_SAMPLES)?;
        let expected = carrier_hz - samples.center_hz;
        let reach = expected - TUNED_REACH_HZ..=expected + TUNED_REACH_HZ;
        let cells = lte::search(&samples.iq, reach);
        residual(&cells, &samples, Some(carrier_hz)).map(|(_, residual)| residual)
    }
}

fn tuning(center_hz: f64) -> Tuning {
    Tuning {
        frequency_hz: center_hz,
        lo_hz: center_hz.round() as u32,
        mixer_steps: 0,
        wire_hz: RECORD_HZ,
    }
}

fn adjusted_gain(gain: u8, iq: &[u8]) -> u8 {
    let clipped = iq
        .iter()
        .filter(|&&v| (v as i8).unsigned_abs() >= CLIPPED)
        .count();
    if clipped as f64 > CLIPPED_MAX * iq.len() as f64 {
        return gain.saturating_sub(GAIN_STEP);
    }
    let samples = lte::samples(iq);
    let power = samples.iter().map(|s| s.norm_sqr()).sum::<f32>() / samples.len().max(1) as f32;
    if power < RMS_MIN * RMS_MIN {
        (gain + GAIN_STEP).min(GAIN_MAX)
    } else {
        gain
    }
}
