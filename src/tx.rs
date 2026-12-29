use std::sync::Arc;
use std::time::Duration;

use log::{info, warn};
use num_complex::Complex32;

use crate::convert::{TxConverter, put_samples};
use crate::error::Error;
use crate::pair::{Pair, TxReport, TxSettings};
use crate::plan::{Signal, TICK_HZ, Tuning, ticks_per_wire_sample};

/// Output levels of the driver's power steps in quarter dB, weakest first.
const POWER_STEPS_QUARTER_DB: [i16; 18] = [
    -148, -124, -110, -99, -78, -63, -53, -30, -16, -7, 0, 6, 12, 16, 24, 32, 40, 48,
];
const BLOCK_SAMPLES: usize = 512;
const FLAG_START: u8 = 1;
const FLAG_END: u8 = 2;
/// The time a block needs to the board, beyond what the board's last report already covers.
const TRANSFER: Duration = Duration::from_millis(2);
const UNTIMED_LEAD: Duration = Duration::from_millis(10);

const fn ticks(duration: Duration) -> u64 {
    duration.as_micros() as u64 * (TICK_HZ / 1_000_000)
}

pub(crate) fn power_step(gain_db: f64) -> Result<(u8, f64), Error> {
    crate::check::finite(gain_db, "TX gain")?;
    let step_db = |step: usize| f64::from(POWER_STEPS_QUARTER_DB[step]) / 4.0;
    let nearest = (0..POWER_STEPS_QUARTER_DB.len())
        .min_by(|&a, &b| {
            (step_db(a) - gain_db)
                .abs()
                .total_cmp(&(step_db(b) - gain_db).abs())
        })
        .unwrap_or(0);
    Ok((nearest as u8, step_db(nearest)))
}

pub(crate) const GAIN_RANGE_DB: (f64, f64) = (
    POWER_STEPS_QUARTER_DB[0] as f64 / 4.0,
    POWER_STEPS_QUARTER_DB[POWER_STEPS_QUARTER_DB.len() - 1] as f64 / 4.0,
);

/// Squared magnitude with half a step of the 8-bit samples above full scale.
const CLIPPING: f32 = 1.008;

struct Burst {
    start: u64,
    samples: u64,
    timed: bool,
    late: bool,
    announced: bool,
}

struct OnAir {
    stream: u8,
    wire_hz: u32,
    converter: TxConverter,
}

/// Losses since the transmitter was started.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct TxHealth {
    /// Holes in a burst.
    pub underflows: u64,
    /// Bursts and blocks that came after their time and were not sent.
    pub late: u64,
}

/// The running transmit board, which stops when this is dropped.
pub struct Transmitter {
    pair: Arc<Pair>,
    signal: Signal,
    gain_db: f64,
    digital_gain: f32,
    peak: f32,
    frequency_hz: f64,
    on_air: Option<OnAir>,
    burst: Option<Burst>,
    late_bursts: u64,
    late: bool,
    underflows: u64,
    before: TxHealth,
    bytes: Vec<u8>,
}

impl Transmitter {
    pub(crate) fn start(
        pair: Arc<Pair>,
        signal: Signal,
        gain_db: f64,
        digital_gain: f32,
        frequency_hz: f64,
    ) -> Result<Self, Error> {
        signal.warn_when_limited("TX");
        let mut transmitter = Self {
            pair,
            signal,
            gain_db,
            digital_gain,
            peak: 0.0,
            frequency_hz,
            on_air: None,
            burst: None,
            late_bursts: 0,
            late: false,
            underflows: 0,
            before: TxHealth::default(),
            bytes: Vec::new(),
        };
        transmitter.go_on_air()?;
        transmitter.before = transmitter.health()?;
        Ok(transmitter)
    }

    fn go_on_air(&mut self) -> Result<(), Error> {
        let tuning = plan_tx(&self.signal, self.frequency_hz, &self.pair)?;
        self.on_air = None;
        self.burst = None;
        let (stream, lo_offset_hz, _) = self.pair.configure_tx(&TxSettings {
            tuning,
            power_step: power_step(self.gain_db)?.0,
            on_air: true,
        })?;
        info!(
            "TX at {:.6} MHz, oscillator {:+.1} kHz from it",
            self.frequency_hz / 1e6,
            -tuning.offset_hz(lo_offset_hz) / 1e3
        );
        self.on_air = Some(OnAir {
            stream,
            wire_hz: tuning.wire_hz,
            converter: TxConverter::new(
                self.signal.rate,
                tuning.wire_hz,
                tuning.offset_hz(lo_offset_hz + tuning.mixer_hz()),
            ),
        });
        Ok(())
    }

    fn sample_ticks(&self, samples: u64) -> u64 {
        let rate = self.signal.rate;
        (u128::from(samples) * u128::from(TICK_HZ) * u128::from(rate.denominator)
            / u128::from(rate.numerator)) as u64
    }

    fn limit(&self, wire_hz: u32) -> Result<u64, Error> {
        let TxReport { limit, .. } = self.pair.report()?;
        let now = self.pair.now()? + ticks(TRANSFER);
        // The board filters about a millisecond ahead.
        const AHEAD: u64 = ticks(Duration::from_millis(1));
        Ok(limit.max((now + AHEAD) / ticks_per_wire_sample(wire_hz)))
    }

    /// Sends samples from `tick` on, or after the earlier ones of the burst when it is `None`. A
    /// new burst without a tick starts as soon as possible.
    pub fn write(
        &mut self,
        samples: &[Complex32],
        tick: Option<u64>,
        end: bool,
    ) -> Result<(), Error> {
        let Some(wire_hz) = self.on_air.as_ref().map(|on_air| on_air.wire_hz) else {
            return Err(Error::invalid_setting(
                "the transmitter could not be restarted",
            ));
        };
        let limit = self.limit(wire_hz)?;
        let limit_tick = limit * ticks_per_wire_sample(wire_hz);
        if let Some(burst) = &self.burst {
            let expected = burst.start + self.sample_ticks(burst.samples);
            let continues = match tick {
                // A stream that began late continues with the first samples that are in time.
                Some(tick) => {
                    burst.timed
                        && !burst.late
                        && tick.abs_diff(expected) <= self.sample_ticks(1) / 16
                }
                None => burst.timed || expected > limit_tick,
            };
            if !continues {
                self.finish_burst(limit)?;
            }
        }
        if self.burst.is_none() {
            if samples.is_empty() {
                return Ok(());
            }
            let start = tick.unwrap_or(limit_tick + ticks(UNTIMED_LEAD));
            self.start_burst(start, tick.is_some(), limit);
        }
        self.write_burst(samples, end, limit)?;
        if end {
            self.burst = None;
        }
        Ok(())
    }

    fn start_burst(&mut self, start: u64, timed: bool, limit: u64) {
        let Some(on_air) = &mut self.on_air else {
            return;
        };
        let late = on_air.converter.start(start) < limit;
        let follows_late = std::mem::replace(&mut self.late, late);
        if late {
            self.late_bursts += 1;
        }
        if late && !follows_late {
            warn!("TX: samples were too late by {} us and are not sent", {
                (limit * ticks_per_wire_sample(on_air.wire_hz)).saturating_sub(start)
                    / ticks(Duration::from_micros(1))
            });
        }
        self.burst = Some(Burst {
            start,
            samples: 0,
            timed,
            late,
            announced: false,
        });
    }

    fn finish_burst(&mut self, limit: u64) -> Result<(), Error> {
        self.write_burst(&[], true, limit)?;
        self.burst = None;
        Ok(())
    }

    fn write_burst(&mut self, samples: &[Complex32], end: bool, limit: u64) -> Result<(), Error> {
        let (Some(on_air), Some(burst)) = (&mut self.on_air, &mut self.burst) else {
            return Ok(());
        };
        burst.samples += samples.len() as u64;
        if burst.late {
            return Ok(());
        }
        let (mut first, mut wire) = on_air.converter.convert(samples, end);
        // The beginning of the filter may be too late when the burst is not.
        let passed = (limit.saturating_sub(first) as usize).min(wire.len());
        if passed > 0 && burst.announced {
            self.underflows += 1;
        }
        first += passed as u64;
        wire = &wire[passed..];
        if wire.is_empty() && !(end && burst.announced) {
            return Ok(());
        }
        let blocks = wire.len().div_ceil(BLOCK_SAMPLES).max(1);
        for index in 0..blocks {
            let from = index * BLOCK_SAMPLES;
            let block = &wire[from..wire.len().min(from + BLOCK_SAMPLES)];
            let at = first + from as u64;
            let mut flags = 0;
            if !burst.announced {
                flags |= FLAG_START;
            }
            if end && index + 1 == blocks {
                flags |= FLAG_END;
            }
            self.bytes.clear();
            let peak = put_samples(&mut self.bytes, block, self.digital_gain);
            if peak > CLIPPING && self.peak <= CLIPPING {
                warn!("TX samples exceed full scale and are clipped");
            }
            self.peak = self.peak.max(peak);
            self.pair.wait_for_room(at + block.len() as u64)?;
            let (stream, bytes) = (on_air.stream, &self.bytes);
            self.pair.send_tx(|out| {
                out.extend_from_slice(&at.to_le_bytes());
                out.extend_from_slice(&[flags, stream, 0, 0]);
                out.extend_from_slice(bytes);
            })?;
            burst.announced = true;
        }
        Ok(())
    }

    pub fn end_burst(&mut self) -> Result<(), Error> {
        self.write(&[], None, true)
    }

    /// Ticks of [`TICK_HZ`] since the transmit board started.
    pub fn now(&self) -> Result<u64, Error> {
        self.pair.now()
    }

    pub fn health(&self) -> Result<TxHealth, Error> {
        let report = self.pair.report()?;
        let holes = [report.underflows, report.refused, report.skipped_slots];
        let underflows = self.underflows + holes.map(u64::from).iter().sum::<u64>();
        let late = self.late_bursts + u64::from(report.late);
        Ok(TxHealth {
            underflows: underflows.saturating_sub(self.before.underflows),
            late: late.saturating_sub(self.before.late),
        })
    }

    /// Nothing is sent while the board changes its frequency.
    pub fn set_frequency(&mut self, frequency_hz: f64) -> Result<(), Error> {
        plan_tx(&self.signal, frequency_hz, &self.pair)?;
        self.frequency_hz = frequency_hz;
        self.go_on_air()
    }

    /// Selects the nearest power step and returns its level. Nothing is sent while the board
    /// changes it.
    pub fn set_gain(&mut self, gain_db: f64) -> Result<f64, Error> {
        let (_, applied_db) = power_step(gain_db)?;
        if applied_db != self.gain_db {
            self.gain_db = applied_db;
            self.go_on_air()?;
        }
        Ok(applied_db)
    }
}

pub(crate) fn plan_tx(signal: &Signal, frequency_hz: f64, pair: &Pair) -> Result<Tuning, Error> {
    signal.tune("TX", frequency_hz, pair.mhz(), false)
}

impl Drop for Transmitter {
    fn drop(&mut self) {
        if self.peak > 0.0 {
            info!("TX samples peaked at {:.1} dBFS", 10.0 * self.peak.log10());
        }
        if let Err(error) = self.pair.park() {
            warn!("TX: {error}");
        }
    }
}
