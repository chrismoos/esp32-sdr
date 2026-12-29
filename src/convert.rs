//! Conversion between the application's samples and those on the USB link. Both are placed on the
//! pair's time, so neither the filters nor the start of a stream add a delay.

use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

use num_complex::{Complex32, Complex64};

use crate::dsp::{RationalResampler, rotate};
use crate::plan::{RATE_PASSBAND, Rate, TICK_HZ, WIRE_PASSBAND, ticks_per_wire_sample};

/// The filter phase nearest to a sample's time is used, so this sets the time resolution.
const FILTER_PHASES: usize = 4096;
const START_STEPS: u64 = 65_536;
const TX_FULL_SCALE: f32 = 127.0;
/// The receive board's value for a full-scale ADC sample without digital gain.
const ADC_FULL_SCALE: f32 = 128.0;
/// Input rates of the receive board's two binomial filters of 4 taps, which run before its mixer.
const BINOMIAL_RATES_HZ: [f64; 2] = [16e6, 8e6];
const BINOMIAL_ORDER: i32 = 3;
const LEVEL_TAPS: usize = 8;
const LEVEL_POINTS: usize = 256;

fn gcd(a: u64, b: u64) -> u64 {
    if b == 0 { a } else { gcd(b, a % b) }
}

fn passband_hz(rate: Rate, wire_hz: u32) -> f64 {
    (rate.hz() * RATE_PASSBAND).min(f64::from(wire_hz) * WIRE_PASSBAND)
}

/// Taps that undo the level which the board's filters give the spectrum around a center that the
/// mixer moved by `center_hz` from the oscillator.
fn level_correction(center_hz: f64, wire_hz: u32) -> Vec<Complex32> {
    if center_hz == 0.0 {
        return vec![Complex32::new(1.0, 0.0)];
    }
    let gain = |turns: f64| {
        let hz = center_hz + turns * f64::from(wire_hz);
        let level: f64 = BINOMIAL_RATES_HZ
            .iter()
            .map(|rate_hz| (PI * hz / rate_hz).cos().powi(BINOMIAL_ORDER))
            .product();
        1.0 / level
    };
    let reach = LEVEL_TAPS as f64;
    (0..=2 * LEVEL_TAPS)
        .map(|tap| {
            let at = tap as f64 - reach;
            let sum: Complex64 = (0..LEVEL_POINTS)
                .map(|point| (point as f64 + 0.5) / LEVEL_POINTS as f64 - 0.5)
                .map(|turns| Complex64::from_polar(gain(turns), TAU * turns * at))
                .sum();
            let window = 0.54 + 0.46 * (PI * at / (reach + 1.0)).cos();
            let value = sum * window / LEVEL_POINTS as f64;
            Complex32::new(value.re as f32, value.im as f32)
        })
        .collect()
}

/// Converts bursts to wire samples. The filter makes a burst longer on both sides. Where that
/// reaches into an earlier burst, the sum is sent again in place of the earlier samples.
pub(crate) struct TxConverter {
    rate: Rate,
    ticks_each: u64,
    turns_per_sample: f64,
    resampler: RationalResampler,
    numerator: u64,
    next: u64,
    history: VecDeque<Complex32>,
    history_length: usize,
    earlier: VecDeque<Complex32>,
    silence: Vec<Complex32>,
    output: Vec<Complex32>,
    tail: Vec<Complex32>,
}

impl TxConverter {
    pub fn new(rate: Rate, wire_hz: u32, offset_hz: f64) -> Self {
        let (up, down) = (u64::from(wire_hz) * rate.denominator, rate.numerator);
        let divisor = gcd(up, down);
        let scale = START_STEPS.div_ceil(up / divisor);
        let numerator = up / divisor * scale;
        let resampler = RationalResampler::with_phase_limit(
            numerator as usize,
            (down / divisor * scale) as usize,
            rate.hz(),
            passband_hz(rate, wire_hz),
            FILTER_PHASES,
        );
        let taps = 2 * resampler.group_delay_samples();
        Self {
            rate,
            ticks_each: ticks_per_wire_sample(wire_hz),
            turns_per_sample: offset_hz / f64::from(wire_hz),
            history_length: (2.0 * taps as f64 * f64::from(wire_hz) / rate.hz()) as usize,
            silence: vec![Complex32::default(); taps],
            resampler,
            numerator,
            next: 0,
            history: VecDeque::new(),
            earlier: VecDeque::new(),
            output: Vec::new(),
            tail: Vec::new(),
        }
    }

    pub fn start(&mut self, tick: u64) -> u64 {
        let rate = i128::from(self.rate.numerator);
        let ticks_each = i128::from(self.ticks_each);
        let delay = self.resampler.group_delay_samples() as i128;
        let unit = i128::from(TICK_HZ) * i128::from(self.rate.denominator);
        let begins = i128::from(tick) - delay * unit / rate;
        let first = begins.max(0) / ticks_each + 1;
        let position = (first * ticks_each - i128::from(tick)) * rate + delay * unit;
        let phase = (position * i128::from(self.numerator) + unit / 2) / unit;

        self.resampler.start_at_phase(0);
        self.resampler.process_into(&self.silence, &mut self.output);
        self.resampler.start_at_phase(phase.max(0) as usize);
        self.move_to(first as u64);
        tick.div_ceil(self.ticks_each)
    }

    fn move_to(&mut self, first: u64) {
        let oldest = self.next - self.history.len() as u64;
        self.history.append(&mut self.earlier);
        if (oldest..oldest + self.history.len() as u64).contains(&first) {
            self.earlier = self.history.split_off((first - oldest) as usize);
        } else {
            self.history.clear();
        }
        self.next = first;
    }

    pub fn convert(&mut self, samples: &[Complex32], end: bool) -> (u64, &[Complex32]) {
        let first = self.next;
        self.resampler.process_into(samples, &mut self.output);
        if end {
            self.resampler.process_into(&self.silence, &mut self.tail);
            self.output.append(&mut self.tail);
        }
        let phase = (first as f64 * self.turns_per_sample).fract() * TAU;
        rotate(&mut self.output, phase, self.turns_per_sample * TAU);
        for sample in &mut self.output {
            *sample += self.earlier.pop_front().unwrap_or_default();
        }
        self.next += self.output.len() as u64;
        self.history.extend(&self.output);
        let excess = self.history.len().saturating_sub(self.history_length);
        self.history.drain(..excess);
        (first, &self.output)
    }
}

pub(crate) fn put_samples(out: &mut Vec<u8>, samples: &[Complex32], gain: f32) -> f32 {
    let scale = gain * TX_FULL_SCALE;
    out.extend(samples.iter().flat_map(|sample| {
        [sample.re, sample.im].map(|value| {
            let value = (value * scale).round();
            value.clamp(-TX_FULL_SCALE, TX_FULL_SCALE) as i8 as u8
        })
    }));
    let highest = samples.iter().map(Complex32::norm_sqr).fold(0.0, f32::max);
    highest * gain * gain
}

/// Converts wire samples to the application's rate. Output sample n belongs to n periods after
/// tick 0, whatever wire sample the stream starts with.
pub(crate) struct RxConverter {
    wire_hz: u32,
    scale: f32,
    resampler: RationalResampler,
    numerator: u64,
    denominator: u64,
    next: Option<u64>,
    turns: f64,
    level: Vec<Complex32>,
    received: Vec<Complex32>,
    input: Vec<Complex32>,
}

impl RxConverter {
    pub fn new(rate: Rate, wire_hz: u32, digital_steps: u8, center_hz: f64) -> Self {
        let (up, down) = (rate.numerator, u64::from(wire_hz) * rate.denominator);
        let divisor = gcd(up, down);
        let (numerator, denominator) = (up / divisor, down / divisor);
        Self {
            wire_hz,
            scale: 1.0 / (ADC_FULL_SCALE * f32::from(1_u16 << digital_steps)),
            resampler: RationalResampler::with_phase_limit(
                numerator as usize,
                denominator as usize,
                f64::from(wire_hz),
                passband_hz(rate, wire_hz),
                FILTER_PHASES,
            ),
            numerator,
            denominator,
            next: None,
            turns: 0.0,
            level: level_correction(center_hz, wire_hz),
            received: Vec::new(),
            input: Vec::new(),
        }
    }

    pub fn convert(
        &mut self,
        first: u64,
        iq: &[u8],
        offset_hz: f64,
        out: &mut Vec<Complex32>,
    ) -> Option<u64> {
        let started = (self.next != Some(first)).then(|| {
            self.received.clear();
            self.start(first + self.level.len() as u64 / 2)
        });
        let scale = self.scale;
        self.received.extend(iq.chunks_exact(2).map(|pair| {
            Complex32::new(f32::from(pair[0] as i8), f32::from(pair[1] as i8)) * scale
        }));
        self.next = Some(first + iq.len() as u64 / 2);
        self.input.clear();
        self.input
            .extend(self.received.windows(self.level.len()).map(|window| {
                window
                    .iter()
                    .zip(self.level.iter().rev())
                    .map(|(sample, tap)| sample * tap)
                    .sum::<Complex32>()
            }));
        self.received.drain(..self.input.len());
        let step = -offset_hz / f64::from(self.wire_hz);
        rotate(&mut self.input, self.turns * TAU, step * TAU);
        self.turns = (self.turns + step * self.input.len() as f64).fract();
        self.resampler.process_into(&self.input, out);
        started
    }

    fn start(&mut self, first: u64) -> u64 {
        let (up, down) = (u128::from(self.numerator), u128::from(self.denominator));
        let delay = self.resampler.group_delay_samples() as u128;
        let output = ((u128::from(first) + delay) * up).div_ceil(down);
        let phase = output * down + delay * up - u128::from(first) * up;
        self.resampler.start_at_phase(phase as usize);
        output as u64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(count: usize, hz: f64, rate_hz: f64) -> Vec<Complex32> {
        (0..count)
            .map(|n| Complex32::from_polar(0.5, (TAU * hz * n as f64 / rate_hz) as f32))
            .collect()
    }

    fn sent(
        converter: &mut TxConverter,
        tick: u64,
        samples: &[Complex32],
    ) -> (u64, Vec<Complex32>) {
        converter.start(tick);
        let (first, wire) = converter.convert(samples, true);
        (first, wire.to_vec())
    }

    #[test]
    fn a_burst_is_placed_at_its_time_between_wire_samples() {
        for (hz, wire_hz, offset_hz) in [
            (48_600.0, 125_000, 0.0),
            (270_833.0, 320_000, 5_000.0),
            (391_234.0, 400_000, 0.0),
            (1_083_333.0, 320_000, 5_000.0),
            (1_083_333.0, 400_000, 0.0),
        ] {
            let rate = Rate::from_hz(hz).unwrap();
            let tone_hz = 0.2 * hz.min(f64::from(wire_hz));
            for tick in [240_000_000, 240_001_234, 7_200_000_000_777] {
                let mut converter = TxConverter::new(rate, wire_hz, offset_hz);
                let (first, wire) = sent(&mut converter, tick, &tone(4000, tone_hz, rate.hz()));
                for (n, sample) in wire.iter().enumerate().skip(wire.len() / 2 - 200).take(400) {
                    let at = first + n as u64;
                    let ticks = (at * ticks_per_wire_sample(wire_hz)) as i64 - tick as i64;
                    let turns = tone_hz * ticks as f64 / TICK_HZ as f64
                        + (at as f64 * offset_hz / f64::from(wire_hz)).fract();
                    let expected = Complex32::from_polar(0.5, (TAU * turns.fract()) as f32);
                    assert!(
                        (sample - expected).norm() < 0.002,
                        "{hz} Hz, tick {tick}, {n}"
                    );
                }
            }
        }
    }

    #[test]
    fn adjoining_bursts_equal_one_burst() {
        let rate = Rate::from_hz(50_000.0).unwrap();
        let samples = tone(3000, 9_000.0, rate.hz());
        let start = 240_000_000;
        let ticks_each = TICK_HZ / 50_000;
        let mut one = TxConverter::new(rate, 125_000, 3_000.0);
        let (first, expected) = sent(&mut one, start, &samples);

        let mut converter = TxConverter::new(rate, 125_000, 3_000.0);
        let mut queue = vec![Complex32::default(); expected.len()];
        for (index, part) in samples.chunks(1000).enumerate() {
            let tick = start + index as u64 * 1000 * ticks_each;
            let (at, wire) = sent(&mut converter, tick, part);
            let from = (at - first) as usize;
            queue[from..from + wire.len()].copy_from_slice(&wire);
        }
        for (n, (got, expected)) in queue.iter().zip(&expected).enumerate() {
            assert!((got - expected).norm() < 1e-3, "{n}: {got} {expected}");
        }
    }

    #[test]
    fn received_samples_stay_on_one_grid_after_a_gap() {
        for hz in [270_833.0, 1_083_333.0] {
            receive_with_a_gap(Rate::from_hz(hz).unwrap());
        }
    }

    #[test]
    fn the_level_is_the_same_wherever_the_mixer_moves_the_center() {
        let rate = Rate::from_hz(400e3).unwrap();
        for center_hz in [-1e6, -312_500.0, 500e3, 1e6] {
            for wire_hz in [125_000, 400_000] {
                for turns in [-0.38, -0.2, 0.0, 0.13, 0.38] {
                    let tone_hz = turns * f64::from(wire_hz);
                    let level: f64 = [16e6, 8e6]
                        .map(|rate_hz| ((center_hz + tone_hz) / rate_hz * PI).cos().powi(3))
                        .iter()
                        .product();
                    let mut converter = RxConverter::new(rate, wire_hz, 0, center_hz);
                    let mut out = Vec::new();
                    let first = 777_u64;
                    let iq: Vec<u8> = tone(6000, tone_hz, f64::from(wire_hz))
                        .iter()
                        .flat_map(|x| [x.re, x.im])
                        .map(|v| (v * 200.0 * level as f32).round() as i8 as u8)
                        .collect();
                    let started = converter.convert(first, &iq, 0.0, &mut out).unwrap();
                    let expected_at = |n: usize| {
                        let seconds = (started + n as u64) as f64 / rate.hz()
                            - first as f64 / f64::from(wire_hz);
                        Complex64::from_polar(100.0 / 128.0, TAU * tone_hz * seconds)
                    };
                    let mean = out
                        .iter()
                        .enumerate()
                        .map(|(n, x)| {
                            Complex64::new(x.re.into(), x.im.into()) * expected_at(n).conj()
                        })
                        .sum::<Complex64>()
                        / out.len() as f64
                        / (100.0_f64 / 128.0).powi(2);
                    assert!((mean - 1.0).norm() < 0.01, "{center_hz} {tone_hz}: {mean}");
                }
            }
        }
    }

    fn receive_with_a_gap(rate: Rate) {
        let mut converter = RxConverter::new(rate, 320_000, 1, 0.0);
        let (tone_hz, offset_hz) = (-40_000.0, 11_000.0);
        let mut out = Vec::new();
        for first in [1_000_000_u64, 1_037_123] {
            let iq: Vec<u8> = (0..4000)
                .flat_map(|n| {
                    let seconds = (first + n) as f64 / 320_000.0;
                    let phase =
                        TAU * (tone_hz * seconds + offset_hz * n as f64 / 320_000.0).fract();
                    [phase.cos(), phase.sin()].map(|v| (v * 100.0).round() as i8 as u8)
                })
                .collect();
            converter.turns = 0.0;
            let started = converter.convert(first, &iq, offset_hz, &mut out).unwrap();
            assert!(started as f64 / rate.hz() >= first as f64 / 320_000.0);
            for (n, sample) in out.iter().enumerate() {
                let seconds = (started + n as u64) as f64 / rate.hz();
                let expected = Complex32::from_polar(
                    100.0 / 256.0,
                    (TAU * (tone_hz * seconds).fract()) as f32,
                );
                assert!((sample - expected).norm() < 0.01, "{n}");
            }
        }
    }
}
