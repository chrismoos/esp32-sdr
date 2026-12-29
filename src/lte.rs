//! Finds an LTE FDD downlink carrier in a recording and measures its carrier
//! and frame timing errors.

use std::f64::consts::{PI, TAU};
use std::ops::RangeInclusive;
use std::sync::Arc;

use num_complex::{Complex32, Complex64};
use rustfft::{Fft, FftPlanner};

pub(crate) const RATE_HZ: f64 = 1_920_000.0;
const HALF_FRAME: usize = 9_600;
const SUBCARRIER_HZ: f64 = 15_000.0;
/// 3GPP TS 36.211 6.11.1.1.
const PSS_ROOTS: [u32; 3] = [25, 29, 34];
const PSS_CARRIERS: i32 = 62;
const PSS_SAMPLES: usize = 128;

const FFT: usize = 4096;
const FFT_STEP: usize = FFT - PSS_SAMPLES;
const STEP_BINS: i32 = 15;
const BIN_HZ: f64 = RATE_HZ / FFT as f64;
const PEAK_MIN: f32 = 4.0;
const CANDIDATE_STRENGTH: f32 = 0.6;
const CANDIDATES_MAX: usize = 16;
const SEARCH_HALF_FRAMES: usize = 16;

const SLOT: usize = 960;
const SYMBOL: usize = 128;
const SLOT_SYMBOLS: usize = 7;
const FIRST_CP: usize = 10;
const CP: usize = 9;
/// Samples of the prefix that are left out, because the previous symbol
/// reaches into them.
const CP_SKIP: usize = 3;
const DC_FILTER: f32 = 1.0 / 512.0;
const COHERENCE_MIN: f64 = 0.1;
const TRACK_SAMPLES: isize = 3;
const TRACK_GAIN: f64 = 0.3;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Cell {
    pub offset_hz: f64,
    pub strength: f32,
    root: usize,
    at_sample: usize,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Measurement {
    pub offset_hz: f64,
    pub uncertainty_hz: f64,
    quality: f64,
    /// Error of the recording's sample clock, from the length of the half
    /// frames. Positive when the clock runs fast.
    pub clock_ppb: f64,
}

fn pss(root: u32) -> Vec<Complex32> {
    (0..PSS_SAMPLES)
        .map(|n| {
            let time = n as f64 / RATE_HZ;
            let sum: Complex64 = (0..PSS_CARRIERS)
                .map(|k| {
                    let product = if k < PSS_CARRIERS / 2 {
                        k * (k + 1)
                    } else {
                        (k + 1) * (k + 2)
                    };
                    let half = PSS_CARRIERS / 2;
                    let carrier = if k < half { k - half } else { k - half + 1 };
                    let phase = -PI * f64::from(root) * f64::from(product) / 63.0
                        + TAU * f64::from(carrier) * SUBCARRIER_HZ * time;
                    Complex64::cis(phase)
                })
                .sum();
            Complex32::new(sum.re as f32, sum.im as f32) / PSS_CARRIERS as f32
        })
        .collect()
}

pub(crate) fn samples(iq: &[u8]) -> Vec<Complex32> {
    let mut dc = Complex32::default();
    let mut out = Vec::with_capacity(iq.len() / 2);
    let raw = |pair: &[u8]| Complex32::new(f32::from(pair[0] as i8), f32::from(pair[1] as i8));
    let settle = iq.chunks_exact(2).take(HALF_FRAME);
    let count = settle.len().max(1) as f32;
    dc += settle.map(raw).sum::<Complex32>() / count;
    for pair in iq.chunks_exact(2) {
        let sample = raw(pair);
        dc += (sample - dc) * DC_FILTER;
        out.push(sample - dc);
    }
    out
}

struct Correlator {
    forward: Arc<dyn Fft<f32>>,
    inverse: Arc<dyn Fft<f32>>,
    blocks: Vec<Vec<Complex32>>,
}

impl Correlator {
    fn new(samples: &[Complex32]) -> Self {
        let mut planner = FftPlanner::new();
        let forward = planner.plan_fft_forward(FFT);
        let blocks = samples
            .windows(FFT)
            .step_by(FFT_STEP)
            .map(|window| {
                let mut block = window.to_vec();
                forward.process(&mut block);
                block
            })
            .collect();
        Self {
            forward,
            inverse: planner.plan_fft_inverse(FFT),
            blocks,
        }
    }

    fn search(&self, root: usize, shifts: RangeInclusive<i32>) -> Vec<Cell> {
        let mut replica = pss(PSS_ROOTS[root]);
        replica.resize(FFT, Complex32::default());
        self.forward.process(&mut replica);
        let mut product = vec![Complex32::default(); FFT];
        let mut scratch = vec![Complex32::default(); self.inverse.get_inplace_scratch_len()];
        let mut found = Vec::new();
        for shift in shifts.step_by(STEP_BINS as usize) {
            let mut energy = vec![0f32; HALF_FRAME];
            for (index, block) in self.blocks.iter().enumerate() {
                for (bin, out) in product.iter_mut().enumerate() {
                    let from = (bin as i32 - shift).rem_euclid(FFT as i32) as usize;
                    *out = block[bin] * replica[from].conj();
                }
                self.inverse
                    .process_with_scratch(&mut product, &mut scratch);
                for (n, value) in product[..FFT_STEP].iter().enumerate() {
                    energy[(index * FFT_STEP + n) % HALF_FRAME] += value.norm_sqr();
                }
            }
            let mean = energy.iter().sum::<f32>() / HALF_FRAME as f32;
            let (at_sample, peak) = (energy.iter().copied().enumerate())
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap_or_default();
            found.push(Cell {
                offset_hz: f64::from(shift) * BIN_HZ,
                strength: peak / mean.max(f32::MIN_POSITIVE),
                root,
                at_sample,
            });
        }
        found
    }
}

/// Carriers centered within `offsets_hz` of the recording's center, strongest first. A frequency
/// error moves the synchronization signal in time and hardly weakens it, so one carrier is found at
/// several offsets, and only [`measure`] can tell which one is right.
pub(crate) fn search(samples: &[Complex32], offsets_hz: RangeInclusive<f64>) -> Vec<Cell> {
    let used = samples.len().min(SEARCH_HALF_FRAMES * HALF_FRAME);
    let correlator = &Correlator::new(&samples[..used]);
    let bins =
        (offsets_hz.start() / BIN_HZ).floor() as i32..=(offsets_hz.end() / BIN_HZ).ceil() as i32;
    let mut found: Vec<Cell> = std::thread::scope(|scope| {
        let searches: Vec<_> = (0..PSS_ROOTS.len())
            .map(|root| {
                let bins = bins.clone();
                scope.spawn(move || correlator.search(root, bins))
            })
            .collect();
        searches
            .into_iter()
            .filter_map(|search| search.join().ok())
            .flatten()
            .collect()
    });
    found.sort_by(|a, b| b.strength.total_cmp(&a.strength));
    let strongest = found.first().map_or(0.0, |cell| cell.strength);
    let weakest = PEAK_MIN.max(CANDIDATE_STRENGTH * strongest);
    found.retain(|cell| cell.strength >= weakest);
    found.truncate(CANDIDATES_MAX);
    found
}

fn shifted(samples: &[Complex32], hz: f64) -> Vec<Complex32> {
    samples
        .iter()
        .enumerate()
        .map(|(n, &sample)| {
            let turns = (hz * n as f64 / RATE_HZ).fract();
            let (sin, cos) = (TAU * turns).sin_cos();
            sample * Complex32::new(cos as f32, sin as f32)
        })
        .collect()
}

fn track(samples: &[Complex32], cell: &Cell) -> Vec<f64> {
    let replica = pss(PSS_ROOTS[cell.root]);
    let energy = |at: isize| -> f32 {
        usize::try_from(at)
            .ok()
            .and_then(|at| samples.get(at..at + PSS_SAMPLES))
            .map_or(0.0, |window| {
                let sum: Complex32 = window
                    .iter()
                    .zip(&replica)
                    .map(|(&s, r)| s * r.conj())
                    .sum();
                sum.norm_sqr()
            })
    };
    let mut expected = cell.at_sample as f64;
    let mut found = Vec::new();
    while expected + (PSS_SAMPLES as f64) < samples.len() as f64 {
        let near = expected.round() as isize;
        let (at, peak) = (near - TRACK_SAMPLES..=near + TRACK_SAMPLES)
            .map(|at| (at, energy(at)))
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((near, 0.0));
        let (before, after) = (energy(at - 1), energy(at + 1));
        let curve = before - 2.0 * peak + after;
        let fraction = if curve < 0.0 {
            0.5 * (before - after) / curve
        } else {
            0.0
        };
        let exact = at as f64 + f64::from(fraction.clamp(-0.5, 0.5));
        found.push(exact);
        expected += TRACK_GAIN * (exact - expected) + HALF_FRAME as f64;
    }
    found
}

fn line(values: &[f64]) -> (f64, f64) {
    let count = values.len() as f64;
    let middle = (count - 1.0) / 2.0;
    let mean = values.iter().sum::<f64>() / count;
    let (mut cross, mut square) = (0.0, 0.0);
    for (n, value) in values.iter().enumerate() {
        let x = n as f64 - middle;
        cross += x * (value - mean);
        square += x * x;
    }
    let slope = cross / square;
    (slope, mean - slope * middle)
}

pub(crate) fn measure(samples: &[Complex32], cells: &[Cell]) -> Option<Measurement> {
    cells
        .iter()
        .filter_map(|cell| measure_cell(samples, cell))
        .max_by(|a, b| a.quality.total_cmp(&b.quality))
}

fn pss_match(samples: &[Complex32], offset_hz: f64, root: usize, starts: &[f64]) -> f64 {
    let replica = pss(PSS_ROOTS[root]);
    let replica_energy: f64 = replica.iter().map(|r| f64::from(r.norm_sqr())).sum();
    let matches = starts.iter().filter_map(|start| {
        let start = start.round() as usize;
        let window = samples.get(start..start + PSS_SAMPLES)?;
        let sum: Complex32 = shifted(window, -offset_hz)
            .iter()
            .zip(&replica)
            .map(|(s, r)| s * r.conj())
            .sum();
        let energy: f64 = window.iter().map(|s| f64::from(s.norm_sqr())).sum();
        Some(f64::from(sum.norm_sqr()) / (energy * replica_energy).max(f64::MIN_POSITIVE))
    });
    matches.sum::<f64>() / starts.len() as f64
}

/// The cyclic prefixes give the offset only up to a multiple of the subcarrier spacing. The
/// synchronization signal tells the multiples apart.
fn measure_cell(samples: &[Complex32], cell: &Cell) -> Option<Measurement> {
    const HALF_FRAMES_MIN: usize = 8;
    let centered = shifted(samples, -cell.offset_hz);
    let starts = track(&centered, cell);
    if starts.len() < HALF_FRAMES_MIN {
        return None;
    }
    let (period, first) = line(&starts);
    let clock_ppb = (period / HALF_FRAME as f64 - 1.0) * 1e9;

    let mut correlations = Vec::new();
    let mut energy = 0.0;
    for half_frame in 0..starts.len() {
        let pss_at = first + period * half_frame as f64;
        // The signal is the last symbol of the half frame's first slot.
        let Some(start) = (pss_at.round() as usize).checked_sub(SLOT - SYMBOL) else {
            continue;
        };
        let Some(half) = centered.get(start..start + HALF_FRAME) else {
            continue;
        };
        let mut sum = Complex64::default();
        for slot in half.chunks_exact(SLOT) {
            for symbol in 0..SLOT_SYMBOLS {
                let end = FIRST_CP + symbol * (SYMBOL + CP);
                for n in end - (CP - CP_SKIP)..end {
                    let (early, late) = (slot[n], slot[n + SYMBOL]);
                    let product = early.conj() * late;
                    sum += Complex64::new(product.re.into(), product.im.into());
                    energy += f64::from(early.norm_sqr() + late.norm_sqr()) / 2.0;
                }
            }
        }
        correlations.push(sum);
    }
    let total: Complex64 = correlations.iter().sum();
    if correlations.len() < HALF_FRAMES_MIN || total.norm() < COHERENCE_MIN * energy {
        return None;
    }
    let hz_per_radian = RATE_HZ / (TAU * SYMBOL as f64);
    let count = correlations.len() as f64;
    let scatter = correlations
        .iter()
        .map(|c| ((c * total.conj()).im / (total.norm_sqr() / count)).powi(2))
        .sum::<f64>()
        / count;
    let offset_hz = cell.offset_hz + total.arg() * hz_per_radian;
    let coherence = total.norm() / energy;
    Some(Measurement {
        offset_hz,
        uncertainty_hz: (scatter / count).sqrt() * hz_per_radian,
        quality: coherence * pss_match(samples, offset_hz, cell.root, &starts),
        clock_ppb,
    })
}
