//! The center of an LTE FDD downlink.

use std::f64::consts::{PI, TAU};

const RATE_HZ: f64 = 7_680_000.0;
const HALF_FRAMES: usize = 4;
const HALF_FRAME_SAMPLES: usize = 38_400;
const SUBCARRIER_HZ: f64 = 15_000.0;
/// Basic time unit of 3GPP TS 36.211, 30.72 MHz.
const UNITS_PER_SAMPLE: usize = 4;
const SLOT_UNITS: usize = 15_360;
const SYMBOL_UNITS: usize = 2_048;
const FIRST_CP_UNITS: usize = 160;
const CP_UNITS: usize = 144;
const SLOT_SYMBOLS: usize = 7;
const SLOTS_PER_HALF_FRAME: usize = 10;
const SIDE_CARRIERS: i32 = 90;
const PSS_SIDE: i32 = 31;
const PSS_ROOTS: [f64; 3] = [25.0, 29.0, 34.0];

#[derive(Clone, Copy, Debug)]
pub struct LteDownlink {
    pub carrier_hz: f64,
    pub cell: usize,
    /// ADC units RMS.
    pub level: f64,
}

pub(crate) struct Waveform {
    pub iq: Vec<f32>,
    pub rate_hz: f64,
    pub carrier_hz: f64,
}

struct Bits(u64);

impl Bits {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
}

impl LteDownlink {
    fn phases(&self, slot: usize, symbol: usize) -> Vec<(i32, f64)> {
        let is_pss = slot % SLOTS_PER_HALF_FRAME == 0 && symbol == SLOT_SYMBOLS - 1;
        let mut data = Bits(1 + (slot * SLOT_SYMBOLS + symbol) as u64 * 0x9e37_79b9_7f4a_7c15);
        (-SIDE_CARRIERS..=SIDE_CARRIERS)
            .filter(|&carrier| carrier != 0)
            .map(|carrier| {
                let phase = if is_pss && carrier.abs() <= PSS_SIDE {
                    let index = f64::from(carrier + PSS_SIDE);
                    -PI * PSS_ROOTS[self.cell % PSS_ROOTS.len()] * index * (index + 1.0) / 63.0
                } else {
                    PI / 4.0 + PI / 2.0 * (data.next() >> 62) as f64
                };
                (carrier, phase)
            })
            .collect()
    }

    pub(crate) fn waveform(&self) -> Waveform {
        let scale = self.level / f64::from(2 * SIDE_CARRIERS).sqrt();
        let mut iq = Vec::with_capacity(2 * HALF_FRAMES * HALF_FRAME_SAMPLES);
        for slot in 0..HALF_FRAMES * SLOTS_PER_HALF_FRAME {
            for symbol in 0..SLOT_SYMBOLS {
                let prefix = if symbol == 0 {
                    FIRST_CP_UNITS
                } else {
                    CP_UNITS
                };
                let phases = self.phases(slot, symbol);
                for n in 0..(prefix + SYMBOL_UNITS) / UNITS_PER_SAMPLE {
                    let turns =
                        (n as f64 - (prefix / UNITS_PER_SAMPLE) as f64) * SUBCARRIER_HZ / RATE_HZ;
                    let (mut re, mut im) = (0.0, 0.0);
                    for (carrier, phase) in &phases {
                        let (sin, cos) = (TAU * turns * f64::from(*carrier) + phase).sin_cos();
                        re += cos;
                        im += sin;
                    }
                    iq.extend([(re * scale) as f32, (im * scale) as f32]);
                }
            }
        }
        debug_assert_eq!(
            iq.len() / 2 * UNITS_PER_SAMPLE,
            HALF_FRAMES * SLOTS_PER_HALF_FRAME * SLOT_UNITS
        );
        Waveform {
            iq,
            rate_hz: RATE_HZ,
            carrier_hz: self.carrier_hz,
        }
    }
}
