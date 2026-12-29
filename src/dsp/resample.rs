use num_complex::Complex32;

const MIN_TAPS_PER_PHASE: usize = 16;
const BLACKMAN_TRANSITION_SPAN: f64 = 6.0;
const LANES: usize = 8;

fn tap_count(input_rate_hz: f64, output_rate_hz: f64, passband_hz: f64) -> usize {
    let transition = (input_rate_hz.min(output_rate_hz) / 2.0 - passband_hz) / input_rate_hz;
    ((BLACKMAN_TRANSITION_SPAN / transition).ceil() as usize)
        .max(MIN_TAPS_PER_PHASE)
        .next_multiple_of(LANES)
}

fn dot(taps: &[f32], samples: &[f32]) -> f32 {
    let mut sums = [0.0; LANES];
    for (taps, samples) in taps.chunks_exact(LANES).zip(samples.chunks_exact(LANES)) {
        for ((sum, tap), sample) in sums.iter_mut().zip(taps).zip(samples) {
            *sum += tap * sample;
        }
    }
    sums.iter().sum()
}

pub(crate) struct RationalResampler {
    phases: Vec<Vec<f32>>,
    steps: usize,
    taps_per_phase: usize,
    re: Vec<f32>,
    im: Vec<f32>,
    head: usize,
    numerator: usize,
    denominator: usize,
    phase: usize,
}

impl RationalResampler {
    pub(crate) fn new(
        numerator: usize,
        denominator: usize,
        input_rate_hz: f64,
        passband_hz: f64,
    ) -> Self {
        Self::with_phase_limit(
            numerator,
            denominator,
            input_rate_hz,
            passband_hz,
            numerator,
        )
    }

    pub(crate) fn with_phase_limit(
        numerator: usize,
        denominator: usize,
        input_rate_hz: f64,
        passband_hz: f64,
        max_phases: usize,
    ) -> Self {
        let output_rate_hz = input_rate_hz * numerator as f64 / denominator as f64;
        let taps_per_phase = tap_count(input_rate_hz, output_rate_hz, passband_hz);
        let stopband_hz = input_rate_hz.min(output_rate_hz) / 2.0;
        let cutoff = (passband_hz + stopband_hz) / (2.0 * input_rate_hz);
        let steps = numerator.min(max_phases);
        let phases = (0..numerator.min(steps + 1))
            .map(|phase| {
                let fraction = phase as f64 / steps as f64;
                let mut taps = (0..taps_per_phase)
                    .map(|lag| {
                        let distance = lag as f64 + fraction - (taps_per_phase / 2) as f64;
                        let angle = std::f64::consts::TAU * cutoff * distance;
                        let sinc = if angle.abs() < f64::EPSILON {
                            2.0 * cutoff
                        } else {
                            angle.sin() / (std::f64::consts::PI * distance)
                        };
                        let window_angle =
                            std::f64::consts::TAU * (distance / taps_per_phase as f64 + 0.5);
                        let window =
                            0.42 - 0.5 * window_angle.cos() + 0.08 * (2.0 * window_angle).cos();
                        (sinc * window) as f32
                    })
                    .collect::<Vec<_>>();
                let sum: f32 = taps.iter().sum();
                for tap in &mut taps {
                    *tap /= sum;
                }
                taps
            })
            .collect();
        Self {
            phases,
            steps,
            taps_per_phase,
            re: vec![0.0; taps_per_phase * 2],
            im: vec![0.0; taps_per_phase * 2],
            head: 0,
            numerator,
            denominator,
            phase: 0,
        }
    }

    pub(crate) fn group_delay_samples(&self) -> usize {
        self.taps_per_phase / 2
    }

    /// `phase` counts steps of 1 / numerator input samples from the next input.
    pub(crate) fn start_at_phase(&mut self, phase: usize) {
        self.phase = phase;
    }

    fn nearest_phase(&self) -> usize {
        if self.steps == self.numerator {
            self.phase
        } else {
            (self.phase * self.steps + self.numerator / 2) / self.numerator
        }
    }

    pub(crate) fn process_into(&mut self, input: &[Complex32], output: &mut Vec<Complex32>) {
        output.clear();
        output.reserve(
            input.len() * self.numerator / self.denominator
                + self.numerator.div_ceil(self.denominator),
        );
        for sample in input {
            self.head = (self.head + self.taps_per_phase - 1) % self.taps_per_phase;
            self.re[self.head] = sample.re;
            self.re[self.head + self.taps_per_phase] = sample.re;
            self.im[self.head] = sample.im;
            self.im[self.head + self.taps_per_phase] = sample.im;
            while self.phase < self.numerator {
                let taps = &self.phases[self.nearest_phase()];
                let window = self.head..self.head + self.taps_per_phase;
                output.push(Complex32::new(
                    dot(taps, &self.re[window.clone()]),
                    dot(taps, &self.im[window]),
                ));
                self.phase += self.denominator;
            }
            self.phase -= self.numerator;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEVICE_RATE: f64 = 9_720_000.0;
    const CLIENT_RATE: f64 = 4_915_200.0;
    const PASSBAND: f64 = 750_000.0;

    fn tone(length: usize, frequency: f64, rate: f64) -> Vec<Complex32> {
        (0..length)
            .map(|n| {
                let phase = std::f64::consts::TAU * frequency * n as f64 / rate;
                Complex32::new(phase.cos() as f32, phase.sin() as f32)
            })
            .collect()
    }

    fn magnitude(samples: &[Complex32], frequency: f64, rate: f64) -> f32 {
        samples
            .iter()
            .enumerate()
            .map(|(n, s)| {
                let phase = -std::f64::consts::TAU * frequency * n as f64 / rate;
                *s * Complex32::new(phase.cos() as f32, phase.sin() as f32)
            })
            .sum::<Complex32>()
            .norm()
            / samples.len() as f32
    }

    #[test]
    fn a_conversion_keeps_exact_counts_and_phase_across_short_reads() {
        for (up, down, rate, count) in [
            (2025, 1024, CLIENT_RATE, 24_576),
            (1024, 2025, DEVICE_RATE, 48_600),
        ] {
            let input = tone(count * 3, 600_000.0, rate);
            let mut whole = RationalResampler::new(up, down, rate, PASSBAND);
            let mut split = RationalResampler::new(up, down, rate, PASSBAND);
            let mut expected = Vec::new();
            whole.process_into(&input, &mut expected);
            let mut actual = Vec::new();
            let mut part = Vec::new();
            for chunk in input.chunks(2705) {
                split.process_into(chunk, &mut part);
                actual.extend_from_slice(&part);
            }
            assert_eq!(actual, expected);
            assert_eq!(actual.len(), input.len() * up / down);
            let steady = &actual[actual.len() / 2..];
            let amplitude = magnitude(steady, 600_000.0, rate * up as f64 / down as f64);
            assert!((amplitude - 1.0).abs() < 0.003, "amplitude={amplitude}");
        }
    }

    #[test]
    fn a_limited_phase_set_keeps_the_rate_and_the_requested_delay() {
        const RATE: f64 = 100_000.0;
        const TONE: f64 = 20_000.0;
        const UP: usize = 100_003;
        const DOWN: usize = 40_000;
        const START: usize = 31_234;
        let mut resampler = RationalResampler::with_phase_limit(UP, DOWN, RATE, 40_000.0, 4096);
        let delay = resampler.group_delay_samples() as f64;
        resampler.start_at_phase(START);
        let mut output = Vec::new();
        resampler.process_into(&tone(20_000, TONE, RATE), &mut output);
        for (n, sample) in output.iter().enumerate().skip(output.len() / 2) {
            let input = (START + n * DOWN) as f64 / UP as f64 - delay;
            let phase = std::f64::consts::TAU * TONE * input / RATE;
            let expected = Complex32::new(phase.cos() as f32, phase.sin() as f32);
            assert!((sample - expected).norm() < 0.001, "output {n}");
        }
    }

    #[test]
    fn a_conversion_rejects_tx_images_and_rx_aliases() {
        let mut tx = RationalResampler::new(2025, 1024, CLIENT_RATE, PASSBAND);
        let mut output = Vec::new();
        tx.process_into(&tone(24_576 * 4, 600_000.0, CLIENT_RATE), &mut output);
        let image = magnitude(&output[48_600..], 600_000.0 - CLIENT_RATE, DEVICE_RATE);
        assert!(image < 0.001, "TX image={image}");
        let mut rx = RationalResampler::new(1024, 2025, DEVICE_RATE, PASSBAND);
        rx.process_into(&tone(48_600 * 4, 3_000_000.0, DEVICE_RATE), &mut output);
        let power = output[24_576..].iter().map(|s| s.norm_sqr()).sum::<f32>()
            / (output.len() - 24_576) as f32;
        assert!(power < 1e-6, "RX alias power={power}");
    }
}
