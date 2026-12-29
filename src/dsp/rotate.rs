use num_complex::Complex32;

const LANES: usize = 4;
/// Samples between exact phases, which limits the rounding error of the rotors.
const EXACT_SAMPLES: usize = 1024;

fn phasor(phase_rad: f64) -> Complex32 {
    Complex32::new(phase_rad.cos() as f32, phase_rad.sin() as f32)
}

/// Turns sample `n` by `start_rad + n * step_rad`.
pub(crate) fn rotate(samples: &mut [Complex32], start_rad: f64, step_rad: f64) {
    if start_rad == 0.0 && step_rad == 0.0 {
        return;
    }
    let lane_step = phasor(step_rad * LANES as f64);
    for (index, chunk) in samples.chunks_mut(EXACT_SAMPLES).enumerate() {
        let first = (index * EXACT_SAMPLES) as f64;
        let mut rotors: [Complex32; LANES] =
            std::array::from_fn(|lane| phasor(start_rad + step_rad * (first + lane as f64)));
        for group in chunk.chunks_mut(LANES) {
            for (sample, rotor) in group.iter_mut().zip(&mut rotors) {
                *sample *= *rotor;
                *rotor *= lane_step;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_phase_stays_exact_in_long_blocks() {
        let (start, step) = (0.3, -0.7345);
        let mut samples = vec![Complex32::new(1.0, 0.0); 5003];
        rotate(&mut samples, start, step);
        for (n, sample) in samples.iter().enumerate() {
            assert!(
                (sample - phasor(start + step * n as f64)).norm() < 1e-4,
                "{n}"
            );
        }
    }
}
