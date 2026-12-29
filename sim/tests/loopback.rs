//! The backend with both simulated boards, from the radio interface through the firmware's code
//! and back.

use std::f64::consts::TAU;
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use esp32_sdr::{Board, BoardRole, Radio, RadioOptions, Receiver, RxRead, Transmitter};
use esp32_sdr_sim::{BoardPair, PairOptions, SpeedBoard};
use num_complex::{Complex32, Complex64};

const MS: u64 = 240_000;
const TICK_HZ: f64 = 240e6;
const PERIOD: usize = 2048;
const TONES: usize = 40;
const ATTEMPTS: usize = 5;
const PHASE_BLOCK: usize = 256;
const DELAY_S: f64 = 3.7e-6;
const GSM_HZ: f64 = 1_625_000.0 / 6.0;
const WIDEST_HZ: f64 = 320_000.0;

/// The simulated boards need most of a CPU to run in real time.
fn one_at_a_time() -> MutexGuard<'static, ()> {
    static RUNNING: Mutex<()> = Mutex::new(());
    RUNNING.lock().unwrap_or_else(PoisonError::into_inner)
}

struct Signal {
    rate_hz: f64,
    tones: Vec<(i32, f64)>,
}

impl Signal {
    fn new(rate_hz: f64, width: f64) -> Self {
        let span = width * PERIOD as f64;
        Self {
            rate_hz,
            tones: (0..TONES)
                .map(|n| {
                    let bin = (n as f64 / (TONES - 1) as f64 - 0.5) * span;
                    (bin as i32, (n * n) as f64 * 0.5 / TONES as f64)
                })
                .collect(),
        }
    }

    fn samples(&self, count: usize) -> Vec<Complex32> {
        let level = 0.22 / (TONES as f64).sqrt();
        (0..count)
            .map(|n| {
                let sum: Complex64 = self
                    .tones
                    .iter()
                    .map(|(bin, phase)| {
                        let turns = f64::from(*bin) * n as f64 / PERIOD as f64 + phase;
                        Complex64::from_polar(level, TAU * turns.fract())
                    })
                    .sum();
                Complex32::new(sum.re as f32, sum.im as f32)
            })
            .collect()
    }

    fn measure(&self, period: &[Complex32]) -> Vec<Complex64> {
        self.tones
            .iter()
            .map(|(bin, phase)| {
                let sum: Complex64 = (0..)
                    .zip(period)
                    .map(|(n, sample)| {
                        let turns = f64::from(*bin) * f64::from(n) / PERIOD as f64 + phase;
                        Complex64::new(sample.re.into(), sample.im.into())
                            * Complex64::from_polar(1.0, -TAU * turns.fract())
                    })
                    .sum();
                sum / PERIOD as f64
            })
            .collect()
    }

    fn aligned(&self, tones: &[Complex64], delay_s: f64) -> Complex64 {
        (self.tones.iter().zip(tones))
            .map(|((bin, _), value)| {
                let hz = f64::from(*bin) * self.rate_hz / PERIOD as f64;
                value * Complex64::from_polar(1.0, TAU * hz * delay_s)
            })
            .sum::<Complex64>()
            / TONES as f64
    }
}

#[derive(Debug)]
struct Result {
    delay_s: f64,
    offset_hz: f64,
    residual_db: f64,
}

fn compare(signal: &Signal, samples: &[Complex32], at: u64, sent: u64) -> Result {
    let from_start = (at as f64 - sent as f64) / TICK_HZ * signal.rate_hz;
    let skip = (PERIOD as f64 - from_start.rem_euclid(PERIOD as f64)).ceil() as usize % PERIOD;
    let late_s = ((from_start + skip as f64).rem_euclid(PERIOD as f64)) / signal.rate_hz;
    let used = &samples[skip..skip + 2 * PERIOD];
    let coarse = [&used[..PERIOD], &used[PERIOD..]].map(|period| signal.measure(period));
    let turn: Complex64 = coarse[1]
        .iter()
        .zip(&coarse[0])
        .map(|(b, a)| b * a.conj())
        .sum();
    let offset_hz = turn.arg() / TAU * signal.rate_hz / PERIOD as f64;
    let used: Vec<Complex32> = (0..)
        .zip(used)
        .map(|(n, sample)| {
            let turns = -offset_hz * f64::from(n) / signal.rate_hz;
            sample * Complex32::from_polar(1.0, (TAU * turns) as f32)
        })
        .collect();
    let tones = signal.measure(&used[..PERIOD]);
    let strength = |delay: f64| signal.aligned(&tones, delay).norm();
    let mut delay = 0.0;
    let mut step = 0.1 / signal.rate_hz;
    for n in -400..400 {
        let candidate = f64::from(n) * step;
        if strength(candidate) > strength(delay) {
            delay = candidate;
        }
    }
    while step > 1e-11 {
        delay = [delay - step, delay, delay + step]
            .into_iter()
            .max_by(|a, b| strength(*a).total_cmp(&strength(*b)))
            .unwrap();
        step /= 1.5;
    }
    let gain = signal.aligned(&tones, delay);
    let expected: Vec<Complex64> = (0..PERIOD)
        .map(|n| {
            let seconds = n as f64 / signal.rate_hz - delay;
            (signal.tones.iter())
                .map(|(bin, phase)| {
                    let hz = f64::from(*bin) * signal.rate_hz / PERIOD as f64;
                    gain * Complex64::from_polar(1.0, TAU * (hz * seconds + phase))
                })
                .sum()
        })
        .collect();
    // The receive board keeps improving its frequency, which turns the phase slowly.
    let (mut wrong, mut total) = (0.0, 0.0);
    for (got, expected) in used[..PERIOD]
        .chunks(PHASE_BLOCK)
        .zip(expected.chunks(PHASE_BLOCK))
    {
        let got = got.iter().map(|x| Complex64::new(x.re.into(), x.im.into()));
        let turn: Complex64 = got.clone().zip(expected).map(|(x, e)| x * e.conj()).sum();
        let turn = turn / turn.norm();
        wrong += got
            .zip(expected)
            .map(|(x, e)| (x - turn * e).norm_sqr())
            .sum::<f64>();
        total += expected.iter().map(|e| e.norm_sqr()).sum::<f64>();
    }
    Result {
        delay_s: delay + late_s,
        offset_hz,
        residual_db: 10.0 * (wrong / total).log10(),
    }
}

type Streams = (Transmitter, Receiver);

fn options(boards: &BoardPair, rate_error_ppb: f64) -> RadioOptions {
    let mut options = RadioOptions::new(boards.tx_port());
    options.rx_port = Some(boards.rx_port());
    options.rate_error_ppb = Some(rate_error_ppb);
    options.rx_digital_gain_db = 6.0;
    options
}

fn open(boards: &BoardPair, rate_error_ppb: f64, rate_hz: f64, frequency_hz: f64) -> Streams {
    let radio = Radio::open(&options(boards, rate_error_ppb)).unwrap();
    start(radio, rate_hz, frequency_hz)
}

fn start(mut radio: Radio, rate_hz: f64, frequency_hz: f64) -> Streams {
    tune(&mut radio, rate_hz, frequency_hz);
    let tx = radio.transmit().unwrap();
    (tx, radio.receive(None).unwrap())
}

fn tune(radio: &mut Radio, rate_hz: f64, frequency_hz: f64) {
    radio.set_tx_sample_rate(rate_hz).unwrap();
    radio.set_tx_frequency(frequency_hz).unwrap();
    radio.set_rx_sample_rate(rate_hz).unwrap();
    radio.set_rx_frequency(frequency_hz).unwrap();
}

/// Sends the signal at an arbitrary tick and measures it. On a busy computer the host can be late,
/// so the exchange is repeated when the backend counts lost samples.
fn exchange((tx, rx): &mut Streams, signal: &Signal) -> Result {
    let samples = signal.samples(6 * PERIOD);
    let mut losses = Vec::new();
    for _ in 0..ATTEMPTS {
        let before = tx.health().unwrap();
        let result = exchange_once(tx, rx, signal, &samples);
        let after = tx.health().unwrap();
        if let (Some(result), true) = (result, before == after) {
            return result;
        }
        losses.push(after);
    }
    panic!("every attempt lost samples: {losses:?}");
}

fn exchange_once(
    tx: &mut Transmitter,
    rx: &mut Receiver,
    signal: &Signal,
    samples: &[Complex32],
) -> Option<Result> {
    let start = tx.now().unwrap() + 100 * MS + 1237;
    for (n, block) in samples.chunks(500).enumerate() {
        let at = start + (n as f64 * 500.0 * TICK_HZ / signal.rate_hz).round() as u64;
        tx.write(block, Some(at), false).unwrap();
    }
    tx.end_burst().unwrap();
    let from = start + (1.2 * PERIOD as f64 / signal.rate_hz * TICK_HZ) as u64;
    let (at, received) = record(rx, signal.rate_hz, from, 3 * PERIOD)?;
    Some(compare(signal, &received, at, start))
}

fn record(
    rx: &mut Receiver,
    rate_hz: f64,
    from: u64,
    count: usize,
) -> Option<(u64, Vec<Complex32>)> {
    let mut block = vec![Complex32::default(); 777];
    let (mut first, mut out) = (0, Vec::new());
    while out.len() < count {
        let tick = match rx.read(&mut block, Duration::from_secs(2)).unwrap() {
            RxRead::Samples { count, tick } if count == block.len() => tick,
            _ => return None,
        };
        if out.is_empty() && tick < from {
            continue;
        }
        if out.is_empty() {
            first = tick;
        } else {
            let expected = first as f64 + out.len() as f64 * TICK_HZ / rate_hz;
            assert!((tick as f64 - expected).abs() < 2.0);
        }
        out.extend_from_slice(&block);
    }
    Some((first, out))
}

#[test]
fn bursts_arrive_on_time_and_frequency_at_every_rate() {
    let _alone = one_at_a_time();
    for (tx_ppb, rx_ppb) in [(0.0, 0.0), (-8000.0, 21_000.0)] {
        let boards = BoardPair::new(PairOptions {
            tx_ppb,
            rx_ppb,
            delay_s: DELAY_S,
            ..PairOptions::default()
        });
        for (rate_hz, frequency_hz) in [
            (48_600.0, 1_960_030_000.0),
            (97_200.0, 1_960_000_000.0),
            (GSM_HZ, 1_930_400_000.0),
            (350_000.0, 1_845_000_000.0),
            (4.0 * GSM_HZ, 2_345_678_901.0),
        ] {
            let mut streams = open(&boards, tx_ppb, rate_hz, frequency_hz);
            let width = 0.8 * (WIDEST_HZ / rate_hz).min(1.0);
            let result = exchange(&mut streams, &Signal::new(rate_hz, width));
            println!("{tx_ppb} {rx_ppb} ppb, {rate_hz:.0} Hz: {result:?}");
            assert!((result.delay_s - DELAY_S).abs() < 50e-9, "{result:?}");
            assert!(result.offset_hz.abs() < 5.0, "{result:?}");
            assert!(result.residual_db < -30.0, "{result:?}");
        }
    }
}

#[test]
fn a_transmit_offset_keeps_a_gsm_carrier_intact_at_four_samples_per_symbol() {
    const GSM_WIDTH_HZ: f64 = 240_000.0;
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions {
        delay_s: DELAY_S,
        ..PairOptions::default()
    });
    let rate_hz = 4.0 * GSM_HZ;
    let mut radio = Radio::open(&options(&boards, 0.0)).unwrap();
    radio.set_tx_lo_offset(-125_000.0).unwrap();
    let mut streams = start(radio, rate_hz, 1_931_000_000.0);
    let result = exchange(&mut streams, &Signal::new(rate_hz, GSM_WIDTH_HZ / rate_hz));
    println!("{result:?}");
    assert!((result.delay_s - DELAY_S).abs() < 50e-9, "{result:?}");
    assert!(result.residual_db < -30.0, "{result:?}");
}

#[test]
fn a_narrow_carrier_at_a_high_sample_rate_stays_intact() {
    const DAMPS_WIDTH_HZ: f64 = 30_000.0;
    const RATE_HZ: f64 = 777_600.0;
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions {
        delay_s: DELAY_S,
        ..PairOptions::default()
    });
    let mut radio = Radio::open(&options(&boards, 0.0)).unwrap();
    radio.set_tx_bandwidth(50_000.0).unwrap();
    let mut streams = start(radio, RATE_HZ, 1_939_530_000.0);
    let result = exchange(
        &mut streams,
        &Signal::new(RATE_HZ, DAMPS_WIDTH_HZ / RATE_HZ),
    );
    println!("{result:?}");
    assert!((result.delay_s - DELAY_S).abs() < 50e-9, "{result:?}");
    assert!(result.residual_db < -30.0, "{result:?}");
}

#[test]
fn the_delay_repeats_after_restart_retune_and_reconnect() {
    let _alone = one_at_a_time();
    let rate_hz = 97_200.0;
    let boards = BoardPair::new(PairOptions {
        tx_ppb: 5000.0,
        rx_ppb: -9000.0,
        delay_s: DELAY_S,
        ..PairOptions::default()
    });
    let signal = Signal::new(rate_hz, 0.8);
    let mut delays = Vec::new();
    for _ in 0..2 {
        let mut radio = Radio::open(&options(&boards, 5000.0)).unwrap();
        tune(&mut radio, rate_hz, 1_960e6);
        for _ in 0..2 {
            let mut streams = (radio.transmit().unwrap(), radio.receive(None).unwrap());
            delays.push(exchange(&mut streams, &signal).delay_s);
            streams.0.set_frequency(1_970.02e6).unwrap();
            streams.1.set_frequency(1_970.02e6).unwrap();
            delays.push(exchange(&mut streams, &signal).delay_s);
        }
        drop(radio);
        boards.unplug();
    }
    println!("{delays:?}");
    assert!(
        delays.iter().all(|delay| (delay - DELAY_S).abs() < 50e-9),
        "{delays:?}"
    );
}

#[test]
fn nothing_is_sent_without_a_transmitter() {
    const RATE_HZ: f64 = 97_200.0;
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    let mut radio = Radio::open(&options(&boards, 0.0)).unwrap();
    tune(&mut radio, RATE_HZ, 1_960e6);
    let mut rx = radio.receive(None).unwrap();
    let samples = Signal::new(RATE_HZ, 0.8).samples(9720);
    let mut level = || {
        let from = radio.clock().now().unwrap() + 30 * MS;
        let (_, received) = record(&mut rx, RATE_HZ, from, 1000).unwrap();
        received.iter().map(|x| x.norm()).fold(0.0, f32::max)
    };
    assert_eq!(level(), 0.0);
    let mut tx = radio.transmit().unwrap();
    tx.write(&samples, None, false).unwrap();
    assert!(level() > 0.05);
    drop(tx);
    assert_eq!(level(), 0.0);
}

#[test]
fn reception_with_a_start_time_begins_at_it() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    let mut radio = Radio::open(&options(&boards, 0.0)).unwrap();
    tune(&mut radio, GSM_HZ, 1_931e6);
    let begin = radio.clock().now().unwrap() + 1500 * MS;
    let mut rx = radio.receive(Some(begin)).unwrap();
    let mut block = [Complex32::default(); 100];
    let RxRead::Samples { tick, .. } = rx.read(&mut block, Duration::from_secs(3)).unwrap() else {
        panic!("no samples");
    };
    let late = tick - begin;
    assert!((late as f64) < TICK_HZ / GSM_HZ + 1.0, "{late} ticks");
}

#[test]
fn a_stream_that_begins_late_is_sent_once_it_is_in_time() {
    let _running = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    let (mut tx, mut rx) = open(&boards, 0.0, GSM_HZ, 1960e6);
    let mut at = tx.now().unwrap() - 10 * MS;
    let end = at + 200 * MS;
    let block = [Complex32::new(0.5, 0.0); 500];
    let block_ticks = (block.len() as f64 * TICK_HZ / GSM_HZ).round() as u64;
    while at < end {
        tx.write(&block, Some(at), false).unwrap();
        at += block_ticks;
    }
    tx.end_burst().unwrap();
    assert!(tx.health().unwrap().late > 0);
    let (_, received) = record(&mut rx, GSM_HZ, end - 60 * MS, PERIOD).unwrap();
    let power = received.iter().map(|x| x.norm_sqr()).sum::<f32>() / received.len() as f32;
    assert!(power > 0.01, "{power}");
}

#[test]
fn a_late_burst_is_dropped_and_counted() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    let (mut tx, _rx) = open(&boards, 0.0, 97_200.0, 1_960e6);
    let samples = Signal::new(97_200.0, 0.8).samples(500);
    let now = tx.now().unwrap();
    tx.write(&samples, Some(now - MS), true).unwrap();
    assert_eq!(tx.health().unwrap().late, 1);
    let now = tx.now().unwrap();
    tx.write(&samples, Some(now + 30 * MS), true).unwrap();
    std::thread::sleep(Duration::from_millis(50));
    let health = tx.health().unwrap();
    assert_eq!((health.late, health.underflows), (1, 0));
}

#[test]
fn a_missing_pulse_fails_rx_and_not_tx() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions {
        pulse_connected: false,
        ..PairOptions::default()
    });
    let mut radio = Radio::open(&options(&boards, 0.0)).unwrap();
    tune(&mut radio, 97_200.0, 1_960e6);
    let Err(error) = radio.receive(None) else {
        panic!("reception started");
    };
    assert!(error.to_string().contains("GPIO 4"), "{error}");
    let mut tx = radio.transmit().unwrap();
    tx.write(&[Complex32::new(0.5, 0.0); 1000], None, true)
        .unwrap();
}

#[test]
fn either_board_can_have_either_role() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    for (tx_port, rx_port) in [
        (boards.tx_port(), boards.rx_port()),
        (boards.rx_port(), boards.tx_port()),
        (boards.tx_port(), boards.rx_port()),
    ] {
        let mut options = options(&boards, 0.0);
        options.tx_port = tx_port.clone();
        options.rx_port = Some(rx_port.clone());
        drop(Radio::open(&options).unwrap());
        for (port, role) in [
            (&tx_port, BoardRole::Transmit),
            (&rx_port, BoardRole::Receive),
        ] {
            let board = Board::identify(port.as_ref()).unwrap();
            assert_eq!(board.identity().role, role);
        }
    }
}

#[test]
fn a_speed_test_board_is_refused() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    let mut options = options(&boards, 0.0);
    options.tx_port = std::sync::Arc::new(SpeedBoard {
        role: 3,
        damage_every: 0,
    });
    let Err(error) = Radio::open(&options) else {
        panic!("the radio opened");
    };
    assert!(error.to_string().contains("Flash the radio firmware"));
}
