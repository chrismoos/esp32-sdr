use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use esp32_sdr::{Radio, RadioOptions};
use esp32_sdr_sim::{BoardPair, PairOptions};
use esp32_sdr_soapy::{Device, Direction, Read, TxEvent};
use num_complex::Complex32;

const RATE_HZ: f64 = 350_000.0;
const TIMEOUT: Duration = Duration::from_secs(5);
const MS_NS: i64 = 1_000_000;

/// The simulated boards need most of a CPU to run in real time.
fn one_at_a_time() -> MutexGuard<'static, ()> {
    static RUNNING: Mutex<()> = Mutex::new(());
    RUNNING.lock().unwrap_or_else(PoisonError::into_inner)
}

fn open(boards: &BoardPair) -> Device {
    let mut options = RadioOptions::new(boards.tx_port());
    options.rx_port = Some(boards.rx_port());
    Device::new(Radio::open(&options).unwrap())
}

fn receive(device: &Device, seconds: f64) {
    let rate_hz = device.sample_rate(Direction::Rx);
    let wanted = (rate_hz * seconds) as usize;
    let mut block = vec![Complex32::default(); 1024];
    let deadline = Instant::now() + TIMEOUT;
    let (mut received, mut end_ns) = (0, None);
    while received < wanted {
        assert!(Instant::now() < deadline, "{received} of {wanted} samples");
        match device.read(&mut block, Duration::from_millis(100)).unwrap() {
            Read::Samples { count, time_ns } => {
                if let Some(end_ns) = end_ns {
                    assert!((time_ns - end_ns as i64).abs() < 100);
                }
                end_ns = Some(time_ns as f64 + count as f64 * 1e9 / rate_hz);
                received += count;
            }
            Read::Lost => end_ns = None,
            Read::Timeout => {}
        }
    }
}

#[test]
fn rx_starts_retunes_and_starts_again_with_another_rate() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    let device = open(&boards);
    assert!(device.has_receiver());
    for rate_hz in [RATE_HZ, 200_000.0] {
        device.set_sample_rate(Direction::Rx, rate_hz).unwrap();
        device.set_gain(Direction::Rx, 0.0).unwrap();
        device.set_frequency(Direction::Rx, 100e6).unwrap();
        assert_eq!(device.frequency(Direction::Rx), 1845e6);
        device.activate(Direction::Rx, None).unwrap();
        assert!(device.set_sample_rate(Direction::Rx, 100e3).is_err());
        receive(&device, 0.3);
        for frequency_hz in [1_947.5e6, 1_962_512_345.0, 6e9] {
            device.set_frequency(Direction::Rx, frequency_hz).unwrap();
            receive(&device, 0.1);
        }
        assert_eq!(device.frequency(Direction::Rx), 2780e6);
        device.set_gain(Direction::Rx, 100.0).unwrap();
        assert_eq!(device.gain(Direction::Rx), 82.0);
        receive(&device, 0.1);
        device.deactivate(Direction::Rx);
    }
}

#[test]
fn losses_are_reported_once_and_not_after_a_restart() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(PairOptions::default());
    let device = open(&boards);
    device.set_sample_rate(Direction::Tx, RATE_HZ).unwrap();
    assert!(device.activate(Direction::Tx, None).is_err());
    device.set_frequency(Direction::Tx, 1_931e6).unwrap();
    assert!(device.set_frequency(Direction::Tx, 100e6).is_err());
    let samples = vec![Complex32::new(0.1, 0.0); (RATE_HZ * 0.02) as usize];
    for _ in 0..2 {
        device.activate(Direction::Tx, None).unwrap();
        let event = |timeout| device.tx_event(timeout).unwrap();
        assert_eq!(event(Duration::from_millis(100)), TxEvent::Timeout);
        let at = |offset_ns| Some(device.now_ns().unwrap() + offset_ns);
        device.write(&samples, at(-MS_NS), true).unwrap();
        assert_eq!(event(TIMEOUT), TxEvent::Late);
        assert_eq!(event(Duration::ZERO), TxEvent::Timeout);
        device.write(&samples, at(50 * MS_NS), false).unwrap();
        assert_eq!(event(TIMEOUT), TxEvent::Underflow);
        device.deactivate(Direction::Tx);
    }
    assert!(device.write(&samples, None, true).is_err());
}
