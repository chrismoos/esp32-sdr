use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::Instant;

use esp32_sdr::{Board, LteCarrier, Radio, RadioOptions, measure_crystal_error};
use esp32_sdr_sim::{BoardPair, LteDownlink, PairOptions};

const NOISE: PairOptions = PairOptions {
    tx_ppb: 0.0,
    rx_ppb: 0.0,
    delay_s: 0.0,
    gain: 0.5,
    noise: 60.0,
    pulse_connected: true,
};
const DOWNLINK: LteDownlink = LteDownlink {
    carrier_hz: 1_962_500_000.0,
    cell: 1,
    level: 40.0,
};

fn one_at_a_time() -> MutexGuard<'static, ()> {
    static RUNNING: Mutex<()> = Mutex::new(());
    RUNNING.lock().unwrap_or_else(PoisonError::into_inner)
}

fn options(boards: &BoardPair) -> RadioOptions {
    let mut options = RadioOptions::new(boards.tx_port());
    options.rx_port = Some(boards.rx_port());
    options
}

#[test]
fn the_transmit_crystal_is_measured_against_a_carrier() {
    let _alone = one_at_a_time();
    for (cell, (tx_ppb, rx_ppb, carrier_hz)) in [
        (-8000.0, 21_000.0, 1_962_500_000.0),
        (12_345.0, -6_000.0, 2_115_000_000.0),
        (0.0, 0.0, 1_935_300_000.0),
    ]
    .into_iter()
    .enumerate()
    {
        let boards = BoardPair::near_lte(
            PairOptions {
                tx_ppb,
                rx_ppb,
                ..NOISE
            },
            &LteDownlink {
                carrier_hz,
                cell,
                ..DOWNLINK
            },
        );
        let found =
            measure_crystal_error(&options(&boards), LteCarrier::Center(carrier_hz)).unwrap();
        println!("{tx_ppb} ppb: {found:?}");
        assert!((found.rate_error_ppb - tx_ppb).abs() < 50.0, "{found:?}");
        assert!(found.uncertainty_ppb < 30.0, "{found:?}");
        let stored = Board::identify(boards.tx_port().as_ref())
            .unwrap()
            .identity()
            .crystal_error_ppb;
        assert_eq!(stored.map(f64::from), Some(found.rate_error_ppb));
    }
}

#[test]
fn a_radio_can_measure_its_crystal_while_opening() {
    let _alone = one_at_a_time();
    let boards = BoardPair::near_lte(
        PairOptions {
            tx_ppb: 5000.0,
            ..NOISE
        },
        &DOWNLINK,
    );
    let mut options = options(&boards);
    options.crystal_reference = Some(LteCarrier::Center(DOWNLINK.carrier_hz));
    let open = || {
        let started = Instant::now();
        Radio::open(&options).unwrap();
        started.elapsed()
    };
    let (unknown, stored) = (open(), open());
    assert!(stored < unknown.mul_f64(0.75), "{unknown:?}, {stored:?}");
}

#[test]
fn a_missing_carrier_is_an_error() {
    let _alone = one_at_a_time();
    let boards = BoardPair::new(NOISE);
    let options = options(&boards);
    let measure = |carrier| {
        measure_crystal_error(&options, carrier)
            .unwrap_err()
            .to_string()
    };
    let error = measure(LteCarrier::Center(DOWNLINK.carrier_hz));
    assert!(error.contains("1962.5 MHz"), "{error}");
    assert!(measure(LteCarrier::Center(1_962_550_000.0)).contains("100 kHz"));
}

#[test]
#[ignore = "takes minutes"]
fn a_scan_finds_the_carrier() {
    let _alone = one_at_a_time();
    let boards = BoardPair::near_lte(
        PairOptions {
            tx_ppb: -8000.0,
            rx_ppb: 3000.0,
            ..NOISE
        },
        &DOWNLINK,
    );
    let found = measure_crystal_error(&options(&boards), LteCarrier::Scan).unwrap();
    println!("{found:?}");
    assert_eq!(found.carrier_hz, DOWNLINK.carrier_hz);
    assert!((found.rate_error_ppb + 8000.0).abs() < 50.0, "{found:?}");
}
