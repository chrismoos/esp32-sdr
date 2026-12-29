use std::ops::RangeInclusive;
use std::time::{Duration, Instant};

use esp32_sdr::error::Error;
use esp32_sdr::{Clock, Radio, Receiver, RxRead, TICK_HZ, Transmitter, TxHealth};
use log::{info, warn};
use num_complex::Complex32;
use parking_lot::{Mutex, MutexGuard};

use crate::Settings;

const NANOS_PER_SECOND: i128 = 1_000_000_000;
const EVENT_POLL: Duration = Duration::from_millis(5);
const GAP_REPORT_INTERVAL: Duration = Duration::from_secs(10);

/// A serial port can be opened only once, so detection waits for a radio that is being opened.
static PORTS: Mutex<()> = Mutex::new(());

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    Tx,
    Rx,
}

impl Direction {
    fn name(self) -> &'static str {
        match self {
            Self::Tx => "TX",
            Self::Rx => "RX",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Read {
    Samples { count: usize, time_ns: i64 },
    Lost,
    Timeout,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TxEvent {
    Underflow,
    Late,
    Timeout,
}

#[derive(Clone, Copy, Default)]
struct Tuning {
    frequency_hz: f64,
    bandwidth_hz: Option<f64>,
}

struct Shared {
    radio: Radio,
    tx: Tuning,
    rx: Tuning,
}

impl Shared {
    fn tuning(&mut self, direction: Direction) -> &mut Tuning {
        match direction {
            Direction::Tx => &mut self.tx,
            Direction::Rx => &mut self.rx,
        }
    }
}

#[derive(Default)]
struct Events {
    seen: TxHealth,
    pending_underflows: u64,
    pending_late: u64,
    reported: TxHealth,
    reported_at: Option<Instant>,
}

/// The radio behind one SoapySDR device. Locks are taken in the order `shared`, `tx`, `rx`,
/// `events`.
pub struct Device {
    shared: Mutex<Shared>,
    tx: Mutex<Option<Transmitter>>,
    rx: Mutex<Option<Receiver>>,
    events: Mutex<Events>,
    clock: Clock,
    has_receiver: bool,
}

fn ns_to_tick(time_ns: i64) -> Result<u64, Error> {
    let half = NANOS_PER_SECOND / 2;
    let tick = (i128::from(time_ns) * i128::from(TICK_HZ) + half) / NANOS_PER_SECOND;
    u64::try_from(tick).map_err(|_| Error::invalid_setting("the time is negative"))
}

fn tick_to_ns(tick: u64) -> i64 {
    let ticks_per_second = i128::from(TICK_HZ);
    ((i128::from(tick) * NANOS_PER_SECOND + ticks_per_second / 2) / ticks_per_second) as i64
}

impl Device {
    pub fn open(settings: &Settings) -> Result<Self, Error> {
        let _ports = PORTS.lock();
        let mut radio = Radio::open(&settings.options()?)?;
        if let Some(offset_hz) = settings.tx_lo_offset_hz {
            radio.set_tx_lo_offset(offset_hz)?;
        }
        Ok(Self::new(radio))
    }

    /// Returns the serial number of a radio that can be opened with these settings.
    pub fn detect(settings: &Settings) -> Result<Option<String>, Error> {
        let _ports = PORTS.lock();
        esp32_sdr::detect(settings.tx_port.as_deref(), settings.rx_port.as_deref())
    }

    pub fn new(radio: Radio) -> Self {
        Self {
            clock: radio.clock(),
            has_receiver: radio.has_receiver(),
            shared: Mutex::new(Shared {
                radio,
                tx: Tuning::default(),
                rx: Tuning::default(),
            }),
            tx: Mutex::new(None),
            rx: Mutex::new(None),
            events: Mutex::new(Events::default()),
        }
    }

    pub fn has_receiver(&self) -> bool {
        self.has_receiver
    }

    pub fn rate_error_ppb(&self) -> i32 {
        self.shared.lock().radio.rate_error_ppb()
    }

    pub fn now_ns(&self) -> Result<i64, Error> {
        self.clock.now().map(tick_to_ns)
    }

    pub fn sample_rate_range_hz(&self) -> RangeInclusive<f64> {
        self.shared.lock().radio.sample_rate_range_hz()
    }

    pub fn frequency_range_hz(&self) -> RangeInclusive<f64> {
        self.shared.lock().radio.frequency_range_hz()
    }

    pub fn gain_range(&self, direction: Direction) -> RangeInclusive<f64> {
        let radio = &self.shared.lock().radio;
        match direction {
            Direction::Tx => radio.tx_gain_range_db(),
            Direction::Rx => radio.rx_gain_range(),
        }
    }

    /// Locks the settings when no stream uses them.
    fn idle(&self, direction: Direction) -> Result<MutexGuard<'_, Shared>, Error> {
        let shared = self.shared.lock();
        let active = match direction {
            Direction::Tx => self.tx.lock().is_some(),
            Direction::Rx => self.rx.lock().is_some(),
        };
        if active {
            return Err(Error::invalid_setting(format!(
                "{} must be stopped before its sample rate or bandwidth is changed",
                direction.name()
            )));
        }
        Ok(shared)
    }

    pub fn sample_rate(&self, direction: Direction) -> f64 {
        let radio = &self.shared.lock().radio;
        match direction {
            Direction::Tx => radio.tx_sample_rate_hz(),
            Direction::Rx => radio.rx_sample_rate_hz(),
        }
    }

    pub fn set_sample_rate(&self, direction: Direction, rate_hz: f64) -> Result<(), Error> {
        let radio = &mut self.idle(direction)?.radio;
        match direction {
            Direction::Tx => radio.set_tx_sample_rate(rate_hz)?,
            Direction::Rx => radio.set_rx_sample_rate(rate_hz)?,
        };
        Ok(())
    }

    pub fn bandwidth(&self, direction: Direction) -> f64 {
        let bandwidth_hz = self.shared.lock().tuning(direction).bandwidth_hz;
        bandwidth_hz.unwrap_or_else(|| self.sample_rate(direction))
    }

    pub fn set_bandwidth(&self, direction: Direction, bandwidth_hz: f64) -> Result<(), Error> {
        let mut shared = self.idle(direction)?;
        match direction {
            Direction::Tx => shared.radio.set_tx_bandwidth(bandwidth_hz)?,
            Direction::Rx => shared.radio.set_rx_bandwidth(bandwidth_hz)?,
        }
        shared.tuning(direction).bandwidth_hz = Some(bandwidth_hz);
        Ok(())
    }

    pub fn frequency(&self, direction: Direction) -> f64 {
        self.shared.lock().tuning(direction).frequency_hz
    }

    /// An RX frequency outside the range is replaced by the nearest one inside it, because
    /// applications tune receivers to the frequency of the last session.
    pub fn set_frequency(&self, direction: Direction, frequency_hz: f64) -> Result<(), Error> {
        let mut shared = self.shared.lock();
        let applied_hz = match direction {
            Direction::Tx => {
                shared.radio.set_tx_frequency(frequency_hz)?;
                if let Some(tx) = self.tx.lock().as_mut() {
                    tx.set_frequency(frequency_hz)?;
                }
                frequency_hz
            }
            Direction::Rx => {
                let range = shared.radio.frequency_range_hz();
                let nearest_hz = frequency_hz.clamp(*range.start(), *range.end());
                if nearest_hz != frequency_hz {
                    warn!(
                        "RX cannot be tuned to {frequency_hz} Hz and is tuned to {nearest_hz} Hz"
                    );
                }
                shared.radio.set_rx_frequency(nearest_hz)?;
                if let Some(rx) = self.rx.lock().as_mut() {
                    rx.set_frequency(nearest_hz)?;
                }
                nearest_hz
            }
        };
        shared.tuning(direction).frequency_hz = applied_hz;
        Ok(())
    }

    pub fn gain(&self, direction: Direction) -> f64 {
        let radio = &self.shared.lock().radio;
        match direction {
            Direction::Tx => radio.tx_gain_db(),
            Direction::Rx => radio.rx_gain(),
        }
    }

    pub fn set_gain(&self, direction: Direction, gain: f64) -> Result<(), Error> {
        let radio = &mut self.shared.lock().radio;
        match direction {
            Direction::Tx => {
                radio.set_tx_gain(gain)?;
                if let Some(tx) = self.tx.lock().as_mut() {
                    tx.set_gain(gain)?;
                }
            }
            Direction::Rx => {
                radio.set_rx_gain(gain)?;
                if let Some(rx) = self.rx.lock().as_mut() {
                    rx.set_gain(gain)?;
                }
            }
        }
        Ok(())
    }

    pub fn activate(&self, direction: Direction, time_ns: Option<i64>) -> Result<(), Error> {
        let radio = &self.shared.lock().radio;
        match direction {
            Direction::Tx => {
                if time_ns.is_some() {
                    return Err(Error::unsupported("starting TX at a time"));
                }
                let mut tx = self.tx.lock();
                if tx.is_none() {
                    *tx = Some(radio.transmit()?);
                    *self.events.lock() = Events::default();
                }
            }
            Direction::Rx => {
                let mut rx = self.rx.lock();
                if rx.is_none() {
                    *rx = Some(radio.receive(time_ns.map(ns_to_tick).transpose()?)?);
                }
            }
        }
        Ok(())
    }

    pub fn deactivate(&self, direction: Direction) {
        match direction {
            Direction::Tx => {
                let mut tx = self.tx.lock();
                if let Some(health) = tx.as_ref().and_then(|tx| tx.health().ok()) {
                    let events = self.events.lock();
                    if health != events.reported {
                        warn_about_gaps(health);
                    }
                }
                *tx = None;
            }
            Direction::Rx => *self.rx.lock() = None,
        }
    }

    pub fn read(&self, samples: &mut [Complex32], timeout: Duration) -> Result<Read, Error> {
        let mut rx = self.rx.lock();
        let rx =
            (rx.as_mut()).ok_or_else(|| Error::invalid_setting("the RX stream is inactive"))?;
        Ok(match rx.read(samples, timeout)? {
            RxRead::Samples { count, tick } => Read::Samples {
                count,
                time_ns: tick_to_ns(tick),
            },
            RxRead::Lost => Read::Lost,
            RxRead::Timeout => Read::Timeout,
        })
    }

    pub fn write(
        &self,
        samples: &[Complex32],
        time_ns: Option<i64>,
        end_of_burst: bool,
    ) -> Result<(), Error> {
        let mut tx = self.tx.lock();
        let tx =
            (tx.as_mut()).ok_or_else(|| Error::invalid_setting("the TX stream is inactive"))?;
        tx.write(samples, time_ns.map(ns_to_tick).transpose()?, end_of_burst)
    }

    /// Returns one event for each loss that the transmitter counts.
    pub fn tx_event(&self, timeout: Duration) -> Result<TxEvent, Error> {
        let deadline = Instant::now() + timeout;
        loop {
            let health = self.tx.lock().as_ref().map(Transmitter::health);
            let mut events = self.events.lock();
            if let Some(health) = health.transpose()? {
                events.add(health);
            }
            if let Some(event) = events.take() {
                return Ok(event);
            }
            drop(events);
            let rest = deadline.saturating_duration_since(Instant::now());
            if rest.is_zero() {
                return Ok(TxEvent::Timeout);
            }
            std::thread::sleep(rest.min(EVENT_POLL));
        }
    }
}

impl Events {
    fn add(&mut self, health: TxHealth) {
        self.pending_underflows += health.underflows.saturating_sub(self.seen.underflows);
        self.pending_late += health.late.saturating_sub(self.seen.late);
        self.seen = health;
        let due = (self.reported_at).is_none_or(|at| at.elapsed() >= GAP_REPORT_INTERVAL);
        if health != self.reported && due {
            warn_about_gaps(health);
            self.reported = health;
            self.reported_at = Some(Instant::now());
        }
    }

    fn take(&mut self) -> Option<TxEvent> {
        for (pending, event) in [
            (&mut self.pending_underflows, TxEvent::Underflow),
            (&mut self.pending_late, TxEvent::Late),
        ] {
            if *pending > 0 {
                *pending -= 1;
                return Some(event);
            }
        }
        None
    }
}

fn warn_about_gaps(health: TxHealth) {
    warn!(
        "TX has gaps since it was started: {} underflows, {} late",
        health.underflows, health.late
    );
}

impl Drop for Device {
    fn drop(&mut self) {
        for direction in [Direction::Tx, Direction::Rx] {
            self.deactivate(direction);
        }
        info!("the radio is closed");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_convert_to_ticks_and_back() {
        for tick in [0, 1, 239_999_999, 1 << 50] {
            assert_eq!(ns_to_tick(tick_to_ns(tick)).unwrap(), tick);
        }
        assert!(ns_to_tick(-1_000).is_err());
    }
}
