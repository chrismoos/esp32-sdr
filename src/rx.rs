use std::sync::Arc;
use std::time::{Duration, Instant};

use num_complex::Complex32;

use crate::convert::RxConverter;
use crate::error::Error;
use crate::pair::{Pair, RxSettings};
use crate::plan::{Signal, TICK_HZ, Tuning};

pub(crate) const GAIN_MAX: u8 = 82;
/// The receive board needs 0.7 s to follow the frame pulse after the transmit board has started.
const START_TIMEOUT: Duration = Duration::from_secs(4);
const SILENCE_TIMEOUT: Duration = Duration::from_secs(2);

struct Active {
    tuning: Tuning,
    converter: RxConverter,
    last_block: Instant,
}

/// Result of [`Receiver::read`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxRead {
    /// `count` samples were read, and the first one was received at `tick`. The count is lower than
    /// the length of the buffer when the time is over or when samples were lost after them.
    Samples {
        count: usize,
        tick: u64,
    },
    /// Samples were lost before the next ones.
    Lost,
    Timeout,
}

/// The running receive board, which stops when this is dropped.
pub struct Receiver {
    pair: Arc<Pair>,
    signal: Signal,
    gain: u8,
    digital_steps: u8,
    frequency_hz: f64,
    active: Option<Active>,
    ready: Vec<Complex32>,
    taken: usize,
    ready_first: u64,
    begin: u64,
    after_loss: bool,
}

pub(crate) fn gain_index(gain_db: f64) -> Result<u8, Error> {
    crate::check::finite(gain_db, "RX gain")?;
    Ok(gain_db.round().clamp(0.0, f64::from(GAIN_MAX)) as u8)
}

pub(crate) fn plan_rx(signal: &Signal, frequency_hz: f64, pair: &Pair) -> Result<Tuning, Error> {
    signal.tune("RX", frequency_hz, pair.mhz(), true)
}

impl Receiver {
    pub(crate) fn start(
        pair: Arc<Pair>,
        signal: Signal,
        gain: u8,
        digital_steps: u8,
        frequency_hz: f64,
        tick: Option<u64>,
    ) -> Result<Self, Error> {
        signal.warn_when_limited("RX");
        let mut receiver = Self {
            pair,
            signal,
            gain,
            digital_steps,
            frequency_hz,
            active: None,
            ready: Vec::new(),
            taken: 0,
            ready_first: 0,
            begin: 0,
            after_loss: false,
        };
        receiver.begin = tick.map_or(0, |tick| receiver.sample_at(tick));
        receiver.configure()?;
        receiver.pair.log_rx_clock();
        Ok(receiver)
    }

    fn configure(&mut self) -> Result<(), Error> {
        let tuning = plan_rx(&self.signal, self.frequency_hz, &self.pair)?;
        self.ready.clear();
        self.taken = 0;
        self.active = None;
        self.pair.configure_rx(&RxSettings {
            tuning,
            gain: self.gain,
            digital_steps: self.digital_steps,
        })?;
        self.pair.wait_for_rx(START_TIMEOUT)?;
        self.active = Some(Active {
            tuning,
            converter: RxConverter::new(
                self.signal.rate,
                tuning.wire_hz,
                self.digital_steps,
                tuning.mixer_hz(),
            ),
            last_block: Instant::now(),
        });
        Ok(())
    }

    fn restart(&mut self) -> Result<(), Error> {
        self.configure()?;
        self.after_loss = true;
        Ok(())
    }

    fn refill(&mut self, deadline: Instant) -> Result<bool, Error> {
        let active = self
            .active
            .as_mut()
            .ok_or_else(|| Error::invalid_setting("the receiver could not be restarted"))?;
        let silent = active.last_block + SILENCE_TIMEOUT;
        let Some(block) = self.pair.next_block(deadline.min(silent))? else {
            return if Instant::now() >= silent {
                Err(self.pair.rx_error())
            } else {
                Ok(false)
            };
        };
        active.last_block = Instant::now();
        let read = self.ready.len() as u64;
        self.taken = 0;
        let offset_hz = active.tuning.offset_hz(block.lo_offset_hz);
        let started = active
            .converter
            .convert(block.first, &block.iq, offset_hz, &mut self.ready);
        match started {
            Some(first) => {
                self.after_loss |= read > 0 || self.ready_first > 0;
                self.ready_first = first;
            }
            None => self.ready_first += read,
        }
        self.after_loss |= block.after_loss;
        Ok(true)
    }

    fn sample_at(&self, tick: u64) -> u64 {
        let rate = self.signal.rate;
        (u128::from(tick) * u128::from(rate.numerator))
            .div_ceil(u128::from(TICK_HZ) * u128::from(rate.denominator)) as u64
    }

    fn sample_ticks(&self, sample: u64) -> u64 {
        let rate = self.signal.rate;
        (u128::from(sample) * u128::from(TICK_HZ) * u128::from(rate.denominator))
            .div_ceil(u128::from(rate.numerator)) as u64
    }

    /// Waits for samples to fill `buf` until `timeout` is over.
    pub fn read(&mut self, buf: &mut [Complex32], timeout: Duration) -> Result<RxRead, Error> {
        let deadline = Instant::now() + timeout;
        let (mut count, mut tick) = (0, 0);
        while count < buf.len() {
            if self.taken == self.ready.len() {
                if !self.refill(deadline)? {
                    break;
                }
                continue;
            }
            let next = self.ready_first + self.taken as u64;
            if next < self.begin {
                let early = usize::try_from(self.begin - next).unwrap_or(usize::MAX);
                self.taken += early.min(self.ready.len() - self.taken);
                self.after_loss = false;
                continue;
            }
            if self.after_loss {
                if count > 0 {
                    break;
                }
                self.after_loss = false;
                return Ok(RxRead::Lost);
            }
            if count == 0 {
                tick = self.sample_ticks(next);
            }
            let ready = &self.ready[self.taken..];
            let rest = &mut buf[count..];
            let copied = ready.len().min(rest.len());
            rest[..copied].copy_from_slice(&ready[..copied]);
            self.taken += copied;
            count += copied;
        }
        Ok(if count > 0 {
            RxRead::Samples { count, tick }
        } else {
            RxRead::Timeout
        })
    }

    /// Samples are lost while the board changes its frequency.
    pub fn set_frequency(&mut self, frequency_hz: f64) -> Result<(), Error> {
        plan_rx(&self.signal, frequency_hz, &self.pair)?;
        if std::mem::replace(&mut self.frequency_hz, frequency_hz) != frequency_hz {
            self.restart()?;
        }
        Ok(())
    }

    /// Samples are lost while the board changes its gain.
    pub fn set_gain(&mut self, gain: f64) -> Result<(), Error> {
        let gain = gain_index(gain)?;
        if std::mem::replace(&mut self.gain, gain) != gain {
            self.restart()?;
        }
        Ok(())
    }
}

impl Drop for Receiver {
    fn drop(&mut self) {
        if let Err(error) = self.pair.stop_rx() {
            log::warn!("RX: {error}");
        }
    }
}
