//! The connection to both boards: their configuration, time and received data.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicI32, AtomicU64, Ordering};
use std::sync::mpsc::{RecvTimeoutError, Sender, channel};
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use log::{info, warn};
use parking_lot::{Condvar, Mutex};

use crate::board::{Board, BoardRole, PortConnector};
use crate::error::{Error, ErrorKind};
use crate::link::{Fields, MessageType};
use crate::plan::{PPB, TICK_HZ, Tuning};

/// The boards stop when they hear nothing for 2 s.
const KEEP_ALIVE_INTERVAL: Duration = Duration::from_millis(500);
/// Tuning takes some milliseconds, and the transmit board reports every 5 ms.
const CONFIGURE_TIMEOUT: Duration = Duration::from_secs(3);
const REPORT_TIMEOUT: Duration = Duration::from_secs(1);
const CLOCK_WINDOW: Duration = Duration::from_secs(1);
const TICKS_PER_NANOSECOND: f64 = TICK_HZ as f64 / 1e9;
const RX_QUEUE_BLOCKS: usize = 1000;
const BYTES_PER_SAMPLE: usize = 2;
const MILLIHERTZ_PER_HERTZ: f64 = 1e3;
/// The receive board begins a new fit after 1 s without pulses.
const PULSE_PAUSE: Duration = Duration::from_millis(1500);
/// It notices the pause with the first pulse after it.
const PULSE_NOTICE: Duration = Duration::from_millis(500);
/// The receive board fits its rate to the pulses of 2 s.
const PULSE_SETTLE: Duration = Duration::from_secs(3);
const PULSE_TIMEOUT: Duration = Duration::from_secs(8);
const POLL: Duration = Duration::from_millis(50);
const RECORDING_TIMEOUT: Duration = Duration::from_secs(5);
const UPLOAD_GAP_MAX: Duration = Duration::from_secs(1);
const SYNC_LABELED: u8 = 2;
const PARKED: TxSettings = TxSettings {
    tuning: Tuning {
        frequency_hz: 2440e6,
        lo_hz: 2_440_000_000,
        mixer_steps: 0,
        wire_hz: 125_000,
    },
    power_step: 0,
    on_air: false,
};

#[derive(Clone, Copy, Debug)]
pub(crate) struct TxSettings {
    pub tuning: Tuning,
    pub power_step: u8,
    pub on_air: bool,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct RxSettings {
    pub tuning: Tuning,
    pub gain: u8,
    pub digital_steps: u8,
}

impl RxSettings {
    fn encode(&self, stream: u8) -> Vec<u8> {
        let mut payload = Vec::new();
        payload.extend_from_slice(&self.tuning.wire_hz.to_le_bytes());
        payload.extend_from_slice(&self.tuning.lo_hz.to_le_bytes());
        payload.extend_from_slice(&[self.gain, self.digital_steps, stream]);
        payload.extend_from_slice(&self.tuning.mixer_steps.to_le_bytes());
        payload
    }
}

/// Values of `enum iqb_tx_state` and `enum iqb_rx_state`.
const STATE_STOPPED: u8 = 0;
const STATE_RUNNING: u8 = 2;

#[derive(Clone, Copy, Debug)]
pub(crate) struct TxReport {
    cycle: u64,
    pub limit: u64,
    pub room: u64,
    state: u8,
    stream: u8,
    wanted: bool,
    lo_offset_hz: i32,
    result: i32,
    pub underflows: u32,
    pub late: u32,
    pub refused: u32,
    pub skipped_slots: u32,
}

impl TxReport {
    fn decode(payload: &[u8]) -> Option<Self> {
        let mut fields = Fields::new(payload);
        let cycle = fields.u64();
        let limit = fields.u64();
        let room = fields.u64();
        let state = fields.u8();
        let stream = fields.u8();
        fields.u8();
        let wanted = fields.u8() != 0;
        let lo_offset_hz = fields.i32();
        let result = fields.i32();
        let [underflows, late, refused, _, skipped_slots] = std::array::from_fn(|_| fields.u32());
        fields.finish(Self {
            cycle,
            limit,
            room,
            state,
            stream,
            wanted,
            lo_offset_hz,
            result,
            underflows,
            late,
            refused,
            skipped_slots,
        })
    }
}

struct RxStatus {
    state: u8,
    sync: u8,
    wanted: bool,
    result: i32,
    restarts: u32,
    dropped: u32,
    rate_error_ppb: i32,
}

impl RxStatus {
    fn decode(payload: &[u8]) -> Option<Self> {
        let mut fields = Fields::new(payload);
        let state = fields.u8();
        let sync = fields.u8();
        fields.u8();
        let wanted = fields.u8() != 0;
        let result = fields.i32();
        let [restarts, dropped, _] = std::array::from_fn(|_| fields.u32());
        let rate_error_ppb = fields.i32();
        fields.finish(Self {
            state,
            sync,
            wanted,
            result,
            restarts,
            dropped,
            rate_error_ppb,
        })
    }
}

#[derive(Default)]
struct Reports {
    latest: Option<(Instant, TxReport)>,
    origins: VecDeque<(Instant, f64)>,
}

struct TxLink {
    started: Instant,
    rate_error_ppb: AtomicI32,
    reports: Mutex<Reports>,
    changed: Condvar,
    last_time: AtomicU64,
}

impl TxLink {
    fn ticks(&self, cycle: u64) -> f64 {
        cycle as f64 / (1.0 + f64::from(self.rate_error_ppb.load(Ordering::Relaxed)) / PPB)
    }

    fn since_start(&self, at: Instant) -> f64 {
        at.duration_since(self.started).as_nanos() as f64 * TICKS_PER_NANOSECOND
    }

    fn take(&self, report: TxReport) {
        let now = Instant::now();
        let origin = self.ticks(report.cycle) - self.since_start(now);
        let mut reports = self.reports.lock();
        while reports
            .origins
            .front()
            .is_some_and(|(at, _)| now.duration_since(*at) > CLOCK_WINDOW)
        {
            reports.origins.pop_front();
        }
        reports.origins.push_back((now, origin));
        reports.latest = Some((now, report));
        drop(reports);
        self.changed.notify_all();
    }
}

pub(crate) struct RxBlock {
    pub first: u64,
    pub lo_offset_hz: f64,
    pub iq: Vec<u8>,
    pub after_loss: bool,
}

#[derive(Default)]
pub(crate) struct Recording {
    pub iq: Vec<u8>,
    pub lo_offset_hz: f64,
    /// Error of the recording's sample clock on the pair's time. Positive when it runs fast.
    pub clock_ppb: f64,
    samples: usize,
    damaged: bool,
}

impl Recording {
    fn is_complete(&self) -> bool {
        self.samples > 0 && self.iq.len() == self.samples * BYTES_PER_SAMPLE
    }
}

#[derive(Default)]
struct RxQueue {
    stream: u8,
    recording: Recording,
    blocks: VecDeque<RxBlock>,
}

#[derive(Default)]
struct RxLink {
    queue: Mutex<RxQueue>,
    changed: Condvar,
}

impl RxLink {
    fn next_stream(&self) -> u8 {
        let mut queue = self.queue.lock();
        queue.stream = queue.stream.wrapping_add(1);
        queue.blocks.clear();
        queue.recording = Recording::default();
        queue.stream
    }

    fn take(&self, payload: &[u8]) {
        let mut fields = Fields::new(payload);
        let first = fields.u64();
        let lo_offset_hz = f64::from(fields.i32()) / MILLIHERTZ_PER_HERTZ;
        let stream = fields.u8();
        fields.take::<3>();
        let iq = fields.rest().to_vec();
        if fields.finish(()).is_none() {
            return;
        }
        let mut queue = self.queue.lock();
        if stream != queue.stream {
            return;
        }
        if queue.blocks.len() >= RX_QUEUE_BLOCKS {
            queue.blocks.pop_front();
            if let Some(block) = queue.blocks.front_mut() {
                block.after_loss = true;
            }
        }
        queue.blocks.push_back(RxBlock {
            first,
            lo_offset_hz,
            iq,
            after_loss: false,
        });
        drop(queue);
        self.changed.notify_all();
    }

    fn take_recorded(&self, payload: &[u8]) {
        let mut fields = Fields::new(payload);
        let first = fields.u32() as usize;
        let samples = fields.u32() as usize;
        let lo_offset_hz = f64::from(fields.i32()) / MILLIHERTZ_PER_HERTZ;
        let clock_ppb = f64::from(fields.i32());
        let stream = fields.u32();
        let iq = fields.rest();
        if fields.finish(()).is_none() {
            return;
        }
        let mut queue = self.queue.lock();
        if stream != u32::from(queue.stream) {
            return;
        }
        let recording = &mut queue.recording;
        recording.damaged |= recording.iq.len() != first * BYTES_PER_SAMPLE;
        recording.samples = samples;
        recording.lo_offset_hz = lo_offset_hz;
        recording.clock_ppb = clock_ppb;
        recording.iq.extend_from_slice(iq);
        drop(queue);
        self.changed.notify_all();
    }
}

struct Receiver {
    board: Board,
    link: Arc<RxLink>,
    config: Mutex<Option<Vec<u8>>>,
}

pub(crate) struct Pair {
    transmitter: Board,
    link: Arc<TxLink>,
    config: Mutex<(u8, Vec<u8>)>,
    receiver: Option<Receiver>,
    keep_alive: Mutex<Option<Sender<()>>>,
}

impl Pair {
    pub fn open(
        tx_port: &dyn PortConnector,
        rx_port: Option<&dyn PortConnector>,
        rate_error_ppb: Option<i32>,
    ) -> Result<Arc<Self>, Error> {
        let link = Arc::new(TxLink {
            started: Instant::now(),
            rate_error_ppb: AtomicI32::new(rate_error_ppb.unwrap_or(0)),
            reports: Mutex::default(),
            changed: Condvar::new(),
            last_time: AtomicU64::new(0),
        });
        // The receive board first, so that two boards never drive the wire between them.
        if let Some(port) = rx_port {
            Board::assign(port, BoardRole::Receive)?;
        }
        Board::assign(tx_port, BoardRole::Transmit)?;
        let transmitter = Board::connect(tx_port, Some(BoardRole::Transmit), {
            let link = link.clone();
            Box::new(move |kind, payload| {
                if kind == MessageType::TxReport as u8 {
                    if let Some(report) = TxReport::decode(payload) {
                        link.take(report);
                    }
                }
            })
        })?;
        if rate_error_ppb.is_none() {
            if let Some(stored) = transmitter.identity().crystal_error_ppb {
                info!("crystal: rate_error_ppb is {stored}, stored on the transmit board");
                link.rate_error_ppb.store(stored, Ordering::Relaxed);
            }
        }
        let receiver = rx_port
            .map(|port| {
                let link = Arc::new(RxLink::default());
                let board = Board::connect(port, Some(BoardRole::Receive), {
                    let link = link.clone();
                    Box::new(move |kind, payload| {
                        if kind == MessageType::RxSamples as u8 {
                            link.take(payload);
                        } else if kind == MessageType::Recorded as u8 {
                            link.take_recorded(payload);
                        }
                    })
                })?;
                Ok::<_, Error>(Receiver {
                    board,
                    link,
                    config: Mutex::new(None),
                })
            })
            .transpose()?;
        let (stop, stopped) = channel();
        let pair = Arc::new(Self {
            transmitter,
            link,
            config: Mutex::default(),
            receiver,
            keep_alive: Mutex::new(Some(stop)),
        });
        pair.park()?;
        let weak = Arc::downgrade(&pair);
        std::thread::Builder::new()
            .name("esp32-keepalive".into())
            .spawn(move || {
                while stopped.recv_timeout(KEEP_ALIVE_INTERVAL) == Err(RecvTimeoutError::Timeout) {
                    let Some(pair) = Weak::upgrade(&weak) else {
                        break;
                    };
                    pair.supervise();
                }
            })
            .map_err(|source| {
                Error::with_source(ErrorKind::Io, "cannot start the keep-alive thread", source)
            })?;
        Ok(pair)
    }

    pub fn mhz(&self) -> &std::ops::RangeInclusive<u16> {
        &self.transmitter.identity().mhz
    }

    pub fn has_receiver(&self) -> bool {
        self.receiver.is_some()
    }

    /// Takes the transmitter off the air. Its clock keeps running.
    pub fn park(&self) -> Result<(), Error> {
        self.configure_tx(&PARKED).map(|_| ())
    }

    pub fn configure_tx(&self, settings: &TxSettings) -> Result<(u8, f64, TxReport), Error> {
        self.configure_tx_with(&mut self.config.lock(), settings)
    }

    fn configure_tx_with(
        &self,
        config: &mut (u8, Vec<u8>),
        settings: &TxSettings,
    ) -> Result<(u8, f64, TxReport), Error> {
        let stream = config.0.wrapping_add(1);
        let mut payload = Vec::new();
        payload.extend_from_slice(&settings.tuning.wire_hz.to_le_bytes());
        payload.extend_from_slice(
            &self
                .link
                .rate_error_ppb
                .load(Ordering::Relaxed)
                .to_le_bytes(),
        );
        payload.extend_from_slice(&settings.tuning.lo_hz.to_le_bytes());
        payload.extend_from_slice(&[settings.power_step, stream, u8::from(settings.on_air)]);
        payload.extend_from_slice(&settings.tuning.mixer_steps.to_le_bytes());
        self.transmitter.request(MessageType::Config, &payload)?;
        *config = (stream, payload);
        let deadline = Instant::now() + CONFIGURE_TIMEOUT;
        let mut reports = self.link.reports.lock();
        loop {
            if let Some((_, report)) = reports.latest {
                if report.stream == stream && report.state == STATE_RUNNING {
                    return Ok((stream, f64::from(report.lo_offset_hz), report));
                }
            }
            if self
                .link
                .changed
                .wait_until(&mut reports, deadline)
                .timed_out()
            {
                drop(reports);
                return Err(self.tx_start_error());
            }
        }
    }

    fn tx_start_error(&self) -> Error {
        let name = self.transmitter.name();
        match self.tx_status() {
            Ok(status) if status.result != 0 => Error::new(
                ErrorKind::Backend,
                format!(
                    "{name}: the radio did not start, driver error {:#x}",
                    status.result
                ),
            ),
            Ok(_) => Error::new(
                ErrorKind::Timeout,
                format!("{name}: the transmit stream did not start"),
            ),
            Err(error) => error,
        }
    }

    fn tx_status(&self) -> Result<TxReport, Error> {
        let payload = self.transmitter.request(MessageType::Status, &[])?;
        TxReport::decode(&payload).ok_or_else(|| self.transmitter.bad_reply())
    }

    pub fn send_tx(&self, write: impl FnOnce(&mut Vec<u8>)) -> Result<(), Error> {
        self.transmitter.send(MessageType::TxSamples, write)
    }

    pub fn report(&self) -> Result<TxReport, Error> {
        match self.link.reports.lock().latest {
            Some((at, report)) if at.elapsed() < REPORT_TIMEOUT => Ok(report),
            _ => Err(self.silent()),
        }
    }

    pub fn wait_for_room(&self, end: u64) -> Result<(), Error> {
        let mut reports = self.link.reports.lock();
        loop {
            match reports.latest {
                Some((_, report)) if report.room >= end => return Ok(()),
                Some((at, _)) if at.elapsed() < REPORT_TIMEOUT => {}
                _ => return Err(self.silent()),
            }
            self.link.changed.wait_for(&mut reports, REPORT_TIMEOUT);
        }
    }

    fn silent(&self) -> Error {
        Error::new(
            ErrorKind::Disconnected,
            format!(
                "{}: the transmit board stopped reporting",
                self.transmitter.name()
            ),
        )
    }

    /// The pair's time, late by the shortest USB delay of the last second.
    pub fn now(&self) -> Result<u64, Error> {
        let origin = {
            let reports = self.link.reports.lock();
            if reports
                .latest
                .is_none_or(|(at, _)| at.elapsed() > REPORT_TIMEOUT)
            {
                return Err(self.silent());
            }
            reports
                .origins
                .iter()
                .map(|(_, origin)| *origin)
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let now = (origin + self.link.since_start(Instant::now())).max(0.0) as u64;
        Ok(self
            .link
            .last_time
            .fetch_max(now, Ordering::Relaxed)
            .max(now))
    }

    fn receiver(&self) -> Result<&Receiver, Error> {
        self.receiver
            .as_ref()
            .ok_or_else(|| Error::unsupported("RX without a receive board"))
    }

    pub fn configure_rx(&self, settings: &RxSettings) -> Result<(), Error> {
        let receiver = self.receiver()?;
        let mut config = receiver.config.lock();
        let payload = settings.encode(receiver.link.next_stream());
        receiver.board.request(MessageType::Config, &payload)?;
        *config = Some(payload);
        Ok(())
    }

    /// Records into the receive board's memory and reads the recording. The error is of the kind
    /// [`ErrorKind::Protocol`] when a part of it was lost, and recording again can succeed.
    pub fn record(&self, settings: &RxSettings, samples: u32) -> Result<Recording, Error> {
        let receiver = self.receiver()?;
        *receiver.config.lock() = None;
        let mut payload = settings.encode(receiver.link.next_stream());
        payload.extend_from_slice(&samples.to_le_bytes());
        receiver.board.request(MessageType::Record, &payload)?;
        let mut queue = receiver.link.queue.lock();
        while !queue.recording.is_complete() && !queue.recording.damaged {
            let begun = !queue.recording.iq.is_empty();
            let timeout = if begun {
                UPLOAD_GAP_MAX
            } else {
                RECORDING_TIMEOUT
            };
            if !(receiver.link.changed)
                .wait_for(&mut queue, timeout)
                .timed_out()
            {
                continue;
            }
            if !begun {
                drop(queue);
                return Err(self.rx_error());
            }
            queue.recording.damaged = true;
        }
        let recording = std::mem::take(&mut queue.recording);
        if recording.damaged {
            return Err(Error::new(
                ErrorKind::Protocol,
                format!(
                    "{}: a part of the recording was lost on the USB link",
                    receiver.board.name()
                ),
            ));
        }
        Ok(recording)
    }

    pub fn rate_error_ppb(&self) -> i32 {
        self.link.rate_error_ppb.load(Ordering::Relaxed)
    }

    /// Corrects both boards by another crystal error, off the air. This moves the frame pulses, so
    /// the receive board must not continue its fit.
    pub fn set_rate_error(&self, rate_error_ppb: i32, save: bool) -> Result<(), Error> {
        let mut config = self.config.lock();
        self.transmitter.request(MessageType::Stop, &[])?;
        std::thread::sleep(PULSE_PAUSE);
        if save {
            if let Err(error) = self
                .transmitter
                .request(MessageType::SaveCrystal, &rate_error_ppb.to_le_bytes())
            {
                warn!("the crystal error was not stored: {error}");
            }
        }
        self.link
            .rate_error_ppb
            .store(rate_error_ppb, Ordering::Relaxed);
        self.configure_tx_with(&mut config, &PARKED)?;
        drop(config);
        self.link.reports.lock().origins.clear();
        self.link.last_time.store(0, Ordering::Relaxed);
        std::thread::sleep(PULSE_NOTICE);
        self.wait_for_pulses()
    }

    pub fn wait_for_pulses(&self) -> Result<(), Error> {
        let receiver = self.receiver()?;
        let deadline = Instant::now() + PULSE_TIMEOUT;
        while self.rx_status(receiver)?.sync != SYNC_LABELED {
            if Instant::now() >= deadline {
                return Err(self.rx_error());
            }
            std::thread::sleep(POLL);
        }
        std::thread::sleep(PULSE_SETTLE);
        Ok(())
    }

    pub fn stop_rx(&self) -> Result<(), Error> {
        let receiver = self.receiver()?;
        *receiver.config.lock() = None;
        receiver.board.request(MessageType::Stop, &[])?;
        receiver.link.queue.lock().blocks.clear();
        Ok(())
    }

    pub fn next_block(&self, deadline: Instant) -> Result<Option<RxBlock>, Error> {
        let link = &self.receiver()?.link;
        let mut queue = link.queue.lock();
        while queue.blocks.is_empty() {
            if link.changed.wait_until(&mut queue, deadline).timed_out() {
                break;
            }
        }
        Ok(queue.blocks.pop_front())
    }

    pub fn wait_for_rx(&self, timeout: Duration) -> Result<(), Error> {
        let link = &self.receiver()?.link;
        let deadline = Instant::now() + timeout;
        let mut queue = link.queue.lock();
        while queue.blocks.is_empty() {
            if link.changed.wait_until(&mut queue, deadline).timed_out() {
                drop(queue);
                return Err(self.rx_error());
            }
        }
        Ok(())
    }

    pub fn rx_error(&self) -> Error {
        let receiver = match self.receiver() {
            Ok(receiver) => receiver,
            Err(error) => return error,
        };
        let name = receiver.board.name();
        let status = match self.rx_status(receiver) {
            Ok(status) => status,
            Err(error) => return error,
        };
        if status.sync == 0 {
            return Error::new(
                ErrorKind::Backend,
                format!(
                    "{name}: the receive board gets no frame pulse from the transmit board. Check the wires \
                     between the GPIO 4 pins and between the GND pins"
                ),
            );
        }
        Error::new(
            ErrorKind::Backend,
            format!(
                "{name}: the receive board sends no samples (state {}, sync {}, result {}, {} restarts, {} blocks \
                 dropped)",
                status.state, status.sync, status.result, status.restarts, status.dropped
            ),
        )
    }

    fn rx_status(&self, receiver: &Receiver) -> Result<RxStatus, Error> {
        let payload = receiver.board.request(MessageType::Status, &[])?;
        RxStatus::decode(&payload).ok_or_else(|| receiver.board.bad_reply())
    }

    fn supervise(&self) {
        let config = self.config.lock();
        match self.tx_status() {
            Ok(status) if status.state == STATE_STOPPED && !status.wanted => {
                warn!(
                    "{}: the transmit stream ended with driver error {}, restarting it",
                    self.transmitter.name(),
                    status.result
                );
                if let Err(error) = self.transmitter.request(MessageType::Config, &config.1) {
                    warn!("{error}");
                }
            }
            Ok(_) => {}
            Err(error) => warn!("{error}"),
        }
        drop(config);
        let Some(receiver) = &self.receiver else {
            return;
        };
        let config = receiver.config.lock();
        match (self.rx_status(receiver), config.as_ref()) {
            (Ok(status), Some(config)) if !status.wanted => {
                warn!(
                    "{}: reception ended with driver error {}, restarting it",
                    receiver.board.name(),
                    status.result
                );
                if let Err(error) = receiver.board.request(MessageType::Config, config) {
                    warn!("{error}");
                }
            }
            (Ok(_), _) => {}
            (Err(error), _) => warn!("{error}"),
        }
    }

    pub fn log_temperatures(&self) {
        let degrees = |board: &Board| {
            board
                .temperature_c()
                .map_or("unknown".into(), |c| format!("{c:.1} C"))
        };
        info!(
            "crystal: transmit board {}, receive board {}",
            degrees(&self.transmitter),
            self.receiver
                .as_ref()
                .map_or("absent".into(), |r| degrees(&r.board))
        );
    }

    pub fn log_rx_clock(&self) {
        let Some(receiver) = &self.receiver else {
            return;
        };
        if let Ok(status) = self.rx_status(receiver) {
            info!(
                "{}: receiving, crystal error {} ppb",
                receiver.board.name(),
                status.rate_error_ppb
            );
        }
    }
}

impl Drop for Pair {
    fn drop(&mut self) {
        *self.keep_alive.lock() = None;
        // Without this the boards stop by themselves after 2 s.
        let stopped = self.transmitter.request(MessageType::Stop, &[]);
        if let Err(error) = stopped {
            warn!("{error}");
        }
        if let Some(receiver) = &self.receiver {
            if let Err(error) = receiver.board.request(MessageType::Stop, &[]) {
                warn!("{error}");
            }
        }
    }
}
