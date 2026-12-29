//! Measures the sustained USB throughput of a board.

use std::fmt;
use std::sync::Arc;
use std::time::{Duration, Instant};

use parking_lot::Mutex;

use crate::board::{Board, PortConnector};
use crate::error::{Error, ErrorKind};
use crate::link::{Fields, MessageType, OVERHEAD_BYTES, PAYLOAD_MAX};

const CPU_HZ: f64 = 240e6;
const BLOCK_BYTES: usize = PAYLOAD_MAX;
const COUNT_BYTES: usize = 4;
/// Blocks in one write to the port. A small write can leave the bus idle until the next one.
const BLOCKS_PER_WRITE: [usize; 2] = [1, 16];
const ROUND_TRIPS: usize = 50;
const DRAIN_TIMEOUT: Duration = Duration::from_secs(2);
const POLL_INTERVAL: Duration = Duration::from_millis(100);
const DURATION_MAX: Duration = Duration::from_secs(600);

/// Direction of a throughput measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// As received samples.
    BoardToHost,
    /// As transmitted samples.
    HostToBoard,
}

impl fmt::Display for Direction {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::BoardToHost => "board to host",
            Self::HostToBoard => "host to board",
        })
    }
}

impl Direction {
    fn wire(self) -> u8 {
        match self {
            Self::BoardToHost => 1,
            Self::HostToBoard => 2,
        }
    }
}

/// Result of a throughput measurement.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct SpeedReport {
    /// The measured direction.
    pub direction: Direction,
    /// Blocks the sender passed to its port at once.
    pub blocks_per_write: usize,
    /// Sustained throughput, including the framing.
    pub bytes_per_second: f64,
    /// Blocks sent.
    pub blocks: u64,
    /// Blocks that did not arrive intact.
    pub lost: u64,
    /// Frames that failed their CRC.
    pub crc_errors: u64,
    /// Longest time between two blocks at the receiver.
    pub longest_gap: Duration,
}

#[derive(Default)]
struct Received {
    blocks: u64,
    bytes: u64,
    lost: u64,
    first: Option<Instant>,
    last: Option<Instant>,
    longest_gap: Duration,
}

impl Received {
    fn add(&mut self, payload: &[u8]) {
        let Some(count) = payload.first_chunk() else {
            return;
        };
        let now = Instant::now();
        self.lost = u64::from(u32::from_le_bytes(*count)).saturating_sub(self.blocks);
        self.blocks += 1;
        if let Some(last) = self.last {
            self.bytes += (payload.len() + OVERHEAD_BYTES) as u64;
            self.longest_gap = self.longest_gap.max(now - last);
        }
        self.first.get_or_insert(now);
        self.last = Some(now);
    }
}

struct BoardStatus {
    sending: bool,
    sent: u32,
    blocks: u32,
    lost: u32,
    errors: u32,
    longest_cycles: u32,
    bytes: u64,
    cycles: u64,
}

struct Tester {
    board: Board,
    received: Arc<Mutex<Received>>,
}

impl Tester {
    fn connect(connector: &dyn PortConnector) -> Result<Self, Error> {
        let received = Arc::new(Mutex::new(Received::default()));
        let sink = received.clone();
        let board = Board::connect(
            connector,
            None,
            Box::new(move |kind, payload| {
                if kind == MessageType::SpeedData as u8 {
                    sink.lock().add(payload);
                }
            }),
        )?;
        Ok(Self { board, received })
    }

    fn status(&self) -> Result<BoardStatus, Error> {
        let reply = self.board.request(MessageType::SpeedStatus, &[])?;
        let mut fields = Fields::new(&reply);
        let status = BoardStatus {
            sending: fields.u32() != 0,
            sent: fields.u32(),
            blocks: fields.u32(),
            lost: fields.u32(),
            errors: fields.u32(),
            longest_cycles: fields.u32(),
            bytes: fields.u64(),
            cycles: fields.u64(),
        };
        fields.finish(status).ok_or_else(|| self.board.bad_reply())
    }

    fn start(&self, direction: Direction, duration: Duration) -> Result<(), Error> {
        let mut payload = vec![direction.wire(), 0];
        payload.extend_from_slice(&(BLOCK_BYTES as u16).to_le_bytes());
        payload.extend_from_slice(&(duration.as_millis() as u32).to_le_bytes());
        *self.received.lock() = Received::default();
        self.board.request(MessageType::SpeedStart, &payload)?;
        Ok(())
    }

    fn measure_to_host(&self, duration: Duration) -> Result<SpeedReport, Error> {
        let errors_before = self.board.crc_errors();
        self.start(Direction::BoardToHost, duration)?;
        std::thread::sleep(duration);
        let deadline = Instant::now() + DRAIN_TIMEOUT;
        let status = loop {
            let status = self.status()?;
            // The reply follows all blocks that were sent before it.
            if !status.sending || Instant::now() > deadline {
                break status;
            }
            std::thread::sleep(POLL_INTERVAL);
        };
        let received = self.received.lock();
        let elapsed = received.first.zip(received.last).map(|(a, b)| b - a);
        Ok(SpeedReport {
            direction: Direction::BoardToHost,
            blocks_per_write: 1,
            bytes_per_second: per_second(received.bytes, elapsed.unwrap_or_default()),
            blocks: status.sent.into(),
            lost: u64::from(status.sent).saturating_sub(received.blocks),
            crc_errors: self.board.crc_errors() - errors_before,
            longest_gap: received.longest_gap,
        })
    }

    fn measure_from_host(
        &self,
        duration: Duration,
        blocks_per_write: usize,
    ) -> Result<SpeedReport, Error> {
        self.start(Direction::HostToBoard, duration)?;
        let end = Instant::now() + duration;
        let mut sent = 0u32;
        let mut noise = 1u32;
        while Instant::now() < end {
            self.board
                .send_together(MessageType::SpeedData, blocks_per_write, |out| {
                    out.extend_from_slice(&sent.to_le_bytes());
                    // USB inserts extra bits into long runs of ones, so the data has to look like samples.
                    for _ in 0..(BLOCK_BYTES - COUNT_BYTES) / size_of::<u32>() {
                        noise = noise.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                        out.extend_from_slice(&(noise ^ (noise >> 16)).to_le_bytes());
                    }
                    sent += 1;
                })?;
        }
        let status = self.status()?;
        let elapsed = Duration::from_secs_f64(status.cycles as f64 / CPU_HZ);
        Ok(SpeedReport {
            direction: Direction::HostToBoard,
            blocks_per_write,
            bytes_per_second: per_second(status.bytes, elapsed),
            blocks: sent.into(),
            lost: sent.saturating_sub(status.blocks).max(status.lost).into(),
            crc_errors: status.errors.into(),
            longest_gap: Duration::from_secs_f64(f64::from(status.longest_cycles) / CPU_HZ),
        })
    }

    fn round_trips(&self) -> Result<Vec<Duration>, Error> {
        let mut times = (0..ROUND_TRIPS)
            .map(|_| {
                let sent = Instant::now();
                self.status().map(|_| sent.elapsed())
            })
            .collect::<Result<Vec<_>, _>>()?;
        times.sort_unstable();
        Ok(times)
    }
}

fn per_second(bytes: u64, elapsed: Duration) -> f64 {
    if elapsed.is_zero() {
        0.0
    } else {
        bytes as f64 / elapsed.as_secs_f64()
    }
}

fn check(duration: Duration) -> Result<(), Error> {
    if duration.is_zero() || duration > DURATION_MAX {
        return Err(Error::new(
            ErrorKind::InvalidSetting,
            format!(
                "the duration must be at most {} s and not zero",
                DURATION_MAX.as_secs()
            ),
        ));
    }
    Ok(())
}

/// Measures one direction after the other, and sending to the board with small and large writes.
/// Also returns the sorted times from sending a short request to its reply.
pub fn measure_usb_speed(
    connector: &dyn PortConnector,
    duration: Duration,
) -> Result<(Vec<SpeedReport>, Vec<Duration>), Error> {
    check(duration)?;
    let tester = Tester::connect(connector)?;
    let round_trips = tester.round_trips()?;
    let mut reports = vec![tester.measure_to_host(duration)?];
    for blocks_per_write in BLOCKS_PER_WRITE {
        reports.push(tester.measure_from_host(duration, blocks_per_write)?);
    }
    Ok((reports, round_trips))
}

/// Measures two boards at the same time, as in a radio. This shows whether they share the capacity
/// of one USB bus, which is the case behind some hubs.
pub fn measure_usb_speed_together(
    transmit: &dyn PortConnector,
    receive: &dyn PortConnector,
    duration: Duration,
) -> Result<[SpeedReport; 2], Error> {
    check(duration)?;
    let transmit = Tester::connect(transmit)?;
    let receive = Tester::connect(receive)?;
    std::thread::scope(|scope| {
        let sending = scope.spawn(|| transmit.measure_from_host(duration, BLOCKS_PER_WRITE[0]));
        let receiving = receive.measure_to_host(duration);
        let sending = sending
            .join()
            .unwrap_or_else(|panic| std::panic::resume_unwind(panic));
        Ok([sending?, receiving?])
    })
}
