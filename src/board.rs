//! One board on a serial port: identification, requests and replies.

use std::fmt;
use std::io::{self, Read, Write};
use std::ops::RangeInclusive;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{RecvTimeoutError, SyncSender, sync_channel};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use log::info;
use parking_lot::Mutex;

use crate::error::{Error, ErrorKind};
use crate::link::{Fields, Incoming, MessageType, PROTOCOL, Parser, Refusal, frame_with};

const REPLY_TIMEOUT: Duration = Duration::from_millis(1000);
const IDENTIFY_REPLY_TIMEOUT: Duration = Duration::from_millis(300);
/// A board that was just plugged in is still booting.
const IDENTIFY_TIMEOUT: Duration = Duration::from_secs(4);
const RESTART_TIMEOUT: Duration = Duration::from_secs(10);
const RESTART_POLL: Duration = Duration::from_millis(100);
const PORT_TIMEOUT: Duration = Duration::from_millis(50);
/// The board refuses data while its buffers are full, for much less than this.
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);
const READ_BUFFER_BYTES: usize = 16_384;
/// The USB port has no line rate, but the serial interface requires one.
const BAUD: u32 = 115_200;
const ESPRESSIF_VENDOR_ID: u16 = 0x303a;
const USB_SERIAL_JTAG_PRODUCT_ID: u16 = 0x1001;
const SERIAL_BYTES: usize = 6;
const FIRMWARE_BYTES: usize = 32;
/// `IQB_TEMPERATURE_UNKNOWN` in iqb_link.h.
const TEMPERATURE_UNKNOWN: i16 = i16::MIN;

/// What a board does. The radio firmware is the same on both boards, and the host chooses the role.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum BoardRole {
    /// Runs the radio firmware and waits for a role.
    Unassigned,
    /// Transmits, and is the time base of the pair.
    Transmit,
    /// Receives.
    Receive,
    /// Only measures the USB throughput.
    SpeedTest,
}

impl BoardRole {
    fn from_wire(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Unassigned),
            1 => Some(Self::Transmit),
            2 => Some(Self::Receive),
            3 => Some(Self::SpeedTest),
            _ => None,
        }
    }

    fn to_wire(self) -> u8 {
        match self {
            Self::Unassigned => 0,
            Self::Transmit => 1,
            Self::Receive => 2,
            Self::SpeedTest => 3,
        }
    }
}

enum RoleChange {
    Done,
    Restarts,
}

impl fmt::Display for BoardRole {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Transmit => "transmit",
            Self::Receive => "receive",
            Self::SpeedTest => "speed test",
            Self::Unassigned => "unassigned",
        })
    }
}

/// How a board identifies itself.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct BoardIdentity {
    /// What it does now.
    pub role: BoardRole,
    /// The chip's MAC address, which is also the USB serial number.
    pub serial: String,
    /// Version of the firmware.
    pub firmware: String,
    /// Carrier frequencies the radio supports, in MHz.
    pub mhz: RangeInclusive<u16>,
    /// Crystal error in parts per billion that the last measurement stored on the board.
    pub crystal_error_ppb: Option<i32>,
    /// Temperature of the chip in degrees Celsius when the board identified itself.
    pub temperature_c: Option<f32>,
}

/// The two directions of an open port. Reads and writes return within a short time, with
/// `TimedOut` or `WouldBlock` when nothing was moved.
pub struct PortHalves {
    /// Bytes from the board.
    pub reader: Box<dyn Read + Send>,
    /// Bytes to the board.
    pub writer: Box<dyn Write + Send>,
}

/// Opens the port of one board.
pub trait PortConnector: Send + Sync {
    /// The name used in messages.
    fn name(&self) -> &str;
    /// Opens the port. This is also called after the board was unplugged.
    fn open(&self) -> io::Result<PortHalves>;
}

/// A serial port of the operating system.
pub struct SerialPort {
    path: String,
}

impl SerialPort {
    /// The port at `path`, for example `/dev/cu.usbmodem1101` or `/dev/ttyACM0`.
    pub fn new(path: impl Into<String>) -> Self {
        Self { path: path.into() }
    }
}

impl PortConnector for SerialPort {
    fn name(&self) -> &str {
        &self.path
    }

    fn open(&self) -> io::Result<PortHalves> {
        let writer = serialport::new(&self.path, BAUD)
            .timeout(PORT_TIMEOUT)
            .open()?;
        let reader = writer.try_clone()?;
        Ok(PortHalves {
            reader: Box::new(reader),
            writer: Box::new(writer),
        })
    }
}

/// The serial ports that belong to an ESP32 with a built-in USB port, with their USB serial numbers.
pub fn board_ports() -> Result<Vec<(String, Option<String>)>, Error> {
    let ports = serialport::available_ports().map_err(|source| {
        Error::with_source(ErrorKind::Io, "cannot list the serial ports", source)
    })?;
    Ok(ports
        .into_iter()
        .filter_map(|port| match port.port_type {
            serialport::SerialPortType::UsbPort(usb)
                if usb.vid == ESPRESSIF_VENDOR_ID && usb.pid == USB_SERIAL_JTAG_PRODUCT_ID =>
            {
                // macOS lists each device twice, and opening the tty one waits for a carrier.
                (!port.port_name.starts_with("/dev/tty."))
                    .then_some((port.port_name, usb.serial_number))
            }
            _ => None,
        })
        .collect())
}

pub(crate) type DataHandler = Box<dyn FnMut(u8, &[u8]) + Send>;

struct Waiting {
    sequence: u8,
    answer: SyncSender<Result<Vec<u8>, Refusal>>,
}

#[derive(Default)]
struct Shared {
    waiting: Mutex<Option<Waiting>>,
    closed: AtomicBool,
    crc_errors: AtomicU64,
}

struct Writer {
    port: Box<dyn Write + Send>,
    frame: Vec<u8>,
    sequence: u8,
}

/// An identified board. The port is closed when it is dropped.
pub struct Board {
    name: String,
    identity: BoardIdentity,
    writer: Mutex<Writer>,
    requests: Mutex<()>,
    shared: Arc<Shared>,
    reader: Option<JoinHandle<()>>,
}

impl Board {
    /// Opens a port and identifies the board. Fails when the board does not run esp32-sdr firmware
    /// with this protocol version.
    pub fn identify(connector: &dyn PortConnector) -> Result<Self, Error> {
        Self::connect(connector, None, Box::new(|_, _| {}))
    }

    pub(crate) fn connect(
        connector: &dyn PortConnector,
        role: Option<BoardRole>,
        on_data: DataHandler,
    ) -> Result<Self, Error> {
        let name = connector.name().to_string();
        let halves = connector.open().map_err(|source| {
            Error::with_source(
                ErrorKind::Io,
                format!("cannot open {name}: {source}"),
                source,
            )
        })?;
        let shared = Arc::new(Shared::default());
        let reader = halves.reader;
        let reader = std::thread::Builder::new()
            .name("esp32-read".into())
            .spawn({
                let shared = shared.clone();
                move || read_port(reader, &shared, on_data)
            })
            .map_err(|source| {
                Error::with_source(ErrorKind::Io, "cannot start the reader thread", source)
            })?;
        let mut board = Self {
            name,
            identity: BoardIdentity {
                role: BoardRole::SpeedTest,
                serial: String::new(),
                firmware: String::new(),
                mhz: 0..=0,
                crystal_error_ppb: None,
                temperature_c: None,
            },
            writer: Mutex::new(Writer {
                port: halves.writer,
                frame: Vec::new(),
                sequence: 0,
            }),
            requests: Mutex::new(()),
            shared,
            reader: Some(reader),
        };
        board.identity = board.query_identity()?;
        if role.is_some_and(|role| role != board.identity.role) {
            return Err(Error::new(
                ErrorKind::Protocol,
                format!(
                    "{}: this is the {} board now, and another program may be using it",
                    board.name, board.identity.role
                ),
            ));
        }
        info!(
            "{}: {} board {}, firmware {}",
            board.name, board.identity.role, board.identity.serial, board.identity.firmware
        );
        Ok(board)
    }

    /// Makes a board transmit or receive. A board that had the other role restarts first.
    pub(crate) fn assign(connector: &dyn PortConnector, role: BoardRole) -> Result<(), Error> {
        let deadline = Instant::now() + RESTART_TIMEOUT;
        let mut restarted = false;
        loop {
            match Self::identify(connector).and_then(|board| board.request_role(role)) {
                Ok(RoleChange::Done) => return Ok(()),
                Ok(RoleChange::Restarts) => {
                    info!("{}: restarting to {role}", connector.name());
                    restarted = true;
                }
                // The port can be away while the board restarts.
                Err(error)
                    if restarted
                        && Instant::now() < deadline
                        && matches!(
                            error.kind(),
                            ErrorKind::Io | ErrorKind::Disconnected | ErrorKind::Timeout
                        ) => {}
                Err(error) => return Err(error),
            }
            if Instant::now() >= deadline {
                return Err(Error::new(
                    ErrorKind::Timeout,
                    format!(
                        "{}: the board did not take the {role} role",
                        connector.name()
                    ),
                ));
            }
            std::thread::sleep(RESTART_POLL);
        }
    }

    fn request_role(&self, role: BoardRole) -> Result<RoleChange, Error> {
        if self.identity.role == role {
            return Ok(RoleChange::Done);
        }
        if self.identity.role == BoardRole::SpeedTest {
            return Err(Error::new(
                ErrorKind::InvalidSetting,
                format!(
                    "{}: this board runs the speed test firmware. Flash the radio firmware",
                    self.name
                ),
            ));
        }
        match self.ask(MessageType::SetRole, &[role.to_wire()], REPLY_TIMEOUT)? {
            Ok(_) => Ok(RoleChange::Done),
            Err(Refusal::Restarting) => Ok(RoleChange::Restarts),
            Err(refusal) => Err(self.refused(MessageType::SetRole, refusal)),
        }
    }

    fn query_identity(&self) -> Result<BoardIdentity, Error> {
        let deadline = Instant::now() + IDENTIFY_TIMEOUT;
        let payload = loop {
            match self.request_within(MessageType::Info, &[], IDENTIFY_REPLY_TIMEOUT) {
                Err(error) if error.kind() == ErrorKind::Timeout && Instant::now() < deadline => {}
                Err(error) if error.kind() == ErrorKind::Timeout => {
                    return Err(error.context(format!(
                        "{}: the board does not answer. Check that it runs the esp32-sdr firmware",
                        self.name
                    )));
                }
                other => break other?,
            }
        };
        let mut fields = Fields::new(&payload);
        // The protocol number comes first in every version of the reply.
        let protocol = fields.u8();
        let role = BoardRole::from_wire(fields.u8());
        let serial = fields.take::<SERIAL_BYTES>();
        let firmware = fields.take::<FIRMWARE_BYTES>();
        let firmware = String::from_utf8_lossy(&firmware)
            .trim_end_matches('\0')
            .to_string();
        if protocol != PROTOCOL {
            return Err(Error::new(
                ErrorKind::Protocol,
                format!(
                    "{}: the firmware ({firmware}) uses link protocol {protocol}, and {PROTOCOL} is required. \
                     Flash the firmware from the same esp32-sdr release",
                    self.name
                ),
            ));
        }
        let mhz = fields.u16()..=fields.u16();
        let crystal_known = fields.u8() != 0;
        let crystal_ppb = fields.i32();
        let temperature = i16::from_le_bytes(fields.take());
        role.and_then(|role| {
            fields.finish(BoardIdentity {
                role,
                serial: serial.map(|byte| format!("{byte:02X}")).join(":"),
                firmware,
                mhz,
                crystal_error_ppb: crystal_known.then_some(crystal_ppb),
                temperature_c: (temperature != TEMPERATURE_UNKNOWN)
                    .then(|| f32::from(temperature) / 10.0),
            })
        })
        .ok_or_else(|| self.bad_reply())
    }

    pub(crate) fn bad_reply(&self) -> Error {
        Error::new(
            ErrorKind::Protocol,
            format!(
                "{}: the board sent a reply that cannot be decoded",
                self.name
            ),
        )
    }

    /// The name of the port.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// How the board identified itself.
    pub fn identity(&self) -> &BoardIdentity {
        &self.identity
    }

    /// Present temperature of the chip in degrees Celsius.
    pub(crate) fn temperature_c(&self) -> Option<f32> {
        self.query_identity().ok()?.temperature_c
    }

    /// Damaged frames received since the port was opened.
    pub(crate) fn crc_errors(&self) -> u64 {
        self.shared.crc_errors.load(Ordering::Relaxed)
    }

    pub(crate) fn request(&self, kind: MessageType, payload: &[u8]) -> Result<Vec<u8>, Error> {
        self.request_within(kind, payload, REPLY_TIMEOUT)
    }

    fn request_within(
        &self,
        kind: MessageType,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Vec<u8>, Error> {
        self.ask(kind, payload, timeout)?
            .map_err(|refusal| self.refused(kind, refusal))
    }

    fn refused(&self, kind: MessageType, refusal: Refusal) -> Error {
        Error::new(
            ErrorKind::Backend,
            format!("{}: the board refused {kind:?}: {refusal}", self.name),
        )
    }

    fn ask(
        &self,
        kind: MessageType,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<Result<Vec<u8>, Refusal>, Error> {
        let _one_at_a_time = self.requests.lock();
        let (answer, reply) = sync_channel(1);
        {
            let mut writer = self.writer.lock();
            writer.sequence = writer.sequence.wrapping_add(1);
            let sequence = writer.sequence;
            *self.shared.waiting.lock() = Some(Waiting { sequence, answer });
            self.write(&mut writer, kind, |out| out.extend_from_slice(payload))?;
        }
        match reply.recv_timeout(timeout) {
            Ok(answer) => Ok(answer),
            Err(RecvTimeoutError::Timeout) => Err(Error::new(
                ErrorKind::Timeout,
                format!("{}: the board did not answer {kind:?}", self.name),
            )),
            Err(RecvTimeoutError::Disconnected) => Err(self.disconnected()),
        }
    }

    pub(crate) fn send(
        &self,
        kind: MessageType,
        write: impl FnOnce(&mut Vec<u8>),
    ) -> Result<(), Error> {
        self.write(&mut self.writer.lock(), kind, write)
    }

    pub(crate) fn send_together(
        &self,
        kind: MessageType,
        count: usize,
        mut write: impl FnMut(&mut Vec<u8>),
    ) -> Result<(), Error> {
        let mut writer = self.writer.lock();
        let mut frames = Vec::new();
        for _ in 0..count {
            let sequence = writer.sequence;
            frame_with(&mut writer.frame, kind, sequence, &mut write);
            frames.extend_from_slice(&writer.frame);
        }
        self.write_bytes(&mut writer, &frames)
    }

    fn write(
        &self,
        writer: &mut Writer,
        kind: MessageType,
        write: impl FnOnce(&mut Vec<u8>),
    ) -> Result<(), Error> {
        frame_with(&mut writer.frame, kind, writer.sequence, write);
        let frame = std::mem::take(&mut writer.frame);
        let result = self.write_bytes(writer, &frame);
        writer.frame = frame;
        result
    }

    fn write_bytes(&self, writer: &mut Writer, mut rest: &[u8]) -> Result<(), Error> {
        if self.shared.closed.load(Ordering::Acquire) {
            return Err(self.disconnected());
        }
        let deadline = Instant::now() + WRITE_TIMEOUT;
        while !rest.is_empty() {
            match writer.port.write(rest) {
                Ok(0) => return Err(self.disconnected()),
                Ok(count) => rest = &rest[count..],
                Err(error) if is_retry(&error) && Instant::now() < deadline => {}
                Err(source) if is_retry(&source) => {
                    return Err(Error::with_source(
                        ErrorKind::Timeout,
                        format!("{}: the board does not accept data", self.name),
                        source,
                    ));
                }
                Err(source) => {
                    self.shared.closed.store(true, Ordering::Release);
                    return Err(Error::with_source(
                        ErrorKind::Disconnected,
                        format!("{}: writing failed: {source}", self.name),
                        source,
                    ));
                }
            }
        }
        Ok(())
    }

    fn disconnected(&self) -> Error {
        Error::new(
            ErrorKind::Disconnected,
            format!("{}: the board is disconnected", self.name),
        )
    }
}

impl Drop for Board {
    fn drop(&mut self) {
        self.shared.closed.store(true, Ordering::Release);
        // The reader holds the port's exclusive lock, so the port cannot be opened again before it ends.
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
    }
}

fn is_retry(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
    )
}

fn read_port(mut reader: Box<dyn Read + Send>, shared: &Shared, mut on_data: DataHandler) {
    let mut parser = Parser::default();
    let mut buffer = vec![0; READ_BUFFER_BYTES];
    while !shared.closed.load(Ordering::Acquire) {
        let count = match reader.read(&mut buffer) {
            Ok(0) => break,
            Ok(count) => count,
            Err(error) if is_retry(&error) => continue,
            Err(_) => break,
        };
        parser.push(&buffer[..count], |message| match message {
            Incoming::Data { kind, payload } => on_data(kind, payload),
            Incoming::Reply { sequence, answer } => {
                let mut waiting = shared.waiting.lock();
                if let Some(request) = waiting.take_if(|w| w.sequence == sequence) {
                    let _ = request.answer.send(answer.map(<[u8]>::to_vec));
                }
            }
        });
        shared.crc_errors.store(parser.errors(), Ordering::Relaxed);
    }
    shared.closed.store(true, Ordering::Release);
    *shared.waiting.lock() = None;
}
