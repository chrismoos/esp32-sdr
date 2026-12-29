//! Frames on the USB serial port, defined by `esp32/dsp/include/iqb_link.h`.

pub(crate) const PROTOCOL: u8 = 1;
pub(crate) const PAYLOAD_MAX: usize = 1040;
pub(crate) const OVERHEAD_BYTES: usize = HEADER_BYTES + CRC_BYTES;

const SYNC: [u8; 2] = *b"S1";
const HEADER_BYTES: usize = 6;
const LENGTH_AT: usize = 4;
const CRC_BYTES: usize = 4;
const TYPE_RESULT: u8 = 0x7f;
const REPLY_BIT: u8 = 0x80;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum MessageType {
    Info = 1,
    Config = 2,
    Stop = 3,
    Status = 4,
    Record = 5,
    SetRole = 6,
    SaveCrystal = 7,
    SpeedStart = 0x20,
    SpeedStatus = 0x21,
    SpeedData = 0x60,
    TxSamples = 0x61,
    RxSamples = 0x62,
    TxReport = 0x63,
    Recorded = 0x64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refusal {
    BadMessage,
    WrongState,
    NoMemory,
    Restarting,
    FlashFailed,
    Unknown(u8),
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::BadMessage => f.write_str("the request is not valid"),
            Self::WrongState => f.write_str("the request is not possible in the board's state"),
            Self::NoMemory => f.write_str(
                "it has no PSRAM for the recording. Modules with 8 MB of octal PSRAM have enough",
            ),
            Self::Restarting => f.write_str("the board restarts"),
            Self::FlashFailed => f.write_str("writing to its flash failed"),
            Self::Unknown(code) => write!(f, "result code {code}"),
        }
    }
}

const fn crc_table() -> [u32; 256] {
    const POLYNOMIAL: u32 = 0xedb8_8320;
    let mut table = [0; 256];
    let mut index = 0;
    while index < table.len() {
        let mut crc = index as u32;
        let mut bit = 0;
        while bit < u8::BITS {
            crc = if crc & 1 == 0 {
                crc >> 1
            } else {
                (crc >> 1) ^ POLYNOMIAL
            };
            bit += 1;
        }
        table[index] = crc;
        index += 1;
    }
    table
}

static CRC_TABLE: [u32; 256] = crc_table();

pub(crate) fn crc32(data: &[u8]) -> u32 {
    !data.iter().fold(!0, |crc, byte| {
        (crc >> 8) ^ CRC_TABLE[usize::from(crc as u8 ^ byte)]
    })
}

pub(crate) fn frame_with(
    out: &mut Vec<u8>,
    kind: MessageType,
    sequence: u8,
    write: impl FnOnce(&mut Vec<u8>),
) {
    out.clear();
    out.extend_from_slice(&SYNC);
    out.extend_from_slice(&[kind as u8, sequence, 0, 0]);
    write(out);
    let bytes = out.len() - HEADER_BYTES;
    assert!(bytes <= PAYLOAD_MAX, "the payload does not fit in a frame");
    out[LENGTH_AT..HEADER_BYTES].copy_from_slice(&(bytes as u16).to_le_bytes());
    out.extend_from_slice(&crc32(out).to_le_bytes());
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Incoming<'a> {
    Reply {
        sequence: u8,
        answer: Result<&'a [u8], Refusal>,
    },
    Data {
        kind: u8,
        payload: &'a [u8],
    },
}

impl<'a> Incoming<'a> {
    fn new(kind: u8, sequence: u8, payload: &'a [u8]) -> Self {
        if kind & REPLY_BIT == 0 {
            return Self::Data { kind, payload };
        }
        let answer = match (kind & !REPLY_BIT, payload) {
            (TYPE_RESULT, [_, 0]) => Ok(&[][..]),
            (TYPE_RESULT, [_, 1]) => Err(Refusal::BadMessage),
            (TYPE_RESULT, [_, 2]) => Err(Refusal::WrongState),
            (TYPE_RESULT, [_, 3]) => Err(Refusal::NoMemory),
            (TYPE_RESULT, [_, 4]) => Err(Refusal::Restarting),
            (TYPE_RESULT, [_, 5]) => Err(Refusal::FlashFailed),
            (TYPE_RESULT, _) => Err(Refusal::Unknown(payload.last().copied().unwrap_or(0))),
            _ => Ok(payload),
        };
        Self::Reply { sequence, answer }
    }
}

#[derive(Default)]
pub(crate) struct Parser {
    data: Vec<u8>,
    errors: u64,
}

impl Parser {
    pub fn errors(&self) -> u64 {
        self.errors
    }

    pub fn push(&mut self, bytes: &[u8], mut on_message: impl FnMut(Incoming<'_>)) {
        self.data.extend_from_slice(bytes);
        let mut at = 0;
        while let Some(found) = self.data[at..].iter().position(|&b| b == SYNC[0]) {
            at += found;
            let rest = &self.data[at..];
            if rest.len() >= SYNC.len() && !rest.starts_with(&SYNC) {
                at += 1;
                continue;
            }
            let Some(length) = rest.get(LENGTH_AT..HEADER_BYTES) else {
                break;
            };
            let payload = usize::from(u16::from_le_bytes([length[0], length[1]]));
            if payload > PAYLOAD_MAX {
                at += 1;
                continue;
            }
            let Some(frame) = rest.get(..payload + OVERHEAD_BYTES) else {
                break;
            };
            let (checked, crc) = frame.split_at(HEADER_BYTES + payload);
            if crc32(checked).to_le_bytes() == crc {
                on_message(Incoming::new(frame[2], frame[3], &checked[HEADER_BYTES..]));
                at += frame.len();
            } else {
                self.errors += 1;
                at += 1;
            }
        }
        if !self.data[at..].contains(&SYNC[0]) {
            at = self.data.len();
        }
        self.data.drain(..at);
    }
}

pub(crate) struct Fields<'a> {
    data: &'a [u8],
    short: bool,
}

impl<'a> Fields<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, short: false }
    }

    pub fn take<const N: usize>(&mut self) -> [u8; N] {
        let Some((field, rest)) = self.data.split_first_chunk() else {
            self.short = true;
            return [0; N];
        };
        self.data = rest;
        *field
    }

    pub fn u8(&mut self) -> u8 {
        self.take::<1>()[0]
    }

    pub fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }

    pub fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }

    pub fn i32(&mut self) -> i32 {
        i32::from_le_bytes(self.take())
    }

    pub fn u64(&mut self) -> u64 {
        u64::from_le_bytes(self.take())
    }

    pub fn rest(&self) -> &'a [u8] {
        self.data
    }

    pub fn finish<T>(self, value: T) -> Option<T> {
        (!self.short).then_some(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(kind: MessageType, sequence: u8, payload: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        frame_with(&mut out, kind, sequence, |out| {
            out.extend_from_slice(payload)
        });
        out
    }

    #[test]
    fn crc_is_the_ieee_one() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    }

    #[test]
    fn frames_are_found_between_boot_messages_and_damaged_frames() {
        let mut damaged = frame(MessageType::SpeedData, 0, &[7; 40]);
        damaged[20] ^= 1;
        let stream = [
            b"ESP-ROM:S1 boot SS".to_vec(),
            frame(MessageType::SpeedData, 0, &[1; 100]),
            damaged,
            b"S".to_vec(),
            frame(MessageType::SpeedData, 0, &[2; PAYLOAD_MAX]),
        ]
        .concat();
        for piece in [1, 7, 64, stream.len()] {
            let mut parser = Parser::default();
            let mut found = Vec::new();
            for bytes in stream.chunks(piece) {
                parser.push(bytes, |message| {
                    if let Incoming::Data { payload, .. } = message {
                        found.push((payload[0], payload.len()));
                    }
                });
            }
            assert_eq!(found, [(1, 100), (2, PAYLOAD_MAX)], "{piece} bytes at once");
            assert_eq!(parser.errors(), 1);
        }
    }

    #[test]
    fn a_short_payload_is_an_error() {
        let mut fields = Fields::new(&[1, 2, 3]);
        assert_eq!(fields.u16(), 0x201);
        let value = fields.u32();
        assert_eq!(fields.finish(value), None);
    }
}
