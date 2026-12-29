use std::io::{self, Read, Write};
use std::sync::Arc;
use std::time::Duration;

use esp32_sdr::{
    Board, BoardRole, PortConnector, PortHalves, measure_usb_speed, measure_usb_speed_together,
};
use esp32_sdr_sim::SpeedBoard;

const SPEED_TEST_ROLE: u8 = 3;
const DURATION: Duration = Duration::from_millis(500);

fn board(damage_every: usize) -> SpeedBoard {
    SpeedBoard {
        role: SPEED_TEST_ROLE,
        damage_every,
    }
}

#[test]
fn a_board_is_identified() {
    let found = Board::identify(&board(0)).unwrap();
    let identity = found.identity();
    assert_eq!(identity.role, BoardRole::SpeedTest);
    assert_eq!(identity.serial, "01:02:03:04:05:06");
    assert_eq!(identity.firmware, "simulated");
    assert_eq!(identity.mhz, 1845..=2780);
}

#[test]
fn both_directions_are_measured_without_loss() {
    let (reports, round_trips) = measure_usb_speed(&board(0), DURATION).unwrap();
    for report in reports {
        assert!(report.bytes_per_second > 1e6, "{report:?}");
        assert!(report.blocks > 500, "{report:?}");
        assert_eq!((report.lost, report.crc_errors), (0, 0), "{report:?}");
    }
    assert!(round_trips.is_sorted());
}

#[test]
fn two_boards_are_measured_together() {
    let reports = measure_usb_speed_together(&board(0), &board(0), DURATION).unwrap();
    assert!(reports.iter().all(|r| r.lost == 0 && r.blocks > 100));
}

#[test]
fn damaged_blocks_are_counted_as_lost() {
    // Far enough apart that no short reply is likely to be hit.
    let (reports, _) = measure_usb_speed(&board(300_007), DURATION).unwrap();
    assert!(reports[0].lost > 0);
    assert_eq!(reports[0].lost, reports[0].crc_errors);
}

/// A port that cannot be opened again while a half of it is still in use, as with a serial port.
struct ExclusivePort {
    board: SpeedBoard,
    in_use: Arc<()>,
}

struct Held<T>(T, #[allow(dead_code)] Arc<()>);

impl Read for Held<Box<dyn Read + Send>> {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        self.0.read(out)
    }
}

impl Write for Held<Box<dyn Write + Send>> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}

impl PortConnector for ExclusivePort {
    fn name(&self) -> &str {
        "exclusive"
    }

    fn open(&self) -> io::Result<PortHalves> {
        if Arc::strong_count(&self.in_use) > 1 {
            return Err(io::ErrorKind::ResourceBusy.into());
        }
        let halves = self.board.open()?;
        Ok(PortHalves {
            reader: Box::new(Held(halves.reader, self.in_use.clone())),
            writer: Box::new(Held(halves.writer, self.in_use.clone())),
        })
    }
}

#[test]
fn a_closed_board_can_be_opened_again_at_once() {
    let port = ExclusivePort {
        board: board(0),
        in_use: Arc::default(),
    };
    for _ in 0..5 {
        Board::identify(&port).unwrap();
    }
}
