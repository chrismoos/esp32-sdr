use std::ffi::c_void;
use std::io::{self, Read, Write};
use std::time::{Duration, Instant};

use esp32_sdr::{PortConnector, PortHalves};

use crate::pipe::{Receiver, Sender, pipe};

const FRAME_MAX: usize = 1050;
const CPU_HZ: u128 = 240_000_000;
const PORT_BYTES: usize = 16_384;
const IDLE: Duration = Duration::from_millis(1);

unsafe extern "C" {
    fn speed_board_new(role: u8) -> *mut c_void;
    fn speed_board_free(board: *mut c_void);
    fn speed_board_take(
        board: *mut c_void,
        now: u64,
        input: *const u8,
        bytes: usize,
        out: *mut u8,
        reply: *mut u32,
    ) -> usize;
    fn speed_board_next(board: *mut c_void, now: u64, out: *mut u8) -> u32;
}

pub struct SpeedBoard {
    pub role: u8,
    pub damage_every: usize,
}

struct Handle(*mut c_void);

// SAFETY: The board is only used by the thread that owns the handle.
unsafe impl Send for Handle {}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: The pointer came from speed_board_new and is freed once.
        unsafe { speed_board_free(self.0) };
    }
}

impl PortConnector for SpeedBoard {
    fn name(&self) -> &str {
        "simulated"
    }

    fn open(&self) -> io::Result<PortHalves> {
        let (host_out, board_in) = pipe(PORT_BYTES);
        let (board_out, host_in) = pipe(PORT_BYTES);
        // SAFETY: No preconditions. The result is checked.
        let board = Handle(unsafe { speed_board_new(self.role) });
        assert!(!board.0.is_null(), "out of memory");
        let damage_every = self.damage_every;
        std::thread::spawn(move || run(&board, board_in, board_out, damage_every));
        Ok(PortHalves {
            reader: Box::new(host_in),
            writer: Box::new(host_out),
        })
    }
}

fn run(board: &Handle, mut input: Receiver, mut output: Sender, damage_every: usize) {
    let started = Instant::now();
    let mut sent = 0;
    let mut out = [0; FRAME_MAX];
    let mut buffer = [0; FRAME_MAX];
    let mut send = |output: &mut Sender, frame: &mut [u8]| {
        for byte in frame.iter_mut() {
            sent += 1;
            if damage_every != 0 && sent % damage_every == 0 {
                *byte ^= 1;
            }
        }
        let mut rest = &frame[..];
        while !rest.is_empty() {
            match output.write(rest) {
                Ok(count) => rest = &rest[count..],
                Err(error) if error.kind() == io::ErrorKind::TimedOut => {}
                Err(_) => return false,
            }
        }
        true
    };
    loop {
        let now = || (started.elapsed().as_nanos() * CPU_HZ / 1_000_000_000) as u64;
        let mut idle = true;
        if output.room() >= FRAME_MAX {
            // SAFETY: The board is valid and out holds the longest frame.
            let bytes = unsafe { speed_board_next(board.0, now(), out.as_mut_ptr()) };
            idle = bytes == 0;
            if !idle && !send(&mut output, &mut out[..bytes as usize]) {
                return;
            }
        }
        if !idle && input.is_empty() {
            continue;
        }
        let count = match input.read(&mut buffer) {
            Ok(0) => return,
            Ok(count) => count,
            Err(_) => {
                std::thread::sleep(IDLE);
                continue;
            }
        };
        let mut rest = &buffer[..count];
        while !rest.is_empty() {
            let mut reply = 0;
            // SAFETY: The board is valid, rest is initialized and out holds the longest frame.
            let used = unsafe {
                speed_board_take(
                    board.0,
                    now(),
                    rest.as_ptr(),
                    rest.len(),
                    out.as_mut_ptr(),
                    &mut reply,
                )
            };
            rest = &rest[used..];
            if reply != 0 && !send(&mut output, &mut out[..reply as usize]) {
                return;
            }
        }
    }
}
