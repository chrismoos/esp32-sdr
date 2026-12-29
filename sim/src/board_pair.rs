use std::ffi::c_void;
use std::io::{self, Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use esp32_sdr::{PortConnector, PortHalves};

use crate::lte::{LteDownlink, Waveform};
use crate::pipe::{Receiver, Sender, pipe};

const TO_BOARD_BYTES: usize = 16_384;
const TO_HOST_BYTES: usize = 1 << 20;
/// `OUT_BYTES` in pair.c.
const OUT_BYTES: usize = 64 * 1050;
const SLOT: Duration = Duration::from_nanos(312_500);
const MAX_LAG: Duration = Duration::from_millis(100);

#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct PairOptions {
    /// True error of the transmit board's crystal. Positive when it runs fast.
    pub tx_ppb: f64,
    pub rx_ppb: f64,
    /// From DAC to ADC. Less than 300 us.
    pub delay_s: f64,
    /// ADC units per DAC unit.
    pub gain: f64,
    /// ADC units RMS on I and on Q.
    pub noise: f64,
    pub pulse_connected: bool,
}

impl Default for PairOptions {
    fn default() -> Self {
        Self {
            tx_ppb: 0.0,
            rx_ppb: 0.0,
            delay_s: 0.0,
            gain: 0.5,
            noise: 0.0,
            pulse_connected: true,
        }
    }
}

#[repr(C)]
struct Signal {
    iq: *const f32,
    samples: usize,
    rate_hz: f64,
    carrier_hz: f64,
}

unsafe extern "C" {
    fn pair_new(options: *const PairOptions, signal: *const Signal) -> *mut c_void;
    fn pair_free(pair: *mut c_void);
    fn pair_feed(pair: *mut c_void, to_rx: u8, data: *const u8, bytes: usize);
    fn pair_take(pair: *mut c_void, from_rx: u8, data: *mut u8) -> usize;
    fn pair_slot(pair: *mut c_void);
}

struct Handle(*mut c_void, #[allow(dead_code)] Option<Waveform>);

// SAFETY: The pair is only used by the thread that owns the handle.
unsafe impl Send for Handle {}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: The pointer came from pair_new and is freed once.
        unsafe { pair_free(self.0) };
    }
}

type Connection = Mutex<Option<(Receiver, Sender)>>;

struct Port {
    name: &'static str,
    connection: Arc<Connection>,
}

impl PortConnector for Port {
    fn name(&self) -> &str {
        self.name
    }

    fn open(&self) -> io::Result<PortHalves> {
        let (host_out, board_in) = pipe(TO_BOARD_BYTES);
        let (board_out, host_in) = pipe(TO_HOST_BYTES);
        *self
            .connection
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some((board_in, board_out));
        Ok(PortHalves {
            reader: Box::new(host_in),
            writer: Box::new(host_out),
        })
    }
}

pub struct BoardPair {
    connections: [Arc<Connection>; 2],
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl BoardPair {
    pub fn new(options: PairOptions) -> Self {
        Self::with_waveform(options, None)
    }

    pub fn near_lte(options: PairOptions, downlink: &LteDownlink) -> Self {
        Self::with_waveform(options, Some(downlink.waveform()))
    }

    fn with_waveform(options: PairOptions, waveform: Option<Waveform>) -> Self {
        let signal = waveform.as_ref().map(|waveform| Signal {
            iq: waveform.iq.as_ptr(),
            samples: waveform.iq.len() / 2,
            rate_hz: waveform.rate_hz,
            carrier_hz: waveform.carrier_hz,
        });
        let signal = signal.as_ref().map_or(std::ptr::null(), std::ptr::from_ref);
        // SAFETY: Both are valid for the call, and the handle keeps the waveform for the pair's
        // life. The result is checked.
        let pair = Handle(unsafe { pair_new(&options, signal) }, waveform);
        assert!(!pair.0.is_null(), "out of memory");
        let connections: [Arc<Connection>; 2] = Default::default();
        let stop = Arc::new(AtomicBool::new(false));
        let thread = std::thread::spawn({
            let (connections, stop) = (connections.clone(), stop.clone());
            move || run(&pair, &connections, &stop)
        });
        Self {
            connections,
            stop,
            thread: Some(thread),
        }
    }

    pub fn tx_port(&self) -> Arc<dyn PortConnector> {
        self.port("simulated-tx", 0)
    }

    pub fn rx_port(&self) -> Arc<dyn PortConnector> {
        self.port("simulated-rx", 1)
    }

    fn port(&self, name: &'static str, index: usize) -> Arc<dyn PortConnector> {
        Arc::new(Port {
            name,
            connection: self.connections[index].clone(),
        })
    }

    pub fn unplug(&self) {
        for connection in &self.connections {
            *connection.lock().unwrap_or_else(PoisonError::into_inner) = None;
        }
    }
}

impl Drop for BoardPair {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn run(pair: &Handle, connections: &[Arc<Connection>; 2], stop: &AtomicBool) {
    let mut due = Instant::now();
    let mut data = vec![0; OUT_BYTES];
    while !stop.load(Ordering::Relaxed) {
        for (board, connection) in (0..).zip(connections) {
            let mut connection = connection.lock().unwrap_or_else(PoisonError::into_inner);
            let Some((input, output)) = connection.as_mut() else {
                // SAFETY: The pair is valid and data holds OUT_BYTES.
                unsafe { pair_take(pair.0, board, data.as_mut_ptr()) };
                continue;
            };
            let count = if input.is_empty() {
                0
            } else {
                input.read(&mut data).unwrap_or(0)
            };
            // SAFETY: The pair is valid, and data holds count bytes of input and OUT_BYTES.
            let count = unsafe {
                pair_feed(pair.0, board, data.as_ptr(), count);
                pair_take(pair.0, board, data.as_mut_ptr())
            };
            if count > 0 && output.room() >= count && output.write_all(&data[..count]).is_err() {
                *connection = None;
            }
        }
        // SAFETY: The pair is valid.
        unsafe { pair_slot(pair.0) };
        due += SLOT;
        let now = Instant::now();
        match due.checked_duration_since(now) {
            Some(early) => std::thread::sleep(early),
            None if now - due > MAX_LAG => due = now,
            None => {}
        }
    }
}
