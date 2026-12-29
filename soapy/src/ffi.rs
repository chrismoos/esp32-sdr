//! The functions of `include/esp32_sdr.h`. Panics do not unwind into C++, but become errors.

use std::cell::RefCell;
use std::ffi::{CStr, CString, c_char, c_int, c_long, c_longlong};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Once, OnceLock};
use std::time::Duration;

use esp32_sdr::RX_TO_TX_DELAY_NS;
use esp32_sdr::error::Error;
use num_complex::Complex32;

use crate::Settings;
use crate::device::{Device, Direction, Read, TxEvent};

const OK: c_int = 0;
/// `SOAPY_SDR_TIMEOUT`.
const TIMEOUT: c_int = -1;
/// `SOAPY_SDR_STREAM_ERROR`.
const ERROR: c_int = -2;
/// `SOAPY_SDR_OVERFLOW`.
const OVERFLOW: c_int = -4;
/// `SOAPY_SDR_TIME_ERROR`.
const TIME_ERROR: c_int = -6;
/// `SOAPY_SDR_UNDERFLOW`.
const UNDERFLOW: c_int = -7;

/// `SOAPY_SDR_TX` and `SOAPY_SDR_RX`.
const TX: c_int = 0;
const RX: c_int = 1;

const FREQUENCY_HZ: c_int = 0;
const SAMPLE_RATE_HZ: c_int = 1;
const BANDWIDTH_HZ: c_int = 2;
const GAIN: c_int = 3;

const LOG_VARIABLE: &str = "ESP32_SDR_LOG";

type LogHandler = extern "C" fn(level: c_int, message: *const c_char);

#[repr(C)]
pub struct Range {
    minimum: f64,
    maximum: f64,
}

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::default();
}

fn c_text(text: &str) -> CString {
    CString::new(text.replace('\0', " ")).unwrap_or_default()
}

fn guard<T>(failed: T, body: impl FnOnce() -> Result<T, Error>) -> T {
    let message = match catch_unwind(AssertUnwindSafe(body)) {
        Ok(Ok(value)) => return value,
        Ok(Err(error)) => error.to_string(),
        Err(panic) => {
            let text = (panic.downcast_ref::<&str>().map(|text| text.to_string()))
                .or_else(|| panic.downcast_ref::<String>().cloned());
            format!("internal error: {}", text.unwrap_or_default())
        }
    };
    LAST_ERROR.with(|slot| *slot.borrow_mut() = c_text(&message));
    failed
}

fn direction(value: c_int) -> Result<Direction, Error> {
    match value {
        TX => Ok(Direction::Tx),
        RX => Ok(Direction::Rx),
        other => Err(Error::invalid_setting(format!("no direction {other}"))),
    }
}

fn unknown_setting(setting: c_int) -> Error {
    Error::invalid_setting(format!("no setting {setting}"))
}

/// # Safety
/// `device` must be null or a pointer from [`esp32_sdr_open`] that is not closed.
unsafe fn device<'a>(device: *const Device) -> Result<&'a Device, Error> {
    // SAFETY: The caller passes a valid pointer or null, which is refused.
    unsafe { device.as_ref() }.ok_or_else(|| Error::invalid_setting("the device is null"))
}

/// # Safety
/// `keys` and `values` must hold `count` pointers to strings that end with NUL.
unsafe fn settings(
    keys: *const *const c_char,
    values: *const *const c_char,
    count: usize,
) -> Result<Settings, Error> {
    let text = |list: *const *const c_char, index| {
        // SAFETY: The caller's contract covers every index below count.
        unsafe { CStr::from_ptr(*list.add(index)) }
            .to_string_lossy()
            .into_owned()
    };
    let args: Vec<_> = (0..count)
        .map(|index| (text(keys, index), text(values, index)))
        .collect();
    Settings::from_args(&args)
}

fn timeout(timeout_us: c_long) -> Duration {
    Duration::from_micros(u64::try_from(timeout_us).unwrap_or(0))
}

static LOG_HANDLER: OnceLock<LogHandler> = OnceLock::new();

struct HandlerLogger;

impl log::Log for HandlerLogger {
    fn enabled(&self, metadata: &log::Metadata) -> bool {
        metadata.level() <= log::max_level()
    }

    fn log(&self, record: &log::Record) {
        if let Some(handler) = LOG_HANDLER
            .get()
            .filter(|_| self.enabled(record.metadata()))
        {
            let line = c_text(&format!("esp32: {}", record.args()));
            handler(record.level() as c_int, line.as_ptr());
        }
    }

    fn flush(&self) {}
}

#[unsafe(no_mangle)]
pub extern "C" fn esp32_sdr_last_error() -> *const c_char {
    LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

#[unsafe(no_mangle)]
pub extern "C" fn esp32_sdr_set_log_handler(handler: LogHandler) {
    static INSTALLED: Once = Once::new();
    LOG_HANDLER.get_or_init(|| handler);
    INSTALLED.call_once(|| {
        if log::set_logger(&HandlerLogger).is_ok() {
            let level = std::env::var(LOG_VARIABLE).ok();
            let level = level.and_then(|level| level.parse().ok());
            log::set_max_level(level.unwrap_or(log::LevelFilter::Info));
        }
    });
}

/// # Safety
/// `keys` and `values` must hold `count` strings that end with NUL, and `serial` `serial_length`
/// bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_find(
    keys: *const *const c_char,
    values: *const *const c_char,
    count: usize,
    serial: *mut c_char,
    serial_length: usize,
) -> c_int {
    guard(ERROR, || {
        // SAFETY: Forwarded from the caller's contract.
        let settings = unsafe { settings(keys, values, count) }?;
        let found = Device::detect(&settings)?;
        if let Some(text) = found.as_ref().filter(|_| serial_length > 0) {
            let length = text.len().min(serial_length - 1);
            // SAFETY: The buffer holds the text and its end.
            unsafe {
                std::ptr::copy_nonoverlapping(text.as_ptr().cast(), serial, length);
                *serial.add(length) = 0;
            }
        }
        Ok(found.is_some().into())
    })
}

/// # Safety
/// `keys` and `values` must hold `count` strings that end with NUL.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_open(
    keys: *const *const c_char,
    values: *const *const c_char,
    count: usize,
) -> *mut Device {
    guard(std::ptr::null_mut(), || {
        // SAFETY: Forwarded from the caller's contract.
        let settings = unsafe { settings(keys, values, count) }?;
        Ok(Box::into_raw(Box::new(Device::open(&settings)?)))
    })
}

/// # Safety
/// `device` must be null or from [`esp32_sdr_open`], and must not be used afterward.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_close(device: *mut Device) {
    if !device.is_null() {
        guard((), || {
            // SAFETY: The caller gives up the pointer that esp32_sdr_open made.
            drop(unsafe { Box::from_raw(device) });
            Ok(())
        });
    }
}

/// # Safety
/// `device` must be from [`esp32_sdr_open`] and not closed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_has_receiver(device: *const Device) -> c_int {
    // SAFETY: Forwarded from the caller's contract.
    guard(0, || {
        Ok(unsafe { self::device(device) }?.has_receiver().into())
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_rate_error_ppb(device: *const Device) -> c_int {
    // SAFETY: Forwarded from the caller's contract.
    guard(0, || Ok(unsafe { self::device(device) }?.rate_error_ppb()))
}

#[unsafe(no_mangle)]
pub extern "C" fn esp32_sdr_rx_to_tx_delay_ns() -> c_longlong {
    RX_TO_TX_DELAY_NS
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`], and `time_ns` must be valid for a write.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_time(device: *const Device, time_ns: *mut c_longlong) -> c_int {
    guard(ERROR, || {
        // SAFETY: Forwarded from the caller's contract.
        unsafe { time_ns.write(self::device(device)?.now_ns()?) };
        Ok(OK)
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`], and `value` must be valid for a write.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_get(
    device: *const Device,
    direction: c_int,
    setting: c_int,
    value: *mut f64,
) -> c_int {
    guard(ERROR, || {
        // SAFETY: Forwarded from the caller's contract.
        let device = unsafe { self::device(device) }?;
        let direction = self::direction(direction)?;
        let found = match setting {
            FREQUENCY_HZ => device.frequency(direction),
            SAMPLE_RATE_HZ => device.sample_rate(direction),
            BANDWIDTH_HZ => device.bandwidth(direction),
            GAIN => device.gain(direction),
            other => return Err(unknown_setting(other)),
        };
        // SAFETY: Forwarded from the caller's contract.
        unsafe { value.write(found) };
        Ok(OK)
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_set(
    device: *const Device,
    direction: c_int,
    setting: c_int,
    value: f64,
) -> c_int {
    guard(ERROR, || {
        // SAFETY: Forwarded from the caller's contract.
        let device = unsafe { self::device(device) }?;
        let direction = self::direction(direction)?;
        match setting {
            FREQUENCY_HZ => device.set_frequency(direction, value)?,
            SAMPLE_RATE_HZ => device.set_sample_rate(direction, value)?,
            BANDWIDTH_HZ => device.set_bandwidth(direction, value)?,
            GAIN => device.set_gain(direction, value)?,
            other => return Err(unknown_setting(other)),
        }
        Ok(OK)
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`], and `range` must be valid for a write.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_get_range(
    device: *const Device,
    direction: c_int,
    setting: c_int,
    range: *mut Range,
) -> c_int {
    guard(ERROR, || {
        // SAFETY: Forwarded from the caller's contract.
        let device = unsafe { self::device(device) }?;
        let direction = self::direction(direction)?;
        let found = match setting {
            FREQUENCY_HZ => device.frequency_range_hz(),
            SAMPLE_RATE_HZ | BANDWIDTH_HZ => device.sample_rate_range_hz(),
            GAIN => device.gain_range(direction),
            other => return Err(unknown_setting(other)),
        };
        let found = Range {
            minimum: *found.start(),
            maximum: *found.end(),
        };
        // SAFETY: Forwarded from the caller's contract.
        unsafe { range.write(found) };
        Ok(OK)
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_activate(
    device: *const Device,
    direction: c_int,
    has_time: c_int,
    time_ns: c_longlong,
) -> c_int {
    guard(ERROR, || {
        let time_ns = (has_time != 0).then_some(time_ns);
        // SAFETY: Forwarded from the caller's contract.
        unsafe { self::device(device) }?.activate(self::direction(direction)?, time_ns)?;
        Ok(OK)
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_deactivate(device: *const Device, direction: c_int) -> c_int {
    guard(ERROR, || {
        // SAFETY: Forwarded from the caller's contract.
        unsafe { self::device(device) }?.deactivate(self::direction(direction)?);
        Ok(OK)
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`]. `iq` must be valid for `2 * samples` floats, and `time_ns`
/// for a write.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_read(
    device: *const Device,
    iq: *mut f32,
    samples: usize,
    timeout_us: c_long,
    time_ns: *mut c_longlong,
) -> c_long {
    guard(ERROR.into(), || {
        // SAFETY: Forwarded from the caller's contract.
        let device = unsafe { self::device(device) }?;
        if samples == 0 {
            return Ok(0);
        }
        // SAFETY: Complex32 is two floats in C layout, and the caller provides 2 * samples floats.
        let iq = unsafe { std::slice::from_raw_parts_mut(iq.cast::<Complex32>(), samples) };
        Ok(match device.read(iq, timeout(timeout_us))? {
            Read::Samples {
                count,
                time_ns: first_ns,
            } => {
                // SAFETY: Forwarded from the caller's contract.
                unsafe { time_ns.write(first_ns) };
                count as c_long
            }
            Read::Lost => OVERFLOW.into(),
            Read::Timeout => TIMEOUT.into(),
        })
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`]. `iq` must be valid for `2 * samples` floats.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_write(
    device: *const Device,
    iq: *const f32,
    samples: usize,
    has_time: c_int,
    time_ns: c_longlong,
    end_of_burst: c_int,
) -> c_long {
    guard(ERROR.into(), || {
        // SAFETY: Forwarded from the caller's contract.
        let device = unsafe { self::device(device) }?;
        let iq = if samples == 0 {
            &[]
        } else {
            // SAFETY: As in esp32_sdr_read, for a buffer that is only read.
            unsafe { std::slice::from_raw_parts(iq.cast::<Complex32>(), samples) }
        };
        let time_ns = (has_time != 0).then_some(time_ns);
        device.write(iq, time_ns, end_of_burst != 0)?;
        Ok(samples as c_long)
    })
}

/// # Safety
/// As for [`esp32_sdr_has_receiver`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp32_sdr_tx_event(device: *const Device, timeout_us: c_long) -> c_int {
    guard(ERROR, || {
        // SAFETY: Forwarded from the caller's contract.
        let event = unsafe { self::device(device) }?.tx_event(timeout(timeout_us))?;
        Ok(match event {
            TxEvent::Underflow => UNDERFLOW,
            TxEvent::Late => TIME_ERROR,
            TxEvent::Timeout => TIMEOUT,
        })
    })
}
