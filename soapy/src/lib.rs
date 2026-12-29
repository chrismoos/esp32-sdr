//! The Rust side of the SoapySDR module. `include/esp32_sdr.h` declares its C interface.

mod args;
mod device;
pub mod ffi;

pub use args::Settings;
pub use device::{Device, Direction, Read, TxEvent};
