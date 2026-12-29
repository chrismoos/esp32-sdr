//! A radio made of two ESP32-S3 boards on USB serial ports, one transmitting and one receiving.

mod board;
mod check;
mod convert;
mod crystal;
mod dsp;
pub mod error;
mod find;
mod link;
mod lte;
mod pair;
mod plan;
mod radio;
mod rx;
mod speed;
mod tx;

pub use board::{
    Board, BoardIdentity, BoardRole, PortConnector, PortHalves, SerialPort, board_ports,
};
pub use crystal::{CrystalError, LteCarrier, measure_crystal_error};
pub use find::detect;
pub use plan::TICK_HZ;
pub use radio::{Clock, RX_TO_TX_DELAY_NS, Radio, RadioOptions};
pub use rx::{Receiver, RxRead};
pub use speed::{Direction, SpeedReport, measure_usb_speed, measure_usb_speed_together};
pub use tx::{Transmitter, TxHealth};
