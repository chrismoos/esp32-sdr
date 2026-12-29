//! Simulated ESP32-S3 boards that run the firmware's C code.

mod board_pair;
mod lte;
mod pipe;
mod speed_board;

pub use board_pair::{BoardPair, PairOptions};
pub use lte::LteDownlink;
pub use speed_board::SpeedBoard;
