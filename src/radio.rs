use std::ops::RangeInclusive;
use std::sync::Arc;

use log::info;

use crate::board::{PortConnector, SerialPort};
use crate::crystal::LteCarrier;
use crate::error::Error;
use crate::pair::Pair;
use crate::plan::{HZ_PER_MHZ, MAX_RATE_ERROR_PPB, RATE_MAX_HZ, Rate, Signal};
use crate::rx::{GAIN_MAX, Receiver, gain_index, plan_rx};
use crate::tx::{GAIN_RANGE_DB, Transmitter, plan_tx, power_step};

/// `esp32-sdr speed-test` measured 960 kB/s to one board and 897 kB/s from the other at the same time on a Mac.
/// Through USB passthrough to a Linux VM it measured 704 to 835 kB/s to a board, too little for 400 kS/s.
const DEFAULT_USB_LIMIT_BYTES_PER_SECOND: f64 = 850e3;
const DEFAULT_TX_GAIN_DB: f64 = 0.0;
const DEFAULT_RX_GAIN: f64 = 40.0;
const DEFAULT_RX_DIGITAL_GAIN_DB: f64 = 12.0;
/// Nanoseconds to add to an RX time for the TX time that reaches the antenna at the same moment.
/// Measured with a chirp over the air between two boards. Rounds were within 16 ns of each other.
pub const RX_TO_TX_DELAY_NS: i64 = -101;
const LOWEST_RATE_HZ: f64 = 48e3;
const DEFAULT_RATE_HZ: f64 = 200e3;
const DIGITAL_STEP_DB: f64 = 6.0;
const DIGITAL_STEPS_MAX: f64 = 6.0;

/// How to open a [`Radio`].
#[derive(Clone)]
#[non_exhaustive]
pub struct RadioOptions {
    /// Port of the transmit board, which is always needed because it is the time base.
    pub tx_port: Arc<dyn PortConnector>,
    /// Port of the receive board. `None` opens a transmitter only.
    pub rx_port: Option<Arc<dyn PortConnector>>,
    /// Error of the transmit board's crystal in parts per billion. Positive when it runs fast.
    /// Carrier frequencies and sample rates of both boards are corrected by it. `None` uses the
    /// value that the last measurement stored on the board, or 0 when there is none.
    pub rate_error_ppb: Option<f64>,
    /// Highest throughput to use to the transmit board, which limits the width of the TX signal.
    pub usb_tx_limit_bytes_per_second: f64,
    /// Highest throughput to use from the receive board, which limits the width of the RX signal.
    pub usb_rx_limit_bytes_per_second: f64,
    /// Level relative to the driver's nominal output, rounded to one of 18 steps.
    pub tx_gain_db: f64,
    /// Gain index of the receiver, 0 to 82, with steps of about 1 dB.
    pub rx_gain: f64,
    /// Gain before the received samples are reduced to 8 bits, in steps of 6 dB up to 36 dB. It is
    /// removed from the samples again, so it only moves the clipping level and the noise of the 8 bits.
    pub rx_digital_gain_db: f64,
    /// Gain before TX samples are reduced to 8 bits, from 0 to 20 dB.
    pub tx_digital_gain_db: f64,
    /// Measures the crystal error against this LTE carrier while the radio opens, beginning with
    /// `rate_error_ppb`, and stores the result on the transmit board. `None` measures nothing.
    pub crystal_reference: Option<LteCarrier>,
}

impl RadioOptions {
    /// The boards with these serial ports or USB serial numbers. When neither is given, exactly
    /// two boards must be connected, and the one with the lowest serial number transmits. When one
    /// is given, the other one is the only other board. There is no receiver when `tx_port` is
    /// given and no other board is connected.
    pub fn find(tx_port: Option<&str>, rx_port: Option<&str>) -> Result<Self, Error> {
        let (tx_port, rx_port) = crate::find::find_boards(tx_port, rx_port)?;
        let mut options = Self::new(Arc::new(SerialPort::new(tx_port)));
        options.rx_port =
            rx_port.map(|path| Arc::new(SerialPort::new(path)) as Arc<dyn PortConnector>);
        Ok(options)
    }

    /// A transmitter with the default settings.
    pub fn new(tx_port: Arc<dyn PortConnector>) -> Self {
        Self {
            tx_port,
            rx_port: None,
            rate_error_ppb: None,
            usb_tx_limit_bytes_per_second: DEFAULT_USB_LIMIT_BYTES_PER_SECOND,
            usb_rx_limit_bytes_per_second: DEFAULT_USB_LIMIT_BYTES_PER_SECOND,
            tx_gain_db: DEFAULT_TX_GAIN_DB,
            rx_gain: DEFAULT_RX_GAIN,
            rx_digital_gain_db: DEFAULT_RX_DIGITAL_GAIN_DB,
            tx_digital_gain_db: 0.0,
            crystal_reference: None,
        }
    }

    pub(crate) fn open_pair(&self) -> Result<Arc<Pair>, Error> {
        Pair::open(
            self.tx_port.as_ref(),
            self.rx_port.as_deref(),
            self.rate_error_ppb.map(whole_ppb).transpose()?,
        )
    }
}

fn whole_ppb(rate_error_ppb: f64) -> Result<i32, Error> {
    let ppb = crate::check::finite(rate_error_ppb, "rate_error_ppb")?.round();
    if ppb.abs() > f64::from(MAX_RATE_ERROR_PPB) {
        return Err(Error::invalid_setting(format!(
            "rate_error_ppb must be within {MAX_RATE_ERROR_PPB} ppb, got {rate_error_ppb}"
        )));
    }
    Ok(ppb as i32)
}

const TX_DIGITAL_GAIN_MAX_DB: f64 = 20.0;

fn digital_steps(gain_db: f64) -> Result<u8, Error> {
    let steps = crate::check::finite(gain_db, "RX digital gain")? / DIGITAL_STEP_DB;
    if !(0.0..=DIGITAL_STEPS_MAX).contains(&steps) || steps.fract() != 0.0 {
        return Err(Error::invalid_setting(format!(
            "the RX digital gain must be a multiple of {DIGITAL_STEP_DB} dB up to {} dB, got {gain_db}",
            DIGITAL_STEPS_MAX * DIGITAL_STEP_DB
        )));
    }
    Ok(steps as u8)
}

fn tx_digital_gain(gain_db: f64) -> Result<f32, Error> {
    if !(0.0..=TX_DIGITAL_GAIN_MAX_DB).contains(&gain_db) {
        return Err(Error::invalid_setting(format!(
            "the TX digital gain must be from 0 to {TX_DIGITAL_GAIN_MAX_DB} dB, got {gain_db}"
        )));
    }
    Ok(10_f64.powf(gain_db / 20.0) as f32)
}

/// Two ESP32-S3 boards, one transmitting and one receiving, with 8-bit samples over USB.
///
/// Time counts 240 MHz ticks since the transmit board started, on its corrected crystal. The
/// receive board follows it through a wire between the boards.
pub struct Radio {
    pair: Arc<Pair>,
    usb_tx_limit_bytes_per_second: f64,
    usb_rx_limit_bytes_per_second: f64,
    digital_steps: u8,
    tx_digital_gain: f32,
    tx_gain_db: f64,
    tx_rate: Rate,
    tx_bandwidth_hz: Option<f64>,
    tx_lo_offset_hz: Option<f64>,
    tx_frequency_hz: Option<f64>,
    rx_rate: Rate,
    rx_bandwidth_hz: Option<f64>,
    rx_gain: u8,
    rx_frequency_hz: Option<f64>,
}

impl Radio {
    /// Opens and identifies the boards. Nothing is transmitted until TX is enabled.
    pub fn open(options: &RadioOptions) -> Result<Self, Error> {
        let digital_steps = digital_steps(options.rx_digital_gain_db)?;
        let tx_digital_gain = tx_digital_gain(options.tx_digital_gain_db)?;
        let (_, tx_gain_db) = power_step(options.tx_gain_db)?;
        let rx_gain = gain_index(options.rx_gain)?;
        for (limit, name) in [
            (
                options.usb_tx_limit_bytes_per_second,
                "usb_tx_limit_bytes_per_second",
            ),
            (
                options.usb_rx_limit_bytes_per_second,
                "usb_rx_limit_bytes_per_second",
            ),
        ] {
            crate::check::positive_hz(limit, name)?;
        }
        let default_rate = Rate::from_hz(DEFAULT_RATE_HZ)?;
        let pair = options.open_pair()?;
        if let Some(carrier) = options.crystal_reference {
            let measured = crate::crystal::measure(&pair, carrier)?;
            info!(
                "crystal: rate_error_ppb is {:.0} (standard error {:.0} ppb)",
                measured.rate_error_ppb, measured.uncertainty_ppb
            );
        }
        Ok(Self {
            pair,
            usb_tx_limit_bytes_per_second: options.usb_tx_limit_bytes_per_second,
            usb_rx_limit_bytes_per_second: options.usb_rx_limit_bytes_per_second,
            digital_steps,
            tx_digital_gain,
            tx_gain_db,
            tx_rate: default_rate,
            tx_bandwidth_hz: None,
            tx_lo_offset_hz: None,
            tx_frequency_hz: None,
            rx_rate: default_rate,
            rx_bandwidth_hz: None,
            rx_gain,
            rx_frequency_hz: None,
        })
    }

    fn tx_signal(&self) -> Signal {
        Signal {
            rate: self.tx_rate,
            bandwidth_hz: self.tx_bandwidth_hz,
            lo_offset_hz: self.tx_lo_offset_hz,
            link_limit_bytes_per_second: self.usb_tx_limit_bytes_per_second,
        }
    }

    fn rx_signal(&self) -> Signal {
        Signal {
            rate: self.rx_rate,
            bandwidth_hz: self.rx_bandwidth_hz,
            lo_offset_hz: None,
            link_limit_bytes_per_second: self.usb_rx_limit_bytes_per_second,
        }
    }

    pub fn has_receiver(&self) -> bool {
        self.pair.has_receiver()
    }

    /// Carrier frequencies in Hz that both directions support.
    pub fn frequency_range_hz(&self) -> RangeInclusive<f64> {
        let hz = |mhz: &u16| f64::from(*mhz) * HZ_PER_MHZ;
        let mhz = self.pair.mhz();
        hz(mhz.start())..=hz(mhz.end())
    }

    /// Sample rates in Hz. Lower ones also work, at a higher cost on the host.
    pub fn sample_rate_range_hz(&self) -> RangeInclusive<f64> {
        LOWEST_RATE_HZ..=RATE_MAX_HZ
    }

    pub fn tx_gain_range_db(&self) -> RangeInclusive<f64> {
        GAIN_RANGE_DB.0..=GAIN_RANGE_DB.1
    }

    /// The range of the uncalibrated gain index, with steps of about 1 dB.
    pub fn rx_gain_range(&self) -> RangeInclusive<f64> {
        0.0..=f64::from(GAIN_MAX)
    }

    pub fn clock(&self) -> Clock {
        Clock(self.pair.clone())
    }

    /// The crystal correction in use.
    pub fn rate_error_ppb(&self) -> i32 {
        self.pair.rate_error_ppb()
    }

    pub fn tx_sample_rate_hz(&self) -> f64 {
        self.tx_rate.hz()
    }

    pub fn rx_sample_rate_hz(&self) -> f64 {
        self.rx_rate.hz()
    }

    /// Returns the exact rate, because 270833 Hz selects 1625000 / 6 Hz. A signal that is wider
    /// than the USB limit allows is narrowed.
    pub fn set_tx_sample_rate(&mut self, sample_rate_hz: f64) -> Result<f64, Error> {
        let rate = Rate::from_hz(sample_rate_hz)?;
        let signal = Signal {
            rate,
            ..self.tx_signal()
        };
        signal.check("TX")?;
        self.tx_rate = rate;
        Ok(rate.hz())
    }

    /// See [`Self::set_tx_sample_rate`].
    pub fn set_rx_sample_rate(&mut self, sample_rate_hz: f64) -> Result<f64, Error> {
        let rate = Rate::from_hz(sample_rate_hz)?;
        let signal = Signal {
            rate,
            ..self.rx_signal()
        };
        signal.check("RX")?;
        self.rx_rate = rate;
        Ok(rate.hz())
    }

    /// Width of the signal around the carrier. The default is the sample rate.
    pub fn set_tx_bandwidth(&mut self, bandwidth_hz: f64) -> Result<(), Error> {
        self.tx_bandwidth_hz = Some(crate::check::positive_hz(bandwidth_hz, "TX bandwidth")?);
        Ok(())
    }

    /// See [`Self::set_tx_bandwidth`].
    pub fn set_rx_bandwidth(&mut self, bandwidth_hz: f64) -> Result<(), Error> {
        self.rx_bandwidth_hz = Some(crate::check::positive_hz(bandwidth_hz, "RX bandwidth")?);
        Ok(())
    }

    /// Moves the TX oscillator away from the carrier. Without a call it is moved out of signals of
    /// up to 250 kHz.
    pub fn set_tx_lo_offset(&mut self, offset_hz: f64) -> Result<(), Error> {
        self.tx_lo_offset_hz = Some(crate::check::finite(offset_hz, "TX LO offset")?);
        Ok(())
    }

    pub fn set_tx_frequency(&mut self, frequency_hz: f64) -> Result<(), Error> {
        plan_tx(&self.tx_signal(), frequency_hz, &self.pair)?;
        self.tx_frequency_hz = Some(frequency_hz);
        Ok(())
    }

    pub fn set_rx_frequency(&mut self, frequency_hz: f64) -> Result<(), Error> {
        plan_rx(&self.rx_signal(), frequency_hz, &self.pair)?;
        self.rx_frequency_hz = Some(frequency_hz);
        Ok(())
    }

    pub fn tx_gain_db(&self) -> f64 {
        self.tx_gain_db
    }

    /// Selects the nearest power step and returns its level.
    pub fn set_tx_gain(&mut self, gain_db: f64) -> Result<f64, Error> {
        self.tx_gain_db = power_step(gain_db)?.1;
        Ok(self.tx_gain_db)
    }

    pub fn rx_gain(&self) -> f64 {
        self.rx_gain.into()
    }

    /// Selects the nearest gain index and returns it.
    pub fn set_rx_gain(&mut self, gain: f64) -> Result<f64, Error> {
        self.rx_gain = gain_index(gain)?;
        Ok(self.rx_gain.into())
    }

    /// Starts a transmitter with the present settings, which sends silence until samples are
    /// written. It stops when it is dropped. Only one may exist at a time.
    pub fn transmit(&self) -> Result<Transmitter, Error> {
        let frequency_hz = (self.tx_frequency_hz)
            .ok_or_else(|| Error::invalid_setting("set the TX frequency before starting TX"))?;
        Transmitter::start(
            self.pair.clone(),
            self.tx_signal(),
            self.tx_gain_db,
            self.tx_digital_gain,
            frequency_hz,
        )
    }

    /// Starts a receiver with the present settings. The first sample is the first one at or after
    /// `tick`. It stops when it is dropped. Only one may exist at a time.
    pub fn receive(&self, tick: Option<u64>) -> Result<Receiver, Error> {
        if !self.pair.has_receiver() {
            return Err(Error::unsupported("RX without a receive board"));
        }
        let frequency_hz = (self.rx_frequency_hz)
            .ok_or_else(|| Error::invalid_setting("set the RX frequency before starting RX"))?;
        Receiver::start(
            self.pair.clone(),
            self.rx_signal(),
            self.rx_gain,
            self.digital_steps,
            frequency_hz,
            tick,
        )
    }
}

/// Reads the radio's time while other threads stream.
#[derive(Clone)]
pub struct Clock(Arc<Pair>);

impl Clock {
    /// Ticks of [`TICK_HZ`](crate::TICK_HZ) since the transmit board started.
    pub fn now(&self) -> Result<u64, Error> {
        self.0.now()
    }
}
