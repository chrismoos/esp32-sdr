//! Checks and measures the boards of the radio.

use std::time::Duration;

use clap::{Parser, Subcommand};
use esp32_sdr::error::Error;
use esp32_sdr::{
    Board, LteCarrier, RadioOptions, SerialPort, SpeedReport, board_ports, measure_crystal_error,
    measure_usb_speed, measure_usb_speed_together,
};

#[derive(Parser)]
#[command(about)]
struct Args {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// List the connected boards with their roles and firmware.
    List,
    /// Measure the USB throughput in both directions.
    SpeedTest {
        /// Serial port of the board. With a second port, both boards are also measured together,
        /// the first one as the transmitter.
        #[arg(required = true, num_args = 1..=2)]
        ports: Vec<String>,
        /// Duration of each measurement.
        #[arg(long, default_value_t = 10)]
        seconds: u64,
    },
    /// Measure the transmit board's crystal error against an LTE downlink carrier, and store it on
    /// the board. Nothing is transmitted.
    #[command(group = clap::ArgGroup::new("carrier").required(true))]
    Crystal {
        /// Center frequency of the carrier in MHz, a multiple of 0.1 MHz.
        #[arg(long, group = "carrier")]
        carrier_mhz: Option<f64>,
        /// Look for a carrier from 1930 to 1995 MHz, then from 2110 to 2200 MHz.
        #[arg(long, group = "carrier")]
        scan: bool,
        /// Serial port or serial number of the transmit board. The board with the lowest serial
        /// number when both are omitted.
        #[arg(long)]
        tx_port: Option<String>,
        /// Serial port or serial number of the receive board. The other board when omitted.
        #[arg(long)]
        rx_port: Option<String>,
        /// Crystal error to begin with. The stored one when omitted.
        #[arg(long, allow_negative_numbers = true)]
        rate_error_ppb: Option<f64>,
    },
}

const RASTER_PER_MHZ: f64 = 10.0;
const RASTER_HZ: f64 = 100_000.0;

fn main() -> Result<(), Error> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    match Args::parse().command {
        Command::List => list(),
        Command::SpeedTest { ports, seconds } => speed_test(&ports, Duration::from_secs(seconds)),
        Command::Crystal {
            carrier_mhz,
            tx_port,
            rx_port,
            rate_error_ppb,
            ..
        } => {
            let carrier = match carrier_mhz.map(|mhz| mhz * RASTER_PER_MHZ) {
                None => LteCarrier::Scan,
                // Decimal MHz are not exact, and a real multiple is off by much less than this.
                Some(raster) if (raster - raster.round()).abs() < 1e-6 => {
                    LteCarrier::Center(raster.round() * RASTER_HZ)
                }
                Some(_) => {
                    return Err(Error::invalid_setting(
                        "the carrier must be a multiple of 0.1 MHz",
                    ));
                }
            };
            let mut options = RadioOptions::find(tx_port.as_deref(), rx_port.as_deref())?;
            options.rate_error_ppb = rate_error_ppb;
            crystal(&options, carrier)
        }
    }
}

fn crystal(options: &RadioOptions, carrier: LteCarrier) -> Result<(), Error> {
    let found = measure_crystal_error(options, carrier)?;
    println!("carrier: {:.1} MHz", found.carrier_hz / 1e6);
    println!(
        "rate_error_ppb: {:.0}, standard error {:.0} ppb",
        found.rate_error_ppb, found.uncertainty_ppb
    );
    Ok(())
}

fn list() -> Result<(), Error> {
    let ports = board_ports()?;
    if ports.is_empty() {
        println!("no ESP32 USB serial ports");
    }
    for (port, _) in ports {
        match Board::identify(&SerialPort::new(&port)) {
            Ok(board) => {
                let identity = board.identity();
                let crystal = identity
                    .crystal_error_ppb
                    .map_or("not measured".into(), |ppb| format!("{ppb} ppb"));
                println!(
                    "{port}: {} board {}, firmware {}, crystal error {crystal}",
                    identity.role, identity.serial, identity.firmware
                );
            }
            Err(error) => println!("{error}"),
        }
    }
    Ok(())
}

fn speed_test(ports: &[String], duration: Duration) -> Result<(), Error> {
    let connectors: Vec<_> = ports.iter().map(SerialPort::new).collect();
    for (port, connector) in ports.iter().zip(&connectors) {
        let (reports, round_trips) = measure_usb_speed(connector, duration)?;
        println!("{port}");
        for report in &reports {
            print_report(report);
        }
        let ms = |index: usize| round_trips[index].as_secs_f64() * 1e3;
        println!(
            "  request and reply: shortest {:.2} ms, median {:.2} ms, longest {:.2} ms",
            ms(0),
            ms(round_trips.len() / 2),
            ms(round_trips.len() - 1)
        );
    }
    if let [transmit, receive] = &connectors[..] {
        println!("both boards at the same time");
        for report in measure_usb_speed_together(transmit, receive, duration)? {
            print_report(&report);
        }
    }
    Ok(())
}

fn print_report(report: &SpeedReport) {
    println!(
        "  {}, {} blocks per write: {:.1} kB/s, {} of {} blocks lost, {} CRC errors, longest gap {:.2} ms",
        report.direction,
        report.blocks_per_write,
        report.bytes_per_second / 1e3,
        report.lost,
        report.blocks,
        report.crc_errors,
        report.longest_gap.as_secs_f64() * 1e3
    );
}
