//! Chooses which board transmits and which one receives.

use log::{info, warn};

use crate::board::{Board, BoardRole, SerialPort, board_ports};
use crate::error::{Error, ErrorKind};

#[derive(Clone, Debug, PartialEq, Eq)]
struct Found {
    port: String,
    serial: String,
}

/// Returns the USB serial number of the transmit board of a radio that can be opened, which is empty
/// when it is unknown. Returns `None` when no radio is found, or when it is in use.
pub fn detect(tx_port: Option<&str>, rx_port: Option<&str>) -> Result<Option<String>, Error> {
    let ports = board_ports()?;
    if tx_port.is_none() && ports.is_empty() {
        return Ok(None);
    }
    match find_boards(tx_port, rx_port) {
        Ok((tx_port, _)) => {
            let transmitter = ports.into_iter().find(|(port, _)| *port == tx_port);
            Ok(Some(
                transmitter
                    .and_then(|(_, serial)| serial)
                    .unwrap_or_default(),
            ))
        }
        Err(error) => {
            warn!("{error}");
            Ok(None)
        }
    }
}

pub(crate) fn find_boards(
    tx_port: Option<&str>,
    rx_port: Option<&str>,
) -> Result<(String, Option<String>), Error> {
    let ports = board_ports()?;
    let tx_port = tx_port.map(|value| resolve(value, &ports));
    let rx_port = rx_port.map(|value| resolve(value, &ports));
    if tx_port.is_some() && tx_port == rx_port {
        return Err(Error::invalid_setting(
            "tx_port and rx_port are the same board",
        ));
    }
    if let (Some(tx), Some(rx)) = (&tx_port, &rx_port) {
        return Ok((tx.clone(), Some(rx.clone())));
    }
    let mut found = Vec::new();
    for (port, _) in ports {
        if tx_port.as_ref() == Some(&port) || rx_port.as_ref() == Some(&port) {
            continue;
        }
        match Board::identify(&SerialPort::new(&port)) {
            Ok(board) if board.identity().role == BoardRole::SpeedTest => {}
            Ok(board) => found.push(Found {
                port,
                serial: board.identity().serial.clone(),
            }),
            Err(error) => warn!("{error}"),
        }
    }
    let (tx, rx) = choose(tx_port, rx_port, found)?;
    info!(
        "{tx} transmits, {}",
        rx.as_ref().map_or_else(
            || "and no board receives".to_string(),
            |rx| format!("{rx} receives")
        )
    );
    Ok((tx, rx))
}

/// A port, which can be given as the serial number of its board.
fn resolve(value: &str, ports: &[(String, Option<String>)]) -> String {
    let with_serial = ports.iter().find(|(_, serial)| {
        serial
            .as_ref()
            .is_some_and(|serial| serial.eq_ignore_ascii_case(value))
    });
    let port = with_serial.map_or(value, |(port, _)| port);
    // Links such as /dev/serial/by-id are other names of a port in the list.
    std::fs::canonicalize(port)
        .ok()
        .and_then(|path| path.to_str().map(str::to_string))
        .unwrap_or_else(|| port.to_string())
}

fn choose(
    tx_port: Option<String>,
    rx_port: Option<String>,
    mut found: Vec<Found>,
) -> Result<(String, Option<String>), Error> {
    found.sort_by(|a, b| a.serial.cmp(&b.serial));
    let list = (found.iter())
        .map(|board| format!("{} ({})", board.serial, board.port))
        .collect::<Vec<_>>()
        .join(", ");
    let too_many = |what| {
        Err(Error::invalid_setting(format!(
            "{} boards are available: {list}. Set {what} to a serial number or a port",
            found.len()
        )))
    };
    let missing = |text| Err(Error::new(ErrorKind::Io, text));
    match (tx_port, rx_port, &found[..]) {
        (Some(tx), Some(rx), _) => Ok((tx, Some(rx))),
        (Some(tx), None, []) => Ok((tx, None)),
        (Some(tx), None, [rx]) => Ok((tx, Some(rx.port.clone()))),
        (Some(_), None, _) => too_many("rx_port"),
        (None, Some(rx), [tx]) => Ok((tx.port.clone(), Some(rx))),
        (None, Some(_), []) => {
            missing("no other board was found. RX also needs the transmit board".to_string())
        }
        (None, Some(_), _) => too_many("tx_port"),
        (None, None, [tx, rx]) => Ok((tx.port.clone(), Some(rx.port.clone()))),
        (None, None, []) => missing("no board with the esp32-sdr firmware was found".to_string()),
        (None, None, [_]) => missing(format!(
            "only one board was found: {list}. Set tx_port to use it as a transmitter without a receiver"
        )),
        (None, None, _) => too_many("tx_port and rx_port"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn board(port: &str, serial: &str) -> Found {
        Found {
            port: port.to_string(),
            serial: serial.to_string(),
        }
    }

    fn chosen(
        tx: Option<&str>,
        rx: Option<&str>,
        found: &[Found],
    ) -> Result<(String, Option<String>), String> {
        choose(
            tx.map(str::to_string),
            rx.map(str::to_string),
            found.to_vec(),
        )
        .map_err(|error| error.to_string())
    }

    fn ports(tx: &str, rx: Option<&str>) -> Result<(String, Option<String>), String> {
        Ok((tx.to_string(), rx.map(str::to_string)))
    }

    #[test]
    fn two_boards_are_chosen_by_serial_number_in_any_order() {
        let (low, high) = (board("z", "02:01"), board("a", "02:02"));
        for found in [[low.clone(), high.clone()], [high, low]] {
            assert_eq!(chosen(None, None, &found), ports("z", Some("a")));
        }
    }

    #[test]
    fn given_ports_keep_their_roles() {
        let (low, high) = (board("a", "10"), board("b", "20"));
        let one = std::slice::from_ref(&low);
        assert_eq!(chosen(Some("b"), None, one), ports("b", Some("a")));
        assert_eq!(chosen(None, Some("b"), one), ports("a", Some("b")));
        assert_eq!(chosen(Some("b"), Some("a"), &[]), ports("b", Some("a")));
        assert_eq!(chosen(Some("b"), None, &[]), ports("b", None));
        assert!(chosen(None, Some("b"), &[]).is_err());
        let error = chosen(Some("c"), None, &[low, high]).unwrap_err();
        assert!(error.contains("Set rx_port"), "{error}");
    }

    #[test]
    fn other_numbers_of_boards_have_to_be_configured() {
        let three = [board("a", "10"), board("b", "20"), board("c", "30")];
        let error = chosen(None, None, &three).unwrap_err();
        assert!(
            error.contains("10 (a), 20 (b), 30 (c)") && error.contains("tx_port and rx_port"),
            "{error}"
        );
        assert!(
            chosen(None, None, &three[..1])
                .unwrap_err()
                .contains("Set tx_port")
        );
        assert!(chosen(None, None, &[]).is_err());
    }

    #[test]
    fn a_serial_number_stands_for_its_port() {
        let ports = [
            ("p0".to_string(), Some("02:00:AB".to_string())),
            ("p1".to_string(), None),
        ];
        assert_eq!(resolve("02:00:ab", &ports), "p0");
        assert_eq!(resolve("p1", &ports), "p1");
        assert_eq!(resolve("/dev/none", &ports), "/dev/none");
    }
}
