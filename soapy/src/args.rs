use esp32_sdr::error::Error;
use esp32_sdr::{LteCarrier, RadioOptions};

/// Arguments that SoapySDR and applications add to select a device.
const SELECTING_KEYS: [&str; 5] = ["driver", "label", "product", "serial", "type"];

/// Device arguments. The ones that are `None` keep the defaults of [`RadioOptions`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Settings {
    pub tx_port: Option<String>,
    pub rx_port: Option<String>,
    rate_error_ppb: Option<f64>,
    lte_reference_hz: Option<f64>,
    usb_tx_limit_bytes_per_second: Option<f64>,
    usb_rx_limit_bytes_per_second: Option<f64>,
    tx_digital_gain_db: Option<f64>,
    rx_digital_gain_db: Option<f64>,
    pub(crate) tx_lo_offset_hz: Option<f64>,
}

impl Settings {
    /// An argument with an empty value counts as omitted.
    pub fn from_args(args: &[(String, String)]) -> Result<Self, Error> {
        let mut settings = Self::default();
        for (key, value) in args.iter().filter(|(_, value)| !value.is_empty()) {
            let number = match key.as_str() {
                "tx_port" => {
                    settings.tx_port = Some(value.clone());
                    continue;
                }
                "rx_port" => {
                    settings.rx_port = Some(value.clone());
                    continue;
                }
                "rate_error_ppb" => &mut settings.rate_error_ppb,
                "lte_reference_hz" => &mut settings.lte_reference_hz,
                "usb_tx_limit_bytes_per_second" => &mut settings.usb_tx_limit_bytes_per_second,
                "usb_rx_limit_bytes_per_second" => &mut settings.usb_rx_limit_bytes_per_second,
                "tx_digital_gain_db" => &mut settings.tx_digital_gain_db,
                "rx_digital_gain_db" => &mut settings.rx_digital_gain_db,
                "tx_lo_offset_hz" => &mut settings.tx_lo_offset_hz,
                key if SELECTING_KEYS.contains(&key) => continue,
                key => {
                    log::warn!("ignoring the unknown argument {key}");
                    continue;
                }
            };
            let parsed = value.parse().ok().filter(|value: &f64| value.is_finite());
            *number = Some(parsed.ok_or_else(|| {
                Error::invalid_setting(format!("{key} must be a number, not {value}"))
            })?);
        }
        Ok(settings)
    }

    pub(crate) fn options(&self) -> Result<RadioOptions, Error> {
        let mut options = RadioOptions::find(self.tx_port.as_deref(), self.rx_port.as_deref())?;
        self.apply(&mut options);
        Ok(options)
    }

    fn apply(&self, options: &mut RadioOptions) {
        options.rate_error_ppb = self.rate_error_ppb;
        options.crystal_reference = self.lte_reference_hz.map(LteCarrier::Center);
        for (value, option) in [
            (
                self.usb_tx_limit_bytes_per_second,
                &mut options.usb_tx_limit_bytes_per_second,
            ),
            (
                self.usb_rx_limit_bytes_per_second,
                &mut options.usb_rx_limit_bytes_per_second,
            ),
            (self.tx_digital_gain_db, &mut options.tx_digital_gain_db),
            (self.rx_digital_gain_db, &mut options.rx_digital_gain_db),
        ] {
            if let Some(value) = value {
                *option = value;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use esp32_sdr::SerialPort;

    use super::*;

    fn settings(args: &[(&str, &str)]) -> Result<Settings, Error> {
        let args: Vec<_> = (args.iter())
            .map(|(key, value)| (key.to_string(), value.to_string()))
            .collect();
        Settings::from_args(&args)
    }

    #[test]
    fn arguments_replace_only_their_own_defaults() {
        let settings = settings(&[
            ("driver", "esp32"),
            ("tx_port", "/dev/a"),
            ("rx_port", ""),
            ("rate_error_ppb", "-5000"),
            ("lte_reference_hz", "1962500000"),
            ("usb_tx_limit_bytes_per_second", "600000"),
            ("tx_lo_offset_hz", "-60000"),
            ("tx_digital_gain_db", "6"),
            ("name", "other"),
        ])
        .unwrap();
        assert_eq!(settings.tx_port.as_deref(), Some("/dev/a"));
        assert_eq!(settings.rx_port, None);
        assert_eq!(settings.tx_lo_offset_hz, Some(-60e3));
        let defaults = RadioOptions::new(Arc::new(SerialPort::new("a")));
        let mut options = defaults.clone();
        settings.apply(&mut options);
        assert_eq!(options.rate_error_ppb, Some(-5000.0));
        assert_eq!(
            options.crystal_reference,
            Some(LteCarrier::Center(1_962_500_000.0))
        );
        assert_eq!(options.usb_tx_limit_bytes_per_second, 600e3);
        assert_eq!(options.tx_digital_gain_db, 6.0);
        assert_eq!(
            options.usb_rx_limit_bytes_per_second,
            defaults.usb_rx_limit_bytes_per_second
        );
        assert_eq!(options.rx_digital_gain_db, defaults.rx_digital_gain_db);
    }

    #[test]
    fn values_that_are_not_numbers_are_errors() {
        for value in ["fast", "1ppb", "nan", "inf"] {
            let error = settings(&[("rate_error_ppb", value)]).unwrap_err();
            assert!(error.to_string().contains("rate_error_ppb"), "{error}");
        }
    }
}
