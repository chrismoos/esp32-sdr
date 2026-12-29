use crate::error::Error;

pub(crate) fn positive_hz(value: f64, name: &str) -> Result<f64, Error> {
    if !value.is_finite() || value <= 0.0 {
        return Err(Error::invalid_setting(format!(
            "{name} must be finite and positive, got {value}"
        )));
    }
    Ok(value)
}

pub(crate) fn finite(value: f64, name: &str) -> Result<f64, Error> {
    if !value.is_finite() {
        return Err(Error::invalid_setting(format!(
            "{name} must be finite, got {value}"
        )));
    }
    Ok(value)
}
