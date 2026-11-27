//! Conversions between linear quantities and decibels, and parsing of written frequencies.
//!
//! dBFS convention: a complex phasor of amplitude 1.0 has power 1.0 = 0 dBFS.

/// Linear power -> dB.
pub fn power_to_db(power: f64) -> f64 {
    10.0 * power.max(f64::MIN_POSITIVE).log10()
}

/// dB -> linear power.
pub fn db_to_power(db: f64) -> f64 {
    10f64.powf(db / 10.0)
}

/// dB -> linear amplitude.
pub fn db_to_amplitude(db: f64) -> f64 {
    10f64.powf(db / 20.0)
}

/// Parses a frequency with optional k, M or G suffix: `145.425M`, `12.5k`, `433920000`.
pub fn parse_hz(text: &str) -> Option<f64> {
    let t = text.trim();
    let (number, scale) = match t.chars().last()? {
        'k' | 'K' => (&t[..t.len() - 1], 1e3),
        'M' => (&t[..t.len() - 1], 1e6),
        'G' => (&t[..t.len() - 1], 1e9),
        _ => (t, 1.0),
    };
    let value: f64 = number.parse().ok()?;
    value.is_finite().then_some(value * scale)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_frequencies_with_suffix() {
        assert_eq!(parse_hz("145.425M"), Some(145_425_000.0));
        assert_eq!(parse_hz(" 12.5k "), Some(12_500.0));
        assert_eq!(parse_hz("433920000"), Some(433_920_000.0));
        assert_eq!(parse_hz("1.2G"), Some(1.2e9));
        assert_eq!(parse_hz("abc"), None);
        assert_eq!(parse_hz(""), None);
        assert_eq!(parse_hz("M"), None);
    }

    #[test]
    fn roundtrip() {
        assert!((power_to_db(db_to_power(-37.5)) + 37.5).abs() < 1e-9);
        assert!((db_to_amplitude(-20.0) - 0.1).abs() < 1e-12);
        assert!((db_to_power(-20.0) - 0.01).abs() < 1e-12);
    }
}
