//! Mic-E encoder for the simulated scenarios: from position, motion and status to the
//! destination callsign and the information field.
//!
//! The decoder lives in `heterodyne-decoders` and does not use this code. Here the tables of
//! the APRS 1.0.1 specification (chapter 10) are written out in full, one case at a time,
//! while the decoder does the same things with arithmetic in reverse: a misreading of the
//! specification cannot be in both in the same way.

use serde::{Deserialize, Serialize};

/// A Mic-E report to transmit.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MicEReport {
    /// Decimal degrees, positive to the north (from -90 to 90).
    pub lat: f64,
    /// Decimal degrees, positive to the east (from -180 to 180, 180 excluded).
    pub lon: f64,
    /// Speed in knots, from 0 to 799.
    #[serde(default)]
    pub speed_kt: u16,
    /// Track in degrees, from 0 (not known) to 360 (north).
    #[serde(default)]
    pub course_deg: u16,
    /// Symbol table (`/` or `\`) and code, for example `/` and `>`.
    #[serde(default = "default_table")]
    pub symbol_table: char,
    #[serde(default = "default_code")]
    pub symbol_code: char,
    /// Message: 0-6 are M0-M6 (M0 = Off Duty ... M6 = Priority), 7 is Emergency.
    #[serde(default)]
    pub message: u8,
    /// Custom message (Custom 0-6) instead of the standard one.
    #[serde(default)]
    pub custom: bool,
    /// Altitude in metres above sea level, if it is to be transmitted.
    #[serde(default)]
    pub altitude_m: Option<i32>,
    /// Text after the symbol (status, radio type), printable ASCII.
    #[serde(default)]
    pub comment: String,
    /// Old type (`'`) instead of the current one (`` ` ``).
    #[serde(default)]
    pub old_type: bool,
}

fn default_table() -> char {
    '/'
}

fn default_code() -> char {
    '>'
}

impl MicEReport {
    pub fn validate(&self) -> Result<(), String> {
        if !(-90.0..=90.0).contains(&self.lat) {
            return Err(format!("latitude {} outside -90..90", self.lat));
        }
        if !(-180.0..180.0).contains(&self.lon) {
            return Err(format!("longitude {} outside -180..180", self.lon));
        }
        if self.speed_kt > 799 {
            return Err(format!("speed {} beyond 799 knots", self.speed_kt));
        }
        if self.course_deg > 360 {
            return Err(format!("track {} beyond 360 degrees", self.course_deg));
        }
        if self.message > 7 {
            return Err(format!("message {} beyond 7", self.message));
        }
        for c in [self.symbol_table, self.symbol_code] {
            if !('!'..='~').contains(&c) {
                return Err(format!("symbol {c:?} not allowed"));
            }
        }
        if let Some(a) = self.altitude_m
            && !(-10_000..=748_000).contains(&a)
        {
            return Err(format!("altitude {a} m outside the encodable field"));
        }
        if let Some(c) = self.comment.chars().find(|c| !(' '..='~').contains(c)) {
            return Err(format!("character {c:?} not allowed in the comment"));
        }
        Ok(())
    }

    /// Destination callsign (six characters): latitude digits, message bits and
    /// the three north/south, 100° offset and west/east indicators.
    pub fn dest(&self) -> String {
        let (lat_deg, lat_min, lat_hund) = split_lat(self.lat);
        let digits = [
            lat_deg / 10,
            lat_deg % 10,
            lat_min / 10,
            lat_min % 10,
            lat_hund / 10,
            lat_hund % 10,
        ];
        // The three message bits, A B C: M0 = 111, M1 = 110 ... M6 = 001, Emergency = 000.
        let bits: [bool; 3] = match self.message {
            7 => [false; 3],
            m => {
                let v = 7 - m;
                [v & 4 != 0, v & 2 != 0, v & 1 != 0]
            }
        };
        let (_, _, offset) = lon_bytes(self.lon);
        let flags = [self.lat >= 0.0, offset, self.lon < 0.0];
        let mut dest = String::new();
        for (i, &d) in digits.iter().enumerate() {
            let c = match i {
                // Message bits: P-Y (standard) or A-J (custom) for 1, a digit for 0.
                0..=2 if bits[i] && self.custom => char::from(b'A' + d),
                0..=2 if bits[i] => char::from(b'P' + d),
                3..=5 if flags[i - 3] => char::from(b'P' + d),
                _ => char::from(b'0' + d),
            };
            dest.push(c);
        }
        dest
    }

    /// Information field: type, longitude, speed and track, symbol, altitude and comment.
    pub fn info(&self) -> Vec<u8> {
        let (d, m, _) = lon_bytes(self.lon);
        let (_, _, h) = split_lon(self.lon);
        let sp = self.speed_kt / 10;
        let dc = (self.speed_kt % 10) * 10 + self.course_deg / 100;
        let se = self.course_deg % 100;
        let mut info = vec![
            if self.old_type { b'\'' } else { b'`' },
            d + 28,
            m + 28,
            h + 28,
            (sp as u8) + 28,
            (dc as u8) + 28,
            (se as u8) + 28,
            self.symbol_code as u8,
            self.symbol_table as u8,
        ];
        if let Some(alt) = self.altitude_m {
            let v = (alt + 10_000) as u32;
            info.extend([
                (v / (91 * 91)) as u8 + 33,
                (v / 91 % 91) as u8 + 33,
                (v % 91) as u8 + 33,
                b'}',
            ]);
        }
        info.extend(self.comment.bytes());
        info
    }
}

/// Degrees, minutes and hundredths of a minute of the latitude, in absolute value.
fn split_lat(lat: f64) -> (u8, u8, u8) {
    let hundredths = (lat.abs() * 6000.0).round() as u32;
    (
        (hundredths / 6000) as u8,
        (hundredths % 6000 / 100) as u8,
        (hundredths % 100) as u8,
    )
}

/// Degrees, minutes and hundredths of a minute of the longitude, in absolute value.
fn split_lon(lon: f64) -> (u16, u8, u8) {
    let hundredths = (lon.abs() * 6000.0).round() as u32;
    (
        (hundredths / 6000) as u16,
        (hundredths % 6000 / 100) as u8,
        (hundredths % 100) as u8,
    )
}

/// Degrees and minutes bytes of the longitude (before adding 28) and 100° offset indicator,
/// case by case as in the table of the specification.
fn lon_bytes(lon: f64) -> (u8, u8, bool) {
    let (deg, min, _) = split_lon(lon);
    let (d, offset) = match deg {
        0..=9 => (deg + 90, true),
        10..=99 => (deg, false),
        100..=109 => (deg - 20, true),
        _ => (deg - 100, true),
    };
    let m = if min < 10 { min + 60 } else { min };
    (d as u8, m, offset)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn report(lat: f64, lon: f64) -> MicEReport {
        MicEReport {
            lat,
            lon,
            speed_kt: 0,
            course_deg: 0,
            symbol_table: '/',
            symbol_code: '>',
            message: 0,
            custom: false,
            altitude_m: None,
            comment: String::new(),
            old_type: false,
        }
    }

    /// Dire Wolf example (`WB2OSZ>TRSW1R:` `` `c0ol!O[/>=`` ): 42°37.12'N 71°20.83'W, track
    /// 151°, stopped, message M0. Dire Wolf writes speed and track with the +800 and +400
    /// carry; here they are written reduced, so only the three speed and track bytes change.
    #[test]
    fn reproduces_the_direwolf_example() {
        let r = MicEReport {
            course_deg: 151,
            symbol_table: '/',
            symbol_code: '[',
            comment: ">=".into(),
            ..report(42.0 + 37.12 / 60.0, -(71.0 + 20.83 / 60.0))
        };
        assert_eq!(r.dest(), "TRSW1R");
        let info = r.info();
        assert_eq!(&info[..4], b"`c0o");
        assert_eq!(&info[4..7], &[28, 29, 79]);
        assert_eq!(&info[7..], b"[/>=");
    }

    #[test]
    fn longitude_bytes_follow_the_specification_table() {
        // (degrees, minutes) -> (degrees byte without 28, offset, minutes byte without 28)
        for (lon, d, offset, m) in [
            (5.0 + 3.0 / 60.0, 95, true, 63),
            (45.0 + 30.0 / 60.0, 45, false, 30),
            (105.0 + 12.0 / 60.0, 85, true, 12),
            (151.0 + 59.0 / 60.0, 51, true, 59),
        ] {
            let (db, mb, off) = lon_bytes(lon);
            assert_eq!((db, off, mb), (d, offset, m), "{lon}");
        }
    }

    #[test]
    fn message_bits_and_hemispheres_land_in_the_destination() {
        // South and east, no offset: digits 4-6 stay digits. Latitude 12°00.00'.
        let mut r = report(-12.0, 45.0);
        // Standard M0 = 111: the first three digits (1, 2, 0) become P-Y.
        assert_eq!(r.dest(), "QRP000");
        r.message = 1; // 110
        assert_eq!(r.dest(), "QR0000");
        r.message = 7; // Emergency = 000
        assert_eq!(r.dest(), "120000");
        r.message = 0;
        r.custom = true; // custom: A-J
        assert_eq!(r.dest(), "BCA000");
        // North, west and 100° offset: digits 4-6 become P-Y.
        let r = report(12.0, -105.0);
        assert_eq!(&r.dest()[3..], "PPP");
    }

    #[test]
    fn altitude_is_three_base91_digits_and_a_brace() {
        let r = MicEReport {
            altitude_m: Some(61),
            ..report(10.0, 10.0)
        };
        // 61 + 10000 = 10061: 10061 / 8281 = 1 remainder 1780; 1780 / 91 = 19 remainder 51.
        let info = r.info();
        assert_eq!(&info[9..13], &[34, 52, 84, b'}']);
    }

    #[test]
    fn rejects_values_that_cannot_be_encoded() {
        assert!(report(91.0, 0.0).validate().is_err());
        assert!(report(0.0, 180.0).validate().is_err());
        assert!(
            MicEReport {
                speed_kt: 800,
                ..report(0.0, 0.0)
            }
            .validate()
            .is_err()
        );
        assert!(report(45.0, 9.0).validate().is_ok());
    }
}
