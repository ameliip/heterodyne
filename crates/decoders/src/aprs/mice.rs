//! Mic-E: position and motion compressed into the destination callsign and the information
//! field (APRS 1.0.1, chapter 10).
//!
//! The destination carries the six latitude digits, the three message bits and the
//! north/south indicators, the 100° longitude offset and west/east. The information field
//! carries longitude, speed, track and symbol, in bytes shifted by 28.

use std::fmt;

use super::info::{Content, Position, lossy};

/// Three-bit message of the destination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MicEStatus {
    /// M0-M6: Off Duty, En Route, In Service, Returning, Committed, Special, Priority.
    Standard(u8),
    /// Custom 0-6.
    Custom(u8),
    Emergency,
    /// Bits of mixed type (standard and custom mixed).
    Unknown,
}

impl fmt::Display for MicEStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        const STANDARD: [&str; 7] = [
            "Off Duty",
            "En Route",
            "In Service",
            "Returning",
            "Committed",
            "Special",
            "Priority",
        ];
        match self {
            MicEStatus::Standard(n) => f.write_str(STANDARD[usize::from(*n).min(6)]),
            MicEStatus::Custom(n) => write!(f, "Custom {n}"),
            MicEStatus::Emergency => f.write_str("EMERGENCY"),
            MicEStatus::Unknown => f.write_str("message ?"),
        }
    }
}

/// A destination character: digit, message bit and whether the bit is "custom".
fn dest_char(c: u8) -> Option<(u8, bool, bool)> {
    match c {
        b'0'..=b'9' => Some((c - b'0', false, false)),
        b'A'..=b'J' => Some((c - b'A', true, true)),
        b'K' => Some((0, true, true)),
        b'L' => Some((0, false, false)),
        b'P'..=b'Y' => Some((c - b'P', true, false)),
        b'Z' => Some((0, true, false)),
        _ => None,
    }
}

/// Parses a Mic-E packet; `dest` is the destination callsign without SSID.
pub(super) fn parse(dest: &str, info: &[u8]) -> Option<Content> {
    let dest = dest.as_bytes();
    if dest.len() != 6 {
        return None;
    }
    let mut digits = [0u8; 6];
    let mut set = [false; 6];
    let mut custom = [false; 6];
    for (i, &c) in dest.iter().enumerate() {
        (digits[i], set[i], custom[i]) = dest_char(c)?;
    }
    // The north, offset and west indicators are P-Z (1) or a digit and `L` (0): the letters
    // A-K count only as message bits, in the first three positions.
    if custom[3..].iter().any(|&c| c) {
        return None;
    }

    let deg = digits[0] * 10 + digits[1];
    let min = digits[2] * 10 + digits[3];
    let hundredths = digits[4] * 10 + digits[5];
    if deg > 90 || min >= 60 {
        return None;
    }
    let mut lat = f64::from(deg) + (f64::from(min) + f64::from(hundredths) / 100.0) / 60.0;
    if !set[3] {
        lat = -lat;
    }

    // Bytes from 28 to 127: 0-99 after removing 28.
    let at = |i: usize| info.get(i)?.checked_sub(28).map(u16::from);
    let mut lon_deg = at(1)?;
    // The degrees byte ranges from 38 to 127 (10-99 after removing 28): below that, with or
    // without the offset, it is not a valid longitude (as in Dire Wolf).
    if lon_deg < 10 {
        return None;
    }
    if set[4] {
        lon_deg += 100;
    }
    if (180..=189).contains(&lon_deg) {
        lon_deg -= 80;
    } else if lon_deg >= 190 {
        lon_deg -= 190;
    }
    let mut lon_min = at(2)?;
    if lon_min >= 60 {
        lon_min -= 60;
    }
    let lon_hundredths = at(3)?;
    if lon_deg > 179 || lon_min >= 60 || lon_hundredths >= 100 {
        return None;
    }
    let mut lon =
        f64::from(lon_deg) + (f64::from(lon_min) + f64::from(lon_hundredths) / 100.0) / 60.0;
    if set[5] {
        lon = -lon;
    }

    let (sp, dc, se) = (at(4)?, at(5)?, at(6)?);
    let mut speed = sp * 10 + dc / 10;
    if speed >= 800 {
        speed -= 800;
    }
    let mut course = dc % 10 * 100 + se;
    if course >= 400 {
        course -= 400;
    }

    let code = char::from(*info.get(7)?);
    let table = char::from(*info.get(8)?);
    let mut comment = info[9..].to_vec();
    let mut altitude_ft = None;
    // Altitude: three base-91 digits and a brace, in metres starting 10 km below sea level. It
    // is at the head of the comment, or right after the first character of the radio code (`>`,
    // `]`, `` ` ``, `'`), as in Dire Wolf: a brace further on is free text.
    let start = usize::from(matches!(comment.first(), Some(b'>' | b']' | b'`' | b'\'')));
    let end = start + 3;
    if comment.get(end) == Some(&b'}')
        && comment[start..end]
            .iter()
            .all(|c| (b'!'..=b'{').contains(c))
    {
        let metres = comment[start..end]
            .iter()
            .fold(0i32, |acc, &c| acc * 91 + i32::from(c - b'!'))
            - 10_000;
        altitude_ft = Some((f64::from(metres) * 3.280_84).round() as i32);
        comment.drain(start..=end);
    }
    Some(Content::MicE {
        position: Position {
            lat,
            lon,
            symbol: (table, code),
            // Track 0: not known.
            course_deg: (1..=360).contains(&course).then_some(course),
            speed_kt: Some(f64::from(speed)),
            altitude_ft,
            compressed: false,
            comment: lossy(&comment),
        },
        status: status(&set, &custom),
    })
}

/// The three bits A, B, C are the first three digits of the destination: 111 is M0, 001 is M6,
/// 000 is Emergency.
fn status(set: &[bool; 6], custom: &[bool; 6]) -> MicEStatus {
    let bits = &set[..3];
    if !bits.iter().any(|&b| b) {
        return MicEStatus::Emergency;
    }
    let is_custom = (0..3)
        .filter(|&i| set[i])
        .map(|i| custom[i])
        .collect::<Vec<_>>();
    if is_custom.iter().any(|&c| c) && is_custom.iter().any(|&c| !c) {
        return MicEStatus::Unknown;
    }
    let value = bits.iter().fold(0u8, |acc, &b| acc << 1 | u8::from(b));
    let index = 7 - value;
    if is_custom[0] {
        MicEStatus::Custom(index)
    } else {
        MicEStatus::Standard(index)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aprs::parse_aprs;

    fn mic_e(dest: &str, info: &[u8]) -> (Position, MicEStatus) {
        match parse_aprs(dest, info) {
            Content::MicE { position, status } => (position, status),
            other => panic!("not Mic-E: {other:?}"),
        }
    }

    /// Dire Wolf example (`decode_aprs.c`, logged from a TH-D72A):
    /// `WB2OSZ>TRSW1R:` `` `c0ol!O[/>=<0x0d> ``, which Dire Wolf reads as N 42 37.1200,
    /// W 071 20.8300, 0 mph, track 151. Speed and track are written with the +800 and +400
    /// carry.
    #[test]
    fn direwolf_example() {
        let info = b"`c0ol!O[/>=\r";
        let (p, status) = mic_e("TRSW1R", info);
        assert!((p.lat - (42.0 + 37.12 / 60.0)).abs() < 1e-9, "{}", p.lat);
        assert!((p.lon + (71.0 + 20.83 / 60.0)).abs() < 1e-9, "{}", p.lon);
        assert_eq!(p.speed_kt, Some(0.0));
        assert_eq!(p.course_deg, Some(151));
        assert_eq!(p.symbol, ('/', '['));
        assert_eq!(p.comment, ">=");
        // T, R, S are P-Y: bits 111, that is M0.
        assert_eq!(status, MicEStatus::Standard(0));
        let text = parse_aprs("TRSW1R", info).summary();
        assert!(text.starts_with("MIC-E  42.61867, -71.34717  /["), "{text}");
        assert!(text.contains("151°") && text.contains("0 kt") && text.contains("Off Duty"));
    }

    #[test]
    fn comment_and_altitude() {
        // Altitude 61 m (200 ft) as three base-91 digits and a brace, then a comment.
        let (p, _) = mic_e("TRSW1R", b"`c0ol!O[/\"4T}Test ");
        assert_eq!(p.altitude_ft, Some(200));
        assert_eq!(p.comment, "Test");
        // After the code of a Kenwood radio (`]` at the head), as in Dire Wolf.
        let (p, _) = mic_e("TRSW1R", b"`c0ol!O[/]\"4T}=");
        assert_eq!(p.altitude_ft, Some(200));
        assert_eq!(p.comment, "]=");
        // A brace in the middle of the text is not an altitude.
        let (p, _) = mic_e("TRSW1R", b"`c0ol!O[/Ciao abc}x");
        assert_eq!(p.altitude_ft, None);
        assert_eq!(p.comment, "Ciao abc}x");
        let (p, _) = mic_e("TRSW1R", b"`c0ol!O[/solo testo");
        assert_eq!(p.altitude_ft, None);
        assert_eq!(p.comment, "solo testo");
    }

    #[test]
    fn old_type_and_legacy_bytes_are_accepted() {
        for t in [b'\'', 0x1c, 0x1d] {
            let mut info = b"`c0ol!O[/".to_vec();
            info[0] = t;
            assert!(matches!(parse_aprs("TRSW1R", &info), Content::MicE { .. }));
        }
    }

    #[test]
    fn messages_and_hemispheres() {
        // Emergency (plain digits), south and east, no offset: 12°00.00'S, 045°30.00'E.
        // Degrees 45 -> byte 73, minutes 30 -> 58, hundredths 0 -> 28; stopped, symbol `>` `/`.
        let info = [b'`', 45 + 28, 30 + 28, 28, 28, 28, 28, b'>', b'/'];
        let (p, status) = mic_e("120000", &info);
        assert!((p.lat + 12.0).abs() < 1e-9 && (p.lon - 45.5).abs() < 1e-9);
        assert_eq!(status, MicEStatus::Emergency);
        assert_eq!(p.speed_kt, Some(0.0));
        assert_eq!(p.course_deg, None);
        // Standard M0 (PPP...) and custom (ABC...): same bit, different type.
        assert_eq!(mic_e("PPP000", &info).1, MicEStatus::Standard(0));
        assert_eq!(mic_e("ABC000", &info).1, MicEStatus::Custom(0));
        // Standard and custom mixed.
        assert_eq!(mic_e("PBC000", &info).1, MicEStatus::Unknown);
        // Only C: 001 -> M6 / Custom 6.
        assert_eq!(mic_e("00P000", &info).1, MicEStatus::Standard(6));
    }

    #[test]
    fn longitude_ranges_from_the_specification() {
        // (degrees, minutes) of lon, degrees byte (already with 28) and offset in character 5.
        // Degrees 5 -> 95+28, 105 -> 85+28, 151 -> 51+28, with the offset except for 10-99.
        for (deg, byte, offset) in [
            (5u16, 95u8, true),
            (45, 45, false),
            (105, 85, true),
            (151, 51, true),
        ] {
            let info = [
                b'`',
                byte + 28,
                63 + 28 - 60 + 60,
                28,
                28,
                28,
                28,
                b'>',
                b'/',
            ];
            let dest = if offset { "0000P0" } else { "000000" };
            // minutes byte: 3 -> 63 (with +60), therefore +28.
            let (p, _) = mic_e(dest, &info);
            assert!(
                (p.lon - (f64::from(deg) + 3.0 / 60.0)).abs() < 1e-9,
                "{deg}: {}",
                p.lon
            );
        }
    }

    #[test]
    fn garbage_is_not_mic_e() {
        let ok = b"`c0ol!O[/";
        let other =
            |dest: &str, info: &[u8]| matches!(parse_aprs(dest, info), Content::Other { .. });
        assert!(!other("TRSW1R", ok));
        // Destination not Mic-E, too short; short information; bytes below 28.
        assert!(other("APRS  ", ok));
        assert!(other("TRS", ok));
        assert!(other("TRSW1R", b"`c0ol"));
        assert!(other("TRSW1R", b"`\x1b0ol!O[/"));
        // North indicator with an A-K letter.
        assert!(other("TRSB1R", ok));
        // Degrees byte below 38, without and with the 100° offset.
        let low = [b'`', 5 + 28, 28, 28, 28, 28, 28, b'>', b'/'];
        assert!(other("TRSW1R", &low));
        assert!(other("TRSWPR", &low));
    }
}
