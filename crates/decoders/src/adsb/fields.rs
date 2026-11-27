//! Common fields: altitude, transponder code (squawk), callsign.

/// Callsign characters, in the order of the 6-bit codes (`#` = unused).
const CALLSIGN_CHARS: &[u8; 64] =
    b"#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";

/// Bit `i` (from 0, from the most significant) of a field of `len` bits.
fn bit(field: u32, len: u32, i: u32) -> u32 {
    field >> (len - 1 - i) & 1
}

/// Mode A code (squawk) from an ID13 field (C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4), as a
/// number with the four octal digits A, B, C, D: printed with `{:04o}`.
pub fn squawk(id13: u32) -> u16 {
    let b = |i| bit(id13, 13, i);
    let a = b(5) << 2 | b(3) << 1 | b(1);
    let bb = b(11) << 2 | b(9) << 1 | b(7);
    let c = b(4) << 2 | b(2) << 1 | b(0);
    let d = b(12) << 2 | b(10) << 1 | b(8);
    (a << 9 | bb << 6 | c << 3 | d) as u16
}

/// Altitude in feet from an AC13 field (C1 A1 C2 A2 C4 A4 M B1 Q B2 D2 B4 D4). `None` if it is
/// absent, in metres (rare) or an invalid Gillham code.
pub fn altitude_ac13(ac13: u32) -> Option<i32> {
    if ac13 == 0 || bit(ac13, 13, 6) == 1 {
        return None;
    }
    if bit(ac13, 13, 8) == 1 {
        // 25-foot steps: the remaining 11 bits, with M and Q removed.
        let n = (ac13 & 0x1F80) >> 2 | (ac13 & 0x20) >> 1 | ac13 & 0xF;
        return Some(n as i32 * 25 - 1000);
    }
    gillham(squawk(ac13))
}

/// Altitude in feet from an AC12 field (the one of position messages: like AC13 without M).
pub fn altitude_ac12(ac12: u32) -> Option<i32> {
    // M = 0 is reinserted between the sixth and the seventh bit.
    altitude_ac13((ac12 & 0xFC0) << 1 | ac12 & 0x3F)
}

/// Gillham altitude (100-foot steps) from a Mode A code with the octal digits A, B, C, D.
/// Cumulative XOR procedure (as in dump1090), independent of the Gray-to-binary
/// conversion of the specification.
fn gillham(code: u16) -> Option<i32> {
    let code = u32::from(code);
    let (a, b, c, d) = (code >> 9 & 7, code >> 6 & 7, code >> 3 & 7, code & 7);
    // D1 is not used for altitude; the C digits cannot all be zero.
    if d & 1 != 0 || c == 0 {
        return None;
    }
    let mut hundreds = 0u32;
    for (on, x) in [(c & 1, 7), (c & 2, 3), (c & 4, 1)] {
        if on != 0 {
            hundreds ^= x;
        }
    }
    if hundreds & 5 == 5 {
        hundreds ^= 2;
    }
    if hundreds > 5 {
        return None;
    }
    let mut fivehundreds = 0u32;
    for (on, x) in [
        (d & 2, 0xFF),
        (d & 4, 0x7F),
        (a & 1, 0x3F),
        (a & 2, 0x1F),
        (a & 4, 0x0F),
        (b & 1, 0x07),
        (b & 2, 0x03),
        (b & 4, 0x01),
    ] {
        if on != 0 {
            fivehundreds ^= x;
        }
    }
    if fivehundreds & 1 == 1 {
        hundreds = 6 - hundreds;
    }
    Some((fivehundreds as i32 * 5 + hundreds as i32 - 13) * 100)
}

/// Callsign from 8 six-bit characters (48 bits), trailing spaces removed.
pub fn callsign(bits48: u64) -> String {
    (0..8)
        .map(|i| CALLSIGN_CHARS[(bits48 >> (42 - 6 * i) & 0x3F) as usize] as char)
        .collect::<String>()
        .trim_end()
        .to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_squawk_and_linear_altitude() {
        // DF5 28001A1BB18AA4: squawk 3615 (pyModeS).
        assert_eq!(format!("{:04o}", squawk(0x1A1B)), "3615");
        // DF20 A0001838...: altitude 38000 feet (pyModeS).
        assert_eq!(altitude_ac13(0x1838), Some(38000));
        // AC12 of position message 8D40621D58C382...: 38000 feet.
        assert_eq!(altitude_ac12(0xC38), Some(38000));
        assert_eq!(altitude_ac13(0), None);
    }

    #[test]
    fn decodes_gillham_codes_like_pymodes() {
        // Pairs (AC13, altitude) computed with pyModeS 3.7 (`_altcode.altcode_to_altitude`).
        for (ac, ft) in GILLHAM {
            assert_eq!(altitude_ac13(*ac), Some(*ft), "AC13 {ac:#06x}");
        }
        for ac in GILLHAM_INVALID {
            assert_eq!(altitude_ac13(*ac), None, "AC13 {ac:#06x}");
        }
    }

    /// Generated with pyModeS 3.7.
    const GILLHAM: &[(u32, i32)] = &[
        (0x0180, 6700),
        (0x1cab, 36100),
        (0x0ba3, 41800),
        (0x0782, 7600),
        (0x010f, 63800),
        (0x0c83, 38000),
        (0x1a22, 18200),
        (0x1809, 32300),
        (0x0128, 800),
        (0x0e82, 22000),
        (0x060e, 112000),
        (0x0929, 32800),
        (0x1487, 70100),
        (0x0e84, 103000),
        (0x1a83, 39300),
        (0x0189, 56700),
        (0x1aa1, 42300),
        (0x040e, 125500),
        (0x1624, 114400),
        (0x0309, 48700),
        (0x0d8c, 100900),
        (0x1eac, 105100),
        (0x0784, 118600),
        (0x1c25, 91100),
        (0x1ca3, 35400),
        (0x0407, 63500),
        (0x0122, 1800),
        (0x0708, 12900),
        (0x052e, 123900),
        (0x1e05, 79100),
        (0x1282, 7300),
        (0x1201, 47200),
        (0x01ae, 121700),
        (0x0ca5, 90500),
        (0x09aa, 25700),
        (0x1a21, 43200),
        (0x0d80, 22900),
        (0x0484, 119000),
        (0x040a, 0),
        (0x1a02, 15300),
        (0x122e, 113300),
        (0x1c0e, 96100),
        (0x1687, 71400),
        (0x1eaa, 20100),
        (0x06a8, 9000),
        (0x052c, 124600),
        (0x092b, 33700),
        (0x0c20, 27000),
        (0x162c, 113100),
        (0x04a8, 4500),
        (0x1484, 119100),
        (0x0b80, 22700),
        (0x1cae, 100100),
        (0x1422, 2100),
        (0x0324, 114700),
        (0x0fa0, 18900),
        (0x0d29, 32900),
        (0x0723, 49900),
        (0x100f, 64200),
        (0x03ad, 72800),
        (0x0100, -1200),
        (0x0104, 126700),
    ];

    const GILLHAM_INVALID: &[u32] = &[
        0x1baa, 0x1909, 0x08a6, 0x118b, 0x0a0f, 0x1f00, 0x1982, 0x1b80, 0x08a2, 0x1f23, 0x0007,
        0x1f2d, 0x118f, 0x1f29, 0x0089, 0x1b06, 0x192d, 0x1322, 0x0a86, 0x0804,
    ];

    #[test]
    fn decodes_the_callsign() {
        // 8D4840D6202CC371C32CE0576098: KLM1023 (pyModeS).
        assert_eq!(callsign(0x2CC371C32CE0), "KLM1023");
    }
}
