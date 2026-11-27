//! Mode S reply formats (DF) and ADS-B message content.

use std::fmt;

use super::cpr::Cpr;
use super::crc::{single_bit_error, syndrome};
use super::fields::{altitude_ac12, altitude_ac13, callsign, squawk};

/// How the parity of a message was verified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parity {
    /// Pure, intact parity (DF11, DF17, DF18).
    Crc,
    /// Parity corrected by flipping one bit (DF17 and DF18 only).
    Corrected(usize),
    /// Parity overlaid on the address of an aircraft already seen (DF0, 4, 5, 16, 20, 21).
    Address,
}

/// A Mode S message with verified parity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    /// Bits from the most significant; for a short message the first 7 bytes count.
    pub bytes: [u8; 14],
    /// 56 or 112.
    pub bits: usize,
    pub df: u8,
    /// 24-bit ICAO address.
    pub icao: u32,
    pub parity: Parity,
}

/// Length in bits of the given format, for those we know how to verify.
pub fn frame_bits(df: u8) -> Option<usize> {
    match df {
        0 | 4 | 5 | 11 => Some(56),
        16 | 17 | 18 | 20 | 21 => Some(112),
        _ => None,
    }
}

impl Frame {
    /// Verifies the parity of 112 raw bits. `known` says whether an address belongs to an
    /// aircraft already seen with a pure-parity message: needed for the formats where the
    /// parity is overlaid on the address, which on their own cannot be told apart from noise.
    pub fn check(raw: &[u8; 14], known: impl Fn(u32) -> bool) -> Option<Frame> {
        let df = raw[0] >> 3;
        let bits = frame_bits(df)?;
        let mut bytes = [0u8; 14];
        bytes[..bits / 8].copy_from_slice(&raw[..bits / 8]);
        let syn = syndrome(&bytes, bits);
        let parity = match df {
            17 | 18 => {
                if syn == 0 {
                    Parity::Crc
                } else {
                    // The first 5 bits (the format) are not corrected: it would change the format.
                    let bit = single_bit_error(syn, bits).filter(|b| *b >= 5)?;
                    bytes[bit / 8] ^= 0x80 >> (bit % 8);
                    Parity::Corrected(bit)
                }
            }
            // The parity may carry the interrogator identifier in the low 7 bits.
            11 if syn & 0xFF_FF80 == 0 => Parity::Crc,
            11 => return None,
            _ => {
                if !known(syn) {
                    return None;
                }
                Parity::Address
            }
        };
        let icao = match df {
            11 | 17 | 18 => {
                u32::from(bytes[1]) << 16 | u32::from(bytes[2]) << 8 | u32::from(bytes[3])
            }
            _ => syn,
        };
        Some(Frame {
            bytes,
            bits,
            df,
            icao,
            parity,
        })
    }

    /// Bits from `from` (counting from 0) for `len` bits, as an integer.
    pub fn field(&self, from: usize, len: usize) -> u64 {
        (from..from + len).fold(0u64, |acc, i| {
            acc << 1 | u64::from(self.bytes[i / 8] >> (7 - i % 8) & 1)
        })
    }

    pub fn hex(&self) -> String {
        self.bytes[..self.bits / 8]
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect()
    }

    /// The 56-bit ME field of an extended message (DF17, DF18).
    fn me(&self, from: usize, len: usize) -> u64 {
        self.field(32 + from, len)
    }

    /// Interprets the content.
    pub fn content(&self) -> Content {
        match self.df {
            11 => Content::AllCall {
                capability: self.field(5, 3) as u8,
            },
            0 | 4 | 16 | 20 => Content::Altitude {
                altitude_ft: altitude_ac13(self.field(19, 13) as u32),
            },
            5 | 21 => Content::Squawk {
                squawk: squawk(self.field(19, 13) as u32),
            },
            17 | 18 => self.extended(),
            _ => Content::Other { typecode: 0 },
        }
    }

    fn extended(&self) -> Content {
        let tc = self.me(0, 5) as u8;
        match tc {
            1..=4 => Content::Identification {
                category: (tc, self.me(5, 3) as u8),
                callsign: callsign(self.me(8, 48)),
            },
            5..=8 => Content::SurfacePosition {
                cpr: self.cpr(),
                track_deg: (self.me(12, 1) == 1).then(|| self.me(13, 7) as f64 * 360.0 / 128.0),
            },
            9..=18 | 20..=22 => {
                let alt = self.me(8, 12) as u32;
                Content::AirbornePosition {
                    altitude_ft: if tc >= 20 {
                        // GNSS altitude in metres, without encoding.
                        (alt != 0).then(|| (f64::from(alt) / 0.3048).round() as i32)
                    } else {
                        altitude_ac12(alt)
                    },
                    gnss: tc >= 20,
                    cpr: self.cpr(),
                }
            }
            19 => self.velocity(),
            28 if self.me(5, 3) == 1 => Content::Status {
                emergency: self.me(8, 3) as u8,
                squawk: squawk(self.me(11, 13) as u32),
            },
            _ => Content::Other { typecode: tc },
        }
    }

    fn cpr(&self) -> Cpr {
        Cpr {
            odd: self.me(21, 1) == 1,
            lat: self.me(22, 17) as u32,
            lon: self.me(39, 17) as u32,
        }
    }

    fn velocity(&self) -> Content {
        let subtype = self.me(5, 3) as u8;
        let vr_raw = self.me(37, 9) as i32;
        let vertical_rate_fpm = (vr_raw != 0).then(|| {
            let v = (vr_raw - 1) * 64;
            if self.me(36, 1) == 1 { -v } else { v }
        });
        let speed = match subtype {
            1 | 2 => {
                let factor = if subtype == 2 { 4.0 } else { 1.0 };
                let ew = self.me(14, 10) as f64;
                let ns = self.me(25, 10) as f64;
                if ew == 0.0 || ns == 0.0 {
                    None
                } else {
                    let vx = (ew - 1.0) * factor * if self.me(13, 1) == 1 { -1.0 } else { 1.0 };
                    let vy = (ns - 1.0) * factor * if self.me(24, 1) == 1 { -1.0 } else { 1.0 };
                    let track = vx.atan2(vy).to_degrees().rem_euclid(360.0);
                    Some(Speed::Ground {
                        knots: vx.hypot(vy),
                        track_deg: track,
                    })
                }
            }
            3 | 4 => {
                let factor = if subtype == 4 { 4.0 } else { 1.0 };
                let raw = self.me(25, 10) as f64;
                (raw != 0.0).then(|| Speed::Air {
                    knots: (raw - 1.0) * factor,
                    true_airspeed: self.me(24, 1) == 1,
                    heading_deg: (self.me(13, 1) == 1)
                        .then(|| self.me(14, 10) as f64 * 360.0 / 1024.0),
                })
            }
            _ => None,
        };
        Content::Velocity {
            speed,
            vertical_rate_fpm,
        }
    }
}

/// Speed of a type 19 message.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Speed {
    /// Ground speed in knots and true track.
    Ground { knots: f64, track_deg: f64 },
    /// Airspeed in knots (true or indicated) and magnetic heading, if available.
    Air {
        knots: f64,
        true_airspeed: bool,
        heading_deg: Option<f64>,
    },
}

/// Content of a message.
#[derive(Debug, Clone, PartialEq)]
pub enum Content {
    /// DF11: all-call reply, with the transponder capability.
    AllCall { capability: u8 },
    /// DF0, 4, 16, 20: barometric altitude.
    Altitude { altitude_ft: Option<i32> },
    /// DF5, 21: transponder code.
    Squawk { squawk: u16 },
    /// Type 1-4: callsign and category (type, category).
    Identification {
        category: (u8, u8),
        callsign: String,
    },
    /// Type 9-18 (barometric altitude) and 20-22 (GNSS altitude).
    AirbornePosition {
        altitude_ft: Option<i32>,
        gnss: bool,
        cpr: Cpr,
    },
    /// Type 5-8: on the ground. The position needs a reference within 45 nautical miles: not
    /// decoded.
    SurfacePosition { cpr: Cpr, track_deg: Option<f64> },
    /// Type 19.
    Velocity {
        speed: Option<Speed>,
        vertical_rate_fpm: Option<i32>,
    },
    /// Type 28, subtype 1: emergency state and transponder code.
    Status { emergency: u8, squawk: u16 },
    /// Extended message of a type not interpreted (0 for non-extended formats).
    Other { typecode: u8 },
}

impl fmt::Display for Content {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let alt = |a: &Option<i32>| a.map_or("alt ?".to_string(), |a| format!("{a} ft"));
        match self {
            Content::AllCall { capability } => write!(f, "ALL-CALL  CA {capability}"),
            Content::Altitude { altitude_ft } => write!(f, "ALT  {}", alt(altitude_ft)),
            Content::Squawk { squawk } => write!(f, "SQUAWK  {squawk:04o}"),
            Content::Identification { callsign, .. } => write!(f, "IDENT  {callsign}"),
            Content::AirbornePosition {
                altitude_ft,
                gnss,
                cpr,
            } => write!(
                f,
                "POS  {}{}  CPR {}",
                alt(altitude_ft),
                if *gnss { " GNSS" } else { "" },
                if cpr.odd { "odd" } else { "even" }
            ),
            Content::SurfacePosition { track_deg, .. } => match track_deg {
                Some(t) => write!(f, "GND  track {t:.0}°"),
                None => write!(f, "GND"),
            },
            Content::Velocity {
                speed,
                vertical_rate_fpm,
            } => {
                match speed {
                    Some(Speed::Ground { knots, track_deg }) => {
                        write!(f, "VEL  {knots:.0} kt  track {track_deg:.1}°")?
                    }
                    Some(Speed::Air {
                        knots,
                        true_airspeed,
                        heading_deg,
                    }) => {
                        write!(
                            f,
                            "VEL  {knots:.0} kt {}",
                            if *true_airspeed { "TAS" } else { "IAS" }
                        )?;
                        if let Some(h) = heading_deg {
                            write!(f, "  hdg {h:.1}°")?;
                        }
                    }
                    None => write!(f, "VEL  ?")?,
                }
                if let Some(v) = vertical_rate_fpm {
                    write!(f, "  {v:+} ft/min")?;
                }
                Ok(())
            }
            Content::Status { emergency, squawk } => {
                write!(f, "STATUS  emergency {emergency}  squawk {squawk:04o}")
            }
            Content::Other { typecode } => write!(f, "TYPE {typecode}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn raw(hex: &str) -> [u8; 14] {
        let mut b = [0u8; 14];
        for (i, chunk) in hex.as_bytes().chunks(2).enumerate() {
            b[i] = u8::from_str_radix(std::str::from_utf8(chunk).unwrap(), 16).unwrap();
        }
        b
    }

    fn frame(hex: &str) -> Frame {
        Frame::check(&raw(hex), |_| true).unwrap()
    }

    // Expected values from pyModeS 3.7.
    #[test]
    fn decodes_identification_position_and_velocity() {
        let f = frame("8D4840D6202CC371C32CE0576098");
        assert_eq!((f.df, f.icao, f.parity), (17, 0x4840D6, Parity::Crc));
        assert_eq!(f.content().to_string(), "IDENT  KLM1023");

        let f = frame("8D40621D58C382D690C8AC2863A7");
        let Content::AirbornePosition {
            altitude_ft, cpr, ..
        } = f.content()
        else {
            panic!()
        };
        assert_eq!(altitude_ft, Some(38000));
        assert_eq!((cpr.odd, cpr.lat, cpr.lon), (false, 93000, 51372));

        let f = frame("8D485020994409940838175B284F");
        let Content::Velocity {
            speed: Some(Speed::Ground { knots, track_deg }),
            vertical_rate_fpm,
        } = f.content()
        else {
            panic!()
        };
        assert_eq!(knots.round(), 159.0);
        assert!((track_deg - 182.880_377).abs() < 1e-4);
        assert_eq!(vertical_rate_fpm, Some(-832));

        let f = frame("8DA05F219B06B6AF189400CBC33F");
        assert_eq!(
            f.content().to_string(),
            "VEL  375 kt TAS  hdg 244.0°  -2304 ft/min"
        );
    }

    #[test]
    fn decodes_short_replies() {
        let f = frame("5D4D20237A55A6");
        assert_eq!((f.df, f.icao, f.bits), (11, 0x4D2023, 56));
        assert_eq!(f.content(), Content::AllCall { capability: 5 });

        let f = frame("28001A1BB18AA4");
        assert_eq!((f.icao, f.parity), (0xE225CC, Parity::Address));
        assert_eq!(f.content().to_string(), "SQUAWK  3615");

        let f = frame("A0001838CA3E51F0A8000047A36A");
        assert_eq!(f.icao, 0xEF614D);
        assert_eq!(f.content().to_string(), "ALT  38000 ft");
    }

    #[test]
    fn address_parity_needs_a_known_aircraft() {
        // DF11 with a parity that is not an interrogator identifier: discarded.
        assert!(Frame::check(&raw("5D4840D6E0D6F6"), |_| true).is_none());
        assert!(Frame::check(&raw("28001A1BB18AA4"), |_| false).is_none());
        assert!(Frame::check(&raw("28001A1BB18AA4"), |a| a == 0xE225CC).is_some());
    }

    #[test]
    fn corrects_one_bit_of_an_extended_squitter_but_not_the_format() {
        let mut b = raw("8D40621D58C382D690C8AC2863A7");
        b[6] ^= 0x04;
        let f = Frame::check(&b, |_| false).unwrap();
        assert_eq!(f.parity, Parity::Corrected(53));
        assert_eq!(f.hex(), "8D40621D58C382D690C8AC2863A7");
        // An error in the format bits is not corrected.
        let mut b = raw("8D40621D58C382D690C8AC2863A7");
        b[0] ^= 0x08;
        assert!(Frame::check(&b, |_| true).is_none_or(|f| f.df != 17));
        // Two errors: discarded.
        let mut b = raw("8D40621D58C382D690C8AC2863A7");
        b[6] ^= 0x05;
        assert!(Frame::check(&b, |_| false).is_none());
    }
}
