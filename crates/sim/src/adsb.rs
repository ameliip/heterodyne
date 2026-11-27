//! Mode S and ADS-B encoder for the simulated scenarios: from the messages to the transmitted
//! bytes.
//!
//! The decoder lives in `heterodyne-decoders` and does not use this code: the parity here is
//! computed bit by bit (polynomial division), there from a table; the positions here are
//! encoded in CPR, there decoded.

use serde::{Deserialize, Serialize};

/// Generator polynomial of the parity, with the x²⁴ term.
const GENERATOR: u32 = 0x1FF_F409;
/// Characters allowed in the callsign, in the order of the 6-bit codes (`#` = unused).
const CALLSIGN_CHARS: &[u8; 64] =
    b"#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";

/// A message to transmit.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ModeSMessage {
    /// DF11: all-call reply (squitter acquisition).
    AllCall {
        icao: u32,
        #[serde(default = "default_capability")]
        capability: u8,
    },
    /// DF17 type 4: callsign.
    Ident { icao: u32, callsign: String },
    /// DF17 type 11: airborne position with barometric altitude in 25-foot steps.
    Position {
        icao: u32,
        altitude_ft: i32,
        lat: f64,
        lon: f64,
        odd: bool,
    },
    /// DF17 type 19 subtype 1: ground speed, track and vertical rate.
    Velocity {
        icao: u32,
        speed_kt: f64,
        track_deg: f64,
        #[serde(default)]
        vertical_rate_fpm: i32,
    },
    /// DF4: altitude in reply to an interrogation, address in the parity.
    Altitude { icao: u32, altitude_ft: i32 },
    /// DF5: transponder code (four octal digits), address in the parity.
    Squawk { icao: u32, squawk: String },
    /// Complete message given in hexadecimal, transmitted exactly as it is.
    Raw { hex: String },
}

fn default_capability() -> u8 {
    5
}

/// A bit to flip in transmission, to exercise the correction.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct BitError {
    /// Message index, from 0.
    pub message: usize,
    /// Bit to flip, from 0 (the most significant).
    pub bit: usize,
}

/// A ready message: the transmitted bytes and those a correct decoder must return.
#[derive(Debug, Clone, PartialEq)]
pub struct SimFrame {
    pub sent: Vec<u8>,
    /// The intact message in uppercase hexadecimal.
    pub hex: String,
}

/// 24-bit parity of the given bytes, by bit-by-bit polynomial division.
pub fn mode_s_parity(data: &[u8]) -> u32 {
    let mut reg: u64 = 0;
    let bits = data.len() * 8 + 24;
    for i in 0..bits {
        let bit = if i < data.len() * 8 {
            u64::from(data[i / 8] >> (7 - i % 8) & 1)
        } else {
            0
        };
        reg = reg << 1 | bit;
        if reg & 1 << 24 != 0 {
            reg ^= u64::from(GENERATOR);
        }
    }
    (reg & 0xFF_FFFF) as u32
}

/// Bit accumulator from the most significant.
struct Bits(Vec<bool>);

impl Bits {
    fn push(&mut self, value: u64, len: usize) -> &mut Self {
        self.0.extend((0..len).rev().map(|i| value >> i & 1 == 1));
        self
    }

    fn bytes(&self) -> Vec<u8> {
        self.0
            .chunks(8)
            .map(|c| c.iter().fold(0u8, |acc, b| acc << 1 | u8::from(*b)))
            .collect()
    }
}

/// Number of longitude zones (same formula as the specification, written separately).
fn nl(lat: f64) -> f64 {
    if lat.abs() >= 87.0 {
        return if lat.abs() > 87.0 { 1.0 } else { 2.0 };
    }
    let nz = 15.0;
    let x = 1.0 - (std::f64::consts::PI / (2.0 * nz)).cos();
    let y = lat.to_radians().cos().powi(2);
    (std::f64::consts::TAU / (1.0 - x / y).acos()).floor()
}

/// Airborne CPR encoding: (lat, lon) into 17 bits.
pub fn cpr_encode(lat: f64, lon: f64, odd: bool) -> (u32, u32) {
    let i = f64::from(u8::from(odd));
    let scale = 131_072.0;
    let dlat = 360.0 / (60.0 - i);
    let yz = (scale * lat.rem_euclid(dlat) / dlat + 0.5).floor();
    let rlat = dlat * (yz / scale + (lat / dlat).floor());
    let dlon = 360.0 / (nl(rlat) - i).max(1.0);
    let xz = (scale * lon.rem_euclid(dlon) / dlon + 0.5).floor();
    ((yz as u32) & 0x1_FFFF, (xz as u32) & 0x1_FFFF)
}

/// Altitude in 25-foot steps in the AC12 field (with the Q bit).
fn ac12(altitude_ft: i32) -> u32 {
    let n = ((altitude_ft + 1000) / 25) as u32;
    (n >> 4) << 5 | 1 << 4 | n & 0xF
}

/// ID13 field from the four octal digits.
fn id13(squawk: &str) -> u32 {
    let d: Vec<u32> = squawk.chars().map(|c| c.to_digit(8).unwrap_or(0)).collect();
    let (a, b, c, dd) = (d[0], d[1], d[2], d[3]);
    let bit = |v: u32, k: u32| v >> k & 1;
    // C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4
    [
        bit(c, 0),
        bit(a, 0),
        bit(c, 1),
        bit(a, 1),
        bit(c, 2),
        bit(a, 2),
        0,
        bit(b, 0),
        bit(dd, 0),
        bit(b, 1),
        bit(dd, 1),
        bit(b, 2),
        bit(dd, 2),
    ]
    .iter()
    .fold(0, |acc, b| acc << 1 | b)
}

impl ModeSMessage {
    pub fn validate(&self) -> Result<(), String> {
        let icao_ok = |icao: &u32| {
            if *icao > 0xFF_FFFF {
                Err(format!("address {icao:#X} beyond 24 bits"))
            } else {
                Ok(())
            }
        };
        let alt_ok = |alt: &i32| {
            if !(-1000..=50_175).contains(alt) {
                Err(format!("altitude {alt} outside -1000..50175 feet"))
            } else {
                Ok(())
            }
        };
        match self {
            ModeSMessage::AllCall { icao, capability } => {
                icao_ok(icao)?;
                if *capability > 7 {
                    return Err("capability beyond 7".into());
                }
            }
            ModeSMessage::Ident { icao, callsign } => {
                icao_ok(icao)?;
                if callsign.len() > 8
                    || !callsign
                        .bytes()
                        .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == b' ')
                {
                    return Err(format!(
                        "callsign {callsign:?}: up to 8 characters among A-Z, 0-9 and space"
                    ));
                }
            }
            ModeSMessage::Position {
                icao,
                altitude_ft,
                lat,
                lon,
                ..
            } => {
                icao_ok(icao)?;
                alt_ok(altitude_ft)?;
                if !(-90.0..=90.0).contains(lat) || !(-180.0..180.0).contains(lon) {
                    return Err("lat or lon out of range".into());
                }
            }
            ModeSMessage::Velocity {
                icao,
                speed_kt,
                vertical_rate_fpm,
                ..
            } => {
                icao_ok(icao)?;
                if !(0.0..1000.0).contains(speed_kt) || vertical_rate_fpm.abs() > 32_000 {
                    return Err("speed or vertical rate out of range".into());
                }
            }
            ModeSMessage::Altitude { icao, altitude_ft } => {
                icao_ok(icao)?;
                alt_ok(altitude_ft)?;
            }
            ModeSMessage::Squawk { icao, squawk } => {
                icao_ok(icao)?;
                if squawk.len() != 4 || !squawk.chars().all(|c| ('0'..='7').contains(&c)) {
                    return Err(format!("squawk {squawk:?}: four digits from 0 to 7"));
                }
            }
            ModeSMessage::Raw { hex } => {
                let ok = (hex.len() == 14 || hex.len() == 28)
                    && hex.chars().all(|c| c.is_ascii_hexdigit());
                if !ok {
                    return Err(format!("raw {hex:?}: 14 or 28 hexadecimal digits"));
                }
            }
        }
        Ok(())
    }

    /// Bytes of the intact message, parity included.
    pub fn encode(&self) -> Vec<u8> {
        let mut b = Bits(Vec::with_capacity(112));
        let extended = |b: &mut Bits, icao: u32, me: &dyn Fn(&mut Bits)| {
            b.push(17, 5).push(5, 3).push(u64::from(icao), 24);
            me(b);
        };
        let pi_mode = match self {
            ModeSMessage::AllCall { icao, capability } => {
                b.push(11, 5)
                    .push(u64::from(*capability), 3)
                    .push(u64::from(*icao), 24);
                0
            }
            ModeSMessage::Ident { icao, callsign } => {
                extended(&mut b, *icao, &|b| {
                    b.push(4, 5).push(0, 3);
                    let padded = format!("{callsign:<8}");
                    for c in padded.bytes() {
                        let code = CALLSIGN_CHARS
                            .iter()
                            .position(|x| *x == c)
                            .expect("validated");
                        b.push(code as u64, 6);
                    }
                });
                0
            }
            ModeSMessage::Position {
                icao,
                altitude_ft,
                lat,
                lon,
                odd,
            } => {
                let (yz, xz) = cpr_encode(*lat, *lon, *odd);
                extended(&mut b, *icao, &|b| {
                    b.push(11, 5)
                        .push(0, 3)
                        .push(u64::from(ac12(*altitude_ft)), 12)
                        .push(0, 1)
                        .push(u64::from(*odd), 1)
                        .push(u64::from(yz), 17)
                        .push(u64::from(xz), 17);
                });
                0
            }
            ModeSMessage::Velocity {
                icao,
                speed_kt,
                track_deg,
                vertical_rate_fpm,
            } => {
                let (vx, vy) = (
                    speed_kt * track_deg.to_radians().sin(),
                    speed_kt * track_deg.to_radians().cos(),
                );
                extended(&mut b, *icao, &|b| {
                    b.push(19, 5)
                        .push(1, 3)
                        .push(0, 5)
                        .push(u64::from(vx < 0.0), 1)
                        .push(vx.abs().round() as u64 + 1, 10)
                        .push(u64::from(vy < 0.0), 1)
                        .push(vy.abs().round() as u64 + 1, 10)
                        .push(0, 1)
                        .push(u64::from(*vertical_rate_fpm < 0), 1)
                        .push(
                            (f64::from(vertical_rate_fpm.abs()) / 64.0).round() as u64 + 1,
                            9,
                        )
                        .push(0, 2)
                        .push(0, 8);
                });
                0
            }
            ModeSMessage::Altitude { icao, altitude_ft } => {
                let a = ac12(*altitude_ft);
                let ac13 = (a & 0xFC0) << 1 | a & 0x3F;
                b.push(4, 5)
                    .push(0, 3)
                    .push(0, 5)
                    .push(0, 6)
                    .push(u64::from(ac13), 13);
                *icao
            }
            ModeSMessage::Squawk { icao, squawk } => {
                b.push(5, 5)
                    .push(0, 3)
                    .push(0, 5)
                    .push(0, 6)
                    .push(u64::from(id13(squawk)), 13);
                *icao
            }
            ModeSMessage::Raw { hex } => {
                return (0..hex.len())
                    .step_by(2)
                    .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).expect("validated"))
                    .collect();
            }
        };
        let mut bytes = b.bytes();
        let pi = mode_s_parity(&bytes) ^ pi_mode;
        bytes.extend_from_slice(&[(pi >> 16) as u8, (pi >> 8) as u8, pi as u8]);
        bytes
    }
}

/// Messages of a sequence with the errors applied.
pub fn encode_all(messages: &[ModeSMessage], errors: &[BitError]) -> Vec<SimFrame> {
    messages
        .iter()
        .enumerate()
        .map(|(i, m)| {
            let good = m.encode();
            let mut sent = good.clone();
            for e in errors.iter().filter(|e| e.message == i) {
                if e.bit < sent.len() * 8 {
                    sent[e.bit / 8] ^= 0x80 >> (e.bit % 8);
                }
            }
            SimFrame {
                sent,
                hex: good.iter().map(|b| format!("{b:02X}")).collect(),
            }
        })
        .collect()
}

/// Half-microsecond ("chip") pulse slots of a message, preamble included: 16 for the
/// preamble plus 2 per bit.
pub fn mode_s_chips(bytes: &[u8]) -> Vec<bool> {
    let mut chips = vec![false; 16 + 16 * bytes.len()];
    for c in [0, 2, 7, 9] {
        chips[c] = true;
    }
    for i in 0..bytes.len() * 8 {
        let one = bytes[i / 8] >> (7 - i % 8) & 1 == 1;
        chips[16 + 2 * i + usize::from(!one)] = true;
    }
    chips
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(b: &[u8]) -> String {
        b.iter().map(|b| format!("{b:02X}")).collect()
    }

    // Known messages (verified with pyModeS): the encoding must reproduce them bit by bit.
    #[test]
    fn reproduces_known_messages() {
        let m = ModeSMessage::Ident {
            icao: 0x4840D6,
            callsign: "KLM1023".into(),
        };
        assert_eq!(hex(&m.encode()), "8D4840D6202CC371C32CE0576098");
        let m = ModeSMessage::Position {
            icao: 0x40621D,
            altitude_ft: 38000,
            lat: 52.257_202_148_437_5,
            lon: 3.919_372_558_593_75,
            odd: false,
        };
        // The type is 11 as in the original message; the status bits are zero.
        assert_eq!(hex(&m.encode()), "8D40621D58C382D690C8AC2863A7");
        let m = ModeSMessage::Squawk {
            icao: 0xE225CC,
            squawk: "3615".into(),
        };
        assert_eq!(hex(&m.encode()), "28001A1BB18AA4");
    }

    #[test]
    fn encodes_the_all_call_reply() {
        let m = ModeSMessage::AllCall {
            icao: 0x4D2023,
            capability: 5,
        };
        let b = m.encode();
        assert_eq!(hex(&b), "5D4D20237A55A6");
        assert_eq!(mode_s_parity(&b[..4]), 0x7A55A6);
    }
}
