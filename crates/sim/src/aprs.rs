//! AX.25 and APRS encoder for the simulated scenarios: from the packets to the AFSK tones.
//!
//! The decoder lives in `heterodyne-decoders` and does not use this code: the FCS here is
//! computed bit by bit with the shift register of the specification, there from a table; the
//! bit stuffing and the NRZI are written here on their own.

use serde::{Deserialize, Serialize};

use crate::mic_e::MicEReport;

/// Symbol rate, tones and default deviation of Bell 202 on FM.
pub const APRS_BAUD: f64 = 1200.0;
pub const APRS_MARK_HZ: f64 = 1200.0;
pub const APRS_SPACE_HZ: f64 = 2200.0;
/// Higher audio frequency: needed for the occupied bandwidth (Carson's rule).
pub const APRS_MAX_AUDIO_HZ: f64 = APRS_SPACE_HZ;
/// HDLC flag.
const FLAG: u8 = 0x7E;
const MAX_DIGIPEATERS: usize = 8;
const MAX_INFO_BYTES: usize = 256;

/// An APRS packet to transmit, as a UI frame with PID 0xF0.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AprsPacket {
    /// Callsign of the sender, with SSID from 1 to 15 if needed: `IW1ABC-9`.
    pub source: String,
    #[serde(default = "default_dest")]
    pub dest: String,
    /// Digipeaters; a trailing asterisk says the packet has already gone through one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub path: Vec<String>,
    /// Information field, printable ASCII. Empty if there is `mic_e`.
    #[serde(default)]
    pub info: String,
    /// Mic-E report: destination and information are computed from here (`dest` must stay the
    /// default one, `info` empty).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mic_e: Option<MicEReport>,
}

fn default_dest() -> String {
    "APRS".into()
}

/// Callsign, SSID and "already repeated" bit of an address written as `WIDE1-1*`.
fn parse_address(text: &str, allow_repeated: bool) -> Result<(String, u8, bool), String> {
    let (text, repeated) = match text.strip_suffix('*') {
        Some(t) if allow_repeated => (t, true),
        Some(_) => {
            return Err(format!(
                "{text}: the asterisk is only valid for digipeaters"
            ));
        }
        None => (text, false),
    };
    let (call, ssid) = match text.split_once('-') {
        Some((call, ssid)) => match ssid.parse::<u8>() {
            Ok(n) if (1..=15).contains(&n) && !ssid.starts_with('0') => (call, n),
            _ => return Err(format!("{text}: the SSID goes from 1 to 15 (no -0)")),
        },
        None => (text, 0),
    };
    if call.is_empty()
        || call.len() > 6
        || !call
            .bytes()
            .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
    {
        return Err(format!(
            "{text}: the callsign has 1 to 6 characters, uppercase letters and digits"
        ));
    }
    Ok((call.to_string(), ssid, repeated))
}

impl AprsPacket {
    /// Effective destination callsign: the Mic-E one, if any, otherwise `dest`.
    pub fn dest_call(&self) -> String {
        self.mic_e
            .as_ref()
            .map_or_else(|| self.dest.clone(), MicEReport::dest)
    }

    /// Bytes of the effective information field.
    pub fn info_bytes(&self) -> Vec<u8> {
        self.mic_e
            .as_ref()
            .map_or_else(|| self.info.clone().into_bytes(), MicEReport::info)
    }

    pub fn validate(&self) -> Result<(), String> {
        parse_address(&self.source, false)?;
        if let Some(m) = &self.mic_e {
            if !self.info.is_empty() || self.dest != default_dest() {
                return Err("with `mic_e` the `dest` and `info` fields must stay default".into());
            }
            m.validate()?;
        }
        parse_address(&self.dest_call(), false)?;
        if self.path.len() > MAX_DIGIPEATERS {
            return Err(format!("at most {MAX_DIGIPEATERS} digipeaters"));
        }
        for v in &self.path {
            parse_address(v, true)?;
        }
        if self.info_bytes().len() > MAX_INFO_BYTES {
            return Err(format!("information beyond {MAX_INFO_BYTES} bytes"));
        }
        if let Some(c) = self.info.chars().find(|c| !(' '..='~').contains(c)) {
            return Err(format!("character {c:?} not allowed (printable ASCII)"));
        }
        Ok(())
    }

    /// `SOURCE>DESTINATION,DIGI1*,DIGI2`, as the decoder writes it.
    pub fn header(&self) -> String {
        let mut text = format!("{}>{}", self.source, self.dest_call());
        for v in &self.path {
            text.push(',');
            text.push_str(v);
        }
        text
    }

    /// Bytes of the AX.25 frame without FCS.
    pub fn frame_bytes(&self) -> Vec<u8> {
        let encode = |text: &str, flags: u8, last: bool| {
            let (call, ssid, repeated) =
                parse_address(text, true).expect("validated before encoding");
            let mut bytes: Vec<u8> = format!("{call:<6}").bytes().map(|c| c << 1).collect();
            let h = if repeated { 0x80 } else { 0 };
            bytes.push(0x60 | flags | h | ssid << 1 | u8::from(last));
            bytes
        };
        // The destination carries the C (command) bit.
        let mut frame = encode(&self.dest_call(), 0x80, false);
        frame.extend(encode(&self.source, 0, self.path.is_empty()));
        for (i, v) in self.path.iter().enumerate() {
            frame.extend(encode(v, 0, i + 1 == self.path.len()));
        }
        frame.extend([0x03, 0xF0]);
        frame.extend(self.info_bytes());
        frame
    }
}

/// FCS (CRC-16/X-25) computed bit by bit: shift register towards the right with
/// polynomial 0x8408, initialised to 0xFFFF and complemented at the end.
pub fn crc16_x25(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &byte in data {
        for i in 0..8 {
            let feedback = (crc & 1) as u8 ^ (byte >> i & 1);
            crc >>= 1;
            if feedback == 1 {
                crc ^= 0x8408;
            }
        }
    }
    !crc
}

fn push_flags(bits: &mut Vec<bool>, count: u32) {
    for _ in 0..count {
        bits.extend((0..8).map(|i| FLAG >> i & 1 == 1));
    }
}

/// Bits of a frame with FCS, from the least significant bit of each byte, with a 0 inserted
/// after every five 1s.
pub fn hdlc_bits(frame: &[u8]) -> Vec<bool> {
    let mut data = frame.to_vec();
    data.extend_from_slice(&crc16_x25(frame).to_le_bytes());
    let mut bits = Vec::new();
    let mut ones = 0;
    for byte in data {
        for i in 0..8 {
            let bit = byte >> i & 1 == 1;
            bits.push(bit);
            if bit {
                ones += 1;
                if ones == 5 {
                    bits.push(false);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    bits
}

/// Symbols on the line (`true` = mark tone at 1200 Hz) of a transmission: preamble of flags,
/// then for each packet the frame and `gap_flags` flags. NRZI encoding: a 0 changes the tone,
/// a 1 leaves it as it is. It starts from mark.
pub fn aprs_symbols(packets: &[AprsPacket], preamble_flags: u32, gap_flags: u32) -> Vec<bool> {
    let mut bits = Vec::new();
    push_flags(&mut bits, preamble_flags);
    for p in packets {
        bits.extend(hdlc_bits(&p.frame_bytes()));
        push_flags(&mut bits, gap_flags);
    }
    let mut tone = true;
    bits.into_iter()
        .map(|bit| {
            if !bit {
                tone = !tone;
            }
            tone
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packet() -> AprsPacket {
        AprsPacket {
            source: "IW1ABC-9".into(),
            dest: "APRS".into(),
            path: vec!["WIDE1-1*".into(), "WIDE2-1".into()],
            info: "!4448.24N/01019.92E>Prova".into(),
            mic_e: None,
        }
    }

    #[test]
    fn crc_matches_the_standard_check_value() {
        assert_eq!(crc16_x25(b"123456789"), 0x906E);
    }

    #[test]
    fn frame_has_the_expected_layout() {
        let f = packet().frame_bytes();
        // Destination "APRS  " with the C bit, sender with SSID 9, two digipeaters.
        assert_eq!(
            &f[..6],
            &[
                b'A' << 1,
                b'P' << 1,
                b'R' << 1,
                b'S' << 1,
                b' ' << 1,
                b' ' << 1
            ]
        );
        assert_eq!(f[6], 0xE0);
        assert_eq!(f[13], 0x60 | 9 << 1);
        assert_eq!(f[20], 0x60 | 0x80 | 1 << 1);
        assert_eq!(f[27], 0x60 | 1 << 1 | 1);
        assert_eq!(&f[28..30], &[0x03, 0xF0]);
        assert_eq!(&f[30..], b"!4448.24N/01019.92E>Prova");
    }

    #[test]
    fn stuffing_never_leaves_six_ones_in_a_row() {
        let bits = hdlc_bits(&[0xFF, 0xFF, 0xFF, 0x7E, 0x00]);
        let mut run = 0;
        for b in &bits {
            run = if *b { run + 1 } else { 0 };
            assert!(run <= 5);
        }
    }

    #[test]
    fn symbols_start_with_the_flag_pattern_through_nrzi() {
        // Flag 0 1 1 1 1 1 1 0: from mark, the 0 changes the tone, the six 1s keep it, the 0
        // changes it.
        let s = aprs_symbols(&[packet()], 1, 1);
        assert_eq!(
            &s[..8],
            &[false, false, false, false, false, false, false, true]
        );
    }

    #[test]
    fn validation_rejects_bad_addresses() {
        for (src, dest, path) in [
            ("iw1abc", "APRS", vec![]),
            ("IW1ABCD", "APRS", vec![]),
            ("IW1ABC-16", "APRS", vec![]),
            ("IW1ABC-0", "APRS", vec![]),
            ("IW1ABC", "APRS*", vec![]),
            (
                "IW1ABC",
                "APRS",
                vec!["WIDE1-1*", "A", "B", "C", "D", "E", "F", "G", "H"],
            ),
        ] {
            let mut p = packet();
            p.source = src.into();
            p.dest = dest.into();
            p.path = path.iter().map(|s| s.to_string()).collect();
            assert!(p.validate().is_err(), "{src} {dest} {path:?}");
        }
        let mut p = packet();
        p.info = "caff\u{e8}".into();
        assert!(p.validate().is_err());
        assert!(packet().validate().is_ok());
    }
}
