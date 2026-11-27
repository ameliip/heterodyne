//! ACARS encoder for the simulated scenarios: from messages to MSK audio.
//!
//! The decoder lives in `heterodyne-decoders` and does not use this code: here the BCS (the
//! CRC-16 of the specification, polynomial x^16 + x^12 + x^5 + 1 bit-reversed, initial
//! value 0) is computed bit by bit, there with a table.
//!
//! A transmission: a pre-key of 1 bits, then the characters `+` `*` SYN SYN SOH, the block
//! (mode, registration, ack, label, block id, STX and text, ETX or ETB), two BCS bytes and
//! DEL. Each character has 7 data bits and odd parity in the eighth, and goes on the line
//! least significant bit first. On the line a bit equal to the previous one is a 2400 Hz
//! tone, a different bit a 1200 Hz tone, with continuous phase.

use std::f64::consts::TAU;

use serde::{Deserialize, Serialize};

/// Bit rate and tones.
pub const ACARS_BAUD: f64 = 2400.0;
pub const ACARS_LOW_HZ: f64 = 1200.0;
pub const ACARS_HIGH_HZ: f64 = 2400.0;
/// 1 bits of the default pre-key.
pub const ACARS_PREKEY_BITS: u32 = 128;

const SOH: u8 = 0x01;
const STX: u8 = 0x02;
const ETX: u8 = 0x03;
const ETB: u8 = 0x17;
const SYN: u8 = 0x16;
const NAK: u8 = 0x15;
const DEL: u8 = 0x7F;
/// 1 bits after the DEL, before the carrier is turned off.
const TAIL_BITS: usize = 8;
/// Maximum text characters in a block.
pub const ACARS_MAX_TEXT: usize = 220;

/// An ACARS message to transmit (one block).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AcarsMessage {
    /// Mode: `2` for category A, a letter for category B (live, lowercase ones are also
    /// seen, such as `x`).
    #[serde(default = "default_mode")]
    pub mode: char,
    /// Aircraft registration, up to 7 characters; it is left-padded with `.`.
    pub reg: String,
    /// Acknowledgement: one character, or absent for NAK.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ack: Option<char>,
    /// Two-character label; `_d` means `_` followed by DEL (the "_DEL" of empty messages).
    pub label: String,
    /// Block id: a digit for aircraft messages (downlinks), a letter from the ground.
    pub block_id: char,
    /// Message number, 4 characters, downlinks only.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub msg_no: String,
    /// Flight identifier, 6 characters, downlinks only.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub flight: String,
    /// Text: printable ASCII, plus `\r` and `\n`.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub text: String,
    /// Closes the block with ETB (more blocks follow) instead of ETX.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub etb: bool,
}

fn default_mode() -> char {
    '2'
}

/// A bit inverted in transmission: `byte` counts from the mode character (the first after
/// SOH), up to and including the two BCS bytes; `bit` goes from 0 (least significant) to 7.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct AcarsBitError {
    pub message: usize,
    pub byte: usize,
    pub bit: u8,
}

/// Adds odd parity in the eighth bit.
pub fn odd_parity(c: u8) -> u8 {
    let c = c & 0x7F;
    if c.count_ones().is_multiple_of(2) {
        c | 0x80
    } else {
        c
    }
}

/// ACARS BCS, bit by bit: bit-reversed CRC-16 (0x8408), initial value 0.
pub fn acars_bcs(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &byte in data {
        for i in 0..8 {
            let bit = (byte >> i) & 1 != 0;
            let top = crc & 1 != 0;
            crc >>= 1;
            if bit != top {
                crc ^= 0x8408;
            }
        }
    }
    crc
}

impl AcarsMessage {
    pub fn is_downlink(&self) -> bool {
        self.block_id.is_ascii_digit()
    }

    fn has_text(&self) -> bool {
        !(self.text.is_empty() && self.msg_no.is_empty() && self.flight.is_empty())
    }

    /// Registration as the decoder writes it: without the leading dots.
    pub fn reg_trimmed(&self) -> &str {
        self.reg.trim_start_matches('.')
    }

    pub fn validate(&self) -> Result<(), String> {
        let printable = |c: char| (' '..='~').contains(&c);
        if !(self.mode == '2' || self.mode.is_ascii_alphabetic() || "@[\\]".contains(self.mode)) {
            return Err(format!("mode {:?} not valid (2 or a letter)", self.mode));
        }
        if self.reg.is_empty() || self.reg.len() > 7 || !self.reg.chars().all(printable) {
            return Err("the registration has 1 to 7 printable characters".into());
        }
        if self.ack.is_some_and(|c| !printable(c)) {
            return Err("the ack is a printable character".into());
        }
        if self.label.chars().count() != 2 || !self.label.chars().all(printable) {
            return Err("the label has two printable characters".into());
        }
        if !(self.block_id.is_ascii_digit() || self.block_id.is_ascii_uppercase()) {
            return Err("the block id is a digit (downlink) or an uppercase letter".into());
        }
        if self.is_downlink() {
            if self.has_text() && (self.msg_no.len() != 4 || self.flight.len() != 6) {
                return Err(
                    "a downlink with text has a message number (4) and a flight (6 characters)"
                        .into(),
                );
            }
        } else if !self.msg_no.is_empty() || !self.flight.is_empty() {
            return Err("message number and flight only apply to downlinks".into());
        }
        let text = format!("{}{}{}", self.msg_no, self.flight, self.text);
        if let Some(c) = text
            .chars()
            .find(|c| !(printable(*c) || *c == '\r' || *c == '\n'))
        {
            return Err(format!("character {c:?} not allowed in the text"));
        }
        if text.len() > ACARS_MAX_TEXT {
            return Err(format!("text over {ACARS_MAX_TEXT} characters"));
        }
        if self.etb && !self.has_text() {
            return Err("ETB only applies to a block with text".into());
        }
        Ok(())
    }

    /// 7-bit characters of the block, from the mode to the ETX or ETB inclusive.
    pub fn block(&self) -> Vec<u8> {
        let mut out = vec![self.mode as u8];
        let pad = 7 - self.reg.len().min(7);
        out.extend(std::iter::repeat_n(b'.', pad));
        out.extend(self.reg.bytes());
        out.push(self.ack.map_or(NAK, |c| c as u8));
        let label: Vec<u8> = if self.label == "_d" {
            vec![b'_', DEL]
        } else {
            self.label.bytes().collect()
        };
        out.extend(label);
        out.push(self.block_id as u8);
        if self.has_text() {
            out.push(STX);
            out.extend(self.msg_no.bytes());
            out.extend(self.flight.bytes());
            out.extend(self.text.bytes());
        }
        out.push(if self.etb { ETB } else { ETX });
        out
    }

    /// On-line bytes after SOH, with parity: the block followed by the two BCS bytes (least
    /// significant first).
    pub fn protected_bytes(&self) -> Vec<u8> {
        let mut out: Vec<u8> = self.block().into_iter().map(odd_parity).collect();
        let bcs = acars_bcs(&out);
        out.push((bcs & 0xFF) as u8);
        out.push((bcs >> 8) as u8);
        out
    }
}

/// On-line bits of a message, in transmission order: pre-key, sync, block, BCS, DEL and
/// tail. The error indices invert the corresponding bits.
pub fn acars_bits(message: &AcarsMessage, prekey_bits: u32, errors: &[(usize, u8)]) -> Vec<bool> {
    let mut protected = message.protected_bytes();
    for &(byte, bit) in errors {
        if let Some(b) = protected.get_mut(byte) {
            *b ^= 1 << (bit & 7);
        }
    }
    let mut bytes = vec![odd_parity(b'+'), odd_parity(b'*'), SYN, SYN, SOH];
    bytes.extend(protected);
    bytes.push(odd_parity(DEL));
    let mut bits = vec![true; prekey_bits as usize];
    for b in bytes {
        bits.extend((0..8).map(|i| (b >> i) & 1 == 1));
    }
    bits.extend(std::iter::repeat_n(true, TAIL_BITS));
    bits
}

/// MSK audio of a bit sequence, sampled at instants `t` (seconds from the start of the
/// first bit): the phase is computed exactly at the bit edges, so it does not depend on the
/// sample rate. `ratio` is the transmitter clock error (1 = nominal).
pub struct MskAudio {
    bit_s: f64,
    /// Phase and frequency at the start of each bit.
    starts: Vec<(f64, f64)>,
}

impl MskAudio {
    pub fn new(bits: &[bool], ratio: f64) -> Self {
        let bit_s = 1.0 / (ACARS_BAUD * ratio);
        let mut starts = Vec::with_capacity(bits.len());
        let mut phase = 0.0f64;
        // The pre-key is made of 1s: the "previous" bit before the first one is a 1.
        let mut prev = true;
        for &b in bits {
            let tone = if b == prev {
                ACARS_HIGH_HZ
            } else {
                ACARS_LOW_HZ
            } * ratio;
            starts.push((phase, tone));
            phase = (phase + TAU * tone * bit_s) % TAU;
            prev = b;
        }
        MskAudio { bit_s, starts }
    }

    /// Duration in seconds.
    pub fn duration_s(&self) -> f64 {
        self.starts.len() as f64 * self.bit_s
    }

    /// Audio value (between -1 and 1) at instant `t`.
    pub fn at(&self, t: f64) -> f64 {
        if self.starts.is_empty() || t < 0.0 {
            return 0.0;
        }
        let k = ((t / self.bit_s) as usize).min(self.starts.len() - 1);
        let (phase, tone) = self.starts[k];
        (phase + TAU * tone * (t - k as f64 * self.bit_s)).cos()
    }
}

/// Duration in seconds of the transmission of a message.
pub fn acars_duration_s(message: &AcarsMessage, prekey_bits: u32, ratio: f64) -> f64 {
    acars_bits(message, prekey_bits, &[]).len() as f64 / (ACARS_BAUD * ratio)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn downlink() -> AcarsMessage {
        AcarsMessage {
            mode: '2',
            reg: ".F-AAAA".into(),
            ack: None,
            label: "H1".into(),
            block_id: '4',
            msg_no: "D65C".into(),
            flight: "AF7728".into(),
            text: "#DFB00000".into(),
            etb: false,
        }
    }

    #[test]
    fn bcs_matches_the_standard_check_value() {
        // CRC-16/KERMIT of "123456789": 0x2189.
        assert_eq!(acars_bcs(b"123456789"), 0x2189);
        // The block followed by its BCS gives a zero remainder.
        let bytes = downlink().protected_bytes();
        assert_eq!(acars_bcs(&bytes), 0);
    }

    #[test]
    fn block_layout_and_parity() {
        let m = downlink();
        let block = m.block();
        assert_eq!(&block[..13], b"2.F-AAAA\x15H14\x02");
        assert_eq!(*block.last().unwrap(), ETX);
        for b in m.protected_bytes().iter().take(block.len()) {
            assert_eq!(b.count_ones() % 2, 1, "{b:02X}");
        }
        assert_eq!(odd_parity(ETX), 0x83);
        assert_eq!(odd_parity(ETB), 0x97);
        assert_eq!(odd_parity(SYN), SYN);
        let empty = AcarsMessage {
            label: "_d".into(),
            block_id: 'A',
            msg_no: String::new(),
            flight: String::new(),
            text: String::new(),
            ack: Some('2'),
            ..downlink()
        };
        assert_eq!(empty.block(), b"2.F-AAAA2_\x7fA\x03");
    }

    #[test]
    fn bits_start_with_prekey_and_sync_lsb_first() {
        let bits = acars_bits(&downlink(), 16, &[]);
        assert!(bits[..16].iter().all(|b| *b));
        let byte = |i: usize| -> u8 {
            (0..8).fold(0, |acc, k| acc | (u8::from(bits[16 + 8 * i + k]) << k))
        };
        assert_eq!(byte(0), 0xAB);
        assert_eq!(byte(1), 0x2A);
        assert_eq!(byte(2), SYN);
        assert_eq!(byte(3), SYN);
        assert_eq!(byte(4), SOH);
        assert_eq!(byte(5), b'2');
        let flipped = acars_bits(&downlink(), 16, &[(0, 1)]);
        let diff: Vec<_> = (0..bits.len())
            .filter(|i| bits[*i] != flipped[*i])
            .collect();
        assert_eq!(diff, vec![16 + 8 * 5 + 1]);
    }

    #[test]
    fn audio_has_the_right_tones_and_continuous_phase() {
        let bits = [true, true, false, true];
        let audio = MskAudio::new(&bits, 1.0);
        let bit_s = 1.0 / ACARS_BAUD;
        // Equal bits: a full cycle at 2400 Hz; different bit: half a cycle at 1200 Hz.
        assert!((audio.at(0.0) - 1.0).abs() < 1e-9);
        assert!((audio.at(bit_s) - 1.0).abs() < 1e-9);
        assert!((audio.at(2.0 * bit_s) - 1.0).abs() < 1e-9);
        assert!((audio.at(3.0 * bit_s) + 1.0).abs() < 1e-9);
        assert!((audio.at(4.0 * bit_s - 1e-9) - 1.0).abs() < 1e-6);
        assert!((audio.duration_s() - 4.0 * bit_s).abs() < 1e-12);
    }

    #[test]
    fn validation() {
        assert!(downlink().validate().is_ok());
        let bad = |f: &dyn Fn(&mut AcarsMessage)| {
            let mut m = downlink();
            f(&mut m);
            m.validate().is_err()
        };
        assert!(bad(&|m| m.mode = '1'));
        assert!(bad(&|m| m.reg = "TOOLONGREG".into()));
        assert!(bad(&|m| m.label = "H".into()));
        assert!(bad(&|m| m.flight = "AF1".into()));
        assert!(bad(&|m| {
            m.block_id = 'A';
        }));
        assert!(bad(&|m| m.text = "à".into()));
        assert!(bad(&|m| {
            m.msg_no.clear();
            m.flight.clear();
            m.text.clear();
            m.etb = true;
        }));
    }
}
