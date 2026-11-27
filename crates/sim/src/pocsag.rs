//! POCSAG encoder (ITU-R M.584) for the simulated scenarios: from the messages to the bits.
//!
//! The decoder lives in `heterodyne-decoders` and does not use this code: the BCH code, in
//! particular, is computed here by division and there by syndrome, so that an error in one
//! of the two does not hide behind the same error in the other.

use serde::{Deserialize, Serialize};

/// Sync word of each batch.
pub const POCSAG_SYNC: u32 = 0x7CD2_15D8;
/// Fill word.
pub const POCSAG_IDLE: u32 = 0x7A89_C197;
/// Default preamble bits (the minimum of the standard).
pub const POCSAG_PREAMBLE_BITS: u32 = 576;
/// Generator polynomial of the BCH(31,21) code: x¹⁰+x⁹+x⁸+x⁶+x⁵+x³+1.
const GENERATOR: u32 = 0b111_0110_1001;
/// Indirizzi da 21 bit.
pub const POCSAG_MAX_ADDRESS: u32 = (1 << 21) - 1;
/// Digits of numeric messages, in the order of their codes from 0 to 15.
pub const NUMERIC_DIGITS: &str = "0123456789*U -)(";
const ETX: u8 = 0x03;

/// A message to transmit: address only (tone), numeric or alphanumeric.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PocsagMessage {
    /// 21-bit address (RIC).
    pub address: u32,
    /// Function bits, from 0 to 3: by convention 0 accompanies numerics, 3 the
    /// alphanumerics.
    #[serde(default)]
    pub function: u8,
    /// Numeric message: digits and the characters of [`NUMERIC_DIGITS`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub numeric: Option<String>,
    /// Alphanumeric message in 7-bit ASCII.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alpha: Option<String>,
}

impl PocsagMessage {
    pub fn validate(&self) -> Result<(), String> {
        if self.address > POCSAG_MAX_ADDRESS {
            return Err(format!("address {} beyond the 21 bits", self.address));
        }
        if self.function > 3 {
            return Err(format!("function {} beyond 3", self.function));
        }
        if self.numeric.is_some() && self.alpha.is_some() {
            return Err("a message is numeric or alpha, not both".into());
        }
        if let Some(n) = &self.numeric
            && let Some(c) = n.chars().find(|c| !NUMERIC_DIGITS.contains(*c))
        {
            return Err(format!("character {c:?} not allowed in a numeric message"));
        }
        if let Some(a) = &self.alpha
            && let Some(c) = a.chars().find(|c| !(' '..='~').contains(c))
        {
            return Err(format!(
                "character {c:?} not allowed in an alphanumeric message (printable ASCII)"
            ));
        }
        Ok(())
    }

    /// Data field bits, in transmission order, before splitting into words.
    fn data_bits(&self) -> Vec<bool> {
        let mut bits = Vec::new();
        if let Some(n) = &self.numeric {
            for c in n.chars() {
                let code = NUMERIC_DIGITS.find(c).expect("validated") as u32;
                // Each digit starts from the least significant bit.
                bits.extend((0..4).map(|i| code >> i & 1 == 1));
            }
            // Fill with spaces up to the end of the word.
            while !bits.len().is_multiple_of(20) {
                let code = 0xC;
                bits.extend((0..4).map(|i| code >> i & 1 == 1));
            }
        } else if let Some(a) = &self.alpha {
            for byte in a.bytes().chain([ETX]) {
                // Each character starts from the least significant bit.
                bits.extend((0..7).map(|i| byte >> i & 1 == 1));
            }
            while !bits.len().is_multiple_of(20) {
                bits.push(false);
            }
        }
        bits
    }
}

/// Completes 21 information bits with the BCH check and even parity.
pub fn pocsag_codeword(info21: u32) -> u32 {
    let shifted = (info21 & 0x1F_FFFF) << 10;
    let mut rem = shifted;
    for bit in (10..31).rev() {
        if rem >> bit & 1 == 1 {
            rem ^= GENERATOR << (bit - 10);
        }
    }
    let cw31 = shifted | rem;
    cw31 << 1 | (cw31.count_ones() & 1)
}

/// Encodes a complete transmission: preamble, then the batches with the messages in order.
pub fn pocsag_bits(messages: &[PocsagMessage], preamble_bits: u32) -> Vec<bool> {
    let mut words: Vec<u32> = Vec::new();
    for m in messages {
        let frame = (m.address & 7) as usize;
        // The address goes in its frame: the words are filled up to there, moving to the next
        // batch if the frame is already past.
        while words.len() % 16 != 2 * frame && words.len() % 16 != 2 * frame + 1 {
            words.push(POCSAG_IDLE);
        }
        words.push(pocsag_codeword(
            (m.address >> 3) << 2 | u32::from(m.function),
        ));
        for chunk in m.data_bits().chunks(20) {
            let data = chunk.iter().fold(0, |acc, b| acc << 1 | u32::from(*b));
            words.push(pocsag_codeword(1 << 20 | data));
        }
    }
    while words.is_empty() || !words.len().is_multiple_of(16) {
        words.push(POCSAG_IDLE);
    }

    let mut bits: Vec<bool> = (0..preamble_bits).map(|i| i % 2 == 0).collect();
    for batch in words.chunks(16) {
        for word in std::iter::once(&POCSAG_SYNC).chain(batch) {
            bits.extend((0..32).rev().map(|i| word >> i & 1 == 1));
        }
    }
    bits
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sync_and_idle_are_valid_codewords() {
        // Two words fixed by the standard: they must come out identical from the encoder.
        for word in [POCSAG_SYNC, POCSAG_IDLE] {
            assert_eq!(pocsag_codeword(word >> 11), word, "{word:08X}");
        }
    }

    #[test]
    fn addresses_land_in_their_frame() {
        let msg = |address| PocsagMessage {
            address,
            function: 0,
            numeric: None,
            alpha: None,
        };
        // Frame 5, then frame 2 (already past): the second goes to the next batch.
        let bits = pocsag_bits(&[msg(8 * 100 + 5), msg(8 * 7 + 2)], 0);
        let words: Vec<u32> = bits
            .chunks(32)
            .map(|c| c.iter().fold(0, |acc, b| acc << 1 | u32::from(*b)))
            .collect();
        assert_eq!(words.len(), 34);
        assert_eq!(words[0], POCSAG_SYNC);
        assert_eq!(words[1 + 10], pocsag_codeword(100 << 2));
        assert_eq!(words[17], POCSAG_SYNC);
        assert_eq!(words[18 + 4], pocsag_codeword(7 << 2));
        let idle = words.iter().filter(|w| **w == POCSAG_IDLE).count();
        assert_eq!(idle, 30);
    }

    #[test]
    fn packs_numeric_and_alpha_data_least_significant_bit_first() {
        let numeric = PocsagMessage {
            address: 0,
            function: 0,
            numeric: Some("12".into()),
            alpha: None,
        };
        // 1 = 0001 and 2 = 0010, reversed: 1000 0100, then three spaces (1100 → 0011).
        let bits = numeric.data_bits();
        assert_eq!(
            bits.iter()
                .map(|b| if *b { '1' } else { '0' })
                .collect::<String>(),
            "10000100001100110011"
        );
        let alpha = PocsagMessage {
            alpha: Some("A".into()),
            numeric: None,
            ..numeric
        };
        // 'A' = 1000001 and ETX = 0000011, reversed, then zeros up to 20.
        let bits = alpha.data_bits();
        assert_eq!(
            bits.iter()
                .map(|b| if *b { '1' } else { '0' })
                .collect::<String>(),
            "10000011100000000000"
        );
    }
}
