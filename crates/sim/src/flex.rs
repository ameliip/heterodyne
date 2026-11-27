//! FLEX encoder for the simulated scenarios: from the messages to the frames and symbols.
//!
//! The decoder lives in `heterodyne-decoders` and does not use this code: the BCH code here
//! is computed by division on the bits in transmission order, there by syndrome.
//!
//! A frame lasts 1.875 s: sync 1 and frame information word (FIW) at 1600
//! baud on two levels, then sync 2 and 11 data blocks at the frame rate.
//! The data are split into phases of 88 words each: A at 1600 bit/s, A and C at 3200 (also at
//! four levels), A, B, C and D at 6400. Bit 1 goes on the high frequency; at four
//! levels the two bits of a symbol (A and C at 3200 bit/s, A and B or C and D at 6400) are
//! 10 = +4800 Hz, 11 = +1600, 01 = -1600, 00 = -4800.

use serde::{Deserialize, Serialize};

/// Symbol rate of sync 1 and of the FIW.
pub const FLEX_BAUD: f64 = 1600.0;
/// Deviation of the outer levels.
pub const FLEX_DEVIATION_HZ: f64 = 4800.0;
/// Duration of a frame.
pub const FLEX_FRAME_S: f64 = 1.875;
/// Words per phase in a frame.
pub const FLEX_PHASE_WORDS: usize = 88;
/// Short capcodes: from 1 to this value.
pub const FLEX_MAX_SHORT_CAPCODE: u64 = 1_933_312;
/// Long capcodes: from this value...
pub const FLEX_MIN_LONG_CAPCODE: u64 = 2_101_249;
/// ...to this.
pub const FLEX_MAX_CAPCODE: u64 = 4_297_068_542;
/// Digits of numeric messages, in the order of their codes from 0 to 15 (10 is reserved).
pub const FLEX_NUMERIC_DIGITS: &str = "0123456789 U -][";

/// Generator polynomial of the BCH(31,21): x¹⁰+x⁹+x⁸+x⁶+x⁵+x³+1.
const GENERATOR: u32 = 0b111_0110_1001;
const ETX: u8 = 0x03;
/// Sync bits at the start of the frame.
const BS1: u32 = 0xAAAA_AAAA;
/// Second half of word A of sync 1, the same in all modes.
const A_FIXED: u32 = 0x5939;
const B_WORD: u32 = 0x5555;
/// Sync 2 of a phase: BS2 (4 bits), C (16), BS2 and C negated.
const SYNC2: u64 = 0x00AE_D845_127B;

/// Transmission mode of the data part: bits per second and levels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlexMode {
    pub bps: u32,
    pub levels: u8,
}

impl FlexMode {
    /// Symbols per second of the data part.
    pub fn baud(self) -> f64 {
        f64::from(self.bps) / f64::from(self.levels / 2)
    }

    /// Phases present, in letter order.
    pub fn phases(self) -> &'static [char] {
        match (self.bps, self.levels) {
            (1600, _) => &['A'],
            (3200, _) => &['A', 'C'],
            _ => &['A', 'B', 'C', 'D'],
        }
    }

    /// First half of word A of sync 1, which indicates the mode.
    fn sync_code(self) -> u32 {
        match (self.bps, self.levels) {
            (1600, _) => 0x78F3,
            (3200, 2) => 0x84E7,
            (3200, _) => 0x4F97,
            _ => 0x215F,
        }
    }

    pub fn validate(self) -> Result<(), String> {
        match (self.bps, self.levels) {
            (1600, 2) | (3200, 2) | (3200, 4) | (6400, 4) => Ok(()),
            _ => Err(format!(
                "mode {}/{} not supported (1600/2, 3200/2, 3200/4 or 6400/4)",
                self.bps, self.levels
            )),
        }
    }
}

/// A message to transmit: alphanumeric, numeric, short numeric (up to three digits
/// in the vector) or tone only if there is no text.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FlexMessage {
    /// Capcode: short from 1 to 1933312, long from 2101249 to 4297068542.
    pub capcode: u64,
    /// Phase of the frame (A, B, C or D), among those of the mode.
    #[serde(default = "default_phase")]
    pub phase: char,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alpha: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub numeric: Option<String>,
    /// Short message, up to three digits in the vector itself (short capcodes only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub short: Option<String>,
}

fn default_phase() -> char {
    'A'
}

/// Maximum message words in a phase: 88 minus BIW, address and vector.
const MAX_MESSAGE_WORDS: usize = FLEX_PHASE_WORDS - 5;

impl FlexMessage {
    pub fn is_long(&self) -> bool {
        self.capcode >= FLEX_MIN_LONG_CAPCODE
    }

    pub fn validate(&self, mode: FlexMode) -> Result<(), String> {
        let c = self.capcode;
        if !((1..=FLEX_MAX_SHORT_CAPCODE).contains(&c)
            || (FLEX_MIN_LONG_CAPCODE..=FLEX_MAX_CAPCODE).contains(&c))
        {
            return Err(format!("capcode {c} outside the short and long ranges"));
        }
        if !mode.phases().contains(&self.phase) {
            return Err(format!(
                "phase {} is not in mode {}/{}",
                self.phase, mode.bps, mode.levels
            ));
        }
        let texts = [&self.alpha, &self.numeric, &self.short];
        if texts.iter().filter(|t| t.is_some()).count() > 1 {
            return Err("a message is alpha, numeric or short, only one".into());
        }
        if let Some(a) = &self.alpha {
            if a.is_empty() {
                return Err("empty alphanumeric text".into());
            }
            if let Some(ch) = a.chars().find(|ch| !(' '..='~').contains(ch)) {
                return Err(format!("character {ch:?} not allowed (printable ASCII)"));
            }
            if self.alpha_words().len() > MAX_MESSAGE_WORDS {
                return Err("alphanumeric text too long for one frame".into());
            }
        }
        if let Some(n) = &self.numeric {
            if n.is_empty() || n.len() > 40 {
                return Err("a numeric message has 1 to 40 digits".into());
            }
            check_digits(n)?;
        }
        if let Some(s) = &self.short {
            if s.is_empty() || s.len() > 3 {
                return Err("a short message has 1 to 3 digits".into());
            }
            check_digits(s)?;
            if self.is_long() {
                return Err("short messages are only supported with short capcodes".into());
            }
        }
        Ok(())
    }

    /// Words of the alphanumeric message (21 bits): header, then the characters.
    fn alpha_words(&self) -> Vec<u32> {
        let text = self.alpha.as_deref().unwrap_or_default().as_bytes();
        // The first 7-bit field of the first text word is the signature.
        let mut fields: Vec<u32> = vec![0];
        fields.extend(text.iter().map(|b| u32::from(*b)));
        while !fields.len().is_multiple_of(3) {
            fields.push(u32::from(ETX));
        }
        let signature = !text.iter().map(|b| u32::from(*b)).sum::<u32>() & 0x7F;
        fields[0] = signature;
        // Header: K (10 bits, later), C = 0, F = 11 (single fragment), N = 0.
        let mut words = vec![3 << 11];
        words.extend(fields.chunks(3).map(|f| f[0] | f[1] << 7 | f[2] << 14));
        let sum: u32 = words
            .iter()
            .map(|w| (w & 0xFF) + (w >> 8 & 0xFF) + (w >> 16 & 0x1F))
            .sum();
        words[0] |= !sum & 0x3FF;
        words
    }

    /// Words of the numeric message and the 6 bits of its check.
    fn numeric_words(&self) -> (Vec<u32>, u32) {
        let digits = self.numeric.as_deref().unwrap_or_default();
        // Two check bits at the head (later), then the 4-bit digits, from the least
        // significant, in sequence across the words.
        let mut bits: Vec<bool> = vec![false, false];
        for ch in digits.chars() {
            let code = digit_code(ch);
            bits.extend((0..4).map(|i| code >> i & 1 == 1));
        }
        while !bits.len().is_multiple_of(21) {
            let fill = 0xC;
            bits.push(fill >> ((bits.len() - 2) % 4) & 1 == 1);
        }
        let mut words: Vec<u32> = bits
            .chunks(21)
            .map(|c| c.iter().rev().fold(0, |acc, b| acc << 1 | u32::from(*b)))
            .collect();
        let sum: u32 = words
            .iter()
            .map(|w| (w & 0xFF) + (w >> 8 & 0xFF) + (w >> 16 & 0x1F))
            .sum::<u32>()
            & 0xFF;
        let check = !((sum & 0x3F) + (sum >> 6)) & 0x3F;
        words[0] |= check >> 4 & 3;
        (words, check)
    }
}

fn check_digits(text: &str) -> Result<(), String> {
    match text
        .chars()
        .find(|c| *c == 'A' || !FLEX_NUMERIC_DIGITS.contains(*c))
    {
        Some(c) => Err(format!("character {c:?} not allowed in a numeric message")),
        None => Ok(()),
    }
}

fn digit_code(ch: char) -> u32 {
    // The space has two codes: 12 is used, the fill one.
    if ch == ' ' {
        return 0xC;
    }
    FLEX_NUMERIC_DIGITS.find(ch).expect("validated") as u32
}

/// Completes 21 information bits (bit 0 is the first transmitted) with the BCH(31,21) and
/// even parity. In the returned word bit i is the i-th transmitted.
pub fn flex_codeword(info21: u32) -> u32 {
    // In transmission order the first bit is the highest degree coefficient.
    let mut poly = 0u32;
    for i in 0..21 {
        poly = poly << 1 | (info21 >> i & 1);
    }
    let shifted = poly << 10;
    let mut rem = shifted;
    for bit in (10..31).rev() {
        if rem >> bit & 1 == 1 {
            rem ^= GENERATOR << (bit - 10);
        }
    }
    let cw31 = shifted | rem;
    // Again in transmission order.
    let mut word = 0u32;
    for i in 0..31 {
        word |= (cw31 >> (30 - i) & 1) << i;
    }
    word | (word.count_ones() & 1) << 31
}

/// Adds the 4-bit check (bits 0-3) of BIW, FIW and vectors: the sum of the six groups
/// must give 15.
fn with_checksum(info: u32) -> u32 {
    let info = info & 0x1F_FFF0;
    let sum = (info >> 4 & 0xF)
        + (info >> 8 & 0xF)
        + (info >> 12 & 0xF)
        + (info >> 16 & 0xF)
        + (info >> 20 & 1);
    info | (!sum & 0xF)
}

/// The two address words of a long capcode.
fn long_address(capcode: u64) -> [u32; 2] {
    let (w1, w2) = if capcode <= 1_075_843_072 {
        let r = capcode - 2_068_481;
        (r % 32_768 + 1, 2_097_151 - r / 32_768)
    } else if capcode <= 3_223_326_720 {
        let r = capcode - 2_068_481;
        (r % 32_768 + 1, r / 32_768 + 1_933_312)
    } else {
        let r = capcode - 2_068_479;
        (r % 32_768 + 2_064_383, r / 32_768 + 1_867_776)
    };
    [w1 as u32, w2 as u32]
}

/// The 88 words (21 bits) of a phase with its messages, or `None` if they do not fit.
fn phase_words(messages: &[&FlexMessage]) -> Option<Vec<u32>> {
    if messages.is_empty() {
        // Phase without traffic: fill only.
        return Some(idle_fill(Vec::new()));
    }
    let address_words: usize = messages.iter().map(|m| 1 + usize::from(m.is_long())).sum();
    let voffset = 1 + address_words;
    let mut addresses = Vec::new();
    let mut vectors = Vec::new();
    let mut body = Vec::new();
    for m in messages {
        // The message field starts after the vectors, one per address word.
        let start = (voffset + address_words + body.len()) as u32;
        if m.is_long() {
            addresses.extend(long_address(m.capcode));
        } else {
            addresses.push((m.capcode + 32_768) as u32);
        }
        // Message words: with a long capcode the first goes in the second vector and
        // `start` indicates the second.
        let (kind, n, extra, words) = if m.alpha.is_some() {
            let words = m.alpha_words();
            (5, words.len() as u32, 0, words)
        } else if m.numeric.is_some() {
            let (words, check) = m.numeric_words();
            (3, words.len() as u32 - 1, (check & 0xF) << 17, words)
        } else if let Some(s) = &m.short {
            let mut digits = 0;
            for (i, ch) in format!("{s:<3}").chars().enumerate() {
                digits |= digit_code(ch) << (9 + 4 * i);
            }
            vectors.push(with_checksum(2 << 4 | digits));
            continue;
        } else {
            // Tone only: short message vector with t = 01.
            vectors.push(with_checksum(2 << 4 | 1 << 7));
            if m.is_long() {
                // Second vector: five fill digits. Not an all-zero word,
                // which multimon-ng at the end of a block takes for fill and stops reading.
                vectors.push(0x0C_CCCC);
            }
            continue;
        };
        let (first, rest) = if m.is_long() {
            (Some(words[0]), &words[1..])
        } else {
            (None, &words[..])
        };
        let field = (n & 0x7F) << 14 | extra;
        vectors.push(with_checksum(kind << 4 | (start & 0x7F) << 7 | field));
        vectors.extend(first);
        body.extend_from_slice(rest);
    }
    let biw = with_checksum((voffset as u32) << 10);
    let mut words = vec![biw];
    words.extend(addresses);
    words.extend(vectors);
    words.extend(body);
    (words.len() <= FLEX_PHASE_WORDS).then(|| idle_fill(words))
}

/// Completes a phase with alternating fill words, all ones and all zeros.
fn idle_fill(mut words: Vec<u32>) -> Vec<u32> {
    while words.len() < FLEX_PHASE_WORDS {
        words.push(if words.len().is_multiple_of(2) {
            0x1F_FFFF
        } else {
            0
        });
    }
    words
}

/// A frame: cycle and frame number, and the messages of each phase.
#[derive(Debug, Clone, PartialEq)]
pub struct FlexFrame {
    pub cycle: u8,
    pub frame: u8,
    pub messages: Vec<FlexMessage>,
}

/// Splits the messages into consecutive frames starting from `cycle` and `frame`: each frame
/// holds as many messages as fit in their phases, in the given order.
pub fn flex_frames(
    mode: FlexMode,
    cycle: u8,
    frame: u8,
    messages: &[FlexMessage],
) -> Vec<FlexFrame> {
    let mut frames: Vec<FlexFrame> = Vec::new();
    let mut current: Vec<FlexMessage> = Vec::new();
    let fits = |set: &[FlexMessage]| {
        mode.phases().iter().all(|p| {
            let mine: Vec<&FlexMessage> = set.iter().filter(|m| m.phase == *p).collect();
            phase_words(&mine).is_some()
        })
    };
    for m in messages {
        current.push(m.clone());
        if !fits(&current) {
            let last = current.pop().expect("just added");
            frames.push(FlexFrame {
                cycle: 0,
                frame: 0,
                messages: std::mem::take(&mut current),
            });
            current.push(last);
        }
    }
    if !current.is_empty() || frames.is_empty() {
        frames.push(FlexFrame {
            cycle: 0,
            frame: 0,
            messages: current,
        });
    }
    let start = u32::from(cycle) * 128 + u32::from(frame);
    for (i, f) in frames.iter_mut().enumerate() {
        let index = (start + i as u32) % (15 * 128);
        f.cycle = (index / 128) as u8;
        f.frame = (index % 128) as u8;
    }
    frames
}

/// Bits of a phase in transmission order: sync 2, then the 11
/// interleaved blocks (in each block, bit 0 of the eight words, then bit 1, and so on).
fn phase_bits(words: &[u32]) -> Vec<bool> {
    let mut bits: Vec<bool> = (0..40).rev().map(|i| SYNC2 >> i & 1 == 1).collect();
    let codewords: Vec<u32> = words.iter().map(|w| flex_codeword(*w)).collect();
    for block in codewords.chunks(8) {
        for bit in 0..32 {
            bits.extend(block.iter().map(|w| w >> bit & 1 == 1));
        }
    }
    bits
}

/// Symbols of a frame, each with its rate: levels from -3 to 3 (3 = +4800 Hz).
pub fn flex_frame_symbols(mode: FlexMode, frame: &FlexFrame) -> Vec<(f64, i8)> {
    let mut out = Vec::new();
    let two = |bit: bool| if bit { 3 } else { -3 };
    let mut header: Vec<bool> = Vec::new();
    let word = |v: u32, n: u32| (0..n).rev().map(move |i| v >> i & 1 == 1);
    header.extend(word(BS1, 32));
    let a = mode.sync_code() << 16 | A_FIXED;
    header.extend(word(a, 32));
    header.extend(word(B_WORD, 16));
    header.extend(word(!a, 32));
    let fiw = with_checksum(u32::from(frame.cycle & 0xF) << 4 | u32::from(frame.frame & 0x7F) << 8);
    let fiw = flex_codeword(fiw);
    header.extend((0..32).map(|i| fiw >> i & 1 == 1));
    out.extend(header.into_iter().map(|b| (FLEX_BAUD, two(b))));

    let phases: Vec<Vec<bool>> = mode
        .phases()
        .iter()
        .map(|p| {
            let mine: Vec<&FlexMessage> = frame.messages.iter().filter(|m| m.phase == *p).collect();
            phase_bits(&phase_words(&mine).expect("the frame was split because it fits"))
        })
        .collect();
    let baud = mode.baud();
    let level = |a: bool, b: bool| match (a, b) {
        (true, false) => 3,
        (true, true) => 1,
        (false, true) => -1,
        (false, false) => -3,
    };
    for (i, &a) in phases[0].iter().enumerate() {
        match (mode.bps, mode.levels) {
            (1600, _) => out.push((baud, two(a))),
            (3200, 2) => {
                out.push((baud, two(a)));
                out.push((baud, two(phases[1][i])));
            }
            (3200, _) => out.push((baud, level(a, phases[1][i]))),
            _ => {
                out.push((baud, level(a, phases[1][i])));
                out.push((baud, level(phases[2][i], phases[3][i])));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn msg(capcode: u64) -> FlexMessage {
        FlexMessage {
            capcode,
            phase: 'A',
            alpha: None,
            numeric: None,
            short: None,
        }
    }

    #[test]
    fn codewords_match_known_values() {
        // All-zero and all-one information is a valid code (parity included).
        assert_eq!(flex_codeword(0), 0);
        assert_eq!(flex_codeword(0x1F_FFFF), 0xFFFF_FFFF);
        // Every word has distance at least 5 from the others: a sample of pairs.
        for a in [1u32, 0x123, 0x8000, 0x1F_0000] {
            for b in [2u32, 0x456, 0x8001, 0x10_0000] {
                let d = (flex_codeword(a) ^ flex_codeword(b)) & 0x7FFF_FFFF;
                assert!(d.count_ones() >= 5, "{a:X} {b:X}");
            }
        }
    }

    #[test]
    fn frame_has_the_right_number_of_symbols() {
        for (mode, data_symbols) in [
            (
                FlexMode {
                    bps: 1600,
                    levels: 2,
                },
                2856,
            ),
            (
                FlexMode {
                    bps: 3200,
                    levels: 4,
                },
                2856,
            ),
            (
                FlexMode {
                    bps: 3200,
                    levels: 2,
                },
                5712,
            ),
            (
                FlexMode {
                    bps: 6400,
                    levels: 4,
                },
                5712,
            ),
        ] {
            let frames = flex_frames(mode, 0, 0, &[msg(1234)]);
            let symbols = flex_frame_symbols(mode, &frames[0]);
            assert_eq!(symbols.len(), 144 + data_symbols);
            let seconds: f64 = symbols.iter().map(|(baud, _)| 1.0 / baud).sum();
            assert!((seconds - FLEX_FRAME_S).abs() < 1e-9, "{seconds}");
        }
    }

    #[test]
    fn long_text_moves_to_the_next_frame_and_numbers_wrap() {
        let mode = FlexMode {
            bps: 1600,
            levels: 2,
        };
        let mut a = msg(100);
        a.alpha = Some("x".repeat(200));
        let mut b = msg(200);
        b.alpha = Some("y".repeat(100));
        let frames = flex_frames(mode, 14, 127, &[a, b]);
        assert_eq!(frames.len(), 2);
        assert_eq!((frames[0].cycle, frames[0].frame), (14, 127));
        assert_eq!((frames[1].cycle, frames[1].frame), (0, 0));
    }

    #[test]
    fn checksum_nibbles_sum_to_fifteen() {
        for info in [0u32, 0x1F_FFF0, 0x12_3450] {
            let w = with_checksum(info);
            let sum: u32 = (0..5).map(|i| w >> (4 * i) & 0xF).sum::<u32>() + (w >> 20 & 1);
            assert_eq!(sum & 0xF, 0xF);
        }
    }

    #[test]
    fn long_address_words_fall_in_the_reserved_ranges() {
        let [w1, w2] = long_address(FLEX_MIN_LONG_CAPCODE);
        assert_eq!((w1, w2), (32_769 - 32_768, 2_097_150));
        let [w1, _] = long_address(FLEX_MAX_CAPCODE);
        assert!((0x1F_7FFF..=0x1F_FFFE).contains(&w1));
    }
}
