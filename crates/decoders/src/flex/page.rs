//! Reading a phase: from the 88 corrected words to the messages (pages).
//!
//! Structure of a phase: block information word (BIW), any further BIWs,
//! address field, vector field (one per address word), message field. A long
//! capcode occupies two address words and two vectors: the second vector carries
//! the first word of the message, and the start indicated by the first points to
//! the second (as in ARIB STD-43A, multimon-ng FLEX_NEXT and tinyflex).

use super::bch::checksum_ok;

/// Words per phase.
pub const PHASE_WORDS: usize = 88;
/// Temporary addresses (groups): capcodes from here...
pub const GROUP_CAPCODE_MIN: u64 = 2_029_568;
/// ...to here.
pub const GROUP_CAPCODE_MAX: u64 = 2_029_583;
/// Digit codes of numeric messages (10 is reserved and reads as a space).
pub const NUMERIC_DIGITS: &[u8; 16] = b"0123456789 U -][";
const ETX: u32 = 0x03;

/// A phase word after correction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Word {
    /// The 21 information bits (bit 0 = first received).
    pub info: u32,
    /// Corrected (even with 1 or 2 bits changed), or unreadable.
    pub ok: bool,
    pub corrected: u32,
}

/// Fragment of an alphanumeric message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fragment {
    /// Complete message in a single fragment.
    Complete,
    /// Fragment followed by others (in later frames).
    More,
    /// Last fragment of a message started earlier.
    Last,
}

impl Fragment {
    /// Letter used by multimon-ng too: K, F or C.
    pub fn letter(self) -> char {
        match self {
            Fragment::Complete => 'K',
            Fragment::More => 'F',
            Fragment::Last => 'C',
        }
    }
}

/// Content of a page.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Content {
    /// Tone only (short message of a type other than 00).
    Tone,
    /// Short message: digits inside the vector (3, plus 5 with a long capcode).
    Short(String),
    /// Numeric message (standard, special or numbered), without the trailing fill.
    Numeric(String),
    /// Alphanumeric message.
    Alpha {
        text: String,
        fragment: Fragment,
        /// Message number (0-63).
        number: u8,
    },
    /// Short instruction: type (0 = assignment of a temporary address), destination
    /// frame and temporary address (0-15).
    Instruction { kind: u8, frame: u8, group: u8 },
    /// Encrypted, binary and unknown-type messages: the words as they arrive.
    Raw { vector_type: u8, words: Vec<u32> },
}

/// A message read from a phase.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Page {
    pub capcode: u64,
    pub long_address: bool,
    pub content: Content,
    /// Corrected bits in the words used (address, vector, message).
    pub corrected_bits: u32,
    /// Result of the message checks (K and S signature of alphanumerics, K of standard
    /// and special numerics); `None` for types without a check. A `Some(false)` means
    /// badly corrected words: the text is to be taken with caution.
    pub checked: Option<bool>,
}

impl Page {
    /// True for a temporary address (message to a group).
    pub fn is_group(&self) -> bool {
        (GROUP_CAPCODE_MIN..=GROUP_CAPCODE_MAX).contains(&self.capcode)
    }
}

/// Counters of the phase reading.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PhaseStats {
    /// Pages discarded because a needed word was unreadable or out of place.
    pub bad_pages: u32,
}

fn is_idle(info: u32) -> bool {
    info == 0 || info == 0x1F_FFFF
}

/// Capcode of a long address (table 3.8.2.2-1 of ARIB STD-43A, as FLEX_NEXT).
fn long_capcode(w1: u32, w2: u32) -> Option<u64> {
    let (w1, w2) = (u64::from(w1), u64::from(w2));
    let la1 = (1..=32_768).contains(&w1);
    let la2 = |w| (2_064_383..=2_097_150).contains(&w);
    let la34 = (1_966_081..=2_031_616).contains(&w2);
    if la1 && la2(w2) {
        Some(w1 + (2_097_151 - w2) * 32_768 + 2_068_480)
    } else if la1 && la34 {
        Some(w1 + (w2 - 1_933_312) * 32_768 + 2_068_480)
    } else if la2(w1) && la34 {
        Some((w1 - 2_064_383) + (w2 - 1_867_776) * 32_768 + 2_068_479)
    } else {
        None
    }
}

/// First word of a long address.
fn starts_long(info: u32) -> bool {
    (1..=0x8000).contains(&info) || (0x1F_7FFF..=0x1F_FFFE).contains(&info)
}

/// The words a page needs: all readable and inside the phase.
fn take(words: &[Word], indexes: impl IntoIterator<Item = usize>) -> Option<(Vec<u32>, u32)> {
    let mut out = Vec::new();
    let mut corrected = 0;
    for i in indexes {
        let w = words.get(i).filter(|w| w.ok)?;
        out.push(w.info);
        corrected += w.corrected;
    }
    Some((out, corrected))
}

/// Sum of the 8, 8 and 5 bit groups of the words: basis of the K checks.
fn group_sum(words: &[u32]) -> u32 {
    words
        .iter()
        .map(|w| (w & 0xFF) + (w >> 8 & 0xFF) + (w >> 16 & 0x1F))
        .sum()
}

/// K check (10 bits, in the header) and S signature (7 bits, only in the complete initial
/// fragment) of an alphanumeric: `body[0]` is the header.
fn alpha_check(body: &[u32], fragment: Fragment, initial: bool) -> bool {
    let header = body[0];
    let mut words = body.to_vec();
    words[0] = header & !0x3FF;
    let k_ok = !group_sum(&words) & 0x3FF == header & 0x3FF;
    if !(initial && fragment == Fragment::Complete) || body.len() < 2 {
        return k_ok;
    }
    // The signature is the complement of the character sum, without the ETX fillers.
    let mut sum = 0;
    for (i, w) in body[1..].iter().enumerate() {
        for k in 0..3 {
            let ch = w >> (7 * k) & 0x7F;
            if !(i == 0 && k == 0) && ch != ETX {
                sum += ch;
            }
        }
    }
    k_ok && !sum & 0x7F == body[1] & 0x7F
}

/// 6-bit check of a numeric: 2 bits at the head of the message, 4 in the vector.
fn numeric_check(body: &[u32], vector: u32) -> bool {
    let received = (body[0] & 3) << 4 | (vector >> 17 & 0xF);
    let mut words = body.to_vec();
    words[0] &= !3;
    let sum = group_sum(&words) & 0xFF;
    !((sum & 0x3F) + (sum >> 6)) & 0x3F == received
}

/// 4-bit digits from the least significant, in sequence across the words, after `skip` bits.
fn numeric_text(words: &[u32], skip: usize) -> String {
    let bits: Vec<bool> = words
        .iter()
        .flat_map(|w| (0..21).map(move |i| w >> i & 1 == 1))
        .skip(skip)
        .collect();
    let text: String = bits
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| {
            let code = c
                .iter()
                .rev()
                .fold(0usize, |acc, b| acc << 1 | usize::from(*b));
            char::from(NUMERIC_DIGITS[code])
        })
        .collect();
    text.trim_end().to_string()
}

/// 7-bit characters, three per word, skipping the ETX fillers; with `signature` the first
/// field of the first word is the signature and not a character.
fn alpha_text(words: &[u32], signature: bool) -> String {
    let mut text = String::new();
    for (i, w) in words.iter().enumerate() {
        for k in 0..3 {
            if i == 0 && k == 0 && signature {
                continue;
            }
            let ch = w >> (7 * k) & 0x7F;
            if ch != ETX {
                text.push(char::from(ch as u8));
            }
        }
    }
    text
}

/// Reads the pages of a phase. `words` are the 88 already corrected words.
pub fn read_phase(words: &[Word], stats: &mut PhaseStats, out: &mut Vec<Page>) {
    let Some(biw) = words.first().filter(|w| w.ok) else {
        return;
    };
    if is_idle(biw.info) || !checksum_ok(biw.info) {
        return;
    }
    let aoffset = (biw.info >> 8 & 3) as usize + 1;
    let voffset = (biw.info >> 10 & 0x3F) as usize;
    if voffset < aoffset || voffset + (voffset - aoffset) > PHASE_WORDS {
        stats.bad_pages += 1;
        return;
    }
    let mut i = aoffset;
    while i < voffset {
        let index = i;
        let Some(aw) = words.get(index).filter(|w| w.ok) else {
            stats.bad_pages += 1;
            i += 1;
            continue;
        };
        if is_idle(aw.info) {
            i += 1;
            continue;
        }
        let long = starts_long(aw.info);
        i += 1 + usize::from(long);
        let j = voffset + (index - aoffset);
        match read_page(words, index, j, long) {
            Some(page) => out.push(page),
            None => stats.bad_pages += 1,
        }
    }
}

fn read_page(words: &[Word], i: usize, j: usize, long: bool) -> Option<Page> {
    let (address, mut corrected) = take(words, i..i + 1 + usize::from(long))?;
    let capcode = if long {
        long_capcode(address[0], address[1])?
    } else {
        u64::from(address[0]) - 0x8000
    };
    let (vector, c) = take(words, [j])?;
    corrected += c;
    let viw = vector[0];
    if !checksum_ok(viw) {
        return None;
    }
    let vector_type = (viw >> 4 & 7) as u8;
    let start = (viw >> 7 & 0x7F) as usize;
    let mut checked = None;
    let content = match vector_type {
        1 => Content::Instruction {
            kind: (viw >> 7 & 7) as u8,
            frame: (viw >> 10 & 0x7F) as u8,
            group: (viw >> 17 & 0xF) as u8,
        },
        2 => {
            if viw >> 7 & 3 != 0 {
                Content::Tone
            } else {
                let mut digits: Vec<u32> = (0..3).map(|k| viw >> (9 + 4 * k) & 0xF).collect();
                if long {
                    let (second, c) = take(words, [j + 1])?;
                    corrected += c;
                    digits.extend((0..5).map(|k| second[0] >> (4 * k) & 0xF));
                }
                let text: String = digits
                    .iter()
                    .map(|d| char::from(NUMERIC_DIGITS[*d as usize]))
                    .collect();
                Content::Short(text.trim_end().to_string())
            }
        }
        3 | 4 | 7 => {
            let count = (viw >> 14 & 7) as usize + 1;
            let (body, c) = message_words(words, j, start, count, long)?;
            corrected += c;
            // Numbered messages have 8 extra bits at the head (message number).
            let skip = if vector_type == 7 { 10 } else { 2 };
            if vector_type != 7 {
                checked = Some(numeric_check(&body, viw));
            }
            Content::Numeric(numeric_text(&body, skip))
        }
        5 => {
            let count = (viw >> 14 & 0x7F) as usize;
            if count < 1 {
                return None;
            }
            let (body, c) = message_words(words, j, start, count, long)?;
            corrected += c;
            let header = body[0];
            let more = header >> 10 & 1 == 1;
            let fragment_number = header >> 11 & 3;
            let fragment = match (more, fragment_number) {
                (true, _) => Fragment::More,
                (false, 3) => Fragment::Complete,
                (false, _) => Fragment::Last,
            };
            checked = Some(alpha_check(&body, fragment, fragment_number == 3));
            Content::Alpha {
                text: alpha_text(&body[1..], fragment_number == 3),
                fragment,
                number: (header >> 13 & 0x3F) as u8,
            }
        }
        _ => {
            let count = (viw >> 14 & 0x7F) as usize;
            if count < 1 {
                return None;
            }
            let (body, c) = message_words(words, j, start, count, long)?;
            corrected += c;
            Content::Raw {
                vector_type,
                words: body,
            }
        }
    };
    Some(Page {
        capcode,
        long_address: long,
        content,
        corrected_bits: corrected,
        checked,
    })
}

/// The `count` words of a message: with a short capcode all from `start`; with a long one
/// the first is in the second vector and the others from `start`.
fn message_words(
    words: &[Word],
    j: usize,
    start: usize,
    count: usize,
    long: bool,
) -> Option<(Vec<u32>, u32)> {
    if long {
        let (mut first, c1) = take(words, [j + 1])?;
        let (rest, c2) = take(words, start..start + count - 1)?;
        first.extend(rest);
        Some((first, c1 + c2))
    } else {
        take(words, start..start + count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The two words of a long capcode, with the tinyflex formulas (create_long_address).
    fn tinyflex_long(capcode: u64) -> (u32, u32) {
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
        (w1 as u32, w2 as u32)
    }

    #[test]
    fn long_capcodes_match_the_tinyflex_conversion() {
        for capcode in [
            2_101_249u64,
            123_456_789,
            1_075_843_072,
            1_075_843_073,
            2_000_000_000,
            3_223_326_720,
            3_223_326_721,
            4_297_068_542,
        ] {
            let (w1, w2) = tinyflex_long(capcode);
            assert!(starts_long(w1), "{capcode}");
            assert_eq!(long_capcode(w1, w2), Some(capcode), "{capcode}");
        }
        assert_eq!(tinyflex_long(123_456_789), (15_637, 2_093_447));
    }

    #[test]
    fn numeric_digits_cross_word_boundaries() {
        // "0123456789" as in tinyflex: two check bits, then the digits.
        let mut bits: Vec<bool> = vec![false, true];
        for d in 0..10u32 {
            bits.extend((0..4).map(|i| d >> i & 1 == 1));
        }
        while !bits.len().is_multiple_of(21) {
            bits.push(false);
        }
        let words: Vec<u32> = bits
            .chunks(21)
            .map(|c| c.iter().rev().fold(0, |acc, b| acc << 1 | u32::from(*b)))
            .collect();
        assert_eq!(numeric_text(&words, 2), "0123456789");
    }

    #[test]
    fn alpha_skips_signature_and_fill() {
        let w = |a: u32, b: u32, c: u32| a | b << 7 | c << 14;
        let words = [
            w(0x55, u32::from(b'H'), u32::from(b'I')),
            w(u32::from(b'!'), ETX, ETX),
        ];
        assert_eq!(alpha_text(&words, true), "HI!");
        assert_eq!(alpha_text(&words, false), "UHI!");
    }
}
