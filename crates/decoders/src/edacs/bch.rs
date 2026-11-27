//! BCH(40,28) used by EDACS control-channel words: 28 information bits followed by 12
//! parity bits.
//!
//! The code is the shortened form of the BCH(63,51) mother code over GF(2^6) with
//! generator `x^12 + x^10 + x^8 + x^5 + x^4 + x^3 + 1` (`0x1539`), minimum distance 5:
//! every single- and double-bit error is corrected, while heavier errors are usually
//! detected and otherwise corrected to a different codeword. Redundant pairs in the frame
//! catch that last case.
//!
//! Note: the public EDACS notes in this repository originally quoted `0x185D`, but that
//! polynomial has weight-four multiples (`x^29 + x^14 + x^4 + 1`), so its minimum distance
//! is four and 60 pairs of double-bit errors share a syndrome. `0x1539` is the generator
//! actually used by the EDACS control-channel word and is the one that meets the
//! "correct every double-bit error" requirement.

use std::sync::OnceLock;

/// Number of information bits in a word.
pub const INFO_BITS: u32 = 28;
/// Number of parity bits in a word.
pub const PARITY_BITS: u32 = 12;
/// Total length of a word, in bits.
pub const WORD_BITS: u32 = INFO_BITS + PARITY_BITS;

/// Generator polynomial, without its leading term.
const GENERATOR: u32 = 0x1539;

/// A decoded EDACS word.
///
/// `errors` is the number of corrected bits for a valid word; for an uncorrectable word it
/// is 3, meaning "at least three (or unknown)", because a heavier error can be mistaken for
/// a two-bit one and is only caught by comparing the redundant copy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EdacsWord {
    pub data: u32,
    pub errors: u8,
    pub ok: bool,
}

impl EdacsWord {
    /// A word that could not be decoded, keeping the raw information bits.
    fn bad(word: u64) -> Self {
        EdacsWord {
            data: (word >> PARITY_BITS) as u32,
            errors: 3,
            ok: false,
        }
    }
}

/// Remainder of the division of a 40-bit word by the generator.
fn syndrome(word: u64) -> u32 {
    let mut rem = word;
    for bit in (PARITY_BITS..WORD_BITS).rev() {
        if rem >> bit & 1 == 1 {
            rem ^= u64::from(GENERATOR) << (bit - PARITY_BITS);
        }
    }
    rem as u32
}

/// Error pattern for every syndrome produced by one or two flipped bits; zero means none.
fn table() -> &'static [u64; 4096] {
    static TABLE: OnceLock<[u64; 4096]> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut t = [0u64; 4096];
        for i in 0..WORD_BITS {
            let e = 1u64 << i;
            t[syndrome(e) as usize] = e;
            for j in 0..i {
                let e2 = e | 1 << j;
                t[syndrome(e2) as usize] = e2;
            }
        }
        t
    })
}

/// Encodes 28 information bits into a systematic 40-bit codeword (information bits first).
pub fn encode(info: u32) -> u64 {
    let shifted = u64::from(info & ((1 << INFO_BITS) - 1)) << PARITY_BITS;
    shifted | u64::from(syndrome(shifted))
}

/// Checks a received 40-bit word and corrects it when possible.
pub fn correct(word: u64) -> EdacsWord {
    let s = syndrome(word);
    let (fixed, errors) = if s == 0 {
        (word, 0)
    } else {
        match table()[s as usize] {
            0 => return EdacsWord::bad(word),
            e => (word ^ e, e.count_ones() as u8),
        }
    };
    EdacsWord {
        data: (fixed >> PARITY_BITS) as u32,
        errors,
        ok: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flip(word: u64, bits: &[u32]) -> u64 {
        bits.iter().fold(word, |w, &b| w ^ 1 << b)
    }

    #[test]
    fn encodes_and_decodes_clean_words() {
        for info in [0, 1, 0x0FFF_FFFF, 0x0123_4567, 0x0ABC_DEF0] {
            let word = encode(info);
            assert_eq!(correct(word).data, info);
            let got = correct(word);
            assert!(got.ok);
            assert_eq!(got.errors, 0);
        }
    }

    #[test]
    fn corrects_every_single_and_double_bit_error() {
        for info in [0, 0x0FFF_FFFF, 0x0123_4567] {
            let word = encode(info);
            for i in 0..WORD_BITS {
                let got = correct(flip(word, &[i]));
                assert_eq!((got.data, got.errors, got.ok), (info, 1, true), "bit {i}");
                for j in 0..i {
                    let got = correct(flip(word, &[i, j]));
                    assert_eq!(
                        (got.data, got.errors, got.ok),
                        (info, 2, true),
                        "bits {i} and {j}"
                    );
                }
            }
        }
    }

    #[test]
    fn corrects_ten_thousand_random_payloads_with_two_errors() {
        let mut x = 0x2545_F491_4F6C_DD1Du64;
        for _ in 0..10_000 {
            let info = (x >> 16) as u32 & 0x0FFF_FFFF;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let word = encode(info);
            let a = (x % WORD_BITS as u64) as u32;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let b = (x % WORD_BITS as u64) as u32;
            let got = correct(flip(word, &[a, b]));
            assert!(got.ok && got.data == info, "payload {info:#x}");
        }
    }

    #[test]
    fn three_bit_errors_never_return_the_original_data() {
        // With minimum distance 5 a weight-3 pattern can share a syndrome with a weight-1 or
        // weight-2 one: the word then looks like another valid codeword. It can never be
        // corrected back to the original data, and the redundant copy in the frame exposes
        // the disagreement.
        let word = encode(0x0123_4567);
        let mut detected = 0;
        let mut aliased = 0;
        for i in 0..WORD_BITS {
            for j in 0..i {
                for k in 0..j {
                    let got = correct(flip(word, &[i, j, k]));
                    if got.ok {
                        assert_ne!(got.data, 0x0123_4567, "bits {i}, {j}, {k}");
                        aliased += 1;
                    } else {
                        detected += 1;
                    }
                }
            }
        }
        assert_eq!(detected + aliased, 40 * 39 * 38 / 6);
        assert!(detected > 8_000, "{detected} detected, {aliased} aliased");
    }

    #[test]
    fn rejects_random_words() {
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        let mut bad = 0;
        for _ in 0..1_000 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            bad += u32::from(!correct(x & ((1 << WORD_BITS) - 1)).ok);
        }
        // About 820 of the 4096 syndromes belong to a one- or two-bit pattern, so a random
        // word is accepted roughly 20% of the time; the rest must be rejected.
        assert!(bad > 700, "{bad} rejected out of 1000");
    }
}
