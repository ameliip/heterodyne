//! FLEX word correction: BCH(31,21) by syndrome, up to two erroneous bits.
//!
//! Bit `i` of a word is the `i`-th received one: bits 0-20 are the information, 21-30 the
//! check, 31 the even parity. Parity is not used to correct, but it rejects the two-bit
//! corrections that leave the word with odd parity: there the errors were at least three
//! and the correction would have given a valid but wrong word (multimon-ng ignores it).

use std::sync::OnceLock;

/// Generator polynomial: x¹⁰+x⁹+x⁸+x⁶+x⁵+x³+1.
const GENERATOR: u32 = 0b111_0110_1001;

/// Remainder of the division by the generator, with the first received bit as the highest
/// degree coefficient.
fn syndrome(word: u32) -> u32 {
    let mut rem = 0u32;
    for i in 0..31 {
        rem = rem << 1 | (word >> i & 1);
        if rem & 1 << 10 != 0 {
            rem ^= GENERATOR;
        }
    }
    rem
}

/// Error (one or two bits) for each syndrome; zero where the syndrome does not come from
/// one or two errors.
fn table() -> &'static [u32; 1024] {
    static TABLE: OnceLock<[u32; 1024]> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut t = [0u32; 1024];
        for i in 0..31 {
            t[syndrome(1 << i) as usize] = 1 << i;
            for j in i + 1..31 {
                let e = 1 << i | 1 << j;
                t[syndrome(e) as usize] = e;
            }
        }
        t
    })
}

/// Corrects a received word: the 21 information bits and how many bits were corrected, or
/// `None` if there are more than two errors (or the word cannot be corrected).
pub fn correct(word: u32) -> Option<(u32, u32)> {
    let s = syndrome(word);
    if s == 0 {
        return Some((word & 0x1F_FFFF, 0));
    }
    let e = table()[s as usize];
    if e == 0 {
        return None;
    }
    let fixed = word ^ e;
    if e.count_ones() == 2 && fixed.count_ones() % 2 == 1 {
        return None;
    }
    Some((fixed & 0x1F_FFFF, e.count_ones()))
}

/// The 4-bit check of BIW, FIW and vectors: the sum of the 4-bit groups (and of bit 20)
/// must give 15.
pub fn checksum_ok(info: u32) -> bool {
    let sum = (0..5).map(|i| info >> (4 * i) & 0xF).sum::<u32>() + (info >> 20 & 1);
    sum & 0xF == 0xF
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_sim::flex_codeword;

    #[test]
    fn corrects_up_to_two_errors_in_the_encoder_words() {
        let mut x = 0x1234_5678u32;
        for _ in 0..300 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            let info = x & 0x1F_FFFF;
            let cw = flex_codeword(info);
            assert_eq!(correct(cw), Some((info, 0)));
            let i = x >> 21 & 31;
            let j = (x >> 26) % 31;
            if i < 31 {
                assert_eq!(correct(cw ^ 1 << i), Some((info, 1)));
                if j != i {
                    assert_eq!(correct(cw ^ 1 << i ^ 1 << j), Some((info, 2)));
                    // Two errors plus parity: at least three, not corrected.
                    assert_eq!(correct(cw ^ 1 << i ^ 1 << j ^ 1 << 31), None);
                }
            }
            // Parity does not count.
            assert_eq!(correct(cw ^ 1 << 31), Some((info, 0)));
        }
    }

    #[test]
    fn three_errors_are_not_silently_accepted_as_the_right_word() {
        let cw = flex_codeword(0x0A_5A5A);
        let mut wrong = 0;
        for i in 0..29 {
            let bad = cw ^ (0b111 << i);
            if correct(bad).is_some_and(|(info, _)| info == 0x0A_5A5A) {
                wrong += 1;
            }
        }
        assert_eq!(wrong, 0);
    }

    #[test]
    fn checksum_of_a_known_vector() {
        // tinyflex alphanumeric vector: type 5, start 3, 5 words.
        let info = 5 << 4 | 3 << 7 | 5 << 14;
        let sum = (info >> 4 & 0xF) + (info >> 8 & 0xF) + (info >> 12 & 0xF) + (info >> 16 & 0xF);
        let with = info | (!sum & 0xF);
        assert!(checksum_ok(with));
        assert!(!checksum_ok(with ^ 1 << 9));
    }
}
