//! BCH(31,21) code with even parity of the POCSAG words: check and correction of up to two
//! bits, by syndrome.

use std::sync::OnceLock;

/// Generator polynomial: x¹⁰+x⁹+x⁸+x⁶+x⁵+x³+1.
const GENERATOR: u32 = 0b111_0110_1001;

/// Result of correcting a 32-bit word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Codeword {
    /// Valid word, with the corrected bits (0, 1 or 2, parity included).
    Ok { word: u32, corrected: u32 },
    /// More errors than the code can correct.
    Bad,
}

/// Remainder of the division by the generator of the 31 high bits of the word.
fn syndrome(cw31: u32) -> u32 {
    let mut rem = cw31;
    for bit in (10..31).rev() {
        if rem >> bit & 1 == 1 {
            rem ^= GENERATOR << (bit - 10);
        }
    }
    rem
}

/// For each syndrome, the one- or two-bit error (on the 31 protected bits) that produces it;
/// zero if none.
fn table() -> &'static [u32; 1024] {
    static TABLE: OnceLock<[u32; 1024]> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut t = [0u32; 1024];
        for i in 0..31 {
            let e = 1u32 << i;
            t[syndrome(e) as usize] = e;
            for j in 0..i {
                let e2 = e | 1 << j;
                t[syndrome(e2) as usize] = e2;
            }
        }
        t
    })
}

/// Checks a received word and, if possible, corrects it.
pub fn correct(word: u32) -> Codeword {
    let cw31 = word >> 1;
    let s = syndrome(cw31);
    let (fixed31, mut corrected) = if s == 0 {
        (cw31, 0)
    } else {
        match table()[s as usize] {
            0 => return Codeword::Bad,
            e => (cw31 ^ e, e.count_ones()),
        }
    };
    let parity = fixed31.count_ones() & 1;
    if parity != word & 1 {
        // Wrong parity is one more error: with two already corrected they would be three.
        if corrected == 2 {
            return Codeword::Bad;
        }
        corrected += 1;
    }
    Codeword::Ok {
        word: fixed31 << 1 | parity,
        corrected,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SYNC: u32 = 0x7CD2_15D8;
    const IDLE: u32 = 0x7A89_C197;

    #[test]
    fn standard_words_are_valid() {
        for w in [SYNC, IDLE] {
            assert_eq!(
                correct(w),
                Codeword::Ok {
                    word: w,
                    corrected: 0
                }
            );
        }
    }

    #[test]
    fn corrects_every_one_and_two_bit_error() {
        for i in 0..32 {
            assert_eq!(
                correct(IDLE ^ 1 << i),
                Codeword::Ok {
                    word: IDLE,
                    corrected: 1
                },
                "bit {i}"
            );
            for j in 0..i {
                assert_eq!(
                    correct(IDLE ^ 1 << i ^ 1 << j),
                    Codeword::Ok {
                        word: IDLE,
                        corrected: 2
                    },
                    "bit {i} and {j}"
                );
            }
        }
    }

    #[test]
    fn rejects_three_bit_errors_with_the_parity_bit() {
        // Two errors in the protected bits plus parity: correcting the two would give wrong
        // parity, so the word is discarded.
        assert_eq!(correct(IDLE ^ 0b1 ^ 1 << 5 ^ 1 << 20), Codeword::Bad);
    }

    #[test]
    fn rejects_most_random_words() {
        // With 3 errors in the protected bits the syndrome almost always falls outside the table.
        let mut bad = 0;
        let mut x = 0x1234_5678u32;
        for _ in 0..1000 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            bad += u32::from(correct(x) == Codeword::Bad);
        }
        assert!(bad > 400, "{bad} random words discarded out of 1000");
    }
}
