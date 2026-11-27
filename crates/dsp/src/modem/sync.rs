//! Search for a known word in the bit stream: frame sync or preamble.

/// Result of [`SyncSearch::push`]: the word ends on the bit just inserted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyncHit {
    /// The word arrived with all bits negated: the two frequencies are swapped relative
    /// to the expected convention, and the bits that follow must be negated too.
    pub inverted: bool,
    /// Bits different from the expected word.
    pub errors: u32,
}

/// Compares the last received bits with a word up to 64 bits long, in both polarities and
/// tolerating a few errors.
///
/// To find an alternating preamble it is enough to search for the word `0xAAAA…`: the
/// reported polarity then depends on the phase and has no meaning.
pub struct SyncSearch {
    word: u64,
    mask: u64,
    bits: u32,
    max_errors: u32,
    shift: u64,
    /// Bits seen, saturating at `bits`: before that there is no whole word to compare.
    filled: u32,
}

impl SyncSearch {
    /// `word` holds the word right-aligned, first transmitted bit most significant.
    pub fn new(word: u64, bits: u32, max_errors: u32) -> Self {
        assert!((1..=64).contains(&bits), "word of 1 to 64 bits, not {bits}");
        assert!(
            max_errors < bits / 2,
            "with {max_errors} errors on {bits} bits the two polarities are confused"
        );
        let mask = if bits == 64 {
            u64::MAX
        } else {
            (1 << bits) - 1
        };
        SyncSearch {
            word: word & mask,
            mask,
            bits,
            max_errors,
            shift: 0,
            filled: 0,
        }
    }

    pub fn bits(&self) -> u32 {
        self.bits
    }

    #[inline]
    pub fn push(&mut self, bit: bool) -> Option<SyncHit> {
        self.shift = (self.shift << 1 | u64::from(bit)) & self.mask;
        if self.filled < self.bits {
            self.filled += 1;
            if self.filled < self.bits {
                return None;
            }
        }
        let errors = (self.shift ^ self.word).count_ones();
        if errors <= self.max_errors {
            Some(SyncHit {
                inverted: false,
                errors,
            })
        } else if self.bits - errors <= self.max_errors {
            Some(SyncHit {
                inverted: true,
                errors: self.bits - errors,
            })
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WORD: u64 = 0x7CD2_15D8;

    fn feed(
        search: &mut SyncSearch,
        bits: impl IntoIterator<Item = bool>,
    ) -> Vec<(usize, SyncHit)> {
        bits.into_iter()
            .enumerate()
            .filter_map(|(i, b)| search.push(b).map(|hit| (i, hit)))
            .collect()
    }

    fn word_bits(word: u64, n: u32) -> impl Iterator<Item = bool> {
        (0..n).rev().map(move |i| word >> i & 1 == 1)
    }

    #[test]
    fn finds_the_word_where_it_ends() {
        let mut search = SyncSearch::new(WORD, 32, 0);
        let stream = (0..40)
            .map(|i| i % 2 == 0)
            .chain(word_bits(WORD, 32))
            .chain([true, false, false]);
        let hits = feed(&mut search, stream);
        assert_eq!(
            hits,
            [(
                71,
                SyncHit {
                    inverted: false,
                    errors: 0
                }
            )]
        );
    }

    #[test]
    fn tolerates_errors_and_recognises_the_inverted_word() {
        let mut search = SyncSearch::new(WORD, 32, 2);
        let hits = feed(&mut search, word_bits(WORD ^ 0x0001_0100, 32));
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].1.errors, 2);
        assert!(!hits[0].1.inverted);

        let mut search = SyncSearch::new(WORD, 32, 2);
        let hits = feed(&mut search, word_bits(!WORD ^ 0x8000_0000, 32));
        assert_eq!(
            hits[0].1,
            SyncHit {
                inverted: true,
                errors: 1
            }
        );

        let mut search = SyncSearch::new(WORD, 32, 2);
        assert!(feed(&mut search, word_bits(WORD ^ 0x0101_0100, 32)).is_empty());
    }

    #[test]
    fn does_not_match_before_a_whole_word_has_arrived() {
        // A word of all zeros must not "find itself" in the initial register state.
        let mut search = SyncSearch::new(0, 8, 0);
        let hits = feed(&mut search, [false; 10]);
        assert_eq!(hits.iter().map(|h| h.0).collect::<Vec<_>>(), [7, 8, 9]);
        let mut search = SyncSearch::new(u64::MAX, 64, 0);
        assert_eq!(feed(&mut search, [true; 64]).len(), 1);
    }
}
