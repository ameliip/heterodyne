//! Block sync and error checking.
//!
//! The RDS stream is made of groups of 4 blocks (A, B, C or C', D), each of 16 data bits
//! plus 10 check bits. A different word is added to the check for each position
//! (offset): that is how one recognizes where a block starts and which block it is.

/// Generator polynomial of the code: x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1.
const GENERATOR: u32 = 0x5B9;
/// Offset words of blocks A, B, C, D and C'.
const OFFSETS: [u32; 5] = [0x0FC, 0x198, 0x168, 0x1B4, 0x350];
const BLOCK_BITS: u32 = 26;
const WORD_MASK: u32 = (1 << BLOCK_BITS) - 1;
/// Wrong blocks in a row beyond which sync is considered lost (3 groups).
const MAX_BAD_RUN: u32 = 12;
/// Maximum distance, in blocks, between the two valid blocks that give sync.
const ACQUIRE_SPAN: u64 = 3;

/// Remainder of the division of the 26-bit word by the generator. For a block without
/// errors it equals its offset word.
fn remainder(word: u32) -> u32 {
    let mut reg = 0;
    for i in (0..BLOCK_BITS).rev() {
        reg = (reg << 1) | ((word >> i) & 1);
        if reg & 0x400 != 0 {
            reg ^= GENERATOR;
        }
    }
    reg & 0x3FF
}

/// Builds the 26-bit block that carries `data` in the given position (0..=3, 4 = C').
/// Used to generate test signals.
#[cfg(test)]
pub(crate) fn encode_block(data: u16, offset: usize) -> u32 {
    let shifted = u32::from(data) << 10;
    shifted | (remainder(shifted) ^ OFFSETS[offset])
}

/// Position in the group (0 = A ... 3 = D) and C' variant of a valid word.
fn classify(word: u32) -> Option<(usize, bool)> {
    let rem = remainder(word);
    OFFSETS
        .iter()
        .position(|offset| *offset == rem)
        .map(|index| {
            if index == 4 {
                (2, true)
            } else {
                (index, false)
            }
        })
}

/// A received group. The blocks with errors are missing: the others are used anyway.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Group {
    /// Data of blocks A, B, C, D.
    pub blocks: [Option<u16>; 4],
    /// The third block arrived as C' (version B groups).
    pub c_prime: bool,
}

/// Finds the block boundaries in the bit stream and delivers the groups.
#[derive(Debug, Default)]
pub struct BlockSync {
    word: u32,
    bit_count: u64,
    synced: bool,
    /// Bits received since the last block boundary.
    bits_in_block: u32,
    /// Position in the group of the incoming block.
    expected: usize,
    bad_run: u32,
    group: Group,
    /// Last valid block seen out of sync: instant and position in the group.
    candidate: Option<(u64, usize)>,
    blocks_checked: u64,
    blocks_valid: u64,
}

impl BlockSync {
    pub fn is_synced(&self) -> bool {
        self.synced
    }

    /// Blocks checked and blocks without errors, counted while in sync.
    pub fn block_counts(&self) -> (u64, u64) {
        (self.blocks_checked, self.blocks_valid)
    }

    /// Accepts a bit; returns a group when its last block arrives, if at least
    /// one of its blocks is valid.
    pub fn push(&mut self, bit: bool) -> Option<Group> {
        self.word = ((self.word << 1) | u32::from(bit)) & WORD_MASK;
        self.bit_count += 1;
        if !self.synced {
            self.acquire();
            return None;
        }
        self.bits_in_block += 1;
        if self.bits_in_block < BLOCK_BITS {
            return None;
        }
        self.bits_in_block = 0;
        let index = self.expected;
        self.expected = (index + 1) % 4;
        self.blocks_checked += 1;
        match classify(self.word) {
            Some((found, c_prime)) if found == index => {
                self.group.blocks[index] = Some((self.word >> 10) as u16);
                if index == 2 {
                    self.group.c_prime = c_prime;
                }
                self.blocks_valid += 1;
                self.bad_run = 0;
            }
            _ => {
                self.bad_run += 1;
                if self.bad_run >= MAX_BAD_RUN {
                    self.synced = false;
                    self.candidate = None;
                    self.group = Group::default();
                    return None;
                }
            }
        }
        if index < 3 {
            return None;
        }
        let group = std::mem::take(&mut self.group);
        group.blocks.iter().any(Option::is_some).then_some(group)
    }

    /// Out of sync: two valid blocks at the right distance and in the right positions
    /// are enough to lock on.
    fn acquire(&mut self) {
        let Some((index, c_prime)) = classify(self.word) else {
            return;
        };
        let now = self.bit_count;
        let confirmed = self.candidate.is_some_and(|(at, previous)| {
            let distance = now - at;
            distance.is_multiple_of(u64::from(BLOCK_BITS)) && {
                let blocks = distance / u64::from(BLOCK_BITS);
                blocks <= ACQUIRE_SPAN && (previous + blocks as usize) % 4 == index
            }
        });
        self.candidate = Some((now, index));
        if !confirmed {
            return;
        }
        self.synced = true;
        self.bits_in_block = 0;
        self.bad_run = 0;
        self.expected = (index + 1) % 4;
        self.group = Group::default();
        self.group.blocks[index] = Some((self.word >> 10) as u16);
        self.group.c_prime = c_prime;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 0A group really received (88.9 MHz, PI 5219), word by word: it checks the
    /// code on data that does not come from our generator.
    const REAL_GROUP: [u32; 4] = [0x14865AD, 0x0152100, 0x33736B3, 0x0810CE7];

    fn push_word(sync: &mut BlockSync, word: u32) -> Option<Group> {
        (0..BLOCK_BITS)
            .rev()
            .filter_map(|i| sync.push((word >> i) & 1 == 1))
            .last()
    }

    #[test]
    fn real_blocks_pass_the_check_in_their_positions() {
        for (index, word) in REAL_GROUP.iter().enumerate() {
            assert_eq!(classify(*word), Some((index, false)), "block {index}");
        }
        assert_eq!(REAL_GROUP[0] >> 10, 0x5219);
        // A single wrong bit, in any position, is detected.
        for bit in 0..BLOCK_BITS {
            assert_ne!(classify(REAL_GROUP[0] ^ (1 << bit)), Some((0, false)));
        }
    }

    #[test]
    fn encoder_reproduces_the_real_blocks() {
        for (index, word) in REAL_GROUP.iter().enumerate() {
            assert_eq!(encode_block((word >> 10) as u16, index), *word);
        }
        assert_eq!(classify(encode_block(0x1234, 4)), Some((2, true)));
    }

    #[test]
    fn syncs_on_a_stream_and_delivers_groups() {
        let mut sync = BlockSync::default();
        // Some spurious bits first: the block boundary must be found.
        for bit in [true, false, true, true, false] {
            assert_eq!(sync.push(bit), None);
        }
        let mut groups = Vec::new();
        for _ in 0..3 {
            for word in REAL_GROUP {
                groups.extend(push_word(&mut sync, word));
            }
        }
        assert!(sync.is_synced());
        // The first group serves to lock on (blocks A and B): it arrives without block A.
        assert_eq!(groups.len(), 3);
        assert_eq!(groups[0].blocks[0], None);
        assert_eq!(groups[0].blocks[3], Some(0x2043));
        let whole = Group {
            blocks: [Some(0x5219), Some(0x0548), Some(0xCDCD), Some(0x2043)],
            c_prime: false,
        };
        assert_eq!(groups[1], whole);
        assert_eq!(groups[2], whole);
    }

    #[test]
    fn a_damaged_block_is_dropped_but_the_group_survives() {
        let mut sync = BlockSync::default();
        for word in REAL_GROUP {
            push_word(&mut sync, word);
        }
        let mut damaged = REAL_GROUP;
        damaged[2] ^= 0x40;
        let group = damaged
            .iter()
            .filter_map(|word| push_word(&mut sync, *word))
            .last()
            .unwrap();
        assert_eq!(
            group.blocks,
            [Some(0x5219), Some(0x0548), None, Some(0x2043)]
        );
        assert_eq!(sync.block_counts(), (6, 5));
    }

    #[test]
    fn loses_sync_on_garbage_and_finds_it_again() {
        let mut sync = BlockSync::default();
        for word in REAL_GROUP {
            push_word(&mut sync, word);
        }
        assert!(sync.is_synced());
        // Pseudo-random bits: no valid block.
        let mut state = 0x1234_5678u32;
        for _ in 0..26 * 40 {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            sync.push(state >> 31 == 1);
        }
        assert!(!sync.is_synced());
        let mut groups = 0;
        for _ in 0..2 {
            for word in REAL_GROUP {
                groups += usize::from(push_word(&mut sync, word).is_some());
            }
        }
        assert!(sync.is_synced());
        assert_eq!(groups, 2);
    }
}
