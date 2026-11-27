//! Continuous downlink TETRA bursts (ETSI EN 300 392-2, 9.4.4): 255 symbols, 510 bits per
//! timeslot, with the training sequences that recognize them.

/// Symbols per second.
pub const TETRA_BAUD: f64 = 18_000.0;
/// Roll-off of the root-raised-cosine filter.
pub const TETRA_ROLLOFF: f64 = 0.35;
/// Symbols and bits of a timeslot.
pub const SLOT_SYMBOLS: usize = 255;
pub const SLOT_BITS: usize = 2 * SLOT_SYMBOLS;
/// Position (in bits from the start of the burst) of the synchronization training (y) of the
/// synchronization burst and of the normal one (n or p) of the normal burst.
pub const SYNC_TRAINING_AT: usize = 214;
pub const NORMAL_TRAINING_AT: usize = 244;
/// Position of the frequency correction field in the synchronization burst.
pub const FREQ_FIELD_AT: usize = 14;

/// Normal training sequence 1 (n), 2 (p) and 3 (q): 22 bits (9.4.4.3.2).
pub const TRAINING_N: [u8; 22] = [
    1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0,
];
pub const TRAINING_P: [u8; 22] = [
    0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0,
];
pub const TRAINING_Q: [u8; 22] = [
    1, 0, 1, 1, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1,
];
/// Synchronization training sequence (y): 38 bits (9.4.4.3.4).
pub const TRAINING_Y: [u8; 38] = [
    1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1,
    1, 0, 0, 1, 1, 1,
];

/// Frequency correction field (9.4.4.3.1): 8 ones, 64 zeros, 8 ones.
pub fn freq_field_bit(i: usize) -> u8 {
    u8::from(!(8..72).contains(&i))
}

/// Maximum accepted errors: 4 out of 38 in the synchronization training, 3 out of 22 in the
/// normal one (n and p differ in 11 bits).
pub const MAX_SYNC_ERRORS: u32 = 4;
pub const MAX_NORMAL_ERRORS: u32 = 3;

/// Type of continuous downlink burst.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum BurstKind {
    /// Synchronization burst (SB): BSCH, AACH, second block (9.4.4.2.6).
    Sync,
    /// Normal burst with the n training: a single logical channel on both blocks.
    Normal,
    /// Normal burst with the p training: two logical channels (split block, "NDB_SF").
    NormalSplit,
}

impl BurstKind {
    /// Short name, as in osmo-tetra.
    pub fn label(self) -> &'static str {
        match self {
            BurstKind::Sync => "SB",
            BurstKind::Normal => "NDB",
            BurstKind::NormalSplit => "NDB_SF",
        }
    }

    pub fn from_label(label: &str) -> Option<BurstKind> {
        match label {
            "SB" => Some(BurstKind::Sync),
            "NDB" => Some(BurstKind::Normal),
            "NDB_SF" => Some(BurstKind::NormalSplit),
            _ => None,
        }
    }
}

/// Bits differing between `bits[at..]` and `seq`; `u32::MAX` if the bits are not enough.
pub fn mismatches(bits: &[u8], at: usize, seq: &[u8]) -> u32 {
    match bits.get(at..at + seq.len()) {
        Some(part) => part.iter().zip(seq).filter(|(a, b)| a != b).count() as u32,
        None => u32::MAX,
    }
}

/// Recognizes a burst from its first 510 bits (or more): kind and training errors, or
/// `None`. Between n and p the one with fewer errors wins.
pub fn classify(bits: &[u8]) -> Option<(BurstKind, u32)> {
    let y = mismatches(bits, SYNC_TRAINING_AT, &TRAINING_Y);
    let n = mismatches(bits, NORMAL_TRAINING_AT, &TRAINING_N);
    let p = mismatches(bits, NORMAL_TRAINING_AT, &TRAINING_P);
    // Errors proportional to the threshold, to compare trainings of different lengths.
    let mut best: Option<(BurstKind, u32, f64)> = None;
    for (kind, e, max) in [
        (BurstKind::Sync, y, MAX_SYNC_ERRORS),
        (BurstKind::Normal, n, MAX_NORMAL_ERRORS),
        (BurstKind::NormalSplit, p, MAX_NORMAL_ERRORS),
    ] {
        if e > max {
            continue;
        }
        let score = f64::from(e) / f64::from(max + 1);
        if best.is_none_or(|b| score < b.2) {
            best = Some((kind, e, score));
        }
    }
    best.map(|(k, e, _)| (k, e))
}

/// Errors in the frequency correction field of a synchronization burst.
pub fn freq_field_errors(bits: &[u8]) -> u32 {
    (0..80)
        .filter(|&i| {
            bits.get(FREQ_FIELD_AT + i)
                .is_none_or(|&b| b != freq_field_bit(i))
        })
        .count() as u32
}

/// A received burst.
#[derive(Debug, Clone, PartialEq)]
pub struct Burst {
    /// Instant of the first symbol, in seconds from the start of the stream.
    pub at_s: f64,
    pub kind: BurstKind,
    /// Bits differing in the training sequence.
    pub training_errors: u32,
    /// Synchronization bursts only: bits differing in the frequency correction field
    /// (80 known bits).
    pub freq_field_errors: Option<u32>,
    /// Timeslots counted from lock (lost ones included): the real timeslot number (TN)
    /// arrives with the BSCH, in block 37.
    pub slot: u64,
    /// The 510 bits of the burst, one per byte (0 or 1), in transmission order.
    pub bits: Vec<u8>,
}

impl Burst {
    /// The bits in hexadecimal, four per digit (the last two padded with zeros).
    pub fn hex(&self) -> String {
        self.bits
            .chunks(4)
            .map(|c| {
                let v = c
                    .iter()
                    .enumerate()
                    .fold(0u32, |a, (i, b)| a | u32::from(*b) << (3 - i));
                char::from_digit(v, 16)
                    .expect("quattro bit")
                    .to_ascii_uppercase()
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slot_with(at: usize, seq: &[u8]) -> Vec<u8> {
        let mut bits = vec![0u8; SLOT_BITS];
        bits[at..at + seq.len()].copy_from_slice(seq);
        bits
    }

    #[test]
    fn training_sequences_are_far_apart() {
        let d = |a: &[u8], b: &[u8]| a.iter().zip(b).filter(|(x, y)| x != y).count();
        assert_eq!(d(&TRAINING_N, &TRAINING_P), 11);
        assert_eq!(d(&TRAINING_N, &TRAINING_Q), 15);
        assert_eq!(d(&TRAINING_P, &TRAINING_Q), 12);
    }

    #[test]
    fn bursts_are_classified_by_their_training() {
        let sb = slot_with(SYNC_TRAINING_AT, &TRAINING_Y);
        assert_eq!(classify(&sb), Some((BurstKind::Sync, 0)));
        let mut ndb = slot_with(NORMAL_TRAINING_AT, &TRAINING_N);
        assert_eq!(classify(&ndb), Some((BurstKind::Normal, 0)));
        ndb[NORMAL_TRAINING_AT + 3] ^= 1;
        ndb[NORMAL_TRAINING_AT + 9] ^= 1;
        assert_eq!(classify(&ndb), Some((BurstKind::Normal, 2)));
        let split = slot_with(NORMAL_TRAINING_AT, &TRAINING_P);
        assert_eq!(classify(&split), Some((BurstKind::NormalSplit, 0)));
        let mut bad = split.clone();
        for i in [0, 5, 10, 15] {
            bad[NORMAL_TRAINING_AT + i] ^= 1;
        }
        assert_eq!(classify(&bad), None);
    }

    #[test]
    fn frequency_field_is_eight_ones_sixty_four_zeros_eight_ones() {
        let f: Vec<u8> = (0..80).map(freq_field_bit).collect();
        assert_eq!(f.iter().filter(|&&b| b == 1).count(), 16);
        assert_eq!(&f[..8], &[1; 8]);
        assert_eq!(&f[72..], &[1; 8]);
        let mut bits = vec![0u8; SLOT_BITS];
        bits[FREQ_FIELD_AT..FREQ_FIELD_AT + 80].copy_from_slice(&f);
        assert_eq!(freq_field_errors(&bits), 0);
        bits[FREQ_FIELD_AT + 40] = 1;
        assert_eq!(freq_field_errors(&bits), 1);
    }

    #[test]
    fn hex_pads_the_last_two_bits() {
        let mut bits = vec![0u8; SLOT_BITS];
        bits[0] = 1;
        bits[509] = 1;
        let b = Burst {
            at_s: 0.0,
            kind: BurstKind::Sync,
            training_errors: 0,
            freq_field_errors: None,
            slot: 0,
            bits,
        };
        let h = b.hex();
        assert_eq!(h.len(), 128);
        assert!(h.starts_with('8'));
        assert!(h.ends_with('4'));
    }
}
