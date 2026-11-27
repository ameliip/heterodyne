//! Synchronization of the continuous downlink bursts: from the dibit sequence to the timeslots.
//!
//! Like `phy/tetra_burst_sync.c` of osmo-tetra: without lock the synchronization training (y)
//! is searched and the start of the burst lies 214 bits earlier; once locked, every 510 bits
//! there is a burst with the y training (at 214) or n/p (at 244). In addition to osmo-tetra:
//! a few wrong bits in the training are accepted; if the modem lost or added a symbol the
//! training is found one or two symbols earlier or later and the lock moves with it; an
//! unreadable timeslot does not lose the lock, which falls only after [`MAX_MISSES`]
//! timeslots in a row.

use super::burst::{
    Burst, BurstKind, MAX_SYNC_ERRORS, SLOT_BITS, SYNC_TRAINING_AT, TRAINING_Y, classify,
    freq_field_errors, mismatches,
};

/// Unreadable timeslots in a row after which the lock is searched from scratch.
pub const MAX_MISSES: u32 = 4;
/// Shifts of the burst start (in bits) tried when the training is not in its place, in
/// order of preference: one or two symbols lost or in excess.
const SLIPS: [i64; 4] = [-2, 2, -4, 4];
/// Timeslots before the lock that are read back: the normal bursts that arrived while a
/// synchronization burst was expected.
const LOOKBACK_SLOTS: u64 = 8;
/// Bits kept beyond what is needed before compacting the buffer.
const COMPACT_AT: usize = 8192;

/// Synchronization statistics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SyncStats {
    /// Bursts per type: synchronization, normal (n), normal split (p).
    pub sync: u64,
    pub normal: u64,
    pub split: u64,
    /// Timeslots locked but unreadable.
    pub lost: u64,
    /// Locks found (the first included).
    pub locks: u64,
    /// Locks shifted by one or two symbols.
    pub slips: u64,
    /// Bursts recovered by reading back the timeslots before the lock.
    pub recovered: u64,
    /// Wrong bits in the trainings, and in the frequency correction field of the
    /// synchronization bursts.
    pub training_errors: u64,
    pub freq_field_errors: u64,
}

impl SyncStats {
    pub fn bursts(&self) -> u64 {
        self.sync + self.normal + self.split
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum State {
    /// The y training is searched from the given absolute bit.
    Search { from: u64 },
    /// The next burst starts at the absolute bit `next`.
    Locked { next: u64, misses: u32 },
}

/// Burst synchronizer: receives one dibit at a time with its instant.
pub struct BurstSync {
    /// Received bits, the first is the absolute bit `base`.
    bits: Vec<u8>,
    /// Instant (in seconds) of each symbol: symbol `i` carries bits 2i and 2i+1.
    times: Vec<f64>,
    base: u64,
    state: State,
    slot: u64,
    stats: SyncStats,
}

impl Default for BurstSync {
    fn default() -> Self {
        Self::new()
    }
}

impl BurstSync {
    pub fn new() -> Self {
        BurstSync {
            bits: Vec::new(),
            times: Vec::new(),
            base: 0,
            state: State::Search { from: 0 },
            slot: 0,
            stats: SyncStats::default(),
        }
    }

    pub fn stats(&self) -> SyncStats {
        self.stats
    }

    /// True if the timeslots are locked.
    pub fn locked(&self) -> bool {
        matches!(self.state, State::Locked { .. })
    }

    /// One symbol: two bits (the first in the high bit) and its instant in seconds.
    pub fn push(&mut self, dibit: u8, at_s: f64, out: &mut Vec<Burst>) {
        self.bits.push(dibit >> 1 & 1);
        self.bits.push(dibit & 1);
        self.times.push(at_s);
        self.advance(out);
    }

    /// End of the stream: the last complete burst, without the margin for the shifts, is read
    /// in its place.
    pub fn finish(&mut self, out: &mut Vec<Burst>) {
        if let State::Locked { next, .. } = self.state
            && next >= self.base
            && self.end() >= next + SLOT_BITS as u64
        {
            let at = self.local(next);
            if let Some((kind, errors)) = classify(&self.bits[at..at + SLOT_BITS]) {
                self.emit(next, kind, errors, out);
                self.slot += 1;
                self.state = State::Locked {
                    next: next + SLOT_BITS as u64,
                    misses: 0,
                };
            }
        }
    }

    fn end(&self) -> u64 {
        self.base + self.bits.len() as u64
    }

    fn local(&self, abs: u64) -> usize {
        (abs - self.base) as usize
    }

    fn advance(&mut self, out: &mut Vec<Burst>) {
        loop {
            match self.state {
                State::Search { from } => {
                    let from = from.max(self.base);
                    let end = self.end();
                    let len = TRAINING_Y.len() as u64;
                    if end < from + len {
                        return;
                    }
                    // Only even positions: the training starts with a symbol.
                    let mut p = from + (from & 1);
                    let mut found = None;
                    while p + len <= end {
                        if mismatches(&self.bits, self.local(p), &TRAINING_Y) <= MAX_SYNC_ERRORS {
                            found = Some(p);
                            break;
                        }
                        p += 2;
                    }
                    match found {
                        Some(p) if p >= SYNC_TRAINING_AT as u64 => {
                            self.stats.locks += 1;
                            let next = p - SYNC_TRAINING_AT as u64;
                            self.look_back(next, out);
                            self.state = State::Locked { next, misses: 0 };
                        }
                        Some(p) => self.state = State::Search { from: p + 2 },
                        None => {
                            self.state = State::Search { from: p };
                            self.compact(p.saturating_sub(LOOKBACK_SLOTS * SLOT_BITS as u64));
                            return;
                        }
                    }
                }
                State::Locked { next, misses } => {
                    // The whole burst plus the margin for the shifts is needed.
                    if self.end() < next + SLOT_BITS as u64 + 4 {
                        return;
                    }
                    if next < self.base + 4 {
                        // Start already dropped (happens only right after the lock): skip
                        // this timeslot.
                        self.state = State::Locked {
                            next: next + SLOT_BITS as u64,
                            misses,
                        };
                        self.slot += 1;
                        continue;
                    }
                    let found = std::iter::once(0).chain(SLIPS).find_map(|s| {
                        let start = (next as i64 + s) as u64;
                        let at = self.local(start);
                        classify(&self.bits[at..]).map(|c| (start, c))
                    });
                    match found {
                        Some((start, (kind, errors))) => {
                            if start != next {
                                self.stats.slips += 1;
                            }
                            self.emit(start, kind, errors, out);
                            self.state = State::Locked {
                                next: start + SLOT_BITS as u64,
                                misses: 0,
                            };
                        }
                        None if misses + 1 >= MAX_MISSES => {
                            self.stats.lost += 1;
                            self.state = State::Search {
                                from: next.saturating_sub(SLOT_BITS as u64),
                            };
                        }
                        None => {
                            self.stats.lost += 1;
                            self.state = State::Locked {
                                next: next + SLOT_BITS as u64,
                                misses: misses + 1,
                            };
                        }
                    }
                    self.slot += 1;
                    let keep = match self.state {
                        State::Locked { next, .. } => next.saturating_sub(8),
                        State::Search { from } => from,
                    };
                    self.compact(keep);
                }
            }
        }
    }

    /// Reads back, from the oldest, the timeslots just before the synchronization burst just
    /// found at `next`, as long as they are recognizable bursts and still in the buffer.
    fn look_back(&mut self, next: u64, out: &mut Vec<Burst>) {
        let mut found = Vec::new();
        let mut later = next;
        for _ in 0..LOOKBACK_SLOTS {
            // During acquisition the modem may have lost or repeated a symbol: the shifts are
            // tried as well.
            let hit = std::iter::once(0).chain(SLIPS).find_map(|s| {
                let start = (later as i64 - SLOT_BITS as i64 + s).try_into().ok()?;
                if start < self.base {
                    return None;
                }
                classify(&self.bits[self.local(start)..]).map(|c| (start, c))
            });
            match hit {
                Some((start, (kind, errors))) => {
                    found.push((start, kind, errors));
                    later = start;
                }
                None => break,
            }
        }
        for (start, kind, errors) in found.into_iter().rev() {
            self.stats.recovered += 1;
            self.emit(start, kind, errors, out);
            self.slot += 1;
        }
    }

    fn emit(&mut self, start: u64, kind: BurstKind, errors: u32, out: &mut Vec<Burst>) {
        let at = self.local(start);
        let bits = self.bits[at..at + SLOT_BITS].to_vec();
        let freq = (kind == BurstKind::Sync).then(|| freq_field_errors(&bits));
        match kind {
            BurstKind::Sync => self.stats.sync += 1,
            BurstKind::Normal => self.stats.normal += 1,
            BurstKind::NormalSplit => self.stats.split += 1,
        }
        self.stats.training_errors += u64::from(errors);
        self.stats.freq_field_errors += u64::from(freq.unwrap_or(0));
        out.push(Burst {
            at_s: self.times[at / 2],
            kind,
            training_errors: errors,
            freq_field_errors: freq,
            slot: self.slot,
            bits,
        });
    }

    /// Drops the bits before the absolute bit `keep` (rounded to a symbol), if they are
    /// enough to be worth the copy.
    fn compact(&mut self, keep: u64) {
        let keep = keep.saturating_sub(SLOT_BITS as u64) & !1;
        if keep <= self.base || ((keep - self.base) as usize) < COMPACT_AT {
            return;
        }
        let drop = self.local(keep);
        self.bits.drain(..drop);
        self.times.drain(..drop / 2);
        self.base = keep;
    }
}

#[cfg(test)]
mod tests {
    use super::super::burst::{NORMAL_TRAINING_AT, TRAINING_N, TRAINING_P};
    use super::*;

    /// Pseudorandom bits.
    struct Bits(u64);
    impl Bits {
        fn next(&mut self) -> u8 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 40) as u8 & 1
        }
    }

    fn slot(kind: BurstKind, rng: &mut Bits) -> Vec<u8> {
        let mut b: Vec<u8> = (0..SLOT_BITS).map(|_| rng.next()).collect();
        match kind {
            BurstKind::Sync => {
                b[SYNC_TRAINING_AT..SYNC_TRAINING_AT + 38].copy_from_slice(&TRAINING_Y)
            }
            BurstKind::Normal => {
                b[NORMAL_TRAINING_AT..NORMAL_TRAINING_AT + 22].copy_from_slice(&TRAINING_N)
            }
            BurstKind::NormalSplit => {
                b[NORMAL_TRAINING_AT..NORMAL_TRAINING_AT + 22].copy_from_slice(&TRAINING_P)
            }
        }
        b
    }

    fn feed(sync: &mut BurstSync, bits: &[u8], out: &mut Vec<Burst>) {
        for (i, pair) in bits.chunks(2).enumerate() {
            sync.push(pair[0] << 1 | pair[1], i as f64, out);
        }
        sync.finish(out);
    }

    const KINDS: [BurstKind; 6] = [
        BurstKind::Normal,
        BurstKind::Sync,
        BurstKind::NormalSplit,
        BurstKind::Normal,
        BurstKind::NormalSplit,
        BurstKind::Sync,
    ];

    #[test]
    fn finds_the_sync_burst_then_follows_every_slot() {
        let mut rng = Bits(99);
        // Initial noise of 333 bits (odd: a split symbol must not count), then 60
        // timeslots.
        let mut bits: Vec<u8> = (0..334).map(|_| rng.next()).collect();
        let mut kinds = Vec::new();
        for i in 0..60 {
            let k = KINDS[i % KINDS.len()];
            kinds.push(k);
            bits.extend(slot(k, &mut rng));
        }
        let mut sync = BurstSync::new();
        let mut out = Vec::new();
        feed(&mut sync, &bits, &mut out);
        // The first synchronization burst is the second timeslot: it locks there and reads
        // the first back, but not the noise before it.
        assert_eq!(out.len(), 60);
        for (b, k) in out.iter().zip(&kinds) {
            assert_eq!(b.kind, *k);
            assert_eq!(b.training_errors, 0);
        }
        assert_eq!(out[1].at_s, (334 + SLOT_BITS) as f64 / 2.0);
        assert_eq!(out[1].bits, bits[334 + SLOT_BITS..334 + 2 * SLOT_BITS]);
        assert_eq!(out[0].at_s, 334.0 / 2.0);
        assert_eq!(out[5].slot - out[0].slot, 5);
        let s = sync.stats();
        assert_eq!((s.locks, s.lost, s.slips, s.recovered), (1, 0, 0, 1));
    }

    #[test]
    fn a_lost_symbol_moves_the_lock_and_a_bad_slot_does_not_drop_it() {
        let mut rng = Bits(5);
        let mut bits = Vec::new();
        for i in 0..40 {
            let k = KINDS[i % KINDS.len()];
            let mut s = slot(k, &mut rng);
            if i == 10 {
                // Unreadable training.
                for j in 0..8 {
                    s[NORMAL_TRAINING_AT + j] ^= 1;
                    s[SYNC_TRAINING_AT + j] ^= 1;
                }
            }
            if i == 20 {
                // A symbol lost by the modem at the start of the timeslot.
                s.drain(..2);
            }
            bits.extend(s);
        }
        let mut sync = BurstSync::new();
        let mut out = Vec::new();
        feed(&mut sync, &bits, &mut out);
        let s = sync.stats();
        assert_eq!(s.locks, 1);
        assert_eq!(s.lost, 1);
        assert_eq!(s.slips, 1);
        // All of them (the first read back after the lock), minus the unreadable one.
        assert_eq!(out.len(), 39);
        assert!(out.iter().all(|b| b.training_errors == 0));
    }

    #[test]
    fn noise_alone_never_locks() {
        let mut rng = Bits(1234);
        let bits: Vec<u8> = (0..400_000).map(|_| rng.next()).collect();
        let mut sync = BurstSync::new();
        let mut out = Vec::new();
        feed(&mut sync, &bits, &mut out);
        assert!(out.is_empty());
        // A false lock over 200 000 positions is possible but must dissolve by itself.
        assert!(sync.stats().locks <= 1);
    }
}
