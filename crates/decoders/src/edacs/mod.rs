//! EDACS control channel: 48-bit sync, 240-bit payload de-interleaved into six 40-bit words
//! in pairs A,A,B,B,C,C, each protected by BCH(40,28).
//!
//! [`EdacsDecoder`] works one bit at a time, as bits come out of the FSK receiver (bit 1 =
//! high frequency), and finds the polarity from the sync word.

mod bch;
mod ccw;
mod imbe;
mod provoice;
mod receiver;

pub use bch::{EdacsWord, INFO_BITS, PARITY_BITS, WORD_BITS, correct, encode};
pub use ccw::{
    ADDRESS_BITS, COMMAND_BITS, COMMAND_SHIFT, CcwWord, EdacsEvent, EdacsMessage, EdacsService,
    LCN_BITS, LCN_MAX, LCN_SHIFT, MessageParser, MessageStats, STATUS_BITS, STATUS_MAX,
    STATUS_SHIFT, WordCount, opcode, opcode_name, word_count,
};
pub use imbe::{
    FrameStatus, IMBE_BAND_EDGES_HZ, IMBE_BANDS, IMBE_CODEWORD_BITS, IMBE_FRAME_S,
    IMBE_FRAME_SAMPLES, IMBE_INFO_BITS, IMBE_MAX_FRAME_ERRORS, IMBE_MAX_REPEATS, IMBE_RATE_HZ,
    IMBE_SUPERFRAME_FRAMES, IMBE_SUPERFRAME_S, ImbeDecoder, ImbeFec, ImbeParams, ImbeStats,
    ImbeSynthesizer, band_of, gain_index, gain_linear, pitch_hz, pitch_index,
};
pub use provoice::{
    PROVOICE_FRAME_BITS, PROVOICE_FRAME_S, PROVOICE_SUPERFRAME_FRAMES, PROVOICE_SYNC,
    PROVOICE_SYNC_BITS, PROVOICE_SYNC_ERRORS, ProVoiceFrame, ProVoiceReceiver, ProVoiceStats,
};
pub use receiver::{EdacsBaudRate, EdacsReceiver, Received};

use heterodyne_dsp::modem::SyncSearch;

/// Framing sync word. The inverted word is accepted too.
pub const SYNC: u64 = 0x5555_5712_5555;
/// Length of the sync word, in bits.
pub const SYNC_BITS: u32 = 48;
/// Words carried by a payload, in transmission order (A, A, B, B, C, C).
pub const WORDS: usize = 6;
/// Words after removing the redundant copies.
pub const DISTINCT_WORDS: usize = 3;
/// Payload length, in bits.
pub const PAYLOAD_BITS: usize = WORDS * WORD_BITS as usize;
/// Frame length, in bits: 48 sync + 240 payload.
pub const FRAME_BITS: usize = SYNC_BITS as usize + PAYLOAD_BITS;
/// Wrong sync bits tolerated.
pub const SYNC_ERRORS: u32 = 3;

/// One frame as received, before the redundant copies are reconciled.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdacsFrame {
    /// The six decoded words, in transmission order: A, A, B, B, C, C.
    pub words: [EdacsWord; WORDS],
    /// The sync arrived inverted, so the whole frame was inverted too.
    pub inverted: bool,
    /// Sync bits that differed from the expected word.
    pub sync_errors: u8,
}

impl EdacsFrame {
    /// The three words A, B and C, reconciled between their copies.
    ///
    /// Two valid copies with different data are a conflict and the word is marked bad, as
    /// are two uncorrectable copies.
    pub fn distinct(&self) -> [EdacsWord; DISTINCT_WORDS] {
        [
            merge(self.words[0], self.words[1]),
            merge(self.words[2], self.words[3]),
            merge(self.words[4], self.words[5]),
        ]
    }
}

fn merge(a: EdacsWord, b: EdacsWord) -> EdacsWord {
    match (a.ok, b.ok) {
        (true, true) if a.data == b.data => EdacsWord {
            data: a.data,
            errors: a.errors.min(b.errors),
            ok: true,
        },
        (true, false) => a,
        (false, true) => b,
        _ => EdacsWord {
            data: a.data,
            errors: 3,
            ok: false,
        },
    }
}

/// Counters, one per distinct word (A, B and C).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    pub frames: u32,
    /// Valid words that needed no correction.
    pub words_ok: u32,
    /// Valid words that needed one or two corrections.
    pub words_corrected: u32,
    /// Words that could not be recovered, including disagreeing copies.
    pub words_failed: u32,
}

enum State {
    Hunt,
    Payload {
        index: usize,
        words: [u64; WORDS],
        inverted: bool,
        sync_errors: u8,
    },
}

/// Streaming EDACS decoder, one bit at a time.
pub struct EdacsDecoder {
    search: SyncSearch,
    state: State,
    stats: Stats,
}

impl Default for EdacsDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl EdacsDecoder {
    pub fn new() -> Self {
        EdacsDecoder {
            search: SyncSearch::new(SYNC, SYNC_BITS, SYNC_ERRORS),
            state: State::Hunt,
            stats: Stats::default(),
        }
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// True while a payload is being collected.
    pub fn in_sync(&self) -> bool {
        !matches!(self.state, State::Hunt)
    }

    /// Pushes a bit as it comes out of the receiver; completed frames go to `out`.
    pub fn push(&mut self, bit: bool, out: &mut Vec<EdacsFrame>) {
        let hit = self.search.push(bit);
        if matches!(self.state, State::Hunt) {
            if let Some(hit) = hit {
                self.state = State::Payload {
                    index: 0,
                    words: [0; WORDS],
                    inverted: hit.inverted,
                    sync_errors: hit.errors as u8,
                };
            }
            return;
        }
        let (complete, words, inverted, sync_errors) = match &mut self.state {
            State::Hunt => unreachable!(),
            State::Payload {
                index,
                words,
                inverted,
                sync_errors,
            } => {
                let value = bit != *inverted;
                let i = *index / WORDS;
                words[*index % WORDS] |= u64::from(value) << (WORD_BITS - 1 - i as u32);
                *index += 1;
                (*index == PAYLOAD_BITS, *words, *inverted, *sync_errors)
            }
        };
        if complete {
            self.state = State::Hunt;
            self.frame(words, inverted, sync_errors, out);
        }
    }

    /// End of stream: an incomplete frame is discarded.
    pub fn finish(&mut self) {
        self.state = State::Hunt;
    }

    fn frame(
        &mut self,
        words: [u64; WORDS],
        inverted: bool,
        sync_errors: u8,
        out: &mut Vec<EdacsFrame>,
    ) {
        let frame = EdacsFrame {
            words: words.map(correct),
            inverted,
            sync_errors,
        };
        self.stats.frames += 1;
        for word in frame.distinct() {
            if !word.ok {
                self.stats.words_failed += 1;
            } else if word.errors == 0 {
                self.stats.words_ok += 1;
            } else {
                self.stats.words_corrected += 1;
            }
        }
        out.push(frame);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn word_bits(word: u64, n: u32) -> impl Iterator<Item = bool> {
        (0..n).rev().map(move |i| word >> i & 1 == 1)
    }

    fn transmission(a: u32, b: u32, c: u32) -> Vec<bool> {
        let words = [
            encode(a),
            encode(a),
            encode(b),
            encode(b),
            encode(c),
            encode(c),
        ];
        let mut bits: Vec<bool> = word_bits(SYNC, SYNC_BITS).collect();
        // Payload bit i is bit i/6 of word i%6, most significant bit first.
        bits.extend(
            (0..PAYLOAD_BITS)
                .map(|i| words[i % WORDS] >> (WORD_BITS - 1 - (i / WORDS) as u32) & 1 == 1),
        );
        bits
    }

    /// Position in the payload of bit `bit` of the transmission word `word`.
    fn at(word: usize, bit: u32) -> usize {
        SYNC_BITS as usize + bit as usize * WORDS + word
    }

    fn decode(bits: impl IntoIterator<Item = bool>) -> (Vec<EdacsFrame>, Stats) {
        let mut d = EdacsDecoder::new();
        let mut out = Vec::new();
        for b in bits {
            d.push(b, &mut out);
        }
        d.finish();
        (out, d.stats())
    }

    fn distinct(frame: &EdacsFrame) -> [u32; DISTINCT_WORDS] {
        let w = frame.distinct();
        assert!(w.iter().all(|w| w.ok), "{w:?}");
        [w[0].data, w[1].data, w[2].data]
    }

    #[test]
    fn deinterleaves_and_decodes_a_frame_in_both_polarities() {
        let (a, b, c) = (0x0012_3456, 0x00AB_CDEF, 0x0076_5432);
        for invert in [false, true] {
            let mut bits = transmission(a, b, c);
            if invert {
                bits.iter_mut().for_each(|b| *b = !*b);
            }
            let (frames, stats) = decode(bits);
            assert_eq!(frames.len(), 1);
            assert_eq!(frames[0].inverted, invert);
            assert_eq!(frames[0].sync_errors, 0);
            assert_eq!(distinct(&frames[0]), [a, b, c]);
            assert_eq!(
                stats,
                Stats {
                    frames: 1,
                    words_ok: 3,
                    words_corrected: 0,
                    words_failed: 0
                }
            );
        }
    }

    #[test]
    fn one_damaged_copy_leaves_the_word_good() {
        let (a, b, c) = (0x0012_3456, 0x00AB_CDEF, 0x0076_5432);
        let mut bits = transmission(a, b, c);
        // Two errors in the first copy of A and one in the second copy of B.
        bits[at(0, 3)] ^= true;
        bits[at(0, 7)] ^= true;
        bits[at(3, 20)] ^= true;
        let (frames, stats) = decode(bits);
        assert_eq!(distinct(&frames[0]), [a, b, c]);
        assert_eq!(stats.words_ok, 3);
        assert_eq!(stats.words_corrected, 0);
        assert_eq!(stats.words_failed, 0);
    }

    #[test]
    fn two_errors_in_both_copies_are_reconciled() {
        let (a, b, c) = (0x0012_3456, 0x00AB_CDEF, 0x0076_5432);
        let mut bits = transmission(a, b, c);
        // One error in each copy of C: both need a correction but agree.
        bits[at(4, 39)] ^= true;
        bits[at(5, 0)] ^= true;
        let (frames, stats) = decode(bits);
        assert_eq!(distinct(&frames[0]), [a, b, c]);
        assert_eq!(stats.words_corrected, 1);
    }

    #[test]
    fn an_uncorrectable_copy_falls_back_to_its_twin() {
        let (a, b, c) = (0x0012_3456, 0x00AB_CDEF, 0x0076_5432);
        let triple = rejected_triple(encode(a));
        let mut bits = transmission(a, b, c);
        for &i in &triple {
            bits[at(0, i)] ^= true;
        }
        let (frames, stats) = decode(bits);
        assert_eq!(distinct(&frames[0]), [a, b, c]);
        assert_eq!(stats.words_ok, 3);
        assert_eq!(stats.words_failed, 0);
    }

    #[test]
    fn three_bit_errors_are_not_reported_as_good() {
        let (a, b, c) = (0x0012_3456, 0x00AB_CDEF, 0x0076_5432);
        let triple = rejected_triple(encode(a));
        let mut bits = transmission(a, b, c);
        for &i in &triple {
            bits[at(0, i)] ^= true;
            bits[at(1, i)] ^= true;
        }
        let (frames, stats) = decode(bits);
        assert!(!frames[0].distinct()[0].ok);
        assert_eq!(stats.words_failed, 1);
        assert_eq!(stats.words_ok, 2);
    }

    /// Three bit positions that the BCH decoder refuses for `word`.
    fn rejected_triple(word: u64) -> [u32; 3] {
        (0..WORD_BITS)
            .tuple_triples()
            .find(|&[i, j, k]| !correct(word ^ 1u64 << i ^ 1u64 << j ^ 1u64 << k).ok)
            .unwrap()
    }

    #[test]
    fn noise_alone_gives_no_frame() {
        let mut x = 0x9E37_79B9u32;
        let noise = (0..200_000).map(move |_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x & 1 == 1
        });
        let (frames, stats) = decode(noise);
        assert!(frames.is_empty(), "{stats:?}");
    }

    /// Small helper to iterate three-position combinations on 40 bits.
    trait Triples {
        fn tuple_triples(self) -> impl Iterator<Item = [u32; 3]>;
    }

    impl Triples for std::ops::Range<u32> {
        fn tuple_triples(self) -> impl Iterator<Item = [u32; 3]> {
            let end = self.end;
            self.flat_map(move |i| {
                ((i + 1)..end).flat_map(move |j| ((j + 1)..end).map(move |k| [i, j, k]))
            })
        }
    }
}
