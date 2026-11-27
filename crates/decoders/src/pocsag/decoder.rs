//! POCSAG state machine: batch sync, words and messages.

use heterodyne_dsp::modem::SyncSearch;

use super::bch::{Codeword, correct};
use super::message::Message;
use super::{IDLE, SYNC};

/// Wrong bits tolerated in the sync word, which has no correction of its own.
const SYNC_ERRORS: u32 = 2;
/// Words per batch: eight frames of two words.
const WORDS_PER_BATCH: usize = 16;
/// Bit slip tolerated between the end of a batch and the sync of the next one, for a
/// clock recovery that has gained or lost a few bits.
const SYNC_SLIP: u32 = 2;
/// Message words beyond which a message is closed anyway: over 2000
/// alphanumeric characters, more than a pager accepts.
const MAX_MESSAGE_WORDS: usize = 800;

/// Decoder counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Sync words locked.
    pub batches: u32,
    pub codewords: u32,
    /// Valid words that required a correction.
    pub corrected: u32,
    /// Words that cannot be corrected.
    pub bad: u32,
    pub messages: u32,
}

enum State {
    /// Looking for a sync word.
    Hunt,
    /// Inside a batch: current word and bits collected.
    Batch { index: usize, word: u32, bits: u32 },
    /// Batch finished: the sync of the next one must arrive within 32 ± [`SYNC_SLIP`] bits.
    Between { bits: u32 },
}

/// Streaming POCSAG decoder, one bit at a time.
pub struct PocsagDecoder {
    search: SyncSearch,
    state: State,
    /// Polarity of the last sync: the bits must be negated.
    inverted: bool,
    pending: Option<Message>,
    stats: Stats,
}

impl Default for PocsagDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl PocsagDecoder {
    pub fn new() -> Self {
        PocsagDecoder {
            search: SyncSearch::new(u64::from(SYNC), 32, SYNC_ERRORS),
            state: State::Hunt,
            inverted: false,
            pending: None,
            stats: Stats::default(),
        }
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// True while the decoder follows a transmission.
    pub fn in_sync(&self) -> bool {
        !matches!(self.state, State::Hunt)
    }

    /// Inserts a bit as it comes out of the receiver; the completed messages go to
    /// `out`.
    pub fn push(&mut self, bit: bool, out: &mut Vec<Message>) {
        let hit = self.search.push(bit);
        match &mut self.state {
            State::Hunt => {
                if let Some(hit) = hit {
                    self.start_batch(hit.inverted);
                }
            }
            State::Between { bits } => {
                *bits += 1;
                match hit {
                    Some(h) if h.inverted == self.inverted && *bits >= 32 - SYNC_SLIP => {
                        self.start_batch(h.inverted);
                    }
                    _ if *bits >= 32 + SYNC_SLIP => {
                        // The transmission is over: a message in progress is complete.
                        self.state = State::Hunt;
                        self.flush(out);
                    }
                    _ => {}
                }
            }
            State::Batch { index, word, bits } => {
                *word = *word << 1 | u32::from(bit != self.inverted);
                *bits += 1;
                if *bits == 32 {
                    let (frame, w) = (*index / 2, *word);
                    *index += 1;
                    *bits = 0;
                    if *index == WORDS_PER_BATCH {
                        self.state = State::Between { bits: 0 };
                    }
                    self.codeword(w, frame as u32, out);
                }
            }
        }
    }

    /// End of the stream: delivers the message possibly in progress.
    pub fn finish(&mut self, out: &mut Vec<Message>) {
        self.state = State::Hunt;
        self.flush(out);
    }

    fn start_batch(&mut self, inverted: bool) {
        self.inverted = inverted;
        self.stats.batches += 1;
        self.state = State::Batch {
            index: 0,
            word: 0,
            bits: 0,
        };
    }

    fn flush(&mut self, out: &mut Vec<Message>) {
        if let Some(m) = self.pending.take() {
            self.stats.messages += 1;
            out.push(m);
        }
    }

    fn codeword(&mut self, received: u32, frame: u32, out: &mut Vec<Message>) {
        self.stats.codewords += 1;
        match correct(received) {
            Codeword::Ok { word, corrected } => {
                self.stats.corrected += u32::from(corrected > 0);
                if word == IDLE {
                    self.flush(out);
                } else if word >> 31 == 0 {
                    self.flush(out);
                    self.pending = Some(Message {
                        address: (word >> 13 & 0x3_FFFF) << 3 | frame,
                        function: (word >> 11 & 3) as u8,
                        data: Vec::new(),
                        corrected_bits: corrected,
                        bad_codewords: 0,
                    });
                } else if let Some(m) = &mut self.pending {
                    m.corrected_bits += corrected;
                    append_data(m, word);
                    if m.data.len() >= 20 * MAX_MESSAGE_WORDS {
                        self.flush(out);
                    }
                }
                // A message word without an address (lost or never received) is discarded.
            }
            Codeword::Bad => {
                self.stats.bad += 1;
                // The word type is not reliable: inside a message it is kept as
                // data, so as not to shift the characters that follow.
                if let Some(m) = &mut self.pending {
                    m.bad_codewords += 1;
                    append_data(m, received);
                }
            }
        }
    }
}

fn append_data(m: &mut Message, word: u32) {
    m.data.extend((11..31).rev().map(|i| word >> i & 1 == 1));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pocsag::{Content, ContentMode};

    /// Minimal encoder, independent of the `heterodyne-sim` one: words built
    /// by searching the 10 check bits by trial.
    fn codeword(info21: u32) -> u32 {
        (0..1024u32)
            .map(|check| {
                let cw31 = info21 << 10 | check;
                cw31 << 1 | (cw31.count_ones() & 1)
            })
            .find(|w| {
                correct(*w)
                    == Codeword::Ok {
                        word: *w,
                        corrected: 0,
                    }
            })
            .unwrap()
    }

    fn word_bits(w: u32) -> impl Iterator<Item = bool> {
        (0..32).rev().map(move |i| w >> i & 1 == 1)
    }

    fn decode(bits: impl IntoIterator<Item = bool>) -> (Vec<Message>, Stats) {
        let mut d = PocsagDecoder::new();
        let mut out = Vec::new();
        for b in bits {
            d.push(b, &mut out);
        }
        d.finish(&mut out);
        (out, d.stats())
    }

    /// Batch with the address 8·`high` + 2 in frame 2 and "AB" alphanumeric.
    fn batch_words(high: u32) -> Vec<u32> {
        let mut w = vec![IDLE; 16];
        w[4] = codeword(high << 2 | 3);
        // 'A' = 1000001, 'B' = 0100001, ETX = 1100000 (from the least significant bit), then zeros.
        let data = 0b1000_0010_1000_0111_0000;
        w[5] = codeword(1 << 20 | data);
        w
    }

    fn transmission(words: &[u32], invert: bool) -> Vec<bool> {
        let mut bits: Vec<bool> = (0..576).map(|i| i % 2 == 0).collect();
        for batch in words.chunks(16) {
            bits.extend(word_bits(SYNC));
            for w in batch {
                bits.extend(word_bits(*w));
            }
        }
        bits.extend((0..200).map(|i| i % 3 == 0));
        bits.into_iter().map(|b| b != invert).collect()
    }

    #[test]
    fn decodes_a_message_in_both_polarities() {
        for invert in [false, true] {
            let (msgs, stats) = decode(transmission(&batch_words(1000), invert));
            assert_eq!(msgs.len(), 1);
            assert_eq!(msgs[0].address, 8002);
            assert_eq!(msgs[0].function, 3);
            assert_eq!(
                msgs[0].content(ContentMode::Auto),
                Content::Alpha("AB".into())
            );
            assert_eq!(stats.batches, 1);
            assert_eq!(stats.codewords, 16);
        }
    }

    #[test]
    fn corrects_errors_and_continues_messages_across_batches() {
        // Message that fills the first batch from frame 7 and continues in the second.
        let mut words = vec![IDLE; 32];
        words[14] = codeword(5 << 2 | 3);
        let digits = codeword(1 << 20 | 0b1000_0100_0010_0010_1100); // "1 2 4 4 3" at random
        words[15] = digits;
        words[16] = digits;
        let mut bits = transmission(&words, true);
        // Two errors in the first data word, one in the sync of the second batch.
        let first_data = 576 + 32 * 16;
        bits[first_data + 3] ^= true;
        bits[first_data + 20] ^= true;
        bits[576 + 32 * 17 + 7] ^= true;
        let (msgs, stats) = decode(bits);
        assert_eq!(msgs.len(), 1, "{stats:?}");
        assert_eq!(msgs[0].address, 5 * 8 + 7);
        assert_eq!(msgs[0].data.len(), 40);
        assert_eq!(msgs[0].corrected_bits, 2);
        assert_eq!(stats.batches, 2);
        assert_eq!(stats.corrected, 1);
    }

    #[test]
    fn a_damaged_word_keeps_its_place_in_the_message() {
        let mut words = batch_words(1);
        words[6] = codeword(1 << 20 | 0x12345);
        let mut bits = transmission(&words, false);
        let third = 576 + 32 * 7;
        for i in [1, 9, 17] {
            bits[third + i] ^= true;
        }
        let (msgs, stats) = decode(bits);
        assert_eq!(msgs[0].data.len(), 40);
        assert_eq!(msgs[0].bad_codewords, 1);
        assert_eq!(stats.bad, 1);
    }

    #[test]
    fn noise_alone_gives_nothing() {
        let mut x = 0x9E37_79B9u32;
        let noise = (0..200_000).map(move |_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x & 1 == 1
        });
        let (msgs, stats) = decode(noise);
        assert!(msgs.is_empty());
        assert!(stats.batches <= 1, "{stats:?}");
    }
}
