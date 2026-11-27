//! Reassembly of multi-block ACARS messages (ETB).
//!
//! A long message travels in several blocks: all but the last end with ETB, the last with
//! ETX. The check of an ARINC 702 message (and the meaning of many fields) is valid only on
//! the whole text, so `Message::content()` must be called on the joined message.
//!
//! The rules are those of acarsdec, which uses the libacars reassembly
//! (`la_reasm_fragment_add` in `reassembly.c`, called by `outputmsg` in `output.c`):
//!
//! - **key**: registration, label and, in downlinks, the first three characters of the
//!   message number (in downlinks the last one is the block letter; in uplinks the key has
//!   no number);
//! - **sequence**: in downlinks the block letter (`A` = 0, `B` = 1...) must start at `A` and
//!   advance by one; in uplinks it is the block id (`A`...), it can start at any letter and
//!   restarts from `A` after `Z` (category A, mode `2`) or after `W` (category B);
//! - **end**: the first block without ETB completes the message;
//! - **maximum time** from the first block: 660 s in downlinks, 90 s in uplinks;
//! - a repeated block (same letter) or a hole in the sequence makes the message expire.
//!
//! Deliberate differences from acarsdec, which prints every block as it arrives and in
//! addition the joined message at the end:
//!
//! - here blocks with ETB stay **waiting** and do not come out on their own: only one message
//!   comes out, the joined block. A block left without a follow-up (time expired, hole, end of
//!   the signal) comes out as it is, as before reassembly;
//! - a repeated block with the same text as one waiting is a retransmission and is dropped; a
//!   block with a letter already seen but different text (a new message with the same key)
//!   makes the waiting blocks come out as they were and restarts, while libacars marks it as
//!   a duplicate;
//! - the text of the blocks is joined as it is: acarsdec first strips the sublabel of an H1
//!   (`#DFB`, `- #DF`), here it stays because `Message::content()` needs it.
//!
//! The joined message has the fields of the first block (mode, registration, label, block
//! id, number, flight), the text of all of them, `etb` false and the sum of the corrected bits.

use super::{Message, Received};

/// Maximum time, from the first block, for aircraft-to-ground messages, in seconds
/// (acarsdec: `acars_reasm_timeout_downlink`).
pub const DOWNLINK_TIMEOUT_S: f64 = 660.0;
/// Maximum time for ground-to-aircraft messages, in seconds.
pub const UPLINK_TIMEOUT_S: f64 = 90.0;
/// Incomplete messages kept waiting at most: beyond that, the oldest comes out.
const MAX_PENDING: usize = 256;

/// Outcome of the last block, with the names of libacars `la_reasm_status_name_get`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// The block closes a message.
    Complete,
    /// The block was put waiting for the follow-up.
    InProgress,
    /// Single-block message (or without text): comes out as it is.
    Skipped,
    /// Repetition of a block already seen.
    Duplicate,
    /// Out-of-sequence block: the waiting blocks come out as they were.
    OutOfSequence,
}

impl Status {
    pub fn name(self) -> &'static str {
        match self {
            Status::Complete => "complete",
            Status::InProgress => "in progress",
            Status::Skipped => "skipped",
            Status::Duplicate => "duplicate",
            Status::OutOfSequence => "out of sequence",
        }
    }
}

/// A ready message: a single block or the joined blocks.
#[derive(Debug, Clone, PartialEq)]
pub struct Assembled {
    /// Instant when the last block closed, in seconds from the start of the signal.
    pub at_s: f64,
    pub message: Message,
    /// Carrier level at the last block, in dBFS.
    pub level_dbfs: f32,
    /// How many blocks make it up (1 if it was not joined).
    pub blocks: u32,
}

impl Assembled {
    fn single(r: Received) -> Assembled {
        Assembled {
            at_s: r.at_s,
            message: r.message,
            level_dbfs: r.level_dbfs,
            blocks: 1,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct Key {
    reg: String,
    label: String,
    /// First three characters of the message number; empty in uplinks.
    msn: String,
}

/// How a block enters the sequence of a message.
struct Rule {
    key: Key,
    seq: i32,
    /// Number a message must start with (0 in downlinks).
    first: Option<i32>,
    /// Number after which the sequence restarts from 0 (in uplinks).
    wrap: Option<i32>,
    timeout_s: f64,
}

fn rule(m: &Message) -> Option<Rule> {
    let seq = |c: char| c as i32 - 'A' as i32;
    if m.is_downlink() {
        let no: Vec<char> = m.msg_no.chars().collect();
        if no.len() != 4 {
            return None;
        }
        Some(Rule {
            key: Key {
                reg: m.reg.clone(),
                label: m.label.clone(),
                msn: no[..3].iter().collect(),
            },
            seq: seq(no[3]),
            first: Some(0),
            wrap: None,
            timeout_s: DOWNLINK_TIMEOUT_S,
        })
    } else {
        if m.text.is_empty() && !m.etb {
            return None;
        }
        Some(Rule {
            key: Key {
                reg: m.reg.clone(),
                label: m.label.clone(),
                msn: String::new(),
            },
            seq: seq(m.block_id),
            first: None,
            // Category A: the block id reaches `Z`; category B: `W` (`X`-`Z` are empty acks).
            wrap: Some(if m.mode == '2' { 26 } else { 23 }),
            timeout_s: UPLINK_TIMEOUT_S,
        })
    }
}

/// Blocks waiting for the same message.
struct Entry {
    key: Key,
    /// Number of the last accepted block.
    prev: i32,
    first_at: f64,
    timeout_s: f64,
    blocks: Vec<(i32, Received)>,
}

impl Entry {
    fn release(self, out: &mut Vec<Assembled>) {
        out.extend(self.blocks.into_iter().map(|(_, r)| Assembled::single(r)));
    }

    fn merge(self) -> Assembled {
        let mut blocks = self.blocks.into_iter().map(|(_, r)| r);
        let first = blocks.next().expect("an entry has at least one block");
        let mut done = Assembled {
            at_s: first.at_s,
            message: first.message,
            level_dbfs: first.level_dbfs,
            blocks: 1,
        };
        for r in blocks {
            done.message.text.push_str(&r.message.text);
            done.message.corrected_bits += r.message.corrected_bits;
            done.message.etb = r.message.etb;
            done.at_s = r.at_s;
            done.level_dbfs = r.level_dbfs;
            done.blocks += 1;
        }
        done
    }
}

/// Joins the blocks of the same message. See the module documentation.
#[derive(Default)]
pub struct Assembler {
    /// Incomplete messages, oldest first.
    pending: Vec<Entry>,
}

impl Assembler {
    pub fn new() -> Self {
        Self::default()
    }

    /// Incomplete messages waiting for the follow-up.
    pub fn pending(&self) -> usize {
        self.pending.len()
    }

    /// Blocks waiting for the follow-up, of all incomplete messages.
    pub fn pending_blocks(&self) -> usize {
        self.pending.iter().map(|e| e.blocks.len()).sum()
    }

    /// A received block, in arrival order. Returns the outcome of the block and the messages
    /// ready: usually one, none if the block is waiting or repeated, more than one if it makes
    /// waiting blocks without a follow-up come out.
    pub fn push(&mut self, r: Received) -> (Status, Vec<Assembled>) {
        let mut out = Vec::new();
        self.expire(r.at_s, &mut out);
        let status = self.add(r, &mut out);
        (status, out)
    }

    /// Makes the blocks waiting for more than the maximum time come out as they were, at `now_s`.
    pub fn poll(&mut self, now_s: f64) -> Vec<Assembled> {
        let mut out = Vec::new();
        self.expire(now_s, &mut out);
        out
    }

    /// End of the signal: blocks still waiting come out as they were.
    pub fn finish(&mut self) -> Vec<Assembled> {
        let mut out = Vec::new();
        for entry in self.pending.drain(..) {
            entry.release(&mut out);
        }
        out
    }

    fn expire(&mut self, now_s: f64, out: &mut Vec<Assembled>) {
        let mut kept = Vec::with_capacity(self.pending.len());
        for entry in self.pending.drain(..) {
            if now_s > entry.first_at + entry.timeout_s {
                entry.release(out);
            } else {
                kept.push(entry);
            }
        }
        self.pending = kept;
    }

    fn add(&mut self, r: Received, out: &mut Vec<Assembled>) -> Status {
        let Some(rule) = rule(&r.message) else {
            out.push(Assembled::single(r));
            return Status::Skipped;
        };
        let is_final = !r.message.etb;
        let Some(at) = self.pending.iter().position(|e| e.key == rule.key) else {
            if rule.first.is_some_and(|first| first != rule.seq) {
                out.push(Assembled::single(r));
                return Status::OutOfSequence;
            }
            if is_final {
                out.push(Assembled::single(r));
                return Status::Skipped;
            }
            if self.pending.len() >= MAX_PENDING {
                self.pending.remove(0).release(out);
            }
            self.pending.push(Entry {
                key: rule.key,
                prev: rule.seq,
                first_at: r.at_s,
                timeout_s: rule.timeout_s,
                blocks: vec![(rule.seq, r)],
            });
            return Status::InProgress;
        };

        let entry = &mut self.pending[at];
        // The uplink sequence restarts from `A` after the last letter.
        if rule.seq == 0 && rule.wrap == Some(entry.prev + 1) {
            entry.prev = -1;
        }
        let duplicate = entry.prev == rule.seq || (rule.wrap.is_none() && rule.seq < entry.prev);
        if duplicate {
            let retransmission = entry
                .blocks
                .iter()
                .any(|(seq, b)| *seq == rule.seq && b.message.text == r.message.text);
            if retransmission {
                return Status::Duplicate;
            }
            // Same key but another text: it is a new message, the old one has no follow-up
            // any more.
            self.pending.remove(at).release(out);
            self.add(r, out);
            return Status::Duplicate;
        }
        if entry.prev + 1 != rule.seq {
            self.pending.remove(at).release(out);
            out.push(Assembled::single(r));
            return Status::OutOfSequence;
        }
        entry.blocks.push((rule.seq, r));
        entry.prev = rule.seq;
        if is_final {
            out.push(self.pending.remove(at).merge());
            Status::Complete
        } else {
            Status::InProgress
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A downlink block: `no` is the four-character message number.
    fn down(at_s: f64, reg: &str, label: &str, no: &str, text: &str, etb: bool) -> Received {
        Received {
            at_s,
            level_dbfs: -40.0,
            message: Message {
                mode: '2',
                reg: reg.into(),
                ack: None,
                label: label.into(),
                block_id: '3',
                msg_no: no.into(),
                flight: "AZ0123".into(),
                text: text.into(),
                etb,
                corrected_bits: 0,
            },
        }
    }

    fn up(at_s: f64, mode: char, block_id: char, text: &str, etb: bool) -> Received {
        Received {
            at_s,
            level_dbfs: -40.0,
            message: Message {
                mode,
                reg: "I-AAAA".into(),
                ack: Some('1'),
                label: "8E".into(),
                block_id,
                msg_no: String::new(),
                flight: String::new(),
                text: text.into(),
                etb,
                corrected_bits: 0,
            },
        }
    }

    fn texts(out: &[Assembled]) -> Vec<&str> {
        out.iter().map(|a| a.message.text.as_str()).collect()
    }

    #[test]
    fn joins_the_blocks_of_a_downlink_message() {
        let mut a = Assembler::new();
        let mut first = down(1.0, "I-AAAA", "H1", "M01A", "UNO ", true);
        first.message.corrected_bits = 1;
        let (s, out) = a.push(first);
        assert_eq!((s, out.len(), a.pending()), (Status::InProgress, 0, 1));
        let (s, out) = a.push(down(2.0, "I-AAAA", "H1", "M01B", "DUE ", true));
        assert_eq!((s, out.len()), (Status::InProgress, 0));
        let mut last = down(3.5, "I-AAAA", "H1", "M01C", "TRE", false);
        last.message.corrected_bits = 2;
        last.level_dbfs = -43.0;
        let (s, out) = a.push(last);
        assert_eq!(s, Status::Complete);
        assert_eq!(a.pending(), 0);
        assert_eq!(out.len(), 1);
        let m = &out[0];
        assert_eq!(m.blocks, 3);
        assert_eq!((m.at_s, m.level_dbfs), (3.5, -43.0));
        assert_eq!(m.message.text, "UNO DUE TRE");
        assert!(!m.message.etb);
        assert_eq!(m.message.corrected_bits, 3);
        // Fields of the first block.
        assert_eq!(
            (m.message.msg_no.as_str(), m.message.block_id),
            ("M01A", '3')
        );
    }

    #[test]
    fn an_arinc_702_position_reads_only_after_the_blocks_are_joined() {
        // Real message from the Airframes tests, split into two blocks: the trailing check
        // holds on the whole text.
        let whole = "POSN43312W123174,EASON,215754,370,EBINY,220601,ELENN,M48,02216,185/TS215754,0921227A40";
        let (head, tail) = whole.split_at(40);
        let first = down(1.0, "N00000", "H1", "M20A", head, true);
        assert!(first.message.content().is_none());
        let mut a = Assembler::new();
        assert!(a.push(first).1.is_empty());
        let (s, out) = a.push(down(2.0, "N00000", "H1", "M20B", tail, false));
        assert_eq!(s, Status::Complete);
        assert!(out[0].message.content().is_some());
        // The last block alone cannot be read.
        assert!(
            down(2.0, "N00000", "H1", "M20B", tail, false)
                .message
                .content()
                .is_none()
        );
    }

    #[test]
    fn a_block_without_follow_up_comes_out_as_it_is() {
        let mut a = Assembler::new();
        assert!(
            a.push(down(1.0, "I-AAAA", "80", "M02A", "POS", true))
                .1
                .is_empty()
        );
        let out = a.finish();
        assert_eq!(out.len(), 1);
        assert!(out[0].message.etb && out[0].blocks == 1);
        assert_eq!(a.pending(), 0);
    }

    #[test]
    fn a_block_with_no_follow_up_comes_out_when_the_time_runs_out() {
        let mut a = Assembler::new();
        a.push(down(10.0, "I-AAAA", "80", "M02A", "POS", true));
        assert!(a.poll(10.0 + DOWNLINK_TIMEOUT_S).is_empty());
        let out = a.poll(10.0 + DOWNLINK_TIMEOUT_S + 0.25);
        assert_eq!(texts(&out), ["POS"]);
        // The follow-up that arrives after the maximum time is a message of its own: out of
        // sequence.
        let (s, out) = a.push(down(800.0, "I-AAAA", "80", "M02B", "SEGUE", false));
        assert_eq!((s, texts(&out)), (Status::OutOfSequence, vec!["SEGUE"]));
    }

    #[test]
    fn the_time_limit_is_checked_when_a_block_arrives() {
        let mut a = Assembler::new();
        a.push(down(0.0, "I-AAAA", "H1", "M01A", "UNO", true));
        let (s, out) = a.push(down(661.0, "I-AAAA", "H1", "M01B", "DUE", false));
        // `UNO` comes out as it is, `DUE` cannot be the follow-up.
        assert_eq!(s, Status::OutOfSequence);
        assert_eq!(texts(&out), ["UNO", "DUE"]);
    }

    #[test]
    fn a_missing_block_releases_the_ones_waiting() {
        let mut a = Assembler::new();
        a.push(down(1.0, "I-AAAA", "H1", "M01A", "UNO", true));
        let (s, out) = a.push(down(2.0, "I-AAAA", "H1", "M01C", "TRE", false));
        assert_eq!(s, Status::OutOfSequence);
        assert_eq!(texts(&out), ["UNO", "TRE"]);
        assert!(out.iter().all(|m| m.blocks == 1));
        assert_eq!(a.pending(), 0);
    }

    #[test]
    fn a_downlink_must_start_at_a() {
        let mut a = Assembler::new();
        // The first block seen is the second: it comes out as it is, with or without ETB.
        let (s, out) = a.push(down(1.0, "I-AAAA", "H1", "M01B", "DUE", true));
        assert_eq!((s, out.len(), a.pending()), (Status::OutOfSequence, 1, 0));
        let (s, out) = a.push(down(2.0, "I-AAAA", "H1", "M01C", "TRE", false));
        assert_eq!((s, out.len()), (Status::OutOfSequence, 1));
    }

    #[test]
    fn a_message_of_one_block_is_skipped() {
        let mut a = Assembler::new();
        let (s, out) = a.push(down(1.0, "I-AAAA", "H1", "M01A", "SOLO", false));
        assert_eq!(
            (s, texts(&out), out[0].blocks),
            (Status::Skipped, vec!["SOLO"], 1)
        );
        // Without text or number (squitter, ack): it does not enter the sequence.
        let mut squitter = down(2.0, "I-AAAA", "Q0", "", "", false);
        squitter.message.flight = String::new();
        assert_eq!(a.push(squitter).0, Status::Skipped);
    }

    #[test]
    fn a_repeated_block_is_dropped() {
        let mut a = Assembler::new();
        a.push(down(1.0, "I-AAAA", "H1", "M01A", "UNO ", true));
        a.push(down(2.0, "I-AAAA", "H1", "M01B", "DUE ", true));
        // The repetition of the last one and that of one further back.
        for (at, no, text) in [(3.0, "M01B", "DUE "), (4.0, "M01A", "UNO ")] {
            let (s, out) = a.push(down(at, "I-AAAA", "H1", no, text, true));
            assert_eq!((s, out.len()), (Status::Duplicate, 0));
        }
        let (s, out) = a.push(down(5.0, "I-AAAA", "H1", "M01C", "TRE", false));
        assert_eq!((s, texts(&out)), (Status::Complete, vec!["UNO DUE TRE"]));
        assert_eq!(out[0].blocks, 3);
    }

    #[test]
    fn the_same_key_with_another_text_starts_a_new_message() {
        let mut a = Assembler::new();
        a.push(down(1.0, "I-AAAA", "H1", "M01A", "VECCHIO", true));
        // A different `M01A`: the old one has no follow-up any more, the new one waits for its
        // own.
        let (s, out) = a.push(down(2.0, "I-AAAA", "H1", "M01A", "NUOVO ", true));
        assert_eq!((s, texts(&out)), (Status::Duplicate, vec!["VECCHIO"]));
        assert_eq!(a.pending(), 1);
        let (s, out) = a.push(down(3.0, "I-AAAA", "H1", "M01B", "FINE", false));
        assert_eq!((s, texts(&out)), (Status::Complete, vec!["NUOVO FINE"]));
    }

    #[test]
    fn other_aircraft_labels_and_numbers_do_not_mix() {
        let mut a = Assembler::new();
        a.push(down(1.0, "I-AAAA", "H1", "M01A", "UNO ", true));
        // Another aircraft, another label, another message number: each one is a message of its
        // own.
        for (reg, label, no) in [
            ("EI-XYZ", "H1", "M01B"),
            ("I-AAAA", "80", "M01B"),
            ("I-AAAA", "H1", "M02B"),
        ] {
            let (s, out) = a.push(down(2.0, reg, label, no, "X", false));
            assert_eq!(
                (s, out.len()),
                (Status::OutOfSequence, 1),
                "{reg} {label} {no}"
            );
        }
        assert_eq!(a.pending(), 1);
        let (s, _) = a.push(down(3.0, "I-AAAA", "H1", "M01B", "DUE", false));
        assert_eq!(s, Status::Complete);
    }

    #[test]
    fn two_aircraft_can_interleave() {
        let mut a = Assembler::new();
        a.push(down(1.0, "I-AAAA", "H1", "M01A", "a1 ", true));
        a.push(down(2.0, "I-BBBB", "H1", "M01A", "b1 ", true));
        let (_, out) = a.push(down(3.0, "I-BBBB", "H1", "M01B", "b2", false));
        assert_eq!(texts(&out), ["b1 b2"]);
        let (_, out) = a.push(down(4.0, "I-AAAA", "H1", "M01B", "a2", false));
        assert_eq!(texts(&out), ["a1 a2"]);
    }

    #[test]
    fn an_uplink_follows_the_block_ids() {
        let mut a = Assembler::new();
        // It can start at any letter.
        assert!(a.push(up(1.0, '2', 'C', "UNO ", true)).1.is_empty());
        assert!(a.push(up(2.0, '2', 'D', "DUE ", true)).1.is_empty());
        let (s, out) = a.push(up(3.0, '2', 'E', "TRE", false));
        assert_eq!((s, texts(&out)), (Status::Complete, vec!["UNO DUE TRE"]));
        assert_eq!(out[0].message.block_id, 'C');
        // Retransmission of the last block.
        a.push(up(10.0, '2', 'F', "UNO ", true));
        assert_eq!(
            a.push(up(11.0, '2', 'F', "UNO ", true)).0,
            Status::Duplicate
        );
        // Hole.
        let (s, out) = a.push(up(12.0, '2', 'H', "TRE", false));
        assert_eq!(
            (s, texts(&out)),
            (Status::OutOfSequence, vec!["UNO ", "TRE"])
        );
    }

    #[test]
    fn an_uplink_wraps_after_z_in_category_a_and_after_w_in_category_b() {
        let mut a = Assembler::new();
        a.push(up(1.0, '2', 'Z', "UNO ", true));
        let (s, out) = a.push(up(2.0, '2', 'A', "DUE", false));
        assert_eq!((s, texts(&out)), (Status::Complete, vec!["UNO DUE"]));
        // In category B it restarts from `A` after `W`, but `Z` is not the follow-up of `W`.
        a.push(up(3.0, 'E', 'W', "UNO ", true));
        let (s, out) = a.push(up(4.0, 'E', 'A', "DUE", false));
        assert_eq!((s, texts(&out)), (Status::Complete, vec!["UNO DUE"]));
        a.push(up(5.0, 'E', 'V', "UNO ", true));
        let (s, _) = a.push(up(6.0, 'E', 'A', "DUE", false));
        assert_eq!(s, Status::OutOfSequence);
    }

    #[test]
    fn an_uplink_times_out_sooner_than_a_downlink() {
        let mut a = Assembler::new();
        a.push(up(0.0, '2', 'A', "UNO ", true));
        a.push(down(0.0, "I-AAAA", "H1", "M01A", "UNO ", true));
        let out = a.poll(UPLINK_TIMEOUT_S + 1.0);
        assert_eq!(out.len(), 1);
        assert!(!out[0].message.is_downlink());
        assert_eq!(a.pending(), 1);
    }

    #[test]
    fn pending_messages_are_capped() {
        let mut a = Assembler::new();
        let mut released = 0;
        for i in 0..MAX_PENDING + 10 {
            let reg = format!("R{i}");
            released += a.push(down(1.0, &reg, "H1", "M01A", "X", true)).1.len();
        }
        assert_eq!((a.pending(), released), (MAX_PENDING, 10));
    }
}
