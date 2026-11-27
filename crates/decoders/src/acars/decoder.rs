//! From bits to ACARS blocks: sync, characters, check and error correction.

use super::crc::{bcs, syndromes, update};

const SYN: u8 = 0x16;
const SOH: u8 = 0x01;
const STX: u8 = 0x02;
/// ETX and ETB with odd parity.
const ETX: u8 = 0x83;
const ETB: u8 = 0x97;
/// DEL: closes the transmission after the BCS.
const DEL: u8 = 0x7F;
/// Maximum block characters, from the mode to the ETX.
const MAX_BLOCK: usize = 240;
/// Minimum characters: mode, registration (7), ack, label (2), block id, STX or ETX.
pub const MIN_BLOCK: usize = 13;
/// Parity errors that correction attempts to fix.
const MAX_PARITY_ERRORS: usize = 3;
/// Position of the STX character (or ETX if the block has no text).
const TEXT_START: usize = 12;

/// A block received with a correct BCS (possibly after correction), with the characters
/// already stripped of parity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Block {
    /// 7-bit characters, from the mode to the ETX or ETB inclusive.
    pub text: Vec<u8>,
    /// Corrected bits (in the block and in the BCS).
    pub corrected_bits: u32,
    /// The final character (ETX or ETB) was missing and the end was recognized from the DEL.
    pub missing_end: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Syncs found (SYN SYN SOH).
    pub syncs: u32,
    /// Blocks dropped for too many parity errors or because they were too long.
    pub dropped: u32,
    /// Complete blocks with a wrong BCS that could not be corrected.
    pub bad_bcs: u32,
    /// Blocks delivered after a correction.
    pub corrected: u32,
    /// Blocks delivered.
    pub blocks: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Hunt for the first SYN, one bit at a time.
    Hunt,
    Syn2,
    Soh,
    Text,
    Bcs1,
    Bcs2,
}

/// ACARS block decoder, one bit at a time as it comes out of the MSK demodulator.
pub struct AcarsDecoder {
    state: State,
    /// Last 8 bits received (the most recent in the high bit: characters go on the line
    /// least significant bit first).
    shift: u8,
    /// Bits still to receive to complete the character.
    pending: u8,
    /// Bit polarity: the demodulator may deliver them all inverted.
    inverted: bool,
    data: Vec<u8>,
    bcs: [u8; 2],
    parity_errors: usize,
    stats: Stats,
}

impl Default for AcarsDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl AcarsDecoder {
    pub fn new() -> Self {
        AcarsDecoder {
            state: State::Hunt,
            shift: 0,
            pending: 1,
            inverted: false,
            data: Vec::with_capacity(MAX_BLOCK),
            bcs: [0; 2],
            parity_errors: 0,
            stats: Stats::default(),
        }
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// True while the characters of a block are being received.
    pub fn in_block(&self) -> bool {
        !matches!(self.state, State::Hunt)
    }

    fn hunt(&mut self) {
        self.state = State::Hunt;
        self.pending = 1;
    }

    fn next_char(&mut self) {
        self.pending = 8;
    }

    /// One bit (true = 1, before polarity correction); returns a block when a valid one is
    /// completed.
    pub fn push(&mut self, bit: bool) -> Option<Block> {
        self.shift = (self.shift >> 1) | (u8::from(bit) << 7);
        self.pending -= 1;
        if self.pending > 0 {
            return None;
        }
        let raw = self.shift;
        let c = if self.inverted { !raw } else { raw };
        match self.state {
            State::Hunt => {
                if raw == SYN || raw == !SYN {
                    self.inverted = raw != SYN;
                    self.state = State::Syn2;
                    self.next_char();
                } else {
                    self.pending = 1;
                }
            }
            State::Syn2 => {
                if c == SYN {
                    self.state = State::Soh;
                    self.next_char();
                } else if c == !SYN {
                    // First SYN with the wrong polarity: try again with the other one.
                    self.inverted = !self.inverted;
                    self.next_char();
                } else {
                    self.hunt();
                }
            }
            State::Soh => {
                if c == SOH {
                    self.stats.syncs += 1;
                    self.data.clear();
                    self.parity_errors = 0;
                    self.state = State::Text;
                    self.next_char();
                } else {
                    self.hunt();
                }
            }
            State::Text => {
                self.data.push(c);
                if c.count_ones().is_multiple_of(2) {
                    self.parity_errors += 1;
                    if self.parity_errors > MAX_PARITY_ERRORS + 1 {
                        self.stats.dropped += 1;
                        self.hunt();
                        return None;
                    }
                }
                if c == ETX || c == ETB {
                    self.state = State::Bcs1;
                    self.next_char();
                } else if self.data.len() > 20 && c == DEL {
                    // The final character was lost: the last three are the damaged end
                    // character, the BCS and the DEL.
                    let n = self.data.len() - 3;
                    self.bcs = [self.data[n], self.data[n + 1]];
                    self.data.truncate(n);
                    self.hunt();
                    return self.finish(true);
                } else if self.data.len() > MAX_BLOCK {
                    self.stats.dropped += 1;
                    self.hunt();
                } else {
                    self.next_char();
                }
            }
            State::Bcs1 => {
                self.bcs[0] = c;
                self.state = State::Bcs2;
                self.next_char();
            }
            State::Bcs2 => {
                self.bcs[1] = c;
                self.hunt();
                return self.finish(false);
            }
        }
        None
    }

    fn finish(&mut self, missing_end: bool) -> Option<Block> {
        if self.data.len() < MIN_BLOCK {
            self.stats.dropped += 1;
            return None;
        }
        let mut data = std::mem::take(&mut self.data);
        let mut bcs_bytes = self.bcs;
        let result = correct(&mut data, &mut bcs_bytes);
        let block = match result {
            Some(corrected_bits) => {
                if corrected_bits > 0 {
                    self.stats.corrected += 1;
                }
                self.stats.blocks += 1;
                Some(Block {
                    text: data.iter().map(|c| c & 0x7F).collect(),
                    corrected_bits,
                    missing_end,
                })
            }
            None => {
                self.stats.bad_bcs += 1;
                None
            }
        };
        self.data = data;
        self.data.clear();
        block
    }
}

/// Checks parity and BCS and tries to correct the errors; returns the corrected bits, or
/// `None` if the block cannot be recovered.
///
/// Correction works as in acarsdec:
/// - with 1-3 characters of wrong parity, one bit in each of them, if the BCS remainder
///   goes back to zero (or only one wrong bit is left in the BCS itself);
/// - with no parity errors, one wrong bit in the BCS alone, or two bits in the same
///   character (parity does not notice them).
///
/// First, the character at position 12 is forced to STX or ETX in the bits that tell them apart.
pub fn correct(data: &mut [u8], bcs_bytes: &mut [u8; 2]) -> Option<u32> {
    let mut fixed = 0u32;
    if data.len() > TEXT_START {
        let forced = (data[TEXT_START] & (ETX | STX)) | (ETX & STX);
        fixed += (forced ^ data[TEXT_START]).count_ones();
        data[TEXT_START] = forced;
    }
    let parity: Vec<usize> = (0..data.len())
        .filter(|i| data[*i].count_ones().is_multiple_of(2))
        .collect();
    if parity.len() > MAX_PARITY_ERRORS {
        return None;
    }
    let residual = update(update(bcs(data), bcs_bytes[0]), bcs_bytes[1]);
    if residual == 0 && parity.is_empty() {
        return Some(fixed);
    }
    let table = syndromes(data.len() + 1);
    // Bit `b` of byte `k` of the block: the other bytes and the two BCS bytes follow it.
    let syn = |k: usize, b: usize| table[data.len() - 1 - k + 2][b];
    // A wrong bit in the BCS: (byte, bit) with that syndrome.
    let in_bcs = |r: u16| -> Option<(usize, usize)> {
        (0..2)
            .flat_map(|byte| (0..8).map(move |bit| (byte, bit)))
            .find(|&(byte, bit)| table[1 - byte][bit] == r)
    };

    if !parity.is_empty() {
        // All combinations of one bit per character with wrong parity.
        let n = parity.len();
        for combo in 0..8usize.pow(n as u32) {
            let bits: Vec<usize> = (0..n).map(|i| (combo >> (3 * i)) & 7).collect();
            let r = parity
                .iter()
                .zip(&bits)
                .fold(residual, |r, (&k, &b)| r ^ syn(k, b));
            let bcs_fix = if r == 0 { None } else { in_bcs(r) };
            if r != 0 && bcs_fix.is_none() {
                continue;
            }
            for (&k, &b) in parity.iter().zip(&bits) {
                data[k] ^= 1 << b;
            }
            if let Some((byte, bit)) = bcs_fix {
                bcs_bytes[byte] ^= 1 << bit;
                fixed += 1;
            }
            return Some(fixed + n as u32);
        }
        return None;
    }

    if let Some((byte, bit)) = in_bcs(residual) {
        bcs_bytes[byte] ^= 1 << bit;
        return Some(fixed + 1);
    }
    let found = (0..data.len()).find_map(|k| {
        (0..8)
            .flat_map(|i| (i + 1..8).map(move |j| (i, j)))
            .find(|&(i, j)| syn(k, i) ^ syn(k, j) == residual)
            .map(|(i, j)| (k, i, j))
    });
    let (k, i, j) = found?;
    data[k] ^= (1 << i) | (1 << j);
    Some(fixed + 2)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parity(c: u8) -> u8 {
        let c = c & 0x7F;
        if c.count_ones().is_multiple_of(2) {
            c | 0x80
        } else {
            c
        }
    }

    /// On-line bytes after SOH: block with parity and BCS.
    fn frame(text: &[u8]) -> (Vec<u8>, [u8; 2]) {
        let data: Vec<u8> = text.iter().map(|c| parity(*c)).collect();
        let c = bcs(&data);
        (data, [(c & 0xFF) as u8, (c >> 8) as u8])
    }

    const BLOCK: &[u8] = b"2.I-AAAA\x15H11\x02M01AAZ0123CIAO\x03";

    fn bits_of(bytes: &[u8]) -> Vec<bool> {
        bytes
            .iter()
            .flat_map(|b| (0..8).map(move |i| (b >> i) & 1 == 1))
            .collect()
    }

    fn transmission(data: &[u8], bcs_bytes: [u8; 2]) -> Vec<bool> {
        let mut bytes = vec![0xFF; 4];
        bytes.extend([parity(b'+'), parity(b'*'), SYN, SYN, SOH]);
        bytes.extend(data);
        bytes.extend(bcs_bytes);
        bytes.push(DEL);
        bytes.extend([0xFF; 2]);
        let mut bits = vec![true; 5];
        bits.extend(bits_of(&bytes));
        bits
    }

    fn run(bits: &[bool]) -> (Vec<Block>, Stats) {
        let mut d = AcarsDecoder::new();
        let blocks = bits.iter().filter_map(|b| d.push(*b)).collect();
        (blocks, d.stats())
    }

    #[test]
    fn decodes_a_block_in_both_polarities() {
        let (data, bcs_bytes) = frame(BLOCK);
        let bits = transmission(&data, bcs_bytes);
        for invert in [false, true] {
            let bits: Vec<bool> = bits.iter().map(|b| *b != invert).collect();
            let (blocks, stats) = run(&bits);
            assert_eq!(blocks.len(), 1, "inversion {invert}");
            assert_eq!(blocks[0].text, BLOCK);
            assert_eq!(blocks[0].corrected_bits, 0);
            assert!(!blocks[0].missing_end);
            assert_eq!(stats.blocks, 1);
        }
    }

    #[test]
    fn corrects_up_to_three_parity_errors_and_bcs_errors() {
        let (data, bcs_bytes) = frame(BLOCK);
        // Three bits in three different characters.
        let mut bad = data.clone();
        bad[2] ^= 0x04;
        bad[15] ^= 0x40;
        bad[22] ^= 0x01;
        let mut b = bcs_bytes;
        assert_eq!(correct(&mut bad, &mut b), Some(3));
        assert_eq!(bad, data);
        // A parity error plus a bit in the BCS.
        let mut bad = data.clone();
        bad[5] ^= 0x10;
        let mut b = bcs_bytes;
        b[1] ^= 0x20;
        assert_eq!(correct(&mut bad, &mut b), Some(2));
        assert_eq!((bad.clone(), b), (data.clone(), bcs_bytes));
        // The BCS only.
        let mut bad = data.clone();
        let mut b = bcs_bytes;
        b[0] ^= 0x80;
        assert_eq!(correct(&mut bad, &mut b), Some(1));
        assert_eq!(b, bcs_bytes);
        // Two bits in the same character: parity does not see them.
        let mut bad = data.clone();
        bad[18] ^= 0x22;
        let mut b = bcs_bytes;
        assert_eq!(correct(&mut bad, &mut b), Some(2));
        assert_eq!(bad, data);
        // The damaged character 12 between STX and ETX repairs itself.
        let mut bad = data.clone();
        bad[TEXT_START] ^= 0x10 | 0x20;
        let mut b = bcs_bytes;
        assert_eq!(correct(&mut bad, &mut b), Some(2));
        assert_eq!(bad, data);
    }

    #[test]
    fn refuses_what_it_cannot_fix() {
        let (data, bcs_bytes) = frame(BLOCK);
        // Four parity errors.
        let mut bad = data.clone();
        for k in [1, 3, 14, 20] {
            bad[k] ^= 0x08;
        }
        let mut b = bcs_bytes;
        assert_eq!(correct(&mut bad, &mut b), None);
        // Two bits in two different characters plus a masked parity error: two
        // characters with two bits each.
        let mut bad = data.clone();
        bad[4] ^= 0x03;
        bad[16] ^= 0x0C;
        let mut b = bcs_bytes;
        assert_eq!(correct(&mut bad, &mut b), None);
        // The decoder counts the block as a bad BCS.
        let (_, stats) = run(&transmission(&bad, bcs_bytes));
        assert_eq!((stats.syncs, stats.blocks, stats.bad_bcs), (1, 0, 1));
    }

    #[test]
    fn recognises_the_end_from_del_when_etx_is_lost() {
        let (mut data, bcs_bytes) = frame(BLOCK);
        let last = data.len() - 1;
        // The ETX damaged into an arbitrary character with correct parity.
        data[last] = parity(b'Z');
        let (blocks, _) = run(&transmission(&data, bcs_bytes));
        // Without the ETX the BCS does not check out: the block is lost, but the end was found.
        assert!(blocks.is_empty());
        let (data, bcs_bytes) = frame(BLOCK);
        let mut data = data;
        data[last] ^= 0x01; // ETX with one wrong bit: wrong parity
        let (blocks, _) = run(&transmission(&data, bcs_bytes));
        assert_eq!(blocks.len(), 1);
        assert!(blocks[0].missing_end);
        assert_eq!(blocks[0].text, BLOCK);
        assert_eq!(blocks[0].corrected_bits, 1);
    }
}
