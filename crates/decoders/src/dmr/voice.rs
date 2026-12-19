//! DMR voice payload (ETSI TS 102 361-1): from the 108 dibits of a voice burst around the
//! sync/EMB to the three AMBE+2 3600x2450 frames (49 information bits each).
//!
//! Each 72-bit channel frame is laid out in a four-row matrix: C0 is an extended Golay (24,12)
//! word (the overall parity bit is not used here, as in the reference decoder), C1 is a
//! Golay (23,12) word modulated with a pseudo-random sequence derived from C0, C2 and C3 are
//! copied as they are. The 216 voice bits of a burst (two halves of 54 dibits around the
//! centre) are the interleaved 36-dibit schedules of three frames.
//!
//! The 49-bit payload is exposed as is; turning it into speech is a separate step (trait in
//! Phase B). The table and equations come from the public ETSI TS 102 361 description and
//! the AMBE+2 3600x2450 reference; see the note in `README.md`.

use std::sync::OnceLock;

/// Voice bits carried by one burst (two halves of 108 bits around sync/EMB).
pub const VOICE_BITS: usize = 216;
/// Bits of one AMBE+2 channel frame (3 per burst).
pub const VOICE_CHANNEL_BITS: usize = 72;
/// Information bits of one AMBE+2 frame.
pub const VOICE_INFO_BITS: usize = 49;
/// Voice frames of one DMR burst (18 in a 360 ms superframe).
pub const VOICE_FRAMES: usize = 3;
/// Sample rate of decoded voice (AMBE+2 20 ms frames).
pub const VOICE_RATE: u32 = 8_000;
/// Samples in one 20 ms voice frame at [`VOICE_RATE`].
pub const VOICE_FRAME_SAMPLES: usize = 160;

/// Optional speech synthesizer for the 49-bit AMBE+2 payloads. The decoder extracts and checks
/// every frame; without a synthesizer callers see [`crate::dmr::VoiceState::CodecNotEnabled`]
/// on calls. [`crate::dmr::AmbeNativeVocoder`] is the native pure-Rust synthesizer installed
/// by the CLI and the app through [`crate::dmr::DmrReceiver::set_vocoder`]; [`NoVocoder`]
/// remains available when only signalling is wanted.
pub trait Vocoder {
    /// Synthesizes one 20 ms frame: 160 i16 samples at 8 kHz, or `None` if this frame cannot
    /// be decoded. Encrypted calls are filtered out before the vocoder is called.
    fn decode(&mut self, frame: &[u8; VOICE_INFO_BITS]) -> Option<[i16; VOICE_FRAME_SAMPLES]>;
}

/// No-op vocoder: the compliant default (signalling only, no invented audio).
#[derive(Debug, Clone, Copy, Default)]
pub struct NoVocoder;

impl Vocoder for NoVocoder {
    fn decode(&mut self, _frame: &[u8; VOICE_INFO_BITS]) -> Option<[i16; VOICE_FRAME_SAMPLES]> {
        None
    }
}

const FRAME_DIBITS: usize = 36;

/// Parity generator of the systematic Golay (23,12), one 11-bit row for each data bit from
/// the most significant (`data >> 11`) to the least significant (`data & 1`).
const GOLAY23_GEN: [u16; 12] = [
    0x63a, 0x31d, 0x7b4, 0x3da, 0x1ed, 0x6cc, 0x366, 0x1b3, 0x6e3, 0x54b, 0x49f, 0x475,
];

/// Interleaving schedule of the 36 dibits of a voice channel frame (bit 1 goes to row `W`,
/// column `X`; bit 0 to row `Y`, column `Z`).
const W: [usize; FRAME_DIBITS] = [
    0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2,
    0, 2, 0, 2,
];
const X: [usize; FRAME_DIBITS] = [
    23, 10, 22, 9, 21, 8, 20, 7, 19, 6, 18, 5, 17, 4, 16, 3, 15, 2, 14, 1, 13, 0, 12, 10, 11, 9,
    10, 8, 9, 7, 8, 6, 7, 5, 6, 4,
];
const Y: [usize; FRAME_DIBITS] = [
    0, 2, 0, 2, 0, 2, 0, 2, 0, 3, 0, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3,
    1, 3, 1, 3,
];
const Z: [usize; FRAME_DIBITS] = [
    5, 3, 4, 2, 3, 1, 2, 0, 1, 13, 0, 12, 22, 11, 21, 10, 20, 9, 19, 8, 18, 7, 17, 6, 16, 5, 15, 4,
    14, 3, 13, 2, 12, 1, 11, 0,
];

/// One decoded AMBE+2 frame: 49 information bits and the number of channel bits corrected by
/// the Golay codes (C0 and C1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VoiceFrame {
    pub bits: [u8; VOICE_INFO_BITS],
    pub corrected: u32,
}

/// The 216 voice bits of a 132-dibit burst (without the CACH): bit 1 then bit 0 of the 54
/// dibits before the sync/EMB, then the 54 after it.
pub fn extract_bits(frame_dibits: &[u8]) -> Option<[u8; VOICE_BITS]> {
    if frame_dibits.len() != 132 {
        return None;
    }
    let mut bits = [0u8; VOICE_BITS];
    let mut k = 0;
    for &d in frame_dibits[..54].iter().chain(&frame_dibits[78..132]) {
        bits[k] = (d >> 1) & 1;
        bits[k + 1] = d & 1;
        k += 2;
    }
    Some(bits)
}

/// De-interleaves the 216 voice bits into the three 72-bit channel frames, each packed as
/// row0 (24 bits), row1 (23 bits), row2 (11 bits) and row3 (14 bits).
pub fn deinterleave(bits: &[u8; VOICE_BITS]) -> [[u8; VOICE_CHANNEL_BITS]; VOICE_FRAMES] {
    let mut frames = [[0u8; VOICE_CHANNEL_BITS]; VOICE_FRAMES];
    for (f, out) in frames.iter_mut().enumerate() {
        let part = &bits[f * VOICE_CHANNEL_BITS..(f + 1) * VOICE_CHANNEL_BITS];
        let mut rows = [[0u8; 24]; 4];
        for i in 0..FRAME_DIBITS {
            rows[W[i]][X[i]] = part[2 * i];
            rows[Y[i]][Z[i]] = part[2 * i + 1];
        }
        out[..24].copy_from_slice(&rows[0]);
        out[24..47].copy_from_slice(&rows[1][..23]);
        out[47..58].copy_from_slice(&rows[2][..11]);
        out[58..72].copy_from_slice(&rows[3][..14]);
    }
    frames
}

fn golay23_parity(data: u16) -> u16 {
    let mut parity = 0u16;
    for (i, row) in GOLAY23_GEN.iter().enumerate() {
        if data >> (11 - i) & 1 == 1 {
            parity ^= row;
        }
    }
    parity
}

fn golay23_table() -> &'static [u32; 2048] {
    static TABLE: OnceLock<[u32; 2048]> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut cols = [0usize; 23];
        for (b, col) in cols.iter_mut().enumerate().take(11) {
            *col = 1 << b;
        }
        for (b, col) in cols.iter_mut().enumerate().skip(11) {
            *col = usize::from(GOLAY23_GEN[22 - b]);
        }
        let mut table = [u32::MAX; 2048];
        table[0] = 0;
        for b in 0..23 {
            table[cols[b]] = 1 << b;
        }
        for a in 0..23 {
            for b in a + 1..23 {
                table[cols[a] ^ cols[b]] = 1 << a | 1 << b;
            }
        }
        for a in 0..23 {
            for b in a + 1..23 {
                for c in b + 1..23 {
                    table[cols[a] ^ cols[b] ^ cols[c]] = 1 << a | 1 << b | 1 << c;
                }
            }
        }
        debug_assert!(table.iter().all(|&mask| mask != u32::MAX));
        table
    })
}

/// Corrects a 23-bit Golay (23,12) word (bits 22..11 data, 10..0 parity) and returns the
/// corrected word and how many bits were flipped. Every word is corrected to a codeword
/// within distance 3 (the perfect code has no uncorrectable pattern).
fn golay23_correct(word: u32) -> (u32, u32) {
    let data = word >> 11;
    let expected = u32::from(golay23_parity(data as u16));
    let syndrome = ((expected ^ word) & 0x7ff) as usize;
    let mask = golay23_table()[syndrome];
    (word ^ mask, mask.count_ones())
}

/// AMBE+2 pseudo-random modulation of the C1 row, derived from the 12-bit C0 data.
fn c1_mask(data: u16) -> [u8; 23] {
    let mut pr = [0u16; 24];
    pr[0] = data.wrapping_mul(16);
    for i in 1..24 {
        pr[i] = pr[i - 1].wrapping_mul(173).wrapping_add(13849);
    }
    let mut mask = [0u8; 23];
    for (k, bit) in mask.iter_mut().enumerate() {
        *bit = (pr[k + 1] / 32768) as u8;
    }
    mask
}

/// Decodes one 72-bit AMBE+2 channel frame into its 49 information bits. The overall parity
/// bit of C0 (channel bit 0) is not checked, as in the reference decoder; the corrected
/// count is the number of bits changed by Golay (23,12) in C0 and C1.
pub fn decode_frame(channel: &[u8; VOICE_CHANNEL_BITS]) -> VoiceFrame {
    let mut word0 = 0u32;
    for j in (0..23).rev() {
        word0 = word0 << 1 | u32::from(channel[j + 1]);
    }
    let (word0, corr0) = golay23_correct(word0);
    let data0 = (word0 >> 11) as u16;

    let mut row1 = [0u8; 23];
    row1.copy_from_slice(&channel[24..47]);
    for (k, bit) in c1_mask(data0).iter().enumerate() {
        row1[22 - k] ^= *bit;
    }
    let mut word1 = 0u32;
    for j in (0..23).rev() {
        word1 = word1 << 1 | u32::from(row1[j]);
    }
    let (word1, corr1) = golay23_correct(word1);
    let data1 = (word1 >> 11) as u16;

    let mut bits = [0u8; VOICE_INFO_BITS];
    for i in 0..12 {
        bits[i] = (data0 >> (11 - i) & 1) as u8;
        bits[12 + i] = (data1 >> (11 - i) & 1) as u8;
    }
    for i in 0..11 {
        bits[24 + i] = channel[47 + 10 - i];
    }
    for i in 0..14 {
        bits[35 + i] = channel[58 + 13 - i];
    }
    VoiceFrame {
        bits,
        corrected: corr0 + corr1,
    }
}

/// Decodes the 216 voice bits of a burst into the three AMBE+2 frames.
pub fn decode_bits(bits: &[u8; VOICE_BITS]) -> [VoiceFrame; VOICE_FRAMES] {
    deinterleave(bits).map(|frame| decode_frame(&frame))
}

/// Extracts and decodes all three voice frames from a 132-dibit burst (without CACH).
pub fn decode_burst(frame_dibits: &[u8]) -> Option<[VoiceFrame; VOICE_FRAMES]> {
    Some(decode_bits(&extract_bits(frame_dibits)?))
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]

    use super::*;

    fn encode_golay23(data: u16) -> u32 {
        (u32::from(data) << 11) | u32::from(golay23_parity(data))
    }

    fn encode_channel(info: &[u8; VOICE_INFO_BITS]) -> [u8; VOICE_CHANNEL_BITS] {
        let mut rows = [[0u8; 24]; 4];
        let data0 = info[..12].iter().fold(0u16, |a, &b| a << 1 | u16::from(b));
        let word0 = encode_golay23(data0);
        for j in 0..23 {
            rows[0][j + 1] = (word0 >> j & 1) as u8;
        }
        rows[0][0] = rows[0][1..24].iter().fold(0, |a, &b| a ^ b);
        let data1 = info[12..24]
            .iter()
            .fold(0u16, |a, &b| a << 1 | u16::from(b));
        let word1 = encode_golay23(data1);
        for j in 0..23 {
            rows[1][j] = (word1 >> j & 1) as u8;
        }
        for (k, bit) in c1_mask(data0).iter().enumerate() {
            rows[1][22 - k] ^= *bit;
        }
        for i in 0..11 {
            rows[2][10 - i] = info[24 + i];
        }
        for i in 0..14 {
            rows[3][13 - i] = info[35 + i];
        }
        let mut out = [0u8; VOICE_CHANNEL_BITS];
        out[..24].copy_from_slice(&rows[0]);
        out[24..47].copy_from_slice(&rows[1][..23]);
        out[47..58].copy_from_slice(&rows[2][..11]);
        out[58..72].copy_from_slice(&rows[3][..14]);
        out
    }

    fn interleave_frame(channel: &[u8; VOICE_CHANNEL_BITS]) -> [u8; VOICE_CHANNEL_BITS] {
        let mut rows = [[0u8; 24]; 4];
        rows[0].copy_from_slice(&channel[..24]);
        rows[1][..23].copy_from_slice(&channel[24..47]);
        rows[2][..11].copy_from_slice(&channel[47..58]);
        rows[3][..14].copy_from_slice(&channel[58..72]);
        let mut out = [0u8; VOICE_CHANNEL_BITS];
        for i in 0..FRAME_DIBITS {
            out[2 * i] = rows[W[i]][X[i]];
            out[2 * i + 1] = rows[Y[i]][Z[i]];
        }
        out
    }

    fn synthetic_info(seed: u32) -> [u8; VOICE_INFO_BITS] {
        let mut out = [0u8; VOICE_INFO_BITS];
        let mut x = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
        for b in &mut out {
            x = x.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            *b = ((x >> 16) & 1) as u8;
        }
        out
    }

    #[test]
    fn schedule_covers_all_channel_cells_once() {
        let mut seen = [[false; 24]; 4];
        for i in 0..FRAME_DIBITS {
            assert!(!seen[W[i]][X[i]]);
            assert!(!seen[Y[i]][Z[i]]);
            seen[W[i]][X[i]] = true;
            seen[Y[i]][Z[i]] = true;
        }
        assert_eq!(seen[0].iter().filter(|s| **s).count(), 24);
        assert_eq!(seen[1].iter().filter(|s| **s).count(), 23);
        assert_eq!(seen[2].iter().filter(|s| **s).count(), 11);
        assert_eq!(seen[3].iter().filter(|s| **s).count(), 14);
    }

    #[test]
    fn golay_corrects_every_pattern_up_to_three_errors() {
        let data = 0xabc;
        let word = encode_golay23(data);
        assert_eq!(golay23_correct(word).0, word);
        for a in 0..23 {
            let w1 = word ^ (1 << a);
            let (c1, n1) = golay23_correct(w1);
            assert_eq!((c1 >> 11, n1), (u32::from(data), 1));
            for b in a + 1..23 {
                let w2 = w1 ^ (1 << b);
                let (c2, n2) = golay23_correct(w2);
                assert_eq!((c2 >> 11, n2), (u32::from(data), 2));
                for c in b + 1..23 {
                    let w3 = w2 ^ (1 << c);
                    let (c3, n3) = golay23_correct(w3);
                    assert_eq!((c3 >> 11, n3), (u32::from(data), 3));
                }
            }
        }
        // A wrong overall parity bit is ignored, like the reference decoder does.
        let mut channel = encode_channel(&synthetic_info(7));
        channel[0] ^= 1;
        assert_eq!(decode_frame(&channel).bits, synthetic_info(7));
    }

    #[test]
    fn deinterleaves_and_decodes_three_frames() {
        let infos = [synthetic_info(11), synthetic_info(22), synthetic_info(33)];
        let mut bits = [0u8; VOICE_BITS];
        for (f, info) in infos.iter().enumerate() {
            let channel = encode_channel(info);
            let interleaved = interleave_frame(&channel);
            bits[f * 72..(f + 1) * 72].copy_from_slice(&interleaved);
        }
        let frames = decode_bits(&bits);
        for (f, frame) in frames.iter().enumerate() {
            assert_eq!(frame.bits, infos[f]);
            assert_eq!(frame.corrected, 0);
        }
    }

    #[test]
    fn extracts_the_216_bits_around_the_centre() {
        let mut dibits = [0u8; 132];
        for (i, d) in dibits[..54].iter_mut().enumerate() {
            *d = ((i * 7) % 4) as u8;
        }
        for (i, d) in dibits[78..].iter_mut().enumerate() {
            *d = ((i * 5 + 1) % 4) as u8;
        }
        let bits = extract_bits(&dibits).unwrap();
        let mut k = 0;
        for &d in dibits[..54].iter().chain(dibits[78..].iter()) {
            assert_eq!((bits[k], bits[k + 1]), ((d >> 1) & 1, d & 1));
            k += 2;
        }
        assert!(extract_bits(&dibits[..131]).is_none());
    }

    #[test]
    fn corrects_errors_in_c0_and_c1_and_reports_the_count() {
        let info = synthetic_info(99);
        let mut channel = encode_channel(&info);
        // Flip one parity bit of C0 and one data bit of C1 (after its modulation).
        channel[24 + 3] ^= 1;
        channel[24 + 22] ^= 1;
        let frame = decode_frame(&channel);
        assert_eq!(frame.bits, info);
        assert_eq!(frame.corrected, 2);
    }

    #[test]
    fn decodes_a_synthetic_burst() {
        let infos = [synthetic_info(1), synthetic_info(2), synthetic_info(3)];
        let mut bits = [0u8; VOICE_BITS];
        for (f, info) in infos.iter().enumerate() {
            bits[f * 72..(f + 1) * 72].copy_from_slice(&interleave_frame(&encode_channel(info)));
        }
        let mut burst = [0u8; 132];
        for i in 0..54 {
            burst[i] = bits[2 * i] << 1 | bits[2 * i + 1];
            burst[78 + i] = bits[108 + 2 * i] << 1 | bits[108 + 2 * i + 1];
        }
        let frames = decode_burst(&burst).unwrap();
        for (f, frame) in frames.iter().enumerate() {
            assert_eq!(frame.bits, infos[f]);
            assert_eq!(frame.corrected, 0);
        }
    }
}
