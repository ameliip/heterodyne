//! TETRA downlink channel coding (ETSI EN 300 392-2, clause 8): from the received type 5
//! bits to the type 1 bits of the blocks.
//!
//! Type 1 (information) → type 2 (plus 16 CRC bits and 4 tail bits) → type 3 (16-state
//! convolutional code of rate 1/4, punctured to 2/3) → type 4 (block interleaving) → type 5
//! (scrambling with the extended colour code). The broadcast block (AACH) has instead a
//! shortened Reed-Muller (30,14) code, without CRC.

/// Value reserved for the bits removed by puncturing in the mother code.
const ERASED: u8 = 2;

/// Scrambling register taps (8.2.5.2): p(k) is the sum of p(k − j) for these j.
const SCRAMBLER_TAPS: [u32; 14] = [1, 2, 4, 5, 7, 8, 10, 11, 12, 16, 22, 23, 26, 32];

/// BSCH scrambling code: the 30 bits of the extended colour code set to zero.
pub const BSCH_SCRAMBLING: u32 = 0;

/// Extended colour code (8.2.5.2): MCC (10 bits), MNC (14) and colour (6), from the most
/// significant; it is the seed of the scrambling of all the blocks of the cell except the
/// BSCH.
pub fn extended_colour_code(mcc: u16, mnc: u16, colour_code: u8) -> u32 {
    (u32::from(mcc & 0x3ff) << 20) | (u32::from(mnc & 0x3fff) << 6) | u32::from(colour_code & 0x3f)
}

/// Scrambling sequence of `n` bits for the extended colour code `code` (30 bits).
pub fn scrambling_sequence(code: u32, n: usize) -> Vec<u8> {
    // Register bit j−1 is p(k − j): at the start p(0) = e(1) … p(−29) = e(30), the most
    // significant bit of the code is e(1); p(−30) = p(−31) = 1.
    let mut reg = (0..30).fold(0u32, |r, i| r | ((code >> (29 - i)) & 1) << i) | 0b11 << 30;
    let mask = SCRAMBLER_TAPS.iter().fold(0u32, |m, j| m | 1 << (j - 1));
    (0..n)
        .map(|_| {
            let bit = (reg & mask).count_ones() & 1;
            reg = reg << 1 | bit;
            bit as u8
        })
        .collect()
}

/// Removes (or applies) the scrambling.
pub fn descramble(bits: &[u8], code: u32) -> Vec<u8> {
    bits.iter()
        .zip(scrambling_sequence(code, bits.len()))
        .map(|(b, s)| b ^ s)
        .collect()
}

/// Position (from 0) of the type 4 bit carrying the type 3 bit number `i` (from 0) in a
/// block of `k` bits interleaved with step `a` (8.2.4.1).
fn interleaved_position(k: usize, a: usize, i: usize) -> usize {
    (a * (i + 1)) % k
}

/// Block deinterleaving: from the type 4 bits to the type 3 ones.
pub fn deinterleave(type4: &[u8], a: usize) -> Vec<u8> {
    let k = type4.len();
    (0..k)
        .map(|i| type4[interleaved_position(k, a, i)])
        .collect()
}

/// Block interleaving: from the type 3 bits to the type 4 ones.
pub fn interleave(type3: &[u8], a: usize) -> Vec<u8> {
    let k = type3.len();
    let mut out = vec![0; k];
    for (i, &b) in type3.iter().enumerate() {
        out[interleaved_position(k, a, i)] = b;
    }
    out
}

/// Mother-code outputs (8.2.3.1.1) for bit `bit` with the four previous bits in `state`
/// (the most recent in bit 0): G1 = 1 + D + D⁴, G2 = 1 + D² + D³ + D⁴, G3 = 1 + D + D² +
/// D⁴, G4 = 1 + D + D³ + D⁴; G1 in bit 3 of the result.
fn mother_output(state: u8, bit: u8) -> u8 {
    let d = |k: u8| (state >> (k - 1)) & 1;
    let g1 = bit ^ d(1) ^ d(4);
    let g2 = bit ^ d(2) ^ d(3) ^ d(4);
    let g3 = bit ^ d(1) ^ d(2) ^ d(4);
    let g4 = bit ^ d(1) ^ d(3) ^ d(4);
    g1 << 3 | g2 << 2 | g3 << 1 | g4
}

/// Position (from 0) in the mother code of the punctured bit number `j` (from 0), rate 2/3
/// (8.2.3.1.3): of each pair of input bits the G1 and G2 of the first and the G1 of the
/// second are kept.
fn punctured_position(j: usize) -> usize {
    const KEPT: [usize; 3] = [0, 1, 4];
    8 * (j / 3) + KEPT[j % 3]
}

/// 2/3 punctured convolutional code: from the type 2 bits to the type 3 ones.
pub fn encode_rcpc(type2: &[u8]) -> Vec<u8> {
    let mut state = 0u8;
    let mut mother = Vec::with_capacity(4 * type2.len());
    for &b in type2 {
        let o = mother_output(state, b);
        mother.extend((0..4).map(|k| (o >> (3 - k)) & 1));
        state = (state << 1 | b) & 0xf;
    }
    (0..type2.len() * 3 / 2)
        .map(|j| mother[punctured_position(j)])
        .collect()
}

/// Hard-decision Viterbi decoding of the 2/3 punctured code: from the type 3 bits to the
/// `n` type 2 bits (tail included: the path must end in the zero state).
pub fn decode_rcpc(type3: &[u8], n: usize) -> Vec<u8> {
    let mut mother = vec![ERASED; 4 * n];
    for (j, &b) in type3.iter().enumerate() {
        if let Some(m) = mother.get_mut(punctured_position(j)) {
            *m = b;
        }
    }
    const UNREACHED: u32 = u32::MAX / 2;
    let mut metric = [UNREACHED; 16];
    metric[0] = 0;
    // For each step and destination state, the oldest bit of the starting state.
    let mut decisions: Vec<u16> = Vec::with_capacity(n);
    for step in 0..n {
        let rx = &mother[4 * step..4 * step + 4];
        let mut next = [UNREACHED; 16];
        let mut dec = 0u16;
        for (to, slot) in next.iter_mut().enumerate() {
            let bit = (to & 1) as u8;
            for old in 0..2u8 {
                let from = (to >> 1) as u8 | old << 3;
                let o = mother_output(from, bit);
                let cost = (0..4)
                    .filter(|&k| rx[k] != ERASED && rx[k] != (o >> (3 - k)) & 1)
                    .count() as u32;
                let m = metric[usize::from(from)].saturating_add(cost);
                if m < *slot {
                    *slot = m;
                    if old == 1 {
                        dec |= 1 << to;
                    } else {
                        dec &= !(1 << to);
                    }
                }
            }
        }
        metric = next;
        decisions.push(dec);
    }
    let mut out = vec![0u8; n];
    let mut state = 0usize;
    for step in (0..n).rev() {
        out[step] = (state & 1) as u8;
        let old = (decisions[step] >> state) & 1;
        state = (state >> 1) | usize::from(old) << 3;
    }
    out
}

/// CRC-16 of the bits (8.2.3.3): polynomial x¹⁶ + x¹² + x⁵ + 1, all-ones initial register,
/// from the first bit. The block carries the one's complement, from the most significant bit.
pub fn crc16(bits: &[u8]) -> u16 {
    bits.iter().fold(0xffff, |crc: u16, &b| {
        let top = (crc >> 15) as u8 ^ (b & 1);
        let crc = crc << 1;
        if top == 1 { crc ^ 0x1021 } else { crc }
    })
}

/// True if the 16 bits after the first `k` are the right CRC of the first `k`.
pub fn crc_ok(type2: &[u8], k: usize) -> bool {
    let fcs = type2[k..k + 16]
        .iter()
        .fold(0u16, |v, &b| v << 1 | u16::from(b));
    !crc16(&type2[..k]) == fcs
}

/// A block type with the convolutional code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlockCoding {
    /// Type 3, 4 and 5 bits.
    pub coded_bits: usize,
    /// Information bits (type 1).
    pub info_bits: usize,
    /// Interleaving step.
    pub interleave_a: usize,
}

impl BlockCoding {
    /// Type 2 bits: information, CRC and tail.
    pub fn type2_bits(self) -> usize {
        self.info_bits + 16 + 4
    }
}

/// BSCH: block 1 of the synchronization burst.
pub const BSCH: BlockCoding = BlockCoding {
    coded_bits: 120,
    info_bits: 60,
    interleave_a: 11,
};
/// Half slot (SCH/HD, BNCH, STCH): a block of 216 bits.
pub const HALF_SLOT: BlockCoding = BlockCoding {
    coded_bits: 216,
    info_bits: 124,
    interleave_a: 101,
};
/// Full slot (SCH/F): the two blocks of a normal burst with the n training.
pub const FULL_SLOT: BlockCoding = BlockCoding {
    coded_bits: 432,
    info_bits: 268,
    interleave_a: 103,
};

/// A decoded block.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Decoded {
    /// Type 1 bits.
    pub info: Vec<u8>,
    pub crc_ok: bool,
    /// Received type 3 bits differing from the re-encoded ones (the errors corrected by the
    /// Viterbi, if the CRC matches).
    pub corrected: u32,
}

/// From the type 5 bits of a block to the type 1 bits, with the extended colour code `code`.
pub fn decode_block(coding: BlockCoding, type5: &[u8], code: u32) -> Decoded {
    debug_assert_eq!(type5.len(), coding.coded_bits);
    let type4 = descramble(type5, code);
    let type3 = deinterleave(&type4, coding.interleave_a);
    let type2 = decode_rcpc(&type3, coding.type2_bits());
    let crc_ok = crc_ok(&type2, coding.info_bits);
    let corrected = encode_rcpc(&type2)
        .iter()
        .zip(&type3)
        .filter(|(a, b)| a != b)
        .count() as u32;
    Decoded {
        info: type2[..coding.info_bits].to_vec(),
        crc_ok,
        corrected,
    }
}

/// From the type 1 bits to the type 5 bits (for the tests and for re-encoding).
pub fn encode_block(coding: BlockCoding, info: &[u8], code: u32) -> Vec<u8> {
    debug_assert_eq!(info.len(), coding.info_bits);
    let fcs = !crc16(info);
    let mut type2 = info.to_vec();
    type2.extend((0..16).map(|k| ((fcs >> (15 - k)) & 1) as u8));
    type2.extend([0; 4]);
    let type4 = interleave(&encode_rcpc(&type2), coding.interleave_a);
    descramble(&type4, code)
}

/// Parity part of the generator matrix of the shortened Reed-Muller (30,14) code (8.2.3.2):
/// one row per information bit, the first parity bit in the most significant bit.
const RM_PARITY: [u16; 14] = [
    0b1001_1011_0110_0000,
    0b0010_1101_1110_0000,
    0b1111_1100_0010_0000,
    0b1110_0000_0011_1100,
    0b1001_1000_0011_1010,
    0b0101_0100_0011_0110,
    0b0010_1100_0010_1110,
    0b1111_1111_1101_1111,
    0b1000_0011_0011_1001,
    0b0100_0010_1011_0101,
    0b0010_0001_1010_1101,
    0b0001_0010_0111_0011,
    0b0000_1001_0110_1011,
    0b0000_0100_1110_0111,
];

/// Reed-Muller codeword of the 14 bits `info` (the first in bit 13): 30 bits, the 14
/// information ones in bits 29-16, the parity in bits 15-0.
pub fn rm_encode(info: u16) -> u32 {
    let parity = (0..14)
        .filter(|i| (info >> (13 - i)) & 1 == 1)
        .fold(0u16, |p, i| p ^ RM_PARITY[i]);
    u32::from(info & 0x3fff) << 16 | u32::from(parity)
}

/// Maximum errors corrected in the broadcast block (minimum distance 8: up to 3 certain).
pub const RM_MAX_ERRORS: u32 = 3;

/// Maximum-likelihood decoding of 30 bits (the first in bit 29): information and corrected
/// errors, or `None` if the nearest word is more than [`RM_MAX_ERRORS`] bits away.
pub fn rm_decode(word: u32) -> Option<(u16, u32)> {
    let (info, errors) = (0..1u16 << 14)
        .map(|i| (i, (rm_encode(i) ^ word).count_ones()))
        .min_by_key(|&(_, e)| e)
        .expect("16384 words");
    (errors <= RM_MAX_ERRORS).then_some((info, errors))
}

/// Bits (one per byte, the first most significant) as a number.
pub fn bits_value(bits: &[u8]) -> u32 {
    bits.iter().fold(0, |v, &b| v << 1 | u32::from(b & 1))
}

//------------------------------------------------------------------------------
// TCH/S (speech traffic channel): rate-1/3 RCPC, matrix interleaving, reordering
// into codec frames (ETSI EN 300 395-2 / 392-2 clause 23). Unlike the control
// channels above, the speech channel uses a rate-1/3 mother code (K = 5,
// G1 = 1+D+D²+D³+D⁴, G2 = 1+D+D³+D⁴, G3 = 1+D²+D⁴) and a 24 × 18 matrix
// interleaver.
//------------------------------------------------------------------------------

// Channel tables generated from the ETSI reference (arrays.tab).
include!("tch_tables.rs");

/// Bits in a full-rate TCH/S slot and the sensitivity-class sizes.
pub const TCH_FULL_BITS: usize = 432;
pub const TCH_HALF_BITS: usize = 216;
/// One ACELP speech frame.
pub const TCH_FRAME_BITS: usize = 137;
const N0_2: usize = 102;
const N1_2: usize = 112;
const N2_2: usize = 60;
const N1_2_CODED: usize = 168;
const N0: usize = 51;
const N1: usize = 56;
const N2: usize = 30;
const N1_CODED: usize = 84;

/// Rate-1/3 mother-code output (G1 in bit 2, G2 in bit 1, G3 in bit 0).
fn tch_mother_output(state: u8, bit: u8) -> u8 {
    let d = |k: u8| (state >> (k - 1)) & 1;
    let g1 = bit ^ d(1) ^ d(2) ^ d(3) ^ d(4);
    let g2 = bit ^ d(1) ^ d(3) ^ d(4);
    let g3 = bit ^ d(2) ^ d(4);
    g1 << 2 | g2 << 1 | g3
}

/// Hard-decision Viterbi decode of the rate-1/3 punctured code. Class 1 (`n1` bits,
/// matrix `p1`) and class 2 (`n2` bits, matrix `p2`) form one continuous code: the
/// encoder state carries over, and only class 2 has the tail bits that bring the
/// final state back to zero. The path is traced back from state zero.
fn decode_rcpc_tch(
    c1: &[u8],
    c2: &[u8],
    n1: usize,
    n2: usize,
    p1: &[u8; 24],
    p2: &[u8; 24],
) -> Vec<u8> {
    const ERASED: u8 = 2;
    let n = n1 + n2;
    let mut mother = vec![ERASED; 3 * n];
    let mut cursor = 0;
    for i in 0..n1 {
        let step = i % 8;
        for g in 0..3 {
            if p1[g * 8 + step] == 1 {
                mother[3 * i + g] = c1[cursor];
                cursor += 1;
            }
        }
    }
    debug_assert_eq!(cursor, c1.len());
    cursor = 0;
    for i in 0..n2 {
        let step = i % 8;
        for g in 0..3 {
            if p2[g * 8 + step] == 1 {
                mother[3 * (n1 + i) + g] = c2[cursor];
                cursor += 1;
            }
        }
    }
    debug_assert_eq!(cursor, c2.len());
    const UNREACHED: u32 = u32::MAX / 2;
    let mut metric = [UNREACHED; 16];
    metric[0] = 0;
    let mut decisions: Vec<u16> = Vec::with_capacity(n);
    for step in 0..n {
        let rx = &mother[3 * step..3 * step + 3];
        let mut next = [UNREACHED; 16];
        let mut dec = 0u16;
        for (to, slot) in next.iter_mut().enumerate() {
            let bit = (to & 1) as u8;
            for old in 0..2u8 {
                let from = (to >> 1) as u8 | old << 3;
                let o = tch_mother_output(from, bit);
                let cost = (0..3)
                    .filter(|&k| rx[k] != ERASED && rx[k] != (o >> (2 - k)) & 1)
                    .count() as u32;
                let m = metric[usize::from(from)].saturating_add(cost);
                if m < *slot {
                    *slot = m;
                    if old == 1 {
                        dec |= 1 << to;
                    } else {
                        dec &= !(1 << to);
                    }
                }
            }
        }
        metric = next;
        decisions.push(dec);
    }
    let mut out = vec![0u8; n];
    let mut state = 0usize;
    for step in (0..n).rev() {
        out[step] = (state & 1) as u8;
        let old = (decisions[step] >> state) & 1;
        state = (state >> 1) | usize::from(old) << 3;
    }
    out
}

/// Matrix deinterleave of a 432-bit speech frame (24 lines × 18 columns).
fn tch_deinterleave(type4: &[u8]) -> Vec<u8> {
    const LINES: usize = 24;
    const COLUMNS: usize = 18;
    debug_assert_eq!(type4.len(), LINES * COLUMNS);
    (0..type4.len())
        .map(|i| type4[(i % COLUMNS) * LINES + i / COLUMNS])
        .collect()
}

/// Signalling deinterleave of a 216-bit half slot (block interleave, a = 101).
fn tch_deinterleave_half(type4: &[u8]) -> Vec<u8> {
    let k = type4.len();
    (0..k).map(|i| type4[(101 * (i + 1)) % k]).collect()
}

/// Bad-frame indicator: the CRC bits (8, or 4 for a stolen half slot) over the
/// class-2 bits.
fn tch_bfi(decoded: &[u8], stolen: bool) -> bool {
    let (n0, n1, n2, crc) = if stolen {
        (N0, N1, N2, 4usize)
    } else {
        (N0_2, N1_2, N2_2, 8usize)
    };
    let start = n0 + n1;
    let tables: &[&[u8]] = if stolen {
        &[&FS_TAB_CRC1, &FS_TAB_CRC2, &FS_TAB_CRC3, &FS_TAB_CRC4]
    } else {
        &[
            &TAB_CRC1, &TAB_CRC2, &TAB_CRC3, &TAB_CRC4, &TAB_CRC5, &TAB_CRC6, &TAB_CRC7, &TAB_CRC8,
        ]
    };
    (0..crc).any(|k| {
        let parity = tables[k]
            .iter()
            .map(|&p| decoded[start + p as usize - 1])
            .fold(0u8, |a, b| a ^ b);
        parity != decoded[start + n2 + k]
    })
}

/// Reorder the decoded sensitivity classes into one or two 137-bit codec frames.
fn unbuild_classes(decoded: &[u8], stolen: bool) -> Vec<[u8; TCH_FRAME_BITS]> {
    let frames_n = if stolen { 1 } else { 2 };
    let mut frames = vec![[0u8; TCH_FRAME_BITS]; frames_n];
    // Class start offsets in the decoded array: class 0, 1, 2.
    let (c0, c1, c2) = if stolen {
        (0, N0, N0 + N1)
    } else {
        (0, N0_2, N0_2 + N1_2)
    };
    for (i, &p) in TAB0.iter().enumerate() {
        for (f, frame) in frames.iter_mut().enumerate() {
            let src = if stolen { c0 + i } else { c0 + 2 * i + f };
            frame[p as usize - 1] = decoded[src];
        }
    }
    for (i, &p) in TAB1.iter().enumerate() {
        for (f, frame) in frames.iter_mut().enumerate() {
            let src = if stolen { c1 + i } else { c1 + 2 * i + f };
            frame[p as usize - 1] = decoded[src];
        }
    }
    for (i, &p) in TAB2.iter().enumerate() {
        for (f, frame) in frames.iter_mut().enumerate() {
            let src = if stolen { c2 + i } else { c2 + 2 * i + f };
            frame[p as usize - 1] = decoded[src];
        }
    }
    frames
}

/// A TCH/S block decoded into one or two speech frames and their bad-frame
/// indicators.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TchFrames {
    pub frames: Vec<[u8; TCH_FRAME_BITS]>,
    pub bfi: Vec<bool>,
}

/// Decode a full-rate TCH/S block (432 descrambled, interleaved bits) into two
/// speech frames.
pub fn decode_tch_full(type4: &[u8]) -> TchFrames {
    debug_assert_eq!(type4.len(), TCH_FULL_BITS);
    let deint = tch_deinterleave(type4);
    let mut decoded = deint[..N0_2].to_vec();
    decoded.extend(decode_rcpc_tch(
        &deint[N0_2..N0_2 + N1_2_CODED],
        &deint[N0_2 + N1_2_CODED..],
        N1_2,
        N2_2 + 8 + 4,
        &A1,
        &A2,
    ));
    let bfi = tch_bfi(&decoded, false);
    TchFrames {
        frames: unbuild_classes(&decoded, false),
        bfi: vec![bfi, bfi],
    }
}

/// Decode a stolen half slot (216 descrambled bits) into a single speech frame.
pub fn decode_tch_half(type4: &[u8]) -> TchFrames {
    debug_assert_eq!(type4.len(), TCH_HALF_BITS);
    let deint = tch_deinterleave_half(type4);
    let mut decoded = deint[..N0].to_vec();
    decoded.extend(decode_rcpc_tch(
        &deint[N0..N0 + N1_CODED],
        &deint[N0 + N1_CODED..],
        N1,
        N2 + 4 + 4,
        &A1,
        &FS_A2,
    ));
    let bfi = tch_bfi(&decoded, true);
    TchFrames {
        frames: unbuild_classes(&decoded, true),
        bfi: vec![bfi],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn pseudo_bits(n: usize, seed: u32) -> Vec<u8> {
        let mut x = seed.wrapping_mul(2_654_435_761) | 1;
        (0..n)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                (x & 1) as u8
            })
            .collect()
    }

    #[test]
    fn scrambling_of_the_bsch_starts_like_the_standard() {
        // With the code at zero the register starts at p(−31) = p(−30) = 1, all the rest at
        // zero: p(1) = p(−31) (tap 32) = 1, p(2) = p(1) + p(−30) = 0,
        // p(3) = p(2) + p(1) + p(−29) = 1.
        let s = scrambling_sequence(BSCH_SCRAMBLING, 16);
        assert_eq!(&s[..3], &[1, 0, 1]);
        // The first 16 for the BSCH as given by osmo-tetra (tetra_scramb.c), then those of
        // a fictitious cell (regression).
        assert_eq!(s, [1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 0]);
        let code = extended_colour_code(999, 999, 37);
        assert_eq!(code, 999 << 20 | 999 << 6 | 37);
        assert_eq!(
            scrambling_sequence(code, 16),
            [0, 1, 1, 0, 1, 1, 1, 0, 0, 1, 0, 1, 1, 1, 0, 1]
        );
        assert_ne!(scrambling_sequence(code, 64), scrambling_sequence(0, 64));
        let bits = pseudo_bits(216, 3);
        assert_eq!(descramble(&descramble(&bits, code), code), bits);
    }

    #[test]
    fn interleaving_is_a_permutation_and_is_undone() {
        for (k, a) in [(120, 11), (216, 101), (432, 103)] {
            let mut seen = vec![false; k];
            for i in 0..k {
                seen[interleaved_position(k, a, i)] = true;
            }
            assert!(seen.iter().all(|&s| s), "{k} {a}");
            let bits = pseudo_bits(k, k as u32);
            assert_eq!(deinterleave(&interleave(&bits, a), a), bits);
        }
        // 8.2.4.1: the type 4 bit k = 1 + (a·i mod K) is the type 3 bit i.
        let t3: Vec<u8> = (0..120).map(|i| u8::from(i == 0)).collect();
        assert_eq!(interleave(&t3, 11).iter().position(|&b| b == 1), Some(11));
    }

    #[test]
    fn convolutional_code_matches_the_generators() {
        // A 1 followed by zeros: the impulse response of each generator.
        let mut state = 0u8;
        let mut outs = Vec::new();
        for b in [1u8, 0, 0, 0, 0] {
            outs.push(mother_output(state, b));
            state = (state << 1 | b) & 0xf;
        }
        // G1 = 1+D+D⁴: 1,1,0,0,1; G2 = 1+D²+D³+D⁴: 1,0,1,1,1; G3 = 1+D+D²+D⁴: 1,1,1,0,1;
        // G4 = 1+D+D³+D⁴: 1,1,0,1,1.
        let g = |k: u32| -> Vec<u8> { outs.iter().map(|o| (o >> (3 - k)) & 1).collect() };
        assert_eq!(g(0), [1, 1, 0, 0, 1]);
        assert_eq!(g(1), [1, 0, 1, 1, 1]);
        assert_eq!(g(2), [1, 1, 1, 0, 1]);
        assert_eq!(g(3), [1, 1, 0, 1, 1]);
        // 2/3 puncturing: positions 1, 2, 5 (from 1) of every group of 8.
        assert_eq!(
            (0..6).map(punctured_position).collect::<Vec<_>>(),
            [0, 1, 4, 8, 9, 12]
        );
    }

    #[test]
    fn viterbi_corrects_errors_and_ends_in_state_zero() {
        for coding in [BSCH, HALF_SLOT, FULL_SLOT] {
            let mut type2 = pseudo_bits(coding.type2_bits() - 4, 7);
            type2.extend([0; 4]);
            let mut type3 = encode_rcpc(&type2);
            assert_eq!(type3.len(), coding.coded_bits);
            assert_eq!(decode_rcpc(&type3, type2.len()), type2);
            for i in [3, 40, 77, 101] {
                type3[i] ^= 1;
            }
            assert_eq!(decode_rcpc(&type3, type2.len()), type2);
        }
    }

    #[test]
    fn crc_is_the_complemented_ccitt_remainder() {
        // CRC-16/GENIBUS ("123456789") = 0xD64E: all-ones register, final complement.
        let bits: Vec<u8> = b"123456789"
            .iter()
            .flat_map(|c| (0..8).map(move |k| (c >> (7 - k)) & 1))
            .collect();
        assert_eq!(!crc16(&bits), 0xd64e);
        let info = pseudo_bits(60, 9);
        let mut t2 = info.clone();
        let fcs = !crc16(&info);
        t2.extend((0..16).map(|k| ((fcs >> (15 - k)) & 1) as u8));
        assert!(crc_ok(&t2, 60));
        // The remainder over the whole block is the known one of the inverted CCITT.
        assert_eq!(crc16(&t2), 0x1d0f);
        t2[10] ^= 1;
        assert!(!crc_ok(&t2, 60));
    }

    #[test]
    fn blocks_round_trip_with_errors() {
        let code = extended_colour_code(999, 999, 37);
        for coding in [BSCH, HALF_SLOT, FULL_SLOT] {
            let info = pseudo_bits(coding.info_bits, coding.coded_bits as u32);
            let mut t5 = encode_block(coding, &info, code);
            let d = decode_block(coding, &t5, code);
            assert_eq!(
                (d.info.clone(), d.crc_ok, d.corrected),
                (info.clone(), true, 0)
            );
            t5[5] ^= 1;
            t5[coding.coded_bits - 9] ^= 1;
            let d = decode_block(coding, &t5, code);
            assert_eq!((d.info, d.crc_ok, d.corrected), (info, true, 2));
            // With the wrong colour code the CRC does not match.
            assert!(!decode_block(coding, &t5, code ^ 1).crc_ok);
        }
    }

    #[test]
    fn reed_muller_corrects_three_errors() {
        // Minimum distance 8 over the first words.
        let d = (1..1u16 << 14)
            .map(|i| rm_encode(i).count_ones())
            .min()
            .unwrap();
        assert_eq!(d, 8);
        let w = rm_encode(0x2a5c);
        assert_eq!(w >> 16, 0x2a5c);
        assert_eq!(rm_decode(w), Some((0x2a5c, 0)));
        assert_eq!(rm_decode(w ^ 1 << 3 ^ 1 << 17 ^ 1 << 29), Some((0x2a5c, 3)));
        assert_eq!(rm_decode(w ^ 0b1111), None);
    }

    // TCH/S vectors generated from the ETSI reference `ccoder`.
    include!("tch_vectors.rs");

    #[test]
    fn tch_full_slot_decodes_the_reference_bit_for_bit() {
        for (bits, f0, f1) in [
            (&BLOCK_0_BITS, &BLOCK_0_FRAME0, &BLOCK_0_FRAME1),
            (&BLOCK_1_BITS, &BLOCK_1_FRAME0, &BLOCK_1_FRAME1),
            (&BLOCK_2_BITS, &BLOCK_2_FRAME0, &BLOCK_2_FRAME1),
        ] {
            let got = decode_tch_full(bits);
            assert_eq!(got.bfi, vec![false, false]);
            assert_eq!(got.frames[0].as_slice(), f0.as_slice());
            assert_eq!(got.frames[1].as_slice(), f1.as_slice());
        }
    }

    #[test]
    fn tch_round_trips_through_the_generator_encoder() {
        // Encode with the simulator's independent encoder and decode back.
        for (bits, f0, f1) in [
            (&BLOCK_0_BITS, &BLOCK_0_FRAME0, &BLOCK_0_FRAME1),
            (&BLOCK_1_BITS, &BLOCK_1_FRAME0, &BLOCK_1_FRAME1),
        ] {
            let f0 = *f0;
            let f1 = *f1;
            let encoded = heterodyne_sim::tetra_codes::encode_tch_full(&[f0, f1]);
            assert_eq!(
                encoded, *bits,
                "the generator encoder must match the reference"
            );
            let got = decode_tch_full(&encoded);
            assert_eq!(got.frames[0].as_slice(), &f0);
            assert_eq!(got.frames[1].as_slice(), &f1);
        }
    }
}
