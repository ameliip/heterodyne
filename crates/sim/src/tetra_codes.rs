//! TETRA downlink channel coding for the generator (ETSI EN 300 392-2, clause 8), written
//! from the transmitter side and independent of the decoder: CRC, 2/3 punctured convolutional
//! code, block interleaving, scrambling and Reed-Muller (30,14) of the broadcast block.

/// Scrambling sequence (8.2.5.2): p(k) = Σ c(j)·p(k − j) with the taps of the polynomial
/// 1 + x + x² + x⁴ + x⁵ + x⁷ + x⁸ + x¹⁰ + x¹¹ + x¹² + x¹⁶ + x²² + x²³ + x²⁶ + x³²,
/// starting from p(−31) = p(−30) = 1 and p(k) = e(1 − k) for k = −29 … 0, where
/// e(1) … e(30) are MCC (10 bits), MNC (14) and colour (6), from the most significant.
/// For the BSCH all the e are 0.
pub fn scrambling(mcc: u16, mnc: u16, colour: u8, n: usize) -> Vec<u8> {
    const J: [usize; 14] = [1, 2, 4, 5, 7, 8, 10, 11, 12, 16, 22, 23, 26, 32];
    let mut e = Vec::with_capacity(30);
    e.extend((0..10).rev().map(|k| (mcc >> k & 1) as u8));
    e.extend((0..14).rev().map(|k| (mnc >> k & 1) as u8));
    e.extend((0..6).rev().map(|k| colour >> k & 1));
    // p[0] is p(−31), p[31] is p(0).
    let mut p = vec![1u8, 1];
    p.extend(e.iter().rev());
    for _ in 0..n {
        let k = p.len();
        p.push(J.iter().fold(0, |acc, &j| acc ^ p[k - j]));
    }
    p[32..].to_vec()
}

/// 16-bit FCS (8.2.3.3): remainder of the division by x¹⁶ + x¹² + x⁵ + 1 of the bits
/// followed by 16 zeros, with the first 16 bits inverted (all-ones register), complemented.
pub fn fcs(bits: &[u8]) -> [u8; 16] {
    let mut m: Vec<u8> = bits.to_vec();
    m.extend([0u8; 16]);
    for b in m.iter_mut().take(16) {
        *b ^= 1;
    }
    const G: [u8; 17] = [1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    for i in 0..bits.len() {
        if m[i] == 1 {
            for (k, g) in G.iter().enumerate() {
                m[i + k] ^= g;
            }
        }
    }
    let mut out = [0u8; 16];
    for (o, r) in out.iter_mut().zip(&m[bits.len()..]) {
        *o = r ^ 1;
    }
    out
}

/// Rate-1/4 mother code (8.2.3.1.1) and 2/3 puncturing (8.2.3.1.3): j-th output bit (from 1)
/// = bit k of the mother code with k = 8·⌊(j−1)/3⌋ + P(j − 3·⌊(j−1)/3⌋),
/// P(1) = 1, P(2) = 2, P(3) = 5.
pub fn rcpc_2_3(type2: &[u8]) -> Vec<u8> {
    // Coefficients of 1, D, D², D³, D⁴.
    const G: [[u8; 5]; 4] = [
        [1, 1, 0, 0, 1],
        [1, 0, 1, 1, 1],
        [1, 1, 1, 0, 1],
        [1, 1, 0, 1, 1],
    ];
    let at = |i: isize| -> u8 { if i < 0 { 0 } else { type2[i as usize] } };
    let mut mother = Vec::with_capacity(4 * type2.len());
    for i in 0..type2.len() as isize {
        for g in &G {
            mother.push((0..5).fold(0, |acc, d| acc ^ (g[d] & at(i - d as isize))));
        }
    }
    const P: [usize; 4] = [0, 1, 2, 5];
    (1..=type2.len() * 3 / 2)
        .map(|j| {
            let q = (j - 1) / 3;
            mother[8 * q + P[j - 3 * q] - 1]
        })
        .collect()
}

/// Block interleaving (8.2.4.1): bit i (from 1) goes to position 1 + (a·i mod K).
pub fn block_interleave(type3: &[u8], a: usize) -> Vec<u8> {
    let k = type3.len();
    let mut out = vec![0; k];
    for i in 1..=k {
        out[(a * i) % k] = type3[i - 1];
    }
    out
}

/// Complete block: information, FCS, tail, code, interleaving, scrambling.
pub fn encode(info: &[u8], a: usize, scramble: &[u8]) -> Vec<u8> {
    let mut t2 = info.to_vec();
    t2.extend(fcs(info));
    t2.extend([0u8; 4]);
    let t4 = block_interleave(&rcpc_2_3(&t2), a);
    t4.iter().zip(scramble).map(|(b, s)| b ^ s).collect()
}

/// Generator matrix of the shortened Reed-Muller (30,14) code (8.2.3.2), non-systematic part:
/// row i for information bit i.
const RM_GEN: [[u8; 16]; 14] = [
    [1, 0, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 0, 0, 0, 0],
    [0, 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0],
    [1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0],
    [1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0],
    [1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0],
    [0, 1, 0, 1, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0],
    [0, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 0, 1, 1, 1, 0],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1],
    [1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1],
    [0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1],
    [0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1],
    [0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1],
    [0, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1],
    [0, 0, 0, 0, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1],
];

/// Broadcast block: 14 information bits and 16 of parity, then the scrambling.
pub fn encode_bbk(info: &[u8], scramble: &[u8]) -> Vec<u8> {
    let mut w = info.to_vec();
    w.extend((0..16).map(|c| {
        RM_GEN
            .iter()
            .zip(info)
            .fold(0, |acc, (row, &bit)| acc ^ (bit & row[c]))
    }));
    w.iter().zip(scramble).map(|(b, s)| b ^ s).collect()
}

//------------------------------------------------------------------------------
// TCH/S (speech traffic channel): rate-1/3 RCPC, matrix interleaving. The encoder
// mirrors the ETSI reference (sub_cc.c) but produces 0/1 bits (the descrambled
// type-4 bits), which the caller scrambles with the extended colour code.
//------------------------------------------------------------------------------

// Channel tables generated from the ETSI reference (arrays.tab).
include!("tch_tables.rs");

/// Bits in a full-rate TCH/S slot and the sensitivity-class sizes.
pub const TCH_FRAME_BITS: usize = 137;
const N0_2: usize = 102;
const N1_2: usize = 112;
const N2_2: usize = 60;
const N0: usize = 51;
const N1: usize = 56;
const N2: usize = 30;

/// Rate-1/3 mother-code output (G1 in bit 2, G2 in bit 1, G3 in bit 0).
fn tch_mother_output(state: u8, bit: u8) -> u8 {
    let d = |k: u8| (state >> (k - 1)) & 1;
    let g1 = bit ^ d(1) ^ d(2) ^ d(3) ^ d(4);
    let g2 = bit ^ d(1) ^ d(3) ^ d(4);
    let g3 = bit ^ d(2) ^ d(4);
    g1 << 2 | g2 << 1 | g3
}

/// RCPC encode class 1 (`c1`, matrix `p1`) and class 2 (`c2`, matrix `p2`) as one
/// continuous code: the encoder state carries over, and only class 2 has the tail
/// bits.
fn rcpc_encode_tch(c1: &[u8], c2: &[u8], p1: &[u8; 24], p2: &[u8; 24]) -> Vec<u8> {
    let mut state = 0u8;
    let mut out = Vec::new();
    for (i, &b) in c1.iter().enumerate() {
        let o = tch_mother_output(state, b);
        let step = i % 8;
        for g in 0..3 {
            if p1[g * 8 + step] == 1 {
                out.push((o >> (2 - g)) & 1);
            }
        }
        state = (state << 1 | b) & 0xf;
    }
    for (i, &b) in c2.iter().enumerate() {
        let o = tch_mother_output(state, b);
        let step = i % 8;
        for g in 0..3 {
            if p2[g * 8 + step] == 1 {
                out.push((o >> (2 - g)) & 1);
            }
        }
        state = (state << 1 | b) & 0xf;
    }
    out
}

/// Matrix interleave of a 432-bit speech frame (24 lines × 18 columns).
fn tch_interleave(type3: &[u8]) -> Vec<u8> {
    const LINES: usize = 24;
    const COLUMNS: usize = 18;
    let mut out = vec![0u8; type3.len()];
    for cols in 0..COLUMNS {
        for lines in 0..LINES {
            out[cols * LINES + lines] = type3[lines * COLUMNS + cols];
        }
    }
    out
}

/// Signalling interleave of a 216-bit half slot (block interleave, a = 101).
fn tch_interleave_half(type3: &[u8]) -> Vec<u8> {
    let k = type3.len();
    let mut out = vec![0u8; k];
    for (i, &b) in type3.iter().enumerate() {
        out[(101 * (i + 1)) % k] = b;
    }
    out
}

/// 8-bit (or 4-bit for a stolen half slot) CRC over the class-2 bits.
fn tch_build_crc(ordered: &mut [u8], stolen: bool) {
    let (c2, n2, crc) = if stolen {
        (N0 + N1, N2, 4usize)
    } else {
        (N0_2 + N1_2, N2_2, 8usize)
    };
    let tables: &[&[u8]] = if stolen {
        &[&FS_TAB_CRC1, &FS_TAB_CRC2, &FS_TAB_CRC3, &FS_TAB_CRC4]
    } else {
        &[
            &TAB_CRC1, &TAB_CRC2, &TAB_CRC3, &TAB_CRC4, &TAB_CRC5, &TAB_CRC6, &TAB_CRC7, &TAB_CRC8,
        ]
    };
    for k in 0..crc {
        let parity = tables[k]
            .iter()
            .map(|&p| ordered[c2 + p as usize - 1])
            .fold(0u8, |a, b| a ^ b);
        ordered[c2 + n2 + k] = parity;
    }
}

/// Channel-encode two speech frames into a full-rate TCH/S block (432 descrambled bits).
pub fn encode_tch_full(frames: &[[u8; TCH_FRAME_BITS]; 2]) -> Vec<u8> {
    // Sensitivity classes: class 0 (2 × 51), class 1 (2 × 56), class 2 (2 × 30),
    // then 8 CRC bits and 4 tail bits.
    let mut ordered = vec![0u8; N0_2 + N1_2 + N2_2 + 8 + 4];
    for (i, &p) in TAB0.iter().enumerate() {
        ordered[2 * i] = frames[0][p as usize - 1];
        ordered[2 * i + 1] = frames[1][p as usize - 1];
    }
    for (i, &p) in TAB1.iter().enumerate() {
        ordered[N0_2 + 2 * i] = frames[0][p as usize - 1];
        ordered[N0_2 + 2 * i + 1] = frames[1][p as usize - 1];
    }
    for (i, &p) in TAB2.iter().enumerate() {
        ordered[N0_2 + N1_2 + 2 * i] = frames[0][p as usize - 1];
        ordered[N0_2 + N1_2 + 2 * i + 1] = frames[1][p as usize - 1];
    }
    tch_build_crc(&mut ordered, false);
    let class1 = &ordered[N0_2..N0_2 + N1_2];
    let class2 = &ordered[N0_2 + N1_2..];
    let coded = rcpc_encode_tch(class1, class2, &A1, &A2);
    let mut out = ordered[..N0_2].to_vec();
    out.extend(coded);
    tch_interleave(&out)
}

/// Channel-encode one speech frame into a stolen half slot (216 descrambled bits).
pub fn encode_tch_half(frame: &[u8; TCH_FRAME_BITS]) -> Vec<u8> {
    let mut ordered = vec![0u8; N0 + N1 + N2 + 4 + 4];
    for (i, &p) in TAB0.iter().enumerate() {
        ordered[i] = frame[p as usize - 1];
    }
    for (i, &p) in TAB1.iter().enumerate() {
        ordered[N0 + i] = frame[p as usize - 1];
    }
    for (i, &p) in TAB2.iter().enumerate() {
        ordered[N0 + N1 + i] = frame[p as usize - 1];
    }
    tch_build_crc(&mut ordered, true);
    let class1 = &ordered[N0..N0 + N1];
    let class2 = &ordered[N0 + N1..];
    let coded = rcpc_encode_tch(class1, class2, &A1, &FS_A2);
    let mut out = ordered[..N0].to_vec();
    out.extend(coded);
    tch_interleave_half(&out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scrambling_starts_as_in_the_standard() {
        // BSCH: p(1) = p(−31) = 1, p(2) = p(1) + p(−30) = 0, p(3) = p(2) + p(1) = 1.
        assert_eq!(&scrambling(0, 0, 0, 3), &[1, 0, 1]);
    }

    #[test]
    fn fcs_gives_the_ccitt_residue() {
        // The register over the whole block (information and FCS) gives the fixed remainder
        // 0x1D0F.
        let info: Vec<u8> = (0..60)
            .map(|i| u8::from(i % 7 == 2 || i % 5 == 0))
            .collect();
        let mut all = info.clone();
        all.extend(fcs(&info));
        let mut reg = 0xffffu16;
        for b in all {
            let top = (reg >> 15) as u8 ^ b;
            reg <<= 1;
            if top == 1 {
                reg ^= 0x1021;
            }
        }
        assert_eq!(reg, 0x1d0f);
    }

    #[test]
    fn punctured_code_has_three_halves_the_length() {
        let t2 = vec![1u8; 80];
        assert_eq!(rcpc_2_3(&t2).len(), 120);
        // First bit 1, zero state: the four outputs are 1, G1 and G2 remain.
        assert_eq!(&rcpc_2_3(&[1, 0])[..2], &[1, 1]);
    }
}
