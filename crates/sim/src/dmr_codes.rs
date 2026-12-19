//! DMR burst codes on the transmitter side (ETSI TS 102 361-1, annex B): Hamming, QR (16,7),
//! Reed-Solomon (12,9), CRC, BPTC (196,96) and (128,77), Short LC. Written to generate the
//! test signals, without sharing code with the decoder.
// Code matrices read better with row and column indices.
#![allow(clippy::needless_range_loop)]

/// Systematic Hamming and QR codes from the columns of the parity-check matrix: the parity is
/// the XOR of the columns of the information positions set to 1.
fn systematic(cols: &[u16], info: u32, parity_bits: u32) -> u32 {
    let k = cols.len() as u32 - parity_bits;
    let mut parity = 0u16;
    for j in 0..k {
        if info >> (k - 1 - j) & 1 == 1 {
            parity ^= cols[j as usize];
        }
    }
    info << parity_bits | u32::from(parity)
}

pub fn hamming_13_9(info: u32) -> u32 {
    systematic(&[15, 14, 7, 10, 5, 11, 12, 6, 3, 8, 4, 2, 1], info, 4)
}

pub fn hamming_15_11(info: u32) -> u32 {
    systematic(
        &[9, 13, 15, 14, 7, 10, 5, 11, 12, 6, 3, 8, 4, 2, 1],
        info,
        4,
    )
}

pub fn hamming_16_11_4(info: u32) -> u32 {
    systematic(
        &[19, 26, 31, 28, 14, 21, 11, 22, 25, 13, 7, 16, 8, 4, 2, 1],
        info,
        5,
    )
}

pub fn qr_16_7_6(info: u32) -> u32 {
    systematic(
        &[
            79, 286, 439, 482, 457, 229, 115, 256, 128, 64, 32, 16, 8, 4, 2, 1,
        ],
        info,
        9,
    )
}

/// Hamming (17,12,3) from the five parity checks of the specification.
pub fn hamming_17_12_3(info: u32) -> u32 {
    let d: Vec<u32> = (0..12).map(|i| info >> (11 - i) & 1).collect();
    let x = |ix: &[usize]| ix.iter().fold(0, |a, i| a ^ d[*i]);
    let p = [
        x(&[0, 1, 2, 3, 6, 7, 9]),
        x(&[0, 1, 2, 3, 4, 7, 8, 10]),
        x(&[1, 2, 3, 4, 5, 8, 9, 11]),
        x(&[0, 1, 4, 5, 7, 10]),
        x(&[0, 1, 2, 5, 6, 8, 11]),
    ];
    p.iter().fold(info, |w, b| w << 1 | b)
}

/// CRC-CCITT (polynomial 0x1021, start 0, inverted) of a bit sequence.
pub fn crc_ccitt(bits: &[u8]) -> u16 {
    let mut crc = 0u16;
    for b in bits {
        let feedback = (crc >> 15 & 1) as u8 ^ b;
        crc <<= 1;
        if feedback == 1 {
            crc ^= 0x1021;
        }
    }
    !crc
}

/// Remainder of the CRC-8 (x^8 + x^2 + x + 1) of the sequence followed by eight zeros.
pub fn crc8(bits: &[u8]) -> u8 {
    let mut buf: Vec<u8> = bits.to_vec();
    buf.extend([0u8; 8]);
    for i in 0..bits.len() {
        if buf[i] == 1 {
            for (j, p) in [1, 0, 0, 0, 0, 0, 1, 1, 1].iter().enumerate() {
                buf[i + j] ^= p;
            }
        }
    }
    buf[bits.len()..].iter().fold(0, |a, b| a << 1 | b)
}

fn gf_mul(a: u8, b: u8) -> u8 {
    let (mut a, mut b, mut p) = (u16::from(a), b, 0u16);
    while b != 0 {
        if b & 1 == 1 {
            p ^= a;
        }
        a <<= 1;
        if a & 0x100 != 0 {
            a ^= 0x11D;
        }
        b >>= 1;
    }
    p as u8
}

/// Reed-Solomon (12,9) parity of the 9 bytes of an LC: remainder of `data(x)·x³` by the
/// generator `(x+α)(x+α²)(x+α³)` in GF(256) with the polynomial 0x11D.
pub fn rs_12_9(data: &[u8; 9]) -> [u8; 3] {
    let mut alpha = [1u8; 4];
    for i in 1..4 {
        alpha[i] = gf_mul(alpha[i - 1], 2);
    }
    let mut g = vec![1u8];
    for root in &alpha[1..4] {
        let mut next = vec![0u8; g.len() + 1];
        for (i, c) in g.iter().enumerate() {
            next[i] ^= c;
            next[i + 1] ^= gf_mul(*c, *root);
        }
        g = next;
    }
    let mut rem = [0u8; 12];
    rem[..9].copy_from_slice(data);
    for i in 0..9 {
        let c = rem[i];
        for (k, gc) in g.iter().enumerate() {
            rem[i + k] ^= gf_mul(c, *gc);
        }
    }
    [rem[9], rem[10], rem[11]]
}

pub fn bytes_to_bits(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|b| (0..8).map(move |i| b >> (7 - i) & 1))
        .collect()
}

pub fn number_to_bits(v: u64, n: usize) -> Vec<u8> {
    (0..n).map(|i| (v >> (n - 1 - i) & 1) as u8).collect()
}

/// BPTC (196,96): 96 bits in a 13×15 matrix (Hamming (15,11) on the rows, (13,9) on the
/// columns), interleaved with step 181.
pub fn bptc_196_96(bits: &[u8; 96]) -> [u8; 196] {
    let mut m = [[0u8; 15]; 13];
    let mut k = 0;
    for v in &mut m[0][3..11] {
        *v = bits[k];
        k += 1;
    }
    for row in m.iter_mut().take(9).skip(1) {
        for v in &mut row[..11] {
            *v = bits[k];
            k += 1;
        }
    }
    for row in m.iter_mut().take(9) {
        let info = row[..11].iter().fold(0u32, |a, b| a << 1 | u32::from(*b));
        let w = hamming_15_11(info);
        for (c, v) in row.iter_mut().enumerate() {
            *v = (w >> (14 - c) & 1) as u8;
        }
    }
    for c in 0..15 {
        let info = (0..9).fold(0u32, |a, r| a << 1 | u32::from(m[r][c]));
        let w = hamming_13_9(info);
        for (r, row) in m.iter_mut().enumerate() {
            row[c] = (w >> (12 - r) & 1) as u8;
        }
    }
    let mut out = [0u8; 196];
    for i in 0..196 {
        let v = if i == 0 {
            0
        } else {
            m[(i - 1) / 15][(i - 1) % 15]
        };
        out[(i * 181) % 196] = v;
    }
    out
}

/// Data burst with a complete LC (voice header or terminator): 9 bytes, RS parity with the
/// mask, BPTC.
pub fn full_lc_burst(lc: &[u8; 9], mask: [u8; 3]) -> [u8; 196] {
    let p = rs_12_9(lc);
    let mut bytes = lc.to_vec();
    bytes.extend((0..3).map(|i| p[i] ^ mask[i]));
    let mut bits = [0u8; 96];
    bits.copy_from_slice(&bytes_to_bits(&bytes));
    bptc_196_96(&bits)
}

/// CSBK burst: 10 bytes, CRC-CCITT with the 0xA5A5 mask, BPTC.
pub fn csbk_burst(csbk: &[u8; 10]) -> [u8; 196] {
    bptc_with_crc_burst(csbk, 0xA5A5)
}

/// A 96-bit block built from 10 content bytes, CRC-CCITT with the mask, then BPTC.
pub fn bptc_with_crc_burst(data: &[u8; 10], mask: u16) -> [u8; 196] {
    let mut bits = bytes_to_bits(data);
    let crc = crc_ccitt(&bits) ^ mask;
    bits.extend(number_to_bits(u64::from(crc), 16));
    let mut a = [0u8; 96];
    a.copy_from_slice(&bits);
    bptc_196_96(&a)
}

/// CRC-9 (polynomial x^9+x^6+x^4+x^3+1, start 0, inverted) of a bit sequence.
pub fn crc9(bits: &[u8]) -> u16 {
    let mut reg = 0u16;
    for bit in bits {
        let feedback = (reg >> 8 & 1) ^ u16::from(*bit & 1);
        reg = (reg << 1) & 0x1FF;
        if feedback == 1 {
            reg ^= 0x059;
        }
    }
    reg ^ 0x1FF
}

/// CRC-32 of the ETSI data protocol (0x04C11DB7, start 0, no final inversion), with the
/// adjacent 16-bit byte swap applied before division.
pub fn crc32_etsi(data: &[u8]) -> u32 {
    let mut bytes = data.to_vec();
    for i in (0..bytes.len()).step_by(2) {
        if i + 1 < bytes.len() {
            bytes.swap(i, i + 1);
        }
    }
    let mut crc = 0u32;
    for b in bytes {
        for bit in 0..8 {
            let feedback = ((crc >> 31) & 1) as u8 ^ ((b >> (7 - bit)) & 1);
            crc <<= 1;
            if feedback == 1 {
                crc ^= 0x04C1_1DB7;
            }
        }
    }
    crc
}

/// Confirmed continuation block header (DBSN and CRC-9 with the rate mask) followed by user
/// octets.
pub fn confirmed_block(dbsn: u8, user: &[u8], mask: u16) -> Vec<u8> {
    let mut bits = number_to_bits(u64::from(dbsn & 0x7F), 7);
    bits.extend(bytes_to_bits(user));
    let crc = crc9(&bits) ^ mask;
    let mut out = Vec::with_capacity(user.len() + 2);
    out.push((dbsn & 0x7F) << 1 | ((crc >> 8) as u8 & 1));
    out.push(crc as u8);
    out.extend_from_slice(user);
    out
}

/// Encodes an unconfirmed Rate 1/2 block (12 octets) with BPTC.
pub fn rate12_burst(raw: &[u8; 12]) -> [u8; 196] {
    let mut bits = [0u8; 96];
    bits.copy_from_slice(&bytes_to_bits(raw));
    bptc_196_96(&bits)
}

/// Branch dibits of the Rate 3/4 trellis encoder.
fn trellis_branch(state: u8, tribit: u8) -> u8 {
    const SEQUENCES: u64 = 0xc30f_965a_4b87_1ed2;
    let shift = (state & 1) * 2 + (state & 4);
    let seq = ((state >> 1) ^ (state >> 2)) & 1;
    ((SEQUENCES >> (32 * u32::from(seq) + 4 * u32::from((tribit + shift) & 7))) & 0xF) as u8
}

/// Encodes a Rate 3/4 block (18 octets = 144 bits) with the 49-step trellis and interleaver.
pub fn rate34_burst(raw: &[u8; 18]) -> [u8; 196] {
    let mut d = [0u8; 98];
    let mut state = 0u8;
    for k in 0..49 {
        let input = if k < 48 {
            let bit = 3 * k;
            let byte = bit / 8;
            let v = (u16::from(raw[byte]) << 8) | u16::from(*raw.get(byte + 1).unwrap_or(&0));
            ((v >> (13 - (bit % 8))) & 7) as u8
        } else {
            0
        };
        let pair = trellis_branch(state, input);
        d[2 * k] = pair >> 2;
        d[2 * k + 1] = pair & 3;
        state = input;
    }
    let mut bytes = [0u8; 25];
    let mut i = 0usize;
    for r in [0usize, 2, 4, 6] {
        let mut j = r;
        while j < 98 {
            let nibble = (d[j] << 2 | d[j + 1]) & 0xF;
            let shift = 4 - 2 * (i % 4);
            bytes[i / 4] |= nibble << shift;
            i += 2;
            j += 8;
        }
    }
    let mut info = [0u8; 196];
    for (k, bit) in bytes_to_bits(&bytes).into_iter().take(196).enumerate() {
        info[k] = bit;
    }
    info
}

/// Encodes a Rate 1 block (24 octets = 192 bits) into 196 information bits: the first 12
/// octets, 4 padding bits, then the second 12 octets.
pub fn rate1_burst(raw: &[u8; 24]) -> [u8; 196] {
    let bits = bytes_to_bits(raw);
    let mut info = [0u8; 196];
    info[..96].copy_from_slice(&bits[..96]);
    info[100..].copy_from_slice(&bits[96..192]);
    info
}

/// USBD burst: 10 content bytes (service type + payload with padding), CRC-CCITT mask 0x3333,
/// BPTC.
pub fn usbd_burst(data: &[u8; 10]) -> [u8; 196] {
    bptc_with_crc_burst(data, 0x3333)
}

/// PI header burst: 10 content bytes, CRC-CCITT mask 0x6969, BPTC.
pub fn pi_header_burst(data: &[u8; 10]) -> [u8; 196] {
    bptc_with_crc_burst(data, 0x6969)
}

/// Data header burst: 10 content bytes, CRC-CCITT mask 0xCCCC, BPTC.
pub fn data_header_burst(data: &[u8; 10]) -> [u8; 196] {
    bptc_with_crc_burst(data, 0xCCCC)
}

/// MBC header burst: 10 content bytes, CRC-CCITT mask 0xAAAA, BPTC.
pub fn mbc_header_burst(data: &[u8; 10]) -> [u8; 196] {
    bptc_with_crc_burst(data, 0xAAAA)
}

/// MBC continuation burst: 12 bytes with bit 7 of byte 0 as the last-block flag, BPTC.
pub fn mbc_continuation_burst(bytes: &[u8; 12]) -> [u8; 196] {
    let mut bits = [0u8; 96];
    bits.copy_from_slice(&bytes_to_bits(bytes));
    bptc_196_96(&bits)
}

/// CRC-CCITT for UDT/MBC blocks: over all blocks (12 bytes each, last block first 10
/// bytes), stored big-endian in bytes 10..11 of the last block.
pub fn set_mbc_crc(blocks: &mut [Vec<u8>]) {
    let mut bits = Vec::new();
    for (i, block) in blocks.iter().enumerate() {
        let n = if i + 1 == blocks.len() { 10 } else { 12 };
        bits.extend(bytes_to_bits(&block[..n]));
    }
    let crc = crc_ccitt(&bits);
    if let Some(last) = blocks.last_mut() {
        last[10] = (crc >> 8) as u8;
        last[11] = crc as u8;
    }
}

/// The four 32-bit fragments of an embedded LC (B-E bursts): 72 bits plus the 5-bit CRC (sum
/// of the bytes modulo 31) in an 8×16 matrix with Hamming (16,11,4) on the rows and column
/// parity, transmitted column by column.
pub fn embedded_lc(lc: &[u8; 9]) -> [[u8; 32]; 4] {
    let crc = lc.iter().map(|b| u32::from(*b)).sum::<u32>() % 31;
    let mut bits = bytes_to_bits(lc);
    bits.extend(number_to_bits(u64::from(crc), 5));
    let mut m = [[0u8; 16]; 8];
    let mut k = 0;
    for row in m.iter_mut().take(2) {
        row[..11].copy_from_slice(&bits[k..k + 11]);
        k += 11;
    }
    for row in m.iter_mut().take(7).skip(2) {
        row[..10].copy_from_slice(&bits[k..k + 10]);
        k += 10;
    }
    for row in m.iter_mut().take(7).skip(2) {
        row[10] = bits[k];
        k += 1;
    }
    for row in m.iter_mut().take(7) {
        let info = row[..11].iter().fold(0u32, |a, b| a << 1 | u32::from(*b));
        let w = hamming_16_11_4(info);
        for (c, v) in row.iter_mut().enumerate() {
            *v = (w >> (15 - c) & 1) as u8;
        }
    }
    for c in 0..16 {
        m[7][c] = (0..7).fold(0, |a, row| a ^ m[row][c]);
    }
    let mut out = [[0u8; 32]; 4];
    for i in 0..128 {
        out[i / 32][i % 32] = m[i % 8][i / 8];
    }
    out
}

/// Golay (23,12) parity generator of the AMBE+2 3600x2450 channel frames, one 11-bit row
/// for each data bit from the most significant.
const VOICE_GOLAY_GEN: [u16; 12] = [
    0x63a, 0x31d, 0x7b4, 0x3da, 0x1ed, 0x6cc, 0x366, 0x1b3, 0x6e3, 0x54b, 0x49f, 0x475,
];

/// Interleaving schedule of the 36 dibits of a voice channel frame (bit 1 goes to row `W`,
/// column `X`; bit 0 to row `Y`, column `Z`).
const VOICE_W: [usize; 36] = [
    0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2,
    0, 2, 0, 2,
];
const VOICE_X: [usize; 36] = [
    23, 10, 22, 9, 21, 8, 20, 7, 19, 6, 18, 5, 17, 4, 16, 3, 15, 2, 14, 1, 13, 0, 12, 10, 11, 9,
    10, 8, 9, 7, 8, 6, 7, 5, 6, 4,
];
const VOICE_Y: [usize; 36] = [
    0, 2, 0, 2, 0, 2, 0, 2, 0, 3, 0, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3,
    1, 3, 1, 3,
];
const VOICE_Z: [usize; 36] = [
    5, 3, 4, 2, 3, 1, 2, 0, 1, 13, 0, 12, 22, 11, 21, 10, 20, 9, 19, 8, 18, 7, 17, 6, 16, 5, 15, 4,
    14, 3, 13, 2, 12, 1, 11, 0,
];

fn voice_golay(data: u16) -> u32 {
    let parity = VOICE_GOLAY_GEN
        .iter()
        .enumerate()
        .filter(|(i, _)| data >> (11 - i) & 1 == 1)
        .fold(0u16, |p, (_, row)| p ^ row);
    u32::from(data) << 11 | u32::from(parity)
}

fn voice_c1_mask(data: u16) -> [u8; 23] {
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

/// AMBE+2 3600x2450 channel frame (one 49-bit payload): 72 bits packed as row0 (24), row1
/// (23), row2 (11) and row3 (14). C0 is extended Golay (24,12), C1 Golay (23,12) with the
/// pseudo-random modulation derived from C0; C2 and C3 are unprotected.
pub fn voice_channel_frame(info: &[u8; 49]) -> [u8; 72] {
    let mut rows = [[0u8; 24]; 4];
    let data0 = info[..12].iter().fold(0u16, |a, &b| a << 1 | u16::from(b));
    let word0 = voice_golay(data0);
    for j in 0..23 {
        rows[0][j + 1] = (word0 >> j & 1) as u8;
    }
    rows[0][0] = rows[0][1..24].iter().fold(0, |a, &b| a ^ b);
    let data1 = info[12..24]
        .iter()
        .fold(0u16, |a, &b| a << 1 | u16::from(b));
    let word1 = voice_golay(data1);
    for j in 0..23 {
        rows[1][j] = (word1 >> j & 1) as u8;
    }
    for (k, bit) in voice_c1_mask(data0).iter().enumerate() {
        rows[1][22 - k] ^= *bit;
    }
    for i in 0..11 {
        rows[2][10 - i] = info[24 + i];
    }
    for i in 0..14 {
        rows[3][13 - i] = info[35 + i];
    }
    let mut out = [0u8; 72];
    out[..24].copy_from_slice(&rows[0]);
    out[24..47].copy_from_slice(&rows[1][..23]);
    out[47..58].copy_from_slice(&rows[2][..11]);
    out[58..72].copy_from_slice(&rows[3][..14]);
    out
}

/// The three AMBE+2 frames of a voice burst as its 108 payload dibits (54 before and 54 after
/// the sync/EMB).
pub fn voice_payload(frames: &[[u8; 49]; 3]) -> [u8; 108] {
    let mut bits = [0u8; 216];
    for (f, info) in frames.iter().enumerate() {
        let channel = voice_channel_frame(info);
        let mut rows = [[0u8; 24]; 4];
        rows[0].copy_from_slice(&channel[..24]);
        rows[1][..23].copy_from_slice(&channel[24..47]);
        rows[2][..11].copy_from_slice(&channel[47..58]);
        rows[3][..14].copy_from_slice(&channel[58..72]);
        for i in 0..36 {
            bits[f * 72 + 2 * i] = rows[VOICE_W[i]][VOICE_X[i]];
            bits[f * 72 + 2 * i + 1] = rows[VOICE_Y[i]][VOICE_Z[i]];
        }
    }
    let mut out = [0u8; 108];
    for i in 0..54 {
        out[i] = bits[2 * i] << 1 | bits[2 * i + 1];
        out[54 + i] = bits[108 + 2 * i] << 1 | bits[108 + 2 * i + 1];
    }
    out
}

/// The 8+8 EMB bits of a voice burst (color code, PI, LCSS), as 16 bits.
pub fn emb_word(color_code: u8, pi: bool, lcss: u8) -> u32 {
    qr_16_7_6(u32::from(color_code & 15) << 3 | u32::from(pi) << 2 | u32::from(lcss & 3))
}

/// The four 17-bit fragments of a 36-bit Short LC (4 SLCO, 24 data) with the CRC-8: three
/// Hamming (17,12) blocks and a column parity row, 68 bits interleaved with step 4.
pub fn short_lc_fragments(slco: u8, data: u32) -> [[u8; 17]; 4] {
    let mut info = number_to_bits(u64::from(slco & 15), 4);
    info.extend(number_to_bits(u64::from(data & 0xFF_FFFF), 24));
    let crc = crc8(&info);
    info.extend(number_to_bits(u64::from(crc), 8));
    let mut deint = [0u8; 68];
    for g in 0..3 {
        let v = info[12 * g..12 * g + 12]
            .iter()
            .fold(0u32, |a, b| a << 1 | u32::from(*b));
        let w = hamming_17_12_3(v);
        for k in 0..17 {
            deint[17 * g + k] = (w >> (16 - k) & 1) as u8;
        }
    }
    // Fourth row: column parity.
    for c in 0..17 {
        deint[51 + c] = deint[c] ^ deint[17 + c] ^ deint[34 + c];
    }
    let mut raw = [0u8; 68];
    for i in 0..67 {
        raw[(i * 4) % 67] = deint[i];
    }
    raw[67] = deint[67];
    let mut out = [[0u8; 17]; 4];
    for (j, f) in out.iter_mut().enumerate() {
        f.copy_from_slice(&raw[17 * j..17 * j + 17]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_words() {
        // The CRC-8 of data followed by its own CRC has zero remainder.
        let data = number_to_bits(0xA_123456, 28);
        let mut full = data.clone();
        full.extend(number_to_bits(u64::from(crc8(&data)), 8));
        assert_eq!(crc8(&full), 0);
        assert_eq!(rs_12_9(&[0; 9]), [0, 0, 0]);
    }
}
