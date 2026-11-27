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
    let mut bits = bytes_to_bits(csbk);
    let crc = crc_ccitt(&bits) ^ 0xA5A5;
    bits.extend(number_to_bits(u64::from(crc), 16));
    let mut a = [0u8; 96];
    a.copy_from_slice(&bits);
    bptc_196_96(&a)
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
