//! BPTC (196,96) of data bursts (ETSI TS 102 361-1, B.1.1): 96 information bits in a
//! matrix of 13 rows and 15 columns, Hamming (15,11) on rows and (13,9) on columns,
//! interleaved over the 196 bits of a burst.
// Code matrices read better with row and column indices.
#![allow(clippy::needless_range_loop)]

use super::fec::{HAMMING_13_9, HAMMING_15_11};

/// Decoding result.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Bptc {
    /// The 96 information bits (0 or 1), first received first.
    pub bits: [u8; 96],
    /// Bits corrected by the Hamming codes.
    pub corrected: u32,
}

/// Position in the 196 received bits of bit `i` of the deinterleaved matrix.
fn source(i: usize) -> usize {
    (i * 181) % 196
}

fn row_word(m: &[[u8; 15]; 13], r: usize) -> u32 {
    m[r].iter().fold(0, |w, b| w << 1 | u32::from(*b))
}

fn col_word(m: &[[u8; 15]; 13], c: usize) -> u32 {
    (0..13).fold(0, |w, r| w << 1 | u32::from(m[r][c]))
}

fn apply_row(m: &mut [[u8; 15]; 13], r: usize, w: u32) {
    for c in 0..15 {
        m[r][c] = (w >> (14 - c) & 1) as u8;
    }
}

fn apply_col(m: &mut [[u8; 15]; 13], c: usize, w: u32) {
    for r in 0..13 {
        m[r][c] = (w >> (12 - r) & 1) as u8;
    }
}

/// Decodes the 196 received bits of a burst; `None` if the Hamming checks fail or the
/// reserved bits are not zero.
pub fn decode_196_96(received: &[u8; 196]) -> Option<Bptc> {
    let mut deint = [0u8; 196];
    for (i, d) in deint.iter_mut().enumerate() {
        *d = received[source(i)] & 1;
    }
    let mut m = [[0u8; 15]; 13];
    for (r, row) in m.iter_mut().enumerate() {
        for (c, v) in row.iter_mut().enumerate() {
            *v = deint[1 + r * 15 + c];
        }
    }
    let mut corrected = 0;
    for _ in 0..2 {
        for r in 0..13 {
            if let Some((w, n)) = HAMMING_15_11.correct(row_word(&m, r)) {
                apply_row(&mut m, r, w);
                corrected += n;
            }
        }
        for c in 0..15 {
            if let Some((w, n)) = HAMMING_13_9.correct(col_word(&m, c)) {
                apply_col(&mut m, c, w);
                corrected += n;
            }
        }
    }
    let clean = (0..13).all(|r| HAMMING_15_11.syndrome(row_word(&m, r)) == 0)
        && (0..15).all(|c| HAMMING_13_9.syndrome(col_word(&m, c)) == 0);
    // Reserved bits R(0) and R(1): zero (some manufacturers use R(2)).
    if !clean || m[0][1] != 0 || m[0][2] != 0 {
        return None;
    }
    let mut bits = [0u8; 96];
    let mut k = 0;
    for c in 3..11 {
        bits[k] = m[0][c];
        k += 1;
    }
    for row in m.iter().take(9).skip(1) {
        for v in &row[..11] {
            bits[k] = *v;
            k += 1;
        }
    }
    Some(Bptc { bits, corrected })
}

#[cfg(test)]
/// Encodes 96 information bits into the 196 bits of a burst.
pub fn encode_196_96(bits: &[u8; 96]) -> [u8; 196] {
    let mut m = [[0u8; 15]; 13];
    let mut k = 0;
    for c in 3..11 {
        m[0][c] = bits[k] & 1;
        k += 1;
    }
    for row in m.iter_mut().take(9).skip(1) {
        for v in &mut row[..11] {
            *v = bits[k] & 1;
            k += 1;
        }
    }
    for r in 0..9 {
        let w = HAMMING_15_11.encode(row_word(&m, r) >> 4);
        apply_row(&mut m, r, w);
    }
    for c in 0..15 {
        let w = HAMMING_13_9.encode(col_word(&m, c) >> 4);
        apply_col(&mut m, c, w);
    }
    let mut deint = [0u8; 196];
    for r in 0..13 {
        for c in 0..15 {
            deint[1 + r * 15 + c] = m[r][c];
        }
    }
    let mut out = [0u8; 196];
    for (i, d) in deint.iter().enumerate() {
        out[source(i)] = *d;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> [u8; 96] {
        let mut b = [0u8; 96];
        let mut s = 12345u32;
        for v in &mut b {
            s = s.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            *v = (s >> 16) as u8 & 1;
        }
        b
    }

    #[test]
    fn roundtrip_and_single_errors() {
        let bits = sample();
        let coded = encode_196_96(&bits);
        let d = decode_196_96(&coded).unwrap();
        assert_eq!((d.bits, d.corrected), (bits, 0));
        for i in 0..196 {
            let mut bad = coded;
            bad[i] ^= 1;
            let d = decode_196_96(&bad).unwrap();
            assert_eq!(d.bits, bits, "{i}");
            assert!(d.corrected <= 1);
        }
    }

    #[test]
    fn a_few_scattered_errors_are_corrected_and_a_mess_is_refused() {
        let bits = sample();
        let coded = encode_196_96(&bits);
        let mut bad = coded;
        for i in [3, 40, 77, 120, 190] {
            bad[i] ^= 1;
        }
        assert_eq!(decode_196_96(&bad).map(|d| d.bits), Some(bits));
        let mut mess = coded;
        for i in (0..196).step_by(3) {
            mess[i] ^= 1;
        }
        assert!(decode_196_96(&mess).is_none_or(|d| d.bits != bits));
    }
}
