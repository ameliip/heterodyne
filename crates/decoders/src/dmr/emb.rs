//! EMB and embedded signalling of the B-F voice bursts (ETSI TS 102 361-1, 9.1.2 and B.2.2):
//! in the middle of the burst, in place of the sync, 8 EMB bits, 32 fragment bits and another
//! 8 EMB bits. The B-E fragments assemble into the embedded LC (BPTC 128,77).
// Code matrices read better with row and column indices.
#![allow(clippy::needless_range_loop)]

use super::crc::{bits_to_bytes, crc5};
use super::fec::{HAMMING_16_11_4, QR_16_7_6};
use super::lc::Lc;

/// The EMB read: color code, PI and fragment position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Emb {
    pub color_code: u8,
    /// Protect bit (PI): encrypted voice.
    pub pi: bool,
    /// 0 single, 1 first, 3 intermediate, 2 last.
    pub lcss: u8,
    /// Bits corrected by the QR code.
    pub corrected: u32,
}

/// Reads the EMB from the 24 centre dibits; `None` if the QR code fails or `center` does
/// not hold exactly 24 dibits.
pub fn decode_emb(center: &[u8]) -> Option<Emb> {
    if center.len() != 24 {
        return None;
    }
    let word = center[..4]
        .iter()
        .chain(&center[20..])
        .fold(0u32, |w, d| w << 2 | u32::from(*d));
    let (word, corrected) = QR_16_7_6.correct(word)?;
    let info = QR_16_7_6.info(word) as u8;
    Some(Emb {
        color_code: info >> 3,
        pi: info & 4 != 0,
        lcss: info & 3,
        corrected,
    })
}

/// Like [`decode_emb`] when the color code and the LCSS values possible in that position of
/// the superframe are already known: picks the minimum-distance word among the few possible
/// QR words, up to 3 bit errors, as long as it is unique. Gives more recognised bursts than
/// the bare QR code (2 errors) without accepting random words. `None` also when `center`
/// does not hold exactly 24 dibits.
pub fn decode_emb_expected(center: &[u8], color_code: u8, lcss: &[u8]) -> Option<Emb> {
    if center.len() != 24 {
        return None;
    }
    let word = center[..4]
        .iter()
        .chain(&center[20..])
        .fold(0u32, |w, d| w << 2 | u32::from(*d));
    let mut best: Option<(u32, Emb)> = None;
    let mut tie = false;
    for &l in lcss {
        for pi in [false, true] {
            let info = u32::from(color_code & 15) << 3 | u32::from(pi) << 2 | u32::from(l & 3);
            let dist = (QR_16_7_6.encode(info) ^ word).count_ones();
            if dist > 3 {
                continue;
            }
            match &best {
                Some((d, _)) if dist > *d => {}
                Some((d, _)) if dist == *d => tie = true,
                _ => {
                    tie = false;
                    best = Some((
                        dist,
                        Emb {
                            color_code: color_code & 15,
                            pi,
                            lcss: l & 3,
                            corrected: dist,
                        },
                    ));
                }
            }
        }
    }
    best.filter(|_| !tie).map(|(_, e)| e)
}

/// The 32 fragment bits (centre dibits 4..20), first bit first.
pub fn fragment(center: &[u8]) -> [u8; 32] {
    let mut out = [0u8; 32];
    for (i, d) in center[4..20].iter().enumerate() {
        out[2 * i] = d >> 1 & 1;
        out[2 * i + 1] = d & 1;
    }
    out
}

/// Assembles the fragments of the B-E bursts into the embedded LC.
pub fn decode_embedded_lc(fragments: &[[u8; 32]; 4]) -> Option<Lc> {
    let mut m = [[0u8; 16]; 8];
    for k in 0..128 {
        m[k % 8][k / 8] = fragments[k / 32][k % 32];
    }
    let row = |m: &[[u8; 16]; 8], r: usize| m[r].iter().fold(0u32, |w, b| w << 1 | u32::from(*b));
    // Hamming (16,11,4) on each row: one error is corrected, two are detected.
    let mut bad = [false; 8];
    for r in 0..8 {
        match HAMMING_16_11_4.correct(row(&m, r)) {
            Some((w, _)) => {
                for c in 0..16 {
                    m[r][c] = (w >> (15 - c) & 1) as u8;
                }
            }
            None => bad[r] = true,
        }
    }
    let mismatches = |m: &[[u8; 16]; 8]| -> Vec<usize> {
        (0..16)
            .filter(|c| (0..7).fold(0, |p, r| p ^ m[r][*c]) != m[7][*c])
            .collect()
    };
    // A row with two errors is repaired with the column parity: the two bits are in the
    // columns that do not match.
    if bad.iter().filter(|b| **b).count() == 1 {
        let r = bad.iter().position(|b| *b).expect("one");
        let cols = mismatches(&m);
        if (1..=2).contains(&cols.len()) {
            for c in cols {
                m[r][c] ^= 1;
            }
            let (w, _) = HAMMING_16_11_4.correct(row(&m, r))?;
            for c in 0..16 {
                m[r][c] = (w >> (15 - c) & 1) as u8;
            }
            bad[r] = false;
        }
    }
    if bad.iter().any(|b| *b) || !mismatches(&m).is_empty() {
        return None;
    }
    let mut bits = Vec::with_capacity(77);
    for r in m.iter().take(2) {
        bits.extend_from_slice(&r[..11]);
    }
    for r in m.iter().take(7).skip(2) {
        bits.extend_from_slice(&r[..10]);
    }
    for r in m.iter().take(7).skip(2) {
        bits.push(r[10]);
    }
    let bytes = bits_to_bytes(&bits[..72]);
    let mut b = [0u8; 9];
    b.copy_from_slice(&bytes);
    let sent = bits[72..].iter().fold(0u8, |v, x| v << 1 | x);
    (sent == crc5(&b)).then(|| Lc::from_bytes(&b))
}

#[cfg(test)]
/// Embedded LC fragments (4×32 bits) for an LC, for the generators and the tests.
pub fn encode_embedded_lc(lc: &Lc) -> [[u8; 32]; 4] {
    let bytes = lc.to_bytes();
    let mut bits: Vec<u8> = super::crc::bytes_to_bits(&bytes);
    let crc = crc5(&bytes);
    bits.extend((0..5).map(|i| crc >> (4 - i) & 1));
    let mut m = [[0u8; 16]; 8];
    let mut k = 0;
    for r in 0..2 {
        m[r][..11].copy_from_slice(&bits[k..k + 11]);
        k += 11;
    }
    for r in 2..7 {
        m[r][..10].copy_from_slice(&bits[k..k + 10]);
        k += 10;
    }
    for r in 2..7 {
        m[r][10] = bits[k];
        k += 1;
    }
    for r in 0..7 {
        let v = m[r][..11].iter().fold(0u32, |w, b| w << 1 | u32::from(*b));
        let w = HAMMING_16_11_4.encode(v);
        for c in 0..16 {
            m[r][c] = (w >> (15 - c) & 1) as u8;
        }
    }
    for c in 0..16 {
        m[7][c] = (0..7).fold(0, |p, r| p ^ m[r][c]);
    }
    let mut out = [[0u8; 32]; 4];
    for k in 0..128 {
        out[k / 32][k % 32] = m[k % 8][k / 8];
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn emb_and_embedded_lc_roundtrip() {
        let lc = Lc {
            protect: false,
            flco: 0,
            fid: 0,
            options: 0,
            dst: 9,
            src: 4321,
        };
        let frags = encode_embedded_lc(&lc);
        assert_eq!(decode_embedded_lc(&frags), Some(lc));
        let mut bad = frags;
        bad[2][5] ^= 1;
        assert_eq!(decode_embedded_lc(&bad), Some(lc));
        // EMB: cc 5, PI 0, LCSS 1.
        let w = QR_16_7_6.encode(5 << 3 | 1);
        let mut c = [0u8; 24];
        for i in 0..4 {
            c[i] = (w >> (14 - 2 * i) & 3) as u8;
            c[20 + i] = (w >> (6 - 2 * i) & 3) as u8;
        }
        let e = decode_emb(&c).unwrap();
        assert_eq!((e.color_code, e.pi, e.lcss, e.corrected), (5, false, 1, 0));
    }

    #[test]
    fn wrong_length_centres_are_rejected_instead_of_panicking() {
        for len in [0, 8, 23, 25] {
            let center = vec![0u8; len];
            assert_eq!(decode_emb(&center), None, "{len} dibits");
            assert_eq!(
                decode_emb_expected(&center, 1, &[0, 1, 2, 3]),
                None,
                "{len} dibits"
            );
        }
    }
}
