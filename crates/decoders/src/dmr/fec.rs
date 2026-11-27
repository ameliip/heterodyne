//! DMR correction codes (ETSI TS 102 361-1, annex B): systematic-parity Hamming, QR (16,7,6)
//! of the EMB and Reed-Solomon (12,9) of the complete link controls.
//!
//! Linear codes are given by the columns of the parity-check matrix (as in DSD-FME): the
//! syndrome of a word is the XOR of the columns of the bits set to 1. A word is a `u32` with
//! the first transmitted bit in the highest bit of its `n` (position 0).

/// Systematic linear code: the `k` information positions first, then the parities.
pub struct Code {
    /// Parity-check matrix column of each position.
    cols: &'static [u16],
    /// Parity bits.
    r: u32,
    /// Errors the code corrects at most (1 or 2).
    t: u32,
}

/// Hamming (7,4,3) of the TACT.
pub static HAMMING_7_4: Code = Code {
    cols: &[5, 7, 6, 3, 4, 2, 1],
    r: 3,
    t: 1,
};
/// Hamming (13,9,3) of the columns of BPTC (196,96).
pub static HAMMING_13_9: Code = Code {
    cols: &[15, 14, 7, 10, 5, 11, 12, 6, 3, 8, 4, 2, 1],
    r: 4,
    t: 1,
};
/// Hamming (15,11,3) of the rows of BPTC (196,96).
pub static HAMMING_15_11: Code = Code {
    cols: &[9, 13, 15, 14, 7, 10, 5, 11, 12, 6, 3, 8, 4, 2, 1],
    r: 4,
    t: 1,
};
/// Hamming (16,11,4) of the rows of the embedded signalling.
pub static HAMMING_16_11_4: Code = Code {
    cols: &[19, 26, 31, 28, 14, 21, 11, 22, 25, 13, 7, 16, 8, 4, 2, 1],
    r: 5,
    t: 1,
};
/// Hamming (17,12,3) of the Short LC fragments.
pub static HAMMING_17_12_3: Code = Code {
    cols: &[
        0x1B, 0x1F, 0x1D, 0x1C, 0x0E, 0x07, 0x11, 0x1A, 0x0D, 0x14, 0x0A, 0x05, 0x10, 0x08, 0x04,
        0x02, 0x01,
    ],
    r: 5,
    t: 1,
};
/// QR (16,7,6) of the EMB (color code, PI, LCSS).
pub static QR_16_7_6: Code = Code {
    cols: &[
        79, 286, 439, 482, 457, 229, 115, 256, 128, 64, 32, 16, 8, 4, 2, 1,
    ],
    r: 9,
    t: 2,
};

impl Code {
    /// Length of the word.
    pub fn n(&self) -> u32 {
        self.cols.len() as u32
    }

    /// Information bits.
    pub fn k(&self) -> u32 {
        self.n() - self.r
    }

    pub fn syndrome(&self, word: u32) -> u16 {
        let n = self.n();
        self.cols
            .iter()
            .enumerate()
            .filter(|(j, _)| word >> (n - 1 - *j as u32) & 1 == 1)
            .fold(0, |s, (_, c)| s ^ c)
    }

    /// Word for `info` (`k` bits, the first transmitted in the highest bit).
    pub fn encode(&self, info: u32) -> u32 {
        let (n, k) = (self.n(), self.k());
        let word = info << self.r;
        let mut parity = 0u16;
        for j in 0..k {
            if word >> (n - 1 - j) & 1 == 1 {
                parity ^= self.cols[j as usize];
            }
        }
        word | u32::from(parity)
    }

    /// Corrects the word; returns the corrected word and the bits changed, or `None` if the
    /// errors are more than the correctable ones (or ambiguous).
    pub fn correct(&self, word: u32) -> Option<(u32, u32)> {
        let n = self.n();
        let s = self.syndrome(word);
        if s == 0 {
            return Some((word, 0));
        }
        let flip = |j: u32| 1u32 << (n - 1 - j);
        for a in 0..n {
            if self.cols[a as usize] == s {
                return Some((word ^ flip(a), 1));
            }
        }
        if self.t >= 2 {
            for a in 0..n {
                for b in a + 1..n {
                    if self.cols[a as usize] ^ self.cols[b as usize] == s {
                        return Some((word ^ flip(a) ^ flip(b), 2));
                    }
                }
            }
        }
        None
    }

    /// Information of a word already corrected.
    pub fn info(&self, word: u32) -> u32 {
        word >> self.r
    }
}

/// GF(256) arithmetic with the polynomial x^8 + x^4 + x^3 + x^2 + 1 (0x11D).
struct Gf {
    exp: [u8; 512],
    log: [u8; 256],
}

fn gf() -> &'static Gf {
    use std::sync::OnceLock;
    static GF: OnceLock<Gf> = OnceLock::new();
    GF.get_or_init(|| {
        let mut g = Gf {
            exp: [0; 512],
            log: [0; 256],
        };
        let mut v = 1u16;
        for i in 0..255 {
            g.exp[i] = v as u8;
            g.log[v as usize] = i as u8;
            v <<= 1;
            if v & 0x100 != 0 {
                v ^= 0x11D;
            }
        }
        for i in 255..512 {
            g.exp[i] = g.exp[i - 255];
        }
        g
    })
}

fn mul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        return 0;
    }
    let g = gf();
    g.exp[usize::from(g.log[usize::from(a)]) + usize::from(g.log[usize::from(b)])]
}

fn div(a: u8, b: u8) -> u8 {
    debug_assert!(b != 0);
    if a == 0 {
        return 0;
    }
    let g = gf();
    g.exp[255 + usize::from(g.log[usize::from(a)]) - usize::from(g.log[usize::from(b)])]
}

/// Syndromes of an RS (12,9) word: the value at α^1, α^2 and α^3 (first byte = highest
/// degree).
fn rs_syndromes(word: &[u8; 12]) -> [u8; 3] {
    let g = gf();
    let mut s = [0u8; 3];
    for (j, sj) in s.iter_mut().enumerate() {
        let x = g.exp[j + 1];
        for b in word {
            *sj = b ^ mul(*sj, x);
        }
    }
    s
}

#[cfg(test)]
/// The three Reed-Solomon (12,9) parity bytes of the 9 bytes of a link control.
pub fn rs_12_9_parity(data: &[u8; 9]) -> [u8; 3] {
    // g(x) = (x + α)(x + α²)(x + α³): remainder of data(x)·x³ by g(x).
    let g = gf();
    let mut gpoly = vec![1u8];
    for j in 1..=3 {
        let root = g.exp[j];
        let mut next = vec![0u8; gpoly.len() + 1];
        for (i, c) in gpoly.iter().enumerate() {
            next[i] ^= *c;
            next[i + 1] ^= mul(*c, root);
        }
        gpoly = next;
    }
    let mut rem = [0u8; 12];
    rem[..9].copy_from_slice(data);
    for i in 0..9 {
        let c = rem[i];
        if c != 0 {
            for (k, gc) in gpoly.iter().enumerate() {
                rem[i + k] ^= mul(c, *gc);
            }
        }
    }
    [rem[9], rem[10], rem[11]]
}

/// Result of the RS (12,9) correction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RsStatus {
    Clean,
    /// One byte corrected, at the given position (0 = first byte).
    Corrected(usize),
}

/// Checks and corrects an RS (12,9) word (9 data bytes and 3 parity bytes, without a
/// mask); corrects at most one byte.
pub fn rs_12_9_correct(word: &mut [u8; 12]) -> Option<RsStatus> {
    let s = rs_syndromes(word);
    if s == [0, 0, 0] {
        return Some(RsStatus::Clean);
    }
    // A single wrong byte (value e at position p from the tail): S1 = e·X,
    // S2 = e·X², S3 = e·X³ with X = α^p.
    if s[0] == 0 || s[1] == 0 || s[2] == 0 {
        return None;
    }
    let x = div(s[1], s[0]);
    if div(s[2], s[1]) != x {
        return None;
    }
    let g = gf();
    let p = usize::from(g.log[usize::from(x)]);
    if p >= 12 {
        return None;
    }
    let e = div(s[0], x);
    let idx = 11 - p;
    word[idx] ^= e;
    (rs_syndromes(word) == [0, 0, 0]).then_some(RsStatus::Corrected(idx))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linear_codes_roundtrip_and_correct() {
        for (code, t) in [
            (&HAMMING_7_4, 1),
            (&HAMMING_13_9, 1),
            (&HAMMING_15_11, 1),
            (&HAMMING_16_11_4, 1),
            (&HAMMING_17_12_3, 1),
            (&QR_16_7_6, 2),
        ] {
            for info in 0..1u32 << code.k().min(11) {
                let word = code.encode(info);
                assert_eq!(code.syndrome(word), 0);
                assert_eq!(code.correct(word), Some((word, 0)));
                assert_eq!(code.info(word), info);
                for a in 0..code.n() {
                    let bad = word ^ 1 << a;
                    assert_eq!(code.correct(bad), Some((word, 1)), "{} {a}", code.n());
                    if t == 2 {
                        for b in 0..a {
                            let bad = bad ^ 1 << b;
                            assert_eq!(code.correct(bad), Some((word, 2)));
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_tact_code_matches_the_published_generator() {
        // First row of the DSD-FME generator matrix: d0 alone → 1000101.
        assert_eq!(HAMMING_7_4.encode(0b1000), 0b100_0101);
        assert_eq!(HAMMING_7_4.encode(0b0001), 0b000_1011);
        // QR(16,7,6): minimum distance 6.
        let min = (1..128u32)
            .map(|i| QR_16_7_6.encode(i).count_ones())
            .min()
            .unwrap();
        assert_eq!(min, 6);
    }

    #[test]
    fn reed_solomon_corrects_one_byte() {
        let data = [0x00, 0x00, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x16];
        let p = rs_12_9_parity(&data);
        let mut word = [0u8; 12];
        word[..9].copy_from_slice(&data);
        word[9..].copy_from_slice(&p);
        let ok = word;
        assert_eq!(rs_12_9_correct(&mut word), Some(RsStatus::Clean));
        for i in 0..12 {
            for e in [1u8, 0x80, 0xFF] {
                let mut bad = ok;
                bad[i] ^= e;
                assert_eq!(rs_12_9_correct(&mut bad), Some(RsStatus::Corrected(i)));
                assert_eq!(bad, ok);
            }
        }
        let mut two = ok;
        two[1] ^= 5;
        two[7] ^= 9;
        assert!(rs_12_9_correct(&mut two).is_none() || two != ok);
    }
}
