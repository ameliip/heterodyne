//! ACARS BCS: bit-reversed CRC-16 (polynomial 0x1021, i.e. 0x8408 reversed), initial
//! value 0, computed over the characters including their parity.
//!
//! With a zero initial value the CRC is linear: the remainder of a block with an error is
//! the correct remainder (zero) plus the "syndrome" of the error, which depends only on which
//! bit is wrong and on how many bytes follow it. That is what correction needs.

const POLY: u16 = 0x8408;

const TABLE: [u16; 256] = {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u16;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { (c >> 1) ^ POLY } else { c >> 1 };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
};

/// Adds a byte to the CRC.
#[inline]
pub fn update(crc: u16, byte: u8) -> u16 {
    (crc >> 8) ^ TABLE[usize::from((crc ^ u16::from(byte)) as u8)]
}

/// CRC of a byte sequence. On a block followed by its BCS (low byte first) it gives 0.
pub fn bcs(data: &[u8]) -> u16 {
    data.iter().fold(0, |crc, b| update(crc, *b))
}

/// Syndromes of a single-bit error: `table[d][b]` is the remainder left by bit `b` of a byte
/// followed by `d` more bytes (BCS included).
pub fn syndromes(max_following: usize) -> Vec<[u16; 8]> {
    let mut out = Vec::with_capacity(max_following + 1);
    let mut row = [0u16; 8];
    for (b, s) in row.iter_mut().enumerate() {
        *s = update(0, 1 << b);
    }
    out.push(row);
    for _ in 0..max_following {
        for s in row.iter_mut() {
            *s = update(*s, 0);
        }
        out.push(row);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_check_value() {
        // CRC-16/KERMIT di "123456789".
        assert_eq!(bcs(b"123456789"), 0x2189);
        let mut data = b"123456789".to_vec();
        data.extend([0x89, 0x21]);
        assert_eq!(bcs(&data), 0);
    }

    #[test]
    fn syndromes_match_a_flipped_bit() {
        let mut data = b"ACARS DI PROVA".to_vec();
        let c = bcs(&data);
        data.extend([(c & 0xFF) as u8, (c >> 8) as u8]);
        let table = syndromes(data.len());
        for k in 0..data.len() {
            for (b, want) in table[data.len() - 1 - k].iter().enumerate() {
                let mut bad = data.clone();
                bad[k] ^= 1 << b;
                assert_eq!(bcs(&bad), *want, "byte {k} bit {b}");
            }
        }
    }
}
