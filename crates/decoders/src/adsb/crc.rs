//! Mode S parity: 24-bit CRC with polynomial 0x1FFF409, computed from a table.
//!
//! The simulator encoder computes it bit by bit instead (polynomial division):
//! an error in one of the two methods cannot hide behind the same error in the other.

use std::sync::OnceLock;

/// Generator polynomial without the x²⁴ term.
const POLY: u32 = 0xFF_F409;

fn table() -> &'static [u32; 256] {
    static TABLE: OnceLock<[u32; 256]> = OnceLock::new();
    TABLE.get_or_init(|| {
        let mut t = [0u32; 256];
        for (i, v) in t.iter_mut().enumerate() {
            let mut c = (i as u32) << 16;
            for _ in 0..8 {
                c = if c & 0x80_0000 != 0 {
                    (c << 1) ^ POLY
                } else {
                    c << 1
                };
            }
            *v = c & 0xFF_FFFF;
        }
        t
    })
}

/// CRC of the given bytes.
pub fn crc24(data: &[u8]) -> u32 {
    let t = table();
    data.iter().fold(0u32, |crc, b| {
        ((crc << 8) ^ t[((crc >> 16) as u8 ^ b) as usize]) & 0xFF_FFFF
    })
}

/// Syndrome of a message of `bits` bits (56 or 112): CRC of the data XOR transmitted parity.
/// Zero for an intact message with pure parity (DF11 with IID 0, DF17, DF18); for formats
/// with the address overlaid on the parity it is the address.
pub fn syndrome(bytes: &[u8], bits: usize) -> u32 {
    let n = bits / 8;
    let parity =
        u32::from(bytes[n - 3]) << 16 | u32::from(bytes[n - 2]) << 8 | u32::from(bytes[n - 1]);
    crc24(&bytes[..n - 3]) ^ parity
}

/// Bit to correct (from the most significant, counting from 0) if the syndrome is that of a
/// single wrong bit in a long message.
pub fn single_bit_error(syn: u32, bits: usize) -> Option<usize> {
    static LONG: OnceLock<Vec<(u32, u8)>> = OnceLock::new();
    static SHORT: OnceLock<Vec<(u32, u8)>> = OnceLock::new();
    let build = |bits: usize| {
        let mut v: Vec<(u32, u8)> = (0..bits)
            .map(|i| {
                let mut b = [0u8; 14];
                b[i / 8] = 0x80 >> (i % 8);
                (syndrome(&b, bits), i as u8)
            })
            .collect();
        v.sort_unstable();
        v
    };
    let table = match bits {
        112 => LONG.get_or_init(|| build(112)),
        56 => SHORT.get_or_init(|| build(56)),
        _ => return None,
    };
    table
        .binary_search_by_key(&syn, |e| e.0)
        .ok()
        .map(|i| usize::from(table[i].1))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    #[test]
    fn known_messages_have_zero_syndrome() {
        for m in [
            "8D4840D6202CC371C32CE0576098",
            "8D40621D58C382D690C8AC2863A7",
            "8D485020994409940838175B284F",
        ] {
            assert_eq!(syndrome(&hex(m), 112), 0, "{m}");
        }
        // DF11 with IID 0 and with IID 0x3C (from modes1.bin of dump1090).
        assert_eq!(syndrome(&hex("5D4D20237A55A6"), 56), 0);
        assert_eq!(syndrome(&hex("5F4D20232DAF3C"), 56), 0x3C);
        // DF5: the syndrome is the address (E225CC according to pyModeS).
        assert_eq!(syndrome(&hex("28001A1BB18AA4"), 56), 0xE2_25CC);
    }

    #[test]
    fn locates_every_single_bit_error() {
        let good = hex("8D40621D58C382D690C8AC2863A7");
        for i in 0..112 {
            let mut b = good.clone();
            b[i / 8] ^= 0x80 >> (i % 8);
            assert_eq!(single_bit_error(syndrome(&b, 112), 112), Some(i));
        }
        let mut b = good.clone();
        b[3] ^= 0x11;
        assert_eq!(single_bit_error(syndrome(&b, 112), 112), None);
    }
}
