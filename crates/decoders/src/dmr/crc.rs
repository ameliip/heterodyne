//! Redundancy checks of DMR bursts (ETSI TS 102 361-1, B.3): CRC-CCITT with the data
//! type mask, modulo 31 sum of the embedded LC, CRC-8 of the Short LC.

/// CRC-CCITT mask of a CSBK (B.3.12).
pub const MASK_CSBK: u16 = 0xA5A5;
/// CRC-CCITT mask of the first block of a multi-block CSBK (MBC header).
pub const MASK_MBC_HEADER: u16 = 0xAAAA;
/// Known CSBK CRC masks tried in cascade (standard, Tier III and vendor variants).
pub const CSBK_CRC_MASKS: [u16; 8] = [
    MASK_CSBK,
    MASK_MBC_HEADER,
    0x0000,
    0x5555,
    0x3333,
    0x9696,
    0x6969,
    0xCCCC,
];
/// Reed-Solomon (12,9) mask of the LC of a voice header.
pub const MASK_VOICE_LC: u32 = 0x96_9696;
/// Reed-Solomon (12,9) mask of the LC of a terminator.
pub const MASK_TERMINATOR_LC: u32 = 0x99_9999;
/// CRC-CCITT mask of a privacy indicator header.
pub const MASK_PI_HEADER: u16 = 0x6969;
/// CRC-CCITT mask of a data header.
pub const MASK_DATA_HEADER: u16 = 0xCCCC;
/// CRC-CCITT mask of a unified single block data burst.
pub const MASK_USBD: u16 = 0x3333;
/// CRC-9 mask of a rate 1/2 data continuation block.
pub const MASK_RATE12: u16 = 0x0F0;
/// CRC-9 mask of a rate 3/4 data continuation block.
pub const MASK_RATE34: u16 = 0x1FF;
/// CRC-9 mask of a rate 1 data continuation block.
pub const MASK_RATE1: u16 = 0x10F;

/// CRC-CCITT (x^16 + x^12 + x^5 + 1, start 0, inverted) of a bit sequence.
pub fn crc_ccitt(bits: &[u8]) -> u16 {
    let mut crc = 0u16;
    for b in bits {
        let top = (crc >> 15 & 1) ^ u16::from(*b & 1);
        crc <<= 1;
        if top == 1 {
            crc ^= 0x1021;
        }
    }
    crc ^ 0xFFFF
}

/// The 16-bit CRC stored in bits 80..96 of a 96-bit block.
pub fn stored_crc_ccitt(bits: &[u8]) -> u16 {
    u16::from_be_bytes([
        bits_to_u64(&bits[80..88]) as u8,
        bits_to_u64(&bits[88..96]) as u8,
    ])
}

/// 5-bit CRC of the embedded LC: sum of the 9 bytes modulo 31.
pub fn crc5(bytes: &[u8; 9]) -> u8 {
    (bytes.iter().map(|b| u32::from(*b)).sum::<u32>() % 31) as u8
}

/// Remainder of the CRC-8 (x^8 + x^2 + x + 1, start 0) of a bit sequence: zero if the
/// sequence ends with its own CRC.
pub fn crc8_remainder(bits: &[u8]) -> u8 {
    let mut crc = 0u8;
    for b in bits {
        let top = (crc >> 7 & 1) ^ (*b & 1);
        crc <<= 1;
        if top == 1 {
            crc ^= 0x07;
        }
    }
    crc
}

/// CRC-9 (x^9 + x^6 + x^4 + x^3 + 1, start 0, final XOR 0x1FF) of a bit sequence
/// (ETSI TS 102 361-1, B.3.10).
pub fn crc9(bits: &[u8]) -> u16 {
    let mut crc = 0u16;
    for b in bits {
        let top = (crc >> 8 & 1) ^ u16::from(*b & 1);
        crc = (crc << 1) & 0x1FF;
        if top == 1 {
            crc ^= 0x059;
        }
    }
    crc ^ 0x1FF
}

/// CRC-32 (ETSI TS 102 361-1, B.3.9): polynomial 0x04C11DB7, start 0, no final XOR,
/// over bytes whose adjacent 16-bit words are byte-swapped before division.
pub fn crc32(bits: &[u8]) -> u32 {
    let mut bytes = bits_to_bytes(bits);
    for i in 0..bytes.len() {
        if i % 2 == 0 && i + 1 < bytes.len() {
            bytes.swap(i, i + 1);
        }
    }
    let mut crc = 0u32;
    for b in bytes {
        let top = ((crc >> 31) & 1) as u8 ^ ((b >> 7) & 1);
        crc <<= 1;
        if top == 1 {
            crc ^= 0x04C1_1DB7;
        }
        // Remaining seven bits of the byte.
        for bit in 1..8 {
            let top = ((crc >> 31) & 1) as u8 ^ ((b >> (7 - bit)) & 1);
            crc <<= 1;
            if top == 1 {
                crc ^= 0x04C1_1DB7;
            }
        }
    }
    crc
}

/// Bit (0 or 1) → number, first bit most significant.
pub fn bits_to_u64(bits: &[u8]) -> u64 {
    bits.iter().fold(0, |v, b| v << 1 | u64::from(*b & 1))
}

/// Number → `n` bits, most significant first.
pub fn u64_to_bits(v: u64, n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| {
            let sh = n - 1 - i;
            if sh >= 64 { 0 } else { (v >> sh & 1) as u8 }
        })
        .collect()
}

/// Bytes from a bit sequence (the length must be a multiple of 8).
pub fn bits_to_bytes(bits: &[u8]) -> Vec<u8> {
    bits.chunks(8).map(|c| bits_to_u64(c) as u8).collect()
}

#[cfg(test)]
/// Bits from bytes.
pub fn bytes_to_bits(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|b| u64_to_bits(u64::from(*b), 8))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc8_of_data_plus_crc_is_zero() {
        let data = u64_to_bits(0x0123_4567, 28);
        let rem = crc8_remainder(&data);
        let mut full = data;
        full.extend(u64_to_bits(u64::from(rem), 8));
        assert_eq!(crc8_remainder(&full), 0);
    }

    #[test]
    fn ccitt_detects_a_flipped_bit() {
        let mut bits = u64_to_bits(0xDEAD_BEEF_0123, 80);
        let a = crc_ccitt(&bits);
        bits[17] ^= 1;
        assert_ne!(a, crc_ccitt(&bits));
        assert_eq!(crc5(&[1, 2, 3, 4, 5, 6, 7, 8, 9]), 45 % 31);
    }
}
