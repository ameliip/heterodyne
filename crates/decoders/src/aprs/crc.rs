//! Frame check sequence (FCS): CRC-16/X-25.

/// CRC table with the reflected polynomial 0x1021 (0x8408).
const TABLE: [u16; 256] = {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u16;
        let mut k = 0;
        while k < 8 {
            crc = if crc & 1 == 1 {
                (crc >> 1) ^ 0x8408
            } else {
                crc >> 1
            };
            k += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};

/// FCS of `data`: the low byte is transmitted first.
pub fn fcs(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc = (crc >> 8) ^ TABLE[usize::from((crc ^ u16::from(b)) as u8)];
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_the_standard_check_value() {
        // Check value published for CRC-16/X-25.
        assert_eq!(fcs(b"123456789"), 0x906E);
    }

    #[test]
    fn appending_the_fcs_gives_the_residue() {
        let mut data = b"test frame".to_vec();
        let crc = fcs(&data);
        data.extend_from_slice(&crc.to_le_bytes());
        // On data plus FCS the CRC is not zero but a constant: 0x0F47 (the register reads 0xF0B8
        // before the final inversion).
        assert_eq!(fcs(&data), 0x0F47);
    }
}
