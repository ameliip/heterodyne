//! Slot type (TS 102 361-1, 6.2 and B.3.1): color code and data type of a data burst,
//! 8 bits protected by a Golay (20,8), 10 bits per side around the sync.

/// Rows of the generator matrix: the 12 parity bits of each information bit (from the most
/// significant of the color code to the least significant of the data type). They are those
/// of DSD-FME (`fec.c`), verified against real recordings.
const PARITY_ROWS: [u16; 8] = [0x3DA, 0xD99, 0x6CD, 0x367, 0xDC6, 0xA97, 0x93E, 0x8EB];

/// Wrong bits the decoder corrects. The code has distance 8 and would correct 3, but with 3
/// it would accept a third of the random words: with 2, one in 20.
pub const MAX_CORRECTED: u32 = 2;

/// 20-bit word for `info` (color code in the high 4 bits, data type in the low 4): bit 19
/// is the first transmitted.
pub fn golay_20_8_encode(info: u8) -> u32 {
    let mut parity = 0u16;
    for (i, row) in PARITY_ROWS.iter().enumerate() {
        if info >> (7 - i) & 1 == 1 {
            parity ^= row;
        }
    }
    u32::from(info) << 12 | u32::from(parity)
}

/// Information and corrected bits of the nearest valid word, if it is at most
/// [`MAX_CORRECTED`] bits away.
pub fn golay_20_8_decode(word: u32) -> Option<(u8, u32)> {
    let word = word & 0xF_FFFF;
    let (info, distance) = (0..=255u8)
        .map(|info| (info, (golay_20_8_encode(info) ^ word).count_ones()))
        .min_by_key(|(_, d)| *d)?;
    (distance <= MAX_CORRECTED).then_some((info, distance))
}

/// Data type of a burst (table 6.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataType {
    PiHeader,
    VoiceLcHeader,
    TerminatorLc,
    Csbk,
    MbcHeader,
    MbcContinuation,
    DataHeader,
    Rate12,
    Rate34,
    Idle,
    Rate1,
    Usbd,
    /// Reserved values (12-15).
    Reserved(u8),
}

impl DataType {
    pub fn from_bits(bits: u8) -> DataType {
        match bits & 15 {
            0 => DataType::PiHeader,
            1 => DataType::VoiceLcHeader,
            2 => DataType::TerminatorLc,
            3 => DataType::Csbk,
            4 => DataType::MbcHeader,
            5 => DataType::MbcContinuation,
            6 => DataType::DataHeader,
            7 => DataType::Rate12,
            8 => DataType::Rate34,
            9 => DataType::Idle,
            10 => DataType::Rate1,
            11 => DataType::Usbd,
            other => DataType::Reserved(other),
        }
    }

    pub fn bits(self) -> u8 {
        match self {
            DataType::PiHeader => 0,
            DataType::VoiceLcHeader => 1,
            DataType::TerminatorLc => 2,
            DataType::Csbk => 3,
            DataType::MbcHeader => 4,
            DataType::MbcContinuation => 5,
            DataType::DataHeader => 6,
            DataType::Rate12 => 7,
            DataType::Rate34 => 8,
            DataType::Idle => 9,
            DataType::Rate1 => 10,
            DataType::Usbd => 11,
            DataType::Reserved(bits) => bits & 15,
        }
    }

    /// Short name, as DSD-FME prints it where it exists (`VLC`, `TLC`, `CSBK`, `IDLE`...).
    pub fn label(self) -> &'static str {
        match self {
            DataType::PiHeader => "PI",
            DataType::VoiceLcHeader => "VLC",
            DataType::TerminatorLc => "TLC",
            DataType::Csbk => "CSBK",
            DataType::MbcHeader => "MBCH",
            DataType::MbcContinuation => "MBCC",
            DataType::DataHeader => "DATA",
            DataType::Rate12 => "R12",
            DataType::Rate34 => "R34",
            DataType::Idle => "IDLE",
            DataType::Rate1 => "R1",
            DataType::Usbd => "USBD",
            DataType::Reserved(_) => "RES",
        }
    }

    /// Type from a [`DataType::label`] name.
    pub fn from_label(label: &str) -> Option<DataType> {
        (0..12)
            .map(DataType::from_bits)
            .find(|t| t.label().eq_ignore_ascii_case(label))
    }
}

/// Slot type read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlotType {
    pub color_code: u8,
    pub data_type: DataType,
    /// Bits corrected by the Golay code.
    pub corrected: u32,
}

impl SlotType {
    /// Reads the 20 bits (bit 19 is the first transmitted).
    pub fn decode(word: u32) -> Option<SlotType> {
        let (info, corrected) = golay_20_8_decode(word)?;
        Some(SlotType {
            color_code: info >> 4,
            data_type: DataType::from_bits(info & 15),
            corrected,
        })
    }

    /// 20-bit word for a color code and a type.
    pub fn encode(color_code: u8, data_type: DataType) -> u32 {
        golay_20_8_encode((color_code & 15) << 4 | data_type.bits())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_word_decodes_and_two_errors_are_corrected() {
        for info in 0..=255u8 {
            let word = golay_20_8_encode(info);
            assert_eq!(golay_20_8_decode(word), Some((info, 0)));
            assert_eq!(golay_20_8_decode(word ^ 1 << 19 ^ 1 << 3), Some((info, 2)));
        }
        // Minimum distance 8: no pair of words closer than 8 bits.
        let min = (0..=255u8)
            .flat_map(|a| (0..a).map(move |b| (a, b)))
            .map(|(a, b)| (golay_20_8_encode(a) ^ golay_20_8_encode(b)).count_ones())
            .min();
        assert_eq!(min, Some(8));
    }

    #[test]
    fn three_errors_are_refused() {
        let word = SlotType::encode(1, DataType::Csbk) ^ 0b1011 << 8;
        assert_eq!(SlotType::decode(word), None);
    }

    #[test]
    fn color_code_and_type() {
        let st = SlotType::decode(SlotType::encode(13, DataType::TerminatorLc) ^ 1).unwrap();
        assert_eq!(st.color_code, 13);
        assert_eq!(st.data_type, DataType::TerminatorLc);
        assert_eq!(st.corrected, 1);
        assert_eq!(DataType::from_label("idle"), Some(DataType::Idle));
        assert_eq!(DataType::from_bits(14), DataType::Reserved(14));
    }
}
