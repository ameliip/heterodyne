//! From the symbols of a burst to its contents: dibits, information bits, LC and CSBK.

use heterodyne_dsp::modem::four_level;

use super::crc::{MASK_CSBK, MASK_MBC_HEADER, MASK_TERMINATOR_LC, MASK_VOICE_LC};
use super::csbk::{Csbk, decode_csbk_burst};
use super::data::{
    DataBlock, DataHeader, MbcContinuation, PiHeader, Usbd, decode_data_header_burst,
    decode_mbc_continuation_burst, decode_pi_header_burst, decode_rate1_burst, decode_rate12_burst,
    decode_rate34_burst, decode_usbd_burst,
};
use super::lc::{Lc, decode_full_lc_burst};
use super::slot_type::DataType;
use super::sync::level_dibit;

/// Symbols of a burst, of the CACH in front of it (repeaters only) and total.
pub const BURST_SYMBOLS: usize = 132;
pub const CACH_SYMBOLS: usize = 12;
pub const FRAME_SYMBOLS: usize = CACH_SYMBOLS + BURST_SYMBOLS;

/// What a data burst contains.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Content {
    /// Not read (data type not decoded, or voice burst).
    #[default]
    None,
    /// Header of a voice call.
    VoiceHeader(Lc),
    /// Terminator of a call.
    Terminator(Lc),
    Csbk(Csbk),
    /// Privacy indicator header.
    PiHeader(PiHeader),
    /// Data packet header.
    DataHeader(DataHeader),
    /// Unified single block data.
    Usbd(Usbd),
    /// Data continuation block.
    DataBlock(DataBlock),
    /// Continuation block of a multi-block CSBK.
    MbcContinuation(MbcContinuation),
    /// The BPTC, Reed-Solomon, CRC or FEC check fails.
    Failed,
}

/// Dibits from symbols in Hz or similar: `mid` and `half` are the centre and half-deviation
/// of the outer levels; with `inverted` the polarity is the inverted one.
pub fn dibits(raw: &[f32], mid: f32, half: f32, inverted: bool) -> Vec<u8> {
    raw.iter()
        .map(|v| {
            let soft = (v - mid) / half;
            level_dibit(four_level(if inverted { -soft } else { soft }))
        })
        .collect()
}

/// The 196 information bits of a data burst, from 132 dibits.
pub fn info_bits(burst: &[u8]) -> [u8; 196] {
    let mut out = [0u8; 196];
    let sides = burst[..49].iter().chain(&burst[83..132]);
    for (i, d) in sides.enumerate() {
        out[2 * i] = d >> 1 & 1;
        out[2 * i + 1] = d & 1;
    }
    out
}

/// Reads the content of a data burst (132 dibits) from its type.
pub fn data_content(burst: &[u8], data_type: DataType) -> (Content, u32) {
    let bits = info_bits(burst);
    match data_type {
        DataType::VoiceLcHeader => match decode_full_lc_burst(&bits, MASK_VOICE_LC) {
            Some((lc, n)) => (Content::VoiceHeader(lc), n),
            None => (Content::Failed, 0),
        },
        DataType::TerminatorLc => match decode_full_lc_burst(&bits, MASK_TERMINATOR_LC) {
            Some((lc, n)) => (Content::Terminator(lc), n),
            None => (Content::Failed, 0),
        },
        DataType::Csbk => match decode_csbk_burst(&bits, MASK_CSBK) {
            Some((c, n)) => (Content::Csbk(c), n),
            None => (Content::Failed, 0),
        },
        // The first block of a multi-block CSBK: same shape, different CRC mask.
        DataType::MbcHeader => match decode_csbk_burst(&bits, MASK_MBC_HEADER) {
            Some((c, n)) => (Content::Csbk(c), n),
            None => (Content::Failed, 0),
        },
        DataType::PiHeader => match decode_pi_header_burst(&bits) {
            Some((h, n)) => (Content::PiHeader(h), n),
            None => (Content::Failed, 0),
        },
        DataType::DataHeader => match decode_data_header_burst(&bits) {
            Some((h, n)) => (Content::DataHeader(h), n),
            None => (Content::Failed, 0),
        },
        DataType::Usbd => match decode_usbd_burst(&bits) {
            Some((u, n)) => (Content::Usbd(u), n),
            None => (Content::Failed, 0),
        },
        DataType::Rate12 => match decode_rate12_burst(&bits) {
            Some((b, n)) => (Content::DataBlock(b), n),
            None => (Content::Failed, 0),
        },
        DataType::Rate34 => match decode_rate34_burst(&bits) {
            Some((b, n)) => (Content::DataBlock(b), n),
            None => (Content::Failed, 0),
        },
        DataType::Rate1 => match decode_rate1_burst(&bits) {
            Some((b, n)) => (Content::DataBlock(b), n),
            None => (Content::Failed, 0),
        },
        DataType::MbcContinuation => match decode_mbc_continuation_burst(&bits) {
            Some((c, n)) => (Content::MbcContinuation(c), n),
            None => (Content::Failed, 0),
        },
        _ => (Content::None, 0),
    }
}
