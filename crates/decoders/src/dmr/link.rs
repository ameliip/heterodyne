//! From the symbols of a burst to its contents: dibits, information bits, LC and CSBK.

use heterodyne_dsp::modem::four_level;

use super::bptc;
use super::crc::{CSBK_CRC_MASKS, MASK_TERMINATOR_LC, MASK_VOICE_LC};
use super::csbk::{
    Csbk, CsbkCrcError, decode_csbk_bits_masked, is_plausible_tier_iii_csbk,
    normalize_fallback_tier_iii,
};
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

/// Decodes a CSBK burst trying the known masks plus any session-specific masks.
/// Returns the decoded CSBK and corrected count, or the CRC failure details after BPTC.
fn decode_csbk_with_masks(
    received: &[u8; 196],
    extra_masks: &[u16],
) -> (Option<(Csbk, u32)>, Option<CsbkCrcError>) {
    let Some(decoded) = bptc::decode_196_96(received) else {
        return (None, None);
    };
    let mut masks: Vec<u16> = CSBK_CRC_MASKS.to_vec();
    for mask in extra_masks {
        if !masks.contains(mask) {
            masks.push(*mask);
        }
    }
    match decode_csbk_bits_masked(&decoded.bits, &masks) {
        Ok(csbk) => (Some((csbk, decoded.corrected)), None),
        Err(error) => {
            // Real Tier III repeaters may scramble the CRC. When BPTC decoded the block without
            // residual errors and it is a plausible single-block Tier III CSBK, keep it instead of
            // dropping it.
            if is_plausible_tier_iii_csbk(&error.bytes) {
                let csbk = normalize_fallback_tier_iii(Csbk::from_bytes(&error.bytes));
                return (Some((csbk, decoded.corrected)), Some(error));
            }
            (None, Some(error))
        }
    }
}

/// Reads a data burst and also returns CSBK CRC failure details (for diagnostics/auto-learn).
pub fn data_content_with_masks(
    burst: &[u8],
    data_type: DataType,
    extra_masks: &[u16],
) -> (Content, u32, Option<CsbkCrcError>) {
    let bits = info_bits(burst);
    match data_type {
        DataType::VoiceLcHeader => match decode_full_lc_burst(&bits, MASK_VOICE_LC) {
            Some((lc, n)) => (Content::VoiceHeader(lc), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::TerminatorLc => match decode_full_lc_burst(&bits, MASK_TERMINATOR_LC) {
            Some((lc, n)) => (Content::Terminator(lc), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::Csbk | DataType::MbcHeader => {
            let (decoded, error) = decode_csbk_with_masks(&bits, extra_masks);
            match decoded {
                Some((c, n)) => (Content::Csbk(c), n, None),
                None => (Content::Failed, 0, error),
            }
        }
        DataType::PiHeader => match decode_pi_header_burst(&bits) {
            Some((h, n)) => (Content::PiHeader(h), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::DataHeader => match decode_data_header_burst(&bits) {
            Some((h, n)) => (Content::DataHeader(h), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::Usbd => match decode_usbd_burst(&bits) {
            Some((u, n)) => (Content::Usbd(u), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::Rate12 => match decode_rate12_burst(&bits) {
            Some((b, n)) => (Content::DataBlock(b), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::Rate34 => match decode_rate34_burst(&bits) {
            Some((b, n)) => (Content::DataBlock(b), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::Rate1 => match decode_rate1_burst(&bits) {
            Some((b, n)) => (Content::DataBlock(b), n, None),
            None => (Content::Failed, 0, None),
        },
        DataType::MbcContinuation => match decode_mbc_continuation_burst(&bits) {
            Some((c, n)) => (Content::MbcContinuation(c), n, None),
            None => (Content::Failed, 0, None),
        },
        _ => (Content::None, 0, None),
    }
}

/// Reads the content of a data burst (132 dibits) from its type.
pub fn data_content(burst: &[u8], data_type: DataType) -> (Content, u32) {
    let (content, corrected, _) = data_content_with_masks(burst, data_type, &[]);
    (content, corrected)
}

#[cfg(test)]
mod tests {
    use super::super::crc::{MASK_CSBK, MASK_MBC_HEADER};
    use super::*;

    #[test]
    fn csbk_falls_back_to_mbc_header_crc_mask() {
        let csbk = Csbk {
            last_block: true,
            protect: false,
            opcode: 0x31,
            fid: 0,
            data: [0x12, 0x30, 0, 0, 100, 0, 0, 22],
        };
        let bits = super::super::csbk::encode_csbk_bits(&csbk, MASK_CSBK);
        let burst = bptc::encode_196_96(&bits);
        assert_eq!(decode_csbk_with_masks(&burst, &[]).0, Some((csbk, 0)));
        let mbc = bptc::encode_196_96(&super::super::csbk::encode_csbk_bits(
            &csbk,
            MASK_MBC_HEADER,
        ));
        assert_eq!(decode_csbk_with_masks(&mbc, &[]).0, Some((csbk, 0)));
    }

    #[test]
    fn real_tier_iii_csbk_is_accepted_when_crc_is_scrambled() {
        use super::super::crc::{bytes_to_bits, u64_to_bits};
        for (packet, stored) in [
            ("99100900F6D1D5000000", 0xB1E8u16),
            ("99000900F6D1D7000000", 0xA783u16),
            ("A8003685B6D1D7C00196", 0x2B78u16),
        ] {
            let bytes: [u8; 10] =
                std::array::from_fn(|i| u8::from_str_radix(&packet[2 * i..2 * i + 2], 16).unwrap());
            let mut bits = [0u8; 96];
            bits[..80].copy_from_slice(&bytes_to_bits(&bytes));
            bits[80..].copy_from_slice(&u64_to_bits(u64::from(stored), 16));
            let burst = bptc::encode_196_96(&bits);
            let (decoded, error) = decode_csbk_with_masks(&burst, &[]);
            let Some((decoded, corrected)) = decoded else {
                panic!("sample {packet} was not accepted: {error:?}");
            };
            assert_eq!(corrected, 0);
            let mut want = bytes;
            want[1] = 0; // FID flags in byte 1 are normalized for Tier III decoding.
            assert_eq!(decoded.to_bytes(), want);
            match (decoded.opcode, decoded.message().body) {
                (
                    0x19,
                    super::super::csbk::CsbkBody::System(super::super::csbk::CsbkSystem::Aloha {
                        system_id,
                        ..
                    }),
                ) => {
                    assert!(matches!(system_id, 0xD1D5 | 0xD1D7));
                    assert_eq!(
                        super::super::csbk::syscode_network_site(system_id),
                        (2, 118)
                    );
                }
                (
                    0x28,
                    super::super::csbk::CsbkBody::System(
                        super::super::csbk::CsbkSystem::Broadcast {
                            adjacent_site: Some(adjacent),
                            ..
                        },
                    ),
                ) => {
                    assert_eq!(adjacent.channel, 406);
                    assert_eq!((adjacent.neighbor_network, adjacent.neighbor_site), (2, 46));
                }
                other => panic!("unexpected decoded body: {other:?}"),
            }
            // The CRC failure is still reported for diagnostics/auto-learning.
            assert!(error.is_some());
        }
    }

    #[test]
    fn csbk_fallback_requires_a_valid_tier_iii_shape() {
        // Even without BPTC errors, a block without LB or with an unknown opcode is rejected.
        let bad: [u8; 10] = [0x19, 0, 1, 2, 3, 4, 5, 6, 7, 8];
        let mut bits = [0u8; 96];
        bits[..80].copy_from_slice(&super::super::crc::bytes_to_bits(&bad));
        bits[80..].copy_from_slice(&super::super::crc::u64_to_bits(0, 16));
        let burst = bptc::encode_196_96(&bits);
        assert!(decode_csbk_with_masks(&burst, &[]).0.is_none());
        // A plausible Tier III block is accepted even when an item flag sits in byte 1.
        let bytes: [u8; 10] = [0x99, 0x10, 0x09, 0, 0xF6, 0xD1, 0xD5, 0, 0, 0];
        let mut bits = [0u8; 96];
        bits[..80].copy_from_slice(&super::super::crc::bytes_to_bits(&bytes));
        let burst = bptc::encode_196_96(&bits);
        let (decoded, error) = decode_csbk_with_masks(&burst, &[]);
        assert!(decoded.is_some());
        assert!(error.is_some());
    }

    #[test]
    fn csbk_accepts_known_and_session_crc_masks() {
        let csbk = Csbk {
            last_block: true,
            protect: false,
            opcode: 0x31,
            fid: 0,
            data: [0x12, 0x30, 0, 0, 100, 0, 0, 22],
        };
        // A mask from the expanded known list.
        let known = bptc::encode_196_96(&super::super::csbk::encode_csbk_bits(&csbk, 0x3333));
        assert_eq!(decode_csbk_with_masks(&known, &[]).0, Some((csbk, 0)));
        // A session/system mask is reported as a CRC failure with its XOR mask first.
        let custom = bptc::encode_196_96(&super::super::csbk::encode_csbk_bits(&csbk, 0x1234));
        let (decoded, error) = decode_csbk_with_masks(&custom, &[]);
        // A plausible Tier III CSBK is accepted by fallback, with the CRC failure reported.
        assert_eq!(decoded, Some((csbk, 0)));
        let error = error.expect("CRC error");
        assert_eq!(error.stored_crc ^ error.calculated_crc, 0x1234);
        assert_eq!(
            decode_csbk_with_masks(&custom, &[0x1234]),
            (Some((csbk, 0)), None)
        );
    }
}
