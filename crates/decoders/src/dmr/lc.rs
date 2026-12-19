//! Link control (ETSI TS 102 361-1, 7.1): in the header and terminator of a call
//! (96 bits with Reed-Solomon (12,9)) and, in pieces, in the B-E voice bursts (72 bits with a
//! 5-bit checksum).

use super::bptc;
use super::crc::bits_to_bytes;
#[cfg(test)]
use super::crc::bytes_to_bits;
#[cfg(test)]
use super::fec::rs_12_9_parity;
use super::fec::{RsStatus, rs_12_9_correct};

/// FLCO: group call (voice).
pub const FLCO_GROUP_VOICE: u8 = 0;
/// FLCO: call between two units (voice).
pub const FLCO_UNIT_VOICE: u8 = 3;
/// FLCO: terminator of a data call.
pub const FLCO_TERMINATOR_DATA: u8 = 0x30;

/// A 72-bit link control.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Lc {
    /// Protect bit (PF): the rest is not in the clear.
    pub protect: bool,
    /// Full link control opcode, 6 bit.
    pub flco: u8,
    /// Feature set ID: 0 = standard, 0x10 = Motorola, 0x68 = Hytera...
    pub fid: u8,
    /// Service options.
    pub options: u8,
    /// Destination (talkgroup or unit) and source, 24 bits.
    pub dst: u32,
    pub src: u32,
}

/// Call type from the FLCO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcKind {
    GroupVoice,
    UnitToUnitVoice,
    TerminatorData,
    Other(u8),
}

impl Lc {
    pub fn from_bytes(b: &[u8; 9]) -> Lc {
        Lc {
            protect: b[0] & 0x80 != 0,
            flco: b[0] & 0x3F,
            fid: b[1],
            options: b[2],
            dst: u32::from_be_bytes([0, b[3], b[4], b[5]]),
            src: u32::from_be_bytes([0, b[6], b[7], b[8]]),
        }
    }

    pub fn to_bytes(&self) -> [u8; 9] {
        let (d, s) = (self.dst.to_be_bytes(), self.src.to_be_bytes());
        [
            u8::from(self.protect) << 7 | self.flco & 0x3F,
            self.fid,
            self.options,
            d[1],
            d[2],
            d[3],
            s[1],
            s[2],
            s[3],
        ]
    }

    pub fn kind(&self) -> LcKind {
        match self.flco {
            FLCO_GROUP_VOICE => LcKind::GroupVoice,
            FLCO_UNIT_VOICE => LcKind::UnitToUnitVoice,
            FLCO_TERMINATOR_DATA => LcKind::TerminatorData,
            other => LcKind::Other(other),
        }
    }

    /// Group call (destination = talkgroup).
    pub fn is_group(&self) -> bool {
        self.flco == FLCO_GROUP_VOICE
    }

    /// A voice call link control (group or unit-to-unit), as opposed to an embedded
    /// talker-alias block that shares the embedded signalling container.
    pub fn is_voice(&self) -> bool {
        matches!(self.kind(), LcKind::GroupVoice | LcKind::UnitToUnitVoice)
    }

    pub fn emergency(&self) -> bool {
        self.options & 0x80 != 0
    }

    /// Encrypted voice (privacy).
    pub fn encrypted(&self) -> bool {
        self.options & 0x40 != 0
    }

    /// Description line: `group 100 from 22` or `private to 2017 from 3002`.
    pub fn describe(&self) -> String {
        let mut s = match self.kind() {
            LcKind::GroupVoice => format!("group {} from {}", self.dst, self.src),
            LcKind::UnitToUnitVoice => format!("private to {} from {}", self.dst, self.src),
            LcKind::TerminatorData => format!("data to {} from {}", self.dst, self.src),
            LcKind::Other(f) => format!("FLCO {f:#04x} {} {}", self.dst, self.src),
        };
        if self.fid != 0 {
            s += &format!(" FID {:#04x}", self.fid);
        }
        if self.emergency() {
            s += " EMERGENCY";
        }
        if self.encrypted() {
            s += " ENCRYPTED";
        }
        s
    }
}

/// Decodes the complete LC of a voice header or a terminator: 96 bits already decoded by
/// BPTC, 9 LC bytes and 3 Reed-Solomon bytes with the type `mask`. Returns the LC and the
/// corrected bytes (0 or 1).
pub fn decode_full_lc(bits: &[u8; 96], mask: u32) -> Option<(Lc, u32)> {
    let bytes = bits_to_bytes(bits);
    let mut word = [0u8; 12];
    word.copy_from_slice(&bytes);
    word[9] ^= (mask >> 16) as u8;
    word[10] ^= (mask >> 8) as u8;
    word[11] ^= mask as u8;
    let status = rs_12_9_correct(&mut word)?;
    let mut data = [0u8; 9];
    data.copy_from_slice(&word[..9]);
    Some((
        Lc::from_bytes(&data),
        u32::from(matches!(status, RsStatus::Corrected(_))),
    ))
}

/// Decodes a voice header or terminator data burst from its 196 bits.
pub fn decode_full_lc_burst(received: &[u8; 196], mask: u32) -> Option<(Lc, u32)> {
    let b = bptc::decode_196_96(received)?;
    let (lc, rs) = decode_full_lc(&b.bits, mask)?;
    Some((lc, b.corrected + rs))
}

#[cfg(test)]
/// The 96 bits of a complete LC with its Reed-Solomon.
pub fn encode_full_lc(lc: &Lc, mask: u32) -> [u8; 96] {
    let data = lc.to_bytes();
    let p = rs_12_9_parity(&data);
    let mut word = [0u8; 12];
    word[..9].copy_from_slice(&data);
    word[9] = p[0] ^ (mask >> 16) as u8;
    word[10] = p[1] ^ (mask >> 8) as u8;
    word[11] = p[2] ^ mask as u8;
    let bits = bytes_to_bits(&word);
    let mut out = [0u8; 96];
    out.copy_from_slice(&bits);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmr::crc::{MASK_TERMINATOR_LC, MASK_VOICE_LC};

    #[test]
    fn lc_roundtrips_through_bytes_and_the_burst_code() {
        let lc = Lc {
            protect: false,
            flco: FLCO_GROUP_VOICE,
            fid: 0,
            options: 0,
            dst: 100,
            src: 22,
        };
        assert_eq!(Lc::from_bytes(&lc.to_bytes()), lc);
        assert_eq!(lc.describe(), "group 100 from 22");
        for mask in [MASK_VOICE_LC, MASK_TERMINATOR_LC] {
            let bits = encode_full_lc(&lc, mask);
            assert_eq!(decode_full_lc(&bits, mask), Some((lc, 0)));
            // Wrong mask: the Reed-Solomon fails (or corrects one byte).
            let other = if mask == MASK_VOICE_LC {
                MASK_TERMINATOR_LC
            } else {
                MASK_VOICE_LC
            };
            assert!(decode_full_lc(&bits, other).is_none());
            let burst = bptc::encode_196_96(&bits);
            assert_eq!(decode_full_lc_burst(&burst, mask), Some((lc, 0)));
            let mut bad = burst;
            bad[20] ^= 1;
            assert_eq!(decode_full_lc_burst(&bad, mask), Some((lc, 1)));
        }
    }
}
