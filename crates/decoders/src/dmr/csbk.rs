//! Control signalling block (ETSI TS 102 361-1, 7.1.1, and -2/-4 for Tier III; plus a few
//! Motorola Connect Plus messages seen in recordings): 96 BPTC bits with 80 bits of
//! content and a CRC-CCITT with the 0xA5A5 mask.

use super::bptc;
#[cfg(test)]
use super::crc::{MASK_CSBK, MASK_MBC_HEADER};
use super::crc::{bits_to_bytes, crc_ccitt};

pub const CSBKO_UU_V_REQ: u8 = 0x04;
pub const CSBKO_UU_ANS_RSP: u8 = 0x05;
pub const CSBKO_CT_CSBK: u8 = 0x07;
pub const CSBKO_NACK_RSP: u8 = 0x26;
pub const CSBKO_BS_DWN_ACT: u8 = 0x38;
pub const CSBKO_PRE_CSBK: u8 = 0x3D;
/// Motorola Connect Plus FID.
pub const FID_CONNECT_PLUS: u8 = 0x06;

/// A CSBK read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Csbk {
    /// Last block: last (or only) block of the message.
    pub last_block: bool,
    /// Protect bit.
    pub protect: bool,
    /// CSBK opcode, 6 bit.
    pub opcode: u8,
    pub fid: u8,
    /// The 8 content bytes after opcode and FID.
    pub data: [u8; 8],
}

impl Csbk {
    pub fn from_bytes(b: &[u8; 10]) -> Csbk {
        let mut data = [0u8; 8];
        data.copy_from_slice(&b[2..10]);
        Csbk {
            last_block: b[0] & 0x80 != 0,
            protect: b[0] & 0x40 != 0,
            opcode: b[0] & 0x3F,
            fid: b[1],
            data,
        }
    }

    pub fn to_bytes(&self) -> [u8; 10] {
        let mut b = [0u8; 10];
        b[0] = u8::from(self.last_block) << 7 | u8::from(self.protect) << 6 | self.opcode & 0x3F;
        b[1] = self.fid;
        b[2..].copy_from_slice(&self.data);
        b
    }

    fn u24(&self, at: usize) -> u32 {
        u32::from_be_bytes([0, self.data[at], self.data[at + 1], self.data[at + 2]])
    }

    /// Destination and source of the standard messages that have them in bytes 4-9 (UU_V_Req,
    /// UU_Ans_Rsp, NACK_Rsp, BS_Dwn_Act, Pre_CSBK).
    pub fn standard_ids(&self) -> Option<(u32, u32)> {
        (self.fid == 0
            && matches!(
                self.opcode,
                CSBKO_UU_V_REQ
                    | CSBKO_UU_ANS_RSP
                    | CSBKO_NACK_RSP
                    | CSBKO_BS_DWN_ACT
                    | CSBKO_PRE_CSBK
            ))
        .then(|| (self.u24(2), self.u24(5)))
    }

    /// Short name of the message.
    pub fn name(&self) -> String {
        match (self.fid, self.opcode) {
            (0, CSBKO_UU_V_REQ) => "UU_V_Req".into(),
            (0, CSBKO_UU_ANS_RSP) => "UU_Ans_Rsp".into(),
            (0, CSBKO_CT_CSBK) => "CT_CSBK".into(),
            (0, CSBKO_NACK_RSP) => "NACK_Rsp".into(),
            (0, CSBKO_BS_DWN_ACT) => "BS_Dwn_Act".into(),
            (0, CSBKO_PRE_CSBK) => "Pre_CSBK".into(),
            (0, 0x19) => "C_ALOHA".into(),
            (0, 0x1C) => "C_AHOY".into(),
            (0, 0x1F) => "C_RAND".into(),
            (0, 0x20) => "C_ACKD".into(),
            (0, 0x21) => "C_ACKU".into(),
            (0, 0x22) => "P_ACKD".into(),
            (0, 0x23) => "P_ACKU".into(),
            (0, 0x28) => "C_BCAST".into(),
            (0, 0x30) => "PV_GRANT".into(),
            (0, 0x31) => "TV_GRANT".into(),
            (0, 0x32) => "BTV_GRANT".into(),
            (0, 0x33) => "PD_GRANT".into(),
            (0, 0x34) => "TD_GRANT".into(),
            (FID_CONNECT_PLUS, 0x01) => "Con+ adjacent sites".into(),
            (FID_CONNECT_PLUS, 0x03) => "Con+ voice channel grant".into(),
            (FID_CONNECT_PLUS, 0x06) => "Con+ data channel grant".into(),
            (FID_CONNECT_PLUS, 0x0C) => "Con+ call end".into(),
            (fid, op) => format!("CSBKO {op:#04x} FID {fid:#04x}"),
        }
    }

    /// Description with the fields that can be read.
    pub fn describe(&self) -> String {
        let name = self.name();
        if let Some((dst, src)) = self.standard_ids() {
            if self.opcode == CSBKO_PRE_CSBK {
                let content = if self.data[0] & 0x80 != 0 {
                    "data"
                } else {
                    "CSBK"
                };
                let group = if self.data[0] & 0x40 != 0 {
                    "group"
                } else {
                    "individual"
                };
                return format!(
                    "{name} {content} {group}  {} blocks  to {dst} from {src}",
                    self.data[1]
                );
            }
            return format!("{name}  to {dst} from {src}");
        }
        if self.fid == FID_CONNECT_PLUS {
            match self.opcode {
                0x01 => {
                    let sites: Vec<String> = self.data[..5]
                        .iter()
                        .map(|b| b & 0x3F)
                        .filter(|b| *b != 0)
                        .map(|b| b.to_string())
                        .collect();
                    let list = if sites.is_empty() {
                        "none".to_string()
                    } else {
                        sites.join(" ")
                    };
                    return format!("{name}: {list}");
                }
                0x03 => {
                    let (src, dst) = (self.u24(0), self.u24(3));
                    let (lcn, ts, opt) =
                        (self.data[6] >> 4, (self.data[6] >> 3 & 1) + 1, self.data[7]);
                    let kind = match opt {
                        2 => "group",
                        3 => "private",
                        _ => "?",
                    };
                    return format!("{name} {kind}  to {dst} from {src}  LCN {lcn} TS {ts}");
                }
                0x06 => {
                    // Like DSD-FME: destination in bytes 2-4, LCN and slot in byte 5.
                    let (lcn, ts) = (self.data[3] >> 4, (self.data[3] >> 3 & 1) + 1);
                    return format!("{name}  to {}  LCN {lcn} TS {ts}", self.u24(0));
                }
                _ => {}
            }
        }
        let hex: String = self.data.iter().map(|b| format!("{b:02X}")).collect();
        format!("{name}  {hex}")
    }
}

/// Decodes the 96 bits of a CSBK after BPTC; `None` if the CRC fails. `mask` is the
/// CRC mask: [`super::crc::MASK_CSBK`] for a CSBK,
/// [`super::crc::MASK_MBC_HEADER`] for the first block of a multi-block CSBK.
pub fn decode_csbk_bits(bits: &[u8; 96], mask: u16) -> Option<Csbk> {
    let crc = u16::from_be_bytes([
        super::crc::bits_to_u64(&bits[80..88]) as u8,
        super::crc::bits_to_u64(&bits[88..96]) as u8,
    ]) ^ mask;
    if crc != crc_ccitt(&bits[..80]) {
        return None;
    }
    let bytes = bits_to_bytes(&bits[..80]);
    let mut b = [0u8; 10];
    b.copy_from_slice(&bytes);
    Some(Csbk::from_bytes(&b))
}

/// Decodes a CSBK burst (or MBC header, according to `mask`) from its 196 bits; also returns
/// the bits corrected by BPTC.
pub fn decode_csbk_burst(received: &[u8; 196], mask: u16) -> Option<(Csbk, u32)> {
    let b = bptc::decode_196_96(received)?;
    Some((decode_csbk_bits(&b.bits, mask)?, b.corrected))
}

#[cfg(test)]
/// The 96 bits of a CSBK with its CRC.
pub fn encode_csbk_bits(csbk: &Csbk, mask: u16) -> [u8; 96] {
    let bytes = csbk.to_bytes();
    let mut bits = [0u8; 96];
    bits[..80].copy_from_slice(&super::crc::bytes_to_bits(&bytes));
    let crc = crc_ccitt(&bits[..80]) ^ mask;
    bits[80..].copy_from_slice(&super::crc::u64_to_bits(u64::from(crc), 16));
    bits
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csbk_roundtrip_and_description() {
        let mut data = [0u8; 8];
        data[0] = 0x40; // group, CSBK
        data[1] = 2;
        data[2..5].copy_from_slice(&[0, 0x07, 0xE1]);
        data[5..8].copy_from_slice(&[0, 0x0B, 0xBA]);
        let c = Csbk {
            last_block: true,
            protect: false,
            opcode: CSBKO_PRE_CSBK,
            fid: 0,
            data,
        };
        let bits = encode_csbk_bits(&c, MASK_CSBK);
        assert_eq!(decode_csbk_bits(&bits, MASK_CSBK), Some(c));
        let burst = bptc::encode_196_96(&bits);
        assert_eq!(decode_csbk_burst(&burst, MASK_CSBK), Some((c, 0)));
        // The first block of a multi-block CSBK has its own mask (0xAAAA).
        assert_eq!(decode_csbk_burst(&burst, MASK_MBC_HEADER), None);
        let mbc = bptc::encode_196_96(&encode_csbk_bits(&c, MASK_MBC_HEADER));
        assert_eq!(decode_csbk_burst(&mbc, MASK_MBC_HEADER), Some((c, 0)));
        assert_eq!(decode_csbk_burst(&mbc, MASK_CSBK), None);
        assert_eq!(
            c.describe(),
            "Pre_CSBK CSBK group  2 blocks  to 2017 from 3002"
        );
        // Con+ data channel grant (as in DSD-FME).
        let grant = Csbk {
            last_block: true,
            protect: false,
            opcode: 0x06,
            fid: FID_CONNECT_PLUS,
            data: [0x00, 0x30, 0x39, 0x28, 0, 0, 0, 0],
        };
        assert_eq!(
            grant.describe(),
            "Con+ data channel grant  to 12345  LCN 2 TS 2"
        );
        let mut bad = bits;
        bad[30] ^= 1;
        assert_eq!(decode_csbk_bits(&bad, MASK_CSBK), None);
    }
}
