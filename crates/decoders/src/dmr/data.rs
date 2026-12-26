//! DMR data-layer headers, privacy, single-block data, MBC continuation and data blocks
//! (ETSI TS 102 361-1, sections 7.1 and 9.2, annex B).

use super::bptc;
use super::crc::{
    MASK_DATA_HEADER, MASK_PI_HEADER, MASK_RATE1, MASK_RATE12, MASK_RATE34, MASK_USBD,
    bits_to_bytes, bits_to_u64, crc_ccitt, crc9, u64_to_bits,
};
use super::trellis;

/// Data packet format in the data header (DPF field).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataFormat {
    Udt,
    Response,
    Unconfirmed,
    Confirmed,
    DefinedShortData,
    RawData,
    ShortData,
    Proprietary,
    Unknown(u8),
}

impl DataFormat {
    fn from_bits(v: u8) -> DataFormat {
        match v {
            0x0 => DataFormat::Udt,
            0x1 => DataFormat::Response,
            0x2 => DataFormat::Unconfirmed,
            0x3 => DataFormat::Confirmed,
            0xD => DataFormat::DefinedShortData,
            0xE => DataFormat::RawData,
            0xF => DataFormat::Proprietary,
            other => DataFormat::Unknown(other),
        }
    }
}

/// UDT format field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UdtFormat {
    Binary,
    Address,
    Bcd,
    Iso7,
    Iso8,
    Nmea,
    Ip,
    Utf16Be,
    Manufacturer1,
    Manufacturer2,
    Mixed,
    Lip,
    Unknown(u8),
}

impl UdtFormat {
    fn from_bits(v: u8) -> UdtFormat {
        match v {
            0 => UdtFormat::Binary,
            1 => UdtFormat::Address,
            2 => UdtFormat::Bcd,
            3 => UdtFormat::Iso7,
            4 => UdtFormat::Iso8,
            5 => UdtFormat::Nmea,
            6 => UdtFormat::Ip,
            7 => UdtFormat::Utf16Be,
            8 => UdtFormat::Manufacturer1,
            9 => UdtFormat::Manufacturer2,
            10 => UdtFormat::Mixed,
            11 => UdtFormat::Lip,
            other => UdtFormat::Unknown(other),
        }
    }
}

/// Decoded data header (96 bits after BPTC, with its CRC validated).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DataHeader {
    pub format: DataFormat,
    /// Destination is a talkgroup (group call), or an individual unit.
    pub group: bool,
    pub response_requested: bool,
    /// Service access point.
    pub sap: u8,
    /// Pad octet count (or bit padding for DD/R_HEAD).
    pub pad_octet_count: u8,
    pub dst: u32,
    pub src: u32,
    pub fmf: bool,
    /// Blocks to follow (BSK/BF), or UAB + 1 for UDT.
    pub blocks: u8,
    /// Confirmed data: N(S), resynchronize flag and FSN.
    pub ns: Option<u8>,
    pub resync: bool,
    pub fsn: u8,
    /// UDT fields.
    pub udt_format: Option<UdtFormat>,
    pub emergency: bool,
    pub appended_blocks: u8,
    pub pad_nibbles: u8,
    pub protect: bool,
    pub opcode: Option<u8>,
    /// Defined short data fields.
    pub defined_data: Option<u8>,
    /// Response fields.
    pub response_class: Option<u8>,
    pub response_type: Option<u8>,
    pub response_status: Option<u8>,
    /// R_HEAD / SP_HEAD port fields.
    pub source_port: Option<u8>,
    pub destination_port: Option<u8>,
    pub sarq: bool,
    pub status_precoded: Option<u16>,
    /// Proprietary fields.
    pub mfid: Option<u8>,
    pub manufacturer_data: Option<[u8; 6]>,
}

impl DataHeader {
    /// A confirmed or unconfirmed packet that is completed by rate blocks.
    pub fn is_packet(&self) -> bool {
        matches!(
            self.format,
            DataFormat::Confirmed
                | DataFormat::Unconfirmed
                | DataFormat::RawData
                | DataFormat::ShortData
        )
    }

    /// Whether the payload is protected/encrypted.
    pub fn encrypted(&self) -> bool {
        self.protect
    }

    /// Short human-readable kind.
    pub fn kind_label(&self) -> &'static str {
        match self.format {
            DataFormat::Udt => "UDT",
            DataFormat::Response => "response",
            DataFormat::Unconfirmed => "unconfirmed",
            DataFormat::Confirmed => "confirmed",
            DataFormat::DefinedShortData => "short data",
            DataFormat::RawData => {
                if self.appended_blocks != 0 {
                    "raw data"
                } else {
                    "status"
                }
            }
            DataFormat::ShortData => "status",
            DataFormat::Proprietary => "proprietary",
            DataFormat::Unknown(_) => "unknown",
        }
    }

    fn format_bits(&self) -> u8 {
        match self.format {
            DataFormat::Udt => 0x0,
            DataFormat::Response => 0x1,
            DataFormat::Unconfirmed => 0x2,
            DataFormat::Confirmed => 0x3,
            DataFormat::DefinedShortData => 0xD,
            DataFormat::RawData | DataFormat::ShortData => 0xE,
            DataFormat::Proprietary => 0xF,
            DataFormat::Unknown(v) => v & 0x0F,
        }
    }

    /// The 80 content octets before the header CRC.
    pub fn to_bytes(&self) -> [u8; 10] {
        let mut b = [0u8; 10];
        b[0] =
            u8::from(self.group) << 7 | u8::from(self.response_requested) << 6 | self.format_bits();
        let ab = self.appended_blocks;
        match self.format {
            DataFormat::Udt => {
                b[0] |= u8::from(self.emergency) << 5;
                let fmt = match self.udt_format.unwrap_or(UdtFormat::Binary) {
                    UdtFormat::Binary => 0,
                    UdtFormat::Address => 1,
                    UdtFormat::Bcd => 2,
                    UdtFormat::Iso7 => 3,
                    UdtFormat::Iso8 => 4,
                    UdtFormat::Nmea => 5,
                    UdtFormat::Ip => 6,
                    UdtFormat::Utf16Be => 7,
                    UdtFormat::Manufacturer1 => 8,
                    UdtFormat::Manufacturer2 => 9,
                    UdtFormat::Mixed => 10,
                    UdtFormat::Lip => 11,
                    UdtFormat::Unknown(v) => v,
                };
                b[1] = self.sap << 4 | fmt;
                b[8] = (self.pad_nibbles & 0x1F) << 3 | (ab & 0x03);
                b[9] = u8::from(self.protect) << 6 | self.opcode.unwrap_or(0x1A) & 0x3F;
            }
            DataFormat::Confirmed | DataFormat::Unconfirmed => {
                let poc = self.pad_octet_count;
                b[0] |= (poc >> 4 & 1) << 4;
                b[1] = self.sap << 4 | (poc & 0x0F);
                b[8] = u8::from(self.fmf) << 7 | self.blocks & 0x7F;
                b[9] = if self.format == DataFormat::Confirmed {
                    u8::from(self.resync) << 7 | self.ns.unwrap_or(0) << 4 | self.fsn & 0x0F
                } else {
                    self.fsn & 0x0F
                };
            }
            DataFormat::Response => {
                b[1] = self.sap << 4;
                b[8] = u8::from(self.fmf) << 7 | self.blocks & 0x7F;
                b[9] = self.response_class.unwrap_or(0) << 6
                    | self.response_type.unwrap_or(0) << 3
                    | self.response_status.unwrap_or(0) & 0x07;
            }
            DataFormat::DefinedShortData => {
                b[0] |= ((ab >> 4) & 0x03) << 2;
                b[1] = self.sap << 4 | (ab & 0x0F);
                b[8] = self.defined_data.unwrap_or(0) << 2
                    | u8::from(self.sarq) << 1
                    | u8::from(self.fmf);
                b[9] = self.pad_octet_count;
            }
            DataFormat::RawData | DataFormat::ShortData => {
                b[0] |= ((ab >> 4) & 0x03) << 2;
                b[1] = self.sap << 4 | (ab & 0x0F);
                b[8] = self.source_port.unwrap_or(0) << 5 | self.destination_port.unwrap_or(0) << 2;
                if self.format == DataFormat::RawData || ab != 0 {
                    b[8] |= u8::from(self.sarq) << 1 | u8::from(self.fmf);
                    b[9] = self.pad_octet_count;
                } else {
                    let status = self.status_precoded.unwrap_or(0);
                    b[8] |= ((status >> 8) & 0x03) as u8;
                    b[9] = status as u8;
                }
            }
            DataFormat::Proprietary => {
                b[0] = self.sap << 4 | 0x0F;
                b[1] = self.mfid.unwrap_or(0);
                if let Some(data) = self.manufacturer_data {
                    b[2..8].copy_from_slice(&data);
                }
            }
            DataFormat::Unknown(_) => {}
        }
        if self.format != DataFormat::Proprietary {
            let d = self.dst.to_be_bytes();
            let s = self.src.to_be_bytes();
            b[2..5].copy_from_slice(&d[1..]);
            b[5..8].copy_from_slice(&s[1..]);
        }
        if !matches!(
            self.format,
            DataFormat::Udt
                | DataFormat::Confirmed
                | DataFormat::Unconfirmed
                | DataFormat::Response
                | DataFormat::DefinedShortData
                | DataFormat::RawData
                | DataFormat::ShortData
                | DataFormat::Proprietary
        ) {
            b[1] = self.sap << 4 | self.pad_octet_count & 0x0F;
            b[8] = u8::from(self.fmf) << 7 | self.blocks & 0x7F;
            b[9] = self.fsn & 0x0F;
        }
        b
    }
}

fn bits_u32(bits: &[u8], at: usize, n: usize) -> u32 {
    bits[at..at + n]
        .iter()
        .fold(0u32, |v, b| v << 1 | u32::from(*b & 1))
}

fn crc_ok(bits: &[u8], mask: u16) -> bool {
    let stored = u16::from_be_bytes([
        bits_to_u64(&bits[80..88]) as u8,
        bits_to_u64(&bits[88..96]) as u8,
    ]);
    stored ^ mask == crc_ccitt(&bits[..80])
}

/// Decodes a data header from its 96 bits; `None` if the CRC fails.
pub fn decode_data_header_bits(bits: &[u8; 96]) -> Option<DataHeader> {
    if !crc_ok(bits, MASK_DATA_HEADER) {
        return None;
    }
    let bytes = bits_to_bytes(&bits[..80]);
    let b = |i: usize| bytes[i];
    let format = DataFormat::from_bits(b(0) & 0x0F);
    let mut h = DataHeader {
        format,
        group: b(0) & 0x80 != 0,
        response_requested: b(0) & 0x40 != 0,
        sap: b(1) >> 4,
        pad_octet_count: 0,
        dst: bits_u32(bits, 16, 24),
        src: bits_u32(bits, 40, 24),
        fmf: b(8) & 0x80 != 0,
        blocks: 0,
        ns: None,
        resync: false,
        fsn: 0,
        udt_format: None,
        emergency: false,
        appended_blocks: 0,
        pad_nibbles: 0,
        protect: false,
        opcode: None,
        defined_data: None,
        response_class: None,
        response_type: None,
        response_status: None,
        source_port: None,
        destination_port: None,
        sarq: false,
        status_precoded: None,
        mfid: None,
        manufacturer_data: None,
    };
    let ab_high = (b(0) >> 2) & 0x03;
    match format {
        DataFormat::Confirmed => {
            h.pad_octet_count = (b(0) >> 4 & 1) << 4 | (b(1) & 0x0F);
            h.blocks = b(8) & 0x7F;
            h.resync = b(9) & 0x80 != 0;
            h.ns = Some((b(9) >> 4) & 0x07);
            h.fsn = b(9) & 0x0F;
        }
        DataFormat::Unconfirmed => {
            h.pad_octet_count = (b(0) >> 4 & 1) << 4 | (b(1) & 0x0F);
            h.blocks = b(8) & 0x7F;
            h.fsn = b(9) & 0x0F;
        }
        DataFormat::Udt => {
            h.udt_format = Some(UdtFormat::from_bits(b(1) & 0x0F));
            h.pad_nibbles = (b(8) >> 3) & 0x1F;
            let uab = b(8) & 0x03;
            h.appended_blocks = uab;
            h.blocks = uab + 1;
            h.protect = b(9) & 0x40 != 0;
            h.opcode = Some(b(9) & 0x3F);
            h.emergency = b(0) & 0x20 != 0;
            h.fmf = false;
        }
        DataFormat::Response => {
            h.response_class = Some((b(9) >> 6) & 0x03);
            h.response_type = Some((b(9) >> 3) & 0x07);
            h.response_status = Some(b(9) & 0x07);
            h.blocks = b(8) & 0x7F;
        }
        DataFormat::DefinedShortData => {
            h.appended_blocks = (ab_high << 4) | (b(1) & 0x0F);
            h.blocks = h.appended_blocks;
            h.defined_data = Some((b(8) >> 2) & 0x3F);
            h.sarq = b(8) & 0x02 != 0;
            h.fmf = b(8) & 0x01 != 0;
            h.pad_octet_count = b(9);
        }
        DataFormat::RawData => {
            h.appended_blocks = (ab_high << 4) | (b(1) & 0x0F);
            h.blocks = h.appended_blocks;
            if h.appended_blocks != 0 {
                h.source_port = Some((b(8) >> 5) & 0x07);
                h.destination_port = Some((b(8) >> 2) & 0x07);
                h.sarq = b(8) & 0x02 != 0;
                h.fmf = b(8) & 0x01 != 0;
                h.pad_octet_count = b(9);
            } else {
                h.format = DataFormat::ShortData;
                h.source_port = Some((b(8) >> 5) & 0x07);
                h.destination_port = Some((b(8) >> 2) & 0x07);
                h.status_precoded = Some(u16::from(b(8) & 0x03) << 8 | u16::from(b(9)));
            }
        }
        DataFormat::Proprietary => {
            h.sap = b(0) >> 4;
            h.group = false;
            h.response_requested = false;
            h.dst = 0;
            h.src = 0;
            h.mfid = Some(b(1));
            let mut data = [0u8; 6];
            data.copy_from_slice(&bytes[2..8]);
            h.manufacturer_data = Some(data);
        }
        DataFormat::ShortData | DataFormat::Unknown(_) => {}
    }
    Some(h)
}

/// Decodes a data header burst (196 bits) and returns the header and corrected bits.
pub fn decode_data_header_burst(received: &[u8; 196]) -> Option<(DataHeader, u32)> {
    let b = bptc::decode_196_96(received)?;
    Some((decode_data_header_bits(&b.bits)?, b.corrected))
}

/// Privacy indicator header (96 bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PiHeader {
    pub algorithm_id: u8,
    pub mfid: u8,
    pub key_id: u8,
    pub message_indicator: u32,
    pub destination: u32,
}

impl PiHeader {
    /// The 80 content octets before the header CRC.
    pub fn to_bytes(&self) -> [u8; 10] {
        let d = self.destination.to_be_bytes();
        let mi = self.message_indicator.to_be_bytes();
        [
            self.algorithm_id,
            self.mfid,
            self.key_id,
            mi[0],
            mi[1],
            mi[2],
            mi[3],
            d[1],
            d[2],
            d[3],
        ]
    }
}

/// Decodes the 96 bits of a PI header; `None` if its CRC fails.
pub fn decode_pi_header_bits(bits: &[u8; 96]) -> Option<PiHeader> {
    if !crc_ok(bits, MASK_PI_HEADER) {
        return None;
    }
    let bytes = bits_to_bytes(&bits[..80]);
    Some(PiHeader {
        algorithm_id: bytes[0],
        mfid: bytes[1],
        key_id: bytes[2],
        message_indicator: u32::from_be_bytes([bytes[3], bytes[4], bytes[5], bytes[6]]),
        destination: u32::from_be_bytes([0, bytes[7], bytes[8], bytes[9]]),
    })
}

/// Decodes a PI header burst (196 bits).
pub fn decode_pi_header_burst(received: &[u8; 196]) -> Option<(PiHeader, u32)> {
    let b = bptc::decode_196_96(received)?;
    Some((decode_pi_header_bits(&b.bits)?, b.corrected))
}

/// Unified single block data (96 bits).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Usbd {
    /// Service access point: 0 LIP location, 8..15 manufacturer specific.
    pub service_type: u8,
    /// The 76 payload bits, top-aligned into ten octets (low nibble of the last is zero).
    pub payload: [u8; 10],
}

impl Usbd {
    /// The 80 content octets before the block CRC.
    pub fn to_bytes(&self) -> [u8; 10] {
        let mut bits = [0u8; 80];
        for (i, bit) in bits[..4].iter_mut().enumerate() {
            *bit = self.service_type >> (3 - i) & 1;
        }
        for (chunk, byte) in bits[4..68]
            .as_chunks_mut::<8>()
            .0
            .iter_mut()
            .zip(&self.payload[..8])
        {
            for (k, bit) in chunk.iter_mut().enumerate() {
                *bit = byte >> (7 - k) & 1;
            }
        }
        for (k, bit) in bits[68..76].iter_mut().enumerate() {
            *bit = self.payload[8] >> (7 - k) & 1;
        }
        for (k, bit) in bits[76..80].iter_mut().enumerate() {
            *bit = self.payload[9] >> (7 - k) & 1;
        }
        let mut out = [0u8; 10];
        for (i, b) in out.iter_mut().enumerate() {
            *b = bits[i * 8..i * 8 + 8].iter().fold(0u8, |a, v| a << 1 | v);
        }
        out
    }
}

/// Decodes a USBD block; `None` if the CRC or padding fails.
pub fn decode_usbd_bits(bits: &[u8; 96]) -> Option<Usbd> {
    if !crc_ok(bits, MASK_USBD) {
        return None;
    }
    // Low nibble of the last data octet is reserved padding and must be zero.
    if bits[76..80].iter().any(|&b| b != 0) {
        return None;
    }
    let mut payload_bits = [0u8; 80];
    payload_bits[..76].copy_from_slice(&bits[4..80]);
    let payload_bytes = bits_to_bytes(&payload_bits);
    let mut payload = [0u8; 10];
    payload.copy_from_slice(&payload_bytes[..10]);
    Some(Usbd {
        service_type: bits_u32(bits, 0, 4) as u8,
        payload,
    })
}

/// Decodes a USBD burst (196 bits).
pub fn decode_usbd_burst(received: &[u8; 196]) -> Option<(Usbd, u32)> {
    let b = bptc::decode_196_96(received)?;
    Some((decode_usbd_bits(&b.bits)?, b.corrected))
}

/// One block of a multi-block CSBK (MBC continuation), 96 bits after BPTC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MbcContinuation {
    pub last_block: bool,
    /// Raw 12 octets; bit 7 of byte 0 is the last-block flag, bytes 10..11 of the last
    /// block hold the CRC-CCITT.
    pub bytes: [u8; 12],
}

impl MbcContinuation {
    /// The 12 raw octets with the last-block bit applied.
    pub fn to_bytes(&self) -> [u8; 12] {
        let mut bytes = self.bytes;
        bytes[0] = (bytes[0] & 0x7F) | u8::from(self.last_block) << 7;
        bytes
    }

    /// Payload bytes (the flag bit cleared and, for the last block, the CRC removed).
    pub fn data(&self) -> Vec<u8> {
        let mut out = self.bytes.to_vec();
        out[0] &= 0x7F;
        if self.last_block {
            out.truncate(10);
        }
        out
    }
}

/// Decodes an MBC continuation block from its 96 bits.
pub fn decode_mbc_continuation_bits(bits: &[u8; 96]) -> MbcContinuation {
    let mut bytes = [0u8; 12];
    bytes.copy_from_slice(&bits_to_bytes(bits));
    MbcContinuation {
        last_block: bytes[0] & 0x80 != 0,
        bytes,
    }
}

/// Decodes an MBC continuation burst (196 bits).
pub fn decode_mbc_continuation_burst(received: &[u8; 196]) -> Option<(MbcContinuation, u32)> {
    let b = bptc::decode_196_96(received)?;
    Some((decode_mbc_continuation_bits(&b.bits), b.corrected))
}

/// Validates the CRC-CCITT of a sequence of MBC continuation blocks (last block carries the
/// two CRC octets).
pub fn mbc_continuation_crc_ok(blocks: &[MbcContinuation]) -> bool {
    let Some(last) = blocks.last() else {
        return false;
    };
    if !last.last_block || blocks.iter().rev().skip(1).any(|b| b.last_block) {
        return false;
    }
    let mut bits = Vec::new();
    for (i, block) in blocks.iter().enumerate() {
        let mut bytes = block.bytes;
        bytes[0] &= 0x7F;
        let n = if i + 1 == blocks.len() { 10 } else { 12 };
        for b in &bytes[..n] {
            bits.extend(u64_to_bits(u64::from(*b), 8));
        }
    }
    let stored = u16::from_be_bytes([last.bytes[10], last.bytes[11]]);
    stored == crc_ccitt(&bits)
}

/// Data block rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataRate {
    Rate12,
    Rate34,
    Rate1,
}

impl DataRate {
    pub fn label(self) -> &'static str {
        match self {
            DataRate::Rate12 => "R12",
            DataRate::Rate34 => "R34",
            DataRate::Rate1 => "R1",
        }
    }

    /// Decoded octets per block.
    pub fn block_octets(self) -> usize {
        match self {
            DataRate::Rate12 => 12,
            DataRate::Rate34 => 18,
            DataRate::Rate1 => 24,
        }
    }

    /// User octets per confirmed block (after DBSN and CRC-9).
    pub fn confirmed_octets(self) -> usize {
        self.block_octets() - 2
    }

    /// CRC-9 mask of the confirmed block.
    pub fn mask(self) -> u16 {
        match self {
            DataRate::Rate12 => MASK_RATE12,
            DataRate::Rate34 => MASK_RATE34,
            DataRate::Rate1 => MASK_RATE1,
        }
    }
}

/// A decoded data continuation block.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DataBlock {
    pub rate: DataRate,
    /// Decoded octets of the block: 12, 18 or 24. Confirmed blocks include DBSN and CRC-9.
    pub raw: Vec<u8>,
    pub corrected: u32,
}

/// A confirmed block whose CRC-9 checks out.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConfirmedBlock {
    pub dbsn: u8,
    pub data: Vec<u8>,
}

/// CRC-9 of a confirmed block (DBSN followed by the user octets, then the mask).
fn confirmed_crc9(data: &[u8], dbsn: u8, mask: u16) -> u16 {
    let mut bits: Vec<u8> = (0..7).map(|i| (dbsn >> (6 - i)) & 1).collect();
    for b in data {
        bits.extend((0..8).map(|i| (b >> (7 - i)) & 1));
    }
    crc9(&bits) ^ mask
}

impl DataBlock {
    /// Interprets the block as confirmed: checks the 7-bit DBSN and CRC-9, returning the user
    /// octets if valid.
    pub fn confirmed(&self) -> Option<ConfirmedBlock> {
        if self.raw.len() != self.rate.block_octets() || self.raw.len() < 2 {
            return None;
        }
        let dbsn = (self.raw[0] >> 1) & 0x7F;
        let stored = (u16::from(self.raw[0] & 1) << 8) | u16::from(self.raw[1]);
        let data = self.raw[2..].to_vec();
        let expected = confirmed_crc9(&data, dbsn, self.rate.mask());
        (stored == expected).then_some(ConfirmedBlock { dbsn, data })
    }

    /// Interprets the block as unconfirmed: all raw octets are user data.
    pub fn unconfirmed(&self) -> &[u8] {
        &self.raw
    }
}

/// Decodes the Rate 1/2 continuation block from its 196 information bits (BPTC).
pub fn decode_rate12_burst(received: &[u8; 196]) -> Option<(DataBlock, u32)> {
    let b = bptc::decode_196_96(received)?;
    let raw = bits_to_bytes(&b.bits);
    Some((
        DataBlock {
            rate: DataRate::Rate12,
            raw,
            corrected: b.corrected,
        },
        b.corrected,
    ))
}

/// Decodes the Rate 3/4 continuation block from its 196 information bits (trellis).
pub fn decode_rate34_burst(received: &[u8; 196]) -> Option<(DataBlock, u32)> {
    let raw = trellis::decode(received)?;
    Some((
        DataBlock {
            rate: DataRate::Rate34,
            raw: raw.to_vec(),
            corrected: 0,
        },
        0,
    ))
}

/// Decodes the Rate 1 continuation block from its 196 information bits (no FEC, bits 96..99
/// are padding).
pub fn decode_rate1_burst(received: &[u8; 196]) -> Option<(DataBlock, u32)> {
    // 24 data octets: first 12 from bits 0..96, last 12 from bits 100..196.
    let mut bits = [0u8; 192];
    bits[..96].copy_from_slice(&received[..96]);
    bits[96..].copy_from_slice(&received[100..196]);
    let raw = bits_to_bytes(&bits);
    Some((
        DataBlock {
            rate: DataRate::Rate1,
            raw,
            corrected: 0,
        },
        0,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn confirmed_crc9_roundtrip_is_checked() {
        let user = [1u8, 2, 3, 4, 5, 6, 7, 8, 9, 10];
        let dbsn = 42u8;
        let crc = confirmed_crc9(&user, dbsn, MASK_RATE12);
        let mut raw = vec![dbsn << 1 | ((crc >> 8) as u8 & 1), crc as u8];
        raw.extend_from_slice(&user);
        let block = DataBlock {
            rate: DataRate::Rate12,
            raw,
            corrected: 0,
        };
        let c = block.confirmed().expect("valid");
        assert_eq!((c.dbsn, c.data.as_slice()), (dbsn, &user[..]));
        let mut bad = block.clone();
        bad.raw[5] ^= 1;
        assert!(bad.confirmed().is_none());
    }

    #[test]
    fn proprietary_header_exposes_mfid_and_manufacturer_data_without_addresses() {
        let bytes = [0x4F, 0x68, 0x51, 0x02, 0x00, 0x00, 0x4B, 0x60, 0x00, 0x00];
        let mut bits = [0u8; 96];
        for (i, byte) in bytes.iter().enumerate() {
            for k in 0..8 {
                bits[i * 8 + k] = (byte >> (7 - k)) & 1;
            }
        }
        let crc = crc_ccitt(&bits[..80]) ^ MASK_DATA_HEADER;
        for (k, bit) in crc.to_be_bytes().iter().enumerate() {
            for j in 0..8 {
                bits[80 + k * 8 + j] = (bit >> (7 - j)) & 1;
            }
        }
        let header = decode_data_header_bits(&bits).expect("valid header");
        assert_eq!(header.format, DataFormat::Proprietary);
        assert_eq!(header.sap, 4);
        assert_eq!(header.mfid, Some(0x68));
        assert_eq!(
            header.manufacturer_data,
            Some([0x51, 0x02, 0x00, 0x00, 0x4B, 0x60])
        );
        assert_eq!((header.dst, header.src), (0, 0));
        assert_eq!(header.to_bytes(), bytes);
    }

    #[test]
    fn rate1_layout_restores_both_halves() {
        let mut info = [0u8; 196];
        for (i, bit) in info.iter_mut().enumerate() {
            *bit = ((i * 7 + 3) & 1) as u8;
        }
        let (block, _) = decode_rate1_burst(&info).unwrap();
        assert_eq!(block.raw.len(), 24);
        assert_eq!(block.raw[0], 0b10101010);
        // Bits 96..99 padding are ignored; bit 100 starts the second half.
        let mut changed = info;
        changed[96] ^= 1;
        changed[99] ^= 1;
        assert_eq!(decode_rate1_burst(&changed).unwrap().0, block);
    }
}
