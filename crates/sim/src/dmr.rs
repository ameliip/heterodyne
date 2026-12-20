//! DMR signals (ETSI TS 102 361-1) for the tests: bursts with sync, slot type and CACH
//! real, the rest random; 4FSK at 4800 symbols/s with the root-raised-cosine filter
//! (roll-off 0.2) on the frequency, as in real transmitters.

use crate::dmr_codes::{
    bytes_to_bits, confirmed_block, crc32_etsi, csbk_burst, data_header_burst, emb_word,
    embedded_lc, full_lc_burst, mbc_continuation_burst, mbc_header_burst, number_to_bits,
    pi_header_burst, rate1_burst, rate12_burst, rate34_burst, set_mbc_crc, short_lc_fragments,
    usbd_burst, voice_payload,
};
use crate::rng::Rng;

pub const DMR_BAUD: f64 = 4800.0;
/// Deviation of the outer levels (the inner ones are at a third).
pub const DMR_DEVIATION_HZ: f64 = 1944.0;
/// Roll-off of the root-raised-cosine filter.
pub const DMR_ROLLOFF: f64 = 0.2;
/// Symbols of one slot (30 ms): CACH (or guard) plus burst.
pub const DMR_SLOT_SYMBOLS: usize = 144;
const BURST_SYMBOLS: usize = 132;
const CACH_SYMBOLS: usize = 12;
/// Guard symbols, with the carrier on and no modulation, before and after the burst of a
/// terminal: 1.25 ms.
const GUARD_SYMBOLS: usize = 6;
/// Carrier attack and release of a terminal, in seconds.
const RAMP_S: f64 = 0.001;
/// Filter symbols on each side.
const SPAN: usize = 4;
/// Filter table points per symbol.
const TABLE_STEPS: usize = 64;

/// Data syncs, 48 bits (the voice ones are the same with the symbols inverted).
const BS_DATA: u64 = 0xDFF5_7D75_DF5D;
const MS_DATA: u64 = 0xD5D7_F77F_D757;
const DM1_DATA: u64 = 0xF7FD_D5DD_FD55;
const DM2_DATA: u64 = 0xD755_7F5F_F7F5;

/// Names of the slot type data types, in value order (table 6.1).
pub const DMR_DATA_TYPES: [&str; 12] = [
    "pi", "vlc", "tlc", "csbk", "mbch", "mbcc", "data", "r12", "r34", "idle", "r1", "usbd",
];

/// A burst, as a decoder should read it: those with sync (data and voice A) and the B-F voice
/// bursts, recognisable from their EMB.
#[derive(Debug, Clone, PartialEq)]
pub struct DmrBurstTruth {
    /// End of the last symbol of the sync (or of the burst centre, for B-F), in seconds from
    /// the start of the file.
    pub sync_end_s: f64,
    /// `bs`, `ms`, `dm1` or `dm2`.
    pub station: String,
    /// Slot (1 or 2).
    pub slot: u8,
    pub voice: bool,
    /// Position in the voice superframe (0 = A, with the sync).
    pub voice_index: u8,
    pub color_code: u8,
    /// Data type (data bursts only).
    pub data_type: u8,
    /// LC bytes (voice header and terminator) or CSBK bytes (10 bytes).
    pub content: Option<Vec<u8>>,
    /// LC carried by the E burst (voice burst 4).
    pub embedded_lc: Option<[u8; 9]>,
    /// Voice bursts only: the three AMBE+2 49-bit payloads carried by the burst.
    pub voice_payload: Option<[[u8; 49]; 3]>,
}

impl DmrBurstTruth {
    /// The burst has the sync.
    pub fn synced(&self) -> bool {
        !self.voice || self.voice_index == 0
    }
}

/// A voice call as the decoder should report it.
#[derive(Debug, Clone, PartialEq)]
pub struct DmrCallTruth {
    /// Slot (1 or 2); for a terminal talking to a repeater, 1.
    pub slot: u8,
    pub color_code: u8,
    pub dst: u32,
    pub src: u32,
    pub private: bool,
    pub emergency: bool,
    pub encrypted: bool,
    /// Voice bursts (A-F included).
    pub voice_bursts: u32,
    pub header: bool,
    pub terminator: bool,
    /// Start and end in seconds from the start of the file (end of the last sync or centre of
    /// the first and last burst).
    pub start_s: f64,
    pub end_s: f64,
}

/// A transmission: symbol levels (−3, −1, 1, 3; 0 = carrier with no modulation;
/// `None` = carrier off), bursts and calls, with the times in symbols.
#[derive(Debug, Clone, PartialEq)]
pub struct DmrTx {
    pub levels: Vec<Option<i8>>,
    /// Bursts; `sync_end_s` is in symbols from the start of the signal.
    pub bursts: Vec<DmrBurstTruth>,
    /// Calls; `start_s` and `end_s` are in symbols.
    pub calls: Vec<DmrCallTruth>,
}

/// Parameters of the contents of a transmission.
#[derive(Debug, Clone, PartialEq)]
pub struct DmrOptions {
    /// Destination (talkgroup or unit) and source of the calls, unless a different parameter
    /// is given in the burst.
    pub dst: u32,
    pub src: u32,
    /// Call between two units, instead of a group call.
    pub private: bool,
    /// Repeater Short LC: SLCO and 24 data bits, transmitted as fragments in the CACHs.
    pub short_lc: Option<(u8, u32)>,
    /// Offset of the synthetic voice frame sequence, so two transmissions can carry
    /// different audio.
    pub voice_seed: u64,
}

impl Default for DmrOptions {
    fn default() -> Self {
        DmrOptions {
            dst: 100,
            src: 22,
            private: false,
            short_lc: None,
            voice_seed: 0,
        }
    }
}

fn data_sync(station: &str) -> u64 {
    match station {
        "bs" => BS_DATA,
        "ms" => MS_DATA,
        "dm1" => DM1_DATA,
        _ => DM2_DATA,
    }
}

/// Level of a dibit: 01 = +3, 00 = +1, 10 = −1, 11 = −3.
fn level(dibit: u64) -> i8 {
    let magnitude = if dibit & 1 == 1 { 3 } else { 1 };
    if dibit & 2 == 0 {
        magnitude
    } else {
        -magnitude
    }
}

/// Golay (20,8) of the slot type: 8 information bits and 12 parity bits (TS 102 361-1,
/// B.3.1). Bit 19 is the first transmitted.
pub fn dmr_slot_type(color_code: u8, data_type: u8) -> u32 {
    const ROWS: [u32; 8] = [0x3DA, 0xD99, 0x6CD, 0x367, 0xDC6, 0xA97, 0x93E, 0x8EB];
    let info = u32::from(color_code & 15) << 4 | u32::from(data_type & 15);
    let parity = (0..8)
        .filter(|i| info >> (7 - i) & 1 == 1)
        .fold(0, |p, i| p ^ ROWS[i]);
    info << 12 | parity
}

/// TACT of the CACH (TS 102 361-1, 9.3.6 and B.3.5): AT, TC (slot of the burst that follows),
/// LCSS and three Hamming (7,4) bits.
pub fn dmr_tact(busy: bool, slot2: bool, lcss: u8) -> u8 {
    let d = [busy, slot2, lcss & 2 != 0, lcss & 1 != 0];
    let p0 = d[0] ^ d[1] ^ d[2];
    let p1 = d[1] ^ d[2] ^ d[3];
    let p2 = d[0] ^ d[1] ^ d[3];
    [d[0], d[1], d[2], d[3], p0, p1, p2]
        .iter()
        .fold(0, |acc, b| acc << 1 | u8::from(*b))
}

/// Position of the 24 bits of a CACH, in over-the-air order: where bit `k` of the word
/// "TACT plus Short LC" goes (the first 7 are the TACT).
const CACH_INTERLEAVE: [usize; 24] = [
    0, 7, 8, 9, 1, 10, 11, 12, 2, 13, 14, 15, 3, 16, 4, 17, 18, 19, 5, 20, 21, 22, 6, 23,
];

/// The 12 dibits of a CACH from TACT (7 bits) and 17 Short LC bits.
fn cach_dibits(tact: u8, payload: &[u8; 17]) -> Vec<u64> {
    let mut word = [0u8; 24];
    for (i, w) in word.iter_mut().enumerate().take(7) {
        *w = tact >> (6 - i) & 1;
    }
    word[7..].copy_from_slice(payload);
    let mut air = [0u8; 24];
    for (k, a) in air.iter_mut().enumerate() {
        *a = word[CACH_INTERLEAVE[k]];
    }
    (0..12)
        .map(|i| u64::from(air[2 * i]) << 1 | u64::from(air[2 * i + 1]))
        .collect()
}

/// A burst to transmit.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    Data(u8),
    /// Voice burst `0..6` of a superframe (A, with the sync, is 0).
    Voice(u8),
}

/// A burst with its parameters.
#[derive(Debug, Clone)]
struct Item {
    kind: Kind,
    dst: u32,
    src: u32,
    private: bool,
    emergency: bool,
    encrypted: bool,
    /// CSBK bytes, for `csbk`.
    csbk: Option<[u8; 10]>,
    /// Pre-encoded information bits for data bursts.
    data_bits: Option<[u8; 196]>,
    /// Content bytes of a data burst, as the decoder should report them.
    content: Option<Vec<u8>>,
}

impl Item {
    /// The 9 LC bytes.
    fn lc(&self) -> [u8; 9] {
        let d = self.dst.to_be_bytes();
        let s = self.src.to_be_bytes();
        let options = u8::from(self.emergency) << 7 | u8::from(self.encrypted) << 6;
        [
            if self.private { 3 } else { 0 },
            0,
            options,
            d[1],
            d[2],
            d[3],
            s[1],
            s[2],
            s[3],
        ]
    }
}

fn parse_number(text: &str, what: &str) -> Result<u32, String> {
    text.trim()
        .parse::<u32>()
        .ok()
        .filter(|v| *v < 1 << 24)
        .ok_or_else(|| format!("{what} is invalid: {text} (from 0 to 16777215)"))
}

fn hex_bytes(text: &str) -> Result<Vec<u8>, String> {
    let t = text.trim().strip_prefix("hex:").unwrap_or(text.trim());
    if !t.len().is_multiple_of(2) {
        return Err(format!("hex payload has an odd number of digits: {t}"));
    }
    (0..t.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&t[i..i + 2], 16).map_err(|_| format!("invalid hex: {t}")))
        .collect()
}

fn bits_to_bytes_sim(bits: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; bits.len().div_ceil(8)];
    for (i, b) in bits.iter().enumerate() {
        if *b & 1 == 1 {
            out[i / 8] |= 0x80 >> (i % 8);
        }
    }
    out
}

fn payload_token(token: &str) -> Result<Vec<u8>, String> {
    match token.strip_prefix("hex:") {
        Some(hex) => hex_bytes(hex),
        None => Ok(token.as_bytes().to_vec()),
    }
}

fn pack_iso7(text: &str) -> Vec<u8> {
    let mut bits = Vec::new();
    for ch in text.chars() {
        bits.extend(number_to_bits(u64::from(ch as u32 & 0x7F), 7));
    }
    while bits.len() % 8 != 0 {
        bits.push(0);
    }
    bits_to_bytes_sim(&bits)
}

fn default_lrrp() -> Vec<u8> {
    let mut v = b"LRRP".to_vec();
    v.extend(450_000_000i32.to_le_bytes());
    v.extend(90_000_000i32.to_le_bytes());
    v.extend(500i16.to_le_bytes());
    v.extend(1800i16.to_le_bytes());
    v.extend(120i16.to_le_bytes());
    v
}

fn default_nmea() -> Vec<u8> {
    let head = "GPRMC,123519,A,4807.038,N,01131.000,E";
    let checksum = head.bytes().fold(0u8, |a, b| a ^ b);
    format!("${head}*{checksum:02X}").into_bytes()
}

#[allow(clippy::too_many_arguments)]
fn header_bytes(
    format: u8,
    group: bool,
    a: bool,
    sap: u8,
    poc: u8,
    dst: u32,
    src: u32,
    fmf: bool,
    blocks: u8,
    byte9: u8,
) -> [u8; 10] {
    let mut b = [0u8; 10];
    b[0] = u8::from(group) << 7 | u8::from(a) << 6 | ((poc >> 4) & 1) << 4 | format & 0x0F;
    b[1] = (sap & 0x0F) << 4 | poc & 0x0F;
    b[2..5].copy_from_slice(&dst.to_be_bytes()[1..]);
    b[5..8].copy_from_slice(&src.to_be_bytes()[1..]);
    b[8] = u8::from(fmf) << 7 | blocks & 0x7F;
    b[9] = byte9;
    b
}

fn data_item(kind: u8, dst: u32, src: u32, bits: [u8; 196], content: Vec<u8>) -> Item {
    Item {
        kind: Kind::Data(kind),
        dst,
        src,
        private: false,
        emergency: false,
        encrypted: false,
        csbk: None,
        data_bits: Some(bits),
        content: Some(content),
    }
}

/// Encodes a UDT header plus its Rate 1/2 blocks (`data=udt,<format>,<payload>[,...]`).
fn udt_items(params: &str, options: &DmrOptions) -> Result<Vec<Item>, String> {
    let parts: Vec<&str> = params.split(',').collect();
    let fmt_name = parts
        .get(1)
        .copied()
        .unwrap_or("iso8")
        .trim()
        .to_ascii_lowercase();
    let payload_arg = parts.get(2).copied().unwrap_or("");
    let (udt_format, payload) = match fmt_name.as_str() {
        "iso8" => (4u8, payload_token(payload_arg)?),
        "iso7" => (3u8, pack_iso7(payload_arg)),
        "utf16be" => (
            7u8,
            payload_arg
                .encode_utf16()
                .flat_map(u16::to_be_bytes)
                .collect(),
        ),
        "nmea" => (
            5u8,
            if payload_arg.is_empty() {
                default_nmea()
            } else {
                payload_token(payload_arg)?
            },
        ),
        "lrrp" => (
            0u8,
            if payload_arg.is_empty() {
                default_lrrp()
            } else {
                payload_token(payload_arg)?
            },
        ),
        "binary" => (0u8, payload_token(payload_arg)?),
        other => return Err(format!("unknown UDT format: {other}")),
    };
    let mut dst = options.dst;
    let mut src = options.src;
    let mut protect = false;
    let mut numeric = 0;
    for part in parts.iter().skip(3) {
        let p = part.trim();
        match p.to_ascii_lowercase().as_str() {
            "x" => protect = true,
            "p" => {}
            _ if !p.is_empty() => {
                let v = parse_number(p, "destination")?;
                if numeric == 0 {
                    dst = v;
                } else {
                    src = v;
                }
                numeric += 1;
            }
            _ => {}
        }
    }
    if payload.len() + 2 > 4 * 12 {
        return Err("UDT payload is longer than 46 octets".into());
    }
    let nblocks = ((payload.len() + 2).div_ceil(12)).max(1);
    let mut blocks = vec![vec![0xFFu8; 12]; nblocks];
    for (i, &b) in payload.iter().enumerate() {
        blocks[i / 12][i % 12] = b;
    }
    set_mbc_crc(&mut blocks);
    let channel_data = nblocks * 12 - 2;
    if payload.len() > channel_data {
        return Err("UDT payload does not fit the blocks".into());
    }
    let pad_nibbles = (2 * (channel_data - payload.len())) as u8;
    let mut header = header_bytes(0, true, false, 0, 0, dst, src, false, 0, 0);
    header[0] = 0x80; // group, no response, no emergency/option, format UDT
    header[1] = udt_format & 0x0F;
    header[8] = pad_nibbles << 3 | ((nblocks - 1) as u8 & 3);
    header[9] = u8::from(protect) << 6 | 0x1A;
    let mut out = vec![data_item(
        6,
        dst,
        src,
        data_header_burst(&header),
        header.to_vec(),
    )];
    for block in blocks {
        let mut raw = [0u8; 12];
        raw.copy_from_slice(&block);
        out.push(data_item(7, dst, src, rate12_burst(&raw), raw.to_vec()));
    }
    Ok(out)
}

fn data_rate(name: &str) -> Result<(u8, usize, usize, u16), String> {
    match name.trim().to_ascii_lowercase().as_str() {
        "r12" | "rate12" => Ok((7, 12, 10, 0x0F0)),
        "r34" | "rate34" => Ok((8, 18, 16, 0x1FF)),
        "r1" | "rate1" => Ok((10, 24, 22, 0x10F)),
        other => Err(format!("unknown data rate: {other} (r12, r34, r1)")),
    }
}

fn coded_items(params: &str, options: &DmrOptions) -> Result<Vec<Item>, String> {
    let parts: Vec<&str> = params.split(',').collect();
    let mode = parts.first().copied().unwrap_or("").to_ascii_lowercase();
    let rate_name = parts.get(1).copied().unwrap_or("");
    let payload_arg = parts.get(2).copied().unwrap_or("");
    let (kind, block_octets, confirmed_octets, mask) = data_rate(rate_name)?;
    let payload = if payload_arg.is_empty() {
        Vec::new()
    } else {
        payload_token(payload_arg)?
    };
    let mut dst = options.dst;
    let mut src = options.src;
    let mut numeric = 0;
    for part in parts.iter().skip(3) {
        let p = part.trim();
        let lower = p.to_ascii_lowercase();
        if p.is_empty() || lower == "x" || lower == "p" {
            continue;
        }
        let v = parse_number(p, "destination")?;
        if numeric == 0 {
            dst = v;
        } else {
            src = v;
        }
        numeric += 1;
    }
    let confirmed = mode.eq_ignore_ascii_case("confirmed");
    let cap = if confirmed {
        confirmed_octets
    } else {
        block_octets
    };
    let nblocks = ((payload.len() + 4).div_ceil(cap)).max(1);
    let pad = nblocks * cap - 4 - payload.len();
    if pad > 31 {
        return Err("too many pad octets for the header".into());
    }
    let mut stream = payload.clone();
    stream.resize(stream.len() + pad, 0);
    let crc = crc32_etsi(&stream);
    stream.extend(crc.to_le_bytes());
    let header = if confirmed {
        header_bytes(
            3,
            true,
            false,
            0,
            pad as u8,
            dst,
            src,
            true,
            nblocks as u8,
            0,
        )
    } else {
        header_bytes(
            2,
            true,
            false,
            0,
            pad as u8,
            dst,
            src,
            true,
            nblocks as u8,
            0,
        )
    };
    let mut out = vec![data_item(
        6,
        dst,
        src,
        data_header_burst(&header),
        header.to_vec(),
    )];
    for (i, chunk) in stream.chunks(cap).enumerate() {
        let mut raw_vec = if confirmed {
            confirmed_block(i as u8, chunk, mask)
        } else {
            chunk.to_vec()
        };
        raw_vec.resize(block_octets, 0);
        let raw: [u8; 24] = {
            let mut a = [0u8; 24];
            a[..block_octets].copy_from_slice(&raw_vec);
            a
        };
        let bits = match kind {
            7 => rate12_burst(raw[..12].try_into().expect("12")),
            8 => rate34_burst(raw[..18].try_into().expect("18")),
            _ => rate1_burst(&raw),
        };
        out.push(data_item(
            kind,
            dst,
            src,
            bits,
            raw_vec[..block_octets].to_vec(),
        ));
    }
    Ok(out)
}

/// CSBK bytes from `type[,parameters...]`.
fn csbk_bytes(spec: &str, options: &DmrOptions) -> Result<[u8; 10], String> {
    let parts: Vec<&str> = spec.split(',').collect();
    let dst = parts
        .get(1)
        .map_or(Ok(options.dst), |t| parse_number(t, "destination"))?;
    let src = parts
        .get(2)
        .map_or(Ok(options.src), |t| parse_number(t, "source"))?;
    let ids = |data: &mut [u8; 8], at: usize| {
        data[at..at + 3].copy_from_slice(&dst.to_be_bytes()[1..]);
        data[at + 3..at + 6].copy_from_slice(&src.to_be_bytes()[1..]);
    };
    let mut data = [0u8; 8];
    let (opcode, fid) = match parts[0] {
        // Group Pre_CSBK, with the blocks that follow.
        "pre" => {
            data[0] = 0x40;
            data[1] = 2;
            ids(&mut data, 2);
            (0x3D, 0)
        }
        "uuv" => {
            ids(&mut data, 2);
            (0x04, 0)
        }
        "ans" => {
            ids(&mut data, 2);
            (0x05, 0)
        }
        // Connect Plus: voice channel grant (source, destination, LCN, TS).
        "con03" => {
            data[0..3].copy_from_slice(&src.to_be_bytes()[1..]);
            data[3..6].copy_from_slice(&dst.to_be_bytes()[1..]);
            let lcn = parts.get(3).map_or(Ok(1), |t| parse_number(t, "LCN"))?;
            data[6] = (lcn as u8 & 15) << 4;
            data[7] = 2;
            (0x03, 0x06)
        }
        // Connect Plus: adjacent sites.
        "con01" => {
            data[..5].copy_from_slice(&[1, 2, 3, 0, 0]);
            (0x01, 0x06)
        }
        // Tier III: group voice grant (dst, src, channel, timeslot).
        "tvg" => {
            let channel = parts.get(3).map_or(Ok(1), |t| parse_number(t, "channel"))?;
            let ts = parts
                .get(4)
                .map_or(Ok(1), |t| parse_number(t, "timeslot"))?;
            data[0] = (channel >> 4) as u8;
            data[1] = ((channel & 0xF) as u8) << 4 | if ts == 2 { 0x08 } else { 0 };
            ids(&mut data, 2);
            (0x31, 0)
        }
        // Tier III: group data grant.
        "tdg" => {
            let channel = parts.get(3).map_or(Ok(1), |t| parse_number(t, "channel"))?;
            let ts = parts
                .get(4)
                .map_or(Ok(1), |t| parse_number(t, "timeslot"))?;
            data[0] = (channel >> 4) as u8;
            data[1] = ((channel & 0xF) as u8) << 4 | if ts == 2 { 0x08 } else { 0 };
            ids(&mut data, 2);
            (0x34, 0)
        }
        other => {
            return Err(format!(
                "unknown CSBK: {other} (pre, uuv, ans, con01, con03, tvg, tdg)"
            ));
        }
    };
    let mut bytes = [0u8; 10];
    bytes[0] = 0x80 | opcode;
    bytes[1] = fid;
    bytes[2..].copy_from_slice(&data);
    Ok(bytes)
}

fn expand(tokens: &[String], options: &DmrOptions) -> Result<Vec<Item>, String> {
    let mut out = Vec::new();
    for t in tokens {
        let (raw_name, params) = t.split_once('=').map_or((t.as_str(), ""), |(n, p)| (n, p));
        let name = raw_name.to_ascii_lowercase();
        let mut item = Item {
            kind: Kind::Data(0),
            dst: options.dst,
            src: options.src,
            private: options.private,
            emergency: false,
            encrypted: false,
            csbk: None,
            data_bits: None,
            content: None,
        };
        if name == "csbk" {
            item.kind = Kind::Data(3);
            let spec = if params.is_empty() { "pre" } else { params };
            item.csbk = Some(csbk_bytes(spec, options)?);
            out.push(item);
            continue;
        }
        if name == "data" {
            let first = params.split(',').next().unwrap_or("");
            let items = match first {
                "udt" => udt_items(params, options)?,
                "confirmed" | "unconfirmed" => coded_items(params, options)?,
                _ => Vec::new(),
            };
            if !items.is_empty() {
                out.extend(items);
                continue;
            }
        }
        if name == "pi" {
            let mut data = [0u8; 10];
            data[0] = 1;
            data[2] = 2;
            data[3..7].copy_from_slice(&0x1234_5678u32.to_be_bytes());
            data[7..10].copy_from_slice(&item.dst.to_be_bytes()[1..]);
            let bits = pi_header_burst(&data);
            out.push(data_item(0, item.dst, item.src, bits, data.to_vec()));
            continue;
        }
        if name == "usbd" {
            let (service, payload) = if params.is_empty() || params == "loc" {
                let mut payload = [0u8; 10];
                payload[0..4].copy_from_slice(&450_000_000i32.to_le_bytes());
                payload[4..8].copy_from_slice(&90_000_000i32.to_le_bytes());
                (0u8, payload)
            } else {
                let p: Vec<&str> = params.split(',').collect();
                let service = parse_number(p.first().copied().unwrap_or("0"), "service")? as u8;
                let bytes = hex_bytes(p.get(1).copied().unwrap_or(""))?;
                let mut payload = [0u8; 10];
                let n = bytes.len().min(10);
                payload[..n].copy_from_slice(&bytes[..n]);
                if p.len() > 2 {
                    // Optional dst for the LIP service.
                    let d = parse_number(p[2], "destination")?;
                    item.dst = d;
                }
                (service, payload)
            };
            let mut bits = number_to_bits(u64::from(service & 0x0F), 4);
            bits.extend(bytes_to_bits(&payload).into_iter().take(76));
            let raw = bits_to_bytes_sim(&bits);
            let mut data = [0u8; 10];
            data.copy_from_slice(&raw[..10]);
            let burst = usbd_burst(&data);
            out.push(data_item(11, item.dst, item.src, burst, data.to_vec()));
            continue;
        }
        if name == "mbch" {
            let mut bytes = csbk_bytes(if params.is_empty() { "pre" } else { params }, options)?;
            bytes[0] &= 0x3F; // not the last block: a continuation follows
            let bits = mbc_header_burst(&bytes);
            out.push(data_item(4, item.dst, item.src, bits, bytes.to_vec()));
            continue;
        }
        if name == "mbcc" {
            let mut data = [0u8; 12];
            data[0] = (1 << 7) | 0x40; // last block, deterministic payload bit
            data[1..10].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8, 9]);
            data[10..12].copy_from_slice(&[0, 0]);
            // The last-block flag is not part of the CRC input.
            let mut crc_in = data;
            crc_in[0] &= 0x7F;
            let crc = crate::dmr_codes::crc_ccitt(&bytes_to_bits(&crc_in[..10]));
            data[10] = (crc >> 8) as u8;
            data[11] = crc as u8;
            let bits = mbc_continuation_burst(&data);
            out.push(data_item(5, item.dst, item.src, bits, data.to_vec()));
            continue;
        }
        if name == "r12" || name == "r34" || name == "r1" {
            let block_octets = match name.as_str() {
                "r12" => 12,
                "r34" => 18,
                _ => 24,
            };
            let (kind, mask) = match name.as_str() {
                "r12" => (7u8, 0x0F0u16),
                "r34" => (8, 0x1FF),
                _ => (10, 0x10F),
            };
            let mut raw = vec![0u8; block_octets];
            if params.is_empty() {
                for (i, b) in raw.iter_mut().enumerate() {
                    *b = i as u8 + 1;
                }
            } else if let Some(rest) = params.strip_prefix("c,") {
                let mut it = rest.splitn(2, ',');
                let dbsn = it
                    .next()
                    .and_then(|s| s.parse::<u8>().ok())
                    .ok_or_else(|| "confirmed block needs a DBSN".to_string())?;
                let user = payload_token(it.next().unwrap_or(""))?;
                let mut v = confirmed_block(dbsn, &user, mask);
                if v.len() > block_octets {
                    return Err("confirmed block user data is too long".into());
                }
                v.resize(block_octets, 0);
                raw = v;
            } else if let Some(hex) = params.strip_prefix("hex:") {
                let mut v = hex_bytes(hex)?;
                if v.len() > block_octets {
                    return Err("block payload is too long".into());
                }
                v.resize(block_octets, 0);
                raw = v;
            } else if let Some(rest) = params.strip_prefix("c") {
                // `r12=c<dbsn>,<hex>` shorthand.
                let mut it = rest.splitn(2, ',');
                let dbsn = it
                    .next()
                    .and_then(|s| s.parse::<u8>().ok())
                    .ok_or_else(|| "confirmed block needs a DBSN".to_string())?;
                let user = payload_token(it.next().unwrap_or(""))?;
                let mut v = confirmed_block(dbsn, &user, mask);
                if v.len() > block_octets {
                    return Err("confirmed block user data is too long".into());
                }
                v.resize(block_octets, 0);
                raw = v;
            } else {
                let mut v = hex_bytes(params)?;
                if v.len() > block_octets {
                    return Err("block payload is too long".into());
                }
                v.resize(block_octets, 0);
                raw = v;
            }
            let bits = match name.as_str() {
                "r12" => rate12_burst(raw[..12].try_into().expect("12")),
                "r34" => rate34_burst(raw[..18].try_into().expect("18")),
                _ => rate1_burst(&raw[..24].try_into().expect("24")),
            };
            out.push(data_item(kind, item.dst, item.src, bits, raw));
            continue;
        }
        // `=destination,source[,p][,e][,x]`: private, emergency, encrypted.
        if !params.is_empty() {
            let mut it = params.split(',');
            item.dst = parse_number(it.next().unwrap_or(""), "destination")?;
            if let Some(s) = it.next() {
                item.src = parse_number(s, "source")?;
            }
            for flag in it {
                match flag.trim() {
                    "p" => item.private = true,
                    "e" => item.emergency = true,
                    "x" => item.encrypted = true,
                    other => return Err(format!("unknown option: {other} (p, e, x)")),
                }
            }
        }
        if name == "voice" || name == "voce" {
            for n in 0..6 {
                out.push(Item {
                    kind: Kind::Voice(n),
                    ..item.clone()
                });
            }
        } else if let Some(i) = DMR_DATA_TYPES.iter().position(|d| *d == name) {
            item.kind = Kind::Data(i as u8);
            out.push(item);
        } else {
            return Err(format!(
                "unknown burst: {name} (voice or one of {})",
                DMR_DATA_TYPES.join(", ")
            ));
        }
    }
    Ok(out)
}

/// Checks the parameters of a transmission without building it.
pub fn dmr_validate(
    station: &str,
    color_code: u8,
    slot1: &[String],
    slot2: &[String],
    options: &DmrOptions,
) -> Result<(), String> {
    if !matches!(station, "bs" | "ms" | "dm1" | "dm2") {
        return Err(format!("unknown station: {station} (bs, ms, dm1 or dm2)"));
    }
    if color_code > 15 {
        return Err("color_code must be from 0 to 15".into());
    }
    let (a, b) = (expand(slot1, options)?, expand(slot2, options)?);
    if a.is_empty() && b.is_empty() {
        return Err("at least one burst is needed".into());
    }
    if station != "bs" && !b.is_empty() {
        return Err("only the repeater (bs) transmits on two slots: use slot1".into());
    }
    if options.dst >= 1 << 24 || options.src >= 1 << 24 {
        return Err("dst and src are 24 bits".into());
    }
    Ok(())
}

/// Deterministic synthetic AMBE+2 payloads for a voice burst (`seq` is a per-transmission
/// counter incremented on every voice burst), so tests know the expected 49 bits of each frame.
fn synthetic_voice_frames(seq: u64) -> [[u8; 49]; 3] {
    let mut rng = Rng::new(0x12345679 ^ seq.wrapping_mul(0x9e37_79b9_7f4a_7c15));
    let mut frames = [[0u8; 49]; 3];
    for frame in &mut frames {
        for bit in frame {
            *bit = ((rng.next_u64() >> 63) & 1) as u8;
        }
    }
    frames
}

/// Symbols of a burst: information (real data where present, the rest random), slot type or
/// voice, sync or EMB with the embedded LC fragment, and so on.
fn burst_levels(
    station: &str,
    color_code: u8,
    item: &Item,
    voice_seq: u64,
    rng: &mut Rng,
) -> Vec<i8> {
    let mut dibits: Vec<u64> = Vec::with_capacity(BURST_SYMBOLS);
    let random = |n: usize, dibits: &mut Vec<u64>, rng: &mut Rng| {
        for _ in 0..n {
            dibits.push(rng.next_u64() >> 62);
        }
    };
    let sync = data_sync(station);
    match item.kind {
        Kind::Data(dt) => {
            let info: Option<[u8; 196]> = match dt {
                1 => Some(full_lc_burst(&item.lc(), [0x96, 0x96, 0x96])),
                2 => Some(full_lc_burst(&item.lc(), [0x99, 0x99, 0x99])),
                3 => item.csbk.as_ref().map(csbk_burst),
                _ => item.data_bits,
            };
            let info_dibits = |range: std::ops::Range<usize>, dibits: &mut Vec<u64>| {
                for i in range {
                    let info = info.as_ref().expect("there");
                    dibits.push(u64::from(info[2 * i]) << 1 | u64::from(info[2 * i + 1]));
                }
            };
            let st = u64::from(dmr_slot_type(color_code, dt));
            if info.is_some() {
                info_dibits(0..49, &mut dibits);
            } else {
                random(49, &mut dibits, rng);
            }
            dibits.extend((0..5).map(|k| st >> (18 - 2 * k) & 3));
            dibits.extend((0..24).map(|k| sync >> (46 - 2 * k) & 3));
            dibits.extend((5..10).map(|k| st >> (18 - 2 * k) & 3));
            if info.is_some() {
                info_dibits(49..98, &mut dibits);
            } else {
                random(49, &mut dibits, rng);
            }
        }
        Kind::Voice(n) => {
            let payload = voice_payload(&synthetic_voice_frames(voice_seq));
            dibits.extend(payload[..54].iter().map(|&d| u64::from(d)));
            if n == 0 {
                // The voice sync is the data one with the symbols inverted.
                let voice = sync ^ 0xAAAA_AAAA_AAAA;
                dibits.extend((0..24).map(|k| voice >> (46 - 2 * k) & 3));
            } else {
                // EMB (8 bits), embedded LC fragment (32 bits), EMB (8 bits).
                let lcss = [0, 1, 3, 3, 2, 0][usize::from(n)];
                let emb = emb_word(color_code, item.encrypted, lcss);
                let fragment: Vec<u8> = if (1..=4).contains(&n) {
                    embedded_lc(&item.lc())[usize::from(n) - 1].to_vec()
                } else {
                    (0..32).map(|_| (rng.next_u64() >> 63) as u8).collect()
                };
                let mut bits: Vec<u8> = number_to_bits(u64::from(emb >> 8), 8);
                bits.extend(fragment);
                bits.extend(number_to_bits(u64::from(emb & 0xFF), 8));
                dibits.extend(
                    bits.chunks(2)
                        .map(|c| u64::from(c[0]) << 1 | u64::from(c[1])),
                );
            }
            dibits.extend(payload[54..].iter().map(|&d| u64::from(d)));
        }
    }
    dibits.into_iter().map(level).collect()
}

fn truth(
    station: &str,
    slot: u8,
    color_code: u8,
    item: &Item,
    voice_seq: u64,
    end: usize,
) -> DmrBurstTruth {
    let (voice, data_type, voice_index) = match item.kind {
        Kind::Data(dt) => (false, dt, 0),
        Kind::Voice(n) => (true, 0, n),
    };
    let content = match item.kind {
        Kind::Data(1 | 2) => Some(item.lc().to_vec()),
        Kind::Data(3) => item.csbk.map(|c| c.to_vec()),
        Kind::Data(_) => item.content.clone(),
        Kind::Voice(_) => None,
    };
    DmrBurstTruth {
        sync_end_s: end as f64,
        station: station.to_string(),
        slot,
        voice,
        voice_index,
        color_code,
        data_type,
        content,
        embedded_lc: (item.kind == Kind::Voice(4)).then(|| item.lc()),
        voice_payload: matches!(item.kind, Kind::Voice(_))
            .then(|| synthetic_voice_frames(voice_seq)),
    }
}

/// Assembles the calls of a slot as the bursts go by: a voice header opens a call (and closes
/// an open one), voice opens one without a header, the terminator, a CSBK or an `idle` burst
/// close it.
#[derive(Default)]
struct CallBuilder {
    open: Option<DmrCallTruth>,
    done: Vec<DmrCallTruth>,
}

impl CallBuilder {
    fn burst(&mut self, slot: u8, color_code: u8, item: &Item, at: usize) {
        let at = at as f64;
        let new = |item: &Item| DmrCallTruth {
            slot,
            color_code,
            dst: item.dst,
            src: item.src,
            private: item.private,
            emergency: item.emergency,
            encrypted: item.encrypted,
            voice_bursts: 0,
            header: false,
            terminator: false,
            start_s: at,
            end_s: at,
        };
        match item.kind {
            // The same header repeated is the same call.
            Kind::Data(1)
                if self.open.as_ref().is_some_and(|c| {
                    (c.dst, c.src, c.private) == (item.dst, item.src, item.private)
                }) => {}
            Kind::Data(1) => {
                self.done.extend(self.open.take());
                let mut c = new(item);
                c.header = true;
                self.open = Some(c);
            }
            Kind::Voice(_) => {
                let c = self.open.get_or_insert_with(|| new(item));
                c.voice_bursts += 1;
                c.end_s = at;
            }
            Kind::Data(2) => {
                let mut c = self.open.take().unwrap_or_else(|| new(item));
                c.terminator = true;
                c.end_s = at;
                self.done.push(c);
            }
            Kind::Data(3 | 9) => self.done.extend(self.open.take()),
            Kind::Data(_) => {}
        }
    }

    fn finish(mut self) -> Vec<DmrCallTruth> {
        self.done.extend(self.open.take());
        self.done
    }
}

/// Builds a transmission. The repeater (`bs`) transmits the two slots alternately without
/// pauses, with the CACH in front of every burst (and the Short LC in fragments) and `idle`
/// bursts where a slot has finished; a terminal (`ms`, `dm1`, `dm2`) transmits only `slot1`,
/// one burst every 60 ms, with the carrier off in the other slot (for `dm2` the burst is in
/// the second slot).
pub fn dmr_transmission(
    station: &str,
    color_code: u8,
    slot1: &[String],
    slot2: &[String],
    options: &DmrOptions,
) -> Result<DmrTx, String> {
    dmr_validate(station, color_code, slot1, slot2, options)?;
    let mut rng = Rng::new(0xD312 ^ u64::from(color_code) << 8);
    let mut levels: Vec<Option<i8>> = Vec::new();
    let mut bursts = Vec::new();
    let mut builders = [CallBuilder::default(), CallBuilder::default()];
    let mut voice_seq = 0u64;
    let voice_seed = options.voice_seed;
    let next_voice_seq = |voice_seq: &mut u64, item: &Item| -> u64 {
        if matches!(item.kind, Kind::Voice(_)) {
            let seq = *voice_seq;
            *voice_seq += 1;
            voice_seed.wrapping_add(seq)
        } else {
            0
        }
    };
    // Symbols from the start of the slot to the end of the sync.
    let to_sync_end = |slot_start: usize, lead: usize| slot_start + lead + 54 + 24;
    if station == "bs" {
        let (mut a, mut b) = (expand(slot1, options)?, expand(slot2, options)?);
        let n = a.len().max(b.len());
        let idle = Item {
            kind: Kind::Data(9),
            dst: options.dst,
            src: options.src,
            private: false,
            emergency: false,
            encrypted: false,
            csbk: None,
            data_bits: None,
            content: None,
        };
        a.resize(n, idle.clone());
        b.resize(n, idle);
        let fragments = options
            .short_lc
            .map(|(slco, data)| short_lc_fragments(slco, data));
        for i in 0..2 * n {
            let (item, slot) = if i % 2 == 0 {
                (&a[i / 2], 1)
            } else {
                (&b[i / 2], 2)
            };
            let start = levels.len();
            // One Short LC fragment per CACH, in sequence.
            let (lcss, payload) = match &fragments {
                Some(f) => ([1u8, 3, 3, 2][i % 4], f[i % 4]),
                None => {
                    let mut p = [0u8; 17];
                    p.iter_mut().for_each(|b| *b = (rng.next_u64() >> 63) as u8);
                    (0, p)
                }
            };
            let tact = dmr_tact(true, slot == 2, lcss);
            levels.extend(
                cach_dibits(tact, &payload)
                    .into_iter()
                    .map(|d| Some(level(d))),
            );
            let seq = next_voice_seq(&mut voice_seq, item);
            levels.extend(
                burst_levels(station, color_code, item, seq, &mut rng)
                    .into_iter()
                    .map(Some),
            );
            let end = to_sync_end(start, CACH_SYMBOLS);
            bursts.push(truth(station, slot, color_code, item, seq, end));
            builders[usize::from(slot - 1)].burst(slot, color_code, item, end);
        }
    } else {
        let slot = if station == "dm2" { 2 } else { 1 };
        for item in expand(slot1, options)? {
            if slot == 2 {
                levels.extend(std::iter::repeat_n(None, DMR_SLOT_SYMBOLS));
            }
            let start = levels.len();
            levels.extend(std::iter::repeat_n(Some(0), GUARD_SYMBOLS));
            let seq = next_voice_seq(&mut voice_seq, &item);
            levels.extend(
                burst_levels(station, color_code, &item, seq, &mut rng)
                    .into_iter()
                    .map(Some),
            );
            levels.extend(std::iter::repeat_n(Some(0), GUARD_SYMBOLS));
            let end = to_sync_end(start, GUARD_SYMBOLS);
            bursts.push(truth(station, slot, color_code, &item, seq, end));
            builders[0].burst(slot, color_code, &item, end);
            if slot == 1 {
                levels.extend(std::iter::repeat_n(None, DMR_SLOT_SYMBOLS));
            }
        }
    }
    let mut calls: Vec<DmrCallTruth> = builders.into_iter().flat_map(CallBuilder::finish).collect();
    calls.sort_by(|a, b| a.start_s.total_cmp(&b.start_s));
    Ok(DmrTx {
        levels,
        bursts,
        calls,
    })
}

/// Root-raised-cosine pulse, with the time in symbols.
fn rrc(t: f64, beta: f64) -> f64 {
    use std::f64::consts::PI;
    if t.abs() < 1e-9 {
        return 1.0 + beta * (4.0 / PI - 1.0);
    }
    let edge = 1.0 / (4.0 * beta);
    if (t.abs() - edge).abs() < 1e-9 {
        let a = PI / (4.0 * beta);
        return beta / 2f64.sqrt() * ((1.0 + 2.0 / PI) * a.sin() + (1.0 - 2.0 / PI) * a.cos());
    }
    let num = (PI * t * (1.0 - beta)).sin() + 4.0 * beta * t * (PI * t * (1.0 + beta)).cos();
    num / (PI * t * (1.0 - (4.0 * beta * t).powi(2)))
}

/// Instantaneous frequency and carrier of a transmission over time.
pub struct DmrWave {
    levels: Vec<Option<i8>>,
    /// Duration of a symbol in seconds.
    period: f64,
    deviation_hz: f64,
    /// Filter sampled at `TABLE_STEPS` points per symbol over ±`SPAN` symbols, with unit sum
    /// on the symbol multiples (a constant level gives its frequency), plus a zero at the end.
    table: Vec<f64>,
    /// Intervals with the carrier on, in seconds, and the first one not yet finished.
    runs: Vec<(f64, f64)>,
    next_run: usize,
}

impl DmrWave {
    pub fn new(tx: &DmrTx, deviation_hz: f64, clock_ppm: f64) -> Self {
        let period = 1.0 / (DMR_BAUD * (1.0 + clock_ppm * 1e-6));
        let n = 2 * SPAN * TABLE_STEPS + 1;
        // Hann window over ±4 symbols: without it, the cut tails make the frequency of a
        // constant sequence swing by 4%.
        let mut table: Vec<f64> = (0..n)
            .map(|i| {
                let t = i as f64 / TABLE_STEPS as f64 - SPAN as f64;
                let window = 0.5 + 0.5 * (std::f64::consts::PI * t / SPAN as f64).cos();
                rrc(t, DMR_ROLLOFF) * window
            })
            .collect();
        let sum: f64 = table.iter().step_by(TABLE_STEPS).sum();
        table.iter_mut().for_each(|v| *v /= sum);
        // A zero at the end: the last real point is interpolated like the others.
        table.push(0.0);
        let mut runs = Vec::new();
        let mut start = None;
        for (k, l) in tx.levels.iter().chain([&None]).enumerate() {
            match (l, start) {
                (Some(_), None) => start = Some(k),
                (None, Some(s)) => {
                    runs.push((s as f64 * period, k as f64 * period));
                    start = None;
                }
                _ => {}
            }
        }
        DmrWave {
            levels: tx.levels.clone(),
            period,
            deviation_hz,
            table,
            runs,
            next_run: 0,
        }
    }

    /// Duration in seconds.
    pub fn duration_s(&self) -> f64 {
        self.levels.len() as f64 * self.period
    }

    /// Carrier amplitude (0-1) and frequency offset in Hz at instant `t` from the first
    /// symbol; `t` must increase from one call to the next.
    pub fn at(&mut self, t: f64) -> (f64, f64) {
        while self.runs.get(self.next_run).is_some_and(|r| t >= r.1) {
            self.next_run += 1;
        }
        let gain = match self.runs.get(self.next_run) {
            Some(&(a, b)) if t >= a => ((t - a) / RAMP_S).min((b - t) / RAMP_S).clamp(0.0, 1.0),
            _ => 0.0,
        };
        // Symbol `k` has its centre at (k + 0.5) symbols.
        let x = t / self.period - 0.5;
        let k0 = x.floor() as i64;
        let mut freq = 0.0;
        for k in k0 - SPAN as i64..=k0 + SPAN as i64 + 1 {
            let Some(Some(l)) = usize::try_from(k).ok().and_then(|k| self.levels.get(k)) else {
                continue;
            };
            let pos = (x - k as f64 + SPAN as f64) * TABLE_STEPS as f64;
            if pos < 0.0 || pos >= (self.table.len() - 1) as f64 {
                continue;
            }
            let i = pos as usize;
            let w = pos - i as f64;
            let g = self.table[i] * (1.0 - w) + self.table[i + 1] * w;
            freq += g * f64::from(*l) / 3.0;
        }
        (gain, freq * self.deviation_hz)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tokens(t: &[&str]) -> Vec<String> {
        t.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn repeater_alternates_slots_with_a_cach_before_every_burst() {
        let tx = dmr_transmission(
            "bs",
            1,
            &tokens(&["csbk", "voice"]),
            &tokens(&["idle"]),
            &DmrOptions::default(),
        )
        .unwrap();
        // Slot 1: CSBK and 6 voice bursts; slot 2: one IDLE and 6 padding IDLEs.
        assert_eq!(tx.levels.len(), 14 * DMR_SLOT_SYMBOLS);
        assert_eq!(tx.bursts.len(), 14);
        assert_eq!(tx.calls.len(), 1);
        assert_eq!(tx.calls[0].voice_bursts, 6);
        let first = &tx.bursts[0];
        assert_eq!((first.slot, first.voice, first.data_type), (1, false, 3));
        assert_eq!(first.sync_end_s, (12 + 54 + 24) as f64);
        assert_eq!(tx.bursts[1].slot, 2);
        assert_eq!(tx.bursts[1].sync_end_s, (144 + 90) as f64);
        assert!(tx.bursts[2].voice);
        // Valid TACT with the right slot in the first two CACHs.
        for (i, slot2) in [(0, false), (1, true)] {
            let cach: Vec<u64> = tx.levels[i * 144..i * 144 + 12]
                .iter()
                .map(|l| match l.unwrap() {
                    3 => 0b01,
                    1 => 0b00,
                    -1 => 0b10,
                    _ => 0b11,
                })
                .collect();
            let bits: u64 = cach.iter().fold(0, |a, d| a << 2 | d);
            let tact = [0usize, 4, 8, 12, 14, 18, 22]
                .iter()
                .fold(0u8, |a, p| a << 1 | (bits >> (23 - p) & 1) as u8);
            assert_eq!(tact, dmr_tact(true, slot2, 0));
        }
    }

    #[test]
    fn terminal_bursts_every_other_slot_with_the_carrier_off_between() {
        let tx = dmr_transmission(
            "ms",
            13,
            &tokens(&["vlc", "tlc"]),
            &[],
            &DmrOptions::default(),
        )
        .unwrap();
        assert_eq!(tx.levels.len(), 4 * DMR_SLOT_SYMBOLS);
        assert!(tx.levels[144..288].iter().all(Option::is_none));
        assert_eq!(tx.levels[0], Some(0));
        assert_eq!(tx.bursts[1].sync_end_s, (288 + 6 + 54 + 24) as f64);
        let mut wave = DmrWave::new(&tx, DMR_DEVIATION_HZ, 0.0);
        assert_eq!(wave.at(0.0).0, 0.0);
        assert_eq!(wave.at(0.01).0, 1.0);
        assert_eq!(wave.at(0.045).0, 0.0);
        let tx =
            dmr_transmission("dm2", 1, &tokens(&["idle"]), &[], &DmrOptions::default()).unwrap();
        assert!(tx.levels[..144].iter().all(Option::is_none));
        assert_eq!(tx.bursts[0].slot, 2);
        assert!(
            dmr_transmission(
                "ms",
                1,
                &tokens(&["idle"]),
                &tokens(&["idle"]),
                &DmrOptions::default()
            )
            .is_err()
        );
        assert!(dmr_transmission("bs", 1, &tokens(&["boh"]), &[], &DmrOptions::default()).is_err());
    }

    #[test]
    fn voice_payloads_are_deterministic() {
        let tx1 =
            dmr_transmission("ms", 2, &tokens(&["voice"]), &[], &DmrOptions::default()).unwrap();
        let tx2 =
            dmr_transmission("ms", 2, &tokens(&["voice"]), &[], &DmrOptions::default()).unwrap();
        let p1: Vec<_> = tx1
            .bursts
            .iter()
            .filter(|b| b.voice)
            .map(|b| b.voice_payload)
            .collect();
        let p2: Vec<_> = tx2
            .bursts
            .iter()
            .filter(|b| b.voice)
            .map(|b| b.voice_payload)
            .collect();
        assert_eq!(p1, p2);
        assert_eq!(p1.len(), 6);
        assert!(p1.iter().all(Option::is_some));
        assert_ne!(p1[0], p1[1]);
    }

    #[test]
    fn slot_type_words_and_tact() {
        // First row of the generator matrix: CC 8, type 0.
        assert_eq!(dmr_slot_type(8, 0), 0x8_03DA);
        assert_eq!(dmr_slot_type(0, 0), 0);
        // Hamming (7,4): all the words at distance at least 3.
        let words: Vec<u8> = (0..16)
            .map(|i| dmr_tact(i & 8 != 0, i & 4 != 0, i as u8 & 3))
            .collect();
        for (i, a) in words.iter().enumerate() {
            for b in &words[..i] {
                assert!((a ^ b).count_ones() >= 3);
            }
        }
    }

    #[test]
    fn filtered_frequency_settles_on_the_levels() {
        // A constant sequence gives its frequency; isolated symbols arrive near the level at
        // the centre of the symbol (the transmit filter alone is not Nyquist).
        let tx = DmrTx {
            levels: vec![Some(3); 40],
            bursts: Vec::new(),
            calls: Vec::new(),
        };
        let mut wave = DmrWave::new(&tx, DMR_DEVIATION_HZ, 0.0);
        let (_, f) = wave.at(20.5 / DMR_BAUD);
        assert!((f - DMR_DEVIATION_HZ).abs() < 1.0, "{f}");
        let mut levels = vec![Some(-1); 40];
        levels[20] = Some(3);
        let tx = DmrTx {
            levels,
            bursts: Vec::new(),
            calls: Vec::new(),
        };
        let mut wave = DmrWave::new(&tx, DMR_DEVIATION_HZ, 0.0);
        let (_, f) = wave.at(20.5 / DMR_BAUD);
        assert!(
            f > 0.8 * DMR_DEVIATION_HZ && f < 1.1 * DMR_DEVIATION_HZ,
            "{f}"
        );
    }
}
