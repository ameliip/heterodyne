//! DMR signals (ETSI TS 102 361-1) for the tests: bursts with sync, slot type and CACH
//! real, the rest random; 4FSK at 4800 symbols/s with the root-raised-cosine filter
//! (roll-off 0.2) on the frequency, as in real transmitters.

use crate::dmr_codes::{
    csbk_burst, emb_word, embedded_lc, full_lc_burst, number_to_bits, short_lc_fragments,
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
}

impl Default for DmrOptions {
    fn default() -> Self {
        DmrOptions {
            dst: 100,
            src: 22,
            private: false,
            short_lc: None,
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
        other => {
            return Err(format!(
                "unknown CSBK: {other} (pre, uuv, ans, con01, con03)"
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
        let t = t.to_ascii_lowercase();
        let (name, params) = t.split_once('=').map_or((t.as_str(), ""), |(n, p)| (n, p));
        let mut item = Item {
            kind: Kind::Data(0),
            dst: options.dst,
            src: options.src,
            private: options.private,
            emergency: false,
            encrypted: false,
            csbk: None,
        };
        if name == "csbk" {
            item.kind = Kind::Data(3);
            let spec = if params.is_empty() { "pre" } else { params };
            item.csbk = Some(csbk_bytes(spec, options)?);
            out.push(item);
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

/// Symbols of a burst: information (real data where present, the rest random), slot type or
/// voice, sync or EMB with the embedded LC fragment, and so on.
fn burst_levels(station: &str, color_code: u8, item: &Item, rng: &mut Rng) -> Vec<i8> {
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
                _ => None,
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
            random(54, &mut dibits, rng);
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
            random(54, &mut dibits, rng);
        }
    }
    dibits.into_iter().map(level).collect()
}

fn truth(station: &str, slot: u8, color_code: u8, item: &Item, end: usize) -> DmrBurstTruth {
    let (voice, data_type, voice_index) = match item.kind {
        Kind::Data(dt) => (false, dt, 0),
        Kind::Voice(n) => (true, 0, n),
    };
    let content = match item.kind {
        Kind::Data(1 | 2) => Some(item.lc().to_vec()),
        Kind::Data(3) => item.csbk.map(|c| c.to_vec()),
        _ => None,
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
            levels.extend(
                burst_levels(station, color_code, item, &mut rng)
                    .into_iter()
                    .map(Some),
            );
            let end = to_sync_end(start, CACH_SYMBOLS);
            bursts.push(truth(station, slot, color_code, item, end));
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
            levels.extend(
                burst_levels(station, color_code, &item, &mut rng)
                    .into_iter()
                    .map(Some),
            );
            levels.extend(std::iter::repeat_n(Some(0), GUARD_SYMBOLS));
            let end = to_sync_end(start, GUARD_SYMBOLS);
            bursts.push(truth(station, slot, color_code, &item, end));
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
