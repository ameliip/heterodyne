//! TETRA signals (ETSI EN 300 392-2) for the tests: continuous downlink with synchronization
//! and normal bursts in their place (training sequence, frequency correction field, phase
//! adjustment bits, tails), random block content; π/4-DQPSK at 18 000 symbols/s with a
//! root-raised-cosine filter (roll-off 0.35).

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::rng::Rng;
use crate::tetra_codes;
use crate::tetra_upper::{
    TetraCallTruth, TetraSduTruth, TetraSegmentTruth, TrafficSlot, TrafficTl, UpperGen,
};

pub const TETRA_BAUD: f64 = 18_000.0;
pub const TETRA_ROLLOFF: f64 = 0.35;
pub const TETRA_SLOT_SYMBOLS: usize = 255;
const SLOT_BITS: usize = 2 * TETRA_SLOT_SYMBOLS;
/// Filter symbols on each side: the transmission starts `SPAN` symbols before the reference
/// symbol and ends `SPAN` symbols after the last, so all the filter tails are there.
pub const TETRA_FILTER_SPAN: usize = 8;
const SPAN: usize = TETRA_FILTER_SPAN;
/// Points of the filter table per symbol.
const TABLE_STEPS: usize = 64;

const TRAINING_N: [u8; 22] = [
    1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0,
];
const TRAINING_P: [u8; 22] = [
    0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0,
];
const TRAINING_Q: [u8; 22] = [
    1, 0, 1, 1, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1,
];
const TRAINING_Y: [u8; 38] = [
    1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1,
    1, 0, 0, 1, 1, 1,
];

/// Burst names accepted in `pattern`.
pub const TETRA_BURST_NAMES: [&str; 3] = ["sb", "ndb", "ndb_sf"];

/// Simulated cell (block 37): with it the blocks carry BSCH, AACH and MAC PDUs really
/// encoded (scrambling with the extended colour code), otherwise random bits.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TetraCell {
    pub mcc: u16,
    pub mnc: u16,
    pub colour_code: u8,
    #[serde(default = "one_u16")]
    pub location_area: u16,
    /// Main carrier in the SYSINFO (number from 0 to 4095) and band (hundreds of MHz).
    #[serde(default)]
    pub main_carrier: u16,
    #[serde(default = "default_band")]
    pub band: u8,
    #[serde(default = "default_system_code")]
    pub system_code: u8,
    /// TDMA time of the first timeslot: TN (1-4), FN (1-18), MN (1-60).
    #[serde(default = "one_u8")]
    pub tn: u8,
    #[serde(rename = "fn", default = "one_u8")]
    pub fn_: u8,
    #[serde(default = "one_u8")]
    pub mn: u8,
    #[serde(default)]
    pub hyperframe: u16,
}

fn one_u16() -> u16 {
    1
}
fn one_u8() -> u8 {
    1
}
fn default_band() -> u8 {
    4
}
fn default_system_code() -> u8 {
    3
}

impl TetraCell {
    pub fn validate(&self) -> Result<(), String> {
        if self.mcc > 1023 || self.mnc > 16383 || self.colour_code > 63 {
            return Err("MCC up to 1023, MNC up to 16383, colour_code up to 63".into());
        }
        if self.location_area > 16383 || self.main_carrier > 4095 || self.band > 15 {
            return Err("location_area up to 16383, main_carrier up to 4095, band up to 15".into());
        }
        if self.system_code > 15 {
            return Err("system_code up to 15".into());
        }
        if !(1..=4).contains(&self.tn)
            || !(1..=18).contains(&self.fn_)
            || !(1..=60).contains(&self.mn)
        {
            return Err("tn 1-4, fn 1-18, mn 1-60".into());
        }
        Ok(())
    }
}

/// A block of a burst as the lower MAC should read it.
#[derive(Debug, Clone, PartialEq)]
pub struct TetraBlockTruth {
    /// Index of the burst in the transmission.
    pub burst: usize,
    /// `BSCH`, `AACH`, `BNCH`, `SCH/HD`, `SCH/F` or `TCH`.
    pub channel: &'static str,
    /// 1 or 2 for the half slots of the normal burst, 0 for the others.
    pub half: u8,
    /// TDMA time of the timeslot: TN, FN, MN.
    pub time: (u8, u8, u8),
    /// Type 1 bits (empty for traffic).
    pub info: Vec<u8>,
}

/// A burst as the decoder should read it.
#[derive(Debug, Clone, PartialEq)]
pub struct TetraBurstTruth {
    /// Instant of the first symbol of the burst, in seconds from the start of the file.
    pub start_s: f64,
    /// `SB`, `NDB` or `NDB_SF`, as in osmo-tetra.
    pub kind: &'static str,
    /// The 510 bits, one per byte.
    pub bits: Vec<u8>,
}

/// A transmission: the dibits and the bursts (with `start_s` in symbols from the first).
#[derive(Debug, Clone, PartialEq)]
pub struct TetraTx {
    pub dibits: Vec<u8>,
    pub bursts: Vec<TetraBurstTruth>,
    /// Coded blocks (only with a [`TetraCell`]).
    pub blocks: Vec<TetraBlockTruth>,
    /// Upper MAC TM-SDUs and calls (only with a [`TetraCell`]).
    pub sdus: Vec<TetraSduTruth>,
    pub calls: Vec<TetraCallTruth>,
    /// Traffic segments (only with a [`TetraCell`]).
    pub segments: Vec<TetraSegmentTruth>,
}

/// Initial bursts (one frame) without upper MAC messages: during the acquisition the decoder
/// may lose them.
pub const TETRA_QUIET_BURSTS: usize = 4;

/// Phase jump in units of π/4 of two bits: 00 +1, 01 +3, 10 −1, 11 −3.
fn bits_phase(b0: u8, b1: u8) -> i32 {
    match (b0, b1) {
        (0, 0) => 1,
        (0, 1) => 3,
        (1, 0) => -1,
        _ => -3,
    }
}

/// Phase adjustment bits (9.4.4.3.6, table 8.14): they cancel, modulo 2π, the sum of the
/// phase jumps of the symbols from `n1` to `n2` (counted from 1 in the burst).
fn phase_adjust(bits: &[u8], n1: usize, n2: usize) -> [u8; 2] {
    let sum: i32 = (n1..=n2)
        .map(|n| bits_phase(bits[2 * (n - 1)], bits[2 * (n - 1) + 1]))
        .sum();
    let mut adj = -(sum % 8);
    if adj > 3 {
        adj -= 8;
    } else if adj < -3 {
        adj += 8;
    }
    match adj {
        1 => [0, 0],
        3 => [0, 1],
        -1 => [1, 0],
        _ => [1, 1],
    }
}

/// Random bits.
fn random_bits(rng: &mut Rng, n: usize) -> Vec<u8> {
    (0..n).map(|_| (rng.next_u64() >> 63) as u8).collect()
}

/// Field of `n` bits, from the most significant.
fn push_field(b: &mut Vec<u8>, v: u64, n: usize) {
    b.extend((0..n).rev().map(|k| (v >> k & 1) as u8));
}

/// TDMA time `i` timeslots later (tn, fn, mn).
fn tdma_after(start: (u8, u8, u8), i: usize) -> (u8, u8, u8) {
    let (mut tn, mut fr, mut mn) = start;
    for _ in 0..i % 4320 {
        tn += 1;
        if tn == 5 {
            tn = 1;
            fr += 1;
            if fr == 19 {
                fr = 1;
                mn = mn % 60 + 1;
            }
        }
    }
    (tn, fr, mn)
}

/// The coded blocks of a burst: type 5 of the fields and truth.
struct Coded {
    /// SB: synchronization block (120), broadcast (30), block 2 (216); normal burst:
    /// broadcast (30), block 1 (216), block 2 (216).
    parts: Vec<Vec<u8>>,
    blocks: Vec<TetraBlockTruth>,
}

/// SYNC PDU with D-MLE-SYNC (60 bits).
fn sync_pdu(cell: &TetraCell, t: (u8, u8, u8), rng: &mut Rng) -> Vec<u8> {
    let mut b = Vec::with_capacity(60);
    push_field(&mut b, u64::from(cell.system_code), 4);
    push_field(&mut b, u64::from(cell.colour_code), 6);
    push_field(&mut b, u64::from(t.0 - 1), 2);
    push_field(&mut b, u64::from(t.1), 5);
    push_field(&mut b, u64::from(t.2), 6);
    b.extend(random_bits(rng, 8)); // sharing, reserved frames, DTX, extension, reserved
    push_field(&mut b, u64::from(cell.mcc), 10);
    push_field(&mut b, u64::from(cell.mnc), 14);
    b.extend(random_bits(rng, 5));
    b
}

/// SYSINFO with D-MLE-SYSINFO (124 bits).
fn sysinfo_pdu(cell: &TetraCell, rng: &mut Rng) -> Vec<u8> {
    let mut b = vec![1, 0, 0, 0];
    push_field(&mut b, u64::from(cell.main_carrier), 12);
    push_field(&mut b, u64::from(cell.band), 4);
    push_field(&mut b, 0, 2); // carrier offset
    b.extend(random_bits(rng, 3 + 1 + 2 + 3 + 4 + 4 + 4)); // from duplex to timeout
    b.push(0); // hyperframe, not CCK
    push_field(&mut b, u64::from(cell.hyperframe), 16);
    b.extend(random_bits(rng, 22)); // optional field
    push_field(&mut b, u64::from(cell.location_area), 14);
    b.extend(random_bits(rng, 28)); // subscriber classes, services
    b
}

/// Null MAC-RESOURCE (16 bits) followed by zeros, `n` bits in total.
fn null_pdu(n: usize) -> Vec<u8> {
    let mut b = vec![0; 7];
    push_field(&mut b, 2, 6);
    push_field(&mut b, 0, 3);
    b.resize(n, 0);
    b
}

/// Control content of a half slot or of a full slot (`n` bits): SYSINFO in the BNCH, null
/// PDUs and SYSINFO in the first bursts, then the upper MAC messages.
#[allow(clippy::too_many_arguments)]
fn control_pdu(
    cell: &TetraCell,
    rng: &mut Rng,
    upper: &mut UpperGen,
    n: usize,
    bnch: bool,
    burst: usize,
    t: (u8, u8, u8),
) -> Vec<u8> {
    if bnch {
        return sysinfo_pdu(cell, rng);
    }
    if burst < TETRA_QUIET_BURSTS {
        return if n == 124 && rng.next_u64().is_multiple_of(2) {
            sysinfo_pdu(cell, rng)
        } else {
            null_pdu(n)
        };
    }
    upper
        .control(rng, n, burst, t)
        .unwrap_or_else(|| sysinfo_pdu(cell, rng))
}

/// Downlink usage marker of an AACH as the decoder reads it: none in frame 18, common
/// control (2) with the 00 header, otherwise the first field.
fn aach_marker(aach: &[u8], f18: bool) -> Option<u8> {
    let header = aach[0] << 1 | aach[1];
    let field1 = aach[2..8].iter().fold(0u8, |v, b| v << 1 | b);
    match (f18, header) {
        (true, _) => None,
        (false, 0) => Some(2),
        _ => Some(field1),
    }
}

/// Traffic bits: from the descrambled bits (type 4) to the type-5 (scrambled) bits, with
/// the descrambled truth in the event.
fn traffic_bits(
    descrambled: &[u8],
    colour: &[u8],
    tl: &mut Vec<TrafficTl>,
    burst: usize,
    tn: u8,
    half: u8,
) -> Vec<u8> {
    tl.push(TrafficTl::Tch {
        burst,
        tn,
        half,
        bits: descrambled.to_vec(),
    });
    descrambled.iter().zip(colour).map(|(a, b)| a ^ b).collect()
}

/// Deterministic ACELP speech frames for the simulated voice traffic.
struct VoiceSource {
    next: usize,
}

impl VoiceSource {
    fn new() -> Self {
        VoiceSource { next: 0 }
    }

    fn frame(&mut self) -> [u8; tetra_codes::TCH_FRAME_BITS] {
        let f = VOICE_FRAMES[self.next % VOICE_FRAMES.len()];
        self.next += 1;
        f
    }

    /// 432 descrambled bits for a full TCH block (two frames).
    fn full(&mut self) -> Vec<u8> {
        tetra_codes::encode_tch_full(&[self.frame(), self.frame()])
    }

    /// 216 descrambled bits for a stolen half slot (one frame).
    fn half(&mut self) -> Vec<u8> {
        tetra_codes::encode_tch_half(&self.frame())
    }
}

include!("voice_frames.rs");

/// Encodes the blocks of a burst of the cell; it also returns the burst type (with traffic it
/// may change: full slot or with a stolen half slot).
fn coded_burst<'a>(
    kind: &'a str,
    i: usize,
    cell: &TetraCell,
    rng: &mut Rng,
    upper: &mut UpperGen,
    voice: &mut VoiceSource,
) -> (Coded, &'a str) {
    let t = tdma_after((cell.tn, cell.fn_, cell.mn), i);
    upper.set_burst(i);
    let slot = upper.traffic_slot(rng, t);
    let kind = match &slot {
        Some(TrafficSlot { steal: Some(_), .. }) => "ndb_sf",
        Some(_) => "ndb",
        None => kind,
    };
    let f18 = t.1 == 18;
    let bnch = f18 && i32::from(t.0) == 4 - (i32::from(t.2) + 3) % 4;
    let colour = |n| tetra_codes::scrambling(cell.mcc, cell.mnc, cell.colour_code, n);
    let mut blocks = Vec::new();
    let mut truth = |channel, half, info: &[u8]| {
        blocks.push(TetraBlockTruth {
            burst: i,
            channel,
            half,
            time: t,
            info: info.to_vec(),
        });
    };
    // AACH: common control, not assigned, or traffic (without the traffic calls, at random
    // in the full normal bursts).
    let traffic = match &slot {
        Some(_) => true,
        None if upper.traffic() => false,
        None => kind == "ndb" && !f18 && rng.next_u64().is_multiple_of(4),
    };
    let mut aach = Vec::with_capacity(14);
    if let Some(s) = &slot {
        push_field(&mut aach, 0b11, 2);
        push_field(&mut aach, u64::from(s.marker), 6);
        aach.extend(random_bits(rng, 6));
    } else if traffic {
        push_field(&mut aach, 0b11, 2);
        push_field(&mut aach, 4 + rng.next_u64() % 60, 6);
        aach.extend(random_bits(rng, 6));
    } else {
        match rng.next_u64() % 3 {
            0 => push_field(&mut aach, 0b11, 2),
            1 => push_field(&mut aach, 0b00, 2),
            _ => push_field(&mut aach, 0b01, 2),
        }
        if !f18 && aach[..2] != [0, 0] {
            // Downlink usage indicator: not assigned or control (0-3).
            push_field(&mut aach, rng.next_u64() % 4, 6);
        } else {
            aach.extend(random_bits(rng, 6));
        }
        aach.extend(random_bits(rng, 6));
    }
    truth("AACH", 0, &aach);
    upper.timeline.push(TrafficTl::Aach {
        burst: i,
        tn: t.0,
        marker: aach_marker(&aach, f18),
    });
    let bbk = tetra_codes::encode_bbk(&aach, &colour(30));
    let steal = slot.and_then(|s| s.steal);
    let parts = if let Some((msg, second)) = steal {
        // Slot stealing: the first half slot (and sometimes the second) carries a message.
        upper.timeline.push(TrafficTl::Stch { burst: i, tn: t.0 });
        let mut parts = vec![bbk];
        // If the message does not fit, a null PDU (and the second half slot is traffic).
        let (info, second) = match upper.stolen_block(*msg, second, i, t) {
            Some(b) => (b, second),
            None => (null_pdu(124), false),
        };
        parts.push(tetra_codes::encode(&info, 101, &colour(216)));
        truth("STCH", 1, &info);
        if second {
            upper.timeline.push(TrafficTl::Stch { burst: i, tn: t.0 });
            let info = null_pdu(124);
            parts.push(tetra_codes::encode(&info, 101, &colour(216)));
            truth("STCH", 2, &info);
        } else {
            truth("TCH", 2, &[]);
            let c = colour(216);
            let d = voice.half();
            // Consume the RNG as the old random bits did, so the generator's downstream
            // decisions are unchanged.
            random_bits(rng, 216);
            parts.push(traffic_bits(&d, &c, &mut upper.timeline, i, t.0, 2));
        }
        parts
    } else if kind == "sb" {
        let sync = sync_pdu(cell, t, rng);
        let bsch = tetra_codes::encode(&sync, 11, &tetra_codes::scrambling(0, 0, 0, 120));
        let b2 = control_pdu(cell, rng, upper, 124, bnch, i, t);
        let coded = tetra_codes::encode(&b2, 101, &colour(216));
        // The BSCH before the AACH, as the decoder gives them.
        blocks.insert(
            0,
            TetraBlockTruth {
                burst: i,
                channel: "BSCH",
                half: 0,
                time: t,
                info: sync,
            },
        );
        blocks.push(TetraBlockTruth {
            burst: i,
            channel: if bnch { "BNCH" } else { "SCH/HD" },
            half: 0,
            time: t,
            info: b2,
        });
        vec![bsch, bbk, coded]
    } else if kind == "ndb_sf" {
        let mut parts = vec![bbk];
        for half in [1u8, 2] {
            let is_bnch = half == 2 && bnch;
            let info = control_pdu(cell, rng, upper, 124, is_bnch, i, t);
            parts.push(tetra_codes::encode(&info, 101, &colour(216)));
            blocks.push(TetraBlockTruth {
                burst: i,
                channel: if is_bnch { "BNCH" } else { "SCH/HD" },
                half,
                time: t,
                info,
            });
        }
        parts
    } else if traffic {
        blocks.push(TetraBlockTruth {
            burst: i,
            channel: "TCH",
            half: 0,
            time: t,
            info: Vec::new(),
        });
        let c = colour(432);
        // Real voice only with the traffic calls; the "random" traffic slots (without a
        // call) keep random bits, as before. Both paths consume the RNG as before, so the
        // generator's downstream decisions are unchanged.
        let d = if upper.traffic() {
            let d = voice.full();
            random_bits(rng, 432);
            d
        } else {
            random_bits(rng, 432)
        };
        let b = traffic_bits(&d, &c, &mut upper.timeline, i, t.0, 0);
        vec![bbk, b[..216].to_vec(), b[216..].to_vec()]
    } else {
        let info = control_pdu(cell, rng, upper, 268, false, i, t);
        let coded = tetra_codes::encode(&info, 103, &colour(432));
        blocks.push(TetraBlockTruth {
            burst: i,
            channel: "SCH/F",
            half: 0,
            time: t,
            info,
        });
        vec![bbk, coded[..216].to_vec(), coded[216..].to_vec()]
    };
    (Coded { parts, blocks }, kind)
}

/// The 510 bits of a continuous downlink burst: the coded blocks if there are any, otherwise
/// random.
fn burst_bits(kind: &str, rng: &mut Rng, coded: Option<&Coded>) -> Vec<u8> {
    let mut b = Vec::with_capacity(SLOT_BITS);
    let part = |k: usize, n: usize, rng: &mut Rng| -> Vec<u8> {
        coded.map_or_else(|| random_bits(rng, n), |c| c.parts[k].clone())
    };
    b.extend_from_slice(&TRAINING_Q[10..]);
    b.extend_from_slice(&[0, 0]); // phase, low
    let (first, second) = if kind == "sb" {
        // Frequency correction, synchronization block, y training, broadcast, block 2.
        b.extend((0..80).map(|i| u8::from(!(8..72).contains(&i))));
        b.extend(part(0, 120, rng));
        b.extend_from_slice(&TRAINING_Y);
        b.extend(part(1, 30, rng));
        b.extend(part(2, 216, rng));
        ((8, 108), (109, 249))
    } else {
        // Block 1, broadcast split by the training, block 2 (the random ones in this order).
        let bbk = coded.map(|c| &c.parts[0]);
        b.extend(part(1, 216, rng));
        b.extend(bbk.map_or_else(|| random_bits(rng, 14), |x| x[..14].to_vec()));
        b.extend_from_slice(if kind == "ndb" {
            &TRAINING_N
        } else {
            &TRAINING_P
        });
        b.extend(bbk.map_or_else(|| random_bits(rng, 16), |x| x[14..].to_vec()));
        b.extend(part(2, 216, rng));
        ((8, 122), (123, 249))
    };
    b.extend_from_slice(&[0, 0]);
    b.extend_from_slice(&TRAINING_Q[..10]);
    debug_assert_eq!(b.len(), SLOT_BITS);
    let h1 = phase_adjust(&b, first.0, first.1);
    b[12..14].copy_from_slice(&h1);
    let h2 = phase_adjust(&b, second.0, second.1);
    b[SLOT_BITS - 12..SLOT_BITS - 10].copy_from_slice(&h2);
    b
}

/// Checks the burst list.
pub fn tetra_validate(slots: usize, pattern: &[String]) -> Result<(), String> {
    if !(1..=200_000).contains(&slots) {
        return Err("slots must be between 1 and 200000".into());
    }
    for p in pattern {
        if !TETRA_BURST_NAMES.contains(&p.as_str()) {
            return Err(format!("unknown burst: {p} (sb, ndb or ndb_sf)"));
        }
    }
    Ok(())
}

/// `slots` consecutive timeslots with the bursts of `pattern` repeated (default: one
/// synchronization burst and three normal ones per frame), with random blocks.
pub fn tetra_transmission(slots: usize, pattern: &[String], seed: u64) -> TetraTx {
    tetra_cell_transmission(slots, pattern, seed, None, false)
}

/// Like [`tetra_transmission`], with the coded blocks of the `cell` if there is one; with
/// `traffic` the calls have their traffic on timeslots 2-4 (block 39).
pub fn tetra_cell_transmission(
    slots: usize,
    pattern: &[String],
    seed: u64,
    cell: Option<&TetraCell>,
    traffic: bool,
) -> TetraTx {
    let default = ["sb", "ndb_sf", "ndb", "ndb_sf"].map(String::from);
    let pattern = if pattern.is_empty() {
        &default[..]
    } else {
        pattern
    };
    let mut rng = Rng::new(seed);
    let mut dibits = Vec::with_capacity(slots * TETRA_SLOT_SYMBOLS);
    let mut bursts = Vec::with_capacity(slots);
    let mut blocks = Vec::new();
    let mut upper = cell.map(|c| {
        let g = UpperGen::new(c.main_carrier, &mut rng);
        if traffic { g.with_traffic() } else { g }
    });
    let mut voice = VoiceSource::new();
    for i in 0..slots {
        let mut kind = pattern[i % pattern.len()].as_str();
        let coded = cell.map(|c| {
            let (coded, k) = coded_burst(
                kind,
                i,
                c,
                &mut rng,
                upper.as_mut().expect("cell generator"),
                &mut voice,
            );
            kind = k;
            coded
        });
        let bits = burst_bits(kind, &mut rng, coded.as_ref());
        if let Some(c) = coded {
            blocks.extend(c.blocks);
        }
        bursts.push(TetraBurstTruth {
            // Symbol 0 (at `SPAN` symbols from the start) is the phase reference: burst i
            // starts at symbol 1 + 255·i.
            start_s: (SPAN + 1 + i * TETRA_SLOT_SYMBOLS) as f64,
            kind: match kind {
                "sb" => "SB",
                "ndb" => "NDB",
                _ => "NDB_SF",
            },
            bits: bits.clone(),
        });
        dibits.extend(bits.chunks(2).map(|c| c[0] << 1 | c[1]));
    }
    let (sdus, calls, segments) = match upper {
        Some(mut u) => {
            u.finish();
            (u.sdus, u.calls_done, u.segments)
        }
        None => (Vec::new(), Vec::new(), Vec::new()),
    };
    TetraTx {
        dibits,
        bursts,
        blocks,
        sdus,
        calls,
        segments,
    }
}

/// A trunked cell transmission: the main (control) carrier plus, for every call assigned
/// to "another carrier", a traffic carrier that really carries its TCH voice.
pub struct TetraTrunk {
    pub main: TetraTx,
    /// `(carrier number, tx)` for each traffic carrier (the calls' downlink).
    pub traffic: Vec<(u16, TetraTx)>,
}

/// The carriers of a trunked cell: the main carrier and the one that follows it.
pub fn tetra_trunk_transmission(
    slots: usize,
    pattern: &[String],
    seed: u64,
    cell: &TetraCell,
) -> TetraTrunk {
    let default = ["sb", "ndb_sf", "ndb", "ndb_sf"].map(String::from);
    let pattern = if pattern.is_empty() {
        &default[..]
    } else {
        pattern
    };
    let mut rng = Rng::new(seed);
    let mut dibits = Vec::with_capacity(slots * TETRA_SLOT_SYMBOLS);
    let mut bursts = Vec::with_capacity(slots);
    let mut blocks = Vec::new();
    let mut upper = UpperGen::new(cell.main_carrier, &mut rng).with_trunk();
    let mut voice = VoiceSource::new();
    // The traffic carrier uses its own RNG and voice source, so the main carrier's content
    // does not depend on it.
    let traffic_carrier = (cell.main_carrier + 1) % 4096;
    let mut traffic_cell = cell.clone();
    traffic_cell.main_carrier = traffic_carrier;
    let mut t_rng = Rng::new(seed ^ 0x9E37_79B9_7F4A_7C15);
    let mut t_voice = VoiceSource::new();
    let mut t_dibits = Vec::with_capacity(slots * TETRA_SLOT_SYMBOLS);
    let mut t_bursts = Vec::with_capacity(slots);
    let mut t_blocks = Vec::new();

    for i in 0..slots {
        let mut kind = pattern[i % pattern.len()].as_str();
        let coded = {
            let (coded, k) = coded_burst(kind, i, cell, &mut rng, &mut upper, &mut voice);
            kind = k;
            coded
        };
        let bits = burst_bits(kind, &mut rng, Some(&coded));
        blocks.extend(coded.blocks);
        bursts.push(TetraBurstTruth {
            start_s: (SPAN + 1 + i * TETRA_SLOT_SYMBOLS) as f64,
            kind: match kind {
                "sb" => "SB",
                "ndb" => "NDB",
                _ => "NDB_SF",
            },
            bits: bits.clone(),
        });
        dibits.extend(bits.chunks(2).map(|c| c[0] << 1 | c[1]));

        let t_kind = pattern[i % pattern.len()].as_str();
        let markers = [
            upper.other_traffic(1),
            upper.other_traffic(2),
            upper.other_traffic(3),
            upper.other_traffic(4),
        ];
        let (t_coded, t_kind) = traffic_carrier_coded_burst(
            t_kind,
            i,
            cell,
            &traffic_cell,
            &mut t_rng,
            &markers,
            &mut t_voice,
        );
        let t_bits = burst_bits(t_kind, &mut t_rng, Some(&t_coded));
        t_blocks.extend(t_coded.blocks);
        t_bursts.push(TetraBurstTruth {
            start_s: (SPAN + 1 + i * TETRA_SLOT_SYMBOLS) as f64,
            kind: match t_kind {
                "sb" => "SB",
                "ndb" => "NDB",
                _ => "NDB_SF",
            },
            bits: t_bits.clone(),
        });
        t_dibits.extend(t_bits.chunks(2).map(|c| c[0] << 1 | c[1]));
    }
    let (sdus, calls, segments) = {
        upper.finish();
        (upper.sdus, upper.calls_done, upper.segments)
    };
    let main = TetraTx {
        dibits,
        bursts,
        blocks,
        sdus,
        calls,
        segments,
    };
    let traffic = TetraTx {
        dibits: t_dibits,
        bursts: t_bursts,
        blocks: t_blocks,
        sdus: Vec::new(),
        calls: Vec::new(),
        segments: Vec::new(),
    };
    TetraTrunk {
        main,
        traffic: vec![(traffic_carrier, traffic)],
    }
}

/// Encodes the blocks of the burst of a traffic carrier (multi-carrier trunking): BSCH and
/// BNCH with the cell for the synchronization, traffic AACH with the usage marker on the
/// assigned timeslots and TCH blocks with the voice. No call control: that is on the main
/// carrier.
fn traffic_carrier_coded_burst<'a>(
    kind: &'a str,
    i: usize,
    cell: &TetraCell,
    traffic_cell: &TetraCell,
    rng: &mut Rng,
    markers: &[Option<u8>; 4],
    voice: &mut VoiceSource,
) -> (Coded, &'a str) {
    let t = tdma_after((cell.tn, cell.fn_, cell.mn), i);
    let f18 = t.1 == 18;
    let bnch = f18 && i32::from(t.0) == 4 - (i32::from(t.2) + 3) % 4;
    let colour = |n| tetra_codes::scrambling(cell.mcc, cell.mnc, cell.colour_code, n);
    let mut blocks = Vec::new();
    let mut truth = |channel, half, info: &[u8]| {
        blocks.push(TetraBlockTruth {
            burst: i,
            channel,
            half,
            time: t,
            info: info.to_vec(),
        });
    };
    let traffic = if f18 {
        None
    } else {
        markers[usize::from(t.0 - 1)]
    };
    // AACH: traffic with the marker, otherwise common control or not assigned.
    let mut aach = Vec::with_capacity(14);
    if let Some(m) = traffic {
        push_field(&mut aach, 0b11, 2);
        push_field(&mut aach, u64::from(m), 6);
        aach.extend(random_bits(rng, 6));
    } else {
        match rng.next_u64() % 3 {
            0 => push_field(&mut aach, 0b11, 2),
            1 => push_field(&mut aach, 0b00, 2),
            _ => push_field(&mut aach, 0b01, 2),
        }
        if !f18 && aach[..2] != [0, 0] {
            push_field(&mut aach, rng.next_u64() % 4, 6);
        } else {
            aach.extend(random_bits(rng, 6));
        }
        aach.extend(random_bits(rng, 6));
    }
    truth("AACH", 0, &aach);
    let bbk = tetra_codes::encode_bbk(&aach, &colour(30));
    let kind = if traffic.is_some() { "ndb" } else { kind };
    let parts = if kind == "sb" {
        let sync = sync_pdu(traffic_cell, t, rng);
        let bsch = tetra_codes::encode(&sync, 11, &tetra_codes::scrambling(0, 0, 0, 120));
        let b2 = if bnch {
            sysinfo_pdu(traffic_cell, rng)
        } else {
            null_pdu(124)
        };
        let coded = tetra_codes::encode(&b2, 101, &colour(216));
        blocks.insert(
            0,
            TetraBlockTruth {
                burst: i,
                channel: "BSCH",
                half: 0,
                time: t,
                info: sync,
            },
        );
        blocks.push(TetraBlockTruth {
            burst: i,
            channel: if bnch { "BNCH" } else { "SCH/HD" },
            half: 0,
            time: t,
            info: b2,
        });
        vec![bsch, bbk, coded]
    } else if kind == "ndb_sf" {
        let mut parts = vec![bbk];
        for half in [1u8, 2] {
            let is_bnch = half == 2 && bnch;
            let info = if is_bnch {
                sysinfo_pdu(traffic_cell, rng)
            } else {
                null_pdu(124)
            };
            parts.push(tetra_codes::encode(&info, 101, &colour(216)));
            blocks.push(TetraBlockTruth {
                burst: i,
                channel: if is_bnch { "BNCH" } else { "SCH/HD" },
                half,
                time: t,
                info,
            });
        }
        parts
    } else if traffic.is_some() {
        // Full traffic slot: TCH with the voice.
        blocks.push(TetraBlockTruth {
            burst: i,
            channel: "TCH",
            half: 0,
            time: t,
            info: Vec::new(),
        });
        let c = colour(432);
        let d = voice.full();
        let b: Vec<u8> = d.iter().zip(&c).map(|(a, b)| a ^ b).collect();
        vec![bbk, b[..216].to_vec(), b[216..].to_vec()]
    } else {
        // Empty control: SCH/F.
        let info = null_pdu(268);
        let coded = tetra_codes::encode(&info, 103, &colour(432));
        blocks.push(TetraBlockTruth {
            burst: i,
            channel: "SCH/F",
            half: 0,
            time: t,
            info,
        });
        vec![bbk, coded[..216].to_vec(), coded[216..].to_vec()]
    };
    (Coded { parts, blocks }, kind)
}

/// Root-raised-cosine pulse, with the time in symbols.
fn rrc(t: f64, beta: f64) -> f64 {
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

/// Complex envelope of a transmission in time.
pub struct TetraWave {
    /// Constellation symbols (the first is the phase reference).
    symbols: Vec<(f64, f64)>,
    period: f64,
    table: Vec<f64>,
}

impl TetraWave {
    pub fn new(tx: &TetraTx, clock_ppm: f64) -> Self {
        let mut phase = 0i32;
        let mut symbols = vec![(1.0, 0.0)];
        for &d in &tx.dibits {
            phase = (phase + bits_phase(d >> 1, d & 1)).rem_euclid(8);
            let a = f64::from(phase) * PI / 4.0;
            symbols.push((a.cos(), a.sin()));
        }
        let n = 2 * SPAN * TABLE_STEPS + 1;
        let mut table: Vec<f64> = (0..n)
            .map(|i| rrc(i as f64 / TABLE_STEPS as f64 - SPAN as f64, TETRA_ROLLOFF))
            .collect();
        table.push(0.0);
        TetraWave {
            symbols,
            period: 1.0 / (TETRA_BAUD * (1.0 + clock_ppm * 1e-6)),
            table,
        }
    }

    /// Duration in seconds, with the filter tails.
    pub fn duration_s(&self) -> f64 {
        (self.symbols.len() + 2 * SPAN) as f64 * self.period
    }

    /// Complex envelope at the instant `t` from the start of the transmission (the reference
    /// symbol has its centre at `SPAN` symbols).
    pub fn at(&self, t: f64) -> (f64, f64) {
        let x = t / self.period - SPAN as f64;
        let k0 = x.floor() as i64;
        let (mut re, mut im) = (0.0, 0.0);
        for k in k0 - SPAN as i64..=k0 + SPAN as i64 + 1 {
            let Some(&(a, b)) = usize::try_from(k).ok().and_then(|k| self.symbols.get(k)) else {
                continue;
            };
            let pos = (x - k as f64 + SPAN as f64) * TABLE_STEPS as f64;
            if pos < 0.0 || pos >= (self.table.len() - 1) as f64 {
                continue;
            }
            let i = pos as usize;
            let w = pos - i as f64;
            let g = self.table[i] * (1.0 - w) + self.table[i + 1] * w;
            re += g * a;
            im += g * b;
        }
        (re, im)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bursts_have_their_fields_in_place() {
        let tx = tetra_transmission(8, &[], 1);
        assert_eq!(tx.bursts.len(), 8);
        assert_eq!(tx.dibits.len(), 8 * TETRA_SLOT_SYMBOLS);
        let sb = &tx.bursts[0];
        assert_eq!(sb.kind, "SB");
        assert_eq!(&sb.bits[214..252], &TRAINING_Y);
        assert_eq!(&sb.bits[14..22], &[1; 8]);
        assert_eq!(&sb.bits[22..86], &[0; 64]);
        let split = &tx.bursts[1];
        assert_eq!(split.kind, "NDB_SF");
        assert_eq!(&split.bits[244..266], &TRAINING_P);
        assert_eq!(&tx.bursts[2].bits[244..266], &TRAINING_N);
        for b in &tx.bursts {
            assert_eq!(&b.bits[..12], &TRAINING_Q[10..]);
            assert_eq!(&b.bits[500..], &TRAINING_Q[..10]);
        }
    }

    #[test]
    fn phase_adjustment_closes_the_phase() {
        let tx = tetra_transmission(4, &[], 9);
        for b in &tx.bursts {
            let (a, c) = if b.kind == "SB" {
                ((7, 108), (109, 250))
            } else {
                ((7, 122), (123, 250))
            };
            // From the phase bits symbol (7, then 250) to the last of the run: multiple of 2π.
            for (n1, n2) in [a, c] {
                let sum: i32 = (n1..=n2)
                    .map(|n| bits_phase(b.bits[2 * (n - 1)], b.bits[2 * (n - 1) + 1]))
                    .sum();
                assert_eq!(sum.rem_euclid(8), 0, "{} {n1}-{n2}", b.kind);
            }
        }
    }

    #[test]
    fn waveform_has_unit_power() {
        let tx = tetra_transmission(2, &[], 3);
        let wave = TetraWave::new(&tx, 0.0);
        let power: f64 = (0..2000)
            .map(|i| {
                let (a, b) = wave.at(60.0 / TETRA_BAUD + i as f64 / (4.0 * TETRA_BAUD));
                a * a + b * b
            })
            .sum::<f64>()
            / 2000.0;
        assert!((power - 1.0).abs() < 0.1, "power {power}");
    }

    #[test]
    fn traffic_calls_fill_their_timeslots() {
        let cell = TetraCell {
            mcc: 999,
            mnc: 999,
            colour_code: 37,
            location_area: 21,
            main_carrier: 2890,
            band: 4,
            system_code: 3,
            tn: 1,
            fn_: 10,
            mn: 5,
            hyperframe: 0,
        };
        let tx = tetra_cell_transmission(400, &[], 42, Some(&cell), true);
        assert!(tx.segments.len() >= 5, "{}", tx.segments.len());
        let mut tch = 0;
        for s in &tx.segments {
            assert!((2..=4).contains(&s.tn) && s.marker >= 4, "{s:?}");
            assert!(s.call.is_some() && s.ssi.is_some(), "{s:?}");
            assert_eq!(s.tch.len() as u32, s.full + s.halves);
            tch += s.tch.len();
        }
        // The traffic only on timeslots 2-4 outside frame 18, in the normal bursts: full
        // slots in the NDBs, the first half slot stolen in the NDB_SFs.
        let mut stolen = 0;
        for b in &tx.blocks {
            let kind = tx.bursts[b.burst].kind;
            match (b.channel, b.half) {
                ("TCH", 0) => assert_eq!(kind, "NDB"),
                ("TCH", 2) | ("STCH", _) => assert_eq!(kind, "NDB_SF"),
                _ => continue,
            }
            assert!(b.time.0 >= 2 && b.time.1 != 18, "{b:?}");
            stolen += usize::from(b.channel == "STCH");
        }
        assert!(stolen > 0);
        let in_calls: u32 = tx.calls.iter().map(|c| c.tch_full + c.tch_halves).sum();
        assert_eq!(in_calls as usize, tch);
        assert!(tx.calls.iter().any(|c| c.transmissions > 1));
        // Without the traffic calls, no slot stealing.
        let tx = tetra_cell_transmission(400, &[], 42, Some(&cell), false);
        assert!(!tx.blocks.iter().any(|b| b.channel == "STCH"));
    }

    #[test]
    fn trunk_transmits_the_other_carrier_calls() {
        let cell = TetraCell {
            mcc: 999,
            mnc: 999,
            colour_code: 37,
            location_area: 21,
            main_carrier: 2890,
            band: 4,
            system_code: 3,
            tn: 1,
            fn_: 10,
            mn: 5,
            hyperframe: 0,
        };
        let trunk = tetra_trunk_transmission(500, &[], 43, &cell);
        // A single traffic carrier, the one following the main one.
        assert_eq!(trunk.traffic.len(), 1);
        assert_eq!(trunk.traffic[0].0, 2891);
        // The traffic carrier really carries TCH blocks (the voice of the calls assigned to
        // another carrier) and synchronization bursts for the lock.
        let tx = &trunk.traffic[0].1;
        assert!(
            tx.blocks.iter().any(|b| b.channel == "TCH"),
            "{:?}",
            tx.blocks
        );
        assert!(tx.bursts.iter().any(|b| b.kind == "SB"));
        // The TCHs of the traffic carrier are on timeslots 2-4, outside frame 18.
        for b in &tx.blocks {
            if b.channel == "TCH" {
                assert!((2..=4).contains(&b.time.0) && b.time.1 != 18, "{b:?}");
            }
        }
        // The main carrier reports allocations on another carrier (carrier 2891) and the
        // traffic segments remain those of the main carrier alone.
        let main = &trunk.main;
        assert!(
            main.sdus
                .iter()
                .any(|s| s.chan_alloc.is_some_and(|(_, carrier)| carrier == 2891)),
            "no allocation on carrier 2891"
        );
        assert!(
            main.calls.iter().any(|c| c.transmissions == 0),
            "{:?}",
            main.calls
        );
    }
}
