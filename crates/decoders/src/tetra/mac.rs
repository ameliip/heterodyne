//! TETRA downlink lower MAC: from the bursts to the blocks of the logical channels (BSCH,
//! AACH, BNCH, SCH/HD, SCH/F), with the TDMA time and the cell read from the BSCH.
//!
//! The BSCH has fixed scrambling; all the other blocks use the extended colour code of the
//! cell (MCC, MNC and colour), which comes from the BSCH itself: the bursts preceding the
//! first BSCH are kept aside and decoded as soon as it arrives.

use super::burst::{Burst, BurstKind};
use super::coding::{
    BSCH, BSCH_SCRAMBLING, Decoded, FULL_SLOT, HALF_SLOT, bits_value, decode_block, descramble,
    extended_colour_code, rm_decode,
};
use super::pdu::{AccessAssign, MacPdu, SyncPdu, TdmaTime};

/// Positions (in bits from the start of the burst) of the blocks.
const SB_BSCH_AT: usize = 94;
const SB_BBK_AT: usize = 252;
const SB_BLOCK2_AT: usize = 282;
const NDB_BLOCK1_AT: usize = 14;
const NDB_BBK1_AT: usize = 230;
const NDB_BBK2_AT: usize = 266;
const NDB_BLOCK2_AT: usize = 282;

/// Bursts kept aside waiting for the first BSCH.
const MAX_PENDING: usize = 16;

/// Logical channel of a block.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Channel {
    Bsch,
    Aach,
    Bnch,
    SchHd,
    SchF,
    /// Half slot stolen from traffic (19.4.4): decoded like the SCH/HD.
    Stch,
    /// Traffic (according to the AACH): full slot, or the second half slot of a burst with
    /// the first stolen. Not decoded here: the bits are only descrambled.
    Tch,
}

impl Channel {
    pub fn label(self) -> &'static str {
        match self {
            Channel::Bsch => "BSCH",
            Channel::Aach => "AACH",
            Channel::Bnch => "BNCH",
            Channel::SchHd => "SCH/HD",
            Channel::SchF => "SCH/F",
            Channel::Stch => "STCH",
            Channel::Tch => "TCH",
        }
    }
}

/// Decoded content of a block (only with the right CRC, or Reed-Muller).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Content {
    Sync(SyncPdu),
    AccessAssign(AccessAssign),
    Mac(MacPdu),
}

impl Content {
    pub fn summary(&self) -> String {
        match self {
            Content::Sync(s) => s.summary(),
            Content::AccessAssign(a) => a.summary(),
            Content::Mac(m) => m.summary(),
        }
    }
}

/// A block of a burst.
#[derive(Debug, Clone, PartialEq)]
pub struct MacBlock {
    /// Instant of the burst, in seconds.
    pub at_s: f64,
    /// Timeslot counted from lock (as in [`Burst::slot`]).
    pub slot: u64,
    /// TDMA time, from the BSCH (also for bursts that arrived earlier).
    pub time: Option<TdmaTime>,
    pub channel: Channel,
    /// 1 or 2 for the half slots of the normal burst, 0 for the others.
    pub half: u8,
    /// CRC (or Reed-Muller decoding) succeeded; always false for traffic.
    pub ok: bool,
    /// Corrected bits: by the Viterbi, or by the Reed-Muller for the AACH.
    pub corrected: u32,
    /// Type 1 bits (empty if not decoded); for traffic the descrambled bits
    /// (432 for the full slot, 216 for the half slot), as osmo-tetra writes them.
    pub info: Vec<u8>,
    /// For traffic, the ACCESS-ASSIGN of the slot (with the usage marker).
    pub content: Option<Content>,
}

/// The cell, from the BSCH: network identity and the other SYNC fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cell {
    pub mcc: u16,
    pub mnc: u16,
    pub colour_code: u8,
    pub system_code: u8,
    /// Extended colour code (MCC, MNC and colour), used for descrambling.
    pub extended_colour_code: u32,
    pub sharing_mode: u8,
    pub reserved_frames: u8,
    /// DTX on the user plane.
    pub u_plane_dtx: bool,
    /// Extended use of frame 18.
    pub frame18_extension: bool,
    /// Neighbour cell broadcast indication.
    pub neighbour_broadcast: u8,
    /// Cell service level.
    pub cell_service_level: u8,
    /// Late entry.
    pub late_entry: bool,
}

impl Cell {
    /// True if the cell identity (`mcc`, `mnc`, colour and system code) is the same.
    pub fn same_identity(&self, other: &Cell) -> bool {
        self.mcc == other.mcc
            && self.mnc == other.mnc
            && self.colour_code == other.colour_code
            && self.system_code == other.system_code
    }

    /// True if the declared network (`mcc`/`mnc`) is that of this cell; `None` if the source
    /// does not declare it. The SYSINFO does not carry MCC/MNC (the identity comes from the
    /// BSCH), so the comparison applies to the neighbour cells of the D-NWRK-BROADCAST.
    pub fn same_network(&self, mcc: Option<u16>, mnc: Option<u16>) -> Option<bool> {
        match (mcc, mnc) {
            (Some(mcc), Some(mnc)) => Some(self.mcc == mcc && self.mnc == mnc),
            _ => None,
        }
    }
}

/// Lower MAC counters.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MacStats {
    pub bsch: u64,
    pub bsch_ok: u64,
    pub aach: u64,
    pub aach_ok: u64,
    pub aach_corrected: u64,
    pub half_slots: u64,
    pub half_slots_ok: u64,
    pub full_slots: u64,
    pub full_slots_ok: u64,
    /// Full traffic slots.
    pub traffic: u64,
    /// Traffic half slots (the first stolen) and stolen half slots (STCH), read.
    pub traffic_halves: u64,
    pub stolen: u64,
    pub stolen_ok: u64,
    /// Bits corrected by the Viterbi in the blocks with the right CRC, and bits of those
    /// blocks.
    pub corrected: u64,
    pub coded_bits: u64,
    /// BSCHs whose time is not the one expected from the previous BSCH.
    pub time_mismatches: u64,
    /// BSCHs with a cell different from the previous one.
    pub cell_changes: u64,
    /// Bursts lost because they arrived too early for the first BSCH, or without any BSCH.
    pub undecoded: u64,
    /// MAC PDUs by name (in order of first appearance).
    pub pdus: Vec<(&'static str, u64)>,
}

impl MacStats {
    fn count_pdu(&mut self, name: &'static str) {
        match self.pdus.iter_mut().find(|(n, _)| *n == name) {
            Some((_, c)) => *c += 1,
            None => self.pdus.push((name, 1)),
        }
    }
}

/// Downlink lower MAC of a carrier.
#[derive(Debug, Default)]
pub struct LowerMac {
    cell: Option<Cell>,
    code: u32,
    /// Last good BSCH: timeslot and time.
    reference: Option<(u64, TdmaTime)>,
    pending: Vec<Burst>,
    stats: MacStats,
    sysinfo: Option<super::pdu::SysInfo>,
}

impl LowerMac {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn cell(&self) -> Option<Cell> {
        self.cell
    }

    /// The last SYSINFO read.
    pub fn sysinfo(&self) -> Option<super::pdu::SysInfo> {
        self.sysinfo
    }

    pub fn stats(&self) -> &MacStats {
        &self.stats
    }

    fn time_of(&self, slot: u64) -> Option<TdmaTime> {
        self.reference
            .map(|(s, t)| t.advance(slot as i64 - s as i64))
    }

    /// Decodes a burst and queues its blocks.
    pub fn push(&mut self, burst: &Burst, out: &mut Vec<MacBlock>) {
        if burst.kind == BurstKind::Sync {
            let bsch = self.bsch(burst);
            let found = bsch.ok;
            out.push(bsch);
            if found && !self.pending.is_empty() {
                for b in std::mem::take(&mut self.pending) {
                    self.rest(&b, out);
                }
            }
        }
        if self.cell.is_none() {
            if self.pending.len() == MAX_PENDING {
                self.pending.remove(0);
                self.stats.undecoded += 1;
            }
            self.pending.push(burst.clone());
            return;
        }
        self.rest(burst, out);
    }

    /// End of the stream: the bursts without any BSCH stay undecoded.
    pub fn finish(&mut self) {
        self.stats.undecoded += self.pending.len() as u64;
        self.pending.clear();
    }

    fn block(&self, burst: &Burst, channel: Channel, half: u8, d: Decoded) -> MacBlock {
        MacBlock {
            at_s: burst.at_s,
            slot: burst.slot,
            time: self.time_of(burst.slot),
            channel,
            half,
            ok: d.crc_ok,
            corrected: d.corrected,
            info: d.info,
            content: None,
        }
    }

    fn bsch(&mut self, burst: &Burst) -> MacBlock {
        let d = decode_block(
            BSCH,
            &burst.bits[SB_BSCH_AT..SB_BSCH_AT + BSCH.coded_bits],
            BSCH_SCRAMBLING,
        );
        self.stats.bsch += 1;
        let ok = d.crc_ok;
        let corrected = d.corrected;
        let sync = ok.then(|| SyncPdu::parse(&d.info)).flatten();
        if let Some(s) = sync.filter(|s| s.time.valid()) {
            self.stats.bsch_ok += 1;
            self.stats.corrected += u64::from(corrected);
            self.stats.coded_bits += BSCH.coded_bits as u64;
            if self.time_of(burst.slot).is_some_and(|t| t != s.time) {
                self.stats.time_mismatches += 1;
            }
            let cell = Cell {
                mcc: s.mcc,
                mnc: s.mnc,
                colour_code: s.colour_code,
                system_code: s.system_code,
                extended_colour_code: extended_colour_code(s.mcc, s.mnc, s.colour_code),
                sharing_mode: s.sharing_mode,
                reserved_frames: s.reserved_frames,
                u_plane_dtx: s.u_plane_dtx,
                frame18_extension: s.frame18_extension,
                neighbour_broadcast: s.neighbour_broadcast,
                cell_service_level: s.cell_service_level,
                late_entry: s.late_entry,
            };
            if self.cell.is_some_and(|c| !c.same_identity(&cell)) {
                self.stats.cell_changes += 1;
            }
            self.cell = Some(cell);
            self.code = cell.extended_colour_code;
            self.reference = Some((burst.slot, s.time));
        }
        let mut block = self.block(burst, Channel::Bsch, 0, d);
        block.ok = sync.is_some_and(|s| s.time.valid());
        block.content = sync.map(Content::Sync);
        block
    }

    /// AACH, then the control blocks of the burst.
    fn rest(&mut self, burst: &Burst, out: &mut Vec<MacBlock>) {
        let b = &burst.bits;
        let bbk: Vec<u8> = match burst.kind {
            BurstKind::Sync => b[SB_BBK_AT..SB_BBK_AT + 30].to_vec(),
            _ => [
                &b[NDB_BBK1_AT..NDB_BBK1_AT + 14],
                &b[NDB_BBK2_AT..NDB_BBK2_AT + 16],
            ]
            .concat(),
        };
        let time = self.time_of(burst.slot);
        let word = bits_value(&descramble(&bbk, self.code));
        self.stats.aach += 1;
        let aach = rm_decode(word).map(|(info, errors)| {
            (
                AccessAssign::parse(info, time.is_some_and(|t| t.fn_ == 18)),
                info,
                errors,
            )
        });
        let traffic = aach.is_some_and(|(a, _, _)| a.traffic());
        out.push(MacBlock {
            at_s: burst.at_s,
            slot: burst.slot,
            time,
            channel: Channel::Aach,
            half: 0,
            ok: aach.is_some(),
            corrected: aach.map_or(0, |(_, _, e)| e),
            info: aach.map_or(Vec::new(), |(_, i, _)| {
                (0..14).map(|k| (i >> (13 - k) & 1) as u8).collect()
            }),
            content: aach.map(|(a, _, _)| Content::AccessAssign(a)),
        });
        if let Some((_, _, e)) = aach {
            self.stats.aach_ok += 1;
            self.stats.aach_corrected += u64::from(e);
        }

        let half = |at: usize| &b[at..at + HALF_SLOT.coded_bits];
        match burst.kind {
            BurstKind::Sync => {
                let channel = if time.is_some_and(TdmaTime::is_bnch) {
                    Channel::Bnch
                } else {
                    Channel::SchHd
                };
                let d = decode_block(HALF_SLOT, half(SB_BLOCK2_AT), self.code);
                self.control(burst, channel, 0, d, out);
            }
            BurstKind::NormalSplit if traffic => {
                // Slot stealing (19.4.4, as in osmo-tetra): the first half slot is stolen;
                // the second is too if a MAC-RESOURCE of the first says so (length 62),
                // otherwise it is traffic.
                let d = decode_block(HALF_SLOT, half(NDB_BLOCK1_AT), self.code);
                let second = d.crc_ok && super::upper::second_half_stolen(&d.info);
                self.control(burst, Channel::Stch, 1, d, out);
                if second {
                    let d = decode_block(HALF_SLOT, half(NDB_BLOCK2_AT), self.code);
                    self.control(burst, Channel::Stch, 2, d, out);
                } else {
                    self.stats.traffic_halves += 1;
                    out.push(self.traffic(burst, 2, half(NDB_BLOCK2_AT), aach));
                }
            }
            BurstKind::NormalSplit => {
                for (n, at) in [(1, NDB_BLOCK1_AT), (2, NDB_BLOCK2_AT)] {
                    // The BNCH can also be in the second half slot of a normal burst.
                    let channel = if n == 2 && time.is_some_and(TdmaTime::is_bnch) {
                        Channel::Bnch
                    } else {
                        Channel::SchHd
                    };
                    let d = decode_block(HALF_SLOT, half(at), self.code);
                    self.control(burst, channel, n, d, out);
                }
            }
            BurstKind::Normal if traffic => {
                self.stats.traffic += 1;
                let both = [half(NDB_BLOCK1_AT), half(NDB_BLOCK2_AT)].concat();
                out.push(self.traffic(burst, 0, &both, aach));
            }
            BurstKind::Normal => {
                let both = [half(NDB_BLOCK1_AT), half(NDB_BLOCK2_AT)].concat();
                let d = decode_block(FULL_SLOT, &both, self.code);
                self.control(burst, Channel::SchF, 0, d, out);
            }
        }
    }

    /// A traffic block: the descrambled bits, with the ACCESS-ASSIGN of the slot.
    fn traffic(
        &self,
        burst: &Burst,
        half: u8,
        type5: &[u8],
        aach: Option<(AccessAssign, u16, u32)>,
    ) -> MacBlock {
        MacBlock {
            at_s: burst.at_s,
            slot: burst.slot,
            time: self.time_of(burst.slot),
            channel: Channel::Tch,
            half,
            ok: false,
            corrected: 0,
            info: descramble(type5, self.code),
            content: aach.map(|(a, _, _)| Content::AccessAssign(a)),
        }
    }

    fn control(
        &mut self,
        burst: &Burst,
        channel: Channel,
        half: u8,
        d: Decoded,
        out: &mut Vec<MacBlock>,
    ) {
        let full = channel == Channel::SchF;
        let stolen = channel == Channel::Stch;
        let coding = if full { FULL_SLOT } else { HALF_SLOT };
        if full {
            self.stats.full_slots += 1;
        } else if stolen {
            self.stats.stolen += 1;
        } else {
            self.stats.half_slots += 1;
        }
        let mut block = self.block(burst, channel, half, d);
        if block.ok {
            if full {
                self.stats.full_slots_ok += 1;
            } else if stolen {
                self.stats.stolen_ok += 1;
            } else {
                self.stats.half_slots_ok += 1;
            }
            self.stats.corrected += u64::from(block.corrected);
            self.stats.coded_bits += coding.coded_bits as u64;
            let pdu = MacPdu::parse(&block.info);
            self.stats.count_pdu(pdu.name());
            if let MacPdu::SysInfo(s) = pdu {
                self.sysinfo = Some(s);
            }
            block.content = Some(Content::Mac(pdu));
        }
        out.push(block);
    }
}

#[cfg(test)]
mod tests {
    use super::super::burst::{SLOT_BITS, TRAINING_N, TRAINING_P, TRAINING_Y};
    use super::super::coding::{encode_block, rm_encode};
    use super::*;

    fn bits_of(v: u64, n: usize) -> Vec<u8> {
        (0..n).map(|k| (v >> (n - 1 - k) & 1) as u8).collect()
    }

    fn sync_info(cc: u8, time: TdmaTime, mcc: u16, mnc: u16) -> Vec<u8> {
        let mut b = bits_of(3, 4);
        b.extend(bits_of(u64::from(cc), 6));
        b.extend(bits_of(u64::from(time.tn - 1), 2));
        b.extend(bits_of(u64::from(time.fn_), 5));
        b.extend(bits_of(u64::from(time.mn), 6));
        b.extend([0; 8]);
        b.extend(bits_of(u64::from(mcc), 10));
        b.extend(bits_of(u64::from(mnc), 14));
        b.extend([0; 5]);
        b
    }

    fn null_pdu() -> Vec<u8> {
        let mut b = bits_of(0b0000_0000_0001_0000, 16);
        b.resize(124, 0);
        b
    }

    /// Bursts with real blocks, cell colour code 999/999/37.
    fn burst(kind: BurstKind, slot: u64, time: TdmaTime, aach: u16) -> Burst {
        let code = extended_colour_code(999, 999, 37);
        let mut bits = vec![0u8; SLOT_BITS];
        let bbk = rm_encode(aach);
        let bbk: Vec<u8> = descramble(&bits_of(u64::from(bbk), 30), code);
        match kind {
            BurstKind::Sync => {
                let s = encode_block(BSCH, &sync_info(37, time, 999, 999), 0);
                bits[SB_BSCH_AT..SB_BSCH_AT + 120].copy_from_slice(&s);
                bits[214..252].copy_from_slice(&TRAINING_Y);
                bits[SB_BBK_AT..SB_BBK_AT + 30].copy_from_slice(&bbk);
                let b2 = encode_block(HALF_SLOT, &null_pdu(), code);
                bits[SB_BLOCK2_AT..SB_BLOCK2_AT + 216].copy_from_slice(&b2);
            }
            _ => {
                bits[NDB_BBK1_AT..NDB_BBK1_AT + 14].copy_from_slice(&bbk[..14]);
                bits[NDB_BBK2_AT..NDB_BBK2_AT + 16].copy_from_slice(&bbk[14..]);
                if kind == BurstKind::Normal {
                    bits[244..266].copy_from_slice(&TRAINING_N);
                    let mut info = null_pdu();
                    info.resize(268, 0);
                    let f = encode_block(FULL_SLOT, &info, code);
                    bits[NDB_BLOCK1_AT..NDB_BLOCK1_AT + 216].copy_from_slice(&f[..216]);
                    bits[NDB_BLOCK2_AT..NDB_BLOCK2_AT + 216].copy_from_slice(&f[216..]);
                } else {
                    bits[244..266].copy_from_slice(&TRAINING_P);
                    let h = encode_block(HALF_SLOT, &null_pdu(), code);
                    bits[NDB_BLOCK1_AT..NDB_BLOCK1_AT + 216].copy_from_slice(&h);
                    bits[NDB_BLOCK2_AT..NDB_BLOCK2_AT + 216].copy_from_slice(&h);
                }
            }
        }
        Burst {
            at_s: slot as f64 * 255.0 / 18_000.0,
            kind,
            training_errors: 0,
            freq_field_errors: None,
            slot,
            bits,
        }
    }

    #[test]
    fn bursts_before_the_first_bsch_are_decoded_with_its_time() {
        let t0 = TdmaTime {
            tn: 1,
            fn_: 5,
            mn: 7,
        };
        let mut mac = LowerMac::new();
        let mut out = Vec::new();
        mac.push(
            &burst(BurstKind::NormalSplit, 10, t0, 0b00_001001_001001),
            &mut out,
        );
        mac.push(
            &burst(BurstKind::Normal, 11, t0.advance(1), 0b11_000000_000000),
            &mut out,
        );
        assert!(out.is_empty());
        mac.push(
            &burst(BurstKind::Sync, 12, t0.advance(2), 0b11_000000_000000),
            &mut out,
        );
        mac.push(
            &burst(BurstKind::Normal, 13, t0.advance(3), 0b01_000101_001001),
            &mut out,
        );
        let cell = mac.cell().unwrap();
        assert_eq!((cell.mcc, cell.mnc, cell.colour_code), (999, 999, 37));
        assert_eq!(
            cell.extended_colour_code,
            extended_colour_code(999, 999, 37)
        );
        assert_eq!((cell.sharing_mode, cell.reserved_frames), (0, 0));
        assert!(!cell.u_plane_dtx && !cell.frame18_extension && !cell.late_entry);
        assert_eq!(cell.cell_service_level, 0);
        assert_eq!(cell.same_network(Some(999), Some(999)), Some(true));
        assert_eq!(cell.same_network(Some(999), Some(998)), Some(false));
        assert_eq!(cell.same_network(None, Some(999)), None);
        let mut other = cell;
        other.sharing_mode = 3;
        other.late_entry = true;
        assert!(
            cell.same_identity(&other),
            "SYNC details are not a cell change"
        );
        other.mnc = 102;
        assert!(!cell.same_identity(&other));
        let labels: Vec<(u64, &str, bool)> = out
            .iter()
            .map(|b| (b.slot, b.channel.label(), b.ok))
            .collect();
        assert_eq!(
            labels,
            [
                (12, "BSCH", true),
                (10, "AACH", true),
                (10, "SCH/HD", true),
                (10, "SCH/HD", true),
                (11, "AACH", true),
                (11, "SCH/F", true),
                (12, "AACH", true),
                (12, "SCH/HD", true),
                (13, "AACH", true),
                (13, "TCH", false),
            ]
        );
        assert_eq!(out[1].time, Some(t0));
        assert_eq!(out[9].time, Some(t0.advance(3)));
        let s = mac.stats();
        assert_eq!(
            (s.bsch_ok, s.aach_ok, s.half_slots_ok, s.full_slots_ok),
            (1, 4, 3, 1)
        );
        assert_eq!((s.traffic, s.time_mismatches, s.corrected), (1, 0, 0));
        assert_eq!(s.pdus, [("MAC-RESOURCE null", 4)]);
    }

    /// Split normal burst with the two given half slots.
    fn split(slot: u64, time: TdmaTime, aach: u16, info1: &[u8], info2: &[u8]) -> Burst {
        let code = extended_colour_code(999, 999, 37);
        let mut b = burst(BurstKind::NormalSplit, slot, time, aach);
        let h1 = encode_block(HALF_SLOT, info1, code);
        let h2 = encode_block(HALF_SLOT, info2, code);
        b.bits[NDB_BLOCK1_AT..NDB_BLOCK1_AT + 216].copy_from_slice(&h1);
        b.bits[NDB_BLOCK2_AT..NDB_BLOCK2_AT + 216].copy_from_slice(&h2);
        b
    }

    #[test]
    fn slot_stealing_on_a_traffic_slot() {
        let t0 = TdmaTime {
            tn: 1,
            fn_: 1,
            mn: 1,
        };
        let code = extended_colour_code(999, 999, 37);
        let mut mac = LowerMac::new();
        let mut out = Vec::new();
        mac.push(&burst(BurstKind::Sync, 0, t0, 0), &mut out);
        // TN 2, traffic with marker 5: the first half slot is stolen (a null PDU),
        // the second is traffic.
        let b = split(
            1,
            t0.advance(1),
            0b11_000101_000000,
            &null_pdu(),
            &null_pdu(),
        );
        out.clear();
        mac.push(&b, &mut out);
        let labels: Vec<(&str, u8, bool)> = out
            .iter()
            .map(|b| (b.channel.label(), b.half, b.ok))
            .collect();
        assert_eq!(
            labels,
            [("AACH", 0, true), ("STCH", 1, true), ("TCH", 2, false)]
        );
        assert_eq!(
            out[2].info,
            descramble(&b.bits[NDB_BLOCK2_AT..NDB_BLOCK2_AT + 216], code)
        );
        assert!(
            matches!(out[2].content, Some(Content::AccessAssign(a)) if a.dl_usage_marker() == Some(5))
        );
        // A MAC-RESOURCE with length 62: the second one is stolen too.
        let mut stolen = vec![0u8; 124];
        stolen[2] = 1; // padding
        stolen[7..13].copy_from_slice(&[1, 1, 1, 1, 1, 0]);
        stolen[13..16].copy_from_slice(&[0, 0, 1]);
        stolen[40] = 1;
        let b = split(5, t0.advance(5), 0b11_000101_000000, &stolen, &null_pdu());
        out.clear();
        mac.push(&b, &mut out);
        let labels: Vec<(&str, u8)> = out.iter().map(|b| (b.channel.label(), b.half)).collect();
        assert_eq!(labels, [("AACH", 0), ("STCH", 1), ("STCH", 2)]);
        // A full traffic slot: the 432 descrambled bits.
        let mut full = burst(BurstKind::Normal, 9, t0.advance(9), 0b11_000101_000000);
        full.bits[20] ^= 1;
        out.clear();
        mac.push(&full, &mut out);
        assert_eq!(out[1].channel, Channel::Tch);
        let both = [
            &full.bits[NDB_BLOCK1_AT..NDB_BLOCK1_AT + 216],
            &full.bits[NDB_BLOCK2_AT..NDB_BLOCK2_AT + 216],
        ]
        .concat();
        assert_eq!(out[1].info, descramble(&both, code));
        let s = mac.stats();
        assert_eq!(
            (s.traffic, s.traffic_halves, s.stolen, s.stolen_ok),
            (1, 1, 3, 3)
        );
    }

    #[test]
    fn a_wrong_time_and_errors_are_counted() {
        let t0 = TdmaTime {
            tn: 4,
            fn_: 18,
            mn: 2,
        };
        let mut mac = LowerMac::new();
        let mut out = Vec::new();
        mac.push(&burst(BurstKind::Sync, 0, t0, 0), &mut out);
        // The BSCH four timeslots later declares the time of five later.
        let mut b = burst(BurstKind::Sync, 4, t0.advance(5), 0);
        b.bits[SB_BSCH_AT + 7] ^= 1;
        b.bits[SB_BBK_AT + 2] ^= 1;
        mac.push(&b, &mut out);
        let s = mac.stats();
        assert_eq!(
            (s.bsch_ok, s.time_mismatches, s.corrected, s.aach_corrected),
            (2, 1, 1, 1)
        );
        // FN 18, MN 2, TN 3: it is the BNCH.
        assert_eq!(out[0].time, Some(t0));
        assert!(!t0.is_bnch());
        assert!(t0.advance(-1).is_bnch());
        // A corrupted BSCH changes nothing.
        let mut bad = burst(BurstKind::Sync, 8, t0, 0);
        for k in 0..30 {
            bad.bits[SB_BSCH_AT + 3 * k] ^= 1;
        }
        out.clear();
        mac.push(&bad, &mut out);
        assert!(!out[0].ok);
        assert_eq!(mac.stats().bsch, 3);
        assert_eq!(mac.stats().bsch_ok, 2);
    }
}
