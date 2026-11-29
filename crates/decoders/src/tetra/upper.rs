//! TETRA downlink upper MAC (ETSI EN 300 392-2, clause 21.4): the MAC PDUs of a control
//! block one after the other (association), complete MAC-RESOURCE (length, fill bits, power
//! control, slot grant, channel allocation), ACCESS-DEFINE, and the reassembly of the
//! fragmented TM-SDUs (MAC-RESOURCE with fragmentation start, MAC-FRAG, MAC-END, on the same
//! timeslot). Every complete TM-SDU goes to the LLC ([`Llc`]) and, for the basic link, to
//! layer 3 ([`L3`]).
//!
//! The logic follows `tetra_upper_mac.c`, `tetra_mac_pdu.c` and the cycle of
//! `tp_sap_udata_ind` in `tetra_lower_mac.c` of osmo-tetra, with these intended differences:
//! after an ACCESS-DEFINE (fixed length) the block keeps being read; an encrypted
//! fragmentation is reassembled anyway (without reading its content); a fragmentation is
//! lost after [`MAX_FRAGMENT_GAP_SLOTS`] timeslots without fragments (in osmo-tetra after a
//! few blocks of frame 18); with the wrong FCS the LLC does not pass the TL-SDU to the MLE.

use std::collections::{BTreeMap, HashMap};

use super::l3::{Cmce, L3, NeighbourCell, NetworkTime, Party};
use super::llc::Llc;
use super::mac::{Channel, Content, MacBlock};
use super::pdu::{Address, MacPdu, Resource, SysInfo, TdmaTime};
use super::reader::Reader;

/// Timeslots (four multiframes, as in the N.203 minimum) after which a fragmentation without
/// a follow-up is lost.
pub const MAX_FRAGMENT_GAP_SLOTS: u64 = 4 * 72;

/// Minimum length of a MAC PDU: with fewer bits the rest of the block is padding.
const MIN_PDU_BITS: usize = 16;

/// Carrier outside the band of the cell (21.5.2, 10 bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExtendedCarrier {
    pub band: u8,
    pub offset: u8,
    pub duplex: u8,
    pub reverse: bool,
}

/// Channel allocation element (21.5.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChanAlloc {
    /// 0 replacement, 1 additional, 2 leave and go, 3 replacement with slot 1.
    pub kind: u8,
    /// Timeslots assigned, one per bit (the most significant is TN 1).
    pub timeslots: u8,
    /// 0 enhanced, 1 downlink only, 2 uplink only, 3 both.
    pub ul_dl: u8,
    pub clch: bool,
    pub cell_change: bool,
    pub carrier: u16,
    pub extended: Option<ExtendedCarrier>,
    pub monitoring: u8,
}

impl ChanAlloc {
    fn read(r: &mut Reader) -> Option<ChanAlloc> {
        let kind = r.take(2)? as u8;
        let timeslots = r.take(4)? as u8;
        let ul_dl = r.take(2)? as u8;
        let clch = r.flag()?;
        let cell_change = r.flag()?;
        let carrier = r.take(12)? as u16;
        let extended = if r.flag()? {
            Some(ExtendedCarrier {
                band: r.take(4)? as u8,
                offset: r.take(2)? as u8,
                duplex: r.take(3)? as u8,
                reverse: r.flag()?,
            })
        } else {
            None
        };
        let monitoring = r.take(2)? as u8;
        if monitoring == 0 {
            r.skip(2)?;
        }
        if ul_dl == 0 {
            // Enhanced element (QAM): read only to skip it, as in osmo-tetra.
            r.skip(2 + 3 + 3 + 3 + 3 + 3 + 4 + 5)?;
            let napping = r.take(2)?;
            if napping == 1 {
                r.skip(11)?;
            }
            r.skip(4)?;
            for _ in 0..2 {
                if r.flag()? {
                    r.skip(16)?;
                }
            }
            r.skip(1)?;
        }
        Some(ChanAlloc {
            kind,
            timeslots,
            ul_dl,
            clch,
            cell_change,
            carrier,
            extended,
            monitoring,
        })
    }

    /// The timeslots assigned, for example `2` or `1+2`.
    pub fn timeslot_list(&self) -> String {
        let list: Vec<String> = (0..4)
            .filter(|i| self.timeslots >> (3 - i) & 1 == 1)
            .map(|i| (i + 1).to_string())
            .collect();
        if list.is_empty() {
            "-".into()
        } else {
            list.join("+")
        }
    }

    /// Downlink frequency: band and offset from the extension or, if missing, from the
    /// SYSINFO of the cell.
    pub fn downlink_hz(&self, sysinfo: Option<&SysInfo>) -> Option<f64> {
        let (band, offset) = match (self.extended, sysinfo) {
            (Some(e), _) => (e.band, e.offset),
            (None, Some(s)) => (s.band, s.offset),
            (None, None) => return None,
        };
        const OFFSET: [f64; 4] = [0.0, 6_250.0, -6_250.0, 12_500.0];
        Some(
            f64::from(band) * 100e6
                + f64::from(self.carrier) * 25e3
                + OFFSET[usize::from(offset & 3)],
        )
    }

    pub fn summary(&self, sysinfo: Option<&SysInfo>) -> String {
        let kind = [
            "replacement",
            "additional",
            "leave and go",
            "replacement with slot 1",
        ][usize::from(self.kind)];
        let dir = ["enhanced", "DL", "UL", "DL+UL"][usize::from(self.ul_dl)];
        let freq = self
            .downlink_hz(sysinfo)
            .map_or(String::new(), |f| format!(" ({:.4} MHz)", f / 1e6));
        format!(
            "channel TN {} carrier {}{freq} {dir} {kind}",
            self.timeslot_list(),
            self.carrier
        )
    }
}

/// Slot grant (21.5.6): capacity and offset, encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlotGrant {
    pub capacity: u8,
    pub offset: u8,
}

/// ACCESS-DEFINE (21.4.4.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AccessDefine {
    /// True for the assigned control channel, false for the common one.
    pub assigned: bool,
    pub access_code: u8,
    pub imm: u8,
    pub wt: u8,
    pub nu: u8,
    pub frame_length_factor: bool,
    pub timeslot_pointer: u8,
    pub min_priority: u8,
    pub subscriber_class: Option<u16>,
    pub gssi: Option<u32>,
    /// Length of the PDU in bits (32, 48 or 56).
    pub bits: usize,
}

impl AccessDefine {
    fn read(bits: &[u8]) -> Option<AccessDefine> {
        let mut r = Reader::new(bits);
        r.skip(4)?;
        let assigned = r.flag()?;
        let access_code = r.take(2)? as u8;
        let imm = r.take(4)? as u8;
        let wt = r.take(4)? as u8;
        let nu = r.take(4)? as u8;
        let frame_length_factor = r.flag()?;
        let timeslot_pointer = r.take(4)? as u8;
        let min_priority = r.take(3)? as u8;
        let (mut subscriber_class, mut gssi) = (None, None);
        match r.take(2)? {
            1 => subscriber_class = Some(r.take(16)? as u16),
            2 => gssi = Some(r.take(24)?),
            _ => {}
        }
        r.skip(3)?;
        Some(AccessDefine {
            assigned,
            access_code,
            imm,
            wt,
            nu,
            frame_length_factor,
            timeslot_pointer,
            min_priority,
            subscriber_class,
            gssi,
            bits: r.pos(),
        })
    }

    pub fn summary(&self) -> String {
        let opt = match (self.subscriber_class, self.gssi) {
            (Some(c), _) => format!("  classes {c:04X}"),
            (_, Some(g)) => format!("  GSSI {g}"),
            _ => String::new(),
        };
        format!(
            "ACCESS-DEFINE  {} code {}  IMM {} WT {} Nu {}  pointer {:04b}  min priority {}{opt}",
            if self.assigned { "assigned" } else { "common" },
            char::from(b'A' + self.access_code),
            self.imm,
            self.wt,
            self.nu,
            self.timeslot_pointer,
            self.min_priority
        )
    }
}

/// A complete TM-SDU (in a single block or reassembled).
#[derive(Debug, Clone, PartialEq)]
pub struct TmSdu {
    /// Instant, counted timeslot and TDMA time of the block with which the SDU completes.
    pub at_s: f64,
    pub slot: u64,
    pub time: Option<TdmaTime>,
    pub channel: Channel,
    pub address: Address,
    /// SSI of the address or, for an event label, the one associated before.
    pub ssi: Option<u32>,
    pub encryption_mode: u8,
    /// Blocks it comes from (1 if not fragmented).
    pub fragments: u32,
    pub chan_alloc: Option<ChanAlloc>,
    pub slot_grant: Option<SlotGrant>,
    /// The TM-SDU; empty if encrypted with a channel allocation (unknown start).
    pub bits: Vec<u8>,
    pub llc: Option<Llc>,
    pub l3: Option<L3>,
}

impl TmSdu {
    pub fn encrypted(&self) -> bool {
        self.encryption_mode > 0
    }

    /// Address to print.
    pub fn address_text(&self) -> String {
        match (self.address, self.ssi) {
            (Address::EventLabel(e), Some(s)) => format!("event {e} (SSI {s})"),
            (a, _) => a.summary(),
        }
    }
}

/// An upper MAC event.
#[derive(Debug, Clone, PartialEq)]
pub enum UpperEvent {
    Sdu(TmSdu),
    AccessDefine {
        at_s: f64,
        slot: u64,
        time: Option<TdmaTime>,
        define: AccessDefine,
    },
}

/// Upper MAC counters.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct UpperStats {
    /// All the MAC PDUs read in the blocks (even after the first), by name.
    pub pdus: Vec<(&'static str, u64)>,
    pub sdus: u64,
    /// Reassembled TM-SDUs and blocks they consist of.
    pub reassembled: u64,
    pub fragment_blocks: u64,
    /// Lost fragmentations (interrupted by a new start or expired) and fragments without a
    /// start.
    pub lost: u64,
    pub orphans: u64,
    pub encrypted: u64,
    pub llc: Vec<(&'static str, u64)>,
    pub fcs_errors: u64,
    pub l3: Vec<(&'static str, u64)>,
}

/// Destination of a TM-SDU: the MAC address is the SDS one; an event label is worth the SSI
/// it was associated with.
fn destination(address: Address, ssi: Option<u32>) -> Option<Party> {
    match address {
        Address::Null => None,
        Address::Ssi(s) | Address::Ussi(s) | Address::Smi(s) | Address::SsiUsage(s, _) => {
            Some(Party::Ssi(s))
        }
        Address::SsiEvent(s, _) | Address::SmiEvent(s, _) => Some(Party::Ssi(s)),
        Address::EventLabel(_) => ssi.map(Party::Ssi),
    }
}

fn count(list: &mut Vec<(&'static str, u64)>, name: &'static str) {
    match list.iter_mut().find(|(n, _)| *n == name) {
        Some((_, c)) => *c += 1,
        None => list.push((name, 1)),
    }
}

/// Fragmentation in progress on a timeslot.
#[derive(Debug, Clone)]
struct Partial {
    sdu: TmSdu,
    /// Start of the TM-SDU unknown (encrypted with a channel allocation).
    unknown: bool,
    last_slot: u64,
}

/// The bits of a PDU without the padding: a 1 followed by zeros up to the end (if there is
/// no 1, as in osmo-tetra, nothing is removed).
fn strip_fill(bits: &[u8]) -> &[u8] {
    match bits.iter().rposition(|&b| b == 1) {
        Some(i) if i > 0 => &bits[..i],
        _ => bits,
    }
}

/// Length in bits from the 6-bit indication (π/4-DQPSK: one octet per unit).
fn length_bits(li: u8) -> Option<usize> {
    match li {
        1..=58 => Some(usize::from(li) * 8),
        _ => None,
    }
}

/// True if a stolen half slot (type 1 bits, right CRC) says that the second half slot is
/// stolen too: among its PDUs, read as [`UpperMac`] reads them, there is a MAC-RESOURCE with
/// length 62 (as `rx_resrc` of osmo-tetra).
pub fn second_half_stolen(info: &[u8]) -> bool {
    let mut probe = UpperMac::new();
    let block = MacBlock {
        at_s: 0.0,
        slot: 0,
        time: None,
        channel: Channel::Stch,
        half: 1,
        ok: true,
        corrected: 0,
        info: info.to_vec(),
        content: Some(Content::Mac(MacPdu::parse(info))),
    };
    probe.push(&block, &mut Vec::new());
    probe.second_half_stolen
}

/// Downlink upper MAC of a carrier.
#[derive(Debug, Default)]
pub struct UpperMac {
    partial: [Option<Partial>; 4],
    /// A MAC-RESOURCE with length 62 in the last block read.
    second_half_stolen: bool,
    event_labels: HashMap<u16, u32>,
    stats: UpperStats,
    neighbours: BTreeMap<u16, NeighbourCell>,
    network_time: Option<NetworkTime>,
    /// Cell load (2 bits) and reselection parameters of the last D-NWRK-BROADCAST.
    network_load: Option<u8>,
    network_reselection: Option<u16>,
}

impl UpperMac {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stats(&self) -> &UpperStats {
        &self.stats
    }

    /// Neighbour cells read in the D-NWRK-BROADCASTs, by carrier (the last reading).
    pub fn neighbours(&self) -> impl Iterator<Item = &NeighbourCell> {
        self.neighbours.values()
    }

    /// The last network time read.
    pub fn network_time(&self) -> Option<NetworkTime> {
        self.network_time
    }

    /// Cell load (0-3) of the last D-NWRK-BROADCAST.
    pub fn network_load(&self) -> Option<u8> {
        self.network_load
    }

    /// Reselection parameters (16 bits) of the last D-NWRK-BROADCAST.
    pub fn network_reselection(&self) -> Option<u16> {
        self.network_reselection
    }

    /// Reads the PDUs of a decoded control block.
    pub fn push(&mut self, block: &MacBlock, out: &mut Vec<UpperEvent>) {
        if !block.ok
            || !matches!(
                block.channel,
                Channel::SchHd | Channel::Bnch | Channel::SchF | Channel::Stch
            )
            || !matches!(block.content, Some(Content::Mac(_)))
        {
            return;
        }
        self.expire(block.slot);
        self.second_half_stolen = false;
        let bits = &block.info;
        let tn = block.time.map(|t| usize::from(t.tn - 1));
        let mut offset = 0;
        while offset + MIN_PDU_BITS < bits.len() {
            match self.element(block, &bits[offset..], tn, out) {
                Some(n) => offset += n,
                None => break,
            }
        }
    }

    /// End of the stream: the fragmentations in progress are lost.
    pub fn finish(&mut self) {
        for p in self.partial.iter_mut() {
            if p.take().is_some() {
                self.stats.lost += 1;
            }
        }
    }

    fn expire(&mut self, slot: u64) {
        for p in self.partial.iter_mut() {
            if p.as_ref()
                .is_some_and(|p| slot.saturating_sub(p.last_slot) > MAX_FRAGMENT_GAP_SLOTS)
            {
                *p = None;
                self.stats.lost += 1;
            }
        }
    }

    /// A PDU from the start of `bits`: returns its length if the block continues.
    fn element(
        &mut self,
        block: &MacBlock,
        bits: &[u8],
        tn: Option<usize>,
        out: &mut Vec<UpperEvent>,
    ) -> Option<usize> {
        // The MAC-RESOURCE header reaches up to 50 bits: at the end of a block it is read on
        // a copy padded with zeros (the reader then drops the fields beyond the end).
        let pdu = if bits.len() < 50 {
            let mut padded = bits.to_vec();
            padded.resize(50, 0);
            MacPdu::parse(&padded)
        } else {
            MacPdu::parse(bits)
        };
        count(&mut self.stats.pdus, pdu.name());
        match pdu {
            MacPdu::Resource(res) => self.resource(block, bits, res, tn, out),
            MacPdu::Frag => {
                let sdu = if bits[3] == 1 { strip_fill(bits) } else { bits };
                self.fragment(block, &sdu[4..], tn, None, out);
                None
            }
            MacPdu::End => self.end(block, bits, tn, out),
            MacPdu::AccessDefine => {
                let define = AccessDefine::read(bits)?;
                out.push(UpperEvent::AccessDefine {
                    at_s: block.at_s,
                    slot: block.slot,
                    time: block.time,
                    define,
                });
                Some(define.bits)
            }
            _ => None,
        }
    }

    fn resource(
        &mut self,
        block: &MacBlock,
        bits: &[u8],
        res: Resource,
        tn: Option<usize>,
        out: &mut Vec<UpperEvent>,
    ) -> Option<usize> {
        // As in osmo-tetra, before looking at the address.
        if res.length_indication == 62 {
            self.second_half_stolen = true;
        }
        if res.address == Address::Null {
            return None;
        }
        let li = res.length_indication;
        let fills = li == 62 || li == 63;
        let len = if fills {
            bits.len()
        } else {
            length_bits(li)?.min(bits.len())
        };
        let mut r = Reader::new(&bits[..len]);
        let addr_bits = match res.address {
            Address::Null => 0,
            Address::EventLabel(_) => 10,
            Address::SsiUsage(..) => 30,
            Address::SsiEvent(..) | Address::SmiEvent(..) => 34,
            _ => 24,
        };
        r.skip(16 + addr_bits)?;
        r.optional(4)?; // power control
        let slot_grant = if r.flag()? {
            Some(SlotGrant {
                capacity: r.take(4)? as u8,
                offset: r.take(4)? as u8,
            })
        } else {
            None
        };
        let encrypted = res.encryption_mode > 0;
        let has_alloc = r.flag()?;
        let mut unknown = false;
        let chan_alloc = if has_alloc && encrypted {
            unknown = true;
            None
        } else if has_alloc {
            Some(ChanAlloc::read(&mut r)?)
        } else {
            None
        };
        let body = if res.fill_bits {
            strip_fill(&bits[..len])
        } else {
            &bits[..len]
        };
        let sdu_bits = if unknown {
            Vec::new()
        } else {
            body.get(r.pos()..).unwrap_or(&[]).to_vec()
        };
        let ssi = self.resolve(res.address);
        let sdu = TmSdu {
            at_s: block.at_s,
            slot: block.slot,
            time: block.time,
            channel: block.channel,
            address: res.address,
            ssi,
            encryption_mode: res.encryption_mode,
            fragments: 1,
            chan_alloc,
            slot_grant,
            bits: sdu_bits,
            llc: None,
            l3: None,
        };
        if li == 63 {
            if let Some(tn) = tn {
                if self.partial[tn].take().is_some() {
                    self.stats.lost += 1;
                }
                self.partial[tn] = Some(Partial {
                    sdu,
                    unknown,
                    last_slot: block.slot,
                });
            }
            return None;
        }
        self.emit(sdu, out);
        (!fills).then_some(len)
    }

    fn end(
        &mut self,
        block: &MacBlock,
        bits: &[u8],
        tn: Option<usize>,
        out: &mut Vec<UpperEvent>,
    ) -> Option<usize> {
        let mut r = Reader::new(bits);
        r.skip(3)?;
        let fill = r.flag()?;
        r.skip(1)?;
        let li = r.take(6)? as u8;
        let len = length_bits(li)?;
        let slot_grant = if r.flag()? {
            Some(SlotGrant {
                capacity: r.take(4)? as u8,
                offset: r.take(4)? as u8,
            })
        } else {
            None
        };
        let chan_alloc = if r.flag()? {
            Some(ChanAlloc::read(&mut r)?)
        } else {
            None
        };
        let len_in = len.min(bits.len());
        let body = if fill {
            strip_fill(&bits[..len_in])
        } else {
            &bits[..len_in]
        };
        let tail = body.get(r.pos()..).unwrap_or(&[]);
        self.fragment(block, tail, tn, Some((slot_grant, chan_alloc)), out);
        Some(len)
    }

    /// Adds a fragment; with `end` it closes the TM-SDU.
    #[allow(clippy::type_complexity)]
    fn fragment(
        &mut self,
        block: &MacBlock,
        bits: &[u8],
        tn: Option<usize>,
        end: Option<(Option<SlotGrant>, Option<ChanAlloc>)>,
        out: &mut Vec<UpperEvent>,
    ) {
        let Some(p) = tn.and_then(|tn| self.partial[tn].as_mut()) else {
            self.stats.orphans += 1;
            return;
        };
        if !p.unknown {
            p.sdu.bits.extend_from_slice(bits);
        }
        p.sdu.fragments += 1;
        p.last_slot = block.slot;
        let Some((grant, alloc)) = end else {
            return;
        };
        let mut sdu = self.partial[tn.expect("fragmentation in progress")]
            .take()
            .expect("fragmentation in progress")
            .sdu;
        sdu.at_s = block.at_s;
        sdu.slot = block.slot;
        sdu.time = block.time;
        sdu.channel = block.channel;
        sdu.slot_grant = grant.or(sdu.slot_grant);
        sdu.chan_alloc = alloc.or(sdu.chan_alloc);
        self.stats.reassembled += 1;
        self.stats.fragment_blocks += u64::from(sdu.fragments);
        self.emit(sdu, out);
    }

    fn resolve(&mut self, address: Address) -> Option<u32> {
        match address {
            Address::Null => None,
            Address::EventLabel(e) => self.event_labels.get(&e).copied(),
            Address::SsiEvent(s, e) | Address::SmiEvent(s, e) => {
                self.event_labels.insert(e, s);
                Some(s)
            }
            Address::Ssi(s) | Address::Ussi(s) | Address::Smi(s) | Address::SsiUsage(s, _) => {
                Some(s)
            }
        }
    }

    fn emit(&mut self, mut sdu: TmSdu, out: &mut Vec<UpperEvent>) {
        self.stats.sdus += 1;
        if sdu.encrypted() {
            self.stats.encrypted += 1;
        } else if sdu.bits.len() >= 4 {
            sdu.llc = Llc::parse(&sdu.bits);
        }
        if let Some(llc) = &sdu.llc {
            count(&mut self.stats.llc, llc.name());
            if llc.fcs_ok == Some(false) {
                self.stats.fcs_errors += 1;
            }
            if llc.carries_mle() {
                sdu.l3 = L3::parse(&llc.sdu);
            }
        }
        if let Some(l3) = &sdu.l3 {
            count(&mut self.stats.l3, l3.name());
            if let L3::Mle(super::l3::Mle::NwrkBroadcast(b)) = l3 {
                for c in &b.cells {
                    self.neighbours.insert(c.carrier, *c);
                }
                self.network_load = Some(b.load);
                self.network_reselection = Some(b.reselection);
                if b.time.is_some() {
                    self.network_time = b.time;
                }
            }
        }
        // The TM-SDU address is the destination of an SDS, a status or an SNDCP PDU.
        let (address, ssi) = (sdu.address, sdu.ssi);
        match &mut sdu.l3 {
            Some(L3::Cmce(Cmce::SdsData(d))) => d.destination = destination(address, ssi),
            Some(L3::Cmce(Cmce::Status(s))) => s.destination = destination(address, ssi),
            Some(L3::Sndcp(s)) => s.destination = destination(address, ssi),
            _ => {}
        }
        out.push(UpperEvent::Sdu(sdu));
    }
}

#[cfg(test)]
// The binary constants of the tests are grouped by field.
#[allow(clippy::unusual_byte_groupings)]
mod tests {
    use super::*;

    fn push(b: &mut Vec<u8>, v: u64, n: usize) {
        b.extend((0..n).rev().map(|k| (v >> k & 1) as u8));
    }

    fn hex_bits(h: &str, n: usize) -> Vec<u8> {
        h.chars()
            .flat_map(|c| {
                let v = c.to_digit(16).unwrap();
                (0..4).map(move |k| (v >> (3 - k) & 1) as u8)
            })
            .take(n)
            .collect()
    }

    fn block(slot: u64, tn: u8, channel: Channel, info: Vec<u8>) -> MacBlock {
        let pdu = MacPdu::parse(&info);
        MacBlock {
            at_s: slot as f64 * 255.0 / 18_000.0,
            slot,
            time: Some(TdmaTime { tn, fn_: 3, mn: 7 }),
            channel,
            half: 0,
            ok: true,
            corrected: 0,
            info,
            content: Some(Content::Mac(pdu)),
        }
    }

    #[test]
    fn the_sds_destination_is_the_mac_address() {
        assert_eq!(destination(Address::Ssi(42), None), Some(Party::Ssi(42)));
        assert_eq!(
            destination(Address::SsiUsage(42, 7), None),
            Some(Party::Ssi(42))
        );
        assert_eq!(
            destination(Address::EventLabel(9), Some(43)),
            Some(Party::Ssi(43))
        );
        assert_eq!(destination(Address::Null, None), None);
    }

    /// A MAC-RESOURCE addressed to an SSI with a BL-UDATA carrying `tl`, in one SCH/F block.
    fn resource_with(ssi: u64, tl: &[u8]) -> Vec<u8> {
        let header = 7 + 6 + 3 + 24 + 3;
        let total = header + 4 + tl.len();
        let octets = total.div_ceil(8);
        let mut b = Vec::new();
        push(&mut b, 0b00_1_0_00_0, 7);
        push(&mut b, octets as u64, 6);
        push(&mut b, 1, 3);
        push(&mut b, ssi, 24);
        push(&mut b, 0b000, 3);
        push(&mut b, 2, 4);
        b.extend(tl);
        if b.len() < octets * 8 {
            b.push(1);
        }
        b.resize(octets * 8, 0);
        b.resize(268, 0);
        b
    }

    #[test]
    fn the_destination_of_sds_and_status_is_the_tm_sdu_address() {
        let mut status = Vec::new();
        push(&mut status, 2, 3);
        push(&mut status, 8, 5);
        push(&mut status, 1, 2);
        push(&mut status, 2002, 24);
        push(&mut status, 0x8001, 16);
        push(&mut status, 0, 1);
        let mut sds = Vec::new();
        push(&mut sds, 2, 3);
        push(&mut sds, 15, 5);
        push(&mut sds, 1, 2);
        push(&mut sds, 2003, 24);
        push(&mut sds, 0, 2);
        push(&mut sds, 0x1234, 16);
        let mut mac = UpperMac::new();
        let mut out = Vec::new();
        mac.push(
            &block(10, 1, Channel::SchF, resource_with(4242, &status)),
            &mut out,
        );
        mac.push(
            &block(14, 1, Channel::SchF, resource_with(4343, &sds)),
            &mut out,
        );
        let l3: Vec<String> = out
            .iter()
            .filter_map(|e| match e {
                UpperEvent::Sdu(s) => s.l3.as_ref().map(L3::summary),
                _ => None,
            })
            .collect();
        assert_eq!(
            l3,
            [
                "CMCE D-STATUS  from SSI 2002  to SSI 4242  status 0x8001 (network/user 32769)",
                "CMCE D-SDS-DATA  from SSI 2003  to SSI 4343  type 1  user data 0x1234"
            ]
        );
    }

    #[test]
    fn the_destination_of_an_sndcp_pdu_is_the_tm_sdu_address() {
        // SN-ACTIVATE PDP CONTEXT REJECT, NSAPI 1, cause 9 (static address in use).
        let mut sn = Vec::new();
        push(&mut sn, 4, 3);
        push(&mut sn, 3, 4);
        push(&mut sn, 1, 4);
        push(&mut sn, 9, 8);
        push(&mut sn, 0, 1);
        let mut mac = UpperMac::new();
        let mut out = Vec::new();
        mac.push(
            &block(10, 1, Channel::SchF, resource_with(5151, &sn)),
            &mut out,
        );
        let l3: Vec<String> = out
            .iter()
            .filter_map(|e| match e {
                UpperEvent::Sdu(s) => s.l3.as_ref().map(L3::summary),
                _ => None,
            })
            .collect();
        assert_eq!(
            l3,
            [
                "SNDCP SN-ACTIVATE PDP CONTEXT REJECT  to SSI 5151  NSAPI 1  cause 9 (static address in use)"
            ]
        );
    }

    #[test]
    fn the_first_fragmented_broadcast_of_a_captured_cell() {
        // The full slots 538 and 542 of `cella472_g40` (7.63 s), TN 1.
        let start = hex_bits(
            "01F9FFFFFF0552D1E197DC37046BFFF8E968B1002C0252D4E2006005A5A8C400D00",
            268,
        );
        let end = hex_bits(
            "7326A587C400E00F4B4C8801E022968D1004004D2D0E20088100108000000000000",
            268,
        );
        let mut mac = UpperMac::new();
        let mut out = Vec::new();
        mac.push(&block(538, 1, Channel::SchF, start), &mut out);
        assert!(out.is_empty());
        mac.push(&block(542, 1, Channel::SchF, end), &mut out);
        let [UpperEvent::Sdu(sdu)] = &out[..] else {
            panic!("{out:?}")
        };
        assert_eq!(sdu.address, Address::Ssi(16_777_215));
        assert_eq!((sdu.fragments, sdu.slot), (2, 542));
        // 225 bits in the first block; in the MAC-END 25 octets minus 13 of header and the padding.
        assert_eq!(sdu.bits.len(), 225 + 200 - 13 - 1);
        let llc = sdu.llc.as_ref().unwrap();
        assert_eq!(llc.summary(), "BL-UDATA");
        assert_eq!(llc.sdu.len(), 407);
        assert_eq!(sdu.l3.as_ref().unwrap().name(), "D-NWRK-BROADCAST");
        assert_eq!(mac.neighbours().count(), 7);
        let s = mac.stats();
        assert_eq!((s.sdus, s.reassembled, s.fragment_blocks), (1, 1, 2));
        // After the MAC-END (200 bits) the rest of the slot is a null PDU.
        assert_eq!(
            s.pdus,
            [
                ("MAC-RESOURCE", 1),
                ("MAC-END", 1),
                ("MAC-RESOURCE null", 1)
            ]
        );
        assert_eq!(
            mac.network_time().unwrap().to_string(),
            "2026-03-14 09:26:52 UTC, local time +01:00"
        );
    }

    /// MAC-RESOURCE with SSI, length, padding and channel allocation, followed in the same
    /// block by a second one with an event label and by a null one.
    #[test]
    fn association_fill_bits_and_channel_allocation() {
        let mut b = Vec::new();
        // First PDU: 78 header bits (with SSI, event label and channel allocation) and 9 of
        // data = 87 bits: 11 octets with one padding bit.
        push(&mut b, 0b00_1_0_00_0, 7);
        push(&mut b, 11, 6);
        push(&mut b, 5, 3);
        push(&mut b, 1_000_123, 24);
        push(&mut b, 77, 10);
        push(&mut b, 0b0_0_1, 3);
        // Allocation: replacement, TN 2, DL+UL, carrier 2890, monitoring 1.
        push(&mut b, 0, 2);
        push(&mut b, 0b0100, 4);
        push(&mut b, 3, 2);
        push(&mut b, 0b00, 2);
        push(&mut b, 2890, 12);
        push(&mut b, 0, 1);
        push(&mut b, 1, 2);
        let data = [0, 0, 1, 0, 1, 1, 0, 1, 1];
        b.extend(data);
        b.push(1);
        assert_eq!(b.len(), 88);
        // Second one: event label 77, 29 header bits and 11 of data, 5 octets without
        // padding.
        push(&mut b, 0b00_0_0_00_0, 7);
        push(&mut b, 5, 6);
        push(&mut b, 2, 3);
        push(&mut b, 77, 10);
        push(&mut b, 0b000, 3);
        push(&mut b, 0b0010_1100_100, 11);
        assert_eq!(b.len(), 128);
        // Null, then zeros.
        push(&mut b, 0b0000000_000010_000, 16);
        b.resize(268, 0);

        let mut mac = UpperMac::new();
        let mut out = Vec::new();
        mac.push(&block(10, 2, Channel::SchF, b), &mut out);
        let sdus: Vec<&TmSdu> = out
            .iter()
            .map(|e| match e {
                UpperEvent::Sdu(s) => s,
                _ => panic!(),
            })
            .collect();
        assert_eq!(sdus.len(), 2);
        assert_eq!(sdus[0].address, Address::SsiEvent(1_000_123, 77));
        assert_eq!(sdus[0].bits, data);
        let ca = sdus[0].chan_alloc.unwrap();
        assert_eq!(
            (ca.timeslot_list(), ca.carrier, ca.ul_dl),
            ("2".into(), 2890, 3)
        );
        assert_eq!(
            ca.summary(None),
            "channel TN 2 carrier 2890 DL+UL replacement"
        );
        assert_eq!(sdus[1].address_text(), "event 77 (SSI 1000123)");
        assert_eq!(sdus[1].bits, [0, 0, 1, 0, 1, 1, 0, 0, 1, 0, 0]);
        assert_eq!(sdus[1].fragments, 1);
        assert_eq!(sdus[1].llc.as_ref().unwrap().name(), "BL-UDATA");
        assert_eq!(
            mac.stats().pdus,
            [("MAC-RESOURCE", 2), ("MAC-RESOURCE null", 1)]
        );
    }

    #[test]
    fn fragments_on_two_timeslots_and_lost_ones() {
        let mut start = Vec::new();
        push(&mut start, 0b00_0_0_00_0, 7);
        push(&mut start, 63, 6);
        push(&mut start, 1, 3);
        push(&mut start, 42, 24);
        push(&mut start, 0, 3);
        let head = start.len();
        start.resize(124, 1);
        let mut frag = vec![0, 1, 0, 1];
        frag.extend(vec![0; 110]);
        frag.extend([1, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        let mut end = Vec::new();
        push(&mut end, 0b01_1_0_0, 5);
        push(&mut end, 3, 6);
        push(&mut end, 0, 2);
        push(&mut end, 0b1010_1111_111, 11);
        end.resize(124, 0);

        let mut mac = UpperMac::new();
        let mut out = Vec::new();
        mac.push(&block(0, 1, Channel::SchHd, start.clone()), &mut out);
        mac.push(&block(1, 2, Channel::SchHd, start.clone()), &mut out);
        mac.push(&block(4, 1, Channel::SchHd, frag.clone()), &mut out);
        mac.push(&block(8, 1, Channel::SchHd, end.clone()), &mut out);
        // TN 2: the MAC-END never arrives; a MAC-FRAG on TN 3 has no start.
        mac.push(&block(10, 3, Channel::SchHd, frag), &mut out);
        let [UpperEvent::Sdu(s)] = &out[..] else {
            panic!("{out:?}")
        };
        assert_eq!(s.fragments, 3);
        assert_eq!(s.bits.len(), (124 - head) + 110 + 11);
        assert_eq!(&s.bits[124 - head..124 - head + 3], &[0, 0, 0]);
        assert_eq!(s.time.unwrap().tn, 1);
        // TN 2 expires after four multiframes without fragments.
        mac.push(
            &block(10 + MAX_FRAGMENT_GAP_SLOTS, 1, Channel::SchHd, end),
            &mut out,
        );
        let st = mac.stats();
        assert_eq!((st.reassembled, st.lost, st.orphans), (1, 1, 2));
    }

    #[test]
    fn access_define_does_not_stop_the_block() {
        let mut b = Vec::new();
        push(&mut b, 0b10_01_0_00, 7);
        push(&mut b, 0b0011_0101_1000, 12);
        push(&mut b, 0b1_0001_010, 8);
        push(&mut b, 2, 2);
        push(&mut b, 4321, 24);
        push(&mut b, 0, 3);
        assert_eq!(b.len(), 56);
        push(&mut b, 0b00_0_0_00_0, 7);
        push(&mut b, 6, 6);
        push(&mut b, 1, 3);
        push(&mut b, 99, 24);
        push(&mut b, 0, 3);
        push(&mut b, 0b00100, 5);
        b.resize(124, 0);
        let mut mac = UpperMac::new();
        let mut out = Vec::new();
        mac.push(&block(0, 1, Channel::SchHd, b), &mut out);
        let UpperEvent::AccessDefine { define, .. } = &out[0] else {
            panic!()
        };
        assert_eq!(
            define.summary(),
            "ACCESS-DEFINE  common code A  IMM 3 WT 5 Nu 8  pointer 0001  min priority 2  GSSI 4321"
        );
        let UpperEvent::Sdu(s) = &out[1] else {
            panic!()
        };
        assert_eq!(s.ssi, Some(99));
        assert!(s.bits.len() == 5 && s.llc.is_some());
    }

    #[test]
    fn the_second_half_is_stolen_by_a_resource_of_length_62() {
        // MAC-RESOURCE of 6 octets to SSI 7, then one with length 62.
        let mut b = Vec::new();
        push(&mut b, 0b00_0_0_00_0, 7);
        push(&mut b, 6, 6);
        push(&mut b, 1, 3);
        push(&mut b, 7, 24);
        b.resize(48, 0);
        let first = b.len();
        push(&mut b, 0b00_1_0_00_0, 7);
        push(&mut b, 62, 6);
        push(&mut b, 1, 3);
        push(&mut b, 9, 24);
        b.extend([0, 0, 0, 1]);
        b.resize(124, 0);
        assert!(second_half_stolen(&b));
        // Without the second PDU (a null one in its place) no.
        let mut c = b[..first].to_vec();
        push(&mut c, 0b0000_0000_0001_0000, 16);
        c.resize(124, 0);
        assert!(!second_half_stolen(&c));
    }
}
