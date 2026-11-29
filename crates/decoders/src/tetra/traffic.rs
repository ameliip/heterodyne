//! Traffic on the TETRA main carrier (first piece of the tracker): which timeslots carry
//! traffic and for which call.
//!
//! The AACH of every burst says whether the slot is traffic and with which usage marker
//! (21.4.7: downlink usage indicator from 4 to 63, absent in frame 18); the MAC-RESOURCEs
//! addressed to an SSI with a usage marker (address type 6, usually the D-SETUP and the
//! D-CONNECT with the channel allocation) say which SSI and which call the marker belongs to.
//! A traffic segment (one transmission) runs from the first traffic AACH on a timeslot to the
//! first one that is no longer traffic (or with another marker), to the D-TX CEASED or the
//! D-RELEASE of its call, or to the end of the stream; it collects the TCH blocks (full slots
//! and second half slots of the bursts with the first stolen) and counts the stolen half slots
//! (STCH). The channel allocations are reported, and it says whether they are on this carrier.
//!
//! References: `tetra_lower_mac.c` of osmo-tetra (slot stealing, traffic written by usage
//! marker and timeslot) and telive by sq5bpf (usage marker of the D-SETUP associated with the
//! call identifier).

use std::collections::HashMap;
use std::fmt;

use super::l3::{Cmce, L3};
use super::mac::{Channel, Content, MacBlock};
use super::pdu::{Address, SysInfo, TdmaTime};
use super::upper::{ChanAlloc, TmSdu};

/// Duration of a timeslot, in seconds (255 symbols at 18 kbaud).
pub const SLOT_S: f64 = 255.0 / 18_000.0;

/// First traffic usage marker (0-3 are not assigned, control, reserved).
pub const FIRST_TRAFFIC_MARKER: u8 = 4;

/// A traffic block: descrambled bits (432 for the full slot, 216 for the half).
#[derive(Debug, Clone, PartialEq)]
pub struct TchBlock {
    pub at_s: f64,
    pub slot: u64,
    pub time: Option<TdmaTime>,
    /// 0 for the full slot, 2 for the second half slot.
    pub half: u8,
    pub bits: Vec<u8>,
}

/// Why a traffic segment ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrafficEnd {
    /// The AACH of the timeslot is no longer traffic.
    Aach,
    /// The AACH gives another usage marker.
    Changed,
    /// D-TX CEASED of the call.
    Ceased,
    /// D-RELEASE of the call.
    Released,
    /// Still running at the end of the stream.
    Open,
}

impl TrafficEnd {
    pub fn label(self) -> &'static str {
        match self {
            TrafficEnd::Aach => "AACH not traffic",
            TrafficEnd::Changed => "other usage marker",
            TrafficEnd::Ceased => "D-TX CEASED",
            TrafficEnd::Released => "D-RELEASE",
            TrafficEnd::Open => "still running",
        }
    }
}

/// A traffic segment on a timeslot, with the same usage marker.
#[derive(Debug, Clone, PartialEq)]
pub struct Segment {
    pub tn: u8,
    pub marker: u8,
    /// Call and SSI of the marker, if they were seen.
    pub call: Option<u16>,
    pub ssi: Option<u32>,
    pub first_s: f64,
    pub last_s: f64,
    pub first_slot: u64,
    pub last_slot: u64,
    pub first_time: Option<TdmaTime>,
    /// Timeslots with the traffic AACH.
    pub slots: u32,
    /// TCH blocks: full slots and half slots; stolen half slots.
    pub full: u32,
    pub halves: u32,
    pub stolen: u32,
    pub blocks: Vec<TchBlock>,
    pub end: TrafficEnd,
}

impl Segment {
    /// Duration, from the first to the last traffic timeslot included (one frame each).
    pub fn duration_s(&self) -> f64 {
        (self.last_slot - self.first_slot + 4) as f64 * SLOT_S
    }

    /// Call and SSI to print.
    pub fn owner(&self) -> String {
        let call = self.call.map_or_else(|| "-".to_string(), |c| c.to_string());
        match self.ssi {
            Some(s) => format!("call {call} (SSI {s})"),
            None => format!("call {call}"),
        }
    }
}

impl fmt::Display for Segment {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "TN {}  usage {}  {}  {:.2} s  slots {}  TCH {} full {} halves  STCH {}  end: {}",
            self.tn,
            self.marker,
            self.owner(),
            self.duration_s(),
            self.slots,
            self.full,
            self.halves,
            self.stolen,
            self.end.label()
        )
    }
}

/// A channel allocation read in a TM-SDU.
#[derive(Debug, Clone, PartialEq)]
pub struct Allocation {
    pub at_s: f64,
    pub slot: u64,
    pub time: Option<TdmaTime>,
    pub call: Option<u16>,
    pub ssi: Option<u32>,
    pub marker: Option<u8>,
    pub alloc: ChanAlloc,
    /// True if it is on the main carrier (the one of the SYSINFO); false if it is on another
    /// one or if the SYSINFO has not been seen yet.
    pub this_carrier: bool,
}

/// A traffic event.
#[derive(Debug, Clone, PartialEq)]
pub enum TrafficEvent {
    /// A traffic segment starts (the first traffic AACH).
    Start(Segment),
    /// A TCH or STCH block of the timeslot; `marker` is the one of the segment in progress,
    /// `None` if there is none (the block is not counted).
    Block {
        at_s: f64,
        slot: u64,
        time: Option<TdmaTime>,
        channel: Channel,
        half: u8,
        marker: Option<u8>,
        bits: Vec<u8>,
    },
    /// A traffic segment ends.
    End(Segment),
    Alloc(Allocation),
}

/// Traffic counters.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TrafficStats {
    pub segments: u64,
    pub full: u64,
    pub halves: u64,
    pub stolen: u64,
    /// TCH blocks outside a traffic segment.
    pub outside: u64,
    pub allocations_here: u64,
    pub allocations_other: u64,
}

/// Follows the traffic of a carrier.
#[derive(Debug, Default)]
pub struct TrafficTracker {
    markers: HashMap<u8, (Option<u16>, u32)>,
    open: [Option<Segment>; 4],
    sysinfo: Option<SysInfo>,
    stats: TrafficStats,
}

/// Call identifier of a CMCE PDU.
fn call_of(sdu: &TmSdu) -> Option<u16> {
    match &sdu.l3 {
        Some(L3::Cmce(c)) => c.call(),
        _ => None,
    }
}

impl TrafficTracker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stats(&self) -> &TrafficStats {
        &self.stats
    }

    /// The call that currently owns a usage marker, if one is known: it is set by the
    /// D-SETUP / D-CONNECT addressed with that marker and cleared on D-RELEASE.
    pub fn marker_call(&self, marker: u8) -> Option<u16> {
        self.markers.get(&marker).and_then(|&(call, _)| call)
    }

    /// The SYSINFO of the cell (it says which is the main carrier).
    pub fn set_sysinfo(&mut self, si: SysInfo) {
        self.sysinfo = Some(si);
    }

    /// True if the allocation is on the main carrier.
    fn this_carrier(&self, ca: &ChanAlloc) -> bool {
        self.sysinfo.is_some_and(|si| {
            ca.carrier == si.main_carrier
                && ca
                    .extended
                    .is_none_or(|e| e.band == si.band && e.offset == si.offset)
        })
    }

    fn close(&mut self, tn: usize, end: TrafficEnd, out: &mut Vec<TrafficEvent>) {
        if let Some(mut s) = self.open[tn].take() {
            s.end = end;
            self.stats.segments += 1;
            out.push(TrafficEvent::End(s));
        }
    }

    /// A lower MAC block: AACH (start and end of the traffic), TCH and STCH.
    pub fn block(&mut self, b: &MacBlock, out: &mut Vec<TrafficEvent>) {
        let Some(time) = b.time else {
            return;
        };
        let tn = usize::from(time.tn - 1);
        match b.channel {
            Channel::Aach => {
                let Some(Content::AccessAssign(a)) = b.content.filter(|_| b.ok) else {
                    return;
                };
                match a.dl_usage_marker() {
                    None => {}
                    Some(m) if m >= FIRST_TRAFFIC_MARKER => {
                        if let Some(s) = self.open[tn].as_mut().filter(|s| s.marker == m) {
                            s.slots += 1;
                            s.last_s = b.at_s;
                            s.last_slot = b.slot;
                            return;
                        }
                        self.close(tn, TrafficEnd::Changed, out);
                        let (call, ssi) = self
                            .markers
                            .get(&m)
                            .map_or((None, None), |&(c, s)| (c, Some(s)));
                        let s = Segment {
                            tn: time.tn,
                            marker: m,
                            call,
                            ssi,
                            first_s: b.at_s,
                            last_s: b.at_s,
                            first_slot: b.slot,
                            last_slot: b.slot,
                            first_time: Some(time),
                            slots: 1,
                            full: 0,
                            halves: 0,
                            stolen: 0,
                            blocks: Vec::new(),
                            end: TrafficEnd::Open,
                        };
                        out.push(TrafficEvent::Start(s.clone()));
                        self.open[tn] = Some(s);
                    }
                    Some(_) => self.close(tn, TrafficEnd::Aach, out),
                }
            }
            Channel::Tch | Channel::Stch => {
                let marker = match self.open[tn].as_mut() {
                    Some(s) => {
                        match (b.channel, b.half) {
                            (Channel::Stch, _) => s.stolen += 1,
                            (_, 0) => s.full += 1,
                            _ => s.halves += 1,
                        }
                        if b.channel == Channel::Tch {
                            s.blocks.push(TchBlock {
                                at_s: b.at_s,
                                slot: b.slot,
                                time: b.time,
                                half: b.half,
                                bits: b.info.clone(),
                            });
                        }
                        Some(s.marker)
                    }
                    None => None,
                };
                match (b.channel, marker) {
                    (Channel::Stch, Some(_)) => self.stats.stolen += 1,
                    (Channel::Tch, Some(_)) if b.half == 0 => self.stats.full += 1,
                    (Channel::Tch, Some(_)) => self.stats.halves += 1,
                    (Channel::Tch, None) => self.stats.outside += 1,
                    _ => {}
                }
                out.push(TrafficEvent::Block {
                    at_s: b.at_s,
                    slot: b.slot,
                    time: b.time,
                    channel: b.channel,
                    half: b.half,
                    marker,
                    bits: if b.channel == Channel::Tch {
                        b.info.clone()
                    } else {
                        Vec::new()
                    },
                });
            }
            _ => {}
        }
    }

    /// A TM-SDU: channel allocations, usage markers, D-TX CEASED and D-RELEASE.
    pub fn sdu(&mut self, sdu: &TmSdu, out: &mut Vec<TrafficEvent>) {
        let call = call_of(sdu);
        let marker = match sdu.address {
            Address::SsiUsage(_, m) => Some(m),
            _ => None,
        };
        if let Some(ca) = sdu.chan_alloc {
            let here = self.this_carrier(&ca);
            if here {
                self.stats.allocations_here += 1;
            } else {
                self.stats.allocations_other += 1;
            }
            out.push(TrafficEvent::Alloc(Allocation {
                at_s: sdu.at_s,
                slot: sdu.slot,
                time: sdu.time,
                call,
                ssi: sdu.ssi,
                marker,
                alloc: ca,
                this_carrier: here,
            }));
        }
        if let Address::SsiUsage(ssi, m) = sdu.address {
            self.markers.insert(m, (call, ssi));
            for s in self.open.iter_mut().flatten() {
                if s.marker == m && s.ssi.is_none() {
                    s.call = call;
                    s.ssi = Some(ssi);
                }
            }
        }
        let end = match &sdu.l3 {
            Some(L3::Cmce(Cmce::TxCeased(t))) => Some((t.call, TrafficEnd::Ceased)),
            Some(L3::Cmce(Cmce::Release { call, .. })) => Some((*call, TrafficEnd::Released)),
            _ => None,
        };
        if let Some((c, end)) = end {
            for tn in 0..4 {
                if self.open[tn].as_ref().is_some_and(|s| s.call == Some(c)) {
                    self.close(tn, end, out);
                }
            }
            if end == TrafficEnd::Released {
                self.markers.retain(|_, v| v.0 != Some(c));
            }
        }
    }

    /// End of the stream: the segments in progress end here.
    pub fn finish(&mut self, out: &mut Vec<TrafficEvent>) {
        for tn in 0..4 {
            self.close(tn, TrafficEnd::Open, out);
        }
    }
}

#[cfg(test)]
// The binary constants of the tests are grouped by field.
#[allow(clippy::unusual_byte_groupings)]
mod tests {
    use super::super::l3::{BasicService, Setup, TxNotice};
    use super::super::pdu::AccessAssign;
    use super::*;

    fn time(slot: u64) -> TdmaTime {
        TdmaTime {
            tn: 1,
            fn_: 1,
            mn: 1,
        }
        .advance(slot as i64)
    }

    fn aach(slot: u64, info: u16) -> MacBlock {
        let t = time(slot);
        MacBlock {
            at_s: slot as f64 * SLOT_S,
            slot,
            time: Some(t),
            channel: Channel::Aach,
            half: 0,
            ok: true,
            corrected: 0,
            info: Vec::new(),
            content: Some(Content::AccessAssign(AccessAssign::parse(
                info,
                t.fn_ == 18,
            ))),
        }
    }

    fn tch(slot: u64, channel: Channel, half: u8) -> MacBlock {
        MacBlock {
            at_s: slot as f64 * SLOT_S,
            slot,
            time: Some(time(slot)),
            channel,
            half,
            ok: false,
            corrected: 0,
            info: vec![half; if half == 0 { 432 } else { 216 }],
            content: None,
        }
    }

    fn sdu(slot: u64, address: Address, l3: Option<L3>) -> TmSdu {
        TmSdu {
            at_s: slot as f64 * SLOT_S,
            slot,
            time: Some(time(slot)),
            channel: Channel::SchF,
            address,
            ssi: None,
            encryption_mode: 0,
            fragments: 1,
            chan_alloc: None,
            slot_grant: None,
            bits: Vec::new(),
            llc: None,
            l3,
        }
    }

    fn setup(call: u16) -> L3 {
        L3::Cmce(Cmce::Setup(Setup {
            call,
            timeout: 0,
            hook: false,
            duplex: false,
            service: BasicService(0b000_0_01_00),
            grant: 0,
            permission: false,
            priority: 0,
            notification: None,
            temporary: None,
            calling: None,
            facility: Vec::new(),
        }))
    }

    fn ends(out: &[TrafficEvent]) -> Vec<String> {
        out.iter()
            .filter_map(|e| match e {
                TrafficEvent::End(s) => Some(s.to_string()),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn segments_follow_the_aach_and_the_call() {
        let mut t = TrafficTracker::new();
        let mut out = Vec::new();
        // D-SETUP to group 9001 with marker 37 (on timeslot 1, slot 0).
        t.sdu(
            &sdu(0, Address::SsiUsage(9001, 37), Some(setup(12))),
            &mut out,
        );
        // TN 2 (slot 1, 5, 9, ...): traffic 37; slot 9 has the first half stolen.
        t.block(&aach(1, 0b11_100101_000000), &mut out);
        t.block(&tch(1, Channel::Tch, 0), &mut out);
        t.block(&aach(5, 0b11_100101_000000), &mut out);
        t.block(&tch(5, Channel::Tch, 0), &mut out);
        t.block(&aach(9, 0b11_100101_000000), &mut out);
        t.block(&tch(9, Channel::Stch, 1), &mut out);
        t.block(&tch(9, Channel::Tch, 2), &mut out);
        // TN 3: traffic with an unknown marker, then common control.
        t.block(&aach(2, 0b11_000111_000000), &mut out);
        t.block(&aach(6, 0b00_000111_000000), &mut out);
        // D-TX CEASED of call 12: TN 2 ends.
        t.sdu(
            &sdu(
                12,
                Address::Ssi(9001),
                Some(L3::Cmce(Cmce::TxCeased(TxNotice {
                    call: 12,
                    permission: false,
                    notification: None,
                    elements: Vec::new(),
                }))),
            ),
            &mut out,
        );
        // A TCH without a segment in progress is not counted.
        t.block(&tch(13, Channel::Tch, 0), &mut out);
        // Traffic 37 again, then the marker changes, then the end of the stream.
        t.block(&aach(17, 0b11_100101_000000), &mut out);
        t.block(&aach(21, 0b11_101000_000000), &mut out);
        t.finish(&mut out);
        assert_eq!(
            ends(&out),
            [
                "TN 3  usage 7  call -  0.06 s  slots 1  TCH 0 full 0 halves  STCH 0  end: AACH not traffic",
                "TN 2  usage 37  call 12 (SSI 9001)  0.17 s  slots 3  TCH 2 full 1 halves  STCH 1  end: D-TX CEASED",
                "TN 2  usage 37  call 12 (SSI 9001)  0.06 s  slots 1  TCH 0 full 0 halves  STCH 0  end: other usage marker",
                "TN 2  usage 40  call -  0.06 s  slots 1  TCH 0 full 0 halves  STCH 0  end: still running",
            ]
        );
        let s = t.stats();
        assert_eq!(
            (s.segments, s.full, s.halves, s.stolen, s.outside),
            (4, 2, 1, 1, 1)
        );
        let TrafficEvent::End(seg) = out
            .iter()
            .find(|e| matches!(e, TrafficEvent::End(s) if s.tn == 2))
            .unwrap()
        else {
            unreachable!()
        };
        assert_eq!(seg.blocks.len(), 3);
        assert_eq!(seg.blocks[2].bits.len(), 216);
    }

    #[test]
    fn a_late_marker_and_the_release() {
        let mut t = TrafficTracker::new();
        let mut out = Vec::new();
        // The traffic arrives before the marker (joining a call already started).
        t.block(&aach(1, 0b11_000100_000000), &mut out);
        t.sdu(
            &sdu(4, Address::SsiUsage(9002, 4), Some(setup(40))),
            &mut out,
        );
        // Frame 18 says nothing about the traffic.
        let f18 = 4 * 17 + 1;
        t.block(&aach(f18, 0b11_000000_000000), &mut out);
        t.block(&aach(f18 + 4, 0b11_000100_000000), &mut out);
        t.sdu(
            &sdu(
                f18 + 5,
                Address::Ssi(9002),
                Some(L3::Cmce(Cmce::Release {
                    call: 40,
                    cause: 1,
                    notification: None,
                })),
            ),
            &mut out,
        );
        // After the D-RELEASE the marker no longer belongs to the call.
        t.block(&aach(f18 + 8, 0b11_000100_000000), &mut out);
        t.finish(&mut out);
        let e = ends(&out);
        assert!(
            e[0].starts_with("TN 2  usage 4  call 40 (SSI 9002)  1.08 s  slots 2"),
            "{e:?}"
        );
        assert!(e[0].ends_with("end: D-RELEASE"), "{e:?}");
        assert!(e[1].starts_with("TN 2  usage 4  call -  "), "{e:?}");
    }
}
