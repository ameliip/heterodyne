//! Content of the TETRA control blocks above the lower MAC (block 38), written from the base
//! station side and independent of the decoder: MAC PDUs (MAC-RESOURCE with addresses,
//! length, fill bits, power control, slot grant and channel allocation; ACCESS-DEFINE;
//! fragmentation in MAC-RESOURCE, MAC-FRAG and MAC-END on the same timeslot; several PDUs in
//! the same block), LLC (BL-ADATA, BL-DATA, BL-UDATA, BL-ACK, with and without FCS; AL-UDATA
//! without content for the MLE), MLE (D-NWRK-BROADCAST with the neighbour cells and the
//! network time, other PDUs), MM and CMCE (D-SETUP, D-CONNECT, D-TX GRANTED, D-TX CEASED,
//! D-RELEASE, D-SDS-DATA), with the calls.
//!
//! Every complete TM-SDU (in one block or at the last fragment) has its truth
//! ([`TetraSduTruth`]); the calls have theirs ([`TetraCallTruth`]).
//!
//! With traffic (block 39) the calls have a usage marker and a timeslot (2-4) on the main
//! carrier, or another carrier: the D-SETUP and the D-CONNECT go to an SSI with the usage
//! marker and carry the channel allocation; from the delivery of the D-SETUP (and of a
//! granted D-TX GRANTED) to the D-TX CEASED or the D-RELEASE the timeslot is traffic
//! ([`UpperGen::traffic_slot`]), sometimes with a stolen half slot (STCH) for the next call
//! step. The traffic segments of the truth ([`TetraSegmentTruth`]) are derived from the
//! sequence of events as the decoder reads them ([`TrafficTl`]).

use std::collections::HashMap;

use crate::rng::Rng;

/// Layer 3 expected in a TM-SDU.
#[derive(Debug, Clone, PartialEq)]
pub enum TetraL3Truth {
    /// No content for the MLE (encrypted, advanced link).
    None,
    Mm(u8),
    MleOther(u8),
    NwrkBroadcast {
        /// Neighbour cell: identifier, carrier, LA (if transmitted).
        cells: Vec<(u8, u16, Option<u16>)>,
        /// 2 s intervals from the start of the year.
        time_2s: Option<u32>,
    },
    Setup {
        call: u16,
        calling: Option<u32>,
        group: bool,
    },
    Connect {
        call: u16,
    },
    TxGranted {
        call: u16,
        grant: u8,
        party: Option<u32>,
    },
    TxCeased {
        call: u16,
    },
    Release {
        call: u16,
        cause: u8,
        notification: Option<u8>,
    },
    Sds {
        calling: u32,
        data: Vec<u8>,
    },
}

/// A TM-SDU as the upper MAC should read it.
#[derive(Debug, Clone, PartialEq)]
pub struct TetraSduTruth {
    /// Burst and TDMA time of the block with which the TM-SDU completes.
    pub burst: usize,
    pub time: (u8, u8, u8),
    /// Address type (21.4.3.1) and SSI (for an event label, the one associated).
    pub addr_type: u8,
    pub ssi: u32,
    /// Event label or usage marker, if the address has them.
    pub label: Option<u16>,
    pub encryption: u8,
    pub fragments: u32,
    /// Timeslots (one per bit) and carrier of the channel allocation.
    pub chan_alloc: Option<(u8, u16)>,
    pub slot_grant: Option<(u8, u8)>,
    /// The TM-SDU; `None` if encrypted with a channel allocation (unknown start).
    pub tm_sdu: Option<Vec<u8>>,
    /// LLC type (`None` if encrypted).
    pub llc_type: Option<u8>,
    /// TL-SDU (empty if it does not go to the MLE).
    pub tl_sdu: Vec<u8>,
    pub l3: TetraL3Truth,
}

/// A call as the decoder should rebuild it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TetraCallTruth {
    pub id: u16,
    /// The SSI the first D-SETUP goes to (the group), if it was seen.
    pub called: Option<u32>,
    pub calling: Option<u32>,
    /// Who got the word, without consecutive repetitions.
    pub talkers: Vec<u32>,
    /// Cause of the D-RELEASE; `None` if the call is still open at the end.
    pub cause: Option<u8>,
    /// Traffic: segments, timeslots (one per bit), last usage marker, timeslots with the
    /// traffic AACH, full and half TCH blocks, stolen half slots.
    pub transmissions: u32,
    pub traffic_timeslots: u8,
    pub marker: Option<u8>,
    pub traffic_slots: u32,
    pub tch_full: u32,
    pub tch_halves: u32,
    pub stolen: u32,
}

/// A transmission event for the traffic truth, in the order in which the decoder reads it:
/// the AACH of a burst, then its blocks and the TM-SDUs that complete.
#[derive(Debug, Clone, PartialEq)]
pub enum TrafficTl {
    /// Downlink usage marker (`None` in frame 18).
    Aach {
        burst: usize,
        tn: u8,
        marker: Option<u8>,
    },
    Stch {
        burst: usize,
        tn: u8,
    },
    /// Descrambled bits (432 for the full slot, 216 for half slot 2).
    Tch {
        burst: usize,
        tn: u8,
        half: u8,
        bits: Vec<u8>,
    },
    /// Last TM-SDU of [`UpperGen::sdus`].
    Sdu(usize),
}

/// A traffic segment as the decoder should read it.
#[derive(Debug, Clone, PartialEq)]
pub struct TetraSegmentTruth {
    pub tn: u8,
    pub marker: u8,
    pub call: Option<u16>,
    pub ssi: Option<u32>,
    pub first_burst: usize,
    pub last_burst: usize,
    pub slots: u32,
    pub full: u32,
    pub halves: u32,
    pub stolen: u32,
    /// How it ends: `AACH not traffic`, `other usage marker`, `D-TX CEASED`, `D-RELEASE`,
    /// `still running` (the decoder labels).
    pub end: &'static str,
    /// The TCH blocks, in order.
    pub tch: Vec<Vec<u8>>,
}

/// The traffic of a timeslot of a call (block 39).
#[derive(Debug, Clone)]
pub struct TrafficSlot {
    pub marker: u8,
    /// Message of the first stolen half slot, and whether the second is stolen too.
    pub steal: Option<(Box<Message>, bool)>,
}

/// Field of `n` bits, from the most significant.
fn push(b: &mut Vec<u8>, v: u64, n: usize) {
    b.extend((0..n).rev().map(|k| (v >> k & 1) as u8));
}

fn below(rng: &mut Rng, n: u64) -> u64 {
    rng.next_u64() % n
}

/// True with probability `num`/`den`.
fn chance(rng: &mut Rng, num: u64, den: u64) -> bool {
    below(rng, den) < num
}

fn random_bits(rng: &mut Rng, n: usize) -> Vec<u8> {
    (0..n).map(|_| (rng.next_u64() >> 63) as u8).collect()
}

/// LLC FCS (CRC-32): remainder of the division by the polynomial of x³²·M(x) + x^k·L(x),
/// where L(x) has 32 coefficients at one (the first 32 bits of the message followed by 32
/// zeros, inverted), complemented.
fn fcs32(bits: &[u8]) -> Vec<u8> {
    const G: u64 = 0x1_04c1_1db7;
    let mut m: Vec<u8> = bits.to_vec();
    m.extend([0u8; 32]);
    for b in m.iter_mut().take(32) {
        *b ^= 1;
    }
    for i in 0..bits.len() {
        if m[i] == 1 {
            for k in 0..33 {
                m[i + k] ^= (G >> (32 - k) & 1) as u8;
            }
        }
    }
    m[bits.len()..].iter().map(|b| b ^ 1).collect()
}

/// Address of a MAC-RESOURCE.
#[derive(Debug, Clone, Copy)]
enum Addr {
    /// SSI, USSI or SMI (type 1, 3, 4).
    Plain(u8, u32),
    /// Event label already associated with an SSI.
    Event(u16, u32),
    /// SSI or SMI with event label (5, 7).
    WithEvent(u8, u32, u16),
    SsiUsage(u32, u8),
}

impl Addr {
    fn encode(&self, b: &mut Vec<u8>) {
        match *self {
            Addr::Plain(t, s) => {
                push(b, u64::from(t), 3);
                push(b, u64::from(s), 24);
            }
            Addr::Event(e, _) => {
                push(b, 2, 3);
                push(b, u64::from(e), 10);
            }
            Addr::WithEvent(t, s, e) => {
                push(b, u64::from(t), 3);
                push(b, u64::from(s), 24);
                push(b, u64::from(e), 10);
            }
            Addr::SsiUsage(s, u) => {
                push(b, 6, 3);
                push(b, u64::from(s), 24);
                push(b, u64::from(u), 6);
            }
        }
    }

    fn truth(&self) -> (u8, u32, Option<u16>) {
        match *self {
            Addr::Plain(t, s) => (t, s, None),
            Addr::Event(e, s) => (2, s, Some(e)),
            Addr::WithEvent(t, s, e) => (t, s, Some(e)),
            Addr::SsiUsage(s, u) => (6, s, Some(u16::from(u))),
        }
    }
}

/// Channel allocation: the bits of the element, timeslots and carrier.
#[derive(Debug, Clone)]
struct Alloc {
    bits: Vec<u8>,
    timeslots: u8,
    carrier: u16,
}

/// A message to put into one or more MAC-RESOURCEs.
#[derive(Debug, Clone)]
pub struct Message {
    addr: Addr,
    encryption: u8,
    power: Option<u8>,
    grant: Option<(u8, u8)>,
    alloc: Option<Alloc>,
    /// With fragmentation the allocation goes in the MAC-END instead of at the start.
    alloc_at_end: bool,
    /// Random (encrypted) bits after the allocation flag: start of the TM-SDU unknown.
    encrypted_alloc: Option<Vec<u8>>,
    tm: Vec<u8>,
    llc_type: Option<u8>,
    tl: Vec<u8>,
    l3: TetraL3Truth,
}

/// Fragmentation in progress on a timeslot.
#[derive(Debug, Clone)]
struct Frag {
    msg: Message,
    rest: Vec<u8>,
    fragments: u32,
}

/// An open call in the generator.
#[derive(Debug, Clone, Default)]
struct CallState {
    id: u16,
    group: u32,
    calling: u32,
    connected: bool,
    /// With traffic: usage marker, timeslot on the main carrier (`None` if on another one),
    /// D-SETUP delivered, traffic timeslot in progress, burst from which the next step can
    /// come.
    marker: u8,
    tn: Option<u8>,
    /// Concrete timeslot on another carrier (only with multi-carrier trunking).
    trunk_tn: Option<u8>,
    carrier: u16,
    active: bool,
    talking: bool,
    next_step: usize,
}

/// Result of [`UpperGen::place`].
enum Placed {
    /// Placed; the block continues.
    Yes,
    /// Placed as the start of a fragmentation: the block is full.
    Full,
    /// No room: the message waits for the next block.
    No(Box<Message>),
}

/// Generator of the content of the control blocks of a cell.
#[derive(Debug)]
pub struct UpperGen {
    carrier: u16,
    frag: [Option<Frag>; 4],
    labels: Vec<(u16, u32)>,
    calls: Vec<CallState>,
    next_call: u16,
    /// Message that did not fit into the previous block.
    pending: Option<Message>,
    pub sdus: Vec<TetraSduTruth>,
    pub calls_done: Vec<TetraCallTruth>,
    /// Calls with traffic (block 39).
    traffic: bool,
    /// Multi-carrier trunking (block 43): the calls on another carrier are really transmitted
    /// on a second carrier (the one following the main one).
    trunk: bool,
    /// Burst being built.
    now: usize,
    pub timeline: Vec<TrafficTl>,
    pub segments: Vec<TetraSegmentTruth>,
}

/// Header bits after the address and minimum content length of a fragment.
const MIN_FRAGMENT: usize = 8;

impl UpperGen {
    pub fn new(carrier: u16, rng: &mut Rng) -> Self {
        UpperGen {
            carrier,
            frag: [None, None, None, None],
            labels: Vec::new(),
            calls: Vec::new(),
            next_call: 1 + below(rng, 16000) as u16,
            pending: None,
            sdus: Vec::new(),
            calls_done: Vec::new(),
            traffic: false,
            trunk: false,
            now: 0,
            timeline: Vec::new(),
            segments: Vec::new(),
        }
    }

    /// With traffic calls.
    pub fn with_traffic(mut self) -> Self {
        self.traffic = true;
        self
    }

    /// With multi-carrier trunking (it implies traffic).
    pub fn with_trunk(mut self) -> Self {
        self.traffic = true;
        self.trunk = true;
        self
    }

    /// True with traffic calls.
    pub fn traffic(&self) -> bool {
        self.traffic
    }

    /// The burst being built.
    pub fn set_burst(&mut self, burst: usize) {
        self.now = burst;
    }

    /// End of the transmission: the calls and the traffic segments of the truth, from the
    /// events in the order in which the decoder reads them (a message still being fragmented
    /// or pending has not arrived). The word goes to the transmitting party of the D-TX
    /// GRANTED or, without one, to the receiver if it is not the called party of the D-SETUP;
    /// the open calls remain without cause. The traffic follows the tracker rules: one
    /// segment per timeslot and usage marker, from the traffic AACH to the first AACH that is
    /// not (or with another marker), to the D-TX CEASED or the D-RELEASE of the call of the
    /// marker; the marker belongs to the call (and the SSI) of the last TM-SDU addressed with
    /// that marker.
    pub fn finish(&mut self) {
        let mut t = Truth::default();
        for ev in std::mem::take(&mut self.timeline) {
            match ev {
                TrafficTl::Aach { burst, tn, marker } => t.aach(burst, tn, marker),
                TrafficTl::Stch { tn, .. } => {
                    if let Some(s) = t.open[usize::from(tn - 1)].as_mut() {
                        s.stolen += 1;
                    }
                }
                TrafficTl::Tch { tn, half, bits, .. } => {
                    if let Some(s) = t.open[usize::from(tn - 1)].as_mut() {
                        if half == 0 {
                            s.full += 1;
                        } else {
                            s.halves += 1;
                        }
                        s.tch.push(bits);
                    }
                }
                TrafficTl::Sdu(i) => t.sdu(&self.sdus[i]),
            }
        }
        for tn in 0..4 {
            t.close(tn, "still running");
        }
        self.calls_done = t.done;
        self.calls_done.extend(t.calls);
        self.segments = t.segments;
    }

    /// True if a message of a call is being fragmented or is pending: meanwhile no call
    /// steps, so the PDUs of a call arrive in the order in which they are born.
    fn busy(&self) -> bool {
        let call = |m: &Message| {
            matches!(
                m.l3,
                TetraL3Truth::Setup { .. }
                    | TetraL3Truth::Connect { .. }
                    | TetraL3Truth::TxGranted { .. }
                    | TetraL3Truth::TxCeased { .. }
                    | TetraL3Truth::Release { .. }
            )
        };
        self.pending.as_ref().is_some_and(call) || self.frag.iter().flatten().any(|f| call(&f.msg))
    }

    /// Content of a control block of `n` bits (124 or 268) in the burst `burst`, at the time
    /// `t`. `None` if the block is a SYSINFO (the caller writes it).
    pub fn control(
        &mut self,
        rng: &mut Rng,
        n: usize,
        burst: usize,
        t: (u8, u8, u8),
    ) -> Option<Vec<u8>> {
        let tn = usize::from(t.0 - 1);
        let mut b = Vec::with_capacity(n);
        if let Some(f) = self.frag[tn].take() {
            if !self.continue_frag(rng, &mut b, n, f, tn, burst, t) {
                return Some(b);
            }
        } else if n == 124 && chance(rng, 1, 5) {
            return None;
        } else if chance(rng, 1, 8) {
            self.access_define(rng, &mut b);
        }
        for _ in 0..3 {
            let room = n - b.len();
            if room <= 16 {
                break;
            }
            let msg = match self.pending.take() {
                Some(m) => m,
                None if chance(rng, 1, 4) => break,
                None => self.message(rng),
            };
            match self.place(&mut b, n, msg, tn, burst, t) {
                Placed::Yes => {}
                Placed::Full => return Some(b),
                Placed::No(m) => {
                    self.pending = Some(*m);
                    break;
                }
            }
        }
        if n - b.len() > 16 {
            // Null PDU: 0000000 000010 000.
            push(&mut b, 0b10_000, 16);
        }
        b.resize(n, 0);
        Some(b)
    }

    /// ACCESS-DEFINE (32, 48 or 56 bits).
    fn access_define(&mut self, rng: &mut Rng, b: &mut Vec<u8>) {
        push(b, 0b10_01, 4);
        push(b, below(rng, 2), 1);
        push(b, below(rng, 4), 2);
        push(b, below(rng, 1 << 12), 12); // IMM, WT, Nu
        push(b, below(rng, 2), 1);
        push(b, below(rng, 16), 4);
        push(b, below(rng, 8), 3);
        match below(rng, 3) {
            1 => {
                push(b, 1, 2);
                push(b, below(rng, 1 << 16), 16);
            }
            2 => {
                push(b, 2, 2);
                push(b, below(rng, 1 << 24), 24);
            }
            _ => push(b, 0, 2),
        }
        push(b, 0, 3);
    }

    /// Header of the MAC-RESOURCE up to the end of the channel allocation.
    fn resource_header(msg: &Message, fill: bool, li: u8, with_alloc: bool) -> Vec<u8> {
        let mut h = vec![0, 0, u8::from(fill), 0];
        push(&mut h, u64::from(msg.encryption), 2);
        h.push(0);
        push(&mut h, u64::from(li), 6);
        msg.addr.encode(&mut h);
        match msg.power {
            Some(p) => {
                h.push(1);
                push(&mut h, u64::from(p), 4);
            }
            None => h.push(0),
        }
        match msg.grant {
            Some((c, o)) => {
                h.push(1);
                push(&mut h, u64::from(c), 4);
                push(&mut h, u64::from(o), 4);
            }
            None => h.push(0),
        }
        if let Some(e) = &msg.encrypted_alloc {
            h.push(1);
            h.extend(e);
        } else {
            match (&msg.alloc, with_alloc) {
                (Some(a), true) => {
                    h.push(1);
                    h.extend(&a.bits);
                }
                _ => h.push(0),
            }
        }
        h
    }

    /// Puts the message in the block: whole, or as the start of a fragmentation.
    /// Returns false if the block is full.
    fn place(
        &mut self,
        b: &mut Vec<u8>,
        n: usize,
        msg: Message,
        tn: usize,
        burst: usize,
        t: (u8, u8, u8),
    ) -> Placed {
        let room = n - b.len();
        let header_len = Self::resource_header(&msg, false, 0, true).len();
        let total = header_len + msg.tm.len();
        let octets = total.div_ceil(8);
        if octets * 8 <= room && octets <= 58 {
            let fill = !total.is_multiple_of(8);
            let mut pdu = Self::resource_header(&msg, fill, octets as u8, true);
            pdu.extend(&msg.tm);
            if fill {
                pdu.push(1);
                pdu.resize(octets * 8, 0);
            }
            b.extend(pdu);
            self.record(msg, 1, burst, t);
            return Placed::Yes;
        }
        let start_alloc = !msg.alloc_at_end;
        let start_len = Self::resource_header(&msg, false, 63, start_alloc).len();
        if room < start_len + MIN_FRAGMENT || self.frag[tn].is_some() {
            return Placed::No(Box::new(msg));
        }
        // The first fragment fills the block; if the TM-SDU would fit entirely (only the
        // rounding to the octet is missing) the rest are fill bits and the MAC-END carries no
        // data.
        let avail = room - start_len;
        let take = avail.min(msg.tm.len());
        let fill = take < avail;
        let mut pdu = Self::resource_header(&msg, fill, 63, start_alloc);
        pdu.extend(&msg.tm[..take]);
        if fill {
            pdu.push(1);
        }
        pdu.resize(room, 0);
        b.extend(pdu);
        let rest = msg.tm[take..].to_vec();
        self.frag[tn] = Some(Frag {
            msg,
            rest,
            fragments: 1,
        });
        Placed::Full
    }

    /// A block with the fragmentation in progress: MAC-END if the rest fits (then the block
    /// continues), otherwise MAC-FRAG (which fills it). Returns true if the block still has
    /// room.
    #[allow(clippy::too_many_arguments)]
    fn continue_frag(
        &mut self,
        rng: &mut Rng,
        b: &mut Vec<u8>,
        n: usize,
        mut f: Frag,
        tn: usize,
        burst: usize,
        t: (u8, u8, u8),
    ) -> bool {
        let end_alloc = if f.msg.alloc_at_end {
            f.msg.alloc.as_ref().map(|a| a.bits.clone())
        } else {
            None
        };
        let end_grant = if chance(rng, 1, 6) {
            Some((below(rng, 16) as u8, below(rng, 16) as u8))
        } else {
            None
        };
        let header = 13 + end_grant.map_or(0, |_| 8) + end_alloc.as_ref().map_or(0, Vec::len);
        let total = header + f.rest.len();
        let octets = total.div_ceil(8);
        if octets * 8 <= n {
            let fill = !total.is_multiple_of(8);
            let mut pdu = vec![0, 1, 1, u8::from(fill), 0];
            push(&mut pdu, octets as u64, 6);
            match end_grant {
                Some((c, o)) => {
                    pdu.push(1);
                    push(&mut pdu, u64::from(c), 4);
                    push(&mut pdu, u64::from(o), 4);
                }
                None => pdu.push(0),
            }
            match &end_alloc {
                Some(a) => {
                    pdu.push(1);
                    pdu.extend(a);
                }
                None => pdu.push(0),
            }
            pdu.extend(&f.rest);
            if fill {
                pdu.push(1);
                pdu.resize(octets * 8, 0);
            }
            b.extend(pdu);
            if end_grant.is_some() {
                f.msg.grant = end_grant;
            }
            self.record(f.msg, f.fragments + 1, burst, t);
            return true;
        }
        let space = n - 4;
        let take = f.rest.len().saturating_sub(1).min(space);
        let fill = take < space;
        b.extend([0, 1, 0, u8::from(fill)]);
        b.extend(&f.rest[..take]);
        if fill {
            b.push(1);
        }
        b.resize(n, 0);
        f.rest.drain(..take);
        f.fragments += 1;
        self.frag[tn] = Some(f);
        false
    }

    fn record(&mut self, msg: Message, fragments: u32, burst: usize, t: (u8, u8, u8)) {
        let (addr_type, ssi, label) = msg.addr.truth();
        if let Addr::WithEvent(_, s, e) = msg.addr {
            self.labels.retain(|(l, _)| *l != e);
            self.labels.push((e, s));
        }
        self.timeline.push(TrafficTl::Sdu(self.sdus.len()));
        if let TetraL3Truth::Setup { call, .. }
        | TetraL3Truth::TxGranted { call, .. }
        | TetraL3Truth::TxCeased { call }
        | TetraL3Truth::Release { call, .. } = msg.l3
            && let Some(i) = self.calls.iter().position(|c| c.id == call && c.marker > 0)
        {
            // The traffic follows the delivery of the call steps.
            let c = &mut self.calls[i];
            match msg.l3 {
                TetraL3Truth::Setup { .. } => {
                    c.active = true;
                    c.talking = true;
                }
                TetraL3Truth::TxGranted { grant: 0 | 3, .. } => c.talking = true,
                TetraL3Truth::TxCeased { .. } => c.talking = false,
                TetraL3Truth::Release { .. } => {
                    self.calls.remove(i);
                }
                _ => {}
            }
        }
        self.sdus.push(TetraSduTruth {
            burst,
            time: t,
            addr_type,
            ssi,
            label,
            encryption: msg.encryption,
            fragments,
            chan_alloc: msg.alloc.as_ref().map(|a| (a.timeslots, a.carrier)),
            slot_grant: msg.grant,
            tm_sdu: msg.encrypted_alloc.is_none().then_some(msg.tm),
            llc_type: msg.llc_type,
            tl_sdu: msg.tl,
            l3: msg.l3,
        });
    }

    /// A random address for a message to a station.
    fn address(&self, rng: &mut Rng, ssi: u32) -> Addr {
        match below(rng, 10) {
            0 => Addr::Plain(3, ssi),
            1 => Addr::Plain(4, ssi),
            2 | 3 => Addr::WithEvent(
                if chance(rng, 1, 2) { 5 } else { 7 },
                ssi,
                below(rng, 1024) as u16,
            ),
            // With traffic the usage marker only belongs to the calls.
            4 if self.traffic => Addr::Plain(1, ssi),
            4 => Addr::SsiUsage(ssi, 4 + below(rng, 60) as u8),
            5 => match self.labels.iter().find(|(_, s)| *s == ssi) {
                Some(&(e, s)) => Addr::Event(e, s),
                None => Addr::Plain(1, ssi),
            },
            _ => Addr::Plain(1, ssi),
        }
    }

    fn alloc(&self, rng: &mut Rng) -> Alloc {
        let mut bits = Vec::new();
        push(&mut bits, below(rng, 4), 2);
        let timeslots = 1u8 << below(rng, 3); // TN 4, 3 o 2
        push(&mut bits, u64::from(timeslots), 4);
        push(&mut bits, 1 + below(rng, 3), 2); // never the enhanced element
        push(&mut bits, below(rng, 4), 2);
        let carrier = if chance(rng, 2, 3) {
            self.carrier
        } else {
            below(rng, 4096) as u16
        };
        push(&mut bits, u64::from(carrier), 12);
        if chance(rng, 1, 4) {
            bits.push(1);
            push(&mut bits, below(rng, 1 << 10), 10);
        } else {
            bits.push(0);
        }
        let monitoring = below(rng, 4);
        push(&mut bits, monitoring, 2);
        if monitoring == 0 {
            push(&mut bits, below(rng, 4), 2);
        }
        Alloc {
            bits,
            timeslots,
            carrier,
        }
    }

    /// A random message (or the next step of a call).
    fn message(&mut self, rng: &mut Rng) -> Message {
        let mut alloc = None;
        let mut kind = below(rng, 20);
        if self.busy() && (4..=10).contains(&kind) {
            kind = [0, 11, 13, 15][below(rng, 4) as usize];
        }
        let (addr, tl, l3) = match kind {
            0..=3 => {
                let (tl, l3) = nwrk_broadcast(rng);
                (Addr::Plain(1, 0xff_ffff), tl, l3)
            }
            4..=10 if self.traffic => match self.traffic_step(rng, None) {
                Some(m) => return m,
                None => {
                    let (tl, l3) = nwrk_broadcast(rng);
                    (Addr::Plain(1, 0xff_ffff), tl, l3)
                }
            },
            4..=10 => {
                let (ssi, tl, l3, with_alloc) = self.call_step(rng);
                if with_alloc {
                    alloc = Some(self.alloc(rng));
                }
                let addr = self.address(rng, ssi);
                (addr, tl, l3)
            }
            11 | 12 => {
                let calling = 1 + below(rng, (1 << 24) - 1) as u32;
                let to = 1 + below(rng, 100_000) as u32;
                let (tl, l3) = sds(rng, calling);
                (self.address(rng, to), tl, l3)
            }
            13 | 14 => {
                let ty = [5u8, 6, 7, 9, 10, 11, 12][below(rng, 7) as usize];
                let mut tl = vec![0, 0, 1];
                push(&mut tl, u64::from(ty), 4);
                let extra = below(rng, 40) as usize;
                tl.extend(random_bits(rng, extra));
                let to = 1 + below(rng, 100_000) as u32;
                (self.address(rng, to), tl, TetraL3Truth::Mm(ty))
            }
            15 => {
                let ty = [0u8, 1, 4, 5, 6][below(rng, 5) as usize];
                let mut tl = vec![1, 0, 1];
                push(&mut tl, u64::from(ty), 3);
                let extra = below(rng, 30) as usize;
                tl.extend(random_bits(rng, extra));
                (Addr::Plain(1, 0xff_ffff), tl, TetraL3Truth::MleOther(ty))
            }
            16 | 17 => return self.encrypted(rng),
            _ => {
                // Advanced link: nothing for the MLE.
                let mut tm = Vec::new();
                push(&mut tm, 10, 4);
                tm.push(below(rng, 2) as u8);
                push(&mut tm, below(rng, 256), 8);
                push(&mut tm, below(rng, 256), 8);
                let extra = below(rng, 60) as usize;
                tm.extend(random_bits(rng, extra));
                let to = 1 + below(rng, 100_000) as u32;
                let addr = self.address(rng, to);
                return self.finish_message(
                    rng,
                    addr,
                    tm,
                    Some(10),
                    Vec::new(),
                    TetraL3Truth::None,
                    None,
                );
            }
        };
        let (tm, llc_type) = llc(rng, &tl);
        self.finish_message(rng, addr, tm, Some(llc_type), tl, l3, alloc)
    }

    #[allow(clippy::too_many_arguments)]
    fn finish_message(
        &mut self,
        rng: &mut Rng,
        addr: Addr,
        tm: Vec<u8>,
        llc_type: Option<u8>,
        tl: Vec<u8>,
        l3: TetraL3Truth,
        alloc: Option<Alloc>,
    ) -> Message {
        Message {
            addr,
            encryption: 0,
            power: chance(rng, 1, 8).then(|| below(rng, 16) as u8),
            grant: chance(rng, 1, 8).then(|| (below(rng, 16) as u8, below(rng, 16) as u8)),
            alloc_at_end: chance(rng, 1, 2),
            alloc,
            encrypted_alloc: None,
            tm,
            llc_type,
            tl,
            l3,
        }
    }

    /// An encrypted message: random content, sometimes with an (encrypted) allocation.
    fn encrypted(&mut self, rng: &mut Rng) -> Message {
        let to = 1 + below(rng, 100_000) as u32;
        let addr = Addr::Plain(1, to);
        let n = 20 + below(rng, 300) as usize;
        let tm = random_bits(rng, n);
        let encrypted_alloc = chance(rng, 1, 3).then(|| random_bits(rng, 25));
        Message {
            addr,
            encryption: 1 + below(rng, 3) as u8,
            power: None,
            grant: None,
            alloc: None,
            alloc_at_end: false,
            encrypted_alloc,
            tm,
            llc_type: None,
            tl: Vec::new(),
            l3: TetraL3Truth::None,
        }
    }

    /// The next step of a call (or a new call): SSI it goes to, TL-SDU, truth, and whether it
    /// carries the channel allocation.
    fn call_step(&mut self, rng: &mut Rng) -> (u32, Vec<u8>, TetraL3Truth, bool) {
        let mut tl = vec![0, 1, 0];
        if self.calls.is_empty() || (self.calls.len() < 3 && chance(rng, 1, 4)) {
            let id = self.next_call;
            self.next_call = if id >= 16383 { 1 } else { id + 1 };
            let group = 1_000_000 + below(rng, 1000) as u32;
            let calling = 2_000_000 + below(rng, 1000) as u32;
            push(&mut tl, 7, 5);
            push(&mut tl, u64::from(id), 14);
            push(&mut tl, below(rng, 16), 4);
            push(&mut tl, below(rng, 4), 2); // hook, duplex
            let enc = below(rng, 2);
            // Voice, encryption, group, two voice service bits.
            push(&mut tl, (enc << 4) | (1 << 2) | below(rng, 4), 8);
            push(&mut tl, 0, 2);
            push(&mut tl, below(rng, 2), 1);
            push(&mut tl, below(rng, 16), 4);
            tl.push(1); // O-bit
            if chance(rng, 1, 3) {
                tl.push(1);
                push(&mut tl, below(rng, 64), 6);
            } else {
                tl.push(0);
            }
            if chance(rng, 1, 4) {
                tl.push(1);
                push(&mut tl, below(rng, 1 << 24), 24);
            } else {
                tl.push(0);
            }
            tl.push(1);
            push(&mut tl, 1, 2);
            push(&mut tl, u64::from(calling), 24);
            tl.push(0); // no type 3 element
            self.calls.push(CallState {
                id,
                group,
                calling,
                ..CallState::default()
            });
            let l3 = TetraL3Truth::Setup {
                call: id,
                calling: Some(calling),
                group: true,
            };
            return (group, tl, l3, true);
        }
        let i = below(rng, self.calls.len() as u64) as usize;
        let c = &mut self.calls[i];
        let id = c.id;
        if !c.connected {
            c.connected = true;
            push(&mut tl, 2, 5);
            push(&mut tl, u64::from(id), 14);
            push(&mut tl, below(rng, 16), 4);
            push(&mut tl, below(rng, 4), 2);
            push(&mut tl, 0, 2);
            push(&mut tl, below(rng, 4), 2); // permission, owner
            if chance(rng, 1, 2) {
                tl.push(1);
                for n in [4, 8, 24, 6] {
                    if chance(rng, 1, 3) {
                        tl.push(1);
                        push(&mut tl, below(rng, 1 << n), n);
                    } else {
                        tl.push(0);
                    }
                }
                tl.push(0);
            } else {
                tl.push(0);
            }
            let to = c.calling;
            return (to, tl, TetraL3Truth::Connect { call: id }, true);
        }
        match below(rng, 9) {
            0..=5 => {
                let group = c.group;
                let member = 2_000_000 + below(rng, 1000) as u32;
                let grant = [0u8, 0, 3, 1, 2][below(rng, 5) as usize];
                // To the transmitting party (to the group), or directly to the terminal without
                // indicating it.
                let direct = grant == 0 && chance(rng, 1, 3);
                push(&mut tl, 11, 5);
                push(&mut tl, u64::from(id), 14);
                push(&mut tl, u64::from(grant), 2);
                push(&mut tl, below(rng, 2), 1);
                push(&mut tl, below(rng, 2), 1);
                tl.push(0);
                let party = (!direct).then_some(member);
                tl.push(1);
                tl.push(0);
                match party {
                    Some(p) => {
                        tl.push(1);
                        push(&mut tl, 1, 2);
                        push(&mut tl, u64::from(p), 24);
                    }
                    None => tl.push(0),
                }
                tl.push(0);
                let to = if direct { member } else { group };
                let l3 = TetraL3Truth::TxGranted {
                    call: id,
                    grant,
                    party,
                };
                (to, tl, l3, false)
            }
            6 => {
                push(&mut tl, 9, 5);
                push(&mut tl, u64::from(id), 14);
                push(&mut tl, below(rng, 2), 1);
                tl.push(0);
                (c.group, tl, TetraL3Truth::TxCeased { call: id }, false)
            }
            _ => {
                let cause = below(rng, 15) as u8;
                push(&mut tl, 6, 5);
                push(&mut tl, u64::from(id), 14);
                push(&mut tl, u64::from(cause), 5);
                let notification = chance(rng, 1, 2).then(|| below(rng, 64) as u8);
                match notification {
                    Some(n) => {
                        tl.extend([1, 1]);
                        push(&mut tl, u64::from(n), 6);
                        tl.push(0);
                    }
                    None => tl.push(0),
                }
                let c = self.calls.remove(i);
                (
                    c.group,
                    tl,
                    TetraL3Truth::Release {
                        call: id,
                        cause,
                        notification,
                    },
                    false,
                )
            }
        }
    }
}

impl UpperGen {
    /// The next step of a traffic call, or a new call, if there is one to do now. With `on`
    /// only a short step (D-TX GRANTED, D-TX CEASED, D-RELEASE) of the call that has the
    /// traffic on that timeslot, for a stolen half slot.
    fn traffic_step(&mut self, rng: &mut Rng, on: Option<u8>) -> Option<Message> {
        if on.is_none() && self.calls.len() < 3 && (self.calls.is_empty() || chance(rng, 1, 3)) {
            return Some(self.traffic_call(rng));
        }
        let now = self.now;
        let i = self.calls.iter().position(|c| {
            c.marker > 0
                && c.active
                && c.next_step <= now
                && on.is_none_or(|t| c.tn == Some(t) && c.connected)
        })?;
        let gap = 12 + below(rng, 40) as usize;
        let c = &mut self.calls[i];
        c.next_step = now + gap;
        let (id, group, calling, marker) = (c.id, c.group, c.calling, c.marker);
        let (tn, carrier, trunk_tn) = (c.tn, c.carrier, c.trunk_tn);
        let mut tl = vec![0, 1, 0];
        let (addr, l3, alloc) = if !c.connected {
            c.connected = true;
            push(&mut tl, 2, 5);
            push(&mut tl, u64::from(id), 14);
            push(&mut tl, below(rng, 16), 4);
            push(&mut tl, below(rng, 4), 2);
            push(&mut tl, 0, 2);
            push(&mut tl, below(rng, 4), 2);
            tl.push(0);
            let alloc = self.traffic_alloc(rng, tn.or(trunk_tn), carrier);
            (
                Addr::SsiUsage(calling, marker),
                TetraL3Truth::Connect { call: id },
                Some(alloc),
            )
        } else {
            let r = below(rng, 6);
            if (c.talking && r <= 2) || (!c.talking && r == 4) {
                push(&mut tl, 9, 5);
                push(&mut tl, u64::from(id), 14);
                push(&mut tl, below(rng, 2), 1);
                tl.push(0);
                (
                    self.address(rng, group),
                    TetraL3Truth::TxCeased { call: id },
                    None,
                )
            } else if r == 5 {
                let cause = below(rng, 15) as u8;
                push(&mut tl, 6, 5);
                push(&mut tl, u64::from(id), 14);
                push(&mut tl, u64::from(cause), 5);
                tl.push(0);
                let l3 = TetraL3Truth::Release {
                    call: id,
                    cause,
                    notification: None,
                };
                (self.address(rng, group), l3, None)
            } else {
                let member = 2_000_000 + below(rng, 1000) as u32;
                let grant = [0u8, 0, 3, 3, 1, 2][below(rng, 6) as usize];
                push(&mut tl, 11, 5);
                push(&mut tl, u64::from(id), 14);
                push(&mut tl, u64::from(grant), 2);
                push(&mut tl, below(rng, 2), 1);
                tl.push(0); // encryption
                tl.push(0);
                tl.extend([1, 0, 1]);
                push(&mut tl, 1, 2);
                push(&mut tl, u64::from(member), 24);
                tl.push(0);
                let l3 = TetraL3Truth::TxGranted {
                    call: id,
                    grant,
                    party: Some(member),
                };
                (self.address(rng, group), l3, None)
            }
        };
        let (tm, llc_type) = llc(rng, &tl);
        if on.is_some() {
            // In the stolen half slot: a single short message, without other elements.
            return Some(Message {
                addr,
                encryption: 0,
                power: None,
                grant: None,
                alloc: None,
                alloc_at_end: false,
                encrypted_alloc: None,
                tm,
                llc_type: Some(llc_type),
                tl,
                l3,
            });
        }
        Some(self.finish_message(rng, addr, tm, Some(llc_type), tl, l3, alloc))
    }

    /// A new traffic call: the D-SETUP to the group with the usage marker and the channel
    /// allocation (a free timeslot of the main carrier, or another carrier).
    fn traffic_call(&mut self, rng: &mut Rng) -> Message {
        let id = self.next_call;
        self.next_call = if id >= 16383 { 1 } else { id + 1 };
        let group = 1_000_000 + below(rng, 1000) as u32;
        let calling = 2_000_000 + below(rng, 1000) as u32;
        let free: Vec<u8> = (2..=4)
            .filter(|t| !self.calls.iter().any(|c| c.tn == Some(*t)))
            .collect();
        let tn = (!free.is_empty() && chance(rng, 3, 4))
            .then(|| free[below(rng, free.len() as u64) as usize]);
        let marker = loop {
            let m = 4 + below(rng, 60) as u8;
            if !self.calls.iter().any(|c| c.marker == m) {
                break m;
            }
        };
        // Carrier of the call: the main one, or another. With multi-carrier trunking the
        // other carrier is the one following the main one (so it stays in the band of the
        // recording), with a concrete timeslot; without, any other carrier.
        let (carrier, trunk_tn) = match tn {
            Some(_) => (self.carrier, None),
            None if self.trunk => {
                let carrier = (u64::from(self.carrier) + 1) % 4096;
                let free_t: Vec<u8> = (2..=4)
                    .filter(|t| {
                        !self
                            .calls
                            .iter()
                            .any(|c| c.carrier == carrier as u16 && c.trunk_tn == Some(*t))
                    })
                    .collect();
                let tt = if free_t.is_empty() {
                    2 + below(rng, 3) as u8
                } else {
                    free_t[below(rng, free_t.len() as u64) as usize]
                };
                (carrier as u16, Some(tt))
            }
            None => (
                ((u64::from(self.carrier) + 1 + below(rng, 4095)) % 4096) as u16,
                None,
            ),
        };
        self.calls.push(CallState {
            id,
            group,
            calling,
            marker,
            tn,
            trunk_tn,
            carrier,
            next_step: self.now + 12 + below(rng, 40) as usize,
            ..CallState::default()
        });
        let mut tl = vec![0, 1, 0];
        push(&mut tl, 7, 5);
        push(&mut tl, u64::from(id), 14);
        push(&mut tl, below(rng, 16), 4);
        push(&mut tl, below(rng, 4), 2);
        push(&mut tl, (1 << 2) | below(rng, 4), 8); // clear group voice
        push(&mut tl, 0, 2);
        push(&mut tl, below(rng, 2), 1);
        push(&mut tl, below(rng, 16), 4);
        tl.extend([1, 0, 0, 1]); // O-bit; no notification nor temporary address
        push(&mut tl, 1, 2);
        push(&mut tl, u64::from(calling), 24);
        tl.push(0);
        let l3 = TetraL3Truth::Setup {
            call: id,
            calling: Some(calling),
            group: true,
        };
        let (tm, llc_type) = llc(rng, &tl);
        let alloc = self.traffic_alloc(rng, tn.or(trunk_tn), carrier);
        self.finish_message(
            rng,
            Addr::SsiUsage(group, marker),
            tm,
            Some(llc_type),
            tl,
            l3,
            Some(alloc),
        )
    }

    /// Usage marker of the call that has the traffic on timeslot `tn` of another carrier
    /// (only with multi-carrier trunking), or `None`.
    pub fn other_traffic(&self, tn: u8) -> Option<u8> {
        self.calls
            .iter()
            .find(|c| c.trunk_tn == Some(tn) && c.carrier != self.carrier && c.active && c.talking)
            .map(|c| c.marker)
    }

    /// Channel allocation of a traffic call: its timeslot on the main carrier (without
    /// extension), or a timeslot of another carrier.
    fn traffic_alloc(&self, rng: &mut Rng, tn: Option<u8>, carrier: u16) -> Alloc {
        let t = tn.unwrap_or(2 + below(rng, 3) as u8);
        let timeslots = 1u8 << (4 - t);
        let mut bits = Vec::new();
        push(&mut bits, below(rng, 4), 2);
        push(&mut bits, u64::from(timeslots), 4);
        push(&mut bits, if chance(rng, 1, 2) { 3 } else { 1 }, 2);
        push(&mut bits, below(rng, 4), 2);
        push(&mut bits, u64::from(carrier), 12);
        bits.push(0);
        let monitoring = 1 + below(rng, 3);
        push(&mut bits, monitoring, 2);
        Alloc {
            bits,
            timeslots,
            carrier,
        }
    }

    /// The traffic of timeslot `t` (TN, FN, MN) if a call has it: its usage marker and,
    /// sometimes, a call step in a stolen half slot. In frame 18 and while a fragmentation is
    /// in progress on the timeslot (which must end in the control blocks) no traffic.
    pub fn traffic_slot(&mut self, rng: &mut Rng, t: (u8, u8, u8)) -> Option<TrafficSlot> {
        if !self.traffic || t.1 == 18 || self.frag[usize::from(t.0 - 1)].is_some() {
            return None;
        }
        let marker = self
            .calls
            .iter()
            .find(|c| c.tn == Some(t.0) && c.active && c.talking)?
            .marker;
        let steal = if !self.busy() && chance(rng, 1, 2) {
            self.traffic_step(rng, Some(t.0)).map(|m| {
                let ends = matches!(
                    m.l3,
                    TetraL3Truth::TxCeased { .. } | TetraL3Truth::Release { .. }
                );
                let second = ends || chance(rng, 1, 3);
                (Box::new(m), second)
            })
        } else {
            None
        };
        Some(TrafficSlot { marker, steal })
    }

    /// The first stolen half slot (124 bits) with the message: a MAC-RESOURCE with length 62
    /// if the second is stolen too, otherwise with its length and a null PDU. If the message
    /// does not fit it waits for the control blocks.
    pub fn stolen_block(
        &mut self,
        msg: Message,
        second: bool,
        burst: usize,
        t: (u8, u8, u8),
    ) -> Option<Vec<u8>> {
        let total = Self::resource_header(&msg, false, 0, true).len() + msg.tm.len();
        let octets = total.div_ceil(8);
        if (second && total > 124) || (!second && octets * 8 > 124) {
            self.pending = Some(msg);
            return None;
        }
        let (fill, li) = if second {
            (total < 124, 62)
        } else {
            (!total.is_multiple_of(8), octets as u8)
        };
        let mut b = Self::resource_header(&msg, fill, li, true);
        b.extend(&msg.tm);
        if fill {
            b.push(1);
        }
        if !second {
            b.resize(octets * 8, 0);
            if 124 - b.len() > 16 {
                push(&mut b, 0b10_000, 16);
            }
        }
        b.resize(124, 0);
        self.record(msg, 1, burst, t);
        Some(b)
    }
}

/// Call identifier of an expected layer 3.
fn call_of(l3: &TetraL3Truth) -> Option<u16> {
    match l3 {
        TetraL3Truth::Setup { call, .. }
        | TetraL3Truth::Connect { call }
        | TetraL3Truth::TxGranted { call, .. }
        | TetraL3Truth::TxCeased { call }
        | TetraL3Truth::Release { call, .. } => Some(*call),
        _ => None,
    }
}

/// The decoder rules (traffic tracker and calls) on the expected events.
#[derive(Default)]
struct Truth {
    markers: HashMap<u8, (Option<u16>, u32)>,
    open: [Option<TetraSegmentTruth>; 4],
    segments: Vec<TetraSegmentTruth>,
    calls: Vec<TetraCallTruth>,
    done: Vec<TetraCallTruth>,
}

impl Truth {
    fn call(&mut self, id: u16) -> usize {
        match self.calls.iter().position(|c| c.id == id) {
            Some(i) => i,
            None => {
                self.calls.push(TetraCallTruth {
                    id,
                    ..TetraCallTruth::default()
                });
                self.calls.len() - 1
            }
        }
    }

    fn close(&mut self, k: usize, end: &'static str) {
        let Some(mut s) = self.open[k].take() else {
            return;
        };
        s.end = end;
        if let Some(id) = s.call {
            let i = self.call(id);
            let c = &mut self.calls[i];
            c.transmissions += 1;
            c.traffic_timeslots |= 1 << (4 - s.tn);
            c.marker = Some(s.marker);
            c.traffic_slots += s.slots;
            c.tch_full += s.full;
            c.tch_halves += s.halves;
            c.stolen += s.stolen;
        }
        self.segments.push(s);
    }

    fn aach(&mut self, burst: usize, tn: u8, marker: Option<u8>) {
        let k = usize::from(tn - 1);
        match marker {
            None => {}
            Some(m) if m >= 4 => {
                if let Some(s) = self.open[k].as_mut().filter(|s| s.marker == m) {
                    s.slots += 1;
                    s.last_burst = burst;
                    return;
                }
                self.close(k, "other usage marker");
                let (call, ssi) = self
                    .markers
                    .get(&m)
                    .map_or((None, None), |&(c, s)| (c, Some(s)));
                self.open[k] = Some(TetraSegmentTruth {
                    tn,
                    marker: m,
                    call,
                    ssi,
                    first_burst: burst,
                    last_burst: burst,
                    slots: 1,
                    full: 0,
                    halves: 0,
                    stolen: 0,
                    end: "",
                    tch: Vec::new(),
                });
            }
            Some(_) => self.close(k, "AACH not traffic"),
        }
    }

    fn sdu(&mut self, s: &TetraSduTruth) {
        let call = call_of(&s.l3);
        if s.addr_type == 6 {
            let m = s.label.unwrap_or(0) as u8;
            self.markers.insert(m, (call, s.ssi));
            for seg in self.open.iter_mut().flatten() {
                if seg.marker == m && seg.ssi.is_none() {
                    seg.call = call;
                    seg.ssi = Some(s.ssi);
                }
            }
        }
        let end = match &s.l3 {
            TetraL3Truth::TxCeased { call } => Some((*call, "D-TX CEASED")),
            TetraL3Truth::Release { call, .. } => Some((*call, "D-RELEASE")),
            _ => None,
        };
        if let Some((c, end)) = end {
            for k in 0..4 {
                if self.open[k].as_ref().is_some_and(|x| x.call == Some(c)) {
                    self.close(k, end);
                }
            }
            if end == "D-RELEASE" {
                self.markers.retain(|_, v| v.0 != Some(c));
            }
        }
        let Some(id) = call else {
            return;
        };
        let i = self.call(id);
        let c = &mut self.calls[i];
        match &s.l3 {
            TetraL3Truth::Setup { calling, .. } => {
                c.called = c.called.or(Some(s.ssi));
                c.calling = c.calling.or(*calling);
            }
            TetraL3Truth::TxGranted { grant, party, .. } => {
                let who = party.or((*grant == 0 && Some(s.ssi) != c.called).then_some(s.ssi));
                if let Some(w) = who
                    && (*grant == 0 || *grant == 3)
                    && c.talkers.last() != Some(&w)
                {
                    c.talkers.push(w);
                }
            }
            TetraL3Truth::Release { cause, .. } => {
                c.cause = Some(*cause);
                let c = self.calls.remove(i);
                self.done.push(c);
            }
            _ => {}
        }
    }
}

/// Basic LLC around the TL-SDU: random type, with or without FCS.
fn llc(rng: &mut Rng, tl: &[u8]) -> (Vec<u8>, u8) {
    let base = below(rng, 4) as u8;
    let with_fcs = chance(rng, 1, 3);
    let ty = base + if with_fcs { 4 } else { 0 };
    let mut b = Vec::new();
    push(&mut b, u64::from(ty), 4);
    match base {
        0 => push(&mut b, below(rng, 4), 2),
        1 | 3 => push(&mut b, below(rng, 2), 1),
        _ => {}
    }
    b.extend(tl);
    if with_fcs {
        b.extend(fcs32(tl));
    }
    (b, ty)
}

/// D-NWRK-BROADCAST with the neighbour cells (up to 7) and, sometimes, the network time.
fn nwrk_broadcast(rng: &mut Rng) -> (Vec<u8>, TetraL3Truth) {
    let mut tl = vec![1, 0, 1, 0, 1, 0];
    push(&mut tl, below(rng, 1 << 16), 16);
    push(&mut tl, below(rng, 4), 2);
    let mut cells = Vec::new();
    let mut time_2s = None;
    if chance(rng, 9, 10) {
        tl.push(1);
        if chance(rng, 2, 3) {
            tl.push(1);
            let t = below(rng, 365 * 43_200) as u32;
            time_2s = Some(t);
            push(&mut tl, u64::from(t), 24);
            push(&mut tl, below(rng, 2), 1);
            push(&mut tl, below(rng, 64), 6);
            push(&mut tl, below(rng, 64), 6);
            push(&mut tl, 0x7ff, 11);
        } else {
            tl.push(0);
        }
        if chance(rng, 9, 10) {
            tl.push(1);
            let n = below(rng, 8);
            push(&mut tl, n, 3);
            for _ in 0..n {
                let id = below(rng, 32) as u8;
                let carrier = below(rng, 4096) as u16;
                push(&mut tl, u64::from(id), 5);
                push(&mut tl, below(rng, 32), 5); // reselection, synchronised, load
                push(&mut tl, u64::from(carrier), 12);
                let mut la = None;
                if chance(rng, 3, 4) {
                    tl.push(1);
                    for (k, w) in [10usize, 10, 14, 14, 3, 4, 16, 12, 5, 6]
                        .into_iter()
                        .enumerate()
                    {
                        let p = if k == 3 { 3 } else { 1 };
                        if chance(rng, p, 4) {
                            tl.push(1);
                            let v = below(rng, 1 << w);
                            if k == 3 {
                                la = Some(v as u16);
                            }
                            push(&mut tl, v, w);
                        } else {
                            tl.push(0);
                        }
                    }
                } else {
                    tl.push(0);
                }
                cells.push((id, carrier, la));
            }
        } else {
            tl.push(0);
        }
        tl.push(0); // no type 3 element
    } else {
        tl.push(0);
    }
    (tl, TetraL3Truth::NwrkBroadcast { cells, time_2s })
}

/// D-SDS-DATA from `calling` (SSI or TSI): user-defined data of 16, 32, 64 bits or with length.
fn sds(rng: &mut Rng, calling: u32) -> (Vec<u8>, TetraL3Truth) {
    let mut tl = vec![0, 1, 0];
    push(&mut tl, 15, 5);
    // Caller as SSI or, sometimes, as TSI (with MCC and MNC).
    let tsi = chance(rng, 1, 4);
    push(&mut tl, if tsi { 2 } else { 1 }, 2);
    push(&mut tl, u64::from(calling), 24);
    if tsi {
        push(&mut tl, below(rng, 1 << 24), 24);
    }
    let ty = below(rng, 4);
    push(&mut tl, ty, 2);
    let n = match ty {
        0 => 16,
        1 => 32,
        2 => 64,
        _ => 8 + below(rng, 200) as usize,
    };
    if ty == 3 {
        push(&mut tl, n as u64, 11);
    }
    let data = random_bits(rng, n);
    tl.extend(&data);
    tl.push(0);
    (tl, TetraL3Truth::Sds { calling, data })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc32_matches_a_bitwise_register() {
        // All-ones register, from the first bit, complemented: CRC-32/BZIP2 of "123456789".
        let bits: Vec<u8> = b"123456789"
            .iter()
            .flat_map(|&c| (0..8).rev().map(move |k| c >> k & 1))
            .collect();
        let f = fcs32(&bits);
        let v = f.iter().fold(0u32, |a, &b| a << 1 | u32::from(b));
        assert_eq!(v, 0xfc89_1918);
        // Even below 32 bits: same register.
        let short = [1u8, 0, 1, 1, 0];
        let reg = short.iter().fold(0xffff_ffffu32, |crc, &b| {
            let top = (crc >> 31) as u8 ^ b;
            let crc = crc << 1;
            if top == 1 { crc ^ 0x04c1_1db7 } else { crc }
        });
        let f = fcs32(&short);
        assert_eq!(f.iter().fold(0u32, |a, &b| a << 1 | u32::from(b)), !reg);
    }

    #[test]
    fn blocks_are_full_and_messages_are_recorded() {
        let mut rng = Rng::new(5);
        let mut g = UpperGen::new(2890, &mut rng);
        let mut blocks = 0;
        for i in 0..400 {
            let t = (1 + (i % 4) as u8, 1 + (i / 4 % 17) as u8, 1);
            let n = if i % 3 == 0 { 268 } else { 124 };
            if let Some(b) = g.control(&mut rng, n, i, t) {
                assert_eq!(b.len(), n);
                blocks += 1;
            }
        }
        g.finish();
        assert!(blocks > 300);
        assert!(g.sdus.len() > 200, "{}", g.sdus.len());
        assert!(g.sdus.iter().any(|s| s.fragments > 2));
        assert!(g.calls_done.iter().any(|c| c.cause.is_some()));
    }
}
