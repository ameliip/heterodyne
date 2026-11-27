//! TETRA calls from the downlink CMCE: one event per call, from the first D-SETUP (or, if
//! the call is joined after it started, from the first PDU carrying its identifier) to the
//! D-RELEASE, with the called party (group or SSI the D-SETUP goes to), the caller, who got
//! the word (D-TX GRANTED), the channel assigned by the MAC and the traffic seen on the
//! carrier (segments of [`TrafficTracker`](super::traffic::TrafficTracker), with the TCH
//! blocks collected).

use std::fmt;

use super::l3::{BasicService, Cmce, L3, Party, disconnect_cause};
use super::pdu::TdmaTime;
use super::traffic::{Segment, TchBlock};
use super::upper::TmSdu;

/// A call.
#[derive(Debug, Clone, PartialEq)]
pub struct Call {
    pub id: u16,
    pub first_s: f64,
    pub last_s: f64,
    pub first_time: Option<TdmaTime>,
    /// Address of the D-SETUP: the group, or the called SSI (with type and extension).
    pub called: Option<Party>,
    pub calling: Option<Party>,
    /// Who got the word, in order, without consecutive repetitions.
    pub talkers: Vec<Party>,
    pub service: Option<BasicService>,
    /// Priority of the call (D-SETUP, or D-CONNECT if the D-SETUP does not carry it).
    pub priority: Option<u8>,
    /// Encryption of the service or of the granted transmission.
    pub encrypted: Option<bool>,
    /// Duplex (true) or simplex (false), from the D-SETUP/D-CONNECT.
    pub duplex: Option<bool>,
    /// Hook method of the D-SETUP/D-CONNECT.
    pub hook: Option<bool>,
    pub timeout: Option<u8>,
    /// Temporary address assigned to the call.
    pub temporary: Option<u32>,
    /// Timeslots (one per bit, as in the allocation) and carrier of the traffic channel.
    pub timeslots: Option<u8>,
    pub carrier: Option<u16>,
    pub grants: u32,
    /// CMCE PDUs carrying the call identifier.
    pub pdus: u32,
    /// True if the D-SETUP was seen.
    pub setup: bool,
    /// Cause of the D-RELEASE (`None` if the call was still open at the end).
    pub cause: Option<u8>,
    /// Traffic: segments (transmissions), timeslots (one per bit) and last usage marker,
    /// timeslots with the traffic AACH, duration, full and half TCH blocks, stolen half
    /// slots, and the TCH blocks in order.
    pub transmissions: u32,
    pub traffic_timeslots: u8,
    pub marker: Option<u8>,
    pub traffic_slots: u32,
    pub traffic_s: f64,
    pub tch_full: u32,
    pub tch_halves: u32,
    pub stolen: u32,
    pub tch: Vec<TchBlock>,
}

impl Call {
    fn new(id: u16, at_s: f64, time: Option<TdmaTime>) -> Call {
        Call {
            id,
            first_s: at_s,
            last_s: at_s,
            first_time: time,
            called: None,
            calling: None,
            talkers: Vec::new(),
            service: None,
            priority: None,
            encrypted: None,
            duplex: None,
            hook: None,
            timeout: None,
            temporary: None,
            timeslots: None,
            carrier: None,
            grants: 0,
            pdus: 0,
            setup: false,
            cause: None,
            transmissions: 0,
            traffic_timeslots: 0,
            marker: None,
            traffic_slots: 0,
            traffic_s: 0.0,
            tch_full: 0,
            tch_halves: 0,
            stolen: 0,
            tch: Vec::new(),
        }
    }

    fn talker(&mut self, who: Party) {
        if self.talkers.last() != Some(&who) {
            self.talkers.push(who);
        }
    }
}

/// An address as the CLI writes it: a number for an SSI, `SSI/extension` for a TSI.
fn party_text(party: Party) -> String {
    match party {
        Party::Sna(n) => format!("SNA {n}"),
        Party::Ssi(s) => s.to_string(),
        Party::Tsi(s, e) => format!("{s}/{e}"),
    }
}

fn party_opt(party: Option<Party>) -> String {
    party.map_or_else(|| "-".to_string(), party_text)
}

impl fmt::Display for Call {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "call {}  to {}  from {}",
            self.id,
            party_opt(self.called),
            party_opt(self.calling)
        )?;
        if let Some(s) = self.service {
            write!(f, "  {s}")?;
        }
        if let Some(priority) = self.priority {
            write!(f, "  priority {priority}")?;
        }
        if self.encrypted == Some(true) && self.service.is_none_or(|s| !s.encrypted()) {
            write!(f, "  encrypted")?;
        }
        if !self.talkers.is_empty() {
            let t: Vec<String> = self.talkers.iter().copied().map(party_text).collect();
            write!(f, "  talker {}", t.join(", "))?;
        }
        if let (Some(ts), Some(c)) = (self.timeslots, self.carrier) {
            let list: Vec<String> = (0..4)
                .filter(|i| ts >> (3 - i) & 1 == 1)
                .map(|i| (i + 1).to_string())
                .collect();
            write!(f, "  TN {} carrier {c}", list.join("+"))?;
        }
        if self.transmissions > 0 {
            let list: Vec<String> = (0..4)
                .filter(|i| self.traffic_timeslots >> (3 - i) & 1 == 1)
                .map(|i| (i + 1).to_string())
                .collect();
            write!(
                f,
                "  traffic TN {} usage {}  {} transmissions {:.2} s  slots {}  TCH {} full {} halves  STCH {}",
                list.join("+"),
                self.marker.unwrap_or(0),
                self.transmissions,
                self.traffic_s,
                self.traffic_slots,
                self.tch_full,
                self.tch_halves,
                self.stolen
            )?;
        }
        write!(
            f,
            "  {:.1} s  PDU {}",
            self.last_s - self.first_s,
            self.pdus
        )?;
        if !self.setup {
            write!(f, "  no D-SETUP")?;
        }
        match self.cause {
            Some(c) => write!(f, "  closed: {}", disconnect_cause(c)),
            None => write!(f, "  still open"),
        }
    }
}

/// Follows the calls by identifier.
#[derive(Debug, Default)]
pub struct CallTracker {
    open: Vec<Call>,
}

impl CallTracker {
    pub fn new() -> Self {
        Self::default()
    }

    /// The open calls.
    pub fn open(&self) -> &[Call] {
        &self.open
    }

    /// A TM-SDU: if it carries a CMCE PDU with the call identifier it updates the call;
    /// the D-RELEASE closes it and pushes it into `out`.
    pub fn push(&mut self, sdu: &TmSdu, out: &mut Vec<Call>) {
        let Some(L3::Cmce(cmce)) = &sdu.l3 else {
            return;
        };
        let Some(id) = cmce.call() else {
            return;
        };
        let i = match self.open.iter().position(|c| c.id == id) {
            Some(i) => i,
            None => {
                self.open.push(Call::new(id, sdu.at_s, sdu.time));
                self.open.len() - 1
            }
        };
        let call = &mut self.open[i];
        call.pdus += 1;
        call.last_s = sdu.at_s;
        if let Some(ca) = sdu.chan_alloc {
            call.timeslots = Some(ca.timeslots);
            call.carrier = Some(ca.carrier);
        }
        match cmce {
            Cmce::Setup(s) => {
                call.setup = true;
                call.called = call.called.or(sdu.ssi.map(Party::Ssi));
                call.calling = call.calling.or(s.calling);
                call.service = Some(s.service);
                call.priority = Some(s.priority);
                call.encrypted = Some(s.service.encrypted());
                call.duplex = Some(s.duplex);
                call.hook = Some(s.hook);
                call.timeout = Some(s.timeout);
                call.temporary = s.temporary.or(call.temporary);
            }
            Cmce::Connect(c) => {
                call.service = call.service.or(c.service);
                call.priority = c.priority.or(call.priority);
                if let Some(service) = c.service {
                    call.encrypted = Some(service.encrypted());
                }
                call.duplex = Some(c.duplex);
                call.hook = Some(c.hook);
                call.timeout = call.timeout.or(Some(c.timeout));
                call.temporary = c.temporary.or(call.temporary);
            }
            Cmce::TxGranted(t) => {
                call.grants += 1;
                call.encrypted = Some(t.encryption);
                let who = t.transmitting.or_else(|| {
                    // Without the transmitting party, the word goes to the receiver of the
                    // message (if it is not the group).
                    (t.grant == 0 && sdu.ssi != call.called.and_then(|p| p.ssi()))
                        .then_some(sdu.ssi)
                        .flatten()
                        .map(Party::Ssi)
                });
                if let Some(w) = who
                    && (t.grant == 0 || t.grant == 3)
                {
                    call.talker(w);
                }
            }
            Cmce::Release { cause, .. } => {
                call.cause = Some(*cause);
                out.push(self.open.remove(i));
            }
            _ => {}
        }
    }

    /// A finished traffic segment: it goes to its call (open, or new if none of its PDUs
    /// has been seen yet).
    pub fn traffic(&mut self, seg: &Segment) {
        let Some(id) = seg.call else {
            return;
        };
        let call = match self.open.iter().position(|c| c.id == id) {
            Some(i) => &mut self.open[i],
            None => {
                self.open.push(Call::new(id, seg.first_s, seg.first_time));
                self.open.last_mut().expect("appena aggiunta")
            }
        };
        call.transmissions += 1;
        call.traffic_timeslots |= 1 << (4 - seg.tn);
        call.marker = Some(seg.marker);
        call.traffic_slots += seg.slots;
        call.traffic_s += seg.duration_s();
        call.tch_full += seg.full;
        call.tch_halves += seg.halves;
        call.stolen += seg.stolen;
        call.tch.extend(seg.blocks.iter().cloned());
    }

    /// End of the stream: the calls still open, without cause.
    pub fn finish(&mut self, out: &mut Vec<Call>) {
        out.append(&mut self.open);
    }
}

#[cfg(test)]
// The binary constants of the tests are grouped by field.
#[allow(clippy::unusual_byte_groupings)]
mod tests {
    use super::super::l3::{Party, Setup, TxGranted};
    use super::super::mac::Channel;
    use super::super::pdu::Address;
    use super::*;

    fn sdu(at_s: f64, ssi: u32, cmce: Cmce) -> TmSdu {
        TmSdu {
            at_s,
            slot: 0,
            time: None,
            channel: Channel::SchF,
            address: Address::Ssi(ssi),
            ssi: Some(ssi),
            encryption_mode: 0,
            fragments: 1,
            chan_alloc: None,
            slot_grant: None,
            bits: Vec::new(),
            llc: None,
            l3: Some(L3::Cmce(cmce)),
        }
    }

    #[test]
    fn a_group_call_from_setup_to_release() {
        let setup = Cmce::Setup(Setup {
            call: 12,
            timeout: 3,
            hook: false,
            duplex: false,
            service: BasicService(0b000_0_01_00),
            grant: 0,
            permission: false,
            priority: 0,
            notification: None,
            temporary: None,
            calling: Some(Party::Ssi(2001)),
            facility: Vec::new(),
        });
        let grant = |who: u32| {
            Cmce::TxGranted(TxGranted {
                call: 12,
                grant: 3,
                permission: false,
                encryption: false,
                notification: None,
                transmitting: Some(Party::Ssi(who)),
            })
        };
        let mut t = CallTracker::new();
        let mut out = Vec::new();
        t.push(&sdu(1.0, 9001, setup.clone()), &mut out);
        t.push(&sdu(1.2, 9001, setup), &mut out);
        t.push(&sdu(4.0, 9001, grant(2002)), &mut out);
        t.push(&sdu(5.0, 9001, grant(2002)), &mut out);
        t.push(&sdu(7.0, 9001, grant(2001)), &mut out);
        // Another call, seen mid-way.
        t.push(
            &sdu(
                7.5,
                9002,
                Cmce::Other {
                    pdu_type: 9,
                    call: Some(40),
                },
            ),
            &mut out,
        );
        assert!(out.is_empty());
        t.push(
            &sdu(
                9.5,
                9001,
                Cmce::Release {
                    call: 12,
                    cause: 1,
                    notification: None,
                },
            ),
            &mut out,
        );
        assert_eq!(out.len(), 1);
        assert_eq!(
            out[0].to_string(),
            "call 12  to 9001  from 2001  group voice, clear  priority 0  talker 2002, 2001  8.5 s  PDU 6  closed: user request"
        );
        assert_eq!(out[0].grants, 3);
        t.finish(&mut out);
        assert_eq!(
            out[1].to_string(),
            "call 40  to -  from -  0.0 s  PDU 1  no D-SETUP  still open"
        );
    }

    #[test]
    fn a_tsi_caller_and_the_call_metadata_survive() {
        let setup = Cmce::Setup(Setup {
            call: 7,
            timeout: 2,
            hook: true,
            duplex: false,
            service: BasicService(0b000_1_01_00),
            grant: 0,
            permission: true,
            priority: 9,
            notification: None,
            temporary: Some(0x12_3456),
            calling: Some(Party::Tsi(2001, 0x0a_0b0c)),
            facility: Vec::new(),
        });
        let mut t = CallTracker::new();
        let mut out = Vec::new();
        t.push(&sdu(1.0, 9001, setup), &mut out);
        let call = &t.open()[0];
        assert_eq!(call.calling, Some(Party::Tsi(2001, 0x0a_0b0c)));
        assert_eq!(call.called, Some(Party::Ssi(9001)));
        assert_eq!(call.priority, Some(9));
        assert_eq!(call.encrypted, Some(true));
        assert_eq!(call.duplex, Some(false));
        assert_eq!(call.hook, Some(true));
        assert_eq!(call.timeout, Some(2));
        assert_eq!(call.temporary, Some(0x12_3456));

        t.push(
            &sdu(
                2.0,
                9001,
                Cmce::TxGranted(TxGranted {
                    call: 7,
                    grant: 0,
                    permission: true,
                    encryption: false,
                    notification: None,
                    transmitting: Some(Party::Tsi(2002, 0x0d_0e0f)),
                }),
            ),
            &mut out,
        );
        let call = &t.open()[0];
        assert_eq!(call.encrypted, Some(false));
        assert_eq!(call.talkers, vec![Party::Tsi(2002, 0x0d_0e0f)]);
    }

    #[test]
    fn traffic_goes_to_its_call() {
        use super::super::traffic::{Segment, TrafficEnd};
        let seg = |tn: u8, slots: u32, end| Segment {
            tn,
            marker: 9,
            call: Some(5),
            ssi: Some(9001),
            first_s: 1.0,
            last_s: 1.5,
            first_slot: 70,
            last_slot: 70 + 4 * u64::from(slots - 1),
            first_time: None,
            slots,
            full: slots - 1,
            halves: 1,
            stolen: 1,
            blocks: Vec::new(),
            end,
        };
        let mut t = CallTracker::new();
        let mut out = Vec::new();
        // The traffic before any PDU of the call opens it.
        t.traffic(&seg(2, 10, TrafficEnd::Ceased));
        t.traffic(&seg(2, 5, TrafficEnd::Released));
        t.push(
            &sdu(
                2.0,
                9001,
                Cmce::Release {
                    call: 5,
                    cause: 1,
                    notification: None,
                },
            ),
            &mut out,
        );
        assert_eq!(
            out[0].to_string(),
            "call 5  to -  from -  traffic TN 2 usage 9  2 transmissions 0.85 s  slots 15  TCH 13 full 2 halves  STCH 2  1.0 s  PDU 1  no D-SETUP  closed: user request"
        );
    }
}
