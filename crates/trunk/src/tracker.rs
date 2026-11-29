//! The trunk tracker state machine: assigns the voice channels (VFOs) to the active calls.
//!
//! It consumes the TM-SDU stream of the main (control) carrier and produces [`Action`]s:
//! a [`Follow`] when a call is assigned to a traffic carrier and gets a VFO, a [`Drop`] when
//! the call is released (or preempted). The logic is pure and unit-tested; the caller wires
//! the actions to real receivers.
//!
//! The priority of a call is the `priority` field of its D-SETUP (0-15); a higher value is
//! more important. When all the VFOs are busy and a new call arrives, the lowest-priority
//! active call is preempted (its VFO is released) to make room.

use std::collections::HashMap;

use heterodyne_decoders::tetra::l3::{Cmce, L3};
use heterodyne_decoders::tetra::pdu::{Address, SysInfo};
use heterodyne_decoders::tetra::upper::{ChanAlloc, TmSdu};

/// A channel assignment: a call has been given a VFO on a traffic carrier.
#[derive(Debug, Clone, PartialEq)]
pub struct Follow {
    pub call: u16,
    /// Carrier number of the traffic channel.
    pub carrier: u16,
    /// Timeslots assigned, one bit per timeslot (most significant = TN 1).
    pub timeslots: u8,
    /// Usage marker of the call on that carrier.
    pub marker: u8,
    /// Absolute downlink frequency of the carrier, in Hz.
    pub freq_hz: f64,
}

/// What the tracker wants the engine/CLI to do.
#[derive(Debug, Clone, PartialEq)]
pub enum Action {
    /// Tune a VFO to the traffic carrier and follow the call's usage marker.
    Follow(Follow),
    /// The call is over (or preempted): release its VFO.
    Drop { call: u16 },
}

/// An active call, as the tracker sees it.
#[derive(Debug, Clone, PartialEq)]
pub struct Call {
    pub priority: u8,
    /// True if the call's service is encrypted.
    pub encrypted: bool,
    pub carrier: u16,
    pub timeslots: u8,
    pub marker: u8,
    pub freq_hz: f64,
    /// True if the call currently has a VFO assigned.
    pub following: bool,
}

/// A call that continues under a new identifier (D-INFO, D-CALL RESTORE): old and new.
fn renamed(sdu: &TmSdu) -> Option<(u16, u16)> {
    let (old, new) = match &sdu.l3 {
        Some(L3::Cmce(Cmce::Info(i))) => (i.call, i.new_call?),
        Some(L3::Cmce(Cmce::CallRestore(r))) => (r.call, r.new_call?),
        _ => return None,
    };
    (old != new).then_some((old, new))
}

/// Call identifier of a CMCE PDU.
fn call_of(sdu: &TmSdu) -> Option<u16> {
    match &sdu.l3 {
        Some(L3::Cmce(c)) => c.call(),
        _ => None,
    }
}

/// The multi-carrier trunk tracker.
#[derive(Debug)]
pub struct Tracker {
    max: usize,
    sysinfo: Option<SysInfo>,
    calls: HashMap<u16, Call>,
}

impl Tracker {
    /// `max_channels` is the number of VFOs available for voice channels.
    pub fn new(max_channels: usize) -> Self {
        Tracker {
            max: max_channels,
            sysinfo: None,
            calls: HashMap::new(),
        }
    }

    /// The SYSINFO of the cell (says which carrier is the main one and gives band/offset).
    pub fn set_sysinfo(&mut self, si: SysInfo) {
        self.sysinfo = Some(si);
    }

    /// The main (control) carrier number, once the SYSINFO is known.
    pub fn main_carrier(&self) -> Option<u16> {
        self.sysinfo.as_ref().map(|si| si.main_carrier)
    }

    /// The calls currently followed (with a VFO), by call id.
    pub fn following(&self) -> impl Iterator<Item = (&u16, &Call)> {
        self.calls.iter().filter(|(_, c)| c.following)
    }

    /// True if the allocation is on the main carrier (then the carrier tracker follows it,
    /// not this one).
    fn this_carrier(&self, ca: &ChanAlloc) -> bool {
        self.sysinfo.is_some_and(|si| {
            ca.carrier == si.main_carrier
                && ca
                    .extended
                    .is_none_or(|e| e.band == si.band && e.offset == si.offset)
        })
    }

    /// A TM-SDU: registers a call on another carrier and assigns it a VFO, or releases it.
    /// When a call that is already followed is re-allocated (another carrier or another
    /// usage marker), a new [`Follow`] is emitted so the caller re-wires its receiver.
    pub fn push(&mut self, sdu: &TmSdu, out: &mut Vec<Action>) {
        if let Some((old, new)) = renamed(sdu) {
            self.rename(old, new, out);
        }
        if let Some(L3::Cmce(Cmce::Release { call, .. })) = &sdu.l3 {
            self.release(*call, out);
            return;
        }
        let Some(ca) = sdu.chan_alloc else {
            return;
        };
        if self.this_carrier(&ca) {
            return;
        }
        let Some(call) = call_of(sdu) else {
            return;
        };
        let Some(freq_hz) = ca.downlink_hz(self.sysinfo.as_ref()) else {
            return;
        };
        let priority = match &sdu.l3 {
            Some(L3::Cmce(Cmce::Setup(s))) => s.priority,
            _ => self.calls.get(&call).map_or(0, |c| c.priority),
        };
        let encrypted = match &sdu.l3 {
            Some(L3::Cmce(Cmce::Setup(s))) => s.service.encrypted(),
            _ => self.calls.get(&call).is_some_and(|c| c.encrypted),
        };
        let marker = match sdu.address {
            Address::SsiUsage(_, m) => Some(m),
            _ => None,
        };
        // TEMP: trunk diagnostics — the allocation as decoded on the control carrier.
        eprintln!(
            "TETRA-TRUNK alloc call={call} carrier={} freq={:.4} MHz TN={:04b} marker={} at_s={:.3} {}",
            ca.carrier,
            freq_hz / 1e6,
            ca.timeslots,
            marker.map_or_else(|| "-".to_string(), |m| m.to_string()),
            sdu.at_s,
            sdu.time.map_or_else(String::new, |t| format!("[{t}]")),
        );
        match self.calls.get_mut(&call) {
            Some(c) => {
                let carrier_changed = c.carrier != ca.carrier;
                let marker_changed = marker.is_some_and(|m| m != c.marker);
                c.priority = priority;
                c.encrypted = encrypted;
                c.carrier = ca.carrier;
                c.timeslots = ca.timeslots;
                c.freq_hz = freq_hz;
                if let Some(m) = marker {
                    c.marker = m;
                }
                let following = c.following;
                if !following {
                    self.assign(call, out);
                } else if carrier_changed || marker_changed {
                    // The followed call moved carrier or usage marker: re-wire the receiver.
                    let f = self.follow_for(call);
                    // TEMP: trunk diagnostics.
                    eprintln!(
                        "TETRA-TRUNK action=Follow(realloc) call={} carrier={} freq={:.4} MHz TN={:04b} marker={}",
                        f.call,
                        f.carrier,
                        f.freq_hz / 1e6,
                        f.timeslots,
                        f.marker
                    );
                    out.push(Action::Follow(f));
                }
            }
            None => {
                self.calls.insert(
                    call,
                    Call {
                        priority,
                        encrypted,
                        carrier: ca.carrier,
                        timeslots: ca.timeslots,
                        marker: marker.unwrap_or(0),
                        freq_hz,
                        following: false,
                    },
                );
                self.assign(call, out);
            }
        }
    }

    /// End of the stream: every followed call is dropped.
    pub fn finish(&mut self, out: &mut Vec<Action>) {
        let calls: Vec<u16> = self
            .calls
            .iter()
            .filter(|(_, c)| c.following)
            .map(|(id, _)| *id)
            .collect();
        for call in calls {
            self.release(call, out);
        }
    }

    /// The [`Follow`] of a registered call, with its current channel fields.
    fn follow_for(&self, call: u16) -> Follow {
        let c = &self.calls[&call];
        Follow {
            call,
            carrier: c.carrier,
            timeslots: c.timeslots,
            marker: c.marker,
            freq_hz: c.freq_hz,
        }
    }

    /// Gives `call` a VFO if one is free, preempting the lowest-priority active call if not.
    fn assign(&mut self, call: u16, out: &mut Vec<Action>) {
        let busy = self.calls.values().filter(|c| c.following).count();
        if busy >= self.max {
            let new_priority = self.calls[&call].priority;
            let victim = self
                .calls
                .iter()
                .filter(|(_, c)| c.following && c.priority < new_priority)
                .min_by_key(|(_, c)| c.priority)
                .map(|(id, _)| *id);
            match victim {
                Some(victim) => self.release(victim, out),
                None => return,
            }
        }
        self.calls
            .get_mut(&call)
            .expect("call registered")
            .following = true;
        let f = self.follow_for(call);
        // TEMP: trunk diagnostics.
        eprintln!(
            "TETRA-TRUNK action=Follow call={} carrier={} freq={:.4} MHz TN={:04b} marker={}",
            f.call,
            f.carrier,
            f.freq_hz / 1e6,
            f.timeslots,
            f.marker
        );
        out.push(Action::Follow(f));
    }

    /// Drops the VFO of `call` if it has one, and removes the call (end of call).
    /// The call `old` continues as `new`: a followed call is dropped under the old identifier
    /// and followed again under the new one, on the same channel.
    fn rename(&mut self, old: u16, new: u16, out: &mut Vec<Action>) {
        let Some(c) = self.calls.remove(&old) else {
            return;
        };
        let following = c.following;
        self.calls.insert(new, c);
        if following {
            out.push(Action::Drop { call: old });
            out.push(Action::Follow(self.follow_for(new)));
        }
    }

    fn release(&mut self, call: u16, out: &mut Vec<Action>) {
        if let Some(c) = self.calls.remove(&call)
            && c.following
        {
            // TEMP: trunk diagnostics.
            eprintln!("TETRA-TRUNK action=Drop call={call}");
            out.push(Action::Drop { call });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::tetra::Channel;
    use heterodyne_decoders::tetra::l3::{BasicService, Info, Setup};
    use heterodyne_decoders::tetra::pdu::TdmaTime;

    fn sysinfo() -> SysInfo {
        SysInfo {
            main_carrier: 2890,
            band: 4,
            offset: 0,
            duplex_spacing: 0,
            reverse: false,
            common_scch: 0,
            ms_tx_power: 0,
            rxlev_access_min: 0,
            access_parameter: 0,
            radio_downlink_timeout: 0,
            hyperframe: Some(0),
            cck_id: None,
            option_field: 0,
            option_value: 0,
            location_area: 21,
            subscriber_class: 0,
            services: 0,
        }
    }

    fn alloc(carrier: u16) -> ChanAlloc {
        ChanAlloc {
            kind: 0,
            timeslots: 0b0010,
            ul_dl: 3,
            clch: false,
            cell_change: false,
            carrier,
            extended: None,
            monitoring: 1,
        }
    }

    fn setup(call: u16, priority: u8) -> L3 {
        L3::Cmce(Cmce::Setup(Setup {
            call,
            timeout: 0,
            hook: false,
            duplex: false,
            service: BasicService(0b0000_0100),
            grant: 0,
            permission: false,
            priority,
            notification: None,
            temporary: None,
            calling: None,
            facility: Vec::new(),
        }))
    }

    fn sdu(carrier: u16, l3: L3) -> TmSdu {
        TmSdu {
            at_s: 0.0,
            slot: 0,
            time: Some(TdmaTime {
                tn: 1,
                fn_: 1,
                mn: 1,
            }),
            channel: Channel::SchF,
            address: Address::SsiUsage(9001, 12),
            ssi: Some(9001),
            encryption_mode: 0,
            fragments: 1,
            chan_alloc: Some(alloc(carrier)),
            slot_grant: None,
            bits: Vec::new(),
            llc: None,
            l3: Some(l3),
        }
    }

    #[test]
    fn an_other_carrier_setup_is_followed_and_a_release_drops_it() {
        let mut t = Tracker::new(4);
        t.set_sysinfo(sysinfo());
        let mut out = Vec::new();
        t.push(&sdu(2891, setup(12, 3)), &mut out);
        assert_eq!(
            out,
            [Action::Follow(Follow {
                call: 12,
                carrier: 2891,
                timeslots: 0b0010,
                marker: 12,
                freq_hz: 472_275_000.0,
            })]
        );
        assert!(t.following().any(|(id, _)| *id == 12));
        t.push(
            &sdu(
                2891,
                L3::Cmce(Cmce::Release {
                    call: 12,
                    cause: 1,
                    notification: None,
                }),
            ),
            &mut out,
        );
        assert_eq!(out.last(), Some(&Action::Drop { call: 12 }));
        assert!(!t.following().any(|(id, _)| *id == 12));
    }

    #[test]
    fn a_setup_on_the_main_carrier_is_not_followed() {
        let mut t = Tracker::new(4);
        t.set_sysinfo(sysinfo());
        let mut out = Vec::new();
        t.push(&sdu(2890, setup(12, 3)), &mut out);
        assert!(out.is_empty());
        assert!(!t.following().any(|(id, _)| *id == 12));
    }

    #[test]
    fn when_the_vfos_are_full_a_lower_priority_call_is_preempted() {
        let mut t = Tracker::new(1);
        t.set_sysinfo(sysinfo());
        let mut out = Vec::new();
        // Call 1 (priority 3) gets the single VFO.
        t.push(&sdu(2891, setup(1, 3)), &mut out);
        assert_eq!(
            out,
            [Action::Follow(Follow {
                call: 1,
                carrier: 2891,
                timeslots: 0b0010,
                marker: 12,
                freq_hz: 472_275_000.0
            })]
        );
        // Call 2 (priority 1, lower): no preemption, no VFO.
        t.push(&sdu(2892, setup(2, 1)), &mut out);
        assert_eq!(out.len(), 1);
        // Call 3 (priority 5, higher): preempts call 1.
        t.push(&sdu(2893, setup(3, 5)), &mut out);
        assert_eq!(out[1], Action::Drop { call: 1 });
        assert_eq!(
            out[2],
            Action::Follow(Follow {
                call: 3,
                carrier: 2893,
                timeslots: 0b0010,
                marker: 12,
                freq_hz: 472_325_000.0
            })
        );
        assert!(t.following().any(|(id, _)| *id == 3));
        assert!(!t.following().any(|(id, _)| *id == 1));
    }

    #[test]
    fn a_followed_call_reallocated_elsewhere_is_followed_again() {
        let mut t = Tracker::new(4);
        t.set_sysinfo(sysinfo());
        let mut out = Vec::new();
        t.push(&sdu(2891, setup(12, 3)), &mut out);
        assert_eq!(out.len(), 1);
        // The same call moves to carrier 2892 with usage marker 20: another Follow.
        let mut moved = sdu(
            2892,
            L3::Cmce(Cmce::Other {
                pdu_type: 11,
                call: Some(12),
            }),
        );
        moved.address = Address::SsiUsage(9001, 20);
        t.push(&moved, &mut out);
        assert_eq!(
            out[1],
            Action::Follow(Follow {
                call: 12,
                carrier: 2892,
                timeslots: 0b0010,
                marker: 20,
                freq_hz: 472_300_000.0,
            })
        );
        // The marker alone changes (same carrier): another Follow on the same carrier.
        let mut remark = sdu(
            2892,
            L3::Cmce(Cmce::Other {
                pdu_type: 11,
                call: Some(12),
            }),
        );
        remark.address = Address::SsiUsage(9001, 21);
        t.push(&remark, &mut out);
        assert_eq!(
            out[2],
            Action::Follow(Follow {
                call: 12,
                carrier: 2892,
                timeslots: 0b0010,
                marker: 21,
                freq_hz: 472_300_000.0,
            })
        );
        assert!(t.following().any(|(id, _)| *id == 12));
    }

    #[test]
    fn a_call_with_a_new_identifier_keeps_its_channel() {
        let mut t = Tracker::new(4);
        t.set_sysinfo(sysinfo());
        let mut out = Vec::new();
        t.push(&sdu(2891, setup(12, 3)), &mut out);
        assert_eq!(out.len(), 1);
        let info = |call: u16, new_call: Option<u16>| {
            let mut s = sdu(
                2891,
                L3::Cmce(Cmce::Info(Box::new(Info {
                    call,
                    reset_timer: false,
                    poll_request: false,
                    new_call,
                    timeout: None,
                    setup_timeout: None,
                    ownership: None,
                    modify: None,
                    call_status: None,
                    temporary: None,
                    notification: None,
                    poll_percentage: None,
                    poll_number: None,
                    elements: Vec::new(),
                }))),
            );
            s.chan_alloc = None;
            s
        };
        // Without a new identifier, or with the same one: nothing.
        t.push(&info(12, None), &mut out);
        t.push(&info(12, Some(12)), &mut out);
        assert_eq!(out.len(), 1);
        t.push(&info(12, Some(13)), &mut out);
        let Action::Follow(f) = &out[0] else { panic!() };
        assert_eq!(out[1], Action::Drop { call: 12 });
        assert_eq!(
            out[2],
            Action::Follow(Follow {
                call: 13,
                ..f.clone()
            })
        );
        assert!(t.following().any(|(id, _)| *id == 13));
        // The D-RELEASE of the new identifier frees the VFO.
        t.push(
            &sdu(
                2891,
                L3::Cmce(Cmce::Release {
                    call: 13,
                    cause: 1,
                    notification: None,
                }),
            ),
            &mut out,
        );
        assert_eq!(out[3], Action::Drop { call: 13 });
        assert_eq!(t.following().count(), 0);
    }
}
