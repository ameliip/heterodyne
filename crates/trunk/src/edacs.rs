//! EDACS trunking: the LCN table and the tracker that turns control-channel messages into
//! tuning requests for the traffic channels.
//!
//! EDACS announces a call with a *logical channel number* (LCN), not with a frequency: the
//! site's LCN table maps `1..=15` to the traffic carriers, and different sites use different
//! tables. [`LcnTable`] holds one site's mapping and reports the LCNs it does not know;
//! [`EdacsTracker`] follows the calls on it, with talkgroup priority, emergency preemption,
//! patch and individual calls, and releases a channel on the control channel's `Idle` or
//! when the grants stop for too long.
//!
//! The service matters: an analog grant carries narrowband FM and is played with an NFM
//! demodulator; a ProVoice grant carries IMBE frames and is played with the ProVoice
//! receiver. Only encrypted calls stay tracked on screen without audio.

use std::collections::{BTreeMap, HashMap};
use std::fmt;

use heterodyne_decoders::edacs::{EdacsEvent, EdacsMessage, EdacsService};

/// Lowest usable LCN.
pub const LCN_MIN: u8 = 1;
/// Highest usable LCN (the CCW field has four bits, but 0 means "no channel").
pub const LCN_MAX: u8 = 15;
/// Entries in the table, including the unused slot 0.
const SLOTS: usize = LCN_MAX as usize + 1;
/// Traffic channels followed at once by default.
pub const DEFAULT_MAX_CHANNELS: usize = 4;
/// A call with no grants for this long is considered over.
pub const DEFAULT_TIMEOUT_S: f64 = 2.0;

/// Error of an LCN table update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LcnError {
    /// The LCN is outside `1..=15`.
    OutOfRange(u8),
    /// The frequency is not a finite positive number.
    InvalidFrequency(f64),
}

impl fmt::Display for LcnError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LcnError::OutOfRange(lcn) => {
                write!(f, "LCN {lcn} outside {LCN_MIN}..={LCN_MAX}")
            }
            LcnError::InvalidFrequency(hz) => {
                write!(f, "invalid LCN frequency: {hz}")
            }
        }
    }
}

impl std::error::Error for LcnError {}

/// One site's LCN → frequency table.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LcnTable {
    frequencies: [Option<f64>; SLOTS],
}

impl LcnTable {
    /// An empty table: no LCN is mapped.
    pub fn new() -> LcnTable {
        LcnTable::default()
    }

    /// Builds a table from `(lcn, hz)` pairs, rejecting out-of-range LCNs and bad
    /// frequencies.
    pub fn from_entries(
        entries: impl IntoIterator<Item = (u8, f64)>,
    ) -> Result<LcnTable, LcnError> {
        let mut table = LcnTable::new();
        for (lcn, hz) in entries {
            table.set(lcn, hz)?;
        }
        Ok(table)
    }

    /// A complete table: LCN `n` at `base_hz + (n - 1) * step_hz`.
    pub fn linear(base_hz: f64, step_hz: f64) -> Result<LcnTable, LcnError> {
        let mut table = LcnTable::new();
        for lcn in LCN_MIN..=LCN_MAX {
            let hz = base_hz + f64::from(lcn - LCN_MIN) * step_hz;
            table.set(lcn, hz)?;
        }
        Ok(table)
    }

    /// Maps `lcn` to `hz`.
    pub fn set(&mut self, lcn: u8, hz: f64) -> Result<(), LcnError> {
        if !(LCN_MIN..=LCN_MAX).contains(&lcn) {
            return Err(LcnError::OutOfRange(lcn));
        }
        if !hz.is_finite() || hz <= 0.0 {
            return Err(LcnError::InvalidFrequency(hz));
        }
        self.frequencies[lcn as usize] = Some(hz);
        Ok(())
    }

    /// Removes the mapping of `lcn`; out-of-range LCNs are ignored.
    pub fn remove(&mut self, lcn: u8) {
        if lcn as usize <= LCN_MAX as usize {
            self.frequencies[lcn as usize] = None;
        }
    }

    /// The frequency of `lcn`, if mapped.
    pub fn get(&self, lcn: u8) -> Option<f64> {
        self.frequencies.get(lcn as usize).copied().flatten()
    }

    /// The mapped `(lcn, hz)` pairs, in LCN order.
    pub fn entries(&self) -> impl Iterator<Item = (u8, f64)> + '_ {
        (LCN_MIN..=LCN_MAX).filter_map(|lcn| self.get(lcn).map(|hz| (lcn, hz)))
    }

    /// The LCNs `1..=15` with no frequency.
    pub fn missing(&self) -> Vec<u8> {
        (LCN_MIN..=LCN_MAX)
            .filter(|lcn| self.get(*lcn).is_none())
            .collect()
    }

    /// True when every LCN `1..=15` is mapped.
    pub fn is_complete(&self) -> bool {
        self.missing().is_empty()
    }

    /// Number of mapped LCNs.
    pub fn len(&self) -> usize {
        self.entries().count()
    }

    /// True when no LCN is mapped.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl fmt::Display for LcnTable {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut first = true;
        for (lcn, hz) in self.entries() {
            if !first {
                write!(f, ", ")?;
            }
            first = false;
            write!(f, "{lcn}={:.4}", hz / 1e6)?;
        }
        Ok(())
    }
}

/// A request to tune a VFO to the traffic channel of a call.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdacsFollow {
    /// Traffic channel LCN.
    pub lcn: u8,
    /// Frequency of the LCN, from the site table.
    pub freq_hz: f64,
    /// Talkgroup of a group call, `None` for an individual call.
    pub talkgroup: Option<u16>,
    /// Analog NFM or ProVoice.
    pub service: EdacsService,
    /// Emergency flag of the grant.
    pub emergency: bool,
}

/// What the tracker asks the executor to do.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EdacsAction {
    /// Tune a VFO to a traffic channel (or keep it there).
    Follow(EdacsFollow),
    /// Release the traffic channel of `lcn`.
    Drop { lcn: u8 },
    /// A call was announced on an LCN missing from the site table: it is tracked on screen
    /// without a frequency, but no VFO can follow it.
    Unmapped { lcn: u8 },
}

/// An active call, as the tracker knows it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdacsCall {
    pub lcn: u8,
    /// Talkgroup of a group call; `None` for an individual call.
    pub talkgroup: Option<u16>,
    /// Target LID of an individual call.
    pub target: Option<u16>,
    /// Calling LID, when the second word arrived.
    pub caller: Option<u16>,
    pub service: EdacsService,
    pub emergency: bool,
    pub patch: bool,
    pub encrypted: bool,
    /// Traffic frequency, `None` when the LCN is missing from the table.
    pub freq_hz: Option<f64>,
    /// Effective priority (emergency grants are always 9).
    pub priority: u8,
    /// Time of the last grant.
    pub last_s: f64,
}

impl EdacsCall {
    /// Short service badge for the UI.
    pub fn badge(&self) -> &'static str {
        if self.emergency {
            "EMERG"
        } else if self.service == EdacsService::ProVoice {
            "PROVOICE"
        } else {
            "NFM"
        }
    }

    /// True when the call can be played: analog NFM or ProVoice, unless encrypted.
    pub fn playable(&self) -> bool {
        !self.encrypted
    }
}

/// The EDACS trunk tracker.
pub struct EdacsTracker {
    table: LcnTable,
    calls: BTreeMap<u8, EdacsCall>,
    max: usize,
    timeout_s: f64,
    priority: HashMap<u16, u8>,
}

impl EdacsTracker {
    /// A tracker following at most `max_channels` traffic channels.
    pub fn new(table: LcnTable, max_channels: usize) -> EdacsTracker {
        EdacsTracker {
            table,
            calls: BTreeMap::new(),
            max: max_channels.max(1),
            timeout_s: DEFAULT_TIMEOUT_S,
            priority: HashMap::new(),
        }
    }

    /// The site table in use.
    pub fn table(&self) -> &LcnTable {
        &self.table
    }

    /// Replaces the site table. Calls already following keep their frequency until the next
    /// grant; new grants use the new table.
    pub fn set_table(&mut self, table: LcnTable) {
        self.table = table;
    }

    /// Sets the priority of a talkgroup or individual target LID (higher wins). Emergency
    /// grants always win.
    pub fn set_priority(&mut self, talkgroup: u16, priority: u8) {
        self.priority.insert(talkgroup, priority);
        for call in self.calls.values_mut() {
            if !call.emergency && call.talkgroup.or(call.target) == Some(talkgroup) {
                call.priority = priority;
            }
        }
    }

    /// Seconds without grants after which a call is released.
    pub fn timeout_s(&self) -> f64 {
        self.timeout_s
    }

    /// Changes the release timeout.
    pub fn set_timeout_s(&mut self, timeout_s: f64) {
        self.timeout_s = timeout_s.max(0.1);
    }

    /// The active calls, in LCN order.
    pub fn calls(&self) -> impl Iterator<Item = (u8, &EdacsCall)> {
        self.calls.iter().map(|(lcn, call)| (*lcn, call))
    }

    /// One active call by LCN.
    pub fn get(&self, lcn: u8) -> Option<&EdacsCall> {
        self.calls.get(&lcn)
    }

    /// Number of active calls.
    pub fn len(&self) -> usize {
        self.calls.len()
    }

    /// True when no call is active.
    pub fn is_empty(&self) -> bool {
        self.calls.is_empty()
    }

    /// Releases the calls whose last grant is older than the timeout.
    pub fn advance(&mut self, now_s: f64, out: &mut Vec<EdacsAction>) {
        let timeout = self.timeout_s;
        let expired: Vec<u8> = self
            .calls
            .iter()
            .filter(|(_, call)| now_s - call.last_s > timeout)
            .map(|(lcn, _)| *lcn)
            .collect();
        for lcn in expired {
            self.calls.remove(&lcn);
            out.push(EdacsAction::Drop { lcn });
        }
    }

    /// Consumes a control-channel event and emits the tuning actions.
    pub fn push(&mut self, event: &EdacsEvent, out: &mut Vec<EdacsAction>) {
        self.advance(event.at_s, out);
        match &event.message {
            EdacsMessage::GroupVoiceGrant {
                lcn,
                talkgroup,
                caller_lid,
                emergency,
                patch,
            } => self.grant(
                *lcn,
                Some(*talkgroup),
                None,
                *caller_lid,
                EdacsService::Analog,
                *emergency,
                *patch,
                false,
                event.at_s,
                out,
            ),
            EdacsMessage::ProVoiceGrant {
                lcn,
                talkgroup,
                caller_lid,
                emergency,
                patch,
                encrypted,
            } => self.grant(
                *lcn,
                Some(*talkgroup),
                None,
                *caller_lid,
                EdacsService::ProVoice,
                *emergency,
                *patch,
                *encrypted,
                event.at_s,
                out,
            ),
            EdacsMessage::IndividualCall {
                lcn,
                target_lid,
                caller_lid,
                service,
                emergency,
                encrypted,
            } => self.grant(
                *lcn,
                None,
                Some(*target_lid),
                *caller_lid,
                *service,
                *emergency,
                false,
                *encrypted,
                event.at_s,
                out,
            ),
            EdacsMessage::Emergency {
                lcn,
                address,
                status: _,
            } => self.grant(
                *lcn,
                Some(*address),
                None,
                None,
                EdacsService::Analog,
                true,
                false,
                false,
                event.at_s,
                out,
            ),
            EdacsMessage::Patch {
                lcn,
                talkgroup,
                patch,
            } => {
                if let Some(call) = self.calls.get_mut(lcn) {
                    call.patch = true;
                    call.talkgroup.get_or_insert(*talkgroup);
                    let _ = patch;
                    call.last_s = event.at_s;
                }
            }
            EdacsMessage::Idle => {
                // `Idle` carries no channel of its own, but the header word keeps the LCN it
                // was decoded on: release that channel when it is a real one.
                let lcn = event.words.first().map_or(0, |word| word.lcn);
                if (LCN_MIN..=LCN_MAX).contains(&lcn) && self.calls.remove(&lcn).is_some() {
                    out.push(EdacsAction::Drop { lcn });
                }
            }
            EdacsMessage::SystemId { .. }
            | EdacsMessage::AdjacentSite { .. }
            | EdacsMessage::Affiliation { .. }
            | EdacsMessage::Registration { .. }
            | EdacsMessage::StatusUpdate { .. }
            | EdacsMessage::DataGrant { .. }
            | EdacsMessage::Unknown { .. } => {}
        }
    }

    /// End of the stream: releases every followed call.
    pub fn finish(&mut self, out: &mut Vec<EdacsAction>) {
        let lcns: Vec<u8> = self.calls.keys().copied().collect();
        self.calls.clear();
        out.extend(lcns.into_iter().map(|lcn| EdacsAction::Drop { lcn }));
    }

    /// Records a grant and, when there is room, asks for the traffic channel.
    #[allow(clippy::too_many_arguments)]
    fn grant(
        &mut self,
        lcn: u8,
        talkgroup: Option<u16>,
        target: Option<u16>,
        caller: Option<u16>,
        service: EdacsService,
        emergency: bool,
        patch: bool,
        encrypted: bool,
        at_s: f64,
        out: &mut Vec<EdacsAction>,
    ) {
        if !(LCN_MIN..=LCN_MAX).contains(&lcn) {
            return;
        }
        let priority = if emergency {
            9
        } else {
            talkgroup
                .or(target)
                .and_then(|tg| self.priority.get(&tg).copied())
                .unwrap_or(1)
        };
        if !self.calls.contains_key(&lcn) && self.calls.len() >= self.max {
            let victim = self
                .calls
                .iter()
                .filter(|(_, call)| !call.emergency)
                .min_by(|(_, a), (_, b)| {
                    a.priority
                        .cmp(&b.priority)
                        .then_with(|| a.last_s.total_cmp(&b.last_s))
                })
                .map(|(lcn, _)| *lcn);
            match victim {
                Some(victim) if self.calls[&victim].priority <= priority => {
                    self.calls.remove(&victim);
                    out.push(EdacsAction::Drop { lcn: victim });
                }
                // Full of emergency calls, or of higher-priority ones: do not follow.
                _ => return,
            }
        }
        let freq_hz = self.table.get(lcn);
        let call = EdacsCall {
            lcn,
            talkgroup,
            target,
            caller,
            service,
            emergency,
            patch,
            encrypted,
            freq_hz,
            priority,
            last_s: at_s,
        };
        let newly_followed = self.calls.insert(lcn, call).is_none();
        match freq_hz {
            Some(freq_hz) => out.push(EdacsAction::Follow(EdacsFollow {
                lcn,
                freq_hz,
                talkgroup,
                service,
                emergency,
            })),
            None if newly_followed => out.push(EdacsAction::Unmapped { lcn }),
            None => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::edacs::CcwWord;

    fn table() -> LcnTable {
        LcnTable::from_entries([(1, 866_000_000.0), (2, 866_012_500.0), (5, 866_050_000.0)])
            .unwrap()
    }

    fn event(at_s: f64, message: EdacsMessage, lcn: u8) -> EdacsEvent {
        EdacsEvent {
            at_s,
            inverted: false,
            words: vec![CcwWord::new(0, 0, lcn, 0)],
            message,
        }
    }

    fn grant(lcn: u8, talkgroup: u16, emergency: bool) -> EdacsEvent {
        event(
            1.0,
            EdacsMessage::GroupVoiceGrant {
                lcn,
                talkgroup,
                caller_lid: Some(7),
                emergency,
                patch: false,
            },
            lcn,
        )
    }

    #[test]
    fn the_table_maps_only_valid_lcns() {
        let mut table = LcnTable::new();
        assert!(table.is_empty());
        table.set(5, 866_050_000.0).unwrap();
        assert_eq!(table.get(5), Some(866_050_000.0));
        assert_eq!(table.get(0), None);
        assert_eq!(table.get(16), None);
        assert_eq!(table.set(0, 1.0), Err(LcnError::OutOfRange(0)));
        assert_eq!(table.set(16, 1.0), Err(LcnError::OutOfRange(16)));
        assert_eq!(table.set(1, 0.0), Err(LcnError::InvalidFrequency(0.0)));
        assert_eq!(table.missing().len(), 14);
        assert!(!table.is_complete());
    }

    #[test]
    fn a_linear_table_is_complete_and_ordered() {
        let table = LcnTable::linear(866_000_000.0, 12_500.0).unwrap();
        assert!(table.is_complete());
        assert_eq!(table.len(), 15);
        assert_eq!(table.get(1), Some(866_000_000.0));
        assert_eq!(table.get(15), Some(866_000_000.0 + 14.0 * 12_500.0));
        assert_eq!(
            table.entries().map(|(lcn, _)| lcn).collect::<Vec<_>>(),
            (1..=15).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_group_grant_follows_the_mapped_frequency() {
        let mut tracker = EdacsTracker::new(table(), 4);
        let mut out = Vec::new();
        tracker.push(&grant(5, 100, false), &mut out);
        assert_eq!(
            out,
            vec![EdacsAction::Follow(EdacsFollow {
                lcn: 5,
                freq_hz: 866_050_000.0,
                talkgroup: Some(100),
                service: EdacsService::Analog,
                emergency: false,
            })]
        );
        let call = tracker.get(5).unwrap();
        assert_eq!(call.talkgroup, Some(100));
        assert_eq!(call.caller, Some(7));
        assert_eq!(call.badge(), "NFM");
        assert!(call.playable());
    }

    #[test]
    fn an_unencrypted_provoice_grant_is_playable_and_an_encrypted_one_is_not() {
        let mut tracker = EdacsTracker::new(table(), 4);
        let mut out = Vec::new();
        tracker.push(
            &event(
                1.0,
                EdacsMessage::ProVoiceGrant {
                    lcn: 2,
                    talkgroup: 200,
                    caller_lid: None,
                    emergency: false,
                    patch: false,
                    encrypted: false,
                },
                2,
            ),
            &mut out,
        );
        assert!(matches!(out[0], EdacsAction::Follow(_)));
        let call = tracker.get(2).unwrap();
        assert_eq!(call.badge(), "PROVOICE");
        assert!(call.playable());

        out.clear();
        tracker.push(
            &event(
                2.0,
                EdacsMessage::ProVoiceGrant {
                    lcn: 3,
                    talkgroup: 300,
                    caller_lid: None,
                    emergency: false,
                    patch: false,
                    encrypted: true,
                },
                3,
            ),
            &mut out,
        );
        assert!(!tracker.get(3).unwrap().playable());
    }

    #[test]
    fn an_unmapped_lcn_is_tracked_without_a_frequency() {
        let mut tracker = EdacsTracker::new(table(), 4);
        let mut out = Vec::new();
        tracker.push(&grant(9, 300, false), &mut out);
        assert_eq!(out, vec![EdacsAction::Unmapped { lcn: 9 }]);
        assert_eq!(tracker.get(9).unwrap().freq_hz, None);
        // A second grant on the same channel does not repeat the warning.
        out.clear();
        tracker.push(&grant(9, 300, false), &mut out);
        assert!(out.is_empty());
    }

    #[test]
    fn an_emergency_grant_preempts_the_lowest_priority_call() {
        let table = LcnTable::linear(866_000_000.0, 12_500.0).unwrap();
        let mut tracker = EdacsTracker::new(table, 1);
        tracker.set_priority(100, 5);
        let mut out = Vec::new();
        tracker.push(&grant(1, 100, false), &mut out);
        assert_eq!(tracker.len(), 1);
        out.clear();
        tracker.push(&grant(2, 200, true), &mut out);
        assert!(out.contains(&EdacsAction::Drop { lcn: 1 }));
        assert!(matches!(out.last(), Some(EdacsAction::Follow(f)) if f.lcn == 2));
        assert_eq!(tracker.get(2).unwrap().priority, 9);
        assert_eq!(tracker.get(2).unwrap().badge(), "EMERG");
    }

    #[test]
    fn a_lower_priority_grant_cannot_preempt() {
        let table = LcnTable::linear(866_000_000.0, 12_500.0).unwrap();
        let mut tracker = EdacsTracker::new(table, 1);
        tracker.set_priority(100, 7);
        let mut out = Vec::new();
        tracker.push(&grant(1, 100, false), &mut out);
        out.clear();
        tracker.push(&grant(2, 200, false), &mut out);
        assert!(out.is_empty());
        assert_eq!(tracker.get(2), None);
        assert_eq!(tracker.get(1).unwrap().talkgroup, Some(100));
    }

    #[test]
    fn an_individual_call_keeps_the_target_and_the_service() {
        let mut tracker = EdacsTracker::new(table(), 4);
        let mut out = Vec::new();
        tracker.push(
            &event(
                1.0,
                EdacsMessage::IndividualCall {
                    lcn: 1,
                    target_lid: 42,
                    caller_lid: Some(7),
                    service: EdacsService::Analog,
                    emergency: false,
                    encrypted: false,
                },
                1,
            ),
            &mut out,
        );
        let call = tracker.get(1).unwrap();
        assert_eq!(call.talkgroup, None);
        assert_eq!(call.target, Some(42));
        assert_eq!(call.caller, Some(7));
        assert!(call.playable());
    }

    #[test]
    fn idle_releases_the_channel_of_its_word() {
        let mut tracker = EdacsTracker::new(table(), 4);
        let mut out = Vec::new();
        tracker.push(&grant(1, 100, false), &mut out);
        out.clear();
        tracker.push(&event(2.0, EdacsMessage::Idle, 1), &mut out);
        assert_eq!(out, vec![EdacsAction::Drop { lcn: 1 }]);
        assert!(tracker.is_empty());
    }

    #[test]
    fn a_call_times_out_without_new_grants() {
        let mut tracker = EdacsTracker::new(table(), 4);
        tracker.set_timeout_s(1.0);
        let mut out = Vec::new();
        tracker.push(&grant(1, 100, false), &mut out);
        out.clear();
        tracker.advance(2.5, &mut out);
        assert_eq!(out, vec![EdacsAction::Drop { lcn: 1 }]);
        assert!(tracker.is_empty());
    }

    #[test]
    fn finish_releases_every_call() {
        let mut tracker = EdacsTracker::new(table(), 4);
        let mut out = Vec::new();
        tracker.push(&grant(1, 100, false), &mut out);
        tracker.push(&grant(5, 200, false), &mut out);
        out.clear();
        tracker.finish(&mut out);
        assert_eq!(out.len(), 2);
        assert!(tracker.is_empty());
    }
}
