//! DMR trunking (Tier III, Connect Plus and Capacity Plus): channel table and tracker.
//!
//! A control-channel grant gives a physical channel, a timeslot, a target and a source.
//! [`DmrChannelTable`] maps the announced channel to a traffic frequency; [`DmrTracker`]
//! follows calls with talkgroup priority, emergency preemption, hold/lockout support in the
//! caller and releases channels when the grant stops or a call-end CSBK arrives.

use std::collections::{BTreeMap, HashMap};
use std::fmt;

use heterodyne_decoders::dmr::{
    CapacityPlus, ConnectPlus, CsbkBody, CsbkEvent, CsbkSystem, CsbkTier, Grant, GrantKind,
    syscode_network_site,
};

/// Traffic channels followed at once by default.
pub const DEFAULT_MAX_CHANNELS: usize = 4;
/// A call with no grants or voice activity for this long is considered over.
pub const DEFAULT_TIMEOUT_S: f64 = 4.5;

/// Error of a channel table update or of its textual form.
#[derive(Debug, Clone, PartialEq)]
pub enum DmrTableError {
    ZeroChannel,
    InvalidFrequency(f64),
    Parse(String),
}

impl fmt::Display for DmrTableError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DmrTableError::ZeroChannel => write!(f, "DMR channel must be greater than zero"),
            DmrTableError::InvalidFrequency(hz) => write!(f, "invalid DMR channel frequency: {hz}"),
            DmrTableError::Parse(message) => write!(f, "{message}"),
        }
    }
}

impl std::error::Error for DmrTableError {}

/// Maps a DMR logical/physical channel number to a frequency in Hz.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DmrChannelTable {
    frequencies: BTreeMap<u16, f64>,
}

impl DmrChannelTable {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn from_entries(
        entries: impl IntoIterator<Item = (u16, f64)>,
    ) -> Result<DmrChannelTable, DmrTableError> {
        let mut table = DmrChannelTable::new();
        for (channel, hz) in entries {
            table.set(channel, hz)?;
        }
        Ok(table)
    }

    /// A table for channels `start..start + count` at `base_hz + n * step_hz`.
    /// Parses a table in the format `1=430.1000, 2=430.1125` (frequencies in MHz).
    pub fn parse(text: &str) -> Result<DmrChannelTable, DmrTableError> {
        let mut table = DmrChannelTable::new();
        for item in text.split([',', ';', '\n']) {
            let item = item.trim();
            if item.is_empty() {
                continue;
            }
            let (channel, freq) = item.split_once('=').ok_or_else(|| {
                DmrTableError::Parse(format!("invalid DMR entry: {item} (expected CHANNEL=MHz)"))
            })?;
            let channel: u16 = channel.trim().parse().map_err(|_| {
                DmrTableError::Parse(format!("invalid DMR channel: {}", channel.trim()))
            })?;
            let mhz: f64 = freq.trim().parse().map_err(|_| {
                DmrTableError::Parse(format!("invalid DMR frequency: {}", freq.trim()))
            })?;
            table.set(channel, mhz * 1e6)?;
        }
        Ok(table)
    }

    pub fn linear(
        start: u16,
        count: usize,
        base_hz: f64,
        step_hz: f64,
    ) -> Result<DmrChannelTable, DmrTableError> {
        let mut table = DmrChannelTable::new();
        for i in 0..count {
            let channel = start.saturating_add(i as u16);
            table.set(channel, base_hz + i as f64 * step_hz)?;
        }
        Ok(table)
    }

    pub fn set(&mut self, channel: u16, hz: f64) -> Result<(), DmrTableError> {
        if channel == 0 {
            return Err(DmrTableError::ZeroChannel);
        }
        if !hz.is_finite() || hz <= 0.0 {
            return Err(DmrTableError::InvalidFrequency(hz));
        }
        self.frequencies.insert(channel, hz);
        Ok(())
    }

    pub fn remove(&mut self, channel: u16) {
        self.frequencies.remove(&channel);
    }

    pub fn get(&self, channel: u16) -> Option<f64> {
        self.frequencies.get(&channel).copied()
    }

    pub fn entries(&self) -> impl Iterator<Item = (u16, f64)> + '_ {
        self.frequencies.iter().map(|(channel, hz)| (*channel, *hz))
    }

    pub fn len(&self) -> usize {
        self.frequencies.len()
    }

    pub fn is_empty(&self) -> bool {
        self.frequencies.is_empty()
    }
}

impl std::str::FromStr for DmrChannelTable {
    type Err = DmrTableError;

    fn from_str(text: &str) -> Result<Self, Self::Err> {
        Self::parse(text)
    }
}

impl fmt::Display for DmrChannelTable {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut first = true;
        for (channel, hz) in self.entries() {
            if !first {
                write!(f, ", ")?;
            }
            first = false;
            write!(f, "{channel}={:.4}", hz / 1e6)?;
        }
        Ok(())
    }
}

/// Control channels closer than this are considered the same site profile.
pub const SITE_MATCH_HZ: f64 = 6_250.0;

/// Configuration and learned data of one DMR control channel (site profile).
#[derive(Debug, Clone, PartialEq)]
pub struct DmrSite {
    pub name: String,
    pub control_hz: f64,
    /// User-locked channel table (wins over learned entries).
    pub table: DmrChannelTable,
    /// Frequencies learned automatically for this control channel.
    pub learned: DmrChannelTable,
    pub learn: bool,
    pub color_code: Option<u8>,
    pub network: Option<u16>,
    pub site: Option<u16>,
}

impl DmrSite {
    /// A profile keyed by control frequency with an empty table.
    pub fn new(control_hz: f64) -> Self {
        let name = if control_hz > 0.0 {
            format!("{:.4} MHz", control_hz / 1e6)
        } else {
            "DMR site".to_string()
        };
        DmrSite {
            name,
            control_hz,
            table: DmrChannelTable::new(),
            learned: DmrChannelTable::new(),
            learn: false,
            color_code: None,
            network: None,
            site: None,
        }
    }

    /// True when `hz` falls on this profile's control channel.
    pub fn matches_control(&self, hz: f64) -> bool {
        self.control_hz > 0.0 && (self.control_hz - hz).abs() <= SITE_MATCH_HZ
    }

    /// Explicit table plus learned entries (explicit wins).
    pub fn effective_table(&self) -> DmrChannelTable {
        let mut table = self.table.clone();
        for (channel, hz) in self.learned.entries() {
            if table.get(channel).is_none() && table.set(channel, hz).is_ok() {}
        }
        table
    }
}

/// Neighbour site list announced by a DMR control channel.
#[derive(Debug, Clone, PartialEq)]
pub struct DmrNeighbor {
    pub tier: CsbkTier,
    /// Control site that sent the announcement, when present (Capacity Plus).
    pub site: Option<u8>,
    pub rest_lsn: Option<u8>,
    pub segment: Option<u8>,
    pub asynchronous: bool,
    pub sites: Vec<u8>,
    pub at_s: f64,
}

/// Capacity Plus preamble announcing a pending call before its grant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DmrPreamble {
    pub data: bool,
    pub group: bool,
    pub blocks: u8,
    pub target: u32,
    pub source: u32,
    pub rest_lsn: u8,
    pub at_s: f64,
}

/// Capacity Plus data revert announcement/grant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DmrDataRevert {
    pub target: u16,
    pub window: u8,
    pub superframe: u8,
    pub flags: Option<u8>,
    pub granted: bool,
    pub at_s: f64,
}

/// A request to tune a VFO to the traffic channel of a DMR call.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DmrFollow {
    pub channel: u16,
    pub timeslot: u8,
    pub freq_hz: f64,
    pub target: u32,
    pub source: u32,
    pub group: bool,
    pub data: bool,
    pub emergency: bool,
    pub tier: CsbkTier,
}

/// What the tracker asks the executor to do.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DmrAction {
    Follow(DmrFollow),
    Drop { channel: u16, timeslot: u8 },
    Unmapped { channel: u16, timeslot: u8 },
}

/// An active call as the tracker knows it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DmrCall {
    pub channel: u16,
    pub timeslot: u8,
    pub target: u32,
    pub source: u32,
    pub group: bool,
    pub data: bool,
    pub emergency: bool,
    pub late_entry: bool,
    pub encrypted: bool,
    pub freq_hz: Option<f64>,
    pub priority: u8,
    pub last_s: f64,
    pub tier: CsbkTier,
}

impl DmrCall {
    pub fn badge(&self) -> &'static str {
        if self.emergency {
            "EMERG"
        } else if self.data {
            "DATA"
        } else {
            match self.tier {
                CsbkTier::ConnectPlus => "CON+",
                CsbkTier::CapacityPlus => "CAP+",
                _ => "DMR",
            }
        }
    }

    /// Voice calls can be played when they are not encrypted.
    pub fn playable(&self) -> bool {
        !self.data && !self.encrypted
    }
}

/// The DMR trunk tracker.
pub struct DmrTracker {
    table: DmrChannelTable,
    calls: BTreeMap<(u16, u8), DmrCall>,
    max: usize,
    timeout_s: f64,
    priority: HashMap<u32, u8>,
    system_id: Option<u16>,
    site_id: Option<u16>,
    last_csbk: Option<String>,
    csbk_count: u64,
    neighbors: Vec<DmrNeighbor>,
    last_preamble: Option<DmrPreamble>,
    last_data_revert: Option<DmrDataRevert>,
}

impl DmrTracker {
    pub fn new(table: DmrChannelTable, max_channels: usize) -> DmrTracker {
        DmrTracker {
            table,
            calls: BTreeMap::new(),
            max: max_channels.max(1),
            timeout_s: DEFAULT_TIMEOUT_S,
            priority: HashMap::new(),
            system_id: None,
            site_id: None,
            last_csbk: None,
            csbk_count: 0,
            neighbors: Vec::new(),
            last_preamble: None,
            last_data_revert: None,
        }
    }

    pub fn table(&self) -> &DmrChannelTable {
        &self.table
    }

    pub fn set_table(&mut self, table: DmrChannelTable) {
        for call in self.calls.values_mut() {
            call.freq_hz = table.get(call.channel);
        }
        self.table = table;
    }

    pub fn set_priority(&mut self, target: u32, priority: u8) {
        self.priority.insert(target, priority);
        for call in self.calls.values_mut() {
            if !call.emergency && call.target == target {
                call.priority = priority;
            }
        }
    }

    pub fn timeout_s(&self) -> f64 {
        self.timeout_s
    }

    pub fn set_timeout_s(&mut self, timeout_s: f64) {
        self.timeout_s = timeout_s.max(0.0);
    }

    pub fn calls(&self) -> impl Iterator<Item = &DmrCall> {
        self.calls.values()
    }

    pub fn get(&self, channel: u16, timeslot: u8) -> Option<&DmrCall> {
        self.calls.get(&(channel, timeslot))
    }

    pub fn len(&self) -> usize {
        self.calls.len()
    }

    pub fn is_empty(&self) -> bool {
        self.calls.is_empty()
    }

    pub fn system_id(&self) -> Option<u16> {
        self.system_id
    }

    pub fn site_id(&self) -> Option<u16> {
        self.site_id
    }

    /// Sets the system identity from a Short LC or CSBK source.
    pub fn set_system_id(&mut self, system_id: u16) {
        self.system_id = Some(system_id);
    }

    /// Sets the site identity from a Short LC or CSBK source.
    pub fn set_site_id(&mut self, site_id: u16) {
        self.site_id = Some(site_id);
    }

    /// Refreshes the last activity time of an active call (for example while traffic voice is
    /// being decoded), keeping it from expiring mid-transmission.
    pub fn touch(&mut self, channel: u16, timeslot: u8, at_s: f64) {
        if let Some(call) = self.calls.get_mut(&(channel, timeslot.max(1)))
            && at_s > call.last_s
        {
            call.last_s = at_s;
        }
    }

    pub fn last_csbk(&self) -> Option<&str> {
        self.last_csbk.as_deref()
    }

    pub fn csbk_count(&self) -> u64 {
        self.csbk_count
    }

    /// Latest neighbour/adjacent-site announcements (one per tier).
    pub fn neighbors(&self) -> &[DmrNeighbor] {
        &self.neighbors
    }

    /// Latest Capacity Plus preamble, if any.
    pub fn last_preamble(&self) -> Option<DmrPreamble> {
        self.last_preamble
    }

    /// Latest Capacity Plus data revert announcement/grant, if any.
    pub fn last_data_revert(&self) -> Option<DmrDataRevert> {
        self.last_data_revert
    }

    fn set_neighbors(&mut self, neighbor: DmrNeighbor) {
        if let Some(existing) = self
            .neighbors
            .iter_mut()
            .find(|entry| entry.tier == neighbor.tier)
        {
            *existing = neighbor;
        } else {
            self.neighbors.push(neighbor);
        }
    }

    /// Expires calls that have not been refreshed for longer than the timeout.
    pub fn advance(&mut self, now_s: f64, actions: &mut Vec<DmrAction>) {
        let expired: Vec<(u16, u8)> = self
            .calls
            .iter()
            .filter(|(_, call)| now_s - call.last_s > self.timeout_s)
            .map(|(key, _)| *key)
            .collect();
        for key in expired {
            if self.calls.remove(&key).is_some() {
                actions.push(DmrAction::Drop {
                    channel: key.0,
                    timeslot: key.1,
                });
            }
        }
    }

    /// Processes one decoded CSBK: updates control-channel state and handles grants, call ends
    /// and advanced signalling (neighbours, preamble, data revert). Returns true when the CSBK
    /// changed state worth logging or acting on.
    pub fn push(&mut self, event: &CsbkEvent, actions: &mut Vec<DmrAction>) -> bool {
        self.advance(event.at_s, actions);
        self.csbk_count += 1;
        self.last_csbk = Some(event.csbk.describe());
        let message = event.csbk.message();
        let mut changed = false;
        match &message.body {
            CsbkBody::System(system) => match system {
                CsbkSystem::Aloha { system_id, .. } => {
                    self.system_id = Some(*system_id);
                }
                CsbkSystem::Broadcast {
                    system_id,
                    adjacent_site,
                    ..
                } => {
                    self.system_id = Some(*system_id);
                    let (_, site) = syscode_network_site(*system_id);
                    self.site_id = Some(site);
                    if adjacent_site.is_some() {
                        changed = true;
                    }
                }
                CsbkSystem::Other { .. } => {}
                _ => {}
            },
            CsbkBody::ConnectPlus(ConnectPlus::AdjacentSites(sites))
            | CsbkBody::AdjacentSites(sites) => {
                let sites: Vec<u8> = sites.iter().map(|site| site.site).collect();
                if !sites.is_empty() {
                    self.set_neighbors(DmrNeighbor {
                        tier: CsbkTier::ConnectPlus,
                        site: None,
                        rest_lsn: None,
                        segment: None,
                        asynchronous: false,
                        sites,
                        at_s: event.at_s,
                    });
                    changed = true;
                }
            }
            CsbkBody::CapacityPlus(CapacityPlus::Neighbors {
                segment,
                slot2: _,
                rest_lsn,
                asynchronous,
                site,
                count,
                neighbors,
            }) => {
                self.site_id = Some(u16::from(*site));
                let sites: Vec<u8> = neighbors
                    .iter()
                    .take(usize::from(*count).min(6))
                    .copied()
                    .filter(|site| *site != 0)
                    .collect();
                self.set_neighbors(DmrNeighbor {
                    tier: CsbkTier::CapacityPlus,
                    site: Some(*site),
                    rest_lsn: Some(*rest_lsn),
                    segment: Some(*segment),
                    asynchronous: *asynchronous,
                    sites,
                    at_s: event.at_s,
                });
                changed = true;
            }
            CsbkBody::CapacityPlus(CapacityPlus::Preamble {
                data,
                group,
                blocks,
                target,
                rest_lsn,
                source,
            }) => {
                self.last_preamble = Some(DmrPreamble {
                    data: *data,
                    group: *group,
                    blocks: *blocks,
                    target: *target,
                    source: u32::from(*source),
                    rest_lsn: *rest_lsn,
                    at_s: event.at_s,
                });
                changed = true;
            }
            CsbkBody::CapacityPlus(CapacityPlus::DataRevertAnnouncement {
                target,
                window,
                superframe,
                flags,
            }) => {
                self.last_data_revert = Some(DmrDataRevert {
                    target: *target,
                    window: *window,
                    superframe: *superframe,
                    flags: Some(*flags),
                    granted: false,
                    at_s: event.at_s,
                });
                changed = true;
            }
            CsbkBody::CapacityPlus(CapacityPlus::DataRevertGrant {
                target,
                window,
                superframe,
            }) => {
                self.last_data_revert = Some(DmrDataRevert {
                    target: *target,
                    window: *window,
                    superframe: *superframe,
                    flags: None,
                    granted: true,
                    at_s: event.at_s,
                });
                changed = true;
            }
            CsbkBody::Grant(grant) => {
                self.grant(grant, message.tier, event.at_s, actions);
                changed = true;
            }
            CsbkBody::ConnectPlus(ConnectPlus::VoiceGrant(grant))
            | CsbkBody::ConnectPlus(ConnectPlus::DataGrant(grant)) => {
                self.grant(grant, CsbkTier::ConnectPlus, event.at_s, actions);
                changed = true;
            }
            CsbkBody::CapacityPlus(CapacityPlus::VoiceGrant(grant)) => {
                self.grant(grant, CsbkTier::CapacityPlus, event.at_s, actions);
                changed = true;
            }
            CsbkBody::CallEnd(end) => {
                self.end_call(end.source, end.target, actions);
                changed = true;
            }
            CsbkBody::ConnectPlus(ConnectPlus::CallEnd(end)) => {
                self.end_call(end.source, end.target, actions);
                changed = true;
            }
            _ => {}
        }
        changed
    }

    fn grant(&mut self, grant: &Grant, tier: CsbkTier, at_s: f64, actions: &mut Vec<DmrAction>) {
        let data = grant.kind == GrantKind::Data;
        let emergency = grant.emergency;
        let priority = if emergency {
            9
        } else {
            self.priority.get(&grant.target).copied().unwrap_or(1)
        };
        let key = (grant.channel, grant.timeslot.max(1));
        let freq_hz = self.table.get(grant.channel);
        let existing = self.calls.contains_key(&key);
        if !existing && self.calls.len() >= self.max {
            let victim = self
                .calls
                .iter()
                .filter(|(_, call)| !call.emergency)
                .min_by(|(ka, a), (kb, b)| {
                    a.priority
                        .cmp(&b.priority)
                        .then(a.last_s.total_cmp(&b.last_s))
                        .then(ka.cmp(kb))
                })
                .map(|(key, call)| (*key, call.priority));
            match victim {
                Some((victim_key, victim_priority)) if victim_priority <= priority => {
                    self.calls.remove(&victim_key);
                    actions.push(DmrAction::Drop {
                        channel: victim_key.0,
                        timeslot: victim_key.1,
                    });
                }
                _ => return,
            }
        }
        let call = DmrCall {
            channel: grant.channel,
            timeslot: grant.timeslot.max(1),
            target: grant.target,
            source: grant.source,
            group: grant.group,
            data,
            emergency,
            late_entry: grant.late_entry,
            encrypted: self.calls.get(&key).is_some_and(|call| call.encrypted),
            freq_hz,
            priority,
            last_s: at_s,
            tier,
        };
        self.calls.insert(key, call);
        match freq_hz {
            Some(freq_hz) => actions.push(DmrAction::Follow(DmrFollow {
                channel: grant.channel,
                timeslot: call.timeslot,
                freq_hz,
                target: grant.target,
                source: grant.source,
                group: grant.group,
                data,
                emergency,
                tier,
            })),
            None => actions.push(DmrAction::Unmapped {
                channel: grant.channel,
                timeslot: call.timeslot,
            }),
        }
    }

    fn end_call(&mut self, source: u32, target: u32, actions: &mut Vec<DmrAction>) {
        let matches: Vec<(u16, u8)> = self
            .calls
            .iter()
            .filter(|(_, call)| {
                (call.source == source && call.target == target)
                    || (call.source == target && call.target == source)
                    || (call.target == target && call.source == 0)
            })
            .map(|(key, _)| *key)
            .collect();
        for key in matches {
            self.calls.remove(&key);
            actions.push(DmrAction::Drop {
                channel: key.0,
                timeslot: key.1,
            });
        }
    }

    pub fn finish(&mut self, actions: &mut Vec<DmrAction>) {
        for (channel, timeslot) in self.calls.keys().copied().collect::<Vec<_>>() {
            actions.push(DmrAction::Drop { channel, timeslot });
        }
        self.calls.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::dmr::{CallEndInfo, Csbk, CsbkEvent, Station};

    fn csbk_event(opcode: u8, fid: u8, data: [u8; 8], at_s: f64) -> CsbkEvent {
        CsbkEvent {
            at_s,
            slot: Some(0),
            station: Station::Bs,
            color_code: Some(1),
            csbk: Csbk {
                last_block: true,
                protect: false,
                opcode,
                fid,
                data,
            },
            corrected: 0,
        }
    }

    fn tier3_grant(opcode: u8, channel: u16, ts: u8, target: u32, source: u32) -> CsbkEvent {
        let mut data = [0u8; 8];
        data[0] = (channel >> 4) as u8;
        data[1] = ((channel & 0x0F) << 4) as u8 | if ts == 2 { 0x08 } else { 0 } | 0x02; // emergency
        data[2..5].copy_from_slice(&target.to_be_bytes()[1..]);
        data[5..8].copy_from_slice(&source.to_be_bytes()[1..]);
        csbk_event(opcode, 0, data, 0.0)
    }

    fn table() -> DmrChannelTable {
        DmrChannelTable::from_entries([(1, 430_100_000.0), (2, 430_112_500.0), (3, 430_125_000.0)])
            .unwrap()
    }

    #[test]
    fn grant_follows_channel_and_maps_frequency() {
        let mut tracker = DmrTracker::new(table(), 4);
        let mut actions = Vec::new();
        assert!(tracker.push(&tier3_grant(0x31, 2, 2, 100, 22), &mut actions));
        assert_eq!(tracker.len(), 1);
        let call = tracker.get(2, 2).unwrap();
        assert_eq!(
            (call.target, call.source, call.group, call.emergency),
            (100, 22, true, true)
        );
        assert!(call.freq_hz == Some(430_112_500.0));
        assert!(matches!(
            actions.as_slice(),
            [DmrAction::Follow(DmrFollow {
                channel: 2,
                timeslot: 2,
                freq_hz,
                emergency: true,
                tier: CsbkTier::TierIii,
                ..
            })] if (*freq_hz - 430_112_500.0).abs() < 1.0
        ));
    }

    #[test]
    fn unmapped_connect_plus_grant_has_no_vfo_request() {
        let mut tracker = DmrTracker::new(table(), 4);
        let mut data = [0u8; 8];
        data[0..3].copy_from_slice(&[0, 0, 22]);
        data[3..6].copy_from_slice(&[0, 0, 100]);
        data[6] = 9 << 4;
        data[7] = 2;
        let mut actions = Vec::new();
        tracker.push(&csbk_event(0x03, 0x06, data, 0.0), &mut actions);
        assert!(matches!(
            actions.as_slice(),
            [DmrAction::Unmapped {
                channel: 9,
                timeslot: 1
            }]
        ));
        assert!(tracker.get(9, 1).is_some_and(|c| c.freq_hz.is_none()));
    }

    #[test]
    fn call_end_drops_the_grant_and_timeout_expires() {
        let mut tracker = DmrTracker::new(table(), 4);
        let mut actions = Vec::new();
        tracker.push(&tier3_grant(0x31, 1, 1, 100, 22), &mut actions);
        actions.clear();
        // Con+ call end carries source, target and reason.
        let mut data = [0u8; 8];
        data[0..3].copy_from_slice(&[0, 0, 22]);
        data[3..6].copy_from_slice(&[0, 0, 100]);
        data[6] = 0;
        let con_end = csbk_event(0x0C, 0x06, data, 0.5);
        tracker.push(&con_end, &mut actions);
        assert!(tracker.is_empty());
        actions.clear();
        tracker.push(&tier3_grant(0x31, 1, 1, 100, 22), &mut actions);
        actions.clear();
        tracker.set_timeout_s(1.0);
        tracker.advance(2.0, &mut actions);
        assert!(tracker.is_empty());
        assert!(matches!(
            actions.as_slice(),
            [DmrAction::Drop {
                channel: 1,
                timeslot: 1
            }]
        ));
    }

    #[test]
    fn voice_activity_touch_refreshes_the_call_timeout() {
        let mut tracker = DmrTracker::new(table(), 4);
        let mut actions = Vec::new();
        tracker.push(&tier3_grant(0x31, 1, 1, 100, 22), &mut actions);
        tracker.touch(1, 1, 4.0);
        tracker.advance(5.0, &mut actions);
        assert_eq!(tracker.len(), 1);
        tracker.advance(8.6, &mut actions);
        assert!(tracker.is_empty());
    }

    #[test]
    fn priority_emergency_and_preemption() {
        let mut tracker = DmrTracker::new(table(), 1);
        let mut actions = Vec::new();
        tracker.set_priority(100, 5);
        tracker.push(
            &csbk_event(0x31, 0, [0, 0, 0, 0, 100, 0, 0, 22], 0.0),
            &mut actions,
        );
        let first = tracker.calls().next().copied().unwrap();
        assert_eq!(first.priority, 5);
        // A lower priority non-emergency call on another channel does not evict it.
        let low = csbk_event(0x31, 0, [0, 0x10, 0, 0, 200, 0, 0, 33], 1.0);
        tracker.push(&low, &mut actions);
        assert!(tracker.get(0, 1).is_some());
        assert!(tracker.get(1, 1).is_none());
        // An emergency grant does evict it.
        let mut data = [0u8; 8];
        data[1] = 0x12; // emergency + TS2
        data[2..5].copy_from_slice(&[0, 0, 50]);
        data[5..8].copy_from_slice(&[0, 0, 60]);
        tracker.push(&csbk_event(0x31, 0, data, 2.0), &mut actions);
        assert_eq!(tracker.len(), 1);
        assert!(tracker.calls().next().unwrap().emergency);
    }

    #[test]
    fn table_and_system_information() {
        let mut tracker = DmrTracker::new(table(), 4);
        let mut data = [0u8; 8];
        // C_ALOHA: system id bits 24..39 = data[3..5].
        data[3] = 0x12;
        data[4] = 0x34;
        data[5] = 0x56;
        let mut actions = Vec::new();
        tracker.push(&csbk_event(0x19, 0, data, 0.0), &mut actions);
        assert_eq!(tracker.system_id(), Some(0x1234));
        assert_eq!(tracker.csbk_count(), 1);
        let mut data = [0u8; 8];
        // C_BCAST system id 0x4010: Small model, site 4 (1-based site 5).
        data[3] = 0x40;
        data[4] = 0x10;
        tracker.push(&csbk_event(0x28, 0, data, 0.1), &mut actions);
        assert_eq!(tracker.system_id(), Some(0x4010));
        assert_eq!(tracker.site_id(), Some(5));
        tracker.set_system_id(7);
        tracker.set_site_id(8);
        assert_eq!((tracker.system_id(), tracker.site_id()), (Some(7), Some(8)));
        assert!(tracker.table().get(1).is_some());
        let mut bad = DmrChannelTable::new();
        assert!(bad.set(0, 1.0).is_err());
        assert!(bad.set(1, f64::NAN).is_err());
        let parsed = DmrChannelTable::parse("1=430.1000, 2=430.1125").unwrap();
        assert_eq!(parsed.to_string(), "1=430.1000, 2=430.1125");
        assert!(DmrChannelTable::parse("1").is_err());
        assert!(DmrChannelTable::parse("0=430.1").is_err());
        let _ = CallEndInfo {
            source: 0,
            target: 0,
            reason: None,
        };
    }

    #[test]
    fn advanced_csbk_updates_neighbors_preamble_and_data_revert() {
        let mut tracker = DmrTracker::new(table(), 4);
        let mut actions = Vec::new();

        // Connect Plus adjacent sites (FID 0x06, opcode 0x01).
        let mut data = [0u8; 8];
        data[..5].copy_from_slice(&[1, 2, 3, 0, 0]);
        let adjacent = csbk_event(0x01, 0x06, data, 1.0);
        assert!(adjacent.csbk.describe().contains("Con+ adjacent sites"));
        assert!(tracker.push(&adjacent, &mut actions));
        assert!(tracker.is_empty());
        let con = tracker
            .neighbors()
            .iter()
            .find(|neighbor| neighbor.tier == CsbkTier::ConnectPlus)
            .unwrap();
        assert_eq!(con.sites, [1, 2, 3]);

        // Capacity Plus neighbors (FID 0x10, opcode 0x3B).
        let mut data = [0u8; 8];
        data[0] = 0x40 | 0x20 | 5; // segment 1, slot2, rest LSN 5
        data[1] = 0x80 | (7 << 3) | 2; // asynchronous, site 7, count 2
        data[2] = 4;
        data[3] = 5;
        data[4] = 0xFF; // ignored beyond count
        let neighbors_event = csbk_event(0x3B, 0x10, data, 2.0);
        assert!(neighbors_event.csbk.describe().contains("Cap+ neighbors"));
        assert!(tracker.push(&neighbors_event, &mut actions));
        assert_eq!(tracker.site_id(), Some(7));
        let cap = tracker
            .neighbors()
            .iter()
            .find(|neighbor| neighbor.tier == CsbkTier::CapacityPlus)
            .unwrap();
        assert_eq!(cap.site, Some(7));
        assert_eq!(cap.rest_lsn, Some(5));
        assert_eq!(cap.segment, Some(1));
        assert!(cap.asynchronous);
        assert_eq!(cap.sites, [4, 5]);

        // Capacity Plus preamble (FID 0x10, opcode 0x3D).
        let mut data = [0u8; 8];
        data[0] = 0xC0; // data + group
        data[1] = 3;
        data[2..5].copy_from_slice(&[0, 0, 100]);
        data[5] = 4;
        data[7] = 22;
        let preamble = csbk_event(0x3D, 0x10, data, 3.0);
        assert!(preamble.csbk.describe().contains("Cap+ preamble"));
        assert!(tracker.push(&preamble, &mut actions));
        assert!(tracker.is_empty());
        let preamble = tracker.last_preamble().unwrap();
        assert!(preamble.data && preamble.group);
        assert_eq!(
            (
                preamble.blocks,
                preamble.target,
                preamble.source,
                preamble.rest_lsn
            ),
            (3, 100, 22, 4)
        );

        // Capacity Plus data revert announcement and grant (FID 0x10, 0x29/0x2A).
        let mut data = [0u8; 8];
        data[1] = 0;
        data[2] = 77;
        data[3] = 2;
        data[4] = 3;
        data[5] = 0xAA;
        let announce = csbk_event(0x29, 0x10, data, 4.0);
        assert!(announce.csbk.describe().contains("Cap+ data revert"));
        assert!(tracker.push(&announce, &mut actions));
        let revert = tracker.last_data_revert().unwrap();
        assert_eq!(
            (revert.target, revert.window, revert.superframe),
            (77, 2, 3)
        );
        assert_eq!(revert.flags, Some(0xAA));
        assert!(!revert.granted);

        let mut data = [0u8; 8];
        data[2] = 88;
        data[3] = 4;
        data[4] = 5;
        let grant = csbk_event(0x2A, 0x10, data, 5.0);
        assert!(tracker.push(&grant, &mut actions));
        let revert = tracker.last_data_revert().unwrap();
        assert_eq!(
            (revert.target, revert.window, revert.superframe),
            (88, 4, 5)
        );
        assert_eq!(revert.flags, None);
        assert!(revert.granted);
    }
}
