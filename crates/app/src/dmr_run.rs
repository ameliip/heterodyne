//! DMR on a VFO of the engine: the receiver, the per-call voice buffer and the decode events.
//! The native pure-Rust AMBE+2 vocoder synthesizes 8 kHz PCM, resampled to the engine rate and
//! buffered per call, like TETRA and EDACS.

use std::collections::BTreeSet;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use heterodyne_core::Cf32;
use heterodyne_decoders::dmr::{
    AmbeNativeVocoder, CsbkDiagnostic, DEFAULT_BANDWIDTH_HZ, DmrReceiver, Event as DmrEvent,
    Polarity, VOICE_RATE, format_csbk_crc_failure, mbc_absolute_frequency,
};
use heterodyne_dsp::AUDIO_RATE;
use heterodyne_dsp::resample::Resampler;
use heterodyne_trunk::{
    DmrAction, DmrCall, DmrChannelTable, DmrLearner, DmrObservation, DmrSite, DmrTracker,
    DmrTraffic,
};

use crate::dmr::{DmrCallView, DmrLogEntry, DmrReport, DmrStatus, event as dmr_event};
use crate::events::Event;

/// Upper bound of the decoded voice waiting to be played: one second at the engine rate.
const MAX_PENDING: usize = 48_000;
/// Maximum call-log rows kept on a DMR VFO.
const MAX_LOG: usize = 200;

fn call_id(call: &DmrCall) -> u16 {
    call.channel
        .wrapping_mul(2)
        .wrapping_add(u16::from(call.timeslot.saturating_sub(1) & 1))
}

fn unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// Per-call voice buffer: 8 kHz PCM decoded from DMR calls is resampled to [`AUDIO_RATE`]
/// and kept until played.
struct VoiceBuffer {
    resampler: Resampler,
    pcm8: Vec<f32>,
    resampled: Vec<f32>,
    pending: Vec<f32>,
}

impl VoiceBuffer {
    fn new() -> Self {
        VoiceBuffer {
            resampler: Resampler::new(f64::from(VOICE_RATE), AUDIO_RATE),
            pcm8: Vec::new(),
            resampled: Vec::new(),
            pending: Vec::new(),
        }
    }

    fn push_pcm(&mut self, pcm: &[f32]) {
        if pcm.is_empty() {
            return;
        }
        self.pcm8.clear();
        self.pcm8.extend_from_slice(pcm);
        self.resampled.clear();
        self.resampler.process(&self.pcm8, &mut self.resampled);
        self.pending.extend_from_slice(&self.resampled);
        if self.pending.len() > MAX_PENDING {
            let excess = self.pending.len() - MAX_PENDING;
            self.pending.drain(..excess);
        }
    }

    fn audio(&mut self, out: &mut [f32]) {
        let n = out.len().min(self.pending.len());
        out[..n].copy_from_slice(&self.pending[..n]);
        out[n..].fill(0.0);
        self.pending.drain(..n);
    }
}

/// One traffic receiver and the call assigned to each live PCM slot (index 0 = slot 1,
/// 1 = slot 2, 2 = no slot). Calls sharing a frequency reuse the same receiver.
struct TrafficReceiver {
    traffic: DmrTraffic,
    routes: [Option<u16>; 3],
}

/// Calls that need the same traffic frequency, grouped within 100 Hz.
struct WantedGroup {
    freq_hz: f64,
    routes: [Option<u16>; 3],
    calls: Vec<(u16, u16, u8)>,
}

fn route_index(timeslot: u8) -> usize {
    match timeslot {
        1 => 0,
        2 => 1,
        _ => 2,
    }
}

/// DMR decoding in flight on the channel of a VFO.
pub struct DmrRun {
    rx: DmrReceiver,
    offset_hz: f64,
    sample_rate: f64,
    load: f32,
    calls: u64,
    short_lc_count: u64,
    current: Option<DmrCallView>,
    /// Voice decoded directly on the control channel (direct mode and non-trunked DMR).
    control_voice: VoiceBuffer,
    /// Per-call voice buffers, keyed by call id (`channel * 2 + timeslot`).
    voices: std::collections::BTreeMap<u16, VoiceBuffer>,
    closed: bool,
    /// Scratch bursts from the receiver; the presentation comes from events and stats.
    received: Vec<heterodyne_decoders::dmr::Received>,
    tracker: DmrTracker,
    selected: Option<u16>,
    hold: BTreeSet<u16>,
    lockout: BTreeSet<u16>,
    elapsed_s: f64,
    followed_freq_hz: Option<f64>,
    log: Vec<DmrLogEntry>,
    /// Site profile (control frequency, explicit/learned tables, metadata).
    site: DmrSite,
    /// Per-control-channel learning state (fed by the engine's shared wideband scanner).
    learner: DmrLearner,
    /// Traffic receivers, one per active frequency and shared by calls on that frequency.
    traffic: Vec<TrafficReceiver>,
    /// Time of the last CSBK CRC failure row emitted to the event log (1 row/s throttle).
    last_crc_log_s: Option<f64>,
}

impl DmrRun {
    pub fn start(sample_rate: f64, offset_hz: f64, site: DmrSite) -> Result<DmrRun, String> {
        let mut rx = DmrReceiver::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ, Polarity::Auto)
            .map_err(|e| format!("DMR not started: {e}"))?;
        rx.set_vocoder(Some(Box::new(AmbeNativeVocoder::new())));
        rx.set_csbk_system_id(site.network);
        let mut learner = DmrLearner::new();
        learner.set_known(site.table.clone());
        learner.set_learned(site.learned.clone());
        learner.set_color_code(site.color_code);
        let table = learner
            .merged(&site.table)
            .unwrap_or_else(|_| site.table.clone());
        Ok(DmrRun {
            rx,
            offset_hz,
            sample_rate,
            load: 0.0,
            calls: 0,
            short_lc_count: 0,
            current: None,
            control_voice: VoiceBuffer::new(),
            voices: std::collections::BTreeMap::new(),
            closed: false,
            received: Vec::new(),
            tracker: DmrTracker::new(table, heterodyne_trunk::DMR_DEFAULT_MAX_CHANNELS),
            selected: None,
            hold: BTreeSet::new(),
            lockout: BTreeSet::new(),
            elapsed_s: 0.0,
            followed_freq_hz: None,
            log: Vec::new(),
            site,
            learner,
            traffic: Vec::new(),
            last_crc_log_s: None,
        })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    pub fn site(&self) -> &DmrSite {
        &self.site
    }

    /// Replaces the site profile (explicit table, learned entries, metadata and learn flag).
    pub fn set_site(&mut self, site: DmrSite) {
        if self.site == site {
            return;
        }
        let mut site = site;
        if site.learned.is_empty() && self.site.learn && !self.site.learned.is_empty() {
            site.learned = self.site.learned.clone();
        }
        if self.site == site {
            return;
        }
        let table_changed = self.site.table != site.table || self.site.learned != site.learned;
        self.site = site;
        self.learner.set_known(self.site.table.clone());
        self.learner.set_learned(self.site.learned.clone());
        self.learner.set_color_code(self.site.color_code);
        self.rx.set_csbk_system_id(self.site.network);
        if table_changed {
            self.sync_effective_table();
            self.selected = None;
        }
    }

    /// Legacy helper: replaces the explicit table of the current profile.
    #[allow(dead_code)]
    pub fn set_table(&mut self, table: DmrChannelTable) {
        let mut site = self.site.clone();
        site.table = table;
        self.set_site(site);
    }

    /// Enables or disables learning the channel table from traffic.
    #[allow(dead_code)]
    pub fn set_learn(&mut self, learn: bool) {
        let mut site = self.site.clone();
        site.learn = learn;
        self.set_site(site);
    }

    fn sync_effective_table(&mut self) {
        let effective = self
            .learner
            .merged(&self.site.table)
            .unwrap_or_else(|_| self.site.table.clone());
        self.tracker.set_table(effective);
    }

    pub fn learns(&self) -> bool {
        self.site.learn
    }

    /// Records an over-the-air LCN/frequency mapping (C_BCAST) in the learned site table.
    fn learn_channel(&mut self, channel: u16, freq_hz: f64) {
        if let Some((channel, hz)) = self.learner.observe_channel_frequency(channel, freq_hz) {
            self.site.learned = self.learner.table().clone();
            self.sync_effective_table();
            self.push_log(
                self.elapsed_s,
                format!("Learned CH {channel} = {:.4} MHz", hz / 1e6),
            );
        }
    }

    pub fn table(&self) -> &DmrChannelTable {
        self.tracker.table()
    }

    /// Selects the trunked call whose audio should be followed.
    #[allow(dead_code)]
    pub fn select(&mut self, call: Option<u16>) {
        self.selected = call.filter(|id| {
            self.tracker
                .calls()
                .any(|c| call_id(c) == *id && c.playable())
        });
    }

    /// Holds, locks out or changes the priority of a tracked call.
    pub fn apply(
        &mut self,
        call: u16,
        hold: Option<bool>,
        lockout: Option<bool>,
        priority: Option<u8>,
    ) {
        if let Some(value) = hold {
            if value {
                self.hold.insert(call);
                self.lockout.remove(&call);
            } else {
                self.hold.remove(&call);
            }
        }
        if let Some(value) = lockout {
            if value {
                self.lockout.insert(call);
                self.hold.remove(&call);
                if self.selected == Some(call) {
                    self.selected = None;
                }
            } else {
                self.lockout.remove(&call);
            }
        }
        if let Some(value) = priority {
            let channel = call / 2;
            let timeslot = ((call & 1) + 1) as u8;
            let target = self
                .tracker
                .get(channel, timeslot)
                .map_or(u32::from(call), |c| c.target);
            self.tracker.set_priority(target, value);
        }
    }

    fn push_log(&mut self, at_s: f64, text: String) {
        if self.log.len() >= MAX_LOG {
            self.log.remove(0);
        }
        self.log.push(DmrLogEntry { at_s, text });
    }

    fn effective(&self) -> Option<u16> {
        let playable = |id: &u16| {
            self.tracker
                .calls()
                .any(|c| call_id(c) == *id && c.playable())
        };
        if let Some(id) = self
            .selected
            .filter(|id| playable(id) && !self.lockout.contains(id))
        {
            return Some(id);
        }
        if let Some(id) = self
            .hold
            .iter()
            .find(|id| playable(id) && !self.lockout.contains(id))
        {
            return Some(*id);
        }
        self.tracker
            .calls()
            .filter(|c| c.playable() && !self.lockout.contains(&call_id(c)))
            .max_by_key(|c| (c.priority, std::cmp::Reverse(call_id(c))))
            .map(call_id)
    }

    fn apply_actions(&mut self, actions: &[DmrAction]) {
        for action in actions {
            match action {
                DmrAction::Follow(f) => {
                    self.followed_freq_hz = Some(f.freq_hz);
                    self.push_log(
                        0.0,
                        format!(
                            "Follow CH {} TS{}  {:.4} MHz  {} {} from {}",
                            f.channel,
                            f.timeslot,
                            f.freq_hz / 1e6,
                            if f.group { "TG" } else { "ID" },
                            f.target,
                            f.source
                        ),
                    );
                }
                DmrAction::Drop { channel, timeslot } => {
                    let id = channel
                        .wrapping_mul(2)
                        .wrapping_add(u16::from(timeslot.saturating_sub(1) & 1));
                    if self.selected == Some(id) {
                        self.selected = None;
                    }
                    self.push_log(0.0, format!("Drop CH {channel} TS{timeslot}"));
                }
                DmrAction::Unmapped { channel, timeslot } => {
                    self.push_log(0.0, format!("Unmapped CH {channel} TS{timeslot}"))
                }
            }
        }
    }

    fn handle_event(
        &mut self,
        event: &DmrEvent,
        freq_hz: f64,
        now: u64,
        out: &mut Vec<Event>,
        actions: &mut Vec<DmrAction>,
    ) {
        match event {
            DmrEvent::Call(call) => {
                self.calls += 1;
                let view = DmrCallView::from_call(call);
                self.push_log(call.start_s, view.line());
                self.current = Some(view);
            }
            DmrEvent::Csbk(c) => {
                if let Some(color_code) = c.color_code {
                    self.site.color_code = Some(color_code);
                    self.learner.set_color_code(self.site.color_code);
                }
                if self.tracker.push(c, actions) {
                    self.push_log(c.at_s, format!("CSBK {}", c.csbk.describe()));
                }
                self.site.network = self.tracker.system_id();
                self.site.site = self.tracker.site_id();
                if self.site.learn {
                    let unmapped: Vec<_> = self
                        .tracker
                        .calls()
                        .filter(|call| call.freq_hz.is_none())
                        .map(|call| {
                            (
                                call.channel,
                                call.timeslot,
                                call.target,
                                call.source,
                                call.last_s,
                            )
                        })
                        .collect();
                    for (channel, timeslot, target, source, at_s) in unmapped {
                        self.learner
                            .observe_grant(channel, timeslot, target, source, at_s);
                    }
                }
            }
            DmrEvent::Data(data) => {
                self.push_log(0.0, format!("Data {data:?}"));
            }
            DmrEvent::Mbc(mbc) => {
                self.push_log(
                    mbc.at_s,
                    format!("MBC {} CRC {}", mbc.header.describe(), mbc.blocks.len()),
                );
                if let Some(freq) = mbc_absolute_frequency(&mbc.header, &mbc.payload) {
                    self.learn_channel(freq.lcn, freq.freq_hz());
                }
            }
            DmrEvent::ShortLc { slc, .. } => {
                if let Some(parms) = slc.system_parms() {
                    self.site.network = Some(parms.network);
                    self.site.site = Some(parms.site);
                    self.tracker.set_system_id(parms.network);
                    self.tracker.set_site_id(parms.site);
                    self.rx.set_csbk_system_id(Some(parms.network));
                }
                // Only system/trunking Short LC types, not null/activity SLC of a repeater.
                if matches!(slc.slco, 2 | 3 | 9 | 0xA) {
                    self.short_lc_count += 1;
                }
            }
        }
        out.push(dmr_event(event, freq_hz, now));
    }

    pub fn process(
        &mut self,
        block: &[Cf32],
        center_freq: f64,
        observations: &[DmrObservation],
        out: &mut Vec<Event>,
    ) {
        let start = Instant::now();
        self.received.clear();
        self.rx.process(block, &mut self.received);
        self.received.clear();
        if self.site.learn {
            for observation in observations {
                if let Some((channel, hz)) = self.learner.observe_voice_with_cc(
                    observation.timeslot,
                    observation.dst,
                    observation.src,
                    observation.freq_hz,
                    self.elapsed_s,
                    observation.color_code,
                ) {
                    self.push_log(
                        self.elapsed_s,
                        format!("Learned CH {channel} = {:.4} MHz", hz / 1e6),
                    );
                }
            }
            let learned = self.learner.table().clone();
            if learned != self.site.learned {
                self.site.learned = learned;
                self.sync_effective_table();
            }
        }
        let block_s = block.len() as f64 / self.sample_rate.max(f64::EPSILON);
        self.drain(center_freq + self.offset_hz, out);
        self.sync_traffic(block, center_freq, out);
        self.elapsed_s += block_s;
        let used = start.elapsed().as_secs_f64() / block_s.max(f64::EPSILON);
        self.load = 0.9 * self.load + 0.1 * used as f32;
    }

    fn drain(&mut self, freq_hz: f64, out: &mut Vec<Event>) {
        let now = unix_s();
        let mut actions = Vec::new();
        for event in self.rx.take_events() {
            self.handle_event(&event, freq_hz, now, out, &mut actions);
        }
        self.drain_csbk_diagnostics(freq_hz, now, out);
        let pcm = self.rx.take_pcm();
        if !pcm.is_empty() {
            self.control_voice.push_pcm(&pcm);
        }
        self.tracker.advance(self.elapsed_s, &mut actions);
        self.apply_actions(&actions);
    }

    /// Emits CSBK CRC diagnostics to the event log (at most one failure row per second) and
    /// auto-learned mask notices immediately.
    fn drain_csbk_diagnostics(&mut self, freq_hz: f64, now: u64, out: &mut Vec<Event>) {
        let elapsed_s = self.elapsed_s;
        for diagnostic in self.rx.take_csbk_diagnostics() {
            match diagnostic {
                CsbkDiagnostic::CrcFailure {
                    bytes,
                    stored_crc,
                    calculated_crc,
                    xor_mask,
                } => {
                    if self
                        .last_crc_log_s
                        .is_some_and(|last| elapsed_s - last < 1.0)
                    {
                        continue;
                    }
                    self.last_crc_log_s = Some(elapsed_s);
                    let line =
                        format_csbk_crc_failure(&bytes, stored_crc, calculated_crc, xor_mask);
                    self.push_log(elapsed_s, line.clone());
                    out.push(Event {
                        unix_s: now,
                        freq_hz,
                        protocol: "DMR",
                        detail: "CSBK CRC bad".to_string(),
                        text: line,
                        content: String::new(),
                        notes: String::new(),
                    });
                }
                CsbkDiagnostic::MaskLearned { mask } => {
                    let line = format!("Learned CSBK CRC mask: 0x{mask:04X}");
                    self.push_log(elapsed_s, line.clone());
                    out.push(Event {
                        unix_s: now,
                        freq_hz,
                        protocol: "DMR",
                        detail: "CSBK CRC mask".to_string(),
                        text: line,
                        content: String::new(),
                        notes: String::new(),
                    });
                }
            }
        }
    }

    /// Refreshes the tracker call timeout for every routed slot that produced voice PCM.
    fn refresh_calls(&mut self, routes: &[Option<u16>; 3], pcm: &[Vec<f32>; 3]) {
        for (slot, samples) in pcm.iter().enumerate() {
            if samples.is_empty() {
                continue;
            }
            let Some(id) = routes[slot] else {
                continue;
            };
            let channel = id / 2;
            let timeslot = ((id & 1) as u8) + 1;
            self.tracker.touch(channel, timeslot, self.elapsed_s);
        }
    }

    /// Routes live PCM per slot to the call buffers, ignoring non-playable calls.
    fn deliver_pcm(&mut self, routes: &[Option<u16>; 3], pcm: [Vec<f32>; 3]) {
        for (slot, samples) in pcm.into_iter().enumerate() {
            if samples.is_empty() {
                continue;
            }
            let Some(id) = routes[slot] else {
                continue;
            };
            let playable = self
                .tracker
                .calls()
                .any(|call| call_id(call) == id && call.playable());
            if playable {
                self.voices
                    .entry(id)
                    .or_insert_with(VoiceBuffer::new)
                    .push_pcm(&samples);
            }
        }
    }

    fn sync_traffic(&mut self, block: &[Cf32], center_freq: f64, out: &mut Vec<Event>) {
        // Group every playable mapped call by frequency: calls on the same frequency share
        // one receiver and are separated by timeslot.
        let mut groups: Vec<WantedGroup> = Vec::new();
        for call in self.tracker.calls() {
            if !call.playable() {
                continue;
            }
            let Some(freq_hz) = call.freq_hz else {
                continue;
            };
            let id = call_id(call);
            let slot = route_index(call.timeslot);
            if let Some(group) = groups
                .iter_mut()
                .find(|group| (group.freq_hz - freq_hz).abs() <= 100.0)
            {
                if group.routes[slot].is_none() {
                    group.routes[slot] = Some(id);
                    group.calls.push((id, call.channel, call.timeslot));
                }
            } else {
                let mut routes = [None; 3];
                routes[slot] = Some(id);
                groups.push(WantedGroup {
                    freq_hz,
                    routes,
                    calls: vec![(id, call.channel, call.timeslot)],
                });
            }
        }

        let now = unix_s();
        let mut old = std::mem::take(&mut self.traffic);
        let mut next = Vec::new();
        for group in groups {
            if let Some(pos) = old
                .iter()
                .position(|r| (r.traffic.freq_hz() - group.freq_hz).abs() <= 100.0)
            {
                let mut receiver = old.remove(pos);
                receiver.routes = group.routes;
                next.push(receiver);
            } else {
                match DmrTraffic::new(self.sample_rate, center_freq, group.freq_hz) {
                    Ok(traffic) => {
                        for (_, channel, timeslot) in &group.calls {
                            self.push_log(
                                self.elapsed_s,
                                format!(
                                    "Traffic CH {channel} TS{timeslot} = {:.4} MHz",
                                    group.freq_hz / 1e6
                                ),
                            );
                        }
                        next.push(TrafficReceiver {
                            traffic,
                            routes: group.routes,
                        });
                    }
                    Err(error) => self.push_log(self.elapsed_s, error),
                }
            }
        }
        self.traffic = next;

        let active: BTreeSet<u16> = self
            .tracker
            .calls()
            .filter(|call| call.playable() && call.freq_hz.is_some())
            .map(call_id)
            .collect();
        self.voices.retain(|id, _| active.contains(id));

        let mut removed_freqs = Vec::new();
        for mut receiver in old {
            let freq = receiver.traffic.freq_hz();
            removed_freqs.push(freq);
            let mut events = Vec::new();
            receiver.traffic.finish(&mut events);
            let pcm = receiver.traffic.take_pcm_slots();
            self.refresh_calls(&receiver.routes, &pcm);
            self.deliver_pcm(&receiver.routes, pcm);
            self.handle_traffic_events(events, freq, now, out);
        }

        let mut outputs = Vec::new();
        for receiver in &mut self.traffic {
            let mut events = Vec::new();
            receiver.traffic.process(block, &mut events);
            let pcm = receiver.traffic.take_pcm_slots();
            outputs.push((receiver.traffic.freq_hz(), receiver.routes, pcm, events));
        }
        for (freq, routes, pcm, events) in outputs {
            self.refresh_calls(&routes, &pcm);
            self.deliver_pcm(&routes, pcm);
            self.handle_traffic_events(events, freq, now, out);
        }

        let effective_receiver = self.effective().and_then(|id| {
            self.traffic
                .iter()
                .find(|receiver| receiver.routes.contains(&Some(id)))
                .map(|receiver| receiver.traffic.freq_hz())
        });
        if let Some(hz) = effective_receiver {
            self.followed_freq_hz = Some(hz);
        } else if self.followed_freq_hz.is_some_and(|hz| {
            removed_freqs
                .iter()
                .any(|removed| (hz - removed).abs() <= 100.0)
        }) {
            self.followed_freq_hz = None;
        }
    }

    fn handle_traffic_events(
        &mut self,
        events: Vec<DmrEvent>,
        freq_hz: f64,
        now: u64,
        out: &mut Vec<Event>,
    ) {
        for event in &events {
            if let DmrEvent::Call(call) = event {
                self.calls += 1;
                let view = DmrCallView::from_call(call);
                self.push_log(call.start_s, format!("Traffic {}", view.line()));
                self.current = Some(view);
            }
        }
        for event in &events {
            out.push(dmr_event(event, freq_hz, now));
        }
    }

    pub fn finish(&mut self, center_freq: f64, out: &mut Vec<Event>) {
        if self.closed {
            return;
        }
        self.closed = true;
        self.received.clear();
        self.rx.finish(&mut self.received);
        self.received.clear();
        self.drain(center_freq + self.offset_hz, out);
        let now = unix_s();
        for mut receiver in std::mem::take(&mut self.traffic) {
            let freq = receiver.traffic.freq_hz();
            let mut events = Vec::new();
            receiver.traffic.finish(&mut events);
            let pcm = receiver.traffic.take_pcm_slots();
            self.deliver_pcm(&receiver.routes, pcm);
            self.handle_traffic_events(events, freq, now, out);
        }
    }

    /// Replaces the VFO audio with the decoded voice of the effective call, respecting
    /// selection, hold, lockout and priority; falls back to control-channel audio for
    /// non-trunked DMR, otherwise silence.
    pub fn audio(&mut self, out: &mut [f32]) {
        let effective = self.effective();
        if let Some(id) = effective
            && let Some(voice) = self.voices.get_mut(&id)
        {
            voice.audio(out);
            return;
        }
        if effective.is_none() && self.voices.is_empty() && self.traffic.is_empty() {
            self.control_voice.audio(out);
            return;
        }
        out.fill(0.0);
    }

    pub fn status(&self) -> DmrStatus {
        let stats = self.rx.stats();
        DmrStatus {
            bursts: stats.data + stats.voice + stats.voice_tracked + stats.voice_missed,
            voice_bursts: stats.voice + stats.voice_tracked,
            calls: self.calls,
            voice_frames: stats.voice_frames,
            voice_corrected: stats.voice_corrected,
            voice_encrypted: stats.voice_encrypted,
            last_color_code: self.current.as_ref().and_then(|c| c.color_code),
            load: self.load,
            codec_enabled: self.rx.has_vocoder(),
            messages: self.tracker.csbk_count(),
            content_bad: stats.content_bad,
            system_id: self.tracker.system_id(),
            site_id: self.tracker.site_id(),
            followed_freq_hz: self.followed_freq_hz,
        }
    }

    pub fn report(&self) -> DmrReport {
        let selected = self.effective();
        let stats = self.rx.stats();
        let bursts = stats.data + stats.voice + stats.voice_tracked + stats.voice_missed;
        let tracked = self
            .tracker
            .calls()
            .map(|call| {
                let id = call_id(call);
                DmrCallView::from_tracked(
                    call,
                    Some(id) == selected,
                    self.hold.contains(&id),
                    self.lockout.contains(&id),
                )
            })
            .collect();
        DmrReport {
            current: self.current.clone(),
            calls: self.calls,
            bursts,
            tracked,
            selected,
            system_id: self.tracker.system_id(),
            site_id: self.tracker.site_id(),
            neighbors: self.tracker.neighbors().to_vec(),
            preamble: self.tracker.last_preamble(),
            data_revert: self.tracker.last_data_revert(),
            last_csbk: self.tracker.last_csbk().map(str::to_string),
            csbk_count: self.tracker.csbk_count(),
            short_lc_count: self.short_lc_count,
            table: self
                .table()
                .entries()
                .map(|(channel, hz)| (channel, Some(hz)))
                .collect(),
            explicit_table: self.site.table.entries().collect(),
            learned_table: self.site.learned.entries().collect(),
            learn: self.site.learn,
            site_name: self.site.name.clone(),
            control_hz: self.site.control_hz,
            color_code: self.site.color_code,
            network: self.site.network,
            log: self.log.clone(),
        }
    }
}

/// Starts, keeps or closes the DMR run of a listening VFO, as the engine does for TETRA/EDACS.
#[allow(clippy::too_many_arguments)]
pub fn sync_dmr(
    run: &mut Option<DmrRun>,
    wanted: bool,
    restart: bool,
    sample_rate: f64,
    offset_hz: f64,
    center_freq: f64,
    site: DmrSite,
    out: &mut Vec<Event>,
) -> Option<String> {
    let moved = run
        .as_ref()
        .is_some_and(|run| (run.offset_hz() - offset_hz).abs() > 0.5);
    if (!wanted || restart || moved)
        && let Some(mut old) = run.take()
    {
        old.finish(center_freq, out);
    }
    if !wanted {
        return None;
    }
    if run.is_some() {
        return None;
    }
    match DmrRun::start(sample_rate, offset_hz, site) {
        Ok(new) => {
            *run = Some(new);
            None
        }
        Err(error) => Some(error),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;
    use heterodyne_trunk::DmrWidebandScanner;

    #[test]
    fn dmr_trunk_preset_tracks_grants_and_applies_hold_lockout_priority() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("dmr-trunk").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut site = DmrSite::new(450_425_000.0);
        site.table = DmrChannelTable::parse("1=450.0000, 2=450.0125").unwrap();
        let mut run = DmrRun::start(fs, -75_000.0, site).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut events = Vec::new();
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.process(&block[..n], 450_500_000.0, &[], &mut events);
        }
        run.finish(450_500_000.0, &mut events);
        assert!(!events.is_empty());

        let report = run.report();
        assert!(report.bursts > 0);
        assert!(report.is_trunked_control());
        assert_eq!(report.csbk_count, 2);
        assert!(report.last_csbk.is_some());
        assert_eq!(report.tracked.len(), 2);
        assert_eq!(report.selected, Some(2));
        let voice = report
            .tracked
            .iter()
            .find(|c| c.call_id() == Some(2))
            .unwrap();
        assert_eq!(voice.channel, Some(1));
        assert_eq!(voice.target, Some(100));
        assert_eq!(voice.source, Some(22));
        assert_eq!(voice.freq_hz, Some(450_000_000.0));
        assert!(voice.selected);
        let data = report
            .tracked
            .iter()
            .find(|c| c.call_id() == Some(5))
            .unwrap();
        assert_eq!(data.channel, Some(2));
        assert_eq!(data.freq_hz, Some(450_012_500.0));
        assert!(data.data);
        assert_eq!(run.status().followed_freq_hz, Some(450_012_500.0));
        assert!(run.status().messages >= 2);
        assert!(
            report
                .table
                .iter()
                .any(|(ch, hz)| *ch == 1 && *hz == Some(450_000_000.0))
        );

        run.apply(2, Some(true), None, None);
        assert!(
            run.report()
                .tracked
                .iter()
                .find(|c| c.call_id() == Some(2))
                .unwrap()
                .hold
        );
        run.apply(2, None, Some(true), Some(9));
        let locked = run
            .report()
            .tracked
            .into_iter()
            .find(|c| c.call_id() == Some(2))
            .unwrap();
        assert!(!locked.hold);
        assert!(locked.lockout);
        assert_eq!(locked.priority, 9);
    }

    #[test]
    fn dmr_site_learns_traffic_frequency_and_plays_traffic_audio() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::Scenario::from_toml(
            r#"
name = "dmr-app-learn"
sample_rate = 300000.0
center_freq = 450500000.0
duration_s = 1.2
seed = 47
noise_dbfs = -50.0

[[signals]]
label = "dmr-cc"
offset_hz = -75000.0
level_dbfs = -35.0
start_s = 0.05

[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["csbk=tvg,100,22,1,1"]
slot2 = ["idle"]

[[signals]]
label = "dmr-traffic"
offset_hz = 75000.0
level_dbfs = -35.0
start_s = 0.2

[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["voice=100,22", "voice=100,22", "voice=100,22"]
slot2 = ["idle"]
"#,
        )
        .unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut site = DmrSite::new(450_425_000.0);
        site.learn = true;
        let mut run = DmrRun::start(fs, -75_000.0, site).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut events = Vec::new();
        let mut pcm = Vec::new();
        let mut scanner = DmrWidebandScanner::new();
        let mut now_s = 0.0;
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            let observations = scanner.process(fs, &block[..n], 450_500_000.0, &[-75_000.0], now_s);
            run.process(&block[..n], 450_500_000.0, &observations, &mut events);
            now_s += n as f64 / fs;
            let mut audio = vec![0.0f32; 1024];
            run.audio(&mut audio);
            pcm.extend_from_slice(&audio);
        }
        run.finish(450_500_000.0, &mut events);
        let report = run.report();
        assert!(
            report
                .learned_table
                .iter()
                .any(|(ch, hz)| *ch == 1 && (*hz - 450_575_000.0).abs() < 5_000.0),
            "{:?}",
            report.learned_table
        );
        assert!(
            run.status()
                .followed_freq_hz
                .is_some_and(|hz| (hz - 450_575_000.0).abs() < 5_000.0),
            "{:?}",
            run.status().followed_freq_hz
        );
        assert!(pcm.iter().any(|s| s.abs() > 0.001));
        assert!(!events.is_empty());
    }

    fn two_call_scenario() -> &'static str {
        r#"
name = "dmr-app-two-traffic"
sample_rate = 300000.0
center_freq = 450500000.0
duration_s = 1.3
seed = 53
noise_dbfs = -50.0

[[signals]]
label = "dmr-cc"
offset_hz = -90000.0
level_dbfs = -35.0
start_s = 0.05
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["csbk=tvg,100,22,1,1", "csbk=tvg,200,33,2,2"]
slot2 = ["idle", "idle"]

[[signals]]
label = "traffic-a"
offset_hz = 15000.0
level_dbfs = -35.0
start_s = 0.2
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
voice_seed = 11
slot1 = ["voice=100,22", "voice=100,22"]
slot2 = ["idle"]

[[signals]]
label = "traffic-b"
offset_hz = 90000.0
level_dbfs = -35.0
start_s = 0.2
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
voice_seed = 500
slot1 = ["idle", "idle"]
slot2 = ["voice=200,33", "voice=200,33"]
"#
    }

    fn drive_two_calls() -> DmrRun {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::Scenario::from_toml(two_call_scenario()).unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut site = DmrSite::new(450_410_000.0);
        site.table = DmrChannelTable::parse("1=450.5150, 2=450.5900").unwrap();
        let mut run = DmrRun::start(fs, -90_000.0, site).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut events = Vec::new();
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.process(&block[..n], 450_500_000.0, &[], &mut events);
        }
        run
    }

    #[test]
    fn two_simultaneous_calls_use_two_traffic_receivers_with_distinct_pcm() {
        let run = drive_two_calls();
        assert_eq!(run.traffic.len(), 2);
        let mut freqs: Vec<f64> = run.traffic.iter().map(|r| r.traffic.freq_hz()).collect();
        freqs.sort_by(f64::total_cmp);
        assert!((freqs[0] - 450_515_000.0).abs() < 100.0, "{freqs:?}");
        assert!((freqs[1] - 450_590_000.0).abs() < 100.0, "{freqs:?}");
        let first = run
            .traffic
            .iter()
            .find(|r| (r.traffic.freq_hz() - 450_515_000.0).abs() < 100.0)
            .unwrap();
        let second = run
            .traffic
            .iter()
            .find(|r| (r.traffic.freq_hz() - 450_590_000.0).abs() < 100.0)
            .unwrap();
        assert_eq!(first.routes, [Some(2), None, None]);
        assert_eq!(second.routes, [None, Some(5), None]);

        let a = run.voices.get(&2).expect("audio for call 2");
        let b = run.voices.get(&5).expect("audio for call 5");
        assert!(!a.pending.is_empty());
        assert!(!b.pending.is_empty());
        assert_ne!(a.pending, b.pending);
        let report = run.report();
        assert_eq!(report.tracked.len(), 2);
        assert_eq!(report.selected, Some(2));
    }

    #[test]
    fn two_calls_on_the_same_frequency_share_one_receiver_and_keep_audio_separated() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::Scenario::from_toml(
            r#"
name = "dmr-app-same-frequency"
sample_rate = 300000.0
center_freq = 450500000.0
duration_s = 1.2
seed = 59
noise_dbfs = -50.0

[[signals]]
label = "dmr-cc"
offset_hz = -75000.0
level_dbfs = -35.0
start_s = 0.05
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["csbk=tvg,100,22,1,1", "csbk=tvg,200,33,2,2"]
slot2 = ["idle", "idle"]

[[signals]]
label = "dmr-traffic"
offset_hz = 75000.0
level_dbfs = -35.0
start_s = 0.2
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
voice_seed = 77
slot1 = ["voice=100,22", "voice=100,22"]
slot2 = ["voice=200,33", "voice=200,33"]
"#,
        )
        .unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut site = DmrSite::new(450_425_000.0);
        site.learn = true;
        let mut run = DmrRun::start(fs, -75_000.0, site).unwrap();
        let mut scanner = DmrWidebandScanner::new();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut events = Vec::new();
        let mut now_s = 0.0;
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            let observations = scanner.process(fs, &block[..n], 450_500_000.0, &[-75_000.0], now_s);
            run.process(&block[..n], 450_500_000.0, &observations, &mut events);
            now_s += n as f64 / fs;
        }
        let report = run.report();
        for channel in [1, 2] {
            assert!(
                report
                    .learned_table
                    .iter()
                    .any(|(ch, hz)| *ch == channel && (*hz - 450_575_000.0).abs() < 5_000.0),
                "{:?}",
                report.learned_table
            );
        }
        assert_eq!(run.traffic.len(), 1);
        assert_eq!(run.traffic[0].routes, [Some(2), Some(5), None]);
        let a = run.voices.get(&2).expect("audio for call 2");
        let b = run.voices.get(&5).expect("audio for call 5");
        assert!(!a.pending.is_empty());
        assert!(!b.pending.is_empty());
        assert_ne!(a.pending, b.pending);
        run.finish(450_500_000.0, &mut events);
    }

    #[test]
    fn hold_lockout_and_priority_select_between_multiple_calls() {
        let mut run = drive_two_calls();
        assert_eq!(run.report().selected, Some(2));

        run.apply(5, None, None, Some(9));
        assert_eq!(run.report().selected, Some(5));
        let mut high = vec![0.0f32; 4096];
        run.audio(&mut high);
        assert!(high.iter().any(|s| s.abs() > 0.001));

        run.apply(2, Some(true), None, None);
        assert_eq!(run.report().selected, Some(2));
        let mut held = vec![0.0f32; 4096];
        run.audio(&mut held);
        assert!(held.iter().any(|s| s.abs() > 0.001));
        assert_ne!(high, held);

        run.apply(2, Some(false), None, None);
        assert_eq!(run.report().selected, Some(5));
        run.apply(5, None, Some(true), None);
        assert_eq!(run.report().selected, Some(2));
        run.select(Some(5));
        assert_eq!(run.report().selected, Some(2));
    }

    #[test]
    fn shared_scanner_lets_two_control_channels_learn_independently() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::Scenario::from_toml(
            r#"
name = "dmr-two-sites"
sample_rate = 300000.0
center_freq = 450500000.0
duration_s = 1.2
seed = 49
noise_dbfs = -50.0

[[signals]]
label = "cc-a"
offset_hz = -120000.0
level_dbfs = -35.0
start_s = 0.05
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["csbk=tvg,100,22,1,1"]
slot2 = ["idle"]

[[signals]]
label = "cc-b"
offset_hz = -40000.0
level_dbfs = -35.0
start_s = 0.05
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 2
slot1 = ["csbk=tvg,200,33,2,1"]
slot2 = ["idle"]

[[signals]]
label = "traffic-a"
offset_hz = 120000.0
level_dbfs = -35.0
start_s = 0.2
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["voice=100,22", "voice=100,22"]
slot2 = ["idle"]

[[signals]]
label = "traffic-b"
offset_hz = 40000.0
level_dbfs = -35.0
start_s = 0.2
[signals.modulation]
type = "dmr"
station = "bs"
color_code = 2
slot1 = ["voice=200,33", "voice=200,33"]
slot2 = ["idle"]
"#,
        )
        .unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut site_a = DmrSite::new(450_380_000.0);
        site_a.learn = true;
        let mut site_b = DmrSite::new(450_460_000.0);
        site_b.learn = true;
        let mut run_a = DmrRun::start(fs, -120_000.0, site_a).unwrap();
        let mut run_b = DmrRun::start(fs, -40_000.0, site_b).unwrap();
        let mut scanner = DmrWidebandScanner::new();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut events = Vec::new();
        let mut now_s = 0.0;
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            let observations = scanner.process(
                fs,
                &block[..n],
                450_500_000.0,
                &[-120_000.0, -40_000.0],
                now_s,
            );
            run_a.process(&block[..n], 450_500_000.0, &observations, &mut events);
            run_b.process(&block[..n], 450_500_000.0, &observations, &mut events);
            now_s += n as f64 / fs;
        }
        run_a.finish(450_500_000.0, &mut events);
        run_b.finish(450_500_000.0, &mut events);
        let report_a = run_a.report();
        let report_b = run_b.report();
        assert!(
            report_a
                .learned_table
                .iter()
                .any(|(ch, hz)| *ch == 1 && (*hz - 450_620_000.0).abs() < 5_000.0),
            "{:?}",
            report_a.learned_table
        );
        assert!(
            report_b
                .learned_table
                .iter()
                .any(|(ch, hz)| *ch == 2 && (*hz - 450_540_000.0).abs() < 5_000.0),
            "{:?}",
            report_b.learned_table
        );
        assert!(!report_a.learned_table.iter().any(|(ch, _)| *ch == 2));
        assert!(!report_b.learned_table.iter().any(|(ch, _)| *ch == 1));
    }
}
