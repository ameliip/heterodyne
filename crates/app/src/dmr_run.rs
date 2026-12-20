//! DMR on a VFO of the engine: the receiver, the per-call voice buffer and the decode events.
//! The native pure-Rust AMBE+2 vocoder synthesizes 8 kHz PCM, resampled to the engine rate and
//! buffered per call, like TETRA and EDACS.

use std::collections::BTreeSet;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use heterodyne_core::Cf32;
use heterodyne_decoders::dmr::{
    AmbeNativeVocoder, DEFAULT_BANDWIDTH_HZ, DmrReceiver, Event as DmrEvent, Polarity, VOICE_RATE,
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

    fn clear(&mut self) {
        self.pcm8.clear();
        self.resampled.clear();
        self.pending.clear();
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
    voice: VoiceBuffer,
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
    /// Receiver tuned to the effective traffic frequency, when a call is followed.
    traffic: Option<DmrTraffic>,
}

impl DmrRun {
    pub fn start(sample_rate: f64, offset_hz: f64, site: DmrSite) -> Result<DmrRun, String> {
        let mut rx = DmrReceiver::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ, Polarity::Auto)
            .map_err(|e| format!("DMR not started: {e}"))?;
        rx.set_vocoder(Some(Box::new(AmbeNativeVocoder::new())));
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
            voice: VoiceBuffer::new(),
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
            traffic: None,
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
        if let Some(id) = self.selected.filter(|id| playable(id)) {
            return Some(id);
        }
        if let Some(id) = self.hold.iter().find(|id| playable(id)) {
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
            }
            DmrEvent::ShortLc { slc, .. } => {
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
        let pcm = self.rx.take_pcm();
        if !pcm.is_empty() {
            self.voice.push_pcm(&pcm);
        }
        self.tracker.advance(self.elapsed_s, &mut actions);
        self.apply_actions(&actions);
    }

    fn sync_traffic(&mut self, block: &[Cf32], center_freq: f64, out: &mut Vec<Event>) {
        let wanted = self.effective().and_then(|id| {
            self.tracker
                .calls()
                .find(|call| call_id(call) == id && call.playable())
                .and_then(|call| call.freq_hz.map(|hz| (call.channel, call.timeslot, hz)))
        });
        let current = self.traffic.as_ref().map(DmrTraffic::freq_hz);
        let changed = match (wanted, current) {
            (Some((_, _, hz)), Some(cur)) => (hz - cur).abs() > 100.0,
            (Some(_), None) => true,
            (None, Some(_)) => true,
            (None, None) => false,
        };
        let now = unix_s();
        if changed {
            if let Some(mut old) = self.traffic.take() {
                let mut events = Vec::new();
                old.finish(&mut events);
                self.handle_traffic_events(events, old.freq_hz(), now, out);
                self.followed_freq_hz = None;
            }
            self.voice.clear();
            if let Some((channel, timeslot, freq_hz)) = wanted {
                match DmrTraffic::new(self.sample_rate, center_freq, freq_hz) {
                    Ok(traffic) => {
                        self.push_log(
                            self.elapsed_s,
                            format!(
                                "Traffic CH {channel} TS{timeslot} = {:.4} MHz",
                                freq_hz / 1e6
                            ),
                        );
                        self.traffic = Some(traffic);
                        self.followed_freq_hz = Some(freq_hz);
                    }
                    Err(error) => self.push_log(self.elapsed_s, error),
                }
            }
        }
        if let Some(traffic) = self.traffic.as_mut() {
            let mut events = Vec::new();
            traffic.process(block, &mut events);
            let pcm = traffic.take_pcm();
            if !pcm.is_empty() {
                self.voice.push_pcm(&pcm);
            }
            let freq = traffic.freq_hz();
            self.handle_traffic_events(events, freq, now, out);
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
        if let Some(mut traffic) = self.traffic.take() {
            let mut events = Vec::new();
            traffic.finish(&mut events);
            let pcm = traffic.take_pcm();
            if !pcm.is_empty() {
                self.voice.push_pcm(&pcm);
            }
            let freq = traffic.freq_hz();
            self.handle_traffic_events(events, freq, unix_s(), out);
        }
    }

    /// Replaces the VFO audio with the decoded DMR voice when available; otherwise silence.
    pub fn audio(&mut self, out: &mut [f32]) {
        self.voice.audio(out);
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
