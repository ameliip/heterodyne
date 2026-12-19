//! DMR on a VFO of the engine: the receiver, the per-call voice buffer and the decode events.
//! The default build has no AMBE+2 vocoder: calls are reported with the explicit
//! signalling-only state and no PCM is invented. When a vocoder is installed (future opt-in
//! adapter) its 8 kHz PCM is resampled to the engine rate and buffered per call, like TETRA
//! and EDACS.

use std::collections::BTreeSet;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use heterodyne_core::Cf32;
use heterodyne_decoders::dmr::{
    DEFAULT_BANDWIDTH_HZ, DmrReceiver, Event as DmrEvent, Polarity, VOICE_RATE, VoiceState,
};
use heterodyne_dsp::AUDIO_RATE;
use heterodyne_dsp::resample::Resampler;
use heterodyne_trunk::{DmrAction, DmrCall, DmrChannelTable, DmrTracker};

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
/// and kept until played. With the default signalling-only build it stays empty.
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

/// DMR decoding in flight on the channel of a VFO.
pub struct DmrRun {
    rx: DmrReceiver,
    offset_hz: f64,
    sample_rate: f64,
    load: f32,
    calls: u64,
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
}

impl DmrRun {
    pub fn start(sample_rate: f64, offset_hz: f64) -> Result<DmrRun, String> {
        let rx = DmrReceiver::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ, Polarity::Auto)
            .map_err(|e| format!("DMR not started: {e}"))?;
        let table = DmrChannelTable::linear(1, 16, 450_000_000.0, 12_500.0).unwrap_or_default();
        Ok(DmrRun {
            rx,
            offset_hz,
            sample_rate,
            load: 0.0,
            calls: 0,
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
        })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// Replaces the channel table used to map grants to traffic frequencies.
    #[allow(dead_code)]
    pub fn set_table(&mut self, table: DmrChannelTable) {
        self.tracker.set_table(table);
        self.selected = None;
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
                if call.voice_state == VoiceState::Decoded {
                    self.voice.push_pcm(&call.pcm);
                }
                let view = DmrCallView::from_call(call);
                self.push_log(call.start_s, view.line());
                self.current = Some(view);
            }
            DmrEvent::Csbk(c) => {
                if self.tracker.push(c, actions) {
                    self.push_log(c.at_s, format!("CSBK {}", c.csbk.describe()));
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
            DmrEvent::ShortLc { .. } => {}
        }
        out.push(dmr_event(event, freq_hz, now));
    }

    pub fn process(&mut self, block: &[Cf32], center_freq: f64, out: &mut Vec<Event>) {
        let start = Instant::now();
        self.received.clear();
        self.rx.process(block, &mut self.received);
        self.received.clear();
        let block_s = block.len() as f64 / self.sample_rate.max(f64::EPSILON);
        self.drain(center_freq + self.offset_hz, out);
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
        self.tracker.advance(self.elapsed_s, &mut actions);
        self.apply_actions(&actions);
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
            tracked,
            selected,
            system_id: self.tracker.system_id(),
            site_id: self.tracker.site_id(),
            last_csbk: self.tracker.last_csbk().map(str::to_string),
            csbk_count: self.tracker.csbk_count(),
            table: self
                .table()
                .entries()
                .map(|(channel, hz)| (channel, Some(hz)))
                .collect(),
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
    match DmrRun::start(sample_rate, offset_hz) {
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

    #[test]
    fn dmr_trunk_preset_tracks_grants_and_applies_hold_lockout_priority() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("dmr-trunk").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut run = DmrRun::start(fs, -75_000.0).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut events = Vec::new();
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.process(&block[..n], 450_500_000.0, &mut events);
        }
        run.finish(450_500_000.0, &mut events);
        assert!(!events.is_empty());

        let report = run.report();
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
}
