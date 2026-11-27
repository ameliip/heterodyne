//! EDACS on a VFO of the engine: the control-channel receiver, the trunk tracker and one
//! traffic channel per followed call, NFM for analog grants and ProVoice for IMBE grants.
//! Encrypted calls are tracked and shown, but never get an audio channel.

use std::collections::{BTreeMap, BTreeSet};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use heterodyne_core::Cf32;
use heterodyne_decoders::edacs::{
    EdacsEvent, EdacsMessage, EdacsReceiver, EdacsService, ProVoiceReceiver,
};
use heterodyne_dsp::resample::Resampler;
use heterodyne_dsp::{AUDIO_RATE, Mode, Vfo, VfoConfig};
use heterodyne_trunk::{EdacsAction, EdacsTracker, LcnTable};

use crate::edacs::{EdacsReport, EdacsStatus, call_view, event as edacs_event, site_update};
use crate::events::Event;

/// Traffic-channel demodulator deviation.
const DEVIATION_HZ: f64 = 2_500.0;
/// Sample rate of the IMBE voice.
const VOICE_RATE: f64 = 8_000.0;
/// At most four traffic channels, as in the `cli`.
const MAX_CHANNELS: usize = 4;
/// Bound of the audio waiting in each traffic channel (about one second at 48 kHz).
const MAX_PENDING: usize = 48_000;

fn unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// A followed ProVoice channel: the IMBE receiver, the resampler to the engine rate and the
/// counters shown by the view.
struct ProVoiceChannel {
    rx: ProVoiceReceiver,
    resampler: Resampler,
    pcm8: Vec<f32>,
    resampled: Vec<f32>,
    frames: u32,
    bad: u32,
}

impl ProVoiceChannel {
    fn new(sample_rate: f64, offset_hz: f64) -> Result<Self, heterodyne_dsp::modem::ChannelError> {
        Ok(ProVoiceChannel {
            rx: ProVoiceReceiver::new(sample_rate, offset_hz)?,
            resampler: Resampler::new(VOICE_RATE, AUDIO_RATE),
            pcm8: Vec::new(),
            resampled: Vec::new(),
            frames: 0,
            bad: 0,
        })
    }

    fn process(&mut self, block: &[Cf32], pending: &mut Vec<f32>) {
        self.pcm8.clear();
        self.resampled.clear();
        let mut frames = Vec::new();
        self.rx.process(block, &mut frames, &mut self.pcm8);
        self.frames += frames.len() as u32;
        self.bad += frames.iter().filter(|frame| !frame.status.ok()).count() as u32;
        if self.pcm8.is_empty() {
            return;
        }
        self.resampler.process(&self.pcm8, &mut self.resampled);
        pending.extend_from_slice(&self.resampled);
    }
}

/// How a traffic channel is demodulated.
enum VoiceChannel {
    Nfm(Box<Vfo>),
    ProVoice(Box<ProVoiceChannel>),
}

/// A followed traffic channel and the audio not played yet.
struct Traffic {
    voice: VoiceChannel,
    service: EdacsService,
    freq_hz: f64,
    pending: Vec<f32>,
}

/// EDACS receiver, tracker and traffic channels for one listening VFO.
pub struct EdacsRun {
    rx: EdacsReceiver,
    tracker: EdacsTracker,
    channels: BTreeMap<u8, Traffic>,
    selected: Option<u8>,
    hold: BTreeSet<u8>,
    lockout: BTreeSet<u8>,
    system_id: Option<u16>,
    site_id: Option<u8>,
    control_lcn: Option<u8>,
    adjacent: Vec<(u16, u8, u8)>,
    offset_hz: f64,
    sample_rate: f64,
    elapsed_s: f64,
    load: f32,
    closed: bool,
    events: u64,
    /// Set when a traffic channel starts for a new call; the engine reads it to trigger an IQ
    /// capture of the call.
    followed: bool,
}

impl EdacsRun {
    /// Starts the receiver on `offset_hz` with the site table.
    pub fn start(sample_rate: f64, offset_hz: f64, table: LcnTable) -> Result<EdacsRun, String> {
        let rx = EdacsReceiver::new(sample_rate, offset_hz)
            .map_err(|error| format!("EDACS not started: {error}"))?;
        Ok(EdacsRun {
            rx,
            tracker: EdacsTracker::new(table, MAX_CHANNELS),
            channels: BTreeMap::new(),
            selected: None,
            hold: BTreeSet::new(),
            lockout: BTreeSet::new(),
            system_id: None,
            site_id: None,
            control_lcn: None,
            adjacent: Vec::new(),
            offset_hz,
            sample_rate,
            elapsed_s: 0.0,
            load: 0.0,
            closed: false,
            followed: false,
            events: 0,
        })
    }

    /// The tuned control-channel offset.
    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// Chooses the LCN whose voice to play; `None` returns to the automatic choice.
    pub fn select(&mut self, lcn: Option<u16>) {
        self.selected = lcn.and_then(|lcn| u8::try_from(lcn).ok());
    }

    /// Applies the hold, lockout and priority controls of the Trunking view. The call id of
    /// the command is the LCN.
    pub fn apply(
        &mut self,
        call: u16,
        hold: Option<bool>,
        lockout: Option<bool>,
        priority: Option<u8>,
    ) {
        let Ok(lcn) = u8::try_from(call) else {
            return;
        };
        if let Some(hold) = hold {
            if hold {
                self.lockout.remove(&lcn);
                self.hold.insert(lcn);
            } else {
                self.hold.remove(&lcn);
            }
        }
        if let Some(lockout) = lockout {
            if lockout {
                self.hold.remove(&lcn);
                self.lockout.insert(lcn);
            } else {
                self.lockout.remove(&lcn);
            }
        }
        if let Some(priority) = priority {
            let key = self
                .tracker
                .get(lcn)
                .and_then(|call| call.talkgroup.or(call.target))
                .unwrap_or(call);
            self.tracker.set_priority(key, priority);
        }
    }

    /// Replaces the site table; the traffic channels are re-tuned on the next block.
    pub fn set_table(&mut self, table: LcnTable) {
        self.tracker.set_table(table);
        self.channels.clear();
    }

    /// The control-channel state, for the VFO status of the UI.
    pub fn status(&self) -> EdacsStatus {
        EdacsStatus {
            sync: self.rx.stats().frames > 0,
            frames: self.rx.stats().frames as u64,
            messages: self.events,
            system_id: self.system_id,
            site_id: self.site_id,
            control_lcn: self.control_lcn,
            load: self.load,
        }
    }

    /// The trunk state: site, LCN table and active calls.
    pub fn report(&self) -> EdacsReport {
        let selected = self.effective();
        let calls = self
            .tracker
            .calls()
            .map(|(lcn, call)| {
                call_view(
                    call,
                    Some(lcn) == selected,
                    self.hold.contains(&lcn),
                    self.lockout.contains(&lcn),
                )
            })
            .collect();
        EdacsReport {
            calls,
            selected,
            system_id: self.system_id,
            site_id: self.site_id,
            control_lcn: self.control_lcn,
            table: (1..=15)
                .map(|lcn| (lcn, self.tracker.table().get(lcn)))
                .collect(),
            adjacent: self.adjacent.clone(),
        }
    }

    /// Decodes a block, follows the grants and appends the panel events.
    pub fn process(&mut self, block: &[Cf32], center_freq: f64, out: &mut Vec<Event>) {
        let start = Instant::now();
        let mut frames = Vec::new();
        let mut events = Vec::new();
        self.rx.process(block, &mut frames, &mut events);
        let mut actions = Vec::new();
        for event in events {
            self.handle_event(&event, center_freq, out, &mut actions);
        }
        self.tracker.advance(self.elapsed_s, &mut actions);
        self.apply_actions(&actions, center_freq);
        self.process_audio(block);
        let block_s = block.len() as f64 / self.sample_rate;
        let used = start.elapsed().as_secs_f64() / block_s.max(f64::EPSILON);
        self.load = 0.9 * self.load + 0.1 * used as f32;
        self.elapsed_s += block_s;
    }

    /// Flushes the receiver at the end of the stream.
    pub fn finish(&mut self, center_freq: f64, _out: &mut Vec<Event>) {
        if self.closed {
            return;
        }
        self.closed = true;
        self.rx.finish();
        let mut actions = Vec::new();
        self.tracker.finish(&mut actions);
        self.apply_actions(&actions, center_freq);
    }

    /// Replaces `out` (the VFO audio of this block) with the audio of the call being played,
    /// as TETRA does: silence when no call is played or its audio has not arrived yet.
    pub fn audio(&mut self, out: &mut [f32]) {
        let channel = self.effective().and_then(|lcn| self.channels.get_mut(&lcn));
        let Some(channel) = channel else {
            out.fill(0.0);
            return;
        };
        let n = out.len().min(channel.pending.len());
        out[..n].copy_from_slice(&channel.pending[..n]);
        out[n..].fill(0.0);
        channel.pending.drain(..n);
    }

    /// True once, right after a traffic channel started for a new call, as in TETRA.
    pub fn take_followed(&mut self) -> bool {
        std::mem::take(&mut self.followed)
    }

    fn handle_event(
        &mut self,
        event: &EdacsEvent,
        center_freq: f64,
        out: &mut Vec<Event>,
        actions: &mut Vec<EdacsAction>,
    ) {
        if let Some((system_id, site_id, control_lcn)) = site_update(&event.message) {
            self.system_id = system_id;
            self.site_id = site_id;
            self.control_lcn = control_lcn;
        }
        if let EdacsMessage::AdjacentSite {
            site_id,
            control_lcn,
            status,
        } = &event.message
        {
            let site = (*site_id, *control_lcn, *status);
            if !self.adjacent.contains(&site) {
                self.adjacent.push(site);
                self.adjacent.sort_unstable();
            }
        }
        self.tracker.push(event, actions);
        self.events += 1;
        out.push(edacs_event(event, center_freq + self.offset_hz, unix_s()));
    }

    fn apply_actions(&mut self, actions: &[EdacsAction], center_freq: f64) {
        for action in actions {
            match action {
                EdacsAction::Follow(_) => {}
                EdacsAction::Drop { lcn } => {
                    self.channels.remove(lcn);
                }
                EdacsAction::Unmapped { .. } => {}
            }
        }
        self.sync_channels(center_freq);
        // A selected LCN that is no longer followed falls back to the automatic choice.
        if self
            .selected
            .is_some_and(|lcn| !self.channels.contains_key(&lcn))
        {
            self.selected = None;
        }
    }

    /// Creates or re-tunes the NFM or ProVoice channel of every call that can be played.
    fn sync_channels(&mut self, center_freq: f64) {
        let wanted: Vec<(u8, f64, EdacsService)> = self
            .tracker
            .calls()
            .filter(|(_, call)| call.playable())
            .filter_map(|(lcn, call)| call.freq_hz.map(|freq| (lcn, freq, call.service)))
            .collect();
        self.channels
            .retain(|lcn, _| wanted.iter().any(|(wanted, _, _)| wanted == lcn));
        for (lcn, freq_hz, service) in wanted {
            let same = self.channels.get(&lcn).is_some_and(|channel| {
                channel.service == service && (channel.freq_hz - freq_hz).abs() < 1.0
            });
            if same {
                continue;
            }
            let offset_hz = freq_hz - center_freq;
            let voice = match service {
                EdacsService::Analog => VoiceChannel::Nfm(Box::new(Vfo::new(
                    self.sample_rate,
                    VfoConfig::new(
                        offset_hz,
                        Mode::Nfm {
                            deviation_hz: DEVIATION_HZ,
                        },
                    ),
                ))),
                EdacsService::ProVoice => match ProVoiceChannel::new(self.sample_rate, offset_hz) {
                    Ok(channel) => VoiceChannel::ProVoice(Box::new(channel)),
                    Err(_) => continue,
                },
            };
            self.followed = true;
            self.channels.insert(
                lcn,
                Traffic {
                    voice,
                    service,
                    freq_hz,
                    pending: Vec::new(),
                },
            );
        }
    }

    fn process_audio(&mut self, block: &[Cf32]) {
        let mut audio = Vec::new();
        for channel in self.channels.values_mut() {
            match &mut channel.voice {
                VoiceChannel::Nfm(vfo) => {
                    audio.clear();
                    vfo.process(block, &mut audio);
                    channel.pending.extend_from_slice(&audio);
                }
                VoiceChannel::ProVoice(voice) => voice.process(block, &mut channel.pending),
            }
            if channel.pending.len() > MAX_PENDING {
                let excess = channel.pending.len() - MAX_PENDING;
                channel.pending.drain(..excess);
            }
        }
    }

    /// The call actually played: the explicit selection, otherwise a held call, otherwise
    /// the playable call with the highest priority that is not locked out.
    fn effective(&self) -> Option<u8> {
        let playable = |lcn: &u8| {
            self.channels.contains_key(lcn)
                && self.tracker.get(*lcn).is_some_and(|call| call.playable())
        };
        if let Some(lcn) = self.selected.filter(|lcn| playable(lcn)) {
            return Some(lcn);
        }
        if let Some(lcn) = self.hold.iter().find(|lcn| playable(lcn)) {
            return Some(*lcn);
        }
        self.tracker
            .calls()
            .filter(|(lcn, _)| playable(lcn) && !self.lockout.contains(lcn))
            .max_by_key(|(lcn, call)| (call.priority, std::cmp::Reverse(*lcn)))
            .map(|(lcn, _)| lcn)
    }
}

/// Starts, keeps or closes the EDACS run of a listening VFO, as the engine does for TETRA.
#[allow(clippy::too_many_arguments)]
pub fn sync_edacs(
    run: &mut Option<EdacsRun>,
    wanted: bool,
    restart: bool,
    sample_rate: f64,
    offset_hz: f64,
    center_freq: f64,
    table: &LcnTable,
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
    match run {
        Some(run) => {
            run.set_table(table.clone());
            None
        }
        None => match EdacsRun::start(sample_rate, offset_hz, table.clone()) {
            Ok(new) => {
                *run = Some(new);
                None
            }
            Err(error) => Some(error),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    const CENTER_FREQ: f64 = 866_000_000.0;
    const CONTROL_OFFSET_HZ: f64 = -75_000.0;
    /// One engine block of audio, and a value the decoded audio never takes.
    const BLOCK: usize = 1_200;
    const SENTINEL: f32 = 7.0;

    fn rms(audio: &[f32]) -> f32 {
        (audio.iter().map(|s| s * s).sum::<f32>() / audio.len() as f32).sqrt()
    }

    fn table() -> LcnTable {
        LcnTable::from_entries([
            (1, 866_025_000.0),
            (2, 866_037_500.0),
            (3, 866_050_000.0),
            (4, 866_062_500.0),
        ])
        .unwrap()
    }

    /// Decodes the whole `edacs-trunk` preset once, in blocks of 1/40 s.
    fn run_with(table: LcnTable) -> EdacsRun {
        run_counting(table).0
    }

    /// Like [`run_with`], also counting the blocks after which `take_followed` was true.
    fn run_counting(table: LcnTable) -> (EdacsRun, usize) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("edacs-trunk").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut run = EdacsRun::start(fs, CONTROL_OFFSET_HZ, table).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut events = Vec::new();
        let mut followed = 0;
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.process(&block[..n], CENTER_FREQ, &mut events);
            followed += usize::from(run.take_followed());
        }
        assert!(!events.is_empty());
        (run, followed)
    }

    fn run() -> EdacsRun {
        run_with(table())
    }

    #[test]
    fn the_control_channel_reports_the_site_and_four_calls() {
        let run = run();
        let report = run.report();
        assert_eq!(report.system_id, Some(0x0102));
        assert_eq!(report.site_id, Some(3));
        assert_eq!(report.control_lcn, Some(1));
        assert_eq!(report.calls.len(), 4);
        assert!(
            report
                .table
                .iter()
                .any(|(lcn, hz)| *lcn == 2 && hz.is_some())
        );
        assert_eq!(report.header(), "EDACS calls   4 followed");
    }

    #[test]
    fn analog_and_provoice_calls_get_audio() {
        let mut run = run();
        let report = run.report();
        let analog: Vec<u8> = report
            .calls
            .iter()
            .filter(|call| call.badge() == "NFM")
            .map(|call| call.lcn)
            .collect();
        assert_eq!(analog, vec![1, 2, 4]);
        assert!(report.calls.iter().any(|call| call.badge() == "PROVOICE"));
        // The call audio replaces the VFO audio: same length, nothing of the old content left.
        let mut audio = vec![SENTINEL; BLOCK];
        run.audio(&mut audio);
        assert_eq!(audio.len(), BLOCK);
        assert!(audio.iter().all(|s| *s != SENTINEL));
        assert!(rms(&audio) > 0.0);
        // ProVoice has its own IMBE channel and reaches the audio engine too.
        run.select(Some(3));
        let mut audio = vec![SENTINEL; BLOCK];
        run.audio(&mut audio);
        assert_eq!(audio.len(), BLOCK);
        assert!(audio.iter().all(|s| *s != SENTINEL));
        let rms = rms(&audio);
        assert!(rms > 0.05, "rms {rms}");
    }

    #[test]
    fn take_followed_is_true_once_per_followed_call() {
        let (mut run, followed) = run_counting(table());
        // Four playable calls in the preset, each starting its own traffic channel once; the
        // calls on LCN 3 and 4 start in the same block, so three blocks raise the flag.
        assert_eq!(followed, 3);
        assert!(!run.take_followed());
    }

    #[test]
    fn hold_prefers_a_channel_and_lockout_skips_it() {
        let mut run = run();
        run.apply(2, Some(true), None, None);
        assert_eq!(run.report().selected, Some(2));
        run.apply(2, Some(false), Some(true), None);
        let selected = run.report().selected;
        assert_ne!(selected, Some(2));
        run.apply(4, None, None, Some(9));
        assert_eq!(run.report().selected, Some(4));
    }

    #[test]
    fn an_empty_table_still_tracks_but_has_no_audio() {
        let mut run = run_with(LcnTable::default());
        let report = run.report();
        assert_eq!(report.calls.len(), 4);
        assert!(report.calls.iter().all(|call| call.freq_hz.is_none()));
        // No playable call: the control channel audio becomes silence.
        let mut audio = vec![SENTINEL; BLOCK];
        run.audio(&mut audio);
        assert_eq!(audio.len(), BLOCK);
        assert!(audio.iter().all(|s| *s == 0.0));
    }
}
