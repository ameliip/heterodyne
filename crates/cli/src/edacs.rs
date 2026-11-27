//! `edacs` command and verification of the simulated EDACS control channels against the
//! ground truth.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_core::wav::WavWriter;
use heterodyne_decoders::edacs::{
    EdacsBaudRate, EdacsEvent, EdacsReceiver, EdacsService, ProVoiceFrame, ProVoiceReceiver,
    Received,
};
use heterodyne_dsp::{Mode, Vfo, VfoConfig};
use heterodyne_sim::{
    EdacsFrame, Modulation, Truth, edacs_signal_frames, edacs_signal_messages, provoice_infos,
};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};
use heterodyne_trunk::{EdacsAction, EdacsTracker, LcnTable};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

/// Polarity accepted by the command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Polarity {
    /// Both polarities.
    Auto,
    /// Only the normal polarity.
    Normal,
    /// Only the inverted polarity.
    Inverted,
}

impl Polarity {
    fn matches(self, inverted: bool) -> bool {
        match self {
            Polarity::Auto => true,
            Polarity::Normal => !inverted,
            Polarity::Inverted => inverted,
        }
    }
}

/// Parses `auto`, `normal`/`direct` or `inverted`; the legacy Italian spellings are accepted too.
pub fn parse_polarity(text: &str) -> Result<Polarity> {
    Ok(match text {
        "auto" => Polarity::Auto,
        "diritta" | "direct" | "normal" => Polarity::Normal,
        "invertita" | "inverted" => Polarity::Inverted,
        _ => bail!("invalid polarity: {text} (auto, normal or inverted)"),
    })
}

/// Parses an LCN table in the format `1=866.025,2=866.0375` (or with `:`).
pub fn parse_lcn_map(text: &str) -> Result<LcnTable> {
    let mut entries = Vec::new();
    for item in text.split(',') {
        let item = item.trim();
        if item.is_empty() {
            continue;
        }
        let (lcn, freq) = item
            .split_once('=')
            .or_else(|| item.split_once(':'))
            .with_context(|| format!("invalid LCN entry: {item} (expected LCN=FREQUENCY)"))?;
        let lcn: u8 = lcn
            .trim()
            .parse()
            .with_context(|| format!("invalid LCN: {}", lcn.trim()))?;
        let freq_hz = crate::rx::parse_freq(freq.trim())?;
        entries.push((lcn, freq_hz));
    }
    if entries.is_empty() {
        bail!("empty LCN table");
    }
    Ok(LcnTable::from_entries(entries)?)
}

pub struct Options {
    /// Channel frequency in Hz.
    pub channel_hz: f64,
    /// Symbol rate.
    pub baud_rate: EdacsBaudRate,
    /// Channel filter width in Hz.
    pub bandwidth_hz: f64,
    pub polarity: Polarity,
    pub duration_s: Option<f64>,
    /// Show the raw CCW words of every message too.
    pub raw: bool,
    /// LCN table of the site, required with `--follow`.
    pub lcn_table: Option<LcnTable>,
    /// Follow the calls on the traffic channels, with analog NFM voice and ProVoice.
    pub follow: bool,
    /// Directory where the decoded ProVoice voice is saved.
    pub wav_dir: Option<PathBuf>,
}

/// Followed traffic channel: NFM or ProVoice, with the accumulated audio energy.
struct Following {
    lcn: u8,
    talkgroup: Option<u16>,
    /// NFM demodulator for an analog call.
    vfo: Option<Vfo>,
    /// IMBE receiver for a ProVoice call.
    provoice: Option<ProVoiceReceiver>,
    freq_hz: f64,
    energy: f64,
    samples: u64,
    frames: u32,
    bad: u32,
    wav: Option<WavWriter>,
}

impl Following {
    fn new(
        lcn: u8,
        talkgroup: Option<u16>,
        freq_hz: f64,
        service: EdacsService,
        offset_hz: f64,
        sample_rate: f64,
        wav: Option<WavWriter>,
    ) -> Result<Self> {
        let (vfo, provoice) = match service {
            EdacsService::Analog => (
                Some(Vfo::new(
                    sample_rate,
                    VfoConfig::new(
                        offset_hz,
                        Mode::Nfm {
                            deviation_hz: 2_500.0,
                        },
                    ),
                )),
                None,
            ),
            EdacsService::ProVoice => (None, Some(ProVoiceReceiver::new(sample_rate, offset_hz)?)),
        };
        Ok(Following {
            lcn,
            talkgroup,
            vfo,
            provoice,
            freq_hz,
            energy: 0.0,
            samples: 0,
            frames: 0,
            bad: 0,
            wav,
        })
    }
}

fn print_received(r: &Received) {
    let words = r.frame.distinct();
    let mut notes = Vec::new();
    if r.frame.inverted {
        notes.push("inverted".to_string());
    }
    if r.frame.sync_errors > 0 {
        notes.push(format!("sync {} bad bits", r.frame.sync_errors));
    }
    let mut values = Vec::with_capacity(3);
    for (name, word) in ["A", "B", "C"].iter().zip(&words) {
        if word.ok {
            values.push(format!("{name}={:07X}", word.data));
            if word.errors > 0 {
                notes.push(format!("{name}: {} bits corrected", word.errors));
            }
        } else {
            values.push(format!("{name}=-------"));
            notes.push(format!("{name} unreadable"));
        }
    }
    let notes = if notes.is_empty() {
        String::new()
    } else {
        format!("  [{}]", notes.join(", "))
    };
    println!(
        "{:8.3} s  {} {} {}{notes}",
        r.at_s, values[0], values[1], values[2]
    );
}

fn print_event(event: &EdacsEvent, raw: bool) {
    let note = if event.inverted { "  [inverted]" } else { "" };
    if raw {
        let words: Vec<String> = event
            .words
            .iter()
            .map(|word| format!("{:07X}", word.raw))
            .collect();
        println!(
            "{:8.3} s  MSG  {}{note}  [{}]",
            event.at_s,
            event.message,
            words.join(" ")
        );
    } else {
        println!("{:8.3} s  MSG  {}{note}", event.at_s, event.message);
    }
}

/// Text badge of a followed channel.
fn badge_of(tracker: &EdacsTracker, lcn: u8) -> (&'static str, bool) {
    match tracker.get(lcn) {
        Some(call) => (call.badge(), call.playable()),
        None => ("NFM", true),
    }
}

fn report_audio(following: &mut Following) {
    if let Some(wav) = following.wav.take()
        && let Err(err) = wav.finish()
    {
        eprintln!("WAV not closed: {err}");
    }
    let rms = if following.samples == 0 {
        0.0
    } else {
        (following.energy / following.samples as f64).sqrt()
    };
    let talkgroup = following
        .talkgroup
        .map_or_else(|| "-".to_string(), |tg| tg.to_string());
    if following.provoice.is_some() {
        println!(
            "Audio      LCN {}  TG {talkgroup}  {:.4} MHz  ProVoice  {} frames ({} bad)  RMS {rms:.3}",
            following.lcn,
            following.freq_hz / 1e6,
            following.frames,
            following.bad
        );
    } else {
        println!(
            "Audio      LCN {}  TG {talkgroup}  {:.4} MHz  RMS {rms:.3}",
            following.lcn,
            following.freq_hz / 1e6
        );
    }
}

pub fn edacs(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let offset = options.channel_hz - info.center_freq;
    let mut rx = EdacsReceiver::with_baud_and_bandwidth(
        info.sample_rate,
        offset,
        options.baud_rate,
        options.bandwidth_hz,
    )?;

    println!(
        "Source     {}   centre {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!(
        "Channel    {:.4} MHz   width {:.1} kHz   EDACS {:.0} baud",
        options.channel_hz / 1e6,
        options.bandwidth_hz / 1e3,
        options.baud_rate.baud()
    );

    if options.follow && options.lcn_table.is_none() {
        bail!("tracking needs --lcn-map (LCN=FREQUENCY, for example 1=866.025,2=866.0375)");
    }
    if let Some(dir) = &options.wav_dir {
        std::fs::create_dir_all(dir)
            .with_context(|| format!("WAV directory not created: {}", dir.display()))?;
    }
    if let Some(table) = &options.lcn_table {
        println!("Table      {table}");
    }
    let mut tracker = options
        .follow
        .then(|| EdacsTracker::new(options.lcn_table.clone().unwrap_or_default(), 4));
    let mut following: BTreeMap<u8, Following> = BTreeMap::new();
    let mut seen: BTreeSet<u8> = BTreeSet::new();
    let mut actions = Vec::new();
    let mut followed = 0usize;
    let mut dropped = 0usize;
    let mut unmapped = 0usize;
    let mut unplayable = 0usize;
    let talkgroup_text = |tg: Option<u16>| tg.map_or_else(|| "-".to_string(), |tg| tg.to_string());

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut got = Vec::new();
    let mut events = Vec::new();
    let mut shown = 0usize;
    let mut inverted = 0usize;
    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        rx.process(&block[..n], &mut got, &mut events);
        for r in got.drain(..) {
            if r.frame.inverted {
                inverted += 1;
            }
            if options.polarity.matches(r.frame.inverted) {
                print_received(&r);
                shown += 1;
            }
        }
        for event in events.drain(..) {
            if !options.polarity.matches(event.inverted) {
                continue;
            }
            print_event(&event, options.raw);
            if let Some(tracker) = tracker.as_mut() {
                tracker.push(&event, &mut actions);
            }
        }
        samples += n as u64;
        let now_s = samples as f64 / info.sample_rate;
        if let Some(tracker) = tracker.as_mut() {
            tracker.advance(now_s, &mut actions);
            for action in actions.drain(..) {
                match action {
                    EdacsAction::Follow(follow) => {
                        if !seen.insert(follow.lcn) {
                            continue;
                        }
                        let (badge, playable) = badge_of(tracker, follow.lcn);
                        let label = tracker
                            .get(follow.lcn)
                            .and_then(|call| call.talkgroup.or(call.target))
                            .or(follow.talkgroup);
                        println!(
                            "{now_s:8.3} s  FOLLOW  LCN {}  {:.4} MHz  TG {}  {badge}",
                            follow.lcn,
                            follow.freq_hz / 1e6,
                            talkgroup_text(label)
                        );
                        followed += 1;
                        if !playable {
                            unplayable += 1;
                            continue;
                        }
                        let service = tracker
                            .get(follow.lcn)
                            .map_or(EdacsService::Analog, |call| call.service);
                        let wav = match options.wav_dir.as_deref() {
                            Some(dir) if service == EdacsService::ProVoice => {
                                let path =
                                    dir.join(format!("edacs_lcn{}_{followed}.wav", follow.lcn));
                                Some(WavWriter::create(&path, 8000).with_context(|| {
                                    format!("WAV not created: {}", path.display())
                                })?)
                            }
                            _ => None,
                        };
                        let channel = Following::new(
                            follow.lcn,
                            label,
                            follow.freq_hz,
                            service,
                            follow.freq_hz - info.center_freq,
                            info.sample_rate,
                            wav,
                        )?;
                        following.insert(follow.lcn, channel);
                    }
                    EdacsAction::Drop { lcn } => {
                        dropped += 1;
                        seen.remove(&lcn);
                        if let Some(mut channel) = following.remove(&lcn) {
                            report_audio(&mut channel);
                        }
                    }
                    EdacsAction::Unmapped { lcn } => {
                        unmapped += 1;
                        println!("{now_s:8.3} s  UNMAPPED  LCN {lcn} (no frequency in --lcn-map)");
                    }
                }
            }
        }
        if !following.is_empty() {
            let mut pcm = Vec::new();
            for channel in following.values_mut() {
                pcm.clear();
                if let Some(vfo) = &mut channel.vfo {
                    vfo.process(&block[..n], &mut pcm);
                } else if let Some(rx) = &mut channel.provoice {
                    let mut frames = Vec::new();
                    rx.process(&block[..n], &mut frames, &mut pcm);
                    channel.frames += frames.len() as u32;
                    channel.bad += frames.iter().filter(|frame| !frame.status.ok()).count() as u32;
                    if let Some(wav) = &mut channel.wav {
                        wav.write(&pcm)?;
                    }
                }
                channel.energy += pcm.iter().map(|s| s * s).sum::<f32>() as f64;
                channel.samples += pcm.len() as u64;
            }
        }
    }

    rx.finish();
    if let Some(tracker) = tracker.as_mut() {
        tracker.finish(&mut actions);
        for action in actions.drain(..) {
            if let EdacsAction::Drop { lcn } = action {
                dropped += 1;
                seen.remove(&lcn);
                if let Some(mut channel) = following.remove(&lcn) {
                    report_audio(&mut channel);
                }
            }
        }
    }
    for channel in following.values_mut() {
        report_audio(channel);
    }
    if options.follow {
        println!(
            "Tracking   {followed} followed, {dropped} released, {unmapped} unmapped, {unplayable} without audio"
        );
    }
    let end_s = samples as f64 / info.sample_rate;
    println!("Duration   {end_s:.2} s of signal");
    if source.dropped_samples() > 0 {
        println!(
            "Dropped    {} samples discarded while receiving",
            source.dropped_samples()
        );
    }
    let s = rx.stats();
    println!(
        "Frames     {} (inverted {}), words {} (good {}, corrected {}, unreadable {})",
        s.frames,
        inverted,
        s.words_ok + s.words_corrected + s.words_failed,
        s.words_ok,
        s.words_corrected,
        s.words_failed
    );
    let m = rx.messages();
    println!(
        "Messages   {} (one-word {}, two-word {}, unknown {}, incomplete {})",
        m.events, m.one_word, m.two_word, m.unknown, m.incomplete
    );
    if s.frames == 0 {
        bail!(
            "no EDACS frame on {:.4} MHz at {:.0} baud",
            options.channel_hz / 1e6,
            options.baud_rate.baud()
        );
    }
    if shown == 0 {
        bail!(
            "no EDACS frame with the requested polarity on {:.4} MHz",
            options.channel_hz / 1e6
        );
    }
    Ok(())
}

fn expected_words(frame: &EdacsFrame) -> [u32; 3] {
    [frame.a, frame.b, frame.c]
}

/// Decodes all the EDACS channels of a simulated recording and compares the frames with
/// those of the scenario, in transmission order. Returns how many signals do not check out.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        want: Vec<EdacsFrame>,
        want_messages: Vec<heterodyne_sim::EdacsMessage>,
        rx: EdacsReceiver,
        got: Vec<Received>,
        events: Vec<EdacsEvent>,
    }
    struct VoiceJob<'a> {
        label: &'a str,
        want: Vec<[u8; 88]>,
        rx: ProVoiceReceiver,
        got: Vec<ProVoiceFrame>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    let mut voices = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        match &sig.modulation {
            Modulation::Edacs { baud, .. } => {
                let baud_rate = EdacsBaudRate::from_baud(*baud as u32)
                    .with_context(|| format!("unsupported EDACS rate: {baud} baud"))?;
                jobs.push(Job {
                    label: &t.label,
                    want: edacs_signal_frames(&sig.modulation),
                    want_messages: edacs_signal_messages(&sig.modulation),
                    rx: EdacsReceiver::with_baud(fs, sig.offset_hz, baud_rate)?,
                    got: Vec::new(),
                    events: Vec::new(),
                });
            }
            Modulation::ProVoice { baud, .. } => {
                let baud_rate = EdacsBaudRate::from_baud(*baud as u32)
                    .with_context(|| format!("unsupported ProVoice rate: {baud} baud"))?;
                voices.push(VoiceJob {
                    label: &t.label,
                    want: provoice_infos(&sig.modulation),
                    rx: ProVoiceReceiver::with_baud(fs, sig.offset_hz, baud_rate)?,
                    got: Vec::new(),
                });
            }
            _ => {}
        }
    }
    if jobs.is_empty() && voices.is_empty() {
        return Ok(0);
    }
    let mut block = vec![Cf32::default(); BLOCK];
    let mut audio = Vec::new();
    loop {
        let n = reader.read(&mut block)?;
        if n == 0 {
            break;
        }
        for job in &mut jobs {
            job.rx.process(&block[..n], &mut job.got, &mut job.events);
        }
        for job in &mut voices {
            audio.clear();
            job.rx.process(&block[..n], &mut job.got, &mut audio);
        }
    }
    for job in &mut jobs {
        job.rx.finish();
    }
    for job in &mut voices {
        job.rx.finish();
    }

    if !jobs.is_empty() {
        println!(
            "{:<22} {:<7} EDACS frames   EDACS messages",
            "signal", "mode"
        );
    }
    let mut failed = 0;
    for job in &jobs {
        let mut wrong = Vec::new();
        for (i, want) in job.want.iter().enumerate() {
            let ok = job.got.get(i).is_some_and(|got| {
                let words = got.frame.distinct();
                let want = expected_words(want);
                words
                    .iter()
                    .zip(want)
                    .all(|(word, data)| word.ok && word.data == data)
            });
            if !ok {
                wrong.push(format!("#{}", i + 1));
            }
        }
        let extra = job.got.len().saturating_sub(job.want.len());

        let mut wrong_messages = Vec::new();
        if !job.want_messages.is_empty() {
            for (i, want) in job.want_messages.iter().enumerate() {
                let ok = job
                    .events
                    .get(i)
                    .is_some_and(|got| got.message.to_string() == want.to_string());
                if !ok {
                    wrong_messages.push(format!("#{}", i + 1));
                }
            }
        }
        let extra_messages = if job.want_messages.is_empty() {
            0
        } else {
            job.events.len().saturating_sub(job.want_messages.len())
        };

        let ok = wrong.is_empty() && extra == 0 && wrong_messages.is_empty() && extra_messages == 0;
        failed += usize::from(!ok);
        let right = job.want.len() - wrong.len();
        let mut verdict = if wrong.is_empty() && extra == 0 {
            "ok".to_string()
        } else {
            "WRONG".into()
        };
        if !wrong.is_empty() {
            verdict += &format!(" ({})", wrong.join(", "));
        }
        if extra > 0 {
            verdict += &format!(" ({extra} extra)");
        }
        let mut line = format!(
            "{:<22} {:<7} {right} of {} right  {verdict}",
            job.label,
            "edacs",
            job.want.len()
        );
        if !job.want_messages.is_empty() {
            let right_messages = job.want_messages.len() - wrong_messages.len();
            let mut message_verdict = if wrong_messages.is_empty() && extra_messages == 0 {
                "ok".to_string()
            } else {
                "WRONG".into()
            };
            if !wrong_messages.is_empty() {
                message_verdict += &format!(" ({})", wrong_messages.join(", "));
            }
            if extra_messages > 0 {
                message_verdict += &format!(" ({extra_messages} extra)");
            }
            line += &format!(
                "   messages {right_messages} of {} right  {message_verdict}",
                job.want_messages.len()
            );
        }
        println!("{line}");
    }
    for job in &voices {
        let got: Vec<_> = job
            .got
            .iter()
            .filter(|frame| frame.status.ok())
            .map(|frame| frame.info)
            .collect();
        let mut wrong = Vec::new();
        for (i, want) in job.want.iter().enumerate() {
            if got.get(i) != Some(want) {
                wrong.push(format!("#{}", i + 1));
            }
        }
        let extra = got.len().saturating_sub(job.want.len());
        let ok = wrong.is_empty() && extra == 0;
        failed += usize::from(!ok);
        let right = job.want.len() - wrong.len();
        let mut verdict = if ok { "ok".to_string() } else { "WRONG".into() };
        if !wrong.is_empty() {
            verdict += &format!(" ({})", wrong.join(", "));
        }
        if extra > 0 {
            verdict += &format!(" ({extra} extra)");
        }
        println!(
            "{:<22} {:<7} voices {right} of {} right  {verdict}",
            job.label,
            "provoice",
            job.want.len()
        );
    }
    Ok(failed)
}
