//! `dmr` command: DMR burst syncs and slot types, from an IQ channel or discriminator audio,
//! and verification of the simulated DMR signals against the ground truth.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_core::wav::read_wav;
use heterodyne_decoders::dmr::{
    Call, Content, DmrAudioReceiver, DmrReceiver, Event, Lc, Polarity, Received, Station, Stats,
};
use heterodyne_sim::{
    DmrBurstTruth, DmrCallTruth, Modulation, Truth, dmr_signal_bursts, dmr_signal_calls,
    dmr_signal_short_lc,
};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

pub struct Options {
    /// Channel frequency in Hz; without it, the centre of the recording.
    pub channel_hz: Option<f64>,
    pub bandwidth_hz: f64,
    pub duration_s: Option<f64>,
    pub polarity: Polarity,
    /// Print every burst, even the voice ones without sync.
    pub sync: bool,
}

pub fn parse_polarity(text: &str) -> Result<Polarity> {
    match text.to_ascii_lowercase().as_str() {
        "auto" => Ok(Polarity::Auto),
        "diritta" | "normale" | "normal" => Ok(Polarity::Normal),
        "invertita" | "inverted" => Ok(Polarity::Inverted),
        _ => bail!("invalid polarity: {text} (auto, normal or inverted)"),
    }
}

/// Summary of the bursts received.
#[derive(Default)]
struct Summary {
    stations: BTreeMap<&'static str, u64>,
    /// (color code, type) → bursts.
    types: BTreeMap<(u8, &'static str), u64>,
    sync_errors: u64,
    bursts: u64,
    calls: u64,
    csbks: u64,
    short_lcs: u64,
}

impl Summary {
    fn add(&mut self, r: &Received) {
        let b = &r.burst;
        self.bursts += 1;
        self.sync_errors += u64::from(b.sync_errors);
        *self.stations.entry(b.station.label()).or_default() += 1;
        if let Some(st) = &b.slot_type {
            *self
                .types
                .entry((st.color_code, st.data_type.label()))
                .or_default() += 1;
        }
    }
}

impl Summary {
    fn add_event(&mut self, e: &Event) {
        match e {
            Event::Call(_) => self.calls += 1,
            Event::Csbk(_) => self.csbks += 1,
            Event::ShortLc { .. } => self.short_lcs += 1,
        }
    }
}

fn slot_label(slot: Option<u8>) -> String {
    slot.map_or("   ".into(), |s| format!("TS{}", s + 1))
}

fn lc_text(lc: &Lc) -> String {
    lc.describe()
}

fn print_event(e: &Event) {
    match e {
        Event::Call(c) => print_call(c),
        Event::Csbk(c) => println!(
            "{:9.4} s  {:<3}  {}  CSBK  CC {:>2}  {}",
            c.at_s,
            c.station.label(),
            slot_label(c.slot),
            c.color_code.map_or("?".into(), |cc| cc.to_string()),
            c.csbk.describe()
        ),
        Event::ShortLc { at_s, slc } => {
            println!("{at_s:9.4} s  BS         SLC   {}", slc.describe());
        }
    }
}

fn print_call(c: &Call) {
    let ids = c.lc.as_ref().map_or("ids not read".to_string(), lc_text);
    let source = c
        .lc_source
        .map_or(String::new(), |s| format!(" [LC {}]", s.label()));
    let mut notes = Vec::new();
    if c.header {
        notes.push("header");
    }
    if c.terminator {
        notes.push("terminator");
    }
    if c.pi {
        notes.push("PI");
    }
    println!(
        "{:9.4} s  {:<3}  {}  CALL  CC {:>2}  {ids}{source}  {} voice bursts  {:.2} s  {}  end: {}",
        c.start_s,
        c.station.label(),
        slot_label(c.slot),
        c.color_code.map_or("?".into(), |cc| cc.to_string()),
        c.voice_bursts,
        c.duration_s(),
        notes.join(" + "),
        c.end.label()
    );
}

fn print_burst(r: &Received, hz: bool) {
    let b = &r.burst;
    let kind = if b.voice { "voice" } else { "data" };
    let content = if b.voice {
        let index = b
            .voice_index
            .map_or("?".to_string(), |i| ((b'A' + i) as char).to_string());
        let emb = b.emb.map_or(String::new(), |e| {
            format!("  EMB CC {:>2} LCSS {}", e.color_code, e.lcss)
        });
        let lc = b
            .embedded_lc
            .as_ref()
            .map_or(String::new(), |l| format!("  embedded LC: {}", lc_text(l)));
        format!("{index}{emb}{lc}")
    } else {
        match &b.slot_type {
            Some(st) => {
                let fixed = match st.corrected {
                    0 => String::new(),
                    1 => "  [1 bit corrected]".into(),
                    n => format!("  [{n} bits corrected]"),
                };
                let detail = match &b.content {
                    Content::None => String::new(),
                    Content::Failed => "  bad content".into(),
                    Content::VoiceHeader(lc) | Content::Terminator(lc) => {
                        format!("  {}", lc_text(lc))
                    }
                    Content::Csbk(c) => format!("  {}", c.describe()),
                };
                format!(
                    "CC {:>2}  {:<4}{fixed}{detail}",
                    st.color_code,
                    st.data_type.label()
                )
            }
            None => "bad slot type".into(),
        }
    };
    let levels = if hz {
        format!("  dev {:>4.0} Hz  off {:>+5.0} Hz", b.deviation, b.offset)
    } else {
        String::new()
    };
    println!(
        "{:9.4} s  {:<3}  {}  {kind}  {}{levels}  {content}",
        r.at_s,
        b.station.label(),
        slot_label(b.slot),
        if b.synced {
            format!("sync {}", b.sync_errors)
        } else {
            "no sync".to_string()
        },
    );
}

fn print_summary(summary: &Summary, stats: Stats, polarity: Polarity, inverted: Option<bool>) {
    let chosen = match inverted {
        Some(true) => "inverted",
        Some(false) => "normal",
        None => "not decided (read as normal)",
    };
    let how = if polarity == Polarity::Auto {
        "chosen from the slot types"
    } else {
        "forced"
    };
    println!("Polarity   {chosen} ({how})");
    println!(
        "Level 2    calls {}, CSBK {}, Short LC {}; voice without sync: {} read from EMB, {} empty slots; LC and CSBK read {} (bad {}); embedded LCs {}",
        summary.calls,
        summary.csbks,
        summary.short_lcs,
        stats.voice_tracked,
        stats.voice_missed,
        stats.content_ok,
        stats.content_bad,
        stats.embedded_lc
    );
    println!(
        "Burst      {}: data {} (bad slot type {}, {} bits corrected), voice {}; out-of-level symbols in the syncs {}; recovered by re-reading {}",
        summary.bursts,
        stats.data,
        stats.bad_slot_type,
        stats.corrected,
        stats.voice,
        summary.sync_errors,
        stats.recovered
    );
    let stations: Vec<String> = summary
        .stations
        .iter()
        .map(|(s, n)| format!("{s} {n}"))
        .collect();
    if !stations.is_empty() {
        println!("Stations   {}", stations.join(", "));
    }
    let mut by_cc: BTreeMap<u8, Vec<(&str, u64)>> = BTreeMap::new();
    for ((cc, label), n) in &summary.types {
        by_cc.entry(*cc).or_default().push((label, *n));
    }
    for (cc, mut types) in by_cc {
        types.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(b.0)));
        let list: Vec<String> = types.iter().map(|(l, n)| format!("{l} {n}")).collect();
        println!("CC {cc:>2}      {}", list.join(", "));
    }
}

/// DMR from an IQ channel (SigMF recording, WAV IQ or receiver).
pub fn dmr(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let channel_hz = match options.channel_hz {
        Some(f) => f,
        None if info.live => bail!("a receiver needs --channel"),
        None => info.center_freq,
    };
    let mut rx = DmrReceiver::new(
        info.sample_rate,
        channel_hz - info.center_freq,
        options.bandwidth_hz,
        options.polarity,
    )?;
    println!(
        "Source     {}   centre {:.4} MHz   {:.1} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!(
        "Channel    {:.4} MHz   width {:.1} kHz   DMR 4FSK 4800 baud",
        channel_hz / 1e6,
        options.bandwidth_hz / 1e3
    );

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut got = Vec::new();
    let mut summary = Summary::default();
    let emit = |got: &mut Vec<Received>, summary: &mut Summary| {
        for r in got.drain(..) {
            if options.sync {
                print_burst(&r, true);
            }
            summary.add(&r);
        }
    };
    let events = |list: Vec<Event>, summary: &mut Summary| {
        for e in list {
            print_event(&e);
            summary.add_event(&e);
        }
    };
    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        rx.process(&block[..n], &mut got);
        emit(&mut got, &mut summary);
        events(rx.take_events(), &mut summary);
        samples += n as u64;
    }
    rx.finish(&mut got);
    emit(&mut got, &mut summary);
    events(rx.take_events(), &mut summary);

    println!(
        "Duration   {:.2} s of signal",
        samples as f64 / info.sample_rate
    );
    if source.dropped_samples() > 0 {
        println!(
            "Dropped    {} samples discarded while receiving",
            source.dropped_samples()
        );
    }
    print_summary(&summary, rx.stats(), options.polarity, rx.inverted());
    if summary.bursts == 0 {
        bail!("no DMR sync on {:.4} MHz", channel_hz / 1e6);
    }
    Ok(())
}

/// DMR from the audio of a discriminator in a 16-bit WAV.
pub fn dmr_audio(path: &Path, options: &Options) -> Result<()> {
    let (rate, audio) = read_wav(path).with_context(|| format!("reading {}", path.display()))?;
    let mut rx = DmrAudioReceiver::new(f64::from(rate), options.polarity)?;
    let wanted = options.duration_s.map_or(audio.len(), |s| {
        ((s * f64::from(rate)) as usize).min(audio.len())
    });
    println!(
        "Audio      {}   {} Hz   {:.2} s",
        path.display(),
        rate,
        audio.len() as f64 / f64::from(rate)
    );
    let mut got = Vec::new();
    let mut summary = Summary::default();
    for chunk in audio[..wanted].chunks(BLOCK) {
        rx.process(chunk, &mut got);
        for r in got.drain(..) {
            if options.sync {
                print_burst(&r, false);
            }
            summary.add(&r);
        }
        for e in rx.take_events() {
            print_event(&e);
            summary.add_event(&e);
        }
    }
    rx.finish(&mut got);
    for r in got.drain(..) {
        if options.sync {
            print_burst(&r, false);
        }
        summary.add(&r);
    }
    for e in rx.take_events() {
        print_event(&e);
        summary.add_event(&e);
    }
    print_summary(&summary, rx.stats(), options.polarity, rx.inverted());
    if summary.bursts == 0 {
        bail!("no DMR sync in {}", path.display());
    }
    Ok(())
}

/// Maximum delay allowed between the true end of the sync and the burst received (channel
/// filter and modem), in seconds: far less than the 30 ms between two bursts.
const MAX_DELAY_S: f64 = 0.003;

/// An expected burst matches a received one if the time, the station, the type and the
/// content (LC, CSBK, EMB, embedded LC) check out, and the polarity is normal. The first
/// burst of a terminal is not read in full (its first half arrives before the modem clock
/// has locked): its sync with the slot type is enough (`strict` false).
fn matches(want: &DmrBurstTruth, got: &Received, strict: bool) -> bool {
    let b = &got.burst;
    let station = match want.station.as_str() {
        "bs" => Station::Bs,
        "ms" => Station::Ms,
        "dm1" => Station::Dm1,
        _ => Station::Dm2,
    };
    let content_ok = match (&want.content, &b.content) {
        (None, _) => true,
        _ if !strict => true,
        (Some(bytes), Content::VoiceHeader(lc) | Content::Terminator(lc)) => {
            lc.to_bytes().as_slice() == bytes.as_slice()
        }
        (Some(bytes), Content::Csbk(c)) => c.to_bytes().as_slice() == bytes.as_slice(),
        (Some(_), _) => false,
    };
    let voice_ok = !want.voice
        || (b.voice_index == Some(want.voice_index)
            && (want.voice_index == 0 || b.emb.is_some_and(|e| e.color_code == want.color_code))
            && b.embedded_lc.map(|l| l.to_bytes()) == want.embedded_lc);
    (0.0..MAX_DELAY_S).contains(&(got.at_s - want.sync_end_s))
        && b.station == station
        && b.voice == want.voice
        && b.synced == want.synced()
        && !b.inverted
        && match (&b.slot_type, want.voice) {
            (_, true) => true,
            (Some(st), false) => {
                st.color_code == want.color_code && st.data_type.bits() == want.data_type
            }
            (None, false) => false,
        }
        && content_ok
        && voice_ok
}

/// An expected call matches a received one if slot, color code, ids, options, call type and
/// number of voice bursts check out, and it starts and ends within 0.1 s.
fn call_matches(want: &DmrCallTruth, got: &Call) -> bool {
    let Some(lc) = &got.lc else {
        return false;
    };
    got.color_code == Some(want.color_code)
        && lc.dst == want.dst
        && lc.src == want.src
        && lc.is_group() != want.private
        && lc.emergency() == want.emergency
        && lc.encrypted() == want.encrypted
        && got.header == want.header
        && got.terminator == want.terminator
        && got.voice_bursts == want.voice_bursts
        && (got.start_s - want.start_s).abs() < 0.1
        && (got.end_s - want.end_s).abs() < 0.1
}

/// Decodes the DMR signals of a simulated recording and compares bursts, calls and Short LCs
/// with those of the scenario. Returns how many signals do not check out.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        want: Vec<DmrBurstTruth>,
        want_calls: Vec<DmrCallTruth>,
        want_slc: Option<(u8, u32)>,
        rx: DmrReceiver,
        got: Vec<Received>,
        events: Vec<Event>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        if !matches!(sig.modulation, Modulation::Dmr { .. }) {
            continue;
        }
        jobs.push(Job {
            label: &t.label,
            want: dmr_signal_bursts(&sig.modulation, sig.start_s),
            want_calls: dmr_signal_calls(&sig.modulation, sig.start_s),
            want_slc: dmr_signal_short_lc(&sig.modulation),
            rx: DmrReceiver::new(
                fs,
                sig.offset_hz,
                heterodyne_decoders::dmr::DEFAULT_BANDWIDTH_HZ,
                Polarity::Auto,
            )?,
            got: Vec::new(),
            events: Vec::new(),
        });
    }
    if jobs.is_empty() {
        return Ok(0);
    }
    let mut block = vec![Cf32::default(); BLOCK];
    loop {
        let n = reader.read(&mut block)?;
        if n == 0 {
            break;
        }
        for job in &mut jobs {
            job.rx.process(&block[..n], &mut job.got);
            job.events.extend(job.rx.take_events());
        }
    }
    println!("{:<22} {:<7} DMR bursts, calls, Short LC", "signal", "mode");
    let mut failed = 0;
    for job in &mut jobs {
        job.rx.finish(&mut job.got);
        job.events.extend(job.rx.take_events());
        // The first burst of a terminal counts for half (see `matches`).
        let strict = |i: usize, w: &DmrBurstTruth| i > 0 || w.station == "bs";
        let missing = job
            .want
            .iter()
            .enumerate()
            .filter(|(i, w)| !job.got.iter().any(|g| matches(w, g, strict(*i, w))))
            .count();
        let extra = job
            .got
            .iter()
            .filter(|g| {
                !job.want
                    .iter()
                    .enumerate()
                    .any(|(i, w)| matches(w, g, strict(i, w)))
            })
            .count();
        let calls: Vec<&Call> = job
            .events
            .iter()
            .filter_map(|e| match e {
                Event::Call(c) => Some(c),
                _ => None,
            })
            .collect();
        let calls_missing = job
            .want_calls
            .iter()
            .filter(|w| !calls.iter().any(|c| call_matches(w, c)))
            .count();
        let calls_extra = calls
            .iter()
            .filter(|c| !job.want_calls.iter().any(|w| call_matches(w, c)))
            .count();
        // The unexpected CSBKs read are already "extra" among the bursts.
        let slc_ok = job.want_slc.is_none_or(|(slco, data)| {
            job.events.iter().any(
                |e| matches!(e, Event::ShortLc { slc, .. } if slc.slco == slco && slc.data == data),
            )
        });
        let ok = missing == 0 && extra == 0 && calls_missing == 0 && calls_extra == 0 && slc_ok;
        failed += usize::from(!ok);
        println!(
            "{:<22} {:<7} {} of {} right, calls {} of {}, SLC {}{}",
            job.label,
            "dmr",
            job.want.len() - missing,
            job.want.len(),
            job.want_calls.len() - calls_missing,
            job.want_calls.len(),
            match job.want_slc {
                None => "-",
                Some(_) if slc_ok => "ok",
                Some(_) => "NO",
            },
            if ok {
                "  ok".to_string()
            } else {
                format!(
                    "  WRONG ({missing} bursts missing, {extra} extra; calls {calls_missing} missing, {calls_extra} extra)"
                )
            }
        );
    }
    Ok(failed)
}
