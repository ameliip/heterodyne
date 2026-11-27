//! `flex` command and check of the simulated FLEX signals against the ground truth.

use std::path::Path;

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_decoders::flex::{Content, FlexReceiver, Received};
use heterodyne_sim::{FlexMessage, Modulation, Truth, flex_mode, flex_signal_frames};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

pub struct Options {
    /// Channel frequency in Hz.
    pub channel_hz: f64,
    /// Channel filter width in Hz.
    pub bandwidth_hz: f64,
    pub duration_s: Option<f64>,
}

/// Kind and text of a page, as they are printed.
fn describe(content: &Content) -> (String, String) {
    match content {
        Content::Tone => ("TONE".into(), String::new()),
        Content::Short(t) => ("SHORT".into(), t.clone()),
        Content::Numeric(t) => ("NUM ".into(), t.clone()),
        Content::Alpha { text, fragment, .. } => (
            format!("ALF{}", fragment.letter()),
            text.replace('\n', "\\n").replace('\r', "\\r"),
        ),
        Content::Instruction { kind, frame, group } => (
            "INSTR".into(),
            format!("type {kind}, group {group} in frame {frame}"),
        ),
        Content::Raw { vector_type, words } => (
            format!("V{vector_type}  "),
            words
                .iter()
                .map(|w| format!("{w:06X}"))
                .collect::<Vec<_>>()
                .join(" "),
        ),
    }
}

fn print_received(r: &Received) {
    let m = &r.message;
    let p = &m.page;
    let (kind, text) = describe(&p.content);
    let mut notes = Vec::new();
    if p.long_address {
        notes.push("long capcode".to_string());
    }
    if p.is_group() {
        notes.push(format!(
            "group {}",
            p.capcode - heterodyne_decoders::flex::GROUP_CAPCODE_MIN
        ));
    }
    if p.corrected_bits > 0 {
        notes.push(format!("{} bits corrected", p.corrected_bits));
    }
    if p.checked == Some(false) {
        notes.push("message check failed".to_string());
    }
    let notes = if notes.is_empty() {
        String::new()
    } else {
        format!("  [{}]", notes.join(", "))
    };
    println!(
        "{:8.3} s  {:<6}  {:02}.{:03}{}  CAP {:>10}  {kind}  {text}{notes}",
        r.at_s,
        m.mode.label(),
        m.cycle,
        m.frame,
        m.phase,
        p.capcode
    );
}

pub fn flex(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let offset = options.channel_hz - info.center_freq;
    let mut rx = FlexReceiver::new(info.sample_rate, offset, options.bandwidth_hz)?;

    println!(
        "Source     {}   center {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!(
        "Channel    {:.4} MHz   width {:.1} kHz   FLEX 1600/2, 3200/2, 3200/4, 6400/4",
        options.channel_hz / 1e6,
        options.bandwidth_hz / 1e3
    );

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut got = Vec::new();
    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        rx.process(&block[..n], &mut got);
        for r in got.drain(..) {
            print_received(&r);
        }
        samples += n as u64;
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
        "Frames     {} (FIW unreadable {}), words {} (corrected {}, unreadable {}), pages {} (discarded {})",
        s.frames, s.bad_fiw, s.words, s.corrected, s.bad, s.pages, s.bad_pages
    );
    if s.frames == 0 {
        bail!("no FLEX frame on {:.4} MHz", options.channel_hz / 1e6);
    }
    Ok(())
}

/// Expected content of a simulated message.
fn expected(m: &FlexMessage) -> Content {
    if let Some(a) = &m.alpha {
        Content::Alpha {
            text: a.clone(),
            fragment: heterodyne_decoders::flex::Fragment::Complete,
            number: 0,
        }
    } else if let Some(n) = &m.numeric {
        Content::Numeric(n.trim_end().to_string())
    } else if let Some(s) = &m.short {
        Content::Short(s.trim_end().to_string())
    } else {
        Content::Tone
    }
}

/// Decodes all the FLEX signals of a simulated recording and compares the pages with
/// the scenario messages (same capcode, phase, frame and content, in the order of
/// transmission). Returns how many signals do not match.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        /// Expected messages with cycle and frame, in the order they come out of the decoder.
        want: Vec<(u8, u8, FlexMessage)>,
        rx: FlexReceiver,
        got: Vec<Received>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        let (Modulation::Flex { .. }, Some(mode)) = (&sig.modulation, flex_mode(&sig.modulation))
        else {
            continue;
        };
        let mut want = Vec::new();
        for frame in flex_signal_frames(&sig.modulation) {
            for phase in mode.phases() {
                want.extend(
                    frame
                        .messages
                        .iter()
                        .filter(|m| m.phase == *phase)
                        .map(|m| (frame.cycle, frame.frame, m.clone())),
                );
            }
        }
        jobs.push(Job {
            label: &t.label,
            want,
            rx: FlexReceiver::new(fs, sig.offset_hz, (1.3 * t.occupied_bw_hz).max(16_000.0))?,
            got: Vec::new(),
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
        }
    }

    println!("{:<22} {:<7} FLEX messages", "signal", "mode");
    let mut failed = 0;
    for job in &jobs {
        let mut wrong = Vec::new();
        for (i, (cycle, frame, want)) in job.want.iter().enumerate() {
            let ok = job.got.get(i).is_some_and(|got| {
                let m = &got.message;
                m.page.capcode == want.capcode
                    && m.phase == want.phase
                    && (m.cycle, m.frame) == (*cycle, *frame)
                    && m.page.content == expected(want)
                    && m.page.checked != Some(false)
            });
            if !ok {
                wrong.push(format!("#{} CAP {}", i + 1, want.capcode));
            }
        }
        let extra = job.got.len().saturating_sub(job.want.len());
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
            "{:<22} {:<7} {right} of {} correct  {verdict}",
            job.label,
            "flex",
            job.want.len()
        );
    }
    Ok(failed)
}
