//! `pocsag` command and check of the simulated POCSAG signals against the ground truth.

use std::path::Path;

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_decoders::pocsag::{Content, ContentMode, Message, PocsagDecoder, Stats};
use heterodyne_dsp::modem::Channel;
use heterodyne_sim::{Modulation, PocsagMessage, Truth};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

pub struct Options {
    /// Channel frequency in Hz.
    pub channel_hz: f64,
    /// Rates to try in parallel, each with its own receiver.
    pub bauds: Vec<f64>,
    /// Channel filter width in Hz.
    pub bandwidth_hz: f64,
    pub mode: ContentMode,
    pub duration_s: Option<f64>,
}

/// Parses `auto`, `numeric` or `alpha`.
pub fn parse_mode(text: &str) -> Result<ContentMode> {
    Ok(match text {
        "auto" => ContentMode::Auto,
        "numeric" | "num" => ContentMode::Numeric,
        "alpha" => ContentMode::Alpha,
        _ => bail!("invalid mode: {text} (auto, numeric or alpha)"),
    })
}

/// One receiver per rate: FSK channel and decoder.
struct Lane {
    baud: f64,
    channel: Channel,
    decoder: PocsagDecoder,
}

fn print_message(at_s: f64, baud: f64, m: &Message, mode: ContentMode) {
    let (kind, text) = match m.content(mode) {
        Content::Tone => ("TONE", String::new()),
        Content::Numeric(t) => ("NUM ", t),
        Content::Alpha(t) => ("ALPHA", t),
    };
    let mut notes = Vec::new();
    if m.corrected_bits > 0 {
        notes.push(format!("{} bits corrected", m.corrected_bits));
    }
    if m.bad_codewords > 0 {
        notes.push(format!("{} unreadable words", m.bad_codewords));
    }
    let notes = if notes.is_empty() {
        String::new()
    } else {
        format!("  [{}]", notes.join(", "))
    };
    println!(
        "{at_s:8.3} s  {baud:>4}  RIC {:>7}  F{}  {kind}  {text}{notes}",
        m.address, m.function
    );
}

pub fn pocsag(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    if options.bauds.is_empty() {
        bail!("at least one rate is needed");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let offset = options.channel_hz - info.center_freq;
    let mut lanes = options
        .bauds
        .iter()
        .map(|&baud| {
            Ok(Lane {
                baud,
                channel: Channel::new(info.sample_rate, offset, options.bandwidth_hz, baud)?,
                decoder: PocsagDecoder::new(),
            })
        })
        .collect::<Result<Vec<_>>>()?;

    println!(
        "Source     {}   center {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    let bauds: Vec<String> = options.bauds.iter().map(|b| b.to_string()).collect();
    println!(
        "Channel    {:.4} MHz   width {:.1} kHz   {} baud",
        options.channel_hz / 1e6,
        options.bandwidth_hz / 1e3,
        bauds.join(", ")
    );

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut done = Vec::new();

    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        let block_start = samples as f64 / info.sample_rate;
        for lane in &mut lanes {
            let symbol_s = 1.0 / lane.baud;
            let mut in_block = 0u32;
            let (decoder, baud) = (&mut lane.decoder, lane.baud);
            lane.channel.process(&block[..n], |soft, _| {
                decoder.push(soft > 0.0, &mut done);
                for m in done.drain(..) {
                    let at = block_start + f64::from(in_block) * symbol_s;
                    print_message(at, baud, &m, options.mode);
                }
                in_block += 1;
            });
        }
        samples += n as u64;
    }
    let end_s = samples as f64 / info.sample_rate;
    for lane in &mut lanes {
        lane.decoder.finish(&mut done);
        for m in done.drain(..) {
            print_message(end_s, lane.baud, &m, options.mode);
        }
    }

    println!("Duration   {end_s:.2} s of signal");
    if source.dropped_samples() > 0 {
        println!(
            "Dropped    {} samples discarded while receiving",
            source.dropped_samples()
        );
    }
    let mut total = Stats::default();
    for lane in &lanes {
        let s = lane.decoder.stats();
        println!(
            "{:>4} baud  batches {}, words {} (corrected {}, unreadable {}), messages {}",
            lane.baud, s.batches, s.codewords, s.corrected, s.bad, s.messages
        );
        total.batches += s.batches;
    }
    if total.batches == 0 {
        bail!(
            "no POCSAG batch on {:.4} MHz at {} baud",
            options.channel_hz / 1e6,
            bauds.join(", ")
        );
    }
    Ok(())
}

/// Expected content of a simulated message.
fn expected(m: &PocsagMessage) -> (Content, ContentMode) {
    match (&m.numeric, &m.alpha) {
        (Some(n), _) if !n.trim_end().is_empty() => (
            Content::Numeric(n.trim_end().to_string()),
            ContentMode::Numeric,
        ),
        (_, Some(a)) if !a.is_empty() => (Content::Alpha(a.clone()), ContentMode::Alpha),
        _ => (Content::Tone, ContentMode::Auto),
    }
}

/// Decodes all the POCSAG signals of a simulated recording and compares the messages
/// with the scenario ones. Returns how many signals do not match.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        want: &'a [PocsagMessage],
        lane: Lane,
        got: Vec<Message>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        let Modulation::Pocsag { baud, messages, .. } = &sig.modulation else {
            continue;
        };
        jobs.push(Job {
            label: &t.label,
            want: messages,
            lane: Lane {
                baud: *baud,
                channel: Channel::new(fs, sig.offset_hz, 1.3 * t.occupied_bw_hz, *baud)?,
                decoder: PocsagDecoder::new(),
            },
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
            let (decoder, got) = (&mut job.lane.decoder, &mut job.got);
            job.lane
                .channel
                .process(&block[..n], |soft, _| decoder.push(soft > 0.0, got));
        }
    }

    println!("{:<22} {:<7} POCSAG messages", "signal", "mode");
    let mut failed = 0;
    for job in &mut jobs {
        job.lane.decoder.finish(&mut job.got);
        let mut wrong = Vec::new();
        for (i, want) in job.want.iter().enumerate() {
            let (content, mode) = expected(want);
            let ok = job.got.get(i).is_some_and(|got| {
                got.address == want.address
                    && got.function == want.function
                    && got.content(mode) == content
            });
            if !ok {
                wrong.push(format!("#{} RIC {}", i + 1, want.address));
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
            "pocsag",
            job.want.len()
        );
    }
    Ok(failed)
}
