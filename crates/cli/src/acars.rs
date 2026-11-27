//! The `acars` command and verification of simulated ACARS signals against the ground truth.

use std::path::Path;

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_decoders::acars::{AcarsReceiver, Assembled, Assembler, Message, Received};
use heterodyne_sim::{AcarsMessage, Modulation, Truth};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

pub struct Options {
    /// Channel frequencies in Hz.
    pub channels_hz: Vec<f64>,
    /// Channel filter width in Hz.
    pub bandwidth_hz: f64,
    pub duration_s: Option<f64>,
    /// Joins the ETB blocks of the same message (as acarsdec).
    pub reassemble: bool,
}

/// Default live center frequency: halfway between the channels, shifted by 250 kHz so that
/// no channel falls on the RTL-SDR DC spike.
pub fn default_center(channels_hz: &[f64]) -> f64 {
    let lo = channels_hz.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = channels_hz
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    (lo + hi) / 2.0 + crate::rds::DEFAULT_CENTER_SHIFT_HZ
}

/// Indent of the content row (OOOI or position) below the message one.
const CONTENT_INDENT: &str = "            ";

fn print_message(r: &Assembled, channel_hz: f64) {
    let mut line = format!(
        "{:8.3} s  {:.3} MHz  {:6.1} dBFS  {}",
        r.at_s,
        channel_hz / 1e6,
        r.level_dbfs,
        r.message
    );
    match r.message.corrected_bits {
        0 => {}
        1 => line += "  [1 bit corrected]",
        n => line += &format!("  [{n} bits corrected]"),
    }
    if r.blocks > 1 {
        line += &format!("  [{} blocks]", r.blocks);
    }
    println!("{line}");
    if let Some(content) = r.message.content() {
        println!("{CONTENT_INDENT}-> {}", content.summary());
    }
}

/// A listening channel: receiver, block reassembly and counts of the messages that came out.
struct Channel {
    hz: f64,
    rx: AcarsReceiver,
    asm: Assembler,
    /// Messages printed.
    printed: usize,
    /// Among these, those obtained by joining several blocks.
    merged: usize,
    /// Blocks contained in the joined messages.
    blocks: usize,
}

impl Channel {
    fn show(&mut self, list: Vec<Assembled>) {
        for a in list {
            self.printed += 1;
            if a.blocks > 1 {
                self.merged += 1;
                self.blocks += a.blocks as usize;
            }
            print_message(&a, self.hz);
        }
    }
}

/// Turns a decoded block into the message to print: with reassembly off it comes out at
/// once, as it is.
fn single(r: Received) -> Assembled {
    Assembled {
        at_s: r.at_s,
        message: r.message,
        level_dbfs: r.level_dbfs,
        blocks: 1,
    }
}

pub fn acars(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    if options.channels_hz.is_empty() {
        bail!("at least one channel is required");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let mut receivers = Vec::new();
    for &f in &options.channels_hz {
        let rx = AcarsReceiver::new(info.sample_rate, f - info.center_freq, options.bandwidth_hz)?;
        receivers.push(Channel {
            hz: f,
            rx,
            asm: Assembler::new(),
            printed: 0,
            merged: 0,
            blocks: 0,
        });
    }

    println!(
        "Source     {}   center {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    let list: Vec<String> = options
        .channels_hz
        .iter()
        .map(|f| format!("{:.3}", f / 1e6))
        .collect();
    println!(
        "Channels   {} MHz   width {:.1} kHz   AM, MSK 2400 bit/s",
        list.join(", "),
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
        samples += n as u64;
        let now_s = samples as f64 / info.sample_rate;
        for ch in &mut receivers {
            ch.rx.process(&block[..n], &mut got);
            for r in got.drain(..) {
                let out = if options.reassemble {
                    ch.asm.push(r).1
                } else {
                    vec![single(r)]
                };
                ch.show(out);
            }
            if options.reassemble {
                let out = ch.asm.poll(now_s);
                ch.show(out);
            }
        }
    }
    // End of the signal: messages left half-done come out as they are.
    for ch in &mut receivers {
        let out = ch.asm.finish();
        ch.show(out);
    }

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
    let mut total = 0;
    for ch in &receivers {
        let s = ch.rx.stats();
        total += ch.printed;
        let merged = if ch.merged > 0 {
            format!("joined {} from {} blocks, ", ch.merged, ch.blocks)
        } else {
            String::new()
        };
        println!(
            "{:.3} MHz  messages {}   ({merged}syncs {}, corrected {}, bad BCS {}, dropped {})",
            ch.hz / 1e6,
            ch.printed,
            s.decoder.syncs,
            s.decoder.corrected,
            s.decoder.bad_bcs,
            s.decoder.dropped
        );
    }
    if total == 0 {
        bail!("no ACARS message");
    }
    Ok(())
}

/// True if the received message has the same fields as the transmitted one.
fn same(got: &Message, want: &AcarsMessage) -> bool {
    got.mode == want.mode
        && got.reg == want.reg_trimmed()
        && got.ack == want.ack
        && got.label == want.label
        && got.block_id == want.block_id
        && got.msg_no == want.msg_no
        && got.flight == want.flight
        && got.text == want.text
        && got.etb == want.etb
}

/// Decodes all the ACARS signals of a simulated recording and compares the messages with
/// the ones of the scenario, in order. Returns how many signals do not match.
///
/// A received message that matches none of the scenario counts as "extra".
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        want: &'a [AcarsMessage],
        receiver: AcarsReceiver,
        got: Vec<Received>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        let Modulation::Acars { messages, .. } = &sig.modulation else {
            continue;
        };
        jobs.push(Job {
            label: &t.label,
            want: messages,
            receiver: AcarsReceiver::standard(fs, sig.offset_hz)?,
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
            job.receiver.process(&block[..n], &mut job.got);
        }
    }

    println!("{:<22} {:<7} ACARS messages", "signal", "mode");
    let mut failed = 0;
    for job in &jobs {
        // Every scenario message is looked for among the received ones, in order: a lost one
        // does not make the following ones fail.
        let mut wrong = Vec::new();
        let mut next = 0;
        let mut matched = 0;
        for (i, want) in job.want.iter().enumerate() {
            match job.got[next..]
                .iter()
                .position(|got| same(&got.message, want))
            {
                Some(k) => {
                    next += k + 1;
                    matched += 1;
                }
                None => wrong.push(format!("#{}", i + 1)),
            }
        }
        let extra = job.got.len() - matched;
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
        let stats = job.receiver.stats();
        println!(
            "{:<22} {:<7} {right} of {} right  {verdict}  [corrected {}, bad BCS {}]",
            job.label,
            "acars",
            job.want.len(),
            stats.decoder.corrected,
            stats.decoder.bad_bcs
        );
    }
    Ok(failed)
}
