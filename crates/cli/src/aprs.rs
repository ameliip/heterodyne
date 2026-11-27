//! `aprs` command and verification of the simulated APRS signals against the ground truth.

use std::path::Path;

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_decoders::aprs::{AprsReceiver, Packet};
use heterodyne_sim::{AprsPacket, Modulation, Truth};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

pub struct Options {
    /// Channel frequency in Hz.
    pub channel_hz: f64,
    /// Channel filter width in Hz.
    pub bandwidth_hz: f64,
    pub duration_s: Option<f64>,
}

/// One row per packet: instant, path and content.
fn print_packet(p: &Packet) {
    let what = match &p.content {
        Some(content) => content.summary(),
        None => format!(
            "FRAME  control {:02X}  {}",
            p.frame.control,
            p.frame.info_text()
        ),
    };
    println!("{:8.3} s  {}  {what}", p.at_s, p.frame.header());
}

pub fn aprs(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let offset = options.channel_hz - info.center_freq;
    let mut receiver = AprsReceiver::new(info.sample_rate, offset, options.bandwidth_hz)?;

    println!(
        "Source     {}   center {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!(
        "Channel    {:.4} MHz   width {:.1} kHz   AFSK 1200 baud",
        options.channel_hz / 1e6,
        options.bandwidth_hz / 1e3
    );

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut packets = Vec::new();

    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        receiver.process(&block[..n], &mut packets);
        for p in packets.drain(..) {
            print_packet(&p);
        }
        samples += n as u64;
    }

    println!(
        "Duration   {:.2} s of signal",
        samples as f64 / info.sample_rate
    );
    if source.dropped_samples() > 0 {
        println!(
            "Dropped    {} samples lost in reception",
            source.dropped_samples()
        );
    }
    let s = receiver.stats();
    println!(
        "Packets    {}   (bad FCS {}, aborts {}, invalid addresses {})",
        s.packets, s.hdlc.bad_fcs, s.hdlc.aborts, s.bad_addresses
    );
    if s.packets == 0 {
        bail!("no AX.25 packet on {:.4} MHz", options.channel_hz / 1e6);
    }
    Ok(())
}

/// Decodes all the APRS signals of a simulated recording and compares the packets with those
/// of the scenario (path and information, in order). Returns how many signals do not match.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        want: &'a [AprsPacket],
        receiver: AprsReceiver,
        got: Vec<Packet>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        let Modulation::Aprs { packets, .. } = &sig.modulation else {
            continue;
        };
        jobs.push(Job {
            label: &t.label,
            want: packets,
            receiver: AprsReceiver::new(fs, sig.offset_hz, 1.5 * t.occupied_bw_hz)?,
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

    println!("{:<22} {:<7} APRS packets", "signal", "mode");
    let mut failed = 0;
    for job in &jobs {
        let mut wrong = Vec::new();
        for (i, want) in job.want.iter().enumerate() {
            let ok = job.got.get(i).is_some_and(|got| {
                got.frame.header() == want.header() && got.frame.info == want.info_bytes()
            });
            if !ok {
                wrong.push(format!("#{}", i + 1));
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
        let stats = job.receiver.stats();
        println!(
            "{:<22} {:<7} {right} of {} correct  {verdict}  [bad FCS {}]",
            job.label,
            "aprs",
            job.want.len(),
            stats.hdlc.bad_fcs
        );
    }
    Ok(failed)
}
