//! `adsb` command and verification of the simulated ADS-B signals against the ground truth.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_decoders::adsb::{AdsbReceiver, Parity, Received};
use heterodyne_sim::{Modulation, Truth, mode_s_frames};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

pub struct Options {
    pub duration_s: Option<f64>,
    /// Prints only the final aircraft list.
    pub quiet: bool,
    /// Adds the message in hexadecimal to each row.
    pub hex: bool,
}

fn print_message(r: &Received, hex: bool) {
    let note = match r.frame.parity {
        Parity::Crc => String::new(),
        Parity::Corrected(bit) => format!("  [bit {bit} corrected]"),
        Parity::Address => "  [address in parity]".into(),
    };
    let note = match r.flipped {
        Some(bit) => format!("{note}  [weak bit {bit} flipped]"),
        None => note,
    };
    let pos = r
        .position
        .map(|(lat, lon)| format!("  -> {lat:.5}, {lon:.5}"))
        .unwrap_or_default();
    let hex = if hex {
        format!("  *{};", r.frame.hex())
    } else {
        String::new()
    };
    println!(
        "{:10.6} s  DF{:<2}  {:06X}  {:6.1} dBFS {:4.1} dB  {}{pos}{note}{hex}",
        r.at_s, r.frame.df, r.frame.icao, r.level_dbfs, r.snr_db, r.content
    );
}

fn print_aircraft(rx: &AdsbReceiver) {
    println!(
        "{:<6}  {:<8}  {:>6}  {:>8}  {:>6}  {:>6}  {:>7}  {:<20}  {:>5}",
        "ICAO", "name", "squawk", "alt", "spd", "trk", "vrate", "position", "msg"
    );
    for a in rx.tracker().aircraft() {
        let opt = |v: Option<String>| v.unwrap_or_else(|| "-".into());
        println!(
            "{:06X}  {:<8}  {:>6}  {:>8}  {:>6}  {:>6}  {:>7}  {:<20}  {:>5}",
            a.icao,
            opt(a.callsign.clone()),
            opt(a.squawk.map(|s| format!("{s:04o}"))),
            opt(a.altitude_ft.map(|v| format!("{v} ft"))),
            opt(a.ground_speed_kt.map(|v| format!("{v:.0} kt"))),
            opt(a.track_deg.map(|v| format!("{v:.0}°"))),
            opt(a.vertical_rate_fpm.map(|v| format!("{v:+}"))),
            opt(a.position.map(|(la, lo)| format!("{la:.4}, {lo:.4}"))),
            a.messages
        );
    }
}

pub fn adsb(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let mut rx = AdsbReceiver::new(info.sample_rate).map_err(anyhow::Error::msg)?;
    println!(
        "Source     {}   center {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    if (info.center_freq - heterodyne_decoders::adsb::ADSB_FREQ_HZ).abs() > info.sample_rate / 2.0 {
        println!("Warning    1090 MHz is outside the received band: --freq 1090M will be needed");
    }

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
        if !options.quiet {
            got.iter().for_each(|r| print_message(r, options.hex));
        }
        got.clear();
        samples += n as u64;
    }

    let end_s = samples as f64 / info.sample_rate;
    println!("Duration   {end_s:.2} s of signal");
    if source.dropped_samples() > 0 {
        println!(
            "Dropped    {} samples lost in reception",
            source.dropped_samples()
        );
    }
    print_aircraft(&rx);
    let st = rx.demod_stats();
    let by_df: Vec<String> = rx
        .by_df
        .iter()
        .enumerate()
        .filter(|(_, n)| **n > 0)
        .map(|(df, n)| format!("DF{df} {n}"))
        .collect();
    println!(
        "Messages   {} ({}), corrected {}, weak bits flipped {}; preambles {}, candidates {}",
        rx.messages(),
        by_df.join(", "),
        rx.corrected,
        rx.flipped,
        st.preambles,
        st.candidates
    );
    if rx.messages() == 0 {
        bail!("no valid Mode S message");
    }
    Ok(())
}

/// Decodes the whole simulated recording and compares the received messages with those of
/// each ADS-B signal of the scenario. Returns how many signals do not match.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    let mut want: Vec<(&str, Vec<String>)> = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        if let Modulation::Adsb { .. } = &sig.modulation {
            let frames = mode_s_frames(&sig.modulation)
                .into_iter()
                .map(|f| f.hex)
                .collect();
            want.push((&t.label, frames));
        }
    }
    if want.is_empty() {
        return Ok(0);
    }
    let mut reader = Reader::open(path)?;
    let mut rx = AdsbReceiver::new(reader.sample_rate()).map_err(anyhow::Error::msg)?;
    let mut block = vec![Cf32::default(); BLOCK];
    let mut got = Vec::new();
    loop {
        let n = reader.read(&mut block)?;
        if n == 0 {
            break;
        }
        rx.process(&block[..n], &mut got);
    }
    // How many times each message arrived (after any correction).
    let mut received: BTreeMap<String, usize> = BTreeMap::new();
    for r in &got {
        *received.entry(r.frame.hex()).or_default() += 1;
    }

    println!("{:<22} {:<7} Mode S messages", "signal", "mode");
    let mut failed = 0;
    for (label, frames) in &want {
        let mut missing = Vec::new();
        for (i, hex) in frames.iter().enumerate() {
            match received.get_mut(hex) {
                Some(n) if *n > 0 => *n -= 1,
                _ => missing.push(format!("#{}", i + 1)),
            }
        }
        let ok = missing.is_empty();
        failed += usize::from(!ok);
        let verdict = if ok {
            "ok".to_string()
        } else {
            format!("MISSING ({})", missing.join(", "))
        };
        println!(
            "{:<22} {:<7} {} of {} correct  {verdict}",
            label,
            "adsb",
            frames.len() - missing.len(),
            frames.len()
        );
    }
    let extra: usize = received.values().sum();
    if extra > 0 {
        failed += 1;
        println!(
            "{:<22} {:<7} {extra} extra messages  WRONG",
            "(all)", "adsb"
        );
    }
    Ok(failed)
}
