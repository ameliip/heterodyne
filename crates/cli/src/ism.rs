//! `ism` command and check of the simulated ISM sensors against the ground truth.

use std::path::Path;

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_decoders::ism::{IsmReceiver, Reading, Received, Value, width_groups};
use heterodyne_dsp::modem::PulseTrain;
use heterodyne_sim::{IsmMessage, Modulation, Truth, ook_timeline};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

pub struct Options {
    /// Channel frequency in Hz.
    pub channel_hz: f64,
    /// Channel width in Hz.
    pub bandwidth_hz: f64,
    pub duration_s: Option<f64>,
    /// Also prints the transmissions that no device read.
    pub pulses: bool,
}

fn print_received(r: &Received) {
    let times = if r.repeats > 1 {
        format!(", {} times", r.repeats)
    } else {
        String::new()
    };
    println!(
        "{:8.3} s  {:<20}  {}  [{:.1} dBFS, SNR {:.0} dB, {:+.1} kHz{times}]",
        r.at_s,
        r.reading.model,
        r.reading.summary(),
        r.level_dbfs,
        r.snr_db,
        r.offset_hz / 1e3
    );
}

/// Typical durations on one line: `500 µs ×37`, `960 ×20, 1930 ×16`.
fn groups(widths: impl IntoIterator<Item = f32>) -> String {
    width_groups(widths)
        .iter()
        .take(4)
        .map(|(w, n)| format!("{w:.0} ×{n}"))
        .collect::<Vec<_>>()
        .join(", ")
}

fn print_unknown(t: &PulseTrain) {
    let gaps = &t.pulses[..t.pulses.len().saturating_sub(1)];
    println!(
        "{:8.3} s  {:<20}  {} pulses in {:.3} s: pulses {} µs; gaps {} µs  [{:.1} dBFS, SNR {:.0} dB, {:+.1} kHz]",
        t.start_s,
        "unread",
        t.pulses.len(),
        t.duration_s(),
        groups(t.pulses.iter().map(|p| p.pulse_us)),
        if gaps.is_empty() {
            "-".to_string()
        } else {
            groups(gaps.iter().map(|p| p.gap_us))
        },
        t.level_dbfs,
        t.snr_db(),
        t.offset_hz / 1e3
    );
}

pub fn ism(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let offset = options.channel_hz - info.center_freq;
    let mut rx = IsmReceiver::new(info.sample_rate, offset, options.bandwidth_hz)?;

    println!(
        "Source     {}   center {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!(
        "Channel    {:.4} MHz   width {:.1} kHz   OOK: Nexus, Prologue, Rubicson, PT2262/EV1527 remotes",
        options.channel_hz / 1e6,
        options.bandwidth_hz.min(info.sample_rate) / 1e3
    );

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut got = Vec::new();
    let mut unknown = Vec::new();
    let show = |got: &mut Vec<Received>, unknown: &mut Vec<PulseTrain>| {
        // In time order, readings and unread transmissions together.
        let mut lines: Vec<(f64, Option<Received>, Option<PulseTrain>)> = got
            .drain(..)
            .map(|r| (r.at_s, Some(r), None))
            .chain(unknown.drain(..).map(|t| (t.start_s, None, Some(t))))
            .collect();
        lines.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, r, t) in lines {
            if let Some(r) = r {
                print_received(&r);
            }
            if let Some(t) = t.filter(|_| options.pulses) {
                print_unknown(&t);
            }
        }
    };
    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        rx.process(&block[..n], &mut got, &mut unknown);
        show(&mut got, &mut unknown);
        samples += n as u64;
    }
    rx.finish(&mut got, &mut unknown);
    show(&mut got, &mut unknown);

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
        "Transmissions {} (read {}, unread {}), readings {}",
        s.trains,
        s.decoded,
        s.trains - s.decoded,
        s.readings
    );
    if s.trains == 0 {
        bail!("no OOK transmission on {:.4} MHz", options.channel_hz / 1e6);
    }
    Ok(())
}

fn int(v: impl Into<i64>) -> Value {
    Value::Int(v.into())
}

fn temp(t: f64) -> Value {
    Value::Float(f64::from((t * 10.0).round() as i16) * 0.1)
}

/// Expected reading of a simulated message, with the fields in decoder order.
fn expected(m: &IsmMessage) -> Reading {
    match *m {
        IsmMessage::Nexus {
            id,
            channel,
            battery_ok,
            temperature_c,
            humidity,
            test,
            ..
        } => {
            let mut fields = vec![
                ("id", int(id)),
                ("channel", int(channel)),
                ("battery_ok", int(u8::from(battery_ok))),
                ("temperature_C", temp(temperature_c)),
            ];
            if humidity != 0 {
                fields.push(("humidity", int(humidity)));
            }
            if test {
                fields.push(("test", int(1)));
            }
            Reading {
                model: if humidity == 0 { "Nexus-T" } else { "Nexus-TH" },
                fields,
            }
        }
        IsmMessage::Prologue {
            subtype,
            id,
            channel,
            battery_ok,
            button,
            temperature_c,
            humidity,
            ..
        } => {
            let mut fields = vec![
                ("subtype", int(subtype)),
                ("id", int(id)),
                ("channel", int(channel)),
                ("battery_ok", int(u8::from(battery_ok))),
                ("temperature_C", temp(temperature_c)),
            ];
            if let Some(h) = humidity {
                fields.push(("humidity", int(h)));
            }
            fields.push(("button", int(u8::from(button))));
            Reading {
                model: "Prologue-TH",
                fields,
            }
        }
        IsmMessage::Rubicson {
            id,
            channel,
            battery_ok,
            temperature_c,
            ..
        } => Reading {
            model: "Rubicson-Temperature",
            fields: vec![
                ("id", int(id)),
                ("channel", int(channel)),
                ("battery_ok", int(u8::from(battery_ok))),
                ("temperature_C", temp(temperature_c)),
                ("mic", Value::Text("CRC".into())),
            ],
        },
        IsmMessage::Remote { id, cmd, .. } => {
            let full = u32::from(id) << 8 | u32::from(cmd);
            let tristate = (0..12)
                .rev()
                .map(|i| match (full >> (2 * i)) & 3 {
                    0 => '0',
                    1 => 'Z',
                    2 => 'X',
                    _ => '1',
                })
                .collect();
            Reading {
                model: "Generic-Remote",
                fields: vec![
                    ("id", int(id)),
                    ("cmd", int(cmd)),
                    ("tristate", Value::Text(tristate)),
                ],
            }
        }
    }
}

/// Same value, with the temperatures compared to a tenth.
fn same(a: &Reading, b: &Reading) -> bool {
    a.model == b.model
        && a.fields.len() == b.fields.len()
        && a.fields.iter().zip(&b.fields).all(|((ka, va), (kb, vb))| {
            ka == kb
                && match (va, vb) {
                    (Value::Float(x), Value::Float(y)) => (x - y).abs() < 0.05,
                    _ => va == vb,
                }
        })
}

/// Decodes the whole band of a simulated recording with the ISM sensors and compares the
/// readings with the scenario messages: every message must come out, with the right values,
/// within 5 ms of its start, and nothing else inside the signal duration. Returns
/// how many signals do not match.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Want<'a> {
        label: &'a str,
        /// Start of each message in seconds from the start of the file, with the expected reading.
        messages: Vec<(f64, Reading)>,
        /// From the first pulse to the last of the signal.
        span: (f64, f64),
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut wants = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        let Modulation::Ook { messages, .. } = &sig.modulation else {
            continue;
        };
        let start = t.sample_start as f64 / fs;
        let (on, starts) = ook_timeline(&sig.modulation);
        let end = on.last().map_or(0.0, |(_, e)| *e);
        wants.push(Want {
            label: &t.label,
            messages: starts
                .iter()
                .zip(messages)
                .map(|(s, m)| (start + s, expected(m)))
                .collect(),
            span: (start - 0.005, start + end),
        });
    }
    if wants.is_empty() {
        return Ok(0);
    }
    // The whole band in a single receiver, as rtl_433 does: the signals are told apart by time.
    let mut rx = IsmReceiver::new(fs, 0.0, fs)?;
    let mut got = Vec::new();
    let mut unknown = Vec::new();
    let mut block = vec![Cf32::default(); BLOCK];
    loop {
        let n = reader.read(&mut block)?;
        if n == 0 {
            break;
        }
        rx.process(&block[..n], &mut got, &mut unknown);
    }
    rx.finish(&mut got, &mut unknown);

    println!("{:<22} {:<7} ISM readings", "signal", "mode");
    let mut failed = 0;
    for want in &wants {
        let mut used = vec![false; got.len()];
        let mut wrong = Vec::new();
        for (i, (at, reading)) in want.messages.iter().enumerate() {
            let hit = got.iter().enumerate().position(|(k, r)| {
                !used[k] && (r.at_s - at).abs() < 0.005 && same(&r.reading, reading)
            });
            match hit {
                Some(k) => used[k] = true,
                None => wrong.push(format!("#{} {}", i + 1, reading.model)),
            }
        }
        let extra = got
            .iter()
            .zip(&used)
            .filter(|(r, u)| !**u && r.at_s >= want.span.0 && r.at_s < want.span.1)
            .count();
        let ok = wrong.is_empty() && extra == 0;
        failed += usize::from(!ok);
        let right = want.messages.len() - wrong.len();
        let mut verdict = if ok { "ok".to_string() } else { "WRONG".into() };
        if !wrong.is_empty() {
            verdict += &format!(" ({})", wrong.join(", "));
        }
        if extra > 0 {
            verdict += &format!(" ({extra} extra)");
        }
        println!(
            "{:<22} {:<7} {right} of {} correct  {verdict}",
            want.label,
            "ook",
            want.messages.len()
        );
    }
    Ok(failed)
}
