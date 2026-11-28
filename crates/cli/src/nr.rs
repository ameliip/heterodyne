//! Noise reduction of the voice audio: options of `demod` and the `nr-compare` command, which
//! writes the same channels with and without noise reduction for an A/B listening test.

use std::path::Path;

use anyhow::{Context, Result, bail};
use heterodyne_core::sigmf::Reader;
use heterodyne_core::wav::WavWriter;
use heterodyne_dsp::denoise::{NR_LEVEL_RANGE_DB, NoiseReducer, NrConfig, NrMethod};
use heterodyne_dsp::measure::tone_fit_at;
use heterodyne_dsp::voice::{SQUELCH_TAIL_S, soft_limit};
use heterodyne_dsp::{AUDIO_RATE, Vfo, VfoConfig, VoiceConfig};
use heterodyne_sim::{Truth, truth_path};

use crate::rx::{analog_channels, check_in_band, measure_window, parse_vfo, recording_stem, run};

/// Value of `--nr`: a method or `off`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NrChoice(pub Option<NrMethod>);

impl std::str::FromStr for NrChoice {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, String> {
        if s.eq_ignore_ascii_case("off") {
            return Ok(NrChoice(None));
        }
        NrMethod::parse(s)
            .map(|m| NrChoice(Some(m)))
            .ok_or_else(|| format!("expected off, {}; got `{s}`", NrMethod::NAMES))
    }
}

/// Noise reduction options of `demod`.
#[derive(Debug, Clone, Copy)]
pub struct NrArgs {
    pub method: Option<NrMethod>,
    pub level_db: f64,
}

impl Default for NrArgs {
    fn default() -> Self {
        NrArgs {
            method: None,
            level_db: heterodyne_dsp::denoise::NR_LEVEL_DB,
        }
    }
}

impl NrArgs {
    pub fn config(&self) -> Option<NrConfig> {
        self.method.map(|method| NrConfig {
            method,
            level_db: self.level_db,
        })
    }
}

/// Checks the value of `--nr-level`.
pub fn check_level(level_db: f64) -> Result<()> {
    let (lo, hi) = NR_LEVEL_RANGE_DB;
    if !(lo..=hi).contains(&level_db) {
        bail!("--nr-level must be between {lo:.0} and {hi:.0} dB");
    }
    Ok(())
}

/// Noise reduction on the 48 kHz audio with its delay removed: the output lines up with the
/// input, sample by sample.
pub struct AlignedNr {
    nr: NoiseReducer,
    skip: usize,
    /// The voice chain has the soft limiter: it is applied again after the noise reduction,
    /// whose overlap-add can go slightly above the peaks it received.
    limiter: bool,
}

impl AlignedNr {
    pub fn new(config: NrConfig, limiter: bool) -> Self {
        let nr = NoiseReducer::new(AUDIO_RATE, config);
        let skip = nr.delay_samples();
        AlignedNr { nr, skip, limiter }
    }

    pub fn config(&self) -> &NrConfig {
        self.nr.config()
    }

    pub fn attenuation_db(&self) -> f64 {
        self.nr.attenuation_db()
    }

    /// Appends the samples ready so far.
    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        let start = out.len();
        self.nr.process(input, out);
        self.drop_delay(start, out);
    }

    /// Appends the last samples: the total is as long as the input.
    pub fn finish(&mut self, out: &mut Vec<f32>) {
        let start = out.len();
        self.nr.finish(out);
        self.drop_delay(start, out);
    }

    fn drop_delay(&mut self, start: usize, out: &mut Vec<f32>) {
        let n = self.skip.min(out.len() - start);
        out.drain(start..start + n);
        self.skip -= n;
        if self.limiter {
            out[start..].iter_mut().for_each(|v| *v = soft_limit(*v));
        }
    }
}

/// The versions compared, in order: the first is the reference.
const METHODS: [Option<NrMethod>; 3] = [None, Some(NrMethod::Spectral), Some(NrMethod::Rnnoise)];

fn method_name(m: Option<NrMethod>) -> &'static str {
    m.map_or("off", |m| m.name())
}

/// Expected tones, their keying and the truth of a simulated signal.
struct Measure {
    tones: Vec<f64>,
    keying: Option<[f64; 2]>,
    truth: heterodyne_sim::SignalTruth,
}

struct Channel {
    label: String,
    /// What to measure, for a simulated recording.
    measure: Option<Measure>,
    /// Delay of the voice chain (the squelch tail), in seconds.
    delay_s: f64,
    reducers: Vec<AlignedNr>,
    writers: Vec<WavWriter>,
    files: Vec<std::path::PathBuf>,
    /// Audio of each version, kept only when it is measured.
    audio: Vec<Vec<f32>>,
}

#[allow(clippy::too_many_arguments)]
pub fn compare(
    path: &Path,
    specs: &[String],
    out: &Path,
    squelch: Option<f64>,
    deviation_hz: f64,
    level_db: f64,
    settle_s: f64,
) -> Result<()> {
    check_level(level_db)?;
    if !(settle_s.is_finite() && settle_s >= 0.0) {
        bail!("--settle must be >= 0");
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    std::fs::create_dir_all(out).with_context(|| format!("creating {}", out.display()))?;
    let stem = recording_stem(path);

    // Channels: those given, or the analog signals of a simulated recording.
    let mut plan: Vec<(String, VfoConfig, Option<Measure>)> = Vec::new();
    if specs.is_empty() {
        let truth_file = truth_path(path);
        let truth = Truth::load(&truth_file).with_context(|| {
            format!(
                "reading {}: without --vfo the recording must be simulated",
                truth_file.display()
            )
        })?;
        let analog: Vec<_> = truth
            .scenario
            .signals
            .iter()
            .zip(&truth.signals)
            .filter(|(sig, _)| !sig.modulation.is_digital())
            .collect();
        if analog.is_empty() {
            bail!("the recording has no analog signals");
        }
        for ((_, t), c) in analog.iter().zip(analog_channels(&analog, fs)?) {
            let measure = Measure {
                tones: c.tones,
                keying: c.keying,
                truth: (*t).clone(),
            };
            plan.push((t.label.clone(), c.config, Some(measure)));
        }
    } else {
        let center = reader
            .meta()
            .center_freq()
            .context("the recording does not declare a center frequency")?;
        for spec in specs {
            let (freq, mode, bw) = parse_vfo(spec, deviation_hz)?;
            let mut cfg = VfoConfig::new(freq - center, mode);
            cfg.bandwidth_hz = bw;
            check_in_band(cfg.offset_hz, cfg.bandwidth_hz(), fs)?;
            plan.push((format!("{:.0}_{}", freq, mode.name()), cfg, None));
        }
    }

    let mut channels = Vec::new();
    let mut vfos = Vec::new();
    for (label, mut cfg, measure) in plan {
        if cfg.mode == heterodyne_dsp::Mode::Wfm {
            bail!("{label}: noise reduction is for voice, not for wfm");
        }
        cfg.squelch_dbfs = squelch;
        let mut vfo = Vfo::new(fs, cfg);
        // The audio heard: the voice filters of the mode, then the noise reduction.
        let voice = VoiceConfig::for_mode(cfg.mode, cfg.bandwidth_hz());
        vfo.set_voice(voice);
        let delay_s = if voice.squelch_tail {
            SQUELCH_TAIL_S
        } else {
            0.0
        };
        let mut writers = Vec::new();
        let mut files = Vec::new();
        for m in METHODS {
            let file = out.join(format!("{stem}_{label}_{}.wav", method_name(m)));
            writers.push(
                WavWriter::create(&file, AUDIO_RATE as u32)
                    .with_context(|| format!("creating {}", file.display()))?,
            );
            files.push(file);
        }
        let reducers = METHODS
            .iter()
            .flatten()
            .map(|&method| AlignedNr::new(NrConfig { method, level_db }, voice.limiter))
            .collect();
        vfos.push(vfo);
        channels.push(Channel {
            label,
            audio: vec![Vec::new(); if measure.is_some() { METHODS.len() } else { 0 }],
            measure,
            delay_s,
            reducers,
            writers,
            files,
        });
    }

    let mut buf = Vec::new();
    run(&mut reader, &mut vfos, |i, _, audio| {
        let c = &mut channels[i];
        deliver(c, 0, audio)?;
        for r in 0..c.reducers.len() {
            buf.clear();
            c.reducers[r].process(audio, &mut buf);
            deliver(c, r + 1, &buf)?;
        }
        Ok(())
    })?;
    for c in &mut channels {
        for r in 0..c.reducers.len() {
            buf.clear();
            c.reducers[r].finish(&mut buf);
            deliver(c, r + 1, &buf)?;
        }
    }

    let measured = channels.iter().any(|c| c.measure.is_some());
    if measured {
        println!(
            "{:<22} {:<9} {:>9} {:>9} {:>9} {:>9}",
            "signal", "method", "SINAD", "tones", "noise", "level"
        );
    } else {
        println!("{:<22} {:<9} {:>9}", "channel", "method", "level");
    }
    for c in channels {
        let mut reference: Option<(f64, f64)> = None;
        for (v, m) in METHODS.iter().enumerate() {
            let level = match v {
                0 => "-".to_string(),
                _ => format!("{:+.1} dB", c.reducers[v - 1].attenuation_db()),
            };
            let name = if v == 0 { c.label.as_str() } else { "" };
            let Some(meas) = &c.measure else {
                println!("{:<22} {:<9} {:>9}", name, method_name(*m), level);
                continue;
            };
            let a = &c.audio[v];
            let window = measure_window(&meas.truth, meas.keying, fs, settle_s, c.delay_s, a.len());
            if window.on.len() <= AUDIO_RATE as usize / 10 {
                println!(
                    "{:<22} {:<9} signal too short for the measurement",
                    name,
                    method_name(*m)
                );
                continue;
            }
            let fit = tone_fit_at(a, &window.on, AUDIO_RATE, &meas.tones);
            // Noise: in the pauses of keyed tones, otherwise what is not the tones.
            let noise = if window.pauses.is_empty() {
                fit.residual_power
            } else {
                window
                    .pauses
                    .iter()
                    .map(|&i| (a[i] as f64).powi(2))
                    .sum::<f64>()
                    / window.pauses.len() as f64
            };
            let signal = fit.signal_power();
            let change = |now: f64, before: f64| {
                format!(
                    "{:+.1} dB",
                    10.0 * (now.max(1e-30) / before.max(1e-30)).log10()
                )
            };
            let (tones_change, noise_change) = match reference {
                None => {
                    reference = Some((signal, noise));
                    ("-".to_string(), "-".to_string())
                }
                Some((s0, n0)) => (change(signal, s0), change(noise, n0)),
            };
            println!(
                "{:<22} {:<9} {:>6.1} dB {:>9} {:>9} {:>9}",
                name,
                method_name(*m),
                fit.sinad_db(),
                tones_change,
                noise_change,
                level
            );
        }
        for (w, file) in c.writers.into_iter().zip(&c.files) {
            w.finish()?;
            println!("  {}", file.display());
        }
    }
    if measured {
        println!(
            "Measured after {settle_s:.1} s of each signal: SINAD and tones while the tones are \
             on, noise in the pauses of keyed tones (otherwise what is not the tones); tones \
             and noise relative to `off`. A steady tone never pauses: the noise estimate \
             takes it for noise."
        );
    }
    Ok(())
}

/// Writes a version of the audio of a channel and keeps it if it is measured.
fn deliver(c: &mut Channel, version: usize, audio: &[f32]) -> Result<()> {
    c.writers[version].write(audio)?;
    if let Some(a) = c.audio.get_mut(version) {
        a.extend_from_slice(audio);
    }
    Ok(())
}
