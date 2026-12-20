//! Receive commands: demodulation from file, verification against the ground truth, benchmark.

use std::path::Path;
use std::time::Instant;

use anyhow::{Context, Result, anyhow, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_core::wav::WavWriter;
use heterodyne_dsp::channelizer::Channelizer;
use heterodyne_dsp::measure::tone_fit_at;
use heterodyne_dsp::{AUDIO_RATE, Mode, NoiseBlankerConfig, Vfo, VfoConfig, VoiceConfig};
use heterodyne_sim::{Modulation, SignalTruth, Truth, truth_path};

use crate::nr::{AlignedNr, NrArgs};

const BLOCK: usize = 65_536;

/// Parses a frequency with an optional k, M or G suffix: `145.425M`, `12.5k`, `433920000`.
pub fn parse_freq(text: &str) -> Result<f64> {
    heterodyne_core::units::parse_hz(text).ok_or_else(|| anyhow!("invalid frequency: {text}"))
}

/// Parses `FREQUENCY:MODE[:WIDTH]` into an absolute frequency and a VFO configuration.
pub(crate) fn parse_vfo(spec: &str, deviation_hz: f64) -> Result<(f64, Mode, Option<f64>)> {
    let parts: Vec<&str> = spec.split(':').collect();
    if !(2..=3).contains(&parts.len()) {
        bail!("invalid VFO: {spec}. Format: FREQUENCY:MODE[:WIDTH]");
    }
    let freq = parse_freq(parts[0])?;
    let mode = match Mode::parse(parts[1]) {
        Some(Mode::Nfm { .. }) => Mode::Nfm { deviation_hz },
        Some(mode) => mode,
        None => bail!("unknown mode: {}. Available: {}", parts[1], Mode::NAMES),
    };
    let bw = parts.get(2).map(|b| parse_freq(b)).transpose()?;
    Ok((freq, mode, bw))
}

/// Value of a voice option: a number or `off`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Setting(pub Option<f64>);

impl std::str::FromStr for Setting {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, String> {
        if s.eq_ignore_ascii_case("off") {
            return Ok(Setting(None));
        }
        match s.parse::<f64>() {
            Ok(v) if v.is_finite() && v > 0.0 => Ok(Setting(Some(v))),
            _ => Err(format!("expected a positive number or `off`, got `{s}`")),
        }
    }
}

/// Voice options of `demod`: what is not given keeps the default of the mode.
#[derive(Debug, Clone, Default)]
pub struct VoiceArgs {
    pub hpf: Option<Setting>,
    pub lpf: Option<Setting>,
    pub deemph: Option<Setting>,
    pub nb: Option<Setting>,
    pub nb_width: f64,
    /// Everything off.
    pub off: bool,
    /// Automatic notch of narrow carriers before the NFM discriminator.
    pub auto_notch: bool,
    /// Noise reduction on the 48 kHz audio, independent of `off` (never in wfm).
    pub nr: NrArgs,
}

impl VoiceArgs {
    /// Voice processing for a channel of this mode and width.
    pub fn config(&self, mode: Mode, bandwidth_hz: f64) -> VoiceConfig {
        if self.off || mode == Mode::Wfm {
            return VoiceConfig::OFF;
        }
        let mut voice = VoiceConfig::for_mode(mode, bandwidth_hz);
        if let Some(Setting(v)) = self.hpf {
            voice.highpass_hz = v;
        }
        if let Some(Setting(v)) = self.lpf {
            voice.lowpass_hz = v;
        }
        if let Some(Setting(v)) = self.deemph {
            voice.deemphasis_us = v;
        }
        if let Some(Setting(v)) = self.nb {
            voice.noise_blanker = v.map(|threshold_db| NoiseBlankerConfig {
                threshold_db,
                width_us: self.nb_width,
            });
        }
        voice
    }
}

/// Checks that the channel lies inside the recorded band.
pub(crate) fn check_in_band(offset_hz: f64, bw_hz: f64, sample_rate: f64) -> Result<()> {
    if offset_hz.abs() + bw_hz / 2.0 >= sample_rate / 2.0 {
        bail!(
            "the channel at {:+.0} Hz from center (width {:.0} Hz) falls outside the \
             ±{:.0} Hz band",
            offset_hz,
            bw_hz,
            sample_rate / 2.0
        );
    }
    Ok(())
}

/// Passes the whole recording through the VFOs, delivering the audio block by block.
pub(crate) fn run(
    reader: &mut Reader,
    vfos: &mut [Vfo],
    mut sink: impl FnMut(usize, &Vfo, &[f32]) -> Result<()>,
) -> Result<()> {
    let mut block = vec![Cf32::default(); BLOCK];
    let mut audio = Vec::new();
    loop {
        let n = reader.read(&mut block)?;
        if n == 0 {
            return Ok(());
        }
        for (i, vfo) in vfos.iter_mut().enumerate() {
            audio.clear();
            vfo.process(&block[..n], &mut audio);
            sink(i, vfo, &audio)?;
        }
    }
}

pub fn demod(
    path: &Path,
    specs: &[String],
    out: &Path,
    squelch: Option<f64>,
    deviation_hz: f64,
    stereo: bool,
    voice: &VoiceArgs,
) -> Result<()> {
    let nr = &voice.nr;
    if !(voice.nb_width.is_finite() && voice.nb_width > 0.0) {
        bail!("--nb-width must be > 0");
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let center = reader
        .meta()
        .center_freq()
        .context("the recording does not declare a center frequency")?;
    std::fs::create_dir_all(out).with_context(|| format!("creating {}", out.display()))?;
    let stem = recording_stem(path);

    let mut vfos = Vec::new();
    let mut writers = Vec::new();
    let mut names = Vec::new();
    // For stereo channels: processed blocks and blocks with the pilot present.
    let mut stereo_stats = Vec::new();
    // Noise reduction of each channel (never in wfm).
    let mut reducers = Vec::new();
    for spec in specs {
        let (freq, mode, bw) = parse_vfo(spec, deviation_hz)?;
        let mut cfg = VfoConfig::new(freq - center, mode);
        cfg.bandwidth_hz = bw;
        cfg.squelch_dbfs = squelch;
        check_in_band(cfg.offset_hz, cfg.bandwidth_hz(), fs)?;
        if voice.auto_notch && !matches!(mode, Mode::Nfm { .. }) {
            bail!("--auto-notch is only for nfm channels, not {}", mode.name());
        }
        let file = out.join(format!("{stem}_{:.0}_{}.wav", freq, mode.name()));
        // Stereo exists only for broadcast transmissions.
        let stereo = stereo && mode == Mode::Wfm;
        let writer = if stereo {
            WavWriter::create_stereo(&file, AUDIO_RATE as u32)
        } else {
            WavWriter::create(&file, AUDIO_RATE as u32)
        };
        writers.push(writer.with_context(|| format!("creating {}", file.display()))?);
        names.push((file, freq, mode, cfg.bandwidth_hz()));
        let mut vfo = Vfo::new(fs, cfg);
        vfo.set_voice(voice.config(mode, cfg.bandwidth_hz()));
        vfo.set_auto_notch(voice.auto_notch);
        if stereo {
            vfo.enable_stereo();
        }
        let limiter = vfo.voice().limiter;
        vfos.push(vfo);
        stereo_stats.push(stereo.then_some((0u64, 0u64)));
        reducers.push(
            nr.config()
                .filter(|_| mode != Mode::Wfm)
                .map(|c| AlignedNr::new(c, limiter)),
        );
    }

    let started = Instant::now();
    let mut frames = Vec::new();
    run(&mut reader, &mut vfos, |i, vfo, audio| {
        let Some((blocks, locked)) = &mut stereo_stats[i] else {
            if let Some(nr) = &mut reducers[i] {
                frames.clear();
                nr.process(audio, &mut frames);
                return Ok(writers[i].write(&frames)?);
            }
            return Ok(writers[i].write(audio)?);
        };
        *blocks += 1;
        *locked += u64::from(vfo.stereo_locked());
        // Left = sum + difference, right = sum - difference.
        frames.clear();
        for (mono, difference) in audio.iter().zip(vfo.stereo_difference()) {
            frames.extend([mono + difference, mono - difference]);
        }
        Ok(writers[i].write(&frames)?)
    })?;
    let elapsed = started.elapsed().as_secs_f64();
    let duration = reader.total_samples() as f64 / fs;

    for (((((file, freq, mode, bw), mut writer), vfo), stereo), reducer) in names
        .iter()
        .zip(writers)
        .zip(&vfos)
        .zip(&stereo_stats)
        .zip(&mut reducers)
    {
        if let Some(nr) = reducer {
            frames.clear();
            nr.finish(&mut frames);
            writer.write(&frames)?;
        }
        let clipped = writer.clipped_samples();
        writer.finish()?;
        println!(
            "{:>12.6} MHz  {:<4} BW {:>6.0} Hz  final level {:>6.1} dBFS  {}",
            freq / 1e6,
            mode.name(),
            bw,
            vfo.level_dbfs(),
            file.display()
        );
        if let Some((blocks, locked)) = stereo {
            println!(
                "  stereo: 19 kHz pilot present for {:.0}% of the time",
                100.0 * *locked as f64 / (*blocks).max(1) as f64
            );
        }
        println!("  voice: {}", vfo.voice().describe());
        if vfo.voice().noise_blanker.is_some() {
            println!(
                "  noise blanker: {:.2}% of the samples blanked",
                100.0 * vfo.blanked_fraction()
            );
        }
        if vfo.auto_notch() {
            println!("  auto notch: {} lines notched", vfo.auto_notch_lines());
        }
        match reducer {
            Some(nr) => println!(
                "  noise reduction: {}, mean level change {:+.1} dB",
                nr.config().describe(),
                nr.attenuation_db()
            ),
            None if nr.config().is_some() => println!("  noise reduction: off in wfm"),
            None => {}
        }
        if clipped > 0 {
            println!("  WARNING {clipped} audio samples clipped");
        }
    }
    println!(
        "{} channels, {:.1} s of signal in {:.2} s ({:.0}x real time)",
        vfos.len(),
        duration,
        elapsed,
        duration / elapsed.max(1e-9)
    );
    Ok(())
}

pub(crate) fn recording_stem(path: &Path) -> String {
    let (meta, _) = heterodyne_core::sigmf::recording_paths(path);
    meta.file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("rec")
        .to_string()
}

pub fn check(path: &Path, min_sinad: f64, wav_dir: Option<&Path>, max_ber: f64) -> Result<()> {
    let truth_file = truth_path(path);
    let truth = Truth::load(&truth_file).with_context(|| {
        format!(
            "reading {}: `check` works only on simulated recordings",
            truth_file.display()
        )
    })?;
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();

    // The digital signals have their own check; the analog ones stay here.
    let digital_failed = crate::fsk::check(path, &truth, max_ber)?
        + crate::pocsag::check(path, &truth)?
        + crate::adsb::check(path, &truth)?
        + crate::aprs::check(path, &truth)?
        + crate::acars::check(path, &truth)?
        + crate::flex::check(path, &truth)?
        + crate::edacs::check(path, &truth)?
        + crate::ism::check(path, &truth)?
        + crate::dmr::check(path, &truth)?
        + crate::tetra::check(path, &truth)?;
    let analog: Vec<_> = truth
        .scenario
        .signals
        .iter()
        .zip(&truth.signals)
        .filter(|(sig, _)| !sig.modulation.is_digital())
        .collect();
    if analog.is_empty() {
        if digital_failed > 0 {
            bail!("{digital_failed} digital signal checks failed");
        }
        return Ok(());
    }

    // One VFO for each declared signal, all active together on the same stream.
    let channels = analog_channels(&analog, fs)?;
    let mut vfos: Vec<Vfo> = channels.iter().map(|c| Vfo::new(fs, c.config)).collect();
    let tones: Vec<Vec<f64>> = channels.iter().map(|c| c.tones.clone()).collect();
    let keying: Vec<_> = channels.iter().map(|c| c.keying).collect();

    let mut audio = vec![Vec::new(); vfos.len()];
    run(&mut reader, &mut vfos, |i, _, a| {
        audio[i].extend_from_slice(a);
        Ok(())
    })?;

    if let Some(dir) = wav_dir {
        std::fs::create_dir_all(dir)?;
        for ((_, t), a) in analog.iter().zip(&audio) {
            let mut w =
                WavWriter::create(&dir.join(format!("{}.wav", t.label)), AUDIO_RATE as u32)?;
            w.write(a)?;
            w.finish()?;
        }
    }

    println!(
        "{:<22} {:<7} {:>9} {:>9}  result",
        "signal", "mode", "SNR in", "SINAD"
    );
    let mut failed = 0;
    for ((((_, t), a), tones), keying) in analog.iter().zip(&audio).zip(&tones).zip(&keying) {
        // Window in which the signal is present, minus the filter and AGC transients; for
        // keyed tones only while they are on.
        let window = measure_window(t, *keying, fs, 0.5, 0.0, a.len());
        if window.on.len() <= AUDIO_RATE as usize / 10 {
            println!(
                "{:<22} {:<7} signal too short for the measurement",
                t.label, t.modulation
            );
            failed += 1;
            continue;
        }
        let sinad = tone_fit_at(a, &window.on, AUDIO_RATE, tones).sinad_db();
        let ok = sinad >= min_sinad;
        failed += usize::from(!ok);
        println!(
            "{:<22} {:<7} {:>9} {:>6.1} dB  {}",
            t.label,
            t.modulation,
            t.snr_db.map_or("-".to_string(), |s| format!("{s:.1} dB")),
            sinad,
            if ok { "ok" } else { "BELOW THRESHOLD" }
        );
    }
    if failed > 0 {
        bail!("{failed} signals below the {min_sinad:.0} dB threshold");
    }
    if digital_failed > 0 {
        bail!("{digital_failed} digital signal checks failed");
    }
    Ok(())
}

/// An analog signal of a simulated recording, with the channel that receives it.
pub(crate) struct AnalogChannel {
    pub config: VfoConfig,
    /// Tones of the modulation (the CTCSS included): the rest of the audio is noise.
    pub tones: Vec<f64>,
    /// Keying of the tones, `[on, off]` in seconds.
    pub keying: Option<[f64; 2]>,
}

/// Channels for the analog signals of a simulated recording (the digital ones excluded).
pub(crate) fn analog_channels(
    analog: &[(&heterodyne_sim::Signal, &SignalTruth)],
    fs: f64,
) -> Result<Vec<AnalogChannel>> {
    let mut channels = Vec::new();
    for (sig, t) in analog {
        let keying = match &sig.modulation {
            Modulation::Am { keying_s, .. } | Modulation::Nfm { keying_s, .. } => *keying_s,
            _ => None,
        };
        let (mode, bw, expect) = match &sig.modulation {
            Modulation::Nfm {
                deviation_hz,
                tones_hz,
                ctcss_hz,
                ..
            } => (
                Mode::Nfm {
                    deviation_hz: *deviation_hz,
                },
                (1.25 * t.occupied_bw_hz).max(12_500.0),
                // The sub-audio tone is part of the signal, not distortion.
                tones_hz.iter().copied().chain(*ctcss_hz).collect(),
            ),
            Modulation::Am { tones_hz, .. } => (
                Mode::Am,
                (1.5 * t.occupied_bw_hz).max(10_000.0),
                tones_hz.clone(),
            ),
            Modulation::Carrier => (Mode::Cw { pitch_hz: 700.0 }, 500.0, vec![700.0]),
            Modulation::Fsk { .. }
            | Modulation::Pocsag { .. }
            | Modulation::Adsb { .. }
            | Modulation::Aprs { .. }
            | Modulation::Acars { .. }
            | Modulation::Flex { .. }
            | Modulation::Ook { .. }
            | Modulation::Dmr { .. }
            | Modulation::Edacs { .. }
            | Modulation::ProVoice { .. }
            | Modulation::Tetra { .. } => {
                unreachable!("the digital signals were removed above")
            }
        };
        let mut cfg = VfoConfig::new(sig.offset_hz, mode);
        cfg.bandwidth_hz = Some(bw);
        check_in_band(cfg.offset_hz, bw, fs)?;
        channels.push(AnalogChannel {
            config: cfg,
            tones: expect,
            keying,
        });
    }
    Ok(channels)
}

/// Audio samples to measure a signal on.
pub(crate) struct Window {
    /// Samples with the tones on (all of them for steady tones).
    pub on: Vec<usize>,
    /// Samples in the pauses of keyed tones (empty for steady tones).
    pub pauses: Vec<usize>,
}

/// Margin kept from the edges of keyed tones: ramps, filters and AGC.
const KEYING_MARGIN_S: f64 = 0.04;

/// Audio samples where the signal is present, minus `settle_s` at the start and a tenth of a
/// second at the end (filter, AGC and noise estimate transients). For keyed tones, split into
/// tones on and pauses; `delay_s` is the delay of the audio chain (the squelch tail).
pub(crate) fn measure_window(
    t: &SignalTruth,
    keying: Option<[f64; 2]>,
    fs: f64,
    settle_s: f64,
    delay_s: f64,
    len: usize,
) -> Window {
    let to_audio = |n: u64| (n as f64 * AUDIO_RATE / fs) as usize;
    let settle = (settle_s * AUDIO_RATE) as usize;
    let from = (to_audio(t.sample_start) + settle).min(len);
    let to = to_audio(t.sample_start + t.sample_count)
        .saturating_sub((0.1 * AUDIO_RATE) as usize)
        .min(len);
    let Some([on, off]) = keying else {
        return Window {
            on: (from..to.max(from)).collect(),
            pauses: Vec::new(),
        };
    };
    let start_s = t.sample_start as f64 / fs + delay_s;
    let (mut tones, mut pauses) = (Vec::new(), Vec::new());
    for i in from..to.max(from) {
        let tau = (i as f64 / AUDIO_RATE - start_s).rem_euclid(on + off);
        if (KEYING_MARGIN_S..on - KEYING_MARGIN_S).contains(&tau) {
            tones.push(i);
        } else if (on + KEYING_MARGIN_S..on + off - KEYING_MARGIN_S).contains(&tau) {
            pauses.push(i);
        }
    }
    Window { on: tones, pauses }
}

pub fn bench() -> Result<()> {
    let fs = 2_400_000.0;
    let seconds = 2.0;
    // Pseudo-random input: the content does not affect the timings.
    let mut state = 0x2545_F491_4F6C_DD1Du64;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 40) as f32 / (1u64 << 23) as f32 - 1.0
    };
    let input: Vec<Cf32> = (0..(fs * seconds) as usize)
        .map(|_| Cf32::new(next(), next()) * 0.1)
        .collect();

    println!(
        "Input: {:.1} MS/s for {seconds:.0} s. Values above 1x = faster than real time.",
        fs / 1e6
    );
    println!("Single thread.\n");
    for count in [1usize, 4, 8, 16] {
        let mut vfos: Vec<Vfo> = (0..count)
            .map(|i| {
                let offset = -900_000.0 + 1_800_000.0 * i as f64 / count.max(2) as f64;
                Vfo::new(
                    fs,
                    VfoConfig::new(
                        offset,
                        Mode::Nfm {
                            deviation_hz: 2500.0,
                        },
                    ),
                )
            })
            .collect();
        let mut audio = Vec::new();
        let started = Instant::now();
        for block in input.chunks(BLOCK) {
            for vfo in &mut vfos {
                audio.clear();
                vfo.process(block, &mut audio);
            }
        }
        report(
            &format!("{count:>2} independent NFM VFOs"),
            seconds,
            started,
        );
    }
    for channels in [96usize, 192, 384] {
        let mut cz = Channelizer::new(channels);
        let mut frames = Vec::with_capacity(BLOCK + channels);
        let started = Instant::now();
        for block in input.chunks(BLOCK) {
            frames.clear();
            cz.process(block, &mut frames);
        }
        let spacing = fs / channels as f64 / 1e3;
        report(
            &format!("channelizer {channels} channels ({spacing:.2} kHz)"),
            seconds,
            started,
        );
    }
    Ok(())
}

fn report(what: &str, signal_seconds: f64, started: Instant) {
    let elapsed = started.elapsed().as_secs_f64();
    println!("  {what:<36} {:>7.1}x", signal_seconds / elapsed.max(1e-9));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_frequencies_and_vfo_specs() {
        assert_eq!(parse_freq("145.425M").unwrap(), 145_425_000.0);
        assert_eq!(parse_freq("12.5k").unwrap(), 12_500.0);
        assert_eq!(parse_freq("433920000").unwrap(), 433_920_000.0);
        assert_eq!(parse_freq("1.2G").unwrap(), 1.2e9);
        assert!(parse_freq("abc").is_err());

        let (f, mode, bw) = parse_vfo("7.1M:lsb:2700", 5000.0).unwrap();
        assert_eq!((f, mode, bw), (7.1e6, Mode::Lsb, Some(2700.0)));
        let (_, mode, bw) = parse_vfo("145.5M:nfm", 2500.0).unwrap();
        assert_eq!(
            (mode, bw),
            (
                Mode::Nfm {
                    deviation_hz: 2500.0
                },
                None
            )
        );
        assert!(parse_vfo("145.5M", 5000.0).is_err());
        assert_eq!(parse_vfo("101.1M:wfm", 5000.0).unwrap().1, Mode::Wfm);
        assert!(parse_vfo("145.5M:dsb", 5000.0).is_err());
    }

    #[test]
    fn voice_options_override_the_mode_defaults() {
        assert_eq!("off".parse::<Setting>().unwrap(), Setting(None));
        assert_eq!("OFF".parse::<Setting>().unwrap(), Setting(None));
        assert_eq!("250".parse::<Setting>().unwrap(), Setting(Some(250.0)));
        assert!("0".parse::<Setting>().is_err());
        assert!("abc".parse::<Setting>().is_err());

        let nfm = Mode::Nfm {
            deviation_hz: 2500.0,
        };
        let mut args = VoiceArgs {
            nb_width: 50.0,
            ..VoiceArgs::default()
        };
        assert_eq!(
            args.config(nfm, 12_500.0),
            VoiceConfig::for_mode(nfm, 12_500.0)
        );
        args.hpf = Some(Setting(Some(250.0)));
        args.deemph = Some(Setting(None));
        args.nb = Some(Setting(Some(12.0)));
        let c = args.config(nfm, 12_500.0);
        assert_eq!(c.highpass_hz, Some(250.0));
        assert_eq!(c.lowpass_hz, Some(3000.0));
        assert_eq!(c.deemphasis_us, None);
        assert_eq!(
            c.noise_blanker,
            Some(NoiseBlankerConfig {
                threshold_db: 12.0,
                width_us: 50.0
            })
        );
        assert!(args.config(Mode::Wfm, 200_000.0).is_off());
        args.off = true;
        assert!(args.config(nfm, 12_500.0).is_off());
    }
}
