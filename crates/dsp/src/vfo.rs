//! VFO: a complete virtual receiver, from the wideband signal to 48 kHz audio.
//!
//! Several VFOs can process the same input block: that is how several channels are heard or
//! decoded at the same time.

use heterodyne_core::Cf32;

use crate::AUDIO_RATE;
use crate::agc::{Agc, Squelch};
use crate::ddc::Ddc;
use crate::demod::{AmDemod, Deemphasis, FmDemod};
use crate::fir::{Fir, lowpass_auto};
use crate::nco::Nco;
use crate::resample::Resampler;
use crate::stereo::PilotLoop;

/// Upper limit of the NFM audio band (voice).
const NFM_AUDIO_HZ: f64 = 3_000.0;
/// Upper limit of the audio of FM transmissions.
const WFM_AUDIO_HZ: f64 = 15_000.0;
/// Stereo pilot tone: it must be removed from the mono audio.
const WFM_PILOT_HZ: f64 = 19_000.0;
/// Peak deviation of FM transmissions.
const WFM_DEVIATION_HZ: f64 = 75_000.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Mode {
    /// Narrowband FM. The audio is ±0.5 at the given deviation, leaving 6 dB of margin
    /// for overmodulation and noise.
    Nfm {
        deviation_hz: f64,
    },
    /// Wideband FM of broadcast transmissions, in mono, with 50 µs de-emphasis.
    /// The audio is ±0.5 at 75 kHz deviation.
    Wfm,
    Am,
    Usb,
    Lsb,
    /// Telegraphy: the carrier is made audible as a note at `pitch_hz`.
    Cw {
        pitch_hz: f64,
    },
}

impl Mode {
    /// Names of the modes accepted by [`Mode::parse`].
    pub const NAMES: &str = "nfm, wfm, am, usb, lsb, cw";

    /// Recognises `nfm`, `wfm`, `am`, `usb`, `lsb`, `cw`.
    pub fn parse(s: &str) -> Option<Mode> {
        Some(match s.to_ascii_lowercase().as_str() {
            "nfm" | "fm" => Mode::Nfm {
                deviation_hz: 5_000.0,
            },
            "wfm" => Mode::Wfm,
            "am" => Mode::Am,
            "usb" => Mode::Usb,
            "lsb" => Mode::Lsb,
            "cw" => Mode::Cw { pitch_hz: 700.0 },
            _ => return None,
        })
    }

    pub fn name(&self) -> &'static str {
        match self {
            Mode::Nfm { .. } => "nfm",
            Mode::Wfm => "wfm",
            Mode::Am => "am",
            Mode::Usb => "usb",
            Mode::Lsb => "lsb",
            Mode::Cw { .. } => "cw",
        }
    }

    pub fn default_bandwidth_hz(&self) -> f64 {
        match self {
            Mode::Nfm { .. } => 12_500.0,
            Mode::Wfm => 200_000.0,
            Mode::Am => 10_000.0,
            Mode::Usb | Mode::Lsb => 3_000.0,
            Mode::Cw { .. } => 500.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VfoConfig {
    /// Tuned frequency relative to the band center. In SSB it is the suppressed carrier.
    pub offset_hz: f64,
    pub mode: Mode,
    /// Channel bandwidth. Missing = typical value for the mode.
    pub bandwidth_hz: Option<f64>,
    /// Squelch threshold in dBFS. Missing = always open.
    pub squelch_dbfs: Option<f64>,
}

impl VfoConfig {
    pub fn new(offset_hz: f64, mode: Mode) -> Self {
        VfoConfig {
            offset_hz,
            mode,
            bandwidth_hz: None,
            squelch_dbfs: None,
        }
    }

    pub fn bandwidth_hz(&self) -> f64 {
        self.bandwidth_hz
            .unwrap_or(self.mode.default_bandwidth_hz())
    }
}

enum Detector {
    Fm {
        demod: FmDemod,
        audio: Fir<f32>,
        /// Broadcast transmissions only.
        deemphasis: Option<Deemphasis>,
        /// Broadcast transmissions only, on request.
        stereo: Option<Box<Stereo>>,
    },
    Am(AmDemod),
    /// SSB and CW: a beat oscillator brings the channel back to the audio band.
    Product {
        bfo: Nco,
        agc: Agc,
    },
}

/// Difference branch between the channels: the same filters as the sum, so the two stay
/// aligned sample by sample.
struct Stereo {
    pilot: PilotLoop,
    audio: Fir<f32>,
    deemphasis: Deemphasis,
    resampler: Resampler,
    /// Compensates the discriminator loss at 38 kHz: by measuring the frequency between two
    /// successive samples it attenuates the high components of the multiplex, and the
    /// difference would come out weaker than the sum, reducing the separation.
    gain: f32,
    /// Difference at the channel rate, before resampling.
    channel: Vec<f32>,
    /// Difference at 48 kHz of the last block.
    out: Vec<f32>,
}

/// Frequency where the DDC is tuned and, for SSB and CW, the beat oscillator frequency.
fn tuning(config: &VfoConfig) -> (f64, Option<f64>) {
    let bw = config.bandwidth_hz();
    // In SSB the whole channel lies on one side of the tuned frequency.
    match config.mode {
        Mode::Usb => (config.offset_hz + bw / 2.0, Some(bw / 2.0)),
        Mode::Lsb => (config.offset_hz - bw / 2.0, Some(-bw / 2.0)),
        Mode::Cw { pitch_hz } => (config.offset_hz, Some(pitch_hz)),
        Mode::Nfm { .. } | Mode::Wfm | Mode::Am => (config.offset_hz, None),
    }
}

pub struct Vfo {
    config: VfoConfig,
    ddc: Ddc,
    detector: Detector,
    squelch: Squelch,
    resampler: Resampler,
    channel: Vec<Cf32>,
    audio: Vec<f32>,
    /// FM discriminator output of the last block, if requested.
    mpx: Option<Vec<f32>>,
}

impl Vfo {
    /// `sample_rate` is that of the wideband input.
    pub fn new(sample_rate: f64, config: VfoConfig) -> Self {
        let bw = config.bandwidth_hz();
        let (tune, bfo_hz) = tuning(&config);
        // The wide broadcast channel already occupies much of the band: oversampling it 4x
        // would cost computation without improving anything.
        let min_rate = match config.mode {
            Mode::Wfm => 1.5 * bw,
            _ => (4.0 * bw).max(8_000.0),
        };
        let ddc = Ddc::new(sample_rate, tune, bw, min_rate);
        let rate = ddc.out_rate();
        let detector = match config.mode {
            Mode::Nfm { deviation_hz } => {
                let stop = (NFM_AUDIO_HZ * 4.0 / 3.0).min(rate * 0.49);
                Detector::Fm {
                    demod: FmDemod::new(rate, deviation_hz),
                    audio: Fir::new(&lowpass_auto(
                        NFM_AUDIO_HZ.min(stop * 0.75) / rate,
                        stop / rate,
                        60.0,
                    )),
                    deemphasis: None,
                    stereo: None,
                }
            }
            Mode::Wfm => {
                let stop = WFM_PILOT_HZ.min(rate * 0.49);
                Detector::Fm {
                    demod: FmDemod::new(rate, WFM_DEVIATION_HZ),
                    audio: Fir::new(&lowpass_auto(
                        WFM_AUDIO_HZ.min(stop * 0.75) / rate,
                        stop / rate,
                        60.0,
                    )),
                    deemphasis: Some(Deemphasis::new(rate, Deemphasis::EUROPE_S)),
                    stereo: None,
                }
            }
            Mode::Am => Detector::Am(AmDemod::new(rate)),
            Mode::Usb | Mode::Lsb | Mode::Cw { .. } => Detector::Product {
                bfo: Nco::new(bfo_hz.expect("defined for product modes"), rate),
                agc: Agc::new(rate),
            },
        };
        Vfo {
            config,
            ddc,
            detector,
            squelch: Squelch::new(rate, config.squelch_dbfs),
            resampler: Resampler::new(rate, AUDIO_RATE),
            channel: Vec::new(),
            audio: Vec::new(),
            mpx: None,
        }
    }

    /// Asks to keep, at every block, the FM discriminator output before the audio filters:
    /// for a broadcast transmission it is the multiplex, with pilot, stereo difference and
    /// RDS. It has no effect in the other modes.
    pub fn enable_mpx(&mut self) {
        if matches!(self.detector, Detector::Fm { .. }) && self.mpx.is_none() {
            self.mpx = Some(Vec::new());
        }
    }

    /// Multiplex of the last processed block, sampled at [`Vfo::channel_rate`]; ±1 at the
    /// nominal deviation. Empty if not requested with [`Vfo::enable_mpx`].
    pub fn mpx(&self) -> &[f32] {
        self.mpx.as_deref().unwrap_or(&[])
    }

    /// Asks to decode the stereo of a broadcast transmission. The output of
    /// [`Vfo::process`] stays the channel sum (mono); the difference is read with
    /// [`Vfo::stereo_difference`]. It has no effect in the other modes.
    pub fn enable_stereo(&mut self) {
        let rate = self.ddc.out_rate();
        if let Detector::Fm { stereo, .. } = &mut self.detector
            && stereo.is_none()
            && self.config.mode == Mode::Wfm
        {
            let stop = WFM_PILOT_HZ.min(rate * 0.49);
            *stereo = Some(Box::new(Stereo {
                pilot: PilotLoop::new(rate),
                audio: Fir::new(&lowpass_auto(
                    WFM_AUDIO_HZ.min(stop * 0.75) / rate,
                    stop / rate,
                    60.0,
                )),
                deemphasis: Deemphasis::new(rate, Deemphasis::EUROPE_S),
                resampler: Resampler::new(rate, AUDIO_RATE),
                gain: {
                    let x = std::f64::consts::PI * 2.0 * WFM_PILOT_HZ / rate;
                    (0.5 * x / x.sin()) as f32
                },
                channel: Vec::new(),
                out: Vec::new(),
            }));
        }
    }

    /// Difference between the channels for the audio produced by the last call to
    /// [`Vfo::process`], sample by sample: left = mono + difference, right =
    /// mono - difference. It is zero if the station is mono; empty if stereo was not
    /// requested with [`Vfo::enable_stereo`].
    pub fn stereo_difference(&self) -> &[f32] {
        match &self.detector {
            Detector::Fm {
                stereo: Some(stereo),
                ..
            } => &stereo.out,
            _ => &[],
        }
    }

    /// True when the 19 kHz pilot is present: the station transmits in stereo.
    pub fn stereo_locked(&self) -> bool {
        match &self.detector {
            Detector::Fm {
                stereo: Some(stereo),
                ..
            } => stereo.pilot.is_locked(),
            _ => false,
        }
    }

    /// Channel sample rate after conversion, before the audio.
    pub fn channel_rate(&self) -> f64 {
        self.ddc.out_rate()
    }

    pub fn config(&self) -> &VfoConfig {
        &self.config
    }

    /// Applies a new configuration in place when mode and bandwidth stay the same: the offset
    /// retunes the DDC without phase discontinuity and the squelch keeps its measured level,
    /// while filters and demodulator keep their state (no click). Returns false, changing
    /// nothing, when the processing chain differs and a new VFO is needed.
    pub fn reconfigure(&mut self, config: VfoConfig) -> bool {
        if config.mode != self.config.mode || config.bandwidth_hz() != self.config.bandwidth_hz() {
            return false;
        }
        if config.offset_hz != self.config.offset_hz {
            self.ddc.set_offset(tuning(&config).0);
        }
        if config.squelch_dbfs != self.config.squelch_dbfs {
            self.squelch.set_threshold(config.squelch_dbfs);
        }
        self.config = config;
        true
    }

    /// Mean power in the channel, in dBFS.
    pub fn level_dbfs(&self) -> f64 {
        self.squelch.level_dbfs()
    }

    pub fn squelch_open(&self) -> bool {
        self.squelch.is_open()
    }

    /// Processes a wideband block and queues the 48 kHz audio to `out`.
    /// With the squelch closed the audio is silence, so the time base stays continuous.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<f32>) {
        self.channel.clear();
        self.ddc.process(input, &mut self.channel);
        self.audio.clear();
        if let Some(mpx) = &mut self.mpx {
            mpx.clear();
        }
        if let Detector::Fm {
            stereo: Some(stereo),
            ..
        } = &mut self.detector
        {
            stereo.channel.clear();
            stereo.out.clear();
        }
        for x in &self.channel {
            let open = self.squelch.update(x.norm_sqr());
            let y = match &mut self.detector {
                Detector::Fm {
                    demod,
                    audio,
                    deemphasis,
                    stereo,
                } => {
                    let composite = demod.process(*x);
                    if let Some(mpx) = &mut self.mpx {
                        mpx.push(composite);
                    }
                    if let Some(stereo) = stereo {
                        let raw = stereo.pilot.process(composite);
                        let difference = stereo
                            .deemphasis
                            .process(stereo.gain * stereo.audio.push(raw));
                        stereo.channel.push(if open { difference } else { 0.0 });
                    }
                    let y = 0.5 * audio.push(composite);
                    match deemphasis {
                        Some(d) => d.process(y),
                        None => y,
                    }
                }
                Detector::Am(demod) => demod.process(*x),
                Detector::Product { bfo, agc } => agc.process((*x * bfo.next()).re),
            };
            self.audio.push(if open { y } else { 0.0 });
        }
        self.resampler.process(&self.audio, out);
        if let Detector::Fm {
            stereo: Some(stereo),
            ..
        } = &mut self.detector
        {
            stereo.resampler.process(&stereo.channel, &mut stereo.out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::tone_fit;
    use std::f64::consts::TAU;

    const FS: f64 = 250_000.0;

    fn carrier(freq: f64, amp: f32, n: usize) -> Vec<Cf32> {
        (0..n)
            .map(|i| Cf32::from_polar(amp, (TAU * freq * i as f64 / FS % TAU) as f32))
            .collect()
    }

    fn run(cfg: VfoConfig, x: &[Cf32]) -> Vec<f32> {
        let mut vfo = Vfo::new(FS, cfg);
        let mut out = Vec::new();
        for chunk in x.chunks(4096) {
            vfo.process(chunk, &mut out);
        }
        out
    }

    #[test]
    fn mode_names_roundtrip() {
        for name in Mode::NAMES.split(", ") {
            assert_eq!(Mode::parse(name).unwrap().name(), name);
        }
        assert!(Mode::parse("dsb").is_none());
    }

    #[test]
    fn wfm_recovers_broadcast_audio_and_removes_the_pilot() {
        // A station at +300 kHz in a 1.2 MS/s band: a 1 kHz tone at half deviation plus the
        // 19 kHz stereo pilot with its typical deviation (10%).
        let fs = 1_200_000.0;
        let (offset, tone_dev, pilot_dev) = (300_000.0, 37_500.0, 7_500.0);
        let x: Vec<Cf32> = (0..1_200_000)
            .map(|i| {
                let t = i as f64 / fs;
                let phase = TAU * offset * t
                    - tone_dev / 1000.0 * (TAU * 1000.0 * t).cos()
                    - pilot_dev / 19_000.0 * (TAU * 19_000.0 * t).cos();
                Cf32::from_polar(0.2, (phase % TAU) as f32)
            })
            .collect();
        let mut vfo = Vfo::new(fs, VfoConfig::new(offset, Mode::Wfm));
        let mut y = Vec::new();
        for chunk in x.chunks(4096) {
            vfo.process(chunk, &mut y);
        }
        assert!((y.len() as i64 - 48_000).abs() < 50);
        let fit = tone_fit(&y[12_000..], AUDIO_RATE, &[1000.0, 19_000.0]);
        // Expected amplitude: 0.5 at full deviation, half deviation, de-emphasis at 1 kHz.
        let deemph = 1.0 / (1.0 + (TAU * 1000.0 * 50e-6).powi(2)).sqrt();
        let expected = (0.25 * deemph).powi(2) / 2.0;
        assert!(
            (fit.tone_power[0] / expected - 1.0).abs() < 0.03,
            "tone power {} against {expected}",
            fit.tone_power[0]
        );
        let pilot_db = 10.0 * (fit.tone_power[1] / fit.tone_power[0]).log10();
        assert!(pilot_db < -60.0, "residual pilot at {pilot_db} dB");
        let clean = tone_fit(&y[12_000..], AUDIO_RATE, &[1000.0]);
        assert!(clean.sinad_db() > 45.0, "SINAD {}", clean.sinad_db());
    }

    /// Stereo FM station at +300 kHz in a 1.2 MS/s band: a 1 kHz tone on the left channel
    /// and a 2.5 kHz one on the right, pilot at 9%.
    fn stereo_station(left: f64, right: f64, pilot: f64, seconds: f64) -> (f64, Vec<Cf32>) {
        let fs = 1_200_000.0;
        let mut phase = 0.0f64;
        let x = (0..(seconds * fs) as usize)
            .map(|i| {
                let t = i as f64 / fs;
                let l = left * (TAU * 1000.0 * t).sin();
                let r = right * (TAU * 2500.0 * t).sin();
                let w = TAU * 19_000.0 * t;
                let mpx = (l + r) / 2.0 + (l - r) / 2.0 * (2.0 * w).sin() + pilot * w.sin();
                phase = (phase + TAU * (300_000.0 + 75_000.0 * mpx) / fs) % TAU;
                Cf32::from_polar(0.2, phase as f32)
            })
            .collect();
        (fs, x)
    }

    /// Tone amplitudes at 1 kHz and 2.5 kHz in the left and right channels.
    fn stereo_tones(fs: f64, x: &[Cf32]) -> ([f64; 2], [f64; 2], bool) {
        let mut vfo = Vfo::new(fs, VfoConfig::new(300_000.0, Mode::Wfm));
        vfo.enable_stereo();
        let (mut left, mut right, mut mono) = (Vec::new(), Vec::new(), Vec::new());
        for chunk in x.chunks(4096) {
            mono.clear();
            vfo.process(chunk, &mut mono);
            let difference = vfo.stereo_difference();
            assert_eq!(difference.len(), mono.len(), "sum and difference aligned");
            left.extend(mono.iter().zip(difference).map(|(m, s)| m + s));
            right.extend(mono.iter().zip(difference).map(|(m, s)| m - s));
        }
        let amplitudes = |y: &[f32]| {
            let fit = tone_fit(&y[y.len() / 2..], AUDIO_RATE, &[1000.0, 2500.0]);
            [
                (2.0 * fit.tone_power[0]).sqrt(),
                (2.0 * fit.tone_power[1]).sqrt(),
            ]
        };
        (amplitudes(&left), amplitudes(&right), vfo.stereo_locked())
    }

    #[test]
    fn stereo_separates_left_and_right() {
        let (fs, x) = stereo_station(0.6, 0.4, 0.09, 1.0);
        let (left, right, locked) = stereo_tones(fs, &x);
        assert!(locked);
        // Expected amplitude: 0.5 at full deviation, for the channel level and de-emphasis.
        let deemph = |hz: f64| 1.0 / (1.0 + (TAU * hz * 50e-6).powi(2)).sqrt();
        assert!(
            (left[0] / (0.3 * deemph(1000.0)) - 1.0).abs() < 0.05,
            "{left:?}"
        );
        assert!(
            (right[1] / (0.2 * deemph(2500.0)) - 1.0).abs() < 0.05,
            "{right:?}"
        );
        // Each tone sits in one channel only. The separation (32-33 dB here) is limited by
        // the 200 kHz channel, which cuts the farther sidebands of such a modulated
        // signal; the same holds for the levels, a couple of percentage points lower.
        let separation = |own: f64, leak: f64| 20.0 * (own / leak.max(1e-9)).log10();
        assert!(separation(left[0], right[0]) > 30.0, "{left:?} {right:?}");
        assert!(separation(right[1], left[1]) > 30.0, "{left:?} {right:?}");
    }

    #[test]
    fn stereo_falls_back_to_mono_without_a_pilot() {
        let (fs, x) = stereo_station(0.6, 0.4, 0.0, 0.5);
        let (left, right, locked) = stereo_tones(fs, &x);
        assert!(!locked);
        assert_eq!(left, right);
    }

    #[test]
    fn mpx_tap_exposes_the_discriminator_output() {
        // Same station as the previous test: the pilot is still in the multiplex, at 10%
        // of the nominal deviation.
        let fs = 1_200_000.0;
        let x: Vec<Cf32> = (0..600_000)
            .map(|i| {
                let t = i as f64 / fs;
                let phase = TAU * 300_000.0 * t - 7_500.0 / 19_000.0 * (TAU * 19_000.0 * t).cos();
                Cf32::from_polar(0.2, (phase % TAU) as f32)
            })
            .collect();
        let mut vfo = Vfo::new(fs, VfoConfig::new(300_000.0, Mode::Wfm));
        let mut audio = Vec::new();
        vfo.process(&x[..4096], &mut audio);
        assert!(vfo.mpx().is_empty(), "nothing is kept without a request");
        vfo.enable_mpx();
        let mut mpx = Vec::new();
        for chunk in x[4096..].chunks(4096) {
            vfo.process(chunk, &mut audio);
            mpx.extend_from_slice(vfo.mpx());
        }
        let rate = vfo.channel_rate();
        assert!((mpx.len() as f64 - (x.len() - 4096) as f64 * rate / fs).abs() < 2.0);
        let fit = tone_fit(&mpx[mpx.len() / 2..], rate, &[19_000.0]);
        let amplitude = (2.0 * fit.tone_power[0]).sqrt();
        assert!((amplitude - 0.1).abs() < 0.003, "pilot at {amplitude}");

        // In a non-FM mode the request has no effect.
        let mut am = Vfo::new(fs, VfoConfig::new(0.0, Mode::Am));
        am.enable_mpx();
        am.process(&x[..4096], &mut audio);
        assert!(am.mpx().is_empty());
    }

    #[test]
    fn ssb_turns_a_carrier_into_the_right_audio_tone() {
        // A carrier 1 kHz above the tuned frequency is a 1 kHz tone in USB;
        // in LSB the same holds for a carrier 1 kHz below.
        let x = carrier(30_000.0, 0.01, 250_000);
        for (mode, tuned) in [(Mode::Usb, 29_000.0), (Mode::Lsb, 31_000.0)] {
            let y = run(VfoConfig::new(tuned, mode), &x);
            let fit = tone_fit(&y[24_000..], AUDIO_RATE, &[1000.0]);
            assert!(
                fit.sinad_db() > 50.0,
                "{}: SINAD {}",
                mode.name(),
                fit.sinad_db()
            );
            assert!((fit.tone_power[0] - 0.125).abs() < 0.02, "AGC peak 0.5");
        }
        // The opposite sideband is suppressed: a second carrier of equal level
        // 1.5 kHz below the tuned frequency must not appear in the USB audio.
        let both: Vec<Cf32> = x
            .iter()
            .zip(carrier(27_500.0, 0.01, 250_000))
            .map(|(a, b)| *a + b)
            .collect();
        let y = run(VfoConfig::new(29_000.0, Mode::Usb), &both);
        let fit = tone_fit(&y[24_000..], AUDIO_RATE, &[1000.0, 1500.0]);
        let rejection = 10.0 * (fit.tone_power[0] / fit.tone_power[1].max(1e-30)).log10();
        assert!(
            rejection > 60.0,
            "opposite sideband rejection: {rejection} dB"
        );
    }

    #[test]
    fn cw_renders_the_carrier_at_the_pitch() {
        let y = run(
            VfoConfig::new(-40_000.0, Mode::Cw { pitch_hz: 700.0 }),
            &carrier(-40_000.0, 0.1, 250_000),
        );
        let fit = tone_fit(&y[24_000..], AUDIO_RATE, &[700.0]);
        assert!(fit.sinad_db() > 50.0, "SINAD {}", fit.sinad_db());
    }

    #[test]
    fn squelch_mutes_but_keeps_the_time_base() {
        let mut x = carrier(10_000.0, 0.001, 125_000);
        x.extend(carrier(10_000.0, 0.1, 125_000));
        let mut cfg = VfoConfig::new(10_000.0, Mode::Cw { pitch_hz: 700.0 });
        cfg.squelch_dbfs = Some(-40.0);
        let y = run(cfg, &x);
        assert!((y.len() as i64 - 48_000).abs() < 50);
        assert!(y[..23_000].iter().all(|v| *v == 0.0));
        assert!(y[30_000..].iter().any(|v| v.abs() > 0.3));
    }

    #[test]
    fn reconfigure_changes_squelch_and_offset_in_place() {
        let x = carrier(-20_000.0, 0.1, 250_000);
        let base = VfoConfig::new(-20_000.0, Mode::Cw { pitch_hz: 700.0 });
        let (first, second) = x.split_at(125_000);

        // A squelch that stays open changes nothing in the audio: the chain is not restarted.
        let mut reference = Vfo::new(250_000.0, base);
        let mut tuned = Vfo::new(250_000.0, base);
        let (mut a, mut b) = (Vec::new(), Vec::new());
        reference.process(first, &mut a);
        tuned.process(first, &mut b);
        let mut quieter = base;
        quieter.squelch_dbfs = Some(-50.0);
        assert!(tuned.reconfigure(quieter));
        assert_eq!(tuned.config().squelch_dbfs, Some(-50.0));
        reference.process(second, &mut a);
        tuned.process(second, &mut b);
        assert_eq!(a, b);

        // Moving the offset away and back retunes the same chain.
        let mut away = quieter;
        away.offset_hz = 40_000.0;
        assert!(tuned.reconfigure(away));
        let mut silent = Vec::new();
        tuned.process(second, &mut silent);
        assert!(
            silent[12_000..].iter().all(|v| *v == 0.0),
            "squelch closes off the carrier"
        );
        assert!(tuned.reconfigure(quieter));
        let mut back = Vec::new();
        tuned.process(&x, &mut back);
        let fit = tone_fit(&back[24_000..], AUDIO_RATE, &[700.0]);
        assert!(fit.sinad_db() > 50.0, "SINAD {}", fit.sinad_db());
    }

    #[test]
    fn reconfigure_refuses_a_different_chain() {
        let base = VfoConfig::new(
            0.0,
            Mode::Nfm {
                deviation_hz: 5_000.0,
            },
        );
        let mut vfo = Vfo::new(250_000.0, base);
        let mut wider = base;
        wider.bandwidth_hz = Some(25_000.0);
        assert!(!vfo.reconfigure(wider));
        assert!(!vfo.reconfigure(VfoConfig::new(0.0, Mode::Am)));
        assert_eq!(*vfo.config(), base);
    }
}
