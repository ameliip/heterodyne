//! VFO: a complete virtual receiver, from the wideband signal to 48 kHz audio.
//!
//! Several VFOs can process the same input block: that is how several channels are heard or
//! decoded at the same time.

use heterodyne_core::Cf32;

use crate::AUDIO_RATE;
use crate::agc::{Agc, Squelch};
use crate::ddc::Ddc;
use crate::demod::{AmDemod, Deemphasis, FmDemod};
use crate::denoise::NrConfig;
use crate::fir::{Fir, lowpass_auto};
use crate::nco::Nco;
use crate::notch::AutoNotch;
use crate::nr_stage::NrStage;
use crate::resample::Resampler;
use crate::stereo::PilotLoop;
use crate::voice::{NoiseBlanker, VoiceChain, VoiceConfig};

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

    /// Edges of the received channel, as offsets from the band center: above the carrier in
    /// USB, below it in LSB, centered on it otherwise.
    pub fn edges_hz(&self) -> (f64, f64) {
        let bw = self.bandwidth_hz();
        match self.mode {
            Mode::Usb => (self.offset_hz, self.offset_hz + bw),
            Mode::Lsb => (self.offset_hz - bw, self.offset_hz),
            _ => (self.offset_hz - bw / 2.0, self.offset_hz + bw / 2.0),
        }
    }

    /// The whole channel lies inside the band sampled at `sample_rate`.
    pub fn fits(&self, sample_rate: f64) -> bool {
        let half = sample_rate / 2.0;
        let (lo, hi) = self.edges_hz();
        lo >= -half && hi <= half
    }

    /// The same VFO with the channel narrowed, if needed, to at most
    /// [`MAX_BANDWIDTH_FRACTION`] of `sample_rate`: a wider channel cannot be filtered.
    pub fn fitted_to(mut self, sample_rate: f64) -> Self {
        let max = MAX_BANDWIDTH_FRACTION * sample_rate;
        if self.bandwidth_hz() > max {
            self.bandwidth_hz = Some(max);
        }
        self
    }
}

/// Widest channel a VFO can have, as a fraction of the input sample rate.
pub const MAX_BANDWIDTH_FRACTION: f64 = 0.8;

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
    /// Voice processing of the audio to listen to; off unless set with [`Vfo::set_voice`].
    voice: VoiceConfig,
    chain: Option<VoiceChain>,
    blanker: Option<NoiseBlanker>,
    /// Noise reduction of the 48 kHz audio, before the limiter; absent until
    /// [`Vfo::set_noise_reduction`] is called (then it stays, to keep its history).
    nr: Option<NrStage>,
    nr_in: Vec<f32>,
    /// Automatic narrow-line notch on the channel IQ, before the demodulator.
    auto_notch: Option<AutoNotch>,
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
            voice: VoiceConfig::OFF,
            chain: None,
            blanker: None,
            nr: None,
            nr_in: Vec::new(),
            auto_notch: None,
        }
    }

    /// Enables or disables the automatic notch of stable narrow carriers in the channel IQ.
    /// It works only in NFM and before the discriminator; changing it does not restart the VFO.
    pub fn set_auto_notch(&mut self, enabled: bool) {
        if !enabled || !matches!(self.config.mode, Mode::Nfm { .. }) {
            self.auto_notch = None;
            return;
        }
        if self.auto_notch.is_none() {
            self.auto_notch = Some(AutoNotch::new(
                self.ddc.out_rate(),
                self.config.bandwidth_hz(),
            ));
        }
    }

    /// True while the automatic notch is active.
    pub fn auto_notch(&self) -> bool {
        self.auto_notch.is_some()
    }

    /// Number of narrow lines currently being notched.
    pub fn auto_notch_lines(&self) -> usize {
        self.auto_notch.as_ref().map_or(0, AutoNotch::line_count)
    }

    /// Frequencies of the lines currently being notched, in Hz from the channel center.
    pub fn auto_notch_frequencies_hz(&self) -> Vec<f64> {
        self.auto_notch
            .as_ref()
            .map(AutoNotch::line_frequencies_hz)
            .unwrap_or_default()
    }

    /// Sets the noise reduction of the audio (`None` = off). It works on the 48 kHz audio
    /// before the limiter of the voice processing, so the peaks it raises are limited too.
    /// The level changes in place, keeping the noise estimate; a new method is crossfaded in
    /// without a hole (see [`NrStage`]). In WFM it is always off. Until the first call the
    /// audio is exactly as without it.
    pub fn set_noise_reduction(&mut self, config: Option<NrConfig>) {
        if self.config.mode == Mode::Wfm {
            self.nr = None;
            return;
        }
        match &mut self.nr {
            Some(stage) => stage.set(config),
            None => self.nr = Some(NrStage::new(AUDIO_RATE, config)),
        }
    }

    /// Noise reduction in use.
    pub fn noise_reduction(&self) -> Option<NrConfig> {
        self.nr.as_ref().and_then(NrStage::config)
    }

    /// How much later than without noise reduction the audio can still carry sound after the
    /// squelch closes, in seconds; 0 when off.
    pub fn noise_reduction_lag_s(&self) -> f64 {
        self.nr
            .as_ref()
            .map_or(0.0, |nr| nr.lag_samples() as f64 / AUDIO_RATE)
    }

    /// Mean change of level from the noise reduction, in dB; `None` when off.
    pub fn noise_reduction_db(&self) -> Option<f64> {
        self.nr.as_ref().and_then(NrStage::attenuation_db)
    }

    /// Sets the voice processing of the audio (band-pass, de-emphasis, noise blanker, AGC,
    /// limiter, squelch tail). It changes only what [`Vfo::process`] returns: the multiplex
    /// and the stereo difference stay as they are. In WFM it is always off. Setting the same
    /// configuration again changes nothing. A different one keeps what does not change: the
    /// squelch tail (the audio has no hole), the AGC and the noise blanker, whose threshold
    /// changes in place; only the filters switched on start from rest.
    pub fn set_voice(&mut self, voice: VoiceConfig) {
        let voice = if self.config.mode == Mode::Wfm {
            VoiceConfig::OFF
        } else {
            voice
        };
        if voice == self.voice {
            return;
        }
        let rate = self.ddc.out_rate();
        self.chain = match self.chain.take() {
            _ if voice.is_off() => None,
            Some(mut chain) => {
                chain.reconfigure(rate, &self.voice, &voice);
                Some(chain)
            }
            None => Some(VoiceChain::new(rate, &voice)),
        };
        let old_width = self.voice.noise_blanker.map(|nb| nb.width_us);
        self.blanker = match (self.blanker.take(), voice.noise_blanker) {
            (_, None) => None,
            (Some(mut blanker), Some(nb)) if old_width == Some(nb.width_us) => {
                blanker.set_threshold_db(nb.threshold_db);
                Some(blanker)
            }
            (_, Some(nb)) => Some(NoiseBlanker::new(rate, nb)),
        };
        self.voice = voice;
    }

    /// Voice processing in use.
    pub fn voice(&self) -> &VoiceConfig {
        &self.voice
    }

    /// Fraction of the channel samples blanked by the noise blanker; zero when it is off.
    pub fn blanked_fraction(&self) -> f64 {
        self.blanker
            .as_ref()
            .map_or(0.0, NoiseBlanker::blanked_fraction)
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
            if let Some(notch) = &mut self.auto_notch {
                notch.reset();
            }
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
        match &mut self.blanker {
            Some(nb) => self
                .ddc
                .process_with(input, &mut self.channel, |x| nb.process(x)),
            None => self.ddc.process(input, &mut self.channel),
        }
        if let Some(notch) = &mut self.auto_notch {
            notch.process(&mut self.channel);
        }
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
            self.audio.push(match &mut self.chain {
                Some(chain) => chain.process(y, open),
                None if open => y,
                None => 0.0,
            });
        }
        let start = out.len();
        self.resampler.process(&self.audio, out);
        if let Some(nr) = &mut self.nr {
            self.nr_in.clear();
            self.nr_in.extend_from_slice(&out[start..]);
            out.truncate(start);
            nr.process(&self.nr_in, out);
        }
        if let Some(chain) = &self.chain {
            chain.finish(&mut out[start..]);
        }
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

    fn config(offset_hz: f64, mode: Mode, bandwidth_hz: f64) -> VfoConfig {
        VfoConfig {
            bandwidth_hz: Some(bandwidth_hz),
            ..VfoConfig::new(offset_hz, mode)
        }
    }

    #[test]
    fn channel_edges_follow_the_sideband() {
        assert_eq!(
            config(1_000.0, Mode::Usb, 3_000.0).edges_hz(),
            (1_000.0, 4_000.0)
        );
        assert_eq!(
            config(1_000.0, Mode::Lsb, 3_000.0).edges_hz(),
            (-2_000.0, 1_000.0)
        );
        assert_eq!(
            config(1_000.0, Mode::Am, 10_000.0).edges_hz(),
            (-4_000.0, 6_000.0)
        );
        let nfm = Mode::Nfm {
            deviation_hz: 2_500.0,
        };
        assert_eq!(
            config(-500.0, nfm, 12_500.0).edges_hz(),
            (-6_750.0, 5_750.0)
        );
    }

    #[test]
    fn a_vfo_fits_only_with_its_whole_channel_inside_the_band() {
        let nfm = Mode::Nfm {
            deviation_hz: 5_000.0,
        };
        // 250 kS/s: the band is ±125 kHz.
        assert!(config(112_500.0, nfm, 25_000.0).fits(250_000.0));
        assert!(!config(112_501.0, nfm, 25_000.0).fits(250_000.0));
        assert!(config(-112_500.0, nfm, 25_000.0).fits(250_000.0));
        assert!(!config(-112_501.0, nfm, 25_000.0).fits(250_000.0));
        // 475 kHz from the center: inside at 1.024 MS/s, outside at 250 kS/s.
        assert!(config(475_000.0, nfm, 25_000.0).fits(1_024_000.0));
        assert!(!config(475_000.0, nfm, 25_000.0).fits(250_000.0));
        // USB occupies only the upper side.
        assert!(config(122_000.0, Mode::Usb, 3_000.0).fits(250_000.0));
        assert!(!config(122_001.0, Mode::Usb, 3_000.0).fits(250_000.0));
        assert!(config(-122_000.0, Mode::Lsb, 3_000.0).fits(250_000.0));
        assert!(!config(-122_001.0, Mode::Lsb, 3_000.0).fits(250_000.0));
    }

    #[test]
    fn a_channel_too_wide_for_the_rate_is_narrowed() {
        let wide = config(0.0, Mode::Wfm, 250_000.0);
        assert_eq!(wide.fitted_to(250_000.0).bandwidth_hz(), 200_000.0);
        assert_eq!(wide.fitted_to(2_400_000.0), wide);
        // Exactly at the limit it stays as it is.
        let edge = config(0.0, Mode::Wfm, 200_000.0);
        assert_eq!(edge.fitted_to(250_000.0), edge);
        // A narrowed WFM VFO can be built at 250 kS/s.
        let mut out = Vec::new();
        Vfo::new(250_000.0, wide.fitted_to(250_000.0)).process(&[Cf32::default(); 1_000], &mut out);
    }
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

    /// NFM station at -20 kHz: a voice tone at `deviation`, plus an 88.5 Hz CTCSS tone at 15%
    /// of the nominal 2.5 kHz deviation.
    fn nfm_with_ctcss(voice_dev: f64, n: usize) -> Vec<Cf32> {
        (0..n)
            .map(|i| {
                let t = i as f64 / FS;
                let phase = TAU * -20_000.0 * t
                    - voice_dev / 1000.0 * (TAU * 1000.0 * t).cos()
                    - 375.0 / 88.5 * (TAU * 88.5 * t).cos();
                Cf32::from_polar(0.1, (phase % TAU) as f32)
            })
            .collect()
    }

    fn nfm_config() -> VfoConfig {
        VfoConfig::new(
            -20_000.0,
            Mode::Nfm {
                deviation_hz: 2_500.0,
            },
        )
    }

    fn run_voice(cfg: VfoConfig, voice: VoiceConfig, x: &[Cf32]) -> Vec<f32> {
        let mut vfo = Vfo::new(FS, cfg);
        vfo.set_voice(voice);
        let mut out = Vec::new();
        for chunk in x.chunks(4096) {
            vfo.process(chunk, &mut out);
        }
        out
    }

    #[test]
    fn voice_filters_remove_the_ctcss_and_keep_the_voice() {
        let x = nfm_with_ctcss(2_500.0, 500_000);
        let cfg = nfm_config();
        let ratio_db = |y: &[f32]| {
            let fit = tone_fit(&y[48_000..], AUDIO_RATE, &[1000.0, 88.5]);
            10.0 * (fit.tone_power[1] / fit.tone_power[0]).log10()
        };
        let plain = run(cfg, &x);
        let filtered = run_voice(cfg, VoiceConfig::for_mode(cfg.mode, 12_500.0), &x);
        assert_eq!(plain.len(), filtered.len(), "same time base");
        let (before, after) = (ratio_db(&plain), ratio_db(&filtered));
        assert!(before > -20.0, "CTCSS without the filter at {before:.1} dB");
        assert!(after < before - 25.0, "CTCSS {before:.1} -> {after:.1} dB");
        // The voice tone at nominal deviation comes out at -3 dBFS.
        let fit = tone_fit(&filtered[48_000..], AUDIO_RATE, &[1000.0, 88.5]);
        let amplitude = (2.0 * fit.tone_power[0]).sqrt();
        assert!((amplitude - 0.708).abs() < 0.03, "voice at {amplitude}");
        assert!(fit.sinad_db() > 40.0, "SINAD {}", fit.sinad_db());
    }

    #[test]
    fn overdeviation_is_not_clipped_with_the_voice_filters() {
        // Twice the nominal deviation: ±1 at the discriminator, beyond full scale once
        // de-emphasized at low frequencies.
        let x = nfm_with_ctcss(5_000.0, 250_000);
        let cfg = nfm_config();
        let plain = run(cfg, &x);
        assert!(plain.iter().any(|v| v.abs() > 0.95), "close to full scale");
        let y = run_voice(cfg, VoiceConfig::for_mode(cfg.mode, 12_500.0), &x);
        assert!(y.iter().all(|v| v.abs() < 1.0));
        let peak = y[24_000..].iter().fold(0f32, |a, v| a.max(v.abs()));
        assert!((peak - 0.708).abs() < 0.05, "peak {peak}");
    }

    #[test]
    fn auto_notch_removes_an_in_channel_carrier_before_the_discriminator() {
        // Two close carriers (a comb pair) beat inside the NFM channel, making a 1335 Hz
        // discriminator tone. Notching both leaves no signal and no tone.
        let cfg = nfm_config();
        let mut x = carrier(-24_016.0, 0.1, 250_000);
        for (s, add) in x.iter_mut().zip(carrier(-22_681.0, 0.1, 250_000)) {
            *s += add;
        }
        let plain = run(cfg, &x);
        let mut vfo = Vfo::new(FS, cfg);
        vfo.set_auto_notch(true);
        assert!(vfo.auto_notch());
        let mut cleaned = Vec::new();
        for chunk in x.chunks(4096) {
            vfo.process(chunk, &mut cleaned);
        }
        assert_eq!(vfo.auto_notch_lines(), 2);
        let frequencies = vfo.auto_notch_frequencies_hz();
        assert!((frequencies[0] + 4_016.0).abs() < 50.0, "{frequencies:?}");
        assert!((frequencies[1] + 2_681.0).abs() < 50.0, "{frequencies:?}");
        let tone = |y: &[f32]| tone_fit(&y[24_000..], AUDIO_RATE, &[1_335.0]).tone_power[0];
        let (before, after) = (tone(&plain), tone(&cleaned));
        let drop_db = 10.0 * (after / before).log10();
        assert!(
            drop_db < -20.0,
            "only {drop_db:.1} dB ({before} -> {after})"
        );

        // Turning it off clears the tracks; it is only available in NFM.
        vfo.set_auto_notch(false);
        assert!(!vfo.auto_notch());
        assert_eq!(vfo.auto_notch_lines(), 0);
        let mut am = Vfo::new(FS, VfoConfig::new(0.0, Mode::Am));
        am.set_auto_notch(true);
        assert!(!am.auto_notch());
    }

    #[test]
    fn squelch_tail_hides_the_noise_after_the_carrier_drops() {
        // NFM carrier for 1 s, then only noise: the discriminator outputs loud noise until
        // the squelch closes.
        let mut state = 7u64;
        let mut gauss = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            ((state >> 11) as f64 / (1u64 << 53) as f64 - 0.5) as f32
        };
        let n = 375_000;
        let carrier = nfm_with_ctcss(2_500.0, 250_000);
        let x: Vec<Cf32> = (0..n)
            .map(|i| {
                let noise = Cf32::new(gauss(), gauss()) * 0.003;
                carrier.get(i).copied().unwrap_or_default() + noise
            })
            .collect();
        let mut cfg = nfm_config();
        cfg.squelch_dbfs = Some(-45.0);
        let energy_after_drop = |y: &[f32], delay_s: f64| {
            let from = ((1.0 + delay_s) * AUDIO_RATE) as usize;
            let tail = &y[from..];
            let p = tail.iter().map(|v| (v * v) as f64).sum::<f64>() / tail.len() as f64;
            10.0 * p.max(1e-30).log10()
        };
        let hard = run(cfg, &x);
        let mut voice = VoiceConfig::for_mode(cfg.mode, 12_500.0);
        let soft = run_voice(cfg, voice, &x);
        assert!(
            energy_after_drop(&hard, 0.0) > -40.0,
            "noise burst without the tail"
        );
        let db = energy_after_drop(&soft, crate::voice::SQUELCH_TAIL_S);
        assert!(db < -60.0, "energy after the closing {db:.1} dBFS");
        // The fades leave no click: no step larger than the tone's own.
        let (at, step) = soft
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .enumerate()
            .fold((0, 0f32), |a, (i, d)| if d > a.1 { (i, d) } else { a });
        assert!(step < 0.15, "largest step {step} at {at}");
        // The tail alone does the job, without the other filters.
        voice = VoiceConfig {
            squelch_tail: true,
            ..VoiceConfig::OFF
        };
        let tail_only = run_voice(cfg, voice, &x);
        assert!(energy_after_drop(&tail_only, crate::voice::SQUELCH_TAIL_S) < -60.0);
    }

    #[test]
    fn voice_settings_leave_wfm_and_the_decoder_taps_alone() {
        let x = nfm_with_ctcss(2_500.0, 100_000);
        let mut wfm = Vfo::new(FS, VfoConfig::new(-20_000.0, Mode::Wfm));
        wfm.set_voice(VoiceConfig::for_mode(Mode::Am, 10_000.0));
        assert!(wfm.voice().is_off());

        // The discriminator tap is identical with and without the voice filters.
        let cfg = nfm_config();
        let (mut a, mut b) = (Vfo::new(FS, cfg), Vfo::new(FS, cfg));
        let mut voice = VoiceConfig::for_mode(cfg.mode, 12_500.0);
        voice.noise_blanker = None;
        b.set_voice(voice);
        a.enable_mpx();
        b.enable_mpx();
        let mut audio = Vec::new();
        for chunk in x.chunks(4096) {
            a.process(chunk, &mut audio);
            b.process(chunk, &mut audio);
            assert_eq!(a.mpx(), b.mpx());
        }
        // Back to off: once the resampler history is flushed the audio is again exactly
        // the plain one.
        b.set_voice(VoiceConfig::OFF);
        assert!(b.voice().is_off());
        let (mut ya, mut yb) = (Vec::new(), Vec::new());
        for chunk in x.chunks(4096).take(3) {
            ya.clear();
            yb.clear();
            a.process(chunk, &mut ya);
            b.process(chunk, &mut yb);
        }
        assert_eq!(ya, yb);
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

    /// 25 ms of wideband samples: the block the app engine processes at a time.
    const BLOCK: usize = (FS / 40.0) as usize;

    /// Longest run of consecutive samples quieter than `floor`.
    fn longest_quiet_run(y: &[f32], floor: f32) -> usize {
        let (mut best, mut run) = (0, 0);
        for v in y {
            run = if v.abs() < floor { run + 1 } else { 0 };
            best = best.max(run);
        }
        best
    }

    #[test]
    fn changing_the_voice_settings_leaves_no_hole_in_the_audio() {
        let x = nfm_with_ctcss(2_500.0, 500_000);
        let cfg = nfm_config();
        let on = VoiceConfig::for_mode(cfg.mode, 12_500.0);
        let filter_off = VoiceConfig {
            highpass_hz: None,
            lowpass_hz: None,
            deemphasis_us: None,
            ..on
        };
        let nb = |threshold_db| VoiceConfig {
            noise_blanker: Some(crate::voice::NoiseBlankerConfig {
                threshold_db,
                ..Default::default()
            }),
            ..on
        };
        let mut vfo = Vfo::new(FS, cfg);
        vfo.set_voice(on);
        let mut out = Vec::new();
        for (index, chunk) in x.chunks(BLOCK).enumerate() {
            match index {
                20 => vfo.set_voice(filter_off),
                30 => vfo.set_voice(on),
                40 => vfo.set_voice(nb(10.0)),
                50 => vfo.set_voice(nb(15.0)),
                60 => vfo.set_voice(on),
                _ => {}
            }
            vfo.process(chunk, &mut out);
        }
        assert_eq!(*vfo.voice(), on);
        // Restarting the squelch tail would put 50 ms of silence (2400 samples) in the audio.
        let run = longest_quiet_run(&out[9_600..], 1e-3);
        assert!(run < 8, "{run} quiet samples in a row");
    }

    #[test]
    fn the_noise_blanker_threshold_changes_in_place() {
        let cfg = nfm_config();
        let mut x = nfm_with_ctcss(2_500.0, 100_000);
        for i in (1_000..x.len()).step_by(2_500) {
            x[i] *= 30.0;
        }
        let with_nb = |threshold_db, width_us| VoiceConfig {
            noise_blanker: Some(crate::voice::NoiseBlankerConfig {
                threshold_db,
                width_us,
            }),
            ..VoiceConfig::for_mode(cfg.mode, 12_500.0)
        };
        let mut vfo = Vfo::new(FS, cfg);
        vfo.set_voice(with_nb(10.0, 50.0));
        let mut out = Vec::new();
        for chunk in x.chunks(BLOCK) {
            vfo.process(chunk, &mut out);
        }
        let blanked = vfo.blanked_fraction();
        assert!(blanked > 0.0);
        // Same blanker: its counters are still there.
        vfo.set_voice(with_nb(14.0, 50.0));
        assert_eq!(vfo.blanked_fraction(), blanked);
        // Another window needs another delay line: a new blanker.
        vfo.set_voice(with_nb(14.0, 80.0));
        assert_eq!(vfo.blanked_fraction(), 0.0);
        vfo.set_voice(VoiceConfig::for_mode(cfg.mode, 12_500.0));
        assert_eq!(vfo.blanked_fraction(), 0.0);
    }

    #[test]
    fn audio_ends_within_one_block_after_the_squelch_closes() {
        // What "skip silence" relies on: the squelch tail delays the opening, not the closing.
        // After closing only the 5 ms fade remains, at most in the next 25 ms block.
        let mut state = 11u64;
        let mut gauss = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            ((state >> 11) as f64 / (1u64 << 53) as f64 - 0.5) as f32
        };
        let carrier = nfm_with_ctcss(2_500.0, 250_000);
        let x: Vec<Cf32> = (0..500_000)
            .map(|i| {
                let noise = Cf32::new(gauss(), gauss()) * 0.003;
                carrier.get(i).copied().unwrap_or_default() + noise
            })
            .collect();
        let mut cfg = nfm_config();
        cfg.squelch_dbfs = Some(-45.0);
        let mut vfo = Vfo::new(FS, cfg);
        vfo.set_voice(VoiceConfig::for_mode(cfg.mode, 12_500.0));
        let mut blocks = Vec::new();
        for chunk in x.chunks(BLOCK) {
            let mut out = Vec::new();
            vfo.process(chunk, &mut out);
            blocks.push((vfo.squelch_open(), out));
        }
        let opened = blocks.iter().position(|(open, _)| *open).expect("opens");
        let closed = opened
            + blocks[opened..]
                .iter()
                .position(|(open, _)| !*open)
                .expect("closes");
        assert!(
            blocks[closed..].iter().all(|(open, _)| !*open),
            "stays closed"
        );
        let peak = |from: usize, to: usize| {
            blocks[from..to]
                .iter()
                .flat_map(|(_, out)| out)
                .fold(0f32, |a, v| a.max(v.abs()))
        };
        assert!(peak(closed - 4, closed) > 0.3, "voice before the closing");
        assert!(peak(closed + 2, blocks.len()) < 1e-6, "silence afterwards");
    }

    /// Complex white noise, deterministic.
    fn complex_noise(n: usize, rms: f32, seed: u64) -> Vec<Cf32> {
        let mut state = seed.max(1);
        let mut uni = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            ((state >> 11) as f64 / (1u64 << 53) as f64 - 0.5) as f32
        };
        (0..n)
            .map(|_| Cf32::new(uni(), uni()) * (rms * 12f32.sqrt() / 2f32.sqrt()))
            .collect()
    }

    /// AM station at -20 kHz, deeply modulated by two tones keyed like syllables, in noise.
    fn am_syllables(n: usize, depth: f64) -> Vec<Cf32> {
        let noise = complex_noise(n, 0.004, 7);
        (0..n)
            .map(|i| {
                let t = i as f64 / FS;
                let on = (t / 0.5).fract() < 0.6;
                let m = if on {
                    depth * 0.5 * ((TAU * 800.0 * t).sin() + (TAU * 1500.0 * t).sin())
                } else {
                    0.0
                };
                let phase = (-TAU * 20_000.0 * t) % TAU;
                Cf32::from_polar((0.05 * (1.0 + m)) as f32, phase as f32) + noise[i]
            })
            .collect()
    }

    fn am_config() -> VfoConfig {
        let mut cfg = VfoConfig::new(-20_000.0, Mode::Am);
        cfg.bandwidth_hz = Some(10_000.0);
        cfg
    }

    fn nr(method: crate::denoise::NrMethod) -> Option<NrConfig> {
        Some(NrConfig {
            method,
            level_db: 15.0,
        })
    }

    #[test]
    fn noise_reduction_goes_before_the_limiter() {
        use crate::denoise::NrMethod;
        let cfg = am_config();
        let x = am_syllables(750_000, 1.0);
        for method in [NrMethod::Spectral, NrMethod::Rnnoise] {
            let mut vfo = Vfo::new(FS, cfg);
            vfo.set_voice(VoiceConfig::for_mode(cfg.mode, 10_000.0));
            vfo.set_noise_reduction(nr(method));
            assert_eq!(vfo.noise_reduction(), nr(method));
            let mut y = Vec::new();
            for chunk in x.chunks(BLOCK) {
                vfo.process(chunk, &mut y);
            }
            // The limiter never reaches full scale: nothing is clipped at 16 bits.
            let peak = y.iter().fold(0f32, |a, v| a.max(v.abs()));
            assert!(peak < 0.9998, "{method:?}: peak {peak}");
            assert!(peak > 0.5, "{method:?}: audio there, peak {peak}");
            assert!(vfo.noise_reduction_db().is_some());
        }
    }

    #[test]
    fn noise_reduction_stays_off_in_wfm_and_until_asked() {
        let mut wfm = Vfo::new(FS, VfoConfig::new(0.0, Mode::Wfm));
        wfm.set_noise_reduction(nr(crate::denoise::NrMethod::Spectral));
        assert_eq!(wfm.noise_reduction(), None);
        assert_eq!(wfm.noise_reduction_lag_s(), 0.0);
        // Asked off: the audio is the same as never asked.
        let cfg = am_config();
        let x = am_syllables(100_000, 0.8);
        let mut a = Vfo::new(FS, cfg);
        let mut b = Vfo::new(FS, cfg);
        let voice = VoiceConfig::for_mode(cfg.mode, 10_000.0);
        a.set_voice(voice);
        b.set_voice(voice);
        b.set_noise_reduction(None);
        let (mut ya, mut yb) = (Vec::new(), Vec::new());
        for chunk in x.chunks(BLOCK) {
            a.process(chunk, &mut ya);
            b.process(chunk, &mut yb);
        }
        assert_eq!(ya, yb);
    }

    #[test]
    fn switching_noise_reduction_in_the_vfo_leaves_no_hole() {
        use crate::denoise::NrMethod;
        // A steady AM tone, squelch open: any hole would be a quiet run.
        let cfg = am_config();
        let noise = complex_noise(1_000_000, 0.002, 3);
        let x: Vec<Cf32> = (0..1_000_000)
            .map(|i| {
                let t = i as f64 / FS;
                let m = 0.6 * (TAU * 700.0 * t).sin();
                let phase = (-TAU * 20_000.0 * t) % TAU;
                Cf32::from_polar((0.05 * (1.0 + m)) as f32, phase as f32) + noise[i]
            })
            .collect();
        let mut vfo = Vfo::new(FS, cfg);
        vfo.set_voice(VoiceConfig::for_mode(cfg.mode, 10_000.0));
        vfo.set_noise_reduction(None);
        let mut out = Vec::new();
        for (i, chunk) in x.chunks(BLOCK).enumerate() {
            match i {
                30 => vfo.set_noise_reduction(nr(NrMethod::Spectral)),
                50 => vfo.set_noise_reduction(Some(NrConfig {
                    method: NrMethod::Spectral,
                    level_db: 30.0,
                })),
                70 => vfo.set_noise_reduction(nr(NrMethod::Rnnoise)),
                90 => vfo.set_noise_reduction(None),
                110 => vfo.set_noise_reduction(nr(NrMethod::Rnnoise)),
                130 => vfo.set_noise_reduction(nr(NrMethod::Spectral)),
                _ => {}
            }
            vfo.process(chunk, &mut out);
        }
        let run = longest_quiet_run(&out[24_000..], 1e-3);
        assert!(run < 8, "{run} quiet samples in a row");
    }

    #[test]
    fn audio_ends_within_the_lag_with_noise_reduction() {
        use crate::denoise::NrMethod;
        // The rule of "skip silence": after the closing block, the fade of the squelch tail
        // (5 ms) and the lag of the noise reduction, in 25 ms blocks, rounded up.
        let carrier = nfm_with_ctcss(2_500.0, 250_000);
        let noise = complex_noise(500_000, 0.0017, 11);
        let x: Vec<Cf32> = (0..500_000)
            .map(|i| carrier.get(i).copied().unwrap_or_default() + noise[i])
            .collect();
        let mut cfg = nfm_config();
        cfg.squelch_dbfs = Some(-45.0);
        for (method, lag_s, after) in [
            (NrMethod::Spectral, 0.048, 4),
            (NrMethod::Rnnoise, 0.020, 3),
        ] {
            let mut vfo = Vfo::new(FS, cfg);
            vfo.set_voice(VoiceConfig::for_mode(cfg.mode, 12_500.0));
            vfo.set_noise_reduction(nr(method));
            assert!((vfo.noise_reduction_lag_s() - lag_s).abs() < 1e-9);
            let mut blocks = Vec::new();
            for chunk in x.chunks(BLOCK) {
                let mut out = Vec::new();
                vfo.process(chunk, &mut out);
                blocks.push((vfo.squelch_open(), out));
            }
            let opened = blocks.iter().position(|(open, _)| *open).expect("opens");
            let closed = opened
                + blocks[opened..]
                    .iter()
                    .position(|(open, _)| !*open)
                    .expect("closes");
            let peak = |from: usize, to: usize| {
                blocks[from..to]
                    .iter()
                    .flat_map(|(_, out)| out)
                    .fold(0f32, |a, v| a.max(v.abs()))
            };
            assert!(peak(closed - 4, closed) > 0.1, "{method:?}: voice before");
            assert!(
                peak(closed + after, blocks.len()) < 1e-6,
                "{method:?}: silence from block {after} after the closing"
            );
        }
    }
}
