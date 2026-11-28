//! Filters for listening to analog voice: voice band-pass, NFM de-emphasis, noise blanker,
//! AGC with headroom, soft limiter and squelch tail.
//!
//! They act only on the audio to listen to or to record. The taps read by the decoders (the
//! FM multiplex of the RDS, the discriminator audio, the wideband IQ) come before them and
//! never change.

use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

use heterodyne_core::Cf32;

use crate::demod::Deemphasis;
use crate::vfo::Mode;

/// NFM de-emphasis time constant (6 dB per octave above 212 Hz).
pub const NFM_DEEMPHASIS_US: f64 = 750.0;
/// Frequency where the de-emphasis has unity gain: the perceived volume does not drop.
pub const DEEMPHASIS_REFERENCE_HZ: f64 = 1_000.0;
/// Default high-pass cut-off in NFM: removes the CTCSS tones (67-254 Hz) and the DCS.
pub const NFM_HIGHPASS_HZ: f64 = 300.0;
/// Default high-pass cut-off in AM.
pub const AM_HIGHPASS_HZ: f64 = 100.0;
/// Default low-pass cut-off in NFM.
pub const NFM_LOWPASS_HZ: f64 = 3_000.0;
/// Upper limit of the default AM low-pass (otherwise half the channel bandwidth).
pub const AM_LOWPASS_MAX_HZ: f64 = 4_500.0;
/// Order of the Butterworth high-pass (4 biquads).
pub const HIGHPASS_ORDER: usize = 8;
/// Order of the Butterworth low-pass (3 biquads).
pub const LOWPASS_ORDER: usize = 6;
/// Default noise blanker threshold above the mean power.
pub const NB_THRESHOLD_DB: f64 = 10.0;
/// Default noise blanker window, before and after each impulse.
pub const NB_WIDTH_US: f64 = 50.0;
/// Time constant of the mean power seen by the noise blanker.
const NB_MEAN_S: f64 = 0.020;
/// A detection longer than this is a new signal level, not an impulse: the mean jumps to it.
const NB_MAX_RUN_S: f64 = 0.001;
/// AGC peak target, in dBFS.
pub const AGC_TARGET_DBFS: f64 = -3.0;
/// Maximum AGC gain in NFM and in AM, in dB.
pub const NFM_AGC_MAX_GAIN_DB: f64 = 6.0;
pub const AM_AGC_MAX_GAIN_DB: f64 = 12.0;
/// Averaging of the audio power seen by the AGC, and speed of the gain going down and up.
const AGC_POWER_S: f64 = 0.025;
const AGC_ATTACK_S: f64 = 0.010;
const AGC_RELEASE_S: f64 = 0.5;
/// Above this amplitude the soft limiter starts to compress; it never reaches 1.0.
pub const LIMITER_KNEE: f32 = 0.75;
/// Audio delay that lets the squelch decide before the audio is heard.
pub const SQUELCH_TAIL_S: f64 = 0.050;
/// Fade-in and fade-out of the squelch, against clicks.
pub const SQUELCH_FADE_S: f64 = 0.005;

/// Noise blanker settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NoiseBlankerConfig {
    /// How far above the mean power a sample must be to count as an impulse.
    pub threshold_db: f64,
    /// Samples blanked before and after the impulse, in µs.
    pub width_us: f64,
}

impl Default for NoiseBlankerConfig {
    fn default() -> Self {
        NoiseBlankerConfig {
            threshold_db: NB_THRESHOLD_DB,
            width_us: NB_WIDTH_US,
        }
    }
}

/// Voice processing of a VFO. [`VoiceConfig::OFF`] leaves the audio exactly as the
/// demodulator produces it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoiceConfig {
    /// High-pass cut-off in Hz (Butterworth, 8th order). Missing = off.
    pub highpass_hz: Option<f64>,
    /// Low-pass cut-off in Hz (Butterworth, 6th order). Missing = off.
    pub lowpass_hz: Option<f64>,
    /// First-order de-emphasis time constant in µs, unity gain at 1 kHz. Missing = off.
    pub deemphasis_us: Option<f64>,
    /// Noise blanker on the channel IQ, before the demodulator. Missing = off.
    pub noise_blanker: Option<NoiseBlankerConfig>,
    /// AGC with peak at -3 dBFS and this maximum gain in dB. Missing = off.
    pub agc_max_gain_db: Option<f64>,
    /// Soft limiter on the 48 kHz output: the audio never reaches full scale.
    pub limiter: bool,
    /// Delayed audio and faded squelch: the noise burst at the end of a transmission is not
    /// heard, and opening and closing do not click.
    pub squelch_tail: bool,
}

impl VoiceConfig {
    pub const OFF: VoiceConfig = VoiceConfig {
        highpass_hz: None,
        lowpass_hz: None,
        deemphasis_us: None,
        noise_blanker: None,
        agc_max_gain_db: None,
        limiter: false,
        squelch_tail: false,
    };

    /// Recommended values for a mode. The noise blanker is always off: it is only an option.
    /// In WFM everything is off.
    pub fn for_mode(mode: Mode, bandwidth_hz: f64) -> VoiceConfig {
        match mode {
            Mode::Nfm { .. } => VoiceConfig {
                highpass_hz: Some(NFM_HIGHPASS_HZ),
                lowpass_hz: Some(NFM_LOWPASS_HZ),
                deemphasis_us: Some(NFM_DEEMPHASIS_US),
                noise_blanker: None,
                agc_max_gain_db: Some(NFM_AGC_MAX_GAIN_DB),
                limiter: true,
                squelch_tail: true,
            },
            Mode::Am => VoiceConfig {
                highpass_hz: Some(AM_HIGHPASS_HZ),
                lowpass_hz: Some((bandwidth_hz / 2.0).min(AM_LOWPASS_MAX_HZ)),
                deemphasis_us: None,
                noise_blanker: None,
                agc_max_gain_db: Some(AM_AGC_MAX_GAIN_DB),
                limiter: true,
                squelch_tail: true,
            },
            // The channel filter is already the voice band; the beat detector has its AGC.
            Mode::Usb | Mode::Lsb | Mode::Cw { .. } => VoiceConfig {
                limiter: true,
                squelch_tail: true,
                ..VoiceConfig::OFF
            },
            Mode::Wfm => VoiceConfig::OFF,
        }
    }

    pub fn is_off(&self) -> bool {
        *self == VoiceConfig::OFF
    }

    /// One-line description for the command-line tools.
    pub fn describe(&self) -> String {
        if self.is_off() {
            return "off".into();
        }
        let mut parts = Vec::new();
        if let Some(hz) = self.highpass_hz {
            parts.push(format!("high-pass {hz:.0} Hz"));
        }
        if let Some(hz) = self.lowpass_hz {
            parts.push(format!("low-pass {hz:.0} Hz"));
        }
        if let Some(us) = self.deemphasis_us {
            parts.push(format!("de-emphasis {us:.0} us"));
        }
        if let Some(nb) = self.noise_blanker {
            parts.push(format!(
                "noise blanker {:.0} dB {:.0} us",
                nb.threshold_db, nb.width_us
            ));
        }
        if let Some(db) = self.agc_max_gain_db {
            parts.push(format!("AGC max +{db:.0} dB"));
        }
        if self.limiter {
            parts.push("limiter".into());
        }
        if self.squelch_tail {
            parts.push("squelch tail".into());
        }
        parts.join(", ")
    }
}

/// Biquad section (RBJ formulas), transposed direct form II, state in `f32`.
#[derive(Debug, Clone)]
pub struct Biquad {
    b: [f32; 3],
    /// a1 and a2, with a0 normalized to 1.
    a: [f32; 2],
    z: [f32; 2],
}

impl Biquad {
    fn normalized(b: [f64; 3], a: [f64; 3]) -> Biquad {
        Biquad {
            b: b.map(|v| (v / a[0]) as f32),
            a: [(a[1] / a[0]) as f32, (a[2] / a[0]) as f32],
            z: [0.0; 2],
        }
    }

    /// Second-order low-pass with cut-off `f0` and quality factor `q`.
    pub fn lowpass(sample_rate: f64, f0: f64, q: f64) -> Biquad {
        let w = TAU * f0 / sample_rate;
        let (sin, cos) = w.sin_cos();
        let alpha = sin / (2.0 * q);
        Biquad::normalized(
            [(1.0 - cos) / 2.0, 1.0 - cos, (1.0 - cos) / 2.0],
            [1.0 + alpha, -2.0 * cos, 1.0 - alpha],
        )
    }

    /// Second-order high-pass with cut-off `f0` and quality factor `q`.
    pub fn highpass(sample_rate: f64, f0: f64, q: f64) -> Biquad {
        let w = TAU * f0 / sample_rate;
        let (sin, cos) = w.sin_cos();
        let alpha = sin / (2.0 * q);
        Biquad::normalized(
            [(1.0 + cos) / 2.0, -(1.0 + cos), (1.0 + cos) / 2.0],
            [1.0 + alpha, -2.0 * cos, 1.0 - alpha],
        )
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }

    pub fn reset(&mut self) {
        self.z = [0.0; 2];
    }

    /// Poles of the section (roots of z² + a1·z + a2), from the stored coefficients.
    pub fn poles(&self) -> [(f64, f64); 2] {
        let (a1, a2) = (self.a[0] as f64, self.a[1] as f64);
        let disc = a1 * a1 - 4.0 * a2;
        if disc >= 0.0 {
            let r = disc.sqrt();
            [((-a1 + r) / 2.0, 0.0), ((-a1 - r) / 2.0, 0.0)]
        } else {
            let i = (-disc).sqrt() / 2.0;
            [(-a1 / 2.0, i), (-a1 / 2.0, -i)]
        }
    }

    /// Magnitude of the response at `freq`, computed from the stored coefficients.
    pub fn gain(&self, sample_rate: f64, freq: f64) -> f64 {
        let w = TAU * freq / sample_rate;
        let eval = |c: [f64; 3]| {
            let re = c[0] + c[1] * w.cos() + c[2] * (2.0 * w).cos();
            let im = -c[1] * w.sin() - c[2] * (2.0 * w).sin();
            (re * re + im * im).sqrt()
        };
        let b = self.b.map(f64::from);
        eval(b) / eval([1.0, self.a[0] as f64, self.a[1] as f64])
    }
}

/// Butterworth filter of even order as a cascade of biquads.
#[derive(Debug, Clone)]
pub struct BiquadCascade {
    stages: Vec<Biquad>,
}

impl BiquadCascade {
    /// Quality factors of the sections of a Butterworth filter of even `order`.
    fn butterworth_q(order: usize) -> impl Iterator<Item = f64> {
        assert!(order >= 2 && order.is_multiple_of(2), "even order");
        (0..order / 2)
            .map(move |k| 1.0 / (2.0 * (PI * (2 * k + 1) as f64 / (2 * order) as f64).sin()))
    }

    pub fn butterworth_highpass(order: usize, sample_rate: f64, f0: f64) -> BiquadCascade {
        BiquadCascade {
            stages: Self::butterworth_q(order)
                .map(|q| Biquad::highpass(sample_rate, f0, q))
                .collect(),
        }
    }

    /// The cut-off is kept below 45% of the sample rate.
    pub fn butterworth_lowpass(order: usize, sample_rate: f64, f0: f64) -> BiquadCascade {
        let f0 = f0.min(0.45 * sample_rate);
        BiquadCascade {
            stages: Self::butterworth_q(order)
                .map(|q| Biquad::lowpass(sample_rate, f0, q))
                .collect(),
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        self.stages.iter_mut().fold(x, |v, s| s.process(v))
    }

    pub fn reset(&mut self) {
        self.stages.iter_mut().for_each(Biquad::reset);
    }

    pub fn stages(&self) -> &[Biquad] {
        &self.stages
    }

    /// Magnitude of the response at `freq`.
    pub fn gain(&self, sample_rate: f64, freq: f64) -> f64 {
        self.stages
            .iter()
            .map(|s| s.gain(sample_rate, freq))
            .product()
    }
}

/// First-order de-emphasis with unity gain at [`DEEMPHASIS_REFERENCE_HZ`].
pub struct VoiceDeemphasis {
    filter: Deemphasis,
    gain: f32,
}

impl VoiceDeemphasis {
    pub fn new(sample_rate: f64, time_constant_s: f64) -> Self {
        // Discrete response of the one-pole filter: H = c / (1 - (1 - c)·e^-jw).
        let c = 1.0 - (-1.0 / (time_constant_s * sample_rate)).exp();
        let w = TAU * DEEMPHASIS_REFERENCE_HZ / sample_rate;
        let re = 1.0 - (1.0 - c) * w.cos();
        let im = (1.0 - c) * w.sin();
        let magnitude = c / (re * re + im * im).sqrt();
        VoiceDeemphasis {
            filter: Deemphasis::new(sample_rate, time_constant_s),
            gain: (1.0 / magnitude) as f32,
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        self.gain * self.filter.process(x)
    }
}

/// Noise blanker: blanks the IQ samples around short impulses much stronger than the mean.
///
/// The blanked samples repeat the last good one instead of dropping to zero: a hole in an AM
/// carrier would be an envelope dip, heard as a click as loud as the blanked fraction (about
/// -18 dB on the carrier with 1.4% of the samples blanked). Holding the carrier leaves only
/// the modulation missing for those few tens of µs. In FM the held sample is a constant phase,
/// that is the centre frequency, as with zeros.
pub struct NoiseBlanker {
    /// Power ratio above the mean that marks an impulse.
    threshold: f32,
    coef: f32,
    mean: f32,
    primed: bool,
    /// Samples kept back to blank also the rising edge.
    delay: VecDeque<Cf32>,
    /// Samples blanked after the impulse.
    post: usize,
    /// Output samples still to blank.
    blank: usize,
    /// Input samples after the last impulse that must not enter the mean.
    post_left: usize,
    /// Consecutive samples above the threshold.
    run: usize,
    max_run: usize,
    blanked: u64,
    total: u64,
    /// Last sample let through: it replaces the blanked ones.
    last: Cf32,
}

impl NoiseBlanker {
    pub fn new(sample_rate: f64, config: NoiseBlankerConfig) -> Self {
        let window = ((config.width_us * 1e-6 * sample_rate).round() as usize).max(1);
        NoiseBlanker {
            threshold: 10f64.powf(config.threshold_db / 10.0) as f32,
            coef: (1.0 - (-1.0 / (NB_MEAN_S * sample_rate)).exp()) as f32,
            mean: 0.0,
            primed: false,
            delay: std::iter::repeat_n(Cf32::default(), window).collect(),
            post: window,
            blank: 0,
            post_left: 0,
            run: 0,
            max_run: ((NB_MAX_RUN_S * sample_rate) as usize).max(4 * window),
            blanked: 0,
            total: 0,
            last: Cf32::default(),
        }
    }

    /// Changes the threshold in place: the mean power, the delay line and the counters stay,
    /// so the IQ has no discontinuity.
    pub fn set_threshold_db(&mut self, threshold_db: f64) {
        self.threshold = 10f64.powf(threshold_db / 10.0) as f32;
    }

    /// Delay introduced on the IQ, in samples.
    pub fn delay_samples(&self) -> usize {
        self.delay.len()
    }

    /// Fraction of the samples blanked so far.
    pub fn blanked_fraction(&self) -> f64 {
        self.blanked as f64 / self.total.max(1) as f64
    }

    #[inline]
    pub fn process(&mut self, x: Cf32) -> Cf32 {
        let p = x.norm_sqr();
        if !self.primed {
            self.mean = p;
            self.primed = true;
        }
        let mut hit = p > self.threshold * self.mean.max(1e-20);
        if hit {
            self.run += 1;
            if self.run > self.max_run {
                // Too long for an impulse: the signal level has changed.
                self.mean = p;
                self.run = 0;
                self.post_left = 0;
                hit = false;
            }
        } else {
            self.run = 0;
        }
        if hit {
            let pre = self.delay.len();
            self.blank = self.blank.max(pre + self.post + 1);
            self.post_left = self.post;
        } else if self.post_left > 0 {
            self.post_left -= 1;
        } else {
            self.mean += (p - self.mean) * self.coef;
        }
        self.delay.push_back(x);
        let out = self.delay.pop_front().expect("never empty");
        self.total += 1;
        if self.blank > 0 {
            self.blank -= 1;
            self.blanked += 1;
            self.last
        } else {
            self.last = out;
            out
        }
    }
}

/// AGC for the voice: measures the mean power over about 25 ms and sets the gain so that a
/// tone peaks at -3 dBFS (RMS -6 dBFS), with a ceiling on the gain. The gain drops in about
/// 10 ms and recovers in about half a second. Working on the mean power, the residue of a
/// click barely moves it; the soft limiter takes care of the short peaks.
pub struct VoiceAgc {
    target_power: f32,
    power: f32,
    power_coef: f32,
    gain: f32,
    attack: f32,
    release: f32,
    max_gain: f32,
}

impl VoiceAgc {
    pub fn new(sample_rate: f64, max_gain_db: f64) -> Self {
        let coef = |seconds: f64| (1.0 - (-1.0 / (seconds * sample_rate)).exp()) as f32;
        // A tone with peak at the target has half its square as mean power.
        let target_power = 10f64.powf(AGC_TARGET_DBFS / 10.0) as f32 / 2.0;
        let max_gain = 10f64.powf(max_gain_db / 20.0) as f32;
        VoiceAgc {
            target_power,
            power: target_power / (max_gain * max_gain),
            power_coef: coef(AGC_POWER_S),
            gain: max_gain,
            attack: coef(AGC_ATTACK_S),
            release: coef(AGC_RELEASE_S),
            max_gain,
        }
    }

    /// With `update` false (squelch closed) the gain stays where it is.
    #[inline]
    pub fn process(&mut self, x: f32, update: bool) -> f32 {
        if update {
            self.update(x);
        }
        x * self.gain
    }

    /// Measures one sample without applying the gain.
    #[inline]
    pub fn update(&mut self, x: f32) {
        self.power += (x * x - self.power) * self.power_coef;
        let wanted = (self.target_power / self.power.max(1e-20))
            .sqrt()
            .min(self.max_gain);
        let k = if wanted < self.gain {
            self.attack
        } else {
            self.release
        };
        self.gain += (wanted - self.gain) * k;
    }

    pub fn gain(&self) -> f32 {
        self.gain
    }
}

/// Soft limiter: linear up to [`LIMITER_KNEE`], then compressed towards full scale without
/// ever reaching it.
#[inline]
pub fn soft_limit(x: f32) -> f32 {
    let mag = x.abs();
    if mag <= LIMITER_KNEE {
        x
    } else {
        let room = 1.0 - LIMITER_KNEE;
        // Slightly below 1 so that the 16-bit rounding never reaches full scale.
        let y = LIMITER_KNEE + 0.999 * room * ((mag - LIMITER_KNEE) / room).tanh();
        y.copysign(x)
    }
}

/// Squelch with delayed audio and fades: a sample passes only if the squelch is open both
/// when it arrives and [`SQUELCH_TAIL_S`] later, so the noise heard while the squelch is
/// still deciding to close is dropped.
pub struct SquelchTail {
    delay: VecDeque<(f32, bool)>,
    gain: f32,
    step: f32,
}

impl SquelchTail {
    pub fn new(sample_rate: f64) -> Self {
        let len = ((SQUELCH_TAIL_S * sample_rate).round() as usize).max(1);
        SquelchTail {
            delay: std::iter::repeat_n((0.0, false), len).collect(),
            gain: 0.0,
            step: (1.0 / (SQUELCH_FADE_S * sample_rate)) as f32,
        }
    }

    pub fn delay_samples(&self) -> usize {
        self.delay.len()
    }

    #[inline]
    pub fn process(&mut self, y: f32, open: bool) -> f32 {
        self.delay.push_back((y, open));
        let (old, old_open) = self.delay.pop_front().expect("never empty");
        let target = if old_open && open { 1.0 } else { 0.0 };
        if self.gain < target {
            self.gain = (self.gain + self.step).min(1.0);
        } else if self.gain > target {
            self.gain = (self.gain - self.step).max(0.0);
        }
        old * self.gain
    }
}

/// Voice processing of the demodulated audio at the channel rate, squelch included.
pub struct VoiceChain {
    deemphasis: Option<VoiceDeemphasis>,
    highpass: Option<BiquadCascade>,
    lowpass: Option<BiquadCascade>,
    agc: Option<VoiceAgc>,
    tail: Option<SquelchTail>,
    limiter: bool,
}

impl VoiceChain {
    pub fn new(sample_rate: f64, config: &VoiceConfig) -> Self {
        VoiceChain {
            deemphasis: config
                .deemphasis_us
                .map(|us| VoiceDeemphasis::new(sample_rate, us * 1e-6)),
            highpass: config
                .highpass_hz
                .map(|hz| BiquadCascade::butterworth_highpass(HIGHPASS_ORDER, sample_rate, hz)),
            lowpass: config
                .lowpass_hz
                .map(|hz| BiquadCascade::butterworth_lowpass(LOWPASS_ORDER, sample_rate, hz)),
            agc: config
                .agc_max_gain_db
                .map(|db| VoiceAgc::new(sample_rate, db)),
            tail: config.squelch_tail.then(|| SquelchTail::new(sample_rate)),
            limiter: config.limiter,
        }
    }

    /// Moves from `old` to `new` keeping the parts whose settings do not change: above all the
    /// squelch tail, whose 50 ms of delayed audio would otherwise be lost or replaced by
    /// silence. A filter switched on starts from rest (a short transient), one switched off
    /// simply stops.
    pub fn reconfigure(&mut self, sample_rate: f64, old: &VoiceConfig, new: &VoiceConfig) {
        if old.deemphasis_us != new.deemphasis_us {
            self.deemphasis = new
                .deemphasis_us
                .map(|us| VoiceDeemphasis::new(sample_rate, us * 1e-6));
        }
        if old.highpass_hz != new.highpass_hz {
            self.highpass = new
                .highpass_hz
                .map(|hz| BiquadCascade::butterworth_highpass(HIGHPASS_ORDER, sample_rate, hz));
        }
        if old.lowpass_hz != new.lowpass_hz {
            self.lowpass = new
                .lowpass_hz
                .map(|hz| BiquadCascade::butterworth_lowpass(LOWPASS_ORDER, sample_rate, hz));
        }
        if old.agc_max_gain_db != new.agc_max_gain_db {
            self.agc = new.agc_max_gain_db.map(|db| VoiceAgc::new(sample_rate, db));
        }
        if old.squelch_tail != new.squelch_tail {
            self.tail = new.squelch_tail.then(|| SquelchTail::new(sample_rate));
        }
        self.limiter = new.limiter;
    }

    /// One demodulated sample and the squelch state; returns the sample to resample.
    #[inline]
    pub fn process(&mut self, mut y: f32, open: bool) -> f32 {
        if let Some(d) = &mut self.deemphasis {
            y = d.process(y);
        }
        if let Some(f) = &mut self.highpass {
            y = f.process(y);
        }
        if let Some(f) = &mut self.lowpass {
            y = f.process(y);
        }
        // With the squelch tail the AGC measures the sample entering the delay and its gain
        // applies to the one leaving it: it reacts before the sound is heard.
        let gain = match &mut self.agc {
            Some(agc) => {
                if open {
                    agc.update(y);
                }
                agc.gain()
            }
            None => 1.0,
        };
        gain * match &mut self.tail {
            Some(tail) => tail.process(y, open),
            None if open => y,
            None => 0.0,
        }
    }

    /// Applies the limiter, if enabled, to the 48 kHz output.
    pub fn finish(&self, out: &mut [f32]) {
        if self.limiter {
            out.iter_mut().for_each(|v| *v = soft_limit(*v));
        }
    }

    /// Audio delay at the channel rate, in samples.
    pub fn delay_samples(&self) -> usize {
        self.tail.as_ref().map_or(0, SquelchTail::delay_samples)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::tone_fit;

    const FS: f64 = 48_000.0;

    fn tone(freq: f64, amp: f32, n: usize, fs: f64) -> Vec<f32> {
        (0..n)
            .map(|i| amp * (TAU * freq * i as f64 / fs).sin() as f32)
            .collect()
    }

    /// Gain in dB of `f` on a tone at `freq`, measured after the transient.
    fn measured_gain_db(f: &mut impl FnMut(f32) -> f32, freq: f64, fs: f64) -> f64 {
        let n = (fs * 1.0) as usize;
        let y: Vec<f32> = tone(freq, 0.5, n, fs).into_iter().map(f).collect();
        let fit = tone_fit(&y[n / 2..], fs, &[freq]);
        10.0 * (fit.tone_power[0] / 0.125).log10()
    }

    fn voice_band(fs: f64) -> (BiquadCascade, BiquadCascade) {
        (
            BiquadCascade::butterworth_highpass(HIGHPASS_ORDER, fs, NFM_HIGHPASS_HZ),
            BiquadCascade::butterworth_lowpass(LOWPASS_ORDER, fs, NFM_LOWPASS_HZ),
        )
    }

    #[test]
    fn voice_band_pass_meets_the_mask() {
        // At the audio rate and at a typical NFM channel rate.
        for fs in [FS, 50_000.0] {
            let gain = |freq: f64| {
                let (mut hp, mut lp) = voice_band(fs);
                measured_gain_db(&mut |x| lp.process(hp.process(x)), freq, fs)
            };
            assert!(gain(150.0) < -40.0, "{fs}: 150 Hz at {}", gain(150.0));
            assert!(gain(200.0) < -25.0, "{fs}: 200 Hz at {}", gain(200.0));
            for freq in [500.0, 1000.0, 1500.0, 2000.0, 2500.0] {
                let g = gain(freq);
                assert!(g.abs() <= 0.5, "{fs}: {freq} Hz at {g}");
            }
            assert!(gain(5000.0) < -20.0, "{fs}: 5 kHz at {}", gain(5000.0));
            // CTCSS tones are gone; only the highest ones (above 200 Hz) are left at -12 to
            // -25 dB, close to the voice band.
            for ctcss in [67.0, 88.5, 131.8, 192.8] {
                assert!(
                    gain(ctcss) < -25.0,
                    "{fs}: CTCSS {ctcss} at {}",
                    gain(ctcss)
                );
            }
            assert!(gain(254.1) < -11.0, "{fs}: CTCSS 254.1 at {}", gain(254.1));
        }
    }

    #[test]
    fn measured_response_matches_the_coefficients() {
        let (hp, lp) = voice_band(FS);
        for freq in [150.0, 300.0, 1000.0, 3000.0, 5000.0] {
            let (mut a, mut b) = (hp.clone(), lp.clone());
            let measured = measured_gain_db(&mut |x| b.process(a.process(x)), freq, FS);
            let theory = 20.0 * (hp.gain(FS, freq) * lp.gain(FS, freq)).log10();
            assert!(
                (measured - theory).abs() < 0.05,
                "{freq}: {measured} {theory}"
            );
        }
        // Butterworth: -3 dB at the cut-off.
        assert!((20.0 * hp.gain(FS, 300.0).log10() + 3.01).abs() < 0.05);
        assert!((20.0 * lp.gain(FS, 3000.0).log10() + 3.01).abs() < 0.05);
    }

    #[test]
    fn all_poles_are_inside_the_unit_circle() {
        for fs in [8_000.0, 40_000.0, 48_000.0, 50_000.0, 200_000.0] {
            for hz in [AM_HIGHPASS_HZ, NFM_HIGHPASS_HZ, 1000.0] {
                let hp = BiquadCascade::butterworth_highpass(HIGHPASS_ORDER, fs, hz);
                let lp = BiquadCascade::butterworth_lowpass(LOWPASS_ORDER, fs, hz * 10.0);
                assert_eq!(hp.stages().len(), 4);
                assert_eq!(lp.stages().len(), 3);
                for stage in hp.stages().iter().chain(lp.stages()) {
                    for (re, im) in stage.poles() {
                        let r = (re * re + im * im).sqrt();
                        assert!(r < 1.0, "fs {fs}, {hz} Hz: pole radius {r}");
                    }
                }
            }
        }
    }

    #[test]
    fn reset_clears_the_state() {
        let (mut hp, _) = voice_band(FS);
        let x = tone(1000.0, 0.5, 4800, FS);
        let first: Vec<f32> = x.iter().map(|v| hp.process(*v)).collect();
        hp.reset();
        let again: Vec<f32> = x.iter().map(|v| hp.process(*v)).collect();
        assert_eq!(first, again);
        hp.reset();
        assert_eq!(hp.process(0.0), 0.0);
    }

    #[test]
    fn deemphasis_has_unity_gain_at_1_khz() {
        for fs in [FS, 50_000.0] {
            let mut d = VoiceDeemphasis::new(fs, NFM_DEEMPHASIS_US * 1e-6);
            let mut gain = |freq| measured_gain_db(&mut |x| d.process(x), freq, fs);
            // Analog response: 1 / sqrt(1 + (f/212 Hz)²), normalized at 1 kHz.
            let theory = |f: f64| {
                let fc = 1.0 / (TAU * NFM_DEEMPHASIS_US * 1e-6);
                10.0 * ((1.0 + (1000.0 / fc).powi(2)) / (1.0 + (f / fc).powi(2))).log10()
            };
            let at_1k = gain(1000.0);
            assert!(at_1k.abs() < 0.05, "{fs}: 1 kHz at {at_1k}");
            for freq in [300.0, 3000.0] {
                let g = gain(freq);
                assert!(
                    (g - theory(freq)).abs() < 0.2,
                    "{fs}: {freq} Hz {g} {}",
                    theory(freq)
                );
            }
            assert!(gain(300.0) > 8.0 && gain(3000.0) < -9.0);
        }
    }

    /// AM carrier modulated by a tone, with optional impulses, at the channel rate.
    fn am_channel(fs: f64, impulses: bool) -> Vec<Cf32> {
        let mut state = 0x1234_5678u64;
        let mut rand = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let n = fs as usize * 2;
        let mut x: Vec<Cf32> = (0..n)
            .map(|i| {
                let t = i as f64 / fs;
                let env = 0.01 * (1.0 + 0.5 * (TAU * 800.0 * t).sin());
                let noise = Cf32::new(rand() as f32 - 0.5, rand() as f32 - 0.5) * 2e-4;
                Cf32::from_polar(env as f32, 0.3) + noise
            })
            .collect();
        if impulses {
            // 100 impulses per second, 40 dB above the carrier, 20 µs long.
            let width = (20e-6 * fs).ceil() as usize;
            let mut at = 0.0;
            loop {
                at += -rand().max(1e-12).ln() / 100.0;
                let start = (at * fs) as usize;
                if start + width >= n {
                    break;
                }
                let phase = (TAU * rand()) as f32;
                for s in &mut x[start..start + width] {
                    *s += Cf32::from_polar(1.0, phase);
                }
            }
        }
        x
    }

    fn am_sinad(x: &[Cf32], fs: f64, nb: bool) -> f64 {
        let mut blanker = nb.then(|| NoiseBlanker::new(fs, NoiseBlankerConfig::default()));
        let mut demod = crate::demod::AmDemod::new(fs);
        let mut lp = BiquadCascade::butterworth_lowpass(LOWPASS_ORDER, fs, 4500.0);
        let y: Vec<f32> = x
            .iter()
            .map(|s| {
                let s = blanker.as_mut().map_or(*s, |b| b.process(*s));
                lp.process(demod.process(s))
            })
            .collect();
        tone_fit(&y[y.len() / 2..], fs, &[800.0]).sinad_db()
    }

    #[test]
    fn noise_blanker_removes_impulses() {
        let fs = 50_000.0;
        let dirty = am_channel(fs, true);
        let (off, on) = (am_sinad(&dirty, fs, false), am_sinad(&dirty, fs, true));
        assert!(on >= off + 6.0, "SINAD {off:.1} -> {on:.1} dB");
    }

    #[test]
    fn noise_blanker_leaves_a_clean_signal_alone() {
        let fs = 50_000.0;
        let clean = am_channel(fs, false);
        let (off, on) = (am_sinad(&clean, fs, false), am_sinad(&clean, fs, true));
        assert!((on - off).abs() < 0.2, "AM: SINAD {off:.2} -> {on:.2} dB");

        // NFM: constant envelope, never blanked.
        let x: Vec<Cf32> = (0..100_000)
            .map(|i| {
                let t = i as f64 / fs;
                Cf32::from_polar(0.1, (2500.0 / 1000.0 * (TAU * 1000.0 * t).sin()) as f32)
            })
            .collect();
        let mut nb = NoiseBlanker::new(fs, NoiseBlankerConfig::default());
        let delay = nb.delay_samples();
        let y: Vec<Cf32> = x.iter().map(|s| nb.process(*s)).collect();
        assert_eq!(nb.blanked_fraction(), 0.0);
        assert_eq!(&y[delay..], &x[..x.len() - delay]);
    }

    #[test]
    fn noise_blanker_blanks_around_the_impulse_and_follows_level_changes() {
        let fs = 50_000.0;
        // A slowly turning weak carrier, so that a held sample differs from the original.
        let mut x: Vec<Cf32> = (0..20_000)
            .map(|i| Cf32::from_polar(0.01, i as f32 * 1e-3))
            .collect();
        x[10_000] = Cf32::new(1.0, 0.0);
        // A carrier 30 dB stronger from here on: not an impulse.
        for (i, v) in x.iter_mut().enumerate().skip(15_000) {
            *v = Cf32::from_polar(0.3, i as f32 * 1e-3);
        }
        let mut nb = NoiseBlanker::new(fs, NoiseBlankerConfig::default());
        let delay = nb.delay_samples();
        assert_eq!(delay, 3, "50 us at 50 kS/s, rounded");
        let y: Vec<Cf32> = x.iter().map(|s| nb.process(*s)).collect();
        // Output j is input j - delay.
        let blanked: Vec<usize> = (delay..y.len())
            .filter(|&j| y[j] != x[j - delay])
            .map(|j| j - delay)
            .collect();
        let around: Vec<usize> = blanked.iter().copied().filter(|i| *i < 12_000).collect();
        assert_eq!(around, (10_000 - 3..=10_000 + 3).collect::<Vec<_>>());
        // The blanked samples repeat the last good one.
        assert!((10_000 - 3..=10_000 + 3).all(|i| y[i + delay] == x[10_000 - 4]));
        // The step is blanked for at most 1 ms, then it passes.
        let after = blanked.iter().filter(|i| **i >= 12_000).count();
        assert!(after <= 60, "{after} samples blanked after the step");
        assert!((16_000..y.len()).all(|j| y[j] == x[j - delay]));
    }

    #[test]
    fn agc_brings_peaks_to_minus_3_dbfs_and_the_limiter_never_clips() {
        let target = 10f32.powf(-3.0 / 20.0);
        for (amp, max_db) in [(0.5f32, 6.0), (2.0, 6.0), (0.05, 12.0)] {
            let mut agc = VoiceAgc::new(FS, max_db);
            let y: Vec<f32> = tone(1000.0, amp, 48_000, FS)
                .into_iter()
                .map(|v| soft_limit(agc.process(v, true)))
                .collect();
            let peak = y[24_000..].iter().fold(0f32, |a, v| a.max(v.abs()));
            let expected = (amp * 10f32.powf(max_db as f32 / 20.0)).min(target);
            assert!(
                (peak - expected).abs() < 0.02,
                "{amp}: peak {peak}, expected {expected}"
            );
            assert!(y.iter().all(|v| v.abs() < 1.0), "no sample at full scale");
        }
        // The limiter is transparent below the knee and bounded above it.
        assert_eq!(soft_limit(0.7), 0.7);
        assert_eq!(soft_limit(-0.7), -0.7);
        for x in [0.8f32, 1.0, 3.0, 100.0] {
            let y = soft_limit(x);
            assert!(y > LIMITER_KNEE && y < 1.0, "{x} -> {y}");
            assert_eq!(soft_limit(-x), -y);
        }
        assert!(soft_limit(0.9) < soft_limit(1.2));
    }

    #[test]
    fn agc_holds_its_gain_while_the_squelch_is_closed() {
        let mut agc = VoiceAgc::new(FS, 6.0);
        tone(1000.0, 0.5, 24_000, FS).into_iter().for_each(|v| {
            agc.process(v, true);
        });
        let before = agc.process(0.1, false) / 0.1;
        // Loud noise with the squelch closed does not touch the gain.
        for _ in 0..24_000 {
            agc.process(0.9, false);
        }
        assert_eq!(agc.process(0.1, false) / 0.1, before);
    }

    #[test]
    fn squelch_tail_drops_the_noise_before_closing_without_clicks() {
        let fs = 50_000.0;
        // Tone while open, loud noise during the 30 ms the squelch needs to close, then
        // closed.
        let (signal, deciding, closed) = (25_000usize, 1_500usize, 10_000usize);
        let mut state = 99u32;
        let mut noise = || {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (state >> 8) as f32 / (1u32 << 23) as f32 - 1.0
        };
        let mut input: Vec<(f32, bool)> = tone(1000.0, 0.5, signal, fs)
            .into_iter()
            .map(|v| (v, true))
            .collect();
        input.extend((0..deciding).map(|_| (0.9 * noise(), true)));
        input.extend((0..closed).map(|_| (0.9 * noise(), false)));

        let mut tail = SquelchTail::new(fs);
        let delay = tail.delay_samples();
        assert_eq!(delay, 2_500);
        let y: Vec<f32> = input.iter().map(|(v, o)| tail.process(*v, *o)).collect();
        // Output j is input j - delay: from the end of the tone on, nothing is heard.
        let after: Vec<f32> = y[signal + delay..].to_vec();
        let power = after.iter().map(|v| (v * v) as f64).sum::<f64>() / after.len() as f64;
        let db = 10.0 * power.max(1e-30).log10();
        assert!(db < -60.0, "energy after the closing {db:.1} dBFS");
        // The tone is there, at full level, before the end.
        let tone_part = &y[delay + 2_000..signal + delay - 1_000];
        let peak = tone_part.iter().fold(0f32, |a, v| a.max(v.abs()));
        assert!((peak - 0.5).abs() < 0.01, "{peak}");
        // No clicks: the step between two samples stays below that of the tone itself.
        let max_step = |s: &[f32]| s.windows(2).fold(0f32, |a, w| a.max((w[1] - w[0]).abs()));
        let tone_step = 0.5 * (TAU * 1000.0 / fs) as f32;
        assert!(max_step(&y) <= tone_step * 1.1, "step {}", max_step(&y));

        // Without the tail the same squelch cuts the tone abruptly and lets the noise
        // through until it closes.
        let mut chain = VoiceChain::new(fs, &VoiceConfig::OFF);
        let hard: Vec<f32> = input.iter().map(|(v, o)| chain.process(*v, *o)).collect();
        let burst = &hard[signal..signal + deciding];
        assert!(burst.iter().map(|v| v.abs()).fold(0.0, f32::max) > 0.5);
    }

    #[test]
    fn default_configuration_per_mode() {
        let nfm = VoiceConfig::for_mode(
            Mode::Nfm {
                deviation_hz: 2500.0,
            },
            12_500.0,
        );
        assert_eq!(nfm.highpass_hz, Some(300.0));
        assert_eq!(nfm.lowpass_hz, Some(3000.0));
        assert_eq!(nfm.deemphasis_us, Some(750.0));
        assert_eq!(nfm.noise_blanker, None);
        let am = VoiceConfig::for_mode(Mode::Am, 10_000.0);
        assert_eq!((am.highpass_hz, am.lowpass_hz), (Some(100.0), Some(4500.0)));
        let narrow = VoiceConfig::for_mode(Mode::Am, 6_000.0);
        assert_eq!(narrow.lowpass_hz, Some(3000.0));
        assert_eq!(am.deemphasis_us, None);
        for mode in [Mode::Usb, Mode::Lsb, Mode::Cw { pitch_hz: 700.0 }] {
            let c = VoiceConfig::for_mode(mode, 3000.0);
            assert_eq!(
                (c.highpass_hz, c.lowpass_hz, c.deemphasis_us),
                (None, None, None)
            );
        }
        assert!(VoiceConfig::for_mode(Mode::Wfm, 200_000.0).is_off());
        assert_eq!(VoiceConfig::OFF.describe(), "off");
    }
}
