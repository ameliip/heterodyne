//! Noise reduction for listening to analog voice, on the 48 kHz audio of a VFO.
//!
//! Two methods:
//! - **spectral subtraction**: STFT with 32 ms windows at 50% overlap, noise spectrum from
//!   minimum statistics (R. Martin, "Noise power spectral density estimation based on optimal
//!   smoothing and minimum statistics", IEEE Trans. Speech Audio Proc., 2001), Wiener gain
//!   with the decision-directed a-priori SNR (Ephraim and Malah) and a lower limit against
//!   the musical noise;
//! - **RNNoise** (the `nnnoiseless` crate, pure Rust): a recurrent network trained on speech,
//!   10 ms frames at 48 kHz.
//!
//! In both the level is the largest attenuation in dB: 15 dB leaves the noise audible but
//! quieter, which sounds more natural than removing it.
//!
//! The noise estimate tracks minima over about 1.5 s: a sound that never pauses (a steady
//! tone, a carrier beat) is taken for noise and attenuated. Speech pauses often enough.
//!
//! Silent frames (squelch closed) do not update the noise estimate: when the squelch opens the
//! estimate is the one of the previous transmission, not zero.

use std::f64::consts::PI;
use std::sync::Arc;

use heterodyne_core::Cf32;
use rustfft::{Fft, FftPlanner};

/// Default largest attenuation, in dB.
pub const NR_LEVEL_DB: f64 = 15.0;
/// Accepted range of the level, in dB.
pub const NR_LEVEL_RANGE_DB: (f64, f64) = (3.0, 40.0);
/// Length of the spectral subtraction window, in seconds (50% overlap).
pub const SPECTRAL_WINDOW_S: f64 = 0.032;
/// Frame of RNNoise, in samples at 48 kHz.
pub const RNNOISE_FRAME: usize = nnnoiseless::DenoiseState::FRAME_SIZE;
/// Sample rate RNNoise works at.
pub const RNNOISE_RATE: f64 = 48_000.0;

/// A sample with absolute value below this counts as silence (squelch closed).
const SILENCE: f32 = 1e-7;
/// Weight of the previous frame in the decision-directed a-priori SNR.
const DD_ALPHA: f64 = 0.98;
/// Scale of RNNoise: it expects samples in the range of a 16-bit integer.
const RNNOISE_SCALE: f32 = 32_768.0;

/// Noise reduction method.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NrMethod {
    Spectral,
    Rnnoise,
}

impl NrMethod {
    pub const NAMES: &'static str = "spectral, rnnoise";

    pub fn parse(s: &str) -> Option<NrMethod> {
        match s.to_ascii_lowercase().as_str() {
            "spectral" | "ss" => Some(NrMethod::Spectral),
            "rnnoise" | "rnn" => Some(NrMethod::Rnnoise),
            _ => None,
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            NrMethod::Spectral => "spectral",
            NrMethod::Rnnoise => "rnnoise",
        }
    }
}

/// Noise reduction settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NrConfig {
    pub method: NrMethod,
    /// Largest attenuation in dB (see [`NR_LEVEL_RANGE_DB`]).
    pub level_db: f64,
}

impl NrConfig {
    pub fn new(method: NrMethod) -> Self {
        NrConfig {
            method,
            level_db: NR_LEVEL_DB,
        }
    }

    /// One-line description for the command-line tools.
    pub fn describe(&self) -> String {
        format!("{}, max {:.0} dB", self.method.name(), self.level_db)
    }
}

/// Smallest gain for a level in dB, clamped to the accepted range.
fn floor_gain(level_db: f64) -> f64 {
    let db = level_db.clamp(NR_LEVEL_RANGE_DB.0, NR_LEVEL_RANGE_DB.1);
    10f64.powf(-db / 20.0)
}

/// Streaming noise reduction. The output is the input delayed by [`delay_samples`]; call
/// [`finish`] at the end to get the last samples.
///
/// [`delay_samples`]: NoiseReducer::delay_samples
/// [`finish`]: NoiseReducer::finish
pub struct NoiseReducer {
    config: NrConfig,
    engine: Engine,
    /// Energy in and out over the frames with sound, for [`NoiseReducer::attenuation_db`].
    energy_in: f64,
    energy_out: f64,
}

enum Engine {
    Spectral(Box<Spectral>),
    Rnnoise(Box<Rnnoise>),
}

impl NoiseReducer {
    /// `sample_rate` must be 48 kHz for RNNoise; spectral subtraction accepts any rate.
    pub fn new(sample_rate: f64, config: NrConfig) -> Self {
        let gmin = floor_gain(config.level_db);
        let engine = match config.method {
            NrMethod::Spectral => Engine::Spectral(Box::new(Spectral::new(sample_rate, gmin))),
            NrMethod::Rnnoise => {
                assert!(
                    (sample_rate - RNNOISE_RATE).abs() < 1.0,
                    "RNNoise works only at 48 kHz"
                );
                Engine::Rnnoise(Box::new(Rnnoise::new(gmin)))
            }
        };
        NoiseReducer {
            config,
            engine,
            energy_in: 0.0,
            energy_out: 0.0,
        }
    }

    pub fn config(&self) -> &NrConfig {
        &self.config
    }

    /// Changes the level without losing the noise estimate.
    pub fn set_level_db(&mut self, level_db: f64) {
        self.config.level_db = level_db;
        let gmin = floor_gain(level_db);
        match &mut self.engine {
            Engine::Spectral(s) => s.gmin = gmin,
            Engine::Rnnoise(r) => r.dry = gmin as f32,
        }
    }

    /// Delay between input and output, in samples.
    pub fn delay_samples(&self) -> usize {
        match &self.engine {
            Engine::Spectral(s) => s.len - s.hop,
            Engine::Rnnoise(_) => RNNOISE_FRAME,
        }
    }

    /// Longest time, in samples, between the last sample with sound fed in and the last
    /// sample with sound coming out, counted in input samples: the delay, the wait for a
    /// frame to complete and (spectral subtraction) the overlapping frame that spreads it.
    pub fn lag_samples(&self) -> usize {
        match &self.engine {
            Engine::Spectral(s) => 3 * s.hop,
            Engine::Rnnoise(_) => 2 * RNNOISE_FRAME,
        }
    }

    /// Mean change of level over the frames with sound, in dB (negative = quieter).
    pub fn attenuation_db(&self) -> f64 {
        if self.energy_in <= 0.0 {
            return 0.0;
        }
        10.0 * (self.energy_out.max(1e-30) / self.energy_in).log10()
    }

    /// Appends to `out` the samples ready so far.
    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        let (ein, eout) = match &mut self.engine {
            Engine::Spectral(s) => s.process(input, out),
            Engine::Rnnoise(r) => r.process(input, out),
        };
        self.energy_in += ein;
        self.energy_out += eout;
    }

    /// Pushes silence through to deliver the samples still inside: after it the output is
    /// exactly as long as the input plus the delay.
    pub fn finish(&mut self, out: &mut Vec<f32>) {
        let (pad, hop) = match &self.engine {
            Engine::Spectral(s) => (s.len - s.hop, s.hop),
            Engine::Rnnoise(_) => (RNNOISE_FRAME, RNNOISE_FRAME),
        };
        let pending = match &self.engine {
            Engine::Spectral(s) => s.input.len() - (s.len - s.hop),
            Engine::Rnnoise(r) => r.input.len(),
        };
        // Complete the frame in progress, then push the delay out.
        let zeros = vec![0.0; (hop - pending % hop) % hop + pad];
        let before = out.len();
        self.process(&zeros, out);
        out.truncate(before + pending + pad);
    }
}

/// Spectral subtraction: STFT, minimum statistics and Wiener gain.
struct Spectral {
    len: usize,
    hop: usize,
    /// Square root of a periodic Hann window: analysis and synthesis together give a Hann,
    /// which sums to 1 at 50% overlap.
    window: Vec<f32>,
    fft: Arc<dyn Fft<f32>>,
    ifft: Arc<dyn Fft<f32>>,
    /// Last `len - hop` samples of the previous frame followed by the new ones.
    input: Vec<f32>,
    /// Overlap-add accumulator, `len` samples.
    ola: Vec<f32>,
    spectrum: Vec<Cf32>,
    scratch: Vec<Cf32>,
    noise: MinStats,
    /// Gain and a-posteriori SNR of the previous frame, per bin.
    gain: Vec<f64>,
    gamma: Vec<f64>,
    gmin: f64,
    primed: bool,
}

impl Spectral {
    fn new(sample_rate: f64, gmin: f64) -> Self {
        // Even length: the hop is exactly half.
        let len = 2 * ((SPECTRAL_WINDOW_S * sample_rate / 2.0).round() as usize).max(8);
        let hop = len / 2;
        let window = (0..len)
            .map(|n| (PI * n as f64 / len as f64).sin() as f32)
            .collect();
        let mut planner = FftPlanner::new();
        let fft = planner.plan_fft_forward(len);
        let ifft = planner.plan_fft_inverse(len);
        let scratch_len = fft
            .get_inplace_scratch_len()
            .max(ifft.get_inplace_scratch_len());
        let bins = len / 2 + 1;
        Spectral {
            len,
            hop,
            window,
            fft,
            ifft,
            input: vec![0.0; len - hop],
            ola: vec![0.0; len],
            spectrum: vec![Cf32::default(); len],
            scratch: vec![Cf32::default(); scratch_len],
            noise: MinStats::new(bins, hop as f64 / sample_rate),
            gain: vec![1.0; bins],
            gamma: vec![1.0; bins],
            gmin,
            primed: false,
        }
    }

    /// Returns the energy of the frames with sound, before and after.
    fn process(&mut self, input: &[f32], out: &mut Vec<f32>) -> (f64, f64) {
        let mut energy = (0.0, 0.0);
        let mut rest = input;
        while !rest.is_empty() {
            let take = (self.len - self.input.len()).min(rest.len());
            self.input.extend_from_slice(&rest[..take]);
            rest = &rest[take..];
            if self.input.len() == self.len {
                let (ein, eout) = self.frame();
                energy.0 += ein;
                energy.1 += eout;
                out.extend_from_slice(&self.ola[..self.hop]);
                self.ola.copy_within(self.hop.., 0);
                self.ola[self.len - self.hop..].fill(0.0);
                self.input.drain(..self.hop);
            }
        }
        energy
    }

    fn frame(&mut self) -> (f64, f64) {
        let silent = self.input.iter().filter(|v| v.abs() < SILENCE).count();
        if silent == self.len {
            // Squelch closed: nothing to add, the state waits for the next sound.
            return (0.0, 0.0);
        }
        for ((s, x), w) in self.spectrum.iter_mut().zip(&self.input).zip(&self.window) {
            *s = Cf32::new(x * w, 0.0);
        }
        self.fft
            .process_with_scratch(&mut self.spectrum, &mut self.scratch);
        let bins = self.len / 2 + 1;
        let power: Vec<f64> = self.spectrum[..bins]
            .iter()
            .map(|c| c.norm_sqr() as f64)
            .collect();
        // A frame half silent (squelch opening or closing) would drag the minima down.
        if silent < self.len / 2 || !self.noise.ready() {
            self.noise.update(&power);
        }
        let sigma = self.noise.estimate();
        for k in 0..bins {
            let gamma = (power[k] / sigma[k]).min(1e6);
            let xi = if self.primed {
                DD_ALPHA * self.gain[k] * self.gain[k] * self.gamma[k]
                    + (1.0 - DD_ALPHA) * (gamma - 1.0).max(0.0)
            } else {
                (gamma - 1.0).max(0.0)
            };
            self.gain[k] = (xi / (1.0 + xi)).max(self.gmin);
            self.gamma[k] = gamma;
        }
        self.primed = true;
        // The gain is real and even: the spectrum stays Hermitian, the output real.
        for (k, s) in self.spectrum.iter_mut().enumerate() {
            let bin = if k < bins { k } else { self.len - k };
            *s *= self.gain[bin] as f32;
        }
        self.ifft
            .process_with_scratch(&mut self.spectrum, &mut self.scratch);
        let scale = 1.0 / self.len as f32;
        for ((o, s), w) in self.ola.iter_mut().zip(&self.spectrum).zip(&self.window) {
            *o += s.re * scale * w;
        }
        let half = |range: std::ops::Range<usize>, v: &[f32]| -> f64 {
            v[range].iter().map(|x| (*x as f64).powi(2)).sum()
        };
        // Energy of the hop that is now complete, in and out (same instants).
        let ein = half(0..self.hop, &self.input);
        let eout = half(0..self.hop, &self.ola);
        (ein, eout)
    }
}

/// Noise power spectrum from minimum statistics with optimal smoothing (Martin 2001).
struct MinStats {
    bins: usize,
    /// Frames of the whole search window, of a sub-window, and number of sub-windows.
    d: usize,
    v: usize,
    u: usize,
    /// Exponent of the lower limit of the smoothing parameter.
    alpha_min_exp: f64,
    alpha_c: f64,
    smoothed: Vec<f64>,
    sigma: Vec<f64>,
    mean1: Vec<f64>,
    mean2: Vec<f64>,
    actmin: Vec<f64>,
    actmin_sub: Vec<f64>,
    pmin_u: Vec<f64>,
    lmin_flag: Vec<bool>,
    /// Minima of the last `u` sub-windows, newest last.
    store: Vec<Vec<f64>>,
    subwc: usize,
    m_d: f64,
    m_v: f64,
    started: bool,
}

const ALPHA_MAX: f64 = 0.96;
const BETA_MAX: f64 = 0.8;
/// Duration of the minimum search, in seconds.
const MIN_SEARCH_S: f64 = 1.5;
const SUBWINDOWS: usize = 8;

impl MinStats {
    fn new(bins: usize, hop_s: f64) -> Self {
        let v = ((MIN_SEARCH_S / hop_s / SUBWINDOWS as f64).round() as usize).max(2);
        let d = v * SUBWINDOWS;
        MinStats {
            bins,
            d,
            v,
            u: SUBWINDOWS,
            alpha_min_exp: hop_s / 0.064,
            alpha_c: 1.0,
            smoothed: vec![0.0; bins],
            sigma: vec![0.0; bins],
            mean1: vec![0.0; bins],
            mean2: vec![0.0; bins],
            actmin: vec![f64::MAX; bins],
            actmin_sub: vec![f64::MAX; bins],
            pmin_u: vec![f64::MAX; bins],
            lmin_flag: vec![false; bins],
            store: Vec::with_capacity(SUBWINDOWS),
            subwc: 1,
            m_d: martin_m(d as f64),
            m_v: martin_m(v as f64),
            started: false,
        }
    }

    fn ready(&self) -> bool {
        self.started
    }

    fn estimate(&self) -> &[f64] {
        &self.sigma
    }

    // Many arrays in step, bin by bin, as in the paper: indices read better.
    #[allow(clippy::needless_range_loop)]
    fn update(&mut self, power: &[f64]) {
        const TINY: f64 = 1e-20;
        if !self.started {
            for k in 0..self.bins {
                let p = power[k].max(TINY);
                self.smoothed[k] = p;
                self.sigma[k] = p;
                self.mean1[k] = p;
                self.mean2[k] = p * p;
            }
            self.started = true;
            return;
        }
        // Smoothing parameter: small where the smoothed power is far from the noise (speech
        // onsets are followed), close to ALPHA_MAX where only noise is left.
        let sum_p: f64 = self.smoothed.iter().sum();
        let sum_y: f64 = power.iter().sum::<f64>().max(TINY);
        let ratio = sum_p / sum_y - 1.0;
        let alpha_c_tilde = 1.0 / (1.0 + ratio * ratio);
        self.alpha_c = 0.7 * self.alpha_c + 0.3 * alpha_c_tilde.max(0.7);
        let snr = sum_p / self.sigma.iter().sum::<f64>().max(TINY);
        let alpha_min = 0.3f64.min(snr.max(TINY).powf(-self.alpha_min_exp));

        let mut qinv_sum = 0.0;
        let mut qinv = vec![0.0; self.bins];
        for k in 0..self.bins {
            let r = self.smoothed[k] / self.sigma[k] - 1.0;
            let alpha = (ALPHA_MAX * self.alpha_c / (1.0 + r * r)).max(alpha_min);
            let p = alpha * self.smoothed[k] + (1.0 - alpha) * power[k];
            self.smoothed[k] = p.max(TINY);
            // Variance of the smoothed power, for the bias of the minimum.
            let beta = (alpha * alpha).min(BETA_MAX);
            self.mean1[k] = beta * self.mean1[k] + (1.0 - beta) * self.smoothed[k];
            self.mean2[k] = beta * self.mean2[k] + (1.0 - beta) * self.smoothed[k].powi(2);
            let var = (self.mean2[k] - self.mean1[k].powi(2)).max(0.0);
            let q = (var / (2.0 * self.sigma[k].powi(2))).min(0.5);
            qinv[k] = q;
            qinv_sum += q;
        }
        let qinv_mean = qinv_sum / self.bins as f64;
        let bc = 1.0 + 2.12 * qinv_mean.sqrt();

        let mut k_mod = vec![false; self.bins];
        for k in 0..self.bins {
            let qeq = 1.0 / qinv[k].max(1e-12);
            let qd = ((qeq - 2.0 * self.m_d) / (1.0 - self.m_d)).max(1e-6);
            let qv = ((qeq - 2.0 * self.m_v) / (1.0 - self.m_v)).max(1e-6);
            let bmin = 1.0 + (self.d as f64 - 1.0) * 2.0 / qd;
            let bmin_sub = 1.0 + (self.v as f64 - 1.0) * 2.0 / qv;
            let candidate = self.smoothed[k] * bmin * bc;
            if candidate < self.actmin[k] {
                self.actmin[k] = candidate;
                self.actmin_sub[k] = self.smoothed[k] * bmin_sub * bc;
                k_mod[k] = true;
            }
        }

        if self.subwc == self.v {
            // End of a sub-window: its minimum enters the store.
            if self.store.len() == self.u {
                self.store.remove(0);
            }
            self.store.push(self.actmin.clone());
            let slope_max = if qinv_mean < 0.03 {
                8.0
            } else if qinv_mean < 0.05 {
                4.0
            } else if qinv_mean < 0.06 {
                2.0
            } else {
                1.2
            };
            for k in 0..self.bins {
                if k_mod[k] {
                    self.lmin_flag[k] = false;
                }
                let mut m = self.store.iter().map(|s| s[k]).fold(f64::MAX, f64::min);
                // The noise rises: follow it without waiting for the whole window.
                if self.lmin_flag[k] && self.actmin_sub[k] < slope_max * m && self.actmin_sub[k] > m
                {
                    m = self.actmin_sub[k];
                    for s in &mut self.store {
                        s[k] = m;
                    }
                }
                self.pmin_u[k] = m;
                self.sigma[k] = m.max(TINY);
                self.lmin_flag[k] = false;
                self.actmin[k] = f64::MAX;
                self.actmin_sub[k] = f64::MAX;
            }
            self.subwc = 1;
        } else {
            if self.subwc > 1 {
                for k in 0..self.bins {
                    self.lmin_flag[k] |= k_mod[k];
                    let s = self.actmin_sub[k].min(self.pmin_u[k]);
                    if s < f64::MAX {
                        self.sigma[k] = s.max(TINY);
                        self.pmin_u[k] = s;
                    }
                }
            }
            self.subwc += 1;
        }
    }
}

/// M(D) of Martin 2001 (Table III), interpolated linearly.
fn martin_m(d: f64) -> f64 {
    const D: [f64; 14] = [
        1.0, 2.0, 5.0, 8.0, 10.0, 15.0, 20.0, 30.0, 40.0, 60.0, 80.0, 120.0, 140.0, 160.0,
    ];
    const M: [f64; 14] = [
        0.0, 0.26, 0.48, 0.58, 0.61, 0.668, 0.705, 0.762, 0.8, 0.841, 0.865, 0.89, 0.9, 0.91,
    ];
    if d <= D[0] {
        return M[0];
    }
    for i in 1..D.len() {
        if d <= D[i] {
            let t = (d - D[i - 1]) / (D[i] - D[i - 1]);
            return M[i - 1] + t * (M[i] - M[i - 1]);
        }
    }
    M[M.len() - 1]
}

/// RNNoise, crossfaded with the dry signal at the floor gain: the attenuation never exceeds
/// the level, and what the network passes keeps its level.
struct Rnnoise {
    state: Box<nnnoiseless::DenoiseState<'static>>,
    input: Vec<f32>,
    /// Dry input of the previous frame: the network output is one frame late.
    delayed: Vec<f32>,
    frame_in: Vec<f32>,
    frame_out: Vec<f32>,
    dry: f32,
    /// The first frame of the network is a fade-in: it is replaced by the dry signal.
    frames: u64,
}

impl Rnnoise {
    fn new(gmin: f64) -> Self {
        Rnnoise {
            state: nnnoiseless::DenoiseState::new(),
            input: Vec::with_capacity(RNNOISE_FRAME),
            delayed: vec![0.0; RNNOISE_FRAME],
            frame_in: vec![0.0; RNNOISE_FRAME],
            frame_out: vec![0.0; RNNOISE_FRAME],
            dry: gmin as f32,
            frames: 0,
        }
    }

    fn process(&mut self, input: &[f32], out: &mut Vec<f32>) -> (f64, f64) {
        let mut energy = (0.0, 0.0);
        let mut rest = input;
        while !rest.is_empty() {
            let take = (RNNOISE_FRAME - self.input.len()).min(rest.len());
            self.input.extend_from_slice(&rest[..take]);
            rest = &rest[take..];
            if self.input.len() < RNNOISE_FRAME {
                continue;
            }
            for (d, x) in self.frame_in.iter_mut().zip(&self.input) {
                *d = x * RNNOISE_SCALE;
            }
            self.state
                .process_frame(&mut self.frame_out, &self.frame_in);
            let sound = self.delayed.iter().any(|v| v.abs() >= SILENCE);
            for (y, x) in self.frame_out.iter().zip(&self.delayed) {
                let v = if sound && self.frames > 1 {
                    (1.0 - self.dry) * y / RNNOISE_SCALE + self.dry * x
                } else {
                    // Fade-in of the network, or squelch closed.
                    if sound { *x } else { 0.0 }
                };
                if sound {
                    energy.0 += (*x as f64).powi(2);
                    energy.1 += (v as f64).powi(2);
                }
                out.push(v);
            }
            self.delayed.copy_from_slice(&self.input);
            self.input.clear();
            self.frames += 1;
        }
        energy
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::tone_fit_at;
    use std::f64::consts::TAU;

    const FS: f64 = 48_000.0;

    /// Gaussian-ish white noise (sum of four uniforms), deterministic.
    fn noise(n: usize, rms: f32, seed: u64) -> Vec<f32> {
        let mut s = seed.max(1);
        let mut uni = move || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 40) as f32 / (1u64 << 24) as f32 - 0.5
        };
        // Variance of the sum of four uniforms in [-0.5, 0.5): 1/3.
        let k = rms * 3f32.sqrt();
        (0..n)
            .map(|_| k * (uni() + uni() + uni() + uni()))
            .collect()
    }

    /// Two tones keyed like syllables: 300 ms on, 200 ms off.
    fn keyed_tones(n: usize, amp: f32) -> Vec<f32> {
        (0..n)
            .map(|i| {
                let t = i as f64 / FS;
                if (t / 0.5).fract() < 0.6 {
                    amp * ((TAU * 700.0 * t).sin() + (TAU * 1600.0 * t).sin()) as f32 / 2.0
                } else {
                    0.0
                }
            })
            .collect()
    }

    fn run(config: NrConfig, x: &[f32]) -> Vec<f32> {
        let mut nr = NoiseReducer::new(FS, config);
        let mut y = Vec::new();
        for block in x.chunks(1200) {
            nr.process(block, &mut y);
        }
        nr.finish(&mut y);
        let d = nr.delay_samples();
        assert_eq!(y.len(), x.len() + d);
        y.drain(..d);
        y
    }

    fn db(p: f64) -> f64 {
        10.0 * p.max(1e-30).log10()
    }

    fn power(x: &[f32]) -> f64 {
        x.iter().map(|v| (*v as f64).powi(2)).sum::<f64>() / x.len().max(1) as f64
    }

    /// Samples where the keyed tones are on, after `skip` seconds, with a margin of 20 ms.
    fn on_off(n: usize, skip: f64) -> (Vec<usize>, Vec<usize>) {
        let (mut on, mut off) = (Vec::new(), Vec::new());
        for i in (skip * FS) as usize..n {
            let phase = (i as f64 / FS / 0.5).fract();
            if (0.04..0.56).contains(&phase) {
                on.push(i);
            } else if (0.64..0.96).contains(&phase) {
                off.push(i);
            }
        }
        (on, off)
    }

    fn pick(x: &[f32], idx: &[usize]) -> Vec<f32> {
        idx.iter().map(|&i| x[i]).collect()
    }

    #[test]
    fn the_window_is_32_ms_at_half_overlap_and_reconstructs_exactly() {
        // With the floor gain at 1 every gain is 1: sqrt-Hann squared sums to 1 and the
        // output is the input delayed.
        let mut sp = Spectral::new(FS, 1.0);
        let x = noise(20_000, 0.1, 7);
        let mut y = Vec::new();
        sp.process(&x, &mut y);
        assert_eq!((sp.len, sp.hop), (1536, 768));
        let d = sp.len - sp.hop;
        for (i, v) in y.iter().enumerate().skip(d) {
            assert!((v - x[i - d]).abs() < 1e-5, "sample {i}");
        }
    }

    #[test]
    fn spectral_subtraction_cleans_keyed_tones_in_noise() {
        let n = (8.0 * FS) as usize;
        let clean = keyed_tones(n, 0.3);
        let nz = noise(n, 0.05, 3);
        let x: Vec<f32> = clean.iter().zip(&nz).map(|(a, b)| a + b).collect();
        let y = run(NrConfig::new(NrMethod::Spectral), &x);
        let (on, off) = on_off(n, 2.0);

        // Noise between the syllables: down by close to the level, not more.
        let drop = db(power(&pick(&y, &off))) - db(power(&pick(&x, &off)));
        assert!((-16.5..-11.0).contains(&drop), "noise change {drop:.1} dB");
        // Tones kept within 1.5 dB.
        let tx = tone_fit_at(&x, &on, FS, &[700.0, 1600.0]);
        let ty = tone_fit_at(&y, &on, FS, &[700.0, 1600.0]);
        let loss = db(ty.signal_power()) - db(tx.signal_power());
        assert!(loss > -1.5, "tones change {loss:.1} dB");
        // SINAD while the tones are on improves.
        let (before, after) = (tx.sinad_db(), ty.sinad_db());
        assert!(after > before + 6.0, "SINAD {before:.1} -> {after:.1} dB");
    }

    #[test]
    fn the_level_sets_the_largest_attenuation() {
        let n = (6.0 * FS) as usize;
        let x = noise(n, 0.05, 11);
        for level in [6.0, 15.0, 25.0] {
            let y = run(
                NrConfig {
                    method: NrMethod::Spectral,
                    level_db: level,
                },
                &x,
            );
            let tail = (3.0 * FS) as usize..n;
            let change = db(power(&y[tail.clone()])) - db(power(&x[tail]));
            assert!(
                change > -level - 1.0 && change < -level + 3.0,
                "level {level}: noise change {change:.1} dB"
            );
        }
    }

    #[test]
    fn the_noise_estimate_follows_a_level_change() {
        // Noise 10 dB higher after 4 s: a sudden rise is followed when the minimum search
        // window (1.5 s) has passed it; 2 s later the noise is again attenuated by the level.
        let n = (9.0 * FS) as usize;
        let mut x = noise(n, 0.02, 5);
        for v in &mut x[(4.0 * FS) as usize..] {
            *v *= 3.162;
        }
        let y = run(NrConfig::new(NrMethod::Spectral), &x);
        let late = (6.0 * FS) as usize..(6.5 * FS) as usize;
        let change = db(power(&y[late.clone()])) - db(power(&x[late]));
        assert!(change < -13.5, "2 s after the rise: {change:.1} dB");
    }

    #[test]
    fn silence_passes_and_does_not_reset_the_estimate() {
        // Noise, 1 s of exact silence (squelch closed), noise again: the silence stays
        // silent and the noise after it is attenuated at once.
        let n = (7.0 * FS) as usize;
        let mut x = noise(n, 0.05, 9);
        let gap = (4.0 * FS) as usize..(5.0 * FS) as usize;
        x[gap.clone()].fill(0.0);
        let y = run(NrConfig::new(NrMethod::Spectral), &x);
        assert!(
            y[gap.start + 2000..gap.end - 2000]
                .iter()
                .all(|v| *v == 0.0)
        );
        let after = gap.end + 2000..gap.end + (0.3 * FS) as usize;
        let change = db(power(&y[after.clone()])) - db(power(&x[after]));
        assert!(change < -11.0, "after the silence: {change:.1} dB");
    }

    #[test]
    fn the_output_does_not_depend_on_the_block_size() {
        let n = (2.0 * FS) as usize;
        let x: Vec<f32> = keyed_tones(n, 0.3)
            .iter()
            .zip(noise(n, 0.05, 2))
            .map(|(a, b)| a + b)
            .collect();
        for method in [NrMethod::Spectral, NrMethod::Rnnoise] {
            let a = run(NrConfig::new(method), &x);
            let mut nr = NoiseReducer::new(FS, NrConfig::new(method));
            let mut b = Vec::new();
            for block in x.chunks(333) {
                nr.process(block, &mut b);
            }
            nr.finish(&mut b);
            b.drain(..nr.delay_samples());
            assert_eq!(a, b, "{method:?}");
        }
    }

    #[test]
    fn rnnoise_attenuates_noise_within_the_level_and_keeps_the_delay() {
        let n = (4.0 * FS) as usize;
        let x = noise(n, 0.05, 13);
        let y = run(NrConfig::new(NrMethod::Rnnoise), &x);
        let tail = (1.0 * FS) as usize..n;
        let change = db(power(&y[tail.clone()])) - db(power(&x[tail]));
        // Dry mixed at -15 dB: never quieter than that. How much the network removes from
        // white noise depends on its level (from 2 to 40 dB): only the limit is checked.
        assert!(
            (-15.5..0.5).contains(&change),
            "noise change {change:.1} dB"
        );

        // Alignment: a loud harmonic burst comes out where it went in.
        let burst: Vec<f32> = (0..n)
            .map(|i| {
                let t = i as f64 / FS;
                if (1.0..2.0).contains(&t) {
                    let mut v = 0.0;
                    for h in 1..8 {
                        v += (TAU * 150.0 * h as f64 * t).sin() / h as f64;
                    }
                    0.2 * v as f32
                } else {
                    0.0
                }
            })
            .collect();
        let x: Vec<f32> = burst
            .iter()
            .zip(noise(n, 0.005, 4))
            .map(|(a, b)| a + b)
            .collect();
        let y = run(NrConfig::new(NrMethod::Rnnoise), &x);
        let corr = |lag: isize| -> f64 {
            ((1.2 * FS) as usize..(1.8 * FS) as usize)
                .map(|i| x[i] as f64 * y[(i as isize + lag) as usize] as f64)
                .sum()
        };
        let best = (-40..=40)
            .max_by(|a, b| corr(*a).total_cmp(&corr(*b)))
            .unwrap();
        assert!(best.abs() <= 4, "lag {best}");
    }

    #[test]
    fn the_level_can_change_in_place() {
        let n = (6.0 * FS) as usize;
        let x = noise(n, 0.05, 21);
        let mut nr = NoiseReducer::new(FS, NrConfig::new(NrMethod::Spectral));
        let mut y = Vec::new();
        let half = n / 2;
        nr.process(&x[..half], &mut y);
        nr.set_level_db(6.0);
        nr.process(&x[half..], &mut y);
        nr.finish(&mut y);
        y.drain(..nr.delay_samples());
        let first = (2.0 * FS) as usize..half;
        let second = half + (0.2 * FS) as usize..n;
        let c1 = db(power(&y[first.clone()])) - db(power(&x[first]));
        let c2 = db(power(&y[second.clone()])) - db(power(&x[second]));
        assert!(c1 < -12.0 && (-7.0..-3.0).contains(&c2), "{c1:.1} {c2:.1}");
    }

    #[test]
    fn methods_parse_and_martin_m_interpolates() {
        assert_eq!(NrMethod::parse("Spectral"), Some(NrMethod::Spectral));
        assert_eq!(NrMethod::parse("rnnoise"), Some(NrMethod::Rnnoise));
        assert_eq!(NrMethod::parse("wiener"), None);
        assert!((martin_m(96.0) - 0.875).abs() < 1e-9);
        assert_eq!(martin_m(1.0), 0.0);
        assert_eq!(martin_m(500.0), 0.91);
    }
}
