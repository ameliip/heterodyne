//! Automatic narrow-line notch for the channel IQ of an analog VFO.
//!
//! A narrow unmodulated carrier inside an NFM channel makes the discriminator produce a
//! constant tone (or a beat against the wanted signal). The notcher looks for stable,
//! narrow spectral lines in the channel, learns their frequency and subtracts them with a
//! complex adaptive canceller before the discriminator. Wideband modulation changes its
//! spectrum continuously, so it is not tracked.

use std::f64::consts::TAU;

use heterodyne_core::Cf32;
use rustfft::{Fft, FftPlanner};

/// Samples per analysis frame.
const FFT_SIZE: usize = 2048;
/// New samples between successive frames.
const HOP: usize = FFT_SIZE / 2;
/// Maximum number of tracked lines in one channel.
pub const MAX_LINES: usize = 8;
/// Frames a line must be seen before it is notched: rejects speech and modulation peaks.
const HITS_TO_ACTIVATE: u8 = 3;
/// Frames a line may be missing before it is forgotten.
const MISSES_TO_DROP: u8 = 3;
/// Minimum peak power above the passband median, in dB.
const MIN_SNR_DB: f32 = 10.0;
/// -3 dB half-width of each notch inside the channel.
const NOTCH_HALF_WIDTH_HZ: f64 = 150.0;
/// Largest frequency difference between a detection and its track, in Hz.
const MATCH_TOLERANCE_HZ: f64 = 150.0;

struct Line {
    freq_hz: f64,
    omega: f64,
    phase: f64,
    estimate: Cf32,
    strength: f32,
    hits: u8,
    misses: u8,
}

impl Line {
    fn active(&self) -> bool {
        self.hits >= HITS_TO_ACTIVATE
    }
}

/// Adaptive periodic-line canceller working on the complex channel signal at `sample_rate`.
pub struct AutoNotch {
    sample_rate: f64,
    bandwidth_hz: f64,
    alpha: f32,
    fft: std::sync::Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    history: Vec<Cf32>,
    spectrum: Vec<Cf32>,
    mags: Vec<f32>,
    lines: Vec<Line>,
}

impl AutoNotch {
    /// * `sample_rate`: channel sample rate (the DDC output rate).
    /// * `bandwidth_hz`: nominal channel bandwidth; lines outside its passband are ignored.
    pub fn new(sample_rate: f64, bandwidth_hz: f64) -> Self {
        let alpha = 1.0 - (-TAU * NOTCH_HALF_WIDTH_HZ / sample_rate).exp();
        let window: Vec<f32> = (0..FFT_SIZE)
            .map(|i| {
                let x = TAU * i as f64 / (FFT_SIZE - 1) as f64;
                (0.5 - 0.5 * x.cos()) as f32
            })
            .collect();
        AutoNotch {
            sample_rate,
            bandwidth_hz,
            alpha: alpha as f32,
            fft: FftPlanner::new().plan_fft_forward(FFT_SIZE),
            window,
            history: Vec::with_capacity(FFT_SIZE + HOP),
            spectrum: vec![Cf32::default(); FFT_SIZE],
            mags: vec![0.0; FFT_SIZE],
            lines: Vec::new(),
        }
    }

    /// Number of lines currently being notched.
    pub fn line_count(&self) -> usize {
        self.lines.iter().filter(|line| line.active()).count()
    }

    /// Frequencies of the lines currently being notched, in Hz relative to the channel center.
    pub fn line_frequencies_hz(&self) -> Vec<f64> {
        let mut out: Vec<f64> = self
            .lines
            .iter()
            .filter(|line| line.active())
            .map(|line| line.freq_hz)
            .collect();
        out.sort_by(f64::total_cmp);
        out
    }

    /// Clears all tracks and detections (for example after retuning).
    pub fn reset(&mut self) {
        self.history.clear();
        self.lines.clear();
    }

    /// Detects and removes the narrow stable lines in `samples`, in place.
    ///
    /// Detection works on the untouched input; filtering applies to the same block using the
    /// lines already confirmed before it.
    pub fn process(&mut self, samples: &mut [Cf32]) {
        for sample in samples.iter_mut() {
            let raw = *sample;
            self.history.push(raw);
            if self.history.len() >= FFT_SIZE {
                self.analyze();
                self.history.drain(..HOP);
            }
            let mut y = raw;
            for line in &mut self.lines {
                line.phase += line.omega;
                if line.phase >= TAU {
                    line.phase -= TAU;
                } else if line.phase < 0.0 {
                    line.phase += TAU;
                }
                if !line.active() {
                    continue;
                }
                let phase = line.phase as f32;
                let reference = Cf32::new(phase.cos(), phase.sin());
                let base = y * reference.conj();
                line.estimate += (base - line.estimate) * self.alpha;
                y -= line.estimate * reference;
            }
            *sample = y;
        }
    }

    fn analyze(&mut self) {
        for (dst, (&src, &window)) in self
            .spectrum
            .iter_mut()
            .zip(self.history[..FFT_SIZE].iter().zip(&self.window))
        {
            *dst = src * window;
        }
        self.fft.process(&mut self.spectrum);
        for (mag, bin) in self.mags.iter_mut().zip(&self.spectrum) {
            *mag = bin.norm();
        }

        let bin_hz = self.sample_rate / FFT_SIZE as f64;
        let limit_hz = (0.45 * self.bandwidth_hz).min(0.45 * self.sample_rate);
        let limit = ((limit_hz / bin_hz).floor() as usize).min(FFT_SIZE / 2 - 1);

        let mut pass = Vec::with_capacity(2 * limit + 1);
        for k in 0..=limit {
            pass.push(self.mags[k]);
        }
        for k in (FFT_SIZE - limit)..FFT_SIZE {
            pass.push(self.mags[k]);
        }
        pass.sort_by(f32::total_cmp);
        let median = pass[pass.len() / 2].max(f32::MIN_POSITIVE);
        let threshold = median * 10.0_f32.powf(MIN_SNR_DB / 20.0);

        let mut candidates = Vec::new();
        let consider = |k: usize, candidates: &mut Vec<(f64, f32)>| {
            if k == 0 {
                return;
            }
            let center = self.mags[k];
            if center < threshold {
                return;
            }
            let prev = self.mags[(k + FFT_SIZE - 1) % FFT_SIZE];
            let next = self.mags[(k + 1) % FFT_SIZE];
            if center < prev || center < next || (center == prev && center == next) {
                return;
            }
            let denom = prev - 2.0 * center + next;
            let delta = if denom.abs() > f32::EPSILON {
                (0.5 * (prev - next) / denom).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let signed_bin = if k <= FFT_SIZE / 2 {
                k as f64
            } else {
                k as f64 - FFT_SIZE as f64
            };
            candidates.push(((signed_bin + f64::from(delta)) * bin_hz, center));
        };
        for k in 0..=limit {
            consider(k, &mut candidates);
        }
        for k in (FFT_SIZE - limit)..FFT_SIZE {
            consider(k, &mut candidates);
        }
        candidates.sort_by(|a, b| b.1.total_cmp(&a.1));
        candidates.truncate(MAX_LINES * 2);

        let mut matched = vec![false; self.lines.len()];
        for &(freq_hz, strength) in &candidates {
            let mut best: Option<(usize, f64)> = None;
            for (i, line) in self.lines.iter().enumerate() {
                if matched[i] {
                    continue;
                }
                let distance = (line.freq_hz - freq_hz).abs();
                if distance <= MATCH_TOLERANCE_HZ
                    && best.is_none_or(|(_, best_distance)| distance < best_distance)
                {
                    best = Some((i, distance));
                }
            }
            if let Some((i, _)) = best {
                matched[i] = true;
                let line = &mut self.lines[i];
                line.freq_hz = 0.5 * line.freq_hz + 0.5 * freq_hz;
                line.omega = TAU * line.freq_hz / self.sample_rate;
                line.strength = strength;
                line.hits = line.hits.saturating_add(1);
                line.misses = 0;
            } else if self.lines.len() < MAX_LINES {
                self.lines.push(Line {
                    freq_hz,
                    omega: TAU * freq_hz / self.sample_rate,
                    phase: 0.0,
                    estimate: Cf32::default(),
                    strength,
                    hits: 1,
                    misses: 0,
                });
                matched.push(true);
            }
        }
        for (i, line) in self.lines.iter_mut().enumerate() {
            if !matched[i] {
                line.misses = line.misses.saturating_add(1);
            }
        }
        self.lines.retain(|line| line.misses <= MISSES_TO_DROP);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(freq: f64, amp: f32, n: usize, fs: f64) -> Vec<Cf32> {
        (0..n)
            .map(|i| {
                let phase = TAU * freq * i as f64 / fs;
                Cf32::new(phase.cos() as f32, phase.sin() as f32) * amp
            })
            .collect()
    }

    fn power_at(x: &[Cf32], freq: f64, fs: f64) -> f64 {
        let mut re = 0.0;
        let mut im = 0.0;
        for (i, s) in x.iter().enumerate() {
            let phase = -TAU * freq * i as f64 / fs;
            re += s.re as f64 * phase.cos() - s.im as f64 * phase.sin();
            im += s.re as f64 * phase.sin() + s.im as f64 * phase.cos();
        }
        let n = x.len() as f64;
        (re * re + im * im) / (n * n)
    }

    #[test]
    fn removes_stable_narrow_lines_and_keeps_other_frequencies() {
        let fs = 50_000.0;
        let n = 30_000;
        let lines = [-4016.0, -2681.0, -551.0, 1500.0];
        let mut signal = vec![Cf32::default(); n];
        for &f in &lines {
            for (s, add) in signal.iter_mut().zip(line(f, 0.25, n, fs)) {
                *s += add;
            }
        }
        let mut notch = AutoNotch::new(fs, 12_500.0);
        let mut out = signal.clone();
        notch.process(&mut out);
        assert_eq!(
            notch.line_count(),
            lines.len(),
            "lines: {:?}",
            notch.line_frequencies_hz()
        );
        let tail_in = &signal[10_000..];
        let tail_out = &out[10_000..];
        for &f in &lines {
            let before = power_at(tail_in, f, fs);
            let after = power_at(tail_out, f, fs);
            let drop_db = 10.0 * (after / before).log10();
            assert!(drop_db < -20.0, "{f} Hz: only {drop_db:.1} dB");
        }
    }

    #[test]
    fn ignores_broadband_noise() {
        let fs = 50_000.0;
        let mut state = 0x1234_5678u32;
        let mut noise = Vec::with_capacity(50_000);
        for _ in 0..50_000 {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let re = ((state >> 8) as f32 / 16_777_216.0) - 1.0;
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let im = ((state >> 8) as f32 / 16_777_216.0) - 1.0;
            noise.push(Cf32::new(re * 0.1, im * 0.1));
        }
        let mut notch = AutoNotch::new(fs, 12_500.0);
        notch.process(&mut noise);
        assert_eq!(
            notch.line_count(),
            0,
            "lines: {:?}",
            notch.line_frequencies_hz()
        );
    }
}
