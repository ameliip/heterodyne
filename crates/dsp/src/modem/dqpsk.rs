//! π/4-DQPSK modem with differential detection (TETRA: 18 kbaud, 0.35 roll-off).
//!
//! Chain, for every channel sample:
//!
//! 1. frequency correction (NCO), driven by the rotation estimated on the symbols (item 5)
//!    when the signal is there; that estimate is ambiguous by a quarter of the symbol rate
//!    (4500 Hz), and the spectrum centroid after the matched filter resolves it: if the
//!    centroid is far from zero, the NCO jumps by 4500 Hz toward it;
//! 2. root raised cosine matched filter;
//! 3. feedforward clock recovery as in Oerder-Meyr: the symbol-rate line of |y|² gives
//!    the sampling phase, averaged over a few hundred symbols and kept continuous (no
//!    jumps of one symbol when the phase crosses zero);
//! 4. cubic interpolation at the symbol instant;
//! 5. differential detection d = y(k)·conj(y(k−1)); the residual rotation per symbol is
//!    estimated from −d⁴ (with π/4-DQPSK d⁴ is always −|d|⁴) and removed;
//! 6. decision: +π/4 → 00, +3π/4 → 01, −π/4 → 10, −3π/4 → 11 (ETSI EN 300 392-2, 5.5.2,
//!    as `float_to_bits` of osmo-tetra).
//!
//! The modem does not know the bursts: it delivers one symbol after another with its
//! instant.

use std::f64::consts::{PI, TAU};

use heterodyne_core::Cf32;

use crate::fir::Fir;

/// Matched filter symbols on each side.
const RRC_SPAN: f64 = 8.0;
/// Time constant of the clock estimate, in symbols.
const TIMING_SYMBOLS: f64 = 200.0;
/// Time constant of the fine rotation estimate, in symbols.
const ROTATION_SYMBOLS: f64 = 48.0;
/// Gain with which the estimated rotation corrects the NCO, per symbol (time constant
/// of about 1/gain symbols).
const FINE_LOOP_GAIN: f64 = 1.0 / 400.0;
/// Time constant of the spectrum centroid, in symbols.
const COARSE_SYMBOLS: f64 = 300.0;
/// Centroid, in fractions of the symbol rate, beyond which the fine estimate has locked
/// onto an image (at 4500 Hz from the carrier the centroid usually sees more than 2000;
/// locked correctly, at most a few hundred Hz for the frequency correction range of the
/// sync bursts).
const ALIAS_CENTROID: f64 = 1.0 / 12.0;
/// Symbols of wait after lock or after a jump, for the centroid to renew (before that
/// the noise or the old frequency still counts).
const ALIAS_HOLDOFF: u64 = 3 * COARSE_SYMBOLS as u64;
/// Quality (|mean of −d⁴| over the mean of |d|⁴: it does not depend on a constant
/// rotation, hence not on the frequency offset) above which the signal is there and the
/// fine estimate drives the NCO. Below [`UNLOCK_QUALITY`] the NCO stays still.
const LOCK_QUALITY: f64 = 0.6;
const UNLOCK_QUALITY: f64 = 0.3;
/// Maximum frequency correction, in fractions of the symbol rate (9000 Hz): a signal
/// farther than that from the channel is not its own.
const MAX_OFFSET_SYMBOLS: f64 = 0.5;

/// A received symbol.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DqpskSymbol {
    /// Two bits, the first in the high bit: 0b00 (+π/4), 0b01 (+3π/4), 0b10 (−π/4), 0b11 (−3π/4).
    pub dibit: u8,
    /// Measured phase jump, in units of π/4 (ideally ±1 or ±3).
    pub phase: f32,
    /// Symbol instant in input samples from the start of the stream, already net of the
    /// matched filter delay.
    pub at: f64,
}

/// π/4-DQPSK receiver: complex channel samples → symbols.
pub struct DqpskReceiver {
    sps: f64,
    filter: Fir<Cf32>,
    /// Matched filter delay in samples.
    filter_delay: f64,
    /// Correction NCO: phase and step in radians per sample.
    nco_phase: f64,
    nco_step: f64,
    /// Last four filtered samples (the most recent at the end).
    hist: [Cf32; 4],
    /// Samples processed.
    n: u64,
    /// Phasor e^{−j2πn/sps} of the clock line, and its moving average weighted with |y|².
    clock_phasor: (f64, f64),
    clock_step: (f64, f64),
    clock_sum: (f64, f64),
    clock_coef: f64,
    /// Fast mean of |y|² (about two symbols): it is removed before the clock line,
    /// otherwise its constant part, multiplied by the phasor, rotates and drags the
    /// estimate when the signal appears.
    power_mean: f64,
    power_coef: f64,
    /// Sampling phase delay in samples, kept continuous.
    tau: f64,
    tau_valid: bool,
    /// Position, in symbols, of the previous sample: a symbol is born when the integer
    /// part grows.
    prev_pos: f64,
    prev_symbol: Option<Cf32>,
    /// Mean of −d⁴/|d|³ (rotation) and of |d|.
    rot_sum: (f64, f64),
    mag_sum: f64,
    rot_coef: f64,
    locked: bool,
    /// Spectrum centroid (mean of Im(y·conj(y_prev))) and mean power.
    coarse_num: f64,
    coarse_den: f64,
    coarse_coef: f64,
    coarse_prev: Cf32,
    max_step: f64,
    /// NCO jump for an image (a quarter of the symbol rate) and symbol before which no
    /// other is made.
    alias_step: f64,
    alias_wait: u64,
    /// Jumps made.
    alias_jumps: u64,
    /// Correction of the last locked symbol; sum of the quality over the locked symbols
    /// and their number.
    locked_step: Option<f64>,
    quality_sum: f64,
    quality_n: u64,
    symbols: u64,
}

impl DqpskReceiver {
    /// * `sample_rate`: channel sample rate (at least 3 per symbol).
    /// * `symbol_rate`: symbols per second.
    /// * `rolloff`: roll-off of the root raised cosine filter.
    pub fn new(sample_rate: f64, symbol_rate: f64, rolloff: f64) -> Self {
        let sps = sample_rate / symbol_rate;
        assert!(sps >= 3.0, "at least 3 samples per symbol are needed");
        let half = (RRC_SPAN * sps).round() as i64;
        let mut taps: Vec<f32> = (-half..=half)
            .map(|i| rrc(i as f64 / sps, rolloff) as f32)
            .collect();
        let energy: f32 = taps.iter().map(|t| t * t).sum();
        taps.iter_mut().for_each(|t| *t /= energy.sqrt());
        let step = -TAU / sps;
        DqpskReceiver {
            sps,
            filter: Fir::new(&taps),
            filter_delay: half as f64,
            nco_phase: 0.0,
            nco_step: 0.0,
            hist: [Cf32::default(); 4],
            n: 0,
            clock_phasor: (1.0, 0.0),
            clock_step: (step.cos(), step.sin()),
            clock_sum: (0.0, 0.0),
            clock_coef: 1.0 / (TIMING_SYMBOLS * sps),
            power_mean: 0.0,
            power_coef: 1.0 / (2.0 * sps),
            tau: 0.0,
            tau_valid: false,
            prev_pos: 0.0,
            prev_symbol: None,
            rot_sum: (0.0, 0.0),
            mag_sum: 0.0,
            rot_coef: 1.0 / ROTATION_SYMBOLS,
            locked: false,
            coarse_num: 0.0,
            coarse_den: 0.0,
            coarse_coef: 1.0 / (COARSE_SYMBOLS * sps),
            coarse_prev: Cf32::default(),
            max_step: TAU * MAX_OFFSET_SYMBOLS / sps,
            alias_step: TAU * 0.25 / sps,
            alias_wait: 0,
            alias_jumps: 0,
            locked_step: None,
            quality_sum: 0.0,
            quality_n: 0,
            symbols: 0,
        }
    }

    /// Samples per symbol.
    pub fn samples_per_symbol(&self) -> f64 {
        self.sps
    }

    /// Frequency correction in cycles per sample (multiply by the sample rate to get it in
    /// Hz): it is the estimated carrier offset, at the last locked symbol (without lock,
    /// the current one).
    pub fn frequency_offset(&self) -> f64 {
        self.locked_step.unwrap_or(self.nco_step) / TAU
    }

    /// True when the fine rotation estimate is reliable (signal present and clock
    /// locked).
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// Mean constellation quality on the locked symbols (without lock, the current one).
    pub fn locked_quality(&self) -> f64 {
        if self.quality_n == 0 {
            self.quality()
        } else {
            self.quality_sum / self.quality_n as f64
        }
    }

    /// Differential constellation quality (0-1): 1 when every phase jump falls exactly
    /// on ±π/4 or ±3π/4.
    pub fn quality(&self) -> f64 {
        (self.rot_sum.0.hypot(self.rot_sum.1) / self.mag_sum.max(1e-30)).min(1.0)
    }

    /// NCO jumps made to get out of an image of the fine estimate.
    pub fn alias_jumps(&self) -> u64 {
        self.alias_jumps
    }

    /// Symbols delivered so far.
    pub fn symbols(&self) -> u64 {
        self.symbols
    }

    /// Processes a block of samples and queues the symbols found.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<DqpskSymbol>) {
        for &x in input {
            self.push(x, out);
        }
    }

    fn push(&mut self, x: Cf32, out: &mut Vec<DqpskSymbol>) {
        // 1. Frequency correction.
        let (s, c) = self.nco_phase.sin_cos();
        let mixed = x * Cf32::new(c as f32, -s as f32);
        self.nco_phase = (self.nco_phase + self.nco_step) % TAU;

        // 2. Matched filter.
        let y = self.filter.push(mixed);
        self.hist.rotate_left(1);
        self.hist[3] = y;

        // Spectrum centroid (only during acquisition does it correct the NCO).
        let p = f64::from(y.norm_sqr());
        let im = f64::from((y * self.coarse_prev.conj()).im);
        self.coarse_prev = y;
        self.coarse_num += self.coarse_coef * (im - self.coarse_num);
        self.coarse_den += self.coarse_coef * (p - self.coarse_den);

        // 3. Clock line: Σ (|y|² − mean) e^{−j2πn/sps}.
        self.power_mean += self.power_coef * (p - self.power_mean);
        let ac = p - self.power_mean;
        let (pr, pi) = self.clock_phasor;
        self.clock_sum.0 += self.clock_coef * (ac * pr - self.clock_sum.0);
        self.clock_sum.1 += self.clock_coef * (ac * pi - self.clock_sum.1);
        let (sr, si) = self.clock_step;
        self.clock_phasor = (pr * sr - pi * si, pr * si + pi * sr);
        if self.n.is_multiple_of(4096) {
            let m = self.clock_phasor.0.hypot(self.clock_phasor.1);
            self.clock_phasor = (self.clock_phasor.0 / m, self.clock_phasor.1 / m);
        }
        // Maxima of |y|² at n = tau + k·sps.
        let raw = -self.clock_sum.1.atan2(self.clock_sum.0) / TAU * self.sps;
        if self.tau_valid {
            let mut d = (raw - self.tau) % self.sps;
            if d > self.sps / 2.0 {
                d -= self.sps;
            } else if d < -self.sps / 2.0 {
                d += self.sps;
            }
            self.tau += d;
        } else if self.n as f64 > 16.0 * self.sps {
            self.tau = raw;
            self.tau_valid = true;
            self.prev_pos = (self.n as f64 - 1.0 - self.tau) / self.sps;
        }

        // 4. A symbol falls between samples n−2 and n−1 (interpolated with n−3..n).
        if self.tau_valid {
            let m = self.n as f64 - 1.0;
            let pos = (m - self.tau) / self.sps;
            if pos.floor() > self.prev_pos.floor() {
                let k = pos.floor();
                let span = pos - self.prev_pos;
                let mu = if span > 0.0 {
                    ((k - self.prev_pos) / span).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let at = m - 1.0 + mu;
                let sym = cubic(&self.hist, mu as f32);
                self.symbol(sym, at, out);
            }
            self.prev_pos = pos;
        }
        self.n += 1;
    }

    fn symbol(&mut self, y: Cf32, at: f64, out: &mut Vec<DqpskSymbol>) {
        let Some(prev) = self.prev_symbol.replace(y) else {
            return;
        };
        let d = y * prev.conj();
        let (dr, di) = (f64::from(d.re), f64::from(d.im));
        let mag = dr.hypot(di);
        if mag > 0.0 {
            // −d⁴/|d|³: magnitude |d|, phase 4·rotation.
            let (d2r, d2i) = (dr * dr - di * di, 2.0 * dr * di);
            let (d4r, d4i) = (d2r * d2r - d2i * d2i, 2.0 * d2r * d2i);
            let k = mag.powi(3);
            self.rot_sum.0 += self.rot_coef * (-d4r / k - self.rot_sum.0);
            self.rot_sum.1 += self.rot_coef * (-d4i / k - self.rot_sum.1);
        }
        self.mag_sum += self.rot_coef * (mag - self.mag_sum);
        let q = self.quality();
        if self.locked {
            if q < UNLOCK_QUALITY {
                self.locked = false;
            }
        } else if q > LOCK_QUALITY && self.symbols > ROTATION_SYMBOLS as u64 {
            self.locked = true;
            self.alias_wait = self.symbols + ALIAS_HOLDOFF;
        }
        let rotation = self.rot_sum.1.atan2(self.rot_sum.0) / 4.0;
        if self.locked {
            self.nco_step = (self.nco_step + FINE_LOOP_GAIN * rotation / self.sps)
                .clamp(-self.max_step, self.max_step);
            // Im(y·conj(y_prev)) / |y|² ≈ mean frequency in radians per sample.
            let centroid = self.coarse_num / self.coarse_den.max(1e-30);
            let limit = TAU * ALIAS_CENTROID / self.sps;
            if self.symbols >= self.alias_wait && centroid.abs() > limit {
                let jump = self.alias_step.copysign(centroid);
                self.nco_step = (self.nco_step + jump).clamp(-self.max_step, self.max_step);
                self.alias_wait = self.symbols + ALIAS_HOLDOFF;
                self.alias_jumps += 1;
            }
            self.locked_step = Some(self.nco_step);
            self.quality_sum += q;
            self.quality_n += 1;
        }
        let phase = (di.atan2(dr) - rotation) / (PI / 4.0);
        // Brings it back into (−4, 4].
        let phase = if phase > 4.0 {
            phase - 8.0
        } else if phase <= -4.0 {
            phase + 8.0
        } else {
            phase
        };
        let dibit = match (phase > 0.0, phase.abs() > 2.0) {
            (true, false) => 0b00,
            (true, true) => 0b01,
            (false, false) => 0b10,
            (false, true) => 0b11,
        };
        self.symbols += 1;
        out.push(DqpskSymbol {
            dibit,
            phase: phase as f32,
            at: at - self.filter_delay,
        });
    }
}

/// Cubic Lagrange interpolation between `h[1]` (mu = 0) and `h[2]` (mu = 1).
fn cubic(h: &[Cf32; 4], mu: f32) -> Cf32 {
    // Nodes at −1, 0, 1, 2.
    let t = mu;
    let c0 = -t * (t - 1.0) * (t - 2.0) / 6.0;
    let c1 = (t + 1.0) * (t - 1.0) * (t - 2.0) / 2.0;
    let c2 = -(t + 1.0) * t * (t - 2.0) / 2.0;
    let c3 = (t + 1.0) * t * (t - 1.0) / 6.0;
    h[0] * c0 + h[1] * c1 + h[2] * c2 + h[3] * c3
}

/// Root raised cosine pulse, with the time in symbols.
pub fn rrc(t: f64, beta: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 + beta * (4.0 / PI - 1.0);
    }
    let edge = 1.0 / (4.0 * beta);
    if (t.abs() - edge).abs() < 1e-9 {
        let a = PI / (4.0 * beta);
        return beta / 2f64.sqrt() * ((1.0 + 2.0 / PI) * a.sin() + (1.0 - 2.0 / PI) * a.cos());
    }
    let num = (PI * t * (1.0 - beta)).sin() + 4.0 * beta * t * (PI * t * (1.0 + beta)).cos();
    num / (PI * t * (1.0 - (4.0 * beta * t).powi(2)))
}

/// Phase jump in units of π/4 of a dibit (the first bit in the high bit).
pub fn dibit_phase(dibit: u8) -> i8 {
    match dibit & 3 {
        0b00 => 1,
        0b01 => 3,
        0b10 => -1,
        _ => -3,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ideal π/4-DQPSK signal with root raised cosine filter, `sps` samples per symbol,
    /// with frequency offset and initial sampling phase.
    fn modulate(dibits: &[u8], sps: f64, offset: f64, freq_cps: f64) -> Vec<Cf32> {
        let mut phase = 0.0f64;
        let mut symbols = vec![(1.0f64, 0.0f64)];
        for &d in dibits {
            phase += f64::from(dibit_phase(d)) * PI / 4.0;
            symbols.push((phase.cos(), phase.sin()));
        }
        let n = ((symbols.len() as f64 + 8.0) * sps) as usize;
        (0..n)
            .map(|i| {
                let t = (i as f64 - offset) / sps;
                let k0 = t.round() as i64;
                let (mut re, mut im) = (0.0, 0.0);
                for k in (k0 - 8).max(0)..=(k0 + 8) {
                    if let Some(&(a, b)) = symbols.get(k as usize) {
                        let h = rrc(t - k as f64, 0.35);
                        re += a * h;
                        im += b * h;
                    }
                }
                let w = TAU * freq_cps * i as f64;
                let (s, c) = w.sin_cos();
                Cf32::new((re * c - im * s) as f32, (re * s + im * c) as f32)
            })
            .collect()
    }

    fn random_dibits(n: usize, seed: u64) -> Vec<u8> {
        let mut x = seed;
        (0..n)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                (x >> 30) as u8 & 3
            })
            .collect()
    }

    /// Finds the transmitted sequence in the symbols received after lock.
    fn errors_after_lock(sent: &[u8], got: &[DqpskSymbol], skip: usize) -> (usize, usize) {
        let got: Vec<u8> = got.iter().map(|s| s.dibit).collect();
        let probe = &got[skip..skip + 64];
        let at = (0..sent.len() - 64)
            .find(|&i| &sent[i..i + 64] == probe)
            .expect("sequence found");
        let n = (got.len() - skip).min(sent.len() - at);
        let errs = (0..n).filter(|&i| got[skip + i] != sent[at + i]).count();
        (errs, n)
    }

    #[test]
    fn dibit_mapping_matches_etsi() {
        assert_eq!(dibit_phase(0b00), 1);
        assert_eq!(dibit_phase(0b01), 3);
        assert_eq!(dibit_phase(0b10), -1);
        assert_eq!(dibit_phase(0b11), -3);
    }

    #[test]
    fn clean_signal_is_received_without_errors_at_any_timing_phase() {
        let sent = random_dibits(3000, 7);
        for offset in [0.0, 0.3, 1.7, 2.5, 3.9] {
            let sps = 4.063_492;
            let iq = modulate(&sent, sps, offset, 0.0);
            let mut rx = DqpskReceiver::new(sps * 18_000.0, 18_000.0, 0.35);
            let mut got = Vec::new();
            rx.process(&iq, &mut got);
            let (errs, n) = errors_after_lock(&sent, &got, 400);
            assert!(n > 2400, "offset {offset}: {n} symbols");
            assert_eq!(errs, 0, "offset {offset}");
            // The instant of symbol k is k·sps + offset samples (± 0.2 samples).
            let last = got.last().unwrap();
            let k = (last.at - offset) / sps;
            assert!((k - k.round()).abs() < 0.05, "instant {k}");
        }
    }

    #[test]
    fn frequency_offset_is_tracked_and_reported() {
        let sent = random_dibits(6000, 3);
        let sps = 4.0;
        let fs = 72_000.0;
        for hz in [-1500.0, -300.0, 700.0, 1900.0] {
            let iq = modulate(&sent, sps, 1.0, hz / fs);
            let mut rx = DqpskReceiver::new(fs, 18_000.0, 0.35);
            let mut got = Vec::new();
            rx.process(&iq, &mut got);
            let (errs, n) = errors_after_lock(&sent, &got, 2000);
            assert_eq!(errs, 0, "{hz} Hz on {n} symbols");
            let est = rx.frequency_offset() * fs;
            assert!((est - hz).abs() < 30.0, "{hz} Hz estimated {est:.1}");
            assert!(rx.locked());
        }
    }

    #[test]
    fn rotation_is_removed_symbol_by_symbol_while_the_loop_converges() {
        // At 2000 Hz the rotation is 0.7 rad per symbol (0.89 π/4, nearly at the decision
        // boundary): the NCO takes a few hundred symbols to bring it to zero, but the
        // symbols are right from the first hundred because the estimated rotation is
        // removed at once from each one.
        let sent = random_dibits(3000, 21);
        let fs = 72_000.0;
        let mut iq = modulate(&sent, 4.0, 1.5, 2000.0 / fs);
        // Noise at about 17 dB SNR: with the rotation not removed the symbols near the
        // decision boundary get it wrong.
        let mut x = 77u64;
        let mut uniform = || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x >> 11) as f32 / (1u64 << 53) as f32 - 0.5
        };
        for v in &mut iq {
            *v += Cf32::new(uniform(), uniform()) * 0.6;
        }
        let mut rx = DqpskReceiver::new(fs, 18_000.0, 0.35);
        let mut got = Vec::new();
        rx.process(&iq, &mut got);
        let (errs, n) = errors_after_lock(&sent, &got, 150);
        assert_eq!(errs, 0, "on {n} symbols");
    }

    #[test]
    fn offsets_beyond_the_ambiguity_are_resolved_by_the_centroid() {
        let sent = random_dibits(12_000, 5);
        let fs = 80_000.0;
        let sps = fs / 18_000.0;
        for hz in [3000.0, -3800.0, 2600.0] {
            let iq = modulate(&sent, sps, 0.5, hz / fs);
            let mut rx = DqpskReceiver::new(fs, 18_000.0, 0.35);
            let mut got = Vec::new();
            rx.process(&iq, &mut got);
            let (errs, n) = errors_after_lock(&sent, &got, 6000);
            assert_eq!(errs, 0, "{hz} Hz on {n} symbols");
            let est = rx.frequency_offset() * fs;
            assert!((est - hz).abs() < 30.0, "{hz} Hz estimated {est:.1}");
            assert_eq!(rx.alias_jumps(), 1, "{hz} Hz");
        }
    }

    #[test]
    fn noise_does_not_move_the_frequency() {
        let mut x = 1u64;
        let mut gauss = || {
            let mut s = 0.0;
            for _ in 0..12 {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                s += (x >> 11) as f64 / (1u64 << 53) as f64;
            }
            (s - 6.0) as f32
        };
        let noise: Vec<Cf32> = (0..400_000).map(|_| Cf32::new(gauss(), gauss())).collect();
        let mut rx = DqpskReceiver::new(72_000.0, 18_000.0, 0.35);
        let mut got = Vec::new();
        rx.process(&noise, &mut got);
        assert!(!rx.locked());
        assert!((rx.frequency_offset() * 72_000.0).abs() < 1.0);
    }

    #[test]
    fn symbol_clock_error_is_followed() {
        let sent = random_dibits(9000, 11);
        // Transmitter clock 100 ppm faster.
        let sps = 4.5 / (1.0 + 100e-6);
        let iq = modulate(&sent, sps, 2.0, 0.0);
        let mut rx = DqpskReceiver::new(4.5 * 18_000.0, 18_000.0, 0.35);
        let mut got = Vec::new();
        rx.process(&iq, &mut got);
        let (errs, n) = errors_after_lock(&sent, &got, 500);
        assert_eq!(errs, 0);
        assert!(n > 8000, "{n} symbols: no symbol lost or doubled");
    }
}
