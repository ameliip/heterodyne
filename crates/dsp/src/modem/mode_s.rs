//! Mode S demodulator (1090 MHz): pulse position modulation (PPM) at 1 Mbit/s.
//!
//! Every reply starts with an 8 µs preamble, four 0.5 µs pulses at 0, 1, 3.5 and 4.5 µs,
//! followed by 56 or 112 bits of 1 µs: pulse in the first half = 1, in the second = 0.
//! The demodulator works on the sample magnitude, so it does not matter at which frequency
//! the signal sits inside the band; it works at any sample rate from 2 MS/s up. The half
//! microsecond windows are integrated even across two samples (a sample is treated as
//! constant for its whole duration): thus at 2.4 MS/s, where half a microsecond is 1.2
//! samples, the preamble start is searched with steps of a quarter sample.
//!
//! The demodulator does not know the protocol: for every plausible preamble it proposes a
//! [`ModeSCandidate`] with 112 bits and leaves the decision to the caller (CRC check). If
//! the candidate is accepted it skips past the message, otherwise it tries the other
//! phases and then advances by one sample.

use heterodyne_core::Cf32;

/// Bits of the longest message.
pub const MODE_S_LONG_BITS: usize = 112;
/// Bits of the short message.
pub const MODE_S_SHORT_BITS: usize = 56;
/// Preamble duration in µs.
const PREAMBLE_US: f64 = 8.0;
/// Preamble pulses: start in µs, 0.5 µs long.
const PREAMBLE_PULSES: [f64; 4] = [0.0, 1.0, 3.5, 4.5];
/// Preamble stretches without pulses: start and end in µs. After 5 µs the stretch stops at
/// 7.5 to avoid picking up a phase error on the first bit.
const PREAMBLE_GAPS: [(f64, f64); 4] = [(0.5, 1.0), (1.5, 3.5), (4.0, 4.5), (5.0, 7.5)];
/// Every preamble pulse must exceed the mean level of the empty stretches by this much...
const PULSE_OVER_GAP: f64 = 1.5;
/// ...and their mean by this much.
const MEAN_OVER_GAP: f64 = 2.0;
/// The pulse mean must exceed the measured floor (mean noise magnitude) by this much.
const PULSE_OVER_NOISE: f64 = 2.0;
/// Time constant of the floor estimate, in seconds.
const NOISE_TIME_S: f64 = 0.002;
/// Samples used for the first floor estimate.
const NOISE_START_SAMPLES: usize = 2048;
/// Phases tried around a preamble, in sample fractions.
const PHASES: [f64; 7] = [0.0, -0.25, 0.25, -0.5, 0.5, 0.75, 1.0];

/// A preamble found, with the bits that follow it.
#[derive(Debug, Clone, PartialEq)]
pub struct ModeSCandidate {
    /// Preamble start in samples from the start of the stream (with the fraction).
    pub start: f64,
    /// 112 bits from the most significant; for a short message the first 56 count.
    pub bytes: [u8; 14],
    /// Reliability of every bit: difference between the two halves divided by their sum,
    /// from 0 (undecided) to 1.
    pub confidence: [f32; MODE_S_LONG_BITS],
    /// Mean magnitude of the preamble pulses (1.0 = full scale).
    pub level: f32,
    /// Mean magnitude of the noise around.
    pub noise: f32,
}

impl ModeSCandidate {
    pub fn bit(&self, i: usize) -> bool {
        self.bytes[i / 8] >> (7 - i % 8) & 1 == 1
    }

    /// Indices of the least reliable bits among the first `len`, least reliable first.
    pub fn weakest(&self, len: usize, count: usize) -> Vec<usize> {
        let mut idx: Vec<usize> = (0..len.min(MODE_S_LONG_BITS)).collect();
        idx.sort_by(|a, b| self.confidence[*a].total_cmp(&self.confidence[*b]));
        idx.truncate(count);
        idx
    }
}

/// Demodulator counters.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ModeSStats {
    /// Preambles that passed the thresholds.
    pub preambles: u64,
    /// Candidates proposed (a preamble gives up to five, one per phase).
    pub candidates: u64,
    /// Candidates accepted.
    pub accepted: u64,
}

/// Streaming Mode S demodulator. The result does not depend on how the input is split
/// into blocks.
#[derive(Debug)]
pub struct ModeSDemod {
    /// Samples per µs.
    spu: f64,
    noise_alpha: f32,
    noise: f32,
    /// Magnitude and floor of the samples still to be examined (plus a margin behind).
    mag: Vec<f32>,
    floor: Vec<f32>,
    /// Cumulative sums of `mag`: `prefix[k]` is the sum of the first `k`.
    prefix: Vec<f64>,
    /// Absolute index of the first sample in `mag`.
    base: u64,
    /// Next position to examine, absolute.
    pos: u64,
    stats: ModeSStats,
}

impl ModeSDemod {
    /// `sample_rate` in Hz, at least 2 MS/s.
    pub fn new(sample_rate: f64) -> Result<Self, String> {
        if !(sample_rate.is_finite() && sample_rate >= 1.99e6) {
            return Err(format!(
                "Mode S requires at least 2 MS/s, not {:.0} kS/s",
                sample_rate / 1e3
            ));
        }
        Ok(ModeSDemod {
            spu: sample_rate / 1e6,
            noise_alpha: (1.0 / (NOISE_TIME_S * sample_rate)) as f32,
            noise: 0.0,
            mag: Vec::new(),
            floor: Vec::new(),
            prefix: vec![0.0],
            base: 0,
            pos: 0,
            stats: ModeSStats::default(),
        })
    }

    pub fn stats(&self) -> ModeSStats {
        self.stats
    }

    /// Samples per µs.
    pub fn samples_per_us(&self) -> f64 {
        self.spu
    }

    /// Integral of the magnitude between two sample positions, relative to `base`.
    fn integral(&self, a: f64, b: f64) -> f64 {
        self.cumulative(b) - self.cumulative(a)
    }

    fn cumulative(&self, x: f64) -> f64 {
        let k = x.floor();
        let i = k as usize;
        if i >= self.mag.len() {
            return self.prefix[self.mag.len()];
        }
        self.prefix[i] + (x - k) * f64::from(self.mag[i])
    }

    /// Mean magnitude between `t0` and `t1` µs after position `at` (in relative samples).
    fn mean(&self, at: f64, t0: f64, t1: f64) -> f64 {
        let (a, b) = (at + t0 * self.spu, at + t1 * self.spu);
        self.integral(a, b) / (b - a)
    }

    /// Evaluates the preamble at `at`: `Some(contrast)` if it passes the thresholds.
    fn preamble(&self, at: f64, noise: f64) -> Option<(f64, f64)> {
        let pulses = PREAMBLE_PULSES.map(|t| self.mean(at, t, t + 0.5));
        let high = pulses.iter().sum::<f64>() / 4.0;
        // The floor check comes first, which discards almost all the noise.
        if high <= PULSE_OVER_NOISE * noise {
            return None;
        }
        let (mut gap_sum, mut gap_len) = (0.0, 0.0);
        for (t0, t1) in PREAMBLE_GAPS {
            gap_sum += self.mean(at, t0, t1) * (t1 - t0);
            gap_len += t1 - t0;
        }
        let gap = gap_sum / gap_len;
        let ok = pulses.iter().all(|p| *p > PULSE_OVER_GAP * gap) && high > MEAN_OVER_GAP * gap;
        ok.then_some((high - gap, high))
    }

    fn candidate(&self, at: f64, high: f64, noise: f64) -> ModeSCandidate {
        let mut bytes = [0u8; 14];
        let mut confidence = [0f32; MODE_S_LONG_BITS];
        for (i, conf) in confidence.iter_mut().enumerate() {
            let t = PREAMBLE_US + i as f64;
            let first = self.mean(at, t, t + 0.5);
            let second = self.mean(at, t + 0.5, t + 1.0);
            if first > second {
                bytes[i / 8] |= 0x80 >> (i % 8);
            }
            let sum = first + second;
            *conf = if sum > 0.0 {
                ((first - second).abs() / sum) as f32
            } else {
                0.0
            };
        }
        ModeSCandidate {
            start: (self.base as f64) + at,
            bytes,
            confidence,
            level: high as f32,
            noise: noise as f32,
        }
    }

    /// Processes a block of complex samples. `accept` receives the candidates and returns
    /// how many bits the message occupies if valid (56 or 112), `None` otherwise.
    pub fn process(
        &mut self,
        samples: &[Cf32],
        mut accept: impl FnMut(&ModeSCandidate) -> Option<usize>,
    ) {
        self.mag.extend(samples.iter().map(|s| s.norm()));
        if self.floor.is_empty() && self.base == 0 {
            // The floor starts from the mean of the first samples, not from zero: it waits
            // to have enough of them, so the result does not depend on the blocks.
            if self.mag.len() < NOISE_START_SAMPLES {
                return;
            }
            let head = &self.mag[..NOISE_START_SAMPLES];
            self.noise = head.iter().sum::<f32>() / head.len() as f32;
        }
        for &m in &self.mag[self.floor.len()..] {
            self.noise += self.noise_alpha * (m - self.noise);
            self.floor.push(self.noise);
        }
        self.prefix.truncate(1);
        let mut acc = 0.0;
        for m in &self.mag {
            acc += f64::from(*m);
            self.prefix.push(acc);
        }

        // Space needed after the start: preamble, long message and half a sample of phase,
        // plus one sample of margin.
        let need = ((PREAMBLE_US + MODE_S_LONG_BITS as f64) * self.spu + 2.0).ceil() as u64;
        let end = self.base + self.mag.len() as u64;
        while self.pos + need <= end {
            let rel = (self.pos - self.base) as usize;
            let at = rel as f64;
            let noise = f64::from(self.floor[rel]);
            let mut skip = 1u64;
            // Also try at half a sample: a pulse straddling two samples may fail the
            // thresholds in both of them.
            let found = at >= 1.0
                && (self.preamble(at, noise).is_some() || self.preamble(at + 0.5, noise).is_some());
            if found {
                self.stats.preambles += 1;
                let mut phases: Vec<(f64, f64, f64)> = PHASES
                    .iter()
                    .filter_map(|ph| {
                        self.preamble(at + ph, noise)
                            .map(|(score, high)| (at + ph, score, high))
                    })
                    .collect();
                phases.sort_by(|a, b| b.1.total_cmp(&a.1));
                for (p, _, high) in phases {
                    let cand = self.candidate(p, high, noise);
                    self.stats.candidates += 1;
                    if let Some(bits) = accept(&cand) {
                        self.stats.accepted += 1;
                        skip = ((PREAMBLE_US + bits as f64) * self.spu).floor() as u64;
                        break;
                    }
                }
            }
            self.pos += skip;
        }

        // Keeps one sample before the current position for the negative phases.
        let keep_from = self.pos.saturating_sub(1).max(self.base);
        let drop = (keep_from - self.base) as usize;
        self.mag.drain(..drop);
        self.floor.drain(..drop);
        self.base = keep_from;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::Cf32 as Complex32;

    /// Ideal PPM magnitude of a message, integrated per sample, with rotating carrier.
    fn modulate(bytes: &[u8], fs: f64, start_us: f64, amp: f32, out: &mut [Complex32]) {
        let bits = bytes.len() * 8;
        let mut chips = vec![false; 16 + 2 * bits];
        for t in PREAMBLE_PULSES {
            chips[(t * 2.0) as usize] = true;
        }
        for i in 0..bits {
            let one = bytes[i / 8] >> (7 - i % 8) & 1 == 1;
            chips[16 + 2 * i + usize::from(!one)] = true;
        }
        let dt = 1e6 / fs;
        for (n, s) in out.iter_mut().enumerate() {
            let (t0, t1) = (n as f64 * dt - start_us, (n + 1) as f64 * dt - start_us);
            let mut on = 0.0;
            let mut t = t0;
            while t < t1 {
                let chip = (t * 2.0).floor();
                let next = ((chip + 1.0) / 2.0).min(t1);
                if chip >= 0.0 && (chip as usize) < chips.len() && chips[chip as usize] {
                    on += next - t;
                }
                t = next;
            }
            let a = amp * (on / dt) as f32;
            let ph = n as f32 * 0.7;
            *s += Complex32::new(a * ph.cos(), a * ph.sin());
        }
    }

    const MSG: [u8; 14] = [
        0x8D, 0x40, 0x62, 0x1D, 0x58, 0xC3, 0x82, 0xD6, 0x90, 0xC8, 0xAC, 0x28, 0x63, 0xA7,
    ];

    fn run(fs: f64, start_us: f64, block: usize, noise: f32) -> Vec<ModeSCandidate> {
        let n = (fs * 2e-3) as usize;
        let mut x = vec![Complex32::default(); n];
        // Deterministic noise.
        let mut seed = 12345u32;
        for s in x.iter_mut() {
            let mut r = || {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
            };
            *s = Complex32::new(noise * r(), noise * r());
        }
        modulate(&MSG, fs, start_us, 0.5, &mut x);
        let mut d = ModeSDemod::new(fs).unwrap();
        let mut got = Vec::new();
        for chunk in x.chunks(block) {
            d.process(chunk, |c| {
                (c.bytes == MSG).then(|| {
                    got.push(c.clone());
                    112
                })
            });
        }
        got
    }

    #[test]
    fn finds_the_message_at_any_rate_and_phase() {
        for fs in [2.0e6, 2.4e6, 3.2e6] {
            for start in [1100.0, 1100.1, 1100.2, 1100.33, 1100.45] {
                let got = run(fs, start, 4096, 0.05);
                assert_eq!(got.len(), 1, "fs {fs} start {start}");
                let err_us = got[0].start / (fs / 1e6) - start;
                assert!(err_us.abs() < 0.3, "fs {fs} start {start}: {err_us}");
                assert!((0.25..0.6).contains(&got[0].level), "{}", got[0].level);
            }
        }
    }

    #[test]
    fn result_does_not_depend_on_the_block_size() {
        let a = run(2.4e6, 1123.4, 65536, 0.05);
        let b = run(2.4e6, 1123.4, 7, 0.05);
        assert_eq!(a, b);
    }

    #[test]
    fn noise_alone_gives_few_preambles() {
        let fs = 2.4e6;
        let n = (fs * 0.2) as usize;
        let mut seed = 99u32;
        let mut gauss = || {
            // Sum of 12 uniforms: Gaussian approximation.
            let mut acc = 0.0f32;
            for _ in 0..12 {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                acc += (seed >> 8) as f32 / (1u32 << 24) as f32;
            }
            acc - 6.0
        };
        let x: Vec<Complex32> = (0..n)
            .map(|_| Complex32::new(0.01 * gauss(), 0.01 * gauss()))
            .collect();
        let mut d = ModeSDemod::new(fs).unwrap();
        d.process(&x, |_| None);
        // Less than one false preamble per millisecond: the CRC does the rest.
        assert!(d.stats().preambles < 200, "{:?}", d.stats());
    }

    #[test]
    fn rejects_a_rate_below_two_megasamples() {
        assert!(ModeSDemod::new(1.024e6).is_err());
    }
}
