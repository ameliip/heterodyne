//! Symbol clock recovery from a two-level waveform.

/// Proportional loop gain once locked and during the search.
const GAIN_LOCKED: f32 = 0.05;
const GAIN_SEARCH: f32 = 0.3;
/// Integral gain, per transition: absorbs the error on the symbol rate.
const GAIN_RATE: f64 = GAIN_LOCKED as f64 * GAIN_LOCKED as f64 / 4.0;
/// Maximum offset allowed between the true and the nominal symbol rate.
const MAX_RATE_ERROR: f64 = 0.01;
/// Weight of one transition in the moving average of the jitter.
const JITTER_COEF: f32 = 1.0 / 16.0;
/// Mean jitter of random transitions (uniform error over half a symbol): no signal.
const JITTER_NOISE: f32 = 0.25;

/// Phase-locked loop on the zero crossings.
///
/// The input is a waveform centered on zero in which each symbol is more or less a
/// constant, already filtered over one symbol duration. The loop aligns its phase to the
/// transitions and returns the value halfway between one transition and the next, where
/// the eye is most open. It also follows an error on the symbol rate, up to 1%.
///
/// The gain adapts by itself: high while transitions arrive sparsely (search, few symbols
/// to lock), low when they are regular (little phase noise).
pub struct ClockRecovery {
    nominal_step: f64,
    /// Fraction of a symbol travelled at every sample.
    step: f64,
    /// Position in the symbol: 0 on the transition, 0.5 at the center.
    phase: f64,
    prev: f32,
    primed: bool,
    /// The current symbol has already been delivered.
    sampled: bool,
    jitter: f32,
}

impl ClockRecovery {
    /// `samples_per_symbol` may not be integer; at least 4 samples per symbol are needed.
    pub fn new(samples_per_symbol: f64) -> Self {
        assert!(
            samples_per_symbol >= 4.0,
            "at least 4 samples per symbol are needed, not {samples_per_symbol}"
        );
        ClockRecovery {
            nominal_step: 1.0 / samples_per_symbol,
            step: 1.0 / samples_per_symbol,
            phase: 0.0,
            prev: 0.0,
            primed: false,
            sampled: false,
            jitter: JITTER_NOISE,
        }
    }

    /// Accepts a sample; returns the symbol value once its center has passed.
    #[inline]
    pub fn push(&mut self, x: f32) -> Option<f32> {
        let before = self.phase;
        let mut after = before + self.step;
        if self.primed && (self.prev < 0.0) != (x < 0.0) {
            // Zero-crossing instant, interpolated between the two samples.
            let frac = f64::from(self.prev / (self.prev - x));
            let crossing = before + frac * self.step;
            let error = crossing - crossing.round();
            self.jitter += (error.abs() as f32 - self.jitter) * JITTER_COEF;
            let gain = (self.jitter * (GAIN_SEARCH / JITTER_NOISE)).clamp(GAIN_LOCKED, GAIN_SEARCH);
            after -= f64::from(gain) * error;
            let limit = MAX_RATE_ERROR * self.nominal_step;
            self.step = (self.step - GAIN_RATE * error * self.nominal_step)
                .clamp(self.nominal_step - limit, self.nominal_step + limit);
        }
        let out = if !self.sampled && after >= 0.5 {
            self.sampled = true;
            let span = after - before;
            let t = if span > 0.0 {
                ((0.5 - before) / span).clamp(0.0, 1.0) as f32
            } else {
                1.0
            };
            Some(self.prev + t * (x - self.prev))
        } else {
            None
        };
        if after >= 1.0 {
            after -= 1.0;
            self.sampled = false;
        }
        self.phase = after;
        self.prev = x;
        self.primed = true;
        out
    }

    /// Samples per symbol measured on the signal.
    pub fn samples_per_symbol(&self) -> f64 {
        1.0 / self.step
    }

    /// Mean offset of the transitions from the expected position, in symbol fractions:
    /// close to zero with a clean signal, around 0.25 with no signal.
    pub fn jitter(&self) -> f32 {
        self.jitter
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two-level wave with linear edges one symbol long, as out of a moving average.
    fn waveform(bits: &[bool], sps: f64, delay: f64) -> Vec<f32> {
        let level = |i: isize| -> f32 {
            let i = i.clamp(0, bits.len() as isize - 1) as usize;
            if bits[i] { 1.0 } else { -1.0 }
        };
        let total = (bits.len() as f64 * sps) as usize;
        (0..total)
            .map(|n| {
                // Position in symbols; symbol k is "full" at k + 1.
                let t = (n as f64 - delay) / sps;
                let k = t.floor();
                let f = (t - k) as f32;
                level(k as isize - 1) * (1.0 - f) + level(k as isize) * f
            })
            .collect()
    }

    fn pattern(n: usize) -> Vec<bool> {
        let mut state = 0xACE1u32;
        (0..n)
            .map(|i| {
                // Alternating preamble, then a pseudo-random sequence.
                if i < 48 {
                    return i % 2 == 0;
                }
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                state & 1 == 1
            })
            .collect()
    }

    /// Finds the expected bits inside the received ones and counts errors after lock. The
    /// last bits are left out: the loop delay can cut them off the tail.
    fn errors_after(bits: &[bool], got: &[bool], skip: usize) -> usize {
        let want = &bits[skip..bits.len() - 4];
        (0..=got.len() - want.len())
            .map(|shift| {
                want.iter()
                    .zip(&got[shift..])
                    .filter(|(a, b)| a != b)
                    .count()
            })
            .min()
            .unwrap()
    }

    #[test]
    fn recovers_bits_at_non_integer_rates_and_any_phase() {
        let bits = pattern(600);
        for (sps, delay) in [(17.09, 0.0), (8.5, 3.3), (40.06, 21.0), (4.2, 1.9)] {
            let mut clock = ClockRecovery::new(sps);
            let got: Vec<bool> = waveform(&bits, sps, delay)
                .into_iter()
                .filter_map(|x| clock.push(x))
                .map(|s| s > 0.0)
                .collect();
            assert!(got.len().abs_diff(bits.len()) <= 2, "{sps}: {}", got.len());
            assert_eq!(errors_after(&bits, &got, 16), 0, "sps {sps}, delay {delay}");
            assert!(
                clock.jitter() < 0.02,
                "sps {sps}: jitter {}",
                clock.jitter()
            );
        }
    }

    #[test]
    fn samples_the_middle_of_the_eye() {
        let bits = pattern(400);
        let mut clock = ClockRecovery::new(10.0);
        let soft: Vec<f32> = waveform(&bits, 10.0, 4.0)
            .into_iter()
            .filter_map(|x| clock.push(x))
            .collect();
        for s in &soft[32..soft.len() - 2] {
            assert!((s.abs() - 1.0).abs() < 0.05, "{s}");
        }
    }

    #[test]
    fn follows_a_symbol_rate_error() {
        let bits = pattern(4000);
        // The transmitter runs 0.5% faster than nominal.
        let mut clock = ClockRecovery::new(12.0);
        let got: Vec<bool> = waveform(&bits, 12.0 / 1.005, 0.0)
            .into_iter()
            .filter_map(|x| clock.push(x))
            .map(|s| s > 0.0)
            .collect();
        assert_eq!(errors_after(&bits, &got, 16), 0);
        let measured = clock.samples_per_symbol();
        assert!((measured - 12.0 / 1.005).abs() < 0.005, "{measured}");
    }

    #[test]
    fn output_does_not_depend_on_how_long_a_level_lasts() {
        // 200 identical symbols in a row: no transition, the clock keeps the nominal pace.
        let mut bits = pattern(300);
        bits.extend(std::iter::repeat_n(true, 200));
        bits.extend(pattern(300).into_iter().skip(48));
        let mut clock = ClockRecovery::new(9.3);
        let got: Vec<bool> = waveform(&bits, 9.3, 2.0)
            .into_iter()
            .filter_map(|x| clock.push(x))
            .map(|s| s > 0.0)
            .collect();
        assert_eq!(errors_after(&bits, &got, 16), 0);
    }
}
