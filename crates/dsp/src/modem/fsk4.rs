//! Two- or four-level FSK reception with the symbol rate changing halfway through the
//! transmission, as in FLEX: from channel samples to symbols.

use heterodyne_core::Cf32;

use super::fsk::LevelTracker;

/// Proportional loop gain during search and once locked.
const GAIN_SEARCH: f32 = 0.3;
const GAIN_LOCKED: f32 = 0.05;
/// Fixed gain while the levels are held (inside a four-level frame): the zero crossings
/// between asymmetric levels fall a quarter symbol from the transition center, so the
/// loop has to average many of them.
const GAIN_HOLD: f32 = 0.02;
/// Integral gain, per transition: absorbs the error on the symbol rate.
const GAIN_RATE: f64 = GAIN_LOCKED as f64 * GAIN_LOCKED as f64 / 4.0;
/// Maximum offset allowed between the true and the nominal symbol rate.
const MAX_RATE_ERROR: f64 = 0.01;
/// Weight of one symbol in the center mean during search.
const DC_SEARCH: f32 = 1.0 / 4.0;
/// Jitter above which the center is followed quickly.
const JITTER_SEARCH: f32 = 0.15;
/// Symbols remembered for [`Fsk4Receiver::train`].
const HISTORY: usize = 64;
/// Weight of one transition in the moving average of the jitter.
const JITTER_COEF: f32 = 1.0 / 16.0;
/// Mean jitter of random transitions: no signal.
const JITTER_NOISE: f32 = 0.25;
/// Jitter below which, outside the held parts, the rate is corrected too: with noise
/// alone the integrator would hit the limits.
const JITTER_RATE: f32 = 0.1;

/// Moving average over an integer number of samples.
struct MovingAverage {
    buf: Vec<f32>,
    pos: usize,
    sum: f64,
    /// Samples since the last sum recomputation, to avoid accumulating errors.
    since_resum: usize,
}

impl MovingAverage {
    fn new(len: usize) -> Self {
        MovingAverage {
            buf: vec![0.0; len.max(1)],
            pos: 0,
            sum: 0.0,
            since_resum: 0,
        }
    }

    #[inline]
    fn push(&mut self, x: f32) -> f32 {
        self.sum += f64::from(x) - f64::from(self.buf[self.pos]);
        self.buf[self.pos] = x;
        self.pos = (self.pos + 1) % self.buf.len();
        self.since_resum += 1;
        if self.since_resum >= 1 << 16 {
            self.sum = self.buf.iter().map(|v| f64::from(*v)).sum();
            self.since_resum = 0;
        }
        (self.sum / self.buf.len() as f64) as f32
    }
}

/// An expected symbol rate, with its matched filter.
struct Rate {
    baud: f64,
    average: MovingAverage,
    /// Last filter output, in Hz.
    last: f32,
}

/// Variable-rate FSK receiver: frequency discriminator, a moving average one symbol long
/// per expected rate (all always running, so a switch has no transients), clock recovery
/// on the zero crossings and measured levels.
///
/// Symbols are normalized on the measured deviation: ±1 for the outer levels, ±1/3 for the
/// inner ones of a 4FSK. The levels are measured on the two-level parts (positive = high
/// frequency); inside a four-level part they must be held with
/// [`Fsk4Receiver::set_hold`], because the mean of the inner levels would shift them.
///
/// The rate is changed with [`Fsk4Receiver::set_baud`] right after the symbol that closes
/// the part at the old rate: the clock continues without losing alignment.
pub struct Fsk4Receiver {
    sample_rate: f64,
    prev_iq: Cf32,
    hz_per_rad: f32,
    rates: Vec<Rate>,
    current: usize,
    levels: LevelTracker,
    /// Signal center in Hz during search: fast mean of the symbols. Once locked the center
    /// is the one of the levels, which does not depend on the data sequence; during search
    /// the levels, starting from noise, arrive too slowly, and with a wrong center the zero
    /// crossings of an alternating preamble fall in asymmetric pairs: the clock can stop
    /// half a symbol off.
    dc: f32,
    hold: bool,
    /// Fraction of a symbol travelled at every sample, and its nominal value.
    step: f64,
    nominal_step: f64,
    /// Position in the symbol: 0 on the filter transition, 0.5 where sampling happens.
    phase: f64,
    /// Previous output of the filter in use, minus the center.
    prev: f32,
    primed: bool,
    sampled: bool,
    jitter: f32,
    /// Last symbols in Hz (not normalized), in a ring.
    history: [f32; HISTORY],
    history_pos: usize,
    /// Symbols produced so far.
    symbols: u64,
    /// Errors of the last zero crossings, with the number of the symbol that followed them,
    /// in a ring: they serve [`Fsk4Receiver::align`].
    crossings: [(u64, f64); HISTORY],
    crossing_pos: usize,
    /// See [`Fsk4Receiver::set_four_level_timing`]: the error of the last crossing, waiting
    /// for the symbol that follows it, and the last normalized symbol.
    four_level_timing: bool,
    pending: Option<(f64, f32)>,
    last_soft: f32,
}

impl Fsk4Receiver {
    /// `bauds` are the expected rates; the first is the initial one. At least 4 samples per
    /// symbol are needed at the highest rate.
    pub fn new(sample_rate: f64, bauds: &[f64]) -> Self {
        assert!(!bauds.is_empty(), "at least one rate is needed");
        for &baud in bauds {
            assert!(
                sample_rate / baud >= 4.0,
                "at least 4 samples per symbol are needed at {baud} baud"
            );
        }
        let rates = bauds
            .iter()
            .map(|&baud| Rate {
                baud,
                average: MovingAverage::new((sample_rate / baud).round() as usize),
                last: 0.0,
            })
            .collect();
        let step = bauds[0] / sample_rate;
        Fsk4Receiver {
            sample_rate,
            prev_iq: Cf32::new(1.0, 0.0),
            hz_per_rad: (sample_rate / std::f64::consts::TAU) as f32,
            rates,
            current: 0,
            levels: LevelTracker::default(),
            dc: 0.0,
            hold: false,
            step,
            nominal_step: step,
            phase: 0.0,
            prev: 0.0,
            primed: false,
            sampled: false,
            jitter: JITTER_NOISE,
            history: [0.0; HISTORY],
            history_pos: 0,
            symbols: 0,
            crossings: [(u64::MAX, 0.0); HISTORY],
            crossing_pos: 0,
            four_level_timing: false,
            pending: None,
            last_soft: 0.0,
        }
    }

    /// Accepts one channel sample; returns the symbol once its center has passed.
    #[inline]
    pub fn push(&mut self, x: Cf32) -> Option<f32> {
        let d = x * self.prev_iq.conj();
        self.prev_iq = x;
        self.push_hz(d.im.atan2(d.re) * self.hz_per_rad)
    }

    /// Like [`Fsk4Receiver::push`], but with the instantaneous frequency already measured:
    /// for the audio of a discriminator. The unit is free (the symbols come out normalized
    /// on the levels), but the offset and deviation returned are in the same unit.
    #[inline]
    pub fn push_hz(&mut self, hz: f32) -> Option<f32> {
        for rate in &mut self.rates {
            rate.last = rate.average.push(hz);
        }
        let center = self.center();
        let y = self.rates[self.current].last - center;

        let before = self.phase;
        let mut after = before + self.step;
        if self.primed && (self.prev < 0.0) != (y < 0.0) {
            let frac = f64::from(self.prev / (self.prev - y));
            let crossing = before + frac * self.step;
            let error = crossing - crossing.round();
            if self.four_level_timing {
                // Corrected at the next symbol, when it is known which levels it falls between.
                self.pending = Some((error, self.last_soft));
            } else {
                after -= self.correct(error);
            }
        }
        let out = if !self.sampled && after >= 0.5 {
            self.sampled = true;
            let span = after - before;
            let t = if span > 0.0 {
                ((0.5 - before) / span).clamp(0.0, 1.0) as f32
            } else {
                1.0
            };
            let symbol = self.prev + t * (y - self.prev);
            self.history[self.history_pos] = symbol + center;
            self.history_pos = (self.history_pos + 1) % HISTORY;
            self.symbols += 1;
            if !self.hold {
                self.levels.push(symbol + center);
                if self.searching() {
                    self.dc += symbol * DC_SEARCH;
                } else {
                    self.dc = self.levels.center();
                }
            }
            let soft = symbol / self.levels.half_span().max(1e-6);
            if let Some((error, from)) = self.pending.take() {
                // Between two symbol centers the moving average output is a straight line:
                // it crosses zero at `a / (a - b)` of the stretch, halfway only if opposite.
                let (a, b) = (level_value(from), level_value(soft));
                if (a > 0.0) != (b > 0.0) {
                    let expected = f64::from(a / (a - b)) - 0.5;
                    after -= self.correct(error - expected);
                }
            }
            self.last_soft = soft;
            Some(soft)
        } else {
            None
        };
        if after >= 1.0 {
            after -= 1.0;
            self.sampled = false;
        }
        self.phase = after;
        self.prev = y;
        self.primed = true;
        out
    }

    /// Switches to another of the expected rates. It must be called right after the last
    /// symbol at the old rate: the first new symbol starts where that one ends.
    pub fn set_baud(&mut self, baud: f64) {
        let Some(index) = self.rates.iter().position(|r| r.baud == baud) else {
            panic!("rate {baud} not expected");
        };
        if index == self.current {
            return;
        }
        let ratio = baud / self.rates[self.current].baud;
        // The sampling just done fell at the end of a symbol (peak of the moving average):
        // at the new rate the next peak is a new symbol further on, that is the phase
        // restarts from -0.5 plus the time already elapsed since the sampling.
        let elapsed = (self.phase - 0.5).max(0.0) * ratio;
        self.phase = -0.5 + elapsed;
        self.sampled = false;
        self.step *= ratio;
        self.nominal_step *= ratio;
        self.current = index;
        self.prev = self.rates[index].last - self.center();
    }

    /// Remeasures the levels on the last `count` symbols (at most 64), whose value the
    /// caller knows: bit `k` of `pattern` is the `k`-th symbol counting from the last, 1 for
    /// the high frequency. Needed when a sync arrives after noise only, which shifts the
    /// levels more than a few preamble symbols bring them back.
    pub fn train(&mut self, pattern: u64, count: usize) {
        let count = count.min(HISTORY);
        let (mut hi, mut lo) = ((0.0f64, 0u32), (0.0f64, 0u32));
        for k in 0..count {
            let value = f64::from(self.history[(self.history_pos + HISTORY - 1 - k) % HISTORY]);
            if pattern >> k & 1 == 1 {
                hi = (hi.0 + value, hi.1 + 1);
            } else {
                lo = (lo.0 + value, lo.1 + 1);
            }
        }
        // The rate restarts from the nominal value too: the one measured before the sync
        // could have come from noise.
        self.step = self.nominal_step;
        if hi.1 > 0 && lo.1 > 0 {
            let (hi, lo) = (
                (hi.0 / f64::from(hi.1)) as f32,
                (lo.0 / f64::from(lo.1)) as f32,
            );
            self.levels.set(hi, lo);
            self.dc = (hi + lo) / 2.0;
        }
    }

    /// Updates jitter, rate and history with the error of a zero crossing, in symbol
    /// fractions; returns the correction to subtract from the phase.
    fn correct(&mut self, error: f64) -> f64 {
        self.jitter += (error.abs() as f32 - self.jitter) * JITTER_COEF;
        self.crossings[self.crossing_pos] = (self.symbols, error);
        self.crossing_pos = (self.crossing_pos + 1) % HISTORY;
        let gain = if self.hold && self.four_level_timing {
            GAIN_LOCKED
        } else if self.hold {
            GAIN_HOLD
        } else {
            (self.jitter * (GAIN_SEARCH / JITTER_NOISE)).clamp(GAIN_LOCKED, GAIN_SEARCH)
        };
        let rate_gain = if self.hold {
            GAIN_RATE / 4.0
        } else if self.jitter < JITTER_RATE {
            GAIN_RATE
        } else {
            0.0
        };
        let limit = MAX_RATE_ERROR * self.nominal_step;
        self.step = (self.step - rate_gain * error * self.nominal_step)
            .clamp(self.nominal_step - limit, self.nominal_step + limit);
        f64::from(gain) * error
    }

    /// Measures the clock phase on all the zero crossings of any 4FSK: the crossing between
    /// two asymmetric levels (+3 and −1, for example) does not fall halfway between the
    /// symbols, and with this option its error is measured against the right point,
    /// decided by the two symbols. Needed when there is no two-level preamble (DMR).
    pub fn set_four_level_timing(&mut self, on: bool) {
        self.four_level_timing = on;
        self.pending = None;
    }

    /// Corrects the clock phase at once with the mean of the zero-crossing errors among the
    /// last `count` symbols (at most 64). It must be used right after a stretch of outer
    /// levels only (a 4FSK sync): there the crossings fall exactly between two symbols,
    /// while between asymmetric levels they fall up to a quarter symbol further on, and the
    /// clock loop can only average them slowly. Returns the correction, in symbol
    /// fractions, if there were at least four crossings.
    pub fn align(&mut self, count: usize) -> Option<f64> {
        let count = count.min(HISTORY) as u64;
        // A crossing carries the number of the symbol that follows it: those between the
        // first and last symbol of the stretch have numbers from `symbols - count + 1` up.
        let first = self.symbols.saturating_sub(count) + 1;
        let (sum, n) = self
            .crossings
            .iter()
            .filter(|(k, _)| *k != u64::MAX && *k >= first && *k <= self.symbols)
            .fold((0.0, 0u32), |(s, n), (_, e)| (s + e, n + 1));
        if n < 4 {
            return None;
        }
        let error = sum / f64::from(n);
        self.phase -= error;
        Some(error)
    }

    /// Restarts with the clock in search (fast loop, nominal rate), keeping the levels: for
    /// a signal that reappears after a pause, when the previous clock phase no longer
    /// holds.
    pub fn restart(&mut self) {
        self.jitter = JITTER_NOISE;
        self.step = self.nominal_step;
    }

    /// Holds the levels still (inside a four-level part) and slows the clock down, or lets
    /// them follow the signal again.
    pub fn set_hold(&mut self, hold: bool) {
        self.hold = hold;
    }

    /// Value of the last symbol before normalization, in the unit of the input (Hz for
    /// IQ): for those who measure the levels themselves, on a known stretch.
    pub fn last_symbol_hz(&self) -> f32 {
        self.history[(self.history_pos + HISTORY - 1) % HISTORY]
    }

    /// Symbol rate in use.
    pub fn baud(&self) -> f64 {
        self.rates[self.current].baud
    }

    /// Measured symbol rate.
    pub fn measured_baud(&self) -> f64 {
        self.step * self.sample_rate
    }

    /// Measured tuning error, in Hz.
    pub fn offset_hz(&self) -> f64 {
        f64::from(self.center())
    }

    fn searching(&self) -> bool {
        !self.hold && self.jitter > JITTER_SEARCH
    }

    /// Center in use: the fast one during search, the one of the levels afterwards.
    fn center(&self) -> f32 {
        if self.searching() {
            self.dc
        } else {
            self.levels.center()
        }
    }

    /// Measured deviation of the outer levels, in Hz.
    pub fn deviation_hz(&self) -> f64 {
        f64::from(self.levels.half_span())
    }

    /// Mean offset of the transitions, in symbol fractions.
    pub fn jitter(&self) -> f32 {
        self.jitter
    }
}

/// Nominal value (±1 or ±1/3) of the level nearest to a normalized symbol.
#[inline]
fn level_value(soft: f32) -> f32 {
    [-1.0, -1.0 / 3.0, 1.0 / 3.0, 1.0][usize::from(four_level(soft))]
}

/// Level (from 0, the lowest, to 3) nearest to a symbol normalized to four levels.
#[inline]
pub fn four_level(soft: f32) -> u8 {
    const THRESHOLD: f32 = 2.0 / 3.0;
    if soft >= 0.0 {
        if soft > THRESHOLD { 3 } else { 2 }
    } else if soft < -THRESHOLD {
        0
    } else {
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    struct Noise(u64);

    impl Noise {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0
        }

        fn uniform(&mut self) -> f64 {
            ((self.next() >> 11) as f64 + 1.0) / (1u64 << 53) as f64
        }

        fn gaussian(&mut self) -> f64 {
            (-2.0 * self.uniform().ln()).sqrt() * (TAU * self.uniform()).cos()
        }
    }

    /// A sequence of stretches: (rate, levels from -3 to 3).
    struct Tx {
        fs: f64,
        deviation: f64,
        offset: f64,
        clock: f64,
        snr_db: Option<f64>,
    }

    /// Continuous-phase FSK with the phase integrated exactly on the symbol edges.
    fn modulate(tx: &Tx, parts: &[(f64, Vec<i8>)], lead: usize) -> Vec<Cf32> {
        let mut edges = Vec::new();
        let mut t = lead as f64 / tx.fs;
        for (baud, levels) in parts {
            for &l in levels {
                t += 1.0 / (baud * tx.clock);
                edges.push((t, f64::from(l) / 3.0 * tx.deviation));
            }
        }
        // Tail: the symbol is sampled at the end of the symbol, a few samples after are needed.
        let total = ((t * tx.fs) as usize) + lead + 8;
        let mut noise = Noise(7);
        let sigma = tx
            .snr_db
            .map_or(0.0, |snr| 10f64.powf(-snr / 20.0) / 2f64.sqrt());
        let mut phase = 0.0f64;
        let mut k = 0;
        (0..total)
            .map(|n| {
                let (t0, t1) = (n as f64 / tx.fs, (n + 1) as f64 / tx.fs);
                // Integral of the frequency over the sample.
                let mut cycles = tx.offset / tx.fs;
                let mut a = t0;
                let start = lead as f64 / tx.fs;
                if t1 > start {
                    a = a.max(start);
                    while a < t1 && k < edges.len() {
                        let (end, f) = edges[k];
                        let b = end.min(t1);
                        cycles += f * (b - a);
                        if end <= t1 {
                            k += 1;
                        }
                        a = b;
                    }
                }
                phase = (phase + TAU * cycles) % TAU;
                let s = Cf32::from_polar(1.0, phase as f32);
                s + Cf32::new(
                    (sigma * noise.gaussian()) as f32,
                    (sigma * noise.gaussian()) as f32,
                )
            })
            .collect()
    }

    fn random_levels(n: usize, seed: u64, four: bool) -> Vec<i8> {
        let mut noise = Noise(seed);
        (0..n)
            .map(|_| {
                let r = noise.next() >> 20;
                if four {
                    [-3, -1, 1, 3][(r & 3) as usize]
                } else if r & 1 == 1 {
                    3
                } else {
                    -3
                }
            })
            .collect()
    }

    fn alternating(n: usize) -> Vec<i8> {
        (0..n).map(|i| if i % 2 == 0 { 3 } else { -3 }).collect()
    }

    /// Receives as a FLEX decoder would: preamble and header at 1600 baud and two levels,
    /// then the data at `baud` and `four` levels; returns the errors on the data.
    fn run(tx: &Tx, baud: f64, four: bool, lead: usize) -> usize {
        let header = [alternating(64), random_levels(80, 3, false)].concat();
        let data = random_levels(2000, 11, four);
        let parts = vec![(1600.0, header.clone()), (baud, data.clone())];
        let iq = modulate(tx, &parts, lead);
        let mut rx = Fsk4Receiver::new(tx.fs, &[1600.0, 3200.0]);
        // The real decoder recognises the end of the header from the sync; here the last
        // header sequence is searched in the received symbols.
        let tail: Vec<bool> = header[header.len() - 32..].iter().map(|l| *l > 0).collect();
        let mut seen: Vec<bool> = Vec::new();
        let mut got: Vec<u8> = Vec::new();
        let mut in_data = false;
        for x in iq {
            let Some(soft) = rx.push(x) else { continue };
            if in_data {
                got.push(four_level(soft));
                continue;
            }
            seen.push(soft > 0.0);
            if seen.len() >= 32 && seen[seen.len() - 32..] == tail[..] {
                in_data = true;
                rx.set_hold(true);
                rx.set_baud(baud);
            }
        }
        assert!(in_data, "header not found");
        let want: Vec<u8> = data
            .iter()
            .map(|l| match l {
                -3 => 0,
                -1 => 1,
                1 => 2,
                _ => 3,
            })
            .map(|s| if four { s } else { s & 2 | (s >> 1) })
            .collect();
        let got: Vec<u8> = got
            .iter()
            .map(|s| {
                if four {
                    *s
                } else if *s >= 2 {
                    3
                } else {
                    0
                }
            })
            .collect();
        let bad: Vec<usize> = (0..want.len())
            .filter(|&i| got.get(i) != Some(&want[i]))
            .collect();
        assert!(bad.len() < 20, "errors at symbols {bad:?}");
        bad.len()
    }

    fn clean(fs: f64) -> Tx {
        Tx {
            fs,
            deviation: 4800.0,
            offset: 0.0,
            clock: 1.0,
            snr_db: None,
        }
    }

    #[test]
    fn switches_speed_and_levels_without_losing_a_symbol() {
        for lead in [0, 7, 13, 29] {
            assert_eq!(
                run(&clean(62_500.0), 1600.0, true, lead),
                0,
                "1600/4 {lead}"
            );
            assert_eq!(
                run(&clean(62_500.0), 3200.0, false, lead),
                0,
                "3200/2 {lead}"
            );
            assert_eq!(
                run(&clean(62_500.0), 3200.0, true, lead),
                0,
                "3200/4 {lead}"
            );
        }
        // Non-integer and few samples per symbol: 52.17 kS/s as from 2.4 MS/s.
        assert_eq!(run(&clean(52_173.9), 3200.0, true, 5), 0);
    }

    #[test]
    fn tolerates_tuning_error_deviation_error_clock_error_and_noise() {
        let tx = Tx {
            fs: 62_500.0,
            deviation: 4300.0,
            offset: 1500.0,
            clock: 1.0 + 300e-6,
            snr_db: Some(25.0),
        };
        assert_eq!(run(&tx, 3200.0, true, 11), 0);
        assert_eq!(run(&tx, 1600.0, true, 3), 0);
        let tx = Tx {
            clock: 1.0 - 300e-6,
            ..tx
        };
        assert_eq!(run(&tx, 3200.0, true, 17), 0);
    }

    #[test]
    fn measures_offset_and_deviation_on_the_two_level_part() {
        let tx = Tx {
            offset: -900.0,
            deviation: 4500.0,
            ..clean(62_500.0)
        };
        let iq = modulate(&tx, &[(1600.0, alternating(400))], 0);
        let mut rx = Fsk4Receiver::new(tx.fs, &[1600.0, 3200.0]);
        for x in iq {
            rx.push(x);
        }
        assert!((rx.offset_hz() + 900.0).abs() < 50.0, "{}", rx.offset_hz());
        assert!(
            (rx.deviation_hz() - 4500.0).abs() < 150.0,
            "{}",
            rx.deviation_hz()
        );
        assert!((rx.measured_baud() - 1600.0).abs() < 2.0);
        assert!(rx.jitter() < 0.05);
    }

    /// 4FSK at 4800 baud without preamble, like DMR; returns the errors on the last 2000
    /// symbols and the final jitter. The symbols are decided on the value in Hz with the
    /// real thresholds: here the clock is tested, not the level measurement (which in DMR
    /// is done on the syncs).
    fn dmr_like(four_level_timing: bool) -> (usize, f32) {
        let tx = Tx {
            fs: 48_000.0,
            deviation: 1944.0,
            offset: 300.0,
            clock: 1.0 + 200e-6,
            snr_db: Some(25.0),
        };
        let data = random_levels(2600, 5, true);
        let iq = modulate(&tx, &[(4800.0, data.clone())], 7);
        let mut rx = Fsk4Receiver::new(tx.fs, &[4800.0]);
        rx.set_four_level_timing(four_level_timing);
        let mut got = Vec::new();
        for x in &iq {
            if rx.push(*x).is_some() {
                let v = (rx.last_symbol_hz() - 300.0) / 1944.0;
                got.push(four_level(v));
            }
        }
        let want: Vec<u8> = data
            .iter()
            .map(|l| match l {
                -3 => 0,
                -1 => 1,
                1 => 2,
                _ => 3,
            })
            .collect();
        // The first symbol produced may fall before the signal: the alignment that errs
        // least is taken.
        let errors = (0..3)
            .map(|shift| {
                (600..2590)
                    .filter(|&i| got.get(i + shift) != Some(&want[i]))
                    .count()
            })
            .min()
            .unwrap();
        (errors, rx.jitter())
    }

    #[test]
    fn four_level_timing_locks_on_four_level_data_without_a_preamble() {
        let (errors, jitter) = dmr_like(true);
        assert_eq!(errors, 0);
        // The crossings between asymmetric levels no longer shift the measurement.
        let (_, plain) = dmr_like(false);
        assert!(jitter < 0.06 && plain > 2.0 * jitter, "{jitter} {plain}");
    }

    #[test]
    fn align_corrects_the_clock_phase_on_outer_levels() {
        let tx = clean(48_000.0);
        // After lock the signal jumps forward by 0.4 symbols (a short symbol); with the
        // slow loop the phase stays wrong, and `align` corrects it in one go on the 24
        // outer symbols that follow.
        let parts = vec![
            (4800.0, alternating(60)),
            (12_000.0, vec![3]),
            (4800.0, random_levels(40, 9, false)),
        ];
        let iq = modulate(&tx, &parts, 4);
        let mut rx = Fsk4Receiver::new(tx.fs, &[4800.0, 12_000.0]);
        let mut seen = 0;
        let mut correction = None;
        let mut after = Vec::new();
        for x in &iq {
            if rx.push(*x).is_some() {
                seen += 1;
                if seen == 60 {
                    rx.set_hold(true);
                }
                if seen == 61 + 24 {
                    correction = rx.align(24);
                }
                if seen > 61 + 24 && seen <= 61 + 36 {
                    after.push(rx.last_symbol_hz());
                }
            }
        }
        let correction = correction.expect("enough crossings");
        assert!((correction.abs() - 0.4).abs() < 0.1, "{correction}");
        // After the correction the symbols are sampled at the center, on the full levels.
        assert!(after.iter().all(|v| v.abs() > 4000.0), "{after:?}");
    }

    #[test]
    fn four_level_thresholds() {
        assert_eq!(four_level(1.0), 3);
        assert_eq!(four_level(0.34), 2);
        assert_eq!(four_level(-0.3), 1);
        assert_eq!(four_level(-0.9), 0);
    }
}
