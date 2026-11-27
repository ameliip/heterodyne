//! Two-level FSK reception: from channel samples to symbols.

use heterodyne_core::Cf32;

use super::clock::ClockRecovery;
use crate::fir::Fir;

/// Weight of one symbol in the moving average of the spread.
const STATS_COEF: f32 = 1.0 / 32.0;
/// Spread below which the receiver counts as locked, and above which as unlocked: in
/// between it stays as it was.
const SPREAD_LOCK: f32 = 0.30;
const SPREAD_UNLOCK: f32 = 0.42;
/// Clock jitter beyond which there can be no lock.
const JITTER_LOCK: f32 = 0.12;

/// Frequency discriminator followed by a moving average one symbol long.
///
/// The output is the instantaneous frequency in Hz relative to the channel center, averaged
/// over the symbol: for FSK with steep edges it is the matched filter, and at the center of
/// each symbol it equals the transmitted frequency.
pub struct FskDemod {
    prev: Cf32,
    hz_per_rad: f32,
    average: Fir<f32>,
}

impl FskDemod {
    pub fn new(sample_rate: f64, baud: f64) -> Self {
        let len = ((sample_rate / baud).round() as usize).max(1);
        FskDemod {
            prev: Cf32::new(1.0, 0.0),
            hz_per_rad: (sample_rate / std::f64::consts::TAU) as f32,
            average: Fir::new(&vec![1.0 / len as f32; len]),
        }
    }

    #[inline]
    pub fn process(&mut self, x: Cf32) -> f32 {
        let d = x * self.prev.conj();
        self.prev = x;
        self.average.push(d.im.atan2(d.re) * self.hz_per_rad)
    }
}

/// Follows the two levels of a binary waveform, one value per symbol: from here the center
/// (the decision threshold, which for FSK is the tuning error) and the half-span (the
/// deviation).
///
/// Every value updates the mean of the level on whose side it falls. They are means, not
/// peaks, so noise does not move them. A level that receives no values for a few symbols
/// is pulled toward the center: thus, if the tuning is so wrong that both levels fall on
/// the same side, the threshold reaches them and separates them; in a run of identical
/// symbols the shift stays small.
#[derive(Default)]
pub struct LevelTracker {
    hi: f32,
    lo: f32,
    /// Consecutive symbols fallen on the other side, for each level.
    idle_hi: u32,
    idle_lo: u32,
}

impl LevelTracker {
    /// Weight of one symbol in the mean of its own level.
    const COEF: f32 = 1.0 / 16.0;
    /// Symbols without updates after which a level starts to give way.
    const IDLE_SYMBOLS: u32 = 8;
    /// Fraction of the distance from the center given up at every symbol.
    const LEAK: f32 = 1.0 / 32.0;

    #[inline]
    pub fn push(&mut self, x: f32) {
        let center = self.center();
        if x >= center {
            self.hi += (x - self.hi) * Self::COEF;
            self.idle_hi = 0;
            self.idle_lo += 1;
            if self.idle_lo > Self::IDLE_SYMBOLS {
                self.lo += (center - self.lo) * Self::LEAK;
            }
        } else {
            self.lo += (x - self.lo) * Self::COEF;
            self.idle_lo = 0;
            self.idle_hi += 1;
            if self.idle_hi > Self::IDLE_SYMBOLS {
                self.hi += (center - self.hi) * Self::LEAK;
            }
        }
    }

    pub fn center(&self) -> f32 {
        (self.hi + self.lo) / 2.0
    }

    /// Sets the two levels, for example measured on a known sequence.
    pub fn set(&mut self, hi: f32, lo: f32) {
        self.hi = hi;
        self.lo = lo;
        self.idle_hi = 0;
        self.idle_lo = 0;
    }

    pub fn half_span(&self) -> f32 {
        (self.hi - self.lo) / 2.0
    }
}

/// Complete FSK receiver: channel samples in, one value per symbol out.
///
/// Symbols are positive for the high frequency and negative for the low one, normalized to
/// ±1 on the measured deviation: neither the deviation nor the tuning error must be
/// given, as long as the signal stays inside the channel filter. Which frequency counts
/// as "1" is decided by the protocol.
pub struct FskReceiver {
    sample_rate: f64,
    nominal_baud: f64,
    demod: FskDemod,
    levels: LevelTracker,
    clock: ClockRecovery,
    /// Mean of | |symbol| - 1 |: how far the symbols stray from the two levels.
    spread: f32,
    locked: bool,
}

impl FskReceiver {
    /// `sample_rate` is that of the channel samples: at least 4 samples per symbol.
    pub fn new(sample_rate: f64, baud: f64) -> Self {
        let sps = sample_rate / baud;
        FskReceiver {
            sample_rate,
            nominal_baud: baud,
            demod: FskDemod::new(sample_rate, baud),
            levels: LevelTracker::default(),
            clock: ClockRecovery::new(sps),
            spread: 1.0,
            locked: false,
        }
    }

    /// Processes a block of channel samples and queues the symbols to `out`.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<f32>) {
        for x in input {
            let hz = self.demod.process(*x);
            let center = self.levels.center();
            let Some(symbol) = self.clock.push(hz - center) else {
                continue;
            };
            self.levels.push(symbol + center);
            let soft = symbol / self.levels.half_span().max(1e-6);
            self.spread += ((soft.abs() - 1.0).abs() - self.spread) * STATS_COEF;
            if self.spread < SPREAD_LOCK && self.clock.jitter() < JITTER_LOCK {
                self.locked = true;
            } else if self.spread > SPREAD_UNLOCK {
                self.locked = false;
            }
            out.push(soft);
        }
    }

    /// Tuning error: center of the signal relative to the channel center, in Hz.
    pub fn offset_hz(&self) -> f64 {
        f64::from(self.levels.center())
    }

    /// Measured deviation, in Hz.
    pub fn deviation_hz(&self) -> f64 {
        f64::from(self.levels.half_span())
    }

    /// Symbol rate given at creation.
    pub fn nominal_baud(&self) -> f64 {
        self.nominal_baud
    }

    /// Measured symbol rate.
    pub fn baud(&self) -> f64 {
        self.sample_rate / self.clock.samples_per_symbol()
    }

    /// Spread of the symbols around the two levels: close to zero with a clean signal,
    /// around 0.6 with noise only.
    pub fn spread(&self) -> f32 {
        self.spread
    }

    /// Mean offset of the transitions, in symbol fractions (see [`ClockRecovery::jitter`]).
    pub fn jitter(&self) -> f32 {
        self.clock.jitter()
    }

    /// True while the symbols fall on two clean levels at a regular pace. It is a hint, not
    /// a guarantee: what decides whether there is a valid transmission is the sync and the
    /// protocol control codes.
    pub fn locked(&self) -> bool {
        self.locked
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    struct Noise(u64);

    impl Noise {
        fn uniform(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            ((self.0 >> 11) as f64 + 1.0) / (1u64 << 53) as f64
        }

        fn gaussian(&mut self) -> (f64, f64) {
            let r = (-2.0 * self.uniform().ln()).sqrt();
            let (sin, cos) = (TAU * self.uniform()).sin_cos();
            (r * cos, r * sin)
        }
    }

    fn pattern(n: usize, preamble: usize) -> Vec<bool> {
        let mut noise = Noise(0x9E37_79B9_7F4A_7C15);
        (0..n)
            .map(|i| {
                if i < preamble {
                    i % 2 == 0
                } else {
                    noise.uniform() < 0.5
                }
            })
            .collect()
    }

    struct Tx {
        fs: f64,
        baud: f64,
        deviation: f64,
        offset: f64,
        /// Signal-to-noise ratio over the whole sampled band, in dB. Missing: no noise.
        snr_db: Option<f64>,
        /// Samples of noise only before and after the transmission.
        guard: usize,
    }

    /// Continuous-phase FSK, amplitude 0.1.
    fn modulate(tx: &Tx, bits: &[bool]) -> Vec<Cf32> {
        let mut noise = Noise(42);
        let amp = 0.1;
        let sigma = tx
            .snr_db
            .map_or(0.0, |snr| amp * 10f64.powf(-snr / 20.0) / 2f64.sqrt());
        let burst = (bits.len() as f64 * tx.fs / tx.baud) as usize;
        let mut phase = 0.0f64;
        (0..burst + 2 * tx.guard)
            .map(|n| {
                let (ni, nq) = noise.gaussian();
                let mut s = Cf32::new((sigma * ni) as f32, (sigma * nq) as f32);
                if n >= tx.guard && n < tx.guard + burst {
                    let bit = bits[((n - tx.guard) as f64 * tx.baud / tx.fs) as usize];
                    let f = tx.offset + if bit { tx.deviation } else { -tx.deviation };
                    phase = (phase + TAU * f / tx.fs) % TAU;
                    s += Cf32::from_polar(amp as f32, phase as f32);
                }
                s
            })
            .collect()
    }

    fn receive(rx: &mut FskReceiver, iq: &[Cf32], chunk: usize) -> Vec<f32> {
        let mut soft = Vec::new();
        for block in iq.chunks(chunk) {
            rx.process(block, &mut soft);
        }
        soft
    }

    /// Bit errors from `skip` on, at the best alignment.
    fn errors_after(bits: &[bool], soft: &[f32], skip: usize) -> usize {
        let want = &bits[skip..bits.len() - 4];
        (0..=soft.len() - want.len())
            .map(|shift| {
                want.iter()
                    .zip(&soft[shift..])
                    .filter(|(b, s)| **b != (**s > 0.0))
                    .count()
            })
            .min()
            .unwrap()
    }

    #[test]
    fn clean_signal_gives_exact_bits_and_measurements() {
        let tx = Tx {
            fs: 20_513.0,
            baud: 1200.0,
            deviation: 4500.0,
            offset: 0.0,
            snr_db: None,
            guard: 0,
        };
        let bits = pattern(1500, 64);
        let mut rx = FskReceiver::new(tx.fs, tx.baud);
        let soft = receive(&mut rx, &modulate(&tx, &bits), 4096);
        assert_eq!(errors_after(&bits, &soft, 8), 0);
        assert!(rx.locked());
        assert!(rx.offset_hz().abs() < 100.0, "{}", rx.offset_hz());
        assert!(
            (rx.deviation_hz() - 4500.0).abs() < 120.0,
            "{}",
            rx.deviation_hz()
        );
        assert!((rx.baud() - 1200.0).abs() < 0.5, "{}", rx.baud());
        assert!(rx.spread() < 0.03, "{}", rx.spread());
        for s in &soft[100..soft.len() - 2] {
            assert!((s.abs() - 1.0).abs() < 0.1, "{s}");
        }
    }

    #[test]
    fn tolerates_tuning_error_noise_and_a_start_from_noise() {
        // Wrong tuning by 3 kHz, 512/1200/2400 baud, noise before the transmission.
        for (baud, deviation, offset) in [
            (512.0, 4500.0, 3000.0),
            (1200.0, 4500.0, -3000.0),
            (2400.0, 4500.0, 2000.0),
            (1200.0, 2400.0, 1500.0),
        ] {
            let tx = Tx {
                fs: 20_513.0,
                baud,
                deviation,
                offset,
                snr_db: Some(15.0),
                guard: 8000,
            };
            let bits = pattern(1200, 576);
            let mut rx = FskReceiver::new(tx.fs, tx.baud);
            let soft = receive(&mut rx, &modulate(&tx, &bits), 1000);
            let errors = errors_after(&bits, &soft, 128);
            assert_eq!(errors, 0, "{baud} baud, deviation {deviation}");
        }
    }

    #[test]
    fn measures_the_tuning_error_and_reports_lock_only_on_a_signal() {
        let tx = Tx {
            fs: 20_513.0,
            baud: 1200.0,
            deviation: 4500.0,
            offset: 2500.0,
            snr_db: Some(20.0),
            guard: 30_000,
        };
        let bits = pattern(1200, 576);
        let iq = modulate(&tx, &bits);
        let burst_end = iq.len() - tx.guard;
        let mut rx = FskReceiver::new(tx.fs, tx.baud);
        let mut soft = Vec::new();
        // Noise only: never locked.
        for block in iq[..tx.guard].chunks(500) {
            rx.process(block, &mut soft);
            assert!(!rx.locked(), "lock on noise");
        }
        rx.process(&iq[tx.guard..burst_end], &mut soft);
        assert!(rx.locked());
        assert!(
            (rx.offset_hz() - 2500.0).abs() < 250.0,
            "{}",
            rx.offset_hz()
        );
        assert!(
            (rx.deviation_hz() - 4500.0).abs() < 250.0,
            "{}",
            rx.deviation_hz()
        );
        // Once the transmission is over, lock drops within a few tens of symbols.
        rx.process(&iq[burst_end..burst_end + 3000], &mut soft);
        assert!(!rx.locked());
    }

    #[test]
    fn output_does_not_depend_on_block_boundaries() {
        let tx = Tx {
            fs: 19_200.0,
            baud: 2400.0,
            deviation: 4500.0,
            offset: 800.0,
            snr_db: Some(12.0),
            guard: 2000,
        };
        let iq = modulate(&tx, &pattern(400, 64));
        let whole = receive(&mut FskReceiver::new(tx.fs, tx.baud), &iq, iq.len());
        let pieces = receive(&mut FskReceiver::new(tx.fs, tx.baud), &iq, 37);
        assert_eq!(whole, pieces);
    }

    #[test]
    fn level_tracker_finds_levels_on_the_same_side_and_survives_runs() {
        // Levels at 10000 and 1000: at first both fall above the zero-starting threshold.
        let mut levels = LevelTracker::default();
        for symbol in 0..200 {
            levels.push(if symbol % 2 == 0 { 10_000.0 } else { 1000.0 });
        }
        assert!(
            (levels.center() - 5500.0).abs() < 50.0,
            "{}",
            levels.center()
        );
        assert!((levels.half_span() - 4500.0).abs() < 50.0);
        // 16 high symbols in a row: the threshold moves only a little.
        for _ in 0..16 {
            levels.push(10_000.0);
        }
        assert!(levels.center() < 6200.0, "{}", levels.center());
    }
}
