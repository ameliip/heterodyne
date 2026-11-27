//! OOK (on-off keying) modem of ISM sensors: from channel IQ to pulse and gap durations.
//!
//! It does not decide the bits: the encoding (PPM, PWM, Manchester...) changes from one
//! device to the next, so the modem delivers a [`PulseTrain`] per transmission and the
//! decoders read it with their own durations, as rtl_433 does.

use std::f64::consts::TAU;

use heterodyne_core::Cf32;

use super::ChannelError;
use crate::ddc::Ddc;

/// Default channel width: cheap ISM transmitters have SAW resonators that are off by up
/// to 120 kHz (in the real recordings of rtl_433_tests), so the channel is wide; at
/// 250 kS/s with the channel at the center that means the whole band.
pub const OOK_DEFAULT_BW_HZ: f64 = 300_000.0;
/// Moving average of the power: smooths the noise without moving the edges, because the
/// threshold falls halfway (in power) between noise and pulse and the average rises and
/// falls linearly. It lasts at least 20 µs and at least four independent channel samples
/// (4 / width): in a narrow channel the noise samples are correlated and a short average
/// would let through peaks taken for pulses.
const SMOOTH_US: f64 = 20.0;
const SMOOTH_INDEPENDENT: f64 = 4.0;
/// Minimum ratio between power and mean noise to see a pulse (7 dB).
const DETECT_RATIO: f32 = 5.0;
/// Hysteresis: the pulse is left below this fraction of the entry threshold.
const HYSTERESIS: f32 = 0.85;
/// Pulses and gaps shorter than this are noise: a spurious pulse is added to the gap, a
/// spurious gap to the pulse.
const MIN_PULSE_US: f64 = 40.0;
/// A longer gap closes the transmission.
pub const OOK_END_GAP_US: f64 = 20_000.0;
/// A longer pulse is a continuous carrier, not OOK: the transmission is discarded.
const MAX_PULSE_US: f64 = 100_000.0;
/// Maximum pulses in one transmission (as in rtl_433): past this it closes and reopens.
pub const OOK_MAX_PULSES: usize = 1200;
/// Time constants of the noise floor, rising and falling, and initial samples for the
/// first estimate. The fall is fast: if the recording starts in the middle of a
/// transmission, the first estimate is the signal and must drop at the first gap.
const NOISE_TAU_S: f64 = 0.05;
const NOISE_DOWN_TAU_S: f64 = 0.001;
/// The fast fall applies only below this fraction of the estimate (10 dB): the normal
/// noise swings do not touch it, otherwise the estimate would end below the mean.
const NOISE_DROP: f32 = 0.1;
const WARMUP_S: f64 = 0.002;
/// Time constant of the pulse level.
const HIGH_TAU_US: f64 = 100.0;

/// A pulse with the gap that follows it, in microseconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OokPulse {
    pub pulse_us: f32,
    pub gap_us: f32,
}

/// A transmission: consecutive pulses without gaps longer than [`OOK_END_GAP_US`].
#[derive(Debug, Clone, PartialEq)]
pub struct PulseTrain {
    /// Start of the first pulse, in seconds from the start of the stream.
    pub start_s: f64,
    /// The last gap is the one that closed the transmission (at least [`OOK_END_GAP_US`],
    /// except at the end of the stream or after [`OOK_MAX_PULSES`] pulses).
    pub pulses: Vec<OokPulse>,
    /// Pulse power in dBFS (0 dBFS = complex amplitude 1).
    pub level_dbfs: f32,
    /// Channel noise floor in dBFS, on the same scale.
    pub noise_dbfs: f32,
    /// Mean carrier frequency during the pulses, relative to the channel center.
    pub offset_hz: f32,
}

impl PulseTrain {
    pub fn snr_db(&self) -> f32 {
        self.level_dbfs - self.noise_dbfs
    }

    /// Duration from the first pulse to the end of the last, in seconds.
    pub fn duration_s(&self) -> f64 {
        let total: f64 = self
            .pulses
            .iter()
            .map(|p| f64::from(p.pulse_us) + f64::from(p.gap_us))
            .sum();
        let last_gap = self.pulses.last().map_or(0.0, |p| f64::from(p.gap_us));
        (total - last_gap) * 1e-6
    }
}

#[derive(Debug, Clone, Copy)]
enum State {
    /// Below threshold since the given falling edge (in samples, with the fraction).
    Low {
        since: f64,
    },
    /// Above threshold since the given edge, not yet long enough to be a pulse;
    /// `since` is the gap in progress, to which it returns if the pulse is spurious.
    Rising {
        at: f64,
        since: f64,
    },
    High {
        rise: f64,
    },
    /// Below threshold since the given edge, not yet long enough to be a gap.
    Falling {
        at: f64,
        rise: f64,
    },
    /// Continuous carrier: it waits for it to drop.
    Carrier,
}

/// OOK detector on channel samples: envelope, noise floor, threshold halfway between
/// noise and pulses, edges interpolated to a tenth of a sample.
pub struct OokDemod {
    sample_rate: f64,
    /// Moving average of the power: window and current sum.
    window: Vec<f32>,
    pos: usize,
    sum: f64,
    n: u64,
    /// Recent envelopes, indexed by sample number: they serve to find the rising edge of
    /// the first pulse when its level is known.
    history: Vec<f32>,
    prev_iq: Cf32,
    noise: f32,
    noise_alpha: f32,
    noise_down_alpha: f32,
    warmup: u64,
    high: f32,
    high_alpha: f32,
    min_len: f64,
    end_gap: f64,
    max_pulse: f64,
    state: State,
    train: Vec<OokPulse>,
    /// Start of the first pulse of the current transmission, in samples.
    train_start: f64,
    /// Sum of x[n]·x*[n-1] in the pulses, for the carrier frequency.
    phase_sum: Cf32,
    /// Sum of the pulse amplitude and samples counted, for the mean level.
    level_sum: f64,
    level_count: u64,
}

impl OokDemod {
    /// Detector on samples that occupy the whole band.
    pub fn new(sample_rate: f64) -> OokDemod {
        OokDemod::with_bandwidth(sample_rate, sample_rate)
    }

    /// Detector on samples filtered to `bandwidth_hz`.
    pub fn with_bandwidth(sample_rate: f64, bandwidth_hz: f64) -> OokDemod {
        let us = sample_rate * 1e-6;
        let smooth_us = SMOOTH_US.max(SMOOTH_INDEPENDENT / bandwidth_hz.min(sample_rate) * 1e6);
        let len = ((smooth_us * us).round() as usize).max(1);
        OokDemod {
            sample_rate,
            window: vec![0.0; len],
            pos: 0,
            sum: 0.0,
            n: 0,
            history: vec![0.0; 2 * len + (MIN_PULSE_US * us).ceil() as usize + 8],
            prev_iq: Cf32::default(),
            noise: 0.0,
            noise_alpha: (1.0 - (-1.0 / (NOISE_TAU_S * sample_rate)).exp()) as f32,
            noise_down_alpha: (1.0 - (-1.0 / (NOISE_DOWN_TAU_S * sample_rate)).exp()) as f32,
            warmup: ((WARMUP_S * sample_rate) as u64).max(len as u64 + 1),
            high: 0.0,
            high_alpha: (1.0 - (-1.0 / (HIGH_TAU_US * us)).exp()) as f32,
            min_len: (MIN_PULSE_US.max(smooth_us / 2.0) * us).max(1.0),
            end_gap: OOK_END_GAP_US * us,
            max_pulse: MAX_PULSE_US * us,
            state: State::Low { since: 0.0 },
            train: Vec::new(),
            train_start: 0.0,
            phase_sum: Cf32::default(),
            level_sum: 0.0,
            level_count: 0,
        }
    }

    pub fn sample_rate(&self) -> f64 {
        self.sample_rate
    }

    /// Threshold to enter a pulse: above the noise by [`DETECT_RATIO`], and inside a
    /// transmission halfway between noise and pulse level.
    fn threshold(&self) -> f32 {
        let floor = self.noise * DETECT_RATIO;
        let in_pulse = matches!(self.state, State::High { .. } | State::Falling { .. });
        if self.train.is_empty() && !in_pulse {
            floor
        } else {
            floor.max(0.5 * (self.noise + self.high))
        }
    }

    /// Last crossing of `level` (rising or falling) among the recent envelopes, in samples
    /// with the fraction; the current instant if there is none.
    fn crossing(&self, level: f32, rising: bool) -> f64 {
        let h = self.history.len() as u64;
        let oldest = self.n.saturating_sub(h - 1).max(1);
        let mut k = self.n - 1;
        while k >= oldest {
            let a = self.history[((k - 1) % h) as usize];
            let b = self.history[(k % h) as usize];
            if (rising && a < level && b >= level) || (!rising && a >= level && b < level) {
                return k as f64 + f64::from((level - a) / (b - a));
            }
            k -= 1;
        }
        self.n as f64
    }

    /// First rising crossing of `level` from sample `from` on, searched among the recent
    /// envelopes; `from` if there is none.
    fn rise_at(&self, level: f32, from: f64) -> f64 {
        let h = self.history.len() as u64;
        let first = (from.floor() as u64)
            .max(self.n.saturating_sub(h - 1))
            .max(1);
        for k in first..self.n {
            let a = self.history[((k - 1) % h) as usize];
            let b = self.history[(k % h) as usize];
            if a < level && b >= level {
                let frac = (level - a) / (b - a);
                return k as f64 + f64::from(frac);
            }
        }
        from
    }

    fn us(&self, samples: f64) -> f32 {
        (samples / self.sample_rate * 1e6) as f32
    }

    fn close(&mut self, last_gap: f64) -> Option<PulseTrain> {
        if self.train.is_empty() {
            return None;
        }
        if let Some(p) = self.train.last_mut() {
            p.gap_us = (last_gap / self.sample_rate * 1e6) as f32;
        }
        let amp = if self.level_count > 0 {
            self.level_sum / self.level_count as f64
        } else {
            f64::from(self.high)
        };
        let db = |p: f64| (10.0 * p.max(1e-24).log10()) as f32;
        let train = PulseTrain {
            start_s: self.train_start / self.sample_rate,
            pulses: std::mem::take(&mut self.train),
            level_dbfs: db(amp),
            noise_dbfs: db(f64::from(self.noise)),
            offset_hz: (f64::from(self.phase_sum.arg()) / TAU * self.sample_rate) as f32,
        };
        self.phase_sum = Cf32::default();
        self.level_sum = 0.0;
        self.level_count = 0;
        Some(train)
    }

    /// Processes one channel sample; returns a transmission when it closes.
    pub fn push(&mut self, x: Cf32) -> Option<PulseTrain> {
        let p = x.norm_sqr();
        self.sum += f64::from(p) - f64::from(self.window[self.pos]);
        self.window[self.pos] = p;
        self.pos = (self.pos + 1) % self.window.len();
        // The "envelope" is the mean power over the window.
        let env = (self.sum.max(0.0) / self.window.len() as f64) as f32;
        let h = self.history.len();
        self.history[(self.n % h as u64) as usize] = env;
        self.n += 1;
        let now = self.n as f64;
        let iq_prev = std::mem::replace(&mut self.prev_iq, x);

        if self.n <= self.warmup {
            // First noise estimate: envelope mean of the first milliseconds.
            if self.n > self.window.len() as u64 {
                let k = (self.n - self.window.len() as u64) as f32;
                self.noise += (env - self.noise) / k;
            }
            self.state = State::Low { since: now };
            return None;
        }

        let on = self.threshold();
        let off = on * HYSTERESIS;
        let mut out = None;
        match self.state {
            State::Low { since } => {
                if env > on {
                    self.state = State::Rising {
                        at: self.crossing(on, true),
                        since,
                    };
                } else {
                    // Noise is estimated far from the edges, where the mean has dropped.
                    if now - since > self.window.len() as f64 {
                        let alpha = if env < self.noise * NOISE_DROP {
                            self.noise_down_alpha
                        } else {
                            self.noise_alpha
                        };
                        self.noise += (env - self.noise) * alpha;
                    }
                    if !self.train.is_empty() && now - since > self.end_gap {
                        out = self.close(now - since);
                    }
                }
            }
            State::Rising { at, since } => {
                if env < off {
                    self.state = State::Low { since };
                } else if now - at >= self.min_len {
                    let mut at = at;
                    if self.train.is_empty() {
                        // The first pulse entered with the threshold on noise: the edge is
                        // measured again halfway between noise and pulse level, as the next.
                        self.high = env;
                        at = self.rise_at(0.5 * (self.noise + env), at);
                        self.train_start = at;
                    } else if let Some(last) = self.train.last_mut() {
                        last.gap_us = ((at - since) / self.sample_rate * 1e6) as f32;
                    }
                    self.state = State::High { rise: at };
                }
            }
            State::High { rise } => {
                if env < off {
                    self.state = State::Falling {
                        at: self.crossing(on, false),
                        rise,
                    };
                } else {
                    self.high += (env - self.high) * self.high_alpha;
                    self.phase_sum += x * iq_prev.conj();
                    self.level_sum += f64::from(env);
                    self.level_count += 1;
                    if now - rise > self.max_pulse {
                        // Continuous carrier: not OOK, everything collected is thrown away.
                        self.train.clear();
                        self.phase_sum = Cf32::default();
                        self.level_sum = 0.0;
                        self.level_count = 0;
                        self.state = State::Carrier;
                    }
                }
            }
            State::Falling { at, rise } => {
                if env > on {
                    self.state = State::High { rise };
                } else if now - at >= self.min_len {
                    let pulse_us = self.us(at - rise);
                    self.train.push(OokPulse {
                        pulse_us,
                        gap_us: 0.0,
                    });
                    self.state = State::Low { since: at };
                    if self.train.len() >= OOK_MAX_PULSES {
                        out = self.close(now - at);
                    }
                }
            }
            State::Carrier => {
                if env < off {
                    self.state = State::Low { since: now };
                }
            }
        }
        out
    }

    /// Closes the current transmission, for the end of the stream.
    pub fn flush(&mut self) -> Option<PulseTrain> {
        let now = self.n as f64;
        match self.state {
            State::High { rise } | State::Falling { rise, .. } => {
                self.train.push(OokPulse {
                    pulse_us: self.us(now - rise),
                    gap_us: 0.0,
                });
                self.state = State::Low { since: now };
                self.close(0.0)
            }
            State::Low { since } | State::Rising { since, .. } => {
                self.state = State::Low { since };
                self.close(now - since)
            }
            State::Carrier => None,
        }
    }
}

/// Complete OOK channel: channel filter ([`Ddc`]) and [`OokDemod`].
pub struct OokChannel {
    /// Missing when the channel is the whole received band.
    ddc: Option<Ddc>,
    demod: OokDemod,
    iq: Vec<Cf32>,
    offset_hz: f64,
}

impl OokChannel {
    /// * `offset_hz`: channel center relative to the center of the received band.
    /// * `bandwidth_hz`: channel width; it must hold the transmitters' error.
    ///   With the channel at the center and a width at least equal to the sample rate
    ///   there is no filtering: the whole band is used, as in rtl_433.
    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
    ) -> Result<OokChannel, ChannelError> {
        if !(bandwidth_hz.is_finite() && bandwidth_hz >= 10_000.0) {
            return Err(ChannelError::new(
                "the OOK channel must be at least 10 kHz wide",
            ));
        }
        if offset_hz == 0.0 && bandwidth_hz >= sample_rate {
            if sample_rate < 100_000.0 {
                return Err(ChannelError::new(format!(
                    "{:.0} kS/s are too few for OOK: at least 100 kS/s are needed in the channel",
                    sample_rate / 1e3
                )));
            }
            return Ok(OokChannel {
                ddc: None,
                demod: OokDemod::new(sample_rate),
                iq: Vec::new(),
                offset_hz,
            });
        }
        if offset_hz.abs() + bandwidth_hz / 2.0 >= sample_rate / 2.0 {
            return Err(ChannelError::new(format!(
                "the channel at {:+.0} Hz from the center ({:.0} Hz wide) is outside ±{:.0} Hz",
                offset_hz,
                bandwidth_hz,
                sample_rate / 2.0
            )));
        }
        // At least 200 kS/s even for a narrow channel: edges are measured per sample.
        let min_rate = (1.25 * bandwidth_hz).max(200_000.0);
        let ddc = Ddc::new(sample_rate, offset_hz, bandwidth_hz, min_rate);
        if ddc.out_rate() < 100_000.0 {
            return Err(ChannelError::new(format!(
                "{:.0} kS/s are too few for OOK: at least 100 kS/s are needed in the channel",
                ddc.out_rate() / 1e3
            )));
        }
        Ok(OokChannel {
            demod: OokDemod::with_bandwidth(ddc.out_rate(), bandwidth_hz),
            ddc: Some(ddc),
            iq: Vec::new(),
            offset_hz,
        })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// Processes a wideband block and queues the closed transmissions.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<PulseTrain>) {
        let samples = match &mut self.ddc {
            Some(ddc) => {
                self.iq.clear();
                ddc.process(input, &mut self.iq);
                &self.iq[..]
            }
            None => input,
        };
        for x in samples {
            if let Some(t) = self.demod.push(*x) {
                out.push(t);
            }
        }
    }

    /// Closes the current transmission (end of the stream).
    pub fn flush(&mut self, out: &mut Vec<PulseTrain>) {
        out.extend(self.demod.flush());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic Gaussian noise (Box-Muller on a linear generator).
    struct Noise(u64);
    impl Noise {
        fn uniform(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        }
        fn sample(&mut self, sigma: f64) -> Cf32 {
            let r = (-2.0 * self.uniform().ln()).sqrt() * sigma;
            let a = TAU * self.uniform();
            Cf32::new((r * a.cos()) as f32, (r * a.sin()) as f32)
        }
    }

    /// OOK signal at `fs` with pulses and gaps in µs, carrier at `freq` Hz, amplitude `amp`,
    /// total noise power `noise` (linear), preceded by `lead_us` of noise only.
    fn ook(
        fs: f64,
        timing: &[(f64, f64)],
        freq: f64,
        amp: f64,
        noise: f64,
        lead_us: f64,
    ) -> Vec<Cf32> {
        let mut rng = Noise(7);
        let sigma = (noise / 2.0).sqrt();
        let mut on = vec![(0.0, lead_us)];
        let mut t = lead_us;
        for &(p, g) in timing {
            on.push((t, t + p));
            t += p + g;
        }
        let n = (t * 1e-6 * fs) as usize;
        (0..n)
            .map(|i| {
                let tu = i as f64 / fs * 1e6;
                let high = on[1..].iter().any(|&(a, b)| tu >= a && tu < b);
                let s = if high {
                    Cf32::from_polar(amp as f32, (TAU * freq * i as f64 / fs % TAU) as f32)
                } else {
                    Cf32::default()
                };
                s + rng.sample(sigma)
            })
            .collect()
    }

    fn run(demod: &mut OokDemod, x: &[Cf32]) -> Vec<PulseTrain> {
        let mut out: Vec<_> = x.iter().filter_map(|s| demod.push(*s)).collect();
        out.extend(demod.flush());
        out
    }

    #[test]
    fn measures_pulses_and_gaps() {
        let fs = 250_000.0;
        // PPM like a Nexus sensor: 500 µs pulses, gaps of 1000 and 2000 µs.
        let timing: Vec<_> = [1000.0, 2000.0, 2000.0, 1000.0, 4000.0, 1000.0, 25_000.0]
            .iter()
            .map(|g| (500.0, *g))
            .collect();
        let x = ook(fs, &timing, 30_000.0, 0.1, 1e-5, 5000.0);
        let mut d = OokDemod::new(fs);
        let trains = run(&mut d, &x);
        assert_eq!(trains.len(), 1, "{trains:?}");
        let t = &trains[0];
        assert_eq!(t.pulses.len(), 7);
        for (p, (wp, wg)) in t.pulses.iter().zip(&timing).take(6) {
            assert!((f64::from(p.pulse_us) - wp).abs() < 8.0, "{p:?}");
            assert!((f64::from(p.gap_us) - wg).abs() < 8.0, "{p:?}");
        }
        assert!(t.pulses[6].gap_us >= OOK_END_GAP_US as f32);
        assert!((t.start_s - 0.005).abs() < 20e-6, "{}", t.start_s);
        assert!((t.offset_hz - 30_000.0).abs() < 200.0, "{}", t.offset_hz);
        assert!((t.level_dbfs + 20.0).abs() < 0.5, "{}", t.level_dbfs);
        assert!(t.snr_db() > 25.0, "{}", t.snr_db());
    }

    #[test]
    fn pwm_widths_survive_noise() {
        let fs = 250_000.0;
        // PWM like an EV1527 remote at about 13 dB SNR in the 250 kHz.
        let timing: Vec<_> = (0..25)
            .map(|i| {
                if i % 3 == 0 {
                    (1050.0, 350.0)
                } else {
                    (350.0, 1050.0)
                }
            })
            .collect();
        let x = ook(fs, &timing, -40_000.0, 0.05, 1.25e-4, 3000.0);
        let mut d = OokDemod::new(fs);
        let trains = run(&mut d, &x);
        assert_eq!(trains.len(), 1, "{trains:?}");
        assert_eq!(trains[0].pulses.len(), 25);
        for (p, (wp, wg)) in trains[0].pulses.iter().zip(&timing).take(24) {
            assert!((f64::from(p.pulse_us) - wp).abs() < 60.0, "{p:?}");
            assert!((f64::from(p.gap_us) - wg).abs() < 60.0, "{p:?}");
        }
    }

    #[test]
    fn noise_alone_gives_nothing_and_long_gaps_split_trains() {
        let fs = 250_000.0;
        let mut d = OokDemod::new(fs);
        let x = ook(fs, &[], 0.0, 0.0, 1e-3, 2_000_000.0);
        assert!(run(&mut d, &x).is_empty());

        let mut d = OokDemod::new(fs);
        let x = ook(
            fs,
            &[(500.0, 1000.0), (500.0, 30_000.0), (500.0, 1000.0)],
            0.0,
            0.1,
            1e-5,
            3000.0,
        );
        let trains = run(&mut d, &x);
        assert_eq!(trains.len(), 2);
        assert_eq!(trains[0].pulses.len(), 2);
        assert_eq!(trains[1].pulses.len(), 1);
        assert!(
            (trains[1].start_s - 0.035).abs() < 30e-6,
            "{}",
            trains[1].start_s
        );
    }

    #[test]
    fn a_recording_that_starts_inside_a_transmission_recovers() {
        let fs = 250_000.0;
        // Carrier already on at the start (no noise before), then a gap and pulses.
        let mut timing = vec![(8000.0, 5000.0)];
        timing.extend([(500.0, 1000.0), (500.0, 2000.0), (500.0, 25_000.0)]);
        let x = ook(fs, &timing, 0.0, 0.1, 1e-5, 0.0);
        let mut d = OokDemod::new(fs);
        let trains = run(&mut d, &x);
        let last = trains.last().unwrap();
        assert_eq!(last.pulses.len(), 3, "{trains:?}");
        assert!((f64::from(last.pulses[1].gap_us) - 2000.0).abs() < 8.0);
    }

    #[test]
    fn noise_alone_gives_nothing_in_any_channel() {
        for (fs, bw) in [
            (250_000.0, 50_000.0),
            (250_000.0, 100_000.0),
            (250_000.0, 200_000.0),
            (1_024_000.0, 200_000.0),
            (2_400_000.0, 20_000.0),
        ] {
            let x = ook(fs, &[], 0.0, 0.0, 1e-3, 3_000_000.0);
            let mut ch = OokChannel::new(fs, 0.0, bw).unwrap();
            let mut out = Vec::new();
            for c in x.chunks(65536) {
                ch.process(c, &mut out);
            }
            ch.flush(&mut out);
            assert!(out.is_empty(), "{fs} {bw}: {} transmissions", out.len());
        }
    }

    #[test]
    fn a_continuous_carrier_is_not_ook() {
        let fs = 250_000.0;
        let mut d = OokDemod::new(fs);
        let x = ook(fs, &[(300_000.0, 30_000.0)], 0.0, 0.1, 1e-5, 3000.0);
        assert!(run(&mut d, &x).is_empty());
    }

    #[test]
    fn channel_filters_and_rejects_bad_settings() {
        let fs = 1_024_000.0;
        let timing = [(500.0, 1000.0), (500.0, 2000.0), (500.0, 25_000.0)];
        let x = ook(fs, &timing, 150_000.0 + 20_000.0, 0.1, 1e-4, 3000.0);
        let mut ch = OokChannel::new(fs, 150_000.0, OOK_DEFAULT_BW_HZ).unwrap();
        let mut out = Vec::new();
        for c in x.chunks(4097) {
            ch.process(c, &mut out);
        }
        ch.flush(&mut out);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].pulses.len(), 3);
        assert!((out[0].offset_hz - 20_000.0).abs() < 300.0);
        // A channel close to but outside the signal sees nothing.
        let mut ch = OokChannel::new(fs, -300_000.0, OOK_DEFAULT_BW_HZ).unwrap();
        let mut out = Vec::new();
        ch.process(&x, &mut out);
        ch.flush(&mut out);
        assert!(out.is_empty());
        assert!(OokChannel::new(250_000.0, 50_000.0, 200_000.0).is_err());
        assert!(OokChannel::new(250_000.0, 0.0, 5_000.0).is_err());
        // Whole band, no filter: the signal near the edge stays.
        let x = ook(250_000.0, &timing, 120_000.0, 0.1, 1e-4, 3000.0);
        let mut ch = OokChannel::new(250_000.0, 0.0, 250_000.0).unwrap();
        let mut out = Vec::new();
        ch.process(&x, &mut out);
        ch.flush(&mut out);
        assert_eq!(out.len(), 1);
        assert!(OokChannel::new(250_000.0, 10.0, 250_000.0).is_err());
    }
}
