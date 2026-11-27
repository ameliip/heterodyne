//! ACARS MSK modem: 2400 bit/s on audio tones at 1200 and 2400 Hz, transmitted in AM.
//!
//! The MSK audio is a virtual 1800 Hz "carrier" modulated by ±600 Hz: at every bit its
//! phase advances by ±90°. Seen this way it is an OQPSK with half-cosine pulses two bits
//! long, alternating between the real and the imaginary part. The demodulator is coherent:
//!
//! - an 1800 Hz oscillator brings the audio to baseband;
//! - at every bit a half-cosine matched filter (two bits long) gives a complex value; the
//!   bit is the sign of the real or imaginary part, in turn, with the sign rotating every
//!   two bits;
//! - the phase error (the component that should be zero) corrects the oscillator
//!   frequency: a phase loop.
//!
//! In ACARS the tones and the bit clock come from the same oscillator, with 1800 Hz equal
//! to 3/4 of the bit rate: the decision instant is therefore tied to the oscillator phase
//! (one bit every 270°), and the same loop locks carrier and clock together. It is the
//! scheme of acarsdec (T. Leconte), rewritten.
//!
//! The delivered bit is already the data: the ACARS tone change (1200 Hz if the bit
//! changes, 2400 Hz if it stays the same) is exactly the differential encoding that the
//! coherent demodulator undoes. A sign ambiguity remains (all bits inverted), which the
//! decoder resolves on the sync word.

use std::f64::consts::{PI, TAU};

use heterodyne_core::Cf32;

use super::ChannelError;
use crate::ddc::Ddc;

/// ACARS bit rate.
pub const MSK_BAUD: f64 = 2400.0;
/// Center frequency of the MSK audio: mean of the two tones.
pub const MSK_CENTER_HZ: f64 = 1800.0;
/// Oscillator phase between two decisions: 1800 Hz / 2400 bit/s = 3/4 of a turn.
const PHASE_PER_BIT: f64 = 1.5 * PI;
/// Loop gain, in Hz per unit of phase error (normalized to ±1).
const LOOP_GAIN_HZ: f64 = 7.5;
/// Gain of the integral part of the loop, in Hz per unit of error and per bit.
const LOOP_INTEGRAL_HZ: f64 = 0.05;
/// Weight of the previous value in the loop filter.
const LOOP_SMOOTH: f64 = 0.52;
/// Gain of the decision-time loop, in bit fractions per unit of error.
const TIMING_GAIN: f64 = 0.02;
const TIMING_SIGN: f64 = -1.0;
/// Maximum oscillator correction, in Hz: 0.5% of 1800 Hz.
const MAX_CORRECTION_HZ: f64 = 9.0;
/// Minimum audio sample rate.
const MIN_AUDIO_RATE: f64 = 9_600.0;
/// Minimum AM channel width: it must hold the sidebands up to 2400 Hz and beyond.
const MIN_BANDWIDTH_HZ: f64 = 6_000.0;
/// Minimum sample rate requested from the channel filter.
const CHANNEL_RATE: f64 = 12_500.0;

/// Coherent MSK demodulator: from the audio (AM envelope) to the bits.
pub struct MskDemod {
    audio_rate: f64,
    /// Oscillator phase and clock accumulator, in radians.
    phase: f64,
    clock: f64,
    /// Oscillator frequency correction, in Hz: proportional part (filtered) and integral
    /// part, which removes the residual phase error with a non-nominal clock.
    correction_hz: f64,
    proportional_hz: f64,
    integral_hz: f64,
    /// Samples brought to baseband, in a ring two bits long.
    ring: Vec<Cf32>,
    pos: usize,
    /// Decision number, modulo 4: chooses real or imaginary part and sign.
    turn: u8,
    /// Mean amplitude of the matched filter (for the level measurement).
    level: f32,
    /// Normalized outputs of the two previous decisions, for the timing error detector.
    previous: [Cf32; 2],
    /// Decision-instant shift accumulated by the timing loop, in oscillator radians.
    timing_offset: f64,
}

impl MskDemod {
    pub fn new(audio_rate: f64) -> Self {
        Self::with_clock_offset(audio_rate, 0.0)
    }

    /// Like [`MskDemod::new`], with the decision instants shifted by `bits` (fraction of a
    /// bit) relative to the oscillator phase.
    pub fn with_clock_offset(audio_rate: f64, bits: f64) -> Self {
        assert!(
            audio_rate >= MIN_AUDIO_RATE,
            "MSK at 2400 bit/s requires at least 9.6 kS/s"
        );
        let len = (2.0 * audio_rate / MSK_BAUD).ceil() as usize + 1;
        MskDemod {
            audio_rate,
            phase: 0.0,
            clock: -bits * PHASE_PER_BIT,
            correction_hz: 0.0,
            proportional_hz: 0.0,
            integral_hz: 0.0,
            ring: vec![Cf32::default(); len],
            pos: 0,
            turn: 0,
            level: 0.0,
            previous: [Cf32::default(); 2],
            timing_offset: 0.0,
        }
    }

    /// Current oscillator frequency correction, in Hz (positive if the audio is faster
    /// than nominal).
    pub fn correction_hz(&self) -> f64 {
        self.correction_hz
    }

    /// Puts the loops back in the idle state: clears the frequency memory (the integral
    /// part) and the decision-instant shift, which goes back to being tied to the
    /// oscillator phase. It must be called when a message is not being received.
    ///
    /// On noise alone the two values would wander; and during the pre-key (a fixed tone)
    /// the decision time cannot be measured, because its error is indistinguishable from a
    /// phase error. So the message starts with the time given by the phase, as in
    /// acarsdec, and the timing loop refines it during the block.
    pub fn idle(&mut self) {
        self.integral_hz = 0.0;
        self.clock -= self.timing_offset;
        self.timing_offset = 0.0;
    }

    /// Mean amplitude of the matched filter output.
    pub fn level(&self) -> f32 {
        self.level
    }

    /// One audio sample; returns the bit value (positive = 1) when one is ready, that is
    /// 2400 times per second.
    pub fn push(&mut self, audio: f32) -> Option<f32> {
        let step = TAU * (MSK_CENTER_HZ + self.correction_hz) / self.audio_rate;
        self.phase += step;
        if self.phase >= TAU {
            self.phase -= TAU;
        }
        let (sin, cos) = self.phase.sin_cos();
        // Multiplication by e^{-j·phase}.
        self.ring[self.pos] = Cf32::new(audio * cos as f32, -audio * sin as f32);
        self.pos = (self.pos + 1) % self.ring.len();

        self.clock += step;
        if self.clock < PHASE_PER_BIT - step / 2.0 {
            return None;
        }
        self.clock -= PHASE_PER_BIT;
        // The decision instant falls `clock / step` samples ago (between -0.5 and +0.5).
        let late = self.clock / step;
        let v = self.matched(late);
        let amplitude = v.norm();
        let v = v / (amplitude + 1e-12);
        self.level += (amplitude - self.level) * 0.02;

        let (bit, error) = if self.turn & 1 == 0 {
            let b = v.re;
            (b, if b >= 0.0 { v.im } else { -v.im })
        } else {
            let b = v.im;
            (b, if b >= 0.0 { -v.re } else { v.re })
        };
        let bit = if self.turn & 2 == 0 { bit } else { -bit };

        // Gardner timing error on the component of this bit: its symbols arrive every two
        // bits and halfway (the previous decision) it should pass through zero when the
        // sign changes.
        let pick = |c: Cf32| if self.turn & 1 == 0 { c.re } else { c.im };
        let [last, before] = self.previous;
        let timing = pick(last) * (pick(before) - pick(v));
        let shift = TIMING_SIGN * TIMING_GAIN * PHASE_PER_BIT * f64::from(timing);
        self.clock += shift;
        self.timing_offset += shift;
        self.previous = [v, last];
        self.turn = (self.turn + 1) & 3;

        let error = f64::from(error);
        self.proportional_hz =
            LOOP_SMOOTH * self.proportional_hz + (1.0 - LOOP_SMOOTH) * LOOP_GAIN_HZ * error;
        self.integral_hz = (self.integral_hz + LOOP_INTEGRAL_HZ * error)
            .clamp(-MAX_CORRECTION_HZ, MAX_CORRECTION_HZ);
        self.correction_hz =
            (self.proportional_hz + self.integral_hz).clamp(-MAX_CORRECTION_HZ, MAX_CORRECTION_HZ);
        Some(bit)
    }

    /// Half-cosine matched filter two bits long, centered one bit before the decision
    /// instant (`late` samples before the last sample entered).
    fn matched(&self, late: f64) -> Cf32 {
        let len = self.ring.len();
        let bit_s = 1.0 / MSK_BAUD;
        let mut acc = Cf32::default();
        for j in 0..len {
            // Distance from the filter center, in seconds.
            let t = (j as f64 - late) / self.audio_rate - bit_s;
            if t.abs() >= bit_s {
                continue;
            }
            let h = (PI / 2.0 * t / bit_s).cos() as f32;
            // j = 0 is the most recent sample.
            let idx = (self.pos + len - 1 - j) % len;
            acc += self.ring[idx] * h;
        }
        acc
    }
}

/// An ACARS channel: channel filter, AM envelope detector and [`MskDemod`].
pub struct MskChannel {
    ddc: Ddc,
    /// Two demodulators with decision instants tied to the phase half a bit apart from
    /// each other (see [`MskChannel::process`]).
    demods: [MskDemod; 2],
    /// Envelope mean, removed before the demodulator.
    mean: f32,
    mean_coef: f32,
    iq: Vec<Cf32>,
}

impl MskChannel {
    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
    ) -> Result<MskChannel, ChannelError> {
        if !(bandwidth_hz.is_finite() && bandwidth_hz >= MIN_BANDWIDTH_HZ) {
            return Err(ChannelError::new(format!(
                "the ACARS channel must be at least {:.0} kHz wide",
                MIN_BANDWIDTH_HZ / 1e3
            )));
        }
        if offset_hz.abs() + bandwidth_hz / 2.0 >= sample_rate / 2.0 {
            return Err(ChannelError::new(format!(
                "the channel at {:+.0} Hz from the center ({:.0} Hz wide) is outside ±{:.0} Hz",
                offset_hz,
                bandwidth_hz,
                sample_rate / 2.0
            )));
        }
        let ddc = Ddc::new(sample_rate, offset_hz, bandwidth_hz, CHANNEL_RATE);
        let rate = ddc.out_rate();
        if rate < MIN_AUDIO_RATE {
            return Err(ChannelError::new(format!(
                "{:.0} kS/s are too few for ACARS",
                sample_rate / 1e3
            )));
        }
        Ok(MskChannel {
            demods: [MskDemod::new(rate), MskDemod::with_clock_offset(rate, 0.5)],
            // Mean over about 10 ms: removes the carrier without touching the tones.
            mean_coef: (1.0 - (-1.0 / (0.01 * rate)).exp()) as f32,
            mean: 0.0,
            ddc,
            iq: Vec::new(),
        })
    }

    /// Sample rate of the demodulated audio.
    pub fn audio_rate(&self) -> f64 {
        self.ddc.out_rate()
    }

    /// Mean envelope level in the channel (the carrier, during a message), in dBFS.
    pub fn carrier_dbfs(&self) -> f32 {
        20.0 * self.mean.max(1e-12).log10()
    }

    /// Processes a wideband block and delivers the bits of the two demodulators, one at a
    /// time: `on_bit(branch, bit, level)`, with the carrier level at that moment (see
    /// [`MskChannel::carrier_dbfs`]). If `on_bit` returns `false` (no message in progress
    /// on that branch) its demodulator goes back to idle ([`MskDemod::idle`]).
    ///
    /// Why two: during the pre-key (a fixed tone) the loop locks the phase at one of
    /// several points equivalent for that tone, but not for the data: depending on the
    /// point, the decision instant falls a quarter bit from the right one (fine), or at the
    /// center (best) or half a bit off (the first characters are lost until the timing loop
    /// recovers). With a second demodulator shifted by half a bit, one of the two is always
    /// within a quarter bit. The caller keeps the message of the branch that decodes it.
    pub fn process(&mut self, input: &[Cf32], mut on_bit: impl FnMut(usize, f32, f32) -> bool) {
        self.iq.clear();
        self.ddc.process(input, &mut self.iq);
        for x in &self.iq {
            let env = x.norm();
            self.mean += (env - self.mean) * self.mean_coef;
            let level = 20.0 * self.mean.max(1e-12).log10();
            for (branch, demod) in self.demods.iter_mut().enumerate() {
                if let Some(bit) = demod.push(env - self.mean)
                    && !on_bit(branch, bit, level)
                {
                    demod.idle();
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// ACARS MSK audio: 2400 Hz if the bit equals the previous one, 1200 Hz if it changes,
    /// with continuous phase computed exactly on the bit edges, `ratio` being the
    /// transmitter clock error.
    fn audio(bits: &[bool], rate: f64, ratio: f64, start_phase: f64) -> Vec<f32> {
        let bit_s = 1.0 / (MSK_BAUD * ratio);
        // Phase at the start of every bit and frequency of the bit.
        let mut starts = Vec::with_capacity(bits.len());
        let mut phase = start_phase;
        let mut prev = true;
        for &b in bits {
            let tone = if b == prev { 2400.0 } else { 1200.0 } * ratio;
            starts.push((phase, tone));
            phase += TAU * tone * bit_s;
            prev = b;
        }
        let total = (bits.len() as f64 * bit_s * rate) as usize;
        (0..total)
            .map(|n| {
                let t = n as f64 / rate;
                let k = ((t / bit_s) as usize).min(bits.len() - 1);
                let (p0, tone) = starts[k];
                (p0 + TAU * tone * (t - k as f64 * bit_s)).cos() as f32
            })
            .collect()
    }

    fn pattern(n: usize) -> Vec<bool> {
        let mut state = 0x2468_ace1u32;
        (0..n)
            .map(|i| {
                if i < 128 {
                    return true;
                }
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                state & 1 == 1
            })
            .collect()
    }

    /// Decided bits, with the polarity chosen to match the bits after the preamble.
    fn demodulate(audio: &[f32], rate: f64) -> Vec<bool> {
        let mut demod = MskDemod::new(rate);
        audio
            .iter()
            .filter_map(|a| demod.push(*a))
            .map(|b| b > 0.0)
            .collect()
    }

    /// Searches `want[skip..]` inside `got`, in both polarities, and counts the errors.
    fn errors(got: &[bool], want: &[bool], skip: usize) -> usize {
        let want = &want[skip..want.len() - 8];
        let mut best = usize::MAX;
        for lag in 0..got.len().saturating_sub(want.len()) {
            for invert in [false, true] {
                let e = want
                    .iter()
                    .zip(&got[lag..])
                    .filter(|(w, g)| (**w != **g) != invert)
                    .count();
                best = best.min(e);
            }
        }
        best
    }

    #[test]
    fn decodes_clean_audio_at_several_rates_and_phases() {
        let bits = pattern(1200);
        for rate in [12_500.0, 18_750.0, 24_000.0, 48_000.0] {
            for start in [0.0, PI / 2.0, PI] {
                let got = demodulate(&audio(&bits, rate, 1.0, start), rate);
                assert_eq!(
                    errors(&got, &bits, 200),
                    0,
                    "{rate} S/s, initial phase {start}"
                );
            }
        }
    }

    #[test]
    fn tolerates_a_clock_error_of_two_tenths_of_a_percent() {
        let bits = pattern(2400);
        for ratio in [0.998, 1.002] {
            let got = demodulate(&audio(&bits, 12_500.0, ratio, 0.0), 12_500.0);
            assert_eq!(errors(&got, &bits, 300), 0, "ratio {ratio}");
        }
    }

    #[test]
    fn channel_rejects_narrow_or_out_of_band_channels() {
        assert!(MskChannel::new(250e3, 0.0, 4e3).is_err());
        assert!(MskChannel::new(250e3, 120e3, 12.5e3).is_err());
        let ch = MskChannel::new(2.4e6, -75e3, 12.5e3).unwrap();
        assert!(ch.audio_rate() >= CHANNEL_RATE);
    }
}
