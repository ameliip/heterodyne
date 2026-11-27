//! Stereo of FM transmissions: from the multiplex to the difference between the channels.
//!
//! The multiplex carries the channel sum in the audio band, a 19 kHz pilot tone and the
//! difference amplitude-modulated onto a suppressed 38 kHz subcarrier, twice the pilot
//! and in phase with it:
//!
//! `mpx = M + S·sin(2·w·t) + P·sin(w·t)`, with `M = (L+R)/2` and `S = (L-R)/2`.
//!
//! Here a phase-locked loop follows the pilot, derives the subcarrier from it and brings
//! `S` back to the audio band. Without a pilot the station is mono and `S` is zero.

use std::f64::consts::TAU;

/// Pilot tone frequency.
pub const PILOT_HZ: f64 = 19_000.0;
/// Natural loop frequency: narrow, because the pilot is stable and audio surrounds it.
const LOOP_HZ: f64 = 20.0;
/// Maximum offset from the nominal value the loop can follow.
const MAX_OFFSET_HZ: f64 = 50.0;
/// Time constant of the pilot amplitude measurement.
const LEVEL_SECONDS: f64 = 0.05;
/// Pilot amplitude (relative to the nominal deviation, where it is about 0.1) above which
/// the station counts as stereo, and below which it goes back to mono.
const LOCK_ON: f32 = 0.03;
const LOCK_OFF: f32 = 0.02;

/// Follows the pilot and demodulates the stereo subcarrier.
pub struct PilotLoop {
    phase: f64,
    /// Radians per sample at the nominal frequency.
    nominal: f64,
    /// Learned frequency correction, in radians per sample.
    offset: f64,
    max_offset: f64,
    proportional: f64,
    integral: f64,
    /// Estimated pilot amplitude.
    level: f32,
    level_coef: f32,
    locked: bool,
}

impl PilotLoop {
    /// `sample_rate`: sample rate of the multiplex.
    pub fn new(sample_rate: f64) -> Self {
        assert!(sample_rate > 4.0 * PILOT_HZ + 30_000.0);
        let natural = TAU * LOOP_HZ / sample_rate;
        PilotLoop {
            phase: 0.0,
            nominal: TAU * PILOT_HZ / sample_rate,
            offset: 0.0,
            max_offset: TAU * MAX_OFFSET_HZ / sample_rate,
            // Second-order loop with 0.707 damping.
            proportional: std::f64::consts::SQRT_2 * natural,
            integral: natural * natural,
            level: 0.0,
            level_coef: (1.0 - (-1.0 / (LEVEL_SECONDS * sample_rate)).exp()) as f32,
            locked: false,
        }
    }

    /// True when the pilot is there: the station transmits in stereo.
    pub fn is_locked(&self) -> bool {
        self.locked
    }

    /// Pilot amplitude relative to the nominal deviation (typically 0.08-0.1).
    pub fn pilot_level(&self) -> f32 {
        self.level
    }

    /// Offset of the pilot from the nominal 19 kHz, in Hz.
    pub fn pilot_offset_hz(&self) -> f64 {
        self.offset / self.nominal * PILOT_HZ
    }

    /// Accepts one multiplex sample and returns the not yet filtered difference `S`: it
    /// must go through the same low-pass as the sum. Zero if the station is mono.
    #[inline]
    pub fn process(&mut self, mpx: f32) -> f32 {
        let (sin, cos) = self.phase.sin_cos();
        let (sin, cos) = (sin as f32, cos as f32);
        // With the loop locked the pilot equals `level·cos(phase)`.
        let in_phase = 2.0 * mpx * cos;
        let quadrature = -2.0 * mpx * sin;
        self.level += (in_phase - self.level) * self.level_coef;
        self.locked = self.level > if self.locked { LOCK_OFF } else { LOCK_ON };

        // Phase error normalized on the amplitude, so the loop does not depend on the level.
        let error = f64::from((quadrature / self.level.max(LOCK_OFF)).clamp(-4.0, 4.0));
        self.offset =
            (self.offset + self.integral * error).clamp(-self.max_offset, self.max_offset);
        self.phase =
            (self.phase + self.nominal + self.offset + self.proportional * error).rem_euclid(TAU);

        if !self.locked {
            return 0.0;
        }
        // The pilot is `sin(w·t) = cos(phase)`, hence `sin(2·w·t) = -sin(2·phase)`; the
        // factor 2 compensates the product demodulation.
        -4.0 * mpx * sin * cos
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fir::{Fir, lowpass_auto};
    use crate::measure::tone_fit;

    const FS: f64 = 300_000.0;

    /// Multiplex with sinusoidal `M` and `S` and a pilot of amplitude `pilot` at frequency
    /// `pilot_hz`.
    fn multiplex(m_hz: f64, s_hz: f64, pilot: f64, pilot_hz: f64, seconds: f64) -> Vec<f32> {
        (0..(seconds * FS) as usize)
            .map(|n| {
                let t = n as f64 / FS;
                let w = TAU * pilot_hz * t;
                let m = 0.3 * (TAU * m_hz * t).sin();
                let s = 0.2 * (TAU * s_hz * t).sin();
                (m + s * (2.0 * w).sin() + pilot * w.sin()) as f32
            })
            .collect()
    }

    fn difference(mpx: &[f32]) -> (Vec<f32>, PilotLoop) {
        let mut pilot = PilotLoop::new(FS);
        let mut filter = Fir::new(&lowpass_auto(15_000.0 / FS, 19_000.0 / FS, 60.0));
        let out = mpx.iter().map(|x| filter.push(pilot.process(*x))).collect();
        (out, pilot)
    }

    #[test]
    fn recovers_the_difference_signal_with_the_right_sign_and_level() {
        let mpx = multiplex(1000.0, 3000.0, 0.09, PILOT_HZ, 1.0);
        let (s, pilot) = difference(&mpx);
        assert!(pilot.is_locked());
        assert!((pilot.pilot_level() - 0.09).abs() < 0.005);
        // Steady state: the S tone at 3 kHz with amplitude 0.2; the M one must not pass.
        let tail = &s[s.len() / 2..];
        let fit = tone_fit(tail, FS, &[3000.0, 1000.0]);
        let amplitude = (2.0 * fit.tone_power[0]).sqrt();
        assert!(
            (amplitude - 0.2).abs() < 0.005,
            "amplitude of S {amplitude}"
        );
        let leak_db = 10.0 * (fit.tone_power[1] / fit.tone_power[0]).log10();
        assert!(leak_db < -40.0, "M inside S at {leak_db} dB");
        // Sign: the reconstructed S must be in phase with the transmitted one, otherwise the
        // two channels would come out swapped. The filter delay is known.
        let delay = (lowpass_auto(15_000.0 / FS, 19_000.0 / FS, 60.0).len() - 1) / 2;
        let n = s.len() - 1000;
        let sent = 0.2 * (TAU * 3000.0 * (n - delay) as f64 / FS).sin();
        assert!(
            (f64::from(s[n]) - sent).abs() < 0.02,
            "{} against {sent}",
            s[n]
        );
    }

    #[test]
    fn follows_a_pilot_off_frequency() {
        // 100 ppm of clock error shift the pilot by 1.9 Hz.
        let mpx = multiplex(1000.0, 3000.0, 0.09, PILOT_HZ + 1.9, 1.5);
        let (s, pilot) = difference(&mpx);
        assert!(pilot.is_locked());
        // The estimate wobbles a few tenths of Hz because of audio around the pilot.
        let offset = pilot.pilot_offset_hz();
        assert!((offset - 1.9).abs() < 0.3, "offset {offset} Hz");
        let fit = tone_fit(&s[s.len() / 2..], FS, &[3000.0]);
        assert!(((2.0 * fit.tone_power[0]).sqrt() - 0.2).abs() < 0.005);
    }

    #[test]
    fn a_mono_station_gives_no_difference() {
        let mpx = multiplex(1000.0, 3000.0, 0.0, PILOT_HZ, 0.5);
        let (s, pilot) = difference(&mpx);
        assert!(!pilot.is_locked());
        assert!(s.iter().all(|v| *v == 0.0));
    }
}
