//! Demodulators: from complex channel samples to real audio.

use heterodyne_core::Cf32;

/// Quadrature FM discriminator. Output ±1 at the nominal deviation.
pub struct FmDemod {
    prev: Cf32,
    gain: f32,
}

impl FmDemod {
    pub fn new(sample_rate: f64, deviation_hz: f64) -> Self {
        FmDemod {
            prev: Cf32::new(1.0, 0.0),
            gain: (sample_rate / (std::f64::consts::TAU * deviation_hz)) as f32,
        }
    }

    #[inline]
    pub fn process(&mut self, x: Cf32) -> f32 {
        let d = x * self.prev.conj();
        self.prev = x;
        d.im.atan2(d.re) * self.gain
    }
}

/// De-emphasis of FM transmissions: a one-pole low-pass that compensates the pre-emphasis
/// applied to the highs in transmission.
pub struct Deemphasis {
    state: f32,
    coef: f32,
}

impl Deemphasis {
    /// Time constant used in Europe. In the Americas and Korea it is 75 µs.
    pub const EUROPE_S: f64 = 50e-6;

    pub fn new(sample_rate: f64, time_constant_s: f64) -> Self {
        Deemphasis {
            state: 0.0,
            coef: (1.0 - (-1.0 / (time_constant_s * sample_rate)).exp()) as f32,
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        self.state += (x - self.state) * self.coef;
        self.state
    }
}

/// AM envelope detector normalized on the carrier: the output is the modulating signal
/// scaled by the modulation index, regardless of the received level.
pub struct AmDemod {
    carrier: f32,
    coef: f32,
    primed: bool,
}

impl AmDemod {
    pub fn new(sample_rate: f64) -> Self {
        AmDemod {
            carrier: 0.0,
            coef: (1.0 - (-1.0 / (0.05 * sample_rate)).exp()) as f32,
            primed: false,
        }
    }

    #[inline]
    pub fn process(&mut self, x: Cf32) -> f32 {
        let env = x.norm();
        if !self.primed {
            self.carrier = env;
            self.primed = true;
        }
        self.carrier += (env - self.carrier) * self.coef;
        if self.carrier > 1e-9 {
            env / self.carrier - 1.0
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn deemphasis_is_3_db_down_at_its_corner() {
        let fs = 300_000.0;
        let corner = 1.0 / (TAU * Deemphasis::EUROPE_S); // 3183 Hz
        let mut d = Deemphasis::new(fs, Deemphasis::EUROPE_S);
        let mut peak = 0f32;
        for n in 0..60_000 {
            let y = d.process((TAU * corner * n as f64 / fs).sin() as f32);
            if n > 30_000 {
                peak = peak.max(y.abs());
            }
        }
        assert!((20.0 * peak.log10() + 3.01).abs() < 0.1, "{peak}");
    }

    #[test]
    fn fm_output_is_frequency_over_deviation() {
        let fs = 50_000.0;
        let mut d = FmDemod::new(fs, 2500.0);
        let mut last = 0.0;
        for n in 0..100 {
            last = d.process(Cf32::from_polar(0.3, (TAU * 1250.0 * n as f64 / fs) as f32));
        }
        assert!((last - 0.5).abs() < 1e-3);
    }

    #[test]
    fn am_output_is_independent_of_level() {
        let fs = 50_000.0;
        for level in [0.01f32, 1.0] {
            let mut d = AmDemod::new(fs);
            let y: Vec<f32> = (0..50_000)
                .map(|n| {
                    let m = 0.5 * (TAU * 1000.0 * n as f64 / fs).sin() as f32;
                    d.process(Cf32::from_polar(level * (1.0 + m), 0.7))
                })
                .collect();
            let peak = y[25_000..].iter().fold(0f32, |a, v| a.max(v.abs()));
            assert!((peak - 0.5).abs() < 0.01, "level {level}: peak {peak}");
        }
    }
}
