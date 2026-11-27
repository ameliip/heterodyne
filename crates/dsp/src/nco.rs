//! Complex numeric oscillator.

use heterodyne_core::Cf32;

type C64 = rustfft::num_complex::Complex<f64>;

/// Generates `exp(j·2π·f·n/fs)` by rotating a phasor, without trigonometric functions in
/// the inner loop.
pub struct Nco {
    phasor: C64,
    step: C64,
    count: u32,
}

impl Nco {
    pub fn new(freq_hz: f64, sample_rate: f64) -> Self {
        let mut nco = Nco {
            phasor: C64::new(1.0, 0.0),
            step: C64::new(1.0, 0.0),
            count: 0,
        };
        nco.set_freq(freq_hz, sample_rate);
        nco
    }

    /// Changes frequency while keeping phase continuity.
    pub fn set_freq(&mut self, freq_hz: f64, sample_rate: f64) {
        self.step = C64::from_polar(1.0, std::f64::consts::TAU * freq_hz / sample_rate);
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> Cf32 {
        let out = Cf32::new(self.phasor.re as f32, self.phasor.im as f32);
        self.phasor *= self.step;
        self.count += 1;
        if self.count == 4096 {
            // Compensates the amplitude drift caused by rounding.
            self.count = 0;
            self.phasor /= self.phasor.norm();
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stays_on_frequency_and_unit_amplitude() {
        let (f, fs) = (12_345.678, 2_400_000.0);
        let mut nco = Nco::new(f, fs);
        let n = 3_000_000u64;
        let mut last = Cf32::default();
        for _ in 0..=n {
            last = nco.next();
        }
        assert!((last.norm() - 1.0).abs() < 1e-6);
        let want = C64::from_polar(1.0, std::f64::consts::TAU * ((f * n as f64 / fs) % 1.0));
        assert!((last.re as f64 - want.re).abs() < 1e-4 && (last.im as f64 - want.im).abs() < 1e-4);
    }
}
