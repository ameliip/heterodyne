//! Power spectrum for the analyzer and the waterfall.

use std::sync::Arc;

use heterodyne_core::Cf32;
use rustfft::{Fft, FftPlanner};

/// Computes dBFS spectrum rows from blocks of `size` samples.
///
/// Hann window; normalization such that a full-scale tone centered on a bin reads
/// 0 dBFS. The output is ordered from -fs/2 to +fs/2.
pub struct Spectrum {
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    buf: Vec<Cf32>,
}

impl Spectrum {
    pub fn new(size: usize) -> Self {
        assert!(size >= 2);
        let raw: Vec<f64> = (0..size)
            .map(|i| 0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / size as f64).cos())
            .collect();
        let sum: f64 = raw.iter().sum();
        Spectrum {
            fft: FftPlanner::new().plan_fft_forward(size),
            window: raw.iter().map(|w| (w / sum) as f32).collect(),
            buf: vec![Cf32::default(); size],
        }
    }

    pub fn size(&self) -> usize {
        self.window.len()
    }

    /// Frequency in Hz (relative to the band center) of output bin `index`.
    pub fn bin_freq(&self, index: usize, sample_rate: f64) -> f64 {
        (index as f64 - (self.size() / 2) as f64) * sample_rate / self.size() as f64
    }

    /// `input` must contain exactly `size` samples; `out_db` receives `size` values.
    pub fn process(&mut self, input: &[Cf32], out_db: &mut [f32]) {
        let n = self.size();
        assert!(input.len() == n && out_db.len() == n);
        for ((b, x), w) in self.buf.iter_mut().zip(input).zip(&self.window) {
            *b = *x * *w;
        }
        self.fft.process(&mut self.buf);
        let half = n / 2;
        for (i, out) in out_db.iter_mut().enumerate() {
            let bin = (i + n - half) % n;
            *out = 10.0 * self.buf[bin].norm_sqr().max(1e-20).log10();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_scale_tone_reads_zero_dbfs_at_the_right_bin() {
        let (n, fs) = (1024, 250_000.0);
        let mut sp = Spectrum::new(n);
        let bin = 700; // above the center: positive frequency
        let f = sp.bin_freq(bin, fs);
        assert!(f > 0.0);
        let x: Vec<Cf32> = (0..n)
            .map(|i| Cf32::from_polar(1.0, (std::f64::consts::TAU * f * i as f64 / fs) as f32))
            .collect();
        let mut db = vec![0f32; n];
        sp.process(&x, &mut db);
        let (peak, value) = db
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap();
        assert_eq!(peak, bin);
        assert!(value.abs() < 0.01);
        assert!(db[bin + 10] < -100.0 && db[bin - 10] < -100.0);
        assert_eq!(sp.bin_freq(n / 2, fs), 0.0);
    }
}
