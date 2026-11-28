//! Measurements on the demodulated signal, used by the tests and by the `check` command.

use std::f64::consts::TAU;

/// Result of the least-squares fit of a sum of tones.
#[derive(Debug, Clone)]
pub struct ToneFit {
    /// DC component.
    pub dc: f64,
    /// Mean power of each tone (A²/2), in the requested order.
    pub tone_power: Vec<f64>,
    /// Power of everything neither DC nor one of the tones: noise plus distortion.
    pub residual_power: f64,
}

impl ToneFit {
    pub fn signal_power(&self) -> f64 {
        self.tone_power.iter().sum()
    }

    /// SINAD: (signal + noise + distortion) / (noise + distortion), in dB.
    pub fn sinad_db(&self) -> f64 {
        let nd = self.residual_power.max(1e-30);
        10.0 * ((self.signal_power() + nd) / nd).log10()
    }
}

/// Splits `x` into DC, tones at the given frequencies and residual.
///
/// Phase and amplitude of the tones are free, so delays and gains of the chain do not count.
pub fn tone_fit(x: &[f32], sample_rate: f64, tones_hz: &[f64]) -> ToneFit {
    fit(|| x.iter().copied().enumerate(), sample_rate, tones_hz)
}

/// Like [`tone_fit`] on the samples of `x` at the indices `at` only, with the tones keeping
/// their phase across the gaps: for tones that pause (keyed tones), measured while they are
/// on. Indices beyond the end of `x` are ignored.
pub fn tone_fit_at(x: &[f32], at: &[usize], sample_rate: f64, tones_hz: &[f64]) -> ToneFit {
    fit(
        || at.iter().filter_map(|&n| x.get(n).map(|v| (n, *v))),
        sample_rate,
        tones_hz,
    )
}

#[allow(clippy::needless_range_loop)]
fn fit<I: Iterator<Item = (usize, f32)>>(
    samples: impl Fn() -> I,
    sample_rate: f64,
    tones_hz: &[f64],
) -> ToneFit {
    let dim = 1 + 2 * tones_hz.len();
    let basis = |n: usize, row: &mut [f64]| {
        row[0] = 1.0;
        for (k, f) in tones_hz.iter().enumerate() {
            let (s, c) = (TAU * f * n as f64 / sample_rate).sin_cos();
            row[1 + 2 * k] = c;
            row[2 + 2 * k] = s;
        }
    };

    // Normal equations (AᵀA)·c = Aᵀx.
    let mut ata = vec![vec![0.0f64; dim]; dim];
    let mut atx = vec![0.0f64; dim];
    let mut row = vec![0.0f64; dim];
    for (n, v) in samples() {
        basis(n, &mut row);
        for i in 0..dim {
            atx[i] += row[i] * v as f64;
            for j in i..dim {
                ata[i][j] += row[i] * row[j];
            }
        }
    }
    for i in 0..dim {
        for j in 0..i {
            ata[i][j] = ata[j][i];
        }
    }
    let coef = solve(ata, atx);

    let mut residual = 0.0;
    let mut count = 0usize;
    for (n, v) in samples() {
        basis(n, &mut row);
        let model: f64 = row.iter().zip(&coef).map(|(b, c)| b * c).sum();
        residual += (v as f64 - model).powi(2);
        count += 1;
    }
    ToneFit {
        dc: coef[0],
        tone_power: (0..tones_hz.len())
            .map(|k| (coef[1 + 2 * k].powi(2) + coef[2 + 2 * k].powi(2)) / 2.0)
            .collect(),
        residual_power: residual / count.max(1) as f64,
    }
}

/// Gaussian elimination with partial pivoting.
#[allow(clippy::needless_range_loop)]
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for col in 0..n {
        let pivot = (col..n)
            .max_by(|i, j| a[*i][col].abs().total_cmp(&a[*j][col].abs()))
            .unwrap();
        a.swap(col, pivot);
        b.swap(col, pivot);
        if a[col][col].abs() < 1e-12 {
            continue;
        }
        for r in col + 1..n {
            let f = a[r][col] / a[col][col];
            for c in col..n {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let s: f64 = (i + 1..n).map(|j| a[i][j] * x[j]).sum();
        x[i] = if a[i][i].abs() < 1e-12 {
            0.0
        } else {
            (b[i] - s) / a[i][i]
        };
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovers_tones_dc_and_noise_floor() {
        let fs = 48_000.0;
        // Deterministic noise of known power: ±0.01 square wave, uncorrelated frequency.
        let x: Vec<f32> = (0..48_000)
            .map(|n| {
                let t = n as f64 / fs;
                let noise = if (n * 7919) % 13 < 6 { 0.01 } else { -0.01 };
                (0.1 + 0.8 * (TAU * 700.3 * t + 1.0).sin() + 0.2 * (TAU * 1900.0 * t).cos() + noise)
                    as f32
            })
            .collect();
        let fit = tone_fit(&x, fs, &[700.3, 1900.0]);
        assert!((fit.dc - 0.1).abs() < 1e-3);
        assert!((fit.tone_power[0] - 0.32).abs() < 1e-3);
        assert!((fit.tone_power[1] - 0.02).abs() < 1e-3);
        assert!((fit.residual_power - 1e-4).abs() < 2e-5);
        assert!((fit.sinad_db() - 35.3).abs() < 0.5);
    }

    #[test]
    fn fits_keyed_tones_on_their_samples_only() {
        let fs = 48_000.0;
        // A tone present only in the first half of every 1000 samples, plus a small offset.
        let on: Vec<usize> = (0..48_000).filter(|n| n % 1000 < 500).collect();
        let x: Vec<f32> = (0..48_000)
            .map(|n| {
                let t = n as f64 / fs;
                let tone = if n % 1000 < 500 {
                    0.5 * (TAU * 1000.0 * t + 0.3).sin()
                } else {
                    0.0
                };
                (0.01 + tone) as f32
            })
            .collect();
        let fit = tone_fit_at(&x, &on, fs, &[1000.0]);
        assert!((fit.tone_power[0] - 0.125).abs() < 1e-6);
        assert!(fit.residual_power < 1e-10);
        // On all the samples the pauses count as distortion.
        assert!(tone_fit(&x, fs, &[1000.0]).sinad_db() < 10.0);
        // The same samples in order give the same result as tone_fit.
        let all: Vec<usize> = (0..48_000).collect();
        let (a, b) = (
            tone_fit(&x, fs, &[1000.0]),
            tone_fit_at(&x, &all, fs, &[1000.0]),
        );
        assert_eq!(a.residual_power, b.residual_power);
    }
}
