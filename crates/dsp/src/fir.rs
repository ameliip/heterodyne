//! Design of low-pass FIR filters (Kaiser window) and their streaming execution.
//!
//! Design frequencies are normalized to the sample rate (cycles per sample, from 0 to 0.5).

use std::ops::{AddAssign, Mul};

use heterodyne_core::Cf32;

/// Sample type filterable with real coefficients.
pub trait Sample: Copy + Default + AddAssign + Mul<f32, Output = Self> {}
impl Sample for f32 {}
impl Sample for Cf32 {}

/// Modified Bessel function of order zero.
fn bessel_i0(x: f64) -> f64 {
    let (mut sum, mut term, mut k) = (1.0, 1.0, 1.0);
    while term > sum * 1e-12 {
        term *= (x / (2.0 * k)).powi(2);
        sum += term;
        k += 1.0;
    }
    sum
}

/// Beta parameter of the Kaiser window for the required stopband attenuation.
pub fn kaiser_beta(atten_db: f64) -> f64 {
    if atten_db > 50.0 {
        0.1102 * (atten_db - 8.7)
    } else if atten_db >= 21.0 {
        0.5842 * (atten_db - 21.0).powf(0.4) + 0.07886 * (atten_db - 21.0)
    } else {
        0.0
    }
}

/// Number of (odd) coefficients for the given attenuation and transition band.
pub fn kaiser_len(atten_db: f64, transition: f64) -> usize {
    let n = ((atten_db - 7.95) / (14.36 * transition)).ceil().max(2.0) as usize + 1;
    n | 1
}

/// Linear-phase low-pass with unity gain at DC.
/// `cutoff` is the -6 dB point.
pub fn lowpass(num_taps: usize, cutoff: f64, atten_db: f64) -> Vec<f32> {
    assert!(num_taps >= 1 && cutoff > 0.0 && cutoff <= 0.5);
    let beta = kaiser_beta(atten_db);
    let center = (num_taps - 1) as f64 / 2.0;
    let mut taps: Vec<f64> = (0..num_taps)
        .map(|i| {
            let t = i as f64 - center;
            let x = 2.0 * cutoff * t;
            let sinc = if x == 0.0 {
                1.0
            } else {
                (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x)
            };
            let r = if center > 0.0 { t / center } else { 0.0 };
            let window = bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / bessel_i0(beta);
            2.0 * cutoff * sinc * window
        })
        .collect();
    let sum: f64 = taps.iter().sum();
    taps.iter_mut().for_each(|t| *t /= sum);
    taps.into_iter().map(|t| t as f32).collect()
}

/// Automatically sized low-pass: flat up to `pass`, attenuated from `stop`.
pub fn lowpass_auto(pass: f64, stop: f64, atten_db: f64) -> Vec<f32> {
    assert!(
        pass > 0.0 && stop > pass,
        "need 0 < pass < stop (pass={pass}, stop={stop})"
    );
    let stop = stop.min(0.5);
    lowpass(
        kaiser_len(atten_db, stop - pass),
        (pass + stop) / 2.0,
        atten_db,
    )
}

/// Duplicated circular delay line: the window of the last N samples is always contiguous.
struct Delay<T> {
    buf: Vec<T>,
    pos: usize,
    len: usize,
}

impl<T: Sample> Delay<T> {
    fn new(len: usize) -> Self {
        Delay {
            buf: vec![T::default(); len * 2],
            pos: 0,
            len,
        }
    }

    #[inline]
    fn push(&mut self, x: T) {
        self.buf[self.pos] = x;
        self.buf[self.pos + self.len] = x;
        self.pos = (self.pos + 1) % self.len;
    }

    /// Last N samples, from oldest to newest.
    #[inline]
    fn window(&self) -> &[T] {
        &self.buf[self.pos..self.pos + self.len]
    }
}

#[inline]
fn dot<T: Sample>(window: &[T], rev_taps: &[f32]) -> T {
    let mut acc = T::default();
    for (x, h) in window.iter().zip(rev_taps) {
        acc += *x * *h;
    }
    acc
}

/// Streaming FIR filter.
pub struct Fir<T> {
    rev_taps: Vec<f32>,
    delay: Delay<T>,
}

impl<T: Sample> Fir<T> {
    pub fn new(taps: &[f32]) -> Self {
        Fir {
            rev_taps: taps.iter().rev().copied().collect(),
            delay: Delay::new(taps.len()),
        }
    }

    pub fn len(&self) -> usize {
        self.rev_taps.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rev_taps.is_empty()
    }

    #[inline]
    pub fn push(&mut self, x: T) -> T {
        self.delay.push(x);
        dot(self.delay.window(), &self.rev_taps)
    }
}

/// FIR filter with integer decimation: only one output every `decim` inputs.
pub struct DecimatingFir<T> {
    rev_taps: Vec<f32>,
    delay: Delay<T>,
    decim: usize,
    count: usize,
}

impl<T: Sample> DecimatingFir<T> {
    pub fn new(taps: &[f32], decim: usize) -> Self {
        assert!(decim >= 1);
        DecimatingFir {
            rev_taps: taps.iter().rev().copied().collect(),
            delay: Delay::new(taps.len()),
            decim,
            count: 0,
        }
    }

    pub fn len(&self) -> usize {
        self.rev_taps.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rev_taps.is_empty()
    }

    #[inline]
    pub fn push(&mut self, x: T) -> Option<T> {
        self.delay.push(x);
        self.count += 1;
        if self.count == self.decim {
            self.count = 0;
            Some(dot(self.delay.window(), &self.rev_taps))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    /// Gain in dB of the filter at the normalized frequency `f`.
    fn gain_db(taps: &[f32], f: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (n, h) in taps.iter().enumerate() {
            re += *h as f64 * (TAU * f * n as f64).cos();
            im -= *h as f64 * (TAU * f * n as f64).sin();
        }
        10.0 * (re * re + im * im).log10()
    }

    #[test]
    fn lowpass_meets_its_spec() {
        let taps = lowpass_auto(0.05, 0.08, 70.0);
        assert_eq!(taps.len() % 2, 1);
        for f in [0.0, 0.02, 0.05] {
            assert!(gain_db(&taps, f).abs() < 0.05, "passband at {f}");
        }
        assert!((gain_db(&taps, 0.065) + 6.0).abs() < 0.3, "cut at -6 dB");
        for f in [0.08, 0.1, 0.25, 0.5] {
            assert!(
                gain_db(&taps, f) < -68.0,
                "stopband at {f}: {}",
                gain_db(&taps, f)
            );
        }
    }

    #[test]
    fn fir_matches_direct_convolution() {
        let taps = [0.5f32, -0.25, 0.125, 1.0];
        let x: Vec<f32> = (0..20).map(|i| (i as f32 * 0.7).sin()).collect();
        let mut fir = Fir::new(&taps);
        for n in 0..x.len() {
            let want: f32 = (0..taps.len())
                .filter(|k| *k <= n)
                .map(|k| taps[k] * x[n - k])
                .sum();
            assert!((fir.push(x[n]) - want).abs() < 1e-6);
        }
    }

    #[test]
    fn decimating_fir_equals_filter_then_drop() {
        let taps = lowpass(31, 0.1, 60.0);
        let x: Vec<Cf32> = (0..200)
            .map(|i| Cf32::new((i as f32 * 0.3).cos(), (i as f32 * 0.11).sin()))
            .collect();
        let mut full = Fir::new(&taps);
        let mut dec = DecimatingFir::new(&taps, 4);
        for (n, s) in x.iter().enumerate() {
            let y = full.push(*s);
            match dec.push(*s) {
                Some(d) => {
                    assert_eq!(n % 4, 3);
                    assert!((d - y).norm() < 1e-6);
                }
                None => assert_ne!(n % 4, 3),
            }
        }
    }
}
