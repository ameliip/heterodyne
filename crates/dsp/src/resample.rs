//! Arbitrary-ratio resampler (polyphase bank with linear interpolation between phases).

use crate::fir::lowpass;

const PHASES: usize = 64;
const BASE_TAPS_PER_PHASE: usize = 24;

/// Converts a real stream from `in_rate` to `out_rate`, for any ratio.
pub struct Resampler {
    /// Prototype sampled at `PHASES` points per input sample, plus one final zero.
    proto: Vec<f32>,
    taps: usize,
    /// Advance in input samples for every output sample.
    step: f64,
    /// Nominal advance, without adjustments.
    base_step: f64,
    /// Position of the next output in `buf` coordinates: integer part and fraction kept
    /// apart, so the result does not depend on how the input is split into blocks.
    index: usize,
    frac: f64,
    buf: Vec<f32>,
}

impl Resampler {
    pub fn new(in_rate: f64, out_rate: f64) -> Self {
        assert!(in_rate > 0.0 && out_rate > 0.0);
        let ratio = out_rate / in_rate;
        // When decimating the filter must cut at the new Nyquist and grow accordingly.
        let taps = ((BASE_TAPS_PER_PHASE as f64 / ratio.min(1.0)).ceil() as usize + 1) & !1;
        let cutoff = 0.5 * 0.92 * ratio.min(1.0) / PHASES as f64;
        let mut proto = lowpass(taps * PHASES + 1, cutoff, 80.0);
        proto.iter_mut().for_each(|h| *h *= PHASES as f32);
        proto.push(0.0);
        Resampler {
            proto,
            taps,
            step: 1.0 / ratio,
            base_step: 1.0 / ratio,
            index: taps / 2,
            frac: 0.0,
            buf: vec![0.0; taps],
        }
    }

    /// Adjusts the conversion ratio: with `factor` above 1 the output shortens (fewer
    /// samples), below 1 it lengthens. Meant for small corrections, within 1%, like those
    /// needed to follow a different clock: the filter stays the nominal one.
    /// It can be changed at every block without discontinuities.
    pub fn set_stretch(&mut self, factor: f64) {
        assert!(factor > 0.0);
        self.step = self.base_step * factor;
    }

    /// Processes a block and queues the output to `out`.
    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        self.buf.extend_from_slice(input);
        let half = self.taps / 2;
        while self.index + half < self.buf.len() {
            let frac = self.frac * PHASES as f64;
            let phase = (frac as usize).min(PHASES - 1);
            let w = (frac - phase as f64) as f32;
            let newest = self.index + half;
            let mut acc = 0.0f32;
            for j in 0..self.taps {
                let k = j * PHASES + phase;
                let h = self.proto[k] + (self.proto[k + 1] - self.proto[k]) * w;
                acc += h * self.buf[newest - j];
            }
            out.push(acc);
            self.frac += self.step;
            let whole = self.frac.floor();
            self.index += whole as usize;
            self.frac -= whole;
        }
        // Discards the input that no future output can use any more.
        let keep_from = self.index.saturating_sub(half).min(self.buf.len());
        self.buf.drain(..keep_from);
        self.index -= keep_from;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::tone_fit;
    use std::f64::consts::TAU;

    fn sine(freq: f64, fs: f64, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| (TAU * freq * i as f64 / fs).sin() as f32)
            .collect()
    }

    fn run(r: &mut Resampler, x: &[f32], chunk: usize) -> Vec<f32> {
        let mut out = Vec::new();
        for c in x.chunks(chunk) {
            r.process(c, &mut out);
        }
        out
    }

    #[test]
    fn stretch_changes_the_length_and_keeps_the_tone_clean() {
        // 48 kHz -> 96 kHz shortened by 0.5%: 0.5% fewer samples come out and the tone,
        // read back at the nominal frequency, turns out 0.5% higher.
        let x = sine(1000.0, 48_000.0, 96_000);
        let mut r = Resampler::new(48_000.0, 96_000.0);
        r.set_stretch(1.005);
        let mut y = Vec::new();
        for chunk in x.chunks(1200) {
            r.process(chunk, &mut y);
        }
        let expected = 192_000.0 / 1.005;
        assert!(
            (y.len() as f64 - expected).abs() < 100.0,
            "{} samples",
            y.len()
        );
        let fit = tone_fit(&y[9_600..], 96_000.0, &[1005.0]);
        assert!(fit.sinad_db() > 60.0, "SINAD {}", fit.sinad_db());

        // Different adjustments at every block, as a regulator does: no audible step.
        let mut r = Resampler::new(48_000.0, 48_000.0);
        let mut y = Vec::new();
        for (i, chunk) in x.chunks(1200).enumerate() {
            r.set_stretch(1.0 + 20e-6 * (i % 5) as f64);
            r.process(chunk, &mut y);
        }
        // On average the output is 40 ppm shorter, and the tone as much higher.
        let fit = tone_fit(&y[4_800..], 48_000.0, &[1000.0 * (1.0 + 40e-6)]);
        assert!(fit.sinad_db() > 45.0, "SINAD {}", fit.sinad_db());
    }

    #[test]
    fn preserves_a_tone_for_awkward_ratios() {
        for (fin, fout) in [
            (50_000.0, 48_000.0),
            (48_761.9, 48_000.0),
            (8_064.5, 48_000.0),
            (96_000.0, 48_000.0),
        ] {
            let x = sine(1000.0, fin, fin as usize);
            let y = run(&mut Resampler::new(fin, fout), &x, 1000);
            assert!(
                (y.len() as f64 - fout).abs() < 30.0,
                "{fin}->{fout}: {} samples",
                y.len()
            );
            let fit = tone_fit(&y[2000..], fout, &[1000.0]);
            assert!(
                (fit.tone_power[0] - 0.5).abs() < 0.005,
                "{fin}->{fout}: power {}",
                fit.tone_power[0]
            );
            assert!(
                fit.sinad_db() > 70.0,
                "{fin}->{fout}: SINAD {}",
                fit.sinad_db()
            );
        }
    }

    #[test]
    fn removes_what_would_alias_when_decimating() {
        let x = sine(30_000.0, 96_000.0, 96_000);
        let y = run(&mut Resampler::new(96_000.0, 48_000.0), &x, 4096);
        let power = y[1000..].iter().map(|v| (v * v) as f64).sum::<f64>() / (y.len() - 1000) as f64;
        assert!(10.0 * power.log10() < -70.0);
    }

    #[test]
    fn output_does_not_depend_on_block_size() {
        let x = sine(700.0, 50_000.0, 20_000);
        let a = run(&mut Resampler::new(50_000.0, 48_000.0), &x, 20_000);
        let b = run(&mut Resampler::new(50_000.0, 48_000.0), &x, 37);
        assert!(
            a == b,
            "different outputs: {} and {} samples",
            a.len(),
            b.len()
        );
    }
}
