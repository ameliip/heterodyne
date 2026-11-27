//! Polyphase channelizer: splits the band into M equally spaced channels with one FFT.
//!
//! It is the block meant for trunking, where control channel and voice channels sit on a
//! regular grid: the cost per sample does not depend on how many channels are listened to.
//!
//! Critically sampled version: each channel comes out at `fs / M` and is `fs / M` wide at
//! -6 dB, so the channel edges overlap. That is fine for signals narrower than the
//! spacing; the 2x oversampled version will come when needed.

use std::sync::Arc;

use heterodyne_core::Cf32;
use rustfft::{Fft, FftPlanner};

use crate::fir::lowpass;

/// Prototype coefficients for each polyphase branch.
const TAPS_PER_CHANNEL: usize = 12;

pub struct Channelizer {
    channels: usize,
    taps: Vec<f32>,
    /// Last `M·K` samples, from the most recent to the oldest.
    history: Vec<Cf32>,
    pending: usize,
    fft: Arc<dyn Fft<f32>>,
    work: Vec<Cf32>,
}

impl Channelizer {
    pub fn new(channels: usize) -> Self {
        assert!(channels >= 2);
        let len = channels * TAPS_PER_CHANNEL;
        Channelizer {
            channels,
            taps: lowpass(len, 0.5 / channels as f64, 80.0),
            history: vec![Cf32::default(); len],
            pending: 0,
            fft: FftPlanner::new().plan_fft_inverse(channels),
            work: vec![Cf32::default(); channels],
        }
    }

    pub fn channels(&self) -> usize {
        self.channels
    }

    /// Center frequency in Hz of channel `index`, relative to the band center.
    /// Channels past the half are the negative frequencies.
    pub fn channel_freq(&self, index: usize, sample_rate: f64) -> f64 {
        let k = if index < self.channels.div_ceil(2) {
            index as f64
        } else {
            index as f64 - self.channels as f64
        };
        k * sample_rate / self.channels as f64
    }

    /// Index of the channel whose center is nearest to `offset_hz`.
    pub fn channel_for(&self, offset_hz: f64, sample_rate: f64) -> usize {
        let k = (offset_hz / sample_rate * self.channels as f64).round() as i64;
        k.rem_euclid(self.channels as i64) as usize
    }

    /// Processes a block. Every M input samples it queues to `out` a vector of M samples,
    /// one per channel: `out` is therefore a sequence of "frames" [`Self::channels`] long.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Cf32>) {
        let m = self.channels;
        let len = self.history.len();
        let mut input = input;
        while !input.is_empty() {
            let take = (m - self.pending).min(input.len());
            // Makes room at the front and inserts the new samples in reverse order.
            self.history.copy_within(0..len - take, take);
            for (i, x) in input[..take].iter().enumerate() {
                self.history[take - 1 - i] = *x;
            }
            self.pending += take;
            input = &input[take..];
            if self.pending == m {
                self.pending = 0;
                self.work.fill(Cf32::default());
                for (chunk_h, chunk_x) in
                    self.taps.chunks_exact(m).zip(self.history.chunks_exact(m))
                {
                    for ((w, h), x) in self.work.iter_mut().zip(chunk_h).zip(chunk_x) {
                        *w += *x * *h;
                    }
                }
                self.fft.process(&mut self.work);
                out.extend_from_slice(&self.work);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn channel_power_db(frames: &[Cf32], m: usize, ch: usize, skip: usize) -> f64 {
        let v: Vec<f64> = frames
            .chunks_exact(m)
            .skip(skip)
            .map(|f| f[ch].norm_sqr() as f64)
            .collect();
        10.0 * (v.iter().sum::<f64>() / v.len() as f64).max(1e-30).log10()
    }

    #[test]
    fn a_tone_lands_only_in_its_channel() {
        let (m, fs) = (16, 400_000.0); // 25 kHz channels
        for (ch, detune) in [(3usize, 0.0), (13, 2_000.0), (0, -1_500.0)] {
            let mut cz = Channelizer::new(m);
            let f = cz.channel_freq(ch, fs) + detune;
            assert_eq!(cz.channel_for(f, fs), ch);
            let x: Vec<Cf32> = (0..m * 2000)
                .map(|i| Cf32::from_polar(1.0, (TAU * f * i as f64 / fs % TAU) as f32))
                .collect();
            let mut frames = Vec::new();
            for chunk in x.chunks(1000) {
                cz.process(chunk, &mut frames);
            }
            assert_eq!(frames.len(), x.len());
            for other in 0..m {
                let p = channel_power_db(&frames, m, other, 50);
                if other == ch {
                    assert!(p.abs() < 0.1, "channel {ch}: {p} dB");
                } else {
                    assert!(p < -70.0, "tone in {ch}, leak in {other}: {p} dB");
                }
            }
            // At the output the tone sits at the offset from the channel center.
            let rate = fs / m as f64;
            let ph: f64 = frames
                .chunks_exact(m)
                .skip(50)
                .map(|f| f[ch])
                .collect::<Vec<_>>()
                .windows(2)
                .map(|w| (w[1] * w[0].conj()).arg() as f64)
                .sum::<f64>()
                / 1949.0;
            assert!((ph * rate / TAU - detune).abs() < 1.0);
        }
    }

    #[test]
    fn channel_frequencies_wrap_to_negative() {
        let cz = Channelizer::new(8);
        assert_eq!(cz.channel_freq(0, 80_000.0), 0.0);
        assert_eq!(cz.channel_freq(3, 80_000.0), 30_000.0);
        assert_eq!(cz.channel_freq(4, 80_000.0), -40_000.0);
        assert_eq!(cz.channel_freq(7, 80_000.0), -10_000.0);
        assert_eq!(cz.channel_for(-10_000.0, 80_000.0), 7);
    }
}
