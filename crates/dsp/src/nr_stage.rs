//! Noise reduction that can be switched and retuned while the audio flows, for the VFO of
//! the app.
//!
//! The level changes in place ([`NoiseReducer::set_level_db`]): the noise estimate stays.
//! Changing method (off, spectral subtraction, RNNoise) changes the delay too (0, 16 or
//! 10 ms at 48 kHz): the new method is fed the last second of audio, so that it already has
//! a noise estimate and output for the instants still to be played, then the old output is
//! crossfaded into the new one over [`NR_CROSSFADE_S`]. The output stays continuous, with no
//! silence inserted: when the delay grows the stage holds back the difference once (the same
//! instants come out of both methods during the crossfade), when it shrinks it skips it.
//!
//! Off with no crossfade in progress the output is the input, sample by sample.

use std::collections::VecDeque;

use crate::denoise::{NoiseReducer, NrConfig};

/// Crossfade between the old and the new method.
pub const NR_CROSSFADE_S: f64 = 0.010;
/// Audio kept to prime a method switched on, in seconds.
pub const NR_HISTORY_S: f64 = 1.0;

/// The output of one method, as a stream of positions: position `p` of a method with delay
/// `d` is the input sample `p - d`, processed.
struct Path {
    reducer: Option<NoiseReducer>,
    /// Position of `pending[0]`.
    start: u64,
    pending: VecDeque<f32>,
}

impl Path {
    fn new(sample_rate: f64, config: Option<NrConfig>, start: u64) -> Path {
        Path {
            reducer: config.map(|c| NoiseReducer::new(sample_rate, c)),
            start,
            pending: VecDeque::new(),
        }
    }

    fn feed(&mut self, input: &[f32], scratch: &mut Vec<f32>) {
        match &mut self.reducer {
            None => self.pending.extend(input),
            Some(reducer) => {
                scratch.clear();
                reducer.process(input, scratch);
                self.pending.extend(scratch.iter());
            }
        }
    }

    /// Drops what comes before `position`, already played.
    fn skip_to(&mut self, position: u64) {
        let n = position
            .saturating_sub(self.start)
            .min(self.pending.len() as u64);
        self.pending.drain(..n as usize);
        self.start += n;
    }

    fn pop(&mut self) -> Option<f32> {
        let v = self.pending.pop_front()?;
        self.start += 1;
        Some(v)
    }

    fn lag_samples(&self) -> usize {
        self.reducer.as_ref().map_or(0, NoiseReducer::lag_samples)
    }
}

/// Switchable noise reduction on a stream of audio.
pub struct NrStage {
    sample_rate: f64,
    config: Option<NrConfig>,
    /// Last input samples, at most [`NR_HISTORY_S`].
    history: VecDeque<f32>,
    history_len: usize,
    fade_len: u64,
    /// Input samples received so far.
    received: u64,
    /// Position of the next output sample.
    emitted: u64,
    current: Path,
    /// Method fading out, and the position where its fade began.
    fading: Option<(Path, u64)>,
    scratch: Vec<f32>,
}

impl NrStage {
    /// `sample_rate` must be 48 kHz for RNNoise. `None` = off.
    pub fn new(sample_rate: f64, config: Option<NrConfig>) -> Self {
        let history_len = (NR_HISTORY_S * sample_rate).round() as usize;
        NrStage {
            sample_rate,
            config,
            history: VecDeque::with_capacity(history_len),
            history_len,
            fade_len: ((NR_CROSSFADE_S * sample_rate).round() as u64).max(1),
            received: 0,
            emitted: 0,
            current: Path::new(sample_rate, config, 0),
            fading: None,
            scratch: Vec::new(),
        }
    }

    pub fn config(&self) -> Option<NrConfig> {
        self.config
    }

    /// Applies new settings: a new level keeps the method running, a new method (or off)
    /// is crossfaded in.
    pub fn set(&mut self, config: Option<NrConfig>) {
        if config == self.config {
            return;
        }
        let same_method = matches!(
            (self.config, config),
            (Some(old), Some(new)) if old.method == new.method
        );
        self.config = config;
        if same_method {
            let level = config.expect("same method").level_db;
            if let Some(r) = &mut self.current.reducer {
                r.set_level_db(level);
            }
            return;
        }
        // The new method sees the last second, so it can give the instants still to play.
        let start = self.received - self.history.len() as u64;
        let mut path = Path::new(self.sample_rate, config, start);
        let (a, b) = self.history.as_slices();
        path.feed(a, &mut self.scratch);
        path.feed(b, &mut self.scratch);
        path.skip_to(self.emitted);
        // A switch during a crossfade drops the method that was already leaving.
        let old = std::mem::replace(&mut self.current, path);
        self.fading = Some((old, self.emitted));
    }

    /// Processes a block and appends to `out` the samples ready.
    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        self.remember(input);
        self.received += input.len() as u64;
        if self.fading.is_none() && self.current.reducer.is_none() {
            // Off: the input as it is.
            out.extend_from_slice(input);
            self.emitted += input.len() as u64;
            self.current.start = self.emitted;
            return;
        }
        self.current.feed(input, &mut self.scratch);
        self.current.skip_to(self.emitted);
        if let Some((old, fade_start)) = &mut self.fading {
            old.feed(input, &mut self.scratch);
            old.skip_to(self.emitted);
            let end = *fade_start + self.fade_len;
            while self.emitted < end {
                if self.current.start > self.emitted {
                    // The new method does not reach back this far (it cannot happen with a
                    // second of history): the old one goes on alone.
                    let Some(a) = old.pop() else { break };
                    out.push(a);
                    self.emitted += 1;
                    *fade_start = self.emitted;
                    continue;
                }
                let (Some(&a), Some(&b)) = (old.pending.front(), self.current.pending.front())
                else {
                    break;
                };
                let w = ((self.emitted - *fade_start) as f64 + 0.5) / self.fade_len as f64;
                let g = (0.5 - 0.5 * (std::f64::consts::PI * w).cos()) as f32;
                out.push((1.0 - g) * a + g * b);
                old.pop();
                self.current.pop();
                self.emitted += 1;
            }
            if self.emitted >= end {
                self.fading = None;
            } else {
                return;
            }
        }
        let n = self.current.pending.len();
        out.extend(self.current.pending.drain(..));
        self.current.start += n as u64;
        self.emitted += n as u64;
    }

    fn remember(&mut self, input: &[f32]) {
        let keep = input.len().min(self.history_len);
        let excess = (self.history.len() + keep).saturating_sub(self.history_len);
        self.history.drain(..excess);
        self.history.extend(&input[input.len() - keep..]);
    }

    /// Longest time between the last input with sound and the last output with sound, in
    /// input samples (see [`NoiseReducer::lag_samples`]); 0 when off.
    pub fn lag_samples(&self) -> usize {
        let fading = self.fading.as_ref().map_or(0, |(p, _)| p.lag_samples());
        self.current.lag_samples().max(fading)
    }

    /// Mean change of level of the method in use, in dB; `None` when off.
    pub fn attenuation_db(&self) -> Option<f64> {
        self.current
            .reducer
            .as_ref()
            .map(NoiseReducer::attenuation_db)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::denoise::{NR_LEVEL_DB, NrMethod};
    use std::f64::consts::TAU;

    const FS: f64 = 48_000.0;
    /// The app processes 25 ms blocks.
    const BLOCK: usize = 1_200;

    fn spectral(level_db: f64) -> Option<NrConfig> {
        Some(NrConfig {
            method: NrMethod::Spectral,
            level_db,
        })
    }

    fn rnnoise(level_db: f64) -> Option<NrConfig> {
        Some(NrConfig {
            method: NrMethod::Rnnoise,
            level_db,
        })
    }

    /// A tone in white noise, never silent.
    fn signal(n: usize) -> Vec<f32> {
        let mut s = 0x2545_f491_4f6c_dd1du64;
        (0..n)
            .map(|i| {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                let noise = ((s >> 40) as f32 / (1u64 << 24) as f32 - 0.5) * 0.05;
                let t = i as f64 / FS;
                // Keyed like syllables, so the noise estimate has pauses to work with.
                let on = (t / 0.5).fract() < 0.6;
                noise
                    + if on {
                        0.3 * (TAU * 900.0 * t).sin() as f32
                    } else {
                        0.0
                    }
            })
            .collect()
    }

    /// Runs the stage block by block, calling `change` before each block.
    fn run(
        start: Option<NrConfig>,
        x: &[f32],
        mut change: impl FnMut(usize, &mut NrStage),
    ) -> Vec<f32> {
        let mut stage = NrStage::new(FS, start);
        let mut y = Vec::new();
        for (i, block) in x.chunks(BLOCK).enumerate() {
            change(i, &mut stage);
            stage.process(block, &mut y);
        }
        y
    }

    #[test]
    fn off_is_the_input_itself() {
        let x = signal(48_000);
        assert_eq!(run(None, &x, |_, _| {}), x);
        // Also after a round trip through a method, once the crossfade is over.
        let y = run(None, &x, |i, s| match i {
            5 => s.set(spectral(NR_LEVEL_DB)),
            15 => s.set(None),
            _ => {}
        });
        let tail = 20 * BLOCK;
        assert_eq!(y.len(), x.len());
        assert_eq!(&y[tail..], &x[tail..]);
    }

    #[test]
    fn a_method_from_the_start_is_the_reducer_itself() {
        let x = signal(48_000);
        for config in [spectral(15.0), rnnoise(15.0)] {
            let mut reducer = NoiseReducer::new(FS, config.expect("on"));
            let mut expected = Vec::new();
            for block in x.chunks(BLOCK) {
                reducer.process(block, &mut expected);
            }
            assert_eq!(run(config, &x, |_, _| {}), expected);
        }
    }

    #[test]
    fn the_level_changes_in_place() {
        let x = signal(96_000);
        let mut reducer = NoiseReducer::new(FS, spectral(15.0).expect("on"));
        let mut expected = Vec::new();
        for (i, block) in x.chunks(BLOCK).enumerate() {
            if i == 40 {
                reducer.set_level_db(30.0);
            }
            reducer.process(block, &mut expected);
        }
        let y = run(spectral(15.0), &x, |i, s| {
            if i == 40 {
                s.set(spectral(30.0));
            }
        });
        assert_eq!(y, expected, "the noise estimate is kept");
    }

    /// Smallest RMS over 2 ms windows, from `from` on.
    fn min_rms(y: &[f32], from: usize) -> f32 {
        y[from..]
            .as_chunks::<96>()
            .0
            .iter()
            .map(|w| (w.iter().map(|v| v * v).sum::<f32>() / w.len() as f32).sqrt())
            .fold(f32::INFINITY, f32::min)
    }

    #[test]
    fn switching_method_leaves_no_hole() {
        // A steady tone with a little noise (437 Hz: the delays are not whole periods, so a
        // jump would show): any hole would show as a drop of level.
        let n = 4 * 48_000;
        let x: Vec<f32> = signal(n)
            .iter()
            .enumerate()
            .map(|(i, v)| 0.2 * (TAU * 437.0 * i as f64 / FS).sin() as f32 + 0.1 * v)
            .collect();
        let floor = min_rms(&x, 0);
        let steps = [
            (8, spectral(15.0)),
            (20, rnnoise(15.0)),
            (21, spectral(20.0)),
            (40, None),
            (52, rnnoise(10.0)),
            (70, None),
        ];
        let y = run(None, &x, |i, s| {
            for (at, config) in steps {
                if i == at {
                    s.set(config);
                }
            }
        });
        // Continuous: a steady tone ends up taken for noise and lowered by the level (at
        // most 20 dB here), but a hole would bring it to zero.
        let worst = min_rms(&y, 0);
        assert!(worst > 0.05 * floor, "level {worst} against {floor}");
        // And no clicks: the crossfade hides the jump between the two delays.
        let step = |v: &[f32]| {
            v.windows(2)
                .map(|w| (w[1] - w[0]).abs())
                .fold(0f32, f32::max)
        };
        let (sx, sy) = (step(&x), step(&y));
        assert!(sy < 2.0 * sx, "largest step {sy} against {sx}");
        // The total delay is that of the last method: off, so none.
        assert_eq!(y.len(), x.len());
        assert_eq!(&y[y.len() - BLOCK..], &x[x.len() - BLOCK..]);
    }

    #[test]
    fn the_delay_follows_the_method() {
        let x = signal(48_000);
        let len = |config| run(config, &x, |_, _| {}).len();
        assert_eq!(x.len() - len(None), 0);
        // Spectral: 768 samples of delay, output by hops of 768.
        assert!(x.len() - len(spectral(15.0)) <= 2 * 768);
        assert!(x.len() - len(rnnoise(15.0)) <= 2 * 480);
    }

    #[test]
    fn the_sound_stops_within_the_lag() {
        for config in [spectral(15.0), rnnoise(15.0)] {
            let mut stage = NrStage::new(FS, config);
            let lag = stage.lag_samples();
            let x = signal(60_000);
            let last_sound = 48_000 - 1;
            let mut fed = 0usize;
            let mut last_out_at = 0usize;
            let mut y = Vec::new();
            for block in x.chunks(BLOCK) {
                let block: Vec<f32> = block
                    .iter()
                    .enumerate()
                    .map(|(i, v)| if fed + i <= last_sound { *v } else { 0.0 })
                    .collect();
                let before = y.len();
                stage.process(&block, &mut y);
                fed += block.len();
                if y[before..].iter().any(|v| *v != 0.0) {
                    last_out_at = fed;
                }
            }
            // The block that delivers the last sound ends within the lag (and a block).
            assert!(
                last_out_at <= last_sound + 1 + lag + BLOCK,
                "{config:?}: sound until {last_out_at}, lag {lag}"
            );
            assert!(last_out_at > last_sound, "{config:?}");
        }
    }
}
