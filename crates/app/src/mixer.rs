//! Audio mixer: sums the audio of every VFO being listened to into the single block that goes
//! to the audio device.
//!
//! No audio device dependency: this only decides which samples end up in the block.
//!
//! Every VFO resamples on its own, and noise reduction works in frames, so a VFO can give
//! fewer or more samples than the nominal block: spectral subtraction alternates between 768
//! and 1536 samples for a 1200-sample block, RNNoise between 960 and 1440. Each VFO being
//! listened to therefore goes through a queue ([`MixInput`]), started with [`CUSHION`] samples
//! of silence: the mixer takes the same nominal number of samples from each queue and the
//! differences between VFOs stay in the queues instead of becoming holes in the audio.

use std::collections::VecDeque;

/// Samples of silence a queue starts with (about 21 ms at 48 kHz): enough to absorb the frame
/// based output of noise reduction (at most 767 samples less than the nominal block).
pub const CUSHION: usize = 1024;
/// Beyond this many samples above the block, a queue is brought back to [`CUSHION`]: its VFO
/// is running ahead and the extra would only add delay.
const MAX_EXTRA: usize = 4 * CUSHION;
/// Level above which the limiter starts to bend the sum.
pub const LIMITER_KNEE: f32 = 0.8;

/// Where the mixer stops sending something to the audio device.
pub trait AudioSink {
    /// Queues a block of audio: `audio` is the sum of the channels, `difference` the difference
    /// between them sample by sample, or empty for mono audio.
    fn push(&mut self, audio: &[f32], difference: &[f32]);
}

/// Queue of the audio of one VFO towards the mixer.
#[derive(Debug, Default, Clone)]
pub struct MixInput {
    audio: VecDeque<f32>,
    difference: VecDeque<f32>,
    /// The cushion of silence is already in the queue.
    primed: bool,
}

impl MixInput {
    /// Adds a block of audio of the VFO; `difference` is its stereo difference, or empty for
    /// mono audio (shorter than `audio`, it is completed with zeros).
    pub fn feed(&mut self, audio: &[f32], difference: &[f32]) {
        if !self.primed {
            self.prime();
        }
        self.audio.extend(audio);
        let side = difference.iter().copied().chain(std::iter::repeat(0.0));
        self.difference.extend(side.take(audio.len()));
    }

    /// Empties the queue: the VFO is no longer listened to. When it comes back it starts again
    /// from the cushion of silence.
    pub fn reset(&mut self) {
        self.audio.clear();
        self.difference.clear();
        self.primed = false;
    }

    /// Samples waiting in the queue.
    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.audio.len()
    }

    /// True when no sample is waiting.
    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.audio.is_empty()
    }

    fn prime(&mut self) {
        self.audio.extend(std::iter::repeat_n(0.0, CUSHION));
        self.difference.extend(std::iter::repeat_n(0.0, CUSHION));
        self.primed = true;
    }

    /// Takes `n` samples, adding them times `volume` to `audio` and, if given, to
    /// `difference`. A queue that runs short is completed with silence and gets its cushion
    /// back; one that runs too far ahead is brought back to the cushion.
    fn take_into(
        &mut self,
        n: usize,
        volume: f32,
        audio: &mut [f32],
        difference: Option<&mut [f32]>,
    ) {
        let short = self.audio.len() < n;
        if short {
            let missing = n - self.audio.len();
            self.audio.extend(std::iter::repeat_n(0.0, missing));
            self.difference.extend(std::iter::repeat_n(0.0, missing));
        }
        for (out, sample) in audio.iter_mut().zip(self.audio.drain(..n)) {
            *out += volume * sample;
        }
        let side = self.difference.drain(..n);
        if let Some(difference) = difference {
            for (out, sample) in difference.iter_mut().zip(side) {
                *out += volume * sample;
            }
        } else {
            drop(side);
        }
        if short {
            self.prime();
        } else if self.audio.len() > CUSHION + MAX_EXTRA {
            let extra = self.audio.len() - CUSHION;
            self.audio.drain(..extra);
            self.difference.drain(..extra);
        }
    }
}

/// Sums the queues of the VFOs being listened to.
#[derive(Debug, Default)]
pub struct Mixer {
    audio: Vec<f32>,
    difference: Vec<f32>,
}

impl Mixer {
    pub fn new() -> Mixer {
        Mixer::default()
    }

    /// Takes `n` samples from each input, with its volume, and returns the mixed block: the
    /// sum and the stereo difference. The difference is there only with a single input (stereo
    /// FM of the only VFO being listened to); with more it is empty and the block is mono.
    /// Without inputs the block is `n` samples of silence. The sum goes through the soft
    /// limiter; the difference follows its gain, so the stereo image does not move.
    pub fn mix<'a>(
        &mut self,
        n: usize,
        inputs: impl IntoIterator<Item = (&'a mut MixInput, f32)>,
    ) -> (&[f32], &[f32]) {
        let mut inputs: Vec<(&mut MixInput, f32)> = inputs.into_iter().collect();
        self.audio.clear();
        self.audio.resize(n, 0.0);
        self.difference.clear();
        let stereo = inputs.len() == 1;
        if stereo {
            self.difference.resize(n, 0.0);
        }
        for (input, volume) in &mut inputs {
            let volume = volume.clamp(0.0, 1.0);
            let difference = stereo.then_some(self.difference.as_mut_slice());
            input.take_into(n, volume, &mut self.audio, difference);
        }
        for (index, sample) in self.audio.iter_mut().enumerate() {
            let limited = soft_limit(*sample);
            if stereo && *sample != 0.0 {
                self.difference[index] *= limited / *sample;
            }
            *sample = limited;
        }
        (&self.audio, &self.difference)
    }

    /// Mixes and sends the block to `sink`: a single push per block, whatever the number of
    /// inputs.
    pub fn play<'a>(
        &mut self,
        n: usize,
        inputs: impl IntoIterator<Item = (&'a mut MixInput, f32)>,
        sink: &mut impl AudioSink,
    ) {
        let (audio, difference) = self.mix(n, inputs);
        sink.push(audio, difference);
    }
}

/// Soft limiter: unchanged up to [`LIMITER_KNEE`], then bent smoothly towards 1, never above
/// (very loud sums reach it only by the rounding of `f32`). Continuous and with a continuous
/// slope at the knee, so it does not crackle.
pub fn soft_limit(sample: f32) -> f32 {
    let magnitude = sample.abs();
    if magnitude <= LIMITER_KNEE {
        return sample;
    }
    let room = 1.0 - LIMITER_KNEE;
    let bent = LIMITER_KNEE + room * ((magnitude - LIMITER_KNEE) / room).tanh();
    bent.copysign(sample)
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_dsp::AUDIO_RATE;
    use heterodyne_dsp::denoise::{NrConfig, NrMethod};
    use heterodyne_dsp::nr_stage::NrStage;

    /// Records what reaches the audio device.
    #[derive(Default)]
    struct Sink {
        pushes: Vec<(Vec<f32>, Vec<f32>)>,
    }

    impl AudioSink for Sink {
        fn push(&mut self, audio: &[f32], difference: &[f32]) {
            self.pushes.push((audio.to_vec(), difference.to_vec()));
        }
    }

    /// A queue already past its cushion: the next `mix` returns exactly `audio`.
    fn ready(audio: &[f32], difference: &[f32]) -> MixInput {
        let mut input = MixInput {
            primed: true,
            ..MixInput::default()
        };
        input.feed(audio, difference);
        input
    }

    #[test]
    fn the_difference_queue_stays_as_long_as_the_audio_queue() {
        let mut input = MixInput::default();
        input.feed(&[0.1; 10], &[0.2; 4]);
        input.feed(&[0.1; 10], &[0.2; 30]);
        assert_eq!(input.audio.len(), CUSHION + 20);
        assert_eq!(input.difference.len(), input.audio.len());
    }

    #[test]
    fn a_queue_with_exactly_one_block_is_not_short() {
        let mut input = MixInput::default();
        input.feed(&[0.1; 10], &[]);
        let mut mixer = Mixer::new();
        mixer.mix(CUSHION + 10, [(&mut input, 1.0)]);
        assert!(input.is_empty(), "nothing left, no new cushion");
    }

    #[test]
    fn the_volume_scales_the_stereo_difference_too() {
        let mut input = MixInput::default();
        input.feed(&[0.2; 8], &[0.4; 8]);
        let mut mixer = Mixer::new();
        let (audio, difference) = mixer.mix(CUSHION + 8, [(&mut input, 0.5)]);
        assert!((audio[CUSHION] - 0.1).abs() < 1e-6);
        assert!((difference[CUSHION] - 0.2).abs() < 1e-6);
    }

    #[test]
    fn the_limiter_knee_is_at_0_8() {
        assert_eq!(soft_limit(0.79), 0.79);
        assert!(soft_limit(0.9) < 0.9);
    }

    #[test]
    fn a_new_queue_starts_with_the_cushion_of_silence() {
        let mut input = MixInput::default();
        input.feed(&[0.5; 10], &[]);
        assert_eq!(input.len(), CUSHION + 10);
        let mut mixer = Mixer::new();
        let (audio, _) = mixer.mix(CUSHION + 10, [(&mut input, 1.0)]);
        assert!(audio[..CUSHION].iter().all(|&s| s == 0.0));
        assert!(audio[CUSHION..].iter().all(|&s| s == 0.5));
    }

    #[test]
    fn the_sum_adds_the_inputs_with_their_volume() {
        let mut a = ready(&[0.2, 0.1, -0.3], &[]);
        let mut b = ready(&[0.1, 0.1, 0.1], &[]);
        let mut mixer = Mixer::new();
        let (audio, difference) = mixer.mix(3, [(&mut a, 1.0), (&mut b, 0.5)]);
        let expected = [0.25, 0.15, -0.25];
        for (got, want) in audio.iter().zip(expected) {
            assert!((got - want).abs() < 1e-6, "{got} != {want}");
        }
        assert!(difference.is_empty(), "two inputs: mono");
    }

    #[test]
    fn volume_scales_and_is_clamped() {
        let mut a = ready(&[0.4; 4], &[]);
        let mut mixer = Mixer::new();
        let (audio, _) = mixer.mix(4, [(&mut a, 0.25)]);
        assert!(audio.iter().all(|&s| (s - 0.1).abs() < 1e-6));
        let mut b = ready(&[0.4; 4], &[]);
        let (audio, _) = mixer.mix(4, [(&mut b, 3.0)]);
        assert!(
            audio.iter().all(|&s| (s - 0.4).abs() < 1e-6),
            "volume above 1"
        );
        let mut c = ready(&[0.4; 4], &[]);
        let (audio, _) = mixer.mix(4, [(&mut c, -1.0)]);
        assert!(audio.iter().all(|&s| s == 0.0), "negative volume");
    }

    #[test]
    fn without_inputs_the_block_is_silence_of_the_right_length() {
        let mut mixer = Mixer::new();
        let (audio, difference) = mixer.mix(480, std::iter::empty());
        assert_eq!(audio.len(), 480);
        assert!(audio.iter().all(|&s| s == 0.0));
        assert!(difference.is_empty());
    }

    #[test]
    fn stereo_only_with_a_single_input() {
        let mut a = ready(&[0.2; 4], &[0.1; 4]);
        let mut mixer = Mixer::new();
        let (_, difference) = mixer.mix(4, [(&mut a, 1.0)]);
        assert_eq!(difference.len(), 4);
        assert!(difference.iter().all(|&s| (s - 0.1).abs() < 1e-6));

        let mut a = ready(&[0.2; 4], &[0.1; 4]);
        let mut b = ready(&[0.2; 4], &[]);
        let (_, difference) = mixer.mix(4, [(&mut a, 1.0), (&mut b, 1.0)]);
        assert!(difference.is_empty(), "two inputs, one stereo: mono");
    }

    #[test]
    fn the_limiter_keeps_the_sum_below_full_scale_and_leaves_quiet_audio_alone() {
        for x in [0.0f32, 0.3, -0.5, LIMITER_KNEE, -LIMITER_KNEE] {
            assert_eq!(soft_limit(x), x);
        }
        let mut last = LIMITER_KNEE;
        for step in 1..200 {
            let x = LIMITER_KNEE + step as f32 * 0.05;
            let y = soft_limit(x);
            assert!(
                y <= 1.0 && y >= last,
                "monotone and not above 1 at {x}: {y}"
            );
            if x <= 2.0 {
                assert!(y < 1.0 && y > last, "strictly below 1 at {x}: {y}");
            }
            assert_eq!(soft_limit(-x), -y, "symmetric");
            last = y;
        }
        // Continuous slope at the knee.
        let slope = (soft_limit(LIMITER_KNEE + 1e-3) - LIMITER_KNEE) / 1e-3;
        assert!((slope - 1.0).abs() < 0.01, "slope {slope}");

        let mut a = ready(&[0.9; 8], &[]);
        let mut b = ready(&[0.9; 8], &[]);
        let mut mixer = Mixer::new();
        let (audio, _) = mixer.mix(8, [(&mut a, 1.0), (&mut b, 1.0)]);
        assert!(audio.iter().all(|&s| s > LIMITER_KNEE && s < 1.0));
    }

    #[test]
    fn the_limiter_scales_the_difference_with_the_sum() {
        let mut a = ready(&[0.95; 4], &[0.2; 4]);
        let mut mixer = Mixer::new();
        let (audio, difference) = mixer.mix(4, [(&mut a, 1.0)]);
        let gain = audio[0] / 0.95;
        assert!(gain < 1.0);
        assert!((difference[0] - 0.2 * gain).abs() < 1e-6);
    }

    #[test]
    fn a_short_queue_is_completed_with_silence_and_gets_its_cushion_back() {
        let mut a = ready(&[0.5; 3], &[]);
        let mut mixer = Mixer::new();
        let (audio, _) = mixer.mix(5, [(&mut a, 1.0)]);
        assert_eq!(audio, &[0.5, 0.5, 0.5, 0.0, 0.0]);
        assert_eq!(a.len(), CUSHION);
    }

    #[test]
    fn a_queue_running_ahead_is_brought_back_to_the_cushion() {
        let mut a = ready(&vec![0.1; 10 + CUSHION + MAX_EXTRA + 5], &[]);
        let mut mixer = Mixer::new();
        mixer.mix(10, [(&mut a, 1.0)]);
        assert_eq!(a.len(), CUSHION);
        // Up to the limit nothing is dropped.
        let mut b = ready(&vec![0.1; 10 + CUSHION + MAX_EXTRA], &[]);
        mixer.mix(10, [(&mut b, 1.0)]);
        assert_eq!(b.len(), CUSHION + MAX_EXTRA);
    }

    #[test]
    fn one_sample_more_or_less_per_block_leaves_no_hole() {
        // Two VFOs that give 480 ± 1 samples per block, out of step: after the cushion no
        // silence enters the sum.
        let mut a = MixInput::default();
        let mut b = MixInput::default();
        let mut mixer = Mixer::new();
        let primed_blocks = CUSHION.div_ceil(480);
        for block in 0..200 {
            let na = if block % 2 == 0 { 481 } else { 479 };
            let nb = if block % 3 == 0 {
                479
            } else if block % 3 == 1 {
                481
            } else {
                480
            };
            a.feed(&vec![0.25; na], &[]);
            b.feed(&vec![0.25; nb], &[]);
            let (audio, _) = mixer.mix(480, [(&mut a, 1.0), (&mut b, 1.0)]);
            if block >= primed_blocks {
                assert!(
                    audio.iter().all(|&s| (s - 0.5).abs() < 1e-6),
                    "hole in block {block}"
                );
            }
        }
    }

    #[test]
    fn frame_based_noise_reduction_bursts_leave_no_hole_in_the_mix() {
        // Spectral subtraction (768-sample hop) and RNNoise (480-sample frames) emit a
        // variable number of samples per block; their phases differ when VFOs are added at
        // different times. With the cushion, two constant signals must still sum to a
        // constant after the initial cushion has drained.
        let emitted = |before: usize, after: usize, frame: usize| {
            after / frame * frame - before / frame * frame
        };
        for (spectral_offset, rnnoise_offset) in [(0, 0), (37, 11), (300, 250), (767, 479)] {
            let mut a = MixInput::default();
            let mut b = MixInput::default();
            let mut mixer = Mixer::new();
            let (mut fed_a, mut fed_b) = (spectral_offset, rnnoise_offset);
            for block in 0..120 {
                let next_a = fed_a + 1200;
                let next_b = fed_b + 1200;
                let na = emitted(fed_a, next_a, 768);
                let nb = emitted(fed_b, next_b, 480);
                fed_a = next_a;
                fed_b = next_b;
                a.feed(&vec![0.25; na], &[]);
                b.feed(&vec![0.25; nb], &[]);
                let (audio, _) = mixer.mix(1200, [(&mut a, 1.0), (&mut b, 1.0)]);
                if block > 0 {
                    assert!(
                        audio.iter().all(|&s| (s - 0.5).abs() < 1e-6),
                        "hole at block {block} ({na} + {nb} samples)",
                    );
                }
            }
        }
    }

    #[test]
    fn noise_reduction_switches_stay_within_the_cushion() {
        // Switching methods moves the noise reduction delay (0, 16 or 10 ms) and changes how
        // many samples come out of a block; the cushion must cover every transition.
        let spectral = NrConfig::new(NrMethod::Spectral);
        let rnnoise = NrConfig::new(NrMethod::Rnnoise);
        let input = vec![0.25; 1200];
        let configs = [Some(spectral), Some(rnnoise), None, Some(rnnoise), None];
        for start in 0..17 {
            for phase in 0..5 {
                let mut stage = NrStage::new(AUDIO_RATE, None);
                let mut queued = CUSHION;
                for block in 0..200 {
                    if block >= start && (block - start) % 17 == 0 {
                        let index = ((block - start) / 17 + phase) % configs.len();
                        stage.set(configs[index]);
                    }
                    let mut out = Vec::new();
                    stage.process(&input, &mut out);
                    queued += out.len();
                    assert!(
                        queued >= 1200,
                        "short by {} at block {block} (start {start}, phase {phase})",
                        1200 - queued,
                    );
                    queued -= 1200;
                    if queued > CUSHION + MAX_EXTRA {
                        queued = CUSHION;
                    }
                }
            }
        }
    }

    #[test]
    fn reset_empties_the_queue_and_rearms_the_cushion() {
        let mut a = ready(&[0.5; 3], &[]);
        a.reset();
        assert!(a.is_empty());
        a.feed(&[0.5; 3], &[]);
        assert_eq!(a.len(), CUSHION + 3);
    }

    #[test]
    fn play_pushes_once_per_block_whatever_the_number_of_inputs() {
        let mut sink = Sink::default();
        let mut mixer = Mixer::new();
        let mut inputs: Vec<MixInput> = (0..4).map(|_| ready(&[0.1; 6], &[])).collect();
        mixer.play(6, inputs.iter_mut().map(|i| (i, 1.0)), &mut sink);
        assert_eq!(sink.pushes.len(), 1);
        assert!((sink.pushes[0].0[0] - 0.4).abs() < 1e-6);
        mixer.play(6, std::iter::empty(), &mut sink);
        assert_eq!(sink.pushes.len(), 2);
        assert_eq!(sink.pushes[1].0, vec![0.0; 6]);
    }
}
