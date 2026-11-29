//! Audio output on the system default device.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, PoisonError};

use anyhow::{Context, Result, anyhow};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use heterodyne_dsp::AUDIO_RATE;
use heterodyne_dsp::resample::Resampler;

use crate::audio_queue::AudioQueue;
use crate::mixer::AudioSink;
use crate::rate_control::RateControl;

struct Shared {
    queue: Mutex<AudioQueue>,
    /// Linear gain, stored as the bits of an f32.
    gain: AtomicU32,
    /// Set by the stream when it fails (device unplugged, driver error): from then on it
    /// plays nothing and has to be reopened.
    failed: AtomicBool,
}

/// How the audio output is performing.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AudioReport {
    /// Learned offset between the source clock and the audio device clock, in parts per
    /// million.
    pub correction_ppm: f32,
    /// Times the device ran out of audio.
    pub underruns: u64,
    /// Samples discarded because the queue was full.
    pub dropped: u64,
    /// The stream failed and plays nothing: the engine tries to reopen it.
    pub failed: bool,
}

/// Open audio stream. It must be kept alive on the thread that created it.
pub struct AudioOut {
    _stream: cpal::Stream,
    shared: Arc<Shared>,
    /// One per channel, always with the same nudge, so they stay aligned.
    resamplers: [Resampler; 2],
    /// Channels before and after resampling.
    input: [Vec<f32>; 2],
    output: [Vec<f32>; 2],
    /// Sample rate of the device.
    rate: f64,
    control: RateControl,
    report: AudioReport,
    /// Human-readable description of the device format.
    pub description: String,
}

impl AudioOut {
    pub fn open() -> Result<AudioOut> {
        let device = cpal::default_host()
            .default_output_device()
            .ok_or_else(|| anyhow!("no default audio output device"))?;
        let supported = device
            .default_output_config()
            .context("audio device format")?;
        let format = supported.sample_format();
        let config: cpal::StreamConfig = supported.into();
        let rate = config.sample_rate;
        let channels = config.channels as usize;

        let shared = Arc::new(Shared {
            queue: Mutex::new(AudioQueue::new(rate)),
            gain: AtomicU32::new(0f32.to_bits()),
            failed: AtomicBool::new(false),
        });
        let stream = match format {
            cpal::SampleFormat::F32 => build::<f32>(&device, &config, channels, shared.clone()),
            cpal::SampleFormat::I16 => build::<i16>(&device, &config, channels, shared.clone()),
            cpal::SampleFormat::U16 => build::<u16>(&device, &config, channels, shared.clone()),
            other => Err(anyhow!("unsupported audio format: {other:?}")),
        }?;
        stream.play().context("starting the audio stream")?;

        Ok(AudioOut {
            _stream: stream,
            shared,
            // Always present, even at equal rates: they are what follows the device
            // clock.
            resamplers: [
                Resampler::new(AUDIO_RATE, rate as f64),
                Resampler::new(AUDIO_RATE, rate as f64),
            ],
            input: [Vec::new(), Vec::new()],
            output: [Vec::new(), Vec::new()],
            rate: rate as f64,
            control: RateControl::new(),
            report: AudioReport::default(),
            description: format!("{rate} Hz, {channels} channels"),
        })
    }

    /// Linear volume from 0 to 1.
    pub fn set_volume(&self, volume: f32) {
        self.shared
            .gain
            .store(volume.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    }

    /// Queues audio at 48 kHz, adjusting its duration by a tiny amount so that the queue
    /// towards the device stays at a constant level.
    ///
    /// `audio` is the sum of the channels (mono); `difference` is their difference, sample by
    /// sample, or empty for mono audio: left = sum + difference, right = sum - difference.
    pub fn push(&mut self, audio: &[f32], difference: &[f32]) {
        let [left, right] = &mut self.input;
        left.clear();
        right.clear();
        let difference = difference.iter().copied().chain(std::iter::repeat(0.0));
        for (mono, side) in audio.iter().zip(difference) {
            left.push(mono + side);
            right.push(mono - side);
        }
        for ((resampler, input), output) in self
            .resamplers
            .iter_mut()
            .zip(&self.input)
            .zip(&mut self.output)
        {
            output.clear();
            resampler.process(input, output);
        }
        // A panic while holding the lock leaves only samples behind: playback goes on.
        let mut queue = self
            .shared
            .queue
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        queue.push(&self.output[0], &self.output[1]);
        let (fill, primed) = (queue.len(), queue.is_primed());
        let (underruns, dropped) = (queue.underruns, queue.dropped);
        drop(queue);

        if underruns != self.report.underruns || dropped != self.report.dropped {
            // An underrun or an overflow: the level jumped, it is not drift.
            self.control.restart();
        } else if primed {
            self.control
                .update(fill as f64 / self.rate, audio.len() as f64 / AUDIO_RATE);
        }
        let correction = self.control.correction();
        for resampler in &mut self.resamplers {
            resampler.set_stretch(1.0 + correction);
        }
        self.report = AudioReport {
            correction_ppm: (self.control.learned_offset() * 1e6) as f32,
            underruns,
            dropped,
            failed: false,
        };
    }

    /// True when the stream reported an error and no longer plays.
    pub fn failed(&self) -> bool {
        self.shared.failed.load(Ordering::Relaxed)
    }

    pub fn report(&self) -> AudioReport {
        AudioReport {
            failed: self.failed(),
            ..self.report
        }
    }
}

impl AudioSink for AudioOut {
    fn push(&mut self, audio: &[f32], difference: &[f32]) {
        AudioOut::push(self, audio, difference);
    }
}

fn build<T>(
    device: &cpal::Device,
    config: &cpal::StreamConfig,
    channels: usize,
    shared: Arc<Shared>,
) -> Result<cpal::Stream>
where
    T: cpal::SizedSample + cpal::FromSample<f32>,
{
    let errors = shared.clone();
    let stream = device.build_output_stream(
        *config,
        move |data: &mut [T], _: &cpal::OutputCallbackInfo| {
            let gain = f32::from_bits(shared.gain.load(Ordering::Relaxed));
            let mut queue = shared.queue.lock().unwrap_or_else(PoisonError::into_inner);
            let silence = T::from_sample(0.0f32);
            for frame in data.chunks_mut(channels) {
                let [left, right] = queue.pop();
                let level = |sample: f32| T::from_sample((sample * gain).clamp(-1.0, 1.0));
                if channels == 1 {
                    frame[0] = level((left + right) / 2.0);
                    continue;
                }
                // Only the two front channels: on multichannel devices the others
                // (center, subwoofer, surround) stay silent.
                for (index, out) in frame.iter_mut().enumerate() {
                    *out = match index {
                        0 => level(left),
                        1 => level(right),
                        _ => silence,
                    };
                }
            }
        },
        move |error: cpal::Error| {
            if is_fatal(error.kind()) {
                errors.failed.store(true, Ordering::Relaxed);
            }
        },
        None,
    )?;
    Ok(stream)
}

/// True for the stream errors after which nothing more is played. Underruns, a refused
/// real-time priority and a route the backend already followed are only warnings: the
/// stream keeps playing, and reopening it would just cut the audio.
fn is_fatal(kind: cpal::ErrorKind) -> bool {
    !matches!(
        kind,
        cpal::ErrorKind::Xrun | cpal::ErrorKind::RealtimeDenied | cpal::ErrorKind::DeviceChanged
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_real_failures_mark_the_stream_as_failed() {
        assert!(!is_fatal(cpal::ErrorKind::Xrun));
        assert!(!is_fatal(cpal::ErrorKind::RealtimeDenied));
        assert!(!is_fatal(cpal::ErrorKind::DeviceChanged));
        assert!(is_fatal(cpal::ErrorKind::DeviceNotAvailable));
        assert!(is_fatal(cpal::ErrorKind::StreamInvalidated));
        assert!(is_fatal(cpal::ErrorKind::BackendError));
    }
}
