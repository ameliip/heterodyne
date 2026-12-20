//! Signal processing blocks: filters, frequency conversion, resampling, demodulators,
//! channelizer and measurement tools.
//!
//! All blocks are streaming: they keep state between calls, so the result does not depend
//! on how the input is split into blocks.

pub mod agc;
pub mod channelizer;
pub mod ddc;
pub mod demod;
pub mod denoise;
pub mod fir;
pub mod measure;
pub mod modem;
pub mod nco;
pub mod notch;
pub mod nr_stage;
pub mod resample;
pub mod spectrum;
pub mod stereo;
pub mod vfo;
pub mod voice;

pub use denoise::{NrConfig, NrMethod};
pub use vfo::{Mode, Vfo, VfoConfig};
pub use voice::{NoiseBlankerConfig, VoiceConfig};

/// Sample rate of the audio output by the VFOs.
pub const AUDIO_RATE: f64 = 48_000.0;
