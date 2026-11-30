//! IQ sample sources: where the wideband signal the receiver processes comes from.
//!
//! All sources are used the same way through the [`Source`] trait: a SigMF recording
//! ([`FileSource`]) or a real receiver reached through `rtl_tcp` ([`RtlTcpSource`]).

pub mod file;
pub mod queue;
pub mod rtl_tcp;
#[cfg(feature = "rtlsdr")]
pub mod rtlsdr;
mod spec;

use std::path::PathBuf;

use heterodyne_core::Cf32;

pub use file::{FileOptions, FileSource};
pub use rtl_tcp::{
    MAX_STABLE_SAMPLE_RATE, RtlTcpConfig, RtlTcpSource, SAMPLE_RATES, check_sample_rate,
    is_unstable_sample_rate,
};
pub use spec::{SourceSpec, Tuning, open};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Sigmf(#[from] heterodyne_core::sigmf::Error),
    #[error("{what}: {source}")]
    Io {
        what: String,
        source: std::io::Error,
    },
    #[error("{0}")]
    Protocol(String),
    #[error("no data from the receiver for {0:.0} seconds")]
    Stalled(f64),
    #[error("this source cannot change {0}")]
    Unsupported(&'static str),
    #[error("{0}")]
    Config(String),
    #[error("recording {0} is empty")]
    EmptyRecording(PathBuf),
}

pub type Result<T> = std::result::Result<T, Error>;

/// Frequency range assumed when a source does not advertise its own limits.
pub const DEFAULT_FREQ_RANGE_HZ: (f64, f64) = (1_000.0, 2_000_000_000.0);

/// Tuning range used when no hardware limit applies (idle engine, IQ recordings): the whole
/// spectrum a receiver can represent, so HF/MW/LW files and manual tuning are not capped.
pub const FULL_FREQ_RANGE_HZ: (f64, f64) = (1_000.0, 6_000_000_000.0);

/// Tuner gain.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Gain {
    /// Automatic tuner control.
    Auto,
    /// Manual gain in dB; the receiver picks the nearest available value.
    Db(f64),
}

impl Gain {
    /// Recognises `auto` or a number of dB, for example `28` or `19.7`.
    pub fn parse(text: &str) -> Option<Gain> {
        let t = text.trim();
        if t.eq_ignore_ascii_case("auto") {
            return Some(Gain::Auto);
        }
        let db: f64 = t.parse().ok()?;
        (db.is_finite() && (0.0..=100.0).contains(&db)).then_some(Gain::Db(db))
    }
}

/// Maximum used when the tuner scale is unknown: steps of 1 dB up to here.
const UNKNOWN_SCALE_MAX_DB: i32 = 50;

/// Next or previous gain on the tuner scale (`scale`, in ascending order). Below the
/// minimum there is automatic. A value outside the scale starts from the nearest one.
/// With an empty scale it steps by 1 dB.
pub fn step_gain(scale: &[f64], gain: Gain, steps: i32) -> Gain {
    if scale.is_empty() {
        let position = match gain {
            Gain::Auto => -1,
            Gain::Db(db) => db.round() as i32,
        };
        return match position
            .saturating_add(steps)
            .clamp(-1, UNKNOWN_SCALE_MAX_DB)
        {
            -1 => Gain::Auto,
            db => Gain::Db(f64::from(db)),
        };
    }
    // Position on the scale: -1 is automatic.
    let position = match gain {
        Gain::Auto => -1,
        Gain::Db(db) => scale
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - db).abs().total_cmp(&(b.1 - db).abs()))
            .map_or(0, |(index, _)| index as i32),
    };
    let last = scale.len() as i32 - 1;
    match position.saturating_add(steps).clamp(-1, last) {
        -1 => Gain::Auto,
        index => Gain::Db(scale[index as usize]),
    }
}

/// Description of the stream produced by a source.
#[derive(Debug, Clone, PartialEq)]
pub struct SourceInfo {
    /// Short name, suitable for the window title and for file names.
    pub name: String,
    pub sample_rate: f64,
    /// Frequency at the center of the band, in Hz.
    pub center_freq: f64,
    /// Lowest and highest frequency the source can tune, in Hz.
    pub freq_range_hz: (f64, f64),
    /// True for a receiver: samples arrive at the hardware pace and are not repeated.
    pub live: bool,
}

impl SourceInfo {
    /// Clamps `hz` to the tuning range of this source.
    pub fn clamp_freq(&self, hz: f64) -> f64 {
        hz.clamp(self.freq_range_hz.0, self.freq_range_hz.1)
    }
}

/// A source of IQ samples.
pub trait Source: Send {
    fn info(&self) -> &SourceInfo;

    /// Fills the start of `out` and returns how many samples it wrote, waiting if needed.
    /// Zero means the stream is over.
    fn read(&mut self, out: &mut [Cf32]) -> Result<usize>;

    /// Samples lost so far because the reader did not keep up with the receiver.
    fn dropped_samples(&self) -> u64 {
        0
    }

    /// True when the receiver bypasses its tuner and samples the antenna directly, so tuner
    /// gain and AGC no longer apply.
    fn is_direct_sampling(&self) -> bool {
        false
    }

    fn set_center_freq(&mut self, _hz: f64) -> Result<()> {
        Err(Error::Unsupported("the center frequency"))
    }

    fn set_gain(&mut self, _gain: Gain) -> Result<()> {
        Err(Error::Unsupported("the gain"))
    }

    /// Manual gains the tuner offers, in dB and in ascending order. Empty if the source
    /// does not know them or has no gain.
    fn gains_db(&self) -> Vec<f64> {
        Vec::new()
    }

    /// Crystal error correction, in parts per million.
    fn set_ppm(&mut self, _ppm: i32) -> Result<()> {
        Err(Error::Unsupported("the ppm correction"))
    }

    /// Changes the sample rate while the source runs; `info().sample_rate` follows it. The
    /// samples still queued at the previous rate are discarded.
    fn set_sample_rate(&mut self, _rate: f64) -> Result<()> {
        Err(Error::Unsupported("the sample rate"))
    }
}

/// Reads until `out` is full or the stream ends. Returns the samples written.
pub fn read_full(source: &mut dyn Source, out: &mut [Cf32]) -> Result<usize> {
    let mut filled = 0;
    while filled < out.len() {
        match source.read(&mut out[filled..])? {
            0 => break,
            n => filled += n,
        }
    }
    Ok(filled)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gain_parsing() {
        assert_eq!(Gain::parse("auto"), Some(Gain::Auto));
        assert_eq!(Gain::parse("AUTO"), Some(Gain::Auto));
        assert_eq!(Gain::parse("19.7"), Some(Gain::Db(19.7)));
        assert_eq!(Gain::parse("-3"), None);
        assert_eq!(Gain::parse("forte"), None);
    }

    #[test]
    fn gain_steps_along_the_tuner_scale() {
        let scale = &rtl_tcp::R820T_GAINS_DB;
        assert_eq!(step_gain(scale, Gain::Auto, 1), Gain::Db(0.0));
        assert_eq!(step_gain(scale, Gain::Auto, -1), Gain::Auto);
        assert_eq!(step_gain(scale, Gain::Db(0.0), -1), Gain::Auto);
        // A value outside the scale starts from the nearest one.
        assert_eq!(step_gain(scale, Gain::Db(8.0), 1), Gain::Db(8.7));
        assert_eq!(step_gain(scale, Gain::Db(20.0), -1), Gain::Db(16.6));
        assert_eq!(step_gain(scale, Gain::Db(49.6), 3), Gain::Db(49.6));
    }

    #[test]
    fn gain_steps_follow_the_scale_of_another_tuner() {
        // Short scale, like that of a tuner other than the R820T.
        let scale = [-1.0, 1.5, 4.0, 6.5];
        assert_eq!(step_gain(&scale, Gain::Auto, 1), Gain::Db(-1.0));
        assert_eq!(step_gain(&scale, Gain::Db(1.5), 1), Gain::Db(4.0));
        assert_eq!(step_gain(&scale, Gain::Db(6.5), 1), Gain::Db(6.5));
        assert_eq!(step_gain(&scale, Gain::Db(-1.0), -1), Gain::Auto);
    }

    #[test]
    fn gain_steps_by_one_db_without_a_scale() {
        assert_eq!(step_gain(&[], Gain::Auto, 1), Gain::Db(0.0));
        assert_eq!(step_gain(&[], Gain::Db(19.7), 1), Gain::Db(21.0));
        assert_eq!(step_gain(&[], Gain::Db(0.0), -1), Gain::Auto);
        assert_eq!(step_gain(&[], Gain::Db(50.0), 1), Gain::Db(50.0));
    }
}
