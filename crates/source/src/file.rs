//! Source from a SigMF recording (or an IQ WAV from SDR# and SDR++).

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use heterodyne_core::Cf32;
use heterodyne_core::sigmf::{Reader, is_wav, recording_paths};

use crate::{Error, FULL_FREQ_RANGE_HZ, Gain, Result, Source, SourceInfo};

/// How to play back a recording.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FileOptions {
    /// At the end it starts over from the beginning, endlessly.
    pub looped: bool,
    /// Delivers samples at the pace they were recorded, as a receiver would. Without it,
    /// the file is read at full speed.
    pub realtime: bool,
}

pub struct FileSource {
    reader: Reader,
    path: PathBuf,
    options: FileOptions,
    info: SourceInfo,
    /// Real-time reference: instant of the first read and samples delivered since then.
    started: Option<Instant>,
    delivered: u64,
}

impl FileSource {
    /// Accepts the base path, the `.sigmf-meta` or the `.sigmf-data`.
    pub fn open(path: &Path, options: FileOptions) -> Result<FileSource> {
        let reader = Reader::open(path)?;
        if reader.total_samples() == 0 {
            return Err(Error::EmptyRecording(path.to_path_buf()));
        }
        let (meta, _) = recording_paths(path);
        let named = if is_wav(path) { path } else { &meta };
        let info = SourceInfo {
            name: named
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("?")
                .to_string(),
            sample_rate: reader.sample_rate(),
            center_freq: reader.meta().center_freq().unwrap_or(0.0),
            freq_range_hz: FULL_FREQ_RANGE_HZ,
            live: false,
        };
        Ok(FileSource {
            reader,
            path: path.to_path_buf(),
            options,
            info,
            started: None,
            delivered: 0,
        })
    }

    /// Number of samples in the recording.
    pub fn total_samples(&self) -> u64 {
        self.reader.total_samples()
    }

    /// Waits until the already delivered samples have "elapsed", without accumulating drift.
    fn pace(&mut self) {
        let started = *self.started.get_or_insert_with(Instant::now);
        let due = started + Duration::from_secs_f64(self.delivered as f64 / self.info.sample_rate);
        if let Some(wait) = due.checked_duration_since(Instant::now()) {
            std::thread::sleep(wait);
        }
    }
}

impl Source for FileSource {
    fn info(&self) -> &SourceInfo {
        &self.info
    }

    /// Gain has no meaning for a recorded file: accept it silently so the UI readout does
    /// not produce a control error.
    fn set_gain(&mut self, _gain: Gain) -> Result<()> {
        Ok(())
    }

    fn read(&mut self, out: &mut [Cf32]) -> Result<usize> {
        if out.is_empty() {
            return Ok(0);
        }
        if self.options.realtime {
            self.pace();
        }
        let mut n = self.reader.read(out)?;
        if n == 0 && self.options.looped {
            self.reader = Reader::open(&self.path)?;
            n = self.reader.read(out)?;
        }
        self.delivered += n as u64;
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::read_full;
    use heterodyne_core::sigmf::{DataType, Meta, Writer};

    fn recording(dir: &Path, n: usize, fs: f64) -> PathBuf {
        let base = dir.join("rec");
        let data: Vec<Cf32> = (0..n).map(|i| Cf32::new(i as f32, -(i as f32))).collect();
        let mut w = Writer::create(&base, DataType::Cf32Le).unwrap();
        w.write(&data).unwrap();
        w.finish(Meta::new(DataType::Cf32Le, fs, 145.5e6)).unwrap();
        base
    }

    #[test]
    fn reads_once_then_ends() {
        let dir = tempfile::tempdir().unwrap();
        let base = recording(dir.path(), 1000, 250_000.0);
        let mut src = FileSource::open(&base, FileOptions::default()).unwrap();
        assert_eq!(
            src.info(),
            &SourceInfo {
                name: "rec".into(),
                sample_rate: 250_000.0,
                center_freq: 145.5e6,
                freq_range_hz: FULL_FREQ_RANGE_HZ,
                live: false,
            }
        );
        let mut buf = vec![Cf32::default(); 1500];
        assert_eq!(read_full(&mut src, &mut buf).unwrap(), 1000);
        assert_eq!(buf[999], Cf32::new(999.0, -999.0));
        assert_eq!(src.read(&mut buf).unwrap(), 0);
        assert_eq!(src.dropped_samples(), 0);
        assert!(matches!(
            src.set_center_freq(100e6),
            Err(Error::Unsupported(_))
        ));
        // Gain is a no-op on files: no error, so no spurious control error in the UI.
        assert!(src.set_gain(Gain::Db(28.0)).is_ok());
        assert!(src.set_gain(Gain::Auto).is_ok());
    }

    #[test]
    fn loops_seamlessly() {
        let dir = tempfile::tempdir().unwrap();
        let base = recording(dir.path(), 1000, 250_000.0);
        let mut src = FileSource::open(
            &base,
            FileOptions {
                looped: true,
                realtime: false,
            },
        )
        .unwrap();
        let mut buf = vec![Cf32::default(); 2500];
        assert_eq!(read_full(&mut src, &mut buf).unwrap(), 2500);
        assert_eq!(buf[999].re, 999.0);
        assert_eq!(buf[1000].re, 0.0);
        assert_eq!(buf[2499].re, 499.0);
    }

    #[test]
    fn realtime_takes_as_long_as_the_signal() {
        let dir = tempfile::tempdir().unwrap();
        // 0.3 s of signal read in three blocks.
        let base = recording(dir.path(), 3000, 10_000.0);
        let mut src = FileSource::open(
            &base,
            FileOptions {
                looped: false,
                realtime: true,
            },
        )
        .unwrap();
        let mut buf = vec![Cf32::default(); 1000];
        let started = Instant::now();
        for _ in 0..3 {
            assert_eq!(read_full(&mut src, &mut buf).unwrap(), 1000);
        }
        // The third block is delivered once the first two have elapsed.
        let elapsed = started.elapsed().as_secs_f64();
        assert!((0.19..0.6).contains(&elapsed), "elapsed {elapsed} s");
    }

    #[test]
    fn empty_recording_is_rejected() {
        let dir = tempfile::tempdir().unwrap();
        let base = recording(dir.path(), 0, 250_000.0);
        assert!(matches!(
            FileSource::open(&base, FileOptions::default()),
            Err(Error::EmptyRecording(_))
        ));
    }
}
