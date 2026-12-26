//! Reading and writing SigMF recordings (a `.sigmf-meta` + `.sigmf-data` pair).
//!
//! Supported sample types: `cf32_le`, `cu8` (native RTL-SDR format) and `ci16_le`.
//! SigMF fields not modelled explicitly are kept in `extra`.
//!
//! [`Reader`] also opens the 16-bit stereo IQ WAV recordings of SDR# and SDR++, taking the
//! center frequency from the file name (`..._450176621Hz_...`).

use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use crate::Cf32;

pub const SIGMF_VERSION: &str = "1.2.0";
pub const META_EXT: &str = "sigmf-meta";
pub const DATA_EXT: &str = "sigmf-data";

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("I/O on {path}: {source}")]
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error("invalid SigMF metadata in {path}: {source}")]
    Json {
        path: PathBuf,
        source: serde_json::Error,
    },
    #[error("unsupported SigMF sample type: {0}")]
    UnsupportedDataType(String),
    #[error("{path}: data file size is not a multiple of one sample")]
    TruncatedData { path: PathBuf },
    #[error("{path}: not an IQ WAV (stereo, 16-bit PCM)")]
    NotIqWav { path: PathBuf },
    #[error("{path}: invalid sample rate {rate}")]
    InvalidSampleRate { path: PathBuf, rate: f64 },
}

pub type Result<T> = std::result::Result<T, Error>;

/// A recording is only usable with a positive, finite sample rate: every duration and
/// frequency derived from it would otherwise be infinite or NaN.
fn check_rate(rate: f64, path: &Path) -> Result<()> {
    if rate.is_finite() && rate > 0.0 {
        Ok(())
    } else {
        Err(Error::InvalidSampleRate {
            path: path.to_path_buf(),
            rate,
        })
    }
}

fn io_err(path: &Path) -> impl FnOnce(std::io::Error) -> Error + '_ {
    move |source| Error::Io {
        path: path.to_path_buf(),
        source,
    }
}

/// Sample format in the data file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum DataType {
    /// 32-bit little-endian complex float, I and Q interleaved.
    #[default]
    #[serde(rename = "cf32_le")]
    Cf32Le,
    /// 8-bit unsigned complex, zero at 127.5.
    #[serde(rename = "cu8")]
    Cu8,
    /// 16-bit little-endian signed complex, full scale 32768 (IQ WAV files too).
    #[serde(rename = "ci16_le")]
    Ci16Le,
}

impl DataType {
    pub fn as_str(self) -> &'static str {
        match self {
            DataType::Cf32Le => "cf32_le",
            DataType::Cu8 => "cu8",
            DataType::Ci16Le => "ci16_le",
        }
    }

    pub fn parse(s: &str) -> Result<Self> {
        match s {
            "cf32_le" | "cf32" => Ok(DataType::Cf32Le),
            "cu8" => Ok(DataType::Cu8),
            "ci16_le" | "ci16" => Ok(DataType::Ci16Le),
            other => Err(Error::UnsupportedDataType(other.to_string())),
        }
    }

    /// Bytes occupied by one complex sample.
    pub fn bytes_per_sample(self) -> usize {
        match self {
            DataType::Cf32Le => 8,
            DataType::Cu8 => 2,
            DataType::Ci16Le => 4,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Global {
    #[serde(rename = "core:datatype")]
    pub datatype: String,
    #[serde(rename = "core:sample_rate")]
    pub sample_rate: f64,
    #[serde(rename = "core:version")]
    pub version: String,
    #[serde(
        rename = "core:description",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub description: Option<String>,
    #[serde(
        rename = "core:recorder",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub recorder: Option<String>,
    #[serde(rename = "core:hw", default, skip_serializing_if = "Option::is_none")]
    pub hw: Option<String>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct Capture {
    #[serde(rename = "core:sample_start")]
    pub sample_start: u64,
    /// Center frequency in Hz.
    #[serde(
        rename = "core:frequency",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub frequency: Option<f64>,
    #[serde(
        rename = "core:datetime",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub datetime: Option<String>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct Annotation {
    #[serde(rename = "core:sample_start")]
    pub sample_start: u64,
    #[serde(
        rename = "core:sample_count",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub sample_count: Option<u64>,
    /// Absolute frequency limits in Hz.
    #[serde(
        rename = "core:freq_lower_edge",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub freq_lower_edge: Option<f64>,
    #[serde(
        rename = "core:freq_upper_edge",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub freq_upper_edge: Option<f64>,
    #[serde(
        rename = "core:label",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub label: Option<String>,
    #[serde(
        rename = "core:comment",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub comment: Option<String>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Meta {
    pub global: Global,
    #[serde(default)]
    pub captures: Vec<Capture>,
    #[serde(default)]
    pub annotations: Vec<Annotation>,
}

impl Meta {
    /// Minimal metadata for a recording at a fixed center frequency.
    pub fn new(datatype: DataType, sample_rate: f64, center_freq: f64) -> Self {
        Meta {
            global: Global {
                datatype: datatype.as_str().to_string(),
                sample_rate,
                version: SIGMF_VERSION.to_string(),
                description: None,
                recorder: None,
                hw: None,
                extra: Map::new(),
            },
            captures: vec![Capture {
                sample_start: 0,
                frequency: Some(center_freq),
                ..Capture::default()
            }],
            annotations: Vec::new(),
        }
    }

    pub fn datatype(&self) -> Result<DataType> {
        DataType::parse(&self.global.datatype)
    }

    /// Center frequency of the first capture, if declared.
    pub fn center_freq(&self) -> Option<f64> {
        self.captures.first().and_then(|c| c.frequency)
    }
}

/// Whether the path is a WAV file (`.wav` extension, upper or lower case).
pub fn is_wav(path: &Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("wav"))
}

/// Derives the `(meta, data)` paths from a path with or without the SigMF extension.
pub fn recording_paths(path: &Path) -> (PathBuf, PathBuf) {
    let base = match path.extension().and_then(|e| e.to_str()) {
        Some(META_EXT) | Some(DATA_EXT) => path.with_extension(""),
        _ => path.to_path_buf(),
    };
    let with = |ext: &str| {
        let mut s = base.clone().into_os_string();
        s.push(".");
        s.push(ext);
        PathBuf::from(s)
    };
    (with(META_EXT), with(DATA_EXT))
}

/// Streaming writer: samples go to disk in blocks, the metadata at the end.
pub struct Writer {
    meta_path: PathBuf,
    data_path: PathBuf,
    datatype: DataType,
    out: BufWriter<File>,
    buf: Vec<u8>,
    samples: u64,
    clipped: u64,
}

impl Writer {
    pub fn create(path: &Path, datatype: DataType) -> Result<Self> {
        let (meta_path, data_path) = recording_paths(path);
        let file = File::create(&data_path).map_err(io_err(&data_path))?;
        Ok(Writer {
            meta_path,
            data_path,
            datatype,
            out: BufWriter::with_capacity(1 << 20, file),
            buf: Vec::new(),
            samples: 0,
            clipped: 0,
        })
    }

    pub fn write(&mut self, samples: &[Cf32]) -> Result<()> {
        self.buf.clear();
        match self.datatype {
            DataType::Cf32Le => {
                for s in samples {
                    self.buf.extend_from_slice(&s.re.to_le_bytes());
                    self.buf.extend_from_slice(&s.im.to_le_bytes());
                }
            }
            DataType::Cu8 => {
                for s in samples {
                    if s.re.abs() > 1.0 || s.im.abs() > 1.0 {
                        self.clipped += 1;
                    }
                    self.buf.push(f32_to_u8(s.re));
                    self.buf.push(f32_to_u8(s.im));
                }
            }
            DataType::Ci16Le => {
                for s in samples {
                    if s.re.abs() > 1.0 || s.im.abs() > 1.0 {
                        self.clipped += 1;
                    }
                    self.buf.extend_from_slice(&f32_to_i16(s.re).to_le_bytes());
                    self.buf.extend_from_slice(&f32_to_i16(s.im).to_le_bytes());
                }
            }
        }
        self.out
            .write_all(&self.buf)
            .map_err(io_err(&self.data_path))?;
        self.samples += samples.len() as u64;
        Ok(())
    }

    /// Samples written so far.
    pub fn samples_written(&self) -> u64 {
        self.samples
    }

    /// Out-of-range samples saturated in the conversion to `cu8` or `ci16_le`.
    pub fn clipped_samples(&self) -> u64 {
        self.clipped
    }

    pub fn data_path(&self) -> &Path {
        &self.data_path
    }

    pub fn meta_path(&self) -> &Path {
        &self.meta_path
    }

    /// Closes the data file and writes the metadata. `meta.global.datatype` is aligned with
    /// the format actually written.
    pub fn finish(mut self, mut meta: Meta) -> Result<(PathBuf, PathBuf)> {
        self.out.flush().map_err(io_err(&self.data_path))?;
        meta.global.datatype = self.datatype.as_str().to_string();
        let json = serde_json::to_string_pretty(&meta).map_err(|source| Error::Json {
            path: self.meta_path.clone(),
            source,
        })?;
        std::fs::write(&self.meta_path, json + "\n").map_err(io_err(&self.meta_path))?;
        Ok((self.meta_path, self.data_path))
    }
}

fn f32_to_u8(x: f32) -> u8 {
    (x * 127.5 + 127.5).round().clamp(0.0, 255.0) as u8
}

fn u8_to_f32(x: u8) -> f32 {
    (x as f32 - 127.5) / 127.5
}

fn f32_to_i16(x: f32) -> i16 {
    (x * 32768.0).round().clamp(-32768.0, 32767.0) as i16
}

fn i16_to_f32(lo: u8, hi: u8) -> f32 {
    f32::from(i16::from_le_bytes([lo, hi])) / 32768.0
}

/// Center frequency written in a file name as `450176621Hz`, if any.
pub fn center_from_name(name: &str) -> Option<f64> {
    let bytes = name.as_bytes();
    let mut found = None;
    let mut i = 0;
    while let Some(k) = name[i..].find("Hz") {
        let end = i + k;
        let start = bytes[..end]
            .iter()
            .rposition(|b| !b.is_ascii_digit())
            .map_or(0, |p| p + 1);
        if start < end {
            found = name[start..end].parse::<f64>().ok();
        }
        i = end + 2;
    }
    found
}

/// Position and length of the data of an IQ WAV and its sample rate.
fn wav_iq_layout(file: &mut File, path: &Path) -> Result<(u64, u64, f64)> {
    let not_iq = || Error::NotIqWav {
        path: path.to_path_buf(),
    };
    let mut head = [0u8; 12];
    file.read_exact(&mut head).map_err(|_| not_iq())?;
    if &head[..4] != b"RIFF" || &head[8..] != b"WAVE" {
        return Err(not_iq());
    }
    let mut rate = None;
    loop {
        let mut chunk = [0u8; 8];
        file.read_exact(&mut chunk).map_err(|_| not_iq())?;
        let size = u64::from(u32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]));
        match &chunk[..4] {
            b"fmt " => {
                let mut fmt = vec![0u8; size as usize];
                file.read_exact(&mut fmt).map_err(|_| not_iq())?;
                if fmt.len() < 16 {
                    return Err(not_iq());
                }
                let format = u16::from_le_bytes([fmt[0], fmt[1]]);
                let channels = u16::from_le_bytes([fmt[2], fmt[3]]);
                let bits = u16::from_le_bytes([fmt[14], fmt[15]]);
                // 1 = PCM, 0xFFFE = WAVE_FORMAT_EXTENSIBLE (with PCM inside).
                if !matches!(format, 1 | 0xFFFE) || channels != 2 || bits != 16 {
                    return Err(not_iq());
                }
                rate = Some(f64::from(u32::from_le_bytes([
                    fmt[4], fmt[5], fmt[6], fmt[7],
                ])));
                if size % 2 == 1 {
                    file.seek(SeekFrom::Current(1)).map_err(io_err(path))?;
                }
            }
            b"data" => {
                let rate = rate.ok_or_else(not_iq)?;
                let start = file.stream_position().map_err(io_err(path))?;
                let len = file.metadata().map_err(io_err(path))?.len();
                // An interrupted recorder may leave the size at zero or too
                // large: then the bytes present count.
                let size = if size == 0 {
                    len - start
                } else {
                    size.min(len - start)
                };
                return Ok((start, size, rate));
            }
            _ => {
                file.seek(SeekFrom::Current((size + size % 2) as i64))
                    .map_err(io_err(path))?;
            }
        }
    }
}

/// Streaming reader of a SigMF recording.
pub struct Reader {
    meta: Meta,
    datatype: DataType,
    data_path: PathBuf,
    input: BufReader<File>,
    buf: Vec<u8>,
    total: u64,
    position: u64,
}

impl Reader {
    /// Accepts the base path, the `.sigmf-meta` or the `.sigmf-data`, or an IQ WAV.
    pub fn open(path: &Path) -> Result<Self> {
        if is_wav(path) {
            return Self::open_wav(path);
        }
        let (meta_path, data_path) = recording_paths(path);
        let text = std::fs::read_to_string(&meta_path).map_err(io_err(&meta_path))?;
        let meta: Meta = serde_json::from_str(&text).map_err(|source| Error::Json {
            path: meta_path.clone(),
            source,
        })?;
        check_rate(meta.global.sample_rate, &meta_path)?;
        let datatype = meta.datatype()?;
        let file = File::open(&data_path).map_err(io_err(&data_path))?;
        let len = file.metadata().map_err(io_err(&data_path))?.len();
        let bps = datatype.bytes_per_sample() as u64;
        if len % bps != 0 {
            return Err(Error::TruncatedData { path: data_path });
        }
        Ok(Reader {
            meta,
            datatype,
            data_path,
            input: BufReader::with_capacity(1 << 20, file),
            buf: Vec::new(),
            total: len / bps,
            position: 0,
        })
    }

    /// 16-bit stereo IQ WAV (I on the left, Q on the right), as SDR# and SDR++ write it.
    fn open_wav(path: &Path) -> Result<Self> {
        let mut file = File::open(path).map_err(io_err(path))?;
        let (start, size, rate) = wav_iq_layout(&mut file, path)?;
        check_rate(rate, path)?;
        file.seek(SeekFrom::Start(start)).map_err(io_err(path))?;
        let datatype = DataType::Ci16Le;
        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
        let mut meta = Meta::new(datatype, rate, center_from_name(name).unwrap_or(0.0));
        if center_from_name(name).is_none() {
            meta.captures[0].frequency = None;
        }
        Ok(Reader {
            meta,
            datatype,
            data_path: path.to_path_buf(),
            input: BufReader::with_capacity(1 << 20, file),
            buf: Vec::new(),
            total: size / datatype.bytes_per_sample() as u64,
            position: 0,
        })
    }

    pub fn meta(&self) -> &Meta {
        &self.meta
    }

    pub fn datatype(&self) -> DataType {
        self.datatype
    }

    pub fn sample_rate(&self) -> f64 {
        self.meta.global.sample_rate
    }

    /// Total number of complex samples in the file.
    pub fn total_samples(&self) -> u64 {
        self.total
    }

    /// Index of the next sample to be read.
    pub fn position(&self) -> u64 {
        self.position
    }

    /// Fills `out` with the next samples. Returns how many were read; 0 at end of file.
    pub fn read(&mut self, out: &mut [Cf32]) -> Result<usize> {
        let remaining = (self.total - self.position) as usize;
        let n = out.len().min(remaining);
        if n == 0 {
            return Ok(0);
        }
        let bps = self.datatype.bytes_per_sample();
        self.buf.resize(n * bps, 0);
        self.input
            .read_exact(&mut self.buf)
            .map_err(io_err(&self.data_path))?;
        match self.datatype {
            DataType::Cf32Le => {
                for (o, c) in out.iter_mut().zip(self.buf.as_chunks::<8>().0) {
                    let re = f32::from_le_bytes([c[0], c[1], c[2], c[3]]);
                    let im = f32::from_le_bytes([c[4], c[5], c[6], c[7]]);
                    *o = Cf32::new(re, im);
                }
            }
            DataType::Cu8 => {
                for (o, c) in out.iter_mut().zip(self.buf.as_chunks::<2>().0) {
                    *o = Cf32::new(u8_to_f32(c[0]), u8_to_f32(c[1]));
                }
            }
            DataType::Ci16Le => {
                for (o, c) in out.iter_mut().zip(self.buf.as_chunks::<4>().0) {
                    *o = Cf32::new(i16_to_f32(c[0], c[1]), i16_to_f32(c[2], c[3]));
                }
            }
        }
        self.position += n as u64;
        Ok(n)
    }

    /// Reads the whole rest of the file into memory. Only for small files and tests.
    pub fn read_all(&mut self) -> Result<Vec<Cf32>> {
        let mut v = vec![Cf32::default(); (self.total - self.position) as usize];
        let mut done = 0;
        while done < v.len() {
            let n = self.read(&mut v[done..])?;
            if n == 0 {
                break;
            }
            done += n;
        }
        v.truncate(done);
        Ok(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp(n: usize) -> Vec<Cf32> {
        (0..n)
            .map(|i| Cf32::new(i as f32 / n as f32 - 0.5, 0.25 - i as f32 / n as f32))
            .collect()
    }

    #[test]
    fn paths_from_any_form() {
        let want = (
            PathBuf::from("a/b.x.sigmf-meta"),
            PathBuf::from("a/b.x.sigmf-data"),
        );
        assert_eq!(recording_paths(Path::new("a/b.x")), want);
        assert_eq!(recording_paths(Path::new("a/b.x.sigmf-meta")), want);
        assert_eq!(recording_paths(Path::new("a/b.x.sigmf-data")), want);
    }

    #[test]
    fn cf32_roundtrip_is_exact() {
        let dir = tempfile::tempdir().unwrap();
        let base = dir.path().join("rt");
        let data = ramp(10_000);
        let mut w = Writer::create(&base, DataType::Cf32Le).unwrap();
        w.write(&data[..3000]).unwrap();
        w.write(&data[3000..]).unwrap();
        let mut meta = Meta::new(DataType::Cf32Le, 250_000.0, 145.5e6);
        meta.annotations.push(Annotation {
            sample_start: 10,
            sample_count: Some(100),
            label: Some("test".into()),
            ..Annotation::default()
        });
        w.finish(meta.clone()).unwrap();

        let mut r = Reader::open(&base).unwrap();
        assert_eq!(r.meta(), &meta);
        assert_eq!(r.total_samples(), 10_000);
        assert_eq!(r.center_freq_for_test(), Some(145.5e6));
        assert_eq!(r.read_all().unwrap(), data);
        assert_eq!(r.read(&mut [Cf32::default(); 4]).unwrap(), 0);
    }

    impl Reader {
        fn center_freq_for_test(&self) -> Option<f64> {
            self.meta.center_freq()
        }
    }

    #[test]
    fn cu8_roundtrip_within_one_lsb_and_counts_clipping() {
        let dir = tempfile::tempdir().unwrap();
        let base = dir.path().join("rt8");
        let mut data = ramp(1000);
        data[0] = Cf32::new(1.5, 0.0);
        let mut w = Writer::create(&base, DataType::Cu8).unwrap();
        w.write(&data).unwrap();
        assert_eq!(w.clipped_samples(), 1);
        // The datatype in the metadata is corrected by finish().
        w.finish(Meta::new(DataType::Cf32Le, 2.4e6, 100e6)).unwrap();

        let mut r = Reader::open(&base.with_extension("sigmf-meta")).unwrap();
        assert_eq!(r.datatype(), DataType::Cu8);
        let back = r.read_all().unwrap();
        assert_eq!(back.len(), data.len());
        for (a, b) in data.iter().zip(&back).skip(1) {
            assert!((a.re - b.re).abs() <= 1.0 / 127.5 && (a.im - b.im).abs() <= 1.0 / 127.5);
        }
        assert_eq!(back[0].re, 1.0);
    }

    #[test]
    fn unknown_fields_survive() {
        let json = r#"{"global":{"core:datatype":"cu8","core:sample_rate":2400000,
            "core:version":"1.0.0","core:author":"x"},
            "captures":[{"core:sample_start":0,"core:frequency":433920000,"foo:bar":1}]}"#;
        let meta: Meta = serde_json::from_str(json).unwrap();
        assert_eq!(meta.global.extra["core:author"], "x");
        assert_eq!(meta.captures[0].extra["foo:bar"], 1);
        assert!(meta.annotations.is_empty());
        let again: Meta = serde_json::from_str(&serde_json::to_string(&meta).unwrap()).unwrap();
        assert_eq!(meta, again);
    }

    #[test]
    fn rejects_unsupported_datatype() {
        assert!(matches!(
            DataType::parse("ci8"),
            Err(Error::UnsupportedDataType(_))
        ));
    }

    #[test]
    fn ci16_roundtrip_within_one_step() {
        let dir = tempfile::tempdir().unwrap();
        let base = dir.path().join("i16");
        let data = ramp(1000);
        let mut w = Writer::create(&base, DataType::Ci16Le).unwrap();
        w.write(&data).unwrap();
        w.finish(Meta::new(DataType::Ci16Le, 48_000.0, 0.0))
            .unwrap();
        let mut r = Reader::open(&base).unwrap();
        assert_eq!(r.datatype(), DataType::Ci16Le);
        let back = r.read_all().unwrap();
        assert_eq!(back.len(), 1000);
        for (a, b) in data.iter().zip(&back) {
            assert!((a.re - b.re).abs() <= 1.0 / 32768.0 && (a.im - b.im).abs() <= 1.0 / 32768.0);
        }
    }

    #[test]
    fn center_frequency_from_file_names() {
        let name = "SDRSharp_20170212_131628Z_450176621Hz_IQ.wav";
        assert_eq!(center_from_name(name), Some(450_176_621.0));
        assert_eq!(
            center_from_name("baseband_145500000Hz_12-00-00_01-01-2024.wav"),
            Some(145_500_000.0)
        );
        assert_eq!(center_from_name("registrazione.wav"), None);
        assert_eq!(center_from_name("Hz.wav"), None);
    }

    #[test]
    fn opens_an_iq_wav_with_extra_chunks() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("SDRSharp_x_100000000Hz_IQ.WAV");
        let mut b = Vec::new();
        b.extend_from_slice(b"RIFF\0\0\0\0WAVEfmt ");
        b.extend_from_slice(&18u32.to_le_bytes());
        b.extend_from_slice(&1u16.to_le_bytes());
        b.extend_from_slice(&2u16.to_le_bytes());
        b.extend_from_slice(&39_062u32.to_le_bytes());
        b.extend_from_slice(&(39_062u32 * 4).to_le_bytes());
        b.extend_from_slice(&4u16.to_le_bytes());
        b.extend_from_slice(&16u16.to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes());
        b.extend_from_slice(b"LIST");
        b.extend_from_slice(&3u32.to_le_bytes());
        b.extend_from_slice(b"abc\0");
        b.extend_from_slice(b"data");
        b.extend_from_slice(&8u32.to_le_bytes());
        for v in [16384i16, -16384, -32768, 32767] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        std::fs::write(&path, b).unwrap();
        let mut r = Reader::open(&path).unwrap();
        assert_eq!(r.sample_rate(), 39_062.0);
        assert_eq!(r.meta().center_freq(), Some(100e6));
        assert_eq!(r.total_samples(), 2);
        let x = r.read_all().unwrap();
        assert_eq!(
            x,
            vec![Cf32::new(0.5, -0.5), Cf32::new(-1.0, 32767.0 / 32768.0)]
        );

        // A mono WAV is not an IQ file.
        let mono = dir.path().join("mono.wav");
        let mut w = crate::wav::WavWriter::create(&mono, 8000).unwrap();
        w.write(&[0.0; 4]).unwrap();
        w.finish().unwrap();
        assert!(matches!(Reader::open(&mono), Err(Error::NotIqWav { .. })));
    }

    #[test]
    fn rejects_a_recording_without_a_valid_sample_rate() {
        let dir = tempfile::tempdir().unwrap();
        for (name, rate) in [("zero", "0"), ("negative", "-48000")] {
            let base = dir.path().join(name);
            std::fs::write(base.with_extension(DATA_EXT), [0u8; 4]).unwrap();
            let json = format!(
                r#"{{"global":{{"core:datatype":"cu8","core:sample_rate":{rate},
                "core:version":"1.0.0"}},"captures":[{{"core:sample_start":0}}]}}"#
            );
            std::fs::write(base.with_extension(META_EXT), json).unwrap();
            assert!(
                matches!(Reader::open(&base), Err(Error::InvalidSampleRate { .. })),
                "{name}"
            );
        }

        let wav = dir.path().join("rate0.wav");
        let mut b = Vec::new();
        b.extend_from_slice(b"RIFF\0\0\0\0WAVEfmt ");
        b.extend_from_slice(&16u32.to_le_bytes());
        b.extend_from_slice(&1u16.to_le_bytes());
        b.extend_from_slice(&2u16.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&4u16.to_le_bytes());
        b.extend_from_slice(&16u16.to_le_bytes());
        b.extend_from_slice(b"data");
        b.extend_from_slice(&4u32.to_le_bytes());
        b.extend_from_slice(&[0u8; 4]);
        std::fs::write(&wav, b).unwrap();
        assert!(matches!(
            Reader::open(&wav),
            Err(Error::InvalidSampleRate { .. })
        ));
    }
}
