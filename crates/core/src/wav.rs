//! 16-bit WAV files, mono or stereo: enough to save and read back demodulated audio.

use std::fs::File;
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::Path;

/// Streaming writer. The header is completed by [`WavWriter::finish`].
pub struct WavWriter {
    out: BufWriter<File>,
    samples: u32,
    clipped: u64,
}

impl WavWriter {
    /// Mono file.
    pub fn create(path: &Path, sample_rate: u32) -> std::io::Result<Self> {
        Self::create_with_channels(path, sample_rate, 1)
    }

    /// Stereo file: samples are written interleaved, left and right.
    pub fn create_stereo(path: &Path, sample_rate: u32) -> std::io::Result<Self> {
        Self::create_with_channels(path, sample_rate, 2)
    }

    fn create_with_channels(path: &Path, sample_rate: u32, channels: u16) -> std::io::Result<Self> {
        let frame_bytes = 2 * channels;
        let mut out = BufWriter::new(File::create(path)?);
        out.write_all(b"RIFF\0\0\0\0WAVEfmt ")?;
        out.write_all(&16u32.to_le_bytes())?; // fmt chunk size
        out.write_all(&1u16.to_le_bytes())?; // PCM
        out.write_all(&channels.to_le_bytes())?;
        out.write_all(&sample_rate.to_le_bytes())?;
        out.write_all(&(sample_rate * u32::from(frame_bytes)).to_le_bytes())?; // bytes per second
        out.write_all(&frame_bytes.to_le_bytes())?; // bytes per sample frame
        out.write_all(&16u16.to_le_bytes())?; // bits per sample
        out.write_all(b"data\0\0\0\0")?;
        Ok(WavWriter {
            out,
            samples: 0,
            clipped: 0,
        })
    }

    /// Writes samples in [-1, 1]; out-of-range values are saturated and counted.
    pub fn write(&mut self, samples: &[f32]) -> std::io::Result<()> {
        for s in samples {
            if s.abs() > 1.0 {
                self.clipped += 1;
            }
            let v = (s.clamp(-1.0, 1.0) * 32767.0).round() as i16;
            self.out.write_all(&v.to_le_bytes())?;
        }
        self.samples += samples.len() as u32;
        Ok(())
    }

    pub fn clipped_samples(&self) -> u64 {
        self.clipped
    }

    pub fn finish(mut self) -> std::io::Result<()> {
        let data_bytes = self.samples * 2;
        self.out.seek(SeekFrom::Start(4))?;
        self.out.write_all(&(36 + data_bytes).to_le_bytes())?;
        self.out.seek(SeekFrom::Start(40))?;
        self.out.write_all(&data_bytes.to_le_bytes())?;
        self.out.flush()
    }
}

/// Reads a 16-bit PCM WAV: those of [`WavWriter`] and those of other programs (with extra
/// chunks in the header). Of a multi-channel file it keeps the first channel. Returns the
/// sample rate and the samples.
pub fn read_wav(path: &Path) -> std::io::Result<(u32, Vec<f32>)> {
    let mut bytes = Vec::new();
    File::open(path)?.read_to_end(&mut bytes)?;
    let bad = || std::io::Error::other("not a 16-bit PCM WAV");
    if bytes.len() < 12 || &bytes[..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err(bad());
    }
    let u16_at = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
    let u32_at =
        |i: usize| u32::from_le_bytes([bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]]);
    let mut format = None;
    let mut pos = 12;
    while pos + 8 <= bytes.len() {
        let size = u32_at(pos + 4) as usize;
        let body = pos + 8;
        match &bytes[pos..pos + 4] {
            b"fmt " if size >= 16 && body + 16 <= bytes.len() => {
                // 1 = PCM, 0xFFFE = WAVE_FORMAT_EXTENSIBLE.
                if !matches!(u16_at(body), 1 | 0xFFFE) || u16_at(body + 14) != 16 {
                    return Err(bad());
                }
                format = Some((u32_at(body + 4), usize::from(u16_at(body + 2)).max(1)));
            }
            b"data" => {
                let (rate, channels) = format.ok_or_else(bad)?;
                // An interrupted recorder may leave a wrong size behind.
                let end = if size == 0 {
                    bytes.len()
                } else {
                    (body + size).min(bytes.len())
                };
                let samples = bytes[body..end]
                    .chunks_exact(2 * channels)
                    .map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32767.0)
                    .collect();
                return Ok((rate, samples));
            }
            _ => {}
        }
        pos = body + size + size % 2;
    }
    Err(bad())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_and_clipping() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a.wav");
        let x: Vec<f32> = (0..1000).map(|i| (i as f32 * 0.05).sin() * 0.9).collect();
        let mut w = WavWriter::create(&path, 48_000).unwrap();
        w.write(&x[..300]).unwrap();
        w.write(&x[300..]).unwrap();
        w.write(&[1.5, -2.0]).unwrap();
        assert_eq!(w.clipped_samples(), 2);
        w.finish().unwrap();

        assert_eq!(std::fs::metadata(&path).unwrap().len(), 44 + 2 * 1002);
        let (rate, y) = read_wav(&path).unwrap();
        assert_eq!(rate, 48_000);
        assert_eq!(y.len(), 1002);
        assert!(x.iter().zip(&y).all(|(a, b)| (a - b).abs() < 1.0 / 32000.0));
        assert_eq!(&y[1000..], &[1.0, -1.0]);
    }

    #[test]
    fn stereo_header_declares_two_channels() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("s.wav");
        let mut w = WavWriter::create_stereo(&path, 48_000).unwrap();
        w.write(&[0.5, -0.5, 0.25, -0.25]).unwrap();
        w.finish().unwrap();
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(bytes.len(), 44 + 8);
        assert_eq!(&bytes[22..24], &[2, 0], "channels");
        assert_eq!(
            &bytes[28..32],
            &192_000u32.to_le_bytes(),
            "bytes per second"
        );
        assert_eq!(&bytes[32..34], &[4, 0], "bytes per frame");
        assert_eq!(&bytes[40..44], &8u32.to_le_bytes(), "data bytes");
        assert_eq!(&bytes[44..48], &[0x00, 0x40, 0x00, 0xC0]);
        // For a stereo file the left channel is read.
        let (rate, left) = read_wav(&path).unwrap();
        assert_eq!(rate, 48_000);
        assert_eq!(left.len(), 2);
        assert!((left[0] - 0.5).abs() < 1e-4 && (left[1] - 0.25).abs() < 1e-4);
    }

    #[test]
    fn reads_a_header_with_a_longer_fmt_and_extra_chunks() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("x.wav");
        let mut b = Vec::new();
        b.extend_from_slice(b"RIFF\0\0\0\0WAVEfmt ");
        b.extend_from_slice(&18u32.to_le_bytes());
        for v in [1u16, 1] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(&8000u32.to_le_bytes());
        b.extend_from_slice(&16_000u32.to_le_bytes());
        for v in [2u16, 16, 0] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(b"fact");
        b.extend_from_slice(&4u32.to_le_bytes());
        b.extend_from_slice(&[0; 4]);
        b.extend_from_slice(b"data");
        b.extend_from_slice(&4u32.to_le_bytes());
        for v in [32767i16, -32767] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        std::fs::write(&path, b).unwrap();
        assert_eq!(read_wav(&path).unwrap(), (8000, vec![1.0, -1.0]));
    }
}
