//! Wideband recording from any source to a SigMF file.
//!
//! It is the first point of contact with the hardware: besides saving the samples it says
//! whether any went missing and whether the gain is suitable.

use std::path::Path;
use std::time::Instant;

use anyhow::{Context, Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::{DataType, Meta, Writer};
use heterodyne_core::units::power_to_db;
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

const BLOCK: usize = 65_536;
/// Default duration for a receiver, which would otherwise never end.
const LIVE_DEFAULT_SECONDS: f64 = 10.0;
/// Below this fraction of the nominal rate an upstream loss is reported.
const MIN_RATE_RATIO: f64 = 0.995;

/// Statistics of the samples seen, to judge the gain.
#[derive(Default)]
struct Levels {
    samples: u64,
    power_sum: f64,
    peak: f32,
    /// Samples with I or Q at full scale of the 8-bit converter.
    saturated: u64,
}

impl Levels {
    fn add(&mut self, block: &[Cf32]) {
        for s in block {
            let top = s.re.abs().max(s.im.abs());
            self.power_sum += f64::from(s.norm_sqr());
            self.peak = self.peak.max(top);
            self.saturated += u64::from(top >= 0.999);
        }
        self.samples += block.len() as u64;
    }

    fn mean_dbfs(&self) -> f64 {
        power_to_db(self.power_sum / self.samples.max(1) as f64)
    }

    fn saturated_percent(&self) -> f64 {
        100.0 * self.saturated as f64 / self.samples.max(1) as f64
    }
}

/// Time trend of the received samples: it separates a receiver that loses samples
/// continuously from one that stops only once.
#[derive(Default)]
struct Pace {
    /// Instant (in seconds from the first read) and samples counted at every read.
    marks: Vec<(f64, u64)>,
}

impl Pace {
    fn mark(&mut self, seconds: f64, samples: u64) {
        self.marks.push((seconds, samples));
    }

    /// Samples per second from a given read on, as the slope of the line that best fits all
    /// the reads. Samples arrive in blocks, so the ratio between just two reads would be off
    /// by a whole block; the line averages the error.
    fn rate(&self, from: usize) -> Option<f64> {
        let marks = self.marks.get(from..)?;
        if marks.len() < 2 {
            return None;
        }
        let count = marks.len() as f64;
        let mean_t = marks.iter().map(|m| m.0).sum::<f64>() / count;
        let mean_n = marks.iter().map(|m| m.1 as f64).sum::<f64>() / count;
        let (mut covariance, mut variance) = (0.0, 0.0);
        for (t, n) in marks {
            covariance += (t - mean_t) * (*n as f64 - mean_n);
            variance += (t - mean_t).powi(2);
        }
        (variance > 0.0).then_some(covariance / variance)
    }

    fn overall(&self) -> Option<f64> {
        self.rate(0)
    }

    /// Rate in the second half of the recording, far from the startup.
    fn steady(&self) -> Option<f64> {
        self.rate(self.marks.len() / 2)
    }

    /// Longest wait between two consecutive reads: duration and instant at which it ended.
    fn longest_wait(&self) -> Option<(f64, f64)> {
        self.marks
            .windows(2)
            .map(|w| (w[1].0 - w[0].0, w[1].0))
            .max_by(|a, b| a.0.total_cmp(&b.0))
    }
}

pub fn record(
    spec: &SourceSpec,
    tuning: &Tuning,
    out: &Path,
    duration_s: Option<f64>,
    datatype: DataType,
) -> Result<()> {
    if duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let seconds = duration_s.or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);

    if let Some(dir) = out.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
    }
    let mut writer = Writer::create(out, datatype)?;
    println!(
        "Source     {}   {:.6} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    let gains = source.gains_db();
    if !gains.is_empty() {
        let list: Vec<String> = gains.iter().map(|db| format!("{db:.1}")).collect();
        println!(
            "Gains      {} values in dB: {}",
            gains.len(),
            list.join(" ")
        );
    }

    let mut block = vec![Cf32::default(); BLOCK];
    let mut levels = Levels::default();
    // The rate is measured from the first block that arrives: before that comes the receiver
    // startup, which discards the initial stretch and must not count as reception time.
    let mut clock: Option<Instant> = None;
    let mut pace = Pace::default();
    while wanted.is_none_or(|w| levels.samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - levels.samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        writer.write(&block[..n])?;
        levels.add(&block[..n]);
        if info.live {
            // Samples produced by the receiver, counting those discarded in reception.
            let start = *clock.get_or_insert_with(Instant::now);
            pace.mark(
                start.elapsed().as_secs_f64(),
                levels.samples + source.dropped_samples(),
            );
        }
    }
    let dropped = source.dropped_samples();

    let mut meta = Meta::new(datatype, info.sample_rate, info.center_freq);
    meta.global.recorder = Some(format!("heterodyne {}", env!("CARGO_PKG_VERSION")));
    meta.global.description = Some(format!("Recording from {}", info.name));
    let (meta_path, data_path) = writer.finish(meta)?;

    println!(
        "Samples    {} ({:.2} s of signal)",
        levels.samples,
        levels.samples as f64 / info.sample_rate
    );
    println!(
        "Level      mean {:.1} dBFS, peak {:.3}, full scale {:.3}%",
        levels.mean_dbfs(),
        levels.peak,
        levels.saturated_percent()
    );
    let mut problems = Vec::new();
    if let (Some(overall), Some(steady)) = (pace.overall(), pace.steady()) {
        let percent = |rate: f64| 100.0 * rate / info.sample_rate;
        println!(
            "Rate       {:.2}% of nominal at steady state (second half), {:.2}% over the whole \
             duration",
            percent(steady),
            percent(overall)
        );
        if let Some((wait, at)) = pace.longest_wait() {
            println!(
                "Wait       longest between two reads: {:.0} ms, at {:.2} s from the start",
                wait * 1e3,
                at
            );
        }
        println!("Dropped    {dropped} samples discarded in reception");
        if dropped > 0 {
            problems.push("this program did not keep up with the receiver".to_string());
        }
        if steady < MIN_RATE_RATIO * info.sample_rate {
            problems.push(format!(
                "at steady state fewer samples than expected arrive ({:.2}%): losses upstream, \
                 in the receiver, on USB or in rtl_tcp",
                percent(steady)
            ));
        }
    }
    if levels.saturated_percent() > 0.1 {
        problems.push("signal at full scale: lower the gain".to_string());
    }
    println!("File");
    println!("  {}", meta_path.display());
    println!("  {}", data_path.display());
    for problem in &problems {
        println!("WARNING {problem}");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pace_separates_a_single_pause_from_a_steady_shortfall() {
        // 10 s at 1000 samples per second, with a 0.3 s pause after the first second.
        let mut paused = Pace::default();
        for i in 0..=100u64 {
            let t = i as f64 * 0.1 + if i > 10 { 0.3 } else { 0.0 };
            paused.mark(t, i * 100);
        }
        assert!((paused.steady().unwrap() - 1000.0).abs() < 1e-6);
        let overall = paused.overall().unwrap();
        assert!((950.0..990.0).contains(&overall), "{overall}");
        let (wait, at) = paused.longest_wait().unwrap();
        assert!((wait - 0.4).abs() < 1e-9 && (at - 1.4).abs() < 1e-9);

        // A receiver that produces 3% fewer does so at steady state too.
        let mut slow = Pace::default();
        for i in 0..=100u64 {
            slow.mark(i as f64 * 0.1, i * 97);
        }
        assert!((slow.steady().unwrap() - 970.0).abs() < 1e-6);
        assert!(Pace::default().overall().is_none());

        // Samples delivered in blocks: two closely spaced reads every 50 ms, as with USB.
        // The real rate is 2000 per second and the measurement must not suffer from the blocks.
        let mut bursty = Pace::default();
        for i in 0..200u64 {
            bursty.mark(i as f64 * 0.05, i * 100 + 50);
            bursty.mark(i as f64 * 0.05 + 0.001, i * 100 + 100);
        }
        assert!((bursty.steady().unwrap() / 2000.0 - 1.0).abs() < 0.001);
        assert!((bursty.overall().unwrap() / 2000.0 - 1.0).abs() < 0.001);
    }

    #[test]
    fn levels_measure_power_peak_and_saturation() {
        let mut levels = Levels::default();
        levels.add(&[Cf32::new(0.5, 0.0), Cf32::new(0.0, -0.5)]);
        levels.add(&[Cf32::new(1.0, 0.1), Cf32::new(0.1, 0.1)]);
        assert_eq!(levels.samples, 4);
        assert_eq!(levels.peak, 1.0);
        assert_eq!(levels.saturated_percent(), 25.0);
        let mean = (0.25 + 0.25 + 1.01 + 0.02) / 4.0;
        assert!((levels.mean_dbfs() - power_to_db(mean)).abs() < 1e-4);
    }
}
