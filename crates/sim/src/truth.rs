//! "Ground truth": exactly what a generated file contains, in a form the tests can read.

use std::path::{Path, PathBuf};

use heterodyne_core::sigmf::{self, Annotation, Meta, Writer};
use heterodyne_core::units::power_to_db;
use serde::{Deserialize, Serialize};
use serde_json::json;

use crate::generate::generate;
use crate::scenario::{Scenario, ScenarioError};

pub const TRUTH_EXT: &str = "truth.json";
const TRUTH_FORMAT: u32 = 1;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Scenario(#[from] ScenarioError),
    #[error(transparent)]
    SigMf(#[from] sigmf::Error),
    #[error("writing {path}: {source}")]
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Truth {
    pub format: u32,
    /// The complete scenario that produced the file.
    pub scenario: Scenario,
    pub total_samples: u64,
    pub peak_amplitude: f32,
    /// Samples clipped by the conversion to an integer format (0 for `cf32_le`).
    pub clipped_samples: u64,
    pub signals: Vec<SignalTruth>,
}

/// Derived values for each signal, precomputed for the tests' convenience.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SignalTruth {
    pub label: String,
    pub modulation: String,
    /// Absolute carrier frequency in Hz.
    pub frequency_hz: f64,
    pub offset_hz: f64,
    pub level_dbfs: f64,
    pub occupied_bw_hz: f64,
    pub sample_start: u64,
    pub sample_count: u64,
    /// Ratio between carrier power and noise in the occupied band.
    /// Absent without noise or for zero-bandwidth signals.
    pub snr_db: Option<f64>,
}

impl Truth {
    pub fn new(sc: &Scenario, peak_amplitude: f32, clipped_samples: u64) -> Self {
        let total = sc.total_samples();
        let signals = sc
            .signals
            .iter()
            .map(|s| {
                let (start, end) = s.sample_range(sc.sample_rate, total);
                let bw = s.modulation.occupied_bw_hz();
                let snr_db = match sc.noise_dbfs {
                    Some(noise) if bw > 0.0 => {
                        Some(s.level_dbfs - (noise + power_to_db(bw / sc.sample_rate)))
                    }
                    _ => None,
                };
                SignalTruth {
                    label: s.label.clone(),
                    modulation: s.modulation.kind().to_string(),
                    frequency_hz: sc.center_freq + s.offset_hz,
                    offset_hz: s.offset_hz,
                    level_dbfs: s.level_dbfs,
                    occupied_bw_hz: bw,
                    sample_start: start,
                    sample_count: end - start,
                    snr_db,
                }
            })
            .collect();
        Truth {
            format: TRUTH_FORMAT,
            scenario: sc.clone(),
            total_samples: total,
            peak_amplitude,
            clipped_samples,
            signals,
        }
    }

    pub fn load(path: &Path) -> std::io::Result<Self> {
        let text = std::fs::read_to_string(path)?;
        serde_json::from_str(&text).map_err(std::io::Error::other)
    }
}

/// Path of the ground truth file associated with a recording.
pub fn truth_path(recording: &Path) -> PathBuf {
    let (meta, _) = sigmf::recording_paths(recording);
    meta.with_extension(TRUTH_EXT)
}

/// Files produced by [`write_recording`].
#[derive(Debug, Clone)]
pub struct Output {
    pub meta: PathBuf,
    pub data: PathBuf,
    pub truth_file: PathBuf,
    pub truth: Truth,
}

/// Generates the scenario in `dir` as `<name>.sigmf-meta`, `<name>.sigmf-data` and
/// `<name>.truth.json`.
pub fn write_recording(sc: &Scenario, dir: &Path) -> Result<Output, Error> {
    sc.validate()?;
    std::fs::create_dir_all(dir).map_err(|source| Error::Io {
        path: dir.to_path_buf(),
        source,
    })?;
    let base = dir.join(&sc.name);
    let mut writer = Writer::create(&base, sc.datatype)?;
    let stats = generate(sc, |block| writer.write(block).map_err(Error::from))?;
    let truth = Truth::new(sc, stats.peak_amplitude, writer.clipped_samples());

    let mut meta = Meta::new(sc.datatype, sc.sample_rate, sc.center_freq);
    meta.global.description = sc.description.clone().or_else(|| Some(sc.name.clone()));
    meta.global.recorder = Some(format!("heterodyne-sim {}", env!("CARGO_PKG_VERSION")));
    meta.global
        .extra
        .insert("heterodyne:simulated".into(), json!(true));
    meta.global
        .extra
        .insert("heterodyne:seed".into(), json!(sc.seed));
    for s in &truth.signals {
        let half = (s.occupied_bw_hz / 2.0).max(1.0);
        meta.annotations.push(Annotation {
            sample_start: s.sample_start,
            sample_count: Some(s.sample_count),
            freq_lower_edge: Some(s.frequency_hz - half),
            freq_upper_edge: Some(s.frequency_hz + half),
            label: Some(s.label.clone()),
            comment: Some(format!("{} {:.1} dBFS", s.modulation, s.level_dbfs)),
            ..Annotation::default()
        });
    }
    let (meta_path, data_path) = writer.finish(meta)?;

    let truth_file = truth_path(&base);
    let json = serde_json::to_string_pretty(&truth).expect("Truth is always serializable");
    std::fs::write(&truth_file, json + "\n").map_err(|source| Error::Io {
        path: truth_file.clone(),
        source,
    })?;
    Ok(Output {
        meta: meta_path,
        data: data_path,
        truth_file,
        truth,
    })
}
