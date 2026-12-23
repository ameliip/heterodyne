//! Persisted application settings.
//!
//! The settings file and the recordings live next to the executable, as `heterodyne.toml` and
//! `recordings/`. A missing or unreadable file is not an error: the defaults are used.

use std::path::{Path, PathBuf};

/// Name of the settings file, resolved next to the executable.
const CONFIG_FILE: &str = "heterodyne.toml";

/// Directory containing the executable, falling back to the current directory.
pub fn app_dir() -> PathBuf {
    std::env::current_exe()
        .ok()
        .and_then(|path| path.parent().map(Path::to_path_buf))
        .unwrap_or_else(|| std::env::current_dir().unwrap_or_default())
}

/// Settings saved between runs.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct AppConfig {
    /// Legacy single-value coordinates, kept so old files still load.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub station_lat: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub station_lon: Option<f64>,
    pub station: StationConfig,
    pub source: SourceConfig,
    pub radio: RadioConfig,
    pub edacs: EdacsConfig,
    pub dmr: DmrConfig,
    pub bookmarks: Vec<Bookmark>,
}

/// Receiver station position.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct StationConfig {
    pub lat: Option<f64>,
    pub lon: Option<f64>,
}

/// Input source selected in the Radio card.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct SourceConfig {
    /// `Usb` for a local dongle, `Tcp` for an rtl_tcp endpoint.
    pub kind: String,
    pub host: String,
    pub port: String,
    pub device_index: u32,
    pub ppm: i32,
    pub agc: bool,
    pub manual_gain_db: f64,
    /// RTL-SDR sample rate in S/s, for USB and rtl_tcp; missing or invalid = the default.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sample_rate_hz: Option<f64>,
}

impl SourceConfig {
    /// The saved sample rate when the RTL2832U accepts it, otherwise the default one.
    pub fn sample_rate(&self) -> f64 {
        self.sample_rate_hz
            .and_then(|rate| heterodyne_source::check_sample_rate(rate).ok())
            .map_or(heterodyne_source::rtl_tcp::DEFAULT_SAMPLE_RATE, f64::from)
    }
}

/// Active VFO tuning and audio settings.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct RadioConfig {
    pub center_freq_hz: f64,
    pub vfo_offset_hz: f64,
    pub mode: String,
    pub bandwidth_index: usize,
    pub squelch_dbfs: Option<f64>,
    pub volume: f32,
    pub skip_silence: bool,
    /// Voice band-pass and de-emphasis; missing = on (the default for NFM and AM).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub voice_filter: Option<bool>,
    /// Automatic notch of narrow carriers in the NFM channel.
    pub auto_notch: bool,
    pub noise_blanker: bool,
    /// Noise blanker threshold in dB; missing = default.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub nb_threshold_db: Option<f64>,
    /// Noise reduction: `off`, `spectral` or `rnnoise`; missing or unknown = off.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub noise_reduction: Option<String>,
    /// Noise reduction level in dB; missing = default.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub nr_level_db: Option<f64>,
    /// Volume of the VFO in the mix, from 0 to 1 (the master is `volume`); missing = full.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub vfo_volume: Option<f32>,
    /// The VFO is muted.
    pub muted: bool,
}

/// EDACS trunk tracker settings.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct EdacsConfig {
    pub lcn_table: String,
}

/// DMR trunk tracker settings: one profile per control channel.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct DmrConfig {
    /// Per-control-channel site profiles.
    pub sites: Vec<DmrSiteConfig>,
    /// Legacy single-table fields, migrated into `sites` on load.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub channel_table: String,
    #[serde(skip_serializing_if = "is_false")]
    pub learn: bool,
}

fn is_false(value: &bool) -> bool {
    !*value
}

/// Persisted settings of one DMR control channel.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct DmrSiteConfig {
    pub name: String,
    /// Control channel frequency in Hz (0 = unbound legacy profile).
    pub control_hz: f64,
    pub color_code: Option<u8>,
    pub network: Option<u16>,
    pub site: Option<u16>,
    /// Explicit channel table text (`1=430.1000, 2=430.1125`).
    pub table: String,
    /// Automatically learned channel table text.
    pub learned: String,
    pub learn: bool,
}

/// A tuned channel saved for quick recall.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Bookmark {
    pub name: String,
    pub freq_hz: f64,
    pub mode: String,
    pub bandwidth_index: usize,
    pub group: String,
    pub squelch_dbfs: Option<f64>,
}

impl StationConfig {
    /// The position, only when both coordinates are present.
    pub fn position(&self) -> Option<(f64, f64)> {
        Some((self.lat?, self.lon?))
    }
}

impl AppConfig {
    /// Path of the settings file, next to the executable.
    pub fn path() -> PathBuf {
        app_dir().join(CONFIG_FILE)
    }

    /// Loads the settings, falling back silently to the defaults.
    pub fn load() -> Self {
        let Ok(text) = std::fs::read_to_string(Self::path()) else {
            return Self::default();
        };
        Self::parse(&text)
    }

    /// Parses and migrates a settings document.
    fn parse(text: &str) -> Self {
        let mut config: Self = toml::from_str(text).unwrap_or_default();
        config.migrate();
        config
    }

    /// Moves the legacy top-level coordinates into the `station` table.
    fn migrate(&mut self) {
        if self.station.lat.is_none() && self.station.lon.is_none() {
            self.station = StationConfig {
                lat: self.station_lat,
                lon: self.station_lon,
            };
        }
        self.station_lat = None;
        self.station_lon = None;
        if self.dmr.sites.is_empty()
            && (!self.dmr.channel_table.trim().is_empty() || self.dmr.learn)
        {
            self.dmr.sites.push(DmrSiteConfig {
                name: "DMR site".to_string(),
                control_hz: 0.0,
                table: std::mem::take(&mut self.dmr.channel_table),
                learn: self.dmr.learn,
                ..DmrSiteConfig::default()
            });
            self.dmr.learn = false;
            self.dmr.channel_table.clear();
        }
    }

    /// Writes the settings as readable TOML; a failure is not fatal for the running app.
    pub fn save(&self) {
        if let Ok(text) = toml::to_string_pretty(self) {
            let _ = std::fs::write(Self::path(), text);
        }
    }

    /// The configured station position, old or new schema, only when both coordinates are present.
    pub fn station(&self) -> Option<(f64, f64)> {
        self.station
            .position()
            .or_else(|| Some((self.station_lat?, self.station_lon?)))
    }

    /// Replaces the station position, dropping the legacy fields.
    pub fn set_station(&mut self, pos: Option<(f64, f64)>) {
        let (lat, lon) = pos.map_or((None, None), |(lat, lon)| (Some(lat), Some(lon)));
        self.station = StationConfig { lat, lon };
        self.station_lat = None;
        self.station_lon = None;
    }
}

/// Asks `ip-api.com` for the public address position through `curl`, which ships with Windows
/// and is the only HTTP client available without adding a dependency. Runs off the UI thread.
pub fn locate_station() -> Result<(f64, f64), String> {
    let output = std::process::Command::new("curl")
        .args([
            "-sS",
            "--max-time",
            "5",
            "http://ip-api.com/json/?fields=status,lat,lon",
        ])
        .output()
        .map_err(|e| format!("curl not available: {e}"))?;
    if !output.status.success() {
        return Err(format!("curl failed: {}", output.status));
    }
    let body = String::from_utf8_lossy(&output.stdout);
    let value: serde_json::Value =
        serde_json::from_str(&body).map_err(|e| format!("invalid reply: {e}"))?;
    if value.get("status").and_then(|s| s.as_str()) != Some("success") {
        return Err("location service unavailable".to_string());
    }
    let lat = value
        .get("lat")
        .and_then(|v| v.as_f64())
        .ok_or("latitude missing")?;
    let lon = value
        .get("lon")
        .and_then(|v| v.as_f64())
        .ok_or("longitude missing")?;
    Ok((lat, lon))
}

#[cfg(test)]
mod tests {
    use super::{
        AppConfig, Bookmark, DmrConfig, DmrSiteConfig, EdacsConfig, RadioConfig, SourceConfig,
        StationConfig,
    };

    fn full_config() -> AppConfig {
        AppConfig {
            station_lat: None,
            station_lon: None,
            station: StationConfig {
                lat: Some(12.3456),
                lon: Some(12.3456),
            },
            source: SourceConfig {
                kind: "Tcp".to_string(),
                host: "127.0.0.1".to_string(),
                port: "1234".to_string(),
                device_index: 2,
                ppm: -3,
                agc: false,
                manual_gain_db: 25.4,
                sample_rate_hz: Some(1_024_000.0),
            },
            radio: RadioConfig {
                center_freq_hz: 433_920_000.0,
                vfo_offset_hz: 12_500.0,
                mode: "NFM".to_string(),
                bandwidth_index: 1,
                squelch_dbfs: Some(-55.0),
                volume: 0.35,
                skip_silence: true,
                voice_filter: Some(false),
                auto_notch: true,
                noise_blanker: true,
                nb_threshold_db: Some(14.0),
                noise_reduction: Some("spectral".to_string()),
                nr_level_db: Some(22.0),
                vfo_volume: Some(0.6),
                muted: true,
            },
            edacs: EdacsConfig {
                lcn_table: "1=866.025, 2=866.0375".to_string(),
            },
            dmr: DmrConfig {
                sites: vec![DmrSiteConfig {
                    name: "Site 118".to_string(),
                    control_hz: 420_418_750.0,
                    color_code: Some(1),
                    network: Some(2),
                    site: Some(118),
                    table: "1=430.1000, 2=430.1125".to_string(),
                    learned: "3=430.1250".to_string(),
                    learn: true,
                }],
                channel_table: String::new(),
                learn: false,
            },
            bookmarks: vec![Bookmark {
                name: "Repeater".to_string(),
                freq_hz: 145_500_000.0,
                mode: "NFM".to_string(),
                bandwidth_index: 1,
                group: "VHF".to_string(),
                squelch_dbfs: Some(-60.0),
            }],
        }
    }

    #[test]
    fn round_trips_the_full_toml() {
        let config = full_config();
        let text = toml::to_string_pretty(&config).expect("serialize the config");
        let parsed = AppConfig::parse(&text);
        assert_eq!(parsed, config);
        assert!(text.contains("[station]"));
        assert!(text.contains("[source]"));
        assert!(text.contains("[radio]"));
        assert!(text.contains("[edacs]"));
        assert!(text.contains("[[dmr.sites]]"));
        assert!(text.contains("[[bookmarks]]"));
    }

    #[test]
    fn migrates_the_legacy_single_dmr_table_into_a_site_profile() {
        let text = "[dmr]\nchannel_table = \"1=430.1000\"\nlearn = true\n";
        let parsed = AppConfig::parse(text);
        assert_eq!(parsed.dmr.sites.len(), 1);
        let site = &parsed.dmr.sites[0];
        assert_eq!(site.table, "1=430.1000");
        assert!(site.learn);
        assert!(parsed.dmr.channel_table.is_empty());
        assert!(!parsed.dmr.learn);
    }

    #[test]
    fn migrates_the_legacy_station_fields() {
        let text = "station_lat = 12.3456\nstation_lon = 12.3456\n";
        let parsed = AppConfig::parse(text);
        assert_eq!(
            parsed.station,
            StationConfig {
                lat: Some(12.3456),
                lon: Some(12.3456),
            }
        );
        assert_eq!(parsed.station(), Some((12.3456, 12.3456)));
        assert_eq!(parsed.station_lat, None);
        assert_eq!(parsed.station_lon, None);
    }

    #[test]
    fn legacy_coordinates_still_work_without_migration() {
        let text = "station_lat = 12.0\nstation_lon = 12.0\n";
        let parsed: AppConfig = toml::from_str(text).expect("parse the legacy config");
        assert_eq!(parsed.station(), Some((12.0, 12.0)));
    }

    #[test]
    fn a_file_without_vfo_volume_plays_at_full_volume_unmuted() {
        let parsed = AppConfig::parse("[radio]\nmode = \"NFM\"\n");
        assert_eq!(parsed.radio.vfo_volume, None);
        assert!(!parsed.radio.muted);
    }

    #[test]
    fn a_file_without_noise_reduction_leaves_it_off() {
        let text = "[radio]\nmode = \"NFM\"\nnoise_blanker = true\n";
        let parsed = AppConfig::parse(text);
        assert_eq!(parsed.radio.noise_reduction, None);
        assert_eq!(parsed.radio.nr_level_db, None);
        // And nothing is written for it while it has never been set.
        let text = toml::to_string_pretty(&parsed).expect("serialize");
        assert!(!text.contains("noise_reduction") && !text.contains("nr_level_db"));
    }

    #[test]
    fn the_sample_rate_is_saved_and_read_back() {
        let text = toml::to_string_pretty(&full_config()).expect("serialize");
        assert!(text.contains("sample_rate_hz = 1024000.0"), "{text}");
        let parsed = AppConfig::parse(&text);
        assert_eq!(parsed.source.sample_rate(), 1_024_000.0);
    }

    #[test]
    fn a_file_without_the_sample_rate_uses_the_default() {
        let parsed = AppConfig::parse("[source]\nkind = \"Usb\"\n");
        assert_eq!(parsed.source.sample_rate_hz, None);
        assert_eq!(parsed.source.sample_rate(), 2_400_000.0);
        let text = toml::to_string_pretty(&parsed).expect("serialize");
        assert!(!text.contains("sample_rate_hz"));
    }

    #[test]
    fn an_invalid_saved_sample_rate_falls_back_to_the_default() {
        for rate in ["500000.0", "4000000.0", "-1.0"] {
            let parsed = AppConfig::parse(&format!("[source]\nsample_rate_hz = {rate}\n"));
            assert_eq!(parsed.source.sample_rate(), 2_400_000.0, "{rate}");
        }
        let parsed = AppConfig::parse("[source]\nsample_rate_hz = 250000.0\n");
        assert_eq!(parsed.source.sample_rate(), 250_000.0);
    }
}
