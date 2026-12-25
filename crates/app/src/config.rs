//! Persisted application settings and per-user data locations.
//!
//! The settings file, logs and recordings live in platform-specific user directories:
//! on macOS `~/Library/Application Support/Heterodyne` and `~/Library/Logs/Heterodyne`,
//! on Windows `%APPDATA%\Heterodyne` for settings and logs and
//! `%LOCALAPPDATA%\Heterodyne\recordings` for recordings. Older files next to the executable
//! are migrated once. A missing or unreadable settings file is not an error: the defaults are
//! used.

use std::path::{Path, PathBuf};

/// Name of the settings file.
const CONFIG_FILE: &str = "heterodyne.toml";

/// Name of the startup error log.
pub const ERROR_LOG: &str = "heterodyne-app.log";

/// Directory containing the executable, falling back to the current directory.
/// Only used as the source of legacy files from older versions.
pub fn app_dir() -> PathBuf {
    std::env::current_exe()
        .ok()
        .and_then(|path| path.parent().map(Path::to_path_buf))
        .unwrap_or_else(|| std::env::current_dir().unwrap_or_default())
}

/// Operating system layout families for [`Paths`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Platform {
    MacOs,
    Windows,
    Other,
}

impl Platform {
    fn current() -> Self {
        if cfg!(target_os = "macos") {
            Self::MacOs
        } else if cfg!(target_os = "windows") {
            Self::Windows
        } else {
            Self::Other
        }
    }
}

/// Per-user directories used by the application.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Paths {
    pub config_dir: PathBuf,
    pub log_dir: PathBuf,
    pub recordings_dir: PathBuf,
}

fn env_path(name: &str) -> Option<PathBuf> {
    std::env::var_os(name)
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
}

impl Paths {
    pub fn new(
        config_dir: impl Into<PathBuf>,
        log_dir: impl Into<PathBuf>,
        recordings_dir: impl Into<PathBuf>,
    ) -> Self {
        Self {
            config_dir: config_dir.into(),
            log_dir: log_dir.into(),
            recordings_dir: recordings_dir.into(),
        }
    }

    /// Paths of the current platform and user.
    pub fn platform() -> Self {
        let platform = Platform::current();
        let home = env_path("HOME")
            .or_else(|| env_path("USERPROFILE"))
            .unwrap_or_else(|| std::env::current_dir().unwrap_or_default());
        Self::for_platform(
            platform,
            &home,
            env_path("APPDATA").as_deref(),
            env_path("LOCALAPPDATA").as_deref(),
        )
    }

    /// Pure layout function: maps the platform's standard roots to the app directories.
    /// `localappdata` is used on Windows so recordings stay outside the protected Documents
    /// folder (Controlled Folder Access can block unsigned applications from writing there).
    pub fn for_platform(
        platform: Platform,
        home: &Path,
        appdata: Option<&Path>,
        localappdata: Option<&Path>,
    ) -> Self {
        match platform {
            Platform::MacOs => {
                let config_dir = home
                    .join("Library")
                    .join("Application Support")
                    .join("Heterodyne");
                let log_dir = home.join("Library").join("Logs").join("Heterodyne");
                let recordings_dir = config_dir.join("recordings");
                Self::new(config_dir, log_dir, recordings_dir)
            }
            Platform::Windows => {
                let config_dir = appdata
                    .map(Path::to_path_buf)
                    .unwrap_or_else(|| home.join("AppData").join("Roaming"))
                    .join("Heterodyne");
                let localappdata = localappdata
                    .map(Path::to_path_buf)
                    .unwrap_or_else(|| home.join("AppData").join("Local"));
                let recordings_dir = localappdata.join("Heterodyne").join("recordings");
                Self::new(config_dir.clone(), config_dir, recordings_dir)
            }
            Platform::Other => {
                let config_dir = env_path("XDG_CONFIG_HOME")
                    .map(|dir| dir.join("Heterodyne"))
                    .unwrap_or_else(|| home.join(".config").join("Heterodyne"));
                let log_dir = config_dir.join("logs");
                let recordings_dir = env_path("XDG_DATA_HOME")
                    .map(|dir| dir.join("Heterodyne").join("recordings"))
                    .unwrap_or_else(|| {
                        home.join(".local")
                            .join("share")
                            .join("Heterodyne")
                            .join("recordings")
                    });
                Self::new(config_dir, log_dir, recordings_dir)
            }
        }
    }

    /// Path of the settings file.
    pub fn config_file(&self) -> PathBuf {
        self.config_dir.join(CONFIG_FILE)
    }

    /// Path of the startup error log.
    pub fn error_log(&self) -> PathBuf {
        self.log_dir.join(ERROR_LOG)
    }

    /// Creates the settings and log directories.
    pub fn ensure_dirs(&self) -> std::io::Result<()> {
        std::fs::create_dir_all(&self.config_dir)?;
        std::fs::create_dir_all(&self.log_dir)?;
        Ok(())
    }

    /// Moves settings, recordings and event logs left next to the executable by older versions
    /// into the per-user directories. Existing files in the new locations are never overwritten.
    pub fn migrate_legacy(&self, legacy_app_dir: &Path) {
        let legacy_config = legacy_app_dir.join(CONFIG_FILE);
        let config_file = self.config_file();
        if !config_file.exists() && legacy_config.is_file() {
            if let Some(parent) = config_file.parent() {
                let _ = std::fs::create_dir_all(parent);
            }
            let _ = std::fs::copy(&legacy_config, &config_file);
        }
        let legacy_recordings = legacy_app_dir.join("recordings");
        if !legacy_recordings.is_dir() {
            return;
        }
        // Event logs used to share the recordings directory; they now belong in the log dir.
        if let Ok(entries) = std::fs::read_dir(&legacy_recordings) {
            let _ = std::fs::create_dir_all(&self.log_dir);
            for entry in entries.flatten() {
                let name = entry.file_name();
                let name_text = name.to_string_lossy();
                if name_text.starts_with("events-")
                    && name_text.ends_with(".log")
                    && entry.path().is_file()
                {
                    let destination = self.log_dir.join(&name);
                    if !destination.exists() && std::fs::rename(entry.path(), &destination).is_err()
                    {
                        let _ = std::fs::copy(entry.path(), &destination);
                    }
                }
            }
        }
        if !self.recordings_dir.exists() {
            if let Some(parent) = self.recordings_dir.parent() {
                let _ = std::fs::create_dir_all(parent);
            }
            if std::fs::rename(&legacy_recordings, &self.recordings_dir).is_err() {
                let _ = copy_dir_all(&legacy_recordings, &self.recordings_dir);
            }
        }
    }
}

fn copy_dir_all(source: &Path, destination: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(destination)?;
    for entry in std::fs::read_dir(source)? {
        let entry = entry?;
        let target = destination.join(entry.file_name());
        if entry.file_type()?.is_dir() {
            copy_dir_all(&entry.path(), &target)?;
        } else {
            std::fs::copy(entry.path(), &target)?;
        }
    }
    Ok(())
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
    pub update: UpdateConfig,
}

/// Automatic update notification settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct UpdateConfig {
    /// Whether to check the published manifest automatically at startup.
    pub check_automatically: bool,
    /// Time of the last automatic check attempt, in Unix seconds.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_checked_unix: Option<u64>,
}

impl Default for UpdateConfig {
    fn default() -> Self {
        Self {
            check_automatically: true,
            last_checked_unix: None,
        }
    }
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
    /// Path of the settings file in the per-user settings directory.
    pub fn path() -> PathBuf {
        Paths::platform().config_file()
    }

    /// Loads the settings, falling back silently to the defaults. If the per-user file does not
    /// exist yet, the legacy file next to the executable is read.
    pub fn load() -> Self {
        Self::load_with(&Paths::platform(), Some(&app_dir()))
    }

    /// Loads the settings for explicit paths, with an optional legacy executable directory.
    pub fn load_with(paths: &Paths, legacy_app_dir: Option<&Path>) -> Self {
        let path = paths.config_file();
        if path.is_file() {
            return Self::load_from(&path);
        }
        if let Some(legacy) = legacy_app_dir {
            let legacy = legacy.join(CONFIG_FILE);
            if legacy.is_file() {
                return Self::load_from(&legacy);
            }
        }
        Self::default()
    }

    /// Loads the settings from an explicit file, falling back silently to the defaults.
    pub fn load_from(path: &Path) -> Self {
        let Ok(text) = std::fs::read_to_string(path) else {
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
        self.save_to(&Self::path());
    }

    /// Writes the settings to an explicit file, creating its directory.
    pub fn save_to(&self, path: &Path) {
        let Ok(text) = toml::to_string_pretty(self) else {
            return;
        };
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let _ = std::fs::write(path, text);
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
        AppConfig, Bookmark, DmrConfig, DmrSiteConfig, EdacsConfig, Paths, Platform, RadioConfig,
        SourceConfig, StationConfig, UpdateConfig,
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
            update: UpdateConfig {
                check_automatically: false,
                last_checked_unix: Some(1_700_000_000),
            },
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

    #[test]
    fn platform_paths_follow_the_expected_layout() {
        let home = std::path::Path::new("home");
        let mac = Paths::for_platform(Platform::MacOs, home, None, None);
        let mac_config = home
            .join("Library")
            .join("Application Support")
            .join("Heterodyne");
        assert_eq!(mac.config_dir, mac_config);
        assert_eq!(
            mac.log_dir,
            home.join("Library").join("Logs").join("Heterodyne")
        );
        assert_eq!(mac.recordings_dir, mac_config.join("recordings"));
        assert_eq!(mac.config_file(), mac_config.join("heterodyne.toml"));

        let appdata = std::path::Path::new("appdata");
        let localappdata = std::path::Path::new("localappdata");
        let win = Paths::for_platform(Platform::Windows, home, Some(appdata), Some(localappdata));
        assert_eq!(win.config_dir, appdata.join("Heterodyne"));
        assert_eq!(win.log_dir, appdata.join("Heterodyne"));
        assert_eq!(
            win.error_log(),
            appdata.join("Heterodyne").join("heterodyne-app.log")
        );
        assert_eq!(
            win.recordings_dir,
            localappdata.join("Heterodyne").join("recordings")
        );

        let win_fallback = Paths::for_platform(Platform::Windows, home, None, None);
        assert_eq!(
            win_fallback.config_dir,
            home.join("AppData").join("Roaming").join("Heterodyne")
        );
        assert_eq!(
            win_fallback.recordings_dir,
            home.join("AppData")
                .join("Local")
                .join("Heterodyne")
                .join("recordings")
        );
    }

    #[test]
    fn config_saves_and_loads_through_an_explicit_file() {
        let dir = tempfile::tempdir().unwrap();
        let paths = Paths::new(
            dir.path().join("config"),
            dir.path().join("logs"),
            dir.path().join("recordings"),
        );
        assert_eq!(AppConfig::load_with(&paths, None), AppConfig::default());
        let config = full_config();
        config.save_to(&paths.config_file());
        assert!(paths.config_file().is_file());
        assert_eq!(AppConfig::load_with(&paths, None), config);
    }

    #[test]
    fn load_reads_the_legacy_file_when_the_per_user_one_is_missing() {
        let dir = tempfile::tempdir().unwrap();
        let paths = Paths::new(
            dir.path().join("config"),
            dir.path().join("logs"),
            dir.path().join("recordings"),
        );
        let legacy = dir.path().join("legacy");
        std::fs::create_dir_all(&legacy).unwrap();
        let config = full_config();
        config.save_to(&legacy.join("heterodyne.toml"));
        assert_eq!(AppConfig::load_with(&paths, Some(&legacy)), config);
        // Once the per-user file exists, it wins over the legacy file.
        let other = AppConfig::parse("[radio]\nmode = \"WFM\"\n");
        other.save_to(&paths.config_file());
        assert_eq!(AppConfig::load_with(&paths, Some(&legacy)), other);
    }

    #[test]
    fn migration_moves_legacy_files_without_overwriting_new_ones() {
        let dir = tempfile::tempdir().unwrap();
        let legacy = dir.path().join("app");
        std::fs::create_dir_all(legacy.join("recordings")).unwrap();
        std::fs::write(legacy.join("heterodyne.toml"), "[radio]\nmode = \"WFM\"\n").unwrap();
        std::fs::write(legacy.join("recordings").join("audio.wav"), b"audio").unwrap();
        std::fs::write(
            legacy.join("recordings").join("events-20260101.log"),
            b"event",
        )
        .unwrap();
        let paths = Paths::new(
            dir.path().join("config"),
            dir.path().join("logs"),
            dir.path().join("recordings"),
        );
        paths.migrate_legacy(&legacy);
        assert!(paths.config_file().is_file());
        assert_eq!(AppConfig::load_with(&paths, None).radio.mode, "WFM");
        assert_eq!(
            std::fs::read(paths.recordings_dir.join("audio.wav")).unwrap(),
            b"audio"
        );
        assert_eq!(
            std::fs::read(paths.log_dir.join("events-20260101.log")).unwrap(),
            b"event"
        );
        assert!(!paths.recordings_dir.join("events-20260101.log").exists());

        // A second run must not overwrite anything already in the new locations.
        std::fs::write(paths.config_file(), "[radio]\nmode = \"NFM\"\n").unwrap();
        std::fs::write(legacy.join("heterodyne.toml"), "[radio]\nmode = \"AM\"\n").unwrap();
        paths.migrate_legacy(&legacy);
        assert_eq!(AppConfig::load_with(&paths, None).radio.mode, "NFM");
    }

    #[test]
    fn update_checks_are_enabled_by_default() {
        let parsed = AppConfig::parse("");
        assert!(parsed.update.check_automatically);
        assert_eq!(parsed.update.last_checked_unix, None);
    }
}
