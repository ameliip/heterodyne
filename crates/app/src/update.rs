//! Notify-only update check against the published `latest.json` manifest.
//!
//! The check runs on a background thread using `curl` (available on Windows and macOS), never
//! downloads or executes an installer, and ignores every network or parsing error.

use std::time::{SystemTime, UNIX_EPOCH};

/// Stable release channel manifest served by GitHub's `releases/latest` redirect.
pub const LATEST_URL: &str =
    "https://github.com/ameliip/heterodyne/releases/latest/download/latest.json";
/// Minimum interval between automatic checks, in seconds.
pub const CHECK_INTERVAL_SECS: u64 = 24 * 60 * 60;
/// Default release page used when the manifest has no explicit `html_url`.
const RELEASES_PAGE: &str = "https://github.com/ameliip/heterodyne/releases/tag/";

/// An update the user can choose to open in the browser.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AvailableUpdate {
    pub version: String,
    pub release_url: String,
    pub notes: String,
}

#[derive(Debug, serde::Deserialize)]
struct Manifest {
    version: String,
    #[serde(default)]
    tag: Option<String>,
    #[serde(default)]
    html_url: Option<String>,
    #[serde(default)]
    notes: Option<String>,
}

/// A parsed semantic version, enough for the numeric triplet and pre-release comparison.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Version {
    major: u64,
    minor: u64,
    patch: u64,
    pre: Option<String>,
}

fn parse_version(text: &str) -> Result<Version, String> {
    let core = text.split('+').next().unwrap_or(text);
    let (numbers, pre) = match core.split_once('-') {
        Some((numbers, pre)) => (numbers, Some(pre.to_string())),
        None => (core, None),
    };
    let mut parts = numbers.split('.');
    let parse = |part: Option<&str>, name: &str| -> Result<u64, String> {
        let part = part.ok_or_else(|| format!("missing {name} in version {text}"))?;
        part.parse::<u64>()
            .map_err(|_| format!("invalid {name} in version {text}"))
    };
    let major = parse(parts.next(), "major")?;
    let minor = parse(parts.next(), "minor")?;
    let patch = parse(parts.next(), "patch")?;
    if parts.next().is_some() {
        return Err(format!("too many parts in version {text}"));
    }
    if let Some(pre) = &pre
        && (pre.is_empty() || pre.split('.').any(|part| part.is_empty()))
    {
        return Err(format!("invalid pre-release in version {text}"));
    }
    Ok(Version {
        major,
        minor,
        patch,
        pre,
    })
}

fn pre_release_order(a: &str, b: &str) -> std::cmp::Ordering {
    for (left, right) in a.split('.').zip(b.split('.')) {
        let ordering = match (left.parse::<u64>(), right.parse::<u64>()) {
            (Ok(l), Ok(r)) => l.cmp(&r),
            (Ok(_), Err(_)) => std::cmp::Ordering::Less,
            (Err(_), Ok(_)) => std::cmp::Ordering::Greater,
            (Err(_), Err(_)) => left.cmp(right),
        };
        if ordering != std::cmp::Ordering::Equal {
            return ordering;
        }
    }
    a.split('.').count().cmp(&b.split('.').count())
}

fn compare_versions(latest: &Version, current: &Version) -> std::cmp::Ordering {
    (latest.major, latest.minor, latest.patch)
        .cmp(&(current.major, current.minor, current.patch))
        .then_with(|| match (&latest.pre, &current.pre) {
            (None, None) => std::cmp::Ordering::Equal,
            (None, Some(_)) => std::cmp::Ordering::Greater,
            (Some(_), None) => std::cmp::Ordering::Less,
            (Some(l), Some(c)) => pre_release_order(l, c),
        })
}

/// Local time in seconds since the Unix epoch.
pub fn now_unix() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// Whether an automatic check is due given the last attempted check time.
pub fn is_due(last_checked_unix: Option<u64>, now_unix: u64) -> bool {
    match last_checked_unix {
        None => true,
        Some(last) => now_unix < last || now_unix - last >= CHECK_INTERVAL_SECS,
    }
}

/// Whether `latest` is a newer semantic version than `current`.
pub fn is_newer(latest: &str, current: &str) -> Result<bool, String> {
    let latest = parse_version(latest.trim())?;
    let current = parse_version(current.trim())?;
    Ok(compare_versions(&latest, &current).is_gt())
}

/// Parses a `latest.json` manifest and returns the update when it is newer than `current`.
pub fn parse_manifest(json: &str, current: &str) -> Result<Option<AvailableUpdate>, String> {
    let manifest: Manifest =
        serde_json::from_str(json).map_err(|e| format!("invalid manifest: {e}"))?;
    if !is_newer(&manifest.version, current)? {
        return Ok(None);
    }
    let tag = manifest
        .tag
        .filter(|tag| !tag.trim().is_empty())
        .unwrap_or_else(|| format!("v{}", manifest.version));
    let release_url = manifest
        .html_url
        .filter(|url| !url.trim().is_empty())
        .unwrap_or_else(|| format!("{RELEASES_PAGE}{tag}"));
    Ok(Some(AvailableUpdate {
        version: manifest.version,
        release_url,
        notes: manifest.notes.unwrap_or_default(),
    }))
}

/// Downloads and parses the manifest through `curl`; all errors are returned as strings so the
/// caller can ignore them silently.
pub fn check(current: &str) -> Result<Option<AvailableUpdate>, String> {
    let agent = format!(
        "Heterodyne/{} (+https://github.com/ameliip/heterodyne)",
        env!("CARGO_PKG_VERSION")
    );
    let output = std::process::Command::new("curl")
        .args([
            "-fsSL",
            "--max-time",
            "8",
            "--connect-timeout",
            "5",
            "-A",
            &agent,
            "-H",
            "Accept: application/json",
            LATEST_URL,
        ])
        .output()
        .map_err(|e| format!("curl not available: {e}"))?;
    if !output.status.success() {
        return Err(format!("update check failed: {}", output.status));
    }
    let body = String::from_utf8_lossy(&output.stdout);
    parse_manifest(&body, current)
}

#[cfg(test)]
mod tests {
    use super::{CHECK_INTERVAL_SECS, is_due, is_newer, parse_manifest};

    const FIXTURE: &str = r#"{
        "version": "0.5.0",
        "tag": "v0.5.0",
        "date": "2026-12-24",
        "html_url": "https://github.com/ameliip/heterodyne/releases/tag/v0.5.0",
        "notes": "Packaging release",
        "assets": {
            "setup_windows_x64": {
                "url": "https://github.com/ameliip/heterodyne/releases/download/v0.5.0/Heterodyne-Setup-v0.5.0-x64.exe",
                "sha256": "abc"
            }
        }
    }"#;

    #[test]
    fn compares_semantic_versions() {
        assert!(is_newer("0.5.0", "0.4.4").unwrap());
        assert!(!is_newer("0.4.4", "0.4.4").unwrap());
        assert!(is_newer("0.10.0", "0.9.9").unwrap());
        assert!(!is_newer("0.5.0-beta.1", "0.5.0").unwrap());
        assert!(is_newer("0.5.0", "0.5.0-beta.1").unwrap());
        assert!(is_newer("0.5.0-beta.2", "0.5.0-beta.1").unwrap());
        assert!(is_newer("0.5.0+build.7", "0.5.0").is_ok());
        assert!(is_newer("not-a-version", "0.4.4").is_err());
    }

    #[test]
    fn parses_a_newer_manifest() {
        let update = parse_manifest(FIXTURE, "0.4.4").unwrap().unwrap();
        assert_eq!(update.version, "0.5.0");
        assert_eq!(
            update.release_url,
            "https://github.com/ameliip/heterodyne/releases/tag/v0.5.0"
        );
        assert_eq!(update.notes, "Packaging release");
    }

    #[test]
    fn ignores_the_same_or_older_manifest() {
        assert!(parse_manifest(FIXTURE, "0.5.0").unwrap().is_none());
        assert!(parse_manifest(FIXTURE, "0.6.0").unwrap().is_none());
    }

    #[test]
    fn falls_back_to_the_tag_release_page() {
        let manifest = r#"{"version":"0.6.0","tag":"v0.6.0"}"#;
        let update = parse_manifest(manifest, "0.5.0").unwrap().unwrap();
        assert_eq!(
            update.release_url,
            "https://github.com/ameliip/heterodyne/releases/tag/v0.6.0"
        );
        assert!(update.notes.is_empty());
    }

    #[test]
    fn rejects_malformed_manifests() {
        assert!(parse_manifest("{ not json", "0.4.4").is_err());
        assert!(parse_manifest(r#"{"tag":"v0.5.0"}"#, "0.4.4").is_err());
    }

    #[test]
    fn throttles_checks_to_once_per_day() {
        assert!(is_due(None, 1_000));
        assert!(is_due(Some(1_000), 1_000 + CHECK_INTERVAL_SECS));
        assert!(!is_due(Some(1_000), 1_000 + CHECK_INTERVAL_SECS - 1));
        assert!(is_due(Some(2_000), 1_000));
    }
}
