//! Source selection from what the user types on the command line.

use std::path::PathBuf;

use crate::file::{FileOptions, FileSource};
use crate::rtl_tcp::{DEFAULT_ADDR, DEFAULT_SAMPLE_RATE, RtlTcpConfig, RtlTcpSource};
use crate::{Error, Gain, Result, Source};

const RTL_TCP_SCHEME: &str = "rtl_tcp";
const RTLSDR_SCHEME: &str = "rtlsdr";

/// A source as given by the user.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SourceSpec {
    /// SigMF recording.
    File(PathBuf),
    /// `rtl_tcp` server at this `host:port` address.
    RtlTcp(String),
    /// RTL-SDR receiver connected over USB, by position starting from zero.
    RtlSdr(u32),
}

impl SourceSpec {
    /// `rtlsdr` and `rtlsdr:N` select a USB receiver (the first, or the one at position N);
    /// `rtl_tcp`, `rtl_tcp://host` and `rtl_tcp://host:port` a rtl_tcp server (default
    /// 127.0.0.1:1234); anything else is the path of a recording.
    pub fn parse(text: &str) -> SourceSpec {
        if text == RTLSDR_SCHEME {
            return SourceSpec::RtlSdr(0);
        }
        if let Some(index) = text
            .strip_prefix(RTLSDR_SCHEME)
            .and_then(|rest| rest.strip_prefix(':'))
            .and_then(|index| index.parse().ok())
        {
            return SourceSpec::RtlSdr(index);
        }
        let Some(rest) = text.strip_prefix(RTL_TCP_SCHEME) else {
            return SourceSpec::File(PathBuf::from(text));
        };
        let addr = match rest {
            "" | ":" | "://" => DEFAULT_ADDR.to_string(),
            _ => match rest.strip_prefix("://").or_else(|| rest.strip_prefix(':')) {
                Some(addr) if addr.contains(':') => addr.to_string(),
                Some(host) => format!("{host}:1234"),
                // A file whose name starts with "rtl_tcp".
                None => return SourceSpec::File(PathBuf::from(text)),
            },
        };
        SourceSpec::RtlTcp(addr)
    }

    pub fn is_live(&self) -> bool {
        !matches!(self, SourceSpec::File(_))
    }
}

/// Receiver settings. A recording does not need them and they are ignored.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tuning {
    pub center_freq: Option<f64>,
    pub sample_rate: Option<f64>,
    pub gain: Gain,
    pub ppm: i32,
}

impl Default for Tuning {
    fn default() -> Self {
        Tuning {
            center_freq: None,
            sample_rate: None,
            gain: Gain::Auto,
            ppm: 0,
        }
    }
}

/// Opens the indicated source. `file` only applies to recordings.
pub fn open(spec: &SourceSpec, tuning: &Tuning, file: FileOptions) -> Result<Box<dyn Source>> {
    let center_freq = || {
        tuning.center_freq.ok_or_else(|| {
            Error::Config("a center frequency must be given for a receiver (--freq)".into())
        })
    };
    match spec {
        SourceSpec::File(path) => Ok(Box::new(FileSource::open(path, file)?)),
        #[cfg(feature = "rtlsdr")]
        SourceSpec::RtlSdr(index) => {
            let config = crate::rtlsdr::RtlSdrConfig {
                index: *index,
                center_freq: center_freq()?,
                sample_rate: tuning.sample_rate.unwrap_or(DEFAULT_SAMPLE_RATE),
                gain: tuning.gain,
                ppm: tuning.ppm,
            };
            Ok(Box::new(crate::rtlsdr::RtlSdrSource::open(&config)?))
        }
        #[cfg(not(feature = "rtlsdr"))]
        SourceSpec::RtlSdr(_) => Err(Error::Config(
            "this executable was built without native RTL-SDR access: use rtl_tcp".into(),
        )),
        SourceSpec::RtlTcp(addr) => {
            let center_freq = center_freq()?;
            let config = RtlTcpConfig {
                addr: addr.clone(),
                center_freq,
                sample_rate: tuning.sample_rate.unwrap_or(DEFAULT_SAMPLE_RATE),
                gain: tuning.gain,
                ppm: tuning.ppm,
            };
            Ok(Box::new(RtlTcpSource::connect(&config)?))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognises_rtl_tcp_and_files() {
        let tcp = |a: &str| SourceSpec::RtlTcp(a.to_string());
        assert_eq!(SourceSpec::parse("rtl_tcp"), tcp("127.0.0.1:1234"));
        assert_eq!(SourceSpec::parse("rtl_tcp://"), tcp("127.0.0.1:1234"));
        assert_eq!(SourceSpec::parse("rtl_tcp://pi"), tcp("pi:1234"));
        assert_eq!(
            SourceSpec::parse("rtl_tcp://127.0.0.1:4321"),
            tcp("127.0.0.1:4321")
        );
        assert_eq!(SourceSpec::parse("rtl_tcp:localhost:9"), tcp("localhost:9"));
        assert_eq!(SourceSpec::parse("rtlsdr"), SourceSpec::RtlSdr(0));
        assert_eq!(SourceSpec::parse("rtlsdr:2"), SourceSpec::RtlSdr(2));
        assert!(SourceSpec::parse("rtlsdr").is_live());
        for path in [
            "out\\three-nfm",
            "rtl_tcp_capture.sigmf-meta",
            "rtlsdr_capture",
            "rtlsdr:x",
            "C:\\a\\b",
        ] {
            assert_eq!(SourceSpec::parse(path), SourceSpec::File(path.into()));
            assert!(!SourceSpec::parse(path).is_live());
        }
    }

    #[test]
    fn a_receiver_needs_a_frequency() {
        let spec = SourceSpec::parse("rtl_tcp://127.0.0.1:1");
        assert!(matches!(
            open(&spec, &Tuning::default(), FileOptions::default()),
            Err(Error::Config(_))
        ));
    }
}
