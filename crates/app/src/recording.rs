//! Recording file names. Logic only, no disk access.

/// UTC date and time in the form `YYYYMMDD-HHMMSS` from seconds since the Unix epoch.
pub fn timestamp_utc(unix_seconds: u64) -> String {
    let days = (unix_seconds / 86_400) as i64;
    let rest = unix_seconds % 86_400;
    // Days to civil date conversion (Howard Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}{month:02}{day:02}-{:02}{:02}{:02}",
        rest / 3600,
        rest % 3600 / 60,
        rest % 60
    )
}

/// Audio file name for a VFO: `20261116-044500_145425000Hz_nfm.wav`.
pub fn audio_file_name(unix_seconds: u64, frequency_hz: f64, mode: &str) -> String {
    format!(
        "{}_{:.0}Hz_{}.wav",
        timestamp_utc(unix_seconds),
        frequency_hz,
        mode
    )
}

/// Base name of a wideband recording: `20261116-044500_89150000Hz_iq`, to which
/// SigMF adds its two extensions.
pub fn iq_file_stem(unix_seconds: u64, center_hz: f64) -> String {
    format!("{}_{:.0}Hz_iq", timestamp_utc(unix_seconds), center_hz)
}

/// Decides whether a block of audio goes into the file.
///
/// With "skip silence" enabled, audio is written only while the squelch is open; the block
/// right after closing is kept, so the end of the transmission is not truncated.
pub fn should_write(skip_silence: bool, open_now: bool, open_before: bool) -> bool {
    !skip_silence || open_now || open_before
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_instants() {
        assert_eq!(timestamp_utc(0), "19700101-000000");
        assert_eq!(timestamp_utc(951_782_400), "20000229-000000");
        assert_eq!(timestamp_utc(1_794_804_188), "20261116-044308");
        assert_eq!(timestamp_utc(4_102_444_799), "20991231-235959");
    }

    #[test]
    fn iq_recordings_are_named_after_time_and_center() {
        assert_eq!(
            iq_file_stem(1_794_804_188, 89.15e6),
            "20261116-044308_89150000Hz_iq"
        );
    }

    #[test]
    fn silence_is_skipped_only_on_request() {
        // Without the option, audio is always written.
        assert!(should_write(false, false, false));
        // With the option: transmission running, transmission tail, silence.
        assert!(should_write(true, true, false));
        assert!(should_write(true, true, true));
        assert!(should_write(true, false, true));
        assert!(!should_write(true, false, false));
    }

    #[test]
    fn file_name_has_time_frequency_and_mode() {
        assert_eq!(
            audio_file_name(1_794_804_188, 145_425_000.4, "nfm"),
            "20261116-044308_145425000Hz_nfm.wav"
        );
    }
}
