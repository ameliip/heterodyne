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

/// Blocks still written once the squelch has closed, the closing one included. Without the
/// squelch tail the audio stops at the closing: one block. With it the audio is delayed by
/// 50 ms but muted at the closing with a 5 ms fade, which may cross into the next block: two.
pub fn hold_blocks(squelch_tail: bool) -> u32 {
    1 + u32::from(squelch_tail)
}

/// Decides whether a block of audio goes into the file.
///
/// `closed_blocks` counts the consecutive blocks that ended with the squelch closed, this one
/// included (0 if it is open now). With "skip silence" enabled, audio is written while the
/// squelch is open and for [`hold_blocks`] after it closes, so the end of the transmission is
/// not truncated.
pub fn should_write(skip_silence: bool, closed_blocks: u32, hold: u32) -> bool {
    !skip_silence || closed_blocks <= hold
}

/// `closed_blocks` after a block that ended with the squelch `open` or not.
pub fn next_closed_blocks(closed_blocks: u32, open: bool) -> u32 {
    if open {
        0
    } else {
        closed_blocks.saturating_add(1)
    }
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

    /// Blocks written for a sequence of squelch states, starting from a VFO never opened.
    fn written(skip: bool, tail: bool, states: &[bool]) -> Vec<bool> {
        let mut closed = u32::MAX;
        states
            .iter()
            .map(|&open| {
                closed = next_closed_blocks(closed, open);
                should_write(skip, closed, hold_blocks(tail))
            })
            .collect()
    }

    #[test]
    fn silence_is_skipped_only_on_request() {
        let states = [false, true, true, false, false, false];
        // Without the option, audio is always written.
        assert_eq!(written(false, false, &states), [true; 6]);
        // With the option: silence, transmission, the block of the closing, silence.
        assert_eq!(
            written(true, false, &states),
            [false, true, true, true, false, false]
        );
        // With the squelch tail one more block, where the fade-out may end.
        assert_eq!(
            written(true, true, &states),
            [false, true, true, true, true, false]
        );
        assert_eq!(next_closed_blocks(u32::MAX, false), u32::MAX);
    }

    #[test]
    fn file_name_has_time_frequency_and_mode() {
        assert_eq!(
            audio_file_name(1_794_804_188, 145_425_000.4, "nfm"),
            "20261116-044308_145425000Hz_nfm.wav"
        );
    }
}
