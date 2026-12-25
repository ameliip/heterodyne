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

/// Margin for the resampler and the rounding, in seconds.
const HOLD_MARGIN_S: f64 = 0.005;

/// Blocks still written once the squelch has closed, the closing one included.
/// `after_close_s` is how long the audio can still carry sound after the closing: nothing
/// without the squelch tail (one block); the 5 ms fade with it (the audio is delayed by
/// 50 ms but muted at the closing), which may cross into the next block (two); plus the lag
/// of the noise reduction, which delays the closing too (spectral subtraction up to 48 ms:
/// four blocks of 25 ms; RNNoise up to 20 ms: three).
pub fn hold_blocks(after_close_s: f64, block_s: f64) -> u32 {
    if after_close_s <= 0.0 || block_s <= 0.0 {
        return 1;
    }
    1 + ((after_close_s + HOLD_MARGIN_S) / block_s).ceil() as u32
}

/// Audio floor considered silence when deciding whether a block carries audio.
const AUDIO_SILENCE_FLOOR: f32 = 1.0e-4;

/// Whether a block carries audio for the "skip silence" gate.
///
/// Normally the VFO's squelch decides; decoded digital voice replaces the demodulated audio and
/// can be audible even when the analog squelch of the VFO is closed, so any non-trivial sample
/// also counts as audio.
pub fn audio_present(squelch_open: bool, pcm: &[f32]) -> bool {
    squelch_open || pcm.iter().any(|sample| sample.abs() > AUDIO_SILENCE_FLOOR)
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
    fn written(skip: bool, after_close_s: f64, states: &[bool]) -> Vec<bool> {
        let mut closed = u32::MAX;
        states
            .iter()
            .map(|&open| {
                closed = next_closed_blocks(closed, open);
                should_write(skip, closed, hold_blocks(after_close_s, BLOCK_S))
            })
            .collect()
    }

    /// Blocks of the app: 40 per second.
    const BLOCK_S: f64 = 0.025;

    #[test]
    fn silence_is_skipped_only_on_request() {
        let states = [false, true, true, false, false, false, false, false];
        // Without the option, audio is always written.
        assert_eq!(written(false, 0.0, &states), [true; 8]);
        // With the option: silence, transmission, the block of the closing, silence.
        assert_eq!(
            written(true, 0.0, &states),
            [false, true, true, true, false, false, false, false]
        );
        // With the squelch tail (5 ms fade) one more block, where the fade-out may end.
        assert_eq!(
            written(true, 0.005, &states),
            [false, true, true, true, true, false, false, false]
        );
        // With RNNoise (lag 20 ms) one more, with spectral subtraction (48 ms) two more.
        assert_eq!(
            written(true, 0.025, &states),
            [false, true, true, true, true, true, false, false]
        );
        assert_eq!(
            written(true, 0.053, &states),
            [false, true, true, true, true, true, true, false]
        );
        assert_eq!(next_closed_blocks(u32::MAX, false), u32::MAX);
    }

    #[test]
    fn the_blocks_held_follow_the_audio_after_the_closing() {
        assert_eq!(hold_blocks(0.0, BLOCK_S), 1);
        assert_eq!(hold_blocks(0.005, BLOCK_S), 2);
        assert_eq!(hold_blocks(0.025, BLOCK_S), 3);
        assert_eq!(hold_blocks(0.053, BLOCK_S), 4);
        // Shorter blocks hold more of them.
        assert_eq!(hold_blocks(0.053, 0.010), 7);
        assert_eq!(hold_blocks(0.053, 0.0), 1);
    }

    #[test]
    fn decoded_audio_counts_even_with_the_squelch_closed() {
        assert!(audio_present(true, &[0.0; 8]));
        assert!(!audio_present(false, &[0.0; 8]));
        assert!(!audio_present(false, &[1.0e-6; 8]));
        assert!(audio_present(false, &[0.0, 0.0, 0.25, 0.0]));
    }

    #[test]
    fn file_name_has_time_frequency_and_mode() {
        assert_eq!(
            audio_file_name(1_794_804_188, 145_425_000.4, "nfm"),
            "20261116-044308_145425000Hz_nfm.wav"
        );
    }
}
