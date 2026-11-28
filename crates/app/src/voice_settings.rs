//! Voice processing of a VFO as the user sets it: the "Voice filter" switch, the noise
//! blanker and its threshold. Logic only: it turns the switches into a [`VoiceConfig`].

use heterodyne_dsp::voice::NB_THRESHOLD_DB;
use heterodyne_dsp::{Mode, NoiseBlankerConfig, VfoConfig, VoiceConfig};

/// Lowest and highest noise blanker threshold offered, and the step of the buttons, in dB.
pub const NB_THRESHOLD_MIN_DB: f64 = 3.0;
pub const NB_THRESHOLD_MAX_DB: f64 = 30.0;
pub const NB_THRESHOLD_STEP_DB: f64 = 1.0;
/// Threshold of a new VFO.
pub const NB_THRESHOLD_DEFAULT_DB: f64 = NB_THRESHOLD_DB;

/// Voice processing of a VFO. The mode defaults stay (AGC, limiter, squelch tail); "Voice
/// filter" turns band-pass and de-emphasis on or off, the noise blanker is on when it has a
/// threshold. In WFM everything stays off.
pub fn voice_config(config: &VfoConfig, filter: bool, nb_threshold_db: Option<f64>) -> VoiceConfig {
    let mut voice = VoiceConfig::for_mode(config.mode, config.bandwidth_hz());
    if voice.is_off() {
        return voice;
    }
    if !filter {
        voice.highpass_hz = None;
        voice.lowpass_hz = None;
        voice.deemphasis_us = None;
    }
    voice.noise_blanker = nb_threshold_db.map(|threshold_db| NoiseBlankerConfig {
        threshold_db,
        ..NoiseBlankerConfig::default()
    });
    voice
}

/// The "Voice filter" switch does something in this mode (NFM and AM; SSB and CW already
/// have the voice band in the channel filter).
pub fn filter_applies(mode: Mode) -> bool {
    matches!(mode, Mode::Nfm { .. } | Mode::Am)
}

/// The noise blanker works in every mode except WFM.
pub fn blanker_applies(mode: Mode) -> bool {
    mode != Mode::Wfm
}

/// Threshold moved by `delta` dB, kept within the offered range; invalid values go back to
/// the default.
pub fn step_threshold(threshold_db: f64, delta: f64) -> f64 {
    clamp_threshold(threshold_db + delta)
}

/// A threshold read from the settings file, kept within the offered range.
pub fn clamp_threshold(threshold_db: f64) -> f64 {
    if threshold_db.is_finite() {
        threshold_db.clamp(NB_THRESHOLD_MIN_DB, NB_THRESHOLD_MAX_DB)
    } else {
        NB_THRESHOLD_DEFAULT_DB
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nfm() -> VfoConfig {
        let mut config = VfoConfig::new(
            0.0,
            Mode::Nfm {
                deviation_hz: 2_500.0,
            },
        );
        config.bandwidth_hz = Some(12_500.0);
        config
    }

    #[test]
    fn defaults_are_those_of_the_mode() {
        for config in [nfm(), VfoConfig::new(0.0, Mode::Am)] {
            let voice = voice_config(&config, true, None);
            assert_eq!(
                voice,
                VoiceConfig::for_mode(config.mode, config.bandwidth_hz())
            );
            assert!(voice.highpass_hz.is_some() && voice.lowpass_hz.is_some());
        }
        assert!(voice_config(&nfm(), true, None).deemphasis_us.is_some());
    }

    #[test]
    fn the_filter_switch_keeps_agc_limiter_and_squelch_tail() {
        let on = voice_config(&nfm(), true, None);
        let off = voice_config(&nfm(), false, None);
        assert_eq!(off.highpass_hz, None);
        assert_eq!(off.lowpass_hz, None);
        assert_eq!(off.deemphasis_us, None);
        // What stays is what keeps the audio continuous when switching.
        assert_eq!(off.squelch_tail, on.squelch_tail);
        assert!(off.squelch_tail);
        assert_eq!(off.agc_max_gain_db, on.agc_max_gain_db);
        assert_eq!(off.limiter, on.limiter);
    }

    #[test]
    fn the_noise_blanker_follows_its_threshold() {
        let voice = voice_config(&nfm(), true, Some(14.0));
        let nb = voice.noise_blanker.expect("on");
        assert_eq!(nb.threshold_db, 14.0);
        assert_eq!(nb.width_us, NoiseBlankerConfig::default().width_us);
        // Also in SSB, where the filter switch changes nothing.
        let usb = VfoConfig::new(0.0, Mode::Usb);
        assert_eq!(
            voice_config(&usb, false, Some(8.0)),
            voice_config(&usb, true, Some(8.0))
        );
        assert!(voice_config(&usb, true, Some(8.0)).noise_blanker.is_some());
    }

    #[test]
    fn wfm_stays_off() {
        let wfm = VfoConfig::new(0.0, Mode::Wfm);
        assert!(voice_config(&wfm, true, Some(10.0)).is_off());
        assert!(!filter_applies(Mode::Wfm));
        assert!(!blanker_applies(Mode::Wfm));
        assert!(filter_applies(Mode::Am));
        assert!(!filter_applies(Mode::Lsb));
        assert!(blanker_applies(Mode::Cw { pitch_hz: 700.0 }));
    }

    #[test]
    fn the_threshold_stays_in_range() {
        assert_eq!(step_threshold(10.0, NB_THRESHOLD_STEP_DB), 11.0);
        assert_eq!(
            step_threshold(NB_THRESHOLD_MIN_DB, -1.0),
            NB_THRESHOLD_MIN_DB
        );
        assert_eq!(
            step_threshold(NB_THRESHOLD_MAX_DB, 1.0),
            NB_THRESHOLD_MAX_DB
        );
        assert_eq!(clamp_threshold(f64::NAN), NB_THRESHOLD_DEFAULT_DB);
        assert_eq!(clamp_threshold(100.0), NB_THRESHOLD_MAX_DB);
    }
}
