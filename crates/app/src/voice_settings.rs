//! Voice processing of a VFO as the user sets it: the "Voice filter" switch, the noise
//! blanker and its threshold, the noise reduction and its level. Logic only: it turns the
//! switches into a [`VoiceConfig`] and an [`NrConfig`].

use heterodyne_dsp::denoise::{NR_LEVEL_DB, NR_LEVEL_RANGE_DB};
use heterodyne_dsp::voice::{NB_THRESHOLD_DB, SQUELCH_FADE_S};
use heterodyne_dsp::{Mode, NoiseBlankerConfig, NrConfig, NrMethod, VfoConfig, VoiceConfig};

/// Lowest and highest noise blanker threshold offered, and the step of the buttons, in dB.
pub const NB_THRESHOLD_MIN_DB: f64 = 3.0;
pub const NB_THRESHOLD_MAX_DB: f64 = 30.0;
pub const NB_THRESHOLD_STEP_DB: f64 = 1.0;
/// Threshold of a new VFO.
pub const NB_THRESHOLD_DEFAULT_DB: f64 = NB_THRESHOLD_DB;

/// Lowest and highest noise reduction level offered, and the step of the buttons, in dB.
pub const NR_LEVEL_MIN_DB: f64 = NR_LEVEL_RANGE_DB.0;
pub const NR_LEVEL_MAX_DB: f64 = NR_LEVEL_RANGE_DB.1;
pub const NR_LEVEL_STEP_DB: f64 = 1.0;
/// Level of a new VFO.
pub const NR_LEVEL_DEFAULT_DB: f64 = NR_LEVEL_DB;

/// Noise reduction chosen for a VFO. Of the two methods spectral subtraction is the
/// recommended one: RNNoise is trained on speech and may distort other sounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NrChoice {
    #[default]
    Off,
    Spectral,
    Rnnoise,
}

impl NrChoice {
    pub const ALL: [NrChoice; 3] = [NrChoice::Off, NrChoice::Spectral, NrChoice::Rnnoise];

    /// Label of the button.
    pub fn label(self) -> &'static str {
        match self {
            NrChoice::Off => "Off",
            NrChoice::Spectral => "Spectral",
            NrChoice::Rnnoise => "RNNoise",
        }
    }

    /// Name in the settings file.
    pub fn config_name(self) -> &'static str {
        match self {
            NrChoice::Off => "off",
            NrChoice::Spectral => "spectral",
            NrChoice::Rnnoise => "rnnoise",
        }
    }

    /// Reads the name in the settings file; unknown names are `None`.
    pub fn from_config(name: &str) -> Option<NrChoice> {
        NrChoice::ALL
            .into_iter()
            .find(|choice| choice.config_name().eq_ignore_ascii_case(name.trim()))
    }

    fn method(self) -> Option<NrMethod> {
        match self {
            NrChoice::Off => None,
            NrChoice::Spectral => Some(NrMethod::Spectral),
            NrChoice::Rnnoise => Some(NrMethod::Rnnoise),
        }
    }
}

/// Noise reduction of a VFO: `None` when off or in WFM.
pub fn nr_config(config: &VfoConfig, choice: NrChoice, level_db: f64) -> Option<NrConfig> {
    if !nr_applies(config.mode) {
        return None;
    }
    choice.method().map(|method| NrConfig {
        method,
        level_db: clamp_nr_level(level_db),
    })
}

/// Noise reduction works in every mode except WFM.
pub fn nr_applies(mode: Mode) -> bool {
    mode != Mode::Wfm
}

/// The automatic notch works only in NFM: in AM it would notch the carrier, in CW and SSB
/// a steady tone may be the wanted signal, and WFM is too wide.
pub fn auto_notch_applies(mode: Mode) -> bool {
    matches!(mode, Mode::Nfm { .. })
}

/// Level moved by `delta` dB, kept within the offered range.
pub fn step_nr_level(level_db: f64, delta: f64) -> f64 {
    clamp_nr_level(level_db + delta)
}

/// A level read from the settings file, kept within the offered range; invalid values go
/// back to the default.
pub fn clamp_nr_level(level_db: f64) -> f64 {
    if level_db.is_finite() {
        level_db.clamp(NR_LEVEL_MIN_DB, NR_LEVEL_MAX_DB)
    } else {
        NR_LEVEL_DEFAULT_DB
    }
}

/// How long the audio of a VFO can still carry sound after the squelch closes, in seconds:
/// the fade of the squelch tail and the lag of the noise reduction (see "skip silence").
pub fn audio_after_close_s(voice: &VoiceConfig, nr_lag_s: f64) -> f64 {
    let fade = if voice.squelch_tail {
        SQUELCH_FADE_S
    } else {
        0.0
    };
    fade + nr_lag_s.max(0.0)
}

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
    fn noise_reduction_follows_the_choice_and_never_runs_in_wfm() {
        assert_eq!(nr_config(&nfm(), NrChoice::Off, 15.0), None);
        assert_eq!(
            nr_config(&nfm(), NrChoice::Spectral, 15.0),
            Some(NrConfig {
                method: NrMethod::Spectral,
                level_db: 15.0
            })
        );
        let am = VfoConfig::new(0.0, Mode::Am);
        assert_eq!(
            nr_config(&am, NrChoice::Rnnoise, 22.0).map(|c| (c.method, c.level_db)),
            Some((NrMethod::Rnnoise, 22.0))
        );
        let usb = VfoConfig::new(0.0, Mode::Usb);
        assert!(nr_config(&usb, NrChoice::Spectral, 15.0).is_some());
        let wfm = VfoConfig::new(0.0, Mode::Wfm);
        for choice in NrChoice::ALL {
            assert_eq!(nr_config(&wfm, choice, 15.0), None);
        }
        assert!(!nr_applies(Mode::Wfm));
        assert!(nr_applies(Mode::Cw { pitch_hz: 700.0 }));
        // The level of a new VFO is the default of the command line: 15 dB.
        assert_eq!(NR_LEVEL_DEFAULT_DB, 15.0);
        assert_eq!(NrChoice::default(), NrChoice::Off);
    }

    #[test]
    fn the_noise_reduction_level_stays_in_range() {
        assert_eq!((NR_LEVEL_MIN_DB, NR_LEVEL_MAX_DB), (3.0, 40.0));
        assert_eq!(step_nr_level(15.0, NR_LEVEL_STEP_DB), 16.0);
        assert_eq!(step_nr_level(3.0, -1.0), 3.0);
        assert_eq!(step_nr_level(40.0, 1.0), 40.0);
        assert_eq!(clamp_nr_level(f64::INFINITY), NR_LEVEL_DEFAULT_DB);
        assert_eq!(clamp_nr_level(0.5), 3.0);
        // Out of range from the file: clamped also in the config for the engine.
        assert_eq!(
            nr_config(&nfm(), NrChoice::Spectral, 90.0).map(|c| c.level_db),
            Some(40.0)
        );
    }

    #[test]
    fn noise_reduction_names_round_trip() {
        for choice in NrChoice::ALL {
            assert_eq!(NrChoice::from_config(choice.config_name()), Some(choice));
        }
        assert_eq!(NrChoice::from_config(" RNNoise "), Some(NrChoice::Rnnoise));
        assert_eq!(NrChoice::from_config("wiener"), None);
        assert_eq!(NrChoice::Spectral.label(), "Spectral");
    }

    #[test]
    fn audio_after_the_closing_adds_fade_and_lag() {
        let nfm_voice = voice_config(&nfm(), true, None);
        assert!((audio_after_close_s(&nfm_voice, 0.0) - SQUELCH_FADE_S).abs() < 1e-12);
        assert!((audio_after_close_s(&nfm_voice, 0.048) - 0.053).abs() < 1e-12);
        assert_eq!(audio_after_close_s(&VoiceConfig::OFF, 0.0), 0.0);
        assert!((audio_after_close_s(&VoiceConfig::OFF, 0.02) - 0.02).abs() < 1e-12);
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
