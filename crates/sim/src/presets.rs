//! Ready-to-use scenarios, embedded in the binary.

use crate::scenario::Scenario;

const THREE_NFM: &str = include_str!("../../../scenarios/three-nfm.toml");
const MIXED_ANALOG: &str = include_str!("../../../scenarios/mixed-analog.toml");
const FSK_BURSTS: &str = include_str!("../../../scenarios/fsk-bursts.toml");
const POCSAG: &str = include_str!("../../../scenarios/pocsag.toml");
const ADSB: &str = include_str!("../../../scenarios/adsb.toml");
const APRS: &str = include_str!("../../../scenarios/aprs.toml");
const APRS_MICE: &str = include_str!("../../../scenarios/aprs-mice.toml");
const APRS_OBJECTS: &str = include_str!("../../../scenarios/aprs-objects.toml");
const ACARS: &str = include_str!("../../../scenarios/acars.toml");
const FLEX: &str = include_str!("../../../scenarios/flex.toml");
const EDACS: &str = include_str!("../../../scenarios/edacs.toml");
const EDACS_4800: &str = include_str!("../../../scenarios/edacs-4800.toml");
const EDACS_TRUNK: &str = include_str!("../../../scenarios/edacs-trunk.toml");
const ISM: &str = include_str!("../../../scenarios/ism.toml");
const DMR: &str = include_str!("../../../scenarios/dmr.toml");
const DMR_TRUNK: &str = include_str!("../../../scenarios/dmr-trunk.toml");
const VOICE_FILTERS: &str = include_str!("../../../scenarios/voice-filters.toml");
const VOICE_NR: &str = include_str!("../../../scenarios/voice-nr.toml");

pub const PRESET_NAMES: &[&str] = &[
    "three-nfm",
    "mixed-analog",
    "fsk-bursts",
    "pocsag",
    "adsb",
    "aprs",
    "aprs-mice",
    "aprs-objects",
    "acars",
    "flex",
    "edacs",
    "edacs_4800",
    "edacs-trunk",
    "ism",
    "dmr",
    "dmr-trunk",
    "voice-filters",
    "voice-nr",
];

/// Returns the default scenario with that name.
pub fn preset(name: &str) -> Option<Scenario> {
    let text = match name {
        "three-nfm" => THREE_NFM,
        "mixed-analog" => MIXED_ANALOG,
        "fsk-bursts" => FSK_BURSTS,
        "pocsag" => POCSAG,
        "adsb" => ADSB,
        "aprs" => APRS,
        "aprs-mice" => APRS_MICE,
        "aprs-objects" => APRS_OBJECTS,
        "acars" => ACARS,
        "flex" => FLEX,
        "edacs" => EDACS,
        "edacs_4800" => EDACS_4800,
        "edacs-trunk" => EDACS_TRUNK,
        "ism" => ISM,
        "dmr" => DMR,
        "dmr-trunk" => DMR_TRUNK,
        "voice-filters" => VOICE_FILTERS,
        "voice-nr" => VOICE_NR,
        _ => return None,
    };
    Some(Scenario::from_toml(text).expect("the embedded presets are valid"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_presets_load_and_roundtrip_through_toml() {
        for name in PRESET_NAMES {
            let sc = preset(name).unwrap();
            assert_eq!(&sc.name, name);
            assert_eq!(Scenario::from_toml(&sc.to_toml()).unwrap(), sc);
        }
        assert!(preset("nope").is_none());
    }
}
