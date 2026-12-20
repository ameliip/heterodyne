//! Declarative description of a test scenario (loadable from TOML).

use heterodyne_core::sigmf::DataType;
use serde::{Deserialize, Serialize};

use crate::acars::{ACARS_PREKEY_BITS, AcarsBitError, AcarsMessage, acars_duration_s};
use crate::adsb::{BitError, ModeSMessage, SimFrame, encode_all};
use crate::aprs::{APRS_BAUD, APRS_MAX_AUDIO_HZ, AprsPacket, aprs_symbols};
use crate::dmr::{
    DMR_BAUD, DMR_DEVIATION_HZ, DMR_SLOT_SYMBOLS, DmrBurstTruth, DmrCallTruth, DmrOptions, DmrTx,
    dmr_transmission, dmr_validate,
};
use crate::edacs::{
    EDACS_BAUD, EDACS_NARROW_BAUD, EdacsFrame, EdacsMessage, edacs_bits, edacs_default_deviation,
    edacs_frames_from_messages, edacs_padded_messages,
};
use crate::flex::{FLEX_DEVIATION_HZ, FLEX_FRAME_S, FlexFrame, FlexMessage, FlexMode, flex_frames};
use crate::ism::{IsmMessage, Pulse};
use crate::pocsag::{POCSAG_PREAMBLE_BITS, PocsagMessage, pocsag_bits};
use crate::provoice::{ImbeFrame, expanded_frames, provoice_bits, provoice_signal_infos};
use crate::tetra::{
    TETRA_BAUD, TETRA_FILTER_SPAN, TETRA_ROLLOFF, TETRA_SLOT_SYMBOLS, TetraBurstTruth, TetraCell,
    TetraTx, tetra_cell_transmission, tetra_trunk_transmission, tetra_validate,
};

#[derive(Debug, thiserror::Error)]
pub enum ScenarioError {
    #[error("invalid TOML scenario: {0}")]
    Parse(#[from] toml::de::Error),
    #[error("invalid scenario: {0}")]
    Invalid(String),
}

/// A simulated acquired band: sampling parameters, noise and the signals present.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub name: String,
    #[serde(default)]
    pub description: Option<String>,
    /// Sample rate in Hz.
    pub sample_rate: f64,
    /// Center frequency of the band in Hz.
    pub center_freq: f64,
    /// Total duration in seconds.
    pub duration_s: f64,
    /// Noise seed: same seed, same file.
    #[serde(default)]
    pub seed: u64,
    /// Total noise power over the whole band, in dBFS. Absent = no noise.
    #[serde(default)]
    pub noise_dbfs: Option<f64>,
    #[serde(default)]
    pub datatype: DataType,
    /// Impulsive noise (ignition, electric motors) added to the whole band. Absent = none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub impulse_noise: Option<ImpulseNoise>,
    #[serde(default)]
    pub signals: Vec<Signal>,
}

/// Short wideband impulses at random instants (Poisson arrivals), each with a random phase.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ImpulseNoise {
    /// Mean number of impulses per second.
    pub rate_hz: f64,
    /// Power of each impulse, in dBFS.
    pub level_dbfs: f64,
    /// Duration of each impulse, in µs (at least one sample).
    pub width_us: f64,
}

/// CTCSS deviation as a fraction of the voice deviation, when not given.
pub const CTCSS_DEFAULT_LEVEL: f64 = 0.15;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Signal {
    pub label: String,
    /// Carrier offset from the band center, in Hz.
    pub offset_hz: f64,
    /// Power of the unmodulated carrier, in dBFS.
    pub level_dbfs: f64,
    /// Start instant in seconds.
    #[serde(default)]
    pub start_s: f64,
    /// Duration in seconds. Absent = until the end of the file.
    #[serde(default)]
    pub duration_s: Option<f64>,
    pub modulation: Modulation,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub enum Modulation {
    /// Unmodulated carrier.
    Carrier,
    /// Double-sideband AM with carrier.
    Am {
        /// Modulation index, between 0 and 1.
        depth: f64,
        /// Modulating tone frequencies in Hz (equal amplitudes, normalized sum to 1).
        tones_hz: Vec<f64>,
        /// Tones keyed like syllables: `[on, off]` in seconds, with 5 ms ramps; the carrier
        /// stays on. Absent = steady tones.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        keying_s: Option<[f64; 2]>,
    },
    /// Narrowband FM.
    Nfm {
        /// Peak deviation in Hz.
        deviation_hz: f64,
        /// Modulating tone frequencies in Hz (equal amplitudes, normalized sum to 1).
        tones_hz: Vec<f64>,
        /// Sub-audio CTCSS tone in Hz, added to the voice tones. Absent = none.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ctcss_hz: Option<f64>,
        /// CTCSS deviation as a fraction of `deviation_hz` (absent = 0.15).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ctcss_level: Option<f64>,
        /// Voice tones keyed like syllables, as in `am`; the CTCSS stays steady.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        keying_s: Option<[f64; 2]>,
    },
    /// Two-level phase-continuous FSK with sharp edges. The signal lasts as long as the data.
    Fsk {
        /// Offset of each of the two frequencies from the carrier, in Hz.
        deviation_hz: f64,
        /// Symbols per second.
        baud: f64,
        /// Bits to transmit, in hexadecimal, most significant first; spaces, newlines and `_`
        /// are ignored. Bit 1 goes on the high frequency.
        data_hex: String,
        /// Swaps the two frequencies: bit 1 goes on the low frequency (as in POCSAG).
        #[serde(default)]
        invert: bool,
    },
    /// POCSAG transmission: preamble and batches with the messages, on sharp-edged FSK with
    /// bit 1 on the low frequency, as per the standard.
    Pocsag {
        /// 512, 1200 or 2400.
        baud: f64,
        /// Offset of each of the two frequencies from the carrier, in Hz.
        #[serde(default = "default_pocsag_deviation")]
        deviation_hz: f64,
        #[serde(default = "default_pocsag_preamble")]
        preamble_bits: u32,
        messages: Vec<PocsagMessage>,
    },
    /// Mode S (ADS-B) messages with 0.5 µs pulses at 1 Mbit/s, one every `interval_s`
    /// starting at the beginning of the signal. Requires at least 2 MS/s.
    Adsb {
        #[serde(default = "default_adsb_interval")]
        interval_s: f64,
        messages: Vec<ModeSMessage>,
        /// Bits flipped in transmission.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        errors: Vec<BitError>,
    },
    /// APRS packets (AX.25 UI) in Bell 202 AFSK at 1200 baud on narrowband FM, one
    /// continuous transmission: flag preamble, then the packets separated by flags.
    Aprs {
        /// FM deviation at full audio amplitude, in Hz.
        #[serde(default = "default_aprs_deviation")]
        deviation_hz: f64,
        /// Flags before the first packet (each lasts 6.7 ms).
        #[serde(default = "default_aprs_preamble")]
        preamble_flags: u32,
        /// Flags after each packet.
        #[serde(default = "default_aprs_gap")]
        gap_flags: u32,
        packets: Vec<AprsPacket>,
    },
    /// ACARS messages in MSK at 2400 bit/s (tones at 1200 and 2400 Hz) on AM, one carrier
    /// burst per message, separated by `gap_s`.
    Acars {
        /// AM modulation index of the MSK audio, between 0 and 1.
        #[serde(default = "default_acars_depth")]
        depth: f64,
        /// Bits at 1 before the synchronization (pre-key).
        #[serde(default = "default_acars_prekey")]
        prekey_bits: u32,
        /// Silence, without carrier, between one message and the next, in seconds.
        #[serde(default = "default_acars_gap")]
        gap_s: f64,
        /// Transmitter clock error (tones and bits together), in parts per million.
        #[serde(default, skip_serializing_if = "is_zero")]
        clock_ppm: f64,
        messages: Vec<AcarsMessage>,
        /// Bits flipped in transmission.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        errors: Vec<AcarsBitError>,
    },
    /// FLEX transmission: consecutive 1.875 s frames with the messages, in two- or four-level
    /// phase-continuous FSK (bit 1 on the high frequency).
    Flex {
        /// Bits per second of the data part: 1600, 3200 or 6400.
        bps: u32,
        /// Levels of the data part: 2 or 4 (defaults to 2, and 4 at 6400 bit/s).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        levels: Option<u8>,
        /// Cycle (0-14) and number (0-127) of the first frame.
        #[serde(default)]
        cycle: u8,
        #[serde(default)]
        frame: u8,
        /// Deviation of the outer levels in Hz.
        #[serde(default = "default_flex_deviation")]
        deviation_hz: f64,
        /// Transmitter symbol clock error, in parts per million.
        #[serde(default, skip_serializing_if = "is_zero")]
        clock_ppm: f64,
        messages: Vec<FlexMessage>,
    },
    /// ISM sensor transmissions in OOK (carrier on or off), one after the other with
    /// `gap_s` of silence between the end of one and the start of the next.
    Ook {
        #[serde(default = "default_ook_gap")]
        gap_s: f64,
        /// Transmitter clock error in parts per million: all durations shrink (positive) or
        /// stretch (negative).
        #[serde(default, skip_serializing_if = "is_zero")]
        clock_ppm: f64,
        /// Extra microseconds on every pulse (and fewer on the pause that follows), as in real
        /// transmitters that stretch the pulses.
        #[serde(default, skip_serializing_if = "is_zero")]
        pulse_extra_us: f64,
        messages: Vec<IsmMessage>,
    },
    /// DMR transmission in 4FSK at 4800 symbols/s: bursts with real synchronization, slot
    /// type and CACH, the rest (voice, LC, EMB) random.
    Dmr {
        /// `bs` (repeater: two continuous slots with the CACH), `ms` (terminal towards a
        /// repeater), `dm1` or `dm2` (direct mode, slot 1 or 2).
        station: String,
        #[serde(default = "default_color_code")]
        color_code: u8,
        /// Slot 1 bursts in order: `voice` (one superframe, six bursts of which the first
        /// carries the synchronization) or a data type (`vlc`, `tlc`, `csbk`, `idle`...).
        slot1: Vec<String>,
        /// Slot 2 bursts, repeater only; the shorter slot is filled with `idle`.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        slot2: Vec<String>,
        /// Deviation of the outer levels in Hz.
        #[serde(default = "default_dmr_deviation")]
        deviation_hz: f64,
        /// Transmitter symbol clock error, in parts per million.
        #[serde(default, skip_serializing_if = "is_zero")]
        clock_ppm: f64,
        /// Destination (talkgroup or user) and source of the calls; a burst may have
        /// others (`vlc=200,3001`).
        #[serde(default = "default_dmr_dst")]
        dst: u32,
        #[serde(default = "default_dmr_src")]
        src: u32,
        /// Calls between two users instead of group calls.
        #[serde(default, skip_serializing_if = "is_false")]
        private: bool,
        /// Short LC transmitted by the repeater in the CACH: `sys` (Tier III system
        /// parameters) or `conplus` (Connect Plus control channel), with `net` and `site`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        short_lc: Option<String>,
        #[serde(default = "default_dmr_net")]
        net: u16,
        #[serde(default = "default_dmr_net")]
        site: u16,
        /// Offset of the synthetic voice frame sequence, for distinct audio per signal.
        #[serde(default, skip_serializing_if = "is_zero_seed")]
        voice_seed: u64,
    },
    /// EDACS control channel in GFSK at 9600 baud (standard) or 4800 baud (narrowband),
    /// with BCH(40,28)-protected words in redundant pairs, continuous frames.
    Edacs {
        /// 9600 (standard, ±3 kHz) or 4800 (narrowband, ±1.5 kHz).
        #[serde(default = "default_edacs_baud")]
        baud: f64,
        /// Frequency shift of each level in Hz; by default 3 kHz at 9600 baud and 1.5 kHz at
        /// 4800 baud.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        deviation_hz: Option<f64>,
        /// Swap the two frequencies: bit 1 on the low frequency.
        #[serde(default, skip_serializing_if = "is_false")]
        invert: bool,
        /// Transmitter symbol clock error, in parts per million.
        #[serde(default, skip_serializing_if = "is_zero")]
        clock_ppm: f64,
        /// Raw frames, when the scenario gives the words directly (alternative to
        /// `messages`).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        frames: Vec<EdacsFrame>,
        /// Typed control-channel messages; the generator builds the frames from these.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        messages: Vec<EdacsMessage>,
    },
    /// EDACS ProVoice traffic channel: GFSK like the control channel, a 48-bit sync and one
    /// 144-bit IMBE codeword per 20 ms frame.
    ProVoice {
        /// 9600 (standard) or 4800 (narrowband).
        #[serde(default = "default_edacs_baud")]
        baud: f64,
        /// Frequency shift of each level in Hz; by default 3 kHz at 9600 baud and 1.5 kHz at
        /// 4800 baud.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        deviation_hz: Option<f64>,
        /// Swap the two frequencies: bit 1 on the low frequency.
        #[serde(default, skip_serializing_if = "is_false")]
        invert: bool,
        /// Transmitter symbol clock error, in parts per million.
        #[serde(default, skip_serializing_if = "is_zero")]
        clock_ppm: f64,
        /// Voice frames; `repeat` sends the same parameters more than once.
        #[serde(default)]
        frames: Vec<ImbeFrame>,
    },
    /// Continuous TETRA downlink in π/4-DQPSK at 18 000 symbols/s: synchronization and
    /// normal bursts with real training sequence, frequency field, phase bits and codes, the
    /// block content random.
    Tetra {
        /// Transmitted timeslots (14.17 ms each).
        slots: usize,
        /// Bursts in order, repeated: `sb`, `ndb`, `ndb_sf` (default: sb, ndb_sf, ndb,
        /// ndb_sf).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        pattern: Vec<String>,
        /// Transmitter symbol clock error, in parts per million.
        #[serde(default, skip_serializing_if = "is_zero")]
        clock_ppm: f64,
        /// Seed of the random block content.
        #[serde(default)]
        content_seed: u64,
        /// Cell: with this the blocks carry really encoded BSCH, AACH and MAC PDUs.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cell: Option<TetraCell>,
        /// Calls with the traffic on timeslots 2-4 of the carrier (block 39; requires the
        /// cell): usage marker in the AACH, TCH blocks, slot stealing.
        #[serde(default, skip_serializing_if = "is_false")]
        traffic: bool,
        /// Multi-carrier trunking (block 43): the calls that the generator puts on "another
        /// carrier" are really transmitted on a second downlink at the carrier number that
        /// follows the main one, so a trunk tracker can follow them. Requires `traffic`.
        #[serde(default, skip_serializing_if = "is_false")]
        trunk: bool,
    },
}

fn default_dmr_dst() -> u32 {
    100
}

fn default_dmr_src() -> u32 {
    22
}

fn default_dmr_net() -> u16 {
    1
}

fn default_edacs_baud() -> f64 {
    EDACS_BAUD
}

fn is_false(v: &bool) -> bool {
    !*v
}

fn default_color_code() -> u8 {
    1
}

fn default_dmr_deviation() -> f64 {
    DMR_DEVIATION_HZ
}

/// Options for the content of a `dmr` signal.
fn dmr_options(modulation: &Modulation) -> Result<DmrOptions, String> {
    let Modulation::Dmr {
        dst,
        src,
        private,
        short_lc,
        net,
        site,
        voice_seed,
        ..
    } = modulation
    else {
        return Ok(DmrOptions::default());
    };
    let short_lc = match short_lc.as_deref() {
        None => None,
        // Small model: 7-bit network, 5-bit site, registration required, CSC 0.
        Some("sys") => Some((
            2,
            1 << 22
                | u32::from(net.saturating_sub(1) & 0x7F) << 15
                | u32::from(site.saturating_sub(1) & 0x1F) << 10
                | 1 << 9,
        )),
        Some("conplus") => Some((
            0xA,
            u32::from(*net & 0xFF) << 12 | u32::from(*site & 0xFF) << 4,
        )),
        Some(other) => return Err(format!("unknown short_lc: {other} (sys or conplus)")),
    };
    Ok(DmrOptions {
        dst: *dst,
        src: *src,
        private: *private,
        short_lc,
        voice_seed: *voice_seed,
    })
}

/// Transmission of a `dmr` signal.
pub fn dmr_signal_tx(modulation: &Modulation) -> Result<DmrTx, String> {
    let Modulation::Dmr {
        station,
        color_code,
        slot1,
        slot2,
        ..
    } = modulation
    else {
        return Err("not a dmr signal".into());
    };
    dmr_transmission(
        station,
        *color_code,
        slot1,
        slot2,
        &dmr_options(modulation)?,
    )
}

/// Transmission of a `tetra` signal.
pub fn tetra_signal_tx(modulation: &Modulation) -> Option<TetraTx> {
    let Modulation::Tetra {
        slots,
        pattern,
        content_seed,
        cell,
        traffic,
        trunk,
        ..
    } = modulation
    else {
        return None;
    };
    tetra_validate(*slots, pattern).ok()?;
    if cell.as_ref().is_some_and(|c| c.validate().is_err()) {
        return None;
    }
    if *trunk {
        return Some(tetra_trunk_transmission(*slots, pattern, *content_seed, cell.as_ref()?).main);
    }
    Some(tetra_cell_transmission(
        *slots,
        pattern,
        *content_seed,
        cell.as_ref(),
        *traffic,
    ))
}

/// All carriers of a `tetra` signal with multi-carrier trunking: the offset relative to the
/// main carrier (0.0) and the transmission of each. Empty without `trunk`.
pub fn tetra_trunk_carriers(modulation: &Modulation) -> Option<Vec<(f64, TetraTx)>> {
    let Modulation::Tetra {
        slots,
        pattern,
        content_seed,
        cell,
        trunk,
        ..
    } = modulation
    else {
        return None;
    };
    if !*trunk {
        return None;
    }
    let cell = cell.as_ref()?;
    let trunk = tetra_trunk_transmission(*slots, pattern, *content_seed, cell);
    let mut out = Vec::with_capacity(1 + trunk.traffic.len());
    out.push((0.0, trunk.main));
    for (carrier, tx) in trunk.traffic {
        let rel = (i64::from(carrier) - i64::from(cell.main_carrier)) as f64 * 25_000.0;
        out.push((rel, tx));
    }
    Some(out)
}

fn tetra_period(modulation: &Modulation) -> f64 {
    let ppm = match modulation {
        Modulation::Tetra { clock_ppm, .. } => *clock_ppm,
        _ => 0.0,
    };
    1.0 / (TETRA_BAUD * (1.0 + ppm * 1e-6))
}

/// Bursts of a `tetra` signal, with the instant of the first symbol in seconds from the
/// beginning of the file (the signal starts at `start_s`); empty for other modulations.
pub fn tetra_signal_bursts(modulation: &Modulation, start_s: f64) -> Vec<TetraBurstTruth> {
    let period = tetra_period(modulation);
    tetra_signal_tx(modulation)
        .map(|tx| {
            tx.bursts
                .into_iter()
                .map(|mut b| {
                    b.start_s = start_s + b.start_s * period;
                    b
                })
                .collect()
        })
        .unwrap_or_default()
}

fn dmr_period(modulation: &Modulation) -> f64 {
    let ppm = match modulation {
        Modulation::Dmr { clock_ppm, .. } => *clock_ppm,
        _ => 0.0,
    };
    1.0 / (DMR_BAUD * (1.0 + ppm * 1e-6))
}

/// Bursts of a `dmr` signal, with the times in seconds from the beginning of the file (the
/// signal starts at `start_s`); empty for other modulations.
pub fn dmr_signal_bursts(modulation: &Modulation, start_s: f64) -> Vec<DmrBurstTruth> {
    let period = dmr_period(modulation);
    dmr_signal_tx(modulation)
        .map(|tx| {
            tx.bursts
                .into_iter()
                .map(|mut b| {
                    b.sync_end_s = start_s + b.sync_end_s * period;
                    b
                })
                .collect()
        })
        .unwrap_or_default()
}

/// Calls of a `dmr` signal, with the times in seconds from the beginning of the file.
pub fn dmr_signal_calls(modulation: &Modulation, start_s: f64) -> Vec<DmrCallTruth> {
    let period = dmr_period(modulation);
    dmr_signal_tx(modulation)
        .map(|tx| {
            tx.calls
                .into_iter()
                .map(|mut c| {
                    c.start_s = start_s + c.start_s * period;
                    c.end_s = start_s + c.end_s * period;
                    c
                })
                .collect()
        })
        .unwrap_or_default()
}

/// Short LC (SLCO and 24 data bits) that a `dmr` signal transmits, if it has one.
pub fn dmr_signal_short_lc(modulation: &Modulation) -> Option<(u8, u32)> {
    dmr_options(modulation).ok().and_then(|o| o.short_lc)
}

/// Conventional occupied bandwidth of an OOK signal (main lobe of the shortest pulses).
pub const OOK_OCCUPIED_BW_HZ: f64 = 10_000.0;

fn default_ook_gap() -> f64 {
    0.2
}

/// Pulses of an `ook` signal with the transmitter times (clock and stretched pulses),
/// and start instant of each message, in seconds from the beginning of the signal. The last
/// pause of each message is replaced by `gap_s`.
pub fn ook_timeline(modulation: &Modulation) -> (Vec<(f64, f64)>, Vec<f64>) {
    let Modulation::Ook {
        gap_s,
        clock_ppm,
        pulse_extra_us,
        messages,
    } = modulation
    else {
        return (Vec::new(), Vec::new());
    };
    let k = 1e-6 / (1.0 + clock_ppm * 1e-6);
    let mut on = Vec::new();
    let mut starts = Vec::new();
    let mut t = 0.0;
    for m in messages {
        starts.push(t);
        let pulses: Vec<Pulse> = m.pulses();
        for (i, (p, g)) in pulses.iter().enumerate() {
            let p = (p + pulse_extra_us) * k;
            on.push((t, t + p));
            t += p;
            if i + 1 < pulses.len() {
                t += (g - pulse_extra_us) * k;
            }
        }
        t += gap_s;
    }
    (on, starts)
}

fn default_flex_deviation() -> f64 {
    FLEX_DEVIATION_HZ
}

/// Mode of a `flex` signal.
pub fn flex_mode(modulation: &Modulation) -> Option<FlexMode> {
    match modulation {
        Modulation::Flex { bps, levels, .. } => Some(FlexMode {
            bps: *bps,
            levels: levels.unwrap_or(if *bps == 6400 { 4 } else { 2 }),
        }),
        _ => None,
    }
}

/// Frames transmitted by a `flex` signal; empty for other modulations.
pub fn flex_signal_frames(modulation: &Modulation) -> Vec<FlexFrame> {
    match (modulation, flex_mode(modulation)) {
        (
            Modulation::Flex {
                cycle,
                frame,
                messages,
                ..
            },
            Some(mode),
        ) => flex_frames(mode, *cycle, *frame, messages),
        _ => Vec::new(),
    }
}

/// Frames transmitted by an `edacs` signal; empty for other modulations.
pub fn edacs_signal_frames(modulation: &Modulation) -> Vec<EdacsFrame> {
    match modulation {
        Modulation::Edacs {
            frames, messages, ..
        } => {
            if frames.is_empty() {
                edacs_frames_from_messages(messages)
            } else {
                frames.clone()
            }
        }
        _ => Vec::new(),
    }
}

/// Messages carried by an `edacs` signal, including the idle words that pad the last
/// frame; empty for other modulations or for scenarios that give raw frames.
pub fn edacs_signal_messages(modulation: &Modulation) -> Vec<EdacsMessage> {
    match modulation {
        Modulation::Edacs { messages, .. } => edacs_padded_messages(messages),
        _ => Vec::new(),
    }
}

/// Voice frames transmitted by a `provoice` signal, with `repeat` already expanded; empty
/// for other modulations.
pub fn provoice_signal_frames(modulation: &Modulation) -> Vec<ImbeFrame> {
    match modulation {
        Modulation::ProVoice { frames, .. } => expanded_frames(frames),
        _ => Vec::new(),
    }
}

/// Information bits expected from each frame of a `provoice` signal; empty for other
/// modulations.
pub fn provoice_infos(modulation: &Modulation) -> Vec<[u8; 88]> {
    match modulation {
        Modulation::ProVoice { frames, .. } => provoice_signal_infos(frames),
        _ => Vec::new(),
    }
}

fn default_acars_depth() -> f64 {
    0.5
}

fn default_acars_prekey() -> u32 {
    ACARS_PREKEY_BITS
}

fn default_acars_gap() -> f64 {
    0.3
}

fn is_zero_seed(v: &u64) -> bool {
    *v == 0
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

/// Nominal occupied bandwidth of ACARS: AM with audio up to 2400 Hz.
pub const ACARS_OCCUPIED_BW_HZ: f64 = 4800.0;

/// Start instant (from the beginning of the signal) and duration of each message of an
/// `acars` signal, in seconds; empty for other modulations.
pub fn acars_bursts(modulation: &Modulation) -> Vec<(f64, f64)> {
    let Modulation::Acars {
        prekey_bits,
        gap_s,
        clock_ppm,
        messages,
        ..
    } = modulation
    else {
        return Vec::new();
    };
    let ratio = 1.0 + clock_ppm * 1e-6;
    let mut t = 0.0;
    messages
        .iter()
        .map(|m| {
            let d = acars_duration_s(m, *prekey_bits, ratio);
            let burst = (t, d);
            t += d + gap_s;
            burst
        })
        .collect()
}

fn default_aprs_deviation() -> f64 {
    3000.0
}

fn default_aprs_preamble() -> u32 {
    25
}

fn default_aprs_gap() -> u32 {
    8
}

fn default_adsb_interval() -> f64 {
    0.01
}

/// Minimum duration between two Mode S messages: 120 µs long message plus a margin.
const ADSB_MIN_INTERVAL_S: f64 = 150e-6;

/// Messages of an `adsb` signal, in transmission order; empty for other modulations.
pub fn mode_s_frames(modulation: &Modulation) -> Vec<SimFrame> {
    match modulation {
        Modulation::Adsb {
            messages, errors, ..
        } => encode_all(messages, errors),
        _ => Vec::new(),
    }
}

fn default_pocsag_deviation() -> f64 {
    4500.0
}

fn default_pocsag_preamble() -> u32 {
    POCSAG_PREAMBLE_BITS
}

/// Parameters of the underlying FSK modulator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FskParams {
    pub deviation_hz: f64,
    pub baud: f64,
    /// Bit 1 goes on the low frequency.
    pub invert: bool,
}

/// Converts a hexadecimal string to bits, most significant first. Spaces, newlines and `_`
/// are ignored; `None` on any other foreign character.
pub fn hex_to_bits(hex: &str) -> Option<Vec<bool>> {
    let mut bits = Vec::with_capacity(hex.len() * 4);
    for c in hex.chars().filter(|c| !c.is_whitespace() && *c != '_') {
        let nibble = c.to_digit(16)?;
        bits.extend((0..4).rev().map(|i| nibble >> i & 1 == 1));
    }
    Some(bits)
}

/// Converts the bits to hexadecimal, padding the last digit with zeros.
pub fn bits_to_hex(bits: &[bool]) -> String {
    bits.chunks(4)
        .map(|chunk| {
            let nibble = chunk
                .iter()
                .enumerate()
                .fold(0, |acc, (i, bit)| acc | u32::from(*bit) << (3 - i));
            char::from_digit(nibble, 16)
                .expect("four bits are one hexadecimal digit")
                .to_ascii_uppercase()
        })
        .collect()
}

impl Modulation {
    pub fn kind(&self) -> &'static str {
        match self {
            Modulation::Carrier => "carrier",
            Modulation::Am { .. } => "am",
            Modulation::Nfm { .. } => "nfm",
            Modulation::Fsk { .. } => "fsk",
            Modulation::Pocsag { .. } => "pocsag",
            Modulation::Adsb { .. } => "adsb",
            Modulation::Aprs { .. } => "aprs",
            Modulation::Acars { .. } => "acars",
            Modulation::Flex { .. } => "flex",
            Modulation::Ook { .. } => "ook",
            Modulation::Dmr { .. } => "dmr",
            Modulation::Edacs { .. } => "edacs",
            Modulation::ProVoice { .. } => "provoice",
            Modulation::Tetra { .. } => "tetra",
        }
    }

    pub fn tones_hz(&self) -> &[f64] {
        match self {
            Modulation::Carrier
            | Modulation::Fsk { .. }
            | Modulation::Pocsag { .. }
            | Modulation::Adsb { .. }
            | Modulation::Aprs { .. }
            | Modulation::Acars { .. }
            | Modulation::Flex { .. }
            | Modulation::Ook { .. }
            | Modulation::Dmr { .. }
            | Modulation::Edacs { .. }
            | Modulation::ProVoice { .. }
            | Modulation::Tetra { .. } => &[],
            Modulation::Am { tones_hz, .. } | Modulation::Nfm { tones_hz, .. } => tones_hz,
        }
    }

    /// FSK parameters of the two-level digital modulations; `None` for the analog ones.
    pub fn fsk_params(&self) -> Option<FskParams> {
        match *self {
            Modulation::Fsk {
                deviation_hz,
                baud,
                invert,
                ..
            } => Some(FskParams {
                deviation_hz,
                baud,
                invert,
            }),
            Modulation::Pocsag {
                deviation_hz, baud, ..
            } => Some(FskParams {
                deviation_hz,
                baud,
                invert: true,
            }),
            Modulation::Edacs {
                baud,
                deviation_hz,
                invert,
                clock_ppm,
                ..
            }
            | Modulation::ProVoice {
                baud,
                deviation_hz,
                invert,
                clock_ppm,
                ..
            } => Some(FskParams {
                deviation_hz: deviation_hz.unwrap_or_else(|| edacs_default_deviation(baud)),
                baud: baud * (1.0 + clock_ppm * 1e-6),
                invert,
            }),
            _ => None,
        }
    }

    /// Bits transmitted by a digital signal (for APRS the symbols on the line: `true` is the
    /// 1200 Hz tone); empty for other modulations.
    pub fn bits(&self) -> Vec<bool> {
        match self {
            Modulation::Fsk { data_hex, .. } => hex_to_bits(data_hex).unwrap_or_default(),
            Modulation::Pocsag {
                messages,
                preamble_bits,
                ..
            } => pocsag_bits(messages, *preamble_bits),
            Modulation::Aprs {
                packets,
                preamble_flags,
                gap_flags,
                ..
            } => aprs_symbols(packets, *preamble_flags, *gap_flags),
            Modulation::Edacs { .. } => edacs_bits(&edacs_signal_frames(self)),
            Modulation::ProVoice { frames, .. } => provoice_bits(frames),
            _ => Vec::new(),
        }
    }

    /// Own duration of the modulation in seconds, for those that transmit finite data.
    pub fn data_duration_s(&self) -> Option<f64> {
        if let Modulation::Adsb {
            interval_s,
            messages,
            ..
        } = self
        {
            return Some(messages.len() as f64 * interval_s);
        }
        if matches!(self, Modulation::Aprs { .. }) {
            return Some(self.bits().len() as f64 / APRS_BAUD);
        }
        if let Some((start, duration)) = acars_bursts(self).last() {
            return Some(start + duration);
        }
        if let Modulation::Ook { gap_s, .. } = self {
            let (on, _) = ook_timeline(self);
            return Some(on.last().map_or(0.0, |(_, end)| end + gap_s));
        }
        if let Modulation::Tetra { slots, .. } = self {
            // Reference symbol, timeslots and the filter tails.
            let symbols = 1 + slots * TETRA_SLOT_SYMBOLS + 2 * TETRA_FILTER_SPAN;
            return Some(symbols as f64 * tetra_period(self));
        }
        if let Modulation::Dmr { .. } = self {
            let symbols = dmr_signal_tx(self).map_or(DMR_SLOT_SYMBOLS, |tx| tx.levels.len());
            return Some(symbols as f64 * dmr_period(self));
        }
        if let Modulation::Flex { clock_ppm, .. } = self {
            let frames = flex_signal_frames(self).len() as f64;
            return Some(frames * FLEX_FRAME_S / (1.0 + clock_ppm * 1e-6));
        }
        self.fsk_params().map(|p| self.bits().len() as f64 / p.baud)
    }

    /// True for the modulations that transmit data (FSK, POCSAG, ADS-B, APRS, ACARS,
    /// FLEX).
    pub fn is_digital(&self) -> bool {
        self.fsk_params().is_some()
            || matches!(
                self,
                Modulation::Adsb { .. }
                    | Modulation::Aprs { .. }
                    | Modulation::Acars { .. }
                    | Modulation::Flex { .. }
                    | Modulation::Ook { .. }
                    | Modulation::Dmr { .. }
                    | Modulation::Tetra { .. }
            )
    }

    /// Nominal occupied bandwidth in Hz (AM: 2·f_max; NFM and FSK: Carson's rule, with half
    /// the symbol rate as modulating frequency; APRS: Carson with 2200 Hz; ADS-B:
    /// 1 MHz, conventional; ACARS: AM with audio up to 2400 Hz; FLEX: like FSK, at the
    /// data symbol rate).
    pub fn occupied_bw_hz(&self) -> f64 {
        let fmax = self.tones_hz().iter().copied().fold(0.0, f64::max);
        match self {
            Modulation::Carrier => 0.0,
            Modulation::Am { .. } => 2.0 * fmax,
            Modulation::Nfm {
                deviation_hz,
                ctcss_hz,
                ctcss_level,
                ..
            } => {
                let ctcss = ctcss_hz.map_or(0.0, |_| ctcss_level.unwrap_or(CTCSS_DEFAULT_LEVEL));
                2.0 * (deviation_hz * (1.0 + ctcss) + fmax)
            }
            Modulation::Fsk {
                deviation_hz, baud, ..
            }
            | Modulation::Pocsag {
                deviation_hz, baud, ..
            } => 2.0 * deviation_hz + baud,
            Modulation::Adsb { .. } => 1.0e6,
            Modulation::Aprs { deviation_hz, .. } => 2.0 * (deviation_hz + APRS_MAX_AUDIO_HZ),
            Modulation::Acars { .. } => ACARS_OCCUPIED_BW_HZ,
            Modulation::Flex { deviation_hz, .. } => {
                let baud = flex_mode(self).map_or(1600.0, |m| m.baud());
                2.0 * deviation_hz + baud
            }
            Modulation::Ook { .. } => OOK_OCCUPIED_BW_HZ,
            Modulation::Edacs {
                baud, deviation_hz, ..
            }
            | Modulation::ProVoice {
                baud, deviation_hz, ..
            } => {
                let deviation = deviation_hz.unwrap_or_else(|| edacs_default_deviation(*baud));
                2.0 * deviation + baud
            }
            // Outer levels plus half the filter bandwidth (roll-off 0.2).
            Modulation::Dmr { deviation_hz, .. } => 2.0 * deviation_hz + 1.2 * DMR_BAUD,
            Modulation::Tetra { .. } => (1.0 + TETRA_ROLLOFF) * TETRA_BAUD,
        }
    }
}

impl Signal {
    /// Sample interval `[start, end)` in which the signal is active. A signal that
    /// transmits data ends with it, even if `duration_s` is longer or absent.
    pub fn sample_range(&self, sample_rate: f64, total: u64) -> (u64, u64) {
        let start = ((self.start_s * sample_rate).round() as u64).min(total);
        let duration = match (self.duration_s, self.modulation.data_duration_s()) {
            (Some(d), Some(data)) => Some(d.min(data)),
            (d, data) => d.or(data),
        };
        let end = match duration {
            Some(d) => (((self.start_s + d) * sample_rate).round() as u64).min(total),
            None => total,
        };
        (start, end.max(start))
    }
}

impl Scenario {
    pub fn from_toml(text: &str) -> Result<Self, ScenarioError> {
        let sc: Scenario = toml::from_str(text)?;
        sc.validate()?;
        Ok(sc)
    }

    pub fn to_toml(&self) -> String {
        toml::to_string_pretty(self).expect("a scenario is always serializable to TOML")
    }

    pub fn total_samples(&self) -> u64 {
        (self.duration_s * self.sample_rate).round() as u64
    }

    pub fn validate(&self) -> Result<(), ScenarioError> {
        let bad = |msg: String| Err(ScenarioError::Invalid(msg));
        if !(self.sample_rate.is_finite() && self.sample_rate > 0.0) {
            return bad("sample_rate must be > 0".into());
        }
        if !(self.duration_s.is_finite() && self.duration_s > 0.0) {
            return bad("duration_s must be > 0".into());
        }
        if self.name.is_empty() || self.name.contains(['/', '\\', ':']) {
            return bad("name is empty or has characters not allowed in a file name".into());
        }
        if let Some(imp) = &self.impulse_noise {
            let ok = imp.rate_hz.is_finite()
                && imp.rate_hz > 0.0
                && imp.level_dbfs.is_finite()
                && imp.width_us.is_finite()
                && imp.width_us > 0.0
                && imp.width_us * 1e-6 * imp.rate_hz < 0.5;
            if !ok {
                return bad(
                    "impulse_noise: rate_hz and width_us must be > 0, with the impulses \
                     covering less than half of the time"
                        .into(),
                );
            }
        }
        let nyquist = self.sample_rate / 2.0;
        for s in &self.signals {
            let who = &s.label;
            if s.start_s < 0.0 || s.duration_s.is_some_and(|d| d <= 0.0) {
                return bad(format!("{who}: invalid start_s or duration_s"));
            }
            if s.start_s >= self.duration_s {
                return bad(format!("{who}: starts after the end of the file"));
            }
            match &s.modulation {
                Modulation::Carrier => {}
                Modulation::Am {
                    depth,
                    tones_hz,
                    keying_s,
                } => {
                    if !(0.0..=1.0).contains(depth) {
                        return bad(format!("{who}: depth must be between 0 and 1"));
                    }
                    check_tones(who, tones_hz)?;
                    check_keying(who, keying_s)?;
                }
                Modulation::Nfm {
                    deviation_hz,
                    tones_hz,
                    ctcss_hz,
                    ctcss_level,
                    keying_s,
                } => {
                    if *deviation_hz <= 0.0 {
                        return bad(format!("{who}: deviation_hz must be > 0"));
                    }
                    check_tones(who, tones_hz)?;
                    check_keying(who, keying_s)?;
                    if ctcss_hz.is_some_and(|f| !(f.is_finite() && f > 0.0 && f < 300.0)) {
                        return bad(format!("{who}: ctcss_hz must be between 0 and 300 Hz"));
                    }
                    if ctcss_level.is_some_and(|l| !(l.is_finite() && (0.0..=1.0).contains(&l))) {
                        return bad(format!("{who}: ctcss_level must be between 0 and 1"));
                    }
                }
                Modulation::Fsk {
                    deviation_hz,
                    baud,
                    data_hex,
                    ..
                } => {
                    if *deviation_hz <= 0.0 {
                        return bad(format!("{who}: deviation_hz must be > 0"));
                    }
                    if !(*baud > 0.0 && *baud <= self.sample_rate / 4.0) {
                        return bad(format!(
                            "{who}: baud must be between 0 and a quarter of sample_rate"
                        ));
                    }
                    match hex_to_bits(data_hex) {
                        Some(bits) if !bits.is_empty() => {}
                        _ => {
                            return bad(format!("{who}: data_hex must contain hexadecimal digits"));
                        }
                    }
                }
                Modulation::Pocsag {
                    baud,
                    deviation_hz,
                    messages,
                    ..
                } => {
                    if *deviation_hz <= 0.0 {
                        return bad(format!("{who}: deviation_hz must be > 0"));
                    }
                    if !(*baud > 0.0 && *baud <= self.sample_rate / 4.0) {
                        return bad(format!(
                            "{who}: baud must be between 0 and a quarter of sample_rate"
                        ));
                    }
                    for m in messages {
                        m.validate()
                            .or_else(|e| bad(format!("{who}: message at {}: {e}", m.address)))?;
                    }
                }
                Modulation::Adsb {
                    interval_s,
                    messages,
                    errors,
                } => {
                    if self.sample_rate < 2.0e6 {
                        return bad(format!("{who}: ADS-B requires at least 2 MS/s"));
                    }
                    if interval_s.is_nan() || *interval_s < ADSB_MIN_INTERVAL_S {
                        return bad(format!("{who}: interval_s must be at least 150 µs"));
                    }
                    if messages.is_empty() {
                        return bad(format!("{who}: at least one message is required"));
                    }
                    for (i, m) in messages.iter().enumerate() {
                        m.validate()
                            .or_else(|e| bad(format!("{who}: message {i}: {e}")))?;
                    }
                    if let Some(e) = errors.iter().find(|e| e.message >= messages.len()) {
                        return bad(format!(
                            "{who}: error on message {} which does not exist",
                            e.message
                        ));
                    }
                }
                Modulation::Aprs {
                    deviation_hz,
                    packets,
                    ..
                } => {
                    if *deviation_hz <= 0.0 {
                        return bad(format!("{who}: deviation_hz must be > 0"));
                    }
                    if self.sample_rate < 4.0 * APRS_BAUD * 4.0 {
                        return bad(format!("{who}: APRS requires at least 20 kS/s"));
                    }
                    if packets.is_empty() {
                        return bad(format!("{who}: at least one packet is required"));
                    }
                    for (i, p) in packets.iter().enumerate() {
                        p.validate()
                            .or_else(|e| bad(format!("{who}: packet {}: {e}", i + 1)))?;
                    }
                }
                Modulation::Acars {
                    depth,
                    gap_s,
                    clock_ppm,
                    messages,
                    errors,
                    ..
                } => {
                    if !(*depth > 0.0 && *depth <= 1.0) {
                        return bad(format!("{who}: depth must be between 0 and 1"));
                    }
                    if !(gap_s.is_finite() && *gap_s >= 0.0) {
                        return bad(format!("{who}: gap_s cannot be negative"));
                    }
                    if !(clock_ppm.is_finite() && clock_ppm.abs() <= 10_000.0) {
                        return bad(format!("{who}: clock_ppm must stay within ±10000"));
                    }
                    if self.sample_rate < 25_000.0 {
                        return bad(format!("{who}: ACARS requires at least 25 kS/s"));
                    }
                    if messages.is_empty() {
                        return bad(format!("{who}: at least one message is required"));
                    }
                    for (i, m) in messages.iter().enumerate() {
                        m.validate()
                            .or_else(|e| bad(format!("{who}: message {}: {e}", i + 1)))?;
                    }
                    for e in errors {
                        let Some(m) = messages.get(e.message) else {
                            return bad(format!(
                                "{who}: error on message {} which does not exist",
                                e.message
                            ));
                        };
                        if e.byte >= m.protected_bytes().len() || e.bit > 7 {
                            return bad(format!(
                                "{who}: error outside message {} (byte {}, bit {})",
                                e.message, e.byte, e.bit
                            ));
                        }
                    }
                }
                // Checked below, with the mode.
                Modulation::Flex { .. } => {}
                Modulation::Ook {
                    gap_s,
                    clock_ppm,
                    pulse_extra_us,
                    messages,
                } => {
                    if !(gap_s.is_finite() && *gap_s >= 0.03) {
                        return bad(format!("{who}: gap_s must be at least 0.03 s"));
                    }
                    if !(clock_ppm.is_finite() && clock_ppm.abs() <= 100_000.0) {
                        return bad(format!("{who}: clock_ppm must stay within ±100000"));
                    }
                    if !(pulse_extra_us.is_finite() && pulse_extra_us.abs() <= 150.0) {
                        return bad(format!("{who}: pulse_extra_us must stay within ±150"));
                    }
                    if messages.is_empty() {
                        return bad(format!("{who}: at least one message is required"));
                    }
                    if self.sample_rate < 100_000.0 {
                        return bad(format!("{who}: OOK requires at least 100 kS/s"));
                    }
                    for (i, m) in messages.iter().enumerate() {
                        m.validate()
                            .or_else(|e| bad(format!("{who}: message {}: {e}", i + 1)))?;
                    }
                }
                Modulation::Tetra {
                    slots,
                    pattern,
                    clock_ppm,
                    cell,
                    traffic,
                    trunk,
                    ..
                } => {
                    tetra_validate(*slots, pattern).or_else(|e| bad(format!("{who}: {e}")))?;
                    if *traffic && cell.is_none() {
                        return bad(format!("{who}: traffic requires the cell"));
                    }
                    if *trunk && !*traffic {
                        return bad(format!("{who}: trunking requires traffic"));
                    }
                    if *trunk && cell.is_none() {
                        return bad(format!("{who}: trunking requires the cell"));
                    }
                    if let Some(c) = cell {
                        c.validate().or_else(|e| bad(format!("{who}: cell: {e}")))?;
                    }
                    if !(clock_ppm.is_finite() && clock_ppm.abs() <= 1000.0) {
                        return bad(format!("{who}: clock_ppm must stay within ±1000"));
                    }
                    if self.sample_rate < 4.0 * TETRA_BAUD {
                        return bad(format!("{who}: TETRA requires at least 72 kS/s"));
                    }
                }
                Modulation::Dmr {
                    station,
                    color_code,
                    slot1,
                    slot2,
                    deviation_hz,
                    clock_ppm,
                    ..
                } => {
                    let options = match dmr_options(&s.modulation) {
                        Ok(o) => o,
                        Err(e) => return bad(format!("{who}: {e}")),
                    };
                    dmr_validate(station, *color_code, slot1, slot2, &options)
                        .or_else(|e| bad(format!("{who}: {e}")))?;
                    if !(*deviation_hz > 0.0 && *deviation_hz < 5000.0) {
                        return bad(format!("{who}: deviation_hz must be between 0 and 5 kHz"));
                    }
                    if !(clock_ppm.is_finite() && clock_ppm.abs() <= 10_000.0) {
                        return bad(format!("{who}: clock_ppm must stay within ±10000"));
                    }
                    if self.sample_rate < 6.0 * DMR_BAUD {
                        return bad(format!("{who}: DMR requires at least 28.8 kS/s"));
                    }
                }
                Modulation::Edacs {
                    baud,
                    deviation_hz,
                    clock_ppm,
                    frames,
                    messages,
                    ..
                } => {
                    if !(*baud == EDACS_BAUD || *baud == EDACS_NARROW_BAUD) {
                        return bad(format!(
                            "{who}: baud must be {EDACS_BAUD:.0} (standard) or \
                             {EDACS_NARROW_BAUD:.0} (narrowband)"
                        ));
                    }
                    let deviation = deviation_hz.unwrap_or_else(|| edacs_default_deviation(*baud));
                    if !(deviation > 0.0 && deviation < 10_000.0) {
                        return bad(format!("{who}: deviation_hz must be between 0 and 10 kHz"));
                    }
                    if !(clock_ppm.is_finite() && clock_ppm.abs() <= 10_000.0) {
                        return bad(format!("{who}: clock_ppm must stay within ±10000"));
                    }
                    if frames.is_empty() && messages.is_empty() {
                        return bad(format!("{who}: at least one message or frame is required"));
                    }
                    if !frames.is_empty() && !messages.is_empty() {
                        return bad(format!(
                            "{who}: `frames` and `messages` are alternatives, not both"
                        ));
                    }
                    for (i, f) in frames.iter().enumerate() {
                        f.validate()
                            .or_else(|e| bad(format!("{who}: frame {}: {e}", i + 1)))?;
                    }
                    for (i, m) in messages.iter().enumerate() {
                        m.validate()
                            .or_else(|e| bad(format!("{who}: message {}: {e}", i + 1)))?;
                    }
                    if self.sample_rate < 6.0 * baud {
                        return bad(format!(
                            "{who}: EDACS at {baud:.0} baud requires at least {:.1} kS/s",
                            6.0 * baud / 1e3
                        ));
                    }
                }
                Modulation::ProVoice {
                    baud,
                    deviation_hz,
                    clock_ppm,
                    frames,
                    ..
                } => {
                    if !(*baud == EDACS_BAUD || *baud == EDACS_NARROW_BAUD) {
                        return bad(format!(
                            "{who}: baud must be {EDACS_BAUD:.0} (standard) or \
                             {EDACS_NARROW_BAUD:.0} (narrowband)"
                        ));
                    }
                    let deviation = deviation_hz.unwrap_or_else(|| edacs_default_deviation(*baud));
                    if !(deviation > 0.0 && deviation < 10_000.0) {
                        return bad(format!("{who}: deviation_hz must be between 0 and 10 kHz"));
                    }
                    if !(clock_ppm.is_finite() && clock_ppm.abs() <= 10_000.0) {
                        return bad(format!("{who}: clock_ppm must stay within ±10000"));
                    }
                    if frames.is_empty() {
                        return bad(format!("{who}: at least one ProVoice frame is required"));
                    }
                    for (i, frame) in frames.iter().enumerate() {
                        frame
                            .validate()
                            .or_else(|e| bad(format!("{who}: frame {}: {e}", i + 1)))?;
                    }
                    if self.sample_rate < 6.0 * baud {
                        return bad(format!(
                            "{who}: ProVoice at {baud:.0} baud requires at least {:.1} kS/s",
                            6.0 * baud / 1e3
                        ));
                    }
                }
            }
            if let (
                Modulation::Flex {
                    deviation_hz,
                    clock_ppm,
                    messages,
                    cycle,
                    frame,
                    ..
                },
                Some(mode),
            ) = (&s.modulation, flex_mode(&s.modulation))
            {
                mode.validate().or_else(|e| bad(format!("{who}: {e}")))?;
                if !(*deviation_hz > 0.0 && *deviation_hz < 20_000.0) {
                    return bad(format!("{who}: deviation_hz must be between 0 and 20 kHz"));
                }
                if !(clock_ppm.is_finite() && clock_ppm.abs() <= 10_000.0) {
                    return bad(format!("{who}: clock_ppm must stay within ±10000"));
                }
                if *cycle > 14 || *frame > 127 {
                    return bad(format!(
                        "{who}: cycle goes from 0 to 14 and frame from 0 to 127"
                    ));
                }
                if self.sample_rate < 16.0 * mode.baud() {
                    return bad(format!(
                        "{who}: FLEX at {} baud requires at least {:.0} kS/s",
                        mode.baud(),
                        16.0 * mode.baud() / 1e3
                    ));
                }
                if messages.is_empty() {
                    return bad(format!("{who}: at least one message is required"));
                }
                for m in messages {
                    m.validate(mode)
                        .or_else(|e| bad(format!("{who}: capcode {}: {e}", m.capcode)))?;
                }
            }
            let edge = s.offset_hz.abs() + s.modulation.occupied_bw_hz() / 2.0;
            if edge >= nyquist {
                return bad(format!(
                    "{who}: occupies up to ±{edge:.0} Hz but the band reaches only ±{nyquist:.0} Hz"
                ));
            }
        }
        Ok(())
    }
}

/// Keying of the tones: two durations above the 5 ms ramps.
fn check_keying(who: &str, keying_s: &Option<[f64; 2]>) -> Result<(), ScenarioError> {
    if let Some([on, off]) = keying_s
        && !(on.is_finite() && off.is_finite() && *on >= 0.02 && *off >= 0.02)
    {
        return Err(ScenarioError::Invalid(format!(
            "{who}: keying_s must be [on, off] with both at least 0.02 s"
        )));
    }
    Ok(())
}

fn check_tones(who: &str, tones: &[f64]) -> Result<(), ScenarioError> {
    if tones.is_empty() || tones.iter().any(|f| !(f.is_finite() && *f > 0.0)) {
        return Err(ScenarioError::Invalid(format!(
            "{who}: tones_hz must contain at least one frequency > 0"
        )));
    }
    Ok(())
}
