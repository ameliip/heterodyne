//! EDACS control-channel encoder for simulated scenarios: frames, BCH(40,28) and
//! interleaving.
//!
//! The decoder lives in `heterodyne-decoders` and does not share this code: here the parity
//! is computed by polynomial division, there by syndrome lookup.
//!
//! A frame is 288 bits: the 48-bit sync word plus six 40-bit words in redundant pairs
//! A,A,B,B,C,C. Bit `i` of the payload is bit `i / 6` of word `i % 6`, most significant bit
//! first.

use std::fmt;

use serde::{Deserialize, Serialize};

/// Standard EDACS symbol rate.
pub const EDACS_BAUD: f64 = 9_600.0;
/// Narrowband EDACS symbol rate.
pub const EDACS_NARROW_BAUD: f64 = 4_800.0;
/// Frequency shift of each level for the standard profile, in Hz.
pub const EDACS_DEVIATION_HZ: f64 = 3_000.0;
/// Frequency shift of each level for the narrowband profile, in Hz.
pub const EDACS_NARROW_DEVIATION_HZ: f64 = 1_500.0;
/// Frame duration at 9600 baud.
pub const EDACS_FRAME_S: f64 = 0.030;
/// Framing sync word.
pub const EDACS_SYNC: u64 = 0x5555_5712_5555;
pub const EDACS_SYNC_BITS: u32 = 48;
pub const EDACS_WORD_BITS: u32 = 40;
pub const EDACS_WORDS: usize = 6;
pub const EDACS_PAYLOAD_BITS: usize = EDACS_WORDS * EDACS_WORD_BITS as usize;
pub const EDACS_FRAME_BITS: usize = EDACS_SYNC_BITS as usize + EDACS_PAYLOAD_BITS;
/// Alternating bits before the first frame: the simulated transmitter keys up and the
/// receiver settles its filter and clock before the first sync. Long enough that the very
/// first frame is decoded as well as the others, even with a fast symbol clock.
pub const EDACS_PREAMBLE_BITS: usize = 256;
/// Alternating bits after the last frame, so the envelope ramps down after a clean frame.
pub const EDACS_TAIL_BITS: usize = 128;
/// Bits of information in each word.
pub const EDACS_INFO_BITS: u32 = 28;
/// Distinct words carried by a frame (A, B and C).
pub const EDACS_DISTINCT_WORDS: usize = 3;

/// BCH(40,28) generator, shortened from BCH(63,51): x^12 + x^10 + x^8 + x^5 + x^4 + x^3 + 1.
const GENERATOR: u32 = 0x1539;

/// One frame of a control channel: the three distinct words.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct EdacsFrame {
    pub a: u32,
    pub b: u32,
    pub c: u32,
}

impl EdacsFrame {
    pub fn validate(&self) -> Result<(), String> {
        let max = 1 << EDACS_INFO_BITS;
        for (name, value) in [("a", self.a), ("b", self.b), ("c", self.c)] {
            if value >= max {
                return Err(format!(
                    "{name} = {value:#x} does not fit in {EDACS_INFO_BITS} bits"
                ));
            }
        }
        Ok(())
    }
}

/// Default frequency shift for a symbol rate: 3 kHz at 9600 baud, 1.5 kHz at 4800.
pub fn edacs_default_deviation(baud: f64) -> f64 {
    if baud == EDACS_NARROW_BAUD {
        EDACS_NARROW_DEVIATION_HZ
    } else {
        EDACS_DEVIATION_HZ
    }
}

/// Encodes 28 information bits into a systematic 40-bit codeword.
pub fn edacs_codeword(info: u32) -> u64 {
    let info = u64::from(info & ((1 << EDACS_INFO_BITS) - 1));
    let mut rem = info << 12;
    for bit in (12..u64::from(EDACS_WORD_BITS)).rev() {
        if rem >> bit & 1 == 1 {
            rem ^= u64::from(GENERATOR) << (bit - 12);
        }
    }
    info << 12 | rem
}

/// Bits of one frame: sync, then the six words interleaved in pairs A,A,B,B,C,C.
pub fn edacs_frame_bits(frame: &EdacsFrame) -> Vec<bool> {
    let words = [
        edacs_codeword(frame.a),
        edacs_codeword(frame.a),
        edacs_codeword(frame.b),
        edacs_codeword(frame.b),
        edacs_codeword(frame.c),
        edacs_codeword(frame.c),
    ];
    let mut bits = Vec::with_capacity(EDACS_FRAME_BITS);
    bits.extend((0..EDACS_SYNC_BITS).rev().map(|i| EDACS_SYNC >> i & 1 == 1));
    bits.extend((0..EDACS_PAYLOAD_BITS).map(|i| {
        words[i % EDACS_WORDS] >> (EDACS_WORD_BITS - 1 - (i / EDACS_WORDS) as u32) & 1 == 1
    }));
    bits
}

/// Bits of consecutive frames: an alternating key-up preamble, the frames, and an
/// alternating tail after the last one.
pub fn edacs_bits(frames: &[EdacsFrame]) -> Vec<bool> {
    let mut bits =
        Vec::with_capacity(EDACS_PREAMBLE_BITS + frames.len() * EDACS_FRAME_BITS + EDACS_TAIL_BITS);
    bits.extend((0..EDACS_PREAMBLE_BITS).map(|i| i % 2 == 0));
    bits.extend(frames.iter().flat_map(edacs_frame_bits));
    bits.extend((0..EDACS_TAIL_BITS).map(|i| i % 2 == 0));
    bits
}

/// Command values used by the generator, matching the decoder's table.
pub mod opcode {
    pub const IDLE: u8 = 0x00;
    pub const GROUP_VOICE_GRANT: u8 = 0x01;
    pub const PROVOICE_GRANT: u8 = 0x02;
    pub const INDIVIDUAL_CALL: u8 = 0x03;
    pub const DATA_GRANT: u8 = 0x04;
    pub const SYSTEM_ID: u8 = 0x05;
    pub const ADJACENT_SITE: u8 = 0x06;
    pub const AFFILIATION: u8 = 0x07;
    pub const REGISTRATION: u8 = 0x08;
    pub const EMERGENCY: u8 = 0x09;
    pub const PATCH: u8 = 0x0A;
    pub const STATUS_UPDATE: u8 = 0x0B;
    pub const CALLER: u8 = 0x1E;
    pub const TALKGROUP: u8 = 0x1F;
}

/// Builds the 28-bit information field of a CCW.
pub fn ccw_word(command: u8, status: u8, lcn: u8, address: u16) -> u32 {
    (u32::from(command & 0x1F) << 23)
        | (u32::from(status & 0x07) << 20)
        | (u32::from(lcn & 0x0F) << 16)
        | u32::from(address)
}

/// Voice service of an individual call.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum EdacsService {
    #[serde(rename = "analog")]
    Analog,
    #[serde(rename = "provoice")]
    ProVoice,
}

impl fmt::Display for EdacsService {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EdacsService::Analog => write!(f, "analog"),
            EdacsService::ProVoice => write!(f, "ProVoice"),
        }
    }
}

/// A control-channel message as the generator knows it, independently of the decoder.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum EdacsMessage {
    Idle,
    GroupVoiceGrant {
        lcn: u8,
        talkgroup: u16,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        caller_lid: Option<u16>,
        #[serde(default, skip_serializing_if = "is_false")]
        emergency: bool,
        #[serde(default, skip_serializing_if = "is_false")]
        patch: bool,
    },
    ProVoiceGrant {
        lcn: u8,
        talkgroup: u16,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        caller_lid: Option<u16>,
        #[serde(default, skip_serializing_if = "is_false")]
        emergency: bool,
        #[serde(default, skip_serializing_if = "is_false")]
        patch: bool,
        #[serde(default, skip_serializing_if = "is_false")]
        encrypted: bool,
    },
    IndividualCall {
        lcn: u8,
        target_lid: u16,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        caller_lid: Option<u16>,
        service: EdacsService,
        #[serde(default, skip_serializing_if = "is_false")]
        emergency: bool,
        #[serde(default, skip_serializing_if = "is_false")]
        encrypted: bool,
    },
    DataGrant {
        lcn: u8,
        address: u16,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        caller_lid: Option<u16>,
    },
    SystemId {
        system_id: u16,
        site_id: u8,
        control_lcn: u8,
    },
    AdjacentSite {
        site_id: u16,
        control_lcn: u8,
        status: u8,
    },
    Affiliation {
        lid: u16,
        talkgroup: u16,
    },
    Registration {
        lid: u16,
        talkgroup: u16,
    },
    Emergency {
        lcn: u8,
        address: u16,
        status: u8,
    },
    Patch {
        lcn: u8,
        talkgroup: u16,
        patch: u8,
    },
    StatusUpdate {
        lid: u16,
        status: u8,
    },
}

fn is_false(value: &bool) -> bool {
    !*value
}

impl EdacsMessage {
    /// The CCW information fields this message transmits, in order.
    pub fn words(&self) -> Vec<u32> {
        use opcode::*;
        match self {
            EdacsMessage::Idle => vec![ccw_word(IDLE, 0, 0, 0)],
            EdacsMessage::GroupVoiceGrant {
                lcn,
                talkgroup,
                caller_lid,
                emergency,
                patch,
            } => vec![
                ccw_word(
                    GROUP_VOICE_GRANT,
                    u8::from(*emergency) << 2 | u8::from(*patch) << 1,
                    *lcn,
                    *talkgroup,
                ),
                ccw_word(CALLER, 0, 0, caller_lid.unwrap_or(0)),
            ],
            EdacsMessage::ProVoiceGrant {
                lcn,
                talkgroup,
                caller_lid,
                emergency,
                patch,
                encrypted,
            } => vec![
                ccw_word(
                    PROVOICE_GRANT,
                    u8::from(*emergency) << 2 | u8::from(*patch) << 1 | u8::from(*encrypted),
                    *lcn,
                    *talkgroup,
                ),
                ccw_word(CALLER, 0, 0, caller_lid.unwrap_or(0)),
            ],
            EdacsMessage::IndividualCall {
                lcn,
                target_lid,
                caller_lid,
                service,
                emergency,
                encrypted,
            } => vec![
                ccw_word(
                    INDIVIDUAL_CALL,
                    u8::from(*emergency) << 2
                        | u8::from(*service == EdacsService::ProVoice) << 1
                        | u8::from(*encrypted),
                    *lcn,
                    *target_lid,
                ),
                ccw_word(CALLER, 0, 0, caller_lid.unwrap_or(0)),
            ],
            EdacsMessage::DataGrant {
                lcn,
                address,
                caller_lid,
            } => vec![
                ccw_word(DATA_GRANT, 0, *lcn, *address),
                ccw_word(CALLER, 0, 0, caller_lid.unwrap_or(0)),
            ],
            EdacsMessage::SystemId {
                system_id,
                site_id,
                control_lcn,
            } => vec![ccw_word(SYSTEM_ID, *site_id, *control_lcn, *system_id)],
            EdacsMessage::AdjacentSite {
                site_id,
                control_lcn,
                status,
            } => vec![ccw_word(ADJACENT_SITE, *status, *control_lcn, *site_id)],
            EdacsMessage::Affiliation { lid, talkgroup } => vec![
                ccw_word(AFFILIATION, 0, 0, *lid),
                ccw_word(TALKGROUP, 0, 0, *talkgroup),
            ],
            EdacsMessage::Registration { lid, talkgroup } => vec![
                ccw_word(REGISTRATION, 0, 0, *lid),
                ccw_word(TALKGROUP, 0, 0, *talkgroup),
            ],
            EdacsMessage::Emergency {
                lcn,
                address,
                status,
            } => vec![ccw_word(EMERGENCY, *status, *lcn, *address)],
            EdacsMessage::Patch {
                lcn,
                talkgroup,
                patch,
            } => vec![ccw_word(PATCH, *patch, *lcn, *talkgroup)],
            EdacsMessage::StatusUpdate { lid, status } => {
                vec![ccw_word(STATUS_UPDATE, *status, 0, *lid)]
            }
        }
    }

    /// Checks that every field fits the bits the word format gives it.
    pub fn validate(&self) -> Result<(), String> {
        use EdacsMessage::*;
        let check = |name: &str, value: u32, max: u32| {
            if value > max {
                Err(format!("{name} = {value} does not fit in {max}"))
            } else {
                Ok(())
            }
        };
        match self {
            Idle => Ok(()),
            GroupVoiceGrant {
                lcn, caller_lid, ..
            }
            | ProVoiceGrant {
                lcn, caller_lid, ..
            } => {
                check("lcn", u32::from(*lcn), 15)?;
                check_caller(*caller_lid)
            }
            IndividualCall {
                lcn, caller_lid, ..
            } => {
                check("lcn", u32::from(*lcn), 15)?;
                check_caller(*caller_lid)
            }
            DataGrant {
                lcn, caller_lid, ..
            } => {
                check("lcn", u32::from(*lcn), 15)?;
                check_caller(*caller_lid)
            }
            SystemId {
                site_id,
                control_lcn,
                ..
            } => {
                check("site_id", u32::from(*site_id), 7)?;
                check("control_lcn", u32::from(*control_lcn), 15)
            }
            AdjacentSite {
                control_lcn,
                status,
                ..
            } => {
                check("control_lcn", u32::from(*control_lcn), 15)?;
                check("status", u32::from(*status), 7)
            }
            Affiliation { .. } | Registration { .. } => Ok(()),
            Emergency { lcn, status, .. } => {
                check("lcn", u32::from(*lcn), 15)?;
                check("status", u32::from(*status), 7)
            }
            Patch { lcn, patch, .. } => {
                check("lcn", u32::from(*lcn), 15)?;
                check("patch", u32::from(*patch), 7)
            }
            StatusUpdate { status, .. } => check("status", u32::from(*status), 7),
        }
    }
}

fn check_caller(caller: Option<u16>) -> Result<(), String> {
    match caller {
        Some(0) => Err("caller_lid = 0 means absent: remove the field".into()),
        _ => Ok(()),
    }
}

impl fmt::Display for EdacsMessage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EdacsMessage::Idle => write!(f, "idle"),
            EdacsMessage::GroupVoiceGrant {
                lcn,
                talkgroup,
                caller_lid,
                emergency,
                patch,
            } => {
                write!(f, "group voice grant  LCN {lcn}  TG {talkgroup}")?;
                opt_lid(f, *caller_lid)?;
                flags(f, *emergency, *patch, false)
            }
            EdacsMessage::ProVoiceGrant {
                lcn,
                talkgroup,
                caller_lid,
                emergency,
                patch,
                encrypted,
            } => {
                write!(f, "ProVoice grant  LCN {lcn}  TG {talkgroup}")?;
                opt_lid(f, *caller_lid)?;
                flags(f, *emergency, *patch, *encrypted)
            }
            EdacsMessage::IndividualCall {
                lcn,
                target_lid,
                caller_lid,
                service,
                emergency,
                encrypted,
            } => {
                write!(
                    f,
                    "individual call  LCN {lcn}  target {target_lid}  {service}"
                )?;
                opt_lid(f, *caller_lid)?;
                flags(f, *emergency, false, *encrypted)
            }
            EdacsMessage::DataGrant {
                lcn,
                address,
                caller_lid,
            } => {
                write!(f, "data grant  LCN {lcn}  address {address}")?;
                opt_lid(f, *caller_lid)
            }
            EdacsMessage::SystemId {
                system_id,
                site_id,
                control_lcn,
            } => write!(
                f,
                "system id  system {system_id}  site {site_id}  control LCN {control_lcn}"
            ),
            EdacsMessage::AdjacentSite {
                site_id,
                control_lcn,
                status,
            } => write!(
                f,
                "adjacent site  site {site_id}  control LCN {control_lcn}  status {status}"
            ),
            EdacsMessage::Affiliation { lid, talkgroup } => {
                write!(f, "affiliation  LID {lid}  TG {talkgroup}")
            }
            EdacsMessage::Registration { lid, talkgroup } => {
                write!(f, "registration  LID {lid}  TG {talkgroup}")
            }
            EdacsMessage::Emergency {
                lcn,
                address,
                status,
            } => write!(
                f,
                "emergency  LCN {lcn}  address {address}  status {status}"
            ),
            EdacsMessage::Patch {
                lcn,
                talkgroup,
                patch,
            } => write!(f, "patch  LCN {lcn}  TG {talkgroup}  patch {patch}"),
            EdacsMessage::StatusUpdate { lid, status } => {
                write!(f, "status update  LID {lid}  status {status}")
            }
        }
    }
}

fn opt_lid(f: &mut fmt::Formatter<'_>, caller: Option<u16>) -> fmt::Result {
    match caller {
        Some(caller) => write!(f, "  caller {caller}"),
        None => write!(f, "  caller -"),
    }
}

fn flags(f: &mut fmt::Formatter<'_>, emergency: bool, patch: bool, encrypted: bool) -> fmt::Result {
    if emergency {
        write!(f, "  emergency")?;
    }
    if patch {
        write!(f, "  patch")?;
    }
    if encrypted {
        write!(f, "  encrypted")?;
    }
    Ok(())
}

/// Flattens messages into words.
pub fn edacs_message_words(messages: &[EdacsMessage]) -> Vec<u32> {
    messages.iter().flat_map(EdacsMessage::words).collect()
}

/// Builds the transmitted frames from typed messages, padding the last frame with idle
/// words.
pub fn edacs_frames_from_messages(messages: &[EdacsMessage]) -> Vec<EdacsFrame> {
    let mut words = edacs_message_words(messages);
    while !words.len().is_multiple_of(EDACS_DISTINCT_WORDS) {
        words.push(0);
    }
    words
        .chunks(EDACS_DISTINCT_WORDS)
        .map(|words| EdacsFrame {
            a: words[0],
            b: words[1],
            c: words[2],
        })
        .collect()
}

/// The messages a receiver sees, including the idle messages that pad the last frame.
pub fn edacs_padded_messages(messages: &[EdacsMessage]) -> Vec<EdacsMessage> {
    let mut out = messages.to_vec();
    let words = edacs_message_words(messages).len();
    let pad = (EDACS_DISTINCT_WORDS - words % EDACS_DISTINCT_WORDS) % EDACS_DISTINCT_WORDS;
    out.extend(std::iter::repeat_n(EdacsMessage::Idle, pad));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Independent check: the codeword is divisible by the generator.
    fn divisible(word: u64) -> bool {
        let mut rem = word;
        for bit in (12..64).rev() {
            if rem >> bit & 1 == 1 {
                rem ^= u64::from(GENERATOR) << (bit - 12);
            }
        }
        rem == 0
    }

    #[test]
    fn codewords_are_systematic_and_divisible() {
        assert_eq!(edacs_codeword(0), 0);
        // x^12 divided by the generator leaves the generator itself.
        assert_eq!(edacs_codeword(1), u64::from(GENERATOR));
        for info in [0x0012_3456, 0x00AB_CDEF, 0x0FFF_FFFF, 0x0076_5432] {
            let word = edacs_codeword(info);
            assert_eq!(word >> 12, u64::from(info));
            assert!(divisible(word), "{word:#x}");
        }
    }

    #[test]
    fn frames_start_with_the_sync_and_interleave_the_pairs() {
        let frame = EdacsFrame {
            a: 0x0012_3456,
            b: 0x00AB_CDEF,
            c: 0x0076_5432,
        };
        let bits = edacs_frame_bits(&frame);
        assert_eq!(bits.len(), EDACS_FRAME_BITS);
        let sync: Vec<bool> = (0..EDACS_SYNC_BITS)
            .rev()
            .map(|i| EDACS_SYNC >> i & 1 == 1)
            .collect();
        assert_eq!(&bits[..EDACS_SYNC_BITS as usize], sync.as_slice());
        let words = [
            edacs_codeword(frame.a),
            edacs_codeword(frame.a),
            edacs_codeword(frame.b),
            edacs_codeword(frame.b),
            edacs_codeword(frame.c),
            edacs_codeword(frame.c),
        ];
        for i in 0..EDACS_PAYLOAD_BITS {
            let want = words[i % EDACS_WORDS] >> (39 - (i / EDACS_WORDS) as u32) & 1 == 1;
            assert_eq!(bits[EDACS_SYNC_BITS as usize + i], want, "payload bit {i}");
        }
    }

    #[test]
    fn consecutive_frames_are_juxtaposed() {
        let frames = [
            EdacsFrame { a: 1, b: 2, c: 3 },
            EdacsFrame { a: 4, b: 5, c: 6 },
        ];
        let bits = edacs_bits(&frames);
        assert_eq!(
            bits.len(),
            EDACS_PREAMBLE_BITS + 2 * EDACS_FRAME_BITS + EDACS_TAIL_BITS
        );
        let start = EDACS_PREAMBLE_BITS;
        assert_eq!(
            &bits[start..start + EDACS_FRAME_BITS],
            edacs_frame_bits(&frames[0]).as_slice()
        );
        assert_eq!(
            &bits[start + EDACS_FRAME_BITS..start + 2 * EDACS_FRAME_BITS],
            edacs_frame_bits(&frames[1]).as_slice()
        );
    }

    #[test]
    fn validates_the_information_bits() {
        assert!(
            EdacsFrame {
                a: 0,
                b: 0x0FFF_FFFF,
                c: 1
            }
            .validate()
            .is_ok()
        );
        assert!(
            EdacsFrame {
                a: 0x1000_0000,
                b: 0,
                c: 0
            }
            .validate()
            .is_err()
        );
    }

    #[test]
    fn encodes_words_with_the_ccw_layout() {
        let word = ccw_word(opcode::GROUP_VOICE_GRANT, 0x06, 5, 0x1234);
        assert_eq!(word, (0x01 << 23) | (0x06 << 20) | (5 << 16) | 0x1234);
        let message = EdacsMessage::GroupVoiceGrant {
            lcn: 5,
            talkgroup: 0x1234,
            caller_lid: Some(0x5678),
            emergency: true,
            patch: true,
        };
        assert_eq!(
            message.words(),
            vec![
                ccw_word(opcode::GROUP_VOICE_GRANT, 0x06, 5, 0x1234),
                ccw_word(opcode::CALLER, 0, 0, 0x5678)
            ]
        );
    }

    #[test]
    fn pads_the_last_frame_with_idle_words_and_messages() {
        let messages = [
            EdacsMessage::SystemId {
                system_id: 0x0102,
                site_id: 3,
                control_lcn: 1,
            },
            EdacsMessage::GroupVoiceGrant {
                lcn: 5,
                talkgroup: 100,
                caller_lid: Some(200),
                emergency: false,
                patch: false,
            },
        ];
        // Three words: exactly one frame, no padding.
        let frames = edacs_frames_from_messages(&messages);
        assert_eq!(frames.len(), 1);
        assert_eq!(
            edacs_padded_messages(&messages),
            messages.to_vec(),
            "no padding needed"
        );

        // Two words: the third slot is an idle word and an idle message.
        let frames = edacs_frames_from_messages(&messages[..1]);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].b, 0);
        assert_eq!(frames[0].c, 0);
        assert_eq!(
            edacs_padded_messages(&messages[..1]),
            vec![messages[0].clone(), EdacsMessage::Idle, EdacsMessage::Idle]
        );
    }

    #[test]
    fn rejects_fields_that_do_not_fit() {
        let bad = EdacsMessage::GroupVoiceGrant {
            lcn: 16,
            talkgroup: 1,
            caller_lid: None,
            emergency: false,
            patch: false,
        };
        assert!(bad.validate().is_err());
        let bad = EdacsMessage::SystemId {
            system_id: 1,
            site_id: 8,
            control_lcn: 1,
        };
        assert!(bad.validate().is_err());
        let bad = EdacsMessage::GroupVoiceGrant {
            lcn: 1,
            talkgroup: 1,
            caller_lid: Some(0),
            emergency: false,
            patch: false,
        };
        assert!(bad.validate().is_err());
    }
}
