//! EDACS control-channel words (CCW) and the messages they carry.
//!
//! A CCW is the 28-bit information field of a BCH(40,28) word: a 5-bit command, a 3-bit
//! status, a 4-bit logical channel number and a 16-bit address, most significant bit first.
//! [`MessageParser`] turns the validated words A, B and C of consecutive frames into typed
//! messages; a message can use one word or two, and a two-word message may straddle two
//! frames.

use std::fmt;

/// Command field width, in bits.
pub const COMMAND_BITS: u32 = 5;
/// Status field width, in bits.
pub const STATUS_BITS: u32 = 3;
/// Logical channel number field width, in bits.
pub const LCN_BITS: u32 = 4;
/// Address field width, in bits.
pub const ADDRESS_BITS: u32 = 16;
/// Position of the command field (bits 27..23).
pub const COMMAND_SHIFT: u32 = 23;
/// Position of the status field (bits 22..20).
pub const STATUS_SHIFT: u32 = 20;
/// Position of the logical channel number (bits 19..16).
pub const LCN_SHIFT: u32 = 16;
/// Highest logical channel number.
pub const LCN_MAX: u8 = 15;
/// Highest status value.
pub const STATUS_MAX: u8 = 7;

/// Command values used by the project. The public EDACS notes do not give a complete,
/// authoritative opcode table: unknown commands are kept as [`EdacsMessage::Unknown`] with
/// all raw fields, so a proprietary variant is never lost.
pub mod opcode {
    /// Empty control-channel slot.
    pub const IDLE: u8 = 0x00;
    /// Analog group voice grant, followed by the caller LID.
    pub const GROUP_VOICE_GRANT: u8 = 0x01;
    /// ProVoice (IMBE) group voice grant, followed by the caller LID.
    pub const PROVOICE_GRANT: u8 = 0x02;
    /// Analog or ProVoice individual call, followed by the caller LID.
    pub const INDIVIDUAL_CALL: u8 = 0x03;
    /// Data grant, followed by the caller LID.
    pub const DATA_GRANT: u8 = 0x04;
    /// System identifier, site and control-channel LCN.
    pub const SYSTEM_ID: u8 = 0x05;
    /// Adjacent site with its control-channel LCN and status.
    pub const ADJACENT_SITE: u8 = 0x06;
    /// Affiliation of a LID to a talkgroup.
    pub const AFFILIATION: u8 = 0x07;
    /// Registration of a LID with its talkgroup.
    pub const REGISTRATION: u8 = 0x08;
    /// Emergency declaration or update.
    pub const EMERGENCY: u8 = 0x09;
    /// Patch of talkgroups.
    pub const PATCH: u8 = 0x0A;
    /// Status update from a LID.
    pub const STATUS_UPDATE: u8 = 0x0B;
    /// Second word of a call grant: the caller LID.
    pub const CALLER: u8 = 0x1E;
    /// Second word of an affiliation or registration: the talkgroup.
    pub const TALKGROUP: u8 = 0x1F;
}

/// Human-readable name for a command value.
pub fn opcode_name(command: u8) -> &'static str {
    match command {
        opcode::IDLE => "idle",
        opcode::GROUP_VOICE_GRANT => "group voice grant",
        opcode::PROVOICE_GRANT => "ProVoice grant",
        opcode::INDIVIDUAL_CALL => "individual call",
        opcode::DATA_GRANT => "data grant",
        opcode::SYSTEM_ID => "system id",
        opcode::ADJACENT_SITE => "adjacent site",
        opcode::AFFILIATION => "affiliation",
        opcode::REGISTRATION => "registration",
        opcode::EMERGENCY => "emergency",
        opcode::PATCH => "patch",
        opcode::STATUS_UPDATE => "status update",
        opcode::CALLER => "caller continuation",
        opcode::TALKGROUP => "talkgroup continuation",
        _ => "unknown",
    }
}

/// How many words a message of this command uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WordCount {
    One,
    Two,
}

/// Number of words used by a command.
pub fn word_count(command: u8) -> WordCount {
    match command {
        opcode::GROUP_VOICE_GRANT
        | opcode::PROVOICE_GRANT
        | opcode::INDIVIDUAL_CALL
        | opcode::DATA_GRANT
        | opcode::AFFILIATION
        | opcode::REGISTRATION => WordCount::Two,
        _ => WordCount::One,
    }
}

/// One 28-bit control-channel word with its fields split out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CcwWord {
    /// The complete 28-bit information field.
    pub raw: u32,
    /// Command, bits 27..23.
    pub command: u8,
    /// Status, bits 22..20.
    pub status: u8,
    /// Logical channel number, bits 19..16.
    pub lcn: u8,
    /// Address, bits 15..0.
    pub address: u16,
}

impl CcwWord {
    /// Splits the 28 information bits into their fields.
    pub fn from_raw(raw: u32) -> Self {
        let raw = raw & 0x0FFF_FFFF;
        CcwWord {
            raw,
            command: (raw >> COMMAND_SHIFT) as u8 & 0x1F,
            status: (raw >> STATUS_SHIFT) as u8 & 0x07,
            lcn: (raw >> LCN_SHIFT) as u8 & 0x0F,
            address: raw as u16,
        }
    }

    /// Builds a word from its fields; out-of-range values are masked.
    pub fn new(command: u8, status: u8, lcn: u8, address: u16) -> Self {
        let command = command & 0x1F;
        let status = status & 0x07;
        let lcn = lcn & 0x0F;
        let raw = (u32::from(command) << COMMAND_SHIFT)
            | (u32::from(status) << STATUS_SHIFT)
            | (u32::from(lcn) << LCN_SHIFT)
            | u32::from(address);
        CcwWord {
            raw,
            command,
            status,
            lcn,
            address,
        }
    }
}

/// Voice service of an individual call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdacsService {
    /// Narrowband analog FM.
    Analog,
    /// Digital ProVoice (IMBE).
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

/// A decoded control-channel message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EdacsMessage {
    /// Empty slot.
    Idle,
    /// Analog group voice grant.
    GroupVoiceGrant {
        lcn: u8,
        talkgroup: u16,
        /// Caller LID from the second word, when it arrived.
        caller_lid: Option<u16>,
        emergency: bool,
        patch: bool,
    },
    /// ProVoice group voice grant.
    ProVoiceGrant {
        lcn: u8,
        talkgroup: u16,
        caller_lid: Option<u16>,
        emergency: bool,
        patch: bool,
        encrypted: bool,
    },
    /// Private call, analog or ProVoice.
    IndividualCall {
        lcn: u8,
        target_lid: u16,
        caller_lid: Option<u16>,
        service: EdacsService,
        emergency: bool,
        encrypted: bool,
    },
    /// Data grant.
    DataGrant {
        lcn: u8,
        address: u16,
        caller_lid: Option<u16>,
    },
    /// System identifier, site and control-channel LCN.
    SystemId {
        system_id: u16,
        site_id: u8,
        control_lcn: u8,
    },
    /// Adjacent site.
    AdjacentSite {
        site_id: u16,
        control_lcn: u8,
        status: u8,
    },
    /// Affiliation of a LID to a talkgroup.
    Affiliation { lid: u16, talkgroup: Option<u16> },
    /// Registration of a LID with its talkgroup.
    Registration { lid: u16, talkgroup: Option<u16> },
    /// Emergency declaration or update.
    Emergency { lcn: u8, address: u16, status: u8 },
    /// Patch of talkgroups.
    Patch { lcn: u8, talkgroup: u16, patch: u8 },
    /// Status update from a LID.
    StatusUpdate { lid: u16, status: u8 },
    /// Command outside the known table: every field is kept.
    Unknown {
        raw: u32,
        command: u8,
        status: u8,
        lcn: u8,
        address: u16,
    },
}

impl EdacsMessage {
    /// The header (first word) of a message.
    fn header(word: CcwWord) -> (EdacsMessage, WordCount) {
        let message = match word.command {
            opcode::IDLE => EdacsMessage::Idle,
            opcode::GROUP_VOICE_GRANT => EdacsMessage::GroupVoiceGrant {
                lcn: word.lcn,
                talkgroup: word.address,
                caller_lid: None,
                emergency: word.status & 0x04 != 0,
                patch: word.status & 0x02 != 0,
            },
            opcode::PROVOICE_GRANT => EdacsMessage::ProVoiceGrant {
                lcn: word.lcn,
                talkgroup: word.address,
                caller_lid: None,
                emergency: word.status & 0x04 != 0,
                patch: word.status & 0x02 != 0,
                encrypted: word.status & 0x01 != 0,
            },
            opcode::INDIVIDUAL_CALL => EdacsMessage::IndividualCall {
                lcn: word.lcn,
                target_lid: word.address,
                caller_lid: None,
                service: if word.status & 0x02 != 0 {
                    EdacsService::ProVoice
                } else {
                    EdacsService::Analog
                },
                emergency: word.status & 0x04 != 0,
                encrypted: word.status & 0x01 != 0,
            },
            opcode::DATA_GRANT => EdacsMessage::DataGrant {
                lcn: word.lcn,
                address: word.address,
                caller_lid: None,
            },
            opcode::SYSTEM_ID => EdacsMessage::SystemId {
                system_id: word.address,
                site_id: word.status,
                control_lcn: word.lcn,
            },
            opcode::ADJACENT_SITE => EdacsMessage::AdjacentSite {
                site_id: word.address,
                control_lcn: word.lcn,
                status: word.status,
            },
            opcode::AFFILIATION => EdacsMessage::Affiliation {
                lid: word.address,
                talkgroup: None,
            },
            opcode::REGISTRATION => EdacsMessage::Registration {
                lid: word.address,
                talkgroup: None,
            },
            opcode::EMERGENCY => EdacsMessage::Emergency {
                lcn: word.lcn,
                address: word.address,
                status: word.status,
            },
            opcode::PATCH => EdacsMessage::Patch {
                lcn: word.lcn,
                talkgroup: word.address,
                patch: word.status,
            },
            opcode::STATUS_UPDATE => EdacsMessage::StatusUpdate {
                lid: word.address,
                status: word.status,
            },
            _ => EdacsMessage::Unknown {
                raw: word.raw,
                command: word.command,
                status: word.status,
                lcn: word.lcn,
                address: word.address,
            },
        };
        (message, word_count(word.command))
    }

    /// Whether a message of this kind always uses two words.
    pub fn is_two_word(&self) -> bool {
        matches!(
            self,
            EdacsMessage::GroupVoiceGrant { .. }
                | EdacsMessage::ProVoiceGrant { .. }
                | EdacsMessage::IndividualCall { .. }
                | EdacsMessage::DataGrant { .. }
                | EdacsMessage::Affiliation { .. }
                | EdacsMessage::Registration { .. }
        )
    }

    /// True when a two-word message is missing its second word.
    pub fn is_incomplete(&self) -> bool {
        match self {
            EdacsMessage::GroupVoiceGrant { caller_lid, .. }
            | EdacsMessage::ProVoiceGrant { caller_lid, .. }
            | EdacsMessage::IndividualCall { caller_lid, .. }
            | EdacsMessage::DataGrant { caller_lid, .. } => caller_lid.is_none(),
            EdacsMessage::Affiliation { talkgroup, .. }
            | EdacsMessage::Registration { talkgroup, .. } => talkgroup.is_none(),
            _ => false,
        }
    }

    /// Fills a two-word message from its second word; false if it is not the expected
    /// continuation.
    fn attach(&mut self, word: CcwWord) -> bool {
        match self {
            EdacsMessage::GroupVoiceGrant { caller_lid, .. }
            | EdacsMessage::ProVoiceGrant { caller_lid, .. }
            | EdacsMessage::IndividualCall { caller_lid, .. }
            | EdacsMessage::DataGrant { caller_lid, .. }
                if word.command == opcode::CALLER =>
            {
                *caller_lid = lid(word.address);
                true
            }
            EdacsMessage::Affiliation { talkgroup, .. }
            | EdacsMessage::Registration { talkgroup, .. }
                if word.command == opcode::TALKGROUP =>
            {
                *talkgroup = Some(word.address);
                true
            }
            _ => false,
        }
    }
}

/// A LID of zero means "not given".
fn lid(address: u16) -> Option<u16> {
    (address != 0).then_some(address)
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
                write!(f, "affiliation  LID {lid}")?;
                opt_talkgroup(f, *talkgroup)
            }
            EdacsMessage::Registration { lid, talkgroup } => {
                write!(f, "registration  LID {lid}")?;
                opt_talkgroup(f, *talkgroup)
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
            EdacsMessage::Unknown {
                raw,
                command,
                status,
                lcn,
                address,
            } => write!(
                f,
                "unknown  command 0x{command:02X} ({})  status {status}  LCN {lcn}  address {address}  word 0x{raw:07X}",
                opcode_name(*command)
            ),
        }
    }
}

fn opt_lid(f: &mut fmt::Formatter<'_>, caller: Option<u16>) -> fmt::Result {
    match caller {
        Some(caller) => write!(f, "  caller {caller}"),
        None => write!(f, "  caller -"),
    }
}

fn opt_talkgroup(f: &mut fmt::Formatter<'_>, talkgroup: Option<u16>) -> fmt::Result {
    match talkgroup {
        Some(talkgroup) => write!(f, "  TG {talkgroup}"),
        None => write!(f, "  TG -"),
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

/// A message with the words it came from and the time its last word ended.
#[derive(Debug, Clone, PartialEq)]
pub struct EdacsEvent {
    pub at_s: f64,
    /// The frame that completed the message carried inverted polarity.
    pub inverted: bool,
    /// One word, or two for a message that used a continuation.
    pub words: Vec<CcwWord>,
    pub message: EdacsMessage,
}

/// Counters for the message parser.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MessageStats {
    pub events: u32,
    /// Messages emitted with one word.
    pub one_word: u32,
    /// Messages emitted with two words, including incomplete ones.
    pub two_word: u32,
    /// Messages with a command outside the known table.
    pub unknown: u32,
    /// Two-word headers whose continuation never arrived.
    pub incomplete: u32,
}

/// Turns the validated words of consecutive frames into messages.
#[derive(Debug, Default)]
pub struct MessageParser {
    pending: Option<CcwWord>,
    stats: MessageStats,
}

impl MessageParser {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stats(&self) -> MessageStats {
        self.stats
    }

    /// Pushes one word. Completed messages go to `out`.
    pub fn push(&mut self, word: CcwWord, at_s: f64, out: &mut Vec<EdacsEvent>) {
        if let Some(first) = self.pending.take() {
            let (mut message, _) = EdacsMessage::header(first);
            if message.attach(word) {
                self.stats.events += 1;
                self.stats.two_word += 1;
                out.push(EdacsEvent {
                    at_s,
                    inverted: false,
                    words: vec![first, word],
                    message,
                });
                return;
            }
            // The second word is not the continuation this header expected: keep the header
            // with what it has and read the new word from scratch.
            self.stats.incomplete += 1;
            self.emit(first, message, at_s, out);
        }
        let (message, count) = EdacsMessage::header(word);
        match count {
            WordCount::One => self.emit(word, message, at_s, out),
            WordCount::Two => self.pending = Some(word),
        }
    }

    /// A word was lost: an unfinished header is emitted with what it has.
    pub fn abort(&mut self, at_s: f64, out: &mut Vec<EdacsEvent>) {
        if let Some(first) = self.pending.take() {
            let (message, _) = EdacsMessage::header(first);
            self.stats.incomplete += 1;
            self.emit(first, message, at_s, out);
        }
    }

    /// End of stream: an unfinished header is dropped and counted.
    pub fn finish(&mut self) {
        if self.pending.take().is_some() {
            self.stats.incomplete += 1;
        }
    }

    fn emit(&mut self, word: CcwWord, message: EdacsMessage, at_s: f64, out: &mut Vec<EdacsEvent>) {
        self.stats.events += 1;
        if matches!(message, EdacsMessage::Unknown { .. }) {
            self.stats.unknown += 1;
        }
        if message.is_two_word() {
            self.stats.two_word += 1;
        } else {
            self.stats.one_word += 1;
        }
        out.push(EdacsEvent {
            at_s,
            inverted: false,
            words: vec![word],
            message,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(words: &[CcwWord]) -> (Vec<EdacsEvent>, MessageStats) {
        let mut parser = MessageParser::new();
        let mut out = Vec::new();
        for (i, &word) in words.iter().enumerate() {
            parser.push(word, i as f64, &mut out);
        }
        parser.finish();
        (out, parser.stats())
    }

    #[test]
    fn splits_and_rebuilds_the_fields() {
        let word = CcwWord::new(0x0B, 0b101, 7, 0xABCD);
        assert_eq!(word.command, 0x0B);
        assert_eq!(word.status, 5);
        assert_eq!(word.lcn, 7);
        assert_eq!(word.address, 0xABCD);
        assert_eq!(word.raw, (0x0B << 23) | (5 << 20) | (7 << 16) | 0xABCD);
        assert_eq!(CcwWord::from_raw(word.raw), word);
    }

    #[test]
    fn masks_the_fields_to_their_width() {
        let word = CcwWord::new(0xFF, 0xFF, 0xFF, 0xFFFF);
        assert_eq!(word.command, 0x1F);
        assert_eq!(word.status, 7);
        assert_eq!(word.lcn, 15);
        assert_eq!(word.raw >> 28, 0);
    }

    #[test]
    fn parses_every_one_word_message() {
        let words = [
            CcwWord::new(opcode::IDLE, 0, 0, 0),
            CcwWord::new(opcode::SYSTEM_ID, 3, 1, 0x0102),
            CcwWord::new(opcode::ADJACENT_SITE, 2, 4, 0x1234),
            CcwWord::new(opcode::EMERGENCY, 1, 6, 0x2222),
            CcwWord::new(opcode::PATCH, 5, 7, 0x3333),
            CcwWord::new(opcode::STATUS_UPDATE, 4, 0, 0x4444),
        ];
        let (events, stats) = parse(&words);
        assert_eq!(events.len(), 6);
        assert_eq!(events[0].message, EdacsMessage::Idle);
        assert_eq!(
            events[1].message,
            EdacsMessage::SystemId {
                system_id: 0x0102,
                site_id: 3,
                control_lcn: 1
            }
        );
        assert_eq!(
            events[2].message,
            EdacsMessage::AdjacentSite {
                site_id: 0x1234,
                control_lcn: 4,
                status: 2
            }
        );
        assert_eq!(
            events[3].message,
            EdacsMessage::Emergency {
                lcn: 6,
                address: 0x2222,
                status: 1
            }
        );
        assert_eq!(
            events[4].message,
            EdacsMessage::Patch {
                lcn: 7,
                talkgroup: 0x3333,
                patch: 5
            }
        );
        assert_eq!(
            events[5].message,
            EdacsMessage::StatusUpdate {
                lid: 0x4444,
                status: 4
            }
        );
        assert_eq!(stats.one_word, 6);
        assert_eq!(stats.two_word, 0);
    }

    #[test]
    fn parses_every_two_word_message() {
        let words = [
            CcwWord::new(opcode::GROUP_VOICE_GRANT, 0x06, 5, 100),
            CcwWord::new(opcode::CALLER, 0, 0, 200),
            CcwWord::new(opcode::PROVOICE_GRANT, 0x01, 6, 101),
            CcwWord::new(opcode::CALLER, 0, 0, 201),
            CcwWord::new(opcode::INDIVIDUAL_CALL, 0x03, 7, 102),
            CcwWord::new(opcode::CALLER, 0, 0, 202),
            CcwWord::new(opcode::DATA_GRANT, 0, 8, 103),
            CcwWord::new(opcode::CALLER, 0, 0, 203),
            CcwWord::new(opcode::AFFILIATION, 0, 0, 104),
            CcwWord::new(opcode::TALKGROUP, 0, 0, 300),
            CcwWord::new(opcode::REGISTRATION, 0, 0, 105),
            CcwWord::new(opcode::TALKGROUP, 0, 0, 301),
        ];
        let (events, stats) = parse(&words);
        assert_eq!(events.len(), 6);
        assert_eq!(
            events[0].message,
            EdacsMessage::GroupVoiceGrant {
                lcn: 5,
                talkgroup: 100,
                caller_lid: Some(200),
                emergency: true,
                patch: true
            }
        );
        assert_eq!(
            events[1].message,
            EdacsMessage::ProVoiceGrant {
                lcn: 6,
                talkgroup: 101,
                caller_lid: Some(201),
                emergency: false,
                patch: false,
                encrypted: true
            }
        );
        assert_eq!(
            events[2].message,
            EdacsMessage::IndividualCall {
                lcn: 7,
                target_lid: 102,
                caller_lid: Some(202),
                service: EdacsService::ProVoice,
                emergency: false,
                encrypted: true
            }
        );
        assert_eq!(
            events[3].message,
            EdacsMessage::DataGrant {
                lcn: 8,
                address: 103,
                caller_lid: Some(203)
            }
        );
        assert_eq!(
            events[4].message,
            EdacsMessage::Affiliation {
                lid: 104,
                talkgroup: Some(300)
            }
        );
        assert_eq!(
            events[5].message,
            EdacsMessage::Registration {
                lid: 105,
                talkgroup: Some(301)
            }
        );
        assert_eq!(stats.two_word, 6);
        assert_eq!(stats.one_word, 0);
        assert_eq!(stats.incomplete, 0);
    }

    #[test]
    fn a_two_word_message_can_straddle_two_frames() {
        // Frame 1: system id, group grant, ...; frame 2: the caller word.
        let frame = [
            CcwWord::new(opcode::SYSTEM_ID, 3, 1, 0x0102),
            CcwWord::new(opcode::GROUP_VOICE_GRANT, 0, 5, 100),
            CcwWord::new(opcode::CALLER, 0, 0, 200),
        ];
        let (events, stats) = parse(&frame);
        assert_eq!(events.len(), 2);
        assert_eq!(
            events[1].message,
            EdacsMessage::GroupVoiceGrant {
                lcn: 5,
                talkgroup: 100,
                caller_lid: Some(200),
                emergency: false,
                patch: false
            }
        );
        assert_eq!(events[1].words.len(), 2);
        assert_eq!(stats.two_word, 1);
        assert_eq!(stats.incomplete, 0);
    }

    #[test]
    fn a_missing_continuation_keeps_the_header_and_reprocesses_the_word() {
        let words = [
            CcwWord::new(opcode::GROUP_VOICE_GRANT, 0, 5, 100),
            CcwWord::new(opcode::IDLE, 0, 0, 0),
        ];
        let (events, stats) = parse(&words);
        assert_eq!(events.len(), 2);
        assert_eq!(
            events[0].message,
            EdacsMessage::GroupVoiceGrant {
                lcn: 5,
                talkgroup: 100,
                caller_lid: None,
                emergency: false,
                patch: false
            }
        );
        assert_eq!(events[1].message, EdacsMessage::Idle);
        assert_eq!(stats.incomplete, 1);
        assert_eq!(stats.two_word, 1);
        assert_eq!(stats.one_word, 1);
    }

    #[test]
    fn a_lost_word_aborts_the_pending_header() {
        let mut parser = MessageParser::new();
        let mut out = Vec::new();
        let header = CcwWord::new(opcode::GROUP_VOICE_GRANT, 0, 5, 100);
        parser.push(header, 0.0, &mut out);
        parser.abort(1.0, &mut out);
        parser.finish();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].at_s, 1.0);
        assert!(out[0].message.is_incomplete());
        assert_eq!(parser.stats().incomplete, 1);
    }

    #[test]
    fn an_unknown_command_keeps_every_raw_field() {
        let word = CcwWord::new(0x0C, 2, 3, 0x1234);
        let (events, stats) = parse(&[word]);
        assert_eq!(
            events[0].message,
            EdacsMessage::Unknown {
                raw: word.raw,
                command: 0x0C,
                status: 2,
                lcn: 3,
                address: 0x1234
            }
        );
        assert_eq!(stats.unknown, 1);
        assert_eq!(stats.one_word, 1);
    }

    #[test]
    fn an_orphan_continuation_is_unknown() {
        let (events, stats) = parse(&[CcwWord::new(opcode::CALLER, 0, 0, 200)]);
        assert_eq!(events.len(), 1);
        assert!(matches!(
            events[0].message,
            EdacsMessage::Unknown {
                command: opcode::CALLER,
                ..
            }
        ));
        assert_eq!(stats.unknown, 1);
    }

    #[test]
    fn an_unfinished_header_is_counted_at_end_of_stream() {
        let mut parser = MessageParser::new();
        let mut out = Vec::new();
        parser.push(CcwWord::new(opcode::AFFILIATION, 0, 0, 104), 0.0, &mut out);
        parser.finish();
        assert!(out.is_empty());
        assert_eq!(parser.stats().incomplete, 1);
    }
}
