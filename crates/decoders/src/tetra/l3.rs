//! TETRA downlink layer 3, from the TL-SDU: MLE protocol discriminator (18.5.21) and MLE
//! PDUs (D-NWRK-BROADCAST with the neighbour cells, 18.4.1.4), MM (type only) and CMCE
//! (14.7.1: all the downlink PDUs with their type 1 and type 2 fields; the type 3 elements
//! as identifier and length, facility and proprietary content uninterpreted).
//!
//! D-ALERT, D-CALL PROCEEDING, D-CONNECT ACK, D-DISCONNECT, D-INFO, D-TX CEASED, D-TX
//! CONTINUE, D-TX WAIT, D-TX INTERRUPT and D-CALL RESTORE checked against tetra-bluestation
//! (`cmce/pdus/d_*.rs`); osmo-tetra-sq5bpf only names them.
//!
//! D-STATUS checked against tetra-bluestation (`d_status.rs`, `pre_coded_status.rs`) and
//! osmo-tetra-sq5bpf (`parse_d_status`); the SDS-TL short report range starts at 0x7C00 (the
//! `011111` PDU type), not at 31743 as in bluestation's table.
//!
//! Fields transcribed from the standard and checked against osmo-tetra-sq5bpf (`parse_d_setup`,
//! `parse_d_nwrk_broadcast`, `parse_nci_ca`, `parse_d_sds_data`) and against the Wireshark
//! TETRA ASN.1 module; the D-RELEASE has the O-bit before the notification indicator
//! (Wireshark and the standard), which osmo-tetra-sq5bpf skips.

use std::fmt;

pub use super::lip::{
    Altitude, LipElement, LipMessage, LocationReport, LocationSystem, TimeOfPosition,
};
use super::lip::{Lip, lip, location_system};
pub use super::mle::{
    BroadcastExt, BroadcastRemove, ChannelCharacteristics, ChannelClass, ChannelResponse,
    IrregularChannel, Mle, MleSdu, NewCell, PrepareFail, Removal,
};
use super::reader::Reader;
pub use super::security::{Authentication, CkChange, Disable, Otar};
pub use super::sndcp::{IpHeader, SnPdu, Sndcp};

/// Protocol discriminators.
pub const PDISC_MM: u8 = 1;
pub const PDISC_CMCE: u8 = 2;
pub const PDISC_SNDCP: u8 = 4;
pub const PDISC_MLE: u8 = 5;

const MM_NAMES: [&str; 16] = [
    "D-OTAR",
    "D-AUTHENTICATION",
    "D-CK CHANGE DEMAND",
    "D-DISABLE",
    "D-ENABLE",
    "D-LOCATION UPDATE ACCEPT",
    "D-LOCATION UPDATE COMMAND",
    "D-LOCATION UPDATE REJECT",
    "MM reserved 8",
    "D-LOCATION UPDATE PROCEEDING",
    "D-ATTACH/DETACH GROUP IDENTITY",
    "D-ATTACH/DETACH GROUP IDENTITY ACK",
    "D-MM STATUS",
    "MM reserved 13",
    "MM reserved 14",
    "MM PDU/FUNCTION NOT SUPPORTED",
];

const CMCE_NAMES: [&str; 17] = [
    "D-ALERT",
    "D-CALL PROCEEDING",
    "D-CONNECT",
    "D-CONNECT ACK",
    "D-DISCONNECT",
    "D-INFO",
    "D-RELEASE",
    "D-SETUP",
    "D-STATUS",
    "D-TX CEASED",
    "D-TX CONTINUE",
    "D-TX GRANTED",
    "D-TX WAIT",
    "D-TX INTERRUPT",
    "D-CALL RESTORE",
    "D-SDS-DATA",
    "D-FACILITY",
];

/// Address of a party (caller, transmitter): identity type and address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Party {
    /// Short number address (8 bit): only the forwarding address of a stored SDS; the
    /// calling party of the downlink PDUs has no SNA (see [`calling_party`]).
    Sna(u8),
    Ssi(u32),
    /// SSI with the extension (MCC and MNC, 24 bits).
    Tsi(u32, u32),
}

impl Party {
    pub fn ssi(&self) -> Option<u32> {
        match *self {
            Party::Sna(_) => None,
            Party::Ssi(s) | Party::Tsi(s, _) => Some(s),
        }
    }
}

/// Calling or transmitting party of a downlink PDU (14.8.9, note 1 of 14.7.1.11): type 1 SSI,
/// type 2 SSI and extension; type 0 carries no address (there is no SNA field, unlike the
/// called party), 3 is reserved. Used by D-SETUP, D-TX GRANTED, D-TX INTERRUPT, D-SDS-DATA and
/// D-STATUS, as tetra-bluestation; osmo-tetra-sq5bpf reads 8 SNA bits for type 0.
fn calling_party(r: &mut Reader) -> Option<Option<Party>> {
    match r.take(2)? {
        0 => Some(None),
        1 => Some(Some(Party::Ssi(r.take(24)?))),
        2 => Some(Some(Party::Tsi(r.take(24)?, r.take(24)?))),
        _ => None,
    }
}

impl fmt::Display for Party {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Party::Sna(n) => write!(f, "SNA {n}"),
            Party::Ssi(s) => write!(f, "SSI {s}"),
            Party::Tsi(s, e) => write!(f, "SSI {s} est {e}"),
        }
    }
}

/// Basic service information (14.8.2): circuit type, encryption, communication type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BasicService(pub u8);

impl BasicService {
    pub fn circuit_mode(self) -> u8 {
        self.0 >> 5
    }
    pub fn encrypted(self) -> bool {
        self.0 >> 4 & 1 == 1
    }
    /// 0 individual, 1 group, 2 group with acknowledgement, 3 broadcast.
    pub fn communication(self) -> u8 {
        self.0 >> 2 & 3
    }
    pub fn group(self) -> bool {
        self.communication() != 0
    }
}

impl fmt::Display for BasicService {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let what = match self.circuit_mode() {
            0 => "voice".to_string(),
            m => format!("data {m}"),
        };
        let kind = [
            "individual",
            "group",
            "group with acknowledgement",
            "broadcast",
        ][usize::from(self.communication())];
        let enc = if self.encrypted() {
            "encrypted"
        } else {
            "clear"
        };
        write!(f, "{kind} {what}, {enc}")
    }
}

fn grant_name(g: u8) -> &'static str {
    ["granted", "not granted", "queued", "granted to others"][usize::from(g & 3)]
}

/// Names of the location update types (18.5.20).
const UPDATE_TYPE_NAMES: [&str; 8] = [
    "roaming",
    "temporary registration",
    "periodic",
    "attach ITSI",
    "roaming call restoration",
    "migration",
    "on request",
    "MS disabled",
];

/// Type 3 or type 4 element: identifier, number of repetitions (1 for a type 3 element) and
/// content bits (for a type 4 element, without the 6-bit repetition count).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Type3Element {
    pub identifier: u8,
    pub repeat: u8,
    pub payload: Vec<u8>,
}

/// Names of the MM type 3/4 element identifiers (16.10.51).
const TYPE3_NAMES: [&str; 16] = [
    "reserved",
    "default group attachment lifetime",
    "new registered area",
    "security downlink",
    "group report response",
    "group identity location accept",
    "DM-MS address",
    "group identity downlink",
    "group identity uplink",
    "authentication uplink",
    "authentication downlink",
    "reserved 11",
    "group identity security related information",
    "cell type control",
    "reserved 14",
    "proprietary",
];

/// Names of the CMCE type 3 element identifiers (14.8.49).
const CMCE_TYPE3_NAMES: [&str; 16] = [
    "reserved",
    "DTMF",
    "external subscriber number",
    "facility",
    "poll response addresses",
    "temporary address",
    "DM-MS address",
    "reserved 7",
    "reserved 8",
    "reserved 9",
    "reserved 10",
    "reserved 11",
    "reserved 12",
    "reserved 13",
    "reserved 14",
    "proprietary",
];

impl Type3Element {
    pub fn name(&self) -> &'static str {
        TYPE3_NAMES[usize::from(self.identifier & 15)]
    }

    pub fn summary(&self) -> String {
        self.summary_named(self.name())
    }

    fn summary_named(&self, name: &str) -> String {
        format!(
            "{name} (type {} rep {} {} bits)",
            self.identifier,
            self.repeat,
            self.payload.len()
        )
    }
}

/// A type 3 or 4 element from the stream (14.8, 16.10): the M-bit (0 ends the list),
/// identifier (4 bits), length (11 bits) and content; the identifiers in `type4` are type 4
/// elements, whose length includes the 6-bit repetition count. `None` at the end of the list
/// or if the element is truncated.
fn type3_element(r: &mut Reader, type4: &[u8]) -> Option<Type3Element> {
    if !r.flag()? {
        return None;
    }
    let identifier = r.take(4)? as u8;
    let mut length = r.take(11)? as usize;
    let repeat = if type4.contains(&identifier) {
        length = length.checked_sub(6)?;
        r.take(6)? as u8
    } else {
        1
    };
    let payload = r.rest().get(..length)?.to_vec();
    r.skip(length)?;
    Some(Type3Element {
        identifier,
        repeat,
        payload,
    })
}

/// The type 3 and 4 elements that follow (after an O-bit set to 1).
pub(super) fn type3_list(r: &mut Reader, type4: &[u8]) -> Vec<Type3Element> {
    let mut out = Vec::new();
    while let Some(element) = type3_element(r, type4) {
        out.push(element);
    }
    out
}

/// Type 4 elements of the downlink MM PDUs (16.10): new registered area, group identity
/// downlink, group identity security related information.
const MM_TYPE4: [u8; 3] = [2, 7, 12];

/// Group identity downlink (16.10.22), one of the repetitions of the type 4 element:
/// attachment (lifetime and class of usage) or detachment, then GSSI (with extension) or
/// VGSSI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GroupIdentity {
    /// True for attach, false for detach.
    pub attach: bool,
    pub gssi: u32,
    pub extension: Option<u32>,
    pub vgssi: bool,
}

impl GroupIdentity {
    fn read(r: &mut Reader) -> Option<GroupIdentity> {
        let attach = !r.flag()?;
        // Attachment: lifetime (2) and class of usage (3); detachment: type (2).
        r.skip(if attach { 5 } else { 2 })?;
        let (gssi, extension, vgssi) = match r.take(2)? {
            0 => (r.take(24)?, None, false),
            1 => (r.take(24)?, Some(r.take(24)?), false),
            2 => (r.take(24)?, None, true),
            _ => {
                // GSSI, extension and VGSSI: the VGSSI is dropped.
                let g = (r.take(24)?, Some(r.take(24)?), false);
                r.skip(24)?;
                g
            }
        };
        Some(GroupIdentity {
            attach,
            gssi,
            extension,
            vgssi,
        })
    }

    /// The repetitions of a group identity downlink element.
    fn list(e: &Type3Element) -> Vec<GroupIdentity> {
        let mut r = Reader::new(&e.payload);
        (0..e.repeat)
            .map_while(|_| GroupIdentity::read(&mut r))
            .collect()
    }
}

impl fmt::Display for GroupIdentity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} {}",
            if self.vgssi { "VGSSI" } else { "GSSI" },
            self.gssi
        )?;
        if let Some(extension) = self.extension {
            write!(f, " est {extension}")?;
        }
        write!(f, " {}", if self.attach { "attach" } else { "detach" })
    }
}

/// Group identity location accept (16.10.23), element 5 of the D-LOCATION UPDATE ACCEPT:
/// accept/reject (0 accepted), a reserved bit, the O-bit and the type 4 group identity
/// downlink elements (16.10.22), as in tetra-bluestation (`group_identity_location_accept.rs`).
#[derive(Debug, Clone, PartialEq)]
pub struct GroupLocationAccept {
    pub accept: bool,
    pub groups: Vec<GroupIdentity>,
    /// All the elements after the O-bit (the group identity downlink included).
    pub elements: Vec<Type3Element>,
}

impl GroupLocationAccept {
    /// Reads the content of an element 5; `None` if it is too short.
    pub fn read(e: &Type3Element) -> Option<GroupLocationAccept> {
        let mut r = Reader::new(&e.payload);
        let accept = !r.flag()?;
        r.skip(1)?;
        let mut g = GroupLocationAccept {
            accept,
            groups: Vec::new(),
            elements: Vec::new(),
        };
        if r.flag()? {
            g.elements = type3_list(&mut r, &MM_TYPE4);
            g.groups = g
                .elements
                .iter()
                .filter(|e| e.identifier == 7)
                .flat_map(GroupIdentity::list)
                .collect();
        }
        Some(g)
    }
}

impl fmt::Display for GroupLocationAccept {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "groups {}",
            if self.accept { "accepted" } else { "rejected" }
        )?;
        let groups: Vec<String> = self.groups.iter().map(|g| g.to_string()).collect();
        if !groups.is_empty() {
            write!(f, ": {}", groups.join(", "))?;
        }
        for element in self.elements.iter().filter(|e| e.identifier != 7) {
            write!(f, " + {}", element.summary())?;
        }
        Ok(())
    }
}

/// D-LOCATION UPDATE ACCEPT (18.4.1.9).
#[derive(Debug, Clone, PartialEq)]
pub struct LocationUpdateAccept {
    pub update_type: u8,
    pub ssi: Option<u32>,
    pub address_extension: Option<u32>,
    pub subscriber_class: Option<u16>,
    pub energy_saving_mode: Option<u8>,
    pub scch_info: Option<u16>,
    pub elements: Vec<Type3Element>,
}

/// D-LOCATION UPDATE REJECT (18.4.1.10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LocationUpdateReject {
    pub update_type: u8,
    pub cause: u8,
    pub cipher_control: bool,
}

/// D-ATTACH/DETACH GROUP IDENTITY (18.4.1.2).
#[derive(Debug, Clone, PartialEq)]
pub struct AttachDetach {
    pub report: bool,
    pub ack_request: bool,
    /// True if the message detaches, false if it attaches.
    pub detach: bool,
    pub groups: Vec<GroupIdentity>,
    pub elements: Vec<Type3Element>,
}

/// D-ATTACH/DETACH GROUP IDENTITY ACK (18.4.1.3).
#[derive(Debug, Clone, PartialEq)]
pub struct AttachDetachAck {
    pub accept: bool,
    pub elements: Vec<Type3Element>,
}

/// Downlink Mobility Management PDU.
#[derive(Debug, Clone, PartialEq)]
pub enum Mm {
    LocationUpdateAccept(LocationUpdateAccept),
    LocationUpdateReject(LocationUpdateReject),
    LocationUpdateCommand,
    LocationUpdateProceeding,
    AttachDetach(AttachDetach),
    AttachDetachAck(AttachDetachAck),
    Status(u8),
    /// D-AUTHENTICATION (EN 300 392-7 A.1).
    Authentication(Authentication),
    /// D-OTAR (EN 300 392-7 A.2-A.5).
    Otar(Otar),
    /// D-CK CHANGE DEMAND (EN 300 392-7 A.4.1).
    CkChange(CkChange),
    /// D-DISABLE or D-ENABLE (EN 300 392-7 A.6).
    Disable(Disable),
    /// A PDU of this type shorter than its fields.
    Truncated(u8),
    Other {
        pdu_type: u8,
        elements: Vec<Type3Element>,
    },
}

impl Mm {
    pub fn pdu_type(&self) -> u8 {
        match self {
            Mm::LocationUpdateAccept(_) => 5,
            Mm::LocationUpdateCommand => 6,
            Mm::LocationUpdateReject(_) => 7,
            Mm::LocationUpdateProceeding => 9,
            Mm::AttachDetach(_) => 10,
            Mm::AttachDetachAck(_) => 11,
            Mm::Status(_) => 12,
            Mm::Otar(_) => 0,
            Mm::Authentication(_) => 1,
            Mm::CkChange(_) => 2,
            Mm::Disable(d) => {
                if d.enable {
                    4
                } else {
                    3
                }
            }
            Mm::Truncated(t) | Mm::Other { pdu_type: t, .. } => *t,
        }
    }

    /// Plain description, without the `MM ` prefix.
    pub fn detail(&self) -> String {
        let name = MM_NAMES[usize::from(self.pdu_type() & 15)];
        match self {
            Mm::LocationUpdateAccept(a) => {
                let mut parts = vec![format!(
                    "{name}  {}",
                    UPDATE_TYPE_NAMES[usize::from(a.update_type & 7)]
                )];
                if let Some(ssi) = a.ssi {
                    parts.push(format!("SSI {ssi}"));
                }
                if let Some(extension) = a.address_extension {
                    parts.push(format!("extension {extension}"));
                }
                if let Some(class) = a.subscriber_class {
                    parts.push(format!("class 0x{class:04X}"));
                }
                if let Some(mode) = a.energy_saving_mode {
                    parts.push(format!("energy saving {mode}"));
                }
                if let Some(scch) = a.scch_info {
                    parts.push(format!("SCCH 0x{scch:04X}"));
                }
                for element in &a.elements {
                    parts.push(match element.identifier {
                        5 => GroupLocationAccept::read(element)
                            .map_or_else(|| element.summary(), |g| g.to_string()),
                        _ => element.summary(),
                    });
                }
                parts.join("  ")
            }
            Mm::LocationUpdateReject(r) => format!(
                "{name}  {}  cause {}  encryption {}",
                UPDATE_TYPE_NAMES[usize::from(r.update_type & 7)],
                r.cause,
                if r.cipher_control { "yes" } else { "no" }
            ),
            Mm::AttachDetach(a) => {
                let mut parts = vec![format!(
                    "{name}  {}",
                    if a.detach { "detach" } else { "attach" }
                )];
                if a.report {
                    parts.push("report".to_string());
                }
                if a.ack_request {
                    parts.push("ack requested".to_string());
                }
                for group in &a.groups {
                    parts.push(group.to_string());
                }
                for element in &a.elements {
                    parts.push(element.summary());
                }
                parts.join("  ")
            }
            Mm::AttachDetachAck(a) => {
                let mut parts = vec![format!(
                    "{name}  {}",
                    if a.accept { "accepted" } else { "rejected" }
                )];
                for element in &a.elements {
                    parts.push(element.summary());
                }
                parts.join("  ")
            }
            Mm::Status(status) => format!("{name}  status {status}"),
            Mm::Authentication(a) => a.to_string(),
            Mm::Otar(o) => o.to_string(),
            Mm::CkChange(c) => c.to_string(),
            Mm::Disable(d) => d.to_string(),
            Mm::Truncated(_) => format!("{name}  (truncated)"),
            Mm::LocationUpdateCommand | Mm::LocationUpdateProceeding => name.to_string(),
            Mm::Other { elements, .. } => {
                let mut parts = vec![name.to_string()];
                for element in elements {
                    parts.push(element.summary());
                }
                parts.join("  ")
            }
        }
    }

    /// Reads the PDU after its 4-bit type.
    pub(super) fn parse(pdu_type: u8, r: &mut Reader) -> Mm {
        let parsed = match pdu_type {
            0 => Otar::read(r).map(Mm::Otar),
            1 => Authentication::read(r).map(Mm::Authentication),
            2 => CkChange::read(r).map(Mm::CkChange),
            3 | 4 => Disable::read(r, pdu_type == 4).map(Mm::Disable),
            5 => accept(r).map(Mm::LocationUpdateAccept),
            6 => Some(Mm::LocationUpdateCommand),
            7 => reject(r).map(Mm::LocationUpdateReject),
            9 => Some(Mm::LocationUpdateProceeding),
            10 => attach(r).map(Mm::AttachDetach),
            11 => ack(r).map(Mm::AttachDetachAck),
            12 => r.take(6).map(|status| Mm::Status(status as u8)),
            _ => Some(Mm::Other {
                pdu_type,
                elements: Vec::new(),
            }),
        };
        parsed.unwrap_or(Mm::Truncated(pdu_type))
    }

    /// True for the security PDUs (authentication, OTAR, CK change, disable, enable).
    pub fn is_security(&self) -> bool {
        matches!(
            self,
            Mm::Authentication(_)
                | Mm::Otar(_)
                | Mm::CkChange(_)
                | Mm::Disable(_)
                | Mm::Truncated(0..=4)
        )
    }
}

fn accept(r: &mut Reader) -> Option<LocationUpdateAccept> {
    let update_type = r.take(3)? as u8;
    let mut a = LocationUpdateAccept {
        update_type,
        ssi: None,
        address_extension: None,
        subscriber_class: None,
        energy_saving_mode: None,
        scch_info: None,
        elements: Vec::new(),
    };
    if r.flag()? {
        a.ssi = r.optional(24)?;
        a.address_extension = r.optional(24)?;
        a.subscriber_class = r.optional(16)?.map(|v| v as u16);
        // Energy saving information (14 bits): the mode is in the first 3.
        a.energy_saving_mode = r.optional(14)?.map(|v| (v >> 11) as u8);
        a.scch_info = r.optional(6)?.map(|v| v as u16);
        a.elements = type3_list(r, &MM_TYPE4);
    }
    Some(a)
}

fn reject(r: &mut Reader) -> Option<LocationUpdateReject> {
    Some(LocationUpdateReject {
        update_type: r.take(3)? as u8,
        cause: r.take(5)? as u8,
        cipher_control: r.flag()?,
    })
}

fn attach(r: &mut Reader) -> Option<AttachDetach> {
    let report = r.flag()?;
    let ack_request = r.flag()?;
    let detach = r.flag()?;
    let mut a = AttachDetach {
        report,
        ack_request,
        detach,
        groups: Vec::new(),
        elements: Vec::new(),
    };
    if r.flag()? {
        a.elements = type3_list(r, &MM_TYPE4);
        a.groups = a
            .elements
            .iter()
            .filter(|e| e.identifier == 7)
            .flat_map(GroupIdentity::list)
            .collect();
    }
    Some(a)
}

fn ack(r: &mut Reader) -> Option<AttachDetachAck> {
    // Group identity accept/reject: 0 accepted.
    let accept = !r.flag()?;
    r.skip(1)?;
    let mut a = AttachDetachAck {
        accept,
        elements: Vec::new(),
    };
    if r.flag()? {
        a.elements = type3_list(r, &MM_TYPE4);
    }
    Some(a)
}

/// Facility elements (supplementary services) of a CMCE message.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Facility {
    pub elements: Vec<Type3Element>,
}

impl Facility {
    pub fn summary(&self) -> String {
        if self.elements.is_empty() {
            return "facility without elements".to_string();
        }
        let list: Vec<String> = self
            .elements
            .iter()
            .map(|e| e.summary_named(CMCE_TYPE3_NAMES[usize::from(e.identifier & 15)]))
            .collect();
        format!("facility {}", list.join(", "))
    }
}

/// Disconnect cause (14.8.18), 5 bits: the D-DISCONNECT and D-RELEASE cause.
pub fn disconnect_cause(c: u8) -> &'static str {
    const NAMES: [&str; 24] = [
        "cause not defined",
        "user request",
        "called party busy",
        "called party not reachable",
        "called party does not support encryption",
        "network congestion",
        "traffic not allowed",
        "incompatible traffic",
        "service not available",
        "pre-emptive use",
        "invalid call identifier",
        "rejected by the called party",
        "no free CC entity",
        "timer expired",
        "closed by the network",
        "acknowledged service not completed",
        "unknown TETRA identity",
        "supplementary service disconnection",
        "unknown external subscriber",
        "call restoration of the other user failed",
        "called party requires encryption",
        "concurrent set-up not supported",
        "called party under the same DM gateway",
        "disconnected by a non-owner",
    ];
    NAMES
        .get(usize::from(c))
        .copied()
        .unwrap_or("reserved cause")
}

/// Call time-out (14.8.16), 4 bits.
pub fn call_timeout(t: u8) -> &'static str {
    const NAMES: [&str; 16] = [
        "infinite", "30 s", "45 s", "60 s", "2 min", "3 min", "4 min", "5 min", "6 min", "8 min",
        "10 min", "12 min", "15 min", "20 min", "30 min", "reserved",
    ];
    NAMES[usize::from(t & 15)]
}

/// Call time-out, set-up phase (14.8.17), 3 bits.
pub fn setup_timeout(t: u8) -> &'static str {
    const NAMES: [&str; 8] = [
        "predefined",
        "1 s",
        "2 s",
        "5 s",
        "10 s",
        "20 s",
        "30 s",
        "60 s",
    ];
    NAMES[usize::from(t & 7)]
}

/// Call status (14.8.15), 3 bits.
pub fn call_status(s: u8) -> &'static str {
    match s & 7 {
        0 => "call is progressing",
        1 => "call queued",
        2 => "called party paged",
        3 => "call continue",
        4 => "hang time expired",
        _ => "reserved status",
    }
}

/// Type 3 elements of a CMCE PDU, with the CMCE names, each preceded by two spaces.
fn cmce_elements_text(elements: &[Type3Element]) -> String {
    elements
        .iter()
        .map(|e| {
            format!(
                "  {}",
                e.summary_named(CMCE_TYPE3_NAMES[usize::from(e.identifier & 15)])
            )
        })
        .collect()
}

/// The type 3 elements, if the O-bit has not already closed the PDU (`open`).
fn cmce_elements(r: &mut Reader, open: bool) -> Vec<Type3Element> {
    if open { type3_list(r, &[]) } else { Vec::new() }
}

/// A type 2 field of `n` bits (P-bit and value), only if the O-bit is 1.
fn type2(r: &mut Reader, open: bool, n: usize) -> Option<Option<u32>> {
    if open { r.optional(n) } else { Some(None) }
}

/// Modify (14.8.31): simplex/duplex selection and basic service information.
fn modify_text(m: u16) -> String {
    let duplex = if m >> 8 & 1 == 1 { "duplex" } else { "simplex" };
    format!("modify {duplex} {}", BasicService(m as u8))
}

/// D-ALERT (14.7.1.1): the called party is being alerted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Alert {
    pub call: u16,
    pub setup_timeout: u8,
    pub duplex: bool,
    pub queued: bool,
    pub service: Option<BasicService>,
    pub notification: Option<u8>,
    /// Type 3 elements: facility, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-CALL PROCEEDING (14.7.1.2): the set-up is going on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CallProceeding {
    pub call: u16,
    pub setup_timeout: u8,
    pub hook: bool,
    pub duplex: bool,
    pub service: Option<BasicService>,
    pub call_status: Option<u8>,
    pub notification: Option<u8>,
    /// Type 3 elements: facility, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-CONNECT ACKNOWLEDGE (14.7.1.5): the called party's connection is acknowledged.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectAck {
    pub call: u16,
    pub timeout: u8,
    pub grant: u8,
    pub permission: bool,
    pub notification: Option<u8>,
    /// Type 3 elements: facility, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-DISCONNECT (14.7.1.6): the network is clearing the call (a D-RELEASE follows).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Disconnect {
    pub call: u16,
    pub cause: u8,
    pub notification: Option<u8>,
    /// Type 3 elements: facility, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-INFO (14.7.1.8): information during the call (new identifier, time-outs, status, poll).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Info {
    pub call: u16,
    /// Reset of the call time-out timer T310.
    pub reset_timer: bool,
    pub poll_request: bool,
    /// The call continues with this identifier.
    pub new_call: Option<u16>,
    pub timeout: Option<u8>,
    pub setup_timeout: Option<u8>,
    pub ownership: Option<bool>,
    /// Modify (14.8.31): simplex/duplex and basic service, 9 bits.
    pub modify: Option<u16>,
    pub call_status: Option<u8>,
    pub temporary: Option<u32>,
    pub notification: Option<u8>,
    pub poll_percentage: Option<u8>,
    pub poll_number: Option<u8>,
    /// Type 3 elements: DTMF, facility, poll response addresses, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-TX CEASED (14.7.1.13) and D-TX WAIT (14.7.1.17): the transmission ended, or is
/// suspended while another one is granted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxNotice {
    pub call: u16,
    /// Transmission request permission: true if the terminals may not ask for the word.
    pub permission: bool,
    pub notification: Option<u8>,
    /// Type 3 elements: facility, DM-MS address, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-TX CONTINUE (14.7.1.14): the interrupted transmission resumes (or not).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxContinue {
    pub call: u16,
    /// Continue (true) or not continue.
    pub resume: bool,
    pub permission: bool,
    pub notification: Option<u8>,
    /// Type 3 elements: facility, DM-MS address, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-TX INTERRUPT (14.7.1.16): the word is taken from the speaker and given to another
/// party (as in a D-TX GRANTED).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxInterrupt {
    pub call: u16,
    pub grant: u8,
    pub permission: bool,
    pub encryption: bool,
    pub notification: Option<u8>,
    pub transmitting: Option<Party>,
    /// Type 3 elements: external subscriber number, facility, DM-MS address, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-CALL RESTORE (14.7.1.3): the call is restored after a cell change.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CallRestore {
    pub call: u16,
    pub grant: u8,
    pub permission: bool,
    pub reset_timer: bool,
    pub new_call: Option<u16>,
    pub timeout: Option<u8>,
    pub call_status: Option<u8>,
    pub modify: Option<u16>,
    pub notification: Option<u8>,
    /// Type 3 elements: facility, temporary address, DM-MS address, proprietary.
    pub elements: Vec<Type3Element>,
}

/// D-SETUP (14.7.1.12).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Setup {
    pub call: u16,
    pub timeout: u8,
    pub hook: bool,
    pub duplex: bool,
    pub service: BasicService,
    pub grant: u8,
    pub permission: bool,
    pub priority: u8,
    pub notification: Option<u8>,
    pub temporary: Option<u32>,
    pub calling: Option<Party>,
    /// Facility elements (supplementary services) at the end of the message.
    pub facility: Vec<Type3Element>,
}

/// D-CONNECT (14.7.1.4).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Connect {
    pub call: u16,
    pub timeout: u8,
    pub hook: bool,
    pub duplex: bool,
    pub grant: u8,
    pub permission: bool,
    pub ownership: bool,
    pub priority: Option<u8>,
    pub service: Option<BasicService>,
    pub temporary: Option<u32>,
    pub notification: Option<u8>,
    /// Facility elements (supplementary services) at the end of the message.
    pub facility: Vec<Type3Element>,
}

/// D-TX GRANTED (14.7.1.15).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxGranted {
    pub call: u16,
    pub grant: u8,
    pub permission: bool,
    pub encryption: bool,
    pub notification: Option<u8>,
    pub transmitting: Option<Party>,
}

/// D-SDS-DATA (14.7.1.10).
#[derive(Debug, Clone, PartialEq)]
pub struct SdsData {
    /// The party that sent the message (from the CMCE); `None` with calling party type 0,
    /// which carries no address on the downlink.
    pub calling: Option<Party>,
    /// Destination, from the TM-SDU address: in the MAC the address is the SDS one.
    pub destination: Option<Party>,
    /// Short data type: 0-2 user-defined (16, 32, 64 bits), 3 with length.
    pub data_type: u8,
    /// The message bits, as they are on the channel.
    pub data: Vec<u8>,
    /// SDS-TL header and interpreted content, for the data with length.
    pub tl: Option<SdsTl>,
}

impl SdsData {
    /// The 16 bits of user-defined data 1 (short data type 1). It is not a pre-coded
    /// status: that travels in a D-STATUS.
    pub fn user_data_16(&self) -> Option<u16> {
        if self.data_type != 0 || self.data.len() < 16 {
            return None;
        }
        Some(
            self.data[..16]
                .iter()
                .fold(0u16, |a, &b| a << 1 | u16::from(b & 1)),
        )
    }
}

/// Pre-coded status (14.8.34, table 14.72), the 16 bits of a D-STATUS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreCodedStatus {
    /// 0: emergency.
    Emergency,
    /// 1..=0x7BFF: reserved.
    Reserved(u16),
    /// 0x7C00..=0x7FFF: SDS-TL short report (29.4.2.3): `011111`, short report type
    /// (2 bits) and the message reference of the SDS it answers.
    ShortReport { report_type: u8, reference: u8 },
    /// 0x8000..=0xFFFF: network or user specific (the meaning is set by the network).
    NetworkUser(u16),
}

impl PreCodedStatus {
    pub fn from_raw(value: u16) -> PreCodedStatus {
        match value {
            0 => PreCodedStatus::Emergency,
            0x7c00..=0x7fff => PreCodedStatus::ShortReport {
                report_type: (value >> 8 & 3) as u8,
                reference: value as u8,
            },
            0x8000.. => PreCodedStatus::NetworkUser(value),
            _ => PreCodedStatus::Reserved(value),
        }
    }

    pub fn raw(self) -> u16 {
        match self {
            PreCodedStatus::Emergency => 0,
            PreCodedStatus::Reserved(v) | PreCodedStatus::NetworkUser(v) => v,
            PreCodedStatus::ShortReport {
                report_type,
                reference,
            } => 0x7c00 | u16::from(report_type & 3) << 8 | u16::from(reference),
        }
    }
}

/// Short report type (29.4.3.11, table 29.23).
pub fn short_report_type(t: u8) -> &'static str {
    match t & 3 {
        0 => "protocol or encoding not supported",
        1 => "destination memory full",
        2 => "message received",
        _ => "message consumed",
    }
}

impl fmt::Display for PreCodedStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "status 0x{:04X}", self.raw())?;
        match *self {
            PreCodedStatus::Emergency => write!(f, " (emergency)"),
            PreCodedStatus::Reserved(_) => write!(f, " (reserved)"),
            PreCodedStatus::ShortReport {
                report_type,
                reference,
            } => write!(
                f,
                " (SDS short report: {}, reference {reference})",
                short_report_type(report_type)
            ),
            PreCodedStatus::NetworkUser(v) => write!(f, " (network/user {v})"),
        }
    }
}

/// D-STATUS (14.7.1.11): a pre-coded status from a terminal.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Status {
    /// The party that sent the status; `None` with calling party type 0, which carries no
    /// address on the downlink.
    pub calling: Option<Party>,
    /// Destination, from the TM-SDU address (as for the SDS).
    pub destination: Option<Party>,
    pub status: PreCodedStatus,
    /// Type 3 elements after the O-bit: external subscriber number, DM-MS address.
    pub elements: Vec<Type3Element>,
}

/// Coding of the SDS-TL text.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SdsCoding {
    /// 7-bit GSM alphabet (03.38).
    Gsm7,
    /// UCS-2, 16 bits per character.
    Ucs2,
    /// Octets, interpreted as UTF-8.
    EightBit,
}

impl SdsCoding {
    pub fn label(self) -> &'static str {
        match self {
            SdsCoding::Gsm7 => "7 bit",
            SdsCoding::Ucs2 => "UCS-2",
            SdsCoding::EightBit => "8 bit",
        }
    }
}

/// SDS-TL content.
#[derive(Debug, Clone, PartialEq)]
pub enum SdsPayload {
    Text {
        coding: SdsCoding,
        /// 24-bit timestamp, when present.
        timestamp: Option<u32>,
        text: String,
    },
    /// LIP location report (short or long).
    Location(LocationReport),
    /// LIP PDU other than a report: requests, responses, acknowledgement.
    LipMessage(LipMessage),
    /// Location system (0x03, 0x83): NMEA sentences, RTCM or proprietary data.
    LocationSystem(LocationSystem),
    /// SDS-TL delivery report or acknowledgement.
    Report {
        message_type: u8,
        reference: Option<u8>,
        status: Option<u8>,
    },
    /// Uninterpreted data (unknown protocol or message too short).
    Binary,
}

/// SDS-TL header (EN 300 392-2, 29.4): protocol, message type and content.
#[derive(Debug, Clone, PartialEq)]
pub struct SdsTl {
    pub protocol_id: u8,
    /// 0 SDS-TRANSFER, 1 SDS-REPORT, 2 SDS-ACK; `None` if the protocol has no header.
    pub message_type: Option<u8>,
    pub message_reference: Option<u8>,
    /// Group service (service selection bit).
    pub to_group: bool,
    /// The message asks to be stored.
    pub storage: bool,
    pub validity: Option<u8>,
    /// Forwarding address, when the message is stored.
    pub forward: Option<Party>,
    pub payload: SdsPayload,
}

impl SdsTl {
    /// Interprets the bits of an SDS with length: protocol, header and content.
    fn parse(bits: &[u8]) -> Option<SdsTl> {
        let mut r = Reader::new(bits);
        let protocol_id = r.take(8)? as u8;
        let mut tl = SdsTl {
            protocol_id,
            message_type: None,
            message_reference: None,
            to_group: false,
            storage: false,
            validity: None,
            forward: None,
            payload: SdsPayload::Binary,
        };
        if protocol_id & 0x80 == 0 {
            // Without an SDS-TL header the "plain" text or position remains.
            tl.payload = payload(&mut r, protocol_id);
            return Some(tl);
        }
        let message_type = r.take(4)? as u8;
        tl.message_type = Some(message_type);
        match message_type {
            0 => {
                let _delivery_report = r.take(2)?;
                tl.to_group = r.flag()?;
                tl.storage = r.flag()?;
                tl.message_reference = Some(r.take(8)? as u8);
                if tl.storage {
                    tl.validity = Some(r.take(5)? as u8);
                    let kind = r.take(3)? as u8;
                    tl.forward = forward(&mut r, kind);
                }
                tl.payload = payload(&mut r, protocol_id);
            }
            1 | 2 => {
                // SDS-REPORT: acknowledgement required, 2 reserved, storage control; SDS-ACK
                // has none of them. Then delivery status and message reference (29.4.2).
                if message_type == 1 {
                    r.skip(4)?;
                }
                let status = r.take(8).map(|v| v as u8);
                tl.message_reference = Some(r.take(8)? as u8);
                tl.payload = SdsPayload::Report {
                    message_type,
                    reference: tl.message_reference,
                    status,
                };
            }
            _ => {}
        }
        Some(tl)
    }

    /// Plain description of the content, for the logs.
    pub fn summary(&self) -> String {
        let prefix = match self.message_type {
            Some(1) => "SDS report  ",
            Some(2) => "SDS acknowledgement  ",
            _ => "",
        };
        let body = match &self.payload {
            SdsPayload::Text {
                coding,
                timestamp,
                text,
            } => {
                let stamp = timestamp.map_or(String::new(), |t| format!("  t {t}"));
                format!("text \"{text}\" ({}){stamp}", coding.label())
            }
            SdsPayload::Location(l) => l.to_string(),
            SdsPayload::LipMessage(m) => m.to_string(),
            SdsPayload::LocationSystem(l) => l.to_string(),
            SdsPayload::Report {
                reference, status, ..
            } => format!(
                "reference {}{}",
                reference.map_or_else(|| "-".to_string(), |r| r.to_string()),
                status.map_or(String::new(), |s| format!("  outcome 0x{s:02X}"))
            ),
            SdsPayload::Binary => {
                format!("protocol 0x{:02X}, uninterpreted data", self.protocol_id)
            }
        };
        format!("{prefix}{body}")
    }
}

/// SDS content by protocol identifier (29.5.1): text messaging (simple 0x02 and 0x09,
/// with SDS-TL 0x82 and 0x89), the location system (simple 0x03, with SDS-TL 0x83) and LIP
/// (0x0A).
fn payload(r: &mut Reader, protocol_id: u8) -> SdsPayload {
    match protocol_id {
        0x02 | 0x09 | 0x82 | 0x89 => text(r, protocol_id & 0x80 != 0).unwrap_or(SdsPayload::Binary),
        0x03 | 0x83 => location_system(r).map_or(SdsPayload::Binary, SdsPayload::LocationSystem),
        0x0a => match lip(r) {
            Some(Lip::Report(l)) => SdsPayload::Location(l),
            Some(Lip::Message(m)) => SdsPayload::LipMessage(m),
            None => SdsPayload::Binary,
        },
        _ => SdsPayload::Binary,
    }
}

/// Forwarding address of a stored SDS (0 SNA, 1 SSI, 2 TSI).
fn forward(r: &mut Reader, kind: u8) -> Option<Party> {
    match kind {
        0 => Some(Party::Sna(r.take(8)? as u8)),
        1 => Some(Party::Ssi(r.take(24)?)),
        2 => Some(Party::Tsi(r.take(24)?, r.take(24)?)),
        _ => None,
    }
}

/// SDS text: timestamp flag (a fill bit in simple text messaging), coding (7 bit, UCS-2 or
/// 8 bit), optional timestamp, text.
fn text(r: &mut Reader, sds_tl: bool) -> Option<SdsPayload> {
    let has_timestamp = r.flag()? && sds_tl;
    let coding_bits = r.take(7)? as u8;
    let timestamp = if has_timestamp { r.take(24) } else { None };
    let bits = r.rest();
    let (coding, text) = match coding_bits {
        0 => (SdsCoding::Gsm7, gsm7(bits)),
        0x1a => (SdsCoding::Ucs2, ucs2(bits)),
        _ => (SdsCoding::EightBit, eight_bit(bits)),
    };
    Some(SdsPayload::Text {
        coding,
        timestamp,
        text,
    })
}

/// 7-bit GSM alphabet (03.38), with the extension characters after 0x1B.
fn gsm7(bits: &[u8]) -> String {
    const BASIC: [char; 128] = [
        '@', '£', '$', '¥', 'è', 'é', 'ù', 'ì', 'ò', 'Ç', '\n', 'Ø', 'ø', '\r', 'Å', 'å', 'Δ', '_',
        'Φ', 'Γ', 'Λ', 'Ω', 'Π', 'Ψ', 'Σ', 'Θ', 'Ξ', '\u{1b}', 'Æ', 'æ', 'ß', 'É', ' ', '!', '"',
        '#', '¤', '%', '&', '\'', '(', ')', '*', '+', ',', '-', '.', '/', '0', '1', '2', '3', '4',
        '5', '6', '7', '8', '9', ':', ';', '<', '=', '>', '?', '¡', 'A', 'B', 'C', 'D', 'E', 'F',
        'G', 'H', 'I', 'J', 'K', 'L', 'M', 'N', 'O', 'P', 'Q', 'R', 'S', 'T', 'U', 'V', 'W', 'X',
        'Y', 'Z', 'Ä', 'Ö', 'Ñ', 'Ü', '§', '¿', 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j',
        'k', 'l', 'm', 'n', 'o', 'p', 'q', 'r', 's', 't', 'u', 'v', 'w', 'x', 'y', 'z', 'ä', 'ö',
        'ñ', 'ü', 'à',
    ];
    const EXTENSION: [(u8, char); 10] = [
        (0x0a, '\u{c}'),
        (0x14, '^'),
        (0x28, '{'),
        (0x29, '}'),
        (0x2f, '\\'),
        (0x3c, '['),
        (0x3d, '~'),
        (0x3e, ']'),
        (0x40, '|'),
        (0x65, '€'),
    ];
    let mut out = String::new();
    let mut i = 0;
    while i + 7 <= bits.len() {
        let v = bits[i..i + 7].iter().fold(0u8, |a, &b| a << 1 | (b & 1));
        i += 7;
        if v == 0x1b {
            if i + 7 > bits.len() {
                break;
            }
            let e = bits[i..i + 7].iter().fold(0u8, |a, &b| a << 1 | (b & 1));
            i += 7;
            out.push(
                EXTENSION
                    .iter()
                    .find(|(c, _)| *c == e)
                    .map_or(' ', |(_, c)| *c),
            );
        } else {
            out.push(BASIC[usize::from(v)]);
        }
    }
    out
}

fn ucs2(bits: &[u8]) -> String {
    let mut out = String::new();
    let mut i = 0;
    while i + 16 <= bits.len() {
        let v = bits[i..i + 16]
            .iter()
            .fold(0u32, |a, &b| a << 1 | u32::from(b & 1));
        i += 16;
        if v == 0 {
            break;
        }
        out.push(char::from_u32(v).unwrap_or('\u{fffd}'));
    }
    out
}

/// 8-bit text: ISO 8859-1 (coding 1, Latin 1); the other 8-bit codings (other ISO 8859
/// parts) are shown with the same table.
fn eight_bit(bits: &[u8]) -> String {
    bits.as_chunks::<8>()
        .0
        .iter()
        .map(|c| c.iter().fold(0u8, |a, &b| a << 1 | (b & 1)))
        .take_while(|&b| b != 0)
        .map(char::from)
        .collect()
}

/// Downlink CMCE PDU.
#[derive(Debug, Clone, PartialEq)]
pub enum Cmce {
    Setup(Setup),
    Connect(Connect),
    TxGranted(TxGranted),
    Release {
        call: u16,
        cause: u8,
        notification: Option<u8>,
    },
    SdsData(Box<SdsData>),
    /// D-STATUS: pre-coded status.
    Status(Status),
    /// D-FACILITY: supplementary services.
    Facility(Facility),
    Alert(Alert),
    CallProceeding(CallProceeding),
    ConnectAck(ConnectAck),
    Disconnect(Disconnect),
    Info(Box<Info>),
    TxCeased(TxNotice),
    TxContinue(TxContinue),
    TxWait(TxNotice),
    TxInterrupt(TxInterrupt),
    CallRestore(CallRestore),
    /// A reserved type (17-31), or a type left unread.
    Other {
        pdu_type: u8,
        call: Option<u16>,
    },
}

/// Notification indicator, if present.
fn notification_text(n: Option<u8>) -> String {
    n.map_or(String::new(), |n| format!("  notification {n}"))
}

impl Cmce {
    pub(super) fn parse(r: &mut Reader) -> Option<Cmce> {
        let pdu_type = r.take(5)? as u8;
        Some(match pdu_type {
            7 => {
                let call = r.take(14)? as u16;
                let timeout = r.take(4)? as u8;
                let hook = r.flag()?;
                let duplex = r.flag()?;
                let service = BasicService(r.take(8)? as u8);
                let grant = r.take(2)? as u8;
                let permission = r.flag()?;
                let priority = r.take(4)? as u8;
                let (mut notification, mut temporary, mut calling) = (None, None, None);
                let mut facility = Vec::new();
                if r.flag()? {
                    notification = r.optional(6)?.map(|v| v as u8);
                    temporary = r.optional(24)?;
                    if r.flag()? {
                        calling = calling_party(r)?;
                    }
                    facility = type3_list(r, &[]);
                }
                Cmce::Setup(Setup {
                    call,
                    timeout,
                    hook,
                    duplex,
                    service,
                    grant,
                    permission,
                    priority,
                    notification,
                    temporary,
                    calling,
                    facility,
                })
            }
            2 => {
                let call = r.take(14)? as u16;
                let timeout = r.take(4)? as u8;
                let hook = r.flag()?;
                let duplex = r.flag()?;
                let grant = r.take(2)? as u8;
                let permission = r.flag()?;
                let ownership = r.flag()?;
                let mut c = Connect {
                    call,
                    timeout,
                    hook,
                    duplex,
                    grant,
                    permission,
                    ownership,
                    priority: None,
                    service: None,
                    temporary: None,
                    notification: None,
                    facility: Vec::new(),
                };
                if r.flag()? {
                    c.priority = r.optional(4)?.map(|v| v as u8);
                    c.service = r.optional(8)?.map(|v| BasicService(v as u8));
                    c.temporary = r.optional(24)?;
                    c.notification = r.optional(6)?.map(|v| v as u8);
                    c.facility = type3_list(r, &[]);
                }
                Cmce::Connect(c)
            }
            11 => {
                let call = r.take(14)? as u16;
                let grant = r.take(2)? as u8;
                let permission = r.flag()?;
                let encryption = r.flag()?;
                r.skip(1)?;
                let (mut notification, mut transmitting) = (None, None);
                if r.flag()? {
                    notification = r.optional(6)?.map(|v| v as u8);
                    if r.flag()? {
                        transmitting = calling_party(r)?;
                    }
                }
                Cmce::TxGranted(TxGranted {
                    call,
                    grant,
                    permission,
                    encryption,
                    notification,
                    transmitting,
                })
            }
            6 => {
                let call = r.take(14)? as u16;
                let cause = r.take(5)? as u8;
                let notification = if r.flag()? {
                    r.optional(6)?.map(|v| v as u8)
                } else {
                    None
                };
                Cmce::Release {
                    call,
                    cause,
                    notification,
                }
            }
            15 => {
                let calling = calling_party(r)?;
                let data_type = r.take(2)? as u8;
                let n = match data_type {
                    0 => 16,
                    1 => 32,
                    2 => 64,
                    _ => r.take(11)? as usize,
                };
                let data = r.rest().get(..n)?.to_vec();
                let tl = (data_type == 3 && data.len() >= 8)
                    .then(|| SdsTl::parse(&data))
                    .flatten();
                Cmce::SdsData(Box::new(SdsData {
                    calling,
                    destination: None,
                    data_type,
                    data,
                    tl,
                }))
            }
            8 => {
                let calling = calling_party(r)?;
                let status = PreCodedStatus::from_raw(r.take(16)? as u16);
                let elements = if r.flag()? {
                    type3_list(r, &[])
                } else {
                    Vec::new()
                };
                Cmce::Status(Status {
                    calling,
                    destination: None,
                    status,
                    elements,
                })
            }
            16 => Cmce::Facility(Facility {
                elements: if r.flag()? {
                    type3_list(r, &[])
                } else {
                    Vec::new()
                },
            }),
            0 => {
                let call = r.take(14)? as u16;
                let setup_timeout = r.take(3)? as u8;
                r.skip(1)?;
                let duplex = r.flag()?;
                let queued = r.flag()?;
                let open = r.flag()?;
                let service = type2(r, open, 8)?.map(|v| BasicService(v as u8));
                let notification = type2(r, open, 6)?.map(|v| v as u8);
                Cmce::Alert(Alert {
                    call,
                    setup_timeout,
                    duplex,
                    queued,
                    service,
                    notification,
                    elements: cmce_elements(r, open),
                })
            }
            1 => {
                let call = r.take(14)? as u16;
                let setup_timeout = r.take(3)? as u8;
                let hook = r.flag()?;
                let duplex = r.flag()?;
                let open = r.flag()?;
                let service = type2(r, open, 8)?.map(|v| BasicService(v as u8));
                let call_status = type2(r, open, 3)?.map(|v| v as u8);
                let notification = type2(r, open, 6)?.map(|v| v as u8);
                Cmce::CallProceeding(CallProceeding {
                    call,
                    setup_timeout,
                    hook,
                    duplex,
                    service,
                    call_status,
                    notification,
                    elements: cmce_elements(r, open),
                })
            }
            3 => {
                let call = r.take(14)? as u16;
                let timeout = r.take(4)? as u8;
                let grant = r.take(2)? as u8;
                let permission = r.flag()?;
                let open = r.flag()?;
                let notification = type2(r, open, 6)?.map(|v| v as u8);
                Cmce::ConnectAck(ConnectAck {
                    call,
                    timeout,
                    grant,
                    permission,
                    notification,
                    elements: cmce_elements(r, open),
                })
            }
            4 => {
                let call = r.take(14)? as u16;
                let cause = r.take(5)? as u8;
                let open = r.flag()?;
                let notification = type2(r, open, 6)?.map(|v| v as u8);
                Cmce::Disconnect(Disconnect {
                    call,
                    cause,
                    notification,
                    elements: cmce_elements(r, open),
                })
            }
            5 => {
                let call = r.take(14)? as u16;
                let reset_timer = r.flag()?;
                let poll_request = r.flag()?;
                let open = r.flag()?;
                let new_call = type2(r, open, 14)?.map(|v| v as u16);
                let timeout = type2(r, open, 4)?.map(|v| v as u8);
                let setup_timeout = type2(r, open, 3)?.map(|v| v as u8);
                let ownership = type2(r, open, 1)?.map(|v| v == 1);
                let modify = type2(r, open, 9)?.map(|v| v as u16);
                let call_status = type2(r, open, 3)?.map(|v| v as u8);
                let temporary = type2(r, open, 24)?;
                let notification = type2(r, open, 6)?.map(|v| v as u8);
                let poll_percentage = type2(r, open, 6)?.map(|v| v as u8);
                let poll_number = type2(r, open, 6)?.map(|v| v as u8);
                Cmce::Info(Box::new(Info {
                    call,
                    reset_timer,
                    poll_request,
                    new_call,
                    timeout,
                    setup_timeout,
                    ownership,
                    modify,
                    call_status,
                    temporary,
                    notification,
                    poll_percentage,
                    poll_number,
                    elements: cmce_elements(r, open),
                }))
            }
            9 | 12 => {
                let call = r.take(14)? as u16;
                let permission = r.flag()?;
                let open = r.flag()?;
                let notice = TxNotice {
                    call,
                    permission,
                    notification: type2(r, open, 6)?.map(|v| v as u8),
                    elements: cmce_elements(r, open),
                };
                if pdu_type == 9 {
                    Cmce::TxCeased(notice)
                } else {
                    Cmce::TxWait(notice)
                }
            }
            10 => {
                let call = r.take(14)? as u16;
                let resume = r.flag()?;
                let permission = r.flag()?;
                let open = r.flag()?;
                Cmce::TxContinue(TxContinue {
                    call,
                    resume,
                    permission,
                    notification: type2(r, open, 6)?.map(|v| v as u8),
                    elements: cmce_elements(r, open),
                })
            }
            13 => {
                let call = r.take(14)? as u16;
                let grant = r.take(2)? as u8;
                let permission = r.flag()?;
                let encryption = r.flag()?;
                r.skip(1)?;
                let open = r.flag()?;
                let notification = type2(r, open, 6)?.map(|v| v as u8);
                // Transmitting party as in the D-TX GRANTED (type 2 identifier, conditional
                // address); tetra-bluestation gives the SSI and the extension a P-bit each.
                let transmitting = if open && r.flag()? {
                    calling_party(r)?
                } else {
                    None
                };
                Cmce::TxInterrupt(TxInterrupt {
                    call,
                    grant,
                    permission,
                    encryption,
                    notification,
                    transmitting,
                    elements: cmce_elements(r, open),
                })
            }
            14 => {
                let call = r.take(14)? as u16;
                let grant = r.take(2)? as u8;
                let permission = r.flag()?;
                let reset_timer = r.flag()?;
                let open = r.flag()?;
                let new_call = type2(r, open, 14)?.map(|v| v as u16);
                let timeout = type2(r, open, 4)?.map(|v| v as u8);
                let call_status = type2(r, open, 3)?.map(|v| v as u8);
                let modify = type2(r, open, 9)?.map(|v| v as u16);
                let notification = type2(r, open, 6)?.map(|v| v as u8);
                Cmce::CallRestore(CallRestore {
                    call,
                    grant,
                    permission,
                    reset_timer,
                    new_call,
                    timeout,
                    call_status,
                    modify,
                    notification,
                    elements: cmce_elements(r, open),
                })
            }
            t => Cmce::Other {
                pdu_type: t,
                call: None,
            },
        })
    }

    pub fn pdu_type(&self) -> u8 {
        match self {
            Cmce::Setup(_) => 7,
            Cmce::Connect(_) => 2,
            Cmce::TxGranted(_) => 11,
            Cmce::Release { .. } => 6,
            Cmce::SdsData(_) => 15,
            Cmce::Status(_) => 8,
            Cmce::Facility(_) => 16,
            Cmce::Alert(_) => 0,
            Cmce::CallProceeding(_) => 1,
            Cmce::ConnectAck(_) => 3,
            Cmce::Disconnect(_) => 4,
            Cmce::Info(_) => 5,
            Cmce::TxCeased(_) => 9,
            Cmce::TxContinue(_) => 10,
            Cmce::TxWait(_) => 12,
            Cmce::TxInterrupt(_) => 13,
            Cmce::CallRestore(_) => 14,
            Cmce::Other { pdu_type, .. } => *pdu_type,
        }
    }

    pub fn name(&self) -> &'static str {
        CMCE_NAMES
            .get(usize::from(self.pdu_type()))
            .copied()
            .unwrap_or("CMCE reserved")
    }

    /// Call identifier, if the PDU has one.
    pub fn call(&self) -> Option<u16> {
        match self {
            Cmce::Setup(s) => Some(s.call),
            Cmce::Connect(c) => Some(c.call),
            Cmce::TxGranted(t) => Some(t.call),
            Cmce::Release { call, .. } => Some(*call),
            Cmce::SdsData(_) | Cmce::Status(_) => None,
            Cmce::Facility(_) => None,
            Cmce::Alert(a) => Some(a.call),
            Cmce::CallProceeding(p) => Some(p.call),
            Cmce::ConnectAck(a) => Some(a.call),
            Cmce::Disconnect(d) => Some(d.call),
            Cmce::Info(i) => Some(i.call),
            Cmce::TxCeased(t) | Cmce::TxWait(t) => Some(t.call),
            Cmce::TxContinue(t) => Some(t.call),
            Cmce::TxInterrupt(t) => Some(t.call),
            Cmce::CallRestore(c) => Some(c.call),
            Cmce::Other { call, .. } => *call,
        }
    }

    pub fn summary(&self) -> String {
        let name = self.name();
        match self {
            Cmce::Setup(s) => {
                let from = s.calling.map_or(String::new(), |p| format!("  from {p}"));
                format!(
                    "{name}  call {}{from}  {}  priority {}  transmission {}{}",
                    s.call,
                    s.service,
                    s.priority,
                    grant_name(s.grant),
                    notification_text(s.notification)
                )
            }
            Cmce::Connect(c) => format!(
                "{name}  call {}  transmission {}{}{}",
                c.call,
                grant_name(c.grant),
                if c.ownership { "  owner" } else { "" },
                notification_text(c.notification)
            ),
            Cmce::TxGranted(t) => {
                let who = t
                    .transmitting
                    .map_or(String::new(), |p| format!("  speaker {p}"));
                format!(
                    "{name}  call {}  transmission {}{who}{}{}",
                    t.call,
                    grant_name(t.grant),
                    if t.encryption { "  encrypted" } else { "" },
                    notification_text(t.notification)
                )
            }
            Cmce::Release {
                call,
                cause,
                notification,
            } => format!(
                "{name}  call {call}  cause {cause} ({}){}",
                disconnect_cause(*cause),
                notification_text(*notification)
            ),
            Cmce::SdsData(d) => {
                let to = d.destination.map_or(String::new(), |p| format!("  to {p}"));
                let detail = match (&d.tl, d.user_data_16()) {
                    (Some(tl), _) => tl.summary(),
                    (None, Some(value)) => format!("user data 0x{value:04X}"),
                    (None, None) => format!("{} uninterpreted bits", d.data.len()),
                };
                let from = d
                    .calling
                    .map_or_else(|| "no address".to_string(), |p| p.to_string());
                format!(
                    "{name}  from {from}{to}  type {}  {detail}",
                    d.data_type + 1
                )
            }
            Cmce::Status(s) => {
                let to = s.destination.map_or(String::new(), |p| format!("  to {p}"));
                let from = s
                    .calling
                    .map_or_else(|| "no address".to_string(), |p| p.to_string());
                format!(
                    "{name}  from {from}{to}  {}{}",
                    s.status,
                    cmce_elements_text(&s.elements)
                )
            }
            Cmce::Other { call, .. } => match call {
                Some(c) => format!("{name}  call {c}"),
                None => name.to_string(),
            },
            Cmce::Facility(f) => format!("{name}  {}", f.summary()),
            Cmce::Alert(a) => format!(
                "{name}  call {}{}  set-up timeout {}{}{}{}{}",
                a.call,
                a.service.map_or(String::new(), |s| format!("  {s}")),
                setup_timeout(a.setup_timeout),
                if a.queued { "  queued" } else { "" },
                if a.duplex { "  duplex" } else { "" },
                notification_text(a.notification),
                cmce_elements_text(&a.elements)
            ),
            Cmce::CallProceeding(p) => format!(
                "{name}  call {}{}{}  set-up timeout {}{}{}",
                p.call,
                p.service.map_or(String::new(), |s| format!("  {s}")),
                p.call_status
                    .map_or(String::new(), |s| format!("  {}", call_status(s))),
                setup_timeout(p.setup_timeout),
                notification_text(p.notification),
                cmce_elements_text(&p.elements)
            ),
            Cmce::ConnectAck(a) => format!(
                "{name}  call {}  transmission {}  timeout {}{}{}",
                a.call,
                grant_name(a.grant),
                call_timeout(a.timeout),
                notification_text(a.notification),
                cmce_elements_text(&a.elements)
            ),
            Cmce::Disconnect(d) => format!(
                "{name}  call {}  cause {} ({}){}{}",
                d.call,
                d.cause,
                disconnect_cause(d.cause),
                notification_text(d.notification),
                cmce_elements_text(&d.elements)
            ),
            Cmce::Info(i) => {
                let mut t = format!("{name}  call {}", i.call);
                if let Some(n) = i.new_call {
                    t += &format!("  new call {n}");
                }
                if let Some(s) = i.call_status {
                    t += &format!("  {}", call_status(s));
                }
                if let Some(v) = i.timeout {
                    t += &format!("  timeout {}", call_timeout(v));
                }
                if let Some(v) = i.setup_timeout {
                    t += &format!("  set-up timeout {}", setup_timeout(v));
                }
                if i.ownership == Some(true) {
                    t += "  owner";
                }
                if let Some(m) = i.modify {
                    t += &format!("  {}", modify_text(m));
                }
                if let Some(a) = i.temporary {
                    t += &format!("  temporary {a}");
                }
                if i.reset_timer {
                    t += "  timer reset";
                }
                if i.poll_request {
                    t += "  poll";
                }
                if let Some(p) = i.poll_percentage {
                    t += &format!("  poll {p}%");
                }
                if let Some(n) = i.poll_number {
                    t += &format!("  poll responses {n}");
                }
                t + &notification_text(i.notification) + &cmce_elements_text(&i.elements)
            }
            Cmce::TxCeased(n) | Cmce::TxWait(n) => format!(
                "{name}  call {}{}{}{}",
                n.call,
                if n.permission { "  no requests" } else { "" },
                notification_text(n.notification),
                cmce_elements_text(&n.elements)
            ),
            Cmce::TxContinue(c) => format!(
                "{name}  call {}  {}{}{}{}",
                c.call,
                if c.resume { "continue" } else { "not continue" },
                if c.permission { "  no requests" } else { "" },
                notification_text(c.notification),
                cmce_elements_text(&c.elements)
            ),
            Cmce::TxInterrupt(t) => format!(
                "{name}  call {}  transmission {}{}{}{}{}",
                t.call,
                grant_name(t.grant),
                t.transmitting
                    .map_or(String::new(), |p| format!("  speaker {p}")),
                if t.encryption { "  encrypted" } else { "" },
                notification_text(t.notification),
                cmce_elements_text(&t.elements)
            ),
            Cmce::CallRestore(c) => {
                let mut t = format!(
                    "{name}  call {}  transmission {}",
                    c.call,
                    grant_name(c.grant)
                );
                if let Some(n) = c.new_call {
                    t += &format!("  new call {n}");
                }
                if let Some(s) = c.call_status {
                    t += &format!("  {}", call_status(s));
                }
                if let Some(v) = c.timeout {
                    t += &format!("  timeout {}", call_timeout(v));
                }
                if let Some(m) = c.modify {
                    t += &format!("  {}", modify_text(m));
                }
                if c.reset_timer {
                    t += "  timer reset";
                }
                t + &notification_text(c.notification) + &cmce_elements_text(&c.elements)
            }
        }
    }
}

/// TETRA network time (18.5.24).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NetworkTime {
    /// 2 s intervals from the start of the year, in UTC.
    pub utc_2s: u32,
    /// Local time offset in quarter hours (with sign).
    pub offset_15min: i8,
    /// Year from 2000.
    pub year: u8,
}

impl NetworkTime {
    fn read(r: &mut Reader) -> Option<NetworkTime> {
        let utc_2s = r.take(24)?;
        let negative = r.flag()?;
        let offset = r.take(6)? as i8;
        let year = r.take(6)? as u8;
        r.skip(11)?;
        Some(NetworkTime {
            utc_2s,
            offset_15min: if negative { -offset } else { offset },
            year,
        })
    }
}

impl fmt::Display for NetworkTime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let year = 2000 + i64::from(self.year);
        let secs = i64::from(self.utc_2s) * 2;
        let mut day = secs / 86_400;
        let leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
        let months = [
            31,
            if leap { 29 } else { 28 },
            31,
            30,
            31,
            30,
            31,
            31,
            30,
            31,
            30,
            31,
        ];
        let mut month = 0;
        while month < 11 && day >= months[month] {
            day -= months[month];
            month += 1;
        }
        let s = secs % 86_400;
        let off = i32::from(self.offset_15min) * 15;
        write!(
            f,
            "{year}-{:02}-{:02} {:02}:{:02}:{:02} UTC, local time {}{:02}:{:02}",
            month + 1,
            day + 1,
            s / 3600,
            s / 60 % 60,
            s % 60,
            if off < 0 { '-' } else { '+' },
            off.abs() / 60,
            off.abs() % 60
        )
    }
}

/// Information about a neighbour cell (18.5.17).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NeighbourCell {
    pub id: u8,
    pub reselection: u8,
    pub synchronised: bool,
    pub load: u8,
    pub carrier: u16,
    /// Band, offset, duplex spacing and inversion (10 bits), if different from the cell.
    pub carrier_extension: Option<u16>,
    pub mcc: Option<u16>,
    pub mnc: Option<u16>,
    pub location_area: Option<u16>,
    pub max_tx_power: Option<u8>,
    pub min_rx_level: Option<u8>,
    pub subscriber_class: Option<u16>,
    pub services: Option<u16>,
    pub timeshare: Option<u8>,
    pub frame_offset: Option<u8>,
}

impl NeighbourCell {
    fn read(r: &mut Reader) -> Option<NeighbourCell> {
        let mut c = NeighbourCell {
            id: r.take(5)? as u8,
            reselection: r.take(2)? as u8,
            synchronised: r.flag()?,
            load: r.take(2)? as u8,
            carrier: r.take(12)? as u16,
            carrier_extension: None,
            mcc: None,
            mnc: None,
            location_area: None,
            max_tx_power: None,
            min_rx_level: None,
            subscriber_class: None,
            services: None,
            timeshare: None,
            frame_offset: None,
        };
        if r.flag()? {
            c.carrier_extension = r.optional(10)?.map(|v| v as u16);
            c.mcc = r.optional(10)?.map(|v| v as u16);
            c.mnc = r.optional(14)?.map(|v| v as u16);
            c.location_area = r.optional(14)?.map(|v| v as u16);
            c.max_tx_power = r.optional(3)?.map(|v| v as u8);
            c.min_rx_level = r.optional(4)?.map(|v| v as u8);
            c.subscriber_class = r.optional(16)?.map(|v| v as u16);
            c.services = r.optional(12)?.map(|v| v as u16);
            c.timeshare = r.optional(5)?.map(|v| v as u8);
            c.frame_offset = r.optional(6)?.map(|v| v as u8);
        }
        Some(c)
    }

    /// Downlink frequency, with band and offset from the extension or, if missing, the given
    /// ones (of the transmitting cell).
    pub fn downlink_hz(&self, band: u8, offset: u8) -> f64 {
        let (band, offset) = self
            .carrier_extension
            .map_or((band, offset), |e| ((e >> 6) as u8, (e >> 4 & 3) as u8));
        const OFFSET: [f64; 4] = [0.0, 6_250.0, -6_250.0, 12_500.0];
        f64::from(band) * 100e6 + f64::from(self.carrier) * 25e3 + OFFSET[usize::from(offset & 3)]
    }

    pub fn summary(&self) -> String {
        let mut s = format!("cell {} carrier {}", self.id, self.carrier);
        if let Some(la) = self.location_area {
            s += &format!(" LA {la}");
        }
        if let (Some(mcc), Some(mnc)) = (self.mcc, self.mnc) {
            s += &format!(" network {mcc}/{mnc}");
        }
        s
    }
}

/// D-NWRK-BROADCAST (18.4.1.4.1).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NwrkBroadcast {
    pub reselection: u16,
    pub load: u8,
    pub time: Option<NetworkTime>,
    pub cells: Vec<NeighbourCell>,
}

impl NwrkBroadcast {
    pub(super) fn read(r: &mut Reader) -> Option<NwrkBroadcast> {
        let reselection = r.take(16)? as u16;
        let load = r.take(2)? as u8;
        let mut time = None;
        let mut cells = Vec::new();
        if r.flag()? {
            if r.flag()? {
                time = Some(NetworkTime::read(r)?);
            }
            if r.flag()? {
                let n = r.take(3)?;
                for _ in 0..n {
                    cells.push(NeighbourCell::read(r)?);
                }
            }
        }
        Some(NwrkBroadcast {
            reselection,
            load,
            time,
            cells,
        })
    }
}

/// The content of a TL-SDU.
#[derive(Debug, Clone, PartialEq)]
pub enum L3 {
    Mm(Mm),
    Cmce(Cmce),
    Sndcp(Sndcp),
    Mle(Mle),
    /// Discriminator without decoding (management, test, reserved).
    Other {
        pdisc: u8,
    },
    /// PDU shorter than its fields, or with a reserved value.
    Malformed {
        pdisc: u8,
    },
}

pub fn pdisc_name(p: u8) -> &'static str {
    match p {
        PDISC_MM => "MM",
        PDISC_CMCE => "CMCE",
        PDISC_SNDCP => "SNDCP",
        PDISC_MLE => "MLE",
        6 => "management",
        7 => "test",
        _ => "reserved",
    }
}

impl L3 {
    /// From a TL-SDU (at least 3 bits).
    pub fn parse(bits: &[u8]) -> Option<L3> {
        let mut r = Reader::new(bits);
        let pdisc = r.take(3)? as u8;
        let parsed = match pdisc {
            PDISC_MM => r.take(4).map(|t| L3::Mm(Mm::parse(t as u8, &mut r))),
            PDISC_CMCE => Cmce::parse(&mut r).map(L3::Cmce),
            PDISC_SNDCP => Sndcp::parse(&mut r).map(L3::Sndcp),
            PDISC_MLE => Mle::parse(&mut r).map(L3::Mle),
            p => Some(L3::Other { pdisc: p }),
        };
        Some(parsed.unwrap_or(L3::Malformed { pdisc }))
    }

    /// Short name, for the counts.
    pub fn name(&self) -> &'static str {
        match self {
            L3::Mm(m) => MM_NAMES[usize::from(m.pdu_type() & 15)],
            L3::Cmce(c) => c.name(),
            L3::Sndcp(s) => s.pdu.name(),
            L3::Mle(m) => m.name(),
            L3::Other { pdisc } => pdisc_name(*pdisc),
            L3::Malformed { .. } => "unreadable",
        }
    }

    pub fn summary(&self) -> String {
        match self {
            L3::Mm(m) => format!("MM {}", m.detail()),
            L3::Cmce(c) => format!("CMCE {}", c.summary()),
            L3::Sndcp(s) => format!("SNDCP {}", s.summary()),
            L3::Mle(Mle::NwrkBroadcast(b)) => {
                let time = b.time.map_or(String::new(), |t| format!("  time {t}"));
                let cells: Vec<String> = b.cells.iter().map(NeighbourCell::summary).collect();
                format!(
                    "MLE D-NWRK-BROADCAST  reselection {:04X} load {}{time}  {} neighbours{}{}",
                    b.reselection,
                    b.load,
                    b.cells.len(),
                    if cells.is_empty() { "" } else { ": " },
                    cells.join(", ")
                )
            }
            L3::Mle(m) => format!("MLE {}", m.detail()),
            L3::Other { pdisc } => format!("{} (discriminator {pdisc})", pdisc_name(*pdisc)),
            L3::Malformed { pdisc } => format!("{} unreadable", pdisc_name(*pdisc)),
        }
    }
}

#[cfg(test)]
// The binary constants of the tests are grouped by field.
#[allow(clippy::unusual_byte_groupings)]
mod tests {
    use super::*;

    fn hex_bits(h: &str, n: usize) -> Vec<u8> {
        h.chars()
            .flat_map(|c| {
                let v = c.to_digit(16).unwrap();
                (0..4).map(move |k| (v >> (3 - k) & 1) as u8)
            })
            .take(n)
            .collect()
    }

    /// `n` bits of `v`, most significant first (zeros above bit 63, for long padding).
    fn push(b: &mut Vec<u8>, v: u64, n: usize) {
        b.extend(
            (0..n)
                .rev()
                .map(|k| (v.checked_shr(k as u32).unwrap_or(0) & 1) as u8),
        );
    }

    #[test]
    fn sndcp_through_the_discriminator() {
        // SN-DATA, NSAPI 2, no compression, a 20-octet IPv4 header (ICMP, 10.0.0.1 -> 10.0.0.2).
        let mut b = Vec::new();
        push(&mut b, u64::from(PDISC_SNDCP), 3);
        push(&mut b, 5, 4);
        push(&mut b, 2, 4);
        push(&mut b, 0, 8);
        for x in [
            0x45u8, 0, 0, 20, 0, 0, 0, 0, 64, 1, 0x66, 0xE7, 10, 0, 0, 1, 10, 0, 0, 2,
        ] {
            push(&mut b, u64::from(x), 8);
        }
        let l3 = L3::parse(&b).unwrap();
        assert_eq!(l3.name(), "SN-DATA");
        assert_eq!(
            l3.summary(),
            "SNDCP SN-DATA  NSAPI 2  IPv4 10.0.0.1 -> 10.0.0.2  ICMP  20 octets"
        );
        // Truncated inside the type 1 fields.
        assert_eq!(
            L3::parse(&b[..3 + 4 + 4 + 2]),
            Some(L3::Malformed { pdisc: PDISC_SNDCP })
        );
    }

    #[test]
    fn nwrk_broadcast_of_a_captured_cell() {
        // TL-SDU of the first MAC-RESOURCE/MAC-END pair of `cella472_g40` (7.63 s).
        let tl = hex_bits(
            concat!(
                "A968F0CBEE1B8235FFFC74B458801601296A71003002D2D462006806A587C40",
                "0E00F4B4C8801E022968D1004004D2D0E200880"
            ),
            407,
        );
        let L3::Mle(Mle::NwrkBroadcast(b)) = L3::parse(&tl).unwrap() else {
            panic!("{:?}", L3::parse(&tl));
        };
        assert_eq!((b.reselection, b.load), (0x5a3c, 0));
        let t = b.time.unwrap();
        assert_eq!(t.to_string(), "2026-03-14 09:26:52 UTC, local time +01:00");
        let got: Vec<(u8, u16, Option<u16>)> = b
            .cells
            .iter()
            .map(|c| (c.id, c.carrier, c.location_area))
            .collect();
        assert_eq!(
            got,
            [
                (3, 2885, Some(11)),
                (4, 2899, Some(12)),
                (5, 2897, Some(13)),
                (6, 2831, Some(14)),
                (7, 2892, Some(15)),
                (8, 2886, Some(16)),
                (9, 2883, Some(17)),
            ]
        );
        assert_eq!(b.cells[0].downlink_hz(4, 0), 472.125e6);
    }

    #[test]
    fn call_control_pdus() {
        // D-SETUP: call 300, clear group voice, from SSI 2001.
        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 7, 5);
        push(&mut b, 300, 14);
        push(&mut b, 0b0011_0_1, 6);
        push(&mut b, 0b000_0_01_00, 8);
        push(&mut b, 0, 2);
        push(&mut b, 1, 1);
        push(&mut b, 5, 4);
        push(&mut b, 0b1_0_0_1, 4);
        push(&mut b, 1, 2);
        push(&mut b, 2001, 24);
        b.push(0); // no type 3 element
        let L3::Cmce(c) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!(
            c.summary(),
            "D-SETUP  call 300  from SSI 2001  group voice, clear  priority 5  transmission granted"
        );
        let Cmce::Setup(s) = c else { panic!() };
        assert!(s.service.group() && s.duplex && !s.hook);
        assert_eq!(s.timeout, 3);
        // With a facility element after the calling party, and without the O-bit (then
        // nothing follows the priority, whatever the bits look like).
        let element = |b: &mut Vec<u8>| {
            push(b, 1, 1);
            push(b, 3, 4);
            push(b, 8, 11);
            push(b, 0x5a, 8);
            push(b, 0, 1);
        };
        let mut f = b[..b.len() - 1].to_vec();
        element(&mut f);
        let Some(L3::Cmce(Cmce::Setup(s))) = L3::parse(&f) else {
            panic!()
        };
        assert_eq!((s.calling, s.facility.len()), (Some(Party::Ssi(2001)), 1));
        let mut f = b[..43].to_vec();
        f.push(0);
        element(&mut f);
        let Some(L3::Cmce(Cmce::Setup(s))) = L3::parse(&f) else {
            panic!()
        };
        assert_eq!((s.priority, s.calling, s.facility.len()), (5, None, 0));

        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 11, 5);
        push(&mut b, 300, 14);
        push(&mut b, 0b00_0_1_0, 5);
        push(&mut b, 0b1_0_1, 3);
        push(&mut b, 2, 2);
        push(&mut b, 2002, 24);
        push(&mut b, 0x3c8, 24);
        assert_eq!(
            L3::parse(&b).unwrap().summary(),
            "CMCE D-TX GRANTED  call 300  transmission granted  speaker SSI 2002 est 968  encrypted"
        );

        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 6, 5);
        push(&mut b, 300, 14);
        push(&mut b, 1, 5);
        push(&mut b, 0, 1);
        assert_eq!(
            L3::parse(&b).unwrap().summary(),
            "CMCE D-RELEASE  call 300  cause 1 (user request)"
        );
        // With the O-bit and notification 9.
        let mut n = b.clone();
        n.pop();
        push(&mut n, 0b1_1_001001_0, 9);
        assert_eq!(
            L3::parse(&n).unwrap().summary(),
            "CMCE D-RELEASE  call 300  cause 1 (user request)  notification 9"
        );
        // Too short: unreadable, not an error.
        assert_eq!(
            L3::parse(&b[..20]).unwrap(),
            L3::Malformed { pdisc: PDISC_CMCE }
        );

        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 15, 5);
        push(&mut b, 1, 2);
        push(&mut b, 123_456, 24);
        push(&mut b, 3, 2);
        push(&mut b, 48, 11);
        // Protocol 0x82, unconfirmed transfer, reference 1, 8-bit text.
        let bytes: [u8; 6] = [0x82, 0x00, 0x01, 0x01, b'H', b'i'];
        for byte in bytes {
            push(&mut b, u64::from(byte), 8);
        }
        let L3::Cmce(Cmce::SdsData(d)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!(d.calling, Some(Party::Ssi(123_456)));
        assert_eq!(d.data.len(), 48);
        let tl = d.tl.as_ref().expect("header SDS-TL");
        assert_eq!((tl.protocol_id, tl.message_type), (0x82, Some(0)));
        assert_eq!(tl.summary(), "text \"Hi\" (8 bit)");
        assert_eq!(
            Cmce::SdsData(d).summary(),
            "D-SDS-DATA  from SSI 123456  type 4  text \"Hi\" (8 bit)"
        );

        // User-defined data 1: 16 bits, without an SDS-TL header (not a status).
        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 15, 5);
        push(&mut b, 1, 2);
        push(&mut b, 2002, 24);
        push(&mut b, 0, 2);
        push(&mut b, 0x1234, 16);
        let L3::Cmce(Cmce::SdsData(d)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!(d.user_data_16(), Some(0x1234));
        assert_eq!(
            Cmce::SdsData(d).summary(),
            "D-SDS-DATA  from SSI 2002  type 1  user data 0x1234"
        );

        // A short LIP: 45° N, 90° E, error 2, stationary.
        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 15, 5);
        push(&mut b, 1, 2);
        push(&mut b, 13_916_602, 24);
        push(&mut b, 3, 2);
        push(&mut b, 76, 11);
        // LIP (protocol 0x0A, without an SDS-TL header), short location report.
        push(&mut b, 0x0a, 8);
        push(&mut b, 0, 2);
        push(&mut b, 0, 2);
        push(&mut b, 0x80_0000, 25);
        push(&mut b, 0x40_0000, 24);
        push(&mut b, 2, 3);
        push(&mut b, 0, 7);
        push(&mut b, 0, 4);
        push(&mut b, 0, 1);
        let L3::Cmce(Cmce::SdsData(d)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        let tl = d.tl.as_ref().expect("LIP");
        assert_eq!((tl.protocol_id, tl.message_type), (0x0a, None));
        let SdsPayload::Location(l) = &tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert_eq!(l.position, Some((45.0, 90.0)));
        assert_eq!(l.position_error, Some(2));
        assert_eq!(l.speed_kmh, Some(0.0));
        assert_eq!(
            tl.summary(),
            "position 45.0000 N  90.0000 E  0 km/h  direction 0°"
        );
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 5, 4);
        assert_eq!(
            L3::parse(&b).unwrap().summary(),
            "MM D-LOCATION UPDATE ACCEPT  (truncated)"
        );
    }

    /// A D-STATUS: calling party, 16-bit status and, with the O-bit, type 3 elements.
    fn d_status(calling: &[(u64, usize)], status: u16, tail: &[(u64, usize)]) -> Vec<u8> {
        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 8, 5);
        for &(v, n) in calling {
            push(&mut b, v, n);
        }
        push(&mut b, u64::from(status), 16);
        for &(v, n) in tail {
            push(&mut b, v, n);
        }
        b
    }

    #[test]
    fn status_pdus() {
        // SSI 2002, network/user status 0x8001, no O-bit.
        let b = d_status(&[(1, 2), (2002, 24)], 0x8001, &[(0, 1)]);
        let L3::Cmce(c) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!((c.pdu_type(), c.name(), c.call()), (8, "D-STATUS", None));
        assert_eq!(
            c.summary(),
            "D-STATUS  from SSI 2002  status 0x8001 (network/user 32769)"
        );
        let Cmce::Status(s) = c else { panic!() };
        assert_eq!(s.calling, Some(Party::Ssi(2002)));
        assert_eq!(s.status, PreCodedStatus::NetworkUser(0x8001));
        assert!(s.elements.is_empty() && s.destination.is_none());

        // Emergency from a TSI, with the destination filled in (by the upper MAC).
        let b = d_status(&[(2, 2), (7, 24), (0x3c8, 24)], 0, &[(0, 1)]);
        let Some(L3::Cmce(Cmce::Status(mut s))) = L3::parse(&b) else {
            panic!()
        };
        assert_eq!(s.calling, Some(Party::Tsi(7, 0x3c8)));
        s.destination = Some(Party::Ssi(9));
        assert_eq!(
            Cmce::Status(s).summary(),
            "D-STATUS  from SSI 7 est 968  to SSI 9  status 0x0000 (emergency)"
        );

        // Calling party type 0 (no address) and an SDS-TL short report: message consumed,
        // reference 0x2A.
        let b = d_status(&[(0, 2)], 0x7f2a, &[(0, 1)]);
        let Some(L3::Cmce(c @ Cmce::Status(_))) = L3::parse(&b) else {
            panic!()
        };
        assert_eq!(
            c.summary(),
            "D-STATUS  from no address  status 0x7F2A (SDS short report: message consumed, reference 42)"
        );
        let Cmce::Status(s) = c else { panic!() };
        assert_eq!(s.calling, None);
        assert_eq!(
            s.status,
            PreCodedStatus::ShortReport {
                report_type: 3,
                reference: 0x2a
            }
        );
        assert_eq!(
            s.status.to_string(),
            "status 0x7F2A (SDS short report: message consumed, reference 42)"
        );

        // The range edges of table 14.72.
        assert_eq!(
            PreCodedStatus::from_raw(0x7bff),
            PreCodedStatus::Reserved(0x7bff)
        );
        assert_eq!(PreCodedStatus::from_raw(1), PreCodedStatus::Reserved(1));
        assert_eq!(
            PreCodedStatus::from_raw(0x7c00),
            PreCodedStatus::ShortReport {
                report_type: 0,
                reference: 0
            }
        );
        assert_eq!(
            PreCodedStatus::from_raw(0x7dff),
            PreCodedStatus::ShortReport {
                report_type: 1,
                reference: 0xff
            }
        );
        assert_eq!(
            PreCodedStatus::from_raw(0x7fff),
            PreCodedStatus::ShortReport {
                report_type: 3,
                reference: 0xff
            }
        );
        assert_eq!(
            PreCodedStatus::from_raw(0x8000),
            PreCodedStatus::NetworkUser(0x8000)
        );
        for v in [0u16, 1, 0x7bff, 0x7c00, 0x7e05, 0x7fff, 0x8000, 0xffff] {
            assert_eq!(PreCodedStatus::from_raw(v).raw(), v);
        }
        assert_eq!(short_report_type(0), "protocol or encoding not supported");
        assert_eq!(short_report_type(1), "destination memory full");
        assert_eq!(short_report_type(2), "message received");
        assert_eq!(
            PreCodedStatus::Reserved(5).to_string(),
            "status 0x0005 (reserved)"
        );

        // O-bit with two type 3 elements (external subscriber number 12 bits, DM-MS address
        // 24 bits), then the M-bit at 0.
        let tail = [
            (1, 1),
            (1, 1),
            (2, 4),
            (12, 11),
            (0xabc, 12),
            (1, 1),
            (6, 4),
            (24, 11),
            (0x123456, 24),
            (0, 1),
        ];
        let b = d_status(&[(1, 2), (2002, 24)], 0x8002, &tail);
        let L3::Cmce(c) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!(
            c.summary(),
            concat!(
                "D-STATUS  from SSI 2002  status 0x8002 (network/user 32770)",
                "  external subscriber number (type 2 rep 1 12 bits)",
                "  DM-MS address (type 6 rep 1 24 bits)"
            )
        );
        // Without the O-bit the same bits are not elements.
        let mut no_o = tail;
        no_o[0] = (0, 1);
        let b = d_status(&[(1, 2), (2002, 24)], 0x8002, &no_o);
        let Some(L3::Cmce(Cmce::Status(s))) = L3::parse(&b) else {
            panic!()
        };
        assert!(s.elements.is_empty());
        // Too short (status cut): unreadable.
        let b = d_status(&[(1, 2), (2002, 24)], 0x8002, &[]);
        assert_eq!(
            L3::parse(&b[..b.len() - 1]).unwrap(),
            L3::Malformed { pdisc: PDISC_CMCE }
        );
        // Reserved calling party type: unreadable.
        let b = d_status(&[(3, 2), (2002, 24)], 0x8002, &[(0, 1)]);
        assert_eq!(L3::parse(&b).unwrap(), L3::Malformed { pdisc: PDISC_CMCE });
    }

    /// The SDS-TL content of a D-SDS-DATA with length, from its bytes.
    fn sds_tl(bytes: &[u8], tail: &[(u64, usize)]) -> SdsTl {
        let mut data = Vec::new();
        for &byte in bytes {
            push(&mut data, u64::from(byte), 8);
        }
        for &(v, n) in tail {
            push(&mut data, v, n);
        }
        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 15, 5);
        push(&mut b, 1, 2);
        push(&mut b, 1000, 24);
        push(&mut b, 3, 2);
        push(&mut b, data.len() as u64, 11);
        b.extend(&data);
        b.push(0);
        let L3::Cmce(Cmce::SdsData(d)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        d.tl.expect("SDS-TL")
    }

    #[test]
    fn sds_reports_text_codings_and_long_location() {
        // SDS-REPORT: flags, delivery status 0x00, reference 0x2A (as tetra-bluestation
        // writes it); SDS-ACK: delivery status 0x02, reference 7.
        let tl = sds_tl(&[0x82, 0x10, 0x00, 0x2a], &[]);
        assert_eq!(tl.summary(), "SDS report  reference 42  outcome 0x00");
        let tl = sds_tl(&[0x82, 0x20, 0x27], &[(0, 4)]);
        assert_eq!(
            tl.summary(),
            "SDS acknowledgement  reference 112  outcome 0x02"
        );
        let tl = sds_tl(&[0x82, 0x20, 0x20, 0x70], &[]);
        assert_eq!(tl.message_reference, Some(0x07));

        // Latin 1 text (coding 1) with an accented letter; simple text has no timestamp
        // even with the first bit set.
        let tl = sds_tl(&[0x82, 0x00, 0x05, 0x01, b'P', 0xe0], &[]);
        assert_eq!(tl.summary(), "text \"Pà\" (8 bit)");
        let tl = sds_tl(&[0x02, 0x81, b'o', b'k', b'!', b'?'], &[]);
        assert_eq!(tl.summary(), "text \"ok!?\" (8 bit)");

        // Location system with SDS-TL (0x83): not LIP; NMEA sentence after the coding
        // scheme. Simple location system (0x03): no SDS-TL header.
        let mut bytes = vec![0x83, 0x00, 0x01, 0x00];
        bytes.extend(b"$GPGLL,1*4D\r\n");
        let tl = sds_tl(&bytes, &[]);
        assert_eq!(tl.message_reference, Some(1));
        let SdsPayload::LocationSystem(ls) = &tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert_eq!(ls.coding, 0);
        assert_eq!(tl.summary(), "location system NMEA  $GPGLL,1*4D");
        let tl = sds_tl(&[0x03, 0x01, 0xab, 0xcd], &[(0, 3)]);
        assert_eq!(tl.message_type, None);
        assert_eq!(tl.summary(), "location system RTCM SC-104 (2 bytes)");

        // Long location report: point with altitude, horizontal velocity 30 with
        // uncertainty (type 2).
        let tl = sds_tl(
            &[0x0a],
            &[
                (1, 2),
                (3, 4),
                (1, 2),
                (2, 2),
                (4, 4),
                (0x80_0000, 25),
                (0x40_0000, 24),
                (0x9c4, 12),
                (2, 3),
                (28, 7),
                (5, 3),
                (0, 10),
            ],
        );
        let SdsPayload::Location(l) = &tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert_eq!(l.position, Some((45.0, 90.0)));
        assert_eq!(
            (l.altitude, l.speed_kmh, l.time_elapsed),
            (Some(Altitude { raw: 0x9c4 }), Some(28.0), Some(2))
        );
        assert_eq!(
            tl.summary(),
            "position 45.0000 N  90.0000 E  altitude 251 m (user reference)  28 km/h  \
             reason 0 (powered on)"
        );
        // A point with a position error (shape 10).
        let tl = sds_tl(
            &[0x0a],
            &[
                (1, 2),
                (3, 4),
                (0, 2),
                (10, 4),
                (0, 25),
                (0, 24),
                (5, 3),
                (0, 3),
                (0, 10),
            ],
        );
        let SdsPayload::Location(l) = tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert_eq!((l.position_error, l.speed_kmh), (Some(5), None));
        // Unknown speed (127) in a short report.
        let tl = sds_tl(
            &[0x0a],
            &[
                (0, 2),
                (0, 2),
                (0, 25),
                (0, 24),
                (0, 3),
                (127, 7),
                (0, 4),
                (0, 1),
            ],
        );
        let SdsPayload::Location(l) = tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert_eq!(l.speed_kmh, None);
        // Time of position (type 2): not an elapsed time.
        let tl = sds_tl(
            &[0x0a],
            &[
                (1, 2),
                (3, 4),
                (2, 2),
                (0, 22),
                (1, 4),
                (0, 49),
                (0, 3),
                (0, 10),
            ],
        );
        let SdsPayload::Location(l) = tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert_eq!(l.time_elapsed, None);
        // Another long PDU (immediate location report request): not a position.
        let tl = sds_tl(&[0x0a], &[(1, 2), (1, 4), (0, 1), (3, 2)]);
        assert_eq!(
            tl.summary(),
            "LIP immediate location report request  report type short"
        );
        // A reserved LIP PDU type stays uninterpreted.
        let tl = sds_tl(&[0x0a], &[(2, 2), (0, 26)]);
        assert_eq!(tl.payload, SdsPayload::Binary);
    }

    /// D-LOCATION UPDATE ACCEPT (roaming) with only element 5, whose content is `payload`.
    fn accept_with_element_5(payload: &[(u64, usize)]) -> String {
        let mut content = Vec::new();
        for &(v, n) in payload {
            push(&mut content, v, n);
        }
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 5, 4);
        push(&mut b, 0, 3);
        push(&mut b, 1, 1);
        push(&mut b, 0, 5);
        push(&mut b, 1, 1);
        push(&mut b, 5, 4);
        push(&mut b, content.len() as u64, 11);
        b.extend(&content);
        push(&mut b, 0, 1);
        L3::parse(&b).unwrap().summary()
    }

    #[test]
    fn group_identity_location_accept() {
        // As on the network at 462.475 MHz (58 bits): accepted, one group identity
        // downlink (attach, GSSI) and the closing M-bit.
        let s = accept_with_element_5(&[
            (0, 1),
            (0, 1),
            (1, 1),
            (1, 1),
            (7, 4),
            (6 + 32, 11),
            (1, 6),
            (0, 1),
            (0b01_010, 5),
            (0, 2),
            (2_000_123, 24),
            (0, 1),
        ]);
        assert_eq!(
            s,
            "MM D-LOCATION UPDATE ACCEPT  roaming  groups accepted: GSSI 2000123 attach"
        );
        // Rejected, two repetitions (attach with extension, detach) and another element.
        let s = accept_with_element_5(&[
            (1, 1),
            (0, 1),
            (1, 1),
            (1, 1),
            (7, 4),
            (6 + 56 + 29, 11),
            (2, 6),
            (0, 1),
            (0, 5),
            (1, 2),
            (2_000_124, 24),
            (222_101, 24),
            (1, 1),
            (0, 2),
            (0, 2),
            (2_000_125, 24),
            (1, 1),
            (15, 4),
            (3, 11),
            (0b101, 3),
            (0, 1),
        ]);
        assert_eq!(
            s,
            "MM D-LOCATION UPDATE ACCEPT  roaming  groups rejected: GSSI 2000124 est 222101 \
             attach, GSSI 2000125 detach + proprietary (type 15 rep 1 3 bits)"
        );
        // Accepted without the O-bit: no groups.
        let s = accept_with_element_5(&[(0, 1), (0, 1), (0, 1)]);
        assert_eq!(s, "MM D-LOCATION UPDATE ACCEPT  roaming  groups accepted");
        // Too short to read: the element stays as identifier and length.
        let s = accept_with_element_5(&[(0, 1), (0, 1)]);
        assert_eq!(
            s,
            "MM D-LOCATION UPDATE ACCEPT  roaming  group identity location accept (type 5 rep 1 \
             2 bits)"
        );
    }

    #[test]
    fn mobility_management_pdus() {
        // D-LOCATION UPDATE ACCEPT periodic, with SSI and subscriber class.
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 5, 4);
        push(&mut b, 2, 3);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 123_456, 24);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 4, 16);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        let L3::Mm(Mm::LocationUpdateAccept(a)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!(
            (a.update_type, a.ssi, a.subscriber_class),
            (2, Some(123_456), Some(4))
        );
        assert_eq!(
            L3::Mm(Mm::LocationUpdateAccept(a)).summary(),
            "MM D-LOCATION UPDATE ACCEPT  periodic  SSI 123456  class 0x0004"
        );

        // With energy saving information (14 bits), SCCH information (6 bits), a type 3
        // element and a type 4 element (new registered area, two repetitions).
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 5, 4);
        push(&mut b, 3, 3);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 0b101_00011_000111, 14);
        push(&mut b, 1, 1);
        push(&mut b, 0b1001_01, 6);
        push(&mut b, 1, 1);
        push(&mut b, 2, 4);
        push(&mut b, 6 + 2 * 18, 11);
        push(&mut b, 2, 6);
        push(&mut b, 0, 36);
        push(&mut b, 1, 1);
        push(&mut b, 1, 4);
        push(&mut b, 3, 11);
        push(&mut b, 0b101, 3);
        push(&mut b, 0, 1);
        let L3::Mm(Mm::LocationUpdateAccept(a)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!(
            (a.energy_saving_mode, a.scch_info),
            (Some(5), Some(0b1001_01))
        );
        assert_eq!(
            a.elements,
            vec![
                Type3Element {
                    identifier: 2,
                    repeat: 2,
                    payload: vec![0; 36],
                },
                Type3Element {
                    identifier: 1,
                    repeat: 1,
                    payload: vec![1, 0, 1],
                },
            ]
        );

        // D-LOCATION UPDATE REJECT with cause and encryption.
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 7, 4);
        push(&mut b, 1, 3);
        push(&mut b, 12, 5);
        push(&mut b, 1, 1);
        assert_eq!(
            L3::parse(&b).unwrap().summary(),
            "MM D-LOCATION UPDATE REJECT  temporary registration  cause 12  encryption yes"
        );

        // D-ATTACH/DETACH GROUP IDENTITY with a GSSI.
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 10, 4);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        // O-bit, M-bit, group identity downlink (type 4) with two repetitions: an
        // attachment (lifetime 1, class of usage 4) of GSSI 12345 and a detachment of a
        // VGSSI.
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 7, 4);
        push(&mut b, 6 + 32 + 29, 11);
        push(&mut b, 2, 6);
        push(&mut b, 0, 1);
        push(&mut b, 0b01_100, 5);
        push(&mut b, 0, 2);
        push(&mut b, 12_345, 24);
        push(&mut b, 1, 1);
        push(&mut b, 0b11, 2);
        push(&mut b, 2, 2);
        push(&mut b, 777, 24);
        push(&mut b, 0, 1);
        let L3::Mm(Mm::AttachDetach(a)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert!(!a.detach && a.report);
        assert_eq!(
            a.groups,
            vec![
                GroupIdentity {
                    attach: true,
                    gssi: 12_345,
                    extension: None,
                    vgssi: false,
                },
                GroupIdentity {
                    attach: false,
                    gssi: 777,
                    extension: None,
                    vgssi: true,
                }
            ]
        );
        assert_eq!(
            L3::Mm(Mm::AttachDetach(a)).summary(),
            "MM D-ATTACH/DETACH GROUP IDENTITY  attach  report  GSSI 12345 attach  \
             VGSSI 777 detach  group identity downlink (type 7 rep 2 61 bits)"
        );

        // The acknowledgement: the bits of the tetra-bluestation test (accepted, a group
        // identity downlink with one attachment).
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        for c in "10110011011100000100110000001011100000000110101000110011100000".chars() {
            b.push(u8::from(c == '1'));
        }
        let L3::Mm(Mm::AttachDetachAck(a)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert!(a.accept);
        assert_eq!(
            (
                a.elements.len(),
                a.elements[0].identifier,
                a.elements[0].repeat
            ),
            (1, 7, 1)
        );
        assert_eq!(
            L3::Mm(Mm::AttachDetachAck(a)).summary(),
            "MM D-ATTACH/DETACH GROUP IDENTITY ACK  accepted  \
             group identity downlink (type 7 rep 1 32 bits)"
        );
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 11, 4);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        assert_eq!(
            L3::parse(&b).unwrap().summary(),
            "MM D-ATTACH/DETACH GROUP IDENTITY ACK  rejected"
        );

        // D-MM STATUS.
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, 12, 4);
        push(&mut b, 42, 6);
        assert_eq!(
            L3::parse(&b).unwrap().summary(),
            "MM D-MM STATUS  status 42"
        );

        // D-FACILITY with a type 3 element: O-bit, M-bit, facility, final M-bit.
        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, 16, 5);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 3, 4);
        push(&mut b, 8, 11);
        push(&mut b, 0x5a, 8);
        push(&mut b, 0, 1);
        let L3::Cmce(Cmce::Facility(f)) = L3::parse(&b).unwrap() else {
            panic!()
        };
        assert_eq!(f.elements.len(), 1);
        assert_eq!(
            (f.elements[0].identifier, f.elements[0].payload.len()),
            (3, 8)
        );
        assert_eq!(
            Cmce::Facility(f).summary(),
            "D-FACILITY  facility facility (type 3 rep 1 8 bits)"
        );
    }

    /// CMCE header: discriminator 2 and the PDU type.
    fn cmce_head(t: u64) -> Vec<u8> {
        let mut b = Vec::new();
        push(&mut b, 2, 3);
        push(&mut b, t, 5);
        b
    }

    /// A type 3 element (M-bit, identifier, length, content).
    fn element(b: &mut Vec<u8>, id: u64, value: u64, n: usize) {
        push(b, 1, 1);
        push(b, id, 4);
        push(b, n as u64, 11);
        push(b, value, n);
    }

    fn cmce_of(b: &[u8]) -> Cmce {
        match L3::parse(b) {
            Some(L3::Cmce(c)) => c,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn other_call_control_pdus() {
        // D-ALERT: call 77, set-up timeout 5 s, duplex, queued; group voice, notification 6,
        // a facility element.
        let mut b = cmce_head(0);
        push(&mut b, 77, 14);
        push(&mut b, 3, 3);
        push(&mut b, 0b0_0_1, 3);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 0b000_0_01_00, 8);
        push(&mut b, 1, 1);
        push(&mut b, 6, 6);
        element(&mut b, 3, 0x5a, 8);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(c.call(), Some(77));
        assert_eq!(
            c.summary(),
            "D-ALERT  call 77  group voice, clear  set-up timeout 5 s  queued  notification 6  \
             facility (type 3 rep 1 8 bits)"
        );
        let Cmce::Alert(a) = c else { panic!() };
        assert_eq!((a.setup_timeout, a.duplex, a.queued), (3, false, true));
        assert_eq!(a.elements[0].payload, hex_bits("5a", 8));
        // Without the O-bit nothing else is read, whatever follows.
        let mut n = b[..8 + 14 + 6].to_vec();
        n.push(0);
        n.extend([1; 20]);
        let Cmce::Alert(a) = cmce_of(&n) else {
            panic!()
        };
        assert_eq!(
            (a.service, a.notification, a.elements.len()),
            (None, None, 0)
        );
        // Truncated inside the type 1 fields.
        assert_eq!(
            L3::parse(&b[..20]),
            Some(L3::Malformed { pdisc: PDISC_CMCE })
        );
        // Truncated inside a type 2 field.
        assert_eq!(
            L3::parse(&b[..35]),
            Some(L3::Malformed { pdisc: PDISC_CMCE })
        );

        // D-CALL PROCEEDING: call 78, 60 s, hook, simplex; call queued.
        let mut b = cmce_head(1);
        push(&mut b, 78, 14);
        push(&mut b, 7, 3);
        push(&mut b, 0b1_0, 2);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 1, 3);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(
            c.summary(),
            "D-CALL PROCEEDING  call 78  call queued  set-up timeout 60 s"
        );
        let Cmce::CallProceeding(p) = c else { panic!() };
        assert!(p.hook && !p.duplex);
        assert_eq!((p.call_status, p.service), (Some(1), None));

        // D-CONNECT ACK: call 79, 2 min, granted, without the O-bit.
        let mut b = cmce_head(3);
        push(&mut b, 79, 14);
        push(&mut b, 4, 4);
        push(&mut b, 0, 2);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(
            c.summary(),
            "D-CONNECT ACK  call 79  transmission granted  timeout 2 min"
        );
        let Cmce::ConnectAck(a) = c else { panic!() };
        assert!(a.permission);
        assert_eq!(a.timeout, 4);
        // After an O-bit at 0 a well-formed element is not read.
        let mut n = b.clone();
        element(&mut n, 3, 0x5a, 8);
        push(&mut n, 0, 1);
        let Cmce::ConnectAck(a) = cmce_of(&n) else {
            panic!()
        };
        assert!(a.elements.is_empty());

        // D-DISCONNECT: call 80, cause 13, notification 2.
        let mut b = cmce_head(4);
        push(&mut b, 80, 14);
        push(&mut b, 13, 5);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 2, 6);
        element(&mut b, 15, 0x7, 4);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(c.call(), Some(80));
        assert_eq!(
            c.summary(),
            "D-DISCONNECT  call 80  cause 13 (timer expired)  notification 2  \
             proprietary (type 15 rep 1 4 bits)"
        );
        assert_eq!(disconnect_cause(23), "disconnected by a non-owner");
        assert_eq!(disconnect_cause(15), "acknowledged service not completed");
        assert_eq!(disconnect_cause(24), "reserved cause");

        // D-INFO: call 81, timer reset; new call 82, 60 s, owner, modify (duplex, group voice),
        // call continue, 5 poll responses.
        let mut b = cmce_head(5);
        push(&mut b, 81, 14);
        push(&mut b, 0b1_0, 2);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 82, 14);
        push(&mut b, 1, 1);
        push(&mut b, 3, 4);
        push(&mut b, 0, 1);
        push(&mut b, 0b1_1, 2);
        push(&mut b, 1, 1);
        push(&mut b, 0x104, 9);
        push(&mut b, 1, 1);
        push(&mut b, 3, 3);
        push(&mut b, 0b0_0_0, 3);
        push(&mut b, 1, 1);
        push(&mut b, 5, 6);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(c.call(), Some(81));
        assert_eq!(
            c.summary(),
            "D-INFO  call 81  new call 82  call continue  timeout 60 s  owner  \
             modify duplex group voice, clear  timer reset  poll responses 5"
        );
        let Cmce::Info(i) = c else { panic!() };
        assert_eq!(
            (i.new_call, i.setup_timeout, i.temporary, i.poll_percentage),
            (Some(82), None, None, None)
        );
        assert!(!i.poll_request);

        // D-TX CEASED: call 83, requests not allowed.
        let mut b = cmce_head(9);
        push(&mut b, 83, 14);
        push(&mut b, 0b1_0, 2);
        let c = cmce_of(&b);
        assert_eq!(c.call(), Some(83));
        assert_eq!(c.summary(), "D-TX CEASED  call 83  no requests");
        assert!(matches!(
            c,
            Cmce::TxCeased(TxNotice {
                permission: true,
                ..
            })
        ));
        // D-TX WAIT: notification 4 and a DM-MS address.
        let mut b = cmce_head(12);
        push(&mut b, 83, 14);
        push(&mut b, 0b0_1, 2);
        push(&mut b, 1, 1);
        push(&mut b, 4, 6);
        element(&mut b, 6, 0x12_3456, 24);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(
            c.summary(),
            "D-TX WAIT  call 83  notification 4  DM-MS address (type 6 rep 1 24 bits)"
        );
        assert!(matches!(c, Cmce::TxWait(ref n) if n.elements.len() == 1));
        // D-TX CONTINUE: continue, not continue.
        let mut b = cmce_head(10);
        push(&mut b, 83, 14);
        push(&mut b, 0b1_0_0, 3);
        assert_eq!(cmce_of(&b).summary(), "D-TX CONTINUE  call 83  continue");
        let mut b = cmce_head(10);
        push(&mut b, 83, 14);
        push(&mut b, 0b0_1_0, 3);
        let c = cmce_of(&b);
        assert_eq!(
            c.summary(),
            "D-TX CONTINUE  call 83  not continue  no requests"
        );
        assert!(matches!(
            c,
            Cmce::TxContinue(TxContinue { resume: false, .. })
        ));

        // D-TX INTERRUPT: granted to others, the word to SSI 2005, encrypted.
        let mut b = cmce_head(13);
        push(&mut b, 83, 14);
        push(&mut b, 0b11_0_1_0, 5);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 1, 2);
        push(&mut b, 2005, 24);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(
            c.summary(),
            "D-TX INTERRUPT  call 83  transmission granted to others  speaker SSI 2005  encrypted"
        );
        let Cmce::TxInterrupt(t) = c else { panic!() };
        assert_eq!((t.grant, t.transmitting), (3, Some(Party::Ssi(2005))));
        // Transmitting party type 0: no address, the element after it is still read.
        let mut b = cmce_head(13);
        push(&mut b, 83, 14);
        push(&mut b, 0, 5);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 0, 2);
        element(&mut b, 2, 0x31, 8);
        push(&mut b, 0, 1);
        let Cmce::TxInterrupt(t) = cmce_of(&b) else {
            panic!()
        };
        assert_eq!((t.transmitting, t.elements.len()), (None, 1));
        assert_eq!(t.elements[0].identifier, 2);

        // D-CALL RESTORE: call 84, not granted; new call 85, a temporary address.
        let mut b = cmce_head(14);
        push(&mut b, 84, 14);
        push(&mut b, 0b01_0_1, 4);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 85, 14);
        push(&mut b, 0b0_0_0_0, 4);
        element(&mut b, 5, 0xab_cdef, 24);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(c.call(), Some(84));
        assert_eq!(
            c.summary(),
            "D-CALL RESTORE  call 84  transmission not granted  new call 85  timer reset  \
             temporary address (type 5 rep 1 24 bits)"
        );
        let Cmce::CallRestore(r) = c else { panic!() };
        assert_eq!((r.new_call, r.timeout, r.modify), (Some(85), None, None));
        // With time-out, call status and modify (simplex, individual voice).
        let mut b = cmce_head(14);
        push(&mut b, 84, 14);
        push(&mut b, 0b00_0_0, 4);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 10, 4);
        push(&mut b, 1, 1);
        push(&mut b, 4, 3);
        push(&mut b, 1, 1);
        push(&mut b, 0x000, 9);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        let c = cmce_of(&b);
        assert_eq!(
            c.summary(),
            "D-CALL RESTORE  call 84  transmission granted  hang time expired  timeout 10 min  \
             modify simplex individual voice, clear"
        );
        let Cmce::CallRestore(r) = c else { panic!() };
        assert_eq!(
            (r.timeout, r.call_status, r.modify),
            (Some(10), Some(4), Some(0))
        );

        // A reserved type: only the type.
        let mut b = cmce_head(20);
        push(&mut b, 0x3fff, 14);
        assert_eq!(
            cmce_of(&b),
            Cmce::Other {
                pdu_type: 20,
                call: None
            }
        );
    }

    #[test]
    fn calling_party_type_0_has_no_address() {
        // D-SETUP with calling party type 0, then a facility element: no SNA bits.
        let mut b = cmce_head(7);
        push(&mut b, 300, 14);
        push(&mut b, 0b0011_0_1, 6);
        push(&mut b, 0b000_0_01_00, 8);
        push(&mut b, 0, 2);
        push(&mut b, 1, 1);
        push(&mut b, 5, 4);
        push(&mut b, 0b1_0_0_1, 4);
        push(&mut b, 0, 2);
        element(&mut b, 3, 0x5a, 8);
        push(&mut b, 0, 1);
        let Cmce::Setup(s) = cmce_of(&b) else {
            panic!()
        };
        assert_eq!((s.calling, s.facility.len()), (None, 1));
        assert_eq!(s.facility[0].payload, hex_bits("5a", 8));

        // D-TX GRANTED with transmitting party type 0.
        let mut b = cmce_head(11);
        push(&mut b, 300, 14);
        push(&mut b, 0, 5);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 0, 2);
        let c = cmce_of(&b);
        assert_eq!(c.summary(), "D-TX GRANTED  call 300  transmission granted");
        assert!(matches!(
            c,
            Cmce::TxGranted(TxGranted {
                transmitting: None,
                ..
            })
        ));

        // D-SDS-DATA with calling party type 0: the data type follows at once.
        let mut b = cmce_head(15);
        push(&mut b, 0, 2);
        push(&mut b, 0, 2);
        push(&mut b, 0xbeef, 16);
        let Cmce::SdsData(d) = cmce_of(&b) else {
            panic!()
        };
        assert_eq!((d.calling, d.user_data_16()), (None, Some(0xbeef)));
        assert_eq!(
            Cmce::SdsData(d).summary(),
            "D-SDS-DATA  from no address  type 1  user data 0xBEEF"
        );
        // Type 3 is reserved: unreadable.
        let mut b = cmce_head(15);
        push(&mut b, 3, 2);
        push(&mut b, 0, 40);
        assert_eq!(L3::parse(&b), Some(L3::Malformed { pdisc: PDISC_CMCE }));
    }
}
