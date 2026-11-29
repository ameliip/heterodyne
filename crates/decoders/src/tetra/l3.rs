//! TETRA downlink layer 3, from the TL-SDU: MLE protocol discriminator (18.5.21) and MLE
//! PDUs (D-NWRK-BROADCAST with the neighbour cells, 18.4.1.4), MM (type only) and CMCE
//! (14.7.1: D-SETUP, D-CONNECT, D-TX GRANTED, D-RELEASE, D-SDS-DATA, D-STATUS; of the others
//! the type and the call identifier).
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

use super::reader::Reader;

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

const MLE_NAMES: [&str; 8] = [
    "D-NEW CELL",
    "D-PREPARE FAIL",
    "D-NWRK-BROADCAST",
    "D-NWRK-BROADCAST EXT",
    "D-RESTORE ACK",
    "D-RESTORE FAIL",
    "D-CHANNEL RESPONSE",
    "MLE reserved 7",
];

/// CMCE types that start with the call identifier (14 bits).
fn has_call_id(pdu_type: u8) -> bool {
    !matches!(pdu_type, 8 | 15 | 16) && pdu_type <= 16
}

/// Address of a party (caller, transmitter): identity type and address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Party {
    /// Short number address (8 bit).
    Sna(u8),
    Ssi(u32),
    /// SSI with the extension (MCC and MNC, 24 bits).
    Tsi(u32, u32),
}

impl Party {
    fn read(r: &mut Reader) -> Option<Party> {
        match r.take(2)? {
            0 => Some(Party::Sna(r.take(8)? as u8)),
            1 => Some(Party::Ssi(r.take(24)?)),
            2 => Some(Party::Tsi(r.take(24)?, r.take(24)?)),
            _ => None,
        }
    }

    pub fn ssi(&self) -> Option<u32> {
        match *self {
            Party::Sna(_) => None,
            Party::Ssi(s) | Party::Tsi(s, _) => Some(s),
        }
    }
}

/// Calling party of a downlink PDU (14.8.9, note 1 of 14.7.1.11): type 1 SSI, type 2 SSI and
/// extension; type 0 carries no address (there is no SNA field, unlike the called party), 3 is
/// reserved. As tetra-bluestation; osmo-tetra-sq5bpf reads 8 SNA bits for type 0.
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
fn type3_list(r: &mut Reader, type4: &[u8]) -> Vec<Type3Element> {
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
            Mm::Other { pdu_type, .. } => *pdu_type,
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
                    parts.push(element.summary());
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

    fn parse(pdu_type: u8, r: &mut Reader) -> Mm {
        match pdu_type {
            5 => accept(r)
                .map(Mm::LocationUpdateAccept)
                .unwrap_or(Mm::Other {
                    pdu_type,
                    elements: Vec::new(),
                }),
            6 => Mm::LocationUpdateCommand,
            7 => reject(r)
                .map(Mm::LocationUpdateReject)
                .unwrap_or(Mm::Other {
                    pdu_type,
                    elements: Vec::new(),
                }),
            9 => Mm::LocationUpdateProceeding,
            10 => attach(r).map(Mm::AttachDetach).unwrap_or(Mm::Other {
                pdu_type,
                elements: Vec::new(),
            }),
            11 => ack(r).map(Mm::AttachDetachAck).unwrap_or(Mm::Other {
                pdu_type,
                elements: Vec::new(),
            }),
            12 => r.take(6).map_or(
                Mm::Other {
                    pdu_type,
                    elements: Vec::new(),
                },
                |status| Mm::Status(status as u8),
            ),
            _ => Mm::Other {
                pdu_type,
                elements: Vec::new(),
            },
        }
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

/// Disconnect cause (14.8.18).
pub fn disconnect_cause(c: u8) -> &'static str {
    const NAMES: [&str; 15] = [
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
    ];
    NAMES.get(usize::from(c)).copied().unwrap_or("other cause")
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
    /// The party that sent the message (from the CMCE).
    pub calling: Party,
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

/// Position of an SDS LIP (Location Information Protocol).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocationReport {
    pub latitude: f64,
    pub longitude: f64,
    /// Altitude field (12 bits: type and coded value), not converted to metres.
    pub altitude: Option<u16>,
    /// Speed in km/h, when the speed type expresses it.
    pub speed_kmh: Option<f64>,
    /// Direction in degrees (22.5° per step), in the short reports.
    pub direction: Option<f64>,
    pub time_elapsed: Option<u16>,
    pub position_error: Option<u8>,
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
    Location(LocationReport),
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

impl fmt::Display for LocationReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ns = if self.latitude < 0.0 { 'S' } else { 'N' };
        let ew = if self.longitude < 0.0 { 'W' } else { 'E' };
        write!(
            f,
            "position {:.4} {ns}  {:.4} {ew}",
            self.latitude.abs(),
            self.longitude.abs()
        )?;
        if let Some(altitude) = self.altitude {
            // Altitude type and 11-bit coded value, as on the channel.
            write!(f, "  altitude code {altitude}")?;
        }
        if let Some(speed) = self.speed_kmh {
            write!(f, "  {speed:.0} km/h")?;
        }
        if let Some(direction) = self.direction {
            write!(f, "  direction {direction:.0}°")?;
        }
        Ok(())
    }
}

/// SDS content by protocol identifier (29.5.1): text messaging (simple 0x02 and 0x09,
/// with SDS-TL 0x82 and 0x89) and LIP (0x0A). The simple location system (0x03, 0x83) is not
/// LIP and stays uninterpreted.
fn payload(r: &mut Reader, protocol_id: u8) -> SdsPayload {
    match protocol_id {
        0x02 | 0x09 | 0x82 | 0x89 => text(r, protocol_id & 0x80 != 0).unwrap_or(SdsPayload::Binary),
        0x0a => location(r).unwrap_or(SdsPayload::Binary),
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
    bits.chunks_exact(8)
        .map(|c| c.iter().fold(0u8, |a, &b| a << 1 | (b & 1)))
        .take_while(|&b| b != 0)
        .map(char::from)
        .collect()
}

/// "Plain" position or LIP (EN 300 392-2, 29.6): short or long report.
fn location(r: &mut Reader) -> Option<SdsPayload> {
    match r.take(2)? {
        0 => short_location(r),
        1 => long_location(r),
        _ => None,
    }
}

/// Short LIP: elapsed time, longitude, latitude, error, speed, direction.
fn short_location(r: &mut Reader) -> Option<SdsPayload> {
    let time_elapsed = r.take(2)? as u16;
    let longitude = coordinate(r.take(25)?, 25);
    let latitude = coordinate(r.take(24)?, 24);
    let position_error = r.take(3)? as u8;
    let speed = speed(r.take(7)?);
    // 127: speed unknown.
    let direction = r.take(4)? as f64 * 22.5;
    r.flag()?;
    Some(SdsPayload::Location(LocationReport {
        latitude,
        longitude,
        altitude: None,
        speed_kmh: speed,
        direction: Some(direction),
        time_elapsed: Some(time_elapsed),
        position_error: Some(position_error),
    }))
}

/// Long LIP (TS 100 392-18-1, 6.2.2): PDU type extension 3 (long location report), time,
/// location shape, velocity.
fn long_location(r: &mut Reader) -> Option<SdsPayload> {
    if r.take(4)? != 3 {
        return None;
    }
    let time_elapsed = match r.take(2)? {
        0 => None,
        1 => Some(r.take(2)? as u16),
        // Time of position (day, hour, minute, second): not an elapsed time.
        2 => {
            r.skip(22)?;
            None
        }
        _ => return None,
    };
    let shape = r.take(4)?;
    // Bits after latitude and longitude, by shape (uncertainties, axes, angles, altitude).
    let (altitude_at, position_error_at, extra) = match shape {
        1 => (None, None, 0),
        2 => (None, None, 6),
        3 => (None, None, 6 + 6 + 8 + 3),
        4 => (Some(0), None, 12),
        5 => (Some(6), None, 6 + 12),
        6 => (Some(6 + 6 + 8), None, 6 + 6 + 8 + 12 + 3),
        7 => (Some(6), None, 6 + 12 + 3),
        9 => (None, None, 16 + 16 + 8 + 8 + 3),
        10 => (None, Some(0), 3),
        _ => return None,
    };
    let longitude = coordinate(r.take(25)?, 25);
    let latitude = coordinate(r.take(24)?, 24);
    let mut extra_bits = Reader::new(r.rest().get(..extra)?);
    r.skip(extra)?;
    let altitude = altitude_at.and_then(|at| {
        extra_bits.skip(at)?;
        extra_bits.take(12).map(|v| v as u16)
    });
    let position_error = position_error_at.and_then(|_| extra_bits.take(3).map(|v| v as u8));
    let speed = velocity(r)?;
    Some(SdsPayload::Location(LocationReport {
        latitude,
        longitude,
        altitude,
        speed_kmh: speed,
        direction: None,
        time_elapsed,
        position_error,
    }))
}

/// LIP velocity: 3-bit type and data; the horizontal speed is always the first 7 bits.
fn velocity(r: &mut Reader) -> Option<Option<f64>> {
    let bits = match r.take(3)? {
        0 => return Some(None),
        1 => 7,
        2 => 10,
        3 | 5 => 15,
        4 | 6 => 21,
        _ => 32,
    };
    let value = r.take(bits)?;
    Some(speed(value >> (bits - 7)))
}

/// TETRA speed value: linear km/h below 29, then a logarithmic scale; 127 is unknown.
fn speed(value: u32) -> Option<f64> {
    match value {
        0..=28 => Some(f64::from(value)),
        127 => None,
        _ => Some(16.0 * 1.038f64.powi(value as i32 - 13)),
    }
}

/// LIP coordinate: integer with the sign bit on top, 180° over half a turn.
fn coordinate(value: u32, bits: u32) -> f64 {
    let sign = 1u32 << (bits - 1);
    let full = 1i64 << bits;
    let v = if value & sign != 0 {
        i64::from(value) - full
    } else {
        i64::from(value)
    };
    v as f64 * 180.0 / 16_777_216.0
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
    fn parse(r: &mut Reader) -> Option<Cmce> {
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
                        calling = Some(Party::read(r)?);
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
                        transmitting = Some(Party::read(r)?);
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
                let calling = Party::read(r)?;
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
            t => Cmce::Other {
                pdu_type: t,
                call: if has_call_id(t) {
                    Some(r.take(14)? as u16)
                } else {
                    None
                },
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
                format!(
                    "{name}  from {}{to}  type {}  {detail}",
                    d.calling,
                    d.data_type + 1
                )
            }
            Cmce::Status(s) => {
                let to = s.destination.map_or(String::new(), |p| format!("  to {p}"));
                let elements: Vec<String> = s
                    .elements
                    .iter()
                    .map(|e| {
                        format!(
                            "  {}",
                            e.summary_named(CMCE_TYPE3_NAMES[usize::from(e.identifier & 15)])
                        )
                    })
                    .collect();
                let from = s
                    .calling
                    .map_or_else(|| "no address".to_string(), |p| p.to_string());
                format!("{name}  from {from}{to}  {}{}", s.status, elements.concat())
            }
            Cmce::Other { call, .. } => match call {
                Some(c) => format!("{name}  call {c}"),
                None => name.to_string(),
            },
            Cmce::Facility(f) => format!("{name}  {}", f.summary()),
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
    fn read(r: &mut Reader) -> Option<NwrkBroadcast> {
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

/// MLE PDU.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Mle {
    NwrkBroadcast(NwrkBroadcast),
    Other(u8),
}

/// The content of a TL-SDU.
#[derive(Debug, Clone, PartialEq)]
pub enum L3 {
    Mm(Mm),
    Cmce(Cmce),
    Sndcp {
        pdu_type: u8,
    },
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
            PDISC_SNDCP => r.take(4).map(|t| L3::Sndcp { pdu_type: t as u8 }),
            PDISC_MLE => r.take(3).and_then(|t| match t {
                2 => NwrkBroadcast::read(&mut r).map(|b| L3::Mle(Mle::NwrkBroadcast(b))),
                t => Some(L3::Mle(Mle::Other(t as u8))),
            }),
            p => Some(L3::Other { pdisc: p }),
        };
        Some(parsed.unwrap_or(L3::Malformed { pdisc }))
    }

    /// Short name, for the counts.
    pub fn name(&self) -> &'static str {
        match self {
            L3::Mm(m) => MM_NAMES[usize::from(m.pdu_type() & 15)],
            L3::Cmce(c) => c.name(),
            L3::Sndcp { .. } => "SNDCP",
            L3::Mle(Mle::NwrkBroadcast(_)) => "D-NWRK-BROADCAST",
            L3::Mle(Mle::Other(t)) => MLE_NAMES[usize::from(*t & 7)],
            L3::Other { pdisc } => pdisc_name(*pdisc),
            L3::Malformed { .. } => "unreadable",
        }
    }

    pub fn summary(&self) -> String {
        match self {
            L3::Mm(m) => format!("MM {}", m.detail()),
            L3::Cmce(c) => format!("CMCE {}", c.summary()),
            L3::Sndcp { pdu_type } => format!("SNDCP type {pdu_type}"),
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
            L3::Mle(Mle::Other(_)) => format!("MLE {}", self.name()),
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
        assert_eq!(d.calling, Party::Ssi(123_456));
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
        let SdsPayload::Location(l) = tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert!((l.latitude - 45.0).abs() < 1e-6, "{}", l.latitude);
        assert!((l.longitude - 90.0).abs() < 1e-6, "{}", l.longitude);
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
            "MM D-LOCATION UPDATE ACCEPT"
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

        // Simple location system (0x83): not LIP.
        let tl = sds_tl(&[0x83, 0x00, 0x01, 0x00, 0x24], &[(0, 80)]);
        assert_eq!(tl.payload, SdsPayload::Binary);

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
        let SdsPayload::Location(l) = tl.payload else {
            panic!("{:?}", tl.payload)
        };
        assert!((l.latitude - 45.0).abs() < 1e-6 && (l.longitude - 90.0).abs() < 1e-6);
        assert_eq!(
            (l.altitude, l.speed_kmh, l.time_elapsed),
            (Some(0x9c4), Some(28.0), Some(2))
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
        let tl = sds_tl(&[0x0a], &[(1, 2), (1, 4), (0, 26)]);
        assert_eq!(tl.payload, SdsPayload::Binary);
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
}
