//! TETRA in the app: how a decoded call becomes an event of the panel and of the log.
//! Only presentation logic, no graphics and no engine: it is tested with calls built by
//! hand (here and in `tetra_run.rs`).
//!
//! One event per call, when it closes (D-RELEASE) or, still open, when the decoder closes.

use heterodyne_decoders::tetra::Call;
use heterodyne_decoders::tetra::l3::{
    Mle, Mm, Party, SdsData, SdsPayload, Sndcp, Status, disconnect_cause,
};
use heterodyne_decoders::tetra::pdu::CellCapabilities;

use crate::events::Event;

/// A party as the panel writes it: bare number for an SSI, `SSI/extension` for a TSI.
fn party_text(party: Party) -> String {
    match party {
        Party::Sna(n) => format!("SNA {n}"),
        Party::Ssi(s) => s.to_string(),
        Party::Tsi(s, e) => format!("{s}/{e}"),
    }
}

fn party_opt(party: Option<Party>) -> String {
    party.map_or_else(|| "-".to_string(), party_text)
}

/// The identity line of a call id and its parties: number, called party and caller, with
/// `-` when unknown.
fn identity_parts(id: u16, called: Option<Party>, calling: Option<Party>) -> String {
    format!(
        "call {id}  to {}  from {}",
        party_opt(called),
        party_opt(calling)
    )
}

/// The identity of a call: its number, the called party and the caller, with `-` when
/// unknown. This is the detail of the event.
pub fn identity(call: &Call) -> String {
    identity_parts(call.id, call.called, call.calling)
}

/// Timeslot list of a bitmap (one bit per timeslot, TN 1 to 4, most significant first).
fn slot_list(bits: u8) -> String {
    (0..4)
        .filter(|i| bits >> (3 - i) & 1 == 1)
        .map(|i| (i + 1).to_string())
        .collect::<Vec<_>>()
        .join("+")
}

/// The rest of the call, as the text of the event: service, talkers, traffic and how it
/// ended. It mirrors the `Display` of the `cli` without the leading identity.
pub fn describe(call: &Call) -> String {
    let mut parts: Vec<String> = Vec::new();
    if let Some(service) = call.service {
        parts.push(service.to_string());
    }
    if let Some(priority) = call.priority {
        parts.push(format!("priority {priority}"));
    }
    if call.encrypted == Some(true) && call.service.is_none_or(|s| !s.encrypted()) {
        parts.push("encrypted".to_string());
    }
    if !call.talkers.is_empty() {
        let talkers: Vec<String> = call.talkers.iter().copied().map(party_text).collect();
        parts.push(format!("talker {}", talkers.join(", ")));
    }
    if let (Some(timeslots), Some(carrier)) = (call.timeslots, call.carrier) {
        parts.push(format!("TN {} carrier {carrier}", slot_list(timeslots)));
    }
    if call.transmissions > 0 {
        parts.push(format!(
            "traffic TN {} usage {}  {} transmissions {:.2} s  slots {}  TCH {} full {} halves  STCH {}",
            slot_list(call.traffic_timeslots),
            call.marker.unwrap_or(0),
            call.transmissions,
            call.traffic_s,
            call.traffic_slots,
            call.tch_full,
            call.tch_halves,
            call.stolen
        ));
    }
    if call.ceased + call.waits + call.interrupts > 0 {
        parts.push(format!(
            "turns ceased {} wait {} interrupt {}",
            call.ceased, call.waits, call.interrupts
        ));
    }
    parts.push(format!(
        "{:.1} s  PDU {}",
        call.last_s - call.first_s,
        call.pdus
    ));
    if !call.setup {
        parts.push("no D-SETUP".to_string());
    }
    parts.push(match (call.cause, call.disconnect) {
        (Some(cause), _) => format!("closed: {}", disconnect_cause(cause)),
        (None, Some(cause)) => format!("disconnecting: {}", disconnect_cause(cause)),
        (None, None) => "still open".to_string(),
    });
    parts.join("  ")
}

/// Event for a call heard on the channel at `freq_hz`, closed at `unix_s`.
pub fn event(call: &Call, freq_hz: f64, unix_s: u64) -> Event {
    Event {
        unix_s,
        freq_hz,
        protocol: "TETRA",
        detail: identity(call),
        text: describe(call),
        content: String::new(),
        notes: String::new(),
    }
}

/// Event for a Mobility Management message: location update, group attach/detach, status.
pub fn mm_event(mm: &Mm, freq_hz: f64, unix_s: u64) -> Event {
    Event {
        unix_s,
        freq_hz,
        protocol: "TETRA MM",
        detail: format!("MM {}", mm.detail()),
        text: String::new(),
        content: String::new(),
        notes: String::new(),
    }
}

/// The activity text of a security PDU: type and clear fields, then the terminal it is
/// addressed to (the MAC address).
pub fn security_text(mm: &Mm, ssi: Option<u32>) -> String {
    match ssi {
        Some(ssi) => format!("{}  SSI {ssi}", mm.detail()),
        None => mm.detail(),
    }
}

/// True for the security PDUs that go to the event panel: the outcome of an authentication
/// and the disabling or enabling of a terminal.
pub fn is_security_event(mm: &Mm) -> bool {
    match mm {
        Mm::Authentication(a) => a.is_outcome(),
        Mm::Disable(_) => true,
        _ => false,
    }
}

/// Event for a security PDU (see [`is_security_event`]): type and clear fields only.
pub fn security_event(mm: &Mm, ssi: Option<u32>, freq_hz: f64, unix_s: u64) -> Event {
    Event {
        unix_s,
        freq_hz,
        protocol: "TETRA AUTH",
        detail: security_text(mm, ssi),
        text: String::new(),
        content: String::new(),
        notes: String::new(),
    }
}

/// Event for a cell change announced by MLE (D-NEW CELL, D-PREPARE FAIL) or a new set of
/// extended neighbour cell data (D-NWRK-BROADCAST EXT).
pub fn cell_event(mle: &Mle, freq_hz: f64, unix_s: u64) -> Event {
    Event {
        unix_s,
        freq_hz,
        protocol: "TETRA CELL",
        detail: mle.detail(),
        text: String::new(),
        content: String::new(),
        notes: String::new(),
    }
}

/// True for the MLE PDUs that go to the event panel as soon as they are heard.
pub fn is_cell_event(mle: &Mle) -> bool {
    matches!(mle, Mle::NewCell(_) | Mle::PrepareFail(_))
}

/// Event for a short data message: sender and destination in the detail, the decoded text,
/// position or status in the content.
pub fn sds_event(sds: &SdsData, freq_hz: f64, unix_s: u64) -> Event {
    let to = sds
        .destination
        .map_or_else(|| "-".to_string(), |p| p.to_string());
    let (content, notes) = match (&sds.tl, sds.user_data_16()) {
        (Some(tl), _) => {
            let notes = match tl.payload {
                SdsPayload::Binary => format!("protocol 0x{:02X}", tl.protocol_id),
                _ => String::new(),
            };
            (tl.summary(), notes)
        }
        (None, Some(value)) => (format!("user data 0x{value:04X}"), String::new()),
        (None, None) => (String::new(), format!("{} bits", sds.data.len())),
    };
    Event {
        unix_s,
        freq_hz,
        protocol: "TETRA SDS",
        detail: format!(
            "SDS  from {}  to {to}",
            sds.calling
                .map_or_else(|| "no address".to_string(), |p| p.to_string())
        ),
        text: String::new(),
        content,
        notes,
    }
}

/// Event for a pre-coded status (D-STATUS): sender and destination in the detail, the status
/// in the content, the type 3 elements in the notes.
pub fn status_event(status: &Status, freq_hz: f64, unix_s: u64) -> Event {
    let party = |p: Option<Party>| p.map_or_else(|| "-".to_string(), |p| p.to_string());
    let notes: Vec<String> = status
        .elements
        .iter()
        .map(|e| format!("element {} ({} bits)", e.identifier, e.payload.len()))
        .collect();
    Event {
        unix_s,
        freq_hz,
        protocol: "TETRA STATUS",
        detail: format!(
            "STATUS  from {}  to {}",
            party(status.calling),
            party(status.destination)
        ),
        text: String::new(),
        content: status.status.to_string(),
        notes: notes.join(", "),
    }
}

/// Event for an SNDCP PDU (packet data): PDU and terminal in the detail, the fields (NSAPI,
/// IP address of a PDP context, IP header of a data packet) in the content.
pub fn sndcp_event(sn: &Sndcp, freq_hz: f64, unix_s: u64) -> Event {
    Event {
        unix_s,
        freq_hz,
        protocol: "TETRA SNDCP",
        detail: format!(
            "{}  to {}",
            sn.pdu.name(),
            sn.destination
                .map_or_else(|| "-".to_string(), |p| p.to_string())
        ),
        text: String::new(),
        content: sn.pdu.detail(),
        notes: String::new(),
    }
}

/// A call followed by the trunk tracker, as shown in the panel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrunkCall {
    pub call: u16,
    pub priority: u8,
    pub carrier: u16,
    pub freq_hz: f64,
    pub timeslots: u8,
    pub marker: u8,
    /// True if the call's service or granted transmission is encrypted.
    pub encrypted: bool,
    /// Unix time of the event that produced the row.
    pub unix_s: u64,
    /// True if this call's voice is the one being played.
    pub selected: bool,
    /// True if the talkgroup is held: the automatic selection prefers it.
    pub hold: bool,
    /// True if the talkgroup is locked out: the automatic selection skips it.
    pub lockout: bool,
}

impl TrunkCall {
    /// The line of the panel: identity, priority and the traffic channel.
    pub fn line(&self) -> String {
        let mark = if self.selected { "▶" } else { " " };
        format!(
            "{mark} call {:>5}  priority {:>2}  carrier {}  {:.4} MHz  TN {}  usage {}{}",
            self.call,
            self.priority,
            self.carrier,
            self.freq_hz / 1e6,
            slot_list(self.timeslots),
            self.marker,
            if self.encrypted { "  encrypted" } else { "" }
        )
    }
}

/// What a cell timeslot carries right now, for the cell/timeslot grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TimeslotKind {
    /// Nothing is assigned to the timeslot.
    #[default]
    Idle,
    /// The timeslot carries a followed call's traffic.
    Traffic,
}

/// One timeslot (TN 1-4) of the followed traffic carrier, for the cell grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TimeslotState {
    /// What the timeslot carries right now.
    pub state: TimeslotKind,
    /// Usage marker of the call in the timeslot, when it carries traffic.
    pub marker: Option<u8>,
    /// The call owning the timeslot, when it carries a followed call's traffic.
    pub owner: Option<u16>,
}

/// The call whose voice plays, with the caller identity decoded so far, for the live caller ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CurrentCall {
    /// Call id (talkgroup or individual) being played.
    pub call: u16,
    /// The group or SSI the call is addressed to, when decoded.
    pub called: Option<Party>,
    /// The caller SSI (D-SETUP originator), when decoded.
    pub calling: Option<Party>,
    /// Call priority (0-15), when the setup states it.
    pub priority: Option<u8>,
    /// True when the call's service or granted transmission is encrypted.
    pub encrypted: Option<bool>,
}

impl CurrentCall {
    /// The identity line, in the same format as [`identity`]: number, called and caller.
    pub fn identity(&self) -> String {
        identity_parts(self.call, self.called, self.calling)
    }
}

/// The trunk tracker state, for the UI: which calls are followed and which one is playing.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TrunkReport {
    pub calls: Vec<TrunkCall>,
    /// The call whose voice plays; `None` when the tracker follows no call.
    pub selected: Option<u16>,
    /// The four timeslots of the followed traffic carrier, for the cell grid.
    pub timeslots: [TimeslotState; 4],
    /// The call being played, with the caller identity decoded so far.
    pub current: Option<CurrentCall>,
}

impl TrunkReport {
    /// The header of the panel.
    pub fn header(&self) -> String {
        match self.calls.len() {
            0 => "TETRA calls   waiting for calls".to_string(),
            n => format!("TETRA calls   {n} followed"),
        }
    }
}

/// How well the TETRA receiver is locked on the channel, for the UI dot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TetraLock {
    /// No signal decoded yet.
    Off,
    /// Bursts are decoded (the modem locked on the timing) but the cell is not identified.
    Receiving,
    /// The BSCH was read: the cell identity is known.
    Locked { mcc: u16, mnc: u16, colour_code: u8 },
}

/// The serving cell fields read from the BSCH beyond the network identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CellDetails {
    /// Extended colour code (MCC, MNC and colour), used for descrambling.
    pub extended_colour_code: u32,
    pub sharing_mode: u8,
    pub reserved_frames: u8,
    /// DTX on the user plane.
    pub u_plane_dtx: bool,
    /// Extended use of frame 18.
    pub frame18_extension: bool,
    /// Neighbour broadcast indication.
    pub neighbour_broadcast: u8,
    /// Cell service level.
    pub cell_service_level: u8,
    /// Late entry.
    pub late_entry: bool,
}

/// One neighbour cell reported by the serving cell's `D-NWRK-BROADCAST`, for the UI table.
#[derive(Debug, Clone, PartialEq)]
pub struct NeighbourCellView {
    /// Cell identifier carried by the broadcast (not a colour code).
    pub id: u8,
    /// Main carrier number.
    pub carrier: u16,
    /// Downlink frequency, when the serving cell's SYSINFO gives band and offset.
    pub freq_hz: Option<f64>,
    /// Colour code of the neighbour, known only once its carrier is monitored.
    pub colour_code: Option<u8>,
    /// Estimated signal level in dBm, measured only on monitored carriers.
    pub signal_dbm: Option<f64>,
    /// Network identity, when the neighbour broadcasts it.
    pub mcc: Option<u16>,
    pub mnc: Option<u16>,
    pub location_area: Option<u16>,
    /// True when the broadcast network is the serving cell's; `None` when not stated.
    pub same_network: Option<bool>,
    /// Load indicator (0-3) carried by the broadcast.
    pub load: u8,
    /// Cell reselection parameters (18.5.17).
    pub reselection: u8,
    /// The neighbour is synchronised with the serving cell.
    pub synchronised: bool,
    /// Carrier extension (band, offset, duplex spacing, reverse), when different.
    pub carrier_extension: Option<u16>,
    pub max_tx_power: Option<u8>,
    pub min_rx_level: Option<u8>,
    pub subscriber_class: Option<u16>,
    pub services: Option<u16>,
    pub timeshare: Option<u8>,
    pub frame_offset: Option<u8>,
}

impl NeighbourCellView {
    /// The service flags of the neighbour, when it broadcasts them.
    pub fn capabilities(&self) -> Option<CellCapabilities> {
        self.services.map(CellCapabilities::from_services)
    }
}

/// Which kinds of activity the stream shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActivityFilter {
    #[default]
    All,
    Voice,
    Sds,
    Mm,
    /// Mobile link entity: announced cell changes, restorations, channel responses.
    Net,
    Data,
}

/// A short data message, as kept in the activity stream.
#[derive(Debug, Clone, PartialEq)]
pub struct SdsEventData {
    pub unix_s: u64,
    pub detail: String,
    pub summary: String,
    pub notes: String,
}

/// A Mobility Management message, as kept in the activity stream.
#[derive(Debug, Clone, PartialEq)]
pub struct MmEventData {
    pub unix_s: u64,
    pub detail: String,
}

/// One row of the unified TETRA activity stream: voice calls, SDS, pre-coded status, MM and
/// packet data (SNDCP).
#[derive(Debug, Clone, PartialEq)]
pub enum ActivityEvent {
    Voice(TrunkCall),
    Sds(SdsEventData),
    /// A D-STATUS; shown with the SDS filter (status is part of the short data service).
    Status(SdsEventData),
    Mm(MmEventData),
    /// An MM security PDU (authentication, OTAR, CK change, disable, enable): shown with the
    /// MM filter, only the type and the clear fields.
    Sec(MmEventData),
    /// An MLE PDU (cell change, restoration, channel response, broadcast removal).
    Cell(MmEventData),
    /// An SNDCP PDU: the `--upper` text of the PDU (name, terminal, fields).
    Data(MmEventData),
}

impl ActivityEvent {
    pub fn at(&self) -> u64 {
        match self {
            ActivityEvent::Voice(c) => c.unix_s,
            ActivityEvent::Sds(s) | ActivityEvent::Status(s) => s.unix_s,
            ActivityEvent::Mm(m)
            | ActivityEvent::Sec(m)
            | ActivityEvent::Cell(m)
            | ActivityEvent::Data(m) => m.unix_s,
        }
    }

    pub fn matches(&self, filter: ActivityFilter) -> bool {
        matches!(
            (filter, self),
            (ActivityFilter::All, _)
                | (ActivityFilter::Voice, ActivityEvent::Voice(_))
                | (
                    ActivityFilter::Sds,
                    ActivityEvent::Sds(_) | ActivityEvent::Status(_)
                )
                | (
                    ActivityFilter::Mm,
                    ActivityEvent::Mm(_) | ActivityEvent::Sec(_)
                )
                | (ActivityFilter::Net, ActivityEvent::Cell(_))
                | (ActivityFilter::Data, ActivityEvent::Data(_))
        )
    }

    /// The badge of the row.
    pub fn badge(&self) -> &'static str {
        match self {
            ActivityEvent::Voice(_) => "VOICE",
            ActivityEvent::Sds(_) => "SDS",
            ActivityEvent::Status(_) => "STATUS",
            ActivityEvent::Mm(_) => "MM",
            ActivityEvent::Sec(_) => "SEC",
            ActivityEvent::Cell(_) => "CELL",
            ActivityEvent::Data(_) => "DATA",
        }
    }

    /// The time of the row, `HH:MM:SS` in UTC.
    pub fn time(&self) -> String {
        let stamp = crate::recording::timestamp_utc(self.at());
        format!("{}:{}:{}", &stamp[9..11], &stamp[11..13], &stamp[13..15])
    }

    /// The row as it is copied to the clipboard: badge, time and text.
    pub fn copy_line(&self) -> String {
        format!("{}  {}  {}", self.badge(), self.time(), self.text())
    }

    /// The single-line text of the row, without the time.
    pub fn text(&self) -> String {
        match self {
            ActivityEvent::Voice(c) => c.line(),
            ActivityEvent::Sds(s) | ActivityEvent::Status(s) => {
                let notes = if s.notes.is_empty() {
                    String::new()
                } else {
                    format!("  [{}]", s.notes)
                };
                format!("{}  {}{notes}", s.detail, s.summary)
            }
            ActivityEvent::Mm(m)
            | ActivityEvent::Sec(m)
            | ActivityEvent::Cell(m)
            | ActivityEvent::Data(m) => m.detail.clone(),
        }
    }
}

/// The rows as they are copied by "Copy all": one line each, newest first as in the list.
pub fn copy_all(rows: &[ActivityEvent]) -> String {
    rows.iter()
        .map(ActivityEvent::copy_line)
        .collect::<Vec<_>>()
        .join("\n")
}

/// The state of the TETRA cell on a VFO's channel, for the UI.
#[derive(Debug, Clone, PartialEq)]
pub struct TetraStatus {
    pub lock: TetraLock,
    /// Average constellation quality (0-1) while locked.
    pub quality: Option<f64>,
    /// Estimated carrier offset, in Hz.
    pub freq_offset_hz: Option<f64>,
    /// Channel bit error rate (corrected bits over coded bits) while decoding; `None` before
    /// any block is error-corrected.
    pub ber: Option<f32>,
    /// Decoder CPU load: time spent decoding divided by signal time.
    pub cpu_load: f32,
    /// Location area from the serving cell's SYSINFO.
    pub location_area: Option<u16>,
    /// Main carrier number from SYSINFO.
    pub main_carrier: Option<u16>,
    /// Downlink frequency of the main carrier, from SYSINFO.
    pub main_freq_hz: Option<f64>,
    /// System code from the BSCH.
    pub system_code: Option<u8>,
    /// The other BSCH fields (sharing mode, DTX, service level, ...).
    pub cell_details: Option<CellDetails>,
    /// Duplex spacing (3 bits) from SYSINFO.
    pub duplex_spacing: Option<u8>,
    /// Reverse operation from SYSINFO.
    pub reverse: Option<bool>,
    /// Common SCCH indication from SYSINFO.
    pub common_scch: Option<u8>,
    /// MS transmit power from SYSINFO.
    pub ms_tx_power: Option<u8>,
    /// Minimum RxLev for access from SYSINFO.
    pub rxlev_access_min: Option<u8>,
    /// Access parameter from SYSINFO.
    pub access_parameter: Option<u8>,
    /// Radio downlink timeout from SYSINFO.
    pub radio_downlink_timeout: Option<u8>,
    /// Hyperframe number from SYSINFO, when the field is not a CCK id.
    pub hyperframe: Option<u16>,
    /// CCK id from SYSINFO, when the field is not a hyperframe number.
    pub cck_id: Option<u16>,
    /// Subscriber class from SYSINFO.
    pub subscriber_class: Option<u16>,
    /// SYSINFO option field and value, still raw.
    pub option_field: Option<u8>,
    pub option_value: Option<u32>,
    /// The 12 service bits of SYSINFO as explicit flags.
    pub capabilities: Option<CellCapabilities>,
    /// Radio cell load (0-3) from the last `D-NWRK-BROADCAST`.
    pub cell_load: Option<u8>,
    /// Cell reselection parameters from the last `D-NWRK-BROADCAST`.
    pub network_reselection: Option<u16>,
    /// Neighbour cells whose broadcast network differs from the serving cell's.
    pub network_mismatches: usize,
    /// Neighbour cells reported by the serving cell, sorted by carrier.
    pub neighbours: Vec<NeighbourCellView>,
    /// Unified chronological stream of calls, SDS and MM messages (oldest first).
    pub activity: Vec<ActivityEvent>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::tetra::l3::{
        AttachDetach, BasicService, GroupIdentity, PreCodedStatus, SdsCoding, SdsPayload, SdsTl,
        Type3Element,
    };
    use heterodyne_decoders::tetra::pdu::TdmaTime;

    fn call(id: u16, called: Option<u32>, calling: Option<u32>) -> Call {
        Call {
            id,
            first_s: 1.0,
            last_s: 2.0,
            first_time: Some(TdmaTime {
                tn: 1,
                fn_: 2,
                mn: 3,
            }),
            called: called.map(Party::Ssi),
            calling: calling.map(Party::Ssi),
            talkers: Vec::new(),
            service: None,
            priority: None,
            encrypted: None,
            duplex: None,
            hook: None,
            timeout: None,
            temporary: None,
            timeslots: None,
            carrier: None,
            grants: 0,
            pdus: 3,
            setup: true,
            cause: None,
            disconnect: None,
            ceased: 0,
            waits: 0,
            interrupts: 0,
            transmissions: 0,
            traffic_timeslots: 0,
            marker: None,
            traffic_slots: 0,
            traffic_s: 0.0,
            tch_full: 0,
            tch_halves: 0,
            stolen: 0,
            tch: Vec::new(),
        }
    }

    #[test]
    fn an_open_group_call_has_identity_service_and_close() {
        let mut c = call(15998, Some(1000838), Some(2000383));
        c.service = Some(BasicService(0b0000_0100)); // group voice, clear
        c.talkers = vec![Party::Ssi(2000824)];
        c.timeslots = Some(0b0010); // TN 3
        c.carrier = Some(2129);
        let e = event(&c, 472_350_000.0, 0);
        assert_eq!(e.protocol, "TETRA");
        assert_eq!(e.freq_hz, 472_350_000.0);
        assert_eq!(e.detail, "call 15998  to 1000838  from 2000383");
        assert_eq!(
            e.text,
            "group voice, clear  talker 2000824  TN 3 carrier 2129  1.0 s  PDU 3  still open"
        );
        assert!(e.content.is_empty());
        assert!(e.notes.is_empty());
        assert_eq!(
            e.line(),
            "00:00:00 UTC  472.3500 MHz  TETRA  call 15998  to 1000838  from 2000383  \
             group voice, clear  talker 2000824  TN 3 carrier 2129  1.0 s  PDU 3  still open"
        );
    }

    #[test]
    fn priority_and_encryption_reach_the_event() {
        let mut c = call(7, Some(9001), None);
        c.priority = Some(9);
        c.encrypted = Some(true);
        let e = event(&c, 1.0, 0);
        assert!(e.text.starts_with("priority 9  encrypted"), "{}", e.text);
    }

    #[test]
    fn a_group_attach_becomes_its_own_event() {
        let mm = Mm::AttachDetach(AttachDetach {
            report: true,
            ack_request: true,
            detach: false,
            groups: vec![GroupIdentity {
                attach: true,
                gssi: 12_345,
                extension: None,
                vgssi: false,
            }],
            elements: Vec::new(),
        });
        let e = mm_event(&mm, 472_350_000.0, 0);
        assert_eq!(e.protocol, "TETRA MM");
        assert_eq!(
            e.detail,
            "MM D-ATTACH/DETACH GROUP IDENTITY  attach  report  ack requested  GSSI 12345 attach"
        );
    }

    #[test]
    fn a_short_data_message_has_its_own_event() {
        let sds = SdsData {
            calling: Some(Party::Ssi(1)),
            destination: Some(Party::Ssi(2)),
            data_type: 3,
            data: Vec::new(),
            tl: Some(SdsTl {
                protocol_id: 0x82,
                message_type: Some(0),
                message_reference: Some(7),
                to_group: true,
                storage: false,
                validity: None,
                forward: None,
                payload: SdsPayload::Text {
                    coding: SdsCoding::EightBit,
                    timestamp: None,
                    text: "Ciao".into(),
                },
            }),
        };
        let e = sds_event(&sds, 472_350_000.0, 0);
        assert_eq!(e.protocol, "TETRA SDS");
        assert_eq!(e.detail, "SDS  from SSI 1  to SSI 2");
        assert_eq!(e.content, "text \"Ciao\" (8 bit)");
        assert!(e.notes.is_empty());
        assert!(e.line().contains("-> text \"Ciao\""), "{}", e.line());
    }

    #[test]
    fn a_status_has_its_own_event() {
        let status = Status {
            calling: Some(Party::Ssi(1)),
            destination: Some(Party::Ssi(2)),
            status: PreCodedStatus::NetworkUser(0x8001),
            elements: vec![Type3Element {
                identifier: 2,
                repeat: 1,
                payload: vec![0; 12],
            }],
        };
        let e = status_event(&status, 462_475_000.0, 0);
        assert_eq!(e.protocol, "TETRA STATUS");
        assert_eq!(e.detail, "STATUS  from SSI 1  to SSI 2");
        assert_eq!(e.content, "status 0x8001 (network/user 32769)");
        assert_eq!(e.notes, "element 2 (12 bits)");
        let unknown = Status {
            calling: None,
            destination: None,
            status: PreCodedStatus::Emergency,
            elements: Vec::new(),
        };
        let e = status_event(&unknown, 462_475_000.0, 0);
        assert_eq!(e.detail, "STATUS  from -  to -");
        assert_eq!(e.content, "status 0x0000 (emergency)");
        assert!(e.notes.is_empty());
    }

    #[test]
    fn a_released_call_with_traffic_shows_it_and_the_cause() {
        let mut c = call(1952, Some(1000116), Some(2000655));
        c.service = Some(BasicService(0b0000_0100));
        c.timeslots = Some(0b0001); // TN 4
        c.carrier = Some(2890);
        c.transmissions = 2;
        c.traffic_timeslots = 0b0001;
        c.marker = Some(11);
        c.traffic_slots = 28;
        c.traffic_s = 1.64;
        c.tch_full = 27;
        c.cause = Some(1);
        let e = event(&c, 472_350_000.0, 0);
        assert_eq!(e.detail, "call 1952  to 1000116  from 2000655");
        assert_eq!(
            e.text,
            "group voice, clear  TN 4 carrier 2890  \
             traffic TN 4 usage 11  2 transmissions 1.64 s  slots 28  TCH 27 full 0 halves  STCH 0  \
             1.0 s  PDU 3  closed: user request"
        );
    }

    #[test]
    fn missing_fields_become_dashes_and_an_open_call_has_no_cause() {
        let c = call(40, None, None);
        assert_eq!(identity(&c), "call 40  to -  from -");
        let e = event(&c, 1.0, 0);
        assert_eq!(e.detail, "call 40  to -  from -");
        assert!(e.text.ends_with("still open"), "{}", e.text);
        // No service, no talkers, no channel: only duration, PDUs and the open state.
        assert_eq!(e.text, "1.0 s  PDU 3  still open");
    }

    #[test]
    fn a_call_without_setup_is_marked() {
        let mut c = call(42, Some(1), None);
        c.setup = false;
        let e = event(&c, 1.0, 0);
        assert!(e.text.contains("no D-SETUP"), "{}", e.text);
    }

    #[test]
    fn the_timeslot_list_is_most_significant_first() {
        assert_eq!(slot_list(0b1000), "1");
        assert_eq!(slot_list(0b0010), "3");
        assert_eq!(slot_list(0b0001), "4");
        assert_eq!(slot_list(0b1010), "1+3");
    }

    #[test]
    fn neighbour_service_bits_become_explicit_flags() {
        let view = NeighbourCellView {
            id: 3,
            carrier: 2890,
            freq_hz: Some(472_350_000.0),
            colour_code: None,
            signal_dbm: None,
            mcc: Some(999),
            mnc: Some(999),
            location_area: Some(148),
            same_network: Some(true),
            load: 2,
            reselection: 1,
            synchronised: true,
            carrier_extension: None,
            max_tx_power: Some(3),
            min_rx_level: Some(4),
            subscriber_class: Some(0x1234),
            services: Some(1 << 5 | 1 << 2 | 1 << 1), // voice, SNDCP, encryption
            timeshare: Some(1),
            frame_offset: Some(5),
        };
        let caps = view.capabilities().expect("no service flags");
        assert!(caps.voice && caps.sndcp && caps.encryption);
        assert!(!caps.circuit_data && !caps.advanced_link);
        let unknown = NeighbourCellView {
            services: None,
            ..view
        };
        assert!(unknown.capabilities().is_none());
    }

    #[test]
    fn activity_filters_select_the_right_rows() {
        let voice = ActivityEvent::Voice(TrunkCall {
            call: 1,
            priority: 2,
            carrier: 3,
            freq_hz: 472_350_000.0,
            timeslots: 1,
            marker: 4,
            encrypted: true,
            unix_s: 5,
            selected: false,
            hold: false,
            lockout: false,
        });
        let sds = ActivityEvent::Sds(SdsEventData {
            unix_s: 6,
            detail: "SDS  from SSI 1  to SSI 2".into(),
            summary: "text \"Ciao\" (8 bit)".into(),
            notes: String::new(),
        });
        let mm = ActivityEvent::Mm(MmEventData {
            unix_s: 7,
            detail: "MM D-ATTACH/DETACH GROUP IDENTITY  attach  GSSI 12345 attach".into(),
        });
        assert!(voice.matches(ActivityFilter::All) && voice.matches(ActivityFilter::Voice));
        assert!(!voice.matches(ActivityFilter::Sds) && !voice.matches(ActivityFilter::Mm));
        assert!(sds.matches(ActivityFilter::Sds) && !sds.matches(ActivityFilter::Voice));
        assert!(mm.matches(ActivityFilter::Mm) && mm.matches(ActivityFilter::All));
        assert_eq!(sds.at(), 6);
        assert!(sds.text().contains("Ciao"), "{}", sds.text());
        let status = ActivityEvent::Status(SdsEventData {
            unix_s: 8,
            detail: "STATUS  from SSI 1  to SSI 2".into(),
            summary: "status 0x0000 (emergency)".into(),
            notes: String::new(),
        });
        assert!(status.matches(ActivityFilter::Sds) && status.matches(ActivityFilter::All));
        assert!(!status.matches(ActivityFilter::Voice) && !status.matches(ActivityFilter::Mm));
        assert_eq!(status.at(), 8);
        assert_eq!(
            status.text(),
            "STATUS  from SSI 1  to SSI 2  status 0x0000 (emergency)"
        );
        assert_eq!(
            mm.text(),
            "MM D-ATTACH/DETACH GROUP IDENTITY  attach  GSSI 12345 attach"
        );
        let data = ActivityEvent::Data(MmEventData {
            unix_s: 9,
            detail: "SN-DATA  to SSI 4  NSAPI 5  IPv4 10.0.0.1 -> 10.0.0.2  ICMP  20 octets".into(),
        });
        assert!(data.matches(ActivityFilter::Data) && data.matches(ActivityFilter::All));
        assert!(!data.matches(ActivityFilter::Mm) && !data.matches(ActivityFilter::Sds));
        assert!(!mm.matches(ActivityFilter::Data) && !voice.matches(ActivityFilter::Data));
        assert_eq!((data.at(), data.badge()), (9, "DATA"));
        assert!(
            data.text().starts_with("SN-DATA  to SSI 4"),
            "{}",
            data.text()
        );
    }

    #[test]
    fn an_sndcp_pdu_has_its_own_event() {
        use heterodyne_decoders::tetra::l3::SnPdu;
        let sn = Sndcp {
            pdu: SnPdu::ActivateReject {
                nsapi: 2,
                cause: 9,
                elements: Vec::new(),
            },
            destination: Some(Party::Ssi(4242)),
        };
        let e = sndcp_event(&sn, 462_475_000.0, 0);
        assert_eq!(e.protocol, "TETRA SNDCP");
        assert_eq!(e.detail, "SN-ACTIVATE PDP CONTEXT REJECT  to SSI 4242");
        assert_eq!(e.content, "NSAPI 2  cause 9 (static address in use)");
        let none = Sndcp {
            destination: None,
            ..sn
        };
        assert_eq!(
            sndcp_event(&none, 0.0, 0).detail,
            "SN-ACTIVATE PDP CONTEXT REJECT  to -"
        );
    }

    #[test]
    fn a_trunk_call_line_shows_the_selected_marker_and_the_channel() {
        let call = TrunkCall {
            call: 12,
            priority: 3,
            carrier: 2891,
            freq_hz: 472_275_000.0,
            timeslots: 0b0010,
            marker: 12,
            encrypted: false,
            unix_s: 0,
            selected: true,
            hold: false,
            lockout: false,
        };
        assert_eq!(
            call.line(),
            "▶ call    12  priority  3  carrier 2891  472.2750 MHz  TN 3  usage 12"
        );
        let unselected = TrunkCall {
            selected: false,
            ..call
        };
        assert!(unselected.line().starts_with(' '), "{}", unselected.line());
        let encrypted = TrunkCall {
            encrypted: true,
            ..call
        };
        assert!(
            encrypted.line().ends_with("  encrypted"),
            "{}",
            encrypted.line()
        );
    }

    #[test]
    fn a_trunk_report_headers_by_count() {
        let empty = TrunkReport::default();
        assert!(empty.header().contains("waiting"), "{}", empty.header());
        let one = TrunkReport {
            calls: vec![TrunkCall {
                call: 1,
                priority: 0,
                carrier: 1,
                freq_hz: 1.0,
                timeslots: 1,
                marker: 4,
                encrypted: false,
                unix_s: 0,
                selected: false,
                hold: false,
                lockout: false,
            }],
            ..TrunkReport::default()
        };
        assert_eq!(one.header(), "TETRA calls   1 followed");
    }

    #[test]
    fn a_current_call_identity_matches_the_event_identity_format() {
        let current = CurrentCall {
            call: 1952,
            called: Some(Party::Ssi(1000116)),
            calling: Some(Party::Ssi(2000655)),
            priority: Some(5),
            encrypted: Some(false),
        };
        assert_eq!(current.identity(), "call 1952  to 1000116  from 2000655");
        let unknown = CurrentCall {
            call: 40,
            called: None,
            calling: None,
            priority: None,
            encrypted: None,
        };
        assert_eq!(unknown.identity(), "call 40  to -  from -");
    }

    #[test]
    fn a_timeslot_state_defaults_to_idle_without_marker_or_owner() {
        let slot = TimeslotState::default();
        assert_eq!(slot.state, TimeslotKind::Idle);
        assert_eq!(slot.marker, None);
        assert_eq!(slot.owner, None);
    }

    #[test]
    fn turns_and_the_disconnect_cause_are_described() {
        let mut c = call(51, None, None);
        c.ceased = 2;
        c.interrupts = 1;
        c.disconnect = Some(13);
        assert_eq!(
            describe(&c),
            "turns ceased 2 wait 0 interrupt 1  1.0 s  PDU 3  disconnecting: timer expired"
        );
        // The D-RELEASE cause wins over the D-DISCONNECT one.
        c.cause = Some(14);
        assert!(describe(&c).ends_with("closed: closed by the network"));
        // Without turns, nothing is added.
        let c = call(52, None, None);
        assert_eq!(describe(&c), "1.0 s  PDU 3  still open");
    }

    #[test]
    fn rows_are_copied_with_badge_time_and_text() {
        let sds = ActivityEvent::Sds(SdsEventData {
            unix_s: 1_795_910_400 + 3_661,
            detail: "SDS  from SSI 1  to SSI 2".into(),
            summary: "position 44.8 N  10.3 E".into(),
            notes: String::new(),
        });
        let mm = ActivityEvent::Mm(MmEventData {
            unix_s: 1_795_910_400,
            detail: "MM D-LOCATION UPDATE ACCEPT  roaming".into(),
        });
        assert_eq!((sds.badge(), mm.badge()), ("SDS", "MM"));
        assert_eq!(
            sds.copy_line(),
            "SDS  01:01:01  SDS  from SSI 1  to SSI 2  position 44.8 N  10.3 E"
        );
        assert_eq!(
            copy_all(&[sds.clone(), mm]),
            "SDS  01:01:01  SDS  from SSI 1  to SSI 2  position 44.8 N  10.3 E\n\
             MM  00:00:00  MM D-LOCATION UPDATE ACCEPT  roaming"
        );
        assert_eq!(copy_all(&[]), "");
    }

    #[test]
    fn an_sds_without_a_calling_address() {
        let sds = SdsData {
            calling: None,
            destination: Some(Party::Ssi(2)),
            data_type: 0,
            data: vec![0; 16],
            tl: None,
        };
        assert_eq!(
            sds_event(&sds, 0.0, 0).detail,
            "SDS  from no address  to SSI 2"
        );
    }
}
