//! EDACS in the app: how a control-channel message becomes an event of the panel, and the
//! active calls of the trunk tracker as the Trunking view shows them.
//!
//! Only presentation logic, no graphics and no engine: it is tested with messages built by
//! hand here and with the preset `edacs-trunk` in `edacs_run.rs`.

use heterodyne_decoders::edacs::{EdacsEvent, EdacsMessage, EdacsService};
use heterodyne_trunk::EdacsCall;

use crate::events::Event;

/// An active EDACS call, as shown in the Trunking view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdacsCallView {
    pub lcn: u8,
    /// Talkgroup of a group call.
    pub talkgroup: Option<u16>,
    /// Target LID of an individual call.
    pub target: Option<u16>,
    pub caller: Option<u16>,
    pub service: EdacsService,
    pub emergency: bool,
    pub patch: bool,
    pub encrypted: bool,
    /// Traffic frequency, `None` when the LCN is missing from the site table.
    pub freq_hz: Option<f64>,
    pub priority: u8,
    /// True if this call's voice is the one being played.
    pub selected: bool,
    /// True if the call is held: the automatic selection prefers it.
    pub hold: bool,
    /// True if the call is locked out: the automatic selection skips it.
    pub lockout: bool,
}

impl EdacsCallView {
    /// Short service badge: `NFM`, `PROVOICE` or `EMERG`.
    pub fn badge(&self) -> &'static str {
        if self.emergency {
            "EMERG"
        } else if self.service == EdacsService::ProVoice {
            "PROVOICE"
        } else {
            "NFM"
        }
    }

    /// The identity of the call: talkgroup or target LID, and the caller when known.
    pub fn identity(&self) -> String {
        let what = match (self.talkgroup, self.target) {
            (Some(tg), _) => format!("TG {tg}"),
            (None, Some(lid)) => format!("LID {lid}"),
            (None, None) => "TG -".to_string(),
        };
        match self.caller {
            Some(caller) => format!("{what}  from {caller}"),
            None => what,
        }
    }

    /// The line of the panel: LCN, identity, badge, priority and traffic frequency.
    pub fn line(&self) -> String {
        let mark = if self.selected { "▶" } else { " " };
        let mut flags = vec![self.badge()];
        if self.patch {
            flags.push("PATCH");
        }
        if self.encrypted {
            flags.push("ENC");
        }
        let freq = self
            .freq_hz
            .map_or_else(|| "---".to_string(), |hz| format!("{:.4} MHz", hz / 1e6));
        format!(
            "{mark} LCN {:>2}  {}  {}  priority {:>2}  {freq}",
            self.lcn,
            self.identity(),
            flags.join(" "),
            self.priority
        )
    }
}

/// The EDACS trunk state, for the UI: the site, the LCN table and the active calls.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct EdacsReport {
    pub calls: Vec<EdacsCallView>,
    /// The LCN whose voice plays; `None` when no call is followed.
    pub selected: Option<u8>,
    pub system_id: Option<u16>,
    pub site_id: Option<u8>,
    pub control_lcn: Option<u8>,
    /// The site table: every LCN with its frequency in Hz, `None` when not configured.
    pub table: Vec<(u8, Option<f64>)>,
    /// Adjacent sites heard: site id, control LCN and status.
    pub adjacent: Vec<(u16, u8, u8)>,
}

impl EdacsReport {
    /// The header of the panel.
    pub fn header(&self) -> String {
        match self.calls.len() {
            0 => "EDACS calls   waiting for calls".to_string(),
            n => format!("EDACS calls   {n} followed"),
        }
    }

    /// The site line: system and site id, control LCN and adjacent sites.
    pub fn site_line(&self) -> String {
        let system = self
            .system_id
            .map_or_else(|| "-".to_string(), |id| format!("{id:04X}"));
        let site = self
            .site_id
            .map_or_else(|| "-".to_string(), |id| id.to_string());
        let control = self
            .control_lcn
            .map_or_else(|| "-".to_string(), |lcn| lcn.to_string());
        let adjacent = if self.adjacent.is_empty() {
            "-".to_string()
        } else {
            self.adjacent
                .iter()
                .map(|(id, lcn, status)| format!("{id:04X}: LCN {lcn} status {status}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        format!("System {system}  site {site}  control LCN {control}  neighbours {adjacent}")
    }
}

/// The state of the EDACS control channel on a VFO, for the UI dot.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct EdacsStatus {
    /// True once a frame has been decoded.
    pub sync: bool,
    pub frames: u64,
    pub messages: u64,
    pub system_id: Option<u16>,
    pub site_id: Option<u8>,
    pub control_lcn: Option<u8>,
    /// Decoder CPU load: time spent decoding divided by signal time.
    pub load: f32,
}

/// Event for a control-channel message heard at `freq_hz`, at `unix_s`.
pub fn event(event: &EdacsEvent, freq_hz: f64, unix_s: u64) -> Event {
    let detail = event.message.to_string();
    let mut notes = String::new();
    if event.inverted {
        notes.push_str("inverted");
    }
    Event {
        unix_s,
        freq_hz,
        protocol: "EDACS",
        text: format!("{:.3} s  {detail}", event.at_s),
        detail,
        content: String::new(),
        notes,
    }
}

/// Builds the view of a tracked call.
pub fn call_view(call: &EdacsCall, selected: bool, hold: bool, lockout: bool) -> EdacsCallView {
    EdacsCallView {
        lcn: call.lcn,
        talkgroup: call.talkgroup,
        target: call.target,
        caller: call.caller,
        service: call.service,
        emergency: call.emergency,
        patch: call.patch,
        encrypted: call.encrypted,
        freq_hz: call.freq_hz,
        priority: call.priority,
        selected,
        hold,
        lockout,
    }
}

/// Reads the site identity out of a message, if it carries one.
pub fn site_update(message: &EdacsMessage) -> Option<(Option<u16>, Option<u8>, Option<u8>)> {
    match message {
        EdacsMessage::SystemId {
            system_id,
            site_id,
            control_lcn,
        } => Some((Some(*system_id), Some(*site_id), Some(*control_lcn))),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::edacs::CcwWord;

    fn event_with(message: EdacsMessage) -> EdacsEvent {
        EdacsEvent {
            at_s: 1.25,
            inverted: false,
            words: vec![CcwWord::new(0, 0, 1, 0)],
            message,
        }
    }

    #[test]
    fn a_group_grant_event_shows_the_message() {
        let e = event(
            &event_with(EdacsMessage::GroupVoiceGrant {
                lcn: 5,
                talkgroup: 100,
                caller_lid: Some(200),
                emergency: false,
                patch: false,
            }),
            866_025_000.0,
            0,
        );
        assert_eq!(e.protocol, "EDACS");
        assert_eq!(e.freq_hz, 866_025_000.0);
        assert_eq!(e.detail, "group voice grant  LCN 5  TG 100  caller 200");
        assert_eq!(
            e.text,
            "1.250 s  group voice grant  LCN 5  TG 100  caller 200"
        );
        assert!(e.content.is_empty());
        assert!(e.notes.is_empty());
    }

    #[test]
    fn an_inverted_event_is_marked() {
        let mut raw = event_with(EdacsMessage::Idle);
        raw.inverted = true;
        let e = event(&raw, 1.0, 0);
        assert_eq!(e.notes, "inverted");
    }

    #[test]
    fn a_system_id_updates_the_site() {
        let msg = EdacsMessage::SystemId {
            system_id: 0x0102,
            site_id: 3,
            control_lcn: 1,
        };
        assert_eq!(site_update(&msg), Some((Some(0x0102), Some(3), Some(1))));
        assert_eq!(site_update(&EdacsMessage::Idle), None);
    }

    #[test]
    fn a_group_call_line_shows_lcn_identity_badge_and_frequency() {
        let call = EdacsCall {
            lcn: 2,
            talkgroup: Some(100),
            target: None,
            caller: Some(200),
            service: EdacsService::Analog,
            emergency: false,
            patch: false,
            encrypted: false,
            freq_hz: Some(866_037_500.0),
            priority: 3,
            last_s: 0.0,
        };
        let view = call_view(&call, true, false, false);
        assert_eq!(view.badge(), "NFM");
        assert_eq!(
            view.line(),
            "▶ LCN  2  TG 100  from 200  NFM  priority  3  866.0375 MHz"
        );
    }

    #[test]
    fn individual_provoice_and_emergency_badges() {
        let mut call = EdacsCall {
            lcn: 4,
            talkgroup: None,
            target: Some(400),
            caller: Some(203),
            service: EdacsService::ProVoice,
            emergency: false,
            patch: false,
            encrypted: true,
            freq_hz: None,
            priority: 2,
            last_s: 0.0,
        };
        let view = call_view(&call, false, false, false);
        assert_eq!(view.badge(), "PROVOICE");
        assert!(view.line().contains("LID 400  from 203"), "{}", view.line());
        assert!(view.line().contains("PROVOICE ENC"), "{}", view.line());
        assert!(view.line().contains(" ---"), "{}", view.line());
        call.emergency = true;
        let view = call_view(&call, false, true, false);
        assert_eq!(view.badge(), "EMERG");
        assert!(view.hold);
    }

    #[test]
    fn the_report_headers_by_count_and_describes_the_site() {
        let empty = EdacsReport::default();
        assert!(empty.header().contains("waiting"), "{}", empty.header());
        assert!(
            empty.site_line().contains("System -"),
            "{}",
            empty.site_line()
        );
        let report = EdacsReport {
            calls: vec![EdacsCallView {
                lcn: 1,
                talkgroup: Some(1),
                target: None,
                caller: None,
                service: EdacsService::Analog,
                emergency: false,
                patch: false,
                encrypted: false,
                freq_hz: None,
                priority: 0,
                selected: false,
                hold: false,
                lockout: false,
            }],
            system_id: Some(0x0102),
            site_id: Some(3),
            control_lcn: Some(1),
            adjacent: vec![(0x1234, 4, 2)],
            ..EdacsReport::default()
        };
        assert_eq!(report.header(), "EDACS calls   1 followed");
        assert_eq!(
            report.site_line(),
            "System 0102  site 3  control LCN 1  neighbours 1234: LCN 4 status 2"
        );
    }
}
