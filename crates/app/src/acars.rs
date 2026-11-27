//! ACARS in the app: aircraft table by registration and duplicate filter.
//! Logic only, without decoder or graphics.

use std::collections::HashMap;

use heterodyne_decoders::acars::Content;

/// The same message from the same aircraft, heard again within these seconds (another
/// ground station, or another frequency, repeating it), is not a new event.
pub const DUPLICATE_WINDOW_S: f64 = 5.0;
/// An aircraft not heard for a long time leaves the table.
pub const AIRCRAFT_TTL_S: f64 = 1800.0;
/// How often, in seconds, the engine sends the table to the UI.
pub const REPORT_EVERY_S: f64 = 1.0;
/// Maximum rows in the table delivered to the UI (the most recent).
pub const MAX_ROWS: usize = 64;

/// A heard message, as much as the table needs.
#[derive(Debug, Clone, Copy)]
pub struct Heard<'a> {
    pub now_s: f64,
    pub freq_hz: f64,
    /// Aircraft registration, without padding dots.
    pub reg: &'a str,
    /// Flight; empty in uplinks and squitters.
    pub flight: &'a str,
    pub label: &'a str,
    pub block_id: char,
    pub msg_no: &'a str,
    /// Raw message text (may be empty).
    pub text: &'a str,
    /// Single-line text, as in the event.
    pub text_line: &'a str,
    /// Content read by `Message::content()`, if the label is of a known kind.
    pub content: Option<&'a Content>,
}

/// What tells one message from another: corrected bits and acknowledgement do not count.
type Key = (String, char, String, String);

#[derive(Debug)]
struct Aircraft {
    flight: String,
    label: String,
    /// Last non-empty text, on one line.
    text: String,
    /// Last position read, already formatted (`12.3456 N  12.3456 E  35000 ft`).
    position: String,
    /// Airports of the route, each kept until a message gives another one.
    origin: Option<String>,
    destination: Option<String>,
    freq_hz: f64,
    messages: u64,
    duplicates: u64,
    last_s: f64,
    /// Recent contents and when they were first heard.
    recent: Vec<(Key, f64)>,
}

impl Aircraft {
    /// Takes the last position and the route from the content. A message without a position
    /// does not erase the old one; a missing airport does not erase the known one.
    fn learn(&mut self, content: &Content) {
        let (origin, destination) = match content {
            Content::Oooi(o) => (&o.origin, &o.destination),
            Content::Position(p) => {
                self.position = position_text(p.lat, p.lon, p.altitude_ft);
                (&p.origin, &p.destination)
            }
        };
        if origin.is_some() {
            self.origin.clone_from(origin);
        }
        if destination.is_some() {
            self.destination.clone_from(destination);
        }
    }

    fn route(&self) -> String {
        match (&self.origin, &self.destination) {
            (None, None) => String::new(),
            (o, d) => format!(
                "{}>{}",
                o.as_deref().unwrap_or("?"),
                d.as_deref().unwrap_or("?")
            ),
        }
    }
}

/// Position as in the content row: degrees with hemisphere, altitude if any.
fn position_text(lat: f64, lon: f64, altitude_ft: Option<i32>) -> String {
    let mut text = format!(
        "{:.4} {}  {:.4} {}",
        lat.abs(),
        if lat < 0.0 { 'S' } else { 'N' },
        lon.abs(),
        if lon < 0.0 { 'W' } else { 'E' }
    );
    if let Some(a) = altitude_ft {
        text += &format!("  {a} ft");
    }
    text
}

/// Aircraft heard by the active ACARS channels.
#[derive(Debug, Default)]
pub struct AircraftTable {
    aircraft: HashMap<String, Aircraft>,
    messages: u64,
    duplicates: u64,
}

impl AircraftTable {
    /// Records a message. True if it is new (to be announced), false if it is a duplicate of
    /// one heard less than [`DUPLICATE_WINDOW_S`] ago: in that case it only counts as a
    /// duplicate and as the last time the aircraft was heard.
    pub fn hear(&mut self, heard: Heard) -> bool {
        let aircraft = self
            .aircraft
            .entry(heard.reg.to_string())
            .or_insert_with(|| Aircraft {
                flight: String::new(),
                label: String::new(),
                text: String::new(),
                position: String::new(),
                origin: None,
                destination: None,
                freq_hz: heard.freq_hz,
                messages: 0,
                duplicates: 0,
                last_s: heard.now_s,
                recent: Vec::new(),
            });
        aircraft.last_s = heard.now_s;
        aircraft
            .recent
            .retain(|(_, at)| heard.now_s - at < DUPLICATE_WINDOW_S);
        let key: Key = (
            heard.label.to_string(),
            heard.block_id,
            heard.msg_no.to_string(),
            heard.text.to_string(),
        );
        if aircraft.recent.iter().any(|(k, _)| *k == key) {
            aircraft.duplicates += 1;
            self.duplicates += 1;
            return false;
        }
        aircraft.recent.push((key, heard.now_s));
        // The flight is known only from downlinks with text: it is kept until it changes.
        if !heard.flight.is_empty() {
            aircraft.flight = heard.flight.to_string();
        }
        aircraft.label = heard.label.to_string();
        if !heard.text.is_empty() {
            aircraft.text = heard.text_line.to_string();
        }
        if let Some(content) = heard.content {
            aircraft.learn(content);
        }
        aircraft.freq_hz = heard.freq_hz;
        aircraft.messages += 1;
        self.messages += 1;
        true
    }

    /// A block waiting for its follow-up has been heard again (retransmission): it counts as
    /// a duplicate and as the last time the aircraft was heard, but it is not a message.
    /// An aircraft the table does not know yet changes nothing.
    pub fn repeat(&mut self, reg: &str, now_s: f64) {
        if let Some(aircraft) = self.aircraft.get_mut(reg) {
            aircraft.last_s = now_s;
            aircraft.duplicates += 1;
            self.duplicates += 1;
        }
    }

    /// Forgets the aircraft not heard for more than `ttl_s` seconds.
    pub fn prune(&mut self, now_s: f64, ttl_s: f64) {
        self.aircraft.retain(|_, a| now_s - a.last_s <= ttl_s);
    }

    pub fn clear(&mut self) {
        *self = AircraftTable::default();
    }

    pub fn is_empty(&self) -> bool {
        self.aircraft.is_empty()
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.aircraft.len()
    }

    /// Table for the UI: most recently heard aircraft first.
    pub fn report(&self, now_s: f64, load: f32, error: Option<String>) -> AcarsReport {
        let mut aircraft: Vec<AircraftRow> = self
            .aircraft
            .iter()
            .map(|(reg, a)| AircraftRow {
                reg: reg.clone(),
                flight: a.flight.clone(),
                label: a.label.clone(),
                text: a.text.clone(),
                position: a.position.clone(),
                route: a.route(),
                freq_hz: a.freq_hz,
                messages: a.messages,
                duplicates: a.duplicates,
                age_s: (now_s - a.last_s).max(0.0),
            })
            .collect();
        aircraft.sort_by(|a, b| a.age_s.total_cmp(&b.age_s).then(a.reg.cmp(&b.reg)));
        aircraft.truncate(MAX_ROWS);
        AcarsReport {
            aircraft,
            messages: self.messages,
            duplicates: self.duplicates,
            load,
            error,
        }
    }
}

/// An aircraft of the table.
#[derive(Debug, Clone, PartialEq)]
pub struct AircraftRow {
    pub reg: String,
    /// Last known flight; empty if a downlink with text never arrived.
    pub flight: String,
    /// Label of the last new message.
    pub label: String,
    /// Last non-empty text, on one line.
    pub text: String,
    /// Last position read (`12.3456 N  12.3456 E  35000 ft`); empty if there is none.
    pub position: String,
    /// Route (`ZZZZ>YYYY`, `?` for an unknown airport); empty if there is none.
    pub route: String,
    pub freq_hz: f64,
    pub messages: u64,
    pub duplicates: u64,
    /// Seconds since the last message, duplicates included.
    pub age_s: f64,
}

impl AircraftRow {
    /// Table row: route and position before the text, which is the long part.
    pub fn line(&self) -> String {
        let dash = |s: &str| {
            if s.is_empty() {
                "-".to_string()
            } else {
                s.to_string()
            }
        };
        format!(
            "{:<7}  {:<6}  {}  {} msg  {:.0} s  {:.4} MHz  {:<9}  {:<30}  {}",
            self.reg,
            dash(&self.flight),
            self.label,
            self.messages,
            self.age_s,
            self.freq_hz / 1e6,
            dash(&self.route),
            dash(&self.position),
            self.text
        )
    }
}

/// ACARS decoding state reported to the UI.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AcarsReport {
    /// Aircraft, most recent first.
    pub aircraft: Vec<AircraftRow>,
    /// New messages since startup (duplicates excluded).
    pub messages: u64,
    pub duplicates: u64,
    /// Decoder compute time divided by signal time, summed over the channels.
    pub load: f32,
    /// Why a channel did not start, if it did not start.
    pub error: Option<String>,
}

impl AcarsReport {
    /// Table header.
    pub fn header(&self) -> String {
        let mut text = format!(
            "Aircraft ({})   messages {}   duplicates {}   load {:.0}%",
            self.aircraft.len(),
            self.messages,
            self.duplicates,
            self.load * 100.0
        );
        if let Some(error) = &self.error {
            text.push_str("   ");
            text.push_str(error);
        }
        text
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::acars::{Oooi, PositionReport};

    fn heard<'a>(now_s: f64, reg: &'a str, text: &'a str) -> Heard<'a> {
        Heard {
            now_s,
            freq_hz: 131_825_000.0,
            reg,
            flight: "AZ0123",
            label: "H1",
            block_id: '1',
            msg_no: "M01A",
            text,
            text_line: text,
            content: None,
        }
    }

    #[test]
    fn same_message_within_the_window_is_a_duplicate() {
        let mut t = AircraftTable::default();
        assert!(t.hear(heard(10.0, "I-AAAA", "uno")));
        assert!(!t.hear(heard(12.0, "I-AAAA", "uno")));
        assert!(!t.hear(heard(10.0 + DUPLICATE_WINDOW_S - 0.1, "I-AAAA", "uno")));
        // A different text or another aircraft is new.
        assert!(t.hear(heard(13.0, "I-AAAA", "due")));
        assert!(t.hear(heard(13.0, "EI-XYZ", "uno")));
        assert_eq!((t.messages, t.duplicates), (3, 2));
    }

    #[test]
    fn label_block_id_and_number_tell_messages_apart() {
        let mut t = AircraftTable::default();
        assert!(t.hear(heard(0.0, "A", "x")));
        for change in 0..3 {
            let mut h = heard(1.0, "A", "x");
            match change {
                0 => h.label = "80",
                1 => h.block_id = '2',
                _ => h.msg_no = "M02A",
            }
            assert!(t.hear(h), "{h:?}");
        }
    }

    #[test]
    fn message_is_new_again_after_the_window() {
        let mut t = AircraftTable::default();
        assert!(t.hear(heard(10.0, "A", "x")));
        assert!(t.hear(heard(10.0 + DUPLICATE_WINDOW_S, "A", "x")));
        // The window starts at the first hearing: two repetitions do not extend it.
        let mut t = AircraftTable::default();
        assert!(t.hear(heard(0.0, "A", "x")));
        assert!(!t.hear(heard(3.0, "A", "x")));
        assert!(t.hear(heard(5.5, "A", "x")));
    }

    #[test]
    fn duplicates_refresh_the_age_but_not_the_content() {
        let mut t = AircraftTable::default();
        let mut first = heard(10.0, "A", "x");
        first.text_line = "primo";
        t.hear(first);
        let mut dup = heard(12.0, "A", "x");
        dup.text_line = "secondo";
        assert!(!t.hear(dup));
        let report = t.report(15.0, 0.0, None);
        let row = &report.aircraft[0];
        assert_eq!(
            (row.messages, row.duplicates, row.text.as_str()),
            (1, 1, "primo")
        );
        assert_eq!(row.age_s, 3.0);
    }

    #[test]
    fn flight_and_text_are_kept_when_a_later_message_has_none() {
        let mut t = AircraftTable::default();
        t.hear(heard(1.0, "A", "ciao"));
        let mut squitter = heard(2.0, "A", "");
        (squitter.flight, squitter.label, squitter.block_id) = ("", "_d", '5');
        assert!(t.hear(squitter));
        let report = t.report(3.0, 0.0, None);
        let row = &report.aircraft[0];
        assert_eq!(
            (row.flight.as_str(), row.label.as_str(), row.text.as_str()),
            ("AZ0123", "_d", "ciao")
        );
        assert_eq!(row.messages, 2);
    }

    #[test]
    fn report_lists_the_most_recent_first_and_caps_the_rows() {
        let mut t = AircraftTable::default();
        for i in 0..MAX_ROWS + 6 {
            t.hear(heard(i as f64, &format!("R{i:03}"), "x"));
        }
        let report = t.report(1000.0, 0.0, None);
        assert_eq!(report.aircraft.len(), MAX_ROWS);
        assert_eq!(report.aircraft[0].reg, format!("R{:03}", MAX_ROWS + 5));
        assert!(report.aircraft.windows(2).all(|w| w[0].age_s <= w[1].age_s));
    }

    #[test]
    fn old_aircraft_are_pruned() {
        let mut t = AircraftTable::default();
        t.hear(heard(0.0, "VECCHIO", "x"));
        t.hear(heard(AIRCRAFT_TTL_S, "NUOVO", "x"));
        t.prune(AIRCRAFT_TTL_S + 1.0, AIRCRAFT_TTL_S);
        assert_eq!(t.len(), 1);
        assert_eq!(
            t.report(AIRCRAFT_TTL_S + 1.0, 0.0, None).aircraft[0].reg,
            "NUOVO"
        );
    }

    #[test]
    fn row_line_and_header() {
        let row = AircraftRow {
            reg: "A6-AAA".into(),
            flight: "EK0123".into(),
            label: "H1".into(),
            text: "#DFB\\nX".into(),
            position: "12.3456 N  12.3456 E  35000 ft".into(),
            route: "ZZZZ>YYYY".into(),
            freq_hz: 131_825_000.0,
            messages: 2,
            duplicates: 1,
            age_s: 4.6,
        };
        assert_eq!(
            row.line(),
            "A6-AAA   EK0123  H1  2 msg  5 s  131.8250 MHz  ZZZZ>YYYY  12.3456 N  12.3456 E  35000 ft  #DFB\\nX"
        );
        let report = AcarsReport {
            aircraft: vec![row.clone(), row],
            messages: 4,
            duplicates: 2,
            load: 0.031,
            error: Some("ACARS not started: out of band".into()),
        };
        assert_eq!(
            report.header(),
            "Aircraft (2)   messages 4   duplicates 2   load 3%   ACARS not started: out of band"
        );
    }

    fn position(lat: f64, lon: f64, alt: Option<i32>, route: (&str, &str)) -> Content {
        let some = |s: &str| (!s.is_empty()).then(|| s.to_string());
        Content::Position(PositionReport {
            lat,
            lon,
            altitude_ft: alt,
            origin: some(route.0),
            destination: some(route.1),
            time: None,
            eta: None,
        })
    }

    fn with<'a>(mut h: Heard<'a>, content: &'a Content) -> Heard<'a> {
        h.content = Some(content);
        h
    }

    #[test]
    fn last_position_and_route_are_kept_and_completed() {
        let mut t = AircraftTable::default();
        let first = position(12.3456, 12.3456, Some(35000), ("ZZZZ", ""));
        assert!(t.hear(with(heard(1.0, "A", "x"), &first)));
        let report = t.report(2.0, 0.0, None);
        assert_eq!(
            report.aircraft[0].position,
            "12.3456 N  12.3456 E  35000 ft"
        );
        assert_eq!(report.aircraft[0].route, "ZZZZ>?");
        // A message without content erases nothing.
        assert!(t.hear(heard(2.0, "A", "y")));
        // An OOOI with only the destination completes the route and leaves the position.
        let oooi = Content::Oooi(Oooi {
            destination: Some("YYYY".into()),
            ..Oooi::default()
        });
        assert!(t.hear(with(heard(3.0, "A", "z"), &oooi)));
        let row = &t.report(4.0, 0.0, None).aircraft[0];
        assert_eq!(row.position, "12.3456 N  12.3456 E  35000 ft");
        assert_eq!(row.route, "ZZZZ>YYYY");
        // A new position replaces the old one, even without altitude and to the south-west.
        let second = position(-33.5, -70.25, None, ("", ""));
        assert!(t.hear(with(heard(5.0, "A", "w"), &second)));
        let row = &t.report(6.0, 0.0, None).aircraft[0];
        assert_eq!(row.position, "33.5000 S  70.2500 W");
        assert_eq!(row.route, "ZZZZ>YYYY");
    }

    #[test]
    fn a_duplicate_does_not_change_position_or_route() {
        let mut t = AircraftTable::default();
        let first = position(44.0, 10.0, None, ("ZZZZ", "YYYY"));
        assert!(t.hear(with(heard(1.0, "A", "x"), &first)));
        let other = position(45.0, 11.0, None, ("XXXX", "EDDM"));
        assert!(!t.hear(with(heard(2.0, "A", "x"), &other)));
        let row = &t.report(3.0, 0.0, None).aircraft[0];
        assert_eq!(
            (row.position.as_str(), row.route.as_str()),
            ("44.0000 N  10.0000 E", "ZZZZ>YYYY")
        );
    }

    #[test]
    fn a_repeated_waiting_block_counts_as_a_duplicate_of_a_known_aircraft() {
        let mut t = AircraftTable::default();
        // Unknown aircraft: nothing to count.
        t.repeat("A", 1.0);
        assert!(t.is_empty());
        assert_eq!((t.messages, t.duplicates), (0, 0));
        assert!(t.hear(heard(2.0, "A", "x")));
        t.repeat("A", 9.0);
        let report = t.report(10.0, 0.0, None);
        let row = &report.aircraft[0];
        assert_eq!((row.messages, row.duplicates), (1, 1));
        assert_eq!((report.messages, report.duplicates), (1, 1));
        // The age restarts from the retransmission, the text does not change.
        assert_eq!(row.age_s, 1.0);
        assert_eq!(row.text, "x");
    }

    #[test]
    fn row_without_flight_has_a_dash() {
        let mut t = AircraftTable::default();
        let mut h = heard(0.0, "A", "");
        h.flight = "";
        t.hear(h);
        let line = t.report(0.0, 0.0, None).aircraft[0].line();
        assert!(line.starts_with("A        -       H1"), "{line}");
        // Without route or position, dashes.
        assert!(line.contains("MHz  -          -  "), "{line}");
    }
}
