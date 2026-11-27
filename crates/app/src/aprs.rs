//! APRS in the app: table of the heard stations, table of objects and items and
//! duplicate filter. Logic only, without decoder or graphics.
//!
//! An object or item has a position of its own, not of the sender: it goes in the objects
//! table, with the sender as the one reporting it, and never enters the station position.

use std::collections::HashMap;

/// The same content from the same station, heard again within these seconds (a digipeater
/// repeating it, or two different paths), is not a new event.
pub const DUPLICATE_WINDOW_S: f64 = 30.0;
/// A station not heard for this long leaves the table. APRS beacons range from a few
/// minutes to half an hour: an hour keeps them all.
pub const STATION_TTL_S: f64 = 3600.0;
/// How often the engine sends the table to the UI.
pub const REPORT_EVERY_S: f64 = 1.0;
/// Maximum rows in the table handed to the UI (the most recent ones).
pub const MAX_ROWS: usize = 64;

/// Object (`;`) or item (`)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ObjectKind {
    Object,
    Item,
}

impl ObjectKind {
    pub fn label(self) -> &'static str {
        match self {
            ObjectKind::Object => "object",
            ObjectKind::Item => "item",
        }
    }
}

/// An object or item contained in a packet.
#[derive(Debug, Clone, Copy)]
pub struct HeardObject<'a> {
    pub kind: ObjectKind,
    /// Name, without trailing spaces.
    pub name: &'a str,
    /// `false` if it is killed.
    pub live: bool,
    /// Position of the object (not that of the reporter).
    pub position: Option<(f64, f64)>,
    /// Position, time and comment (or the weather) as text.
    pub text: &'a str,
}

/// A heard packet, as much as the table needs.
#[derive(Debug, Clone, Copy, Default)]
pub struct Heard<'a> {
    pub now_s: f64,
    pub freq_hz: f64,
    /// Callsign of the sender, with SSID.
    pub source: &'a str,
    /// Full header `SOURCE>DEST,DIGI*`.
    pub header: &'a str,
    /// Raw information field: used to recognise duplicates.
    pub info: &'a [u8],
    /// Text row of the content.
    pub summary: &'a str,
    /// Position of the station itself: never that of an object or item.
    pub position: Option<(f64, f64)>,
    /// Whether the packet is an object or an item.
    pub object: Option<HeardObject<'a>>,
    /// Whether the packet is telemetry: values and bits as text.
    pub telemetry: Option<&'a str>,
}

#[derive(Debug)]
struct Station {
    header: String,
    summary: String,
    position: Option<(f64, f64)>,
    /// Last telemetry report.
    telemetry: Option<String>,
    freq_hz: f64,
    packets: u64,
    duplicates: u64,
    last_s: f64,
    /// Recent contents and when they were first heard.
    recent: Vec<(Vec<u8>, f64)>,
}

/// Key of an object: kind, name and who reports it (the same name from two senders is two
/// objects).
type ObjectKey = (ObjectKind, String, String);

#[derive(Debug)]
struct ObjectEntry {
    live: bool,
    position: Option<(f64, f64)>,
    text: String,
    freq_hz: f64,
    updates: u64,
    duplicates: u64,
    last_s: f64,
}

/// Stations heard from the active APRS channels.
#[derive(Debug, Default)]
pub struct StationTable {
    stations: HashMap<String, Station>,
    objects: HashMap<ObjectKey, ObjectEntry>,
    packets: u64,
    duplicates: u64,
}

impl StationTable {
    /// Records a packet. True if it is new (to be announced), false if it is a duplicate of one
    /// heard less than [`DUPLICATE_WINDOW_S`] ago: in that case it counts only as a duplicate
    /// and updates the last time the station was heard.
    pub fn hear(&mut self, heard: Heard) -> bool {
        let station = self
            .stations
            .entry(heard.source.to_string())
            .or_insert_with(|| Station {
                header: String::new(),
                summary: String::new(),
                position: None,
                telemetry: None,
                freq_hz: heard.freq_hz,
                packets: 0,
                duplicates: 0,
                last_s: heard.now_s,
                recent: Vec::new(),
            });
        station.last_s = heard.now_s;
        station
            .recent
            .retain(|(_, at)| heard.now_s - at < DUPLICATE_WINDOW_S);
        let duplicate = station
            .recent
            .iter()
            .any(|(info, _)| info.as_slice() == heard.info);
        if duplicate {
            station.duplicates += 1;
            self.duplicates += 1;
        } else {
            station.recent.push((heard.info.to_vec(), heard.now_s));
            station.header = heard.header.to_string();
            station.summary = heard.summary.to_string();
            station.freq_hz = heard.freq_hz;
            if heard.position.is_some() {
                station.position = heard.position;
            }
            if let Some(telemetry) = heard.telemetry {
                station.telemetry = Some(telemetry.to_string());
            }
            station.packets += 1;
            self.packets += 1;
        }
        if let Some(object) = heard.object {
            let key = (
                object.kind,
                object.name.to_string(),
                heard.source.to_string(),
            );
            if duplicate {
                // A repetition keeps the object alive and changes nothing else.
                if let Some(entry) = self.objects.get_mut(&key) {
                    entry.duplicates += 1;
                    entry.last_s = heard.now_s;
                }
            } else {
                let entry = self.objects.entry(key).or_insert_with(|| ObjectEntry {
                    live: object.live,
                    position: None,
                    text: String::new(),
                    freq_hz: heard.freq_hz,
                    updates: 0,
                    duplicates: 0,
                    last_s: heard.now_s,
                });
                entry.live = object.live;
                if object.position.is_some() {
                    entry.position = object.position;
                }
                entry.text = object.text.to_string();
                entry.freq_hz = heard.freq_hz;
                entry.updates += 1;
                entry.last_s = heard.now_s;
            }
        }
        !duplicate
    }

    /// Forgets stations and objects not heard for more than `ttl_s` seconds.
    pub fn prune(&mut self, now_s: f64, ttl_s: f64) {
        self.stations.retain(|_, s| now_s - s.last_s <= ttl_s);
        self.objects.retain(|_, o| now_s - o.last_s <= ttl_s);
    }

    pub fn clear(&mut self) {
        *self = StationTable::default();
    }

    pub fn is_empty(&self) -> bool {
        self.stations.is_empty()
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.stations.len()
    }

    /// Table for the UI: from the most recently heard station.
    pub fn report(&self, now_s: f64, load: f32, error: Option<String>) -> AprsReport {
        let mut stations: Vec<StationRow> = self
            .stations
            .iter()
            .map(|(call, s)| StationRow {
                call: call.clone(),
                header: s.header.clone(),
                summary: s.summary.clone(),
                position: s.position,
                telemetry: s.telemetry.clone(),
                freq_hz: s.freq_hz,
                packets: s.packets,
                duplicates: s.duplicates,
                age_s: (now_s - s.last_s).max(0.0),
            })
            .collect();
        stations.sort_by(|a, b| a.age_s.total_cmp(&b.age_s).then(a.call.cmp(&b.call)));
        stations.truncate(MAX_ROWS);
        let mut objects: Vec<ObjectRow> = self
            .objects
            .iter()
            .map(|((kind, name, reporter), o)| ObjectRow {
                kind: *kind,
                name: name.clone(),
                reporter: reporter.clone(),
                live: o.live,
                position: o.position,
                text: o.text.clone(),
                freq_hz: o.freq_hz,
                updates: o.updates,
                duplicates: o.duplicates,
                age_s: (now_s - o.last_s).max(0.0),
            })
            .collect();
        objects.sort_by(|a, b| {
            a.age_s
                .total_cmp(&b.age_s)
                .then_with(|| a.name.cmp(&b.name))
                .then_with(|| a.reporter.cmp(&b.reporter))
        });
        objects.truncate(MAX_ROWS);
        AprsReport {
            stations,
            objects,
            packets: self.packets,
            duplicates: self.duplicates,
            load,
            error,
        }
    }
}

/// A station of the table.
#[derive(Debug, Clone, PartialEq)]
pub struct StationRow {
    pub call: String,
    /// Header of the last new packet.
    pub header: String,
    /// Content of the last new packet.
    pub summary: String,
    /// Last known position, even if the last packet was a message.
    pub position: Option<(f64, f64)>,
    /// Last telemetry report (`#005  199 0 255 73 123  01101001`), even if the last
    /// packet was another one.
    pub telemetry: Option<String>,
    pub freq_hz: f64,
    pub packets: u64,
    pub duplicates: u64,
    /// Seconds since the last packet, duplicates included.
    pub age_s: f64,
}

impl StationRow {
    /// Row of the table; the content goes last because it is the long part. Telemetry goes
    /// before the content, except when it is the content itself.
    pub fn line(&self) -> String {
        let position = self
            .position
            .map_or("-".to_string(), |(lat, lon)| format!("{lat:.4}, {lon:.4}"));
        let telemetry = self
            .telemetry
            .as_ref()
            .filter(|_| !self.summary.starts_with("TELEMETRY"))
            .map_or(String::new(), |t| format!("  tlm {t}"));
        format!(
            "{:<9}  {} pkt  {:.0} s  {:.4} MHz  {position}{telemetry}  {}",
            self.call,
            self.packets,
            self.age_s,
            self.freq_hz / 1e6,
            self.summary
        )
    }
}

/// An object or item of the table: the position is its own, the sender is the reporter.
#[derive(Debug, Clone, PartialEq)]
pub struct ObjectRow {
    pub kind: ObjectKind,
    pub name: String,
    /// Callsign of the one transmitting it.
    pub reporter: String,
    /// `false` if the last packet killed it.
    pub live: bool,
    pub position: Option<(f64, f64)>,
    pub text: String,
    pub freq_hz: f64,
    /// New packets (duplicates excluded).
    pub updates: u64,
    pub duplicates: u64,
    /// Seconds since the last packet, duplicates included.
    pub age_s: f64,
}

impl ObjectRow {
    pub fn line(&self) -> String {
        let position = self
            .position
            .map_or("-".to_string(), |(lat, lon)| format!("{lat:.4}, {lon:.4}"));
        format!(
            "{:<9}  {}  {}  {position}  by {}  {:.0} s  {:.4} MHz  {}",
            self.name,
            self.kind.label(),
            if self.live { "alive" } else { "killed" },
            self.reporter,
            self.age_s,
            self.freq_hz / 1e6,
            self.text
        )
    }
}

/// State of the APRS decoding reported to the UI.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AprsReport {
    /// Stations from the most recent.
    pub stations: Vec<StationRow>,
    /// Objects and items from the most recent.
    pub objects: Vec<ObjectRow>,
    /// New packets since start-up (duplicates excluded).
    pub packets: u64,
    pub duplicates: u64,
    /// Decoder computing time divided by the signal time, summed over the channels.
    pub load: f32,
    /// Why a channel did not start, if it did not start.
    pub error: Option<String>,
}

impl AprsReport {
    /// Table header.
    pub fn header(&self) -> String {
        let mut text = format!(
            "Stations ({})   packets {}   duplicates {}   load {:.0}%",
            self.stations.len(),
            self.packets,
            self.duplicates,
            self.load * 100.0
        );
        if let Some(error) = &self.error {
            text.push_str("   ");
            text.push_str(error);
        }
        text
    }

    /// Header of the objects table.
    pub fn objects_header(&self) -> String {
        let live = self.objects.iter().filter(|o| o.live).count();
        format!("Objects ({})   alive {live}", self.objects.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heard<'a>(now_s: f64, source: &'a str, info: &'a [u8]) -> Heard<'a> {
        Heard {
            now_s,
            freq_hz: 144_800_000.0,
            source,
            header: "IW1ABC-9>APRS,WIDE1-1*",
            info,
            summary: "STATUS  ciao",
            ..Heard::default()
        }
    }

    fn object<'a>(
        now_s: f64,
        reporter: &'a str,
        info: &'a [u8],
        name: &'a str,
        live: bool,
        position: Option<(f64, f64)>,
    ) -> Heard<'a> {
        Heard {
            summary: "OBJECT  x",
            object: Some(HeardObject {
                kind: ObjectKind::Object,
                name,
                live,
                position,
                text: "12.0000, 12.0000  /o",
            }),
            ..heard(now_s, reporter, info)
        }
    }

    #[test]
    fn same_content_within_the_window_is_a_duplicate() {
        let mut t = StationTable::default();
        assert!(t.hear(heard(10.0, "IW1ABC-9", b">uno")));
        assert!(!t.hear(heard(12.0, "IW1ABC-9", b">uno")));
        assert!(!t.hear(heard(10.0 + DUPLICATE_WINDOW_S - 0.1, "IW1ABC-9", b">uno")));
        // Different content or another station is new.
        assert!(t.hear(heard(13.0, "IW1ABC-9", b">due")));
        assert!(t.hear(heard(13.0, "IK2DEF-7", b">uno")));
        assert_eq!((t.packets, t.duplicates), (3, 2));
    }

    #[test]
    fn content_is_new_again_after_the_window() {
        let mut t = StationTable::default();
        assert!(t.hear(heard(10.0, "A", b">x")));
        assert!(t.hear(heard(10.0 + DUPLICATE_WINDOW_S, "A", b">x")));
        // The window starts at the first hearing: two repetitions do not extend it.
        let mut t = StationTable::default();
        assert!(t.hear(heard(0.0, "A", b">x")));
        assert!(!t.hear(heard(20.0, "A", b">x")));
        assert!(t.hear(heard(31.0, "A", b">x")));
    }

    #[test]
    fn duplicates_refresh_the_age_but_not_the_content() {
        let mut t = StationTable::default();
        let mut first = heard(10.0, "A", b">x");
        first.summary = "first";
        t.hear(first);
        let mut dup = heard(15.0, "A", b">x");
        dup.summary = "second";
        assert!(!t.hear(dup));
        let report = t.report(20.0, 0.0, None);
        let row = &report.stations[0];
        assert_eq!(
            (row.packets, row.duplicates, row.summary.as_str()),
            (1, 1, "first")
        );
        assert_eq!(row.age_s, 5.0);
    }

    #[test]
    fn position_is_kept_when_a_later_packet_has_none() {
        let mut t = StationTable::default();
        let mut pos = heard(1.0, "A", b"!pos");
        pos.position = Some((12.34, 12.34));
        t.hear(pos);
        t.hear(heard(2.0, "A", b">stato"));
        let report = t.report(3.0, 0.0, None);
        assert_eq!(report.stations[0].position, Some((12.34, 12.34)));
        assert_eq!(report.stations[0].summary, "STATUS  ciao");
    }

    #[test]
    fn report_lists_the_most_recent_first_and_caps_the_rows() {
        let mut t = StationTable::default();
        for i in 0..MAX_ROWS + 6 {
            t.hear(heard(i as f64, &format!("S{i:03}"), b">x"));
        }
        let report = t.report(1000.0, 0.0, None);
        assert_eq!(report.stations.len(), MAX_ROWS);
        assert_eq!(report.stations[0].call, format!("S{:03}", MAX_ROWS + 5));
        assert!(report.stations.windows(2).all(|w| w[0].age_s <= w[1].age_s));
    }

    #[test]
    fn old_stations_are_pruned() {
        let mut t = StationTable::default();
        t.hear(heard(0.0, "OLD", b">x"));
        t.hear(heard(STATION_TTL_S, "NEW", b">x"));
        t.prune(STATION_TTL_S + 1.0, STATION_TTL_S);
        assert_eq!(t.len(), 1);
        assert_eq!(
            t.report(STATION_TTL_S + 1.0, 0.0, None).stations[0].call,
            "NEW"
        );
    }

    #[test]
    fn row_line_and_header() {
        let row = StationRow {
            call: "IW1ABC-9".into(),
            header: "IW1ABC-9>APRS".into(),
            summary: "POS  12.34000, 12.34000  />".into(),
            position: Some((12.34, 12.34)),
            telemetry: None,
            freq_hz: 144_800_000.0,
            packets: 3,
            duplicates: 1,
            age_s: 4.6,
        };
        assert_eq!(
            row.line(),
            "IW1ABC-9   3 pkt  5 s  144.8000 MHz  12.3400, 12.3400  POS  12.34000, 12.34000  />"
        );
        let report = AprsReport {
            stations: vec![row.clone(), row],
            objects: Vec::new(),
            packets: 6,
            duplicates: 2,
            load: 0.031,
            error: Some("APRS not started: out of band".into()),
        };
        assert_eq!(
            report.header(),
            "Stations (2)   packets 6   duplicates 2   load 3%   APRS not started: out of band"
        );
    }

    #[test]
    fn row_without_position_has_a_dash() {
        let mut t = StationTable::default();
        t.hear(heard(0.0, "A", b">x"));
        let line = t.report(0.0, 0.0, None).stations[0].line();
        assert!(line.contains("MHz  -  STATUS"), "{line}");
    }

    #[test]
    fn an_object_has_its_own_position_and_never_gives_one_to_the_reporter() {
        let mut t = StationTable::default();
        assert!(t.hear(object(
            1.0,
            "IW1ABC-9",
            b";uno",
            "POSTO PC",
            true,
            Some((12.3, 12.34))
        )));
        let report = t.report(2.0, 0.0, None);
        assert_eq!(report.stations.len(), 1);
        assert_eq!(report.stations[0].position, None);
        assert_eq!(report.objects.len(), 1);
        let o = &report.objects[0];
        assert_eq!(
            (o.name.as_str(), o.reporter.as_str()),
            ("POSTO PC", "IW1ABC-9")
        );
        assert_eq!(o.position, Some((12.3, 12.34)));
        assert_eq!(
            o.line(),
            "POSTO PC   object  alive  12.3000, 12.3400  by IW1ABC-9  1 s  144.8000 MHz  12.0000, 12.0000  /o"
        );
        // The station's own position stays its own and does not change that of the object.
        let mut own = heard(3.0, "IW1ABC-9", b"!pos");
        own.position = Some((12.0, 12.0));
        t.hear(own);
        let report = t.report(4.0, 0.0, None);
        assert_eq!(report.stations[0].position, Some((12.0, 12.0)));
        assert_eq!(report.objects[0].position, Some((12.3, 12.34)));
    }

    #[test]
    fn objects_are_keyed_by_kind_name_and_reporter() {
        let mut t = StationTable::default();
        t.hear(object(1.0, "A", b";1", "X", true, Some((1.0, 2.0))));
        t.hear(object(1.0, "B", b";2", "X", true, Some((3.0, 4.0))));
        let mut item = object(1.0, "A", b")3", "X", true, Some((5.0, 6.0)));
        item.object.as_mut().unwrap().kind = ObjectKind::Item;
        t.hear(item);
        assert_eq!(t.report(2.0, 0.0, None).objects.len(), 3);
        // The same object from the same sender is updated.
        t.hear(object(5.0, "A", b";4", "X", true, Some((1.5, 2.5))));
        let report = t.report(6.0, 0.0, None);
        assert_eq!(report.objects.len(), 3);
        let a = report
            .objects
            .iter()
            .find(|o| o.reporter == "A" && o.kind == ObjectKind::Object)
            .unwrap();
        assert_eq!((a.updates, a.position), (2, Some((1.5, 2.5))));
    }

    #[test]
    fn a_killed_object_stays_listed_as_cancelled_and_can_come_back() {
        let mut t = StationTable::default();
        t.hear(object(1.0, "A", b";1", "X", true, Some((1.0, 2.0))));
        t.hear(object(2.0, "A", b";2", "X", false, Some((1.0, 2.0))));
        let report = t.report(3.0, 0.0, None);
        assert!(!report.objects[0].live);
        assert!(report.objects[0].line().contains("killed"));
        assert_eq!(report.objects_header(), "Objects (1)   alive 0");
        t.hear(object(4.0, "A", b";3", "X", true, None));
        let report = t.report(5.0, 0.0, None);
        // Without a position in the packet the last known one remains.
        assert!(report.objects[0].live);
        assert_eq!(report.objects[0].position, Some((1.0, 2.0)));
        assert_eq!(report.objects_header(), "Objects (1)   alive 1");
    }

    #[test]
    fn a_duplicate_object_keeps_it_alive_without_an_update() {
        let mut t = StationTable::default();
        assert!(t.hear(object(1.0, "A", b";1", "X", true, Some((1.0, 2.0)))));
        assert!(!t.hear(object(9.0, "A", b";1", "X", false, Some((7.0, 8.0)))));
        let report = t.report(10.0, 0.0, None);
        let o = &report.objects[0];
        // The duplicate changes neither state nor position: it only updates the age.
        assert_eq!(
            (o.updates, o.duplicates, o.live, o.position, o.age_s),
            (1, 1, true, Some((1.0, 2.0)), 1.0)
        );
    }

    #[test]
    fn old_objects_are_pruned_and_clear_empties_everything() {
        let mut t = StationTable::default();
        t.hear(object(0.0, "A", b";1", "OLD", true, None));
        t.hear(object(STATION_TTL_S, "A", b";2", "NEW", true, None));
        t.prune(STATION_TTL_S + 1.0, STATION_TTL_S);
        let report = t.report(STATION_TTL_S + 1.0, 0.0, None);
        assert_eq!(report.objects.len(), 1);
        assert_eq!(report.objects[0].name, "NEW");
        t.clear();
        assert!(t.is_empty() && t.report(0.0, 0.0, None).objects.is_empty());
    }

    #[test]
    fn telemetry_is_kept_after_later_packets_and_not_repeated_in_the_line() {
        let mut t = StationTable::default();
        let mut tlm = heard(1.0, "A", b"T#005");
        tlm.summary = "TELEMETRY  #005  199 - 255";
        tlm.telemetry = Some("#005  199 - 255");
        t.hear(tlm);
        let line = t.report(2.0, 0.0, None).stations[0].line();
        assert_eq!(line.matches("199 - 255").count(), 1, "{line}");
        t.hear(heard(3.0, "A", b">stato"));
        let line = t.report(4.0, 0.0, None).stations[0].line();
        assert!(line.contains("tlm #005  199 - 255  STATUS  ciao"), "{line}");
    }
}
