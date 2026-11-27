//! ADS-B in the app: when an aircraft deserves an events row and how it is shown in the table.
//! Logic only, without decoder or graphics.

use std::collections::HashMap;

pub use heterodyne_decoders::adsb::AircraftStatus;

/// A new position of the same aircraft goes into the events at most every so many seconds:
/// position messages come more than once per second per aircraft and would fill panel and log.
pub const POSITION_EVERY_S: f64 = 30.0;
/// After this many seconds without a frame an aircraft becomes [`AircraftStatus::Lost`] but
/// stays in the table.
pub const AIRCRAFT_TTL_S: f64 = 120.0;
/// How often the engine sends the table to the UI.
pub const REPORT_EVERY_S: f64 = 1.0;
/// Maximum rows in the table handed to the UI (the most recent ones).
pub const MAX_ROWS: usize = 64;

/// Decides which messages become events: new or changed callsign, position after a pause.
/// It only remembers the aircraft it is told to keep.
#[derive(Debug, Default)]
pub struct Announcer {
    seen: HashMap<u32, Seen>,
}

#[derive(Debug, Default)]
struct Seen {
    callsign: Option<String>,
    position_at: Option<f64>,
}

impl Announcer {
    /// True if the callsign is new for this aircraft or has changed.
    pub fn callsign(&mut self, icao: u32, callsign: &str) -> bool {
        let seen = self.seen.entry(icao).or_default();
        if seen.callsign.as_deref() == Some(callsign) {
            false
        } else {
            seen.callsign = Some(callsign.to_string());
            true
        }
    }

    /// True if for this aircraft there is no position row since [`POSITION_EVERY_S`].
    pub fn position(&mut self, icao: u32, now_s: f64) -> bool {
        let seen = self.seen.entry(icao).or_default();
        if seen
            .position_at
            .is_some_and(|at| now_s - at < POSITION_EVERY_S)
        {
            false
        } else {
            seen.position_at = Some(now_s);
            true
        }
    }

    #[cfg(test)]
    pub fn count(&self) -> usize {
        self.seen.len()
    }
}

/// An aircraft of the table.
#[derive(Debug, Clone, PartialEq)]
pub struct AircraftRow {
    /// Live or lost (kept as history after the TTL).
    pub status: AircraftStatus,
    pub icao: u32,
    pub callsign: Option<String>,
    pub altitude_ft: Option<i32>,
    pub squawk: Option<u16>,
    /// Latitude and longitude in degrees.
    pub position: Option<(f64, f64)>,
    pub speed_kt: Option<f64>,
    pub track_deg: Option<f64>,
    pub vertical_rate_fpm: Option<i32>,
    pub messages: u64,
    /// Seconds since the last message.
    pub age_s: f64,
    /// Distance from the receiving station in km, when both positions are known.
    pub distance_km: Option<f64>,
}

impl AircraftRow {
    /// Compact "last seen" label (`2s`, `1m 15s`).
    pub fn age_label(&self) -> String {
        let total = self.age_s.max(0.0).round() as u64;
        if total < 60 {
            format!("{total}s")
        } else {
            format!("{}m {}s", total / 60, total % 60)
        }
    }
}

/// State of the ADS-B decoding reported to the UI.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AdsbReport {
    /// The decoding is running in the engine.
    pub enabled: bool,
    /// Aircraft from the most recent.
    pub aircraft: Vec<AircraftRow>,
    /// Messages accepted since start-up.
    pub messages: u64,
    /// Of which corrected by one bit with the parity.
    pub corrected: u64,
    /// Of which recovered by flipping a weak bit.
    pub flipped: u64,
    /// Decoder computing time divided by the signal time: above 1 it cannot keep up.
    pub load: f32,
    /// Why it did not start, if it did not start.
    pub error: Option<String>,
    /// Position in use for the local reference: the configured one or the automatic estimate.
    pub effective_station: Option<(f64, f64)>,
}

impl AdsbReport {
    /// Table header.
    pub fn header(&self) -> String {
        match &self.error {
            Some(error) => format!("Aircraft · {error}"),
            None => format!(
                "Aircraft ({}) · messages {} · corrected {} · flipped {} · load {:.0}%",
                self.aircraft.len(),
                self.messages,
                self.corrected,
                self.flipped,
                self.load * 100.0
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn callsign_is_announced_once_and_again_when_it_changes() {
        let mut a = Announcer::default();
        assert!(a.callsign(0x300ABC, "AZA1234"));
        assert!(!a.callsign(0x300ABC, "AZA1234"));
        assert!(a.callsign(0x4CA2D1, "AZA1234"));
        assert!(a.callsign(0x300ABC, "AZA1235"));
    }

    #[test]
    fn position_is_announced_after_a_pause_per_aircraft() {
        let mut a = Announcer::default();
        assert!(a.position(1, 10.0));
        assert!(!a.position(1, 10.5));
        assert!(!a.position(1, 10.0 + POSITION_EVERY_S - 0.1));
        // Another aircraft is not touched.
        assert!(a.position(2, 10.5));
        assert!(a.position(1, 10.0 + POSITION_EVERY_S));
        // The reference time is that of the last row, not of the last message.
        assert!(!a.position(1, 10.0 + POSITION_EVERY_S + 1.0));
    }

    fn row() -> AircraftRow {
        AircraftRow {
            status: AircraftStatus::Live,
            icao: 0x300ABC,
            callsign: Some("AZA1234".into()),
            altitude_ft: Some(34950),
            squawk: Some(0o1234),
            position: Some((12.1026, 12.2043)),
            speed_kt: Some(450.2),
            track_deg: Some(135.0),
            vertical_rate_fpm: Some(-1024),
            messages: 8,
            age_s: 3.4,
            distance_km: Some(42.3),
        }
    }

    #[test]
    fn header_shows_counters_load_and_errors() {
        let report = AdsbReport {
            enabled: true,
            aircraft: vec![row(), row()],
            messages: 237,
            corrected: 23,
            flipped: 65,
            load: 0.234,
            error: None,
            effective_station: None,
        };
        assert_eq!(
            report.header(),
            "Aircraft (2) · messages 237 · corrected 23 · flipped 65 · load 23%"
        );
        let failed = AdsbReport {
            error: Some("ADS-B not started: out of band".into()),
            ..AdsbReport::default()
        };
        assert_eq!(failed.header(), "Aircraft · ADS-B not started: out of band");
    }
}
