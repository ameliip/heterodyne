//! List of the received aircraft, with the most recent state of each.

use std::collections::BTreeMap;

use super::cpr::{self, Cpr};
use super::message::{Content, Frame, Parity, Speed};

/// An aircraft stays "known" (and its messages with the address in the parity are accepted)
/// for this long since the last pure-parity message.
pub const KNOWN_FOR_S: f64 = 60.0;
/// Maximum time gap between the even and odd messages of the global decoding.
const PAIR_WINDOW_S: f64 = 10.0;
/// A position serves as a reference for local decoding for this long.
const LOCAL_REF_S: f64 = 60.0;
/// Maximum jump between two successive positions, beyond which the new one is discarded.
const MAX_JUMP_KM: f64 = 50.0;
/// Radius beyond which a local fix relative to the station is considered a false one.
const MAX_STATION_KM: f64 = 450.0;

/// Whether an aircraft is still being heard or has gone quiet.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum AircraftStatus {
    /// At least one frame arrived within the last TTL.
    #[default]
    Live,
    /// No frames for longer than the TTL: kept in the table as history.
    Lost,
}

/// State of an aircraft.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Aircraft {
    pub icao: u32,
    pub callsign: Option<String>,
    pub altitude_ft: Option<i32>,
    pub squawk: Option<u16>,
    /// Latitude and longitude in degrees.
    pub position: Option<(f64, f64)>,
    pub position_at: f64,
    pub ground_speed_kt: Option<f64>,
    pub track_deg: Option<f64>,
    pub vertical_rate_fpm: Option<i32>,
    pub messages: u64,
    pub first_seen: f64,
    pub last_seen: f64,
    /// Live while frames keep arriving, lost once the TTL expires.
    pub status: AircraftStatus,
    /// Last pure-parity message (DF11, 17, 18).
    pub confirmed_at: Option<f64>,
    even: Option<(Cpr, f64)>,
    odd: Option<(Cpr, f64)>,
}

impl Aircraft {
    /// Updates the CPR messages and returns the position together with whether it comes from a
    /// global decoding (even-odd pair). Order of attempts: recent aircraft position,
    /// global pair, receiving station position.
    fn position_update(
        &mut self,
        cpr: Cpr,
        now: f64,
        reference: Option<(f64, f64)>,
    ) -> Option<((f64, f64), bool)> {
        if cpr.odd {
            self.odd = Some((cpr, now));
        } else {
            self.even = Some((cpr, now));
        }
        let recent = match self.position {
            Some((lat, lon)) if now - self.position_at <= LOCAL_REF_S => {
                let p = cpr::local(cpr, lat, lon);
                (cpr::distance_km(p, (lat, lon)) <= MAX_JUMP_KM).then_some((p, false))
            }
            _ => None,
        };
        let fix = recent.or_else(|| {
            let global = match (self.even, self.odd) {
                (Some((e, te)), Some((o, to))) if (te - to).abs() <= PAIR_WINDOW_S => {
                    cpr::global(e, o, cpr.odd)
                }
                _ => None,
            };
            if let Some(p) = global {
                return Some((p, true));
            }
            reference.and_then(|(lat, lon)| {
                let p = cpr::local(cpr, lat, lon);
                (cpr::distance_km((lat, lon), p) <= MAX_STATION_KM).then_some((p, false))
            })
        })?;
        self.position = Some(fix.0);
        self.position_at = now;
        Some(fix)
    }
}

/// All the received aircraft.
#[derive(Debug, Default)]
pub struct Tracker {
    aircraft: BTreeMap<u32, Aircraft>,
    /// Station position given by the user (config or manual entry).
    reference_position: Option<(f64, f64)>,
    /// Incremental mean of the global fixes: fallback anchor when the station is unknown.
    estimated_position: Option<(f64, f64)>,
    /// Number of global fixes averaged so far.
    global_fixes: u64,
}

impl Tracker {
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets (or clears) the position of the receiving station.
    pub fn set_reference_position(&mut self, pos: Option<(f64, f64)>) {
        self.reference_position = pos;
    }

    /// Position used for local decoding: the configured one, otherwise the one estimated
    /// from global fixes.
    pub fn effective_reference(&self) -> Option<(f64, f64)> {
        self.reference_position.or(self.estimated_position)
    }

    /// Incremental mean of the validated global fixes.
    fn note_global_fix(&mut self, pos: (f64, f64)) {
        self.global_fixes += 1;
        let n = self.global_fixes as f64;
        self.estimated_position = Some(match self.estimated_position {
            Some((lat, lon)) => (lat + (pos.0 - lat) / n, lon + (pos.1 - lon) / n),
            None => pos,
        });
    }

    /// The address belongs to an aircraft confirmed recently (see [`KNOWN_FOR_S`]).
    pub fn is_known(&self, icao: u32, now: f64) -> bool {
        self.aircraft
            .get(&icao)
            .and_then(|a| a.confirmed_at)
            .is_some_and(|t| now - t <= KNOWN_FOR_S)
    }

    /// Updates the aircraft of the message; returns the position if this message produced
    /// one.
    pub fn update(&mut self, frame: &Frame, content: &Content, now: f64) -> Option<(f64, f64)> {
        let reference = self.effective_reference();
        let (position, global) = {
            let a = self.aircraft.entry(frame.icao).or_insert_with(|| Aircraft {
                icao: frame.icao,
                first_seen: now,
                ..Aircraft::default()
            });
            a.messages += 1;
            a.last_seen = now;
            a.status = AircraftStatus::Live;
            if frame.parity != Parity::Address {
                a.confirmed_at = Some(now);
            }
            match content {
                Content::Identification { callsign, .. } => {
                    a.callsign = Some(callsign.clone());
                    (None, false)
                }
                Content::Altitude { altitude_ft } => {
                    if altitude_ft.is_some() {
                        a.altitude_ft = *altitude_ft;
                    }
                    (None, false)
                }
                Content::Squawk { squawk } | Content::Status { squawk, .. } => {
                    a.squawk = Some(*squawk);
                    (None, false)
                }
                Content::AirbornePosition {
                    altitude_ft,
                    gnss,
                    cpr,
                } => {
                    if altitude_ft.is_some() && !gnss {
                        a.altitude_ft = *altitude_ft;
                    }
                    match a.position_update(*cpr, now, reference) {
                        Some((p, global)) => (Some(p), global),
                        None => (None, false),
                    }
                }
                Content::Velocity {
                    speed,
                    vertical_rate_fpm,
                } => {
                    if let Some(Speed::Ground { knots, track_deg }) = speed {
                        a.ground_speed_kt = Some(*knots);
                        a.track_deg = Some(*track_deg);
                    }
                    if vertical_rate_fpm.is_some() {
                        a.vertical_rate_fpm = *vertical_rate_fpm;
                    }
                    (None, false)
                }
                Content::AllCall { .. }
                | Content::SurfacePosition { .. }
                | Content::Other { .. } => (None, false),
            }
        };
        if global && let Some(p) = position {
            self.note_global_fix(p);
        }
        position
    }

    pub fn get(&self, icao: u32) -> Option<&Aircraft> {
        self.aircraft.get(&icao)
    }

    /// Aircraft in address order.
    pub fn aircraft(&self) -> impl Iterator<Item = &Aircraft> {
        self.aircraft.values()
    }

    /// Marks as lost the aircraft not heard for more than `max_age_s`, keeping them in the
    /// table. A new frame sets them back to live in [`Self::update`].
    pub fn mark_stale(&mut self, now: f64, max_age_s: f64) {
        for aircraft in self.aircraft.values_mut() {
            if now - aircraft.last_seen > max_age_s {
                aircraft.status = AircraftStatus::Lost;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Pair used by the CPR tests too: 52.2572° N 3.9194° E.
    const EVEN: Cpr = Cpr {
        odd: false,
        lat: 93_000,
        lon: 51_372,
    };
    const ODD: Cpr = Cpr {
        odd: true,
        lat: 74_158,
        lon: 50_194,
    };

    fn frame(icao: u32) -> Frame {
        Frame {
            bytes: [0; 14],
            bits: 112,
            df: 17,
            icao,
            parity: Parity::Crc,
        }
    }

    fn airborne(cpr: Cpr) -> Content {
        Content::AirbornePosition {
            altitude_ft: Some(35_000),
            gnss: false,
            cpr,
        }
    }

    #[test]
    fn a_single_frame_decodes_with_the_station_reference() {
        let mut tracker = Tracker::new();
        assert_eq!(tracker.effective_reference(), None);
        assert_eq!(tracker.update(&frame(1), &airborne(EVEN), 0.0), None);

        tracker.set_reference_position(Some((52.258, 3.918)));
        assert_eq!(tracker.effective_reference(), Some((52.258, 3.918)));
        let (lat, lon) = tracker.update(&frame(1), &airborne(EVEN), 1.0).unwrap();
        assert!((lat - 52.2572).abs() < 1e-4, "{lat}");
        assert!((lon - 3.9194).abs() < 1e-4, "{lon}");
        let aircraft = tracker.get(1).unwrap();
        assert_eq!(aircraft.position, Some((lat, lon)));
    }

    #[test]
    fn a_global_fix_feeds_the_automatic_station_estimate() {
        let mut tracker = Tracker::new();
        assert_eq!(tracker.effective_reference(), None);
        tracker.update(&frame(7), &airborne(EVEN), 10.0);
        let fix = tracker.update(&frame(7), &airborne(ODD), 10.4).unwrap();
        assert!(cpr::distance_km(fix, (52.26, 3.919)) < 2.0, "{fix:?}");

        // With a single global fix the estimate coincides with the fix itself.
        let estimate = tracker.effective_reference().unwrap();
        assert!(cpr::distance_km(estimate, fix) < 1e-9, "{estimate:?}");

        // The manual position takes precedence over the estimate, which remains available.
        tracker.set_reference_position(Some((0.0, 0.0)));
        assert_eq!(tracker.effective_reference(), Some((0.0, 0.0)));
        tracker.set_reference_position(None);
        assert_eq!(tracker.effective_reference(), Some(estimate));
    }
}
