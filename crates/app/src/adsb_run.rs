//! ADS-B in the engine: wideband receiver, events and aircraft table.
//! It depends neither on graphics nor on audio: it is tested with the `adsb` preset.

use heterodyne_core::Cf32;
use heterodyne_decoders::adsb::{
    ADSB_FREQ_HZ, AdsbReceiver, Content as AdsbContent, Parity, Received as AdsbReceived,
    distance_km,
};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::adsb::{AIRCRAFT_TTL_S, AdsbReport, AircraftRow, Announcer, MAX_ROWS};
use crate::events::Event;

fn now_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// ADS-B decoding running on the wideband signal.
pub struct AdsbRun {
    rx: AdsbReceiver,
    announcer: Announcer,
    sample_rate: f64,
    /// Samples delivered to the receiver: it gives the signal time.
    samples: u64,
    /// Time spent decoding, in seconds.
    busy_s: f64,
    /// Signal instant of the last pruning of old aircraft.
    pruned_at_s: f64,
}

/// The demodulator looks at the whole band: 1090 MHz must fit there, with half a megahertz of
/// margin for the signal itself.
pub fn adsb_in_band(sample_rate: f64, center_freq: f64) -> bool {
    (center_freq - ADSB_FREQ_HZ).abs() <= sample_rate / 2.0 - 0.5e6
}

impl AdsbRun {
    pub fn start(
        sample_rate: f64,
        center_freq: f64,
        station: Option<(f64, f64)>,
    ) -> Result<AdsbRun, String> {
        if !adsb_in_band(sample_rate, center_freq) {
            return Err(format!(
                "ADS-B not started: 1090 MHz is out of band (center {:.1} MHz, {:.1} MS/s)",
                center_freq / 1e6,
                sample_rate / 1e6
            ));
        }
        let mut rx =
            AdsbReceiver::new(sample_rate).map_err(|e| format!("ADS-B not started: {e}"))?;
        rx.set_reference_position(station);
        Ok(AdsbRun {
            rx,
            announcer: Announcer::default(),
            sample_rate,
            samples: 0,
            busy_s: 0.0,
            pruned_at_s: 0.0,
        })
    }

    /// Updates the receiver station position at runtime.
    pub fn set_reference_position(&mut self, pos: Option<(f64, f64)>) {
        self.rx.set_reference_position(pos);
    }

    fn now_s(&self) -> f64 {
        self.samples as f64 / self.sample_rate
    }

    /// Processes a wideband block and delivers the due events.
    pub fn process(
        &mut self,
        block: &[Cf32],
        scratch: &mut Vec<AdsbReceived>,
        out: &mut Vec<Event>,
    ) {
        let started = Instant::now();
        scratch.clear();
        self.rx.process(block, scratch);
        self.samples += block.len() as u64;
        for received in scratch.drain(..) {
            out.extend(self.event(&received));
        }
        self.busy_s += started.elapsed().as_secs_f64();
        let now = self.now_s();
        if now - self.pruned_at_s >= 10.0 {
            self.pruned_at_s = now;
            self.rx.tracker_mut().mark_stale(now, AIRCRAFT_TTL_S);
        }
    }

    /// One event row for a new callsign or for a position after a pause; the other messages
    /// go into the table only.
    fn event(&mut self, received: &AdsbReceived) -> Option<Event> {
        let icao = received.frame.icao;
        let at_s = received.at_s;
        let text = match &received.content {
            AdsbContent::Identification { callsign, .. }
                if self.announcer.callsign(icao, callsign) =>
            {
                received.content.to_string()
            }
            _ => {
                let (lat, lon) = received.position?;
                if !self.announcer.position(icao, at_s) {
                    return None;
                }
                let altitude = self
                    .rx
                    .tracker()
                    .get(icao)
                    .and_then(|a| a.altitude_ft)
                    .map_or("alt ?".to_string(), |a| format!("{a} ft"));
                format!("POS  {altitude}  {lat:.4}, {lon:.4}")
            }
        };
        let callsign = self
            .rx
            .tracker()
            .get(icao)
            .and_then(|a| a.callsign.clone())
            .map_or(String::new(), |c| format!("  {c}"));
        let mut notes = Vec::new();
        if matches!(received.frame.parity, Parity::Corrected(_)) {
            notes.push("1 bit corrected");
        }
        if received.flipped.is_some() {
            notes.push("1 weak bit flipped");
        }
        Some(Event {
            unix_s: now_s(),
            freq_hz: ADSB_FREQ_HZ,
            protocol: "ADS-B",
            detail: format!("{icao:06X}{callsign}"),
            text,
            content: String::new(),
            notes: notes.join(", "),
        })
    }

    pub fn report(&self) -> AdsbReport {
        let now = self.now_s();
        let effective_station = self.rx.effective_reference();
        let mut aircraft: Vec<AircraftRow> = self
            .rx
            .tracker()
            .aircraft()
            .map(|a| AircraftRow {
                status: a.status,
                icao: a.icao,
                callsign: a.callsign.clone(),
                altitude_ft: a.altitude_ft,
                squawk: a.squawk,
                position: a.position,
                speed_kt: a.ground_speed_kt,
                track_deg: a.track_deg,
                vertical_rate_fpm: a.vertical_rate_fpm,
                messages: a.messages,
                age_s: (now - a.last_seen).max(0.0),
                distance_km: match (a.position, effective_station) {
                    (Some(pos), Some(station)) => Some(distance_km(pos, station)),
                    _ => None,
                },
            })
            .collect();
        // Live aircraft first, then the lost history; oldest last within each group.
        aircraft.sort_by(|a, b| {
            a.status
                .cmp(&b.status)
                .then_with(|| a.age_s.total_cmp(&b.age_s))
        });
        aircraft.truncate(MAX_ROWS);
        AdsbReport {
            enabled: true,
            aircraft,
            messages: self.rx.messages(),
            corrected: self.rx.corrected,
            flipped: self.rx.flipped,
            load: if now > 0.0 {
                (self.busy_s / now) as f32
            } else {
                0.0
            },
            error: None,
            effective_station,
        }
    }
}

/// Brings the ADS-B decoding in line with the request and with the received band. With
/// `restart` it starts over (centre change). An error stays in `error` until the decoding
/// starts or is turned off.
pub fn sync_adsb(
    run: &mut Option<AdsbRun>,
    error: &mut Option<String>,
    wanted: bool,
    restart: bool,
    sample_rate: f64,
    center_freq: f64,
    station: Option<(f64, f64)>,
) {
    if restart || !wanted {
        *run = None;
    }
    *error = None;
    if wanted && run.is_none() {
        match AdsbRun::start(sample_rate, center_freq, station) {
            Ok(started) => *run = Some(started),
            Err(e) => *error = Some(e),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    /// Runs the `adsb` preset in blocks of the app size (1/40 of a second).
    fn run_preset() -> (AdsbRun, Vec<Event>) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("adsb").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut run = AdsbRun::start(fs, 1_090_000_000.0, None).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let (mut scratch, mut events) = (Vec::new(), Vec::new());
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.process(&block[..n], &mut scratch, &mut events);
        }
        (run, events)
    }

    #[test]
    fn preset_gives_one_event_per_new_callsign_and_per_first_position() {
        let (_, events) = run_preset();
        let lines: Vec<String> = events
            .iter()
            .map(|e| e.detail.clone() + " | " + &e.text)
            .collect();
        let idents: Vec<_> = lines.iter().filter(|l| l.contains("IDENT")).collect();
        assert_eq!(idents.len(), 2, "{lines:#?}");
        assert!(
            idents
                .iter()
                .any(|l| l.contains("300ABC") && l.contains("AZA1234"))
        );
        assert!(
            idents
                .iter()
                .any(|l| l.contains("4CA2D1") && l.contains("RYR56XK"))
        );
        // One position per aircraft (the preset lasts 0.4 s: no second rows) and after the
        // callsign, therefore with the callsign in the details.
        let positions: Vec<_> = events
            .iter()
            .filter(|e| e.text.starts_with("POS"))
            .collect();
        assert_eq!(positions.len(), 2, "{lines:#?}");
        let strong = positions
            .iter()
            .find(|e| e.detail.starts_with("300ABC"))
            .unwrap();
        assert!(strong.detail.contains("AZA1234"));
        assert!(strong.text.contains("12.10"), "{}", strong.text);
        assert!(
            events
                .iter()
                .all(|e| e.protocol == "ADS-B" && e.freq_hz == ADSB_FREQ_HZ)
        );
    }

    #[test]
    fn report_has_both_aircraft_the_counters_and_the_load() {
        let (run, _) = run_preset();
        let report = run.report();
        assert!(report.enabled && report.error.is_none());
        assert_eq!(report.messages, 13);
        assert_eq!(report.aircraft.len(), 2);
        let strong = report.aircraft.iter().find(|a| a.icao == 0x300ABC).unwrap();
        assert_eq!(strong.callsign.as_deref(), Some("AZA1234"));
        assert_eq!(strong.altitude_ft, Some(34950));
        assert_eq!(strong.speed_kt.map(f64::round), Some(450.0));
        assert!(strong.position.is_some());
        // From the most recent.
        assert!(report.aircraft[0].age_s <= report.aircraft[1].age_s);
        assert!(report.load > 0.0 && report.load < 1.0, "{}", report.load);
    }

    #[test]
    fn old_aircraft_are_marked_lost_after_the_ttl() {
        let (mut run, _) = run_preset();
        assert_eq!(run.report().aircraft.len(), 2);
        // The signal clock moves past AIRCRAFT_TTL_S plus one stale check (every 10 s).
        run.samples += ((AIRCRAFT_TTL_S + 20.0) * run.sample_rate) as u64;
        let (mut scratch, mut events) = (Vec::new(), Vec::new());
        run.process(&vec![Cf32::default(); 60_000], &mut scratch, &mut events);
        let report = run.report();
        assert_eq!(report.aircraft.len(), 2);
        assert!(
            report
                .aircraft
                .iter()
                .all(|a| a.status == crate::adsb::AircraftStatus::Lost)
        );
        // The announcer keeps their callsigns, so a returning aircraft is not announced twice.
        assert_eq!(run.announcer.count(), 2);
    }

    #[test]
    fn band_check_needs_1090_mhz_with_margin() {
        assert!(adsb_in_band(2.4e6, 1_090e6));
        assert!(adsb_in_band(2.4e6, 1_090.5e6));
        assert!(!adsb_in_band(2.4e6, 1_091e6));
        assert!(!adsb_in_band(2.4e6, 89.9e6));
    }

    #[test]
    fn sync_starts_restarts_and_reports_errors() {
        let (mut run, mut error) = (None, None);
        sync_adsb(&mut run, &mut error, true, false, 2.4e6, 1_090e6, None);
        assert!(run.is_some() && error.is_none());
        // Centre moved elsewhere: it stops with a readable error.
        sync_adsb(&mut run, &mut error, true, true, 2.4e6, 100e6, None);
        assert!(run.is_none());
        assert!(error.as_deref().unwrap().contains("out of band"));
        // Back to 1090: it restarts and the error disappears.
        sync_adsb(&mut run, &mut error, true, true, 2.4e6, 1_090e6, None);
        assert!(run.is_some() && error.is_none());
        // Off: no receiver, no error.
        sync_adsb(&mut run, &mut error, false, false, 2.4e6, 1_090e6, None);
        assert!(run.is_none() && error.is_none());
        // Below 2 MS/s the demodulator refuses.
        sync_adsb(&mut run, &mut error, true, false, 1.024e6, 1_090e6, None);
        assert!(run.is_none() && error.is_some());
    }
}
