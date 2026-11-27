//! APRS in the engine: one AFSK receiver per VFO that asks for it, events and table.
//! It depends neither on graphics nor on audio: it is tested with the `aprs` preset.

use heterodyne_core::Cf32;
use heterodyne_decoders::aprs::{AprsReceiver, Content, Packet};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::aprs::{Heard, HeardObject, ObjectKind, StationTable};
use crate::events::Event;

fn unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// APRS decoding running on a VFO channel.
pub struct AprsRun {
    rx: AprsReceiver,
    /// Offset from the centre at which it was built.
    offset_hz: f64,
    sample_rate: f64,
    /// Samples delivered to the receiver: it gives the signal time.
    samples: u64,
    /// Time spent decoding, in seconds.
    busy_s: f64,
}

impl AprsRun {
    pub fn start(sample_rate: f64, offset_hz: f64) -> Result<AprsRun, String> {
        let rx = AprsReceiver::standard(sample_rate, offset_hz)
            .map_err(|e| format!("APRS not started: {e}"))?;
        Ok(AprsRun {
            rx,
            offset_hz,
            sample_rate,
            samples: 0,
            busy_s: 0.0,
        })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// Computing time divided by signal time.
    pub fn load(&self) -> f32 {
        if self.samples == 0 {
            0.0
        } else {
            (self.busy_s / (self.samples as f64 / self.sample_rate)) as f32
        }
    }

    /// Processes a wideband block: the new packets go into `out` as events, all of them
    /// (duplicates included) into the table. `now_s` is the table clock.
    pub fn process(
        &mut self,
        block: &[Cf32],
        center_freq: f64,
        now_s: f64,
        scratch: &mut Vec<Packet>,
        table: &mut StationTable,
        out: &mut Vec<Event>,
    ) {
        let started = Instant::now();
        scratch.clear();
        self.rx.process(block, scratch);
        self.samples += block.len() as u64;
        let freq_hz = center_freq + self.offset_hz;
        for packet in scratch.drain(..) {
            out.extend(announce(&packet, freq_hz, now_s, table));
        }
        self.busy_s += started.elapsed().as_secs_f64();
    }
}

/// Records the packet in the table; an event only if it is not a duplicate.
fn announce(packet: &Packet, freq_hz: f64, now_s: f64, table: &mut StationTable) -> Option<Event> {
    let frame = &packet.frame;
    let header = frame.header();
    let source = frame.source.to_string();
    let text = match &packet.content {
        Some(content) => content.summary(),
        None => format!("AX.25  {}", frame.info_text()),
    };
    // The station position is only that of its position packets: an object or item has its own
    // and goes into the objects table.
    let position = match &packet.content {
        Some(Content::Position { position, .. }) => Some((position.lat, position.lon)),
        Some(Content::MicE { position, .. }) => Some((position.lat, position.lon)),
        Some(Content::Weather { position, .. }) => *position,
        _ => None,
    };
    let (object_text, object_position) = match &packet.content {
        Some(Content::Object { name, report, .. }) => (
            Some(object_text(&text, "OBJECT", name)),
            report_position(report),
        ),
        Some(Content::Item { name, report, .. }) => (
            Some(object_text(&text, "ITEM", name)),
            report_position(report),
        ),
        _ => (None, None),
    };
    let object = match (&packet.content, &object_text) {
        (Some(Content::Object { name, live, .. }), Some(text)) => {
            Some((ObjectKind::Object, name.as_str(), *live, text.as_str()))
        }
        (Some(Content::Item { name, live, .. }), Some(text)) => {
            Some((ObjectKind::Item, name.as_str(), *live, text.as_str()))
        }
        _ => None,
    }
    .map(|(kind, name, live, text)| HeardObject {
        kind,
        name,
        live,
        position: object_position,
        text,
    });
    let telemetry = match &packet.content {
        Some(Content::Telemetry(_)) => Some(text.strip_prefix("TELEMETRY  ").unwrap_or(&text)),
        _ => None,
    };
    let new = table.hear(Heard {
        now_s,
        freq_hz,
        source: &source,
        header: &header,
        info: &frame.info,
        summary: &text,
        position,
        object,
        telemetry,
    });
    new.then(|| Event {
        unix_s: unix_s(),
        freq_hz,
        protocol: "APRS",
        detail: header,
        text,
        content: String::new(),
        notes: String::new(),
    })
}

/// Position contained in an object or item (a weather report may not have one).
fn report_position(report: &Content) -> Option<(f64, f64)> {
    match report {
        Content::Position { position, .. } => Some((position.lat, position.lon)),
        Content::Weather { position, .. } => *position,
        _ => None,
    }
}

/// The text of `Content::summary()` after `OBJECT  name  alive  ` (or `killed`): position,
/// time and comment, without repeating what the table already has in separate columns.
fn object_text(summary: &str, label: &str, name: &str) -> String {
    summary
        .strip_prefix(&format!("{label}  {name}  "))
        .and_then(|rest| {
            rest.strip_prefix("alive  ")
                .or_else(|| rest.strip_prefix("killed  "))
        })
        .unwrap_or(summary)
        .to_string()
}

/// Brings the decoding of a VFO in line with the request and with its channel. With
/// `restart` it starts over (centre change). An error stays in `error` until the decoding
/// starts or is turned off.
pub fn sync_aprs(
    run: &mut Option<AprsRun>,
    error: &mut Option<String>,
    wanted: bool,
    restart: bool,
    sample_rate: f64,
    offset_hz: f64,
) {
    let moved = run.as_ref().is_some_and(|r| r.offset_hz() != offset_hz);
    if restart || moved || !wanted {
        *run = None;
    }
    *error = None;
    if wanted && run.is_none() {
        match AprsRun::start(sample_rate, offset_hz) {
            Ok(started) => *run = Some(started),
            Err(e) => *error = Some(e),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    /// Runs the `aprs` preset on a channel, in blocks of the app size (1/40 of a second),
    /// with the table clock equal to the signal time.
    fn run_preset(offset_hz: f64, rounds: usize) -> (AprsRun, StationTable, Vec<Event>) {
        run_named_preset("aprs", offset_hz, rounds)
    }

    fn run_named_preset(
        name: &str,
        offset_hz: f64,
        rounds: usize,
    ) -> (AprsRun, StationTable, Vec<Event>) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset(name).unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut run = AprsRun::start(fs, offset_hz).unwrap();
        let mut table = StationTable::default();
        let (mut scratch, mut events) = (Vec::new(), Vec::new());
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut elapsed = 0.0;
        for _ in 0..rounds {
            let mut reader = Reader::open(&out.meta).unwrap();
            loop {
                let n = reader.read(&mut block).unwrap();
                if n == 0 {
                    break;
                }
                elapsed += n as f64 / fs;
                run.process(
                    &block[..n],
                    144_850_000.0,
                    elapsed,
                    &mut scratch,
                    &mut table,
                    &mut events,
                );
            }
        }
        (run, table, events)
    }

    #[test]
    fn strong_station_gives_six_events_and_one_row() {
        // The centre is 144.85 MHz: the strong station is at 144.800 MHz, that is at -50 kHz.
        let (run, table, events) = run_preset(-50_000.0, 1);
        assert_eq!(events.len(), 6, "{events:#?}");
        assert!(
            events
                .iter()
                .all(|e| e.protocol == "APRS" && e.freq_hz == 144_800_000.0)
        );
        assert_eq!(events[0].detail, "IW1ABC-9>APRS,WIDE1-1*,WIDE2-1");
        assert!(events[0].text.starts_with("POS"), "{}", events[0].text);
        assert!(events[3].text.starts_with("MSG"), "{}", events[3].text);
        assert!(events[5].text.starts_with("WX"), "{}", events[5].text);
        let report = table.report(10.0, run.load(), None);
        // IW1ABC-9 sends five packets, IW1WX the weather report (with its position).
        assert_eq!(report.stations.len(), 2);
        let find = |call: &str| report.stations.iter().find(|r| r.call == call).unwrap();
        let abc = find("IW1ABC-9");
        assert_eq!((abc.packets, abc.duplicates), (5, 0));
        // The position remains even if the last packet is a status.
        assert!(abc.position.is_some() && abc.summary.starts_with("STATUS"));
        let wx = find("IW1WX");
        assert!(wx.summary.starts_with("WX") && wx.position.is_some());
        assert!(run.load() > 0.0 && run.load() < 1.0, "{}", run.load());
    }

    #[test]
    fn mic_e_packets_give_events_and_a_position_in_the_table() {
        // The `aprs-mice` preset has a single signal at 144.800 MHz: four Mic-E positions
        // of IW1ABC-9, the last one in Alaska.
        let (_, table, events) = run_named_preset("aprs-mice", -50_000.0, 1);
        assert_eq!(events.len(), 4, "{events:#?}");
        assert!(events.iter().all(|e| e.text.starts_with("MIC-E")));
        let report = table.report(10.0, 0.0, None);
        assert_eq!(report.stations.len(), 1);
        let row = &report.stations[0];
        assert_eq!((row.call.as_str(), row.packets), ("IW1ABC-9", 4));
        let (lat, lon) = row.position.expect("Mic-E position in the table");
        assert!((lat - 61.21667).abs() < 1e-4, "{lat}");
        assert!((lon + 149.9).abs() < 1e-4, "{lon}");
    }

    #[test]
    fn objects_and_items_are_listed_apart_from_the_reporter() {
        // The `aprs-objects` preset has a single station, IW1ABC-9, which transmits four
        // objects, two items and two telemetry reports, but no position of its own.
        let (_, table, events) = run_named_preset("aprs-objects", -50_000.0, 1);
        assert_eq!(events.len(), 8, "{events:#?}");
        assert!(events[0].text.starts_with("OBJECT  POSTO PC  alive"));
        assert!(events[4].text.starts_with("ITEM  RIFUGIO  alive"));
        assert!(events[7].text.starts_with("TELEMETRY  #491"));
        let report = table.report(10.0, 0.0, None);
        // The station does not take the position of any object.
        assert_eq!(report.stations.len(), 1);
        let station = &report.stations[0];
        assert_eq!((station.call.as_str(), station.packets), ("IW1ABC-9", 8));
        assert_eq!(station.position, None);
        // Six objects, all reported by IW1ABC-9, each with its own position.
        assert_eq!(report.objects.len(), 6, "{:#?}", report.objects);
        assert!(report.objects.iter().all(|o| o.reporter == "IW1ABC-9"));
        let find = |name: &str| report.objects.iter().find(|o| o.name == name).unwrap();
        let near = |p: Option<(f64, f64)>, lat: f64, lon: f64| {
            let (a, b) = p.expect("position");
            (a - lat).abs() < 1e-4 && (b - lon).abs() < 1e-4
        };
        let posto = find("POSTO PC");
        assert!(posto.live && near(posto.position, 12.48667, 12.4325));
        assert_eq!(posto.kind, ObjectKind::Object);
        assert!(
            posto.text.contains("Punto di coordinamento"),
            "{}",
            posto.text
        );
        assert!(!posto.text.contains("OBJECT"), "{}", posto.text);
        // Killed: the `_` object and the `_` item.
        assert!(!find("PROVA-1").live && !find("SOSTA").live);
        assert_eq!(find("SOSTA").kind, ObjectKind::Item);
        assert!(find("RIFUGIO").live && find("MEZZO-2").live && find("METEO-01").live);
        // Compressed object and object with the weather report.
        assert!(near(find("MEZZO-2").position, 49.5, -72.75));
        let meteo = find("METEO-01");
        assert!(near(meteo.position, 49.05833, -72.02917));
        assert!(meteo.text.starts_with("WX"), "{}", meteo.text);
        assert_eq!(report.objects_header(), "Objects (6)   alive 4");
        // Telemetry stays in the station: the last report, with the comment.
        assert_eq!(
            station.telemetry.as_deref(),
            Some("#491  4.9 0.3 25 0 1  00000000  Cabina")
        );
    }

    #[test]
    fn replayed_objects_are_duplicates_and_do_not_change() {
        let (_, table, events) = run_named_preset("aprs-objects", -50_000.0, 2);
        assert_eq!(events.len(), 8, "{events:#?}");
        let report = table.report(30.0, 0.0, None);
        assert_eq!((report.packets, report.duplicates), (8, 8));
        assert!(
            report
                .objects
                .iter()
                .all(|o| (o.updates, o.duplicates) == (1, 1))
        );
        assert_eq!(report.objects_header(), "Objects (6)   alive 4");
    }

    #[test]
    fn other_presets_have_no_objects() {
        let (_, table, _) = run_preset(-50_000.0, 1);
        assert!(table.report(10.0, 0.0, None).objects.is_empty());
        let (_, table, _) = run_named_preset("aprs-mice", -50_000.0, 1);
        assert!(table.report(10.0, 0.0, None).objects.is_empty());
    }

    #[test]
    fn weak_station_is_a_separate_channel() {
        let (_, table, events) = run_preset(30_000.0, 1);
        assert_eq!(events.len(), 2, "{events:#?}");
        let report = table.report(10.0, 0.0, None);
        assert_eq!(report.stations.len(), 1);
        assert_eq!(report.stations[0].call, "IK2DEF-7");
        assert_eq!(report.stations[0].freq_hz, 144_880_000.0);
    }

    #[test]
    fn replaying_the_same_recording_gives_duplicates_not_events() {
        // The preset lasts 9 s: the second round arrives within the duplicate window.
        let (_, table, events) = run_preset(-50_000.0, 2);
        assert_eq!(events.len(), 6, "{events:#?}");
        let report = table.report(30.0, 0.0, None);
        assert_eq!((report.packets, report.duplicates), (6, 6));
    }

    #[test]
    fn channel_without_signal_gives_nothing() {
        let (_, table, events) = run_preset(-100_000.0, 1);
        assert!(events.is_empty() && table.is_empty());
    }

    #[test]
    fn sync_starts_restarts_follows_the_channel_and_reports_errors() {
        let (mut run, mut error) = (None, None);
        sync_aprs(&mut run, &mut error, true, false, 250_000.0, -50_000.0);
        assert!(run.is_some() && error.is_none());
        run.as_mut().unwrap().samples = 7;
        // Same channel, nothing to do: the receiver stays the same one.
        sync_aprs(&mut run, &mut error, true, false, 250_000.0, -50_000.0);
        assert_eq!(run.as_ref().unwrap().samples, 7);
        // Channel moved: a new receiver on the new offset.
        sync_aprs(&mut run, &mut error, true, false, 250_000.0, 30_000.0);
        assert_eq!(run.as_ref().unwrap().offset_hz(), 30_000.0);
        // Out of band: readable error and no receiver.
        sync_aprs(&mut run, &mut error, true, false, 250_000.0, 200_000.0);
        assert!(run.is_none());
        assert!(error.as_deref().unwrap().contains("APRS not started"));
        // Back in band: it restarts and the error disappears.
        sync_aprs(&mut run, &mut error, true, true, 250_000.0, 0.0);
        assert!(run.is_some() && error.is_none());
        // Off: no receiver, no error.
        sync_aprs(&mut run, &mut error, false, false, 250_000.0, 0.0);
        assert!(run.is_none() && error.is_none());
    }
}
