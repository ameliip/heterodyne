//! ISM sensors in the app: how a reading becomes a panel and log event.
//! Presentation logic only, no graphics or engine: it is tested with hand-made readings
//! (here) and with the `ism` preset (in `ism_run.rs`).

use heterodyne_decoders::ism::Received;

use crate::events::Event;

/// Warnings for a reading, as in square brackets in the `cli`: level, SNR and
/// carrier offset from the channel center, plus `N times` if the same reading came
/// out several times from the transmission (remotes repeat the code).
pub fn notes(received: &Received) -> String {
    let mut notes = format!(
        "{:.1} dBFS, SNR {:.0} dB, {:+.1} kHz",
        received.level_dbfs,
        received.snr_db,
        received.offset_hz / 1e3
    );
    if received.repeats > 1 {
        notes.push_str(&format!(", {} times", received.repeats));
    }
    notes
}

/// Event for a reading on the channel at `freq_hz`, closed at `unix_s`. One event per
/// reading, without duplicate filtering and without a table. Details: the model (rtl_433
/// names, for example `Nexus-TH`); text: the fields (`Reading::summary`).
pub fn event(received: &Received, freq_hz: f64, unix_s: u64) -> Event {
    Event {
        unix_s,
        freq_hz,
        protocol: "ISM",
        detail: received.reading.model.to_string(),
        text: received.reading.summary(),
        content: String::new(),
        notes: notes(received),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::ism::{Reading, Value};

    fn received(
        model: &'static str,
        fields: Vec<(&'static str, Value)>,
        repeats: usize,
    ) -> Received {
        Received {
            at_s: 1.5,
            reading: Reading { model, fields },
            repeats,
            level_dbfs: -30.04,
            snr_db: 19.6,
            offset_hz: 40_000.0,
        }
    }

    fn nexus() -> Received {
        received(
            "Nexus-TH",
            vec![
                ("id", Value::Int(23)),
                ("channel", Value::Int(1)),
                ("battery_ok", Value::Int(1)),
                ("temperature_C", Value::Float(21.3)),
                ("humidity", Value::Int(45)),
            ],
            1,
        )
    }

    #[test]
    fn reading_has_protocol_model_fields_and_signal() {
        let e = event(&nexus(), 433_920_000.0, 0);
        assert_eq!(e.protocol, "ISM");
        assert_eq!(e.freq_hz, 433_920_000.0);
        assert_eq!(e.detail, "Nexus-TH");
        assert_eq!(e.text, "id 23  channel 1  battery ok  21.3 °C  45 %");
        assert!(e.content.is_empty());
        assert_eq!(e.notes, "-30.0 dBFS, SNR 20 dB, +40.0 kHz");
        assert_eq!(
            e.line(),
            "00:00:00 UTC  433.9200 MHz  ISM  Nexus-TH  id 23  channel 1  battery ok  \
             21.3 °C  45 %  [-30.0 dBFS, SNR 20 dB, +40.0 kHz]"
        );
    }

    #[test]
    fn repeats_close_the_notes_only_above_one() {
        let one = received("Generic-Remote", vec![("id", Value::Int(1))], 1);
        assert!(!notes(&one).contains("times"));
        let many = received("Generic-Remote", vec![("id", Value::Int(1))], 8);
        assert_eq!(notes(&many), "-30.0 dBFS, SNR 20 dB, +40.0 kHz, 8 times");
        let e = event(&many, 433_920_000.0, 0);
        assert!(e.line().ends_with(", 8 times]"), "{}", e.line());
    }

    #[test]
    fn negative_offsets_and_text_fields_show_in_the_row() {
        let mut r = received(
            "Prologue-TH",
            vec![
                ("subtype", Value::Int(9)),
                ("id", Value::Int(213)),
                ("battery_ok", Value::Int(0)),
                ("temperature_C", Value::Float(-5.4)),
                ("button", Value::Int(1)),
            ],
            1,
        );
        r.offset_hz = -30_240.0;
        let e = event(&r, 433_920_000.0, 0);
        assert_eq!(e.text, "type 9  id 213  battery low  -5.4 °C  button");
        assert!(e.notes.ends_with("-30.2 kHz"), "{}", e.notes);
    }

    #[test]
    fn log_line_keeps_the_fields_in_columns() {
        let e = event(&nexus(), 433_920_000.0, 0);
        let log = e.log_line();
        assert!(log.contains("\t433920000\tISM\tNexus-TH\t"), "{log}");
        assert!(log.contains("id 23  channel 1"), "{log}");
        assert!(log.ends_with('\n') && log.matches('\n').count() == 1);
    }
}
