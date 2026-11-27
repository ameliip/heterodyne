//! Digital decoder events: list for the panel and log lines on file.
//! Logic and file writing only, no graphics.

use std::fs::{File, OpenOptions};
use std::io::Write;
use std::path::PathBuf;

use crate::recording::timestamp_utc;

/// Events kept in the panel: the oldest ones fall off.
pub const PANEL_CAPACITY: usize = 200;

/// A decoded message.
#[derive(Debug, Clone, PartialEq)]
pub struct Event {
    /// Seconds since the Unix epoch (UTC) when the message was closed.
    pub unix_s: u64,
    /// Channel frequency in Hz.
    pub freq_hz: f64,
    /// Protocol, for example `POCSAG`.
    pub protocol: &'static str,
    /// Protocol details: rate, address, function, type.
    pub detail: String,
    pub text: String,
    /// Content read by the decoder (for ACARS, `Content::summary()`); empty if none.
    pub content: String,
    /// Warnings (corrected bits, unreadable words); empty if the message is clean.
    pub notes: String,
}

impl Event {
    /// Panel row: UTC time, frequency, protocol, details, text.
    pub fn line(&self) -> String {
        let stamp = timestamp_utc(self.unix_s);
        // Time only: the date is already in the log file name and is not needed at a glance.
        let time = &stamp[stamp.len() - 6..];
        let mut line = format!(
            "{}:{}:{} UTC  {:.4} MHz  {}  {}",
            &time[0..2],
            &time[2..4],
            &time[4..6],
            self.freq_hz / 1e6,
            self.protocol,
            self.detail
        );
        if !self.content.is_empty() {
            line.push_str("  -> ");
            line.push_str(&self.content);
        }
        if !self.text.is_empty() {
            // In the panel every event takes a single row.
            line.push_str("  ");
            line.push_str(
                &self
                    .text
                    .replace("\r\n", " | ")
                    .replace(['\n', '\r'], " | "),
            );
        }
        if !self.notes.is_empty() {
            line.push_str(&format!("  [{}]", self.notes));
        }
        line
    }

    /// Log row: full date and time; newlines in the text become `\n`.
    pub fn log_line(&self) -> String {
        let s = timestamp_utc(self.unix_s);
        let mut line = format!(
            "{}-{}-{} {}:{}:{}Z\t{:.0}\t{}\t{}\t{}\t{}",
            &s[0..4],
            &s[4..6],
            &s[6..8],
            &s[9..11],
            &s[11..13],
            &s[13..15],
            self.freq_hz,
            self.protocol,
            self.detail,
            escape(&self.text),
            self.notes
        );
        // An extra column only for events with content read: the other rows do not change.
        if !self.content.is_empty() {
            line.push('\t');
            line.push_str(&escape(&self.content));
        }
        line.push('\n');
        line
    }
}

/// Removes characters that would break the log row or its columns.
fn escape(text: &str) -> String {
    text.chars()
        .map(|c| match c {
            '\n' => "\\n".to_string(),
            '\r' => "\\r".to_string(),
            '\t' => "\\t".to_string(),
            c if c.is_control() => format!("<{:02X}>", c as u32),
            c => c.to_string(),
        })
        .collect()
}

/// Log file name for the day: `events-20261117.log`.
pub fn log_file_name(unix_s: u64) -> String {
    format!("events-{}.log", &timestamp_utc(unix_s)[..8])
}

/// List of the latest events, the most recent at the bottom.
#[derive(Default)]
pub struct Panel {
    events: std::collections::VecDeque<Event>,
}

impl Panel {
    pub fn push(&mut self, event: Event) {
        if self.events.len() == PANEL_CAPACITY {
            self.events.pop_front();
        }
        self.events.push_back(event);
    }

    pub fn clear(&mut self) {
        self.events.clear();
    }

    pub fn len(&self) -> usize {
        self.events.len()
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    /// The last `count` events, from the most recent.
    pub fn latest(&self, count: usize) -> impl Iterator<Item = &Event> {
        self.events.iter().rev().take(count)
    }
}

/// Event log on file, one file per UTC day in `dir`, appended. The file is created on the
/// first event: without decodes it leaves nothing on disk.
pub struct EventLog {
    dir: PathBuf,
    open: Option<(String, File)>,
}

impl EventLog {
    pub fn new(dir: PathBuf) -> Self {
        EventLog { dir, open: None }
    }

    pub fn write(&mut self, event: &Event) -> std::io::Result<()> {
        let name = log_file_name(event.unix_s);
        if self.open.as_ref().is_none_or(|(open, _)| *open != name) {
            std::fs::create_dir_all(&self.dir)?;
            let file = OpenOptions::new()
                .create(true)
                .append(true)
                .open(self.dir.join(&name))?;
            self.open = Some((name, file));
        }
        let (_, file) = self.open.as_mut().expect("file just opened");
        file.write_all(event.log_line().as_bytes())?;
        // An event lost to a sudden crash is worse than one extra write.
        file.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Event {
        Event {
            unix_s: 1_794_804_188,
            freq_hz: 465_960_000.0,
            protocol: "POCSAG",
            detail: "1200  RIC 1234567  F3  ALFA".into(),
            text: "Prova\nriga due".into(),
            content: String::new(),
            notes: "1 bit corretti".into(),
        }
    }

    #[test]
    fn panel_line_has_time_frequency_and_notes() {
        assert_eq!(
            sample().line(),
            "04:43:08 UTC  465.9600 MHz  POCSAG  1200  RIC 1234567  F3  ALFA  Prova | riga due  [1 bit corretti]"
        );
    }

    #[test]
    fn log_line_is_one_tab_separated_line() {
        let line = sample().log_line();
        assert_eq!(
            line,
            "2026-11-16 04:43:08Z\t465960000\tPOCSAG\t1200  RIC 1234567  F3  ALFA\tProva\\nriga due\t1 bit corretti\n"
        );
        assert_eq!(line.matches('\n').count(), 1);
    }

    #[test]
    fn content_goes_before_the_text_in_the_panel_and_last_in_the_log() {
        let mut e = sample();
        e.content = "POS  12.3456 N  12.3456 E".into();
        assert_eq!(
            e.line(),
            "04:43:08 UTC  465.9600 MHz  POCSAG  1200  RIC 1234567  F3  ALFA  -> POS  12.3456 N  12.3456 E  Prova | riga due  [1 bit corretti]"
        );
        let log = e.log_line();
        assert!(
            log.ends_with("\t1 bit corretti\tPOS  12.3456 N  12.3456 E\n"),
            "{log}"
        );
        assert_eq!(log.matches('\n').count(), 1);
        // Without content the row does not change.
        assert!(!sample().log_line().ends_with("\t\n"));
    }

    #[test]
    fn control_characters_never_break_the_log() {
        assert_eq!(escape("a\u{1}b\tc\r"), "a<01>b\\tc\\r");
    }

    #[test]
    fn log_rolls_over_at_midnight_utc() {
        assert_eq!(log_file_name(1_794_804_188), "events-20261116.log");
        assert_eq!(log_file_name(1_794_804_188 + 86_400), "events-20261117.log");
    }

    #[test]
    fn panel_keeps_only_the_latest_events() {
        let mut panel = Panel::default();
        for i in 0..PANEL_CAPACITY + 5 {
            let mut e = sample();
            e.unix_s = i as u64;
            panel.push(e);
        }
        assert_eq!(panel.len(), PANEL_CAPACITY);
        assert_eq!(
            panel.latest(1).next().unwrap().unix_s,
            (PANEL_CAPACITY + 4) as u64
        );
        assert_eq!(panel.latest(1000).last().unwrap().unix_s, 5);
    }

    #[test]
    fn log_appends_and_creates_the_directory_on_first_event() {
        let dir = std::env::temp_dir().join(format!("heterodyne-log-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut log = EventLog::new(dir.join("sub"));
        assert!(!dir.exists());
        log.write(&sample()).unwrap();
        log.write(&sample()).unwrap();
        let text = std::fs::read_to_string(dir.join("sub").join("events-20261116.log")).unwrap();
        assert_eq!(text.lines().count(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
