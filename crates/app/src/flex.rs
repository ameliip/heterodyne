//! FLEX in the app: how a decoded page becomes a panel and log event.
//! Presentation logic only, no graphics or engine: it is tested with hand-made pages
//! (here) and with the `flex` preset (in `flex_run.rs`).

use heterodyne_decoders::flex::{Content, GROUP_CAPCODE_MIN, Message};

use crate::events::Event;

/// Kind and text of a page. The kind is the `cli` one without the column padding:
/// `ALFK`, `ALFF` and `ALFC` (whole message, fragment followed by others, last fragment),
/// `NUM`, `SHORT`, `TONE`, `INSTR`, `V0`, `V6`... The alphanumeric text stays as is (the
/// line breaks are handled by the event, in the panel and in the log).
pub fn describe(content: &Content) -> (String, String) {
    match content {
        Content::Tone => ("TONE".into(), String::new()),
        Content::Short(t) => ("SHORT".into(), t.clone()),
        Content::Numeric(t) => ("NUM".into(), t.clone()),
        Content::Alpha { text, fragment, .. } => {
            (format!("ALF{}", fragment.letter()), text.clone())
        }
        Content::Instruction { kind, frame, group } => (
            "INSTR".into(),
            format!("type {kind}, group {group} in frame {frame}"),
        ),
        Content::Raw { vector_type, words } => (
            format!("V{vector_type}"),
            words
                .iter()
                .map(|w| format!("{w:06X}"))
                .collect::<Vec<_>>()
                .join(" "),
        ),
    }
}

/// Warnings for a page, in order: long capcode, group, corrected bits, failed message
/// check. Empty for a clean page.
pub fn notes(message: &Message) -> String {
    let page = &message.page;
    let mut notes = Vec::new();
    if page.long_address {
        notes.push("long capcode".to_string());
    }
    if page.is_group() {
        notes.push(format!("group {}", page.capcode - GROUP_CAPCODE_MIN));
    }
    match page.corrected_bits {
        0 => {}
        1 => notes.push("1 bit corrected".to_string()),
        n => notes.push(format!("{n} bits corrected")),
    }
    if page.checked == Some(false) {
        notes.push("message check failed".to_string());
    }
    notes.join(", ")
}

/// Event for a page received on the channel at `freq_hz`, closed at `unix_s`. One event per
/// page, without duplicate filtering. Details: `CAP capcode  mode  cycle.frame+phase  kind`
/// (for example `CAP 1234567  1600/2  03.010A  ALFK`).
pub fn event(message: &Message, freq_hz: f64, unix_s: u64) -> Event {
    let (kind, text) = describe(&message.page.content);
    Event {
        unix_s,
        freq_hz,
        protocol: "FLEX",
        detail: format!(
            "CAP {}  {}  {:02}.{:03}{}  {kind}",
            message.page.capcode,
            message.mode.label(),
            message.cycle,
            message.frame,
            message.phase
        ),
        text,
        content: String::new(),
        notes: notes(message),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_decoders::flex::{Fragment, Mode, Page};

    fn message(capcode: u64, content: Content) -> Message {
        Message {
            mode: Mode {
                bps: 1600,
                levels: 2,
            },
            cycle: 3,
            frame: 10,
            phase: 'A',
            page: Page {
                capcode,
                long_address: false,
                content,
                corrected_bits: 0,
                checked: Some(true),
            },
        }
    }

    fn alpha(text: &str, fragment: Fragment) -> Content {
        Content::Alpha {
            text: text.into(),
            fragment,
            number: 5,
        }
    }

    #[test]
    fn alpha_page_has_protocol_capcode_mode_slot_kind_and_text() {
        let m = message(1_234_567, alpha("Prova FLEX", Fragment::Complete));
        let e = event(&m, 169_650_000.0, 0);
        assert_eq!(e.protocol, "FLEX");
        assert_eq!(e.freq_hz, 169_650_000.0);
        assert_eq!(e.detail, "CAP 1234567  1600/2  03.010A  ALFK");
        assert_eq!(e.text, "Prova FLEX");
        assert!(e.content.is_empty());
        assert!(e.notes.is_empty());
        assert_eq!(
            e.line(),
            "00:00:00 UTC  169.6500 MHz  FLEX  CAP 1234567  1600/2  03.010A  ALFK  Prova FLEX"
        );
    }

    #[test]
    fn kinds_follow_the_cli() {
        let kind = |c: Content| describe(&c).0;
        assert_eq!(kind(alpha("x", Fragment::Complete)), "ALFK");
        assert_eq!(kind(alpha("x", Fragment::More)), "ALFF");
        assert_eq!(kind(alpha("x", Fragment::Last)), "ALFC");
        assert_eq!(kind(Content::Numeric("1".into())), "NUM");
        assert_eq!(kind(Content::Short("1".into())), "SHORT");
        assert_eq!(kind(Content::Tone), "TONE");
        assert_eq!(
            kind(Content::Instruction {
                kind: 0,
                frame: 1,
                group: 2
            }),
            "INSTR"
        );
        assert_eq!(
            kind(Content::Raw {
                vector_type: 6,
                words: vec![]
            }),
            "V6"
        );
    }

    #[test]
    fn numeric_short_and_tone_pages() {
        let e = event(
            &message(200, Content::Numeric("0612-345 678".into())),
            1.0,
            0,
        );
        assert_eq!(e.detail, "CAP 200  1600/2  03.010A  NUM");
        assert_eq!(e.text, "0612-345 678");
        let e = event(&message(4242, Content::Short("911".into())), 1.0, 0);
        assert_eq!(
            (e.detail.as_str(), e.text.as_str()),
            ("CAP 4242  1600/2  03.010A  SHORT", "911")
        );
        // A tone has no text: the row ends after the kind.
        let e = event(&message(77, Content::Tone), 1.0, 0);
        assert!(e.text.is_empty());
        assert!(e.line().ends_with("CAP 77  1600/2  03.010A  TONE"));
    }

    #[test]
    fn instruction_and_raw_are_described() {
        let e = event(
            &message(
                77,
                Content::Instruction {
                    kind: 0,
                    frame: 42,
                    group: 3,
                },
            ),
            1.0,
            0,
        );
        assert_eq!(e.text, "type 0, group 3 in frame 42");
        let e = event(
            &message(
                77,
                Content::Raw {
                    vector_type: 5,
                    words: vec![0x1F, 0x1A2B3],
                },
            ),
            1.0,
            0,
        );
        assert_eq!(e.detail, "CAP 77  1600/2  03.010A  V5");
        assert_eq!(e.text, "00001F 01A2B3");
    }

    #[test]
    fn fast_modes_and_late_phases_show_in_the_details() {
        let mut m = message(2_500_000_000, Content::Numeric("4444 5555".into()));
        m.mode = Mode {
            bps: 6400,
            levels: 4,
        };
        m.cycle = 14;
        m.frame = 127;
        m.phase = 'D';
        m.page.long_address = true;
        let e = event(&m, 169_700_000.0, 0);
        assert_eq!(e.detail, "CAP 2500000000  6400/4  14.127D  NUM");
        assert_eq!(e.notes, "long capcode");
    }

    #[test]
    fn notes_come_in_a_fixed_order() {
        let mut m = message(GROUP_CAPCODE_MIN + 3, alpha("testo", Fragment::Complete));
        m.page.long_address = true;
        m.page.corrected_bits = 2;
        m.page.checked = Some(false);
        assert_eq!(
            notes(&m),
            "long capcode, group 3, 2 bits corrected, message check failed"
        );
        // A single corrected bit is singular; a message without a check (None) is clean.
        m.page.long_address = false;
        m.page.capcode = 5;
        m.page.corrected_bits = 1;
        m.page.checked = None;
        assert_eq!(notes(&m), "1 bit corrected");
        // The group is the first and the last capcode of the reserved range.
        m.page.corrected_bits = 0;
        m.page.capcode = GROUP_CAPCODE_MIN;
        assert_eq!(notes(&m), "group 0");
        m.page.capcode = GROUP_CAPCODE_MIN - 1;
        assert_eq!(notes(&m), "");
    }

    #[test]
    fn text_line_breaks_stay_on_one_row_and_in_the_log() {
        let m = message(9, alpha("riga uno\r\nriga due", Fragment::Complete));
        let e = event(&m, 169_650_000.0, 0);
        assert!(e.line().ends_with("ALFK  riga uno | riga due"));
        let log = e.log_line();
        assert!(log.contains("riga uno\\r\\nriga due"), "{log}");
        assert!(log.ends_with('\n') && log.matches('\n').count() == 1);
    }

    #[test]
    fn notes_close_the_row_in_brackets() {
        let mut m = message(1, alpha("ciao", Fragment::Complete));
        m.page.corrected_bits = 3;
        let e = event(&m, 169_650_000.0, 0);
        assert!(
            e.line().ends_with("ALFK  ciao  [3 bits corrected]"),
            "{}",
            e.line()
        );
    }
}
