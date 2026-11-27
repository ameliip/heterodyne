//! Digital Voice view: the current TETRA call (caller ID), the link quality, the codec and
//! audio state, the recording readout and the TETRA call log. All the data lives in the shared
//! workspace state; there is no per-view state yet.

use std::time::{SystemTime, UNIX_EPOCH};

use gpui_kit::*;

use crate::engine::recordings_dir;
use crate::events::{Event, PANEL_CAPACITY};
use crate::recording::audio_file_name;
use crate::tetra::TetraLock;
use crate::ui::radio::{MAX_DB, MIN_DB};
use crate::ui::theme::{ACCENT, AMBER, GREEN, GRID, PANEL, TEXT, TEXT_DIM, TRACE};
use crate::ui::workspace::Workspace;

/// Rows of the TETRA call log (newest first).
const LOG_ROWS: usize = 40;

/// Digital Voice view state. There is nothing extra yet: the data lives in the workspace.
pub(crate) struct VoiceView;

impl VoiceView {
    pub(crate) fn new() -> Self {
        VoiceView
    }

    /// Builds the whole Digital Voice view. Receives the mutable workspace to read the shared
    /// state (TETRA status, selected call, audio, recording, events).
    pub(crate) fn render(
        workspace: &mut Workspace,
        _window: &mut Window,
        _cx: &mut Context<Workspace>,
    ) -> Div {
        div()
            .grid()
            .grid_cols(3)
            .grid_rows(2)
            .gap_2()
            .p_2()
            .flex_1()
            .child(caller_panel(workspace).row_span(2))
            .child(link_quality_panel(workspace))
            .child(codec_panel(workspace))
            .child(recording_panel(workspace))
            .child(call_log_panel(workspace))
    }
}

/// A titled panel with a body that fills the remaining space.
fn panel(header: Div, body: Div) -> Div {
    div()
        .flex_col()
        .flex_1()
        .bg(rgb(PANEL))
        .border_1()
        .border_color(rgb(GRID))
        .rounded_md()
        .overflow_hidden()
        .child(header)
        .child(body)
}

/// Panel title line.
fn title(text: &'static str) -> Div {
    div()
        .px_3()
        .py_1()
        .text_xs()
        .text_color(rgb(TEXT_DIM))
        .child(text)
}

/// A fixed-height row.
fn row(text: String) -> Div {
    div()
        .px_3()
        .h(px(17.0))
        .overflow_hidden()
        .whitespace_nowrap()
        .text_xs()
        .child(text)
}

/// A dimmed one-line hint inside a panel body.
fn hint(text: &'static str) -> Div {
    div()
        .px_3()
        .h(px(17.0))
        .text_xs()
        .text_color(rgb(TEXT_DIM))
        .child(text)
}

/// A key/value line.
fn kv(key: &'static str, value: String, color: u32) -> Div {
    div()
        .flex()
        .justify_between()
        .gap_2()
        .px_3()
        .text_xs()
        .child(div().text_color(rgb(TEXT_DIM)).child(key))
        .child(div().text_color(rgb(color)).child(value))
}

/// A thin horizontal level meter: the fraction of the range filled by `level` dBFS.
fn level_meter(level: f32) -> Div {
    let frac = ((level - MIN_DB) / (MAX_DB - MIN_DB)).clamp(0.0, 1.0);
    div()
        .flex_1()
        .h(px(6.0))
        .bg(rgb(GRID))
        .rounded_md()
        .overflow_hidden()
        .child(div().flex_grow(frac).bg(rgb(TRACE)))
        .child(div().flex_grow(1.0 - frac))
}

/// `hh:mm:ss` elapsed time for the recording readout.
fn fmt_hms(seconds: f32) -> String {
    let s = seconds.round().max(0.0) as u32;
    format!("{:02}:{:02}:{:02}", s / 3600, s % 3600 / 60, s % 60)
}

/// The most recent TETRA event; its `detail` and `text` are the `identity()`/`describe()`
/// strings produced by `tetra.rs`.
fn last_tetra_event(ws: &Workspace) -> Option<&Event> {
    ws.events
        .latest(PANEL_CAPACITY)
        .find(|event| event.protocol.starts_with("TETRA"))
}

/// Current call · Caller ID: the call the trunk tracker is routing (channel info), the live
/// caller identity decoded from the control carrier, and the last TETRA event as a fallback.
fn caller_panel(ws: &Workspace) -> Div {
    let selected_line = ws.trunk_report.as_ref().and_then(|report| {
        report.selected.and_then(|id| {
            report
                .calls
                .iter()
                .find(|call| call.call == id)
                .map(|call| call.line())
        })
    });

    let mut body = div().flex_col().flex_1().pt_1();
    match selected_line {
        Some(line) => body = body.child(kv("Selected call", line, TRACE)),
        None => body = body.child(hint("no call selected")),
    }
    let live = ws
        .trunk_report
        .as_ref()
        .and_then(|report| report.current)
        .map(|current| {
            let mut line = current.identity();
            if let Some(priority) = current.priority {
                line.push_str(&format!("  priority {priority}"));
            }
            if current.encrypted == Some(true) {
                line.push_str("  encrypted");
            }
            line
        });
    match live {
        Some(identity) => body = body.child(kv("Caller ID", identity, TEXT)),
        None => match last_tetra_event(ws) {
            Some(event) => {
                body = body.child(kv("Caller ID", event.detail.clone(), TEXT));
                body = body.child(div().px_3().pt_1().text_xs().child(event.text.clone()));
            }
            None => body = body.child(hint("waiting for TETRA calls")),
        },
    }
    panel(title("Current call · Caller ID"), body.overflow_hidden())
}

/// Link quality: constellation quality, carrier offset, the channel BER and the BSCH sync
/// state.
fn link_quality_panel(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let tetra = ws.status.get(&vfo.id).and_then(|s| s.tetra.as_ref());

    let (quality, offset, ber) = match tetra {
        Some(t) => (
            t.quality.map_or("-".to_string(), |q| format!("{q:.2}")),
            t.freq_offset_hz
                .map_or("-".to_string(), |f| format!("{f:+.0} Hz")),
            t.ber.map_or("-".to_string(), |b| format!("{b:.1e}")),
        ),
        None => ("-".to_string(), "-".to_string(), "-".to_string()),
    };
    let (sync, sync_color) = match tetra.map(|t| t.lock) {
        Some(TetraLock::Locked { .. }) => ("locked (BSCH)".to_string(), GREEN),
        Some(TetraLock::Receiving) => ("searching".to_string(), AMBER),
        Some(TetraLock::Off) | None => ("waiting".to_string(), TEXT_DIM),
    };

    panel(
        title("Link quality"),
        div()
            .flex_col()
            .flex_1()
            .pt_1()
            .child(kv("BER", ber, TEXT))
            .child(kv("Constellation quality", quality, TEXT))
            .child(kv("Carrier offset", offset, TEXT))
            .child(kv("Sync state", sync, sync_color)),
    )
}

/// Audio · codec: the ACELP state (active while the VFO decodes TETRA), the decoder load, the
/// output level and the audio output health.
fn codec_panel(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let tetra = ws.status.get(&vfo.id).and_then(|s| s.tetra.as_ref());
    let level = ws.status.get(&vfo.id).map_or(MIN_DB, |s| s.level_dbfs);
    let codec = if vfo.tetra { "ACELP active" } else { "off" };
    let codec_color = if vfo.tetra { GREEN } else { TEXT_DIM };
    let load = tetra.map_or("-".to_string(), |t| format!("{:.1}%", t.cpu_load * 100.0));
    let audio = ws.audio.map_or("starting".to_string(), |a| {
        if a.failed {
            return "device lost, reopening".to_string();
        }
        format!(
            "rate {:+.0} ppm · gaps {} · discarded {}",
            a.correction_ppm, a.underruns, a.dropped
        )
    });

    panel(
        title("Audio · codec"),
        div()
            .flex_col()
            .flex_1()
            .pt_1()
            .child(kv("Codec", codec.to_string(), codec_color))
            .child(kv("Decoder load", load, TEXT))
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .px_3()
                    .child(
                        div()
                            .text_xs()
                            .text_color(rgb(TEXT_DIM))
                            .child("Level (out)"),
                    )
                    .child(level_meter(level))
                    .child(div().text_xs().child(format!("{level:.1} dBFS"))),
            )
            .child(kv("Audio", audio, TEXT)),
    )
}

/// Recording: the recorded time, the audio file name, skip-silence state and the folder. The
/// file name is rebuilt here because the engine does not report it back; it matches the
/// `open_writer` naming.
fn recording_panel(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let recorded = ws.status.get(&vfo.id).and_then(|s| s.recorded_s);
    let (state, state_color) = match recorded {
        Some(seconds) => (format!("● REC {}", fmt_hms(seconds)), ACCENT),
        None => ("stopped".to_string(), TEXT_DIM),
    };
    let skip = if vfo.skip_silence { "on" } else { "off" };
    let skip_color = if vfo.skip_silence { GREEN } else { TEXT_DIM };
    let mode = if vfo.tetra {
        "tetra"
    } else {
        vfo.config().mode.name()
    };
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let file = audio_file_name(now, ws.center_freq + vfo.offset_hz, mode);

    let mut body = div()
        .flex_col()
        .flex_1()
        .pt_1()
        .child(kv("State", state, state_color))
        .child(kv("File", file, TEXT))
        .child(kv("Skip silence", skip.to_string(), skip_color))
        .child(kv("Folder", recordings_dir().display().to_string(), TEXT));
    if let Some(error) = &ws.recording_error {
        body = body.child(kv("Error", error.clone(), ACCENT));
    }
    panel(title("Recording"), body)
}

/// Call log: TETRA events from the shared panel, newest first.
fn call_log_panel(ws: &Workspace) -> Div {
    let rows: Vec<Div> = ws
        .events
        .latest(PANEL_CAPACITY)
        .filter(|event| event.protocol.starts_with("TETRA"))
        .take(LOG_ROWS)
        .map(|event| row(event.line()))
        .collect();
    let body = if rows.is_empty() {
        div()
            .flex_col()
            .flex_1()
            .children(vec![hint("waiting for TETRA calls")])
    } else {
        div().flex_col().flex_1().overflow_hidden().children(rows)
    };
    panel(title("Call log · TETRA"), body)
}
