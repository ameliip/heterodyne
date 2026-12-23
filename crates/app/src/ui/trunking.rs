//! Trunking view: TETRA/EDACS lock status, control/traffic VFO cards, the talkgroup table with
//! Hold/Lockout toggles and a priority stepper, the cell/node/neighbour info and the call log.

use std::collections::BTreeMap;

use gpui_kit::component::input::Input;
use gpui_kit::component::scroll::{Scrollbar, ScrollbarMode};
use gpui_kit::*;

use crate::events::PANEL_CAPACITY;
use crate::tetra::{ActivityEvent, ActivityFilter, TetraLock, TimeslotKind, TrunkCall, copy_all};
use crate::ui::theme::{
    ACCENT, AMBER, BACKGROUND, CYAN, FREQ_ZERO, GREEN, GRID, PANEL, SURFACE, TEXT, TEXT_DIM, TRACE,
};
use crate::ui::widgets::button;
use crate::ui::workspace::Workspace;

/// Card background, slightly darker than the surrounding panel.
const PANEL2: u32 = 0x0f151d;
/// Translucent cyan wash behind active traffic and decoded data.
const CYAN_BG: u32 = 0x083038;
/// Translucent amber wash behind the control channel.
const AMBER_BG: u32 = 0x33280a;
/// Height of the compact Talkgroups panel, in pixels.
const TALKGROUP_H: f32 = 210.0;
/// Rows of the EDACS call log (newest first).
const EDACS_LOG_ROWS: usize = 40;

/// Trunking view. The hold/lockout/priority state lives in the engine's trunk tracker and
/// comes back with every report; the toggles below only forward commands, so there is no
/// per-view state.
pub(crate) struct TrunkingView;

impl TrunkingView {
    pub(crate) fn new() -> Self {
        TrunkingView
    }

    /// Builds the whole Trunking view. Receives the mutable workspace to read shared state and
    /// forward commands.
    pub(crate) fn render(
        workspace: &mut Workspace,
        window: &mut Window,
        cx: &mut Context<Workspace>,
    ) -> Div {
        if workspace.vfos[workspace.active].dmr {
            return render_dmr(workspace, window, cx);
        }
        if workspace.vfos[workspace.active].edacs {
            return render_edacs(workspace, cx);
        }
        div()
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .child(trunk_head(workspace))
            .child(
                div()
                    .flex()
                    .flex_1()
                    .min_h(px(0.0))
                    .gap_2()
                    .p_2()
                    // Left column: Talkgroups above, the Call Log takes the rest.
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .flex_1()
                            .flex_grow(1.15)
                            .min_w(px(0.0))
                            .min_h(px(0.0))
                            .gap_2()
                            .child(
                                talkgroup_panel(workspace, cx)
                                    .flex_none()
                                    .h(px(TALKGROUP_H)),
                            )
                            .child(call_log_panel(workspace, cx).flex_1()),
                    )
                    // Right column: network data and cells. Each panel scrolls its own body;
                    // the column only distributes the height, so the wheel acts on the panel
                    // under the pointer instead of on a second, outer scroller.
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .flex_1()
                            .flex_grow(1.0)
                            .min_w(px(0.0))
                            .min_h(px(0.0))
                            .gap_2()
                            .child(
                                cell_panel(workspace)
                                    .flex_basis(px(250.0))
                                    .flex_grow(1.15)
                                    .flex_shrink_1()
                                    .min_h(px(140.0)),
                            )
                            .child(
                                node_info_panel(workspace)
                                    .flex_basis(px(145.0))
                                    .flex_grow(0.9)
                                    .flex_shrink_1()
                                    .min_h(px(80.0)),
                            )
                            .child(
                                cell_data_panel(workspace)
                                    .flex_basis(px(238.0))
                                    .flex_grow(1.0)
                                    .flex_shrink_1()
                                    .min_h(px(120.0)),
                            )
                            .child(
                                neighbour_cells_panel(workspace)
                                    .flex_basis(px(185.0))
                                    .flex_grow(1.0)
                                    .flex_shrink_1()
                                    .min_h(px(140.0)),
                            )
                            .id("tetra-network"),
                    ),
            )
    }
}

/// A scrollbar overlay for a list: it shows and drags the scroll position of `handle`.
fn scroll_bar(id: &'static str, handle: &ScrollHandle) -> Div {
    div().absolute().inset_0().child(
        Scrollbar::vertical(handle)
            .id(id)
            .mode(ScrollbarMode::Always)
            .viewport_from_layout(),
    )
}

/// A titled panel with a body that fills the remaining space.
fn panel(header: Div, body: impl IntoElement) -> Div {
    div()
        .flex()
        .flex_col()
        .flex_1()
        .min_h(px(0.0))
        .bg(rgb(PANEL))
        .border_1()
        .border_color(rgb(GRID))
        .rounded_md()
        .overflow_hidden()
        .child(header)
        .child(div().flex().flex_col().flex_1().min_h(px(0.0)).child(body))
}

/// A panel body that scrolls on its own, with its scrollbar drawn over the right edge.
fn scrolling_body(id: &'static str, handle: &ScrollHandle, body: Stateful<Div>) -> Div {
    div()
        .relative()
        .flex()
        .flex_col()
        .flex_1()
        .min_h(px(0.0))
        .child(body.track_scroll(handle))
        .child(scroll_bar(id, handle))
}

/// Panel header with a colour-coded title, an optional right-hand readout.
fn panel_header(label: &'static str, accent: u32, right: Option<Div>) -> Div {
    let mut header = div()
        .flex()
        .items_center()
        .gap_2()
        .px_3()
        .py_1()
        .bg(rgb(SURFACE))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(div().w(px(2.0)).h(px(12.0)).bg(rgb(accent)).rounded_full())
        .child(div().text_xs().text_color(rgb(accent)).child(label))
        .child(div().flex_1());
    if let Some(right) = right {
        header = header.child(right);
    }
    header
}

/// A compact key/value line used inside padded panel bodies.
fn info_line(key: &'static str, value: String, color: u32) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .flex_shrink_0()
        .h(px(18.0))
        .text_xs()
        .child(div().text_color(rgb(TEXT_DIM)).child(key))
        .child(
            div()
                .overflow_hidden()
                .whitespace_nowrap()
                .text_color(rgb(color))
                .child(value),
        )
}

/// A fixed-height table row.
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

/// Quality and carrier readout when both are known.
fn quality_text(quality: Option<f64>, offset: Option<f64>) -> String {
    match (quality, offset) {
        (Some(q), Some(f)) => format!("quality {q:.2} · carrier {f:+.0} Hz"),
        _ => String::new(),
    }
}

/// Top bar of the view: lock chip, cell identity, quality and the Control/Traffic VFO cards.
fn trunk_head(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let tetra = ws.status.get(&vfo.id).and_then(|s| s.tetra.as_ref());

    let (dot, label, detail, quality) = match tetra {
        Some(t) => match t.lock {
            TetraLock::Locked {
                mcc,
                mnc,
                colour_code,
            } => (
                GREEN,
                "LOCKED",
                format!("MCC {mcc} · MNC {mnc} · CC {colour_code}"),
                quality_text(t.quality, t.freq_offset_hz),
            ),
            TetraLock::Receiving => (
                AMBER,
                "SEARCHING",
                "signal present, cell not identified".to_string(),
                quality_text(t.quality, t.freq_offset_hz),
            ),
            TetraLock::Off => (
                TEXT_DIM,
                "WAITING",
                "waiting for signal".to_string(),
                String::new(),
            ),
        },
        None => (
            TEXT_DIM,
            "WAITING",
            "waiting for signal".to_string(),
            String::new(),
        ),
    };

    let control_freq = format!("{:.4} MHz", (ws.center_freq + vfo.offset_hz) / 1e6);
    let control_status = match tetra.map(|t| t.lock) {
        Some(TetraLock::Locked { colour_code, .. }) => {
            format!("locked · CC {colour_code}")
        }
        Some(TetraLock::Receiving) => "searching".to_string(),
        Some(TetraLock::Off) | None => "waiting".to_string(),
    };

    let (traffic_freq, traffic_status, traffic_color) = match &ws.trunk_report {
        Some(report) => {
            let freq = report
                .selected
                .and_then(|id| report.calls.iter().find(|c| c.call == id))
                .map_or_else(
                    || "-".to_string(),
                    |c| format!("{:.4} MHz", c.freq_hz / 1e6),
                );
            let color = if report.calls.is_empty() {
                TEXT_DIM
            } else {
                CYAN
            };
            (
                freq,
                format!("following {} calls", report.calls.len()),
                color,
            )
        }
        None => ("-".to_string(), "no calls".to_string(), TEXT_DIM),
    };

    div()
        .flex()
        .items_center()
        .flex_wrap()
        .gap_3()
        .px_3()
        .py_2()
        .bg(rgb(PANEL))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(
            div()
                .flex()
                .items_center()
                .gap_2()
                .child(div().text_color(rgb(dot)).child("●"))
                .child(div().text_sm().text_color(rgb(dot)).child(label)),
        )
        .child(div().text_sm().text_color(rgb(TEXT_DIM)).child(detail))
        .child(div().text_sm().text_color(rgb(CYAN)).child(quality))
        .child(div().flex_1())
        .child(vfo_card("Control VFO", control_freq, control_status, AMBER))
        .child(vfo_card(
            "Traffic VFO",
            traffic_freq,
            traffic_status,
            traffic_color,
        ))
}

/// One Control/Traffic VFO card.
fn vfo_card(label: &'static str, freq: String, status: String, color: u32) -> Div {
    div()
        .flex()
        .flex_col()
        .px_3()
        .py_1()
        .min_w(px(160.0))
        .bg(rgb(PANEL2))
        .border_1()
        .border_color(rgb(color))
        .rounded_md()
        .child(div().text_xs().text_color(rgb(TEXT_DIM)).child(label))
        .child(div().text_sm().text_color(rgb(color)).child(freq))
        .child(div().text_xs().text_color(rgb(color)).child(status))
}

/// Compact toggle used for the Hold/Lockout columns.
fn mini(
    id: String,
    label: &'static str,
    on: bool,
    on_color: u32,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    let tint = if on_color == ACCENT {
        0x3a1f1d
    } else if on_color == CYAN {
        CYAN_BG
    } else {
        0x1d3327
    };
    div()
        .id(id)
        .px_1()
        .rounded_md()
        .border_1()
        .border_color(rgb(if on { on_color } else { GRID }))
        .bg(rgb(if on { tint } else { BACKGROUND }))
        .text_xs()
        .text_color(rgb(if on { on_color } else { TEXT_DIM }))
        .cursor_pointer()
        .child(label)
        .on_click(on_click)
}

/// Talkgroup table: one row per call followed by the trunk tracker, with Hold/Lockout toggles
/// and the button to move to the next call.
fn talkgroup_panel(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let header_text = ws
        .trunk_report
        .as_ref()
        .map_or("starting".to_string(), |report| report.header());
    let right = div()
        .flex()
        .items_center()
        .gap_2()
        .child(div().text_xs().text_color(rgb(CYAN)).child(header_text))
        .child(button(
            "tetra-call",
            "Call +",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.next_call();
                cx.notify();
            }),
        ));

    let mut rows: Vec<Div> = Vec::new();
    if let Some(report) = &ws.trunk_report {
        for call in &report.calls {
            rows.push(talkgroup_row(call, cx));
        }
        if report.calls.is_empty() {
            rows.push(hint("waiting for calls"));
        }
    } else {
        rows.push(hint("waiting for calls"));
    }

    panel(
        panel_header("Talkgroups", CYAN, Some(right)),
        div()
            .relative()
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .child(
                div()
                    .id("tetra-talkgroups")
                    .track_scroll(&ws.scroll_talkgroups)
                    .flex()
                    .flex_col()
                    .flex_1()
                    .min_h(px(0.0))
                    .overflow_y_scroll()
                    .children(rows),
            )
            .child(scroll_bar("tetra-talkgroups-bar", &ws.scroll_talkgroups)),
    )
}

/// One talkgroup row: the reused call line, the Hold/Lockout toggles and a priority stepper.
fn talkgroup_row(call: &TrunkCall, cx: &mut Context<Workspace>) -> Div {
    let call_id = call.call;
    let color = if call.selected { CYAN } else { TEXT };
    let held = call.hold;
    let locked = call.lockout;
    div()
        .flex()
        .items_center()
        .gap_1()
        .px_2()
        .h(px(22.0))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(
            div()
                .flex_1()
                .overflow_hidden()
                .whitespace_nowrap()
                .text_xs()
                .text_color(rgb(color))
                .child(call.line()),
        )
        .child(mini(
            format!("trunk-hold-{call_id}"),
            "Hold",
            held,
            CYAN,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_hold(call_id, !held);
                cx.notify();
            }),
        ))
        .child(mini(
            format!("trunk-lock-{call_id}"),
            "Lock",
            locked,
            ACCENT,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_lockout(call_id, !locked);
                cx.notify();
            }),
        ))
        .child(priority_stepper(call_id, call.priority, cx))
}

/// A compact +/- stepper for a talkgroup priority (0-15).
fn priority_stepper(call_id: u16, priority: u8, cx: &mut Context<Workspace>) -> Div {
    let down = priority.saturating_sub(1);
    let up = priority.saturating_add(1).min(15);
    div()
        .flex()
        .items_center()
        .child(step_button(
            format!("trunk-pri-minus-{call_id}"),
            "-",
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_priority(call_id, down);
                cx.notify();
            }),
        ))
        .child(
            div()
                .w(px(22.0))
                .flex()
                .justify_center()
                .text_xs()
                .text_color(rgb(CYAN))
                .child(format!("P{priority}")),
        )
        .child(step_button(
            format!("trunk-pri-plus-{call_id}"),
            "+",
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_priority(call_id, up);
                cx.notify();
            }),
        ))
}

/// A tiny neutral button for the priority stepper.
fn step_button(
    id: String,
    label: &'static str,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .px_1()
        .rounded_md()
        .border_1()
        .border_color(rgb(GRID))
        .bg(rgb(BACKGROUND))
        .text_xs()
        .text_color(rgb(TEXT))
        .cursor_pointer()
        .child(label)
        .on_click(on_click)
}

/// Cell info panel: control channel state, identity and the TN 1-4 grid of the followed
/// traffic carrier.
fn cell_panel(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let tetra = ws.status.get(&vfo.id).and_then(|s| s.tetra.as_ref());
    let lock = tetra.map(|t| t.lock);

    let (mcc_mnc, cc, sync, sync_color, state) = match lock {
        Some(TetraLock::Locked {
            mcc,
            mnc,
            colour_code,
        }) => (
            format!("{mcc} / {mnc}"),
            colour_code.to_string(),
            "acquired".to_string(),
            CYAN,
            "LOCKED",
        ),
        Some(TetraLock::Receiving) => (
            "-".to_string(),
            "-".to_string(),
            "searching".to_string(),
            AMBER,
            "SEARCHING",
        ),
        Some(TetraLock::Off) | None => (
            "-".to_string(),
            "-".to_string(),
            "waiting".to_string(),
            TEXT_DIM,
            "WAITING",
        ),
    };
    let dot_color = match lock {
        Some(TetraLock::Locked { .. }) => GREEN,
        Some(TetraLock::Receiving) => AMBER,
        Some(TetraLock::Off) | None => TEXT_DIM,
    };
    let control_freq = format!("{:.4} MHz", (ws.center_freq + vfo.offset_hz) / 1e6);
    let (ber, load) = tetra.map_or_else(
        || ("-".to_string(), "-".to_string()),
        |t| {
            (
                t.ber.map_or_else(
                    || "-".to_string(),
                    |b| format!("{:.1}%", f64::from(b) * 100.0),
                ),
                format!("{:.0}%", t.cpu_load * 100.0),
            )
        },
    );

    let control_card = div()
        .flex()
        .items_center()
        .gap_2()
        .flex_shrink_0()
        .p_2()
        .rounded_md()
        .bg(rgb(AMBER_BG))
        .border_1()
        .border_color(rgb(AMBER))
        .child(
            div()
                .w(px(7.0))
                .h(px(7.0))
                .rounded_full()
                .bg(rgb(dot_color)),
        )
        .child(
            div()
                .flex()
                .flex_col()
                .child(div().text_xs().text_color(rgb(AMBER)).child("CONTROL VFO"))
                .child(div().text_sm().text_color(rgb(AMBER)).child(control_freq)),
        )
        .child(div().flex_1())
        .child(div().text_xs().text_color(rgb(AMBER)).child(state));

    let chip = div()
        .px_2()
        .rounded_md()
        .border_1()
        .border_color(rgb(AMBER))
        .bg(rgb(AMBER_BG))
        .text_xs()
        .text_color(rgb(AMBER))
        .child(format!("CONTROL · {state}"));

    panel(
        panel_header("Cell & Timeslots", AMBER, Some(chip)),
        scrolling_body(
            "tetra-cell-bar",
            &ws.scroll_cell,
            div()
                .id("tetra-cell")
                .flex()
                .flex_col()
                .flex_1()
                .min_h(px(0.0))
                .overflow_y_scroll()
                .gap_2()
                .p_2()
                .child(control_card)
                .child(info_line("MCC / MNC", mcc_mnc, CYAN))
                .child(info_line("Colour code", cc, CYAN))
                .child(info_line("BSCH sync", sync, sync_color))
                .child(info_line("BER · CPU", format!("{ber} · {load}"), CYAN))
                .child(info_line(
                    "Radio load",
                    tetra
                        .and_then(|t| t.cell_load)
                        .map_or_else(|| "-".to_string(), |load| format!("{load} / 3")),
                    CYAN,
                ))
                .child(
                    div()
                        .flex_shrink_0()
                        .text_xs()
                        .text_color(rgb(TEXT_DIM))
                        .child("Timeslots · traffic carrier"),
                )
                .child(div().flex().gap_2().children(timeslot_tiles(ws))),
        ),
    )
}

/// The TN 1-4 tiles: state, owning call and usage marker of each timeslot.
fn timeslot_tiles(ws: &Workspace) -> Vec<Div> {
    let slots = ws.trunk_report.as_ref().map(|report| &report.timeslots);
    (0..4)
        .map(|index| {
            let slot = slots.map(|timeslots| &timeslots[index]);
            let traffic = slot.is_some_and(|s| s.state == TimeslotKind::Traffic);
            let (state, detail) = match slot {
                Some(s) if traffic => {
                    let mut detail = s
                        .owner
                        .map_or_else(|| "-".to_string(), |owner| format!("call {owner}"));
                    if let Some(marker) = s.marker {
                        detail.push_str(&format!(" · u{marker}"));
                    }
                    ("TCH".to_string(), detail)
                }
                _ => ("IDLE".to_string(), "-".to_string()),
            };
            let color = if traffic { CYAN } else { TEXT_DIM };
            div()
                .flex_1()
                .flex()
                .flex_col()
                .items_center()
                .justify_center()
                .gap_1()
                .h(px(58.0))
                .rounded_md()
                .overflow_hidden()
                .border_1()
                .border_color(rgb(if traffic { CYAN } else { GRID }))
                .bg(rgb(if traffic { CYAN_BG } else { BACKGROUND }))
                .child(
                    div()
                        .text_xs()
                        .text_color(rgb(if traffic { CYAN } else { TEXT_DIM }))
                        .child(format!("TN {}", index + 1)),
                )
                .child(div().text_sm().text_color(rgb(color)).child(state))
                .child(
                    div()
                        .overflow_hidden()
                        .whitespace_nowrap()
                        .text_xs()
                        .text_color(rgb(if traffic { CYAN } else { TEXT_DIM }))
                        .child(detail),
                )
        })
        .collect()
}

/// Static identity of the serving cell: network, location area and base station.
fn node_info_panel(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let tetra = ws.status.get(&vfo.id).and_then(|s| s.tetra.as_ref());
    let lock = tetra.map(|t| t.lock);

    let (mcc, mnc) = match lock {
        Some(TetraLock::Locked { mcc, mnc, .. }) => (mcc.to_string(), mnc.to_string()),
        _ => ("-".to_string(), "-".to_string()),
    };
    let lac = tetra
        .and_then(|t| t.location_area)
        .map_or_else(|| "-".to_string(), |area| area.to_string());
    let system_code = tetra.and_then(|t| t.system_code);
    let base_station = match (lock, system_code) {
        (Some(TetraLock::Locked { colour_code, .. }), Some(system_code)) => {
            format!("CC {colour_code:02} · SC {system_code:02}")
        }
        (Some(TetraLock::Locked { colour_code, .. }), None) => {
            format!("CC {colour_code:02}")
        }
        _ => "-".to_string(),
    };
    let carrier = match (
        tetra.and_then(|t| t.main_carrier),
        tetra.and_then(|t| t.main_freq_hz),
    ) {
        (Some(carrier), Some(hz)) => format!("{carrier} · {:.4} MHz", hz / 1e6),
        (Some(carrier), None) => carrier.to_string(),
        _ => "-".to_string(),
    };

    panel(
        panel_header(
            "Node Info",
            CYAN,
            Some(
                div()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child("serving cell"),
            ),
        ),
        scrolling_body(
            "tetra-node-info-bar",
            &ws.scroll_node,
            div()
                .id("tetra-node-info")
                .flex()
                .flex_col()
                .flex_1()
                .min_h(px(0.0))
                .overflow_y_scroll()
                .gap_1()
                .p_2()
                .child(info_line("MCC", mcc, CYAN))
                .child(info_line("MNC", mnc, CYAN))
                .child(info_line("LAC", lac, CYAN))
                .child(info_line("Base station", base_station, CYAN))
                .child(info_line("Main carrier", carrier, CYAN)),
        ),
    )
}

/// The rest of the BSCH and SYSINFO fields: sharing, service level, access parameters,
/// duplex plan, subscriber class and the service flags.
fn cell_data_panel(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let tetra = ws.status.get(&vfo.id).and_then(|s| s.tetra.as_ref());
    let dash = || "-".to_string();

    let pair = |a: Option<u8>, b: Option<u8>, labels: (&str, &str)| match (a, b) {
        (Some(a), Some(b)) => format!("{} {a} · {} {b}", labels.0, labels.1),
        _ => dash(),
    };

    let details = tetra.and_then(|t| t.cell_details);
    let ext_cc = details.map_or_else(dash, |d| format!("{:08X}", d.extended_colour_code));
    let frames = details.map_or_else(dash, |d| {
        format!(
            "SM {} · RF {} · SCL {} · NB {}",
            d.sharing_mode, d.reserved_frames, d.cell_service_level, d.neighbour_broadcast
        )
    });
    let flags = details.map_or_else(dash, |d| {
        let mut flags = Vec::new();
        if d.u_plane_dtx {
            flags.push("u-DTX");
        }
        if d.frame18_extension {
            flags.push("F18 ext");
        }
        if d.late_entry {
            flags.push("late entry");
        }
        if flags.is_empty() {
            "-".to_string()
        } else {
            flags.join(" · ")
        }
    });
    let tx_rx = tetra.map_or_else(dash, |t| {
        pair(t.ms_tx_power, t.rxlev_access_min, ("TX", "RxLev"))
    });
    let access = tetra.map_or_else(dash, |t| {
        pair(
            t.access_parameter,
            t.radio_downlink_timeout,
            ("AP", "timeout"),
        )
    });
    let duplex = tetra.map_or_else(dash, |t| {
        match (t.duplex_spacing, t.reverse, t.common_scch) {
            (Some(spacing), Some(reverse), Some(scch)) => format!(
                "{spacing} · {} · SCCH {scch}",
                if reverse { "reverse" } else { "normal" }
            ),
            _ => dash(),
        }
    });
    let hyperframe = tetra.map_or_else(dash, |t| match (t.hyperframe, t.cck_id) {
        (Some(hf), _) => format!("hyperframe {hf}"),
        (_, Some(cck)) => format!("CCK {cck}"),
        _ => dash(),
    });
    let subscriber = tetra.map_or_else(dash, |t| {
        match (t.subscriber_class, t.option_field, t.option_value) {
            (Some(class), Some(field), Some(value)) => {
                format!("class {class:04X} · opt {field}/0x{value:05X}")
            }
            _ => dash(),
        }
    });
    let services = tetra.and_then(|t| t.capabilities).map_or_else(dash, |c| {
        let list = c.list();
        if list.is_empty() {
            "none".to_string()
        } else {
            list
        }
    });

    panel(
        panel_header(
            "Cell Data",
            CYAN,
            Some(
                div()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child("BSCH · SYSINFO"),
            ),
        ),
        scrolling_body(
            "tetra-cell-data-bar",
            &ws.scroll_cell_data,
            div()
                .id("tetra-cell-data")
                .flex()
                .flex_col()
                .flex_1()
                .min_h(px(0.0))
                .overflow_y_scroll()
                .gap_1()
                .p_2()
                .child(info_line("Extended CC", ext_cc, CYAN))
                .child(info_line("Share / frames", frames, CYAN))
                .child(info_line("BSCH flags", flags, CYAN))
                .child(info_line("TX power", tx_rx, CYAN))
                .child(info_line("Access", access, CYAN))
                .child(info_line("Duplex", duplex, CYAN))
                .child(info_line("Hyperframe", hyperframe, CYAN))
                .child(info_line("Subscriber", subscriber, CYAN))
                .child(info_line("Services", services, CYAN)),
        ),
    )
}

/// Neighbour cells reported by the serving cell, newest broadcast first.
fn neighbour_cells_panel(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let tetra = ws.status.get(&vfo.id).and_then(|s| s.tetra.as_ref());
    let neighbours = tetra.map_or(&[][..], |t| t.neighbours.as_slice());
    let count = neighbours.len();

    let mut rows: Vec<Div> = Vec::new();
    for neighbour in neighbours {
        let frequency = match neighbour.freq_hz {
            Some(hz) => format!("{:.4} MHz · ch {}", hz / 1e6, neighbour.carrier),
            None => format!("ch {}", neighbour.carrier),
        };
        let cc = neighbour
            .colour_code
            .map_or_else(|| "-".to_string(), |code| code.to_string());
        let dbm = neighbour
            .signal_dbm
            .map_or_else(|| "-".to_string(), |level| format!("{level:.1}"));
        let mut detail: Vec<String> = vec![format!("load {}", neighbour.load)];
        if neighbour.reselection != 0 {
            detail.push(format!("resel {}", neighbour.reselection));
        }
        if let Some(extension) = neighbour.carrier_extension {
            detail.push(format!("ext {extension:03X}"));
        }
        if let Some(value) = neighbour.max_tx_power {
            detail.push(format!("TX {value}"));
        }
        if let Some(value) = neighbour.min_rx_level {
            detail.push(format!("RxLev {value}"));
        }
        if let Some(value) = neighbour.subscriber_class {
            detail.push(format!("class {value:04X}"));
        }
        if let Some(value) = neighbour.services {
            detail.push(format!("serv {value:03X}"));
        }
        if let Some(value) = neighbour.timeshare {
            detail.push(format!("ts {value}"));
        }
        if let Some(value) = neighbour.frame_offset {
            detail.push(format!("off {value}"));
        }
        if let Some(caps) = neighbour.capabilities() {
            let mut services = Vec::new();
            if caps.voice {
                services.push("voice");
            }
            if caps.circuit_data {
                services.push("data");
            }
            if caps.sndcp {
                services.push("SNDCP");
            }
            if caps.encryption {
                services.push("enc");
            }
            if caps.advanced_link {
                services.push("AL");
            }
            detail.push(if services.is_empty() {
                "no services".to_string()
            } else {
                services.join("/")
            });
        }
        detail.push(
            match neighbour.same_network {
                Some(true) => "same net",
                Some(false) => "foreign net",
                None => "-",
            }
            .to_string(),
        );
        let detail = detail.join(" · ");
        let detail_color = if neighbour.same_network == Some(false) {
            AMBER
        } else {
            TEXT_DIM
        };
        rows.push(
            div()
                .flex()
                .flex_col()
                .flex_shrink_0()
                .border_b_1()
                .border_color(rgb(GRID))
                .child(
                    div()
                        .flex()
                        .items_center()
                        .h(px(19.0))
                        .text_xs()
                        .child(
                            div()
                                .flex_1()
                                .overflow_hidden()
                                .whitespace_nowrap()
                                .text_color(rgb(if neighbour.synchronised { CYAN } else { TEXT }))
                                .child(frequency),
                        )
                        .child(
                            div()
                                .w(px(44.0))
                                .flex_shrink_0()
                                .text_right()
                                .text_color(rgb(CYAN))
                                .child(format!("{:02}", neighbour.id)),
                        )
                        .child(
                            div()
                                .w(px(34.0))
                                .flex_shrink_0()
                                .text_right()
                                .text_color(rgb(if neighbour.colour_code.is_some() {
                                    CYAN
                                } else {
                                    TEXT_DIM
                                }))
                                .child(cc),
                        )
                        .child(
                            div()
                                .w(px(52.0))
                                .flex_shrink_0()
                                .text_right()
                                .text_color(rgb(if neighbour.signal_dbm.is_some() {
                                    CYAN
                                } else {
                                    TEXT_DIM
                                }))
                                .child(dbm),
                        ),
                )
                .child(
                    div()
                        .overflow_hidden()
                        .whitespace_nowrap()
                        .text_xs()
                        .text_color(rgb(detail_color))
                        .child(detail),
                ),
        );
    }
    if rows.is_empty() {
        rows.push(
            div()
                .text_xs()
                .text_color(rgb(TEXT_DIM))
                .child("no neighbour cells reported"),
        );
    }

    let table_head = div()
        .flex()
        .items_center()
        .flex_shrink_0()
        .h(px(16.0))
        .text_xs()
        .text_color(rgb(TEXT_DIM))
        .child(div().flex_1().child("Frequency / ch"))
        .child(div().w(px(44.0)).flex_shrink_0().text_right().child("ID"))
        .child(div().w(px(34.0)).flex_shrink_0().text_right().child("CC"))
        .child(div().w(px(52.0)).flex_shrink_0().text_right().child("dBm"));

    panel(
        panel_header(
            "Neighbor Cells",
            CYAN,
            Some(
                div()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child(format!("{count} cells")),
            ),
        ),
        div()
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .gap_1()
            .p_2()
            .child(table_head)
            .child(
                div()
                    .relative()
                    .flex()
                    .flex_col()
                    .flex_1()
                    .min_h(px(0.0))
                    .child(
                        div()
                            .id("tetra-neighbours")
                            .track_scroll(&ws.scroll_neighbours)
                            .flex()
                            .flex_col()
                            .flex_1()
                            .min_h(px(0.0))
                            .overflow_y_scroll()
                            .children(rows),
                    )
                    .child(scroll_bar("tetra-neighbours-bar", &ws.scroll_neighbours)),
            )
            .child(
                div()
                    .flex_shrink_0()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child("CC and level are measured on monitored carriers · second line: broadcast parameters"),
            ),
    )
}

/// A key/value line for the cell info panel.
fn kv(key: &'static str, value: String, color: u32) -> Div {
    div()
        .flex()
        .justify_between()
        .px_3()
        .py_0()
        .text_xs()
        .child(div().text_color(rgb(TEXT_DIM)).child(key))
        .child(div().text_color(rgb(color)).child(value))
}

/// Activity Stream: voice calls, SDS, pre-coded status and MM in one chronological list
/// (newest first, all the rows the engine keeps), with quick filters (the status rows go with
/// the SDS filter). The list fills the panel and scrolls with its own scrollbar; a click on a
/// row selects it and copies it, Ctrl+C copies the selected row again, "Copy all" copies the
/// rows of the current filter.
fn call_log_panel(ws: &Workspace, cx: &mut Context<Workspace>) -> Div {
    let filter = ws.activity_filter;
    let activity: Vec<ActivityEvent> = ws
        .status
        .get(&ws.vfos[ws.active].id)
        .and_then(|s| s.tetra.as_ref())
        .map(|t| {
            t.activity
                .iter()
                .rev()
                .filter(|e| e.matches(filter))
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    let count = activity.len();
    let all_text = copy_all(&activity);

    let filters = div()
        .flex()
        .gap_1()
        .px_3()
        .py_1()
        .child(filter_button(
            ws,
            cx,
            ActivityFilter::All,
            "activity-all",
            "All",
            CYAN,
        ))
        .child(filter_button(
            ws,
            cx,
            ActivityFilter::Voice,
            "activity-voice",
            "Voice",
            CYAN,
        ))
        .child(filter_button(
            ws,
            cx,
            ActivityFilter::Sds,
            "activity-sds",
            "SDS",
            GREEN,
        ))
        .child(filter_button(
            ws,
            cx,
            ActivityFilter::Mm,
            "activity-mm",
            "MM",
            AMBER,
        ))
        .child(filter_button(
            ws,
            cx,
            ActivityFilter::Net,
            "activity-net",
            "Net",
            FREQ_ZERO,
        ))
        .child(filter_button(
            ws,
            cx,
            ActivityFilter::Data,
            "activity-data",
            "Data",
            TRACE,
        ))
        .child(div().flex_1())
        .child(mini(
            "activity-copy-all".to_string(),
            "Copy all",
            false,
            CYAN,
            move |_: &ClickEvent, _, cx: &mut App| {
                if !all_text.is_empty() {
                    cx.write_to_clipboard(ClipboardItem::new_string(all_text.clone()));
                }
            },
        ));

    let list = if activity.is_empty() {
        div()
            .id("tetra-activity-empty")
            .track_scroll(&ws.scroll_activity)
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            .child(hint("waiting for TETRA activity"))
    } else {
        let rows: Vec<Stateful<Div>> = activity
            .iter()
            .enumerate()
            .map(|(i, e)| activity_row(ws, cx, i, e))
            .collect();
        div()
            .id("tetra-activity-list")
            .track_scroll(&ws.scroll_activity)
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            // Room for the scrollbar drawn over the right edge.
            .pr_3()
            .children(rows)
    };
    // The list is absolutely placed over the whole body, so it always takes all the height of
    // the panel (and scrolls inside it) whatever the number of rows.
    let list = div()
        .relative()
        .flex()
        .flex_col()
        .flex_1()
        .min_h(px(0.0))
        .child(div().absolute().inset_0().flex().flex_col().child(list))
        .child(scroll_bar("tetra-activity-bar", &ws.scroll_activity));

    panel(
        panel_header(
            "Activity Stream",
            CYAN,
            Some(
                div()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child(format!("{count} events")),
            ),
        ),
        div()
            .id("tetra-activity")
            .track_focus(&ws.activity_focus)
            .on_key_down(cx.listener(|view, e: &KeyDownEvent, _, cx| {
                let k = &e.keystroke;
                if k.modifiers.secondary()
                    && k.key.eq_ignore_ascii_case("c")
                    && let Some((_, line)) = &view.activity_selected
                {
                    cx.write_to_clipboard(ClipboardItem::new_string(line.clone()));
                    cx.stop_propagation();
                }
            }))
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .child(filters)
            .child(list),
    )
}

/// One filter toggle of the activity stream.
fn filter_button(
    ws: &Workspace,
    cx: &mut Context<Workspace>,
    filter: ActivityFilter,
    id: &'static str,
    label: &'static str,
    color: u32,
) -> Stateful<Div> {
    mini(
        id.to_string(),
        label,
        ws.activity_filter == filter,
        color,
        cx.listener(move |view, _: &ClickEvent, _, cx| {
            view.activity_filter = filter;
            cx.notify();
        }),
    )
}

/// One row of the activity stream: coloured badge, time and the decoded text. A click selects
/// the row (highlighted) and copies it; the activity panel takes the focus for Ctrl+C.
fn activity_row(
    ws: &Workspace,
    cx: &mut Context<Workspace>,
    index: usize,
    event: &ActivityEvent,
) -> Stateful<Div> {
    let color = match event {
        ActivityEvent::Voice(_) => CYAN,
        ActivityEvent::Sds(_) | ActivityEvent::Status(_) => GREEN,
        ActivityEvent::Mm(_) => AMBER,
        ActivityEvent::Sec(_) => ACCENT,
        ActivityEvent::Cell(_) => FREQ_ZERO,
        ActivityEvent::Data(_) => TRACE,
    };
    let line = event.copy_line();
    let key = (event.at(), line.clone());
    let selected = ws.activity_selected.as_ref() == Some(&key);
    div()
        .id(("tetra-activity-row", index))
        .flex()
        .flex_none()
        .items_center()
        .gap_2()
        .px_3()
        .py_0()
        .text_xs()
        .cursor_pointer()
        .bg(if selected {
            rgba(CYAN_BG << 8 | 0xff)
        } else {
            rgba(0)
        })
        .hover(|d| d.bg(rgb(PANEL2)))
        .child(
            div()
                .w(px(44.0))
                .text_color(rgb(color))
                .child(event.badge()),
        )
        .child(
            div()
                .w(px(58.0))
                .text_color(rgb(TEXT_DIM))
                .child(event.time()),
        )
        .child(
            div()
                .flex_1()
                .min_w(px(0.0))
                .truncate()
                .text_color(rgb(TEXT))
                .child(event.text()),
        )
        .on_click(cx.listener(move |view, _: &ClickEvent, window, cx| {
            cx.write_to_clipboard(ClipboardItem::new_string(line.clone()));
            view.activity_selected = Some(key.clone());
            view.activity_focus.focus(window, cx);
            cx.notify();
        }))
}

/// EDACS layout: site header, calls with NFM/ProVoice/Emergency badges, the editable LCN table
/// and the EDACS call log.
fn render_edacs(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    div()
        .flex()
        .flex_col()
        .flex_1()
        .child(edacs_head(ws))
        .child(
            div()
                .flex()
                .flex_col()
                .flex_1()
                .gap_2()
                .p_2()
                .child(
                    div()
                        .flex()
                        .flex_1()
                        .gap_2()
                        .child(edacs_calls_panel(ws, cx).flex_grow(1.4))
                        .child(edacs_site_panel(ws, cx).flex_grow(1.0)),
                )
                .child(edacs_log_panel(ws).flex_1()),
        )
}

/// Top bar of the EDACS view: control-channel state and the Control/Traffic VFO cards.
fn edacs_head(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let status = ws.status.get(&vfo.id).and_then(|s| s.edacs.as_ref());
    let report = ws.edacs_report.as_ref();
    let (dot, label) = match status {
        Some(s) if s.sync => (GREEN, "SYNC"),
        Some(_) => (AMBER, "SEARCHING"),
        None => (TEXT_DIM, "WAITING"),
    };
    let detail = report.map_or_else(
        || "waiting for the control channel".to_string(),
        |r| r.site_line(),
    );
    let control_freq = format!("{:.4} MHz", (ws.center_freq + vfo.offset_hz) / 1e6);
    let control_status = status.map_or_else(
        || "waiting".to_string(),
        |s| format!("{} frames · {} messages", s.frames, s.messages),
    );
    let (traffic_freq, traffic_status) = match report {
        Some(report) => {
            let freq = report
                .selected
                .and_then(|lcn| report.calls.iter().find(|c| c.lcn == lcn))
                .and_then(|c| c.freq_hz)
                .map_or_else(|| "-".to_string(), |hz| format!("{:.4} MHz", hz / 1e6));
            (freq, format!("following {} calls", report.calls.len()))
        }
        None => ("-".to_string(), "no calls".to_string()),
    };
    let traffic_color = if report.is_some_and(|r| !r.calls.is_empty()) {
        CYAN
    } else {
        TEXT_DIM
    };
    div()
        .flex()
        .items_center()
        .flex_wrap()
        .gap_3()
        .px_3()
        .py_2()
        .bg(rgb(PANEL))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(
            div()
                .flex()
                .items_center()
                .gap_2()
                .child(div().text_color(rgb(dot)).child("●"))
                .child(div().text_sm().text_color(rgb(dot)).child(label)),
        )
        .child(div().text_sm().text_color(rgb(TEXT_DIM)).child(detail))
        .child(div().flex_1())
        .child(vfo_card("Control VFO", control_freq, control_status, AMBER))
        .child(vfo_card(
            "Traffic VFO",
            traffic_freq,
            traffic_status,
            traffic_color,
        ))
}

/// EDACS calls: one row per followed LCN with badges and Hold/Lockout/priority controls.
fn edacs_calls_panel(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let header_text = ws
        .edacs_report
        .as_ref()
        .map_or("starting".to_string(), |r| r.header());
    let mut rows: Vec<Div> = Vec::new();
    if let Some(report) = &ws.edacs_report {
        for call in &report.calls {
            rows.push(edacs_call_row(call, cx));
        }
        if report.calls.is_empty() {
            rows.push(hint("waiting for calls"));
        }
    } else {
        rows.push(hint("waiting for calls"));
    }
    panel(
        panel_header(
            "Calls",
            CYAN,
            Some(div().text_xs().text_color(rgb(CYAN)).child(header_text)),
        ),
        div()
            .id("edacs-calls")
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            .children(rows),
    )
}

/// One EDACS call row.
fn edacs_call_row(call: &crate::edacs::EdacsCallView, cx: &mut Context<Workspace>) -> Div {
    let call_id = u16::from(call.lcn);
    let color = if call.selected { CYAN } else { TEXT };
    let held = call.hold;
    let locked = call.lockout;
    div()
        .flex()
        .items_center()
        .gap_1()
        .px_2()
        .h(px(22.0))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(
            div()
                .flex_1()
                .overflow_hidden()
                .whitespace_nowrap()
                .text_xs()
                .text_color(rgb(color))
                .child(call.line()),
        )
        .child(mini(
            format!("edacs-hold-{call_id}"),
            "Hold",
            held,
            CYAN,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_hold(call_id, !held);
                cx.notify();
            }),
        ))
        .child(mini(
            format!("edacs-lock-{call_id}"),
            "Lock",
            locked,
            ACCENT,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_lockout(call_id, !locked);
                cx.notify();
            }),
        ))
        .child(priority_stepper(call_id, call.priority, cx))
}

/// Site identity, adjacent sites and the editable LCN table.
fn edacs_site_panel(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let report = ws.edacs_report.clone();
    let mut body = vec![
        kv(
            "System",
            report
                .as_ref()
                .and_then(|r| r.system_id)
                .map_or_else(|| "-".to_string(), |id| format!("{id:04X}")),
            TEXT,
        ),
        kv(
            "Site",
            report
                .as_ref()
                .and_then(|r| r.site_id)
                .map_or_else(|| "-".to_string(), |id| id.to_string()),
            TEXT,
        ),
        kv(
            "Control LCN",
            report
                .as_ref()
                .and_then(|r| r.control_lcn)
                .map_or_else(|| "-".to_string(), |lcn| lcn.to_string()),
            AMBER,
        ),
    ];
    if let Some(report) = &report {
        for (site, lcn, status) in report.adjacent.iter().take(3) {
            body.push(kv(
                "Neighbor",
                format!("{site:04X}  LCN {lcn}  state {status}"),
                TEXT_DIM,
            ));
        }
    }
    let input = ws.edacs_table_input.clone();
    body.push(
        div()
            .flex()
            .items_center()
            .gap_2()
            .px_3()
            .pt_2()
            .child(div().text_xs().text_color(rgb(TEXT_DIM)).child("LCN / MHz"))
            .child(
                Input::new(&input)
                    .id("edacs-lcn-map")
                    .flex_1()
                    .bg(rgb(BACKGROUND))
                    .border_color(rgb(GRID)),
            )
            .child(button(
                "edacs-lcn-apply",
                "Apply",
                false,
                cx.listener(|view, _: &ClickEvent, _, cx| {
                    view.apply_edacs_table(cx);
                    cx.notify();
                }),
            )),
    );
    if let Some(report) = &report {
        for (lcn, freq) in &report.table {
            body.push(row(format!(
                "LCN {lcn:>2}  {}",
                freq.map_or_else(|| "---".to_string(), |hz| format!("{:.4} MHz", hz / 1e6))
            )));
        }
    }
    panel(
        panel_header("Site · LCN table", CYAN, None),
        div()
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_hidden()
            .pt_1()
            .children(body),
    )
}

/// EDACS call log: control-channel messages, newest first.
fn edacs_log_panel(ws: &Workspace) -> Div {
    let rows: Vec<Div> = ws
        .events
        .latest(PANEL_CAPACITY)
        .filter(|event| event.protocol == "EDACS")
        .take(EDACS_LOG_ROWS)
        .map(|event| row(event.line()))
        .collect();
    let count = rows.len();
    let body = if rows.is_empty() {
        div()
            .id("edacs-log")
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            .children(vec![hint("waiting for EDACS messages")])
    } else {
        div()
            .id("edacs-log")
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            .children(rows)
    };
    panel(
        panel_header(
            "Call Log",
            CYAN,
            Some(
                div()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child(format!("{count} events")),
            ),
        ),
        body,
    )
}

fn render_dmr(workspace: &mut Workspace, window: &mut Window, cx: &mut Context<Workspace>) -> Div {
    if workspace.dmr_input_dirty {
        let name = workspace.dmr_name_text.clone();
        let control = workspace.dmr_control_text.clone();
        let table = workspace.dmr_table_text.clone();
        workspace.dmr_input_dirty = false;
        workspace
            .dmr_name_input
            .update(cx, |state, cx| state.set_value(name, window, cx));
        workspace
            .dmr_control_input
            .update(cx, |state, cx| state.set_value(control, window, cx));
        workspace
            .dmr_table_input
            .update(cx, |state, cx| state.set_value(table, window, cx));
    }
    let ws = workspace;
    div()
        .flex()
        .flex_col()
        .flex_1()
        .min_h(px(0.0))
        .child(dmr_head(ws))
        .child(
            div()
                .flex()
                .flex_col()
                .flex_1()
                .gap_2()
                .p_2()
                .child(
                    div()
                        .flex()
                        .flex_1()
                        .gap_2()
                        .child(dmr_calls_panel(ws, cx).flex_grow(1.4))
                        .child(dmr_site_panel(ws, cx).flex_grow(1.0)),
                )
                .child(dmr_log_panel(ws).flex_1()),
        )
}

fn dmr_head(ws: &Workspace) -> Div {
    let vfo = &ws.vfos[ws.active];
    let status = ws.status.get(&vfo.id).and_then(|s| s.dmr.as_ref());
    let report = ws.dmr_report.as_ref();
    let (dot, label) = match status {
        Some(s) if s.bursts > 0 => (GREEN, "SYNC"),
        Some(_) => (AMBER, "SEARCHING"),
        None => (TEXT_DIM, "WAITING"),
    };
    let detail = report.map_or_else(
        || "waiting for the control channel".to_string(),
        |r| r.site_line(),
    );
    let control_freq = format!("{:.4} MHz", (ws.center_freq + vfo.offset_hz) / 1e6);
    let control_status = status.map_or_else(
        || "waiting".to_string(),
        |s| {
            format!(
                "{} bursts · {} messages · {} CRC bad",
                s.bursts, s.messages, s.content_bad
            )
        },
    );
    let traffic_freq = report
        .and_then(|r| {
            let selected = r.selected?;
            r.tracked
                .iter()
                .find(|c| c.call_id() == Some(selected))
                .and_then(|c| c.freq_hz)
        })
        .map_or_else(
            || "--- MHz".to_string(),
            |hz| format!("{:.4} MHz", hz / 1e6),
        );
    let traffic_status = report.map_or_else(
        || "following 0 calls".to_string(),
        |r| format!("following {} calls", r.tracked.len()),
    );
    let traffic_color = if report.is_some_and(|r| !r.tracked.is_empty()) {
        CYAN
    } else {
        TEXT_DIM
    };
    div()
        .flex()
        .items_center()
        .flex_wrap()
        .gap_3()
        .px_3()
        .py_2()
        .bg(rgb(PANEL))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(
            div()
                .flex()
                .items_center()
                .gap_2()
                .child(div().text_color(rgb(dot)).child("●"))
                .child(div().text_sm().text_color(rgb(dot)).child(label)),
        )
        .child(div().text_sm().text_color(rgb(TEXT_DIM)).child(detail))
        .child(div().flex_1())
        .child(vfo_card("Control VFO", control_freq, control_status, AMBER))
        .child(vfo_card(
            "Traffic VFO",
            traffic_freq,
            traffic_status,
            traffic_color,
        ))
}

fn dmr_calls_panel(ws: &Workspace, cx: &mut Context<Workspace>) -> Div {
    let report = ws.dmr_report.as_ref();
    let header_text = report.map_or_else(|| "starting".to_string(), |r| r.header());
    let mut rows = Vec::new();
    if let Some(report) = report {
        for call in &report.tracked {
            if let Some(row) = dmr_call_row(call, cx) {
                rows.push(row);
            }
        }
    }
    if rows.is_empty() {
        rows.push(hint("waiting for calls"));
    }
    panel(
        panel_header(
            "Calls",
            CYAN,
            Some(div().text_xs().text_color(rgb(CYAN)).child(header_text)),
        ),
        div()
            .id("dmr-calls")
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            .children(rows),
    )
}

fn dmr_call_row(call: &crate::dmr::DmrCallView, cx: &mut Context<Workspace>) -> Option<Div> {
    let call_id = call.call_id()?;
    let color = if call.selected { CYAN } else { TEXT };
    let held = call.hold;
    let locked = call.lockout;
    let row = div()
        .id(("dmr-call", usize::from(call_id)))
        .flex()
        .items_center()
        .gap_1()
        .px_2()
        .h(px(22.0))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(
            div()
                .flex_1()
                .overflow_hidden()
                .whitespace_nowrap()
                .text_xs()
                .text_color(rgb(color))
                .child(call.trunk_line()),
        )
        .child(mini(
            format!("dmr-hold-{call_id}"),
            "Hold",
            held,
            CYAN,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_hold(call_id, !held);
                cx.notify();
            }),
        ))
        .child(mini(
            format!("dmr-lock-{call_id}"),
            "Lock",
            locked,
            ACCENT,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_call_lockout(call_id, !locked);
                cx.notify();
            }),
        ))
        .child(priority_stepper(call_id, call.priority, cx))
        .cursor_pointer()
        .on_click(cx.listener(move |view, _: &ClickEvent, _, cx| {
            view.select_call(Some(call_id));
            cx.notify();
        }));
    Some(div().child(row))
}

fn dmr_site_panel(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let report = ws.dmr_report.as_ref().cloned().unwrap_or_default();
    let mut body = Vec::new();
    if !ws.dmr_sites.is_empty() {
        let selected = ws.dmr_selected;
        let tabs = ws
            .dmr_sites
            .iter()
            .enumerate()
            .map(|(index, site)| {
                let freq_label = format!("{:.4} MHz", site.control_hz / 1e6);
                let label = if site.control_hz <= 0.0 || site.name == freq_label {
                    site.name.clone()
                } else {
                    format!("{} · {}", site.name, freq_label)
                };
                let active = index == selected;
                div()
                    .id(SharedString::from(format!("dmr-site-{index}")))
                    .px_2()
                    .rounded_md()
                    .border_1()
                    .border_color(rgb(if active { ACCENT } else { GRID }))
                    .bg(rgb(if active { 0x3a1f1d } else { BACKGROUND }))
                    .cursor_pointer()
                    .text_sm()
                    .child(label)
                    .on_click(cx.listener(move |view, _: &ClickEvent, window, cx| {
                        view.select_dmr_site(index, window, cx);
                        cx.notify();
                    }))
            })
            .collect::<Vec<_>>();
        body.push(
            div()
                .flex()
                .flex_wrap()
                .gap_1()
                .px_3()
                .pt_2()
                .children(tabs),
        );
    }
    if let Some(system) = report.system_id {
        body.push(kv("System", format!("{system:04X}"), TEXT));
    }
    if let Some(site) = report.site_id {
        body.push(kv("Site", site.to_string(), TEXT));
    }
    body.push(kv(
        "Color Code",
        report
            .color_code
            .map_or_else(|| "-".to_string(), |cc| cc.to_string()),
        AMBER,
    ));
    if let Some(status) = ws
        .status
        .get(&ws.vfos[ws.active].id)
        .and_then(|s| s.dmr.as_ref())
    {
        body.push(kv(
            "CRC bad",
            status.content_bad.to_string(),
            if status.content_bad > 0 {
                ACCENT
            } else {
                TEXT_DIM
            },
        ));
    }
    body.push(kv("CSBK", report.csbk_count.to_string(), AMBER));
    if let Some(last) = &report.last_csbk {
        body.push(kv("Last", last.clone(), TEXT_DIM));
    }
    for neighbor in &report.neighbors {
        let tier = match neighbor.tier {
            heterodyne_decoders::dmr::CsbkTier::ConnectPlus => "CON+",
            heterodyne_decoders::dmr::CsbkTier::CapacityPlus => "CAP+",
            _ => "DMR",
        };
        let sites: Vec<String> = neighbor.sites.iter().map(|site| site.to_string()).collect();
        let sites = if sites.is_empty() {
            "none".to_string()
        } else {
            sites.join(" ")
        };
        let detail = if neighbor.tier == heterodyne_decoders::dmr::CsbkTier::CapacityPlus {
            format!(
                "site {} · LSN {} · {} {}",
                neighbor.site.unwrap_or(0),
                neighbor.rest_lsn.unwrap_or(0),
                if neighbor.asynchronous {
                    "async"
                } else {
                    "sync"
                },
                sites
            )
        } else {
            format!("adjacent {sites}")
        };
        body.push(row(format!("{tier} neighbors: {detail}")));
    }
    if let Some(preamble) = &report.preamble {
        body.push(row(format!(
            "CAP+ preamble: {} {}  {} blocks  to {} from {}  LSN {}",
            if preamble.data { "data" } else { "CSBK" },
            if preamble.group {
                "group"
            } else {
                "individual"
            },
            preamble.blocks,
            preamble.target,
            preamble.source,
            preamble.rest_lsn
        )));
    }
    if let Some(data) = &report.data_revert {
        body.push(row(format!(
            "CAP+ data {}: target {}  window {}  superframe {}",
            if data.granted { "grant" } else { "revert" },
            data.target,
            data.window,
            data.superframe
        )));
    }
    let name_input = ws.dmr_name_input.clone();
    let control_input = ws.dmr_control_input.clone();
    let input = ws.dmr_table_input.clone();
    let learn = ws.dmr_learn;
    let pending = ws.dmr_delete_pending;
    body.push(
        div()
            .flex()
            .items_center()
            .gap_2()
            .px_3()
            .pt_2()
            .child(div().text_xs().text_color(rgb(TEXT_DIM)).child("Name"))
            .child(
                Input::new(&name_input)
                    .id("dmr-site-name")
                    .flex_1()
                    .bg(rgb(BACKGROUND))
                    .border_color(rgb(GRID)),
            )
            .child(
                div()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child("Control MHz"),
            )
            .child(
                Input::new(&control_input)
                    .id("dmr-site-control")
                    .flex_1()
                    .bg(rgb(BACKGROUND))
                    .border_color(rgb(GRID)),
            ),
    );
    let mut actions = div()
        .flex()
        .items_center()
        .flex_wrap()
        .gap_2()
        .px_3()
        .pt_2()
        .child(div().text_xs().text_color(rgb(TEXT_DIM)).child("CH / MHz"))
        .child(
            Input::new(&input)
                .id("dmr-channel-map")
                .flex_1()
                .bg(rgb(BACKGROUND))
                .border_color(rgb(GRID)),
        )
        .child(button(
            "dmr-site-apply",
            "Apply",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.apply_dmr_site(cx);
                cx.notify();
            }),
        ))
        .child(button(
            "dmr-learn-toggle",
            if learn { "Learn on" } else { "Learn off" },
            learn,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_dmr_learn();
                cx.notify();
            }),
        ))
        .child(button(
            "dmr-site-save",
            "Save site",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.save_dmr_site();
                cx.notify();
            }),
        ));
    if pending {
        actions = actions
            .child(button(
                "dmr-site-delete-cancel",
                "Cancel",
                false,
                cx.listener(|view, _: &ClickEvent, _, cx| {
                    view.cancel_delete_dmr_site();
                    cx.notify();
                }),
            ))
            .child(button(
                "dmr-site-delete-confirm",
                "Confirm delete",
                true,
                cx.listener(|view, _: &ClickEvent, _, cx| {
                    view.remove_dmr_site();
                    cx.notify();
                }),
            ));
    } else {
        actions = actions.child(button(
            "dmr-site-delete",
            "Delete",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.request_delete_dmr_site();
                cx.notify();
            }),
        ));
    }
    body.push(actions);
    let mut entries: BTreeMap<u16, (Option<f64>, &'static str)> = BTreeMap::new();
    if let Some(site) = ws.dmr_sites.get(ws.dmr_selected) {
        if let Ok(table) = heterodyne_trunk::DmrChannelTable::parse(&site.table) {
            for (channel, hz) in table.entries() {
                entries.insert(channel, (Some(hz), "manual"));
            }
        }
        if let Ok(table) = heterodyne_trunk::DmrChannelTable::parse(&site.learned) {
            for (channel, hz) in table.entries() {
                entries.entry(channel).or_insert((Some(hz), "learned"));
            }
        }
    }
    for (channel, freq) in &report.table {
        entries
            .entry(*channel)
            .or_insert((*freq, if freq.is_some() { "live" } else { "unmapped" }));
    }
    for (channel, (freq, origin)) in entries {
        let freq = freq.map_or_else(|| "---".to_string(), |hz| format!("{:.4} MHz", hz / 1e6));
        body.push(row(format!("CH {channel:>2}  {freq}  [{origin}]")));
    }
    panel(
        panel_header("Site · channels", CYAN, None),
        div()
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_hidden()
            .pt_1()
            .children(body),
    )
}

fn dmr_log_panel(ws: &Workspace) -> Div {
    let rows: Vec<Div> = ws
        .events
        .latest(PANEL_CAPACITY)
        .filter(|event| event.protocol == "DMR")
        .take(EDACS_LOG_ROWS)
        .map(|event| row(event.line()))
        .collect();
    let count = rows.len();
    let body = if rows.is_empty() {
        div()
            .id("dmr-log")
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            .children(vec![hint("waiting for DMR messages")])
    } else {
        div()
            .id("dmr-log")
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .overflow_y_scroll()
            .children(rows)
    };
    panel(
        panel_header(
            "Call Log",
            CYAN,
            Some(
                div()
                    .text_xs()
                    .text_color(rgb(TEXT_DIM))
                    .child(format!("{count} events")),
            ),
        ),
        body,
    )
}
