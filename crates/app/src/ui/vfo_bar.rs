//! VFO pills of the top bar and the source readout of the status bar.
//!
//! One pill per VFO: colored dot and number, compact frequency, mode, mute, volume and a small
//! squelch light; a VFO outside the sampled band is greyed out and says so. A click on the pill selects the VFO; mute, volume and remove do not.

use std::cell::Cell;
use std::rc::Rc;

use gpui_kit::*;

use crate::ui::radio::{MAX_DB, MIN_DB};
use crate::ui::theme::{
    ACCENT, AMBER, BACKGROUND, GREEN, GRID, OTHER_VFO, TEXT, TEXT_DIM, vfo_color, with_alpha,
};
use crate::ui::workspace::{MAX_VFOS, VFO_VOLUME_STEP, VfoState, Workspace};

/// Width of the volume bar of a pill, in pixels.
const VOLUME_WIDTH: f32 = 70.0;
/// Opacity of a muted pill.
const MUTED_OPACITY: f32 = 0.45;

/// Mode shown in a pill: the digital decoder when it takes over the audio, otherwise the
/// demodulator.
pub(crate) fn pill_mode(vfo: &VfoState) -> &'static str {
    if vfo.dmr {
        "DMR"
    } else if vfo.tetra {
        "TETRA"
    } else if vfo.edacs {
        "EDACS"
    } else {
        vfo.kind.label()
    }
}

/// Text after the frequency in a pill: the mode, or a warning while the VFO is outside the band.
pub(crate) fn pill_label(vfo: &VfoState, out_of_band: bool) -> &'static str {
    if out_of_band {
        "out of band"
    } else {
        pill_mode(vfo)
    }
}

/// Compact frequency of a pill: MHz with four decimals (100 Hz).
pub(crate) fn pill_freq(hz: f64) -> String {
    format!("{:.4}", hz / 1e6)
}

/// Fraction of the volume bar under the horizontal position `x`.
pub(crate) fn volume_at(x: f32, left: f32, width: f32) -> f32 {
    if width <= 0.0 {
        return 0.0;
    }
    ((x - left) / width).clamp(0.0, 1.0)
}

/// Volume after `notches` of the mouse wheel (up = louder).
pub(crate) fn wheel_volume(volume: f32, notches: f32) -> f32 {
    (volume + notches * VFO_VOLUME_STEP).clamp(0.0, 1.0)
}

/// The row of VFO pills, followed by the "+" that adds one.
pub(crate) fn vfo_pills(ws: &Workspace, cx: &mut Context<Workspace>) -> Div {
    let mut row = div().flex().items_center().gap_1().on_mouse_up(
        MouseButton::Left,
        cx.listener(|view, _: &MouseUpEvent, _, _| view.pill_drag = None),
    );
    for (index, vfo) in ws.vfos.iter().enumerate() {
        row = row.child(pill(ws, index, vfo, cx));
    }
    if ws.vfos.len() < MAX_VFOS {
        row = row.child(
            div()
                .id("vfo-add")
                .flex()
                .items_center()
                .justify_center()
                .h(px(24.0))
                .w(px(26.0))
                .rounded_full()
                .border_1()
                .border_color(rgb(GRID))
                .text_color(rgb(TEXT))
                .hover(|style| style.bg(rgb(GRID)))
                .cursor_pointer()
                .child("+")
                .on_click(cx.listener(|view, _: &ClickEvent, _, cx| {
                    view.add_vfo();
                    cx.notify();
                })),
        );
    }
    row
}

fn pill(ws: &Workspace, index: usize, vfo: &VfoState, cx: &mut Context<Workspace>) -> Div {
    let color = vfo_color(index);
    let selected = index == ws.active;
    let live = ws.status.get(&vfo.id);
    let squelch_open = vfo.squelch_dbfs.is_some() && live.is_some_and(|s| s.squelch_open);

    let mut pill = div()
        .flex()
        .items_center()
        .gap(px(6.0))
        .h(px(24.0))
        .px_2()
        .rounded_full()
        .whitespace_nowrap()
        .cursor_pointer()
        .on_mouse_down(
            MouseButton::Left,
            cx.listener(move |view, _: &MouseDownEvent, _, cx| {
                view.select_vfo(index);
                cx.notify();
            }),
        );
    pill = if selected {
        pill.border_2()
            .border_color(rgb(color))
            .bg(with_alpha(color, 0x1a))
    } else {
        pill.border_1().border_color(rgb(GRID))
    };
    // Outside the sampled band the VFO keeps its frequency but does not run: greyed out.
    let out_of_band = vfo.out_of_band(ws.source_info.sample_rate);
    if vfo.muted || out_of_band {
        pill = pill.opacity(MUTED_OPACITY);
    }

    pill = pill
        .child(div().text_color(rgb(color)).child("●"))
        .child(div().text_color(rgb(TEXT)).child(format!("{}", index + 1)))
        .child(div().child(pill_freq(ws.center_freq + vfo.offset_hz)))
        .child(
            div()
                .text_xs()
                .text_color(rgb(if out_of_band { AMBER } else { TEXT_DIM }))
                .child(pill_label(vfo, out_of_band)),
        )
        .child(mute_button(index, vfo.muted, cx))
        .child(volume_bar(index, vfo.volume, color, cx))
        .child(
            div()
                .w(px(7.0))
                .h(px(7.0))
                .rounded_full()
                .bg(rgb(if squelch_open { GREEN } else { GRID })),
        );
    if selected && ws.vfos.len() > 1 {
        pill = pill.child(
            div()
                .id(("vfo-remove", index))
                .px_1()
                .text_color(rgb(TEXT_DIM))
                .hover(|style| style.text_color(rgb(ACCENT)))
                .child("×")
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(|view, _: &MouseDownEvent, _, cx| {
                        cx.stop_propagation();
                        view.remove_vfo();
                        cx.notify();
                    }),
                ),
        );
    }
    pill
}

/// "M": red while the VFO is muted.
fn mute_button(index: usize, muted: bool, cx: &mut Context<Workspace>) -> Stateful<Div> {
    div()
        .id(("vfo-mute", index))
        .flex()
        .items_center()
        .justify_center()
        .w(px(16.0))
        .h(px(16.0))
        .rounded_sm()
        .border_1()
        .text_xs()
        .border_color(rgb(if muted { ACCENT } else { GRID }))
        .bg(rgb(if muted { ACCENT } else { BACKGROUND }))
        .text_color(rgb(if muted { BACKGROUND } else { TEXT_DIM }))
        .child("M")
        .on_mouse_down(
            MouseButton::Left,
            cx.listener(move |view, _: &MouseDownEvent, _, cx| {
                cx.stop_propagation();
                view.toggle_mute(index);
                cx.notify();
            }),
        )
}

/// Volume bar: click or drag sets the volume, the wheel moves it by [`VFO_VOLUME_STEP`].
fn volume_bar(index: usize, volume: f32, color: u32, cx: &mut Context<Workspace>) -> Stateful<Div> {
    // Where the bar was painted: the mouse handlers turn the pointer into a fraction with it.
    let bounds: Rc<Cell<Option<Bounds<Pixels>>>> = Rc::new(Cell::new(None));
    let painted = bounds.clone();
    let on_down = bounds.clone();
    let on_move = bounds;
    div()
        .id(("vfo-volume", index))
        .w(px(VOLUME_WIDTH))
        .h(px(14.0))
        .child(
            canvas(
                |_, _, _| (),
                move |bounds, _, window, _| {
                    painted.set(Some(bounds));
                    let track_h = px(4.0);
                    let top = bounds.origin.y + (bounds.size.height - track_h) / 2.0;
                    let track = Bounds::new(
                        point(bounds.origin.x, top),
                        size(bounds.size.width, track_h),
                    );
                    window.paint_quad(fill(track, rgb(GRID)).corner_radii(px(2.0)));
                    let mut level = track;
                    level.size.width = bounds.size.width * volume.clamp(0.0, 1.0);
                    window.paint_quad(fill(level, rgb(color)).corner_radii(px(2.0)));
                },
            )
            .size_full(),
        )
        .on_mouse_down(
            MouseButton::Left,
            cx.listener(move |view, event: &MouseDownEvent, _, cx| {
                cx.stop_propagation();
                if let Some(b) = on_down.get() {
                    let frac = volume_at(
                        f32::from(event.position.x),
                        f32::from(b.origin.x),
                        f32::from(b.size.width),
                    );
                    view.pill_drag = Some(index);
                    view.set_vfo_volume(index, frac);
                    cx.notify();
                }
            }),
        )
        .on_mouse_move(cx.listener(move |view, event: &MouseMoveEvent, _, cx| {
            if view.pill_drag != Some(index) {
                return;
            }
            if event.pressed_button != Some(MouseButton::Left) {
                view.pill_drag = None;
                return;
            }
            if let Some(b) = on_move.get() {
                let frac = volume_at(
                    f32::from(event.position.x),
                    f32::from(b.origin.x),
                    f32::from(b.size.width),
                );
                view.set_vfo_volume(index, frac);
                cx.notify();
            }
        }))
        .on_scroll_wheel(cx.listener(move |view, event: &ScrollWheelEvent, _, cx| {
            let notches = match event.delta {
                ScrollDelta::Lines(lines) => lines.y,
                ScrollDelta::Pixels(pixels) => f32::from(pixels.y) / 40.0,
            };
            if notches != 0.0 {
                cx.stop_propagation();
                let current = view.vfos.get(index).map_or(0.0, |vfo| vfo.volume);
                view.set_vfo_volume(index, wheel_volume(current, notches));
                cx.notify();
            }
        }))
}

/// Left part of the status bar: source (with the live/playback dot), S-meter and dBFS of the
/// selected VFO, and stereo or mono for a WFM VFO.
pub(crate) fn source_readout(ws: &Workspace) -> Div {
    let info = &ws.source_info;
    let vfo = &ws.vfos[ws.active];
    let live = ws.status.get(&vfo.id);
    let level = live.map_or(MIN_DB, |s| s.level_dbfs);
    let frac = ((level - MIN_DB) / (MAX_DB - MIN_DB)).clamp(0.0, 1.0);
    let fill_color = if frac < 0.5 {
        GREEN
    } else if frac < 0.75 {
        OTHER_VFO
    } else {
        ACCENT
    };
    let dot = if info.live { GREEN } else { OTHER_VFO };
    let stereo = match (vfo.kind.label(), live.is_some_and(|s| s.stereo)) {
        ("WFM", true) => "stereo",
        ("WFM", false) => "mono",
        _ => "",
    };
    div()
        .flex()
        .items_center()
        .gap_2()
        .flex_shrink_0()
        .child(div().text_color(rgb(dot)).child("●"))
        .child(div().child(info.name.clone()))
        .child(div().w(px(8.0)))
        .child(div().text_color(rgb(TEXT_DIM)).child("S"))
        .child(
            div()
                .w(px(100.0))
                .h(px(7.0))
                .bg(rgb(GRID))
                .rounded_md()
                .overflow_hidden()
                .child(div().h(px(7.0)).w(px(100.0 * frac)).bg(rgb(fill_color))),
        )
        .child(div().child(format!("{level:.1} dBFS")))
        .child(div().text_color(rgb(TEXT_DIM)).child(stereo))
}

#[cfg(test)]
mod tests {
    // Not `super::*`: the gpui glob would bring in its own `test` attribute.
    use super::{pill_freq, pill_label, pill_mode, volume_at, wheel_volume};
    use crate::ui::workspace::Workspace;

    #[test]
    fn the_volume_follows_the_pointer_inside_the_bar() {
        assert_eq!(volume_at(100.0, 100.0, 70.0), 0.0);
        assert_eq!(volume_at(135.0, 100.0, 70.0), 0.5);
        assert_eq!(volume_at(170.0, 100.0, 70.0), 1.0);
        assert_eq!(volume_at(50.0, 100.0, 70.0), 0.0, "left of the bar");
        assert_eq!(volume_at(500.0, 100.0, 70.0), 1.0, "right of the bar");
        assert_eq!(volume_at(120.0, 100.0, 0.0), 0.0, "not painted yet");
    }

    #[test]
    fn the_wheel_moves_the_volume_by_steps_within_range() {
        assert!((wheel_volume(0.5, 1.0) - 0.55).abs() < 1e-6);
        assert!((wheel_volume(0.5, -2.0) - 0.4).abs() < 1e-6);
        assert_eq!(wheel_volume(0.98, 3.0), 1.0);
        assert_eq!(wheel_volume(0.02, -3.0), 0.0);
    }

    #[test]
    fn pills_show_the_decoder_or_the_mode_and_a_compact_frequency() {
        let mut vfo = Workspace::initial_state();
        assert_eq!(pill_mode(&vfo), "NFM");
        vfo.tetra = true;
        assert_eq!(pill_mode(&vfo), "TETRA");
        vfo.tetra = false;
        vfo.edacs = true;
        assert_eq!(pill_mode(&vfo), "EDACS");
        assert_eq!(pill_freq(462_025_000.0), "462.0250");
        assert_eq!(pill_freq(145_512_540.0), "145.5125");
    }

    #[test]
    fn a_pill_out_of_band_says_so_instead_of_the_mode() {
        let mut vfo = Workspace::initial_state();
        vfo.tetra = true;
        assert_eq!(pill_label(&vfo, false), "TETRA");
        assert_eq!(pill_label(&vfo, true), "out of band");
    }
}
