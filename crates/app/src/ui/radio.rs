//! Radio view: the spectrum/waterfall scope, the control cards and the textual decoder dock.

use std::sync::Arc;
use std::time::Instant;

use gpui_kit::component::input::{Input, InputContentType};
use gpui_kit::component::radio::Radio;
use gpui_kit::component::scroll::{Scrollbar, ScrollbarMode};
use gpui_kit::component::select::Select;
use gpui_kit::component::switch::Switch;
use gpui_kit::component::{Disableable as _, Sizable as _, Size};
use gpui_kit::*;
use heterodyne_dsp::Mode;
use heterodyne_source::Gain;
use image::{Frame as ImageFrame, ImageBuffer, Rgba};
use smallvec::SmallVec;

use crate::aprs::AprsReport;
use crate::config::Bookmark;
use crate::engine::{FFT_SIZE, event_log_dir};
use crate::scope::{ViewRange, format_mhz, ticks};
use crate::ui::theme::{
    ACCENT, BACKGROUND, GRID, PANEL, TEXT, TEXT_DIM, TRACE, vfo_color, with_alpha,
};
use crate::ui::widgets::{button, freq_spinner, slider};
use crate::ui::workspace::{ModeKind, SourceKind, Workspace};
use crate::voice_settings::{
    NB_THRESHOLD_STEP_DB, NR_LEVEL_STEP_DB, NrChoice, auto_notch_applies, blanker_applies,
    filter_applies, nr_applies,
};
use crate::waterfall::Waterfall;

/// Waterfall rows kept in memory.
const WATERFALL_ROWS: usize = 512;
/// Floor and ceiling of the spectrum/waterfall scale, shared with the top bar and status bar.
pub(crate) const MIN_DB: f32 = -110.0;
pub(crate) const MAX_DB: f32 = -10.0;
/// Height of the frequency axis between spectrum and waterfall.
const AXIS_HEIGHT: f32 = 22.0;
/// Zoom factor for each wheel notch.
const ZOOM_STEP: f64 = 0.8;
/// Visible rows in the events panel and their height.
const EVENT_ROWS: usize = 8;
const EVENT_ROW_HEIGHT: f32 = 16.0;
/// Rows of the APRS stations table.
const STATION_ROWS: usize = 8;
/// Rows of the APRS objects table.
const OBJECT_ROWS: usize = 8;
/// Card background, slightly darker than the surrounding panel.
const PANEL2: u32 = 0x0f151d;
/// Width of the source radio-button column, so both radios and the fields to their right align.
const SOURCE_LABEL_W: f32 = 120.0;
/// Fixed widths of the host and port fields: room for `255.255.255.255` and `65535`.
const HOST_W: f32 = 150.0;
const PORT_W: f32 = 72.0;
/// Indent of the "Sample rate" label, so it starts under the radio button labels.
const SAMPLE_RATE_LABEL_INDENT: f32 = 22.0;
/// Fixed height of every control card, so the six panels line up top and bottom. Kept close to
/// the tallest card's content so the shorter cards do not collect dead space at the bottom.
const CARD_H: f32 = 176.0;
/// Start/Stop height: the same as the small fields above, so the four rows of the Radio card
/// fit its height.
const RUN_BUTTON_H: f32 = 24.0;
/// Fixed width of a decoder toggle, wide enough for the longest label ("POCSAG").
const DECODER_W: f32 = 100.0;
/// Width of the Bookmarks card, wide enough for the quick-save row and the row columns.
const BOOKMARK_W: f32 = 380.0;
/// Height of one bookmark row.
const BOOKMARK_ROW_H: f32 = 18.0;
/// Bookmarks visible at once in the compact card.
const BOOKMARK_ROWS: usize = 6;
/// Groups offered by the quick cycle in the manager.
const BOOKMARK_PRESET_GROUPS: [&str; 10] = [
    "General",
    "TETRA",
    "DMR",
    "Trunking",
    "Aviation",
    "Marine",
    "Ham",
    "Broadcast",
    "Utility",
    "Satellite",
];
/// Modes offered by the inline editor; RAW keeps the current DSP mode on recall.
const BOOKMARK_MODES: [&str; 7] = ["WFM", "NFM", "AM", "USB", "LSB", "CW", "RAW"];

/// What the two canvases need to draw, copied at every repaint.
#[derive(Clone)]
pub(crate) struct Overlay {
    pub(crate) view: ViewRange,
    pub(crate) sample_rate: f64,
    /// Horizontal positions (0..1) of the frequency ticks.
    pub(crate) ticks: Vec<f32>,
    pub(crate) vfos: Vec<VfoMark>,
}

/// Position of a VFO on screen, in fractions of the width (0..1 when visible).
#[derive(Clone, Copy)]
pub(crate) struct VfoMark {
    pub(crate) lo: f32,
    pub(crate) tuned: f32,
    pub(crate) hi: f32,
    pub(crate) active: bool,
    pub(crate) recording: bool,
    /// Color of the VFO (0xRRGGBB), the same as its pill.
    pub(crate) color: u32,
}

/// State owned only by the Radio view: the scope buffers and the navigation/rate counters.
pub(crate) struct RadioView {
    pub(crate) waterfall: Waterfall,
    pub(crate) latest: Arc<Vec<f32>>,
    pub(crate) image: Arc<RenderImage>,
    /// New waterfall rows arrived since the last render.
    pub(crate) image_dirty: bool,
    /// Images replaced since the last repaint.
    pub(crate) retired: Vec<Arc<RenderImage>>,
    /// Images replaced before the last repaint: no scene uses them anymore.
    pub(crate) to_drop: Vec<Arc<RenderImage>>,
    /// Visible portion of the band (zoom/pan).
    pub(crate) view_range: ViewRange,
    pub(crate) cursor_hz: Option<f64>,
    /// True if the drag in progress is tuning (and did not originate from a selection).
    pub(crate) drag_tunes: bool,
    /// Last horizontal position while panning with the right button.
    pub(crate) pan_last_x: Option<f32>,
    pub(crate) rate_window_start: Instant,
    pub(crate) rows_in_window: u32,
    pub(crate) renders_in_window: u32,
    pub(crate) rows_per_second: f64,
    pub(crate) renders_per_second: f64,
}

impl RadioView {
    pub(crate) fn new(sample_rate: f64) -> Self {
        let waterfall = Waterfall::new(FFT_SIZE, WATERFALL_ROWS, MIN_DB, MAX_DB);
        let image = make_image(&waterfall);
        RadioView {
            waterfall,
            latest: Arc::new(vec![MIN_DB; FFT_SIZE]),
            image,
            image_dirty: false,
            retired: Vec::new(),
            to_drop: Vec::new(),
            view_range: ViewRange::full(sample_rate),
            cursor_hz: None,
            drag_tunes: false,
            pan_last_x: None,
            rate_window_start: Instant::now(),
            rows_in_window: 0,
            renders_in_window: 0,
            rows_per_second: 0.0,
            renders_per_second: 0.0,
        }
    }

    /// Rolls the render-rate window; only called while the Radio view is active.
    pub(crate) fn update_rates(&mut self) {
        self.renders_in_window += 1;
        let elapsed = self.rate_window_start.elapsed().as_secs_f64();
        if elapsed >= 1.0 {
            self.rows_per_second = self.rows_in_window as f64 / elapsed;
            self.renders_per_second = self.renders_in_window as f64 / elapsed;
            self.rows_in_window = 0;
            self.renders_in_window = 0;
            self.rate_window_start = Instant::now();
        }
    }

    /// Marks the waterfall image as needing a rebuild at the next render.
    pub(crate) fn mark_image_dirty(&mut self) {
        self.image_dirty = true;
    }

    /// Rebuilds the waterfall image only when new rows arrived since the last render.
    pub(crate) fn sync_image(&mut self) {
        if !self.image_dirty {
            return;
        }
        self.image_dirty = false;
        let image = make_image(&self.waterfall);
        self.retired.push(std::mem::replace(&mut self.image, image));
    }

    /// Builds the whole Radio view: control cards, scope and decoder dock. Receives the mutable
    /// workspace to read shared state and forward commands.
    pub(crate) fn render(
        workspace: &mut Workspace,
        window: &mut Window,
        cx: &mut Context<Workspace>,
    ) -> Div {
        workspace.sync_sliders(window, cx);
        let cards = cards(workspace, cx);
        let scope = scope(workspace, window, cx);
        let dock = decoder_dock(workspace, cx);
        div()
            .flex()
            .flex_col()
            .flex_1()
            .child(cards)
            .child(scope)
            .child(dock)
    }
}

/// Frequency/zoom overlay of the current view, plus the frequency ticks and their step.
fn overlay(ws: &Workspace) -> (Overlay, f64, Vec<f64>) {
    let center = ws.center_freq;
    let (step, tick_hz) = ticks(
        center + ws.radio.view_range.start_hz,
        ws.radio.view_range.span_hz,
        10,
    );
    let frac = |offset: f64| ws.radio.view_range.frac_of(offset) as f32;
    let vfos = ws
        .vfos
        .iter()
        .enumerate()
        .map(|(index, vfo)| {
            let (lo, hi) = vfo.band();
            VfoMark {
                lo: frac(lo),
                tuned: frac(vfo.offset_hz),
                hi: frac(hi),
                active: index == ws.active,
                recording: vfo.recording,
                color: vfo_color(index),
            }
        })
        .collect();
    let overlay = Overlay {
        view: ws.radio.view_range,
        sample_rate: ws.source_info.sample_rate,
        ticks: tick_hz.iter().map(|f| frac(f - center)).collect(),
        vfos,
    };
    (overlay, step, tick_hz)
}

/// A titled card with a slightly darker background, a fixed height (so the six panels align top
/// and bottom) and consistent padding/radius/title.
fn card(title: &'static str, body: Div) -> Div {
    card_with_header(title, None, body)
}

/// A card with an optional accessory on the right of the title row, e.g. the VFO counter.
fn card_with_header(title: &'static str, right: Option<Div>, body: Div) -> Div {
    let header = div()
        .flex()
        .items_center()
        .justify_between()
        .w_full()
        .text_xs()
        .text_color(rgb(TEXT_DIM))
        .child(title);
    let header = match right {
        Some(right) => header.child(right.text_xs().text_color(rgb(TEXT_DIM))),
        None => header,
    };
    div()
        .bg(rgb(PANEL2))
        .border_1()
        .border_color(rgb(GRID))
        .rounded_md()
        .p_2()
        .h(px(CARD_H))
        .flex_col()
        .child(header)
        // Explicit top margin on the body: a parent gap proved unreliable here.
        .child(body.flex_1().mt(px(8.0)))
}

/// Row of control cards: Radio, Tuning, VFOs, Gain/Volume, Recording, Decoders, Bookmarks, plus
/// the horizontal scrollbar that appears only when the cards do not fit.
fn cards(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    // The seven cards stay on one row and scroll horizontally when the window is narrower than
    // their combined width; each card keeps its intrinsic width instead of shrinking.
    let scroll = ws.top_bar_scroll.clone();
    let row = div()
        .id("radio-cards")
        .flex()
        .flex_row()
        .items_start()
        .gap_2()
        .w_full()
        .px_2()
        .py_1()
        .bg(rgb(PANEL))
        .border_b_1()
        .border_color(rgb(GRID))
        .overflow_x_scroll()
        .track_scroll(&scroll)
        .child(radio_card(ws, cx).flex_shrink_0())
        .child(tuning_card(ws, cx).flex_shrink_0())
        .child(vfo_card(ws, cx).flex_shrink_0())
        .child(gain_card(ws, cx).flex_shrink_0())
        .child(voice_card(ws, cx).flex_shrink_0())
        .child(recording_card(ws, cx).flex_shrink_0())
        .child(decoders_card(ws, cx).flex_shrink_0())
        .child(bookmarks_card(ws, cx).flex_shrink_0());

    // Drag support for the scrollbar thumb: the move/up handlers sit on the wrapper so the drag
    // keeps working even when the pointer leaves the thin track.
    let drag_scroll = scroll.clone();
    let overflow_scroll = scroll.clone();
    let mut bar = div()
        .flex()
        .flex_col()
        .w_full()
        .child(row)
        .on_children_prepainted(cx.processor(
            move |view: &mut Workspace, _children: Vec<Bounds<Pixels>>, _, cx| {
                // The scroll max is known only after prepaint: re-render once when the overflow
                // state flips so the bar appears/disappears without occupying space.
                let overflow = top_bar_scroll_geometry(&overflow_scroll).is_some();
                if overflow != view.top_bar_overflow {
                    view.top_bar_overflow = overflow;
                    cx.notify();
                }
            },
        ))
        .on_mouse_move(cx.listener(move |view, event: &MouseMoveEvent, _, cx| {
            let Some(grab) = view.top_bar_drag else {
                return;
            };
            if event.pressed_button != Some(MouseButton::Left) {
                view.top_bar_drag = None;
                return;
            }
            let Some((track, thumb, _, _)) = top_bar_scroll_geometry(&drag_scroll) else {
                view.top_bar_drag = None;
                return;
            };
            let x = f32::from(event.position.x - drag_scroll.bounds().left());
            let target = (x - grab).clamp(0.0, (track - thumb).max(0.0));
            set_top_bar_offset(&drag_scroll, target);
            cx.notify();
        }))
        .on_mouse_up(
            MouseButton::Left,
            cx.listener(|view, _: &MouseUpEvent, _, cx| {
                if view.top_bar_drag.take().is_some() {
                    cx.notify();
                }
            }),
        );

    if ws.top_bar_overflow {
        bar = bar.child(scrollbar(ws, cx));
    }
    bar
}

/// Viewport width, thumb width, thumb left and maximum offset of the top bar's horizontal
/// scrollbar. `None` when the cards fit and no scrollbar should be drawn.
fn top_bar_scroll_geometry(scroll: &ScrollHandle) -> Option<(f32, f32, f32, f32)> {
    let max = f32::from(scroll.max_offset().x);
    let track = f32::from(scroll.bounds().size.width);
    if max <= 1.0 || track <= 0.0 {
        return None;
    }
    // The thumb is sized by the visible fraction of the scrollable content, with a minimum so it
    // stays usable, and positioned by the current offset.
    let thumb = (track * track / (track + max)).clamp(24.0f32.min(track), track);
    let offset = (-f32::from(scroll.offset().x)).clamp(0.0, max);
    let travel = (track - thumb).max(1.0);
    Some((track, thumb, offset / max * travel, max))
}

/// Moves the top bar horizontally from a thumb left position in pixels.
fn set_top_bar_offset(scroll: &ScrollHandle, thumb_left: f32) {
    let Some((track, thumb, _, max)) = top_bar_scroll_geometry(scroll) else {
        return;
    };
    let travel = (track - thumb).max(1.0);
    let ratio = (thumb_left / travel).clamp(0.0, 1.0);
    scroll.set_offset(point(px(-ratio * max), scroll.offset().y));
}

/// Thin horizontal scrollbar under the top bar, shown only when the cards overflow.
fn scrollbar(ws: &Workspace, cx: &mut Context<Workspace>) -> Div {
    let scroll = ws.top_bar_scroll.clone();
    let (_, thumb, left, _) = top_bar_scroll_geometry(&scroll).unwrap_or((0.0, 0.0, 0.0, 0.0));
    div()
        .relative()
        .w_full()
        .h(px(6.0))
        .rounded_full()
        .bg(rgba(0x00000066))
        .cursor_pointer()
        .on_mouse_down(
            MouseButton::Left,
            cx.listener(move |view, event: &MouseDownEvent, _, cx| {
                let Some((track, thumb, thumb_left, _)) = top_bar_scroll_geometry(&scroll) else {
                    return;
                };
                let x = f32::from(event.position.x - scroll.bounds().left());
                // Clicking the thumb grabs it where pressed; clicking the track jumps and centers
                // the thumb under the pointer.
                let grab = if x >= thumb_left && x <= thumb_left + thumb {
                    x - thumb_left
                } else {
                    let target = (x - thumb / 2.0).clamp(0.0, (track - thumb).max(0.0));
                    set_top_bar_offset(&scroll, target);
                    thumb / 2.0
                };
                view.top_bar_drag = Some(grab);
                cx.notify();
            }),
        )
        .child(
            div()
                .absolute()
                .left(px(left))
                .top(px(0.0))
                .w(px(thumb))
                .h(px(6.0))
                .rounded_full()
                .bg(rgba(0x8fa3b8cc)),
        )
}

/// Card 1: source selection (radio buttons, address/port or dongle picker, Start/Stop). The two
/// option rows are left-aligned, the fields and the dongle picker stretch to the right margin, and
/// Start/Stop sit below them with equal width.
fn radio_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    card(
        "Radio",
        div()
            .flex_col()
            .child(tcp_row(ws, cx))
            .child(dongle_row(ws, cx).mt(px(6.0)))
            .child(sample_rate_row(ws).mt(px(6.0)))
            .child(start_stop_row(ws, cx).mt(px(8.0))),
    )
}

/// Row 1: the rtl_tcp radio button on the left; the host address and the port fields pushed to
/// the right margin as one group.
fn tcp_row(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let tcp = ws.source_kind == SourceKind::Tcp;
    let host = ws.source_host_input.clone();
    let port = ws.source_port_input.clone();
    div()
        .flex()
        .items_center()
        .gap_2()
        .child(
            Radio::new("source-tcp")
                .label("RTL TCP")
                .with_size(Size::Small)
                .w(px(SOURCE_LABEL_W))
                .flex_shrink_0()
                .checked(tcp)
                .on_change(cx.listener(|view, checked: &bool, _, cx| {
                    if *checked {
                        view.source_kind = SourceKind::Tcp;
                        view.schedule_save();
                        cx.notify();
                    }
                })),
        )
        .child(
            div()
                .flex()
                .items_center()
                .justify_end()
                .gap_1()
                .flex_1()
                .child(
                    Input::new(&host)
                        .id("source-host")
                        .with_size(Size::Small)
                        .w(px(HOST_W))
                        .flex_shrink_0()
                        .bg(rgb(BACKGROUND))
                        .border_color(rgb(GRID))
                        .disabled(!tcp),
                )
                .child(
                    Input::new(&port)
                        .id("source-port")
                        .with_size(Size::Small)
                        .w(px(PORT_W))
                        .flex_shrink_0()
                        .bg(rgb(BACKGROUND))
                        .border_color(rgb(GRID))
                        .content_type(InputContentType::TelephoneNumber)
                        .disabled(!tcp),
                ),
        )
}

/// Row 2: the SDR dongle radio button on the left; the dropdown stretches to the right margin.
fn dongle_row(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let usb = ws.source_kind == SourceKind::Usb;
    let select = ws.source_device_select.clone();
    div()
        .flex()
        .items_center()
        .gap_2()
        .child(
            Radio::new("source-usb")
                .label("SDR Dongle")
                .with_size(Size::Small)
                .w(px(SOURCE_LABEL_W))
                .flex_shrink_0()
                .checked(usb)
                .on_change(cx.listener(|view, checked: &bool, _, cx| {
                    if *checked {
                        view.source_kind = SourceKind::Usb;
                        view.schedule_save();
                        cx.notify();
                    }
                })),
        )
        .child(
            Select::new(&select)
                .id("source-device")
                .with_size(Size::Small)
                .flex_1()
                .placeholder("No dongles found")
                .disabled(!usb),
        )
}

/// Row 3: the RTL-SDR sample rate, for both rtl_tcp and the dongle; the dropdown lines up with
/// the fields above. Greyed out while a recording plays.
fn sample_rate_row(ws: &mut Workspace) -> Div {
    let select = ws.sample_rate_select.clone();
    div()
        .flex()
        .items_center()
        .gap_2()
        .child(
            div()
                .w(px(SOURCE_LABEL_W))
                .flex_shrink_0()
                .pl(px(SAMPLE_RATE_LABEL_INDENT))
                .text_color(rgb(TEXT_DIM))
                .child("Sample rate"),
        )
        .child(
            Select::new(&select)
                .id("source-sample-rate")
                .with_size(Size::Small)
                .flex_1()
                .disabled(!ws.sample_rate_enabled()),
        )
}

/// Row 4: Start and Stop, disabled when they would be a no-op.
fn start_stop_row(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    div()
        .flex()
        .gap_2()
        .child(run_button(
            "source-start",
            "Start",
            ws.running,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.open_selected_source();
                cx.notify();
            }),
        ))
        .child(run_button(
            "source-stop",
            "Stop",
            !ws.running,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.close_source();
                cx.notify();
            }),
        ))
}

/// A row of three mode buttons, equal width and with the label centered.
fn mode_row(ws: &mut Workspace, cx: &mut Context<Workspace>, kinds: [ModeKind; 3]) -> Div {
    let mut row = div().flex().gap_2();
    for kind in kinds {
        let active = ws.vfos[ws.active].kind == kind;
        row = row.child(mode_button(
            kind,
            active,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                view.set_mode(kind);
                cx.notify();
            }),
        ));
    }
    row
}

/// A mode button that fills its share of the row and centers its label.
fn mode_button(
    kind: ModeKind,
    active: bool,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    div()
        .id(kind.label())
        .flex_1()
        .flex()
        .items_center()
        .justify_center()
        .h(px(26.0))
        .rounded_md()
        .border_1()
        .border_color(rgb(if active { ACCENT } else { GRID }))
        .bg(rgb(if active { 0x3a1f1d } else { BACKGROUND }))
        .hover(|style| style.bg(rgb(GRID)))
        .cursor_pointer()
        .child(kind.label())
        .on_click(on_click)
}

/// A `button` that centers its label and has a fixed height, so a row of them stays perfectly
/// symmetrical (the caller adds `flex_1` to share the width).
fn wide_button(
    id: &'static str,
    label: &'static str,
    active: bool,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    button(id, label, active, on_click)
        .flex()
        .items_center()
        .justify_center()
        .h(px(26.0))
}

/// A decoder toggle with a fixed size, so every decoder button is identical.
fn decoder_button(
    id: &'static str,
    label: &'static str,
    active: bool,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    wide_button(id, label, active, on_click).w(px(DECODER_W))
}

/// A full-width action button; `disabled` greys it out and ignores clicks.
fn run_button(
    id: &'static str,
    label: &'static str,
    disabled: bool,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    let mut button = div()
        .id(id)
        .flex_1()
        .flex()
        .items_center()
        .justify_center()
        .h(px(RUN_BUTTON_H))
        .rounded_md()
        .border_1()
        .border_color(rgb(if disabled { GRID } else { ACCENT }))
        .bg(rgb(if disabled { BACKGROUND } else { 0x3a1f1d }))
        .text_color(rgb(if disabled { TEXT_DIM } else { TEXT }));
    if !disabled {
        button = button.cursor_pointer().hover(|style| style.bg(rgb(GRID)));
    }
    button.child(label).on_click(move |event, window, cx| {
        if !disabled {
            on_click(event, window, cx);
        }
    })
}

/// Card 3: the two rows of mode buttons of the selected VFO (VFOs are added, selected and
/// removed from their pills in the top bar).
fn vfo_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    card(
        "Mode",
        div()
            .flex_col()
            .justify_center()
            .child(mode_row(
                ws,
                cx,
                [ModeKind::Wfm, ModeKind::Nfm, ModeKind::Am],
            ))
            .child(mode_row(ws, cx, [ModeKind::Usb, ModeKind::Lsb, ModeKind::Cw]).mt(px(6.0))),
    )
}

/// Pulsing badge that warns when the receiver is in direct sampling mode.
fn direct_sampling_badge() -> Div {
    let seconds = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |elapsed| elapsed.as_secs_f64());
    let pulse = ((seconds * std::f64::consts::TAU / 1.2).sin() * 0.5 + 0.5) as f32;
    div()
        .flex()
        .items_center()
        .gap_1()
        .px_2()
        .py(px(1.5))
        .rounded_sm()
        .border_1()
        .border_color(rgba(0xf59e0bb0))
        .bg(rgba(0xf59e0b2e))
        .text_xs()
        .text_color(rgb(0xffc45c))
        .opacity(0.45 + 0.55 * pulse)
        .child(div().w(px(5.0)).h(px(5.0)).rounded_full().bg(rgb(0xffc45c)))
        .child("DIRECT SAMPLING")
}

/// Card 2: frequency editor and the Bandwidth slider.
fn tuning_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let vfo = &ws.vfos[ws.active];
    let bandwidth = vfo.bandwidth_hz() / 1_000.0;
    // The editor always shows the absolute frequency of the active VFO, not the band center.
    let frequency_hz = ws.center_freq + vfo.offset_hz;
    let badge = ws.direct_sampling.then(direct_sampling_badge);

    card_with_header(
        "Tuning",
        badge,
        div()
            .flex_col()
            .child(freq_spinner(
                "freq-spinner",
                frequency_hz,
                ws.source_info.freq_range_hz,
                cx.processor(|view, hz: f64, _, cx| {
                    view.set_active_freq(hz);
                    cx.notify();
                }),
            ))
            .child(
                slider(
                    &ws.bandwidth_slider,
                    "Bandwidth",
                    format!("{bandwidth:.1}"),
                    "kHz",
                    false,
                )
                .mt_auto(),
            ),
    )
}

/// Card 4: Gain (with Automatic Gain toggle above the row), Volume and Squelch sliders.
fn gain_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let (gmin, gmax) = ws.gain_range();
    let direct = ws.direct_sampling;
    let auto = ws.gain == Gain::Auto && !direct;
    // The thumb always sits at the manual value, even while AGC is on.
    let gvalue = ws.manual_gain.clamp(gmin, gmax);
    let (readout, unit) = if direct {
        ("Bypassed".to_string(), "")
    } else if auto {
        ("Auto".to_string(), "")
    } else {
        (format!("{gvalue:.1}"), "dB")
    };
    let volume = f64::from(ws.volume) * 100.0;
    let squelch = ws.vfos[ws.active].squelch_dbfs.unwrap_or(-100.0);

    card(
        "Gain/Volume/Squelch",
        div()
            .flex_col()
            .child(
                div().flex().justify_start().child(
                    Switch::new("gain-auto")
                        .label("Automatic Gain")
                        .checked(auto)
                        .disabled(direct)
                        .with_size(Size::Small)
                        .on_change(cx.listener(move |view, checked: &bool, _, cx| {
                            if *checked {
                                view.set_gain_auto();
                            } else {
                                // Leave AGC on the remembered manual gain, not on the minimum.
                                view.set_gain(gvalue);
                            }
                            cx.notify();
                        })),
                ),
            )
            .child(slider(&ws.gain_slider, "Gain", readout, unit, direct).mt(px(8.0)))
            .child(
                slider(
                    &ws.volume_slider,
                    "Volume",
                    format!("{volume:.0}"),
                    "%",
                    false,
                )
                .mt(px(8.0)),
            )
            .child(
                slider(
                    &ws.squelch_slider,
                    "Squelch",
                    format!("{squelch:.0}"),
                    "dBFS",
                    false,
                )
                .mt(px(8.0)),
            ),
    )
}

/// Card 4b: voice processing of the active VFO, for listening and recording: band-pass and
/// de-emphasis, noise blanker with its threshold, noise reduction (off, spectral subtraction
/// or RNNoise) with its level. They change without restarting the VFO and without a hole in
/// the audio. Nothing of it works in WFM.
fn voice_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let vfo = &ws.vfos[ws.active];
    let mode = vfo.config().mode;
    let filter_on = filter_applies(mode);
    let notch_on = auto_notch_applies(mode);
    let nb_on = blanker_applies(mode);
    let threshold = format!("{:.0} dB", vfo.nb_threshold_db);
    let notched = ws
        .status
        .get(&vfo.id)
        .and_then(|s| s.auto_notch_lines)
        .map_or("-".to_string(), |lines| lines.to_string());
    let blanked = ws
        .status
        .get(&vfo.id)
        .and_then(|s| s.blanked_pct)
        .map_or("-".to_string(), |pct| format!("{pct:.2}%"));
    let nr_on = nr_applies(mode);
    let nr_choice = vfo.nr;
    let nr_level = format!("{:.0} dB", vfo.nr_level_db);
    let nr_change = ws
        .status
        .get(&vfo.id)
        .and_then(|s| s.nr_db)
        .map_or("-".to_string(), |db| format!("{db:+.1} dB"));
    let nr_button = |choice: NrChoice, cx: &mut Context<Workspace>| {
        let id = match choice {
            NrChoice::Off => "vfo-nr-off",
            NrChoice::Spectral => "vfo-nr-spectral",
            NrChoice::Rnnoise => "vfo-nr-rnnoise",
        };
        button(
            id,
            choice.label(),
            nr_on && nr_choice == choice,
            cx.listener(move |view, _: &ClickEvent, _, cx| {
                if nr_applies(view.vfos[view.active].config().mode) {
                    view.set_nr(choice);
                }
                cx.notify();
            }),
        )
    };
    let nr_buttons: Vec<_> = NrChoice::ALL
        .into_iter()
        .map(|choice| nr_button(choice, cx))
        .collect();
    let nr_label_color = if nr_on { TEXT } else { TEXT_DIM };

    card(
        "Voice",
        div()
            .flex_col()
            .justify_center()
            .child(
                div().flex().items_center().justify_start().child(
                    Switch::new("vfo-voice-filter")
                        .label("Voice filter")
                        .checked(vfo.voice_filter && filter_on)
                        .disabled(!filter_on)
                        .with_size(Size::Small)
                        .on_change(cx.listener(|view, checked: &bool, _, cx| {
                            if view.vfos[view.active].voice_filter != *checked {
                                view.toggle_voice_filter();
                            }
                            cx.notify();
                        })),
                ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_start()
                    .mt(px(4.0))
                    .child(
                        Switch::new("vfo-auto-notch")
                            .label("Auto notch")
                            .checked(vfo.auto_notch && notch_on)
                            .disabled(!notch_on)
                            .with_size(Size::Small)
                            .on_change(cx.listener(|view, checked: &bool, _, cx| {
                                if auto_notch_applies(view.vfos[view.active].config().mode)
                                    && view.vfos[view.active].auto_notch != *checked
                                {
                                    view.toggle_auto_notch();
                                }
                                cx.notify();
                            })),
                    ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .mt(px(8.0))
                    .child(
                        Switch::new("vfo-noise-blanker")
                            .label("NB")
                            .checked(vfo.noise_blanker && nb_on)
                            .disabled(!nb_on)
                            .with_size(Size::Small)
                            .on_change(cx.listener(|view, checked: &bool, _, cx| {
                                if view.vfos[view.active].noise_blanker != *checked {
                                    view.toggle_noise_blanker();
                                }
                                cx.notify();
                            })),
                    )
                    .child(div().flex_1())
                    .child(button(
                        "nb-threshold-minus",
                        "-",
                        false,
                        cx.listener(|view, _: &ClickEvent, _, cx| {
                            view.step_nb_threshold(-NB_THRESHOLD_STEP_DB);
                            cx.notify();
                        }),
                    ))
                    .child(div().w(px(48.0)).flex().justify_center().child(threshold))
                    .child(button(
                        "nb-threshold-plus",
                        "+",
                        false,
                        cx.listener(|view, _: &ClickEvent, _, cx| {
                            view.step_nb_threshold(NB_THRESHOLD_STEP_DB);
                            cx.notify();
                        }),
                    )),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .mt(px(8.0))
                    .child(div().text_color(rgb(nr_label_color)).child("NR"))
                    .child(div().flex_1())
                    .children(nr_buttons),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .mt(px(8.0))
                    .child(div().text_color(rgb(nr_label_color)).child("Level"))
                    .child(div().flex_1())
                    .child(button(
                        "nr-level-minus",
                        "-",
                        false,
                        cx.listener(|view, _: &ClickEvent, _, cx| {
                            view.step_nr_level(-NR_LEVEL_STEP_DB);
                            cx.notify();
                        }),
                    ))
                    .child(div().w(px(48.0)).flex().justify_center().child(nr_level))
                    .child(button(
                        "nr-level-plus",
                        "+",
                        false,
                        cx.listener(|view, _: &ClickEvent, _, cx| {
                            view.step_nr_level(NR_LEVEL_STEP_DB);
                            cx.notify();
                        }),
                    )),
            )
            .child(
                div()
                    .flex()
                    .justify_between()
                    .text_xs()
                    .mt(px(8.0))
                    .child(div().text_color(rgb(TEXT_DIM)).child("Blanked"))
                    .child(div().text_color(rgb(TEXT_DIM)).child(blanked)),
            )
            .child(
                div()
                    .flex()
                    .justify_between()
                    .text_xs()
                    .child(div().text_color(rgb(TEXT_DIM)).child("Notched"))
                    .child(div().text_color(rgb(TEXT_DIM)).child(notched)),
            )
            .child(
                div()
                    .flex()
                    .justify_between()
                    .text_xs()
                    .child(div().text_color(rgb(TEXT_DIM)).child("NR level change"))
                    .child(div().text_color(rgb(TEXT_DIM)).child(nr_change)),
            ),
    )
}

/// Card 5: audio recording, IQ recording and the recorded times.
fn recording_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let vfo = &ws.vfos[ws.active];
    let audio_s = ws
        .status
        .get(&vfo.id)
        .and_then(|s| s.recorded_s)
        .unwrap_or(0.0);
    let audio_time = fmt_hms(audio_s);
    let iq_time = ws.iq_recorded_s.map_or("stopped".to_string(), fmt_hms);

    card(
        "Recording",
        div()
            .flex_col()
            .justify_center()
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(
                        wide_button(
                            "vfo-record",
                            "● REC",
                            vfo.recording,
                            cx.listener(|view, _: &ClickEvent, _, cx| {
                                view.toggle_recording();
                                cx.notify();
                            }),
                        )
                        .flex_1(),
                    )
                    .child(
                        wide_button(
                            "iq-record",
                            "REC IQ",
                            ws.iq_recorded_s.is_some(),
                            cx.listener(|view, _: &ClickEvent, _, cx| {
                                view.toggle_iq_recording();
                                cx.notify();
                            }),
                        )
                        .flex_1(),
                    ),
            )
            .child(
                div().flex().justify_end().mt(px(8.0)).child(
                    Switch::new("vfo-skip-silence")
                        .label("Skip silence")
                        .checked(vfo.skip_silence)
                        .on_change(cx.listener(|view, checked: &bool, _, cx| {
                            if view.vfos[view.active].skip_silence != *checked {
                                view.toggle_skip_silence();
                            }
                            cx.notify();
                        })),
                ),
            )
            .child(
                div()
                    .flex_col()
                    .gap_1()
                    .text_xs()
                    .mt(px(8.0))
                    .child(
                        div()
                            .flex()
                            .justify_between()
                            .child(div().text_color(rgb(TEXT_DIM)).child("Audio"))
                            .child(div().text_color(rgb(ACCENT)).child(audio_time)),
                    )
                    .child(
                        div()
                            .flex()
                            .justify_between()
                            .child(div().text_color(rgb(TEXT_DIM)).child("IQ (wideband)"))
                            .child(div().text_color(rgb(TEXT_DIM)).child(iq_time)),
                    ),
            ),
    )
}

/// Card 6: the wideband/per-VFO decoder toggles, all the same fixed size in tidy rows.
fn decoders_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let vfo = &ws.vfos[ws.active];
    let row1 = div()
        .flex()
        .gap_2()
        .child(decoder_button(
            "vfo-pocsag",
            "POCSAG",
            vfo.pocsag,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_pocsag();
                cx.notify();
            }),
        ))
        .child(decoder_button(
            "vfo-aprs",
            "APRS",
            vfo.aprs,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_aprs();
                cx.notify();
            }),
        ))
        .child(decoder_button(
            "vfo-acars",
            "ACARS",
            vfo.acars,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_acars();
                cx.notify();
            }),
        ));
    let row2 = div()
        .flex()
        .gap_2()
        .child(decoder_button(
            "vfo-flex",
            "FLEX",
            vfo.flex,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_flex();
                cx.notify();
            }),
        ))
        .child(decoder_button(
            "vfo-ism",
            "ISM",
            vfo.ism,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_ism();
                cx.notify();
            }),
        ))
        .child(decoder_button(
            "vfo-tetra",
            "TETRA",
            vfo.tetra,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_tetra();
                cx.notify();
            }),
        ));
    let row3 = div()
        .flex()
        .gap_2()
        .child(decoder_button(
            "vfo-edacs",
            "EDACS",
            vfo.edacs,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_edacs();
                cx.notify();
            }),
        ))
        .child(decoder_button(
            "adsb",
            "ADS-B",
            ws.adsb,
            cx.listener(|view, _: &ClickEvent, window, cx| {
                view.activate_adsb_aviation(window, cx);
            }),
        ))
        .child(decoder_button(
            "vfo-dmr",
            "DMR",
            vfo.dmr,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.toggle_dmr();
                cx.notify();
            }),
        ));
    card(
        "Decoders",
        div()
            .flex_col()
            .justify_center()
            .child(row1)
            .child(row2.mt(px(6.0)))
            .child(row3.mt(px(6.0))),
    )
}

/// Card 7: six-row window over the saved bookmarks, with quick-save and manager access.
fn bookmarks_card(ws: &mut Workspace, cx: &mut Context<Workspace>) -> Div {
    let total = ws.bookmarks().len();
    let active_freq = ws.active_freq();
    let max_offset = total.saturating_sub(BOOKMARK_ROWS);
    let offset = ws.bookmark_card_offset.min(max_offset);
    ws.bookmark_card_offset = offset;
    let rows: Vec<Stateful<Div>> = ws
        .bookmarks()
        .iter()
        .enumerate()
        .skip(offset)
        .take(BOOKMARK_ROWS)
        .map(|(index, bookmark)| bookmark_card_row(index, bookmark, active_freq, cx))
        .collect();

    let header = div()
        .flex()
        .items_center()
        .justify_between()
        .gap_1()
        .w_full()
        .text_xs()
        .text_color(rgb(TEXT_DIM))
        .child(format!("Bookmarks ({total})"))
        .child(
            div()
                .flex()
                .items_center()
                .gap_1()
                .child(button(
                    "bookmark-save",
                    "+ Save",
                    false,
                    cx.listener(|view, _: &ClickEvent, _, cx| {
                        view.add_bookmark_auto();
                        let total = view.bookmarks().len();
                        view.bookmark_card_offset = total.saturating_sub(BOOKMARK_ROWS);
                        cx.notify();
                    }),
                ))
                .child(button(
                    "bookmark-all",
                    "All ↗",
                    false,
                    cx.listener(|view, _: &ClickEvent, window, cx| {
                        view.bookmark_manager_open = true;
                        view.bookmark_manager_focus.focus(window, cx);
                        cx.notify();
                    }),
                )),
        );

    let body = if total == 0 {
        div()
            .id("bookmark-list-empty")
            .h(px(BOOKMARK_ROW_H * BOOKMARK_ROWS as f32))
            .flex()
            .items_center()
            .justify_center()
            .text_xs()
            .text_color(rgb(TEXT_DIM))
            .child("No bookmarks")
    } else {
        div()
            .id("bookmark-card-list")
            .flex_col()
            .h(px(BOOKMARK_ROW_H * BOOKMARK_ROWS as f32))
            .overflow_hidden()
            .on_scroll_wheel(cx.listener(|view, event: &ScrollWheelEvent, _, cx| {
                let notches = match event.delta {
                    ScrollDelta::Lines(lines) => lines.y,
                    ScrollDelta::Pixels(pixels) => f32::from(pixels.y) / 40.0,
                };
                let total = view.bookmarks().len();
                let max = total.saturating_sub(BOOKMARK_ROWS);
                if notches > 0.0 {
                    view.bookmark_card_offset = view.bookmark_card_offset.saturating_sub(1);
                } else if notches < 0.0 {
                    view.bookmark_card_offset = (view.bookmark_card_offset + 1).min(max);
                } else {
                    return;
                }
                // A vertical wheel scrolls the list, not the horizontal top bar.
                cx.stop_propagation();
                cx.notify();
            }))
            .children(rows)
    };

    div()
        .w(px(BOOKMARK_W))
        .h(px(CARD_H))
        .bg(rgb(PANEL2))
        .border_1()
        .border_color(rgb(GRID))
        .rounded_md()
        .p_2()
        .flex_col()
        .child(header)
        .child(body.mt(px(8.0)))
}

/// One compact row of the card: dot, name, frequency and mode. Click to recall.
fn bookmark_card_row(
    index: usize,
    bookmark: &Bookmark,
    active_freq: f64,
    cx: &mut Context<Workspace>,
) -> Stateful<Div> {
    let active = (bookmark.freq_hz - active_freq).abs() < 100.0;
    let freq = format_bookmark_freq(bookmark.freq_hz);
    let name = bookmark_display_name(bookmark);
    let mode = bookmark_display_mode(bookmark);
    let indicator = if active {
        div()
            .w(px(6.0))
            .h(px(6.0))
            .flex_shrink_0()
            .rounded_full()
            .bg(rgb(ACCENT))
    } else {
        div().w(px(6.0)).flex_shrink_0()
    };
    let mut row = div()
        .id(("bookmark-apply", index))
        .flex()
        .items_center()
        .gap_1()
        .h(px(BOOKMARK_ROW_H))
        .px_1()
        .rounded_sm()
        .text_xs()
        .cursor_pointer()
        .hover(|style| style.bg(rgb(GRID)))
        .on_click(cx.listener(move |view, _: &ClickEvent, _, cx| {
            view.apply_bookmark(index, cx);
        }))
        .child(indicator)
        .child(div().flex_1().truncate().text_color(rgb(TEXT)).child(name))
        .child(
            div()
                .w(px(88.0))
                .flex_shrink_0()
                .text_color(rgb(TEXT))
                .child(freq),
        )
        .child(
            div()
                .w(px(36.0))
                .flex_shrink_0()
                .text_color(rgb(TEXT_DIM))
                .child(mode),
        );
    if active {
        row = row.bg(rgba(0xff5a4f22));
    }
    row
}

/// Widths of the manager columns, shared by the header and the rows.
const MANAGER_FREQ_W: f32 = 104.0;
const MANAGER_MODE_W: f32 = 44.0;
const MANAGER_BW_W: f32 = 56.0;
const MANAGER_GROUP_W: f32 = 96.0;
const MANAGER_ACTION_W: f32 = 96.0;

/// Full Bookmark Manager overlay, rendered by the workspace when open.
pub(crate) fn bookmark_manager_overlay(
    ws: &mut Workspace,
    window: &mut Window,
    cx: &mut Context<Workspace>,
) -> Option<Div> {
    ws.bookmark_manager_open
        .then(|| bookmark_manager(ws, window, cx))
}

/// Modal panel: search/filter/sort toolbar, full list and inline editor.
fn bookmark_manager(ws: &mut Workspace, window: &mut Window, cx: &mut Context<Workspace>) -> Div {
    let active_freq = ws.active_freq();
    let query = ws.bookmark_search_input.read(cx).value().to_string();
    let filter = ws.bookmark_group_filter.clone();
    let groups = bookmark_groups(ws);
    let indices = bookmark_indices(ws, &query, filter.as_deref());
    let editing = ws.bookmark_edit;
    let group_label = filter.clone().unwrap_or_else(|| "All".to_string());
    let sort_label = ws.bookmark_sort.label();

    let search = Input::new(&ws.bookmark_search_input)
        .id("bookmark-search")
        .flex_1()
        .bg(rgb(BACKGROUND))
        .border_color(rgb(GRID));

    let toolbar = div()
        .flex()
        .items_center()
        .gap_2()
        .text_sm()
        .child(search)
        .child(bookmark_tool_button(
            "bookmark-group-filter",
            format!("Group: {group_label} ▾"),
            ws.bookmark_group_menu_open,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.bookmark_group_menu_open = !view.bookmark_group_menu_open;
                cx.notify();
            }),
        ))
        .child(bookmark_tool_button(
            "bookmark-sort",
            format!("Sort: {sort_label}"),
            ws.bookmark_sort != crate::ui::workspace::BookmarkSort::Custom,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.bookmark_sort = view.bookmark_sort.next();
                cx.notify();
            }),
        ))
        .child(bookmark_tool_button(
            "bookmark-add-current",
            "+ Add Current".to_string(),
            false,
            cx.listener(|view, _: &ClickEvent, window, cx| {
                let index = view.add_bookmark_auto();
                view.bookmark_search_input
                    .update(cx, |state, cx| state.set_value(String::new(), window, cx));
                view.bookmark_group_filter = None;
                view.bookmark_group_menu_open = false;
                view.bookmark_sort = crate::ui::workspace::BookmarkSort::Custom;
                start_bookmark_edit(view, index, window, cx);
                cx.notify();
            }),
        ))
        .child(bookmark_tool_button(
            "bookmark-manager-close",
            "×".to_string(),
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.bookmark_manager_open = false;
                view.bookmark_group_menu_open = false;
                cx.notify();
            }),
        ));

    let group_menu = ws.bookmark_group_menu_open.then(|| {
        let mut menu = div()
            .id("bookmark-group-menu")
            .flex()
            .flex_wrap()
            .gap_1()
            .p_1()
            .rounded_md()
            .border_1()
            .border_color(rgb(GRID))
            .bg(rgb(BACKGROUND))
            .child(bookmark_group_item(
                0,
                "All".to_string(),
                filter.is_none(),
                None,
                cx,
            ));
        for (position, group) in groups.iter().enumerate() {
            menu = menu.child(bookmark_group_item(
                position + 1,
                group.clone(),
                filter.as_deref() == Some(group.as_str()),
                Some(group.clone()),
                cx,
            ));
        }
        menu
    });

    let header_row = div()
        .flex()
        .items_center()
        .gap_2()
        .pl_2()
        .pr_5()
        .py_1()
        .text_xs()
        .text_color(rgb(TEXT_DIM))
        .child(div().w(px(6.0)).flex_shrink_0())
        .child(div().flex_1().child("Name"))
        .child(
            div()
                .w(px(MANAGER_FREQ_W))
                .flex_shrink_0()
                .child("Frequency"),
        )
        .child(div().w(px(MANAGER_MODE_W)).flex_shrink_0().child("Mode"))
        .child(div().w(px(MANAGER_BW_W)).flex_shrink_0().child("BW"))
        .child(div().w(px(MANAGER_GROUP_W)).flex_shrink_0().child("Group"))
        .child(
            div()
                .w(px(MANAGER_ACTION_W))
                .flex_shrink_0()
                .flex()
                .justify_end()
                .child("Actions"),
        );

    let mut rows: Vec<Stateful<Div>> = Vec::with_capacity(indices.len());
    for index in indices {
        if editing == Some(index) {
            rows.push(bookmark_edit_row(ws, index, window, cx));
            continue;
        }
        let Some(bookmark) = ws.bookmarks().get(index).cloned() else {
            continue;
        };
        rows.push(bookmark_manager_row(index, &bookmark, active_freq, cx));
    }

    let list = if rows.is_empty() {
        div()
            .id("bookmark-manager-list-empty")
            .flex()
            .flex_1()
            .items_center()
            .justify_center()
            .text_color(rgb(TEXT_DIM))
            .child("No bookmarks match the filter")
    } else {
        div()
            .id("bookmark-manager-list-container")
            .relative()
            .flex()
            .flex_col()
            .flex_1()
            .min_h(px(0.0))
            .child(
                div()
                    .id("bookmark-manager-list")
                    .flex()
                    .flex_col()
                    .flex_1()
                    .min_h(px(0.0))
                    .overflow_y_scroll()
                    .track_scroll(&ws.bookmark_scroll)
                    .children(rows),
            )
            .child(
                div().absolute().inset_0().child(
                    Scrollbar::vertical(&ws.bookmark_scroll)
                        .id("bookmark-manager-scrollbar")
                        .mode(ScrollbarMode::Always)
                        .viewport_from_layout(),
                ),
            )
    };

    let mut panel = div()
        .id("bookmark-manager")
        .w(px(880.0))
        .h(px(560.0))
        .flex()
        .flex_col()
        .gap_2()
        .p_3()
        .rounded_md()
        .border_1()
        .border_color(rgb(ACCENT))
        .bg(rgb(PANEL2))
        .overflow_hidden()
        .track_focus(&ws.bookmark_manager_focus)
        .capture_key_down(cx.listener(|view, event: &KeyDownEvent, _, cx| {
            if event.keystroke.key.eq_ignore_ascii_case("escape") {
                view.bookmark_manager_open = false;
                view.bookmark_group_menu_open = false;
                cx.notify();
            }
        }))
        .on_mouse_down_out(cx.listener(|view, _: &MouseDownEvent, _, cx| {
            view.bookmark_manager_open = false;
            view.bookmark_group_menu_open = false;
            cx.notify();
        }))
        .child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .text_sm()
                .text_color(rgb(TEXT))
                .child("Bookmark Manager")
                .child(
                    div()
                        .text_xs()
                        .text_color(rgb(TEXT_DIM))
                        .child("Click a row to tune · Esc to close"),
                ),
        )
        .child(toolbar);
    if let Some(menu) = group_menu {
        panel = panel.child(menu);
    }
    panel = panel.child(header_row).child(list);

    div()
        .absolute()
        .inset_0()
        .flex()
        .items_center()
        .justify_center()
        .bg(rgba(0x000000aa))
        .occlude()
        .child(panel)
}

/// One row of the manager list, with Edit and Delete actions.
fn bookmark_manager_row(
    index: usize,
    bookmark: &Bookmark,
    active_freq: f64,
    cx: &mut Context<Workspace>,
) -> Stateful<Div> {
    let active = (bookmark.freq_hz - active_freq).abs() < 100.0;
    let name = bookmark_display_name(bookmark);
    let freq = format_bookmark_freq(bookmark.freq_hz);
    let mode = bookmark_display_mode(bookmark);
    let bandwidth = bookmark_bandwidth(bookmark);
    let group = bookmark_display_group(bookmark);
    let indicator = if active {
        div()
            .w(px(6.0))
            .h(px(6.0))
            .flex_shrink_0()
            .rounded_full()
            .bg(rgb(ACCENT))
    } else {
        div().w(px(6.0)).flex_shrink_0()
    };
    let edit = div()
        .id(("bookmark-edit", index))
        .px_1()
        .rounded_sm()
        .border_1()
        .border_color(rgb(GRID))
        .hover(|style| style.bg(rgb(GRID)))
        .cursor_pointer()
        .child("Edit")
        .on_click(cx.listener(move |view, _: &ClickEvent, window, cx| {
            cx.stop_propagation();
            start_bookmark_edit(view, index, window, cx);
            cx.notify();
        }));
    let delete = div()
        .id(("bookmark-delete", index))
        .px_1()
        .rounded_sm()
        .border_1()
        .border_color(rgb(GRID))
        .hover(|style| style.bg(rgb(GRID)))
        .cursor_pointer()
        .child("×")
        .on_click(cx.listener(move |view, _: &ClickEvent, _, cx| {
            cx.stop_propagation();
            view.remove_bookmark(index);
            cx.notify();
        }));

    let mut row = div()
        .id(("bookmark-manager-row", index))
        .flex()
        .flex_shrink_0()
        .items_center()
        .gap_2()
        .h(px(24.0))
        .pl_2()
        .pr_5()
        .border_b_1()
        .border_color(rgb(GRID))
        .cursor_pointer()
        .hover(|style| style.bg(rgb(GRID)))
        .on_click(cx.listener(move |view, _: &ClickEvent, _, cx| {
            view.apply_bookmark(index, cx);
        }))
        .child(indicator)
        .child(div().flex_1().truncate().text_color(rgb(TEXT)).child(name))
        .child(
            div()
                .w(px(MANAGER_FREQ_W))
                .flex_shrink_0()
                .text_color(rgb(TEXT))
                .child(freq),
        )
        .child(
            div()
                .w(px(MANAGER_MODE_W))
                .flex_shrink_0()
                .text_color(rgb(TEXT_DIM))
                .child(mode),
        )
        .child(
            div()
                .w(px(MANAGER_BW_W))
                .flex_shrink_0()
                .text_color(rgb(TEXT_DIM))
                .child(bandwidth),
        )
        .child(
            div()
                .w(px(MANAGER_GROUP_W))
                .flex_shrink_0()
                .truncate()
                .text_color(rgb(TEXT_DIM))
                .child(group),
        )
        .child(
            div()
                .w(px(MANAGER_ACTION_W))
                .flex_shrink_0()
                .flex()
                .items_center()
                .justify_end()
                .gap_1()
                .child(edit)
                .child(delete),
        );
    if active {
        row = row.bg(rgba(0xff5a4f22));
    }
    row
}

/// Inline editor form for the selected bookmark.
fn bookmark_edit_row(
    ws: &mut Workspace,
    index: usize,
    _window: &mut Window,
    cx: &mut Context<Workspace>,
) -> Stateful<Div> {
    let mode = BOOKMARK_MODES[ws.bookmark_edit_mode % BOOKMARK_MODES.len()];
    let bandwidth = bookmark_bandwidth_hz(mode, ws.bookmark_edit_bandwidth)
        .map_or_else(|| "-".to_string(), format_bandwidth);
    let name_input = ws.bookmark_edit_name_input.clone();
    let freq_input = ws.bookmark_edit_freq_input.clone();
    let group_input = ws.bookmark_edit_group_input.clone();
    div()
        .id(("bookmark-edit-row", index))
        .flex()
        .flex_shrink_0()
        .items_center()
        .gap_2()
        .h(px(32.0))
        .pl_2()
        .pr_5()
        .bg(rgb(PANEL))
        .border_b_1()
        .border_color(rgb(ACCENT))
        .child(
            Input::new(&name_input)
                .id("bookmark-edit-name")
                .flex_1()
                .bg(rgb(BACKGROUND))
                .border_color(rgb(GRID)),
        )
        .child(
            Input::new(&freq_input)
                .id("bookmark-edit-freq")
                .w(px(MANAGER_FREQ_W))
                .flex_shrink_0()
                .bg(rgb(BACKGROUND))
                .border_color(rgb(GRID)),
        )
        .child(bookmark_tool_button(
            "bookmark-edit-mode",
            mode.to_string(),
            true,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.bookmark_edit_mode = (view.bookmark_edit_mode + 1) % BOOKMARK_MODES.len();
                cx.notify();
            }),
        ))
        .child(
            bookmark_tool_button(
                "bookmark-edit-bandwidth",
                bandwidth,
                true,
                cx.listener(|view, _: &ClickEvent, _, cx| {
                    view.bookmark_edit_bandwidth = (view.bookmark_edit_bandwidth + 1) % 3;
                    cx.notify();
                }),
            )
            .w(px(MANAGER_BW_W))
            .flex_shrink_0(),
        )
        .child(
            Input::new(&group_input)
                .id("bookmark-edit-group")
                .w(px(MANAGER_GROUP_W))
                .flex_shrink_0()
                .bg(rgb(BACKGROUND))
                .border_color(rgb(GRID)),
        )
        .child(bookmark_tool_button(
            "bookmark-edit-group-cycle",
            "↻".to_string(),
            false,
            cx.listener(|view, _: &ClickEvent, window, cx| {
                let current = view.bookmark_edit_group_input.read(cx).value().to_string();
                let groups = bookmark_groups(view);
                let position = groups
                    .iter()
                    .position(|group| group.eq_ignore_ascii_case(current.trim()))
                    .map_or(0, |position| (position + 1) % groups.len());
                let next = groups[position].clone();
                view.bookmark_edit_group_input
                    .update(cx, |state, cx| state.set_value(next, window, cx));
                cx.notify();
            }),
        ))
        .child(bookmark_tool_button(
            "bookmark-edit-save",
            "Save".to_string(),
            false,
            cx.listener(move |view, _: &ClickEvent, window, cx| {
                finish_bookmark_edit(view, index, window, cx);
                cx.notify();
            }),
        ))
        .child(bookmark_tool_button(
            "bookmark-edit-cancel",
            "Cancel".to_string(),
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.bookmark_edit = None;
                cx.notify();
            }),
        ))
}

/// Small bordered command button used by the manager toolbar and rows.
fn bookmark_tool_button(
    id: &'static str,
    label: String,
    active: bool,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    let mut element = div()
        .id(id)
        .px_2()
        .rounded_md()
        .border_1()
        .border_color(rgb(if active { ACCENT } else { GRID }))
        .hover(|style| style.bg(rgb(GRID)))
        .cursor_pointer()
        .child(label)
        .on_click(on_click);
    if active {
        element = element.bg(rgb(0x3a1f1d));
    }
    element
}

/// One item of the expanded group filter.
fn bookmark_group_item(
    position: usize,
    label: String,
    active: bool,
    group: Option<String>,
    cx: &mut Context<Workspace>,
) -> Stateful<Div> {
    let mut element = div()
        .id(("bookmark-group-item", position))
        .px_2()
        .rounded_md()
        .border_1()
        .border_color(rgb(if active { ACCENT } else { GRID }))
        .bg(rgb(if active { 0x3a1f1d } else { BACKGROUND }))
        .hover(|style| style.bg(rgb(GRID)))
        .cursor_pointer()
        .child(label)
        .on_click(cx.listener(move |view, _: &ClickEvent, _, cx| {
            view.bookmark_group_filter = group.clone();
            view.bookmark_group_menu_open = false;
            cx.notify();
        }));
    if active {
        element = element.bg(rgb(0x3a1f1d));
    }
    element
}

/// Distinct groups from presets and saved bookmarks, in display order.
fn bookmark_groups(ws: &Workspace) -> Vec<String> {
    let mut groups: Vec<String> = BOOKMARK_PRESET_GROUPS
        .iter()
        .map(|group| (*group).to_string())
        .collect();
    for bookmark in ws.bookmarks() {
        let group = bookmark.group.trim();
        if !group.is_empty() && !groups.iter().any(|known| known == group) {
            groups.push(group.to_string());
        }
    }
    groups
}

/// Saved indices matching the search text and group filter, in the selected order.
fn bookmark_indices(ws: &Workspace, query: &str, filter: Option<&str>) -> Vec<usize> {
    let query = query.trim().to_lowercase();
    let mut indices: Vec<usize> = ws
        .bookmarks()
        .iter()
        .enumerate()
        .filter(|(_, bookmark)| {
            filter.is_none_or(|group| bookmark.group == group) && bookmark_matches(bookmark, &query)
        })
        .map(|(index, _)| index)
        .collect();
    match ws.bookmark_sort {
        crate::ui::workspace::BookmarkSort::Custom => {}
        crate::ui::workspace::BookmarkSort::NameAsc => {
            indices.sort_by_key(|index| ws.bookmarks()[*index].name.to_lowercase())
        }
        crate::ui::workspace::BookmarkSort::NameDesc => {
            indices
                .sort_by_key(|index| std::cmp::Reverse(ws.bookmarks()[*index].name.to_lowercase()));
        }
        crate::ui::workspace::BookmarkSort::FreqAsc => indices.sort_by(|a, b| {
            ws.bookmarks()[*a]
                .freq_hz
                .total_cmp(&ws.bookmarks()[*b].freq_hz)
        }),
        crate::ui::workspace::BookmarkSort::FreqDesc => indices.sort_by(|a, b| {
            ws.bookmarks()[*b]
                .freq_hz
                .total_cmp(&ws.bookmarks()[*a].freq_hz)
        }),
    }
    indices
}

/// Name-or-frequency match for the manager search box.
fn bookmark_matches(bookmark: &Bookmark, query: &str) -> bool {
    if query.is_empty() {
        return true;
    }
    if bookmark.name.to_lowercase().contains(query)
        || format_bookmark_freq(bookmark.freq_hz)
            .to_lowercase()
            .contains(query)
    {
        return true;
    }
    let numeric = query
        .trim_end_matches("mhz")
        .trim_end_matches("khz")
        .trim_end_matches("hz")
        .trim();
    numeric
        .parse::<f64>()
        .ok()
        .is_some_and(|mhz| (bookmark.freq_hz - mhz * 1e6).abs() < 5_000.0)
}

/// Populates the inline editor from a saved bookmark and selects it.
fn start_bookmark_edit(
    ws: &mut Workspace,
    index: usize,
    window: &mut Window,
    cx: &mut Context<Workspace>,
) {
    let Some(bookmark) = ws.bookmarks().get(index).cloned() else {
        return;
    };
    ws.bookmark_edit = Some(index);
    ws.bookmark_group_menu_open = false;
    ws.bookmark_edit_name_input.update(cx, |state, cx| {
        state.set_value(bookmark.name.clone(), window, cx);
    });
    ws.bookmark_edit_freq_input.update(cx, |state, cx| {
        state.set_value(format!("{:.6}", bookmark.freq_hz / 1e6), window, cx);
    });
    ws.bookmark_edit_group_input.update(cx, |state, cx| {
        state.set_value(bookmark.group.clone(), window, cx);
    });
    ws.bookmark_edit_mode = BOOKMARK_MODES
        .iter()
        .position(|mode| mode.eq_ignore_ascii_case(bookmark.mode.trim()))
        .unwrap_or(1);
    ws.bookmark_edit_bandwidth = bookmark.bandwidth_index.min(2);
}

/// Validates the edit fields and writes the bookmark back to the settings file.
fn finish_bookmark_edit(
    ws: &mut Workspace,
    index: usize,
    _window: &mut Window,
    cx: &mut Context<Workspace>,
) {
    let name = ws.bookmark_edit_name_input.read(cx).value().to_string();
    let freq_text = ws.bookmark_edit_freq_input.read(cx).value().to_string();
    let group = ws.bookmark_edit_group_input.read(cx).value().to_string();
    let Some(freq_hz) = parse_bookmark_mhz(&freq_text) else {
        return;
    };
    let mode = BOOKMARK_MODES[ws.bookmark_edit_mode % BOOKMARK_MODES.len()].to_string();
    let name = if name.trim().is_empty() {
        format!("{:.4} MHz ({mode})", freq_hz / 1e6)
    } else {
        name.trim().to_string()
    };
    ws.update_bookmark(
        index,
        name,
        freq_hz,
        mode,
        ws.bookmark_edit_bandwidth,
        group,
    );
    ws.bookmark_edit = None;
}

/// Parses the MHz editor field, accepting an optional unit suffix.
fn parse_bookmark_mhz(text: &str) -> Option<f64> {
    let trimmed = text.trim();
    let trimmed = trimmed
        .strip_suffix("MHz")
        .or_else(|| trimmed.strip_suffix("mhz"))
        .unwrap_or(trimmed)
        .trim();
    trimmed
        .parse::<f64>()
        .ok()
        .filter(|mhz| mhz.is_finite() && *mhz > 0.0)
        .map(|mhz| mhz * 1e6)
}

fn bookmark_display_name(bookmark: &Bookmark) -> String {
    if bookmark.name.trim().is_empty() {
        format_bookmark_freq(bookmark.freq_hz)
    } else {
        bookmark.name.clone()
    }
}

fn bookmark_display_mode(bookmark: &Bookmark) -> String {
    if bookmark.mode.trim().is_empty() {
        "-".to_string()
    } else {
        bookmark.mode.clone()
    }
}

fn bookmark_display_group(bookmark: &Bookmark) -> String {
    if bookmark.group.trim().is_empty() {
        "General".to_string()
    } else {
        bookmark.group.clone()
    }
}

/// Human-readable width for a bookmark, `-` when the mode has no bandwidth table (RAW).
fn bookmark_bandwidth(bookmark: &Bookmark) -> String {
    bookmark_bandwidth_hz(&bookmark.mode, bookmark.bandwidth_index)
        .map_or_else(|| "-".to_string(), format_bandwidth)
}

/// Width in Hz for a config mode name and an index, clamped to the table for that mode.
fn bookmark_bandwidth_hz(mode: &str, index: usize) -> Option<f64> {
    let kind = ModeKind::from_config(mode.trim())?;
    let (widths, _) = kind.bandwidths();
    Some(widths[index.min(widths.len() - 1)])
}

/// Compact width label: `200 Hz`, `2.4k`, `12.5k`, `150k`.
fn format_bandwidth(hz: f64) -> String {
    if hz < 1_000.0 {
        return format!("{hz:.0} Hz");
    }
    let khz = hz / 1_000.0;
    let text = format!("{khz:.3}");
    format!("{}k", text.trim_end_matches('0').trim_end_matches('.'))
}

/// Frequency readout for a bookmark row, in MHz or kHz.
fn format_bookmark_freq(hz: f64) -> String {
    if hz >= 1_000_000.0 {
        format!("{:.4} MHz", hz / 1e6)
    } else if hz >= 1_000.0 {
        format!("{:.3} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

/// The spectrum (35%) + frequency axis + waterfall (65%) block, with mouse navigation and the
/// floating "Full band" reset and hint.
fn scope(ws: &mut Workspace, window: &mut Window, cx: &mut Context<Workspace>) -> Div {
    let width = f32::from(window.viewport_size().width).max(1.0);
    let (overlay, tick_step, tick_hz) = overlay(ws);
    let spectrum = ws.radio.latest.clone();
    let image = ws.radio.image.clone();
    let spectrum_overlay = overlay.clone();
    let waterfall_overlay = overlay.clone();

    // dB reference labels along the left edge of the spectrum.
    let mut db_labels = Vec::new();
    let mut level = MAX_DB - 20.0;
    while level > MIN_DB {
        db_labels.push(
            div()
                .absolute()
                .left(px(4.0))
                .top(relative(db_frac(level)))
                .text_xs()
                .text_color(rgb(TEXT_DIM))
                .child(format!("{level:.0}")),
        );
        level -= 20.0;
    }

    // Number of each VFO next to its tuning line.
    let vfo_labels: Vec<_> = overlay
        .vfos
        .iter()
        .enumerate()
        .filter(|(_, mark)| (0.0..=1.0).contains(&mark.tuned))
        .map(|(index, mark)| {
            div()
                .absolute()
                .left(px(mark.tuned * width + 4.0))
                .top(px(2.0))
                .text_xs()
                .text_color(rgb(mark.color))
                .child(if mark.recording {
                    format!("{} REC", index + 1)
                } else {
                    format!("{}", index + 1)
                })
        })
        .collect();

    let axis_labels: Vec<_> = tick_hz
        .iter()
        .zip(&overlay.ticks)
        .map(|(hz, frac)| {
            let label = format_mhz(*hz, tick_step);
            // Centers the label on the tick, estimating 6.5 pixels per character.
            let x = frac * width - label.len() as f32 * 3.25;
            div()
                .absolute()
                .left(px(x))
                .top(px(3.0))
                .text_xs()
                .child(label)
        })
        .collect();

    div()
        .relative()
        .flex_1()
        .flex()
        .flex_col()
        .on_mouse_down(
            MouseButton::Left,
            cx.listener(|view, event: &MouseDownEvent, window, cx| {
                let width = f32::from(window.viewport_size().width).max(1.0);
                view.click_at_x(f32::from(event.position.x), width);
                cx.notify();
            }),
        )
        .on_mouse_down(
            MouseButton::Right,
            cx.listener(|view, event: &MouseDownEvent, _, _| {
                view.radio.pan_last_x = Some(f32::from(event.position.x));
            }),
        )
        .on_mouse_move(cx.listener(|view, event: &MouseMoveEvent, window, cx| {
            let width = f32::from(window.viewport_size().width).max(1.0);
            let x = f32::from(event.position.x);
            match event.pressed_button {
                Some(MouseButton::Left) => {
                    if view.radio.drag_tunes {
                        view.tune_to_x(x, width);
                    }
                }
                Some(MouseButton::Right) => {
                    if let Some(last) = view.radio.pan_last_x {
                        view.radio.view_range.pan(((last - x) / width) as f64);
                    }
                    view.radio.pan_last_x = Some(x);
                }
                _ => view.radio.pan_last_x = None,
            }
            view.radio.cursor_hz = Some(view.radio.view_range.freq_at((x / width) as f64));
            cx.notify();
        }))
        .on_scroll_wheel(cx.listener(|view, event: &ScrollWheelEvent, window, cx| {
            let width = f32::from(window.viewport_size().width).max(1.0);
            let notches = match event.delta {
                ScrollDelta::Lines(lines) => lines.y,
                ScrollDelta::Pixels(pixels) => f32::from(pixels.y) / 40.0,
            };
            if notches != 0.0 {
                cx.stop_propagation();
                let anchor = (f32::from(event.position.x) / width) as f64;
                view.radio
                    .view_range
                    .zoom(ZOOM_STEP.powf(notches as f64), anchor);
                cx.notify();
            }
        }))
        .child(
            div()
                .relative()
                .w_full()
                .flex_grow(35.0)
                .child(
                    canvas(
                        |_, _, _| (),
                        move |bounds, _, window, _| {
                            paint_spectrum(bounds, &spectrum, &spectrum_overlay, window)
                        },
                    )
                    .absolute()
                    .size_full(),
                )
                .children(db_labels)
                .children(vfo_labels),
        )
        .child(
            div()
                .relative()
                .w_full()
                .h(px(AXIS_HEIGHT))
                .bg(rgb(PANEL))
                .overflow_hidden()
                .children(axis_labels),
        )
        .child(
            canvas(
                |_, _, _| (),
                move |bounds, _, window, _| {
                    paint_waterfall(bounds, image, &waterfall_overlay, window)
                },
            )
            .w_full()
            .flex_grow(65.0),
        )
        .child(div().absolute().top(px(6.0)).right(px(8.0)).child(button(
            "zoom-reset",
            "Full band",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                let rate = view.source_info.sample_rate;
                view.radio.view_range = ViewRange::full(rate);
                cx.notify();
            }),
        )))
        .child(
            div()
                .absolute()
                .top(px(8.0))
                .left(px(8.0))
                .text_xs()
                .text_color(rgb(TEXT_DIM))
                .child("Click: tune / select VFO · Wheel: zoom · Right-drag: pan"),
        )
}

/// Bottom dock with the textual decoder output: RDS, TETRA line, aircraft/stations/objects
/// tables, TETRA calls and the decoded-events feed.
fn decoder_dock(ws: &Workspace, cx: &mut Context<Workspace>) -> Div {
    div()
        .flex()
        .flex_col()
        .border_t_1()
        .border_color(rgb(GRID))
        .bg(rgb(PANEL))
        .children(
            rds_line(ws).map(|line| div().px_3().pt_1().text_color(rgb(TEXT_DIM)).child(line)),
        )
        .children(stations_panel(ws))
        .children(objects_panel(ws))
        .children(events_panel(ws, cx))
}

/// Line with the RDS data of the active VFO; absent outside WFM mode.
fn rds_line(ws: &Workspace) -> Option<String> {
    let vfo = &ws.vfos[ws.active];
    if vfo.config().mode != Mode::Wfm {
        return None;
    }
    let Some(rds) = ws.status.get(&vfo.id).and_then(|s| s.rds.as_ref()) else {
        return Some("RDS   waiting".to_string());
    };
    let pi = rds.pi.map_or("----".to_string(), |pi| format!("{pi:04X}"));
    Some(format!("RDS   PI {pi}   {}   {}", rds.name, rds.text))
}

/// Panel of decoded events, or nothing if no decoder is active and the list is empty. The file
/// log is written by the engine: here there is only the recent list.
fn events_panel(ws: &Workspace, cx: &mut Context<Workspace>) -> Option<Div> {
    let active = ws.adsb
        || ws.vfos.iter().any(|vfo| {
            vfo.pocsag
                || vfo.aprs
                || vfo.acars
                || vfo.flex
                || vfo.ism
                || vfo.tetra
                || vfo.edacs
                || vfo.dmr
        });
    if !active && ws.events.is_empty() {
        return None;
    }
    let header = div()
        .flex()
        .items_center()
        .gap_2()
        .child(format!(
            "Events ({})   log in {}",
            ws.events.len(),
            event_log_dir().display()
        ))
        .child(button(
            "events-clear",
            "Clear",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.events.clear();
                cx.notify();
            }),
        ));
    let mut lines: Vec<Div> = ws
        .events
        .latest(EVENT_ROWS)
        .map(|event| {
            div()
                .h(px(EVENT_ROW_HEIGHT))
                .overflow_hidden()
                .whitespace_nowrap()
                .text_xs()
                .child(event.line())
        })
        .collect();
    if lines.is_empty() {
        lines.push(
            div()
                .h(px(EVENT_ROW_HEIGHT))
                .text_xs()
                .text_color(rgb(TEXT_DIM))
                .child("waiting for messages"),
        );
    }
    Some(
        div()
            .px_3()
            .py_1()
            .bg(rgb(PANEL))
            .child(header)
            .children(lines),
    )
}

/// Table of APRS stations; only with at least one VFO with APRS on.
fn stations_panel(ws: &Workspace) -> Option<Div> {
    if !ws.vfos.iter().any(|vfo| vfo.aprs) {
        return None;
    }
    let header = ws
        .aprs_report
        .as_ref()
        .map_or("Stations   starting".to_string(), AprsReport::header);
    let mut lines: Vec<Div> = ws
        .aprs_report
        .iter()
        .flat_map(|report| report.stations.iter().take(STATION_ROWS))
        .map(|row| {
            div()
                .h(px(EVENT_ROW_HEIGHT))
                .overflow_hidden()
                .whitespace_nowrap()
                .text_xs()
                .child(row.line())
        })
        .collect();
    if lines.is_empty() {
        lines.push(
            div()
                .h(px(EVENT_ROW_HEIGHT))
                .text_xs()
                .text_color(rgb(TEXT_DIM))
                .child("waiting for packets"),
        );
    }
    Some(
        div()
            .px_3()
            .py_1()
            .bg(rgb(PANEL))
            .child(header)
            .children(lines),
    )
}

/// Table of APRS objects and items: appears only when there is at least one.
fn objects_panel(ws: &Workspace) -> Option<Div> {
    if !ws.vfos.iter().any(|vfo| vfo.aprs) {
        return None;
    }
    let report = ws.aprs_report.as_ref()?;
    if report.objects.is_empty() {
        return None;
    }
    let lines: Vec<Div> = report
        .objects
        .iter()
        .take(OBJECT_ROWS)
        .map(|row| {
            div()
                .h(px(EVENT_ROW_HEIGHT))
                .overflow_hidden()
                .whitespace_nowrap()
                .text_xs()
                .child(row.line())
        })
        .collect();
    Some(
        div()
            .px_3()
            .py_1()
            .bg(rgb(PANEL))
            .child(report.objects_header())
            .children(lines),
    )
}

/// `mm:ss`-style elapsed time for the recording cards; the hour appears only when needed.
fn fmt_hms(seconds: f32) -> String {
    let s = seconds.round().max(0.0) as u32;
    format!("{:02}:{:02}:{:02}", s / 3600, s % 3600 / 60, s % 60)
}

fn make_image(waterfall: &Waterfall) -> Arc<RenderImage> {
    let buffer = ImageBuffer::<Rgba<u8>, Vec<u8>>::from_raw(
        waterfall.width() as u32,
        waterfall.height() as u32,
        waterfall.to_bgra(),
    )
    .expect("the buffer has exactly width x height x 4 bytes");
    Arc::new(RenderImage::new(SmallVec::from_elem(
        ImageFrame::new(buffer),
        1,
    )))
}

/// Fraction of the spectrum height (0 = top) for a given dB value.
fn db_frac(value: f32) -> f32 {
    (1.0 - (value - MIN_DB) / (MAX_DB - MIN_DB)).clamp(0.0, 1.0)
}

fn db_to_y(value: f32, height: f32) -> f32 {
    db_frac(value) * height
}

/// Vertical rectangle `width` pixels wide at horizontal position `frac` of `bounds`.
fn vertical(bounds: Bounds<Pixels>, frac: f32, width: f32) -> Bounds<Pixels> {
    let x = f32::from(bounds.origin.x) + frac * f32::from(bounds.size.width);
    Bounds::new(
        point(px(x), bounds.origin.y),
        size(px(width), bounds.size.height),
    )
}

/// Draws the band and frequency of each VFO over `bounds`, in the VFO color: a veil over the
/// band (a little stronger for the selected VFO), two solid edges each with a thin dark outline
/// on the outside, so they stand out on strong signals, and the tuning line. The selected VFO
/// goes on top of the others.
fn paint_vfos(bounds: Bounds<Pixels>, vfos: &[VfoMark], window: &mut Window) {
    let width = f32::from(bounds.size.width);
    let outline = rgba(0x000000b0);
    let mut ordered: Vec<&VfoMark> = vfos.iter().collect();
    ordered.sort_by_key(|mark| mark.active);
    for mark in ordered {
        if mark.hi < 0.0 || mark.lo > 1.0 {
            continue;
        }
        let lo = mark.lo.clamp(0.0, 1.0);
        let hi = mark.hi.clamp(0.0, 1.0);
        let mut band = vertical(bounds, lo, 0.0);
        band.size.width = px((hi - lo) * width);
        let veil = if mark.active { 0x33 } else { 0x26 };
        window.paint_quad(fill(band, with_alpha(mark.color, veil)));
        let px_frac = 1.0 / width.max(1.0);
        // Outline outside the band: left of the low edge, right of the high one.
        for (edge, outside) in [(mark.lo, mark.lo - px_frac), (mark.hi, mark.hi + px_frac)] {
            if (0.0..=1.0).contains(&edge) {
                window.paint_quad(fill(vertical(bounds, outside, 1.0), outline));
                window.paint_quad(fill(vertical(bounds, edge, 1.0), rgb(mark.color)));
            }
        }
        if (0.0..=1.0).contains(&mark.tuned) {
            window.paint_quad(fill(vertical(bounds, mark.tuned, 1.0), rgb(mark.color)));
        }
    }
}

/// Draws grid, spectrum trace and VFOs inside `bounds`.
fn paint_spectrum(bounds: Bounds<Pixels>, db: &[f32], overlay: &Overlay, window: &mut Window) {
    window.paint_quad(fill(bounds, rgb(BACKGROUND)));
    let left = f32::from(bounds.origin.x);
    let top = f32::from(bounds.origin.y);
    let width = f32::from(bounds.size.width);
    let height = f32::from(bounds.size.height);
    if width < 2.0 || height < 2.0 || db.is_empty() {
        return;
    }

    // Grid: a horizontal line every 20 dB, a vertical one for each frequency tick.
    let mut level = MAX_DB;
    while level >= MIN_DB {
        let y = top + db_to_y(level, height);
        window.paint_quad(fill(
            Bounds::new(point(px(left), px(y)), size(px(width), px(1.0))),
            rgb(GRID),
        ));
        level -= 20.0;
    }
    for tick in &overlay.ticks {
        window.paint_quad(fill(vertical(bounds, *tick, 1.0), rgb(GRID)));
    }

    // Visible spectrum portion, in fractional bins.
    let bins = db.len() as f64;
    let bin_of = |frac: f64| (overlay.view.freq_at(frac) / overlay.sample_rate + 0.5) * bins;
    let first = bin_of(0.0);
    let visible = bin_of(1.0) - first;
    let columns = width.floor() as usize;
    let mut builder = PathBuilder::stroke(px(1.0));
    let mut started = false;
    let mut add = |x: f32, value: f32| {
        let p = point(px(left + x), px(top + db_to_y(value, height)));
        if started {
            builder.line_to(p);
        } else {
            builder.move_to(p);
            started = true;
        }
    };
    if visible >= columns as f64 {
        // More bins than pixels: for each column the maximum, to avoid losing the peaks.
        for column in 0..columns {
            let from = (first + visible * column as f64 / columns as f64).max(0.0) as usize;
            let to = (first + visible * (column + 1) as f64 / columns as f64).ceil() as usize;
            let from = from.min(db.len() - 1);
            let to = to.clamp(from + 1, db.len());
            let peak = db[from..to].iter().copied().fold(f32::MIN, f32::max);
            add(column as f32 + 0.5, peak);
        }
    } else {
        // More pixels than bins: one point per bin, joined by segments.
        let from = (first.floor().max(0.0)) as usize;
        let to = ((first + visible).ceil() as usize + 1).min(db.len());
        for (bin, value) in db.iter().enumerate().take(to).skip(from) {
            add(
                ((bin as f64 + 0.5 - first) / visible) as f32 * width,
                *value,
            );
        }
    }
    if let Ok(path) = builder.build() {
        window.paint_path(path, rgb(TRACE));
    }

    paint_vfos(bounds, &overlay.vfos, window);
}

/// Draws the visible portion of the waterfall and the VFOs over `bounds`.
fn paint_waterfall(
    bounds: Bounds<Pixels>,
    image: Arc<RenderImage>,
    overlay: &Overlay,
    window: &mut Window,
) {
    // The image covers the whole band: it is positioned so that the visible part coincides
    // with `bounds`, the rest is clipped.
    let width = f32::from(bounds.size.width);
    let full_left = overlay.view.frac_of(-overlay.sample_rate / 2.0) as f32;
    let image_bounds = Bounds::new(
        point(bounds.origin.x + px(full_left * width), bounds.origin.y),
        size(
            px(width * overlay.view.zoom_factor() as f32),
            bounds.size.height,
        ),
    );
    let _ = window.paint_image(bounds, image_bounds, Corners::default(), image, 0, false);
    paint_vfos(bounds, &overlay.vfos, window);
}

#[cfg(test)]
mod tests {
    use super::RadioView;

    #[test]
    fn waterfall_image_is_rebuilt_only_when_dirty() {
        let mut view = RadioView::new(2_400_000.0);
        let initial_id = view.image.id;

        view.sync_image();
        assert_eq!(view.image.id, initial_id);
        assert!(view.retired.is_empty());

        view.mark_image_dirty();
        view.sync_image();
        assert_ne!(view.image.id, initial_id);
        assert_eq!(view.retired.len(), 1);
        assert_eq!(view.retired[0].id, initial_id);
        assert!(!view.image_dirty);

        let synced_id = view.image.id;
        // Without a render, repeated rows only set the flag: no image is retired.
        for _ in 0..100 {
            view.mark_image_dirty();
        }
        assert_eq!(view.retired.len(), 1);
        assert_eq!(view.image.id, synced_id);
        view.sync_image();
        assert_eq!(view.retired.len(), 2);
        assert_ne!(view.image.id, synced_id);
        view.sync_image();
        assert_eq!(view.retired.len(), 2);
    }
}
