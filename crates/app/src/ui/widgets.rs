//! Small reusable widgets shared across views.

use std::sync::Arc;

use gpui_kit::component::slider::{Slider, SliderState};
use gpui_kit::*;

use crate::ui::theme::{ACCENT, BACKGROUND, FREQ_ZERO, GOLD, GRID, TEXT, TEXT_DIM, TRACE};

/// A toggle/action button: border and background highlight the `active` state.
pub fn button(
    id: &'static str,
    label: &'static str,
    active: bool,
    on_click: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .px_2()
        .rounded_md()
        .border_1()
        .border_color(rgb(if active { ACCENT } else { GRID }))
        .bg(rgb(if active { 0x3a1f1d } else { BACKGROUND }))
        .hover(|style| style.bg(rgb(GRID)))
        .cursor_pointer()
        .child(label)
        .on_click(on_click)
}

/// Label, minus button, value, plus button. Kept for the Voice/Trunking views (UI-3/UI-4).
#[allow(dead_code)]
pub fn stepper(
    name: &'static str,
    value: String,
    on_minus: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
    on_plus: impl Fn(&ClickEvent, &mut Window, &mut App) + 'static,
) -> Div {
    div()
        .flex()
        .items_center()
        .gap_1()
        .ml_3()
        .child(div().text_color(rgb(TEXT_DIM)).child(name))
        .child(button(minus_id(name), "-", false, on_minus))
        .child(div().w(px(76.0)).flex().justify_center().child(value))
        .child(button(plus_id(name), "+", false, on_plus))
}

/// Element id for the minus button of `name`.
#[allow(dead_code)]
pub fn minus_id(name: &'static str) -> &'static str {
    match name {
        "Bandwidth" => "bandwidth-minus",
        "Squelch" => "squelch-minus",
        "Center" => "center-minus",
        "Fine" => "fine-minus",
        "Gain" => "gain-minus",
        "ppm" => "ppm-minus",
        _ => "volume-minus",
    }
}

/// Element id for the plus button of `name`.
#[allow(dead_code)]
pub fn plus_id(name: &'static str) -> &'static str {
    match name {
        "Bandwidth" => "bandwidth-plus",
        "Squelch" => "squelch-plus",
        "Center" => "center-plus",
        "Fine" => "fine-plus",
        "Gain" => "gain-plus",
        "ppm" => "ppm-plus",
        _ => "volume-plus",
    }
}

/// Size of a frequency digit, in pixels.
const FREQ_DIGIT_SIZE: f32 = 32.0;
/// Side of the thousands dot between digit groups, in pixels, scaled with the digits.
const FREQ_DOT_SIZE: f32 = 5.0;
/// Size of the `Hz` unit next to the digits, in pixels.
const FREQ_UNIT_SIZE: f32 = 14.0;
/// Fixed width of the sliders and the frequency readout, so the Tuning and Gain/Volume/Squelch
/// cards line up. Sized for twelve seven-segment digits plus the group dots and the `Hz` label.
const CONTROL_W: f32 = 360.0;
/// Width of a card's slider label column, sized for "Bandwidth", so every label starts and the
/// tracks begin at the same x across the Tuning and Gain/Volume/Squelch cards.
const SLIDER_LABEL_W: f32 = 80.0;
/// Width of the value box on the right of a slider row, sized for the longest readout
/// ("-50 dBFS" / "12.5 kHz"), so the numbers line up right-aligned across rows.
const SLIDER_VALUE_W: f32 = 72.0;

/// A seven-segment display font for the frequency digits when installed, with monospace
/// fallbacks so the digits still read cleanly on any machine.
fn freq_font() -> Font {
    Font {
        family: "DSEG7 Classic".into(),
        fallbacks: Some(FontFallbacks::from_fonts(vec![
            "Consolas".to_string(),
            "Courier New".to_string(),
        ])),
        ..Font::default()
    }
}

/// Scroll notches of a wheel event: one per line, pixels normalised to ~40 px per notch.
fn scroll_notches(event: &ScrollWheelEvent) -> f32 {
    match event.delta {
        ScrollDelta::Lines(lines) => lines.y,
        ScrollDelta::Pixels(pixels) => f32::from(pixels.y) / 40.0,
    }
}

/// 12-digit frequency editor: digits grouped by three, scrolled one digit at a time with
/// automatic carry/borrow between groups. `on_change` receives the new absolute frequency in
/// Hz, already clamped to `range`, the tuning range of the current source.
pub fn freq_spinner(
    id: &'static str,
    hz: f64,
    range: (f64, f64),
    on_change: impl Fn(f64, &mut Window, &mut App) + 'static,
) -> Stateful<Div> {
    let on_change = Arc::new(on_change);
    let (lo, hi) = range;
    let hz = hz.clamp(lo, hi);
    let digits = format!("{hz:012.0}");
    let bytes = digits.as_bytes();
    let font = freq_font();
    // Index of the first non-zero digit: everything before it is a leading zero, drawn dimmed so
    // the significant frequency stands out.
    let first_significant = digits.find(|c| c != '0').unwrap_or(digits.len());

    let mut row = div()
        .id(id)
        .flex()
        .items_center()
        .justify_center()
        .gap_0()
        .m_0()
        .w(px(CONTROL_W));
    for group in 0..4 {
        // One segment per group; the thousands dot belongs to the segment on its left, so the
        // gray `000.` block and the gold `100.000.000` block meet with no gap or margin at all.
        let mut segment = div().flex().items_center().gap_0().m_0();
        for index in 0..3 {
            let place = 11 - (group * 3 + index);
            let step = 10f64.powi(place as i32);
            let digit_index = 11 - place;
            let digit = bytes[digit_index] as char;
            let leading_zero = digit_index < first_significant;
            let on_change = on_change.clone();
            let font = font.clone();
            segment = segment.child(
                div()
                    .m_0()
                    .text_color(rgb(if leading_zero { FREQ_ZERO } else { GOLD }))
                    .text_size(px(FREQ_DIGIT_SIZE))
                    .font(font)
                    .cursor_ns_resize()
                    .child(digit.to_string())
                    .on_scroll_wheel(move |event, window, cx| {
                        let notches = scroll_notches(event);
                        if notches != 0.0 {
                            // Keep the wheel on the digit: the top bar itself scrolls horizontally.
                            cx.stop_propagation();
                            // Wheel up increments, wheel down decrements.
                            let delta = if notches > 0.0 { step } else { -step };
                            let next = (hz + delta).clamp(lo, hi);
                            (on_change)(next, window, cx);
                        }
                    }),
            );
        }
        if group < 3 {
            // A tiny square dot with no font side bearings and no extra slot.
            segment = segment.child(
                div()
                    .m_0()
                    .w(px(FREQ_DOT_SIZE))
                    .h(px(FREQ_DOT_SIZE))
                    .bg(rgb(TEXT_DIM)),
            );
        }
        row = row.child(segment);
    }
    row.child(
        div()
            .ml_1p5()
            .text_size(px(FREQ_UNIT_SIZE))
            .text_color(rgb(TEXT_DIM))
            .child("Hz"),
    )
}

/// A horizontal slider row bound to `state`, which stores the value as a 0..1 fraction. The
/// layout is a single line: the label on the left, the track in the middle and the value with
/// its unit on the right, inside a fixed-width micro-box so the numbers line up vertically
/// across rows. The parent owns the real value: it maps the fraction to the real one in its
/// `SliderEvent::Change` subscription and passes the formatted value as `display`. The slider
/// comes from the `gpui_kit` component library, so its drag is isolated per instance; its track
/// and thumb are tinted with the app's `TRACE` color so it does not clash with the dark
/// background.
pub fn slider(
    state: &Entity<SliderState>,
    name: &'static str,
    display: String,
    unit: &'static str,
    disabled: bool,
) -> Div {
    let track = Slider::new(state)
        .horizontal()
        .flex_1()
        .bg(rgb(TRACE))
        .text_color(rgb(TRACE))
        .disabled(disabled);
    let value = if unit.is_empty() {
        display
    } else {
        format!("{display} {unit}")
    };
    div()
        .flex()
        .items_center()
        .gap_2()
        .w(px(CONTROL_W))
        .child(
            div()
                .flex()
                .items_center()
                .w(px(SLIDER_LABEL_W))
                .flex_shrink_0()
                .text_color(rgb(TEXT_DIM))
                .child(name),
        )
        .child(track)
        .child(
            div()
                .flex()
                .items_center()
                .justify_end()
                .w(px(SLIDER_VALUE_W))
                .flex_shrink_0()
                .border_1()
                .border_color(rgb(GRID))
                .bg(rgb(BACKGROUND))
                .rounded_md()
                .px_0p5()
                .text_right()
                .text_color(rgb(TEXT))
                .child(value),
        )
}
