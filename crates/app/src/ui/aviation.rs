//! Aviation view: ADS-B aircraft table, the position radar and the ACARS message feed.

use gpui_kit::component::input::Input;
use gpui_kit::*;

use crate::adsb::{AircraftRow, AircraftStatus};
use crate::events::PANEL_CAPACITY;
use crate::ui::theme::{
    ACCENT, BACKGROUND, GREEN, GRID, PANEL, SURFACE, SURFACE_ALT, TEXT, TEXT_DIM,
};
use crate::ui::widgets::button;
use crate::ui::workspace::Workspace;

/// Rows of the ACARS aircraft table.
const ACARS_ROWS: usize = 8;
/// Rows of the ACARS feed (newest first).
const LOG_ROWS: usize = 40;
/// Aircraft-table column widths, shared by the fixed header and the scrolling rows.
const STATUS_W: f32 = 46.0;
const ICAO_W: f32 = 48.0;
const CALLSIGN_W: f32 = 62.0;
const ALT_W: f32 = 64.0;
const SPEED_W: f32 = 76.0;
const TRACK_W: f32 = 38.0;
const VS_W: f32 = 76.0;
const SQUAWK_W: f32 = 44.0;
const DIST_W: f32 = 64.0;
const MSGS_W: f32 = 34.0;
const LAST_SEEN_W: f32 = 74.0;
/// Fixed radar range around the station, in kilometres (four rings of 50 km).
const RADAR_RANGE_KM: f64 = 200.0;
/// Font size of the cardinal and distance labels painted on the radar.
const RADAR_FONT_PX: f32 = 9.0;
/// Very faint green wash behind the LIVE badge.
const LIVE_BADGE_BG: u32 = 0x132a1e;

/// Aviation view state. There is nothing extra yet: the data lives in the workspace reports.
pub(crate) struct AviationView;

impl AviationView {
    pub(crate) fn new() -> Self {
        AviationView
    }

    /// Builds the whole Aviation view. Receives the mutable workspace to read shared state and
    /// forward commands (the ADS-B toggle lives here now).
    pub(crate) fn render(
        workspace: &mut Workspace,
        window: &mut Window,
        cx: &mut Context<Workspace>,
    ) -> Div {
        // The station may have changed without a keystroke (auto-locate, Clear); refill the
        // manual fields here, where the window is available.
        workspace.sync_station_inputs(window, cx);
        div().flex().flex_col().flex_1().child(
            div()
                .flex()
                .flex_1()
                .gap_2()
                .p_2()
                .child(aircraft_panel(workspace, cx).flex_grow(1.5))
                .child(
                    div()
                        .flex_col()
                        .flex_1()
                        .gap_2()
                        .child(radar_panel(workspace, cx).flex_1())
                        .child(acars_panel(workspace).flex_grow(0.35).max_h(px(220.0))),
                ),
        )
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

/// A fixed-height feed row.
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

/// A dimmed full-width line (header/footer of a panel).
fn dim(text: String) -> Div {
    div().px_3().text_xs().text_color(rgb(TEXT_DIM)).child(text)
}

/// ADS-B aircraft table, with the ADS-B toggle moved here from the Radio decoders card.
fn aircraft_panel(ws: &Workspace, cx: &mut Context<Workspace>) -> Div {
    let header = div()
        .flex()
        .items_center()
        .gap_2()
        .px_3()
        .py_1()
        .child(title("Aircraft · ADS-B"))
        .child(div().flex_1())
        .child(button(
            "adsb",
            "ADS-B",
            ws.adsb,
            cx.listener(|view, _: &ClickEvent, window, cx| {
                view.activate_adsb_aviation(window, cx);
            }),
        ));

    let mut body = div().flex_col().flex_1().overflow_hidden();
    if !ws.adsb {
        body = body.child(hint("ADS-B off"));
    } else if let Some(report) = &ws.adsb_report {
        body = body.child(dim(report.header())).child(aircraft_header());
        let mut list = div()
            .id("adsb-aircraft-rows")
            .flex_col()
            .flex_1()
            .w_full()
            .overflow_y_scroll();
        for (index, aircraft) in report.aircraft.iter().enumerate() {
            list = list.child(aircraft_row(aircraft, index));
        }
        if report.aircraft.is_empty() && report.error.is_none() {
            list = list.child(hint("waiting for aircraft"));
        }
        body = body.child(list);
    } else {
        body = body.child(dim("Aircraft · starting".to_string()));
    }
    panel(header, body)
}

/// Monospace font for the table values: numbers keep their column while live data changes.
fn table_font() -> Font {
    Font {
        family: "Consolas".into(),
        fallbacks: Some(FontFallbacks::from_fonts(vec![
            "Courier New".to_string(),
            "monospace".to_string(),
        ])),
        ..Font::default()
    }
}

/// Fixed-width table cell. Textual columns start at the left, numeric ones end at the right.
fn table_cell(text: impl Into<SharedString>, width: f32, color: u32, align_end: bool) -> Div {
    let mut cell = div()
        .w(px(width))
        .flex_shrink_0()
        .flex()
        .items_center()
        .overflow_hidden()
        .whitespace_nowrap()
        .text_xs()
        .text_color(rgb(color))
        .child(text.into());
    cell = if align_end {
        cell.justify_end()
    } else {
        cell.justify_start()
    };
    cell
}

/// Proportional cell for the position column, which takes the remaining width.
fn position_cell(text: impl Into<SharedString>, color: u32) -> Div {
    div()
        .flex_1()
        .min_w(px(96.0))
        .flex()
        .items_center()
        .justify_start()
        .overflow_hidden()
        .whitespace_nowrap()
        .text_xs()
        .text_color(rgb(color))
        .child(text.into())
}

/// Compact LIVE/LOST pill shown in the status column.
fn status_cell(status: AircraftStatus) -> Div {
    let (label, text_color, background) = match status {
        AircraftStatus::Live => ("LIVE", GREEN, LIVE_BADGE_BG),
        AircraftStatus::Lost => ("LOST", TEXT_DIM, GRID),
    };
    div()
        .w(px(STATUS_W))
        .flex_shrink_0()
        .flex()
        .items_center()
        .justify_start()
        .child(
            div()
                .px(px(6.0))
                .py(px(1.0))
                .rounded_sm()
                .bg(rgb(background))
                .text_xs()
                .text_color(rgb(text_color))
                .child(label),
        )
}

/// Fixed table heading, kept outside the scrolling body.
fn aircraft_header() -> Div {
    div()
        .flex()
        .items_center()
        .gap_3()
        .px_2()
        .py_1()
        .flex_shrink_0()
        .font(table_font())
        .bg(rgb(SURFACE))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(table_cell("Status", STATUS_W, TEXT_DIM, false))
        .child(table_cell("ICAO", ICAO_W, TEXT_DIM, false))
        .child(table_cell("Callsign", CALLSIGN_W, TEXT_DIM, false))
        .child(table_cell("Alt (ft)", ALT_W, TEXT_DIM, true))
        .child(table_cell("Speed (kt)", SPEED_W, TEXT_DIM, true))
        .child(table_cell("Track", TRACK_W, TEXT_DIM, true))
        .child(table_cell("V/S (fpm)", VS_W, TEXT_DIM, true))
        .child(table_cell("Squawk", SQUAWK_W, TEXT_DIM, false))
        .child(position_cell("Position (Lat, Lon)", TEXT_DIM))
        .child(table_cell("Dist (km)", DIST_W, TEXT_DIM, true))
        .child(table_cell("Msgs", MSGS_W, TEXT_DIM, true))
        .child(table_cell("Last Seen", LAST_SEEN_W, TEXT_DIM, true))
}

/// One aircraft row: zebra-striped, hover-highlighted, with the lost history dimmed.
fn aircraft_row(aircraft: &AircraftRow, index: usize) -> Div {
    let live = aircraft.status == AircraftStatus::Live;
    let value_color = if live { TEXT } else { TEXT_DIM };
    let background = if index.is_multiple_of(2) {
        PANEL
    } else {
        SURFACE_ALT
    };
    let dash = || "-".to_string();
    let position = aircraft
        .position
        .map_or_else(dash, |(lat, lon)| format!("{lat:.4}, {lon:.4}"));
    let vertical_rate = aircraft.vertical_rate_fpm;
    let vertical_rate_color = if !live {
        value_color
    } else {
        match vertical_rate {
            Some(v) if v > 100 => GREEN,
            Some(v) if v < -100 => ACCENT,
            _ => TEXT,
        }
    };
    div()
        .flex()
        .items_center()
        .gap_3()
        .px_2()
        .h(px(22.0))
        .flex_shrink_0()
        .font(table_font())
        .bg(rgb(background))
        .hover(|style| style.bg(rgb(GRID)))
        .border_b_1()
        .border_color(rgb(GRID))
        .child(status_cell(aircraft.status))
        .child(table_cell(
            format!("{:06X}", aircraft.icao),
            ICAO_W,
            value_color,
            false,
        ))
        .child(table_cell(
            aircraft.callsign.clone().unwrap_or_else(dash),
            CALLSIGN_W,
            value_color,
            false,
        ))
        .child(table_cell(
            aircraft.altitude_ft.map_or_else(dash, |v| v.to_string()),
            ALT_W,
            value_color,
            true,
        ))
        .child(table_cell(
            aircraft.speed_kt.map_or_else(dash, |v| format!("{v:.0}")),
            SPEED_W,
            value_color,
            true,
        ))
        .child(table_cell(
            aircraft.track_deg.map_or_else(dash, |v| format!("{v:.0}°")),
            TRACK_W,
            value_color,
            true,
        ))
        .child(table_cell(
            vertical_rate.map_or_else(dash, |v| format!("{v:+}")),
            VS_W,
            vertical_rate_color,
            true,
        ))
        .child(table_cell(
            aircraft.squawk.map_or_else(dash, |v| format!("{v:04o}")),
            SQUAWK_W,
            value_color,
            false,
        ))
        .child(position_cell(position, value_color))
        .child(table_cell(
            aircraft
                .distance_km
                .map_or_else(dash, |km| format!("{km:.1}")),
            DIST_W,
            value_color,
            true,
        ))
        .child(table_cell(
            aircraft.messages.to_string(),
            MSGS_W,
            value_color,
            true,
        ))
        .child(table_cell(
            aircraft.age_label(),
            LAST_SEEN_W,
            value_color,
            true,
        ))
}

/// A positioned aircraft on the radar.
#[derive(Clone)]
struct RadarPoint {
    x: f32,
    y: f32,
    label: String,
    live: bool,
}

/// Where the radar is centered, and whether the position was estimated by the decoder.
struct RadarCenter {
    lat: f64,
    lon: f64,
    auto: bool,
}

/// Station position in use: the manual/config one, else the estimate from global fixes.
fn radar_center(ws: &Workspace) -> Option<RadarCenter> {
    if let Some((lat, lon)) = ws.station_position {
        return Some(RadarCenter {
            lat,
            lon,
            auto: false,
        });
    }
    ws.adsb_report
        .as_ref()
        .and_then(|report| report.effective_station)
        .map(|(lat, lon)| RadarCenter {
            lat,
            lon,
            auto: true,
        })
}

/// Radar panel: 2D canvas with the aircraft that carry a position, plus their callsign labels.
/// With a station the plot is metric around it; without one it fits the aircraft bounding box.
fn radar_panel(ws: &Workspace, cx: &mut Context<Workspace>) -> Div {
    let center = radar_center(ws);
    let points = radar_points(ws, center.as_ref());
    let total = ws
        .adsb_report
        .as_ref()
        .map_or(0, |report| report.aircraft.len());
    let station_text = match &center {
        Some(c) if c.auto => {
            format!("Auto-estimated {:.3}, {:.3} (from ADS-B)", c.lat, c.lon)
        }
        Some(c) => format!("Station {:.3}, {:.3} (Manual)", c.lat, c.lon),
        None => "No station position".to_string(),
    };
    let fix = if !ws.adsb {
        "ADS-B off".to_string()
    } else if ws.adsb_report.is_none() {
        format!("{station_text} · starting")
    } else if center.is_some() {
        format!(
            "{station_text} · {}/{} positioned · {RADAR_RANGE_KM:.0} km range (rings 50/100/150/200 km)",
            points.len(),
            total
        )
    } else if total == 0 {
        format!("{station_text} · waiting for aircraft")
    } else {
        format!(
            "{station_text} · {}/{} positioned · radar auto-fit",
            points.len(),
            total
        )
    };
    let empty = points.is_empty();
    let empty_hint = if total == 0 {
        "waiting for aircraft"
    } else if center.is_some() {
        "No aircraft within range"
    } else {
        "Waiting for CPR position fix..."
    };
    let paint_points = points.clone();
    let station_scale = center.is_some();
    let labels: Vec<Div> = points
        .iter()
        .map(|point| {
            div()
                .absolute()
                .left(relative(point.x))
                .top(relative(point.y))
                .pl_1()
                .text_xs()
                .text_color(rgb(if point.live { TEXT } else { TEXT_DIM }))
                .child(point.label.clone())
        })
        .collect();

    let lat_input = ws.station_lat_input.clone();
    let lon_input = ws.station_lon_input.clone();
    let controls = div()
        .flex()
        .items_center()
        .gap_1()
        .px_3()
        .pb_1()
        .child(button(
            "station-locate",
            "Auto-locate",
            ws.locating,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.auto_locate_station(cx);
            }),
        ))
        .child(div().text_xs().text_color(rgb(TEXT_DIM)).child("Lat"))
        .child(
            Input::new(&lat_input)
                .id("station-lat")
                .w(px(76.0))
                .flex_shrink_0()
                .bg(rgb(BACKGROUND))
                .border_color(rgb(GRID)),
        )
        .child(div().text_xs().text_color(rgb(TEXT_DIM)).child("Lon"))
        .child(
            Input::new(&lon_input)
                .id("station-lon")
                .w(px(76.0))
                .flex_shrink_0()
                .bg(rgb(BACKGROUND))
                .border_color(rgb(GRID)),
        )
        .child(button(
            "station-apply",
            "Apply",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                let lat = view.station_lat_input.read(cx).value().to_string();
                let lon = view.station_lon_input.read(cx).value().to_string();
                match (lat.trim().parse::<f64>(), lon.trim().parse::<f64>()) {
                    (Ok(lat), Ok(lon))
                        if (-90.0..=90.0).contains(&lat) && (-180.0..=180.0).contains(&lon) =>
                    {
                        view.set_station_position(Some((lat, lon)), cx);
                    }
                    _ => {
                        view.station_status = Some("Invalid Lat/Lon".to_string());
                        cx.notify();
                    }
                }
            }),
        ))
        .child(button(
            "station-clear",
            "Clear",
            false,
            cx.listener(|view, _: &ClickEvent, _, cx| {
                view.set_station_position(None, cx);
            }),
        ));

    let mut header = div()
        .flex_col()
        .child(title("Radar · position"))
        .child(controls)
        .child(
            div()
                .px_3()
                .pb_1()
                .text_xs()
                .text_color(rgb(TEXT_DIM))
                .child(fix),
        );
    if let Some(status) = &ws.station_status {
        let color = if ws.locating { TEXT_DIM } else { ACCENT };
        header = header.child(
            div()
                .px_3()
                .pb_1()
                .text_xs()
                .text_color(rgb(color))
                .child(status.clone()),
        );
    }

    let mut radar = div()
        .relative()
        .flex_1()
        .min_h(px(440.0))
        .overflow_hidden()
        .child(
            canvas(
                |_, _, _| (),
                move |bounds, _, window, cx| {
                    paint_radar(bounds, &paint_points, station_scale, window, cx);
                },
            )
            .absolute()
            .size_full(),
        )
        .children(labels);
    if empty {
        radar = radar.child(
            div()
                .absolute()
                .size_full()
                .flex()
                .items_center()
                .justify_center()
                .text_color(rgb(TEXT_DIM))
                .child(empty_hint),
        );
    }
    panel(header, radar)
}

/// Normalised (0..1) radar coordinates of the positioned aircraft, with a label each. With a
/// station the plot is metric: ±`RADAR_RANGE_KM` around it, north up. Without one the bounding
/// box is stretched to the inner 80% of the plot.
fn radar_points(ws: &Workspace, center: Option<&RadarCenter>) -> Vec<RadarPoint> {
    let Some(report) = &ws.adsb_report else {
        return Vec::new();
    };
    let positioned: Vec<(f64, f64, String, bool)> = report
        .aircraft
        .iter()
        .filter_map(|aircraft| {
            aircraft.position.map(|(lat, lon)| {
                let label = aircraft
                    .callsign
                    .clone()
                    .unwrap_or_else(|| format!("{:06X}", aircraft.icao));
                (lat, lon, label, aircraft.status == AircraftStatus::Live)
            })
        })
        .collect();
    if positioned.is_empty() {
        return Vec::new();
    }
    let Some(center) = center else {
        return radar_points_fitted(&positioned);
    };
    let cos_lat = center.lat.to_radians().cos();
    positioned
        .iter()
        .filter_map(|(lat, lon, label, live)| {
            let dx_km = (lon - center.lon) * 111.32 * cos_lat;
            let dy_km = (lat - center.lat) * 110.574;
            let x = 0.5 + dx_km / (2.0 * RADAR_RANGE_KM);
            let y = 0.5 - dy_km / (2.0 * RADAR_RANGE_KM);
            ((0.0..=1.0).contains(&x) && (0.0..=1.0).contains(&y)).then(|| RadarPoint {
                x: x as f32,
                y: y as f32,
                label: label.clone(),
                live: *live,
            })
        })
        .collect()
}

/// Fallback without a station: the aircraft bounding box is stretched to the inner 80%.
fn radar_points_fitted(positioned: &[(f64, f64, String, bool)]) -> Vec<RadarPoint> {
    let min_lat = positioned.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let max_lat = positioned
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_lon = positioned.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let max_lon = positioned
        .iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let lat_span = (max_lat - min_lat).max(0.05);
    let lon_span = (max_lon - min_lon).max(0.05);
    positioned
        .iter()
        .map(|(lat, lon, label, live)| {
            let x = 0.1 + 0.8 * ((lon - min_lon) / lon_span);
            let y = 0.1 + 0.8 * ((max_lat - lat) / lat_span);
            RadarPoint {
                x: x as f32,
                y: y as f32,
                label: label.clone(),
                live: *live,
            }
        })
        .collect()
}

/// ACARS feed: the aircraft table from the report (reusing its header and row line), followed
/// by the recent ACARS messages.
fn acars_panel(ws: &Workspace) -> Div {
    let mut body = div().flex_col().flex_1();
    if !ws.vfos.iter().any(|vfo| vfo.acars) {
        body = body.child(hint("ACARS off"));
    } else {
        let header = ws
            .acars_report
            .as_ref()
            .map_or("Aircraft   starting".to_string(), |report| report.header());
        body = body.child(dim(header));
        let mut any = false;
        if let Some(report) = &ws.acars_report {
            for aircraft in report.aircraft.iter().take(ACARS_ROWS) {
                body = body.child(row(aircraft.line()));
                any = true;
            }
        }
        if !any {
            body = body.child(hint("waiting for messages"));
        }
        let events: Vec<Div> = ws
            .events
            .latest(PANEL_CAPACITY)
            .filter(|event| event.protocol == "ACARS")
            .take(LOG_ROWS)
            .map(|event| row(event.line()))
            .collect();
        if !events.is_empty() {
            body = body.child(dim("Messages".to_string()));
            body = body.children(events);
        }
    }
    panel(title("ACARS feed"), body.overflow_hidden())
}

/// Draws the radar: rings, crosshair, aircraft dots, center marker and the labels.
fn paint_radar(
    bounds: Bounds<Pixels>,
    points: &[RadarPoint],
    station_scale: bool,
    window: &mut Window,
    cx: &mut App,
) {
    window.paint_quad(fill(bounds, rgb(BACKGROUND)));
    let left = f32::from(bounds.origin.x);
    let top = f32::from(bounds.origin.y);
    let width = f32::from(bounds.size.width);
    let height = f32::from(bounds.size.height);
    let cx_px = left + width / 2.0;
    let cy_px = top + height / 2.0;
    let r = width.min(height) / 2.0 - 14.0;
    if r < 8.0 {
        return;
    }

    for ring in 1..=4 {
        stroke_circle(
            window,
            point(px(cx_px), px(cy_px)),
            r * ring as f32 / 4.0,
            GRID,
        );
    }
    let mut cross = PathBuilder::stroke(px(1.0));
    cross.move_to(point(px(cx_px - r), px(cy_px)));
    cross.line_to(point(px(cx_px + r), px(cy_px)));
    cross.move_to(point(px(cx_px), px(cy_px - r)));
    cross.line_to(point(px(cx_px), px(cy_px + r)));
    if let Ok(path) = cross.build() {
        window.paint_path(path, rgb(GRID));
    }
    for radar_point in points {
        let x = cx_px + (radar_point.x - 0.5) * r * 2.0;
        let y = cy_px + (radar_point.y - 0.5) * r * 2.0;
        let (radius, color) = if radar_point.live {
            (3.0, GREEN)
        } else {
            (2.0, TEXT_DIM)
        };
        fill_circle(window, point(px(x), px(y)), radius, color);
    }
    stroke_circle(window, point(px(cx_px), px(cy_px)), 4.0, ACCENT);

    // Cardinal points just outside the outer ring.
    paint_radar_text(window, cx, "N", cx_px, cy_px - r - 8.0, true, TEXT_DIM);
    paint_radar_text(window, cx, "E", cx_px + r + 8.0, cy_px, true, TEXT_DIM);
    paint_radar_text(window, cx, "S", cx_px, cy_px + r + 8.0, true, TEXT_DIM);
    paint_radar_text(window, cx, "W", cx_px - r - 8.0, cy_px, true, TEXT_DIM);

    // Distance of each ring along the upper half of the vertical axis.
    if station_scale {
        for (index, label) in ["50", "100", "150", "200 km"].iter().enumerate() {
            let ring = r * (index + 1) as f32 / 4.0;
            paint_radar_text(
                window,
                cx,
                label,
                cx_px + 5.0,
                cy_px - ring - 5.0,
                false,
                TEXT_DIM,
            );
        }
    }
}

/// Paints a small radar label, centred on `x` or starting at `x`, vertically centred on `y`.
fn paint_radar_text(
    window: &mut Window,
    cx: &mut App,
    text: &str,
    x: f32,
    y: f32,
    centred: bool,
    color: u32,
) {
    let font_size = px(RADAR_FONT_PX);
    let line = window.text_system().shape_line(
        SharedString::from(text.to_string()),
        font_size,
        &[TextRun {
            len: text.len(),
            font: table_font(),
            color: rgb(color).into(),
            ..TextRun::default()
        }],
        None,
    );
    let width = f32::from(line.width);
    let left = if centred { x - width / 2.0 } else { x };
    let _ = line.paint(
        point(px(left), px(y - RADAR_FONT_PX / 2.0)),
        font_size,
        TextAlign::Left,
        None,
        window,
        cx,
    );
}

fn stroke_circle(window: &mut Window, center: Point<Pixels>, radius: f32, color: u32) {
    circle(window, center, radius, color, false);
}

fn fill_circle(window: &mut Window, center: Point<Pixels>, radius: f32, color: u32) {
    circle(window, center, radius, color, true);
}

/// A circle built from two semicircular arcs (the path builder has no full-circle primitive).
fn circle(window: &mut Window, center: Point<Pixels>, radius: f32, color: u32, fill: bool) {
    let mut builder = if fill {
        PathBuilder::fill()
    } else {
        PathBuilder::stroke(px(1.0))
    };
    builder.move_to(point(center.x + px(radius), center.y));
    builder.arc_to(
        point(px(radius), px(radius)),
        px(0.0),
        false,
        true,
        point(center.x - px(radius), center.y),
    );
    builder.arc_to(
        point(px(radius), px(radius)),
        px(0.0),
        false,
        true,
        point(center.x + px(radius), center.y),
    );
    builder.close();
    if let Ok(path) = builder.build() {
        window.paint_path(path, rgb(color));
    }
}
