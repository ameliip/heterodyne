//! APRS information field: position, message, status and weather.
//!
//! The most common types are read: plain and compressed position (with or without time),
//! Mic-E, message, status, weather (inside a position or on its own), objects, items and
//! telemetry in the original format (`T#`). The rest comes out as [`Content::Other`] with the
//! type and the text.

use std::fmt;

use super::mice::{self, MicEStatus};

/// Content of an APRS packet.
#[derive(Debug, Clone, PartialEq)]
pub enum Content {
    Position {
        /// Transmitted time, already formatted, if any.
        timestamp: Option<String>,
        /// The station accepts messages (`=` and `@`).
        messaging: bool,
        position: Position,
    },
    Weather {
        timestamp: Option<String>,
        /// Latitude and longitude, if the weather is inside a position.
        position: Option<(f64, f64)>,
        weather: Weather,
    },
    /// Mic-E: position, track, speed and message. The frame destination is also needed.
    MicE {
        position: Position,
        status: MicEStatus,
    },
    Message {
        to: String,
        text: String,
        id: Option<String>,
    },
    Status(String),
    /// Object (`;`): a position or a weather report that the station transmits on behalf of
    /// something or someone else (an ambulance, a repeater, a storm). It has a nine-character
    /// name and a time; the rest is a position or a weather report as in other packets.
    Object {
        /// Name without trailing spaces.
        name: String,
        /// `false` if the object is "killed" (`_`).
        live: bool,
        /// Transmitted time, already formatted.
        timestamp: String,
        /// [`Content::Position`] or [`Content::Weather`], without the time.
        report: Box<Content>,
    },
    /// Item (`)`): like an object, but with a name from 3 to 9 characters, without time and
    /// without weather (with the symbol `_` it stays a position).
    Item {
        name: String,
        live: bool,
        /// Always [`Content::Position`].
        report: Box<Content>,
    },
    /// Telemetry in the original format: `T#seq,a1,a2,a3,a4,a5,bbbbbbbb`.
    Telemetry(Telemetry),
    /// Unread type: identifier character and rest of the packet.
    Other {
        kind: char,
        text: String,
    },
}

/// Position with symbol and optional data.
#[derive(Debug, Clone, PartialEq)]
pub struct Position {
    /// Decimal degrees, positive to the north and east.
    pub lat: f64,
    pub lon: f64,
    /// Table (`/`, `\` or an overlay letter/digit) and symbol code.
    pub symbol: (char, char),
    pub course_deg: Option<u16>,
    pub speed_kt: Option<f64>,
    pub altitude_ft: Option<i32>,
    pub compressed: bool,
    pub comment: String,
}

/// Telemetry in the original APRS format: sequence number, up to five analog values and eight
/// digital bits, as the station transmits them (without scale or units: those are in the
/// `PARM.`, `UNIT.`, `EQNS.` and `BITS.` messages, which are not read).
#[derive(Debug, Clone, PartialEq)]
pub struct Telemetry {
    /// `None` for the `MIC` sequence of Mic-E reports.
    pub sequence: Option<u32>,
    /// The transmitted values; `None` if the field is empty or missing.
    pub analog: [Option<f64>; 5],
    /// The eight digital bits, if present.
    pub digital: Option<[bool; 8]>,
    /// What follows the eight bits.
    pub comment: String,
}

/// Weather data, in APRS units (miles per hour, degrees Fahrenheit, hundredths of an inch).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Weather {
    pub wind_dir_deg: Option<u16>,
    pub wind_mph: Option<u16>,
    pub gust_mph: Option<u16>,
    pub temp_f: Option<i16>,
    pub rain_1h_hundredths_in: Option<u16>,
    pub rain_24h_hundredths_in: Option<u16>,
    pub rain_midnight_hundredths_in: Option<u16>,
    pub humidity_pct: Option<u8>,
    /// Tenths of hPa.
    pub pressure_dhpa: Option<u32>,
}

const MPH_TO_KMH: f64 = 1.609_344;
const KNOTS_TO_MPH: f64 = 1.150_779_448;
const HUNDREDTH_INCH_MM: f64 = 0.254;

impl fmt::Display for Weather {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut parts = Vec::new();
        match (self.wind_dir_deg, self.wind_mph) {
            (Some(d), Some(s)) => {
                parts.push(format!("wind {d}° {:.0} km/h", f64::from(s) * MPH_TO_KMH))
            }
            (None, Some(s)) => parts.push(format!("wind {:.0} km/h", f64::from(s) * MPH_TO_KMH)),
            _ => {}
        }
        if let Some(g) = self.gust_mph {
            parts.push(format!("gust {:.0} km/h", f64::from(g) * MPH_TO_KMH));
        }
        if let Some(t) = self.temp_f {
            parts.push(format!("{:.1} °C", (f64::from(t) - 32.0) / 1.8));
        }
        if let Some(h) = self.humidity_pct {
            parts.push(format!("RH {h}%"));
        }
        if let Some(p) = self.pressure_dhpa {
            parts.push(format!("{:.1} hPa", f64::from(p) / 10.0));
        }
        for (label, v) in [
            ("rain 1h", self.rain_1h_hundredths_in),
            ("24h", self.rain_24h_hundredths_in),
            ("since midnight", self.rain_midnight_hundredths_in),
        ] {
            if let Some(v) = v {
                parts.push(format!(
                    "{label} {:.1} mm",
                    f64::from(v) * HUNDREDTH_INCH_MM
                ));
            }
        }
        f.write_str(&parts.join("  "))
    }
}

impl Content {
    /// Text row for a packet: `POS`, `MSG`, `STATUS`, `WX`.
    pub fn summary(&self) -> String {
        match self {
            Content::Position {
                timestamp,
                messaging,
                position: p,
            } => {
                let mut text = format!("POS  {}", position_head(p));
                if let Some(t) = timestamp {
                    text += &format!("  ({t})");
                }
                if *messaging {
                    text += "  msg";
                }
                if !p.comment.is_empty() {
                    text += &format!("  {}", p.comment);
                }
                text
            }
            Content::MicE {
                position: p,
                status,
            } => {
                let mut text = format!("MIC-E  {}  [{status}]", position_head(p));
                if !p.comment.is_empty() {
                    text += &format!("  {}", p.comment);
                }
                text
            }
            Content::Weather {
                timestamp,
                position,
                weather,
            } => {
                let mut text = String::from("WX  ");
                if let Some((lat, lon)) = position {
                    text += &format!("{lat:.5}, {lon:.5}  ");
                }
                text += &weather.to_string();
                if let Some(t) = timestamp {
                    text += &format!("  ({t})");
                }
                text
            }
            Content::Message { to, text, id } => match id {
                Some(id) => format!("MSG  to {to}: {text}  #{id}"),
                None => format!("MSG  to {to}: {text}"),
            },
            Content::Status(text) => format!("STATUS  {text}"),
            Content::Object {
                name,
                live,
                timestamp,
                report,
            } => format!(
                "OBJECT  {name}  {}  {}",
                state_name(*live),
                report_text(report, Some(timestamp))
            ),
            Content::Item { name, live, report } => format!(
                "ITEM  {name}  {}  {}",
                state_name(*live),
                report_text(report, None)
            ),
            Content::Telemetry(t) => t.summary(),
            Content::Other { kind, text } => format!("{}  {text}", type_name(*kind)),
        }
    }
}

impl Telemetry {
    /// `TELEMETRY  #491  4.9 0.3 25 0 1  00000000  comment` (`-` for a missing value).
    pub fn summary(&self) -> String {
        let mut text = match self.sequence {
            Some(n) => format!("TELEMETRY  #{n}"),
            None => String::from("TELEMETRY  #MIC"),
        };
        let analog: Vec<String> = self
            .analog
            .iter()
            .map(|v| v.map_or_else(|| "-".into(), |v| v.to_string()))
            .collect();
        text += &format!("  {}", analog.join(" "));
        if let Some(bits) = self.digital {
            let bits: String = bits.iter().map(|&b| if b { '1' } else { '0' }).collect();
            text += &format!("  {bits}");
        }
        if !self.comment.is_empty() {
            text += &format!("  {}", self.comment);
        }
        text
    }
}

fn state_name(live: bool) -> &'static str {
    if live { "alive" } else { "killed" }
}

/// Part of an object or item after the name: the position (or the weather), the time and the
/// comment.
fn report_text(report: &Content, timestamp: Option<&str>) -> String {
    let mut text = match report {
        Content::Position { position: p, .. } => position_head(p),
        other => other.summary(),
    };
    if let Some(t) = timestamp {
        text += &format!("  ({t})");
    }
    if let Content::Position { position: p, .. } = report
        && !p.comment.is_empty()
    {
        text += &format!("  {}", p.comment);
    }
    text
}

/// `lat, lon  symbol  track  speed  altitude`, without the missing parts.
fn position_head(p: &Position) -> String {
    let mut text = format!("{:.5}, {:.5}  {}{}", p.lat, p.lon, p.symbol.0, p.symbol.1);
    if let Some(c) = p.course_deg {
        text += &format!("  {c}°");
    }
    if let Some(s) = p.speed_kt {
        text += &format!("  {s:.0} kt");
    }
    if let Some(a) = p.altitude_ft {
        text += &format!("  {a} ft");
    }
    text
}

/// Uppercase name of the unread types.
fn type_name(kind: char) -> String {
    match kind {
        '`' | '\'' | '\x1c' | '\x1d' => "MIC-E".into(),
        ';' => "OBJECT".into(),
        ')' => "ITEM".into(),
        'T' => "TELEMETRY".into(),
        '}' => "THIRD-PARTY".into(),
        '$' => "NMEA".into(),
        '<' => "CAPABILITIES".into(),
        '?' => "QUERY".into(),
        c => format!("TYPE '{c}'"),
    }
}

/// Parses an APRS packet from the destination (without SSID) and the information field:
/// like [`parse_info`], but also reads Mic-E, which keeps the latitude in the destination.
pub fn parse_aprs(dest: &str, info: &[u8]) -> Content {
    if matches!(info.first(), Some(b'`' | b'\'' | 0x1c | 0x1d))
        && let Some(content) = mice::parse(dest, info)
    {
        return content;
    }
    parse_info(info)
}

/// Parses the information field of an APRS packet, without the destination: Mic-E comes out
/// as [`Content::Other`] (see [`parse_aprs`]).
pub fn parse_info(info: &[u8]) -> Content {
    let Some((&kind, rest)) = info.split_first() else {
        return Content::Other {
            kind: ' ',
            text: String::new(),
        };
    };
    let other = || Content::Other {
        kind: char::from(kind),
        text: lossy(rest),
    };
    match kind {
        b'!' | b'=' => position(rest, None, kind == b'=', true).unwrap_or_else(other),
        b'/' | b'@' => match split_timestamp(rest) {
            Some((ts, body)) => position(body, Some(ts), kind == b'@', true).unwrap_or_else(other),
            None => other(),
        },
        b'_' => match rest.get(..8) {
            Some(stamp) if stamp.iter().all(u8::is_ascii_digit) => Content::Weather {
                timestamp: Some(format!(
                    "{}/{} {}:{}",
                    lossy(&stamp[2..4]),
                    lossy(&stamp[..2]),
                    lossy(&stamp[4..6]),
                    lossy(&stamp[6..8])
                )),
                position: None,
                weather: parse_weather(&rest[8..]),
            },
            _ => other(),
        },
        b':' => message(rest).unwrap_or_else(other),
        b'>' => Content::Status(lossy(rest)),
        b';' => object(rest).unwrap_or_else(other),
        b')' => item(rest).unwrap_or_else(other),
        b'T' => telemetry(rest).unwrap_or_else(other),
        _ => other(),
    }
}

pub(super) fn lossy(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).trim_end().to_string()
}

/// Seven-character time (`DDHHMMz`, `HHMMSSh` or `DDHHMM/`), already formatted.
fn split_timestamp(rest: &[u8]) -> Option<(String, &[u8])> {
    let stamp = rest.get(..7)?;
    if !stamp[..6].iter().all(u8::is_ascii_digit) {
        return None;
    }
    let p = |i: usize| lossy(&stamp[i..i + 2]);
    let text = match stamp[6] {
        b'z' => format!("day {} {}:{} UTC", p(0), p(2), p(4)),
        b'h' => format!("{}:{}:{} UTC", p(0), p(2), p(4)),
        b'/' => format!("day {} {}:{} local", p(0), p(2), p(4)),
        _ => return None,
    };
    Some((text, &rest[7..]))
}

/// Degrees digit: no spaces (as in Dire Wolf).
fn degree_digit(b: u8) -> Option<f64> {
    b.is_ascii_digit().then(|| f64::from(b - b'0'))
}

/// Minutes digit: spaces (position ambiguity) count as zero.
fn digit(b: u8) -> Option<f64> {
    match b {
        b'0'..=b'9' => Some(f64::from(b - b'0')),
        b' ' => Some(0.0),
        _ => None,
    }
}

/// `DDMM.mmN`
fn parse_lat(b: &[u8]) -> Option<f64> {
    if b.len() != 8 || b[4] != b'.' {
        return None;
    }
    let deg = degree_digit(b[0])? * 10.0 + degree_digit(b[1])?;
    // Tens of minutes: 0-5 or a space.
    if !matches!(b[2], b' ' | b'0'..=b'5') {
        return None;
    }
    let min = digit(b[2])? * 10.0 + digit(b[3])? + (digit(b[5])? * 10.0 + digit(b[6])?) / 100.0;
    if deg > 90.0 || min >= 60.0 {
        return None;
    }
    let value = deg + min / 60.0;
    match b[7] {
        b'N' => Some(value),
        b'S' => Some(-value),
        _ => None,
    }
}

/// `DDDMM.mmE`
fn parse_lon(b: &[u8]) -> Option<f64> {
    if b.len() != 9 || b[5] != b'.' {
        return None;
    }
    if !matches!(b[0], b'0' | b'1') {
        return None;
    }
    let deg = degree_digit(b[0])? * 100.0 + degree_digit(b[1])? * 10.0 + degree_digit(b[2])?;
    if !matches!(b[3], b' ' | b'0'..=b'5') {
        return None;
    }
    let min = digit(b[3])? * 10.0 + digit(b[4])? + (digit(b[6])? * 10.0 + digit(b[7])?) / 100.0;
    if deg > 180.0 || min >= 60.0 {
        return None;
    }
    let value = deg + min / 60.0;
    match b[8] {
        b'E' => Some(value),
        b'W' => Some(-value),
        _ => None,
    }
}

/// Number in base 91 (characters from `!` to `{`).
fn base91(b: &[u8]) -> Option<f64> {
    b.iter().try_fold(0.0, |acc, &c| {
        (b'!'..=b'{')
            .contains(&c)
            .then(|| acc * 91.0 + f64::from(c - b'!'))
    })
}

fn number(b: &[u8]) -> Option<i32> {
    let text = std::str::from_utf8(b).ok()?;
    if text.is_empty()
        || !text
            .bytes()
            .enumerate()
            .all(|(i, c)| c.is_ascii_digit() || (i == 0 && c == b'-'))
    {
        return None;
    }
    text.parse().ok()
}

/// Plain or compressed position. With `weather` a `_` symbol turns the comment into a weather
/// report (positions and objects; not items, which do not provide weather).
fn position(
    body: &[u8],
    timestamp: Option<String>,
    messaging: bool,
    weather: bool,
) -> Option<Content> {
    let first = *body.first()?;
    let first_is_compressed = !first.is_ascii_digit();
    let (lat, lon, symbol, course_speed, altitude, comment) = if !first_is_compressed {
        // Plain: latitude, table, longitude, symbol code, comment.
        let lat = parse_lat(body.get(..8)?)?;
        let lon = parse_lon(body.get(9..18)?)?;
        let symbol = (char::from(body[8]), char::from(*body.get(18)?));
        (lat, lon, symbol, None, None, &body[19..])
    } else {
        // Compressed: table, latitude and longitude in base 91, symbol, course/speed, type.
        let b = body.get(..13)?;
        let lat = 90.0 - base91(&b[1..5])? / 380_926.0;
        let lon = -180.0 + base91(&b[5..9])? / 190_463.0;
        // In the compressed format the overlay digits travel as letters `a-j`.
        // Valid tables: `/`, `\\`, `A-Z`; the others become the primary one, as in Dire Wolf.
        let table = match b[0] {
            t @ b'a'..=b'j' => char::from(t - b'a' + b'0'),
            t @ (b'/' | b'\\' | b'A'..=b'Z') => char::from(t),
            _ => '/',
        };
        let symbol = (table, char::from(b[9]));
        let (c, s, t) = (b[10], b[11], b[12]);
        let mut course_speed = None;
        let mut altitude = None;
        // `c` from `!` to `{`: the NMEA bits of the type byte say first of all whether `cs` is an
        // altitude (as in the specification and in Dire Wolf, even with `c` = `{`); otherwise
        // `{` is the radio range (not read) and the rest is track and speed.
        // `s` must be a base-91 digit too: with a space the speed would be negative.
        if c != b' ' && (b'!'..=b'{').contains(&c) && (b'!'..=b'{').contains(&s) {
            let cs = f64::from(s) - 33.0;
            let c = i32::from(c) - 33;
            if (i32::from(t) - 33) & 0x18 == 0x10 {
                altitude = Some(1.002_f64.powf(f64::from(c) * 91.0 + cs).round() as i32);
            } else if c <= 89 {
                course_speed = Some((c as u16 * 4, 1.08_f64.powf(cs) - 1.0));
            }
        }
        (lat, lon, symbol, course_speed, altitude, &body[13..])
    };

    if symbol.1 == '_' && weather {
        // Weather inside the position: wind direction and speed open the comment
        // (`ddd/sss`) or, in the compressed position, are in the `cs` bytes (speed in knots);
        // only when both are missing do the `c` and `s` fields count. It is the Dire Wolf order.
        let mut w = parse_weather(comment);
        let wind_extension = comment.len() >= 7 && comment[3] == b'/';
        if !wind_extension && let Some((course, knots)) = course_speed {
            w.wind_dir_deg = Some(course);
            w.wind_mph = Some((knots * KNOTS_TO_MPH).round() as u16);
        }
        return Some(Content::Weather {
            timestamp,
            position: Some((lat, lon)),
            weather: w,
        });
    }

    // In the plain format track and speed open the comment: `CCC/SSS`.
    let mut comment = comment;
    let mut course_speed = course_speed;
    if course_speed.is_none()
        && !first_is_compressed
        && comment.len() >= 7
        && comment[3] == b'/'
        && comment[..3]
            .iter()
            .chain(&comment[4..7])
            .all(u8::is_ascii_digit)
    {
        let course = number(&comment[..3])?;
        let speed = number(&comment[4..7])?;
        course_speed = Some((course as u16, f64::from(speed)));
        comment = &comment[7..];
    }
    let mut altitude = altitude;
    let mut text = lossy(comment);
    if let Some(at) = text.find("/A=")
        && let Some(digits) = text.get(at + 3..at + 9)
        && let Some(feet) = number(digits.as_bytes())
    {
        altitude = Some(feet);
        text.replace_range(at..at + 9, "");
        text = text.trim().to_string();
    }
    Some(Content::Position {
        timestamp,
        messaging,
        position: Position {
            lat,
            lon,
            symbol,
            course_deg: course_speed.map(|(c, _)| c),
            speed_kt: course_speed.map(|(_, s)| s),
            altitude_ft: altitude,
            compressed: first_is_compressed,
            comment: text,
        },
    })
}

/// `:ADDRESSEE:text{id` — the addressee is nine characters padded with spaces.
fn message(rest: &[u8]) -> Option<Content> {
    if rest.len() < 10 || rest[9] != b':' {
        return None;
    }
    let to = lossy(&rest[..9]);
    let mut text = &rest[10..];
    let mut id = None;
    if let Some(at) = text.iter().rposition(|&c| c == b'{') {
        let tail = &text[at + 1..];
        if (1..=5).contains(&tail.len()) {
            id = Some(lossy(tail));
            text = &text[..at];
        }
    }
    Some(Content::Message {
        to,
        text: lossy(text),
        id,
    })
}

/// Name of an object or item: printable ASCII, not empty.
fn object_name(bytes: &[u8]) -> Option<String> {
    let name = lossy(bytes);
    (!name.is_empty() && bytes.iter().all(|c| (b' '..=b'~').contains(c))).then_some(name)
}

/// `;NAME_9_CHR*DDHHMMz` + position: the character after the name says whether the object is
/// alive (`*`) or killed (`_`).
fn object(rest: &[u8]) -> Option<Content> {
    let name = object_name(rest.get(..9)?)?;
    let live = match *rest.get(9)? {
        b'*' => true,
        b'_' => false,
        _ => return None,
    };
    let (timestamp, body) = split_timestamp(rest.get(10..)?)?;
    Some(Content::Object {
        name,
        live,
        timestamp,
        report: Box::new(position(body, None, false, true)?),
    })
}

/// `)NAME!` + position: name from 3 to 9 characters, then `!` (alive) or `_` (killed).
fn item(rest: &[u8]) -> Option<Content> {
    let end = rest
        .iter()
        .take(10)
        .position(|&c| c == b'!' || c == b'_')
        .filter(|end| *end >= 3)?;
    let name = object_name(&rest[..end])?;
    Some(Content::Item {
        name,
        live: rest[end] == b'!',
        report: Box::new(position(&rest[end + 1..], None, false, false)?),
    })
}

/// Decimal number of an analog field: optional sign, digits, at most one dot.
fn analog_value(field: &str) -> Option<f64> {
    let digits = field.strip_prefix(['+', '-']).unwrap_or(field);
    let dots = digits.bytes().filter(|&c| c == b'.').count();
    let valid = field.len() <= 12
        && dots <= 1
        && digits.bytes().any(|c| c.is_ascii_digit())
        && digits.bytes().all(|c| c.is_ascii_digit() || c == b'.');
    if valid { field.parse().ok() } else { None }
}

/// `T#seq,a1,a2,a3,a4,a5,bbbbbbbb` + comment. The sequence is a number of at most five digits or
/// `MIC` (after `MIC` the comma is optional, as in the specification: `T#MIC199,000,...`); the
/// analog values may be missing from the end or be empty, and the spaces around a value do not
/// count; if there is something after the fifth, it must start with eight bits.
fn telemetry(rest: &[u8]) -> Option<Content> {
    let text = std::str::from_utf8(rest.strip_prefix(b"#")?).ok()?;
    let text = text.trim_end_matches(['\r', '\n']);
    if !text.is_ascii() {
        return None;
    }
    let with_comma;
    let text = match text.strip_prefix("MIC") {
        Some(values)
            if !values.trim_start_matches(' ').is_empty()
                && !values.trim_start_matches(' ').starts_with(',') =>
        {
            with_comma = format!("MIC,{values}");
            with_comma.as_str()
        }
        _ => text,
    };
    // Sequence, five values and the rest (bits and comment).
    let mut fields = text.splitn(7, ',');
    let sequence = match fields.next()?.trim_matches(' ') {
        "MIC" => None,
        s if (1..=5).contains(&s.len()) && s.bytes().all(|c| c.is_ascii_digit()) => {
            Some(s.parse().ok()?)
        }
        _ => return None,
    };
    let mut analog = [None; 5];
    for slot in &mut analog {
        match fields.next().map(|f| f.trim_matches(' ')) {
            Some("") | None => {}
            Some(field) => *slot = Some(analog_value(field)?),
        }
    }
    let mut digital = None;
    let mut comment = String::new();
    if let Some(tail) = fields.next() {
        let bits = tail.get(..8)?;
        let mut parsed = [false; 8];
        for (slot, c) in parsed.iter_mut().zip(bits.bytes()) {
            *slot = match c {
                b'0' => false,
                b'1' => true,
                _ => return None,
            };
        }
        digital = Some(parsed);
        comment = tail[8..].trim_end().to_string();
    }
    Some(Content::Telemetry(Telemetry {
        sequence,
        analog,
        digital,
        comment,
    }))
}

/// Weather fields: optional `ddd/sss` at the head, then a letter and a fixed-width value
/// (`c` direction, `s` wind, `g` gust, `t` temperature, `r` `p` `P` rain, `h` humidity,
/// `b` pressure). `c` and `s` are the wind only at the head, without `ddd/sss`: further on `s`
/// is snow (not read), as in Dire Wolf. It stops at the first unknown character: usually that
/// is the station type.
fn parse_weather(s: &[u8]) -> Weather {
    let mut w = Weather::default();
    let mut i = 0;
    // Wind in the `c` and `s` fields: only before any other field.
    let mut wind_fields = true;
    if s.len() >= 7 && s[3] == b'/' {
        wind_fields = false;
        w.wind_dir_deg = number(&s[..3]).and_then(|v| u16::try_from(v).ok());
        w.wind_mph = number(&s[4..7]).and_then(|v| u16::try_from(v).ok());
        i = 7;
    }
    while let Some(&key) = s.get(i) {
        let is_wind = matches!(key, b'c' | b's');
        if is_wind && !wind_fields && key == b'c' {
            break;
        }
        let snow = is_wind && !wind_fields;
        // After `s` (or after a field that is not `c`) the wind at the head is over.
        wind_fields &= key == b'c';
        let width = match key {
            b'c' | b's' | b'g' | b't' | b'r' | b'p' | b'P' | b'L' | b'l' => 3,
            b'h' => 2,
            b'b' => 5,
            _ => break,
        };
        let Some(field) = s.get(i + 1..i + 1 + width) else {
            break;
        };
        // Dots or spaces: field present but without a value. Anything else that is not a
        // number: from there on comes the station type (for example `tU2k`), which must not
        // erase the fields already read.
        let value = if field.iter().all(|&c| c == b'.' || c == b' ') {
            None
        } else if let Some(v) = number(field) {
            Some(v)
        } else {
            break;
        };
        // Only the temperature can be negative: a minus sign in the other fields leaves them
        // empty (with `as` they would become huge numbers).
        let unsigned = |v: Option<i32>| v.and_then(|v| u16::try_from(v).ok());
        match key {
            _ if snow => {}
            b'c' => w.wind_dir_deg = unsigned(value),
            b's' => w.wind_mph = unsigned(value),
            b'g' => w.gust_mph = unsigned(value),
            b't' => w.temp_f = value.map(|v| v as i16),
            b'r' => w.rain_1h_hundredths_in = unsigned(value),
            b'p' => w.rain_24h_hundredths_in = unsigned(value),
            b'P' => w.rain_midnight_hundredths_in = unsigned(value),
            // `h00` vuol dire 100%.
            b'h' => {
                w.humidity_pct = value
                    .and_then(|v| u8::try_from(v).ok())
                    .map(|v| if v == 0 { 100 } else { v })
            }
            b'b' => w.pressure_dhpa = value.and_then(|v| u32::try_from(v).ok()),
            _ => {}
        }
        i += 1 + width;
    }
    w
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pos(content: &Content) -> &Position {
        match content {
            Content::Position { position, .. } => position,
            other => panic!("not a position: {other:?}"),
        }
    }

    #[test]
    fn plain_position_with_symbol_and_comment() {
        let c = parse_info(b"!4903.50N/07201.75W>Test");
        let p = pos(&c);
        assert!((p.lat - 49.058_333).abs() < 1e-5);
        assert!((p.lon + 72.029_167).abs() < 1e-5);
        assert_eq!(p.symbol, ('/', '>'));
        assert_eq!(p.comment, "Test");
        assert!(!p.compressed);
        assert!(c.summary().starts_with("POS  49.05833, -72.02917  />"));
    }

    #[test]
    fn southern_and_eastern_hemispheres() {
        let c = parse_info(b"=3352.00S/15112.50E-");
        let p = pos(&c);
        assert!((p.lat + 33.866_667).abs() < 1e-5);
        assert!((p.lon - 151.208_333).abs() < 1e-5);
        assert!(matches!(
            c,
            Content::Position {
                messaging: true,
                ..
            }
        ));
    }

    #[test]
    fn position_with_timestamp_course_speed_and_altitude() {
        let c = parse_info(b"/092345z4903.50N/07201.75W>270/045/A=000123Ciao");
        let Content::Position {
            timestamp,
            position: p,
            ..
        } = &c
        else {
            panic!("{c:?}")
        };
        assert_eq!(timestamp.as_deref(), Some("day 09 23:45 UTC"));
        assert_eq!(p.course_deg, Some(270));
        assert_eq!(p.speed_kt, Some(45.0));
        assert_eq!(p.altitude_ft, Some(123));
        assert_eq!(p.comment, "Ciao");
    }

    #[test]
    fn compressed_position_from_the_specification() {
        // Example from the APRS 1.0 specification: 49°30' N, 72°45' W.
        let c = parse_info(b"=/5L!!<*e7>7P[");
        let p = pos(&c);
        assert!(p.compressed);
        assert!((p.lat - 49.5).abs() < 1e-3, "{}", p.lat);
        assert!((p.lon + 72.75).abs() < 1e-3, "{}", p.lon);
        assert_eq!(p.symbol, ('/', '>'));
        // c = '7' (22·4 = 88°), s = 'P' (1.08^47 - 1 ≈ 36.2 kt).
        assert_eq!(p.course_deg, Some(88));
        assert!((p.speed_kt.unwrap() - 36.2).abs() < 0.3, "{:?}", p.speed_kt);
    }

    #[test]
    fn compressed_overlay_letters_are_digits() {
        // Table `d` = overlay 3; the other tables stay as they are.
        let c = parse_info(b"!d5L!!<*e7>7P[");
        assert_eq!(pos(&c).symbol, ('3', '>'));
        let c = parse_info(b"!K5L!!<*e7>7P[");
        assert_eq!(pos(&c).symbol, ('K', '>'));
    }

    #[test]
    fn position_rules_match_the_reference() {
        // Spaces only in the minutes, never in the degrees; tens of minutes 0-5; hundreds of
        // degrees 0 or 1.
        assert_eq!(parse_lon(b"0 0  .  W"), None);
        assert_eq!(parse_lon(b"2 000.00E"), None);
        assert_eq!(parse_lon(b"00660.00E"), None);
        assert_eq!(parse_lat(b" 450.00N"), None);
        assert_eq!(parse_lat(b"4560.00N"), None);
        assert!(parse_lat(b"45 0.  N").is_some());
        // Invalid compressed table: primary.
        let c = parse_info(b"!=5L!!<*e7>7P[");
        assert_eq!(pos(&c).symbol, ('/', '>'));
    }

    #[test]
    fn ambiguous_position_uses_spaces() {
        let c = parse_info(b"!49  .  N/072  .  W-");
        let p = pos(&c);
        assert!((p.lat - 49.0).abs() < 1e-9 && (p.lon + 72.0).abs() < 1e-9);
    }

    #[test]
    fn message_with_and_without_id() {
        let c = parse_info(b":IW1XYZ-5 :Ciao da Heterodyne{42");
        assert_eq!(
            c,
            Content::Message {
                to: "IW1XYZ-5".into(),
                text: "Ciao da Heterodyne".into(),
                id: Some("42".into())
            }
        );
        let c = parse_info(b":BLN1     :Rete in prova");
        assert!(matches!(&c, Content::Message { to, id: None, .. } if to == "BLN1"));
        assert_eq!(c.summary(), "MSG  to BLN1: Rete in prova");
    }

    #[test]
    fn weather_in_a_position_report() {
        // Example from the APRS 1.0 specification.
        let c = parse_info(b"@092345z4903.50N/07201.75W_220/004g005t077r000p000P000h50b09900wRSW");
        let Content::Weather {
            position,
            weather: w,
            ..
        } = &c
        else {
            panic!("{c:?}")
        };
        assert!(position.is_some());
        assert_eq!(w.wind_dir_deg, Some(220));
        assert_eq!(w.wind_mph, Some(4));
        assert_eq!(w.gust_mph, Some(5));
        assert_eq!(w.temp_f, Some(77));
        assert_eq!(w.humidity_pct, Some(50));
        assert_eq!(w.pressure_dhpa, Some(9900));
        let text = c.summary();
        assert!(
            text.contains("25.0 °C") && text.contains("990.0 hPa"),
            "{text}"
        );
    }

    #[test]
    fn station_type_after_the_weather_does_not_erase_fields() {
        // `tU2k` starts with `t` like the temperature, but `U2k` is not a number.
        let c = parse_info(b"_10090556c220s004g005t077r001h50b10132tU2k");
        let Content::Weather { weather: w, .. } = &c else {
            panic!("{c:?}")
        };
        assert_eq!(w.temp_f, Some(77));
        assert_eq!(w.pressure_dhpa, Some(10132));
        // Fields present without a value (dots or spaces) stay empty and parsing goes on.
        let c = parse_info(b"_10090556c...s...g...t...r...p...P...h..b.....");
        let Content::Weather { weather: w, .. } = &c else {
            panic!("{c:?}")
        };
        assert_eq!(w.wind_dir_deg, None);
        assert_eq!(w.humidity_pct, None);
        let c = parse_info(b"_10090556c220s004g...t077r...h50b10132wRSW");
        let Content::Weather { weather: w, .. } = &c else {
            panic!("{c:?}")
        };
        assert_eq!(
            (w.gust_mph, w.temp_f, w.humidity_pct),
            (None, Some(77), Some(50))
        );
        assert_eq!(w.pressure_dhpa, Some(10132));
    }

    #[test]
    fn positionless_weather_and_negative_temperature() {
        let c = parse_info(b"_10090556c220s004g005t-05r001h00b10132");
        let Content::Weather {
            position: None,
            weather: w,
            ..
        } = &c
        else {
            panic!("{c:?}")
        };
        assert_eq!(w.temp_f, Some(-5));
        assert_eq!(w.humidity_pct, Some(100));
        assert_eq!(w.rain_1h_hundredths_in, Some(1));
        assert_eq!(w.pressure_dhpa, Some(10132));
    }

    fn object(content: &Content) -> (&str, bool, &str, &Content) {
        match content {
            Content::Object {
                name,
                live,
                timestamp,
                report,
            } => (name, *live, timestamp, report),
            other => panic!("not an object: {other:?}"),
        }
    }

    #[test]
    fn live_object_with_plain_position() {
        // Example from the Dire Wolf source.
        let c = parse_info(b";ActonEOC *070352z4229.20N/07125.95WoFire, EMS, Police");
        let (name, live, ts, report) = object(&c);
        assert_eq!(name, "ActonEOC");
        assert!(live);
        assert_eq!(ts, "day 07 03:52 UTC");
        let p = pos(report);
        assert!((p.lat - 42.486_667).abs() < 1e-5 && (p.lon + 71.432_5).abs() < 1e-5);
        assert_eq!(p.symbol, ('/', 'o'));
        assert_eq!(p.comment, "Fire, EMS, Police");
        assert_eq!(
            c.summary(),
            "OBJECT  ActonEOC  alive  42.48667, -71.43250  /o  (day 07 03:52 UTC)  Fire, EMS, Police"
        );
    }

    #[test]
    fn object_name_loses_only_its_trailing_spaces() {
        let c = parse_info(b";WA2PNU   *050457z4051.72N/07325.53W]BBS");
        assert_eq!(object(&c).0, "WA2PNU");
        let c = parse_info(b"; A B     *050457z4051.72N/07325.53W]");
        assert_eq!(object(&c).0, " A B");
        // Nine full characters.
        let c = parse_info(b";123456789*050457z4051.72N/07325.53W]");
        assert_eq!(object(&c).0, "123456789");
    }

    #[test]
    fn killed_object_and_hour_minute_second_time() {
        let c = parse_info(b";PROVA-1  _234500h4448.24N/01019.92E>Fine");
        let (name, live, ts, _) = object(&c);
        assert_eq!(name, "PROVA-1");
        assert!(!live);
        assert_eq!(ts, "23:45:00 UTC");
        assert!(c.summary().starts_with("OBJECT  PROVA-1  killed  "));
    }

    #[test]
    fn compressed_object_has_no_data_extension() {
        let c = parse_info(b";CAR1     *092345z/5L!!<*e7>7P[");
        let (_, _, _, report) = object(&c);
        let p = pos(report);
        assert!(p.compressed);
        assert!((p.lat - 49.5).abs() < 1e-3 && (p.lon + 72.75).abs() < 1e-3);
        assert_eq!(p.course_deg, Some(88));
        // After a compressed position `088/036` is text, not track and speed.
        let c = parse_info(b";CAR1     *092345z/5L!!<*e7>   088/036");
        let (_, _, _, report) = object(&c);
        assert_eq!(pos(report).course_deg, None);
        assert_eq!(pos(report).comment, "088/036");
    }

    #[test]
    fn object_with_a_weather_symbol_is_a_weather_report() {
        let c = parse_info(
            b";METEO-01 *092345z4903.50N/07201.75W_220/004g005t077r000p000P000h50b09900wRSW",
        );
        let (name, _, _, report) = object(&c);
        assert_eq!(name, "METEO-01");
        let Content::Weather {
            position: Some(_),
            weather: w,
            ..
        } = report
        else {
            panic!("{report:?}")
        };
        assert_eq!((w.wind_dir_deg, w.temp_f), (Some(220), Some(77)));
        assert!(c.summary().contains("alive  WX  49.05833, -72.02917"));
    }

    #[test]
    fn items_live_killed_and_compressed() {
        let c = parse_info(b")AID #2!4903.50N/07201.75WA");
        let Content::Item { name, live, report } = &c else {
            panic!("{c:?}")
        };
        assert_eq!((name.as_str(), *live), ("AID #2", true));
        assert_eq!(pos(report).symbol, ('/', 'A'));
        assert_eq!(c.summary(), "ITEM  AID #2  alive  49.05833, -72.02917  /A");

        let c = parse_info(b")SOSTA_4448.24N/01019.92E>270/045/A=000123Chiuso");
        let Content::Item { name, live, report } = &c else {
            panic!("{c:?}")
        };
        assert_eq!((name.as_str(), *live), ("SOSTA", false));
        let p = pos(report);
        assert_eq!(
            (p.course_deg, p.speed_kt, p.altitude_ft),
            (Some(270), Some(45.0), Some(123))
        );
        assert_eq!(p.comment, "Chiuso");

        // The weather symbol does not make an item a weather report.
        let c = parse_info(b")WX-ITEM!4903.50N/07201.75W_220/004g005");
        let Content::Item { report, .. } = &c else {
            panic!("{c:?}")
        };
        assert_eq!(pos(report).symbol, ('/', '_'));
        assert_eq!(
            (pos(report).course_deg, pos(report).comment.as_str()),
            (Some(220), "g005")
        );

        // Nine-character name and compressed position.
        let c = parse_info(b")123456789!/5L!!<*e7>7P[");
        let Content::Item { name, report, .. } = &c else {
            panic!("{c:?}")
        };
        assert_eq!(name, "123456789");
        assert!(pos(report).compressed);
    }

    #[test]
    fn malformed_objects_and_items_stay_unread() {
        for info in [
            // Neither alive nor killed.
            &b";PROVA-1  X070352z4229.20N/07125.95Wo"[..],
            // Wrong time (missing the suffix), name too short, unreadable position.
            b";PROVA-1  *070352x4229.20N/07125.95Wo",
            b";PROVA",
            b";PROVA-1  *070352z4229.2xN/07125.95Wo",
            // Name not printable.
            b";PROVA\x01   *070352z4229.20N/07125.95Wo",
            // Item: two-character name, ten-character name, no terminator, short position.
            b")AB!4903.50N/07201.75WA",
            b")0123456789!4903.50N/07201.75WA",
            b")ABCDEF",
            b")ABC!4903.50N",
        ] {
            let c = parse_info(info);
            assert!(
                matches!(c, Content::Other { .. }),
                "{}: {c:?}",
                String::from_utf8_lossy(info)
            );
        }
        // A latitude that starts with a space is not a plain position (the ambiguity removes
        // digits from the right) and is not valid as a compressed one either.
        assert!(matches!(
            parse_info(b"!  49.50N/07201.75W>"),
            Content::Other { .. }
        ));
    }

    fn telemetry(content: &Content) -> &Telemetry {
        match content {
            Content::Telemetry(t) => t,
            other => panic!("not telemetry: {other:?}"),
        }
    }

    #[test]
    fn telemetry_from_the_specification() {
        let c = parse_info(b"T#005,199,000,255,073,123,01101001");
        let t = telemetry(&c);
        assert_eq!(t.sequence, Some(5));
        assert_eq!(
            t.analog,
            [Some(199.0), Some(0.0), Some(255.0), Some(73.0), Some(123.0)]
        );
        assert_eq!(
            t.digital,
            Some([false, true, true, false, true, false, false, true])
        );
        assert!(t.comment.is_empty());
        assert_eq!(c.summary(), "TELEMETRY  #5  199 0 255 73 123  01101001");
    }

    #[test]
    fn telemetry_with_decimals_comment_and_missing_values() {
        let c = parse_info(b"T#491,4.9,-0.3,25.0,,1.0,00000000Cabina\r\n");
        let t = telemetry(&c);
        assert_eq!(t.sequence, Some(491));
        assert_eq!(
            t.analog,
            [Some(4.9), Some(-0.3), Some(25.0), None, Some(1.0)]
        );
        assert_eq!(t.comment, "Cabina");
        assert_eq!(
            c.summary(),
            "TELEMETRY  #491  4.9 -0.3 25 - 1  00000000  Cabina"
        );

        // Values missing from the end, without bits.
        let c = parse_info(b"T#MIC,199,000,255");
        let t = telemetry(&c);
        assert_eq!(t.sequence, None);
        assert_eq!(t.analog, [Some(199.0), Some(0.0), Some(255.0), None, None]);
        assert_eq!(t.digital, None);
        assert_eq!(c.summary(), "TELEMETRY  #MIC  199 0 255 - -");

        // The comment may contain commas.
        let c = parse_info(b"T#1,1,2,3,4,5,10101010,a,b");
        assert_eq!(telemetry(&c).comment, ",a,b");
    }

    #[test]
    fn malformed_telemetry_stays_unread() {
        for info in [
            &b"T"[..],
            b"T005,1,2,3,4,5,00000000",
            b"T#",
            b"T#,1,2",
            b"T#ABC,1,2,3,4,5,00000000",
            b"T#123456,1,2,3,4,5,00000000",
            // Values that are not decimal numbers.
            b"T#005,1e3,2,3,4,5,00000000",
            b"T#005,x,2,3,4,5,00000000",
            b"T#005,1.2.3,2,3,4,5,00000000",
            b"T#005,-,2,3,4,5,00000000",
            // Bits: too few, not binary, trailing comma with nothing after it.
            b"T#005,1,2,3,4,5,0110",
            b"T#005,1,2,3,4,5,0110x001",
            b"T#005,1,2,3,4,5,",
            // Non ASCII.
            "T#005,1,2,3,4,5,0000000\u{e8}".as_bytes(),
        ] {
            let c = parse_info(info);
            assert!(
                matches!(c, Content::Other { .. }),
                "{}: {c:?}",
                String::from_utf8_lossy(info)
            );
        }
    }

    #[test]
    fn no_input_makes_the_new_parsers_panic() {
        // Cuts of a good packet at every length, for each type.
        for full in [
            &b";ActonEOC *070352z4229.20N/07125.95WoFire"[..],
            b";CAR1     *092345z/5L!!<*e7>7P[",
            b")AID #2!4903.50N/07201.75WA",
            b")AID #2!/5L!!<*e7>7P[abc",
            b"T#005,199,000,255,073,123,01101001x",
        ] {
            for end in 0..=full.len() {
                let _ = parse_info(&full[..end]);
            }
        }
    }

    fn weather(content: &Content) -> &Weather {
        match content {
            Content::Weather { weather, .. } => weather,
            Content::Object { report, .. } => weather(report),
            other => panic!("not weather: {other:?}"),
        }
    }

    #[test]
    fn compressed_weather_takes_the_wind_from_the_course_speed_bytes() {
        // Specification examples (weather with compressed position) and the same inside an
        // object: `7P` = 88°, 36.2 knots = 42 mph (Dire Wolf: "wind 41.7 mph, direction 88").
        for info in [
            &b"=/5L!!<*e7_7P[g005t077r000p000P000h50b09900wRSW"[..],
            b"@092345z/5L!!<*e7_7P[g005t077r000p000P000h50b09900wRSW",
            b";LEADER   *092345z/5L!!<*e7_7P[g005t077r000p000P000h50b09900wRSW",
        ] {
            let c = parse_info(info);
            let w = weather(&c);
            assert_eq!(
                (w.wind_dir_deg, w.wind_mph, w.gust_mph, w.temp_f),
                (Some(88), Some(42), Some(5), Some(77)),
                "{}",
                String::from_utf8_lossy(info)
            );
            assert!(c.summary().contains("wind 88° 68 km/h"), "{}", c.summary());
        }
        // Without track and speed in the `cs` bytes, the `c` and `s` fields count.
        let c = parse_info(b"=/5L!!<*e7_ !!c220s004g005");
        let w = weather(&c);
        assert_eq!((w.wind_dir_deg, w.wind_mph), (Some(220), Some(4)));
    }

    #[test]
    fn late_s_field_is_snow_not_wind() {
        // After `ddd/sss` or after the other fields `s` is snow (Dire Wolf: "snow in 24 hours").
        let c = parse_info(b"!4903.50N/07201.75W_220/004g005t077s001h50");
        let w = weather(&c);
        assert_eq!((w.wind_mph, w.humidity_pct), (Some(4), Some(50)));
        let c = parse_info(b"_10090556c008s171s137t079");
        let w = weather(&c);
        assert_eq!(
            (w.wind_dir_deg, w.wind_mph, w.temp_f),
            (Some(8), Some(171), Some(79))
        );
    }

    #[test]
    fn negative_values_leave_unsigned_weather_fields_empty() {
        let c = parse_info(b"_10090556c220s004g005t-05r-28p010h-1b10132");
        let w = weather(&c);
        assert_eq!(w.temp_f, Some(-5));
        assert_eq!(
            (w.rain_1h_hundredths_in, w.rain_24h_hundredths_in),
            (None, Some(10))
        );
        assert_eq!((w.humidity_pct, w.pressure_dhpa), (None, Some(10132)));
    }

    #[test]
    fn compressed_course_speed_bytes_follow_the_reference() {
        // `c` = `{` with the GGA type is still an altitude (specification and Dire Wolf).
        let c = parse_info(b"!/5L!!<*e7>{!1");
        assert!(pos(&c).altitude_ft.is_some(), "{c:?}");
        // `{` without GGA is the radio range: neither track nor altitude.
        let c = parse_info(b"!/5L!!<*e7>{?!");
        assert_eq!((pos(&c).course_deg, pos(&c).altitude_ft), (None, None));
        // A space instead of the speed does not give a negative speed.
        let c = parse_info(b"!/5L!!<*e7>7 [");
        assert_eq!((pos(&c).course_deg, pos(&c).speed_kt), (None, None));
    }

    #[test]
    fn telemetry_mic_without_comma_and_spaces_around_values() {
        // Specification example: after `MIC` the comma is optional.
        let c = parse_info(b"T#MIC199,000,255,073,123,01101001");
        let t = telemetry(&c);
        assert_eq!(t.sequence, None);
        assert_eq!(
            t.analog,
            [Some(199.0), Some(0.0), Some(255.0), Some(73.0), Some(123.0)]
        );
        assert_eq!(
            t.digital,
            Some([false, true, true, false, true, false, false, true])
        );
        // As some LoRa trackers transmit it, with a comment containing commas.
        let c = parse_info(b"T#MIC222,0,0,70,11,00000000a,b");
        let t = telemetry(&c);
        assert_eq!(t.analog[0], Some(222.0));
        assert_eq!(t.comment, "a,b");
        assert_eq!(
            telemetry(&parse_info(b"T#MIC ,901.2")).analog[0],
            Some(901.2)
        );
        // Spaces around the values (Dire Wolf accepts them): they do not shift the fields.
        let c = parse_info(b"T#005, 199,000 ,255,073,123 ,01101001");
        assert_eq!(
            telemetry(&c).analog,
            [Some(199.0), Some(0.0), Some(255.0), Some(73.0), Some(123.0)]
        );
        assert_eq!(
            telemetry(&parse_info(b"T#005, ,1")).analog[..2],
            [None, Some(1.0)]
        );
    }

    #[test]
    fn objects_and_items_from_the_specification() {
        // Killed object with track and speed, and the time in all three forms.
        for (info, ts) in [
            (
                &b";LEADER   _092345z4903.50N/07201.75W>088/036"[..],
                "day 09 23:45 UTC",
            ),
            (
                b";LEADER   _234517h4903.50N/07201.75W>088/036",
                "23:45:17 UTC",
            ),
            (
                b";LEADER   _092345/4903.50N/07201.75W>088/036",
                "day 09 23:45 local",
            ),
        ] {
            let c = parse_info(info);
            let (name, live, t, report) = object(&c);
            assert_eq!((name, live, t), ("LEADER", false, ts));
            assert_eq!(
                (pos(report).course_deg, pos(report).speed_kt),
                (Some(88), Some(36.0))
            );
        }
        // Items from the specification, alive and killed, with `#` and spaces in the name.
        let c = parse_info(b")AID#2!4903.50N/07201.75WA");
        assert!(matches!(&c, Content::Item { name, live: true, .. } if name == "AID#2"));
        let c = parse_info(b")AID #2_4903.50N/07201.75WA");
        assert!(matches!(&c, Content::Item { name, live: false, .. } if name == "AID #2"));
        // Object without a time (one specification example writes it like this): not a valid
        // object.
        let c =
            parse_info(b";BRENDA   *4903.50N/07201.75W_220/004g005t077r000p000P000h50b09900wRSW");
        assert!(matches!(c, Content::Other { .. }), "{c:?}");
    }

    #[test]
    fn status_and_unread_types() {
        assert_eq!(parse_info(b">In ascolto").summary(), "STATUS  In ascolto");
        let c = parse_info(b"`abcdef");
        assert_eq!(c.summary(), "MIC-E  abcdef");
        // Unreadable position: shown as it is, without panicking.
        assert!(matches!(parse_info(b"!49xx"), Content::Other { .. }));
        assert!(matches!(parse_info(b""), Content::Other { .. }));
        assert!(matches!(parse_info(b"/12"), Content::Other { .. }));
    }
}
