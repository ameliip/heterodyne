//! Content of ACARS labels: positions and flight data (OOOI).
//!
//! Two third-party sources:
//! - **acarsdec** (`label.c`): origin and destination airports, ETA and OOOI times (gate out,
//!   wheels off, wheels on, gate in), at fixed offsets for each label. The list here is the
//!   same (10, 11, 12, 15, 17, 1G, 20, 21, 26/RB, 2N, 2Z, 33, 39, 44, 45, 80, 83, 8D, 8E, 8S
//!   and the `Q?` ones), with two deliberate differences: a field that is not a valid airport
//!   (four uppercase letters) or time (HHMM) stays empty, and a text that is too short never
//!   reads past its end (acarsdec reads memory beyond it there).
//! - **Airframes' acars-decoder** (npm `@airframes/acars-decoder`): the positions, which
//!   acarsdec does not decode (label 20 `POS`, 44 `POS`/`ETA`, 80 `/POS`), the OFF, ON and
//!   IN events of label 44 and the ARINC 702 messages (`H1` and any other label: an `IMI`
//!   type, `/IEI` data fields and four hex check digits at the end, which must match; from
//!   those messages only the position with what goes with it is read, see `h1_content`).
//!
//! The same compact form `N12123E012345` means thousandths of a degree in some labels (20, 80:
//! 44.486 N, 10.199 E) and degrees and decimal minutes in others (44: 44°48.6' N, 10°19.9' E):
//! the convention follows the label, as in Airframes. For 44 the minutes are confirmed by the
//! Airframes ground examples (`IN02,N38338W121179,KMHR,...` lands on KMHR only when read in
//! minutes); for 20 and 80 there is neither a proof nor a public specification: it is the most
//! uncertain point of the module. The dotted form of label 80 (`N3539.2W07937.2`) is read
//! instead in degrees and minutes (`DDMM.m`), as Airframes does in the other labels: for 80
//! Airframes divides it by 100 (35.392), with a `FIXME` in its test, and here we do not follow
//! that.
//!
//! Label 44: the first airport is the **origin**, as in Airframes; acarsdec calls it
//! destination, but the Airframes ground examples (`OFF02` just taken off from KFDK with
//! `KFDK,KSNA`, `IN01` standing at KPDK with `KCLT,KPDK`) prove Airframes right.
//!
//! A block with a follow-up (ETB) has its text cut: there the formats that count the fields
//! to the end are not read (Airframes labels 20 and 44), nor are the ARINC 702 ones (the check
//! is at the end of the whole message, which a block with ETB does not have), and in label 80
//! an altitude in the last field is not read, since it may be truncated.
//!
//! Airport and time labels without an exact match with the expected format give no content:
//! it is always `None`, never a half interpretation.

use std::fmt;

use super::message::Message;

/// Flight data and OOOI times. The times are `HHMM` (or `HHMMSS`), in UTC.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Oooi {
    /// Origin airport (ICAO).
    pub origin: Option<String>,
    /// Destination airport (ICAO).
    pub destination: Option<String>,
    pub eta: Option<String>,
    /// Gate out (OUT).
    pub gate_out: Option<String>,
    /// Wheels off (OFF).
    pub wheels_off: Option<String>,
    /// Wheels on (ON).
    pub wheels_on: Option<String>,
    /// Gate in (IN).
    pub gate_in: Option<String>,
}

impl Oooi {
    fn is_empty(&self) -> bool {
        *self == Oooi::default()
    }
}

/// Position report.
#[derive(Debug, Clone, PartialEq)]
pub struct PositionReport {
    /// Decimal degrees, positive to the north and east.
    pub lat: f64,
    pub lon: f64,
    /// Altitude in feet (0 on the ground), if any.
    pub altitude_ft: Option<i32>,
    pub origin: Option<String>,
    pub destination: Option<String>,
    /// Time (`HHMM` or `HHMMSS`) written in the message, if any. In ARINC 702 it is the time at
    /// the last waypoint, not that of the position: they coincide when the report starts at the
    /// point, but it may precede it by minutes (real Airframes example: `POSN30372W097531,RW18R,
    /// 164804,166,...`, with the runway as the last point and the aircraft at 16,600 feet).
    pub time: Option<String>,
    pub eta: Option<String>,
}

impl PositionReport {
    fn at(lat: f64, lon: f64) -> PositionReport {
        PositionReport {
            lat,
            lon,
            altitude_ft: None,
            origin: None,
            destination: None,
            time: None,
            eta: None,
        }
    }
}

/// Content read from a label.
#[derive(Debug, Clone, PartialEq)]
pub enum Content {
    Oooi(Oooi),
    Position(PositionReport),
}

/// `HHMM` or `HHMMSS` as `HH:MM` or `HH:MM:SS`.
fn clock(t: &str) -> String {
    match t.len() {
        4 => format!("{}:{}", &t[..2], &t[2..]),
        6 => format!("{}:{}:{}", &t[..2], &t[2..4], &t[4..]),
        _ => t.to_string(),
    }
}

fn route(origin: &Option<String>, destination: &Option<String>) -> Option<String> {
    match (origin, destination) {
        (None, None) => None,
        (o, d) => Some(format!(
            "{}>{}",
            o.as_deref().unwrap_or("?"),
            d.as_deref().unwrap_or("?")
        )),
    }
}

fn hemisphere(v: f64, plus: char, minus: char) -> String {
    format!("{:.4} {}", v.abs(), if v < 0.0 { minus } else { plus })
}

impl Content {
    /// Text line: `OOOI` or `POS`.
    pub fn summary(&self) -> String {
        match self {
            Content::Oooi(o) => {
                let mut text = String::from("OOOI");
                if let Some(r) = route(&o.origin, &o.destination) {
                    text += &format!("  {r}");
                }
                for (name, value) in [
                    ("OUT", &o.gate_out),
                    ("OFF", &o.wheels_off),
                    ("ON", &o.wheels_on),
                    ("IN", &o.gate_in),
                    ("ETA", &o.eta),
                ] {
                    if let Some(t) = value {
                        text += &format!("  {name} {}", clock(t));
                    }
                }
                text
            }
            Content::Position(p) => {
                let mut text = format!(
                    "POS  {}  {}",
                    hemisphere(p.lat, 'N', 'S'),
                    hemisphere(p.lon, 'E', 'W')
                );
                if let Some(a) = p.altitude_ft {
                    text += &format!("  {a} ft");
                }
                if let Some(r) = route(&p.origin, &p.destination) {
                    text += &format!("  {r}");
                }
                if let Some(t) = &p.time {
                    text += &format!("  {}", clock(t));
                }
                if let Some(t) = &p.eta {
                    text += &format!("  ETA {}", clock(t));
                }
                text
            }
        }
    }
}

impl fmt::Display for Content {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.summary())
    }
}

impl Message {
    /// Content of the label, if it is of a kind that can be read.
    ///
    /// A block with a follow-up (ETB) has its text cut in half: the formats that count the
    /// fields to the end are not read, and the last field of label 80 gives no altitude.
    pub fn content(&self) -> Option<Content> {
        parse(&self.label, &self.text, self.etb)
    }
}

// ---------------------------------------------------------------------------------------------
// Fields at fixed offsets (acarsdec)

/// The text as bytes, with reads that never go past the bounds.
struct Txt<'a>(&'a [u8]);

impl Txt<'_> {
    /// The text has `lit` starting at `off`.
    fn is(&self, off: usize, lit: &str) -> bool {
        self.0.get(off..off + lit.len()) == Some(lit.as_bytes())
    }

    fn field(&self, off: usize) -> Option<&str> {
        let b = self.0.get(off..off + 4)?;
        std::str::from_utf8(b).ok()
    }

    /// Airport: four uppercase letters.
    fn airport(&self, off: usize) -> Option<String> {
        let s = self.field(off)?;
        s.bytes()
            .all(|c| c.is_ascii_uppercase())
            .then(|| s.to_string())
    }

    /// Valid `HHMM` time.
    fn time(&self, off: usize) -> Option<String> {
        time_of(self.field(off)?)
    }
}

/// `HHMM` (or `HHMMSS`) with valid hour and minutes.
fn time_of(s: &str) -> Option<String> {
    if !(s.len() == 4 || s.len() == 6) || !s.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let (h, m) = (s[..2].parse::<u32>().ok()?, s[2..4].parse::<u32>().ok()?);
    let sec = if s.len() == 6 {
        s[4..].parse::<u32>().ok()?
    } else {
        0
    };
    (h < 24 && m < 60 && sec < 60).then(|| s.to_string())
}

fn airport_of(s: &str) -> Option<String> {
    (s.len() == 4 && s.bytes().all(|c| c.is_ascii_uppercase())).then(|| s.to_string())
}

#[derive(Clone, Copy)]
enum Field {
    Sa,
    Da,
    Eta,
    Out,
    Off,
    On,
    In,
}

/// The `Q?` labels of acarsdec: no format check, only the field offsets.
fn q_fields(second: u8) -> Option<&'static [(Field, usize)]> {
    use Field::*;
    Some(match second {
        b'1' => &[(Sa, 0), (Out, 4), (Off, 8), (On, 12), (In, 16), (Da, 24)],
        b'2' => &[(Sa, 0), (Eta, 4)],
        b'A' | b'H' => &[(Sa, 0), (Out, 4)],
        b'B' => &[(Sa, 0), (Off, 4)],
        b'C' => &[(Sa, 0), (On, 4)],
        b'D' => &[(Sa, 0), (In, 4)],
        b'E' => &[(Sa, 0), (Out, 4), (Da, 8)],
        b'F' => &[(Sa, 0), (Off, 4), (Da, 8)],
        b'G' => &[(Sa, 0), (Out, 4), (In, 8)],
        b'K' => &[(Sa, 0), (On, 4), (Da, 8)],
        b'L' => &[(Da, 0), (In, 8), (Sa, 13)],
        b'M' => &[(Da, 0), (Sa, 8)],
        b'N' => &[(Da, 4), (Eta, 8)],
        b'P' => &[(Sa, 0), (Da, 4), (Out, 8)],
        b'Q' => &[(Sa, 0), (Da, 4), (Off, 8)],
        b'R' => &[(Sa, 0), (Da, 4), (On, 8)],
        b'S' => &[(Sa, 0), (Da, 4), (In, 8)],
        b'T' => &[(Sa, 0), (Da, 4), (Out, 8), (In, 12)],
        _ => return None,
    })
}

fn put(o: &mut Oooi, field: Field, t: &Txt, off: usize) {
    use Field::*;
    match field {
        Sa => o.origin = t.airport(off),
        Da => o.destination = t.airport(off),
        Eta => o.eta = t.time(off),
        Out => o.gate_out = t.time(off),
        Off => o.wheels_off = t.time(off),
        On => o.wheels_on = t.time(off),
        In => o.gate_in = t.time(off),
    }
}

/// Label 26 and RB: `VER/077`, line `SCH/...`, line `ETA/...`.
fn label_26(text: &str, o: &mut Oooi) -> bool {
    if !text.starts_with("VER/077") {
        return false;
    }
    let Some(nl) = text.find('\n') else {
        return false;
    };
    let rest = &text[nl + 1..];
    if !rest.starts_with("SCH/") {
        return false;
    }
    let Some(slash) = rest[4..].find('/') else {
        return false;
    };
    let p = 4 + slash;
    let t = Txt(rest.as_bytes());
    o.origin = t.airport(p + 1);
    o.destination = t.airport(p + 6);
    let Some(nl2) = rest[p..].find('\n') else {
        return true;
    };
    let next = &rest[p + nl2 + 1..];
    if !next.starts_with("ETA/") {
        return false;
    }
    o.eta = Txt(next.as_bytes()).time(4);
    true
}

/// Fills `o` for the acarsdec labels that are not `Q?`; true if the format matches.
fn fixed_layout(label: &str, text: &str, o: &mut Oooi) -> bool {
    let t = Txt(text.as_bytes());
    let comma = |off: usize| t.is(off, ",");
    match label {
        "10" => {
            if !t.is(0, "ARR01") {
                return false;
            }
            o.destination = t.airport(12);
            o.eta = t.time(16);
        }
        "11" => {
            if !t.is(13, "/DS ") {
                return false;
            }
            o.destination = t.airport(17);
            if !t.is(21, "/ETA ") {
                return false;
            }
            o.eta = t.time(26);
        }
        // 12, 1G and 83: `AAAA,BBBB`.
        "12" | "1G" | "83" => {
            if !comma(4) {
                return false;
            }
            o.origin = t.airport(0);
            o.destination = t.airport(5);
        }
        "15" => {
            if !t.is(0, "FST01") {
                return false;
            }
            o.origin = t.airport(5);
            o.destination = t.airport(9);
        }
        "17" => {
            if !t.is(0, "ETA ") {
                return false;
            }
            o.eta = t.time(4);
            if !comma(8) {
                return false;
            }
            o.origin = t.airport(9);
            if !comma(13) {
                return false;
            }
            o.destination = t.airport(14);
        }
        "20" => {
            if !t.is(0, "RST") {
                return false;
            }
            o.origin = t.airport(22);
            o.destination = t.airport(26);
        }
        "21" => {
            if !comma(6) {
                return false;
            }
            o.origin = t.airport(7);
            if !comma(11) {
                return false;
            }
            o.destination = t.airport(12);
        }
        "26" | "RB" => return label_26(text, o),
        "2N" => {
            if !t.is(0, "TKO01") || !t.is(11, "/") {
                return false;
            }
            o.origin = t.airport(20);
            o.destination = t.airport(24);
        }
        "2Z" => o.destination = t.airport(0),
        "33" => {
            if !comma(0) || !comma(20) {
                return false;
            }
            o.origin = t.airport(21);
            if !comma(25) {
                return false;
            }
            o.destination = t.airport(26);
        }
        "39" => {
            if !t.is(0, "GTA01") || !t.is(15, "/") {
                return false;
            }
            o.origin = t.airport(24);
            o.destination = t.airport(28);
        }
        "45" => {
            if !t.is(0, "A") {
                return false;
            }
            o.destination = t.airport(1);
        }
        "80" => {
            // acarsdec compares five bytes: `/DEST`.
            if !t.is(6, "/DEST") {
                return false;
            }
            o.destination = t.airport(12);
        }
        "8D" => {
            if !comma(4) || !comma(35) {
                return false;
            }
            o.origin = t.airport(36);
            if !comma(40) {
                return false;
            }
            o.destination = t.airport(41);
        }
        // 8E and 8S: `AAAA,HHMM`.
        "8E" | "8S" => {
            if !comma(4) {
                return false;
            }
            o.destination = t.airport(0);
            o.eta = t.time(5);
        }
        _ => {
            let b = label.as_bytes();
            if b.len() == 2 && b[0] == b'Q' {
                let Some(fields) = q_fields(b[1]) else {
                    return false;
                };
                for &(field, off) in fields {
                    put(o, field, &t, off);
                }
                return true;
            }
            return false;
        }
    }
    true
}

// ---------------------------------------------------------------------------------------------
// Label 44: comma-separated fields (Airframes)

/// Compact coordinates `N12123E012345` (also with a space before the longitude):
/// five latitude digits and six longitude digits, with the sign from the hemisphere.
fn compact(s: &str) -> Option<(char, u32, char, u32)> {
    let b = s.trim().as_bytes();
    let (lat_h, mid) = (*b.first()?, *b.get(6)?);
    let off = usize::from(mid == b' ');
    // The field is all here: no characters after the last digit.
    if b.len() != 13 + off {
        return None;
    }
    let lon_h = *b.get(6 + off)?;
    let digits = |r: std::ops::Range<usize>| -> Option<u32> {
        let d = b.get(r)?;
        d.iter()
            .all(u8::is_ascii_digit)
            .then(|| d.iter().fold(0u32, |a, c| a * 10 + u32::from(c - b'0')))
    };
    let lat = digits(1..6)?;
    let lon = digits(7 + off..13 + off)?;
    if !matches!(lat_h, b'N' | b'S') || !matches!(lon_h, b'E' | b'W') {
        return None;
    }
    Some((char::from(lat_h), lat, char::from(lon_h), lon))
}

fn signed(v: f64, negative: bool) -> f64 {
    if negative { -v } else { v }
}

/// Thousandths of a degree: `N12123E012345` = 44.486 N, 10.199 E.
fn coords_millidegrees(s: &str) -> Option<(f64, f64)> {
    let (ns, lat, ew, lon) = compact(s)?;
    let (lat, lon) = (f64::from(lat) / 1000.0, f64::from(lon) / 1000.0);
    (lat <= 90.0 && lon <= 180.0).then(|| (signed(lat, ns == 'S'), signed(lon, ew == 'W')))
}

/// Degrees and decimal minutes: `N12123E012345` = 44°48.6' N, 10°19.9' E.
fn coords_decimal_minutes(s: &str) -> Option<(f64, f64)> {
    let (ns, lat, ew, lon) = compact(s)?;
    let conv = |raw: u32| -> Option<f64> {
        let (deg, tenths) = (raw / 1000, raw % 1000);
        (tenths < 600).then(|| f64::from(deg) + f64::from(tenths) / 10.0 / 60.0)
    };
    let (lat, lon) = (conv(lat)?, conv(lon)?);
    (lat <= 90.0 && lon <= 180.0).then(|| (signed(lat, ns == 'S'), signed(lon, ew == 'W')))
}

/// Degrees and minutes with the dot: `N3539.2W07937.2` or `N3950.1 W07548.3` (`DDMM.m` and
/// `DDDMM.m`, one or two digits after the dot).
fn coords_dotted_minutes(s: &str) -> Option<(f64, f64)> {
    fn part(s: &str, deg_digits: usize) -> Option<(f64, &str)> {
        let b = s.as_bytes();
        let int = deg_digits + 2;
        if b.len() < int + 2 || b[int] != b'.' || !b[..int].iter().all(u8::is_ascii_digit) {
            return None;
        }
        let frac = b[int + 1..]
            .iter()
            .take_while(|c| c.is_ascii_digit())
            .count();
        if !(1..=2).contains(&frac) {
            return None;
        }
        let end = int + 1 + frac;
        let deg: f64 = s[..deg_digits].parse().ok()?;
        let min: f64 = s[deg_digits..end].parse().ok()?;
        (min < 60.0).then(|| (deg + min / 60.0, &s[end..]))
    }
    let s = s.trim();
    let ns = s.chars().next()?;
    let (lat, rest) = part(s.get(1..)?, 2)?;
    let rest = rest.strip_prefix(' ').unwrap_or(rest);
    let ew = rest.chars().next()?;
    let (lon, tail) = part(rest.get(1..)?, 3)?;
    if !tail.is_empty() || !matches!(ns, 'N' | 'S') || !matches!(ew, 'E' | 'W') {
        return None;
    }
    (lat <= 90.0 && lon <= 180.0).then(|| (signed(lat, ns == 'S'), signed(lon, ew == 'W')))
}

fn flight_level_ft(s: &str) -> Option<i32> {
    match s {
        "GRD" | "***" => Some(0),
        _ => s.parse::<i32>().ok().map(|fl| fl * 100),
    }
}

/// Strips the optional leading `00` and recognizes the type (`POS`, `ETA`, `OFF`, `ON`, `IN`)
/// with version number 01-03.
fn kind44(text: &str) -> Option<(&'static str, &str)> {
    let body = text.strip_prefix("00").unwrap_or(text);
    for kind in ["POS", "ETA", "OFF", "ON", "IN"] {
        if let Some(rest) = body.strip_prefix(kind)
            && matches!(rest.as_bytes().first(), Some(b'0'))
            && matches!(rest.as_bytes().get(1), Some(b'1'..=b'3'))
        {
            return Some((kind, body));
        }
    }
    None
}

fn label_44(text: &str) -> Option<Content> {
    let (kind, _) = kind44(text)?;
    // Spaces and line breaks around the fields do not count (Airframes reads numbers with
    // `Number`).
    let data: Vec<&str> = text.split(',').map(str::trim).collect();
    match kind {
        "POS" => {
            // `^.*,coords,fl,dep,arr,date,time,eta,fuel$`: the last eight fields.
            if data.len() < 9 {
                return None;
            }
            let f = &data[data.len() - 8..];
            let (lat, lon) = coords_decimal_minutes(f[0])?;
            let mut p = PositionReport::at(lat, lon);
            p.altitude_ft = flight_level_ft(f[1]);
            p.origin = airport_of(f[2]);
            p.destination = airport_of(f[3]);
            p.time = time_of(f[5]);
            p.eta = time_of(f[6]);
            Some(Content::Position(p))
        }
        "ETA" => {
            if data.len() < 9 {
                return None;
            }
            let (lat, lon) = coords_decimal_minutes(data[1])?;
            let mut p = PositionReport::at(lat, lon);
            p.altitude_ft = flight_level_ft(data[2]);
            p.origin = airport_of(data[3]);
            p.destination = airport_of(data[4]);
            p.time = time_of(data[6]);
            p.eta = time_of(data[7]);
            Some(Content::Position(p))
        }
        _ => {
            // OFF (8 fields), ON and IN (7): `type,coords,dep,arr,MMDD,time[,eta],fuel`.
            let min = if kind == "OFF" { 8 } else { 7 };
            if data.len() < min {
                return None;
            }
            coords_decimal_minutes(data[1])?;
            let mut o = Oooi {
                origin: airport_of(data[2]),
                destination: airport_of(data[3]),
                ..Oooi::default()
            };
            let time = time_of(data[5]);
            match kind {
                "OFF" => {
                    o.wheels_off = time;
                    o.eta = time_of(data[6]);
                }
                "ON" => o.wheels_on = time,
                _ => o.gate_in = time,
            }
            Some(Content::Oooi(o))
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Label 20 and 80: position in thousandths of a degree (Airframes)

fn label_20(text: &str) -> Option<Content> {
    let content = text.strip_prefix("POS")?;
    let fields: Vec<&str> = content.split(',').collect();
    if fields.len() != 11 && fields.len() != 5 {
        return None;
    }
    let (lat, lon) = coords_millidegrees(fields[0])?;
    Some(Content::Position(PositionReport::at(lat, lon)))
}

/// Label 80, single-line form with nine comma-separated fields: `3C01 POS N39328W077307 ,...`.
fn label_80_csv(text: &str) -> Option<Content> {
    let fields: Vec<&str> = text.split(',').collect();
    if fields.len() != 9 {
        return None;
    }
    let head: Vec<&str> = fields[0].split_whitespace().collect();
    let (lat, lon) = coords_millidegrees(head.get(2)?)?;
    Some(Content::Position(PositionReport::at(lat, lon)))
}

/// Header of label 80: `3N01 POSRPT 5891/04 KIAH/MMGL .XA-AAA` (flight, day and origin,
/// destination and registration), as Airframes reads it.
fn label_80_route(header: &str) -> (Option<String>, Option<String>) {
    let fields: Vec<&str> = header.split('/').collect();
    if fields.len() < 3 || fields[0].split_whitespace().count() != 3 {
        return (None, None);
    }
    let second = |i: usize, k: usize| -> Option<String> {
        let words: Vec<&str> = fields[i].split_whitespace().collect();
        (words.len() == 2).then(|| airport_of(words[k])).flatten()
    };
    (second(1, 1), second(2, 0))
}

/// Label 80: `TAG value` labels separated by `/` and by line breaks; `POS`, `ALT`, `FL` and
/// `ETA` matter, plus origin and destination from the header. With `truncated` (block with
/// ETB) the last field of the text gives no altitude: it may be cut (`ALT +156` for `+15608`).
fn label_80(text: &str, truncated: bool) -> Option<Content> {
    if !text.contains('\n') && text.contains(',') {
        return label_80_csv(text);
    }
    let mut position = None;
    let mut altitude = None;
    let mut eta = None;
    let lines: Vec<&str> = text.split('\n').collect();
    // Rows separated by `\n` (with or without a leading `\r`, removed by `trim`).
    for (i, line) in lines.iter().enumerate() {
        let parts: Vec<&str> = line.split('/').collect();
        for (j, part) in parts.iter().enumerate() {
            let last = i + 1 == lines.len() && j + 1 == parts.len();
            let part = part.trim();
            let Some((tag, value)) = part.split_once(char::is_whitespace) else {
                continue;
            };
            let value = value.trim();
            match tag {
                "POS" if position.is_none() => {
                    position = coords_millidegrees(value).or_else(|| coords_dotted_minutes(value));
                }
                _ if last && truncated => {}
                // A value that cannot be read does not erase the altitude already read.
                "ALT" => altitude = value.replace('+', "").parse::<i32>().ok().or(altitude),
                "FL" => {
                    altitude = value.parse::<i32>().ok().map(|fl| fl * 100).or(altitude);
                }
                // `ETA 0410` or `ETA 14:26.0`.
                "ETA" => {
                    let hhmm = value.split('.').next().unwrap_or("").replace(':', "");
                    eta = time_of(&hhmm).or(eta);
                }
                _ => {}
            }
        }
    }
    let (lat, lon) = position?;
    let mut p = PositionReport::at(lat, lon);
    p.altitude_ft = altitude;
    p.eta = eta;
    // The header is the last piece, after the commas, of the first line.
    let header = lines[0].rsplit(',').next().unwrap_or("").trim();
    (p.origin, p.destination) = label_80_route(header);
    Some(Content::Position(p))
}

// ---------------------------------------------------------------------------------------------
// H1 and other labels with an ARINC 702 message (Airframes: `ARINC_702`)

/// What is read from an ARINC 702 message (`IMI/IEIdata/IEIdata...CCCC`).
#[derive(Default)]
struct H1 {
    position: Option<(f64, f64)>,
    altitude_ft: Option<i32>,
    origin: Option<String>,
    destination: Option<String>,
    time: Option<String>,
    eta: Option<String>,
}

/// CRC-16/IBM-SDLC with the four nibbles in reverse order (ACARS, VDL2, HFDL, Iridium).
fn crc16_ibm_sdlc_rev(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &b in data {
        crc ^= u16::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0x8408
            } else {
                crc >> 1
            };
        }
    }
    crc ^= 0xffff;
    ((crc & 0xf) << 12) | ((crc >> 4 & 0xf) << 8) | ((crc >> 8 & 0xf) << 4) | (crc >> 12 & 0xf)
}

/// CRC-16/GENIBUS (Inmarsat).
fn crc16_genibus(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &b in data {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc ^ 0xffff
}

/// Three-letter message types (IMI) that the Airframes decoder recognizes.
fn known_imi(s: &str) -> bool {
    matches!(
        s,
        "FPN"
            | "FTX"
            | "INI"
            | "INR"
            | "LDI"
            | "PER"
            | "PRF"
            | "POS"
            | "PRG"
            | "PWI"
            | "WXR"
            | "REJ"
            | "REQ"
            | "RES"
            | "SUM"
    )
}

/// Valid `HHMMSS` (hour, minutes and seconds).
fn time6(s: &str) -> Option<String> {
    (s.len() == 6).then(|| time_of(s)).flatten()
}

fn digits_only(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

/// Hundreds of feet as a digit count, in feet.
fn hundreds_ft(s: &str) -> Option<i32> {
    (digits_only(s) && s.len() <= 5)
        .then(|| s.parse::<i32>().ok().map(|v| v * 100))
        .flatten()
}

/// POS report: position, then by number of fields the 21-field format or the Airbus and
/// Boeing one (from 10 up). With fewer fields there is only the position.
fn h1_position_fields(h: &mut H1, data: &[&str]) {
    if let Some(p) = data.first().and_then(|d| coords_decimal_minutes(d)) {
        h.position = Some(p);
    }
    if data.len() == 21 {
        // 21 fields: 2 time at the last point, 3 altitude, 14 origin, 15 destination, 18 ETA.
        h.altitude_ft = hundreds_ft(data[3]).or(h.altitude_ft);
        h.time = time6(data[2]).or(h.time.take());
        h.origin = airport_of(data[14]).or(h.origin.take());
        h.destination = airport_of(data[15]).or(h.destination.take());
        h.eta = time6(data[18]).or(h.eta.take());
    } else if data.len() >= 10 {
        h.altitude_ft = hundreds_ft(data[3]).or(h.altitude_ft);
        h.time = time_of(data[2]).or(h.time.take());
    }
}

/// `/PS`: position with time and altitude, in two formats (9 or 14 fields).
fn h1_ps(h: &mut H1, data: &[&str]) {
    if let Some(p) = data.first().and_then(|d| coords_decimal_minutes(d)) {
        h.position = Some(p);
    }
    let (time, alt) = match data.len() {
        9 => (data[1], data[2]),
        14 => (data[2], data[3]),
        _ => return,
    };
    h.altitude_ft = hundreds_ft(alt).or(h.altitude_ft);
    h.time = time_of(time).or(h.time.take());
}

/// The first piece: `POS...` or a type (or a pair of types, `REQPOS`). `false` if the
/// type is not among the known ones.
fn h1_type(h: &mut H1, first: &str) -> bool {
    let kind = first.split(',').next().unwrap_or("");
    if kind.starts_with("POS") {
        let fields: Vec<&str> = first[3..].split(',').collect();
        h1_position_fields(h, &fields);
        true
    } else if kind.len() == 6 {
        known_imi(&kind[..3]) && known_imi(&kind[3..])
    } else {
        known_imi(kind)
    }
}

/// A whole ARINC 702 message. `None` if the CRC (at the end, four hex digits) does not
/// match either algorithm or if the type is not known.
fn h1_decode(body: &str) -> Option<H1> {
    if !body.is_ascii() || body.len() < 4 {
        return None;
    }
    let (data, sum) = body.split_at(body.len() - 4);
    if !sum.bytes().all(|c| c.is_ascii_hexdigit()) {
        return None;
    }
    let sum = u16::from_str_radix(sum, 16).ok()?;
    let bytes = data.as_bytes();
    if crc16_ibm_sdlc_rev(bytes) != sum && crc16_genibus(bytes) != sum {
        return None;
    }
    let mut parts = data.split('/');
    let mut h = H1::default();
    if !h1_type(&mut h, parts.next()?) {
        return None;
    }
    for part in parts {
        let (iei, rest) = (part.get(..2).unwrap_or(part), part.get(2..).unwrap_or(""));
        let fields: Vec<&str> = rest.split(',').collect();
        match iei {
            "PS" => h1_ps(&mut h, &fields),
            // Date and time (`HHMMSS`) followed, if there are more than two fields, by a POS
            // report.
            "TS" if fields.len() > 2 => {
                let mut report: Vec<&str> = fields[1..].to_vec();
                report[0] = report[0].get(6..).unwrap_or("");
                h1_position_fields(&mut h, &report);
            }
            "AF" if fields.len() == 2 => {
                h.origin = airport_of(fields[0]).or(h.origin.take());
                h.destination = airport_of(fields[1]).or(h.destination.take());
            }
            // Approach: airport, arrival time and (with 9 fields) the position, which here is
            // in thousandths of a degree. The destination already known from `/AF` stays.
            "DT" if fields.len() == 9 => {
                if h.destination.is_none() {
                    h.destination = airport_of(fields[1]);
                }
                h.eta = time6(fields[4]).or(h.eta.take());
                if let Some(p) = coords_millidegrees(fields[6]) {
                    h.position = Some(p);
                }
            }
            "DT" if fields.len() == 4 || fields.len() == 5 => {
                if h.destination.is_none() {
                    h.destination = airport_of(fields[0]);
                }
                h.eta = time6(fields[3]).or(h.eta.take());
            }
            // Day (one or two digits) and `HHMM` arrival time.
            "ET" if (rest.len() == 5 || rest.len() == 6) && digits_only(rest) => {
                h.eta = time_of(&rest[rest.len() - 4..]).or(h.eta.take());
            }
            _ => {}
        }
    }
    Some(h)
}

/// As Airframes does (`ARINC_702`, on any label): the whole message; or after
/// a `/HDQDLUA.` header; or after `#M1B`/`#MD` (with a flight prefix before the
/// `#`); or after the three characters that precede the first `/` (`M74AMC4086FTX/...`).
fn h1_content(text: &str) -> Option<Content> {
    let msg: String = text.chars().filter(|c| !matches!(c, '\n' | '\r')).collect();
    if !msg.is_ascii() {
        return None;
    }
    let found = h1_decode(&msg)
        .or_else(|| {
            if msg.starts_with('/') {
                let (_, rest) = msg.split_once('.')?;
                h1_decode(rest)
            } else {
                None
            }
        })
        .or_else(|| {
            let (prefix, tail) = msg.split_once('#')?;
            if tail.contains('#') {
                return None;
            }
            // `#M1B` (the letter after `M` is a digit) or `#MD`.
            let offset = if tail.as_bytes().get(1).is_some_and(u8::is_ascii_digit) {
                4
            } else {
                3
            };
            h1_decode(msg.get(prefix.len() + offset..)?)
        })
        .or_else(|| {
            let first = msg.split('/').next()?;
            (first.len() > 3).then(|| h1_decode(&msg[first.len() - 3..]))?
        })?;
    let (lat, lon) = found.position?;
    Some(Content::Position(PositionReport {
        lat,
        lon,
        altitude_ft: found.altitude_ft,
        origin: found.origin,
        destination: found.destination,
        time: found.time,
        eta: found.eta,
    }))
}

/// Reads the content of a message from its label and its text.
///
/// `None` if the label is not among the known ones or the text does not have the expected
/// format.
pub fn parse_content(label: &str, text: &str) -> Option<Content> {
    parse(label, text, false)
}

/// Same as [`parse_content`]; `truncated` for the text of a block with ETB.
fn parse(label: &str, text: &str, truncated: bool) -> Option<Content> {
    // Airframes positions and events, before the acarsdec fixed fields. Labels 20 and 44
    // count the fields to the end: they are not read on a truncated text.
    // An ARINC 702 message (CRC at the end) is recognized by that, on any label; a
    // block with ETB does not have the trailing part.
    let arinc = if truncated { None } else { h1_content(text) };
    if arinc.is_some() {
        return arinc;
    }
    let rich = match label {
        "20" if !truncated => label_20(text),
        "44" if !truncated => label_44(text),
        "80" => label_80(text, truncated),
        _ => None,
    };
    if rich.is_some() {
        return rich;
    }
    let mut o = Oooi::default();
    (fixed_layout(label, text, &mut o) && !o.is_empty()).then_some(Content::Oooi(o))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn oooi(label: &str, text: &str) -> Oooi {
        match parse_content(label, text) {
            Some(Content::Oooi(o)) => o,
            other => panic!("{label} {text:?}: {other:?}"),
        }
    }

    fn pos(label: &str, text: &str) -> PositionReport {
        match parse_content(label, text) {
            Some(Content::Position(p)) => p,
            other => panic!("{label} {text:?}: {other:?}"),
        }
    }

    #[test]
    fn h1_airframes_messages_read_position_and_route() {
        let p = pos(
            "H1",
            "POSN43312W123174,EASON,215754,370,EBINY,220601,ELENN,M48,02216,185/TS215754,0921227A40",
        );
        assert!((p.lat - 43.52).abs() < 1e-9 && (p.lon + 123.29).abs() < 1e-9);
        assert_eq!(p.altitude_ft, Some(37000));
        assert_eq!(p.time.as_deref(), Some("215754"));
        // After a `#M1B` prefix.
        let p = pos(
            "H1",
            "#M1BPOSN37533W096476,ROKNE,185212,330,DOSOA,190059,BUM,M50,272100,1571541",
        );
        assert_eq!(p.altitude_ft, Some(33000));
        // Flight prefix before the `#`, and position in `/PS`.
        let p = pos(
            "H1",
            "F37AMCLL93#M1BPOS/ID746026,,/DC03032024,173207/MR1,/ET031846/PSN42579W108090,173207,320,WAIDE,031759,WEDAK,M49,267070,T468/CG264,110,360/FB742/VR324E17",
        );
        assert_eq!(p.altitude_ft, Some(32000));
        assert_eq!(p.time.as_deref(), Some("173207"));
        // Header `/.`
        let p = pos(
            "H1",
            "/.POS/TS100316,210324/PSS35333W058220,,100316,250,S37131W059150,101916,S39387W060377,M23,27282,241,780,MANUAL,0,813E711",
        );
        assert!(p.lat < 0.0 && p.lon < 0.0);
    }

    #[test]
    fn h1_dt_gives_position_in_thousandths_of_a_degree() {
        let p = pos(
            "H1",
            "PRG/DT,KMDW,31R,62,031854,524,N38584W077333,171,732B3C",
        );
        assert!((p.lat - 38.584).abs() < 1e-9 && (p.lon + 77.333).abs() < 1e-9);
        assert_eq!(p.destination.as_deref(), Some("KMDW"));
        assert_eq!(p.eta.as_deref(), Some("031854"));
    }

    #[test]
    fn h1_needs_a_valid_checksum() {
        // A changed character: the CRC no longer matches.
        assert_eq!(
            parse_content(
                "H1",
                "POSN43312W123174,EASON,215754,370,EBINY,220601,ELENN,M48,02216,185/TS215754,0921227A41"
            ),
            None
        );
        assert_eq!(parse_content("H1", "POS Bogus message"), None);
        assert_eq!(parse_content("H1", "#M1BPOS Bogus message"), None);
    }

    #[test]
    fn h1_21_field_layout_reads_route_time_and_eta() {
        // Real Airframes message (21 fields, then `/PR` and `/RI` which are not read).
        let p = pos(
            "H1",
            "POSN41167W082339,AYYLE,123109,191,BRNIN,3,123139,GTLKE,M15,270024,423K,319K,1271,138,KCLE,KMDW,31R,103,131033,240,73/PR1271,222,260,138,,63,80,275023,M32,180,P0,P0/RI:DA:KCLE:AA:KMDW(31R):D:GTLKE6.BAGEL:F:BAGEL:A:PANGG7.BAGEL:F:HILLS:AP:ILS 31R.HILLS:F:EON8E85",
        );
        assert!((p.lat - 41.278_333).abs() < 1e-5 && (p.lon + 82.565).abs() < 1e-9);
        assert_eq!(p.altitude_ft, Some(19100));
        assert_eq!(p.origin.as_deref(), Some("KCLE"));
        assert_eq!(p.destination.as_deref(), Some("KMDW"));
        // The time is that at the last point (AYYLE), not the ETA at the next point (123139).
        assert_eq!(p.time.as_deref(), Some("123109"));
        assert_eq!(p.eta.as_deref(), Some("131033"));
    }

    #[test]
    fn h1_invalid_values_leave_the_field_empty() {
        // Minutes >= 60 (latitude 43°61.2'): no position, so no content.
        let bad = "POSN43612W123174,EASON,215754,370,EBINY,220601,ELENN,M48,02216,18532FA";
        assert_eq!(parse_content("H1", bad), None);
        // Empty altitude: it does not become 0 feet (Airframes reads it as 0).
        let p = pos(
            "H1",
            "POSN43312W123174,EASON,215754,,EBINY,220601,ELENN,M48,02216,1857E78",
        );
        assert_eq!(p.altitude_ft, None);
        assert_eq!(p.time.as_deref(), Some("215754"));
        // Impossible time: it stays empty, the altitude is read.
        let p = pos(
            "H1",
            "POSN43312W123174,EASON,256099,370,EBINY,220601,ELENN,M48,02216,185FB8C",
        );
        assert_eq!((p.time, p.altitude_ft), (None, Some(37000)));
        // In the 21-field layout the airports are four uppercase letters...
        let p = pos(
            "H1",
            "POSN41167W082339,AYYLE,123109,191,BRNIN,3,123139,GTLKE,M15,270024,423K,319K,1271,138,kcle,KMD,31R,103,131033,240,73CA00",
        );
        assert_eq!((p.origin, p.destination), (None, None));
        assert_eq!(p.eta.as_deref(), Some("131033"));
        // ...and the time is `HHMMSS` (with four digits it does not count, as in Airframes).
        let p = pos(
            "H1",
            "POSN41167W082339,AYYLE,1231,191,BRNIN,3,123139,GTLKE,M15,270024,423K,319K,1271,138,KCLE,KMDW,31R,103,131033,240,733BCF",
        );
        assert_eq!(p.time, None);
        assert_eq!(p.origin.as_deref(), Some("KCLE"));
    }

    #[test]
    fn h1_in_a_block_with_etb_is_not_read() {
        let text = "POSN43312W123174,EASON,215754,370,EBINY,220601,ELENN,M48,02216,185/TS215754,0921227A40";
        let m = Message {
            mode: '2',
            reg: "N00000".into(),
            ack: None,
            label: "H1".into(),
            block_id: '3',
            msg_no: "M01A".into(),
            flight: "WN0123".into(),
            text: text.into(),
            etb: true,
            corrected_bits: 0,
        };
        assert_eq!(m.content(), None);
        assert!(Message { etb: false, ..m }.content().is_some());
    }

    #[test]
    fn q1_reads_the_four_oooi_times_and_the_airports() {
        let o = oooi("Q1", "ZZZZ05420554063006410123XXXX");
        assert_eq!(o.origin.as_deref(), Some("ZZZZ"));
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        assert_eq!(o.gate_out.as_deref(), Some("0542"));
        assert_eq!(o.wheels_off.as_deref(), Some("0554"));
        assert_eq!(o.wheels_on.as_deref(), Some("0630"));
        assert_eq!(o.gate_in.as_deref(), Some("0641"));
        assert_eq!(
            Content::Oooi(o).summary(),
            "OOOI  ZZZZ>XXXX  OUT 05:42  OFF 05:54  ON 06:30  IN 06:41"
        );
    }

    #[test]
    fn short_q_labels_read_only_their_fields() {
        let o = oooi("QA", "EGLL1815");
        assert_eq!(o.origin.as_deref(), Some("EGLL"));
        assert_eq!(o.gate_out.as_deref(), Some("1815"));
        assert_eq!(o.destination, None);
        let o = oooi("QT", "LFPGXXXX08201010");
        assert_eq!(o.gate_out.as_deref(), Some("0820"));
        assert_eq!(o.gate_in.as_deref(), Some("1010"));
    }

    #[test]
    fn placeholders_and_short_text_leave_the_field_empty() {
        let o = oooi("Q1", "ZZZZ0542----0630----0123XXXX");
        assert_eq!(o.wheels_off, None);
        assert_eq!(o.gate_in, None);
        assert_eq!(o.gate_out.as_deref(), Some("0542"));
        // Too short for the arrival field: no reading past the end.
        let o = oooi("Q1", "ZZZZ0542055406300641");
        assert_eq!(o.destination, None);
        // Impossible time.
        assert_eq!(oooi("QA", "EGLL1860").gate_out, None);
        assert_eq!(parse_content("QA", "????----"), None);
        assert_eq!(parse_content("Q1", ""), None);
    }

    #[test]
    fn fixed_layouts_of_acarsdec() {
        let o = oooi("10", "ARR011234567XXXX1234");
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        assert_eq!(o.eta.as_deref(), Some("1234"));
        let o = oooi("12", "ZZZZ,XXXX");
        assert_eq!(o.origin.as_deref(), Some("ZZZZ"));
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        let o = oooi("8E", "XXXX,1415");
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        assert_eq!(o.eta.as_deref(), Some("1415"));
        let o = oooi("17", "ETA 1230,ZZZZ,XXXX");
        assert_eq!(o.eta.as_deref(), Some("1230"));
        assert_eq!(o.origin.as_deref(), Some("ZZZZ"));
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        let o = oooi("2Z", "LFPGxxxx");
        assert_eq!(o.destination.as_deref(), Some("LFPG"));
        let o = oooi("45", "AXXXX");
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        let o = oooi("80", "3N01  /DEST/XXXX");
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        // Format that does not match.
        assert_eq!(parse_content("12", "ZZZZ;XXXX"), None);
        assert_eq!(parse_content("10", "ARR02ZZZZ"), None);
        assert_eq!(parse_content("ZZ", "ZZZZ,XXXX"), None);
    }

    #[test]
    fn label_26_reads_schedule_and_eta_lines() {
        // Origin right after the first `/` that follows `SCH/`, arrival five bytes further on.
        let text = "VER/077\r\nSCH/ABC/ZZZZ/XXXX\r\nETA/1415";
        let o = oooi("RB", text);
        assert_eq!(o.origin.as_deref(), Some("ZZZZ"));
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
        assert_eq!(o.eta.as_deref(), Some("1415"));
        // Without the ETA line the SCH is enough.
        let o = oooi("26", "VER/077\r\nSCH/ABC/ZZZZ/XXXX");
        assert_eq!(o.eta, None);
        assert_eq!(parse_content("26", "VER/078\r\nSCH/ABC/ZZZZ/XXXX"), None);
    }

    #[test]
    fn label_44_position_uses_decimal_minutes() {
        let p = pos(
            "44",
            "POS02,N12123E012345,350,ZZZZ,XXXX,1119,1054,1130,0123",
        );
        assert!((p.lat - (12.0 + 12.3 / 60.0)).abs() < 1e-9);
        assert!((p.lon - (12.0 + 34.5 / 60.0)).abs() < 1e-9);
        assert_eq!(p.altitude_ft, Some(35000));
        assert_eq!(p.origin.as_deref(), Some("ZZZZ"));
        assert_eq!(p.destination.as_deref(), Some("XXXX"));
        assert_eq!(p.time.as_deref(), Some("1054"));
        assert_eq!(p.eta.as_deref(), Some("1130"));
        assert_eq!(
            Content::Position(p).summary(),
            "POS  12.2050 N  12.5750 E  35000 ft  ZZZZ>XXXX  10:54  ETA 11:30"
        );
        // South and west, on the ground, with a leading `00`.
        let p = pos(
            "44",
            "00POS01,S33500W070400,GRD,SCEL,KMIA,0102,2210,0430,0001",
        );
        assert!(p.lat < 0.0 && p.lon < 0.0);
        assert_eq!(p.altitude_ft, Some(0));
    }

    #[test]
    fn label_44_events() {
        let o = oooi("44", "OFF01,N12123E012345,ZZZZ,XXXX,1119,1054,1130,0123");
        assert_eq!(o.wheels_off.as_deref(), Some("1054"));
        assert_eq!(o.eta.as_deref(), Some("1130"));
        let o = oooi("44", "ON02,N12123E012345,ZZZZ,XXXX,1119,1131,0100");
        assert_eq!(o.wheels_on.as_deref(), Some("1131"));
        let o = oooi("44", "IN01,N12123E012345,ZZZZ,XXXX,1119,1142,0099");
        assert_eq!(o.gate_in.as_deref(), Some("1142"));
        let p = pos(
            "44",
            "ETA01,N12123E012345,350,ZZZZ,XXXX,1119,1054,1130,0123",
        );
        assert_eq!(p.eta.as_deref(), Some("1130"));
        // Few fields, unknown version, impossible coordinates.
        assert_eq!(parse_content("44", "OFF01,N12123E012345,ZZZZ,XXXX"), None);
        assert_eq!(
            parse_content(
                "44",
                "POS09,N12123E012345,350,ZZZZ,XXXX,1119,1054,1130,0123"
            ),
            None
        );
        assert_eq!(
            parse_content(
                "44",
                "POS02,N44996E010199,350,ZZZZ,XXXX,1119,1054,1130,0123"
            ),
            None
        );
    }

    #[test]
    fn label_80_position_uses_millidegrees() {
        let p = pos("80", "3N01 POSRPT\r\n/POS N12123E012345");
        assert!((p.lat - 12.123).abs() < 1e-9 && (p.lon - 12.345).abs() < 1e-9);
        assert_eq!(p.altitude_ft, None);
        let p = pos("80", "3N01 POSRPT\r\n/POS S12345W067890/ALT +350");
        assert!((p.lat + 12.345).abs() < 1e-9 && (p.lon + 67.89).abs() < 1e-9);
        assert_eq!(p.altitude_ft, Some(350));
        let p = pos("80", "X\r\n/POS N12123E012345\r\n/FL 350");
        assert_eq!(p.altitude_ft, Some(35000));
        assert_eq!(
            Content::Position(p).summary(),
            "POS  12.1230 N  12.3450 E  35000 ft"
        );
        // An unreadable value does not erase the altitude already read.
        let p = pos("80", "X\r\n/POS N12123E012345\r\n/FL 350\r\n/ALT abc");
        assert_eq!(p.altitude_ft, Some(35000));
        // Characters after the coordinates: no position.
        assert_eq!(parse_content("80", "/POS N12123E012345-"), None);
        // Without POS, or with coordinates that do not match.
        assert_eq!(parse_content("80", "3N01 POSRPT\r\n/ALT 350"), None);
        assert_eq!(parse_content("80", "/POS N99999E010199"), None);
        assert_eq!(parse_content("80", "/POS N4448E01019"), None);
    }

    #[test]
    fn label_20_position() {
        let p = pos("20", "POSN12123E012345,1,2,3,4");
        assert!((p.lat - 12.123).abs() < 1e-9);
        assert_eq!(parse_content("20", "POSN12123E012345,1,2"), None);
        // With a space before the longitude.
        let p = pos("20", "POSN12123 E012345,1,2,3,4");
        assert!((p.lon - 12.345).abs() < 1e-9);
        // `RST` remains the acarsdec format.
        let o = oooi("20", "RST0123456789012345678ZZZZXXXX");
        assert_eq!(o.origin.as_deref(), Some("ZZZZ"));
        assert_eq!(o.destination.as_deref(), Some("XXXX"));
    }

    /// Examples from the Airframes tests for label 80 (block 14 revision).
    #[test]
    fn label_80_airframes_examples() {
        let p = pos(
            "80",
            "3N01 POSRPT 5891/04 KIAH/MMGL .XA-AAA\r\n/POS N29395W095133/ALT +15608/MCH 558/FOB 0100/ETA 0410",
        );
        assert!((p.lat - 29.395).abs() < 1e-9 && (p.lon + 95.133).abs() < 1e-9);
        assert_eq!(p.altitude_ft, Some(15608));
        assert_eq!(
            Content::Position(p).summary(),
            "POS  29.3950 N  95.1330 W  15608 ft  KIAH>MMGL  ETA 04:10"
        );
        // Coordinates with the dot: degrees and minutes, not the Airframes division by 100.
        let p = pos(
            "80",
            "3N01 POSRPT 0581/27 KIAD/MSLP .N962AV/04H 11:02\r\n/NWYP CIGAR /HDG 233/MCH 782\r\n/POS N3539.2W07937.2/FL 360/TAS 445/SAT -060\r\n/SWND 110/DWND 306/FOB N009414/ETA 14:26.0 ",
        );
        assert!((p.lat - (35.0 + 39.2 / 60.0)).abs() < 1e-9);
        assert!((p.lon + (79.0 + 37.2 / 60.0)).abs() < 1e-9);
        assert_eq!(p.altitude_ft, Some(36000));
        assert_eq!(p.origin.as_deref(), Some("KIAD"));
        assert_eq!(p.destination.as_deref(), Some("MSLP"));
        assert_eq!(p.eta.as_deref(), Some("1426"));
        // Header after the commas and coordinates with a space.
        let p = pos(
            "80",
            "/FB 0105/AD KCHS/N3950.1,W07548.3,3P01 POSRPT  0267/20 KBOS/KCHS .N3275J\n/UTC 143605/POS N3950.1 W07548.3/ALT 38007\n/SPD 334/FOB 0105/ETA 1622",
        );
        assert!((p.lat - (39.0 + 50.1 / 60.0)).abs() < 1e-9);
        assert!((p.lon + (75.0 + 48.3 / 60.0)).abs() < 1e-9);
        assert_eq!(p.altitude_ft, Some(38007));
        assert_eq!(p.origin.as_deref(), Some("KBOS"));
        assert_eq!(p.destination.as_deref(), Some("KCHS"));
        assert_eq!(p.eta.as_deref(), Some("1622"));
        // Single-line form with nine fields.
        let p = pos(
            "80",
            "3C01 POS N39328W077307  ,,143700,               ,      ,               ,P47,124,0069",
        );
        assert!((p.lat - 39.328).abs() < 1e-9 && (p.lon + 77.307).abs() < 1e-9);
        assert_eq!(parse_content("80", "3C01 POS N39328W077307,,143700"), None);
        // Without a position the header alone is not enough.
        assert_eq!(
            parse_content("80", "3M01 OPNORM 0411/20 KEWR/MMMX .XA-MAT "),
            None
        );
    }

    #[test]
    fn dotted_coordinates_are_checked() {
        assert_eq!(parse_content("80", "/POS N3560.0W07937.2"), None);
        assert_eq!(parse_content("80", "/POS N3539W07937.2"), None);
        assert_eq!(parse_content("80", "/POS N3539.2W07937.2X"), None);
        assert_eq!(parse_content("80", "/POS N3539.2W0793.2"), None);
        assert_eq!(parse_content("80", "/POS N3539.234W07937.2"), None);
        let p = pos("80", "/POS S3539.25E07937.2");
        assert!((p.lat + (35.0 + 39.25 / 60.0)).abs() < 1e-9 && p.lon > 79.0);
    }

    /// Airframes ground examples: the position in minutes lands on the airport and the first
    /// airport of the message is the origin (acarsdec calls it destination).
    #[test]
    fn label_44_ground_examples_fix_the_conventions() {
        // IN at KMHR (38.554 N, 121.298 W) after the KRNO-KMHR flight: plane already on the next
        // flight.
        let o = oooi("44", "IN02,N38338W121179,KMHR,KPDX,0806,2355,005.1");
        assert_eq!(o.origin.as_deref(), Some("KMHR"));
        let p = pos(
            "44",
            "POS02,N38338W121179,GRD,KMHR,KPDX,0807,0003,0112,005.1",
        );
        assert!((p.lat - 38.5633).abs() < 1e-3 && (p.lon + 121.2983).abs() < 1e-3);
        assert_eq!(p.origin.as_deref(), Some("KMHR"));
        // OFF just taken off from KFDK (39.418 N, 77.374 W).
        let o = oooi("44", "OFF02,N39247W077226,KFDK,KSNA,1106,2124,0248,011.1");
        assert_eq!(o.origin.as_deref(), Some("KFDK"));
        // Time with seconds and an empty final field.
        let o = oooi("44", "ON01,N33522W084181,KCLT,KPDK,1106,004023,---.-,");
        assert_eq!(o.wheels_on.as_deref(), Some("004023"));
    }

    #[test]
    fn label_44_tolerates_spaces_and_line_ends() {
        let p = pos(
            "44",
            "POS02, N38338W121179, 350 ,KMHR ,KPDX,0807,0003, 0112,005.1\r\n",
        );
        assert_eq!(p.altitude_ft, Some(35000));
        assert_eq!(p.origin.as_deref(), Some("KMHR"));
        assert_eq!(p.eta.as_deref(), Some("0112"));
        let p = pos(
            "44",
            "00ETA03,N38241W081357,GRD,KBNA,KBWI,1107,0123,0208,008.1",
        );
        assert_eq!(p.altitude_ft, Some(0));
        // With a space before the longitude, as in Airframes.
        assert!(parse_content("44", "IN01,N33528 W084181,KCLT,KPDK,1106,0045,---.-").is_some());
        assert!(pos("20", "POSN12123E012345  ,1,2,3,4").lat > 12.0);
    }

    #[test]
    fn truncated_blocks_skip_what_may_be_cut() {
        let m = Message {
            mode: '2',
            reg: "I-AAAA".into(),
            ack: None,
            label: "80".into(),
            block_id: '3',
            msg_no: "M02A".into(),
            flight: "AZ0123".into(),
            text: "3N01 POSRPT\r\n/POS N12123E012345/FL 350/ALT +156".into(),
            etb: true,
            corrected_bits: 0,
        };
        // The truncated altitude of the last field does not count; the one before does.
        match m.content() {
            Some(Content::Position(p)) => assert_eq!(p.altitude_ft, Some(35000)),
            other => panic!("{other:?}"),
        }
        // The truncated coordinates do not pass anyway.
        let cut = Message {
            text: "3N01 POSRPT\r\n/POS N44486E01019".into(),
            ..m.clone()
        };
        assert_eq!(cut.content(), None);
        // Label 44: with ETB the fields are not counted.
        let l44 = Message {
            label: "44".into(),
            text: "POS02,N12123E012345,350,ZZZZ,XXXX,1119,1054,1130,0123".into(),
            ..m.clone()
        };
        assert_eq!(l44.content(), None);
        assert!(Message { etb: false, ..l44 }.content().is_some());
        // The acarsdec fixed fields are at the start and stay valid.
        let q1 = Message {
            label: "Q1".into(),
            text: "ZZZZ05420554063006410123XXXX".into(),
            ..m
        };
        assert!(q1.content().is_some());
    }

    #[test]
    fn non_ascii_text_never_panics() {
        for label in ["26", "RB", "44", "80", "20", "Q1", "10"] {
            let _ = parse_content(label, "VER/077\nSCH/\u{e9}\u{e9}/\u{e9}\u{e9}\nETA/\u{e9}");
            let _ = parse_content(label, "\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}");
        }
    }

    #[test]
    fn message_content_uses_label_and_text() {
        let m = Message {
            mode: '2',
            reg: "I-AAAA".into(),
            ack: None,
            label: "80".into(),
            block_id: '3',
            msg_no: "M02A".into(),
            flight: "AZ0123".into(),
            text: "3N01 POSRPT\r\n/POS N12123E012345".into(),
            etb: false,
            corrected_bits: 0,
        };
        assert!(matches!(m.content(), Some(Content::Position(_))));
        let m = Message {
            label: "H1".into(),
            ..m
        };
        assert_eq!(m.content(), None);
    }
}
