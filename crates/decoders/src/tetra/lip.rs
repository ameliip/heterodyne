//! SDS positions: the Location Information Protocol (LIP, protocol 0x0A, ETSI TS 100 392-18-1)
//! and the location system (protocols 0x03 and 0x83, EN 300 392-2 29.5.5: NMEA 0183 or RTCM
//! SC-104 data behind a coding scheme octet).
//!
//! LIP: short location report (6.2.1) and the long PDUs (6.2.2-6.2.20): long location report
//! with every location shape, velocity type, acknowledgement request, reason for sending and
//! the type 5 elements; location report acknowledgement, immediate location report request,
//! basic location parameters request/response and location reporting enable/disable
//! request/response with their fields; the other long PDUs by name. Field widths and tables
//! from TS 100 392-18-1 V1.7.2 (6.2, 6.3, 6.4), checked against osmo-tetra-sq5bpf
//! (`decode_lip`, `decode_locsystem`): sq5bpf misses the shape 8 (ellipse with altitude and
//! altitude uncertainty), reads the minimum reporting interval one step low (value 0 is 10 s)
//! and has no request/response bit in the immediate location report request.

use std::fmt;

use super::reader::Reader;

/// Altitude of a long location report (6.3.31): type (WGS84 or user reference) and the
/// 11-bit value converted to metres.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Altitude {
    /// The raw 12-bit field: type bit and 11-bit value.
    pub raw: u16,
}

impl Altitude {
    /// True for a user-defined altitude reference, false for the WGS84 ellipsoid.
    pub fn user_reference(self) -> bool {
        self.raw & 0x800 != 0
    }

    /// Metres (table 6.65): -200 m at 1, 1 m steps to 1 000 m (1 201), 2 m steps to
    /// 2 450 m (1 926), 75 m steps to 11 525 m (2 047, "or more"); `None` for 0 (reserved).
    pub fn metres(self) -> Option<i32> {
        let v = i32::from(self.raw & 0x7ff);
        match v {
            0 => None,
            1..=1201 => Some(v - 201),
            1202..=1926 => Some(1000 + (v - 1201) * 2),
            _ => Some(2450 + (v - 1926) * 75),
        }
    }
}

impl fmt::Display for Altitude {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.metres() {
            None => write!(f, "altitude reserved")?,
            Some(m) if self.raw & 0x7ff == 0x7ff => write!(f, "altitude {m}+ m")?,
            Some(m) => write!(f, "altitude {m} m")?,
        }
        if self.user_reference() {
            write!(f, " (user reference)")?;
        }
        Ok(())
    }
}

/// Time of position (6.3.79): day of the month, hour, minute, second (UTC).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeOfPosition {
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
}

/// A LIP type 5 element (6.4): 5-bit identifier and its data.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LipElement {
    pub identifier: u8,
    pub data: Vec<u8>,
}

/// Names of the type 5 element identifiers (table 6.142).
const LIP_ELEMENT_NAMES: [&str; 32] = [
    "direction of travel and accuracy",
    "extended user defined data",
    "horizontal position and accuracy",
    "horizontal velocity and accuracy",
    "location information destination",
    "location altitude and accuracy",
    "location message reference",
    "maximum information age",
    "maximum response time",
    "default enable/disable lifetime",
    "reserved 10",
    "request priority",
    "result code",
    "SDS type-1 value",
    "start time",
    "status value",
    "stop time",
    "terminal or location identification",
    "reserved 18",
    "trigger definition",
    "trigger removal",
    "vertical velocity and accuracy",
    "temporary control parameter definition",
    "backlog information available",
    "backlog continuation state",
    "reserved 25",
    "reserved 26",
    "reserved 27",
    "reserved 28",
    "reserved 29",
    "reserved 30",
    "extended type 5 element",
];

impl LipElement {
    pub fn name(&self) -> &'static str {
        LIP_ELEMENT_NAMES[usize::from(self.identifier & 31)]
    }

    fn value(&self) -> u32 {
        self.data
            .iter()
            .take(32)
            .fold(0u32, |a, &b| a << 1 | u32::from(b & 1))
    }

    pub fn summary(&self) -> String {
        let n = self.data.len();
        match (self.identifier, n) {
            (6, 8) => format!("message reference {}", self.value()),
            (12, 8) => format!(
                "result {} ({})",
                self.value(),
                result_code(self.value() as u8)
            ),
            (13, 16) => format!("SDS type-1 0x{:04X}", self.value()),
            (15, 16) => format!("status 0x{:04X}", self.value()),
            _ => format!("{} ({n} bits)", self.name()),
        }
    }
}

/// The type 5 elements up to the end of the data (6.4): identifier (5 bits), length (6 bits:
/// 1-63 bits; 0 = a 7-bit extension follows with the length in octets, 1 = 8 octets). The
/// list stops at the first element that does not fit (fill bits at the end); the shortest
/// element is 12 bits.
fn lip_elements(r: &mut Reader) -> Vec<LipElement> {
    let mut out = Vec::new();
    while r.remaining() >= 12 {
        let mut probe = r.clone();
        let Some(element) = lip_element(&mut probe) else {
            break;
        };
        *r = probe;
        out.push(element);
    }
    out
}

fn lip_element(r: &mut Reader) -> Option<LipElement> {
    let identifier = r.take(5)? as u8;
    let length = match r.take(6)? as usize {
        0 => match r.take(7)? as usize {
            0 => return None,
            n => (n + 7) * 8,
        },
        n => n,
    };
    let data = r.rest().get(..length)?.to_vec();
    r.skip(length)?;
    Some(LipElement { identifier, data })
}

/// Position of an SDS LIP report (short or long).
#[derive(Debug, Clone, PartialEq)]
pub struct LocationReport {
    /// Latitude and longitude in degrees; `None` for a long report without a shape.
    pub position: Option<(f64, f64)>,
    /// Location shape of a long report (6.3.49); `None` in a short report.
    pub shape: Option<u8>,
    pub altitude: Option<Altitude>,
    /// Horizontal speed in km/h, `None` if absent or unknown (127).
    pub speed_kmh: Option<f64>,
    /// Vertical speed in km/h, positive upwards (velocity types 3, 4, 7).
    pub vertical_kmh: Option<f64>,
    /// Direction of travel in degrees: 22.5° steps in the short report, 360/256° in the
    /// long one (velocity types 5-7).
    pub direction: Option<f64>,
    /// Time elapsed (2 bits: <5 s, <5 min, <30 min, unknown).
    pub time_elapsed: Option<u16>,
    pub time_of_position: Option<TimeOfPosition>,
    /// Position error (3 bits, table 6.61), shape 10 and short report.
    pub position_error: Option<u8>,
    /// The sender asks for a location report acknowledgement (long report).
    pub ack_request: bool,
    /// Reason for sending (table 6.93), the additional data of type 0.
    pub reason: Option<u8>,
    /// User defined data (8 bits), the additional data of type 1.
    pub user_data: Option<u8>,
    /// Type 5 elements after the additional data.
    pub elements: Vec<LipElement>,
}

impl LocationReport {
    fn empty() -> LocationReport {
        LocationReport {
            position: None,
            shape: None,
            altitude: None,
            speed_kmh: None,
            vertical_kmh: None,
            direction: None,
            time_elapsed: None,
            time_of_position: None,
            position_error: None,
            ack_request: false,
            reason: None,
            user_data: None,
            elements: Vec::new(),
        }
    }

    pub fn latitude(&self) -> Option<f64> {
        self.position.map(|p| p.0)
    }

    pub fn longitude(&self) -> Option<f64> {
        self.position.map(|p| p.1)
    }
}

impl fmt::Display for LocationReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.position {
            Some((latitude, longitude)) => {
                let ns = if latitude < 0.0 { 'S' } else { 'N' };
                let ew = if longitude < 0.0 { 'W' } else { 'E' };
                write!(
                    f,
                    "position {:.4} {ns}  {:.4} {ew}",
                    latitude.abs(),
                    longitude.abs()
                )?;
            }
            None => write!(f, "no position")?,
        }
        if let Some(altitude) = self.altitude {
            write!(f, "  {altitude}")?;
        }
        if let Some(speed) = self.speed_kmh {
            write!(f, "  {speed:.0} km/h")?;
        }
        if let Some(vertical) = self.vertical_kmh {
            write!(f, "  vertical {vertical:+.0} km/h")?;
        }
        if let Some(direction) = self.direction {
            write!(f, "  direction {direction:.0}°")?;
        }
        if let Some(t) = self.time_of_position {
            write!(
                f,
                "  at day {} {:02}:{:02}:{:02}",
                t.day, t.hour, t.minute, t.second
            )?;
        }
        if self.ack_request {
            write!(f, "  ack requested")?;
        }
        if let Some(reason) = self.reason {
            write!(f, "  reason {reason} ({})", reason_for_sending(reason))?;
        }
        if let Some(data) = self.user_data {
            write!(f, "  user data 0x{data:02X}")?;
        }
        for element in &self.elements {
            write!(f, "  {}", element.summary())?;
        }
        Ok(())
    }
}

/// Reason for sending (6.3.64, table 6.93).
pub fn reason_for_sending(r: u8) -> &'static str {
    match r {
        0 => "powered on",
        1 => "powered off",
        2 => "emergency",
        3 => "push-to-talk",
        4 => "status",
        5 => "transmit inhibit on",
        6 => "transmit inhibit off",
        7 => "system access (TMO on)",
        8 => "DMO on",
        9 => "enter service",
        10 => "service loss",
        11 => "cell reselection",
        12 => "low battery",
        13 => "car kit connected",
        14 => "car kit disconnected",
        15 => "asks for configuration",
        16 => "arrival at destination",
        17 => "arrival at a defined location",
        18 => "approaching a defined location",
        19 => "SDS type-1 entered",
        20 => "user application",
        21 => "location lost",
        22 => "location regained",
        23 => "leaving point",
        24 => "ambience listening call",
        25 => "start of temporary reporting",
        26 => "return to normal reporting",
        27 => "call setup type 1",
        28 => "call setup type 2",
        29 => "positioning device on",
        30 => "positioning device off",
        32 => "response to an immediate request",
        129 => "maximum reporting interval exceeded",
        130 => "maximum reporting distance travelled",
        _ => "reserved",
    }
}

/// Result code (6.3.68, table 6.98).
pub fn result_code(c: u8) -> &'static str {
    match c {
        0 => "success",
        1 => "system failure",
        2 => "unspecified error",
        3 => "unauthorized application",
        4 => "unknown subscriber",
        5 => "absent subscriber",
        6 => "congestion in provider",
        7 => "congestion in mobile network",
        8 => "unsupported version",
        9 => "insufficient resource",
        10 => "syntax error",
        11 => "protocol element not supported",
        12 => "service not supported",
        13 => "protocol element value not supported",
        14 => "type of information not currently available",
        15 => "required accuracy not achieved",
        17 => "reporting will stop",
        18 => "time expired",
        19 => "disallowed by local regulations",
        21 => "no such request",
        22 => "user disabled location reports",
        23 => "parameter values modified",
        24 => "accepted",
        25 => "accepted, some triggers or accuracies modified",
        26 => "triggers not supported",
        27 => "report complete",
        28 => "backlog trigger set empty",
        81 => "position method failure",
        200 => "insufficient positioning entities",
        201 => "bad positioning entity geometry",
        _ => "reserved",
    }
}

/// Report type (6.3.65, table 6.95).
pub fn report_type(t: u8) -> &'static str {
    match t & 3 {
        0 => "long, no time",
        1 => "long, time elapsed",
        2 => "long, time of position",
        _ => "short",
    }
}

/// Minimum reporting interval in seconds (6.3.55, table 6.85): 10 s steps from 10 s (0) to
/// 5 min (29), 30 s steps to 20 min (59), 1 min steps to 88 min (127).
pub fn min_reporting_interval_s(v: u8) -> u32 {
    let v = u32::from(v & 0x7f);
    match v {
        0..=29 => (v + 1) * 10,
        30..=59 => 300 + (v - 29) * 30,
        _ => (v - 39) * 60,
    }
}

/// Location reporting enable flags (6.3.48): flag 1 (first bit) reporting, flag 2 backlog.
pub fn enable_flags_text(flags: u8) -> String {
    format!(
        "reporting {}, backlog {}",
        if flags & 0x80 != 0 { "on" } else { "off" },
        if flags & 0x40 != 0 { "on" } else { "off" }
    )
}

/// Names of the long PDU type extensions (table 6.84).
const LONG_PDU_NAMES: [&str; 16] = [
    "reserved 0",
    "immediate location report",
    "reserved 2",
    "long location report",
    "location report acknowledgement",
    "basic location parameters",
    "add/modify trigger",
    "remove trigger",
    "report trigger",
    "report basic location parameters",
    "location reporting enable/disable",
    "location reporting temporary control",
    "backlog",
    "reserved 13",
    "reserved 14",
    "reserved 15",
];

/// A long LIP PDU other than the long location report.
#[derive(Debug, Clone, PartialEq)]
pub struct LipMessage {
    /// PDU type extension (table 6.84).
    pub extension: u8,
    /// Request/response bit (0 request, 1 response); `None` for the acknowledgement.
    pub response: Option<bool>,
    pub ack_request: Option<bool>,
    pub result: Option<u8>,
    pub enable_flags: Option<u8>,
    /// Minimum reporting interval (7-bit code).
    pub min_interval: Option<u8>,
    pub report_type: Option<u8>,
    pub elements: Vec<LipElement>,
    /// False when only the PDU type is known (the fields are not decoded).
    pub decoded: bool,
}

impl fmt::Display for LipMessage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = LONG_PDU_NAMES[usize::from(self.extension & 15)];
        write!(f, "LIP {name}")?;
        match self.response {
            Some(true) => write!(f, " response")?,
            Some(false) => write!(f, " request")?,
            None => {}
        }
        if !self.decoded {
            return write!(f, " (fields not decoded)");
        }
        if self.ack_request == Some(true) {
            write!(f, "  ack requested")?;
        }
        if let Some(result) = self.result {
            write!(f, "  result {result} ({})", result_code(result))?;
        }
        if let Some(flags) = self.enable_flags {
            write!(f, "  {}", enable_flags_text(flags))?;
        }
        if let Some(interval) = self.min_interval {
            write!(
                f,
                "  minimum interval {} s",
                min_reporting_interval_s(interval)
            )?;
        }
        if let Some(t) = self.report_type {
            write!(f, "  report type {}", report_type(t))?;
        }
        for element in &self.elements {
            write!(f, "  {}", element.summary())?;
        }
        Ok(())
    }
}

/// A decoded LIP PDU.
#[derive(Debug, Clone, PartialEq)]
pub enum Lip {
    Report(LocationReport),
    Message(LipMessage),
}

/// LIP PDU (6.2): PDU type 0 short location report, 1 long PDU with a 4-bit extension.
pub(crate) fn lip(r: &mut Reader) -> Option<Lip> {
    match r.take(2)? {
        0 => short_location(r).map(Lip::Report),
        1 => long_pdu(r),
        _ => None,
    }
}

/// Short location report (6.2.1): time elapsed, longitude, latitude, position error,
/// horizontal velocity, direction of travel, type of additional data and its 8 bits.
fn short_location(r: &mut Reader) -> Option<LocationReport> {
    let mut l = LocationReport::empty();
    l.time_elapsed = Some(r.take(2)? as u16);
    let longitude = coordinate(r.take(25)?, 25);
    let latitude = coordinate(r.take(24)?, 24);
    l.position = Some((latitude, longitude));
    l.position_error = Some(r.take(3)? as u8);
    l.speed_kmh = speed(r.take(7)?);
    l.direction = Some(f64::from(r.take(4)?) * 22.5);
    r.flag()?;
    Some(l)
}

fn long_pdu(r: &mut Reader) -> Option<Lip> {
    let extension = r.take(4)? as u8;
    if extension == 3 {
        return long_location(r).map(Lip::Report);
    }
    let mut m = LipMessage {
        extension,
        response: None,
        ack_request: None,
        result: None,
        enable_flags: None,
        min_interval: None,
        report_type: None,
        elements: Vec::new(),
        decoded: true,
    };
    match extension {
        // Location report acknowledgement (6.2.3): 8 reserved bits.
        4 => r.skip(8)?,
        // Immediate location report request (6.2.16).
        1 => {
            m.response = Some(r.flag()?);
            m.report_type = Some(r.take(2)? as u8);
        }
        // Basic location parameters request (6.2.4) / response (6.2.5).
        5 => {
            let response = r.flag()?;
            m.response = Some(response);
            if response {
                m.result = Some(r.take(8)? as u8);
                m.enable_flags = Some(r.take(8)? as u8);
            } else {
                m.ack_request = Some(r.flag()?);
            }
            m.min_interval = Some(r.take(7)? as u8);
            m.report_type = Some(r.take(2)? as u8);
        }
        // Location reporting enable/disable request (6.2.14) / response (6.2.15).
        10 => {
            let response = r.flag()?;
            m.response = Some(response);
            if !response {
                m.ack_request = Some(r.flag()?);
            }
            m.enable_flags = Some(r.take(8)? as u8);
        }
        _ => {
            m.response = r.flag();
            m.decoded = false;
            return Some(Lip::Message(m));
        }
    }
    m.elements = lip_elements(r);
    Some(Lip::Message(m))
}

/// Long location report (6.2.2): time data, location data (shape), velocity data,
/// acknowledgement request, type of additional data and its 8 bits, type 5 elements.
fn long_location(r: &mut Reader) -> Option<LocationReport> {
    let mut l = LocationReport::empty();
    match r.take(2)? {
        0 => {}
        1 => l.time_elapsed = Some(r.take(2)? as u16),
        2 => {
            l.time_of_position = Some(TimeOfPosition {
                day: r.take(5)? as u8,
                hour: r.take(5)? as u8,
                minute: r.take(6)? as u8,
                second: r.take(6)? as u8,
            })
        }
        _ => return None,
    }
    let shape = r.take(4)? as u8;
    l.shape = Some(shape);
    // Bits after latitude and longitude, by shape (table 6.69): uncertainty (6), half axes
    // (6 + 6), angle (8), altitude (12), altitude uncertainty (3), confidence (3), radii
    // (16 + 16), arc angles (8 + 8), position error (3).
    let (altitude_at, position_error_at, extra) = match shape {
        0 => (None, None, 0),
        1 => (None, None, 0),
        2 => (None, None, 6),
        3 => (None, None, 6 + 6 + 8 + 3),
        4 => (Some(0), None, 12),
        5 => (Some(6), None, 6 + 12),
        6 => (Some(6 + 6 + 8), None, 6 + 6 + 8 + 12 + 3),
        7 => (Some(6), None, 6 + 12 + 3),
        8 => (Some(6 + 6 + 8), None, 6 + 6 + 8 + 12 + 3 + 3),
        9 => (None, None, 16 + 16 + 8 + 8 + 3),
        10 => (None, Some(0), 3),
        _ => return None,
    };
    if shape != 0 {
        let longitude = coordinate(r.take(25)?, 25);
        let latitude = coordinate(r.take(24)?, 24);
        l.position = Some((latitude, longitude));
    }
    let mut extra_bits = Reader::new(r.rest().get(..extra)?);
    r.skip(extra)?;
    l.altitude = altitude_at.and_then(|at| {
        extra_bits.skip(at)?;
        extra_bits.take(12).map(|v| Altitude { raw: v as u16 })
    });
    l.position_error = position_error_at.and_then(|_| extra_bits.take(3).map(|v| v as u8));
    velocity(r, &mut l)?;
    l.ack_request = r.flag()?;
    let user_defined = r.flag()?;
    let data = r.take(8)? as u8;
    if user_defined {
        l.user_data = Some(data);
    } else {
        l.reason = Some(data);
    }
    l.elements = lip_elements(r);
    Some(l)
}

/// Velocity data (6.3.89): type (3 bits), horizontal speed (7), horizontal uncertainty (3),
/// vertical velocity (sign + 7) and its uncertainty (3), direction of travel extended (8)
/// and its uncertainty (3), present by type.
fn velocity(r: &mut Reader, l: &mut LocationReport) -> Option<()> {
    let kind = r.take(3)?;
    if kind == 0 {
        return Some(());
    }
    l.speed_kmh = speed(r.take(7)?);
    let uncertainties = matches!(kind, 2 | 4 | 6 | 7);
    if uncertainties {
        r.skip(3)?;
    }
    if matches!(kind, 3 | 4 | 7) {
        let down = r.flag()?;
        l.vertical_kmh = speed(r.take(7)?).map(|v| if down { -v } else { v });
        if uncertainties {
            r.skip(3)?;
        }
    }
    if matches!(kind, 5..=7) {
        l.direction = Some(f64::from(r.take(8)?) * 360.0 / 256.0);
        if uncertainties {
            r.skip(3)?;
        }
    }
    Some(())
}

/// TETRA speed value: linear km/h below 29, then a logarithmic scale; 127 is unknown.
fn speed(value: u32) -> Option<f64> {
    match value {
        0..=28 => Some(f64::from(value)),
        127 => None,
        _ => Some(16.0 * 1.038f64.powi(value as i32 - 13)),
    }
}

/// LIP coordinate: integer with the sign bit on top, 180° over half a turn.
fn coordinate(value: u32, bits: u32) -> f64 {
    let sign = 1u32 << (bits - 1);
    let full = 1i64 << bits;
    let v = if value & sign != 0 {
        i64::from(value) - full
    } else {
        i64::from(value)
    };
    v as f64 * 180.0 / 16_777_216.0
}

/// Location system data (29.5.5): coding scheme and content.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LocationSystem {
    /// Location system coding scheme: 0 NMEA 0183, 1 RTCM SC-104, 0x02-0x7F reserved,
    /// 0x80-0xFF proprietary.
    pub coding: u8,
    /// The octets after the coding scheme.
    pub data: Vec<u8>,
}

impl LocationSystem {
    /// The NMEA sentences (coding 0): the text split at CR/LF, empty parts dropped.
    pub fn nmea_sentences(&self) -> Vec<String> {
        if self.coding != 0 {
            return Vec::new();
        }
        let mut out = Vec::new();
        let mut current = String::new();
        for &b in &self.data {
            match b {
                b'\r' | b'\n' | 0 => {
                    if !current.is_empty() {
                        out.push(std::mem::take(&mut current));
                    }
                }
                0x20..=0x7e => current.push(char::from(b)),
                _ => current.push_str(&format!("\\x{b:02x}")),
            }
        }
        if !current.is_empty() {
            out.push(current);
        }
        out
    }
}

/// NMEA checksum of a sentence `$...*hh`: `Some(true)` if it matches, `Some(false)` if not,
/// `None` without a checksum.
pub fn nmea_checksum_ok(sentence: &str) -> Option<bool> {
    let body = sentence.strip_prefix(['$', '!'])?;
    let (data, sum) = body.rsplit_once('*')?;
    let expected = u8::from_str_radix(sum.get(..2)?, 16).ok()?;
    Some(data.bytes().fold(0u8, |a, b| a ^ b) == expected)
}

impl fmt::Display for LocationSystem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.coding {
            0 => {
                write!(f, "location system NMEA")?;
                let sentences = self.nmea_sentences();
                if sentences.is_empty() {
                    write!(f, " (empty)")?;
                }
                for sentence in sentences {
                    let bad = nmea_checksum_ok(&sentence) == Some(false);
                    write!(f, "  {sentence}")?;
                    if bad {
                        write!(f, " (checksum error)")?;
                    }
                }
                Ok(())
            }
            1 => write!(f, "location system RTCM SC-104 ({} bytes)", self.data.len()),
            c @ 0x02..=0x7f => write!(
                f,
                "location system reserved coding 0x{c:02X} ({} bytes)",
                self.data.len()
            ),
            c => write!(
                f,
                "location system proprietary coding 0x{c:02X} ({} bytes)",
                self.data.len()
            ),
        }
    }
}

/// Location system content: coding scheme octet and the whole octets that follow.
pub(crate) fn location_system(r: &mut Reader) -> Option<LocationSystem> {
    let coding = r.take(8)? as u8;
    let data = r
        .rest()
        .as_chunks::<8>()
        .0
        .iter()
        .map(|c| c.iter().fold(0u8, |a, &b| a << 1 | (b & 1)))
        .collect();
    Some(LocationSystem { coding, data })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(fields: &[(u64, usize)]) -> Vec<u8> {
        let mut b = Vec::new();
        for &(v, n) in fields {
            b.extend(
                (0..n)
                    .rev()
                    .map(|k| (v.checked_shr(k as u32).unwrap_or(0) & 1) as u8),
            );
        }
        b
    }

    fn parse(fields: &[(u64, usize)]) -> Option<Lip> {
        let b = bits(fields);
        lip(&mut Reader::new(&b))
    }

    fn report(fields: &[(u64, usize)]) -> LocationReport {
        match parse(fields) {
            Some(Lip::Report(l)) => l,
            other => panic!("{other:?}"),
        }
    }

    fn message(fields: &[(u64, usize)]) -> LipMessage {
        match parse(fields) {
            Some(Lip::Message(m)) => m,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn altitude_in_metres() {
        let m = |raw| Altitude { raw }.metres();
        assert_eq!(m(0), None);
        assert_eq!(m(1), Some(-200));
        assert_eq!(m(2), Some(-199));
        assert_eq!(m(201), Some(0));
        assert_eq!(m(1201), Some(1000));
        assert_eq!(m(1202), Some(1002));
        assert_eq!(m(1926), Some(2450));
        assert_eq!(m(1927), Some(2525));
        assert_eq!(m(2045), Some(11375));
        assert_eq!(m(2046), Some(11450));
        assert_eq!(m(2047), Some(11525));
        // The type bit does not change the value.
        assert_eq!(m(0x800 | 308), Some(107));
        assert_eq!(Altitude { raw: 308 }.to_string(), "altitude 107 m");
        assert_eq!(
            Altitude { raw: 0x800 | 62 }.to_string(),
            "altitude -139 m (user reference)"
        );
        assert_eq!(Altitude { raw: 2047 }.to_string(), "altitude 11525+ m");
        assert_eq!(Altitude { raw: 0 }.to_string(), "altitude reserved");
    }

    #[test]
    fn long_report_point_with_altitude_reason_and_elements() {
        let l = report(&[
            (1, 2),
            (3, 4),
            (1, 2),
            (1, 2),
            (4, 4),
            (0x80_0000, 25),
            (0x40_0000, 24),
            (308, 12),
            (5, 3),
            (45, 7),
            (208, 8),
            (1, 1),
            (0, 1),
            (129, 8),
            // Location message reference 77, result code 15.
            (6, 5),
            (8, 6),
            (77, 8),
            (12, 5),
            (8, 6),
            (15, 8),
            // Fill bits.
            (0, 4),
        ]);
        assert_eq!(l.position, Some((45.0, 90.0)));
        assert_eq!(l.altitude.unwrap().metres(), Some(107));
        assert_eq!(l.direction, Some(292.5));
        assert_eq!(
            (l.ack_request, l.reason, l.user_data),
            (true, Some(129), None)
        );
        assert_eq!(
            l.to_string(),
            "position 45.0000 N  90.0000 E  altitude 107 m  53 km/h  direction 292°  \
             ack requested  reason 129 (maximum reporting interval exceeded)  \
             message reference 77  result 15 (required accuracy not achieved)"
        );
    }

    #[test]
    fn long_report_velocity_types_and_user_data() {
        // Type 7: horizontal 10 + uncertainty, vertical down 5 + uncertainty, direction 64
        // (90°) + uncertainty; user defined data 0x5A.
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (1, 4),
            (0, 25),
            (0, 24),
            (7, 3),
            (10, 7),
            (1, 3),
            (1, 1),
            (5, 7),
            (2, 3),
            (64, 8),
            (3, 3),
            (0, 1),
            (1, 1),
            (0x5a, 8),
        ]);
        assert_eq!(
            (l.speed_kmh, l.vertical_kmh, l.direction),
            (Some(10.0), Some(-5.0), Some(90.0))
        );
        assert_eq!((l.user_data, l.reason), (Some(0x5a), None));
        assert!(
            l.to_string()
                .ends_with("10 km/h  vertical -5 km/h  direction 90°  user data 0x5A")
        );
        // Type 3: vertical upwards without uncertainty; type 4 with both uncertainties.
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (1, 4),
            (0, 49),
            (3, 3),
            (2, 7),
            (0, 1),
            (12, 7),
            (0, 10),
        ]);
        assert_eq!(
            (l.speed_kmh, l.vertical_kmh, l.direction),
            (Some(2.0), Some(12.0), None)
        );
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (1, 4),
            (0, 49),
            (4, 3),
            (2, 7),
            (7, 3),
            (1, 1),
            (12, 7),
            (7, 3),
            (0, 1),
            (0, 1),
            (32, 8),
        ]);
        assert_eq!((l.vertical_kmh, l.reason), (Some(-12.0), Some(32)));
        // Type 5: direction without uncertainty; type 6 with it.
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (1, 4),
            (0, 49),
            (5, 3),
            (127, 7),
            (128, 8),
            (0, 10),
        ]);
        assert_eq!((l.speed_kmh, l.direction), (None, Some(180.0)));
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (1, 4),
            (0, 49),
            (6, 3),
            (3, 7),
            (7, 3),
            (192, 8),
            (7, 3),
            (0, 1),
            (0, 1),
            (2, 8),
        ]);
        assert_eq!(
            (l.speed_kmh, l.direction, l.reason),
            (Some(3.0), Some(270.0), Some(2))
        );
    }

    #[test]
    fn long_report_shapes_and_time() {
        // Shape 8 (ellipse with altitude and altitude uncertainty): altitude after the axes
        // and the angle, then 3 + 3 bits.
        let l = report(&[
            (1, 2),
            (3, 4),
            (2, 2),
            (29, 5),
            (13, 5),
            (7, 6),
            (59, 6),
            (8, 4),
            (0, 25),
            (0x10_0000, 24),
            (0x3f, 6),
            (0x3f, 6),
            (0xff, 8),
            (1201, 12),
            (7, 3),
            (7, 3),
            (1, 3),
            (0, 7),
            (0, 10),
        ]);
        assert_eq!(l.shape, Some(8));
        assert_eq!(l.altitude.unwrap().metres(), Some(1000));
        assert_eq!(l.speed_kmh, Some(0.0));
        assert_eq!(
            l.time_of_position,
            Some(TimeOfPosition {
                day: 29,
                hour: 13,
                minute: 7,
                second: 59
            })
        );
        assert!(l.to_string().contains("at day 29 13:07:59"));
        // Shape 7 (circle, altitude, altitude uncertainty) and shape 6 (ellipse, altitude).
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (7, 4),
            (0, 49),
            (0x3f, 6),
            (201, 12),
            (7, 3),
            (0, 3),
            (0, 10),
        ]);
        assert_eq!(l.altitude.unwrap().metres(), Some(0));
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (6, 4),
            (0, 49),
            (0, 20),
            (2000, 12),
            (7, 3),
            (0, 3),
            (0, 10),
        ]);
        assert_eq!(l.altitude.unwrap().metres(), Some(2450 + 74 * 75));
        // Shape 5 (circle with altitude).
        let l = report(&[
            (1, 2),
            (3, 4),
            (0, 2),
            (5, 4),
            (0, 49),
            (0x3f, 6),
            (1, 12),
            (0, 3),
            (0, 10),
        ]);
        assert_eq!(l.altitude.unwrap().metres(), Some(-200));
        // No shape: no position, the velocity follows straight away.
        let l = report(&[(1, 2), (3, 4), (0, 2), (0, 4), (1, 3), (20, 7), (0, 10)]);
        assert_eq!((l.position, l.speed_kmh), (None, Some(20.0)));
        assert_eq!(l.to_string(), "no position  20 km/h  reason 0 (powered on)");
        // Reserved time type and reserved shapes are not read.
        assert_eq!(parse(&[(1, 2), (3, 4), (3, 2), (0, 80)]), None);
        assert_eq!(parse(&[(1, 2), (3, 4), (0, 2), (11, 4), (0, 80)]), None);
        // Truncated before the additional data.
        assert_eq!(
            parse(&[(1, 2), (3, 4), (0, 2), (1, 4), (0, 49), (0, 3), (0, 1)]),
            None
        );
    }

    #[test]
    fn type5_elements() {
        // Length extension: 0 then 1 = 8 octets; then an SDS type-1 value and a status.
        let b = bits(&[
            (1, 5),
            (0, 6),
            (1, 7),
            (0, 64),
            (13, 5),
            (16, 6),
            (0x1234, 16),
            (15, 5),
            (16, 6),
            (0x8001, 16),
            (17, 5),
            (24, 6),
            (0, 24),
            // An element longer than the data: dropped.
            (2, 5),
            (63, 6),
            (0, 3),
        ]);
        let e = lip_elements(&mut Reader::new(&b));
        assert_eq!(e.len(), 4);
        assert_eq!((e[0].identifier, e[0].data.len()), (1, 64));
        assert_eq!(e[1].summary(), "SDS type-1 0x1234");
        assert_eq!(e[2].summary(), "status 0x8001");
        assert_eq!(
            e[3].summary(),
            "terminal or location identification (24 bits)"
        );
        // Extension 0 is reserved: the list stops.
        let b = bits(&[(1, 5), (0, 6), (0, 7), (0, 8)]);
        assert!(lip_elements(&mut Reader::new(&b)).is_empty());
        // The shortest element (12 bits: one data bit); fewer bits: no element.
        let b = bits(&[(11, 5), (1, 6), (1, 1)]);
        let e = lip_elements(&mut Reader::new(&b));
        assert_eq!(e[0].summary(), "request priority (1 bits)");
        let b = bits(&[(6, 5), (1, 6)]);
        assert!(lip_elements(&mut Reader::new(&b)).is_empty());
    }

    #[test]
    fn short_report() {
        let l = report(&[
            (0, 2),
            (1, 2),
            (0x1_000000, 25),
            (0x80_0000, 24),
            (2, 3),
            (29, 7),
            (13, 4),
            (0, 1),
        ]);
        assert_eq!(l.position, Some((-90.0, -180.0)));
        assert_eq!((l.time_elapsed, l.position_error), (Some(1), Some(2)));
        assert_eq!(l.direction, Some(292.5));
        assert!((l.speed_kmh.unwrap() - 29.1).abs() < 0.1);
        assert_eq!(l.shape, None);
        assert_eq!(parse(&[(2, 2), (0, 80)]), None);
    }

    #[test]
    fn requests_and_responses() {
        // Immediate location report request: request, short report preferred, maximum
        // response time element.
        let m = message(&[(1, 2), (1, 4), (0, 1), (3, 2), (8, 5), (7, 6), (5, 7)]);
        assert_eq!((m.response, m.report_type), (Some(false), Some(3)));
        assert_eq!(
            m.to_string(),
            "LIP immediate location report request  report type short  \
             maximum response time (7 bits)"
        );
        // Location report acknowledgement.
        let m = message(&[(1, 2), (4, 4), (0, 8)]);
        assert_eq!(m.to_string(), "LIP location report acknowledgement");
        assert_eq!(parse(&[(1, 2), (4, 4), (0, 7)]), None);
        // Basic location parameters request: ack, interval 0 (10 s), long with time elapsed.
        let m = message(&[(1, 2), (5, 4), (0, 1), (1, 1), (0, 7), (1, 2)]);
        assert_eq!(
            m.to_string(),
            "LIP basic location parameters request  ack requested  minimum interval 10 s  \
             report type long, time elapsed"
        );
        // Response: result 0, reporting on and backlog off, 5 min, short.
        let m = message(&[(1, 2), (5, 4), (1, 1), (0, 8), (0x80, 8), (29, 7), (3, 2)]);
        assert_eq!(
            m.to_string(),
            "LIP basic location parameters response  result 0 (success)  \
             reporting on, backlog off  minimum interval 300 s  report type short"
        );
        assert_eq!((m.ack_request, m.enable_flags), (None, Some(0x80)));
        // Enable/disable request (no ack, both on) and response (backlog only).
        let m = message(&[(1, 2), (10, 4), (0, 1), (0, 1), (0xc0, 8)]);
        assert_eq!(
            m.to_string(),
            "LIP location reporting enable/disable request  reporting on, backlog on"
        );
        assert_eq!(m.ack_request, Some(false));
        let m = message(&[(1, 2), (10, 4), (1, 1), (0x40, 8)]);
        assert_eq!(
            m.to_string(),
            "LIP location reporting enable/disable response  reporting off, backlog on"
        );
        // A PDU known only by name.
        let m = message(&[(1, 2), (6, 4), (1, 1), (0, 20)]);
        assert_eq!(
            m.to_string(),
            "LIP add/modify trigger response (fields not decoded)"
        );
        assert!(!m.decoded);
    }

    #[test]
    fn reporting_intervals() {
        let s = min_reporting_interval_s;
        assert_eq!((s(0), s(1), s(29)), (10, 20, 300));
        assert_eq!((s(30), s(59)), (330, 1200));
        assert_eq!((s(60), s(127)), (1260, 88 * 60));
        assert_eq!(report_type(0), "long, no time");
        assert_eq!(report_type(2), "long, time of position");
        assert_eq!(result_code(16), "reserved");
        assert_eq!(reason_for_sending(31), "reserved");
    }

    #[test]
    fn location_system_nmea() {
        let text = b"$GPGGA,1*5A\r\n$GPRMC,2*46\r\n\x01";
        let mut b = bits(&[(0, 8)]);
        for &c in text {
            b.extend(bits(&[(u64::from(c), 8)]));
        }
        b.extend([1, 0, 1]);
        let s = location_system(&mut Reader::new(&b)).unwrap();
        assert_eq!(s.data.len(), text.len());
        assert_eq!(
            s.nmea_sentences(),
            vec!["$GPGGA,1*5A", "$GPRMC,2*46", "\\x01"]
        );
        assert_eq!(nmea_checksum_ok("$GPGGA,1*5A"), Some(false));
        assert_eq!(nmea_checksum_ok("$GPGGA,1*4B"), Some(true));
        assert_eq!(nmea_checksum_ok("GPGGA,1*58"), None);
        assert_eq!(nmea_checksum_ok("$GPGGA,1"), None);
        assert_eq!(
            s.to_string(),
            "location system NMEA  $GPGGA,1*5A (checksum error)  $GPRMC,2*46 (checksum error)  \\x01"
        );
        let ok = LocationSystem {
            coding: 0,
            data: b"$GPGGA,1*4B".to_vec(),
        };
        assert_eq!(ok.to_string(), "location system NMEA  $GPGGA,1*4B");
        let empty = LocationSystem {
            coding: 0,
            data: Vec::new(),
        };
        assert_eq!(empty.to_string(), "location system NMEA (empty)");
        let other = |coding| {
            LocationSystem {
                coding,
                data: vec![1, 2],
            }
            .to_string()
        };
        assert_eq!(other(1), "location system RTCM SC-104 (2 bytes)");
        assert_eq!(other(2), "location system reserved coding 0x02 (2 bytes)");
        assert_eq!(
            other(0x7f),
            "location system reserved coding 0x7F (2 bytes)"
        );
        assert_eq!(
            other(0x80),
            "location system proprietary coding 0x80 (2 bytes)"
        );
        // Sentences only with the NMEA coding.
        let rtcm = LocationSystem {
            coding: 1,
            data: b"$A".to_vec(),
        };
        assert!(rtcm.nmea_sentences().is_empty());
        assert!(location_system(&mut Reader::new(&[0, 1])).is_none());
    }
}
