//! Decoding of clear DMR application payloads (SMS/text, data packets, GPS/LRRP and
//! telemetry) and their structured level 2 events.

use super::crc::crc_ccitt;
use super::data::{DataFormat, DataHeader, UdtFormat};
use super::sync::Station;

/// Kind of a completed clear data packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PacketKind {
    Confirmed,
    Unconfirmed,
    Udt,
    DefinedShortData,
    RawData,
    Proprietary,
    ShortData,
}

impl PacketKind {
    pub fn label(self) -> &'static str {
        match self {
            PacketKind::Confirmed => "confirmed",
            PacketKind::Unconfirmed => "unconfirmed",
            PacketKind::Udt => "UDT",
            PacketKind::DefinedShortData => "short data",
            PacketKind::RawData => "raw data",
            PacketKind::Proprietary => "proprietary",
            PacketKind::ShortData => "status",
        }
    }
}

/// A completed, CRC-valid clear data packet.
#[derive(Debug, Clone, PartialEq)]
pub struct DataPacket {
    pub at_s: f64,
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub kind: PacketKind,
    pub sap: u8,
    pub group: bool,
    pub src: u32,
    pub dst: u32,
    pub blocks: u8,
    pub emergency: bool,
    /// Manufacturer ID, for [`PacketKind::Proprietary`] headers.
    pub mfid: Option<u8>,
    pub payload: Vec<u8>,
    pub text: Option<String>,
    pub corrected: u32,
}

/// A clear SMS/text message.
#[derive(Debug, Clone, PartialEq)]
pub struct SmsMessage {
    pub at_s: f64,
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub src: u32,
    pub dst: u32,
    pub group: bool,
    pub text: String,
    pub encoding: &'static str,
    pub bytes: Vec<u8>,
}

/// Origin of a location report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocationSource {
    Nmea,
    Lrrp,
    Gps,
}

impl LocationSource {
    pub fn label(self) -> &'static str {
        match self {
            LocationSource::Nmea => "NMEA",
            LocationSource::Lrrp => "LRRP",
            LocationSource::Gps => "GPS",
        }
    }
}

/// A parsed GPS/location report.
#[derive(Debug, Clone, PartialEq)]
pub struct LocationReport {
    pub at_s: f64,
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub source: LocationSource,
    pub src: u32,
    pub dst: u32,
    pub latitude: f64,
    pub longitude: f64,
    pub altitude_m: Option<f64>,
    pub speed_kmh: Option<f64>,
    pub course_deg: Option<f64>,
    pub raw: Vec<u8>,
}

/// A parsed LRRP-style binary location report.
#[derive(Debug, Clone, PartialEq)]
pub struct LrrpReport {
    pub at_s: f64,
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub src: u32,
    pub dst: u32,
    pub latitude: f64,
    pub longitude: f64,
    pub altitude_m: Option<f64>,
    pub speed_kmh: Option<f64>,
    pub course_deg: Option<f64>,
    pub raw: Vec<u8>,
}

/// A unified single block data telemetry payload.
#[derive(Debug, Clone, PartialEq)]
pub struct TelemetryReport {
    pub at_s: f64,
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub service_type: u8,
    pub payload: Vec<u8>,
}

/// Structured application events.
#[derive(Debug, Clone, PartialEq)]
pub enum DataEvent {
    Data(DataPacket),
    Sms(SmsMessage),
    Location(LocationReport),
    Lrrp(LrrpReport),
    Telemetry(TelemetryReport),
}

/// Validates and strips the trailing little-endian CRC-32 of a confirmed/unconfirmed
/// packet. `payload` includes the four CRC octets on input.
pub fn strip_message_crc32(payload: &mut Vec<u8>) -> bool {
    if payload.len() < 4 {
        return false;
    }
    let crc_at = payload.len() - 4;
    let stored = u32::from_le_bytes([
        payload[crc_at],
        payload[crc_at + 1],
        payload[crc_at + 2],
        payload[crc_at + 3],
    ]);
    let mut bits = Vec::with_capacity(crc_at * 8);
    for b in &payload[..crc_at] {
        bits.extend((0..8).map(|i| (b >> (7 - i)) & 1));
    }
    let ok = super::crc::crc32(&bits) == stored;
    if ok {
        payload.truncate(crc_at);
    }
    ok
}

/// Validates the CRC-CCITT of UDT/one-block data blocks and returns the whole payload.
/// Each block is 12 octets, ordered as transmitted; the last block carries the CRC in
/// octets 10..11.
pub fn validate_sequence_crc(blocks: &[Vec<u8>]) -> bool {
    let Some(last) = blocks.last() else {
        return false;
    };
    if last.len() != 12 || blocks.iter().any(|b| b.len() != 12) {
        return false;
    }
    let mut bits = Vec::new();
    for (i, block) in blocks.iter().enumerate() {
        let n = if i + 1 == blocks.len() { 10 } else { 12 };
        for b in &block[..n] {
            bits.extend((0..8).map(|k| (b >> (7 - k)) & 1));
        }
    }
    let stored = u16::from_be_bytes([last[10], last[11]]);
    stored == crc_ccitt(&bits)
}

/// Extracts the payload octets of a UDT (all block octets except the two CRC octets),
/// validating its CRC and applying `pad_nibbles`.
pub fn udt_payload(header: &DataHeader, blocks: &[Vec<u8>]) -> Option<Vec<u8>> {
    if header.format != DataFormat::Udt || blocks.is_empty() || blocks.len() > 4 {
        return None;
    }
    if !validate_sequence_crc(blocks) {
        return None;
    }
    let data_octets = blocks.len() * 12 - 2;
    let data_bits = data_octets * 8;
    let logical_bits = data_bits.checked_sub(usize::from(header.pad_nibbles) * 4)?;
    let octets_available = (logical_bits / 8).min(data_octets);
    let mut out = Vec::with_capacity(octets_available);
    for block in blocks {
        for b in block {
            if out.len() < octets_available {
                out.push(*b);
            }
        }
    }
    Some(out)
}

/// Decodes clear text from a payload according to the UDT format.
pub fn decode_text(format: UdtFormat, bytes: &[u8], sap: u8) -> Option<String> {
    let text = match format {
        UdtFormat::Iso8 if sap == 0 => Some(decode_iso8(bytes)),
        UdtFormat::Iso7 if sap == 0 => Some(decode_iso7(bytes)),
        UdtFormat::Utf16Be if sap == 0 => Some(decode_utf16be(bytes)),
        UdtFormat::Nmea => None,
        _ => None,
    }?;
    (!text.is_empty()).then_some(text)
}

fn trim_dmr_text(s: &str) -> String {
    let mut out: String = s.chars().take_while(|c| *c != '\0').collect();
    while out
        .chars()
        .last()
        .is_some_and(|c| c == '\u{7f}' || c == ' ' || c == '\u{fffd}')
    {
        out.pop();
    }
    out
}

fn decode_iso8(bytes: &[u8]) -> String {
    trim_dmr_text(&bytes.iter().map(|&b| char::from(b)).collect::<String>())
}

fn decode_iso7(bytes: &[u8]) -> String {
    let mut bits = Vec::with_capacity(bytes.len() * 8);
    for b in bytes {
        bits.extend((0..8).map(|i| (b >> (7 - i)) & 1));
    }
    let mut out = String::new();
    for chunk in bits.as_chunks::<7>().0 {
        let v = chunk.iter().fold(0u8, |a, b| a << 1 | *b);
        if v == 0 {
            break;
        }
        out.push(char::from(v));
    }
    trim_dmr_text(&out)
}

fn decode_utf16be(bytes: &[u8]) -> String {
    let units: Vec<u16> = bytes
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| u16::from_be_bytes([c[0], c[1]]))
        .take_while(|u| *u != 0)
        .collect();
    trim_dmr_text(&String::from_utf16_lossy(&units))
}

/// Decodes text carried by defined short data (DDFormat).
pub fn decode_defined_text(format: u8, bytes: &[u8]) -> Option<String> {
    let text = match format {
        1 => decode_bcd(bytes),
        2 => Some(decode_iso7(bytes)),
        3..=13 => {
            // ISO 8859 parts: treat printable single-byte characters as ISO-8859-1/ASCII.
            Some(decode_iso8(bytes))
        }
        14..=17 => Some(decode_iso8(bytes)),
        18 => Some(trim_dmr_text(&String::from_utf8_lossy(bytes))),
        20 => Some(decode_utf16be(bytes)),
        21 => {
            let units: Vec<u16> = bytes
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| u16::from_le_bytes([c[0], c[1]]))
                .take_while(|u| *u != 0)
                .collect();
            Some(trim_dmr_text(&String::from_utf16_lossy(&units)))
        }
        22..=24 => Some(trim_dmr_text(&String::from_utf8_lossy(bytes))),
        _ => None,
    }?;
    (!text.is_empty()).then_some(text)
}

fn decode_bcd(bytes: &[u8]) -> Option<String> {
    let mut out = String::new();
    for &b in bytes {
        for nib in [b >> 4, b & 0x0F] {
            match nib {
                0..=9 => out.push(char::from(b'0' + nib)),
                10 => out.push('*'),
                11 => out.push('#'),
                15 => return (!out.is_empty()).then_some(out),
                _ => return None,
            }
        }
    }
    (!out.is_empty()).then_some(out)
}

type NmeaFix = (f64, f64, Option<f64>, Option<f64>, Option<f64>);

/// Parses a `$GPRMC` or `$GPGGA` NMEA sentence (also `$GNRMC`/`$GNGGA`) carried in a DMR
/// payload. Returns latitude/longitude in degrees, altitude, speed (km/h) and course.
pub fn parse_nmea_payload(bytes: &[u8]) -> Option<NmeaFix> {
    let text = String::from_utf8_lossy(bytes);
    for sentence in text.split('$') {
        if let Some(parsed) = parse_nmea(sentence) {
            return Some(parsed);
        }
    }
    None
}

fn parse_nmea(body: &str) -> Option<NmeaFix> {
    let (head, checksum) = body.split_once('*')?;
    let calc = head.bytes().fold(0u8, |a, b| a ^ b);
    let given = u8::from_str_radix(checksum.get(..2)?, 16).ok()?;
    if calc != given {
        return None;
    }
    let f: Vec<&str> = head.split(',').collect();
    let ns = if f[0].ends_with("RMC") {
        // $GPRMC,time,status,lat,N,lon,E,speed_knots,course,date
        if f.get(2)? != &"A" {
            return None;
        }
        let lat = nmea_coord(f.get(3)?, f.get(4)?)?;
        let lon = nmea_coord(f.get(5)?, f.get(6)?)?;
        let speed = f
            .get(7)
            .and_then(|s| s.parse::<f64>().ok())
            .map(|v| v * 1.852);
        let course = f.get(8).and_then(|s| s.parse::<f64>().ok());
        (lat, lon, None, speed, course)
    } else if f[0].ends_with("GGA") {
        // $GPGGA,time,lat,N,lon,E,fix,sats,hdop,alt,M
        let lat = nmea_coord(f.get(2)?, f.get(3)?)?;
        let lon = nmea_coord(f.get(4)?, f.get(5)?)?;
        let alt = f.get(9).and_then(|s| s.parse::<f64>().ok());
        (lat, lon, alt, None, None)
    } else {
        return None;
    };
    Some(ns)
}

fn nmea_coord(value: &str, hemi: &str) -> Option<f64> {
    let dot = value.find('.')?;
    let deg_len = if dot > 2 { dot - 2 } else { 1 };
    let deg: f64 = value.get(..deg_len)?.parse().ok()?;
    let min: f64 = value.get(deg_len..)?.parse().ok()?;
    let mut v = deg + min / 60.0;
    if matches!(hemi, "S" | "W") {
        v = -v;
    }
    Some(v)
}

/// Parses the compact clear LRRP binary payload used by the decoder:
/// `b"LRRP"`, i32 LE latitude/longitude in 1e-7 degrees, i16 LE speed in 0.01 km/h,
/// i16 LE course in 0.01 degrees, i16 LE altitude in metres.
pub fn parse_lrrp(bytes: &[u8]) -> Option<LrrpReport> {
    if bytes.len() < 18 || &bytes[..4] != b"LRRP" {
        return None;
    }
    let lat = i32::from_le_bytes(bytes[4..8].try_into().ok()?) as f64 / 1e7;
    let lon = i32::from_le_bytes(bytes[8..12].try_into().ok()?) as f64 / 1e7;
    let speed = i16::from_le_bytes(bytes[12..14].try_into().ok()?) as f64 / 100.0;
    let course = i16::from_le_bytes(bytes[14..16].try_into().ok()?) as f64 / 100.0;
    let alt = i16::from_le_bytes(bytes[16..18].try_into().ok()?) as f64;
    Some(LrrpReport {
        at_s: 0.0,
        slot: None,
        station: Station::Bs,
        color_code: None,
        src: 0,
        dst: 0,
        latitude: lat,
        longitude: lon,
        altitude_m: Some(alt),
        speed_kmh: Some(speed),
        course_deg: Some(course),
        raw: bytes.to_vec(),
    })
}

/// Parses a simple LIP location payload from a USBD service 0 burst: latitude and longitude
/// as i32 LE in 1e-7 degrees in the first 8 payload octets.
pub fn parse_lip_location(payload: &[u8]) -> Option<(f64, f64)> {
    if payload.len() < 8 {
        return None;
    }
    let lat = i32::from_le_bytes(payload[0..4].try_into().ok()?) as f64 / 1e7;
    let lon = i32::from_le_bytes(payload[4..8].try_into().ok()?) as f64 / 1e7;
    if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
        return None;
    }
    Some((lat, lon))
}
