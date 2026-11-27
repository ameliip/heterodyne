//! Recognized devices: pulse coding and bit reading, with the rules of the
//! corresponding rtl_433 decoders (same model and field names, to compare them).

use std::fmt::Write;

use super::bits::{BitRows, Coding, crc8};

/// Value of a reading field.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Int(i64),
    Float(f64),
    Text(String),
}

/// What a sensor transmitted: model and fields with the rtl_433 names (`id`,
/// `channel`, `battery_ok`, `temperature_C`, `humidity`, `button`, `test`, `subtype`,
/// `cmd`, `tristate`, `mic`).
#[derive(Debug, Clone, PartialEq)]
pub struct Reading {
    pub model: &'static str,
    pub fields: Vec<(&'static str, Value)>,
}

impl Reading {
    pub fn get(&self, key: &str) -> Option<&Value> {
        self.fields.iter().find(|(k, _)| *k == key).map(|(_, v)| v)
    }

    /// Fields on one line: `id 23  channel 1  battery ok  21.3 °C  45 %`.
    pub fn summary(&self) -> String {
        let mut parts = Vec::new();
        for (key, value) in &self.fields {
            let text = match (*key, value) {
                ("id", Value::Int(v)) => format!("id {v}"),
                ("channel", Value::Int(v)) => format!("channel {v}"),
                ("battery_ok", Value::Int(v)) => {
                    if *v != 0 { "battery ok" } else { "battery low" }.to_string()
                }
                ("temperature_C", Value::Float(v)) => format!("{v:.1} °C"),
                ("humidity", Value::Int(v)) => format!("{v} %"),
                ("button", Value::Int(v)) => {
                    if *v == 0 {
                        continue;
                    }
                    "button".to_string()
                }
                ("test", Value::Int(_)) => "test".to_string(),
                ("subtype", Value::Int(v)) => format!("type {v}"),
                ("cmd", Value::Int(v)) => format!("command {v}"),
                ("tristate", Value::Text(t)) => format!("tri {t}"),
                ("mic", Value::Text(t)) => t.clone(),
                (k, Value::Int(v)) => format!("{k} {v}"),
                (k, Value::Float(v)) => format!("{k} {v}"),
                (k, Value::Text(v)) => format!("{k} {v}"),
            };
            parts.push(text);
        }
        parts.join("  ")
    }
}

/// A device: name, priority (as in rtl_433: priority 0 devices are tried first, and
/// those at 10 only if none of the former read the transmission), coding and decode.
pub struct Device {
    pub name: &'static str,
    pub priority: u8,
    pub coding: Coding,
    pub decode: fn(&BitRows) -> Option<Reading>,
}

/// Devices decoded, in the order of the rtl_433 protocols (2, 3, 19, 30).
pub const DEVICES: &[Device] = &[
    Device {
        name: "Rubicson, TFA 30.3197, InFactory PT-310",
        priority: 0,
        coding: Coding::Ppm {
            short: 1000.0,
            long: 2000.0,
            gap: 3000.0,
            reset: 4800.0,
        },
        decode: rubicson,
    },
    Device {
        name: "Prologue, FreeTec NC-7104, NC-7159-675",
        priority: 10,
        coding: Coding::Ppm {
            short: 2000.0,
            long: 4000.0,
            gap: 7000.0,
            reset: 10_000.0,
        },
        decode: prologue,
    },
    Device {
        name: "Nexus, FreeTec NC-7345, NX-3980, Solight TE82S, TFA 30.3209",
        priority: 10,
        coding: Coding::Ppm {
            short: 1000.0,
            long: 2000.0,
            gap: 3000.0,
            reset: 5000.0,
        },
        decode: nexus,
    },
    Device {
        name: "Generic remotes PT2262, SC2262, EV1527",
        priority: 0,
        coding: Coding::Pwm {
            short: 464.0,
            long: 1404.0,
            gap: None,
            reset: 1800.0,
            tolerance: Some(200.0),
        },
        decode: generic_remote,
    },
];

/// The first five bytes of a row (with trailing zeros if it is shorter).
fn five_bytes(bits: &BitRows, row: usize) -> [u8; 5] {
    let mut b = [0u8; 5];
    for (d, s) in b.iter_mut().zip(bits.bytes(row)) {
        *d = s;
    }
    b
}

/// 12-bit signed temperature in tenths of a degree, from the high bits of `hi` (four) and
/// from `lo` (eight).
fn temperature_12(hi: u8, lo: u8) -> f64 {
    let raw = ((u16::from(hi & 0x0f) << 12) | (u16::from(lo) << 4)) as i16 >> 4;
    f64::from(raw) * 0.1
}

fn int(v: impl Into<i64>) -> Value {
    Value::Int(v.into())
}

/// The constant nibble and the last byte as the Rubicson CRC uses them (and the check
/// against false Nexus): `[b0, b1, b2, b3 & F0, low nibble of b3 + high nibble of b4]`.
fn rubicson_crc(b: &[u8; 5]) -> u8 {
    let tmp = [
        b[0],
        b[1],
        b[2],
        b[3] & 0xf0,
        (b[3] & 0x0f) << 4 | b[4] >> 4,
    ];
    crc8(&tmp, 0x31, 0x6c)
}

/// Rubicson, TFA 30.3197, InFactory PT-310: 36 PPM bits repeated 12 times, with CRC-8.
/// `[id 8] [battery 1, 0, channel 2] [temperature 12] [F] [CRC 8]`.
pub fn rubicson(bits: &BitRows) -> Option<Reading> {
    let r = bits.find_repeated_row(3, 36)?;
    let len = bits.rows()[r].len();
    if !(36..=38).contains(&len) {
        return None;
    }
    let b = five_bytes(bits, r);
    if b[3] & 0xf0 != 0xf0 || rubicson_crc(&b) != 0 {
        return None;
    }
    Some(Reading {
        model: "Rubicson-Temperature",
        fields: vec![
            ("id", int(b[0])),
            ("channel", int(((b[1] & 0x30) >> 4) + 1)),
            ("battery_ok", int(u8::from(b[1] & 0x80 != 0))),
            ("temperature_C", Value::Float(temperature_12(b[1], b[2]))),
            ("mic", Value::Text("CRC".into())),
        ],
    })
}

/// Prologue, FreeTec NC-7104: 36 PPM bits repeated 7 times, without a check.
/// `[type 4] [id 8] [battery, button, channel 2] [temperature 12] [humidity 8]`.
pub fn prologue(bits: &BitRows) -> Option<Reading> {
    // Alecto/Auriol have 8 sync bits at the head: they are not Prologue.
    let first = bits.rows().first().map_or(0, Vec::len);
    if first != 0 && first <= 8 {
        return None;
    }
    let r = bits.find_repeated_row(4, 36)?;
    if bits.rows()[r].len() > 37 {
        return None;
    }
    let b = five_bytes(bits, r);
    let kind = b[0] >> 4;
    if kind != 9 && kind != 5 {
        return None;
    }
    let raw = ((u16::from(b[2]) << 8) | u16::from(b[3] & 0xf0)) as i16 >> 4;
    let humidity = ((b[3] & 0x0f) << 4) | (b[4] >> 4);
    let mut fields = vec![
        ("subtype", int(kind)),
        ("id", int(((b[0] & 0x0f) << 4) | (b[1] >> 4))),
        ("channel", int((b[1] & 0x03) + 1)),
        ("battery_ok", int(u8::from(b[1] & 0x08 != 0))),
        ("temperature_C", Value::Float(f64::from(raw) * 0.1)),
    ];
    if humidity != 0xcc {
        fields.push(("humidity", int(humidity)));
    }
    fields.push(("button", int((b[1] & 0x04) >> 2)));
    Some(Reading {
        model: "Prologue-TH",
        fields,
    })
}

/// Nexus, FreeTec NC-7345, TFA 30.3209: 36 PPM bits repeated 12 times, without a check.
/// `[id 8] [battery, test, channel 2] [temperature 12] [F] [humidity 8]`.
pub fn nexus(bits: &BitRows) -> Option<Reading> {
    let r = bits.find_repeated_row(3, 36)?;
    if bits.rows()[r].len() > 37 {
        return None;
    }
    let b = five_bytes(bits, r);
    if b[3] & 0xf0 != 0xf0 {
        return None;
    }
    if (b[0] == 0 && b[2] == 0 && b[3] == 0) || (b[0] == 0xff && b[2] == 0xff && b[3] == 0xff) {
        return None;
    }
    if b[1] & 0x30 == 0x30 {
        return None;
    }
    // Same format as the Rubicson, where the last byte is a CRC: if it checks out, it is one.
    if rubicson_crc(&b) == 0 {
        return None;
    }
    let humidity = ((b[3] & 0x0f) << 4) | (b[4] >> 4);
    if humidity > 100 {
        return None;
    }
    let mut fields = vec![
        ("id", int(b[0])),
        ("channel", int(((b[1] & 0x30) >> 4) + 1)),
        ("battery_ok", int(u8::from(b[1] & 0x80 != 0))),
        ("temperature_C", Value::Float(temperature_12(b[1], b[2]))),
    ];
    if humidity != 0 {
        fields.push(("humidity", int(humidity)));
    }
    if b[1] & 0x40 != 0 {
        fields.push(("test", int(1)));
    }
    Some(Reading {
        model: if humidity == 0 { "Nexus-T" } else { "Nexus-TH" },
        fields,
    })
}

/// PT2262/SC2262/EV1527 remotes: 24 PWM bits and a short sync pulse
/// (long pulse = 1). Only the first row is read, as in rtl_433.
pub fn generic_remote(bits: &BitRows) -> Option<Reading> {
    let row = bits.rows().first()?;
    if row.len() != 25 {
        return None;
    }
    let raw = bits.bytes(0);
    let b = [!raw[0], !raw[1], !raw[2], raw[3]];
    if b[3] & 0x80 == 0 || (b[0] == 0 && b[1] == 0) || b[2] == 0 {
        return None;
    }
    let full = u32::from(b[0]) << 16 | u32::from(b[1]) << 8 | u32::from(b[2]);
    let mut tristate = String::new();
    for i in (0..=22).rev().step_by(2) {
        tristate.push(match (full >> i) & 3 {
            0 => '0',
            1 => 'Z',
            2 => 'X',
            _ => '1',
        });
    }
    Some(Reading {
        model: "Generic-Remote",
        fields: vec![
            ("id", int(u16::from(b[0]) << 8 | u16::from(b[1]))),
            ("cmd", int(b[2])),
            ("tristate", Value::Text(tristate)),
        ],
    })
}

/// Bit rows in hexadecimal, for the test prints: `{36}5e811ef19 {36}...`.
pub fn rows_hex(bits: &BitRows) -> String {
    let mut out = String::new();
    for (i, row) in bits.rows().iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        let _ = write!(out, "{{{}}}", row.len());
        let bytes = bits.bytes(i);
        let nibbles = row.len().div_ceil(4);
        for k in 0..nibbles {
            let byte = bytes[k / 2];
            let nib = if k % 2 == 0 { byte >> 4 } else { byte & 0x0f };
            let _ = write!(out, "{nib:x}");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rows from hexadecimal, as rtl_433 prints them: `{36}5e811ef19`.
    fn rows(text: &str) -> BitRows {
        let rows = text
            .split_whitespace()
            .map(|r| {
                let (len, hex) = r[1..].split_once('}').unwrap();
                let len: usize = len.parse().unwrap();
                let bits: Vec<bool> = hex
                    .chars()
                    .flat_map(|c| {
                        let v = c.to_digit(16).unwrap();
                        (0..4).rev().map(move |i| v >> i & 1 == 1)
                    })
                    .collect();
                bits[..len].to_vec()
            })
            .collect();
        BitRows::from_rows(rows)
    }

    fn repeat(row: &str, n: usize) -> String {
        std::iter::once("{0}0")
            .chain(std::iter::repeat_n(row, n))
            .collect::<Vec<_>>()
            .join(" ")
    }

    // The expected values are those rtl_433 gives on the real rtl_433_tests recordings.

    #[test]
    fn nexus_from_a_real_recording() {
        // nexus/03/g058: rows from the rtl_433 analyzer.
        let r = nexus(&rows(&repeat("{36}5e811ef19", 12))).unwrap();
        assert_eq!(r.model, "Nexus-TH");
        assert_eq!(r.get("id"), Some(&Value::Int(94)));
        assert_eq!(r.get("channel"), Some(&Value::Int(1)));
        assert_eq!(r.get("battery_ok"), Some(&Value::Int(1)));
        assert_eq!(r.get("temperature_C"), Some(&Value::Float(28.6)));
        assert_eq!(r.get("humidity"), Some(&Value::Int(25)));
        assert_eq!(r.summary(), "id 94  channel 1  battery ok  28.6 °C  25 %");
    }

    #[test]
    fn prologue_from_a_real_recording() {
        let text = format!("{} {{36}}9d510ed00", repeat("{37}9d510ed008", 6));
        let r = prologue(&rows(&text)).unwrap();
        assert_eq!(r.model, "Prologue-TH");
        assert_eq!(
            r.summary(),
            "type 9  id 213  channel 2  battery low  23.7 °C  0 %",
        );
        // Three repetitions are not enough.
        assert!(prologue(&rows(&repeat("{37}9d510ed008", 3))).is_none());
    }

    #[test]
    fn rubicson_checks_the_crc_and_nexus_leaves_it_alone() {
        // Built like the encoder: id 75, channel 1, battery ok, 26.8 °C.
        let mut b = [75u8, 0x81, 0x0c, 0xf0, 0x00];
        let c = crc8(&b[..4], 0x31, 0x6c);
        b[3] |= c >> 4;
        b[4] = c << 4;
        let hex: String = b.iter().map(|x| format!("{x:02x}")).collect();
        let text = repeat(&format!("{{36}}{}", &hex[..9]), 12);
        let r = rubicson(&rows(&text)).unwrap();
        assert_eq!(r.summary(), "id 75  channel 1  battery ok  26.8 °C  CRC");
        assert!(nexus(&rows(&text)).is_none());
        // One wrong bit: the CRC does not check out.
        let mut wrong = b;
        wrong[2] ^= 0x01;
        let hex: String = wrong.iter().map(|x| format!("{x:02x}")).collect();
        assert!(rubicson(&rows(&repeat(&format!("{{36}}{}", &hex[..9]), 12))).is_none());
    }

    #[test]
    fn generic_remote_from_a_real_recording() {
        // generic_remote/01/gfile001: rtl_433 reads id 5069, command 192.
        let r = generic_remote(&rows("{25}ec323f8")).unwrap();
        assert_eq!(r.summary(), "id 5069  command 192  tri 0Z01101Z1000");
        assert!(generic_remote(&rows("{24}ec323f")).is_none());
        // The last bit (the sync pulse) must be short.
        assert!(generic_remote(&rows("{25}ec323f0")).is_none());
    }

    #[test]
    fn rows_print_like_rtl_433() {
        assert_eq!(rows_hex(&rows("{0}0 {36}5e811ef19")), "{0} {36}5e811ef19");
    }
}
