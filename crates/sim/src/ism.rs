//! ISM sensor encoder in OOK: from the values of a message to the transmitted pulses.
//!
//! Written from the protocol descriptions and the real rtl_433_tests recordings, not
//! from the decoder: the timings are those measured on real devices.

use serde::{Deserialize, Serialize};

/// A message of an ISM sensor: all the repetitions of a transmission.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "device", rename_all = "lowercase", deny_unknown_fields)]
pub enum IsmMessage {
    /// Nexus, FreeTec NC-7345, TFA 30.3209: temperature and optional humidity (0 = absent).
    Nexus {
        id: u8,
        channel: u8,
        #[serde(default = "yes")]
        battery_ok: bool,
        temperature_c: f64,
        #[serde(default)]
        humidity: u8,
        #[serde(default, skip_serializing_if = "is_false")]
        test: bool,
        #[serde(default = "twelve")]
        repeats: u32,
    },
    /// Prologue, FreeTec NC-7104: type 9 or 5; humidity absent = 0xCC.
    Prologue {
        #[serde(default = "nine")]
        subtype: u8,
        id: u8,
        channel: u8,
        #[serde(default = "yes")]
        battery_ok: bool,
        #[serde(default, skip_serializing_if = "is_false")]
        button: bool,
        temperature_c: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        humidity: Option<u8>,
        #[serde(default = "seven")]
        repeats: u32,
    },
    /// Rubicson, TFA 30.3197: temperature with CRC-8.
    Rubicson {
        id: u8,
        channel: u8,
        #[serde(default = "yes")]
        battery_ok: bool,
        temperature_c: f64,
        #[serde(default = "twelve")]
        repeats: u32,
    },
    /// EV1527 remote (24 bits: address and buttons): `id` are the first 16 bits, `cmd` the
    /// last 8, as rtl_433 reads them.
    Remote {
        id: u16,
        cmd: u8,
        #[serde(default = "eight")]
        repeats: u32,
    },
}

fn yes() -> bool {
    true
}
fn is_false(v: &bool) -> bool {
    !*v
}
fn seven() -> u32 {
    7
}
fn eight() -> u32 {
    8
}
fn nine() -> u8 {
    9
}
fn twelve() -> u32 {
    12
}

/// Pulse and the gap that follows it, in microseconds.
pub type Pulse = (f64, f64);

/// Gap after the last pulse of a transmission, before the next one.
pub const ISM_TAIL_US: f64 = 25_000.0;

/// Temperature in tenths of a degree on 12 bits in two's complement.
fn temp12(t: f64) -> u16 {
    ((t * 10.0).round() as i16 as u16) & 0x0fff
}

/// CRC-8 (polynomial 0x31) written here without depending on the decoder.
fn crc8_31(data: &[u8], init: u8) -> u8 {
    let mut crc = init;
    for &byte in data {
        for i in (0..8).rev() {
            let top = (crc >> 7) ^ ((byte >> i) & 1);
            crc <<= 1;
            if top == 1 {
                crc ^= 0x31;
            }
        }
    }
    crc
}

/// The 36 bits of a packet of nine nibbles.
fn nibbles_bits(n: [u8; 9]) -> Vec<bool> {
    n.iter()
        .flat_map(|v| (0..4).rev().map(move |i| v >> i & 1 == 1))
        .collect()
}

impl IsmMessage {
    pub fn validate(&self) -> Result<(), String> {
        let temp = |t: f64| {
            if (-204.8..=204.7).contains(&t) {
                Ok(())
            } else {
                Err("temperature outside the 12 bits (from -204.8 to 204.7 °C)".to_string())
            }
        };
        match *self {
            IsmMessage::Nexus {
                channel,
                temperature_c,
                humidity,
                repeats,
                ..
            } => {
                temp(temperature_c)?;
                if !(1..=3).contains(&channel) {
                    return Err("the channel of a Nexus goes from 1 to 3".into());
                }
                if humidity > 100 {
                    return Err("humidity over 100 %".into());
                }
                if repeats < 3 {
                    return Err("at least 3 repetitions are needed".into());
                }
            }
            IsmMessage::Prologue {
                subtype,
                channel,
                temperature_c,
                humidity,
                repeats,
                ..
            } => {
                temp(temperature_c)?;
                if subtype != 9 && subtype != 5 {
                    return Err("the type of a Prologue is 9 or 5".into());
                }
                if !(1..=4).contains(&channel) {
                    return Err("the channel of a Prologue goes from 1 to 4".into());
                }
                if humidity == Some(0xcc) {
                    return Err("humidity 0xCC means absent: it is omitted".into());
                }
                if repeats < 4 {
                    return Err("at least 4 repetitions are needed".into());
                }
            }
            IsmMessage::Rubicson {
                channel,
                temperature_c,
                repeats,
                ..
            } => {
                temp(temperature_c)?;
                if !(1..=4).contains(&channel) {
                    return Err("the channel of a Rubicson goes from 1 to 4".into());
                }
                if repeats < 3 {
                    return Err("at least 3 repetitions are needed".into());
                }
            }
            IsmMessage::Remote { id, cmd, repeats } => {
                if id == 0 || cmd == 0 {
                    return Err("address and command cannot be zero".into());
                }
                if repeats == 0 {
                    return Err("at least one repetition is needed".into());
                }
            }
        }
        Ok(())
    }

    /// The 36 bits (or 24 for remotes) of a packet.
    pub fn packet_bits(&self) -> Vec<bool> {
        match *self {
            IsmMessage::Nexus {
                id,
                channel,
                battery_ok,
                temperature_c,
                humidity,
                test,
                ..
            } => {
                let t = temp12(temperature_c);
                let flags = u8::from(battery_ok) << 3 | u8::from(test) << 2 | (channel - 1);
                nibbles_bits([
                    id >> 4,
                    id & 15,
                    flags,
                    (t >> 8) as u8,
                    (t >> 4) as u8 & 15,
                    t as u8 & 15,
                    0xf,
                    humidity >> 4,
                    humidity & 15,
                ])
            }
            IsmMessage::Prologue {
                subtype,
                id,
                channel,
                battery_ok,
                button,
                temperature_c,
                humidity,
                ..
            } => {
                let t = temp12(temperature_c);
                let h = humidity.unwrap_or(0xcc);
                let flags = u8::from(battery_ok) << 3 | u8::from(button) << 2 | (channel - 1);
                nibbles_bits([
                    subtype,
                    id >> 4,
                    id & 15,
                    flags,
                    (t >> 8) as u8,
                    (t >> 4) as u8 & 15,
                    t as u8 & 15,
                    h >> 4,
                    h & 15,
                ])
            }
            IsmMessage::Rubicson {
                id,
                channel,
                battery_ok,
                temperature_c,
                ..
            } => {
                let t = temp12(temperature_c);
                let b1 = u8::from(battery_ok) << 7 | (channel - 1) << 4 | (t >> 8) as u8;
                let b2 = t as u8;
                let crc = crc8_31(&[id, b1, b2, 0xf0], 0x6c);
                nibbles_bits([
                    id >> 4,
                    id & 15,
                    b1 >> 4,
                    b1 & 15,
                    b2 >> 4,
                    b2 & 15,
                    0xf,
                    crc >> 4,
                    crc & 15,
                ])
            }
            IsmMessage::Remote { id, cmd, .. } => {
                let v = u32::from(id) << 8 | u32::from(cmd);
                (0..24).rev().map(|i| v >> i & 1 == 1).collect()
            }
        }
    }

    /// Pulses and gaps of the whole transmission, at the nominal timings; the last gap is
    /// [`ISM_TAIL_US`].
    pub fn pulses(&self) -> Vec<Pulse> {
        let bits = self.packet_bits();
        let mut out = Vec::new();
        match *self {
            // PPM: 500 µs pulses, the bit in the gap. A pulse with the sync gap
            // at the head and after each packet; the Prologue have in addition a 0 bit
            // at the end of each packet except the last, as the real devices do.
            IsmMessage::Nexus { repeats, .. }
            | IsmMessage::Rubicson { repeats, .. }
            | IsmMessage::Prologue { repeats, .. } => {
                let (zero, one, sync, trailing) = match self {
                    IsmMessage::Nexus { .. } => (960.0, 1930.0, 3880.0, false),
                    IsmMessage::Rubicson { .. } => (970.0, 1940.0, 3900.0, false),
                    _ => (1940.0, 3860.0, 8660.0, true),
                };
                out.push((500.0, sync));
                for k in 0..repeats {
                    for &b in &bits {
                        out.push((500.0, if b { one } else { zero }));
                    }
                    let last = k + 1 == repeats;
                    if trailing && !last {
                        out.push((500.0, zero));
                    }
                    out.push((500.0, if last { ISM_TAIL_US } else { sync }));
                }
            }
            // EV1527 PWM: 0 = 1+3 units, 1 = 3+1, then a short sync pulse and
            // 31 units of gap. The unit depends on the oscillator resistor: here 470 µs,
            // like the remotes rtl_433 reads (with 350 µs, common ones, it does not read them).
            IsmMessage::Remote { repeats, .. } => {
                const U: f64 = 470.0;
                for k in 0..repeats {
                    for &b in &bits {
                        out.push(if b { (3.0 * U, U) } else { (U, 3.0 * U) });
                    }
                    let last = k + 1 == repeats;
                    out.push((U, if last { ISM_TAIL_US } else { 31.0 * U }));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(bits: &[bool]) -> String {
        bits.chunks(4)
            .map(|c| {
                let v = c.iter().fold(0u32, |a, b| a << 1 | u32::from(*b)) << (4 - c.len());
                char::from_digit(v, 16).unwrap()
            })
            .collect()
    }

    #[test]
    fn packets_match_real_recordings() {
        // The rows that rtl_433 reads from the real rtl_433_tests recordings.
        let nexus = IsmMessage::Nexus {
            id: 94,
            channel: 1,
            battery_ok: true,
            temperature_c: 28.6,
            humidity: 25,
            test: false,
            repeats: 12,
        };
        assert_eq!(hex(&nexus.packet_bits()), "5e811ef19");
        let prologue = IsmMessage::Prologue {
            subtype: 9,
            id: 213,
            channel: 2,
            battery_ok: false,
            button: false,
            temperature_c: 23.7,
            humidity: Some(0),
            repeats: 7,
        };
        assert_eq!(hex(&prologue.packet_bits()), "9d510ed00");
        let remote = IsmMessage::Remote {
            id: 5069,
            cmd: 192,
            repeats: 3,
        };
        assert_eq!(hex(&remote.packet_bits()), "13cdc0");
    }

    #[test]
    fn rubicson_crc_and_timing() {
        let m = IsmMessage::Rubicson {
            id: 75,
            channel: 1,
            battery_ok: true,
            temperature_c: -1.7,
            repeats: 12,
        };
        let bits = m.packet_bits();
        assert_eq!(bits.len(), 36);
        // With the CRC at the end the remainder is zero.
        let b: Vec<u8> = bits
            .chunks(8)
            .map(|c| c.iter().fold(0u8, |a, b| a << 1 | u8::from(*b)) << (8 - c.len()))
            .collect();
        let tmp = [
            b[0],
            b[1],
            b[2],
            b[3] & 0xf0,
            (b[3] & 0x0f) << 4 | b[4] >> 4,
        ];
        assert_eq!(crc8_31(&tmp, 0x6c), 0);
        let p = m.pulses();
        assert_eq!(p.len(), 1 + 12 * 37);
        assert_eq!(p.last().unwrap().1, ISM_TAIL_US);
        let r = IsmMessage::Remote {
            id: 1,
            cmd: 2,
            repeats: 4,
        };
        assert_eq!(r.pulses().len(), 4 * 25);
    }

    #[test]
    fn validation() {
        let bad = IsmMessage::Nexus {
            id: 1,
            channel: 4,
            battery_ok: true,
            temperature_c: 20.0,
            humidity: 0,
            test: false,
            repeats: 12,
        };
        assert!(bad.validate().is_err());
        let toml = "device = \"remote\"\nid = 4660\ncmd = 90\n";
        let m: IsmMessage = toml::from_str(toml).unwrap();
        assert_eq!(
            m,
            IsmMessage::Remote {
                id: 4660,
                cmd: 90,
                repeats: 8
            }
        );
        assert!(m.validate().is_ok());
    }
}
