//! POCSAG messages and conversion of the data field to text.

use std::fmt::Write;

/// Digits of numeric messages, in the order of their codes from 0 to 15.
const NUMERIC_DIGITS: [char; 16] = [
    '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', '*', 'U', ' ', '-', ')', '(',
];

/// How to interpret the data field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ContentMode {
    /// Function 0 numeric, function 3 alphanumeric; with 1 and 2 alphanumeric if the text is
    /// all printable, numeric otherwise.
    #[default]
    Auto,
    Numeric,
    Alpha,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Content {
    /// Address only: call without text.
    Tone,
    Numeric(String),
    Alpha(String),
}

/// A received message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    /// 21-bit address (RIC): 18 from the address word, 3 from the frame.
    pub address: u32,
    /// Function bits, from 0 to 3.
    pub function: u8,
    /// Data field bits, 20 per message word, in transmission order.
    pub data: Vec<bool>,
    /// Bits corrected by the BCH code in the message words.
    pub corrected_bits: u32,
    /// Message words that cannot be corrected: their content is the one received.
    pub bad_codewords: u32,
}

impl Message {
    pub fn content(&self, mode: ContentMode) -> Content {
        if self.data.is_empty() {
            return Content::Tone;
        }
        let alpha = || Content::Alpha(alpha_text(&self.data));
        let numeric = || Content::Numeric(numeric_text(&self.data));
        match mode {
            ContentMode::Numeric => numeric(),
            ContentMode::Alpha => alpha(),
            ContentMode::Auto => match self.function {
                0 => numeric(),
                3 => alpha(),
                _ if alpha_is_printable(&self.data) => alpha(),
                _ => numeric(),
            },
        }
    }
}

fn chars(data: &[bool], width: usize) -> impl Iterator<Item = u8> + '_ {
    data.chunks_exact(width).map(|c| {
        c.iter()
            .enumerate()
            .fold(0u8, |acc, (i, b)| acc | u8::from(*b) << i)
    })
}

/// Removes the trailing fill and the terminators (NUL, ETX, EOT).
fn trimmed(data: &[bool]) -> Vec<u8> {
    let mut bytes: Vec<u8> = chars(data, 7).collect();
    while bytes
        .last()
        .is_some_and(|b| matches!(b, 0x00 | 0x03 | 0x04))
    {
        bytes.pop();
    }
    bytes
}

fn alpha_is_printable(data: &[bool]) -> bool {
    trimmed(data)
        .iter()
        .all(|b| (0x20..0x7F).contains(b) || matches!(b, b'\n' | b'\r'))
}

/// Alphanumeric text: 7-bit ASCII, each character from the least significant bit. The
/// control characters become `<XX>`.
pub fn alpha_text(data: &[bool]) -> String {
    let mut text = String::new();
    for b in trimmed(data) {
        if (0x20..0x7F).contains(&b) {
            text.push(char::from(b));
        } else {
            write!(text, "<{b:02X}>").expect("writing to a String");
        }
    }
    text
}

/// Numeric text: four bits per digit, from the least significant; trailing spaces removed.
pub fn numeric_text(data: &[bool]) -> String {
    let text: String = chars(data, 4)
        .map(|code| NUMERIC_DIGITS[usize::from(code)])
        .collect();
    text.trim_end().to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(s: &str) -> Vec<bool> {
        s.chars().map(|c| c == '1').collect()
    }

    #[test]
    fn decodes_numeric_digits() {
        // 1, 2, then three fill spaces.
        assert_eq!(numeric_text(&bits("10000100001100110011")), "12");
        assert_eq!(numeric_text(&bits("01011101")), "*U");
    }

    #[test]
    fn decodes_alpha_and_strips_terminators() {
        // 'A', ETX, zeros.
        assert_eq!(alpha_text(&bits("10000011100000000000")), "A");
        // 'A', BEL: the control stays visible.
        assert_eq!(alpha_text(&bits("10000011110000")), "A<07>");
    }

    #[test]
    fn auto_mode_follows_the_function_bits() {
        let mut m = Message {
            address: 1,
            function: 0,
            data: bits("10000011100000000000"),
            corrected_bits: 0,
            bad_codewords: 0,
        };
        assert!(matches!(m.content(ContentMode::Auto), Content::Numeric(_)));
        m.function = 3;
        assert_eq!(m.content(ContentMode::Auto), Content::Alpha("A".into()));
        m.function = 1;
        assert_eq!(m.content(ContentMode::Auto), Content::Alpha("A".into()));
        m.data.clear();
        assert_eq!(m.content(ContentMode::Alpha), Content::Tone);
    }
}
