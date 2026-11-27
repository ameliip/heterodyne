//! Fields of an ACARS block.

use std::fmt;

use super::decoder::{Block, MIN_BLOCK};

const STX: u8 = 0x02;
const ETX: u8 = 0x03;
const ETB: u8 = 0x17;
const NAK: u8 = 0x15;
const DEL: u8 = 0x7F;

/// An ACARS message (one block).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    /// Mode: `2` for category A, a letter for category B.
    pub mode: char,
    /// Aircraft registration, without the leading padding dots.
    pub reg: String,
    /// Acknowledgement; `None` for NAK.
    pub ack: Option<char>,
    /// Two-character label (`_d` for the "_DEL" of empty messages).
    pub label: String,
    pub block_id: char,
    /// Message number and flight, only in downlinks with text.
    pub msg_no: String,
    pub flight: String,
    /// Text, with any control characters (line breaks included).
    pub text: String,
    /// The block ends with ETB: more blocks of the same message follow.
    pub etb: bool,
    pub corrected_bits: u32,
}

fn char_of(c: u8) -> char {
    char::from(c & 0x7F)
}

impl Message {
    /// Reads the fields of a block (7-bit characters, from the mode to the ETX or ETB).
    pub fn parse(block: &Block) -> Option<Message> {
        let t = &block.text;
        if t.len() < MIN_BLOCK {
            return None;
        }
        let reg: String = t[1..8]
            .iter()
            .map(|c| char_of(*c))
            .skip_while(|c| *c == '.')
            .collect();
        let ack = (t[8] != NAK).then(|| char_of(t[8]));
        let second = if t[10] == DEL { 'd' } else { char_of(t[10]) };
        let label: String = [char_of(t[9]), second].iter().collect();
        let block_id = char_of(t[11]);
        let last = t.len() - 1;
        let etb = t[last] == ETB;
        let mut msg_no = String::new();
        let mut flight = String::new();
        let mut text = String::new();
        if t[12] == STX {
            let mut k = 13;
            if block_id.is_ascii_digit() {
                let take = |k: &mut usize, n: usize| -> String {
                    let end = (*k + n).min(last);
                    let s: String = t[*k..end].iter().map(|c| char_of(*c)).collect();
                    *k = end;
                    s
                };
                msg_no = take(&mut k, 4);
                flight = take(&mut k, 6);
            }
            text = t[k.min(last)..last].iter().map(|c| char_of(*c)).collect();
        } else if t[12] != ETX {
            return None;
        }
        Some(Message {
            mode: char_of(t[0]),
            reg,
            ack,
            label,
            block_id,
            msg_no,
            flight,
            text,
            etb,
            corrected_bits: block.corrected_bits,
        })
    }

    /// From aircraft to ground (numeric block id).
    pub fn is_downlink(&self) -> bool {
        self.block_id.is_ascii_digit()
    }

    /// Single-line text: line breaks become `\n`, the other control characters `<XX>`.
    pub fn text_line(&self) -> String {
        let mut out = String::with_capacity(self.text.len());
        let mut chars = self.text.chars().peekable();
        while let Some(c) = chars.next() {
            match c {
                '\r' if chars.peek() == Some(&'\n') => {
                    chars.next();
                    out.push_str("\\n");
                }
                '\r' | '\n' => out.push_str("\\n"),
                c if (c as u32) < 0x20 || c as u32 == 0x7F => {
                    out.push_str(&format!("<{:02X}>", c as u32));
                }
                c => out.push(c),
            }
        }
        out
    }

    /// `ack` as a printable character: `!` for NAK, as in acarsdec.
    pub fn ack_char(&self) -> char {
        self.ack.unwrap_or('!')
    }
}

/// One display line: registration, flight, direction, mode, label, block id, number, text.
impl fmt::Display for Message {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let dir = if self.is_downlink() { "A>T" } else { "T>A" };
        let flight = if self.flight.is_empty() {
            "-"
        } else {
            &self.flight
        };
        write!(
            f,
            "{:<7}  {:<6}  {dir}  M{}  {}  {}  ack {}",
            self.reg,
            flight,
            self.mode,
            self.label,
            self.block_id,
            self.ack_char()
        )?;
        if !self.msg_no.is_empty() {
            write!(f, "  {}", self.msg_no)?;
        }
        if !self.text.is_empty() {
            write!(f, "  {}", self.text_line())?;
        }
        if self.etb {
            f.write_str("  [ETB]")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(text: &[u8]) -> Block {
        Block {
            text: text.to_vec(),
            corrected_bits: 0,
            missing_end: false,
        }
    }

    #[test]
    fn reads_a_downlink_with_text() {
        let m = Message::parse(&block(b"2.F-AAAA\x15H14\x02D65CAF7728#DFB\r\nX\x03")).unwrap();
        assert_eq!(m.mode, '2');
        assert_eq!(m.reg, "F-AAAA");
        assert_eq!(m.ack, None);
        assert_eq!(m.label, "H1");
        assert_eq!(m.block_id, '4');
        assert_eq!(m.msg_no, "D65C");
        assert_eq!(m.flight, "AF7728");
        assert_eq!(m.text, "#DFB\r\nX");
        assert!(!m.etb && m.is_downlink());
        assert_eq!(m.text_line(), "#DFB\\nX");
        assert_eq!(
            m.to_string(),
            "F-AAAA   AF7728  A>T  M2  H1  4  ack !  D65C  #DFB\\nX"
        );
    }

    #[test]
    fn reads_uplinks_squitters_and_etb() {
        let m = Message::parse(&block(b"2..N123A1SAA\x020EV12\x17")).unwrap();
        assert_eq!((m.reg.as_str(), m.ack), ("N123A", Some('1')));
        assert!(!m.is_downlink() && m.etb);
        assert_eq!((m.msg_no.as_str(), m.flight.as_str()), ("", ""));
        assert_eq!(m.text, "0EV12");
        let m = Message::parse(&block(b"2.LN-AAA\x15_\x7f5\x03")).unwrap();
        assert_eq!(m.label, "_d");
        assert!(m.text.is_empty() && m.flight.is_empty());
        assert_eq!(m.to_string(), "LN-AAA   -       A>T  M2  _d  5  ack !");
        // Neither STX nor ETX after the block id.
        assert!(Message::parse(&block(b"2.LN-AAA\x15H15X\x03")).is_none());
        assert!(Message::parse(&block(b"2.LN\x03")).is_none());
    }
}
