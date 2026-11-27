//! AX.25 frame: addresses, control, PID and information field.

use std::fmt;

use super::{CONTROL_UI, PID_NO_LAYER3};

/// Maximum addresses: destination, source and eight digipeaters.
const MAX_ADDRESSES: usize = 10;
/// Length of an encoded address.
const ADDRESS_BYTES: usize = 7;

/// Callsign with SSID. For a digipeater `repeated` says whether the packet has already gone
/// through it (the H bit, written as an asterisk).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Address {
    pub call: String,
    pub ssid: u8,
    pub repeated: bool,
}

impl fmt::Display for Address {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.call)?;
        if self.ssid > 0 {
            write!(f, "-{}", self.ssid)?;
        }
        if self.repeated {
            f.write_str("*")?;
        }
        Ok(())
    }
}

impl Address {
    /// Decodes seven bytes: six characters shifted left by one bit and the SSID.
    fn parse(bytes: &[u8]) -> Option<(Address, bool)> {
        let mut call = String::new();
        for &b in &bytes[..6] {
            let c = b >> 1;
            if b & 1 == 1 || !(c.is_ascii_uppercase() || c.is_ascii_digit() || c == b' ') {
                return None;
            }
            call.push(char::from(c));
        }
        let call = call.trim_end().to_string();
        if call.is_empty() || call.contains(' ') {
            return None;
        }
        let last = bytes[6];
        Some((
            Address {
                call,
                ssid: last >> 1 & 0x0F,
                repeated: last & 0x80 != 0,
            },
            last & 1 == 1,
        ))
    }
}

/// An AX.25 frame, without FCS.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub dest: Address,
    pub source: Address,
    /// Digipeaters, in path order.
    pub via: Vec<Address>,
    pub control: u8,
    /// Present in I and UI frames.
    pub pid: Option<u8>,
    pub info: Vec<u8>,
}

impl Frame {
    /// Parses the bytes of a frame (without FCS); `None` if the addresses are not valid.
    pub fn parse(bytes: &[u8]) -> Option<Frame> {
        let mut addresses = Vec::new();
        let mut pos = 0;
        loop {
            let chunk = bytes.get(pos..pos + ADDRESS_BYTES)?;
            let (address, last) = Address::parse(chunk)?;
            addresses.push(address);
            pos += ADDRESS_BYTES;
            if last {
                break;
            }
            if addresses.len() == MAX_ADDRESSES {
                return None;
            }
        }
        if addresses.len() < 2 {
            return None;
        }
        let control = *bytes.get(pos)?;
        pos += 1;
        // I frames (bit 0 clear) and UI frames carry the PID; the other control frames do not.
        let has_pid = control & 1 == 0 || control & 0xEF == CONTROL_UI;
        let pid = if has_pid {
            let pid = *bytes.get(pos)?;
            pos += 1;
            Some(pid)
        } else {
            None
        };
        let mut addresses = addresses.into_iter();
        // In the first two addresses the same bit is command/response, not "already repeated".
        let mut dest = addresses.next()?;
        let mut source = addresses.next()?;
        dest.repeated = false;
        source.repeated = false;
        Some(Frame {
            dest,
            source,
            via: addresses.collect(),
            control,
            pid,
            info: bytes[pos..].to_vec(),
        })
    }

    /// UI frames with PID 0xF0: those that carry APRS.
    pub fn is_aprs(&self) -> bool {
        self.control & 0xEF == CONTROL_UI && self.pid == Some(PID_NO_LAYER3)
    }

    /// `SOURCE>DESTINATION,DIGI1,DIGI2*`
    pub fn header(&self) -> String {
        let mut text = format!("{}>{}", self.source, self.dest);
        for v in &self.via {
            text.push(',');
            text.push_str(&v.to_string());
        }
        text
    }

    /// Information field as text (non-UTF-8 bytes become `�`).
    pub fn info_text(&self) -> String {
        String::from_utf8_lossy(&self.info).into_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn address(call: &str, ssid: u8, flags: u8, last: bool) -> Vec<u8> {
        let mut b: Vec<u8> = format!("{call:<6}").bytes().map(|c| c << 1).collect();
        b.push(0x60 | flags | ssid << 1 | u8::from(last));
        b
    }

    fn frame(via: &[(&str, u8, bool)], info: &[u8]) -> Vec<u8> {
        let mut f = address("APRS", 0, 0x80, false);
        f.extend(address("IW1ABC", 9, 0, via.is_empty()));
        for (i, (call, ssid, h)) in via.iter().enumerate() {
            f.extend(address(
                call,
                *ssid,
                if *h { 0x80 } else { 0 },
                i + 1 == via.len(),
            ));
        }
        f.extend([CONTROL_UI, PID_NO_LAYER3]);
        f.extend_from_slice(info);
        f
    }

    #[test]
    fn parses_addresses_path_and_info() {
        let bytes = frame(
            &[("WIDE1", 1, true), ("WIDE2", 1, false)],
            b"!4448.24N/01019.92E>x",
        );
        let f = Frame::parse(&bytes).unwrap();
        assert_eq!(f.header(), "IW1ABC-9>APRS,WIDE1-1*,WIDE2-1");
        assert!(f.is_aprs());
        assert_eq!(f.info_text(), "!4448.24N/01019.92E>x");
        assert_eq!(f.source.ssid, 9);
        assert!(f.via[0].repeated && !f.via[1].repeated);
    }

    #[test]
    fn a_frame_without_path_and_with_ssid_zero_prints_plainly() {
        let f = Frame::parse(&frame(&[], b">stato")).unwrap();
        assert_eq!(f.header(), "IW1ABC-9>APRS");
    }

    #[test]
    fn rejects_garbage() {
        // Characters not allowed in the callsign.
        let mut bad = frame(&[], b"x");
        bad[0] = 0x01;
        assert!(Frame::parse(&bad).is_none());
        // Never the end-of-addresses bit: nine addresses plus the control byte are not enough.
        let endless: Vec<u8> = (0..12)
            .flat_map(|_| address("AAAAAA", 0, 0, false))
            .collect();
        assert!(Frame::parse(&endless).is_none());
        assert!(Frame::parse(&[]).is_none());
        assert!(Frame::parse(&bad[..10]).is_none());
    }

    #[test]
    fn non_ui_frames_are_not_aprs() {
        let mut bytes = frame(&[], b"");
        let control = bytes.len() - 2;
        bytes[control] = 0x3F; // SABM: no PID
        bytes.truncate(control + 1);
        let f = Frame::parse(&bytes).unwrap();
        assert_eq!(f.pid, None);
        assert!(!f.is_aprs());
    }
}
