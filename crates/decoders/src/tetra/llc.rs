//! TETRA downlink LLC (ETSI EN 300 392-2, clause 21.2): the PDU type in the first 4 bits,
//! the sequence numbers and, with the FCS, the 32 check bits at the end.
//!
//! The basic link (BL-ADATA, BL-DATA, BL-UDATA, BL-ACK, with and without FCS) carries the
//! MLE PDU (TL-SDU). Of the advanced link (AL-…) only the header is read: its segments are
//! not joined.

use super::reader::Reader;

/// Minimum lengths in bits per type, as in osmo-tetra (`tetra_llc_pdu_lengths`).
const MIN_BITS: [usize; 16] = [6, 5, 4, 5, 38, 37, 36, 37, 0, 13, 17, 1, 0, 0, 0, 0];

/// Type and header of an LLC PDU (table 21.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LlcKind {
    BlAdata {
        nr: u8,
        ns: u8,
    },
    BlData {
        ns: u8,
    },
    BlUdata,
    BlAck {
        nr: u8,
    },
    AlSetup,
    /// AL-DATA or AL-FINAL (`last`).
    AlData {
        last: bool,
        ns: u8,
        ss: u8,
    },
    /// AL-UDATA or AL-UFINAL (`last`).
    AlUdata {
        last: bool,
        ns: u8,
        ss: u8,
    },
    /// AL-ACK or AL-RNR.
    AlAck {
        ack: bool,
    },
    AlReconnect,
    Supplementary,
    L2Signalling,
    AlDisc,
}

/// An LLC PDU.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Llc {
    /// Type in the first 4 bits (4 to 7 are the variants with the FCS).
    pub pdu_type: u8,
    pub kind: LlcKind,
    /// FCS result, if the PDU carries one.
    pub fcs_ok: Option<bool>,
    /// TL-SDU (MLE PDU), without the FCS; empty for the advanced link.
    pub sdu: Vec<u8>,
}

/// 32-bit FCS (CRC-32 with x³² + x²⁶ + x²³ + x²² + x¹⁶ + x¹² + x¹¹ + x¹⁰ +
/// x⁸ + x⁷ + x⁵ + x⁴ + x² + x + 1): all-ones register, from the first bit, complemented.
///
/// Below 32 bits osmo-tetra shifts the initial register (`crc <<= 32 - len`); here the
/// definition of the standard is followed for every length (the two coincide from 32 bits up).
pub fn fcs32(bits: &[u8]) -> u32 {
    let crc = bits.iter().fold(0xffff_ffffu32, |crc, &b| {
        let top = (crc >> 31) as u8 ^ (b & 1);
        let crc = crc << 1;
        if top == 1 { crc ^ 0x04c1_1db7 } else { crc }
    });
    !crc
}

impl Llc {
    /// From a TM-SDU. `None` if it is too short for its type.
    pub fn parse(bits: &[u8]) -> Option<Llc> {
        let mut r = Reader::new(bits);
        let pdu_type = r.take(4)? as u8;
        if bits.len() < MIN_BITS[usize::from(pdu_type)].max(4) {
            return None;
        }
        let with_fcs = (4..=7).contains(&pdu_type);
        let kind = match pdu_type {
            0 | 4 => {
                let nr = r.take(1)? as u8;
                let ns = r.take(1)? as u8;
                LlcKind::BlAdata { nr, ns }
            }
            1 | 5 => LlcKind::BlData {
                ns: r.take(1)? as u8,
            },
            2 | 6 => LlcKind::BlUdata,
            3 | 7 => LlcKind::BlAck {
                nr: r.take(1)? as u8,
            },
            8 => LlcKind::AlSetup,
            9 => {
                let last = r.flag()?;
                r.skip(1)?;
                let ns = r.take(3)? as u8;
                let ss = r.take(8)? as u8;
                LlcKind::AlData { last, ns, ss }
            }
            10 => {
                let last = r.flag()?;
                let ns = r.take(8)? as u8;
                let ss = r.take(8)? as u8;
                LlcKind::AlUdata { last, ns, ss }
            }
            11 => LlcKind::AlAck { ack: r.flag()? },
            12 => LlcKind::AlReconnect,
            13 => LlcKind::Supplementary,
            14 => LlcKind::L2Signalling,
            _ => LlcKind::AlDisc,
        };
        let basic = pdu_type < 8;
        let mut sdu = if basic { r.rest().to_vec() } else { Vec::new() };
        let mut fcs_ok = None;
        if with_fcs {
            let k = sdu.len() - 32;
            let fcs = sdu[k..].iter().fold(0u32, |a, &b| a << 1 | u32::from(b));
            sdu.truncate(k);
            fcs_ok = Some(fcs32(&sdu) == fcs);
        }
        Some(Llc {
            pdu_type,
            kind,
            fcs_ok,
            sdu,
        })
    }

    /// PDU name, as in the standard.
    pub fn name(&self) -> &'static str {
        match self.kind {
            LlcKind::BlAdata { .. } => "BL-ADATA",
            LlcKind::BlData { .. } => "BL-DATA",
            LlcKind::BlUdata => "BL-UDATA",
            LlcKind::BlAck { .. } => "BL-ACK",
            LlcKind::AlSetup => "AL-SETUP",
            LlcKind::AlData { last: false, .. } => "AL-DATA",
            LlcKind::AlData { last: true, .. } => "AL-FINAL",
            LlcKind::AlUdata { last: false, .. } => "AL-UDATA",
            LlcKind::AlUdata { last: true, .. } => "AL-UFINAL",
            LlcKind::AlAck { ack: true } => "AL-ACK",
            LlcKind::AlAck { ack: false } => "AL-RNR",
            LlcKind::AlReconnect => "AL-RECONNECT",
            LlcKind::Supplementary => "AL-SUPPLEMENTARY",
            LlcKind::L2Signalling => "AL-L2SIG",
            LlcKind::AlDisc => "AL-DISC",
        }
    }

    /// True if the TL-SDU goes to the MLE (basic link, with data and FCS not wrong).
    pub fn carries_mle(&self) -> bool {
        self.pdu_type < 8 && !self.sdu.is_empty() && self.fcs_ok != Some(false)
    }

    pub fn summary(&self) -> String {
        let seq = match self.kind {
            LlcKind::BlAdata { nr, ns } => format!(" N(R) {nr} N(S) {ns}"),
            LlcKind::BlData { ns } => format!(" N(S) {ns}"),
            LlcKind::BlAck { nr } => format!(" N(R) {nr}"),
            LlcKind::AlData { ns, ss, .. } | LlcKind::AlUdata { ns, ss, .. } => {
                format!(" N(S) {ns} S(S) {ss}")
            }
            _ => String::new(),
        };
        let fcs = match self.fcs_ok {
            Some(true) => " FCS ok",
            Some(false) => " FCS error",
            None => "",
        };
        format!("{}{seq}{fcs}", self.name())
    }
}

#[cfg(test)]
// The binary constants of the tests are grouped by field.
#[allow(clippy::unusual_byte_groupings)]
mod tests {
    use super::*;

    fn bits_of(v: u64, n: usize) -> Vec<u8> {
        (0..n).map(|k| (v >> (n - 1 - k) & 1) as u8).collect()
    }

    #[test]
    fn crc32_of_known_bytes() {
        // CRC-32/BZIP2 (same definition, from the most significant bit) of "123456789".
        let bits: Vec<u8> = b"123456789"
            .iter()
            .flat_map(|&c| bits_of(u64::from(c), 8))
            .collect();
        assert_eq!(fcs32(&bits), 0xfc89_1918);
    }

    #[test]
    fn basic_link_pdus_with_and_without_fcs() {
        let sdu = bits_of(0b101_010_1100_1111_0000_1010, 22);
        let mut b = bits_of(2, 4);
        b.extend(&sdu);
        let l = Llc::parse(&b).unwrap();
        assert_eq!((l.name(), l.fcs_ok), ("BL-UDATA", None));
        assert_eq!(l.sdu, sdu);
        assert!(l.carries_mle());

        let sdu: Vec<u8> = (0..40).map(|i| (i * 7 % 3 == 0) as u8).collect();
        let mut b = bits_of(5, 4);
        b.push(1);
        b.extend(&sdu);
        b.extend(bits_of(u64::from(fcs32(&sdu)), 32));
        let l = Llc::parse(&b).unwrap();
        assert_eq!(l.kind, LlcKind::BlData { ns: 1 });
        assert_eq!(l.summary(), "BL-DATA N(S) 1 FCS ok");
        assert_eq!(l.sdu, sdu);
        b[10] ^= 1;
        let l = Llc::parse(&b).unwrap();
        assert_eq!(l.fcs_ok, Some(false));
        assert!(!l.carries_mle());

        let mut b = bits_of(0, 4);
        b.extend([1, 0, 1, 1]);
        let l = Llc::parse(&b).unwrap();
        assert_eq!(l.summary(), "BL-ADATA N(R) 1 N(S) 0");
        assert_eq!(l.sdu, [1, 1]);
        // BL-ACK without data: nothing for the MLE.
        let l = Llc::parse(&[0, 0, 1, 1, 1]).unwrap();
        assert_eq!(l.kind, LlcKind::BlAck { nr: 1 });
        assert!(!l.carries_mle());
        // Too short for the FCS.
        let mut short = bits_of(6, 4);
        short.extend([0; 16]);
        assert_eq!(Llc::parse(&short), None);
        let mut al = bits_of(10, 4);
        al.extend(bits_of(0b1_00000011_00000001, 17));
        let l = Llc::parse(&al).unwrap();
        assert_eq!(l.summary(), "AL-UFINAL N(S) 3 S(S) 1");
        assert!(l.sdu.is_empty());
    }
}
