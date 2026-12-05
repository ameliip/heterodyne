//! TETRA MM security PDUs on the downlink (ETSI EN 300 392-7 V3.3.1, annex A; MM PDU types
//! 0-4 of EN 300 392-2 table 16.89): D-AUTHENTICATION (demand, response, result, reject),
//! D-OTAR (sub-type and the clear header fields), D-CK CHANGE DEMAND, D-DISABLE and D-ENABLE.
//!
//! Only the type and the fields in clear are read. Random challenges, seeds and responses
//! (RAND, RS, RES) are only checked to be there: their values are not kept, because together
//! they could serve an attack on the authentication key. Sealed keys are skipped; key numbers
//! and version numbers are shown. Nothing is decrypted.
//!
//! No reference reads these fields: osmo-tetra, osmo-tetra-sq5bpf and tetra-bluestation only
//! name the PDU types, Wireshark (TETRA ASN.1) leaves them `NULL` and calls MM type 2
//! "D-Authentication-Reject" (it is D-CK CHANGE DEMAND; the reject is sub-type 3 of
//! D-AUTHENTICATION). Fields transcribed from tables A.1-A.6 and the element codings of A.8.

use std::fmt;

use super::l3::{Type3Element, type3_list};
use super::reader::Reader;

/// Length of a random challenge (RAND1, RAND2) or random seed (RS, RSO), A.8.62-A.8.63.
const RAND_BITS: usize = 80;
/// Length of a response value (RES1, RES2), A.8.66.
const RES_BITS: usize = 32;

/// D-AUTHENTICATION, by sub-type (A.8.6).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Authentication {
    /// The SwMI challenges the MS (RAND1 and RS, A.1.1).
    Demand { elements: Vec<Type3Element> },
    /// The SwMI answers an MS challenge (RS, RES2, A.1.3); `mutual`: it challenges the MS in
    /// turn (RAND1).
    Response {
        mutual: bool,
        elements: Vec<Type3Element>,
    },
    /// Outcome of the MS authentication (R1, A.1.4); `mutual`: RES2 follows.
    Result {
        success: bool,
        mutual: bool,
        elements: Vec<Type3Element>,
    },
    /// The SwMI rejects an MS challenge (A.1.2, reason A.8.4).
    Reject { reason: u8 },
}

/// O-bit and the type 3 elements (proprietary).
fn tail(r: &mut Reader) -> Vec<Type3Element> {
    match r.flag() {
        Some(true) => type3_list(r, &[]),
        _ => Vec::new(),
    }
}

impl Authentication {
    pub(super) fn read(r: &mut Reader) -> Option<Authentication> {
        Some(match r.take(2)? {
            0 => {
                r.skip(2 * RAND_BITS)?;
                Authentication::Demand { elements: tail(r) }
            }
            1 => {
                r.skip(RAND_BITS + RES_BITS)?;
                let mutual = r.flag()?;
                if mutual {
                    r.skip(RAND_BITS)?;
                }
                Authentication::Response {
                    mutual,
                    elements: tail(r),
                }
            }
            2 => {
                let success = r.flag()?;
                let mutual = r.flag()?;
                if mutual {
                    r.skip(RES_BITS)?;
                }
                Authentication::Result {
                    success,
                    mutual,
                    elements: tail(r),
                }
            }
            _ => Authentication::Reject {
                reason: r.take(3)? as u8,
            },
        })
    }

    pub fn sub_type_name(&self) -> &'static str {
        match self {
            Authentication::Demand { .. } => "D-AUTHENTICATION DEMAND",
            Authentication::Response { .. } => "D-AUTHENTICATION RESPONSE",
            Authentication::Result { .. } => "D-AUTHENTICATION RESULT",
            Authentication::Reject { .. } => "D-AUTHENTICATION REJECT",
        }
    }

    /// True for the outcome of an authentication (result or reject).
    pub fn is_outcome(&self) -> bool {
        matches!(
            self,
            Authentication::Result { .. } | Authentication::Reject { .. }
        )
    }
}

impl fmt::Display for Authentication {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.sub_type_name())?;
        let elements = match self {
            Authentication::Demand { elements } => {
                write!(f, "  challenge and seed present")?;
                elements
            }
            Authentication::Response { mutual, elements } => {
                write!(f, "  seed and response present")?;
                if *mutual {
                    write!(f, "  mutual: challenge to the MS")?;
                }
                elements
            }
            Authentication::Result {
                success,
                mutual,
                elements,
            } => {
                write!(f, "  {}", if *success { "successful" } else { "failed" })?;
                if *mutual {
                    write!(f, "  mutual: response to the MS")?;
                }
                elements
            }
            Authentication::Reject { reason } => {
                return match reason {
                    0 => write!(f, "  reason 0 (authentication not supported)"),
                    r => write!(f, "  reason {r} (reserved)"),
                };
            }
        };
        for e in elements {
            write!(f, "  {}", e.summary())?;
        }
        Ok(())
    }
}

/// Names of the downlink OTAR sub-types (A.8.57).
const OTAR_NAMES: [&str; 16] = [
    "CCK PROVIDE",
    "CCK REJECT",
    "SCK PROVIDE",
    "SCK REJECT",
    "GCK PROVIDE",
    "GCK REJECT",
    "KEY ASSOCIATE DEMAND",
    "NEWCELL",
    "GSKO PROVIDE",
    "GSKO REJECT",
    "KEY DELETE DEMAND",
    "KEY STATUS DEMAND",
    "CMG GTSI PROVIDE",
    "DM SCK ACTIVATE DEMAND",
    "reserved sub-type 14",
    "reserved sub-type 15",
];

/// Key delete type (A.8.43a).
const KEY_DELETE: [&str; 8] = [
    "individual SCKs",
    "members of a KAG",
    "SCK subset",
    "all SCKs",
    "individual GCKs",
    "all GCKs",
    "GSKO",
    "key delete extension",
];

/// Key status type (A.8.43b).
const KEY_STATUS: [&str; 8] = [
    "individual SCKs",
    "SCK subset",
    "all SCKs",
    "individual GCKs",
    "all GCKs",
    "GSKO",
    "reject",
    "reserved",
];

/// OTAR reject reason (3 bits); only the first two values are named.
fn otar_reject(r: u8) -> String {
    match r {
        0 => "key not available".to_string(),
        1 => "invalid key number".to_string(),
        r => format!("reject reason {r}"),
    }
}

/// D-OTAR: the sub-type and the clear fields that come first (A.2-A.5, A.4a, A.4b).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Otar {
    pub sub_type: u8,
    /// Clear fields, already as text.
    pub fields: Vec<String>,
}

/// Header of the PROVIDE PDUs: acknowledgement flag, then explicit response (or a reserved
/// bit), maximum response timer value (16 bits, not shown).
fn ack_header(r: &mut Reader, fields: &mut Vec<String>) -> Option<()> {
    let ack = r.flag()?;
    let explicit = r.flag()?;
    r.skip(16)?;
    if ack {
        fields.push("ack requested".to_string());
        if explicit {
            fields.push("explicit response".to_string());
        }
    }
    Some(())
}

/// CCK provision flag and, if set, the CCK identifier and key type (A.8.8); the sealed key and
/// the location areas that follow are not read.
fn cck_information(r: &mut Reader, fields: &mut Vec<String>) -> Option<()> {
    if r.flag()? {
        let id = r.take(16)?;
        let future = r.flag()?;
        fields.push(format!(
            "CCK-id {id} ({})",
            if future { "future" } else { "current" }
        ));
    } else {
        fields.push("no CCK".to_string());
    }
    Some(())
}

impl Otar {
    pub(super) fn read(r: &mut Reader) -> Option<Otar> {
        let sub_type = r.take(4)? as u8;
        let mut fields = Vec::new();
        match sub_type {
            0 => cck_information(r, &mut fields)?,
            7 => {
                fields.push(
                    if r.flag()? {
                        "DCK forwarded"
                    } else {
                        "DCK forwarding failed"
                    }
                    .to_string(),
                );
                cck_information(r, &mut fields)?;
            }
            2 | 4 => {
                ack_header(r, &mut fields)?;
                let group_session = r.flag()?;
                if group_session {
                    fields.push(format!("GSKO-VN {}", r.take(16)?));
                } else {
                    r.skip(RAND_BITS)?;
                }
                let n = r.take(3)?;
                let what = if sub_type == 2 { "SCK" } else { "GCK" };
                fields.push(format!(
                    "{n} {what}{} provided",
                    if n == 1 { "" } else { "s" }
                ));
                r.skip(n as usize * if sub_type == 2 { 143 } else { 152 })?;
                // KSG number (A.8.45); the group association and GSSI of the GCK PROVIDE
                // follow, with a coding of the association not given here.
                fields.push(format!("KSG {}", r.take(4)?));
            }
            3 | 5 => {
                let n = r.take(3)?;
                let what = if sub_type == 3 { "SCK" } else { "GCK" };
                fields.push(format!(
                    "{n} {what}{} rejected",
                    if n == 1 { "" } else { "s" }
                ));
                // SCK rejected (8 bits) and GCK rejected (A.8.28b) start with the reject
                // reason; only the first is read (the length of a GCK rejected depends on the
                // coding of its group association).
                if n > 0 {
                    fields.push(format!("first: {}", otar_reject(r.take(3)? as u8)));
                }
            }
            8 => {
                r.skip(RAND_BITS)?;
                fields.push(format!("GSKO-VN {}", r.take(16)?));
                r.skip(120)?;
                fields.push(format!("GSSI {}", r.take(24)?));
            }
            9 => {
                let reason = r.take(3)? as u8;
                fields.push(format!("GSSI {}: {}", r.take(24)?, otar_reject(reason)));
            }
            6 => {
                ack_header(r, &mut fields)?;
                fields.push(if r.flag()? { "GCK" } else { "SCK" }.to_string());
            }
            10 => {
                let t = r.take(3)? as usize;
                fields.push(format!("delete {}", KEY_DELETE[t]));
            }
            11 => {
                ack_header(r, &mut fields)?;
                let t = r.take(3)? as usize;
                fields.push(format!("status of {}", KEY_STATUS[t]));
            }
            _ => {}
        }
        Some(Otar { sub_type, fields })
    }

    pub fn sub_type_name(&self) -> &'static str {
        OTAR_NAMES[usize::from(self.sub_type & 15)]
    }
}

impl fmt::Display for Otar {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "D-OTAR {}", self.sub_type_name())?;
        if (12..=13).contains(&self.sub_type) {
            write!(f, "  (fields not decoded)")?;
        }
        for field in &self.fields {
            write!(f, "  {field}")?;
        }
        Ok(())
    }
}

/// D-CK CHANGE DEMAND (A.4.1): the first fields, whose position does not depend on the keys.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CkChange {
    pub ack: bool,
    /// Change of security class (A.8.12): 0 none, 1-3 to class 1-3.
    pub class_change: u8,
    /// Key change type (A.8.43).
    pub key_change: u8,
}

const KEY_CHANGE: [&str; 8] = [
    "SCK",
    "CCK",
    "GCK",
    "class 3 CCK and GCK activation",
    "all GCKs",
    "no cipher key",
    "reserved key change 6",
    "reserved key change 7",
];

impl CkChange {
    pub(super) fn read(r: &mut Reader) -> Option<CkChange> {
        Some(CkChange {
            ack: r.flag()?,
            class_change: r.take(2)? as u8,
            key_change: r.take(3)? as u8,
        })
    }
}

impl fmt::Display for CkChange {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "D-CK CHANGE DEMAND  key change {}",
            KEY_CHANGE[usize::from(self.key_change & 7)]
        )?;
        if self.class_change != 0 {
            write!(f, "  to security class {}", self.class_change)?;
        }
        if self.ack {
            write!(f, "  ack requested")?;
        }
        Ok(())
    }
}

/// D-DISABLE or D-ENABLE (A.6.1, A.6.2).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Disable {
    /// True for D-ENABLE.
    pub enable: bool,
    /// False: intent, true: confirm (A.8.68).
    pub confirm: bool,
    /// Only for D-DISABLE: true if permanent (A.8.52).
    pub permanent: bool,
    /// TETRA equipment identity (60 bits) if the equipment is (dis)abled.
    pub equipment: Option<u64>,
    /// SSI and address extension if the subscription is (dis)abled.
    pub subscription: Option<(u32, u32)>,
    /// The authentication challenge (type 2) is there.
    pub challenge: bool,
    pub elements: Vec<Type3Element>,
}

impl Disable {
    pub(super) fn read(r: &mut Reader, enable: bool) -> Option<Disable> {
        let confirm = r.flag()?;
        let permanent = !enable && r.flag()?;
        let equipment = if r.flag()? {
            Some(u64::from(r.take(28)?) << 32 | u64::from(r.take(32)?))
        } else {
            None
        };
        let subscription = if r.flag()? {
            let extension = r.take(24)?;
            Some((r.take(24)?, extension))
        } else {
            None
        };
        let mut d = Disable {
            enable,
            confirm,
            permanent,
            equipment,
            subscription,
            challenge: false,
            elements: Vec::new(),
        };
        if r.flag() == Some(true) {
            // Authentication challenge (type 2): RAND1 and RS, not kept.
            if r.flag()? {
                r.skip(2 * RAND_BITS)?;
                d.challenge = true;
            }
            d.elements = type3_list(r, &[]);
        }
        Some(d)
    }
}

impl fmt::Display for Disable {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}  {}",
            if self.enable { "D-ENABLE" } else { "D-DISABLE" },
            if self.confirm { "confirm" } else { "intent" }
        )?;
        if !self.enable {
            write!(
                f,
                "  {}",
                if self.permanent {
                    "permanent"
                } else {
                    "temporary"
                }
            )?;
        }
        if let Some(tei) = self.equipment {
            write!(f, "  equipment TEI {tei:015X}")?;
        }
        if let Some((ssi, extension)) = self.subscription {
            write!(f, "  subscription SSI {ssi} est {extension}")?;
        }
        if self.equipment.is_none() && self.subscription.is_none() {
            write!(
                f,
                "  nothing to {}",
                if self.enable { "enable" } else { "disable" }
            )?;
        }
        if self.challenge {
            write!(f, "  with authentication challenge")?;
        }
        for e in &self.elements {
            write!(f, "  {}", e.summary())?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::l3::{L3, Mm};

    fn push(b: &mut Vec<u8>, v: u64, n: usize) {
        for i in (0..n).rev() {
            b.push((v >> i & 1) as u8);
        }
    }

    /// MM discriminator and PDU type.
    fn head(t: u64) -> Vec<u8> {
        let mut b = Vec::new();
        push(&mut b, 1, 3);
        push(&mut b, t, 4);
        b
    }

    fn mm(b: &[u8]) -> Mm {
        match L3::parse(b) {
            Some(L3::Mm(m)) => m,
            other => panic!("{other:?}"),
        }
    }

    /// A proprietary type 3 element (identifier 15) of 8 bits, then the end of the list.
    fn proprietary(b: &mut Vec<u8>) {
        push(b, 1, 1);
        push(b, 15, 4);
        push(b, 8, 11);
        push(b, 0xA5, 8);
        push(b, 0, 1);
    }

    #[test]
    fn authentication() {
        // Demand, as on the cell at 462.25 MHz (TL-SDU of 170 bits): no value is shown.
        let mut b = head(1);
        push(&mut b, 0, 2);
        b.extend([1; 160]);
        push(&mut b, 0, 1);
        assert_eq!(b.len(), 170);
        let m = mm(&b);
        assert_eq!(
            m.detail(),
            "D-AUTHENTICATION DEMAND  challenge and seed present"
        );
        assert_eq!((m.pdu_type(), m.is_security()), (1, true));
        assert_eq!(L3::parse(&b).unwrap().name(), "D-AUTHENTICATION");
        // Without the final O-bit, and with a proprietary element.
        b.pop();
        assert_eq!(m, mm(&b), "the O-bit is optional at the end of the PDU");
        push(&mut b, 1, 1);
        proprietary(&mut b);
        assert_eq!(
            mm(&b).detail(),
            "D-AUTHENTICATION DEMAND  challenge and seed present  proprietary (type 15 rep 1 8 bits)"
        );
        // Cut in the seed.
        let mut b = head(1);
        push(&mut b, 0, 2);
        b.extend([0; 159]);
        assert_eq!(mm(&b), Mm::Truncated(1));
        assert_eq!(mm(&b).detail(), "D-AUTHENTICATION  (truncated)");

        // Response: RS and RES2; mutual adds RAND1.
        let mut b = head(1);
        push(&mut b, 1, 2);
        b.extend([0; 112]);
        push(&mut b, 0, 1);
        assert_eq!(
            mm(&b).detail(),
            "D-AUTHENTICATION RESPONSE  seed and response present"
        );
        let mut b = head(1);
        push(&mut b, 1, 2);
        b.extend([0; 112]);
        push(&mut b, 1, 1);
        b.extend([0; 80]);
        push(&mut b, 1, 1);
        proprietary(&mut b);
        assert_eq!(
            mm(&b).detail(),
            "D-AUTHENTICATION RESPONSE  seed and response present  mutual: challenge to the MS  \
             proprietary (type 15 rep 1 8 bits)"
        );
        // Mutual without its challenge.
        let mut b = head(1);
        push(&mut b, 1, 2);
        b.extend([0; 112]);
        push(&mut b, 1, 1);
        b.extend([0; 79]);
        assert_eq!(mm(&b), Mm::Truncated(1));

        // Result: successful, failed, with the mutual RES2.
        let mut b = head(1);
        push(&mut b, 2, 2);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        let m = mm(&b);
        assert_eq!(m.detail(), "D-AUTHENTICATION RESULT  successful");
        let Mm::Authentication(a) = &m else { panic!() };
        assert!(a.is_outcome());
        let mut b = head(1);
        push(&mut b, 2, 2);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        b.extend([1; 32]);
        push(&mut b, 1, 1);
        proprietary(&mut b);
        assert_eq!(
            mm(&b).detail(),
            "D-AUTHENTICATION RESULT  failed  mutual: response to the MS  \
             proprietary (type 15 rep 1 8 bits)"
        );
        b.truncate(b.len() - 27);
        assert_eq!(mm(&b), Mm::Truncated(1));

        // Reject: reason 0, reserved reason; cut.
        let mut b = head(1);
        push(&mut b, 3, 2);
        push(&mut b, 0, 3);
        let m = mm(&b);
        assert_eq!(
            m.detail(),
            "D-AUTHENTICATION REJECT  reason 0 (authentication not supported)"
        );
        let Mm::Authentication(a) = &m else { panic!() };
        assert!(a.is_outcome());
        let mut b = head(1);
        push(&mut b, 3, 2);
        push(&mut b, 5, 3);
        assert_eq!(
            mm(&b).detail(),
            "D-AUTHENTICATION REJECT  reason 5 (reserved)"
        );
        b.pop();
        assert_eq!(mm(&b), Mm::Truncated(1));
        let Mm::Authentication(a) = mm(&{
            let mut b = head(1);
            push(&mut b, 0, 2);
            b.extend([0; 160]);
            b
        }) else {
            panic!()
        };
        assert!(!a.is_outcome());
        assert_eq!(mm(&head(1)), Mm::Truncated(1));
    }

    /// OTAR head: MM type 0 and the sub-type.
    fn otar(sub: u64) -> Vec<u8> {
        let mut b = head(0);
        push(&mut b, sub, 4);
        b
    }

    fn otar_text(b: &[u8]) -> String {
        let m = mm(b);
        assert_eq!((m.pdu_type(), m.is_security()), (0, true));
        m.detail()
    }

    #[test]
    fn otar_pdus() {
        // CCK PROVIDE without CCK; NEWCELL with a current CCK.
        let mut b = otar(0);
        push(&mut b, 0, 1);
        assert_eq!(otar_text(&b), "D-OTAR CCK PROVIDE  no CCK");
        let mut b = otar(7);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 77, 16);
        push(&mut b, 0, 1);
        assert_eq!(
            otar_text(&b),
            "D-OTAR NEWCELL  DCK forwarded  CCK-id 77 (current)"
        );
        let mut b = otar(7);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        assert_eq!(
            otar_text(&b),
            "D-OTAR NEWCELL  DCK forwarding failed  no CCK"
        );
        // SCK PROVIDE: ack and explicit response, group session key, 2 SCKs, KSG 1.
        let mut b = otar(2);
        push(&mut b, 0b11, 2);
        push(&mut b, 0xffff, 16);
        push(&mut b, 1, 1);
        push(&mut b, 513, 16);
        push(&mut b, 2, 3);
        b.extend([1; 286]);
        push(&mut b, 1, 4);
        push(&mut b, 3, 3);
        assert_eq!(
            otar_text(&b),
            "D-OTAR SCK PROVIDE  ack requested  explicit response  GSKO-VN 513  2 SCKs provided  KSG 1"
        );
        // GCK PROVIDE: no ack (the reserved bit is ignored), individual session key, 1 GCK.
        let mut b = otar(4);
        push(&mut b, 0b01, 2);
        push(&mut b, 0, 16);
        push(&mut b, 0, 1);
        b.extend([0; 80]);
        push(&mut b, 1, 3);
        b.extend([0; 152]);
        push(&mut b, 2, 4);
        assert_eq!(otar_text(&b), "D-OTAR GCK PROVIDE  1 GCK provided  KSG 2");
        // One key short.
        b.truncate(b.len() - 5);
        assert_eq!(mm(&b), Mm::Truncated(0));
        // SCK REJECT and GCK REJECT: count and the first reason.
        let mut b = otar(3);
        push(&mut b, 2, 3);
        push(&mut b, 1, 3);
        assert_eq!(
            otar_text(&b),
            "D-OTAR SCK REJECT  2 SCKs rejected  first: invalid key number"
        );
        let mut b = otar(5);
        push(&mut b, 1, 3);
        push(&mut b, 0, 3);
        assert_eq!(
            otar_text(&b),
            "D-OTAR GCK REJECT  1 GCK rejected  first: key not available"
        );
        let mut b = otar(5);
        push(&mut b, 0, 3);
        assert_eq!(otar_text(&b), "D-OTAR GCK REJECT  0 GCKs rejected");
        // GSKO PROVIDE and REJECT.
        let mut b = otar(8);
        b.extend([0; 80]);
        push(&mut b, 9, 16);
        b.extend([0; 120]);
        push(&mut b, 2001, 24);
        assert_eq!(otar_text(&b), "D-OTAR GSKO PROVIDE  GSKO-VN 9  GSSI 2001");
        let mut b = otar(9);
        push(&mut b, 4, 3);
        push(&mut b, 2002, 24);
        assert_eq!(
            otar_text(&b),
            "D-OTAR GSKO REJECT  GSSI 2002: reject reason 4"
        );
        // KEY ASSOCIATE, KEY DELETE, KEY STATUS.
        let mut b = otar(6);
        push(&mut b, 0b10, 2);
        push(&mut b, 0, 16);
        push(&mut b, 1, 1);
        assert_eq!(
            otar_text(&b),
            "D-OTAR KEY ASSOCIATE DEMAND  ack requested  GCK"
        );
        let mut b = otar(6);
        push(&mut b, 0, 2);
        push(&mut b, 0, 16);
        push(&mut b, 0, 1);
        assert_eq!(otar_text(&b), "D-OTAR KEY ASSOCIATE DEMAND  SCK");
        let mut b = otar(10);
        push(&mut b, 4, 3);
        assert_eq!(
            otar_text(&b),
            "D-OTAR KEY DELETE DEMAND  delete individual GCKs"
        );
        let mut b = otar(11);
        push(&mut b, 0, 2);
        push(&mut b, 0, 16);
        push(&mut b, 2, 3);
        assert_eq!(
            otar_text(&b),
            "D-OTAR KEY STATUS DEMAND  status of all SCKs"
        );
        // Sub-types by name only; reserved; no sub-type.
        assert_eq!(
            otar_text(&otar(12)),
            "D-OTAR CMG GTSI PROVIDE  (fields not decoded)"
        );
        assert_eq!(
            otar_text(&otar(13)),
            "D-OTAR DM SCK ACTIVATE DEMAND  (fields not decoded)"
        );
        assert_eq!(otar_text(&otar(1)), "D-OTAR CCK REJECT");
        assert_eq!(otar_text(&otar(15)), "D-OTAR reserved sub-type 15");
        assert_eq!(mm(&head(0)), Mm::Truncated(0));
        assert_eq!(mm(&otar(0)), Mm::Truncated(0));
    }

    #[test]
    fn ck_change_disable_enable() {
        let mut b = head(2);
        push(&mut b, 1, 1);
        push(&mut b, 3, 2);
        push(&mut b, 1, 3);
        let m = mm(&b);
        assert_eq!(
            m.detail(),
            "D-CK CHANGE DEMAND  key change CCK  to security class 3  ack requested"
        );
        assert_eq!((m.pdu_type(), m.is_security()), (2, true));
        let mut b = head(2);
        push(&mut b, 0, 1);
        push(&mut b, 0, 2);
        push(&mut b, 7, 3);
        assert_eq!(
            mm(&b).detail(),
            "D-CK CHANGE DEMAND  key change reserved key change 7"
        );
        b.pop();
        assert_eq!(mm(&b), Mm::Truncated(2));

        // D-DISABLE: intent, permanent, equipment and subscription, challenge, proprietary.
        let mut b = head(3);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 0x0123_4567_89AB_CDEF, 60);
        push(&mut b, 1, 1);
        push(&mut b, 0x37_8065, 24);
        push(&mut b, 1_060_033, 24);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        b.extend([0; 160]);
        proprietary(&mut b);
        let m = mm(&b);
        assert_eq!(
            m.detail(),
            "D-DISABLE  intent  permanent  equipment TEI 123456789ABCDEF  subscription SSI 1060033 \
             est 3637349  with authentication challenge  proprietary (type 15 rep 1 8 bits)"
        );
        assert_eq!((m.pdu_type(), m.is_security()), (3, true));
        let Mm::Disable(d) = &m else { panic!() };
        assert_eq!(d.equipment, Some(0x0123_4567_89AB_CDEF));
        assert_eq!(d.subscription, Some((1_060_033, 0x37_8065)));
        // The challenge cut short.
        b.truncate(b.len() - 120);
        assert_eq!(mm(&b), Mm::Truncated(3));
        // Temporary, nothing selected, O-bit 0.
        let mut b = head(3);
        push(&mut b, 1, 1);
        push(&mut b, 0, 3);
        push(&mut b, 0, 1);
        assert_eq!(
            mm(&b).detail(),
            "D-DISABLE  confirm  temporary  nothing to disable"
        );
        // D-ENABLE: no disabling type; subscription only.
        let mut b = head(4);
        push(&mut b, 1, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 5, 24);
        push(&mut b, 2002, 24);
        let m = mm(&b);
        assert_eq!(m.detail(), "D-ENABLE  confirm  subscription SSI 2002 est 5");
        assert_eq!((m.pdu_type(), m.is_security()), (4, true));
        let mut b = head(4);
        push(&mut b, 0, 3);
        assert_eq!(mm(&b).detail(), "D-ENABLE  intent  nothing to enable");
        // Subscription cut: truncated.
        let mut b = head(4);
        push(&mut b, 0, 2);
        push(&mut b, 1, 1);
        push(&mut b, 5, 24);
        assert_eq!(mm(&b), Mm::Truncated(4));
        assert_eq!(mm(&b).detail(), "D-ENABLE  (truncated)");
        assert!(mm(&b).is_security());
        assert!(!Mm::Truncated(5).is_security());
        assert!(
            !mm(&{
                let mut b = head(12);
                push(&mut b, 3, 6);
                b
            })
            .is_security()
        );
    }
}
