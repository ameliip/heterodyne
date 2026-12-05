//! TETRA MLE downlink PDUs other than D-NWRK-BROADCAST (ETSI EN 300 392-2 V3.8.1, clause
//! 18.4.1.4, information elements 18.5): D-NEW-CELL, D-PREPARE-FAIL, D-NWRK-BROADCAST
//! EXTENSION, D-RESTORE-ACK, D-RESTORE-FAIL, D-CHANNEL RESPONSE and the extended PDU
//! (D-NWRK-BROADCAST-DA by name, D-NWRK-BROADCAST REMOVE with its fields).
//!
//! The SDU of D-NEW-CELL and D-PREPARE-FAIL is an MM PDU (registration or D-OTAR CCK PROVIDE)
//! after the O-bit and without a P-bit; the SDU of D-RESTORE-ACK is a CMCE D-CALL RESTORE. The
//! standard only says that no P-bit precedes it: Wireshark reads the D-RESTORE-ACK SDU at once,
//! tetra-bluestation after an O-bit. Both forms are accepted here, told apart by the PDU type of
//! the D-CALL RESTORE (CMCE 14, `01110`): with the O-bit the SDU starts `1 01110`.
//!
//! osmo-tetra and osmo-tetra-sq5bpf only name these PDUs. tetra-bluestation
//! (`mle/pdus/d_*.rs`) drops a final "trailing O-bit" from the SDU of D-NEW-CELL and
//! D-PREPARE-FAIL, reads an O-bit after the fail cause of D-RESTORE-FAIL and does not read the
//! removal data of D-NWRK-BROADCAST REMOVE; here the standard is followed.

use std::fmt;

use super::l3::{Cmce, Mm};
use super::reader::Reader;

/// Names of the downlink MLE PDU types (18.5.21).
pub(super) const MLE_NAMES: [&str; 8] = [
    "D-NEW CELL",
    "D-PREPARE FAIL",
    "D-NWRK-BROADCAST",
    "D-NWRK-BROADCAST EXT",
    "D-RESTORE ACK",
    "D-RESTORE FAIL",
    "D-CHANNEL RESPONSE",
    "MLE extended PDU",
];

/// Channel command valid (18.5.6).
pub fn channel_command(c: u8) -> &'static str {
    match c & 3 {
        0 => "follow MAC channel change",
        1 => "change channel immediately",
        2 => "no channel change",
        _ => "reserved channel command",
    }
}

/// Fail cause (18.5.7).
pub fn fail_cause(c: u8) -> &'static str {
    match c & 3 {
        0 => "enquiry not available or temporary break in service",
        1 => "cell reselection type not supported",
        2 => "MS not allowed on cell",
        _ => "restoration cannot be done on cell",
    }
}

/// Reason for the channel request (18.5.21a).
pub fn channel_request_reason(r: u8) -> &'static str {
    match r & 7 {
        0 => "unspecified",
        1 => "current channel relinquishable",
        2 => "current channel improvable",
        3 => "higher level of service requested",
        _ => "reserved reason",
    }
}

/// Channel request retry delay (18.5.6b), in seconds; `None` for the reserved values and for
/// 15 (retransmission not permitted).
pub fn retry_delay_s(d: u8) -> Option<u16> {
    const S: [u16; 13] = [0, 5, 10, 15, 20, 25, 30, 40, 50, 60, 80, 120, 300];
    S.get(usize::from(d)).copied()
}

fn retry_text(d: u8) -> String {
    match (d, retry_delay_s(d)) {
        (_, Some(0)) => "retry without delay".to_string(),
        (_, Some(s)) => format!("retry after {s} s"),
        (15, None) => "retry not permitted".to_string(),
        _ => format!("retry delay reserved {d}"),
    }
}

/// The SDU of an MLE PDU: an MM or CMCE PDU, or bits that do not read as one.
#[derive(Debug, Clone, PartialEq)]
pub enum MleSdu {
    Mm(Box<Mm>),
    Cmce(Box<Cmce>),
    /// Length in bits of an SDU that does not read as the expected PDU.
    Unreadable(usize),
}

impl fmt::Display for MleSdu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MleSdu::Mm(m) => write!(f, "MM {}", m.detail()),
            MleSdu::Cmce(c) => write!(f, "CMCE {}", c.summary()),
            MleSdu::Unreadable(n) => write!(f, "unreadable SDU ({n} bits)"),
        }
    }
}

/// An MM SDU (D-NEW-CELL, D-PREPARE-FAIL): the 4-bit MM PDU type and the PDU, no
/// discriminator (the MLE routes it to MM).
fn mm_sdu(r: &mut Reader) -> Option<MleSdu> {
    if r.remaining() == 0 {
        return None;
    }
    let n = r.remaining();
    Some(match r.take(4) {
        Some(t) => MleSdu::Mm(Box::new(Mm::parse(t as u8, r))),
        None => MleSdu::Unreadable(n),
    })
}

/// D-NEW-CELL (18.4.1.4.2): announced cell reselection, with the MM SDU (registration or
/// D-OTAR CCK PROVIDE) if the channel command asks for a change.
#[derive(Debug, Clone, PartialEq)]
pub struct NewCell {
    pub channel_command: u8,
    pub sdu: Option<MleSdu>,
}

/// D-PREPARE-FAIL (18.4.1.4.3): the announced reselection is refused, with an optional MM SDU
/// (registration reject).
#[derive(Debug, Clone, PartialEq)]
pub struct PrepareFail {
    pub cause: u8,
    pub sdu: Option<MleSdu>,
}

/// D-CHANNEL RESPONSE (18.4.1.4.5a): answer to a U-CHANNEL REQUEST.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelResponse {
    pub accepted: bool,
    pub reason: u8,
    pub retry_delay: u8,
}

/// Channel characteristics (18.5.5a, 18 bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelCharacteristics {
    pub modulation: u8,
    pub bandwidth: u8,
    pub max_ms_power: u8,
    pub min_rx_level: u8,
}

impl ChannelCharacteristics {
    fn read(r: &mut Reader) -> Option<ChannelCharacteristics> {
        let c = ChannelCharacteristics {
            modulation: r.take(3)? as u8,
            bandwidth: r.take(3)? as u8,
            max_ms_power: r.take(3)? as u8,
            min_rx_level: r.take(4)? as u8,
        };
        r.skip(5)?;
        Some(c)
    }
}

impl fmt::Display for ChannelCharacteristics {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Modulation mode (18.5.15a) and bandwidth (18.5.1c).
        match self.modulation {
            0 => write!(f, "π/4-DQPSK")?,
            1 => write!(f, "D8PSK")?,
            2 => write!(f, "QAM")?,
            m => write!(f, "modulation {m}")?,
        }
        match self.bandwidth {
            0..=3 => write!(
                f,
                " {} kHz",
                [25, 50, 100, 150][usize::from(self.bandwidth)]
            )?,
            b => write!(f, " bandwidth {b}")?,
        }
        // Maximum MS transmit power (18.5.13), minimum RX access level (18.5.12).
        if self.max_ms_power > 0 {
            write!(f, " MS {} dBm", 10 + 5 * u16::from(self.max_ms_power))?;
        }
        write!(f, " min -{} dBm", 125 - 5 * u16::from(self.min_rx_level))
    }
}

/// Channel class (18.5.5b, 27 bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelClass {
    pub id: u8,
    pub characteristics: ChannelCharacteristics,
    /// BS transmit power relative to the main carrier (18.5.2a), raw.
    pub relative_power: u8,
}

impl ChannelClass {
    fn read(r: &mut Reader) -> Option<ChannelClass> {
        Some(ChannelClass {
            id: r.take(4)? as u8,
            characteristics: ChannelCharacteristics::read(r)?,
            relative_power: r.take(5)? as u8,
        })
    }

    /// BS power relative to the main carrier in dB (-22 to +22), `None` if reserved.
    pub fn relative_power_db(&self) -> Option<i8> {
        (5..=27)
            .contains(&self.relative_power)
            .then(|| (self.relative_power as i8 - 16) * 2)
    }
}

impl fmt::Display for ChannelClass {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "class {} {}", self.id, self.characteristics)?;
        match self.relative_power_db() {
            Some(db) => write!(f, " power {db:+} dB"),
            None => write!(f, " power reserved"),
        }
    }
}

/// Irregular channel detail (18.5.21i).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrregularChannel {
    pub id: u8,
    pub characteristics: ChannelCharacteristics,
    pub carrier: u16,
    pub carrier_extension: Option<u16>,
}

impl IrregularChannel {
    fn read(r: &mut Reader) -> Option<IrregularChannel> {
        let id = r.take(5)? as u8;
        let characteristics = ChannelCharacteristics::read(r)?;
        let carrier = r.take(12)? as u16;
        let carrier_extension = r.flag()?.then(|| r.take(10)).flatten();
        Some(IrregularChannel {
            id,
            characteristics,
            carrier,
            carrier_extension: carrier_extension.map(|v| v as u16),
        })
    }
}

impl fmt::Display for IrregularChannel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "channel {} carrier {} {}",
            self.id, self.carrier, self.characteristics
        )
    }
}

/// D-NWRK-BROADCAST EXTENSION (18.4.1.4.1b): channel classes and irregular channels of the
/// serving cell and of the CA neighbour cells (cell identifier 5 bits).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BroadcastExt {
    pub classes: Vec<ChannelClass>,
    pub neighbour_classes: Vec<(u8, ChannelClass)>,
    pub irregular: Vec<IrregularChannel>,
    pub neighbour_irregular: Vec<(u8, IrregularChannel)>,
}

/// A type 2 count (P-bit and `n` bits) and as many elements, without P-bits.
fn counted<T>(
    r: &mut Reader,
    n: usize,
    mut read: impl FnMut(&mut Reader) -> Option<T>,
) -> Option<Vec<T>> {
    let count = r.optional(n)?.unwrap_or(0);
    (0..count).map(|_| read(r)).collect()
}

impl BroadcastExt {
    fn read(r: &mut Reader) -> Option<BroadcastExt> {
        let mut b = BroadcastExt::default();
        if r.flag()? {
            b.classes = counted(r, 4, ChannelClass::read)?;
            b.neighbour_classes =
                counted(r, 5, |r| Some((r.take(5)? as u8, ChannelClass::read(r)?)))?;
            b.irregular = counted(r, 5, IrregularChannel::read)?;
            b.neighbour_irregular = counted(r, 6, |r| {
                Some((r.take(5)? as u8, IrregularChannel::read(r)?))
            })?;
            // Two reserved type 2 elements of 32 bits.
            r.optional(32)?;
            r.optional(32)?;
        }
        Some(b)
    }

    pub fn summary(&self) -> String {
        let mut parts = Vec::new();
        let list = |v: Vec<String>| v.join(", ");
        if !self.classes.is_empty() {
            parts.push(format!(
                "serving cell: {}",
                list(self.classes.iter().map(|c| c.to_string()).collect())
            ));
        }
        if !self.irregular.is_empty() {
            parts.push(format!(
                "irregular: {}",
                list(self.irregular.iter().map(|c| c.to_string()).collect())
            ));
        }
        if !self.neighbour_classes.is_empty() {
            parts.push(format!(
                "neighbours: {}",
                list(
                    self.neighbour_classes
                        .iter()
                        .map(|(cell, c)| format!("cell {cell} {c}"))
                        .collect()
                )
            ));
        }
        if !self.neighbour_irregular.is_empty() {
            parts.push(format!(
                "neighbour irregular: {}",
                list(
                    self.neighbour_irregular
                        .iter()
                        .map(|(cell, c)| format!("cell {cell} {c}"))
                        .collect()
                )
            ));
        }
        if parts.is_empty() {
            "no channel classes".to_string()
        } else {
            parts.join("  ")
        }
    }
}

/// What to remove from a neighbour or the serving cell (18.5.21c-e).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Removal {
    /// Cell identifier (5 bits CA, 8 bits DA); `None` for the serving cell.
    pub cell: Option<u8>,
    /// True if the whole neighbour cell is removed.
    pub whole_cell: bool,
    pub classes: Vec<u8>,
    pub channels: Vec<u8>,
}

impl Removal {
    fn read(r: &mut Reader, cell_bits: Option<usize>) -> Option<Removal> {
        let cell = match cell_bits {
            Some(n) => Some(r.take(n)? as u8),
            None => None,
        };
        let whole_cell = cell.is_some() && r.flag()?;
        let mut m = Removal {
            cell,
            whole_cell,
            classes: Vec::new(),
            channels: Vec::new(),
        };
        if !whole_cell {
            let n = r.take(4)?;
            m.classes = (0..n)
                .map(|_| r.take(4).map(|v| v as u8))
                .collect::<Option<_>>()?;
            let n = r.take(5)?;
            m.channels = (0..n)
                .map(|_| r.take(5).map(|v| v as u8))
                .collect::<Option<_>>()?;
        }
        Some(m)
    }
}

impl fmt::Display for Removal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.cell {
            Some(c) => write!(f, "cell {c}")?,
            None => write!(f, "serving cell")?,
        }
        if self.whole_cell {
            return write!(f, " (whole cell)");
        }
        let join = |v: &[u8]| v.iter().map(u8::to_string).collect::<Vec<_>>().join(" ");
        if !self.classes.is_empty() {
            write!(f, " classes {}", join(&self.classes))?;
        }
        if !self.channels.is_empty() {
            write!(f, " channels {}", join(&self.channels))?;
        }
        Ok(())
    }
}

/// D-NWRK-BROADCAST REMOVE (18.4.1.4.1c).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BroadcastRemove {
    pub ca: Vec<Removal>,
    pub da: Vec<Removal>,
    pub serving: Option<Removal>,
}

impl BroadcastRemove {
    fn read(r: &mut Reader) -> Option<BroadcastRemove> {
        let mut b = BroadcastRemove::default();
        if r.flag()? {
            b.ca = counted(r, 5, |r| Removal::read(r, Some(5)))?;
            b.da = counted(r, 8, |r| Removal::read(r, Some(8)))?;
            if r.flag()? {
                b.serving = Some(Removal::read(r, None)?);
            }
            r.optional(8)?;
            r.optional(8)?;
            r.optional(16)?;
            r.optional(32)?;
        }
        Some(b)
    }
}

/// Downlink MLE PDU.
#[derive(Debug, Clone, PartialEq)]
pub enum Mle {
    NwrkBroadcast(super::l3::NwrkBroadcast),
    NewCell(NewCell),
    PrepareFail(PrepareFail),
    BroadcastExt(BroadcastExt),
    /// D-RESTORE-ACK with its D-CALL RESTORE.
    RestoreAck(MleSdu),
    RestoreFail(u8),
    ChannelResponse(ChannelResponse),
    BroadcastRemove(BroadcastRemove),
    /// Extended PDU with another PDU type extension (0: D-NWRK-BROADCAST-DA, 2-15 reserved).
    Extended(u8),
    /// A PDU of this type shorter than its fields.
    Truncated(u8),
}

impl Mle {
    /// Reads the PDU after the protocol discriminator; `None` if not even the type is there.
    pub(super) fn parse(r: &mut Reader) -> Option<Mle> {
        let t = r.take(3)? as u8;
        let mle = match t {
            0 => r.take(2).and_then(|c| {
                let channel_command = c as u8;
                // O-bit, then the SDU without a P-bit.
                let sdu = match r.flag() {
                    Some(true) => Some(mm_sdu(r)?),
                    Some(false) | None => None,
                };
                Some(Mle::NewCell(NewCell {
                    channel_command,
                    sdu,
                }))
            }),
            1 => r.take(2).and_then(|c| {
                let sdu = match r.flag() {
                    Some(true) => Some(mm_sdu(r)?),
                    Some(false) | None => None,
                };
                Some(Mle::PrepareFail(PrepareFail {
                    cause: c as u8,
                    sdu,
                }))
            }),
            2 => super::l3::NwrkBroadcast::read(r).map(Mle::NwrkBroadcast),
            3 => BroadcastExt::read(r).map(Mle::BroadcastExt),
            4 => restore_sdu(r).map(Mle::RestoreAck),
            5 => r.take(2).map(|c| Mle::RestoreFail(c as u8)),
            6 => (|| {
                let c = ChannelResponse {
                    accepted: !r.flag()?,
                    reason: r.take(3)? as u8,
                    retry_delay: r.take(4)? as u8,
                };
                // Two reserved type 2 elements (8 bits) after the O-bit: not used, so a
                // cut one does not spoil the fields.
                if r.flag() == Some(true) {
                    let _ = r.optional(8).and_then(|_| r.optional(8));
                }
                Some(Mle::ChannelResponse(c))
            })(),
            _ => r.take(4).and_then(|x| match x {
                1 => BroadcastRemove::read(r).map(Mle::BroadcastRemove),
                x => Some(Mle::Extended(x as u8)),
            }),
        };
        Some(mle.unwrap_or(Mle::Truncated(t)))
    }

    pub fn pdu_type(&self) -> u8 {
        match self {
            Mle::NewCell(_) => 0,
            Mle::PrepareFail(_) => 1,
            Mle::NwrkBroadcast(_) => 2,
            Mle::BroadcastExt(_) => 3,
            Mle::RestoreAck(_) => 4,
            Mle::RestoreFail(_) => 5,
            Mle::ChannelResponse(_) => 6,
            Mle::BroadcastRemove(_) | Mle::Extended(_) => 7,
            Mle::Truncated(t) => *t & 7,
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Mle::BroadcastRemove(_) => "D-NWRK-BROADCAST REMOVE",
            Mle::Extended(0) => "D-NWRK-BROADCAST-DA",
            _ => MLE_NAMES[usize::from(self.pdu_type())],
        }
    }

    /// Description without the `MLE ` prefix (D-NWRK-BROADCAST: see [`super::l3::L3::summary`]).
    pub fn detail(&self) -> String {
        let name = self.name();
        match self {
            Mle::NewCell(n) => {
                let mut s = format!("{name}  {}", channel_command(n.channel_command));
                if let Some(sdu) = &n.sdu {
                    s += &format!("  | {sdu}");
                }
                s
            }
            Mle::PrepareFail(p) => {
                let mut s = format!("{name}  {}", fail_cause(p.cause));
                if let Some(sdu) = &p.sdu {
                    s += &format!("  | {sdu}");
                }
                s
            }
            Mle::BroadcastExt(b) => format!("{name}  {}", b.summary()),
            Mle::RestoreAck(sdu) => format!("{name}  | {sdu}"),
            Mle::RestoreFail(c) => format!("{name}  {}", fail_cause(*c)),
            Mle::ChannelResponse(c) => format!(
                "{name}  {}  {}  {}",
                if c.accepted { "accepted" } else { "rejected" },
                channel_request_reason(c.reason),
                retry_text(c.retry_delay)
            ),
            Mle::BroadcastRemove(b) => {
                let all: Vec<String> =
                    b.ca.iter()
                        .chain(&b.da)
                        .chain(&b.serving)
                        .map(|m| m.to_string())
                        .collect();
                if all.is_empty() {
                    format!("{name}  nothing to remove")
                } else {
                    format!("{name}  {}", all.join(", "))
                }
            }
            Mle::Extended(x) if *x != 0 => format!("{name}  extension {x} (reserved)"),
            Mle::Extended(_) => format!("{name}  (fields not decoded)"),
            Mle::Truncated(_) => format!("{name}  (truncated)"),
            Mle::NwrkBroadcast(_) => name.to_string(),
        }
    }

    /// True for the PDUs printed on their own `MLE` line and shown as activity (all but the
    /// periodic D-NWRK-BROADCAST and D-NWRK-BROADCAST EXTENSION).
    pub fn is_event(&self) -> bool {
        !matches!(self, Mle::NwrkBroadcast(_) | Mle::BroadcastExt(_))
    }
}

/// The SDU of D-RESTORE-ACK: a D-CALL RESTORE, read with or without an O-bit before it.
fn restore_sdu(r: &mut Reader) -> Option<MleSdu> {
    const CALL_RESTORE: u32 = 14;
    let rest = r.rest();
    let mut probe = Reader::new(rest);
    let starts = |p: &mut Reader| p.take(5) == Some(CALL_RESTORE);
    if !starts(&mut probe.clone()) {
        // With the O-bit (bluestation): `1` then the D-CALL RESTORE.
        if probe.flag() == Some(true) && starts(&mut probe.clone()) {
            r.skip(1)?;
        }
    }
    if r.remaining() == 0 {
        return None;
    }
    let n = r.remaining();
    Some(match Cmce::parse(r) {
        Some(c) => MleSdu::Cmce(Box::new(c)),
        None => MleSdu::Unreadable(n),
    })
}

#[cfg(test)]
mod tests {
    use super::super::l3::L3;
    use super::*;

    fn push(b: &mut Vec<u8>, v: u64, n: usize) {
        for i in (0..n).rev() {
            b.push((v >> i & 1) as u8);
        }
    }

    /// MLE discriminator and PDU type.
    fn head(t: u64) -> Vec<u8> {
        let mut b = Vec::new();
        push(&mut b, 5, 3);
        push(&mut b, t, 3);
        b
    }

    fn mle(b: &[u8]) -> Mle {
        match L3::parse(b) {
            Some(L3::Mle(m)) => m,
            other => panic!("{other:?}"),
        }
    }

    /// A D-CALL RESTORE: call 84, grant 1, permission and reset 0, no type 2 elements.
    fn call_restore(b: &mut Vec<u8>) {
        push(b, 14, 5);
        push(b, 84, 14);
        push(b, 1, 2);
        push(b, 0, 3);
    }

    #[test]
    fn new_cell_and_prepare_fail() {
        // Change immediately, with a D-LOCATION UPDATE COMMAND.
        let mut b = head(0);
        push(&mut b, 1, 2);
        push(&mut b, 1, 1);
        push(&mut b, 6, 4);
        let m = mle(&b);
        assert_eq!(
            m.detail(),
            "D-NEW CELL  change channel immediately  | MM D-LOCATION UPDATE COMMAND"
        );
        assert_eq!(
            L3::parse(&b).unwrap().summary(),
            format!("MLE {}", m.detail())
        );
        assert_eq!(
            (m.pdu_type(), m.name(), m.is_event()),
            (0, "D-NEW CELL", true)
        );
        // No channel change: no SDU (O-bit 0, or missing).
        let mut b = head(0);
        push(&mut b, 2, 2);
        push(&mut b, 0, 1);
        assert_eq!(mle(&b).detail(), "D-NEW CELL  no channel change");
        b.pop();
        assert_eq!(mle(&b).detail(), "D-NEW CELL  no channel change");
        // Follow the MAC, with a D-OTAR CCK PROVIDE: only the CCK identifier.
        let mut b = head(0);
        push(&mut b, 0, 2);
        push(&mut b, 1, 1);
        push(&mut b, 0, 4);
        push(&mut b, 0, 4);
        push(&mut b, 1, 1);
        push(&mut b, 1234, 16);
        push(&mut b, 1, 1);
        b.extend([1; 120]);
        let m = mle(&b);
        assert_eq!(
            m.detail(),
            "D-NEW CELL  follow MAC channel change  | MM D-OTAR CCK PROVIDE  CCK-id 1234 (future)"
        );
        let Mle::NewCell(n) = &m else { panic!() };
        let Some(MleSdu::Mm(sdu)) = &n.sdu else {
            panic!()
        };
        assert_eq!(sdu.pdu_type(), 0);
        // Reserved channel command; an O-bit with nothing after it, a cut command.
        let mut b = head(0);
        push(&mut b, 3, 2);
        assert_eq!(mle(&b).detail(), "D-NEW CELL  reserved channel command");
        push(&mut b, 1, 1);
        assert_eq!(mle(&b), Mle::Truncated(0));
        assert_eq!(mle(&b).detail(), "D-NEW CELL  (truncated)");
        let mut b = head(0);
        push(&mut b, 1, 1);
        assert_eq!(mle(&b), Mle::Truncated(0));
        // An SDU of 3 bits: not even the MM type.
        let mut b = head(0);
        push(&mut b, 1, 2);
        push(&mut b, 1, 1);
        push(&mut b, 5, 3);
        assert_eq!(
            mle(&b).detail(),
            "D-NEW CELL  change channel immediately  | unreadable SDU (3 bits)"
        );

        // D-PREPARE-FAIL with a D-LOCATION UPDATE REJECT, and without SDU.
        let mut b = head(1);
        push(&mut b, 2, 2);
        push(&mut b, 1, 1);
        push(&mut b, 7, 4);
        push(&mut b, 3, 3);
        push(&mut b, 9, 5);
        push(&mut b, 0, 1);
        let m = mle(&b);
        assert!(
            m.detail().starts_with(
                "D-PREPARE FAIL  MS not allowed on cell  | MM D-LOCATION UPDATE REJECT"
            ),
            "{}",
            m.detail()
        );
        assert!(
            m.detail().ends_with("cause 9  encryption no"),
            "{}",
            m.detail()
        );
        for (cause, text) in [
            (0, "enquiry not available or temporary break in service"),
            (1, "cell reselection type not supported"),
            (3, "restoration cannot be done on cell"),
        ] {
            let mut b = head(1);
            push(&mut b, cause, 2);
            assert_eq!(mle(&b).detail(), format!("D-PREPARE FAIL  {text}"));
        }
        let mut b = head(1);
        push(&mut b, 1, 1);
        assert_eq!(mle(&b), Mle::Truncated(1));
    }

    #[test]
    fn restore_ack_and_fail() {
        // Without the O-bit (Wireshark) and with it (bluestation): the same D-CALL RESTORE.
        let mut b = head(4);
        call_restore(&mut b);
        let plain = mle(&b);
        let mut b = head(4);
        push(&mut b, 1, 1);
        call_restore(&mut b);
        let with_obit = mle(&b);
        assert_eq!(plain, with_obit);
        let Mle::RestoreAck(MleSdu::Cmce(c)) = &plain else {
            panic!("{plain:?}")
        };
        assert_eq!(c.call(), Some(84));
        assert!(
            plain
                .detail()
                .starts_with("D-RESTORE ACK  | CMCE D-CALL RESTORE  call 84"),
            "{}",
            plain.detail()
        );
        // A 1 not followed by a D-CALL RESTORE is not an O-bit.
        let mut b = head(4);
        push(&mut b, 0b1_00000, 6);
        assert!(matches!(mle(&b), Mle::RestoreAck(MleSdu::Cmce(_))));
        // A D-CALL RESTORE cut short, or nothing.
        let mut b = head(4);
        push(&mut b, 14, 5);
        push(&mut b, 84, 10);
        assert_eq!(
            mle(&b).detail(),
            "D-RESTORE ACK  | unreadable SDU (15 bits)"
        );
        assert_eq!(mle(&head(4)), Mle::Truncated(4));

        let mut b = head(5);
        push(&mut b, 3, 2);
        assert_eq!(
            mle(&b).detail(),
            "D-RESTORE FAIL  restoration cannot be done on cell"
        );
        assert_eq!(mle(&b).pdu_type(), 5);
        assert_eq!(mle(&head(5)), Mle::Truncated(5));
    }

    #[test]
    fn channel_response() {
        let mut b = head(6);
        push(&mut b, 1, 1);
        push(&mut b, 2, 3);
        push(&mut b, 12, 4);
        let m = mle(&b);
        assert_eq!(
            m.detail(),
            "D-CHANNEL RESPONSE  rejected  current channel improvable  retry after 300 s"
        );
        assert_eq!(
            m,
            Mle::ChannelResponse(ChannelResponse {
                accepted: false,
                reason: 2,
                retry_delay: 12
            })
        );
        // Accepted, with the O-bit and both reserved elements.
        let mut b = head(6);
        push(&mut b, 0, 1);
        push(&mut b, 1, 3);
        push(&mut b, 0, 4);
        push(&mut b, 1, 1);
        push(&mut b, 0x1ff, 9);
        push(&mut b, 0x1ff, 9);
        assert_eq!(
            mle(&b).detail(),
            "D-CHANNEL RESPONSE  accepted  current channel relinquishable  retry without delay"
        );
        // A reserved element cut short: still read (the fields are there).
        b.truncate(b.len() - 4);
        assert!(matches!(mle(&b), Mle::ChannelResponse(_)));
        for (reason, delay, text) in [
            (0, 15, "unspecified  retry not permitted"),
            (
                3,
                13,
                "higher level of service requested  retry delay reserved 13",
            ),
            (5, 7, "reserved reason  retry after 40 s"),
            (4, 1, "reserved reason  retry after 5 s"),
        ] {
            let mut b = head(6);
            push(&mut b, 0, 1);
            push(&mut b, reason, 3);
            push(&mut b, delay, 4);
            assert_eq!(
                mle(&b).detail(),
                format!("D-CHANNEL RESPONSE  accepted  {text}")
            );
        }
        let mut b = head(6);
        push(&mut b, 0, 7);
        assert_eq!(mle(&b), Mle::Truncated(6));
        assert_eq!(retry_delay_s(11), Some(120));
        assert_eq!(retry_delay_s(14), None);
    }

    /// Channel characteristics: modulation, bandwidth, MS power, RX level, 5 reserved bits.
    fn characteristics(b: &mut Vec<u8>, m: u64, bw: u64, ms: u64, rx: u64) {
        push(b, m, 3);
        push(b, bw, 3);
        push(b, ms, 3);
        push(b, rx, 4);
        push(b, 0b11111, 5);
    }

    #[test]
    fn broadcast_extension() {
        let mut b = head(3);
        push(&mut b, 1, 1);
        // One serving cell class: class 1, π/4-DQPSK 25 kHz, 30 dBm, -110 dBm, 0 dB.
        push(&mut b, 1, 1);
        push(&mut b, 1, 4);
        push(&mut b, 1, 4);
        characteristics(&mut b, 0, 0, 4, 3);
        push(&mut b, 16, 5);
        // One neighbour class: cell 3, class 2, D8PSK 50 kHz, no MS power, -50 dBm, reserved.
        push(&mut b, 1, 1);
        push(&mut b, 1, 5);
        push(&mut b, 3, 5);
        push(&mut b, 2, 4);
        characteristics(&mut b, 1, 1, 0, 15);
        push(&mut b, 0, 5);
        // One irregular channel: 4, carrier 500 with extension; QAM 150 kHz, 45 dBm.
        push(&mut b, 1, 1);
        push(&mut b, 1, 5);
        push(&mut b, 4, 5);
        characteristics(&mut b, 2, 3, 7, 0);
        push(&mut b, 500, 12);
        push(&mut b, 1, 1);
        push(&mut b, 0x123, 10);
        // One neighbour irregular channel: cell 9, channel 6, reserved modulation and band.
        push(&mut b, 1, 1);
        push(&mut b, 1, 6);
        push(&mut b, 9, 5);
        push(&mut b, 6, 5);
        characteristics(&mut b, 5, 6, 1, 1);
        push(&mut b, 77, 12);
        push(&mut b, 0, 1);
        // Reserved: one present, one absent.
        push(&mut b, 1, 1);
        push(&mut b, 0, 32);
        push(&mut b, 0, 1);
        let m = mle(&b);
        assert_eq!(
            m.detail(),
            "D-NWRK-BROADCAST EXT  serving cell: class 1 π/4-DQPSK 25 kHz MS 30 dBm min -110 dBm \
             power +0 dB  irregular: channel 4 carrier 500 QAM 150 kHz MS 45 dBm min -125 dBm  \
             neighbours: cell 3 class 2 D8PSK 50 kHz min -50 dBm power reserved  neighbour \
             irregular: cell 9 channel 6 carrier 77 modulation 5 bandwidth 6 MS 15 dBm min -120 dBm"
        );
        assert!(!m.is_event());
        let Mle::BroadcastExt(x) = &m else { panic!() };
        assert_eq!(x.irregular[0].carrier_extension, Some(0x123));
        assert_eq!(x.neighbour_irregular[0].1.carrier_extension, None);
        assert_eq!(x.classes[0].relative_power_db(), Some(0));
        assert_eq!(x.neighbour_classes[0].1.relative_power_db(), None);
        // Power limits of table 18.28.
        for (raw, db) in [(4, None), (5, Some(-22)), (27, Some(22)), (28, None)] {
            let mut c = x.classes[0];
            c.relative_power = raw;
            assert_eq!(c.relative_power_db(), db);
        }
        // No optional elements; counts absent; a class cut short.
        let mut b = head(3);
        push(&mut b, 0, 1);
        assert_eq!(mle(&b).detail(), "D-NWRK-BROADCAST EXT  no channel classes");
        assert_eq!(mle(&head(3)), Mle::Truncated(3));
        let mut b = head(3);
        push(&mut b, 1, 1);
        push(&mut b, 0, 6);
        assert_eq!(mle(&b).detail(), "D-NWRK-BROADCAST EXT  no channel classes");
        let mut b = head(3);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 2, 4);
        push(&mut b, 1, 4);
        characteristics(&mut b, 0, 0, 4, 3);
        push(&mut b, 16, 5);
        assert_eq!(mle(&b), Mle::Truncated(3));
    }

    #[test]
    fn extended_pdus() {
        let mut b = head(7);
        push(&mut b, 1, 4);
        push(&mut b, 1, 1);
        // Two CA cells: cell 3 whole; cell 4 class 5 and channels 1, 2.
        push(&mut b, 1, 1);
        push(&mut b, 2, 5);
        push(&mut b, 3, 5);
        push(&mut b, 1, 1);
        push(&mut b, 4, 5);
        push(&mut b, 0, 1);
        push(&mut b, 1, 4);
        push(&mut b, 5, 4);
        push(&mut b, 2, 5);
        push(&mut b, 1, 5);
        push(&mut b, 2, 5);
        // One DA cell (8-bit identifier) whole.
        push(&mut b, 1, 1);
        push(&mut b, 1, 8);
        push(&mut b, 200, 8);
        push(&mut b, 1, 1);
        // Serving cell: channel 7.
        push(&mut b, 1, 1);
        push(&mut b, 0, 4);
        push(&mut b, 1, 5);
        push(&mut b, 7, 5);
        push(&mut b, 0, 4);
        let m = mle(&b);
        assert_eq!(
            m.detail(),
            "D-NWRK-BROADCAST REMOVE  cell 3 (whole cell), cell 4 classes 5 channels 1 2, \
             cell 200 (whole cell), serving cell channels 7"
        );
        assert_eq!((m.pdu_type(), m.is_event()), (7, true));
        // Nothing to remove; cut short.
        let mut b = head(7);
        push(&mut b, 1, 4);
        push(&mut b, 0, 1);
        assert_eq!(
            mle(&b).detail(),
            "D-NWRK-BROADCAST REMOVE  nothing to remove"
        );
        let mut b = head(7);
        push(&mut b, 1, 4);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 1, 5);
        push(&mut b, 4, 5);
        assert_eq!(mle(&b), Mle::Truncated(7));
        // D-NWRK-BROADCAST-DA by name, reserved extensions, no extension.
        let mut b = head(7);
        push(&mut b, 0, 4);
        assert_eq!(
            mle(&b).detail(),
            "D-NWRK-BROADCAST-DA  (fields not decoded)"
        );
        let mut b = head(7);
        push(&mut b, 9, 4);
        assert_eq!(mle(&b).detail(), "MLE extended PDU  extension 9 (reserved)");
        assert_eq!(mle(&head(7)), Mle::Truncated(7));
        assert_eq!(mle(&head(7)).detail(), "MLE extended PDU  (truncated)");
        // Not even the PDU type.
        let mut b = Vec::new();
        push(&mut b, 5, 3);
        push(&mut b, 1, 2);
        assert_eq!(L3::parse(&b), Some(L3::Malformed { pdisc: 5 }));
    }
}
