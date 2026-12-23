//! Control signalling block (ETSI TS 102 361-1, 7.1.1, and -2/-4 for Tier III; plus a few
//! Motorola Connect Plus messages seen in recordings): 96 BPTC bits with 80 bits of
//! content and a CRC-CCITT with the 0xA5A5 mask.

#[cfg(test)]
use super::bptc;
#[cfg(test)]
use super::crc::{MASK_CSBK, MASK_MBC_HEADER};
use super::crc::{bits_to_bytes, crc_ccitt, stored_crc_ccitt};

/// C_BCAST announcement type: adjacent site information (ETSI TS 102 361-4, 7.2.19.7).
pub const BCAST_ADJACENT_SITE: u8 = 0b00110;
/// Backwards-compatible alias for the old (incorrect) name of type 6.
pub const BCAST_ABSOLUTE_FREQUENCY: u8 = BCAST_ADJACENT_SITE;
/// C_BCAST announcement type: logical channel/frequency relationship (MBC with CdefParms).
pub const BCAST_CHAN_FREQ: u8 = 0b00101;

pub const CSBKO_UU_V_REQ: u8 = 0x04;
pub const CSBKO_UU_ANS_RSP: u8 = 0x05;
pub const CSBKO_CT_CSBK: u8 = 0x07;
pub const CSBKO_NACK_RSP: u8 = 0x26;
pub const CSBKO_BS_DWN_ACT: u8 = 0x38;
pub const CSBKO_PRE_CSBK: u8 = 0x3D;
/// Motorola Connect Plus FID.
pub const FID_CONNECT_PLUS: u8 = 0x06;
/// Motorola Capacity Plus FID.
pub const FID_CAPACITY_PLUS: u8 = 0x10;

/// Tier/network flavour of a CSBK.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CsbkTier {
    Standard,
    TierIii,
    ConnectPlus,
    CapacityPlus,
    Other,
}

/// Kind of a traffic channel grant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GrantKind {
    Voice,
    Data,
}

/// An over-the-air logical channel number to frequency mapping broadcast by C_BCAST
/// (Chan_Freq header followed by a BC_AP multi-block continuation carrying CdefParms).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AbsoluteFrequency {
    pub lcn: u16,
    /// Raw TX frequency (MS transmit / uplink) in 125 Hz steps.
    pub tx_raw: u32,
    /// Raw RX frequency (MS receive / downlink) in 125 Hz steps; zero if not announced.
    pub rx_raw: u32,
}

impl AbsoluteFrequency {
    /// Downlink frequency in Hz (RX when announced, otherwise TX).
    pub fn freq_hz(self) -> f64 {
        let raw = if self.rx_raw != 0 {
            self.rx_raw
        } else {
            self.tx_raw
        };
        f64::from(raw) * 125.0
    }

    /// Transmit (uplink) frequency in Hz.
    pub fn tx_hz(self) -> f64 {
        f64::from(self.tx_raw) * 125.0
    }

    /// Receive (downlink) frequency in Hz.
    pub fn rx_hz(self) -> f64 {
        f64::from(self.rx_raw) * 125.0
    }
}

/// C_BCAST Adjacent_Site announcement (announcement type 6), per ETSI TS 102 361-4 7.2.19.7.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BroadcastAdjacentSite {
    /// Most significant 14 bits of the adjacent TSCC's System Identity Code (the PAR bits are
    /// omitted on air).
    pub neighbor_syscode_hi: u16,
    pub neighbor_network: u16,
    pub neighbor_site: u16,
    /// CH_ADJ: 12-bit logical/physical channel number of the adjacent site's control channel.
    pub channel: u16,
    pub active_connection_valid: bool,
    pub active_connection: bool,
    pub confirmed_priority: u8,
    pub adjacent_priority: u8,
}

/// Details of a CSBK block whose CRC did not match under a mask.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CsbkCrcError {
    pub bytes: [u8; 10],
    pub stored_crc: u16,
    pub expected_crc: u16,
    pub calculated_crc: u16,
    pub mask: u16,
}

/// Formats a CSBK CRC failure for logs and the event panel.
pub fn format_csbk_crc_failure(
    bytes: &[u8; 10],
    stored_crc: u16,
    calculated_crc: u16,
    xor_mask: u16,
) -> String {
    let hex: String = bytes.iter().map(|b| format!("{b:02X}")).collect();
    format!(
        "{hex} | stored=0x{stored_crc:04X} | calc_unmasked=0x{calculated_crc:04X} | xor_mask=0x{xor_mask:04X}"
    )
}

/// Parses the 16-bit C_SYSCode into (network, site), both 1-based as in Short LC parameters.
pub fn syscode_network_site(system_id: u16) -> (u16, u16) {
    let raw = system_id >> 2;
    let model = (raw >> 12) & 0x03;
    let (net_bits, site_bits) = match model {
        0 => (9u32, 3u32),
        1 => (7, 5),
        2 => (4, 8),
        _ => (2, 10),
    };
    let site_mask = (1u16 << site_bits) - 1;
    let net_mask = (1u16 << net_bits) - 1;
    let site = (raw & site_mask) + 1;
    let network = ((raw >> site_bits) & net_mask) + 1;
    (network, site)
}

fn broadcast_adjacent_site(data: &[u8; 8]) -> Option<BroadcastAdjacentSite> {
    let v = u64::from_be_bytes(*data);
    if field(v, 0, 5) as u8 != BCAST_ADJACENT_SITE {
        return None;
    }
    let neighbor_syscode_hi = field(v, 5, 14) as u16;
    let channel = (field(v, 52, 12) & 0x0FFF) as u16;
    if channel == 0 || channel == 0x0FFF {
        return None;
    }
    let (neighbor_network, neighbor_site) = syscode_network_site(neighbor_syscode_hi << 2);
    Some(BroadcastAdjacentSite {
        neighbor_syscode_hi,
        neighbor_network,
        neighbor_site,
        channel,
        active_connection_valid: field(v, 40, 1) != 0,
        active_connection: field(v, 41, 1) != 0,
        confirmed_priority: field(v, 42, 3) as u8,
        adjacent_priority: field(v, 45, 3) as u8,
    })
}

/// True when the 10 content bytes have the shape of a single-block Tier III CSBK that can be
/// used as a fallback when the CRC is scrambled or non-standard: LB set, FID 0 and a known
/// control-channel opcode.
pub fn is_plausible_tier_iii_csbk(bytes: &[u8; 10]) -> bool {
    bytes[0] & 0x80 != 0
        && matches!(
            bytes[0] & 0x3F,
            0x19 | 0x1C
                | 0x1D
                | 0x1F
                | 0x20..=0x23
                | 0x28
                | 0x2E
                | 0x30..=0x37
        )
}

/// Normalizes a fallback Tier III CSBK whose FID octet carried non-standard flags to the
/// standard FID 0 so downstream Tier III decoding applies.
pub fn normalize_fallback_tier_iii(csbk: Csbk) -> Csbk {
    if csbk.fid == 0 {
        csbk
    } else {
        Csbk { fid: 0, ..csbk }
    }
}

/// Parses a multi-block C_BCAST Chan_Freq continuation (BC_AP, CdefParms) into LCN and
/// downlink frequency. `payload` is the assembled continuation payload before the final CRC.
pub fn mbc_absolute_frequency(header: &Csbk, payload: &[u8]) -> Option<AbsoluteFrequency> {
    if header.fid != 0 || header.opcode != 0x28 || payload.len() < 10 {
        return None;
    }
    let v = u64::from_be_bytes(header.data);
    if field(v, 0, 5) as u8 != BCAST_CHAN_FREQ {
        return None;
    }
    let bits = |start: usize, len: usize| -> Option<u64> {
        if start + len > payload.len() * 8 {
            return None;
        }
        let mut value = 0u64;
        for index in start..start + len {
            let bit = payload[index / 8] >> (7 - index % 8) & 1;
            value = value << 1 | u64::from(bit);
        }
        Some(value)
    };
    let cdef_type = bits(16, 4)? as u8;
    if cdef_type != 0 {
        return None;
    }
    let lcn = bits(22, 12)? as u16;
    let tx_mhz = bits(34, 10)?;
    let tx_step = bits(44, 13)?;
    let rx_mhz = bits(57, 10)?;
    let rx_step = bits(67, 13)?;
    let rx_hz = rx_mhz * 1_000_000 + rx_step * 125;
    let tx_hz = tx_mhz * 1_000_000 + tx_step * 125;
    if lcn == 0 || lcn == 0x0FFF || (rx_hz == 0 && tx_hz == 0) {
        return None;
    }
    Some(AbsoluteFrequency {
        lcn,
        tx_raw: (tx_hz / 125) as u32,
        rx_raw: (rx_hz / 125) as u32,
    })
}

/// A structured traffic channel grant (Tier III, Connect Plus or Capacity Plus).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Grant {
    pub kind: GrantKind,
    pub group: bool,
    pub target: u32,
    pub source: u32,
    /// Physical channel number (Tier III) or LCN (Connect Plus).
    pub channel: u16,
    pub timeslot: u8,
    pub emergency: bool,
    pub late_entry: bool,
    pub offset: bool,
    pub high_rate: bool,
    pub call_direction: bool,
}

/// An adjacent site entry (Connect Plus).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdjacentSite {
    pub site: u8,
}

/// A call end notification.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CallEndInfo {
    pub source: u32,
    pub target: u32,
    pub reason: Option<u8>,
}

/// Pre_CSBK announcement.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PreCsbk {
    pub data: bool,
    pub group: bool,
    pub blocks: u8,
    pub target: u32,
    pub source: u32,
}

/// UU_V_Req (unit-to-unit voice request).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UuVoiceRequest {
    pub service_options: u8,
    pub target: u32,
    pub source: u32,
}

/// UU_Ans_Rsp (unit-to-unit answer).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UuAnswer {
    pub service_options: u8,
    pub proceed: bool,
    pub target: u32,
    pub source: u32,
}

/// NACK response.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NackRsp {
    pub additional_info: bool,
    pub source_type: bool,
    pub service_type: u8,
    pub reason: u8,
    pub source: u32,
    pub target: u32,
}

/// BS_Dwn_Act (base station downstream activity).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BsDownAct {
    pub bs_address: u32,
    pub source_address: u32,
}

/// Tier III / standard system and control signalling messages.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CsbkSystem {
    Aloha {
        active_conn: bool,
        offset: bool,
        mask: u8,
        service_function: u8,
        rand_wait: u8,
        reg: bool,
        backoff: u8,
        system_id: u16,
        ms_address: u32,
    },
    Broadcast {
        announcement_type: u8,
        broadcast_params1: u16,
        reg: bool,
        backoff: u8,
        system_id: u16,
        broadcast_params2: u32,
        /// Parsed adjacent-site information (announcement type 6).
        adjacent_site: Option<BroadcastAdjacentSite>,
    },
    Ahoy {
        service_options: u8,
        service_kind_flag: bool,
        als: bool,
        group: bool,
        uab: u8,
        service_kind: u8,
        target: u32,
        source: u32,
    },
    RandomAccess {
        service_options: u8,
        proxy: bool,
        service_kind: u8,
        target: u32,
        source: u32,
    },
    Ack {
        response_info: u8,
        reason: u16,
        target: u32,
        additional: [u8; 3],
    },
    Clear {
        group: bool,
        channel: u16,
        target: u32,
        source: u32,
    },
    Protect {
        group: bool,
        protect_kind: u8,
        target: u32,
        source: u32,
    },
    Other {
        opcode: u8,
        fid: u8,
    },
}

/// Motorola Capacity Plus structured messages.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CapacityPlus {
    SiteStatus {
        segment: u8,
        slot2: bool,
        rest_lsn: u8,
        activity: [u8; 7],
    },
    Neighbors {
        segment: u8,
        slot2: bool,
        rest_lsn: u8,
        asynchronous: bool,
        site: u8,
        count: u8,
        neighbors: [u8; 6],
    },
    Preamble {
        data: bool,
        group: bool,
        blocks: u8,
        target: u32,
        rest_lsn: u8,
        source: u16,
    },
    DataRevertAnnouncement {
        target: u16,
        window: u8,
        superframe: u8,
        flags: u8,
    },
    DataRevertGrant {
        target: u16,
        window: u8,
        superframe: u8,
    },
    VoiceGrant(Grant),
}

/// Motorola Connect Plus structured messages.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConnectPlus {
    AdjacentSites(Vec<AdjacentSite>),
    VoiceGrant(Grant),
    DataGrant(Grant),
    CallEnd(CallEndInfo),
}

/// Structured body of a CSBK.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CsbkBody {
    Grant(Grant),
    CallEnd(CallEndInfo),
    AdjacentSites(Vec<AdjacentSite>),
    System(CsbkSystem),
    PreCsbk(PreCsbk),
    UuVoiceRequest(UuVoiceRequest),
    UuAnswer(UuAnswer),
    NackRsp(NackRsp),
    BsDownAct(BsDownAct),
    ConnectPlus(ConnectPlus),
    CapacityPlus(CapacityPlus),
    Raw,
}

/// A CSBK with its tier and parsed structured body.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CsbkMessage {
    pub csbk: Csbk,
    pub tier: CsbkTier,
    pub body: CsbkBody,
}

fn field(v: u64, start: u32, len: u32) -> u32 {
    if len == 0 {
        return 0;
    }
    ((v >> (64 - start - len)) & ((1u64 << len) - 1)) as u32
}

fn u24(data: &[u8; 8], at: usize) -> u32 {
    u32::from_be_bytes([0, data[at], data[at + 1], data[at + 2]])
}

fn broadcast_announcement_name(announcement_type: u8) -> &'static str {
    match announcement_type {
        0 => "Ann_WD_TSCC",
        1 => "CallTimer_Parms",
        2 => "Vote_Now",
        3 => "Local_Time",
        4 => "MassReg",
        5 => "Chan_Freq",
        6 => "Adjacent_Site",
        7 => "Gen_Site_Params",
        30 | 31 => "Manufacturer_Specific",
        _ => "Reserved",
    }
}

/// A CSBK read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Csbk {
    /// Last block: last (or only) block of the message.
    pub last_block: bool,
    /// Protect bit.
    pub protect: bool,
    /// CSBK opcode, 6 bit.
    pub opcode: u8,
    pub fid: u8,
    /// The 8 content bytes after opcode and FID.
    pub data: [u8; 8],
}

impl Csbk {
    pub fn from_bytes(b: &[u8; 10]) -> Csbk {
        let mut data = [0u8; 8];
        data.copy_from_slice(&b[2..10]);
        Csbk {
            last_block: b[0] & 0x80 != 0,
            protect: b[0] & 0x40 != 0,
            opcode: b[0] & 0x3F,
            fid: b[1],
            data,
        }
    }

    pub fn to_bytes(&self) -> [u8; 10] {
        let mut b = [0u8; 10];
        b[0] = u8::from(self.last_block) << 7 | u8::from(self.protect) << 6 | self.opcode & 0x3F;
        b[1] = self.fid;
        b[2..].copy_from_slice(&self.data);
        b
    }

    fn u24(&self, at: usize) -> u32 {
        u32::from_be_bytes([0, self.data[at], self.data[at + 1], self.data[at + 2]])
    }

    /// Adjacent-site information announced by a C_BCAST Adjacent_Site message (type 6).
    pub fn broadcast_adjacent_site(&self) -> Option<BroadcastAdjacentSite> {
        if self.fid != 0 || self.opcode != 0x28 {
            return None;
        }
        broadcast_adjacent_site(&self.data)
    }

    /// Announcement type of a C_BCAST message, when this is one.
    pub fn broadcast_announcement_type(&self) -> Option<u8> {
        (self.fid == 0 && self.opcode == 0x28).then(|| self.data[0] >> 3)
    }

    /// Destination and source of the standard messages that have them in bytes 4-9 (UU_V_Req,
    /// UU_Ans_Rsp, NACK_Rsp, BS_Dwn_Act, Pre_CSBK).
    pub fn standard_ids(&self) -> Option<(u32, u32)> {
        (self.fid == 0
            && matches!(
                self.opcode,
                CSBKO_UU_V_REQ
                    | CSBKO_UU_ANS_RSP
                    | CSBKO_NACK_RSP
                    | CSBKO_BS_DWN_ACT
                    | CSBKO_PRE_CSBK
            ))
        .then(|| (self.u24(2), self.u24(5)))
    }

    /// Short name of the message.
    pub fn name(&self) -> String {
        match (self.fid, self.opcode) {
            (0, CSBKO_UU_V_REQ) => "UU_V_Req".into(),
            (0, CSBKO_UU_ANS_RSP) => "UU_Ans_Rsp".into(),
            (0, CSBKO_CT_CSBK) => "CT_CSBK".into(),
            (0, CSBKO_NACK_RSP) => "NACK_Rsp".into(),
            (0, CSBKO_BS_DWN_ACT) => "BS_Dwn_Act".into(),
            (0, CSBKO_PRE_CSBK) => "Pre_CSBK".into(),
            (0, 0x19) => "C_ALOHA".into(),
            (0, 0x1C) => "C_AHOY".into(),
            (0, 0x1F) => "C_RAND".into(),
            (0, 0x20) => "C_ACKD".into(),
            (0, 0x21) => "C_ACKU".into(),
            (0, 0x22) => "P_ACKD".into(),
            (0, 0x23) => "P_ACKU".into(),
            (0, 0x28) => "C_BCAST".into(),
            (0, 0x30) => "PV_GRANT".into(),
            (0, 0x31) => "TV_GRANT".into(),
            (0, 0x32) => "BTV_GRANT".into(),
            (0, 0x33) => "PD_GRANT".into(),
            (0, 0x34) => "TD_GRANT".into(),
            (FID_CONNECT_PLUS, 0x01) => "Con+ adjacent sites".into(),
            (FID_CONNECT_PLUS, 0x03) => "Con+ voice channel grant".into(),
            (FID_CONNECT_PLUS, 0x06) => "Con+ data channel grant".into(),
            (FID_CONNECT_PLUS, 0x0C) => "Con+ call end".into(),
            (FID_CAPACITY_PLUS, 0x29) => "Cap+ data revert announcement".into(),
            (FID_CAPACITY_PLUS, 0x2A) => "Cap+ data revert grant".into(),
            (FID_CAPACITY_PLUS, 0x3B) => "Cap+ neighbors".into(),
            (FID_CAPACITY_PLUS, 0x3D) => "Cap+ preamble".into(),
            (FID_CAPACITY_PLUS, 0x3E) => "Cap+ site status".into(),
            (fid, op) => format!("CSBKO {op:#04x} FID {fid:#04x}"),
        }
    }

    /// Description with the fields that can be read.
    pub fn describe(&self) -> String {
        let name = self.name();
        if let Some((dst, src)) = self.standard_ids() {
            if self.opcode == CSBKO_PRE_CSBK {
                let content = if self.data[0] & 0x80 != 0 {
                    "data"
                } else {
                    "CSBK"
                };
                let group = if self.data[0] & 0x40 != 0 {
                    "group"
                } else {
                    "individual"
                };
                return format!(
                    "{name} {content} {group}  {} blocks  to {dst} from {src}",
                    self.data[1]
                );
            }
            return format!("{name}  to {dst} from {src}");
        }
        if self.fid == FID_CONNECT_PLUS {
            match self.opcode {
                0x01 => {
                    let sites: Vec<String> = self.data[..5]
                        .iter()
                        .map(|b| b & 0x3F)
                        .filter(|b| *b != 0)
                        .map(|b| b.to_string())
                        .collect();
                    let list = if sites.is_empty() {
                        "none".to_string()
                    } else {
                        sites.join(" ")
                    };
                    return format!("{name}: {list}");
                }
                0x03 => {
                    let (src, dst) = (self.u24(0), self.u24(3));
                    let (lcn, ts, opt) =
                        (self.data[6] >> 4, (self.data[6] >> 3 & 1) + 1, self.data[7]);
                    let kind = match opt {
                        2 => "group",
                        3 => "private",
                        _ => "?",
                    };
                    return format!("{name} {kind}  to {dst} from {src}  LCN {lcn} TS {ts}");
                }
                0x06 => {
                    // Like DSD-FME: destination in bytes 2-4, LCN and slot in byte 5.
                    let (lcn, ts) = (self.data[3] >> 4, (self.data[3] >> 3 & 1) + 1);
                    return format!("{name}  to {}  LCN {lcn} TS {ts}", self.u24(0));
                }
                _ => {}
            }
        }
        if self.fid == FID_CAPACITY_PLUS {
            let d = &self.data;
            match self.opcode {
                0x29 | 0x2A => {
                    let target = u16::from_be_bytes([d[1], d[2]]);
                    let extra = if self.opcode == 0x29 {
                        format!("  flags {:#04x}", d[5])
                    } else {
                        String::new()
                    };
                    return format!(
                        "{name}  target {target}  window {}  superframe {}{extra}",
                        d[3], d[4]
                    );
                }
                0x3B => {
                    let count = usize::from(d[1] & 0x07).min(6);
                    let sites: Vec<String> = d[2..2 + count]
                        .iter()
                        .filter(|b| **b != 0)
                        .map(|b| b.to_string())
                        .collect();
                    let list = if sites.is_empty() {
                        "none".to_string()
                    } else {
                        sites.join(" ")
                    };
                    return format!(
                        "{name}  site {}  LSN {}  async {}  {list}",
                        (d[1] >> 3) & 0x0F,
                        d[0] & 0x1F,
                        d[1] & 0x80 != 0
                    );
                }
                0x3D => {
                    let target = self.u24(2);
                    let source = u16::from_be_bytes([d[6], d[7]]);
                    return format!(
                        "{name} {} {}  {} blocks  to {target} from {source}  LSN {}",
                        if d[0] & 0x80 != 0 { "data" } else { "CSBK" },
                        if d[0] & 0x40 != 0 {
                            "group"
                        } else {
                            "individual"
                        },
                        d[1],
                        d[5] & 0x1F
                    );
                }
                0x3E => {
                    let activity: String = d[1..8].iter().map(|b| format!("{b:02X}")).collect();
                    return format!(
                        "{name}  LSN {}  {}  activity {activity}",
                        d[0] & 0x1F,
                        if d[0] & 0x20 != 0 { "TS2" } else { "TS1" }
                    );
                }
                _ => {}
            }
        }
        let message = self.message();
        match &message.body {
            CsbkBody::Grant(g) => {
                let mut flags = Vec::new();
                if g.emergency {
                    flags.push("emergency");
                }
                if g.late_entry {
                    flags.push("late-entry");
                }
                if g.offset {
                    flags.push("offset");
                }
                if g.high_rate {
                    flags.push("high-rate");
                }
                if g.call_direction {
                    flags.push("reverse");
                }
                let suffix = if flags.is_empty() {
                    String::new()
                } else {
                    format!("  {}", flags.join(" "))
                };
                return format!(
                    "{name}  CH {} TS {}  target {}  source {}{suffix}",
                    g.channel, g.timeslot, g.target, g.source
                );
            }
            CsbkBody::System(CsbkSystem::Aloha {
                active_conn,
                offset,
                mask,
                service_function,
                rand_wait,
                reg,
                backoff,
                system_id,
                ms_address,
            }) => {
                let (network, site) = syscode_network_site(*system_id);
                return format!(
                    "C_ALOHA  net {network} site {site} (syscode 0x{system_id:04X})  \
                     MS {ms_address}  active_conn {active_conn}  reg {reg}  backoff {backoff}  \
                     mask {mask}  service {service_function}  rand_wait {rand_wait}  \
                     offset {offset}"
                );
            }
            CsbkBody::System(CsbkSystem::Broadcast {
                announcement_type,
                broadcast_params1,
                reg,
                backoff,
                system_id,
                broadcast_params2,
                adjacent_site,
            }) => {
                let kind = broadcast_announcement_name(*announcement_type);
                let (network, site) = syscode_network_site(*system_id);
                if let Some(adjacent) = adjacent_site {
                    return format!(
                        "C_BCAST {kind}  neighbor net {} site {} (sys 0x{:04X}..)  CH_ADJ {}  \
                         active_conn_info {} active_conn {}  confirmed_prio {}  \
                         adjacent_prio {}  sender net {network} site {site}  reg {reg}  \
                         backoff {backoff}",
                        adjacent.neighbor_network,
                        adjacent.neighbor_site,
                        adjacent.neighbor_syscode_hi,
                        adjacent.channel,
                        adjacent.active_connection_valid,
                        adjacent.active_connection,
                        adjacent.confirmed_priority,
                        adjacent.adjacent_priority,
                    );
                }
                if *announcement_type == BCAST_CHAN_FREQ {
                    let channel = broadcast_params2 & 0x0FFF;
                    return format!(
                        "C_BCAST {kind}  CH {channel}  sender net {network} site {site}  \
                         reg {reg}  backoff {backoff}  (absolute frequency in BC_AP block)"
                    );
                }
                return format!(
                    "C_BCAST {kind}  params1 0x{broadcast_params1:04X}  \
                     params2 0x{broadcast_params2:06X}  sender net {network} site {site}  \
                     reg {reg}  backoff {backoff}"
                );
            }
            CsbkBody::System(CsbkSystem::Ahoy {
                service_options,
                service_kind_flag,
                als,
                group,
                uab,
                service_kind,
                target,
                source,
            }) => {
                return format!(
                    "C_AHOY  {}  target {target}  source {source}  service_options 0x{service_options:02X}  \
                     service_kind {service_kind}  flag {service_kind_flag}  als {als}  uab {uab}",
                    if *group { "group" } else { "individual" }
                );
            }
            CsbkBody::System(CsbkSystem::RandomAccess {
                service_options,
                proxy,
                service_kind,
                target,
                source,
            }) => {
                return format!(
                    "C_RAND  target {target}  source {source}  service_options 0x{service_options:02X}  \
                     service_kind {service_kind}  proxy {proxy}"
                );
            }
            CsbkBody::System(CsbkSystem::Ack {
                response_info,
                reason,
                target,
                additional,
            }) => {
                let extra: String = additional.iter().map(|b| format!("{b:02X}")).collect();
                return format!(
                    "{name}  target {target}  response_info 0x{response_info:02X}  \
                     reason 0x{reason:03X}  extra {extra}"
                );
            }
            CsbkBody::System(CsbkSystem::Clear {
                group,
                channel,
                target,
                source,
            }) => {
                return format!(
                    "{name}  {}  CH {channel}  target {target}  source {source}",
                    if *group { "group" } else { "individual" }
                );
            }
            CsbkBody::System(CsbkSystem::Protect {
                group,
                protect_kind,
                target,
                source,
            }) => {
                return format!(
                    "{name}  {}  kind {protect_kind}  target {target}  source {source}",
                    if *group { "group" } else { "individual" }
                );
            }
            _ => {}
        }
        let hex: String = self.data.iter().map(|b| format!("{b:02X}")).collect();
        format!("{name}  {hex}")
    }

    /// Structured decoding of Tier II/Tier III, Connect Plus and Capacity Plus messages.
    pub fn message(&self) -> CsbkMessage {
        let mut msg = self.decode_message();
        msg.csbk = *self;
        msg
    }

    fn decode_message(&self) -> CsbkMessage {
        let data = &self.data;
        let mut tier = CsbkTier::Other;
        let body = if self.fid == FID_CONNECT_PLUS {
            tier = CsbkTier::ConnectPlus;
            match self.opcode {
                0x01 => {
                    let sites = data[..5]
                        .iter()
                        .map(|b| b & 0x3F)
                        .filter(|b| *b != 0)
                        .map(|site| AdjacentSite { site })
                        .collect();
                    CsbkBody::ConnectPlus(ConnectPlus::AdjacentSites(sites))
                }
                0x03 => {
                    let opt = data[7];
                    let src = u24(data, 0);
                    let dst = u24(data, 3);
                    let lcn = u16::from(data[6] >> 4);
                    let ts = (data[6] >> 3 & 1) + 1;
                    let grant = Grant {
                        kind: GrantKind::Voice,
                        group: opt == 2,
                        target: dst,
                        source: src,
                        channel: lcn,
                        timeslot: ts,
                        emergency: false,
                        late_entry: false,
                        offset: false,
                        high_rate: false,
                        call_direction: false,
                    };
                    CsbkBody::ConnectPlus(ConnectPlus::VoiceGrant(grant))
                }
                0x06 => {
                    let target = u24(data, 0);
                    let lcn = u16::from(data[3] >> 4);
                    let ts = (data[3] >> 3 & 1) + 1;
                    let grant = Grant {
                        kind: GrantKind::Data,
                        group: true,
                        target,
                        source: 0,
                        channel: lcn,
                        timeslot: ts,
                        emergency: false,
                        late_entry: false,
                        offset: false,
                        high_rate: false,
                        call_direction: false,
                    };
                    CsbkBody::ConnectPlus(ConnectPlus::DataGrant(grant))
                }
                0x0C => CsbkBody::ConnectPlus(ConnectPlus::CallEnd(CallEndInfo {
                    source: u24(data, 0),
                    target: u24(data, 3),
                    reason: Some(data[6]),
                })),
                _ => CsbkBody::Raw,
            }
        } else if self.fid == FID_CAPACITY_PLUS {
            tier = CsbkTier::CapacityPlus;
            match self.opcode {
                0x29 => CsbkBody::CapacityPlus(CapacityPlus::DataRevertAnnouncement {
                    target: u16::from_be_bytes([data[1], data[2]]),
                    window: data[3],
                    superframe: data[4],
                    flags: data[5],
                }),
                0x2A => CsbkBody::CapacityPlus(CapacityPlus::DataRevertGrant {
                    target: u16::from_be_bytes([data[1], data[2]]),
                    window: data[3],
                    superframe: data[4],
                }),
                0x3B => CsbkBody::CapacityPlus(CapacityPlus::Neighbors {
                    segment: data[0] >> 6,
                    slot2: data[0] & 0x20 != 0,
                    rest_lsn: data[0] & 0x1F,
                    asynchronous: data[1] & 0x80 != 0,
                    site: (data[1] >> 3) & 0x0F,
                    count: data[1] & 0x07,
                    neighbors: data[2..8].try_into().unwrap(),
                }),
                0x3D => CsbkBody::CapacityPlus(CapacityPlus::Preamble {
                    data: data[0] & 0x80 != 0,
                    group: data[0] & 0x40 != 0,
                    blocks: data[1],
                    target: u24(data, 2),
                    rest_lsn: data[5] & 0x1F,
                    source: u16::from_be_bytes([data[6], data[7]]),
                }),
                0x3E => CsbkBody::CapacityPlus(CapacityPlus::SiteStatus {
                    segment: data[0] >> 6,
                    slot2: data[0] & 0x20 != 0,
                    rest_lsn: data[0] & 0x1F,
                    activity: data[1..8].try_into().unwrap(),
                }),
                _ => CsbkBody::Raw,
            }
        } else if self.fid == 0 {
            match self.opcode {
                0x30..=0x37 => {
                    tier = CsbkTier::TierIii;
                    let first = u16::from(data[0]) << 8 | u16::from(data[1]);
                    let channel = first >> 4;
                    let logical = (first >> 3) & 1 != 0;
                    let mid = (first >> 2) & 1 != 0;
                    let emergency = (first >> 1) & 1 != 0;
                    let last = first & 1 != 0;
                    let (kind, group) = match self.opcode {
                        0x30 | 0x35 => (GrantKind::Voice, false),
                        0x31 | 0x32 => (GrantKind::Voice, true),
                        0x33 | 0x36 | 0x37 => (GrantKind::Data, false),
                        0x34 => (GrantKind::Data, true),
                        _ => (GrantKind::Data, true),
                    };
                    let grant = Grant {
                        kind,
                        group,
                        target: u24(data, 2),
                        source: u24(data, 5),
                        channel,
                        timeslot: if logical { 2 } else { 1 },
                        emergency,
                        late_entry: kind == GrantKind::Voice && mid,
                        offset: last,
                        high_rate: kind == GrantKind::Data && mid,
                        call_direction: kind == GrantKind::Data && last,
                    };
                    CsbkBody::Grant(grant)
                }
                CSBKO_PRE_CSBK => {
                    tier = CsbkTier::Standard;
                    CsbkBody::PreCsbk(PreCsbk {
                        data: data[0] & 0x80 != 0,
                        group: data[0] & 0x40 != 0,
                        blocks: data[1],
                        target: u24(data, 2),
                        source: u24(data, 5),
                    })
                }
                CSBKO_UU_V_REQ => {
                    tier = CsbkTier::Standard;
                    CsbkBody::UuVoiceRequest(UuVoiceRequest {
                        service_options: data[0],
                        target: u24(data, 2),
                        source: u24(data, 5),
                    })
                }
                CSBKO_UU_ANS_RSP => {
                    tier = CsbkTier::Standard;
                    CsbkBody::UuAnswer(UuAnswer {
                        service_options: data[0],
                        proceed: data[1] == 0x20,
                        target: u24(data, 2),
                        source: u24(data, 5),
                    })
                }
                CSBKO_NACK_RSP => {
                    tier = CsbkTier::Standard;
                    CsbkBody::NackRsp(NackRsp {
                        additional_info: data[0] & 0x80 != 0,
                        source_type: data[0] & 0x40 != 0,
                        service_type: data[0] & 0x3F,
                        reason: data[1],
                        source: u24(data, 2),
                        target: u24(data, 5),
                    })
                }
                CSBKO_BS_DWN_ACT => {
                    tier = CsbkTier::Standard;
                    CsbkBody::BsDownAct(BsDownAct {
                        bs_address: u24(data, 2),
                        source_address: u24(data, 5),
                    })
                }
                0x19 => {
                    tier = CsbkTier::TierIii;
                    let v = u64::from_be_bytes(*data);
                    CsbkBody::System(CsbkSystem::Aloha {
                        active_conn: field(v, 7, 1) != 0,
                        offset: field(v, 6, 1) != 0,
                        mask: field(v, 8, 5) as u8,
                        service_function: field(v, 13, 2) as u8,
                        rand_wait: field(v, 15, 4) as u8,
                        reg: field(v, 19, 1) != 0,
                        backoff: field(v, 20, 4) as u8,
                        system_id: field(v, 24, 16) as u16,
                        ms_address: field(v, 40, 24),
                    })
                }
                0x28 => {
                    tier = CsbkTier::TierIii;
                    let v = u64::from_be_bytes(*data);
                    CsbkBody::System(CsbkSystem::Broadcast {
                        announcement_type: field(v, 0, 5) as u8,
                        broadcast_params1: field(v, 5, 14) as u16,
                        reg: field(v, 19, 1) != 0,
                        backoff: field(v, 20, 4) as u8,
                        system_id: field(v, 24, 16) as u16,
                        broadcast_params2: field(v, 40, 24),
                        adjacent_site: broadcast_adjacent_site(data),
                    })
                }
                0x1C | 0x1D => {
                    tier = if self.opcode == 0x1D {
                        CsbkTier::TierIii
                    } else {
                        CsbkTier::Standard
                    };
                    CsbkBody::System(CsbkSystem::Ahoy {
                        service_options: data[0] & 0x7F,
                        service_kind_flag: data[0] & 0x80 != 0,
                        als: data[1] & 0x80 != 0,
                        group: data[1] & 0x40 != 0,
                        uab: (data[1] >> 4) & 0x03,
                        service_kind: data[1] & 0x0F,
                        target: u24(data, 2),
                        source: u24(data, 5),
                    })
                }
                0x1F => {
                    tier = CsbkTier::TierIii;
                    CsbkBody::System(CsbkSystem::RandomAccess {
                        service_options: data[0] >> 1,
                        proxy: data[0] & 1 != 0,
                        service_kind: data[1] & 0x0F,
                        target: u24(data, 2),
                        source: u24(data, 5),
                    })
                }
                0x20..=0x23 => {
                    tier = if self.opcode >= 0x22 {
                        CsbkTier::TierIii
                    } else {
                        CsbkTier::Standard
                    };
                    CsbkBody::System(CsbkSystem::Ack {
                        response_info: data[0] >> 1,
                        reason: u16::from((data[0] & 1) << 7) | u16::from(data[1] >> 1),
                        target: u24(data, 2),
                        additional: data[5..8].try_into().unwrap(),
                    })
                }
                0x2E => {
                    tier = CsbkTier::TierIii;
                    let first = u16::from(data[0]) << 8 | u16::from(data[1]);
                    CsbkBody::System(CsbkSystem::Clear {
                        group: data[0] & 0x40 != 0,
                        channel: first >> 4,
                        target: u24(data, 2),
                        source: u24(data, 5),
                    })
                }
                0x2F => {
                    tier = CsbkTier::TierIii;
                    CsbkBody::System(CsbkSystem::Protect {
                        group: data[0] & 0x40 != 0,
                        protect_kind: data[1],
                        target: u24(data, 2),
                        source: u24(data, 5),
                    })
                }
                0x2A | 0x39 => CsbkBody::System(CsbkSystem::Other {
                    opcode: self.opcode,
                    fid: self.fid,
                }),
                _ => CsbkBody::Raw,
            }
        } else {
            CsbkBody::Raw
        };
        CsbkMessage {
            csbk: *self,
            tier,
            body,
        }
    }
}

/// Decodes a CSBK block after BPTC, accepting the XOR mask if it is in `masks`.
pub fn decode_csbk_bits_masked(bits: &[u8; 96], masks: &[u16]) -> Result<Csbk, CsbkCrcError> {
    let bytes = bits_to_bytes(&bits[..80]);
    let mut raw = [0u8; 10];
    raw.copy_from_slice(&bytes);
    let stored = stored_crc_ccitt(bits);
    let calculated = crc_ccitt(&bits[..80]);
    let xor_mask = stored ^ calculated;
    if masks.contains(&xor_mask) {
        return Ok(Csbk::from_bytes(&raw));
    }
    let mask = masks.first().copied().unwrap_or(0);
    Err(CsbkCrcError {
        bytes: raw,
        stored_crc: stored,
        expected_crc: stored ^ mask,
        calculated_crc: calculated,
        mask,
    })
}

/// Decodes a CSBK block after BPTC and reports the CRC details on failure.
#[cfg(test)]
pub fn decode_csbk_bits_checked(bits: &[u8; 96], mask: u16) -> Result<Csbk, CsbkCrcError> {
    decode_csbk_bits_masked(bits, &[mask])
}

/// Decodes the 96 bits of a CSBK after BPTC; `None` if the CRC fails. `mask` is the
/// CRC mask: [`super::crc::MASK_CSBK`] for a CSBK,
/// [`super::crc::MASK_MBC_HEADER`] for the first block of a multi-block CSBK.
#[cfg(test)]
pub fn decode_csbk_bits(bits: &[u8; 96], mask: u16) -> Option<Csbk> {
    decode_csbk_bits_checked(bits, mask).ok()
}

/// Decodes a CSBK burst (or MBC header, according to `mask`) from its 196 bits; also returns
/// the bits corrected by BPTC.
#[cfg(test)]
pub fn decode_csbk_burst(received: &[u8; 196], mask: u16) -> Option<(Csbk, u32)> {
    let b = bptc::decode_196_96(received)?;
    Some((decode_csbk_bits(&b.bits, mask)?, b.corrected))
}

#[cfg(test)]
/// The 96 bits of a CSBK with its CRC.
pub fn encode_csbk_bits(csbk: &Csbk, mask: u16) -> [u8; 96] {
    let bytes = csbk.to_bytes();
    let mut bits = [0u8; 96];
    bits[..80].copy_from_slice(&super::crc::bytes_to_bits(&bytes));
    let crc = crc_ccitt(&bits[..80]) ^ mask;
    bits[80..].copy_from_slice(&super::crc::u64_to_bits(u64::from(crc), 16));
    bits
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csbk_roundtrip_and_description() {
        let mut data = [0u8; 8];
        data[0] = 0x40; // group, CSBK
        data[1] = 2;
        data[2..5].copy_from_slice(&[0, 0x07, 0xE1]);
        data[5..8].copy_from_slice(&[0, 0x0B, 0xBA]);
        let c = Csbk {
            last_block: true,
            protect: false,
            opcode: CSBKO_PRE_CSBK,
            fid: 0,
            data,
        };
        let bits = encode_csbk_bits(&c, MASK_CSBK);
        assert_eq!(decode_csbk_bits(&bits, MASK_CSBK), Some(c));
        let burst = bptc::encode_196_96(&bits);
        assert_eq!(decode_csbk_burst(&burst, MASK_CSBK), Some((c, 0)));
        // The first block of a multi-block CSBK has its own mask (0xAAAA).
        assert_eq!(decode_csbk_burst(&burst, MASK_MBC_HEADER), None);
        let mbc = bptc::encode_196_96(&encode_csbk_bits(&c, MASK_MBC_HEADER));
        assert_eq!(decode_csbk_burst(&mbc, MASK_MBC_HEADER), Some((c, 0)));
        assert_eq!(decode_csbk_burst(&mbc, MASK_CSBK), None);
        assert_eq!(
            c.describe(),
            "Pre_CSBK CSBK group  2 blocks  to 2017 from 3002"
        );
        // Con+ data channel grant (as in DSD-FME).
        let grant = Csbk {
            last_block: true,
            protect: false,
            opcode: 0x06,
            fid: FID_CONNECT_PLUS,
            data: [0x00, 0x30, 0x39, 0x28, 0, 0, 0, 0],
        };
        assert_eq!(
            grant.describe(),
            "Con+ data channel grant  to 12345  LCN 2 TS 2"
        );
        let mut bad = bits;
        bad[30] ^= 1;
        assert_eq!(decode_csbk_bits(&bad, MASK_CSBK), None);
    }

    fn csbk(opcode: u8, fid: u8, data: [u8; 8]) -> Csbk {
        Csbk {
            last_block: true,
            protect: false,
            opcode,
            fid,
            data,
        }
    }

    #[test]
    fn tier_iii_grants_parse_channel_slot_and_flags() {
        let mut data = [0u8; 8];
        // Channel 0x123, slot 2, emergency, offset; target 2017, source 3002.
        let first: u16 = 0x123 << 4 | 0x08 | 0x02 | 0x01;
        data[..2].copy_from_slice(&first.to_be_bytes());
        data[2..5].copy_from_slice(&[0, 0x07, 0xE1]);
        data[5..8].copy_from_slice(&[0, 0x0B, 0xBA]);
        let m = csbk(0x31, 0, data).message();
        assert_eq!(m.tier, CsbkTier::TierIii);
        let CsbkBody::Grant(g) = m.body else {
            panic!("{:?}", m.body);
        };
        assert_eq!((g.kind, g.group), (GrantKind::Voice, true));
        assert_eq!((g.channel, g.timeslot), (0x123, 2));
        assert!(g.emergency);
        assert!(g.offset);
        assert_eq!((g.target, g.source), (2017, 3002));
        // Data grant with high rate and call direction.
        let first: u16 = 7 << 4 | 0x04 | 0x01;
        let mut data = [0u8; 8];
        data[..2].copy_from_slice(&first.to_be_bytes());
        let CsbkBody::Grant(g) = csbk(0x34, 0, data).message().body else {
            panic!();
        };
        assert_eq!((g.kind, g.group, g.timeslot), (GrantKind::Data, true, 1));
        assert!(g.high_rate && g.call_direction);
        let CsbkBody::Grant(g) = csbk(0x30, 0, [0, 0, 0, 0, 0, 0, 0, 0]).message().body else {
            panic!();
        };
        assert_eq!((g.kind, g.group), (GrantKind::Voice, false));
    }

    #[test]
    fn tier_iii_system_messages_parse() {
        // C_ALOHA: system id 0x1234 and MS address 0xABCDEF.
        let mut data = [0u8; 8];
        data[3] = 0x12;
        data[4] = 0x34;
        data[5] = 0xAB;
        data[6] = 0xCD;
        data[7] = 0xEF;
        let m = csbk(0x19, 0, data).message();
        let CsbkBody::System(CsbkSystem::Aloha {
            system_id,
            ms_address,
            ..
        }) = m.body
        else {
            panic!("{:?}", m.body);
        };
        assert_eq!((system_id, ms_address), (0x1234, 0xABCDEF));
        // C_BCAST: announcement type 5, system id 0x4321.
        let mut data = [0u8; 8];
        data[0] = 5 << 3;
        data[3] = 0x43;
        data[4] = 0x21;
        let CsbkBody::System(CsbkSystem::Broadcast {
            announcement_type,
            system_id,
            ..
        }) = csbk(0x28, 0, data).message().body
        else {
            panic!();
        };
        assert_eq!((announcement_type, system_id), (5, 0x4321));
        // C_AHOY.
        let mut data = [0u8; 8];
        data[0] = 0x85;
        data[1] = 0x5A;
        let CsbkBody::System(CsbkSystem::Ahoy {
            service_options,
            service_kind_flag,
            als,
            group,
            uab,
            service_kind,
            ..
        }) = csbk(0x1D, 0, data).message().body
        else {
            panic!();
        };
        assert_eq!(
            (
                service_options,
                service_kind_flag,
                als,
                group,
                uab,
                service_kind
            ),
            (5, true, false, true, 1, 10)
        );
    }

    fn broadcast_data(
        announcement_type: u8,
        params1: u16,
        system_id: u16,
        params2: u32,
    ) -> [u8; 8] {
        let mut v = 0u64;
        v |= u64::from(announcement_type & 0x1F) << 59;
        v |= u64::from(params1 & 0x3FFF) << 45;
        v |= u64::from(system_id) << 24;
        v |= u64::from(params2 & 0x00FF_FFFF);
        v.to_be_bytes()
    }

    #[test]
    fn broadcast_adjacent_site_sample_parses_neighbor_and_lcn() {
        // Real off-air C_BCAST: A8 00 36 85 B6 D1 D7 C0 01 96.
        let data = [0x36, 0x85, 0xB6, 0xD1, 0xD7, 0xC0, 0x01, 0x96];
        let message = csbk(0x28, 0, data);
        let adjacent = message
            .broadcast_adjacent_site()
            .expect("adjacent site announcement");
        assert_eq!(adjacent.neighbor_syscode_hi, 0x342D);
        assert_eq!((adjacent.neighbor_network, adjacent.neighbor_site), (2, 46));
        assert_eq!(adjacent.channel, 406);
        assert!(adjacent.active_connection_valid);
        assert!(adjacent.active_connection);
        assert_eq!(
            (adjacent.confirmed_priority, adjacent.adjacent_priority),
            (0, 0)
        );
        let CsbkBody::System(CsbkSystem::Broadcast {
            announcement_type,
            reg,
            backoff,
            system_id,
            adjacent_site,
            ..
        }) = message.message().body
        else {
            panic!();
        };
        assert_eq!(announcement_type, BCAST_ADJACENT_SITE);
        assert!(reg);
        assert_eq!(backoff, 6);
        assert_eq!(system_id, 0xD1D7);
        assert_eq!(adjacent_site, Some(adjacent));
        let text = message.describe();
        assert!(text.contains("C_BCAST Adjacent_Site"), "{text}");
        assert!(text.contains("net 2 site 46"), "{text}");
        assert!(text.contains("CH_ADJ 406"), "{text}");
        assert!(text.contains("sender net 2 site 118"), "{text}");
    }

    #[test]
    fn real_tier_iii_csbk_crc_masks_do_not_match_standard_ccitt() {
        // The repeater scrambles the CRC; the XOR masks differ per block, so no constant
        // CRC-CCITT variant can match them. Fallback acceptance in link.rs keeps them decodable.
        for (packet, stored) in [
            ("99100900F6D1D5000000", 0xB1E8u16),
            ("99000900F6D1D7000000", 0xA783u16),
            ("A8003685B6D1D7C00196", 0x2B78u16),
        ] {
            let bytes: [u8; 10] =
                std::array::from_fn(|i| u8::from_str_radix(&packet[2 * i..2 * i + 2], 16).unwrap());
            let bits = super::super::crc::bytes_to_bits(&bytes);
            let calculated = crc_ccitt(&bits);
            assert_ne!(stored, calculated);
        }
        let sample1: [u8; 10] = [0x99, 0x10, 0x09, 0x00, 0xF6, 0xD1, 0xD5, 0, 0, 0];
        let calculated = crc_ccitt(&super::super::crc::bytes_to_bits(&sample1));
        assert_eq!(calculated, 0x350C);
        assert_eq!(0xB1E8 ^ calculated, 0x84E4);
    }

    #[test]
    fn broadcast_chan_freq_mbc_parses_tx_and_rx_freq() {
        // Header: C_BCAST announcement type 5 (Chan_Freq), system id 0x1234, CH_ADJ 406.
        let header = csbk(0x28, 0, broadcast_data(BCAST_CHAN_FREQ, 0, 0x1234, 406));
        let mut payload = [0u8; 10];
        let mut set = |start: usize, len: usize, value: u64| {
            for i in 0..len {
                let bit = (value >> (len - 1 - i) & 1) as u8;
                let index = start + i;
                payload[index / 8] |= bit << (7 - index % 8);
            }
        };
        set(16, 4, 0); // Cdeftype 0
        set(22, 12, 406);
        set(34, 10, 420); // TXMHz
        set(44, 13, 3_356); // +419.5 kHz in 125 Hz steps
        set(57, 10, 421); // RXMHz
        set(67, 13, 1_000); // +125 kHz
        let freq = mbc_absolute_frequency(&header, &payload).expect("absolute frequency");
        assert_eq!(freq.lcn, 406);
        assert_eq!(freq.tx_raw, 420 * 8_000 + 3_356);
        assert_eq!(freq.rx_raw, 421 * 8_000 + 1_000);
        assert!((freq.tx_hz() - 420_419_500.0).abs() < 1.0);
        assert!((freq.rx_hz() - 421_125_000.0).abs() < 1.0);
        assert!((freq.freq_hz() - 421_125_000.0).abs() < 1.0);
        // The Adjacent_Site header sample is not a Chan_Freq header.
        let adjacent = csbk(0x28, 0, [0x36, 0x85, 0xB6, 0xD1, 0xD7, 0xC0, 0x01, 0x96]);
        assert_eq!(mbc_absolute_frequency(&adjacent, &payload), None);
    }

    #[test]
    fn describe_shows_tier_iii_details() {
        let mut data = [0u8; 8];
        data[3] = 0xD1;
        data[4] = 0xD5;
        data[1] = 0x01; // rand_wait low bit
        data[2] = 0xF6;
        let aloha = csbk(0x19, 0, data).describe();
        assert!(aloha.contains("C_ALOHA"), "{aloha}");
        assert!(aloha.contains("net 2 site 118"), "{aloha}");
        assert!(aloha.contains("reg true"), "{aloha}");
        assert!(aloha.contains("backoff 6"), "{aloha}");
        let grant = csbk(0x31, 0, [0x12, 0x38, 0, 0x07, 0xE1, 0, 0x0B, 0xBA]).describe();
        assert!(grant.contains("TV_GRANT"), "{grant}");
        assert!(grant.contains("CH 291 TS 2"), "{grant}");
        assert!(grant.contains("target 2017"), "{grant}");
        assert!(grant.contains("source 3002"), "{grant}");
        let ahoy = csbk(0x1D, 0, [0x85, 0x5A, 0, 0, 100, 0, 0, 22]).describe();
        assert!(ahoy.contains("C_AHOY"), "{ahoy}");
        assert!(ahoy.contains("target 100"), "{ahoy}");
        assert!(ahoy.contains("source 22"), "{ahoy}");
    }

    #[test]
    fn syscode_model_decodes_network_and_site() {
        // Small model (01), network 0, site 4, PAR 0.
        let syscode = (0b01u16 << 14) | (4u16 << 2);
        assert_eq!(syscode_network_site(syscode), (1, 5));
    }

    #[test]
    fn connect_plus_messages_parse() {
        let sites = csbk(0x01, FID_CONNECT_PLUS, [0x41, 0x02, 0x83, 0, 0, 0, 0, 0]);
        let CsbkBody::ConnectPlus(ConnectPlus::AdjacentSites(sites)) = sites.message().body else {
            panic!();
        };
        assert_eq!(sites.len(), 3);
        assert_eq!(sites[0].site, 1);
        let mut data = [0u8; 8];
        data[0..3].copy_from_slice(&[0, 0, 22]); // source before destination (Con+)
        data[3..6].copy_from_slice(&[0, 0, 100]);
        data[6] = 0x28; // LCN 2, TS 2
        data[7] = 3; // private
        let CsbkBody::ConnectPlus(ConnectPlus::VoiceGrant(g)) =
            csbk(0x03, FID_CONNECT_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!(
            (g.kind, g.group, g.source, g.target, g.channel, g.timeslot),
            (GrantKind::Voice, false, 22, 100, 2, 2)
        );
        let data = [0, 0, 10, 0x40, 0, 0, 0, 0];
        let CsbkBody::ConnectPlus(ConnectPlus::DataGrant(g)) =
            csbk(0x06, FID_CONNECT_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!((g.kind, g.target, g.channel), (GrantKind::Data, 10, 4));
        let data = [0, 0, 7, 0, 0, 9, 0x55, 0];
        let CsbkBody::ConnectPlus(ConnectPlus::CallEnd(c)) =
            csbk(0x0C, FID_CONNECT_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!((c.source, c.target, c.reason), (7, 9, Some(0x55)));
    }

    #[test]
    fn capacity_plus_messages_parse() {
        let data = [0x41, 0x10, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        let CsbkBody::CapacityPlus(CapacityPlus::SiteStatus {
            segment,
            slot2,
            rest_lsn,
            activity,
        }) = csbk(0x3E, FID_CAPACITY_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!((segment, slot2, rest_lsn), (1, false, 1));
        assert_eq!(activity, [0x10, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
        let data = [0x23, 0x8B, 1, 2, 3, 4, 5, 6];
        let CsbkBody::CapacityPlus(CapacityPlus::Neighbors {
            slot2,
            asynchronous,
            site,
            count,
            neighbors,
            ..
        }) = csbk(0x3B, FID_CAPACITY_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!((slot2, asynchronous, site, count), (true, true, 1, 3));
        assert_eq!(neighbors, [1, 2, 3, 4, 5, 6]);
        let data = [0xC2, 3, 0, 0, 0x2A, 0x05, 0, 0x10];
        let CsbkBody::CapacityPlus(CapacityPlus::Neighbors {
            segment,
            rest_lsn,
            neighbors,
            ..
        }) = csbk(0x3B, FID_CAPACITY_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!((segment, rest_lsn, neighbors[2]), (3, 2, 0x2A));
        let data = [0xC4, 2, 0, 0, 0x2A, 0x07, 0, 0x20];
        let CsbkBody::CapacityPlus(CapacityPlus::Preamble {
            data,
            group,
            blocks,
            target,
            rest_lsn,
            source,
        }) = csbk(0x3D, FID_CAPACITY_PLUS, data).message().body
        else {
            panic!();
        };
        assert!(data && group);
        assert_eq!((blocks, target, rest_lsn, source), (2, 0x2A, 7, 0x20));
        let mut data = [0u8; 8];
        data[1] = 0;
        data[2] = 0x34;
        data[3] = 5;
        data[4] = 9;
        let CsbkBody::CapacityPlus(CapacityPlus::DataRevertAnnouncement {
            target,
            window,
            superframe,
            flags,
        }) = csbk(0x29, FID_CAPACITY_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!((target, window, superframe, flags), (0x34, 5, 9, 0));
        let CsbkBody::CapacityPlus(CapacityPlus::DataRevertGrant {
            target,
            window,
            superframe,
        }) = csbk(0x2A, FID_CAPACITY_PLUS, data).message().body
        else {
            panic!();
        };
        assert_eq!((target, window, superframe), (0x34, 5, 9));
    }
}
