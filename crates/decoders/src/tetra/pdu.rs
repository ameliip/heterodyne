//! TETRA lower MAC PDUs read from the type 1 bits (ETSI EN 300 392-2, clause 21): SYNC
//! (BSCH), ACCESS-ASSIGN (AACH), the MAC PDU type and, in full, SYSINFO with
//! D-MLE-SYSINFO (BNCH). The rest of the PDUs (MAC-RESOURCE beyond the address, LLC, MLE,
//! CMCE) belongs to the next block.

use std::fmt;

use super::coding::bits_value;

/// Field of `n` bits from `at`.
fn field(bits: &[u8], at: usize, n: usize) -> u32 {
    bits_value(&bits[at..at + n])
}

/// Position in the TDMA structure: timeslot (1-4), frame (1-18), multiframe (1-60).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TdmaTime {
    pub tn: u8,
    pub fn_: u8,
    pub mn: u8,
}

/// Timeslot in a hyperframe (60 multiframes of 18 frames of 4 timeslots).
const HYPERFRAME_SLOTS: i64 = 60 * 18 * 4;

impl TdmaTime {
    /// True if the three numbers are within their ranges.
    pub fn valid(self) -> bool {
        (1..=4).contains(&self.tn) && (1..=18).contains(&self.fn_) && (1..=60).contains(&self.mn)
    }

    fn index(self) -> i64 {
        (i64::from(self.mn) - 1) * 72 + (i64::from(self.fn_) - 1) * 4 + i64::from(self.tn) - 1
    }

    /// The time `slots` timeslots later (or earlier, if negative).
    pub fn advance(self, slots: i64) -> TdmaTime {
        let i = (self.index() + slots).rem_euclid(HYPERFRAME_SLOTS);
        TdmaTime {
            tn: (i % 4 + 1) as u8,
            fn_: ((i / 4) % 18 + 1) as u8,
            mn: (i / 72 + 1) as u8,
        }
    }

    /// True if the second block of a synchronization burst in this timeslot is the BNCH
    /// (9.5.2: frame 18, TN = 4 − ((MN + 3) mod 4)).
    pub fn is_bnch(self) -> bool {
        self.fn_ == 18 && i64::from(self.tn) == 4 - (i64::from(self.mn) + 3) % 4
    }
}

impl fmt::Display for TdmaTime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "TN {} FN {:>2} MN {:>2}", self.tn, self.fn_, self.mn)
    }
}

/// SYNC PDU of the BSCH with D-MLE-SYNC (21.4.4.2 and 18.4.2.1): 60 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyncPdu {
    pub system_code: u8,
    pub colour_code: u8,
    pub time: TdmaTime,
    pub sharing_mode: u8,
    pub reserved_frames: u8,
    pub u_plane_dtx: bool,
    pub frame18_extension: bool,
    pub mcc: u16,
    pub mnc: u16,
    pub neighbour_broadcast: u8,
    pub cell_service_level: u8,
    pub late_entry: bool,
}

impl SyncPdu {
    /// From the 60 type 1 bits of the BSCH; `None` if fewer bits are given.
    pub fn parse(bits: &[u8]) -> Option<SyncPdu> {
        if bits.len() < 60 {
            return None;
        }
        Some(SyncPdu {
            system_code: field(bits, 0, 4) as u8,
            colour_code: field(bits, 4, 6) as u8,
            time: TdmaTime {
                tn: field(bits, 10, 2) as u8 + 1,
                fn_: field(bits, 12, 5) as u8,
                mn: field(bits, 17, 6) as u8,
            },
            sharing_mode: field(bits, 23, 2) as u8,
            reserved_frames: field(bits, 25, 3) as u8,
            u_plane_dtx: bits[28] == 1,
            frame18_extension: bits[29] == 1,
            mcc: field(bits, 31, 10) as u16,
            mnc: field(bits, 41, 14) as u16,
            neighbour_broadcast: field(bits, 55, 2) as u8,
            cell_service_level: field(bits, 57, 2) as u8,
            late_entry: bits[59] == 1,
        })
    }

    pub fn summary(&self) -> String {
        format!(
            "SYNC  MCC {} MNC {} CC {}  system code {}",
            self.mcc, self.mnc, self.colour_code, self.system_code
        )
    }
}

/// Downlink usage indicator (21.4.7.2, table 21.78).
fn dl_usage(marker: u8) -> String {
    match marker {
        0 => "DL not assigned".into(),
        1 => "DL assigned control".into(),
        2 => "DL common control".into(),
        3 => "DL reserved".into(),
        m => format!("DL traffic {m}"),
    }
}

/// Access field: access code (A-D) and base frame length.
fn access_field(v: u8) -> String {
    format!("{}/{}", char::from(b'A' + (v >> 4 & 3)), v & 0xf)
}

/// ACCESS-ASSIGN PDU of the AACH (21.4.7.2): 14 bits; the meaning of the fields changes in
/// frame 18.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AccessAssign {
    pub header: u8,
    pub field1: u8,
    pub field2: u8,
    pub frame18: bool,
}

impl AccessAssign {
    pub fn parse(info: u16, frame18: bool) -> AccessAssign {
        AccessAssign {
            header: (info >> 12 & 3) as u8,
            field1: (info >> 6 & 0x3f) as u8,
            field2: (info & 0x3f) as u8,
            frame18,
        }
    }

    /// Downlink usage indicator, if present (outside frame 18 with a header other than 00;
    /// with 00 the downlink is common control).
    pub fn dl_usage_marker(&self) -> Option<u8> {
        match (self.frame18, self.header) {
            (false, 0) => Some(2),
            (false, _) => Some(self.field1),
            (true, _) => None,
        }
    }

    /// True if the timeslot is traffic (downlink usage indicator from 4 up).
    pub fn traffic(&self) -> bool {
        self.dl_usage_marker().is_some_and(|m| m >= 4)
    }

    pub fn summary(&self) -> String {
        let (f1, f2) = (access_field(self.field1), access_field(self.field2));
        let body = match (self.frame18, self.header) {
            (false, 0) => format!("DL common control  UL common  access {f1} {f2}"),
            (false, 1) => format!(
                "{}  UL common and assigned  access {f2}",
                dl_usage(self.field1)
            ),
            (false, 2) => format!("{}  UL assigned  access {f2}", dl_usage(self.field1)),
            (false, _) => format!(
                "{}  UL {}",
                dl_usage(self.field1),
                if self.field2 == 0 {
                    "not assigned".to_string()
                } else {
                    format!("traffic {}", self.field2)
                }
            ),
            (true, 0) => format!("T18  UL common  access {f1} {f2}"),
            (true, 1) => format!("T18  UL common and assigned  access {f1} {f2}"),
            (true, 2) => format!("T18  UL assigned  access {f1} {f2}"),
            (true, _) => format!("T18  UL traffic {}  access {f2}", self.field1),
        };
        format!("ACCESS-ASSIGN  {body}")
    }
}

/// Cell services (18.5.2, 12-bit "BS service details" field, from the most significant).
pub const SERVICE_NAMES: [&str; 12] = [
    "registration required",
    "deregistration required",
    "priority cell",
    "never minimum mode",
    "migration",
    "system services",
    "voice",
    "circuit data",
    "reserved",
    "SNDCP",
    "radio interface encryption",
    "advanced link",
];

/// The cell services as explicit flags, from the same 12 "BS service details" bits (18.5.2)
/// of [`SERVICE_NAMES`]. The reserved bit has no flag.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CellCapabilities {
    pub registration_required: bool,
    pub deregistration_required: bool,
    pub priority_cell: bool,
    pub never_minimum_mode: bool,
    pub migration: bool,
    pub system_services: bool,
    pub voice: bool,
    pub circuit_data: bool,
    pub sndcp: bool,
    pub encryption: bool,
    pub advanced_link: bool,
}

impl CellCapabilities {
    pub fn from_services(services: u16) -> CellCapabilities {
        let bit = |i: usize| services >> (11 - i) & 1 == 1;
        CellCapabilities {
            registration_required: bit(0),
            deregistration_required: bit(1),
            priority_cell: bit(2),
            never_minimum_mode: bit(3),
            migration: bit(4),
            system_services: bit(5),
            voice: bit(6),
            circuit_data: bit(7),
            sndcp: bit(9),
            encryption: bit(10),
            advanced_link: bit(11),
        }
    }

    /// The active services, in the order of [`SERVICE_NAMES`] (the reserved one is skipped).
    pub fn labels(&self) -> Vec<&'static str> {
        let flags = [
            self.registration_required,
            self.deregistration_required,
            self.priority_cell,
            self.never_minimum_mode,
            self.migration,
            self.system_services,
            self.voice,
            self.circuit_data,
            self.sndcp,
            self.encryption,
            self.advanced_link,
        ];
        flags
            .iter()
            .enumerate()
            .filter(|(_, on)| **on)
            .map(|(i, _)| SERVICE_NAMES[if i < 8 { i } else { i + 1 }])
            .collect()
    }

    /// The active services, separated by commas.
    pub fn list(&self) -> String {
        self.labels().join(", ")
    }
}

/// SYSINFO PDU of the BNCH (21.4.4.1) with D-MLE-SYSINFO (18.4.2.2): 124 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SysInfo {
    pub main_carrier: u16,
    pub band: u8,
    pub offset: u8,
    pub duplex_spacing: u8,
    pub reverse: bool,
    pub common_scch: u8,
    pub ms_tx_power: u8,
    pub rxlev_access_min: u8,
    pub access_parameter: u8,
    pub radio_downlink_timeout: u8,
    /// Hyperframe number, if the field does not carry the key identifier (CCK).
    pub hyperframe: Option<u16>,
    pub cck_id: Option<u16>,
    pub option_field: u8,
    pub option_value: u32,
    pub location_area: u16,
    pub subscriber_class: u16,
    pub services: u16,
}

impl SysInfo {
    /// From all 124 bits of the block (the 10 and 00 headers included).
    /// `None` if fewer than 124 bits are given.
    pub fn parse(bits: &[u8]) -> Option<SysInfo> {
        if bits.len() < 124 {
            return None;
        }
        let cck = bits[43] == 1;
        let hf_or_cck = field(bits, 44, 16) as u16;
        Some(SysInfo {
            main_carrier: field(bits, 4, 12) as u16,
            band: field(bits, 16, 4) as u8,
            offset: field(bits, 20, 2) as u8,
            duplex_spacing: field(bits, 22, 3) as u8,
            reverse: bits[25] == 1,
            common_scch: field(bits, 26, 2) as u8,
            ms_tx_power: field(bits, 28, 3) as u8,
            rxlev_access_min: field(bits, 31, 4) as u8,
            access_parameter: field(bits, 35, 4) as u8,
            radio_downlink_timeout: field(bits, 39, 4) as u8,
            hyperframe: (!cck).then_some(hf_or_cck),
            cck_id: cck.then_some(hf_or_cck),
            option_field: field(bits, 60, 2) as u8,
            option_value: field(bits, 62, 20),
            location_area: field(bits, 82, 14) as u16,
            subscriber_class: field(bits, 96, 16) as u16,
            services: field(bits, 112, 12) as u16,
        })
    }

    /// Frequency of the main downlink carrier, in Hz: band × 100 MHz, plus the carrier ×
    /// 25 kHz, plus the offset (0, +6.25, −6.25, +12.5 kHz).
    pub fn downlink_hz(&self) -> f64 {
        const OFFSET: [f64; 4] = [0.0, 6_250.0, -6_250.0, 12_500.0];
        f64::from(self.band) * 100e6
            + f64::from(self.main_carrier) * 25e3
            + OFFSET[usize::from(self.offset & 3)]
    }

    /// True if service number `i` of [`SERVICE_NAMES`] is active.
    pub fn service(&self, i: usize) -> bool {
        self.services >> (11 - i) & 1 == 1
    }

    /// The active services, separated by commas.
    pub fn services_list(&self) -> String {
        (0..12)
            .filter(|&i| i != 8 && self.service(i))
            .map(|i| SERVICE_NAMES[i])
            .collect::<Vec<_>>()
            .join(", ")
    }

    /// The same services as explicit flags.
    pub fn capabilities(&self) -> CellCapabilities {
        CellCapabilities::from_services(self.services)
    }

    pub fn summary(&self) -> String {
        let hf = match (self.hyperframe, self.cck_id) {
            (Some(h), _) => format!("hyperframe {h}"),
            (_, Some(c)) => format!("CCK {c}"),
            _ => String::new(),
        };
        format!(
            "SYSINFO  carrier {} band {} ({:.4} MHz)  LA {}  services {:03X}  {hf}",
            self.main_carrier,
            self.band,
            self.downlink_hz() / 1e6,
            self.location_area,
            self.services
        )
    }
}

/// Address of a MAC-RESOURCE (21.4.3.1, table 21.55).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Address {
    /// Null PDU.
    Null,
    Ssi(u32),
    EventLabel(u16),
    Ussi(u32),
    Smi(u32),
    SsiEvent(u32, u16),
    SsiUsage(u32, u8),
    SmiEvent(u32, u16),
}

impl Address {
    pub fn summary(&self) -> String {
        match *self {
            Address::Null => "null".into(),
            Address::Ssi(s) => format!("SSI {s}"),
            Address::EventLabel(e) => format!("event {e}"),
            Address::Ussi(s) => format!("USSI {s}"),
            Address::Smi(s) => format!("SMI {s}"),
            Address::SsiEvent(s, e) => format!("SSI {s} event {e}"),
            Address::SsiUsage(s, u) => format!("SSI {s} usage {u}"),
            Address::SmiEvent(s, e) => format!("SMI {s} event {e}"),
        }
    }
}

/// Header of a MAC-RESOURCE (21.4.3.1), up to the address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Resource {
    pub fill_bits: bool,
    pub grant_position: bool,
    pub encryption_mode: u8,
    pub random_access_ack: bool,
    /// Length indication (6 bits): 1-18 octets, then one by one up to 58;
    /// 62 = second half stolen, 63 = start of a fragmentation.
    pub length_indication: u8,
    pub address: Address,
}

impl Resource {
    fn parse(bits: &[u8]) -> Resource {
        let address_type = field(bits, 13, 3);
        let ssi = || field(bits, 16, 24);
        let address = match address_type {
            0 => Address::Null,
            1 => Address::Ssi(ssi()),
            2 => Address::EventLabel(field(bits, 16, 10) as u16),
            3 => Address::Ussi(ssi()),
            4 => Address::Smi(ssi()),
            5 => Address::SsiEvent(ssi(), field(bits, 40, 10) as u16),
            6 => Address::SsiUsage(ssi(), field(bits, 40, 6) as u8),
            _ => Address::SmiEvent(ssi(), field(bits, 40, 10) as u16),
        };
        Resource {
            fill_bits: bits[2] == 1,
            grant_position: bits[3] == 1,
            encryption_mode: field(bits, 4, 2) as u8,
            random_access_ack: bits[6] == 1,
            length_indication: field(bits, 7, 6) as u8,
            address,
        }
    }

    fn summary(&self) -> String {
        let len = match self.length_indication {
            62 => "  second half stolen".to_string(),
            63 => "  fragmentation start".to_string(),
            l => format!("  {l} octets"),
        };
        let enc = if self.encryption_mode > 0 {
            format!("  encrypted {}", self.encryption_mode)
        } else {
            String::new()
        };
        format!("MAC-RESOURCE  {}{len}{enc}", self.address.summary())
    }
}

/// MAC PDU in a control block (21.4.1, type in the first 2 bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MacPdu {
    Resource(Resource),
    Frag,
    End,
    SysInfo(SysInfo),
    AccessDefine,
    SysInfoDa,
    /// Broadcast with reserved subtype.
    Broadcast,
    /// Type 11: MAC-D-BLCK (supplementary).
    DBlock,
}

impl MacPdu {
    /// From the type 1 bits of an SCH/HD, BNCH or SCH/F block.
    pub fn parse(bits: &[u8]) -> MacPdu {
        match field(bits, 0, 2) {
            0 => MacPdu::Resource(Resource::parse(bits)),
            1 if bits[2] == 0 => MacPdu::Frag,
            1 => MacPdu::End,
            2 => match field(bits, 2, 2) {
                0 => SysInfo::parse(bits).map_or(MacPdu::Broadcast, MacPdu::SysInfo),
                1 => MacPdu::AccessDefine,
                2 => MacPdu::SysInfoDa,
                _ => MacPdu::Broadcast,
            },
            _ => MacPdu::DBlock,
        }
    }

    /// Short name, for the counts.
    pub fn name(&self) -> &'static str {
        match self {
            MacPdu::Resource(r) if r.address == Address::Null => "MAC-RESOURCE null",
            MacPdu::Resource(_) => "MAC-RESOURCE",
            MacPdu::Frag => "MAC-FRAG",
            MacPdu::End => "MAC-END",
            MacPdu::SysInfo(_) => "SYSINFO",
            MacPdu::AccessDefine => "ACCESS-DEFINE",
            MacPdu::SysInfoDa => "SYSINFO-DA",
            MacPdu::Broadcast => "BROADCAST",
            MacPdu::DBlock => "MAC-D-BLCK",
        }
    }

    pub fn summary(&self) -> String {
        match self {
            MacPdu::Resource(r) => r.summary(),
            MacPdu::SysInfo(s) => s.summary(),
            other => other.name().to_string(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits_of(s: &str) -> Vec<u8> {
        s.bytes().map(|c| c - b'0').collect()
    }

    #[test]
    fn tdma_time_wraps_frames_and_multiframes() {
        let t = TdmaTime {
            tn: 4,
            fn_: 18,
            mn: 60,
        };
        assert_eq!(
            t.advance(1),
            TdmaTime {
                tn: 1,
                fn_: 1,
                mn: 1
            }
        );
        assert_eq!(t.advance(1).advance(-1), t);
        assert_eq!(t.advance(4320), t);
        let u = TdmaTime {
            tn: 3,
            fn_: 6,
            mn: 33,
        };
        assert_eq!(u.advance(6).to_string(), "TN 1 FN  8 MN 33");
        assert!(u.valid());
        assert!(!TdmaTime { fn_: 0, ..u }.valid());
        // BNCH in frame 18: MN 1 → TN 4 − 0 = 4, MN 2 → 3.
        assert!(
            TdmaTime {
                tn: 4,
                fn_: 18,
                mn: 1
            }
            .is_bnch()
        );
        assert!(
            TdmaTime {
                tn: 3,
                fn_: 18,
                mn: 2
            }
            .is_bnch()
        );
        assert!(
            !TdmaTime {
                tn: 3,
                fn_: 17,
                mn: 2
            }
            .is_bnch()
        );
    }

    #[test]
    fn short_blocks_are_rejected_instead_of_panicking() {
        assert!(SyncPdu::parse(&[0; 59]).is_none());
        assert!(SyncPdu::parse(&[]).is_none());
        assert!(SysInfo::parse(&[1; 123]).is_none());
        assert!(SysInfo::parse(&[0; 124]).is_some());
    }

    #[test]
    fn sync_and_sysinfo_of_a_captured_cell() {
        // Type 1 bits of the first burst of `cella472_g40` (slot 0), read also from the
        // reference transcribed by osmo-tetra.
        let sync = SyncPdu::parse(&bits_of(
            "001110010110001101000010000000011111001110000111110011110001",
        ))
        .expect("60 bits");
        assert_eq!((sync.system_code, sync.colour_code), (3, 37));
        assert_eq!((sync.mcc, sync.mnc), (999, 999));
        assert_eq!(
            sync.time,
            TdmaTime {
                tn: 3,
                fn_: 6,
                mn: 33
            }
        );
        assert_eq!(sync.summary(), "SYNC  MCC 999 MNC 999 CC 37  system code 3");
        let si = bits_of(concat!(
            "1000101101001010010000000000110001010001000010010110000001101101",
            "000000110000110000000000001110101111111111111111111101110101"
        ));
        let MacPdu::SysInfo(s) = MacPdu::parse(&si) else {
            panic!("not SYSINFO");
        };
        assert_eq!((s.main_carrier, s.band, s.offset), (2890, 4, 0));
        assert_eq!(s.downlink_hz(), 472.25e6);
        assert_eq!(s.location_area, 58);
        assert_eq!(s.hyperframe, Some(38406));
        assert_eq!((s.option_field, s.option_value), (3, 265_264));
        assert_eq!(s.subscriber_class, 0xffff);
        assert_eq!(
            (s.ms_tx_power, s.rxlev_access_min, s.access_parameter),
            (6, 2, 8)
        );
        assert_eq!(s.radio_downlink_timeout, 8);
        assert_eq!(s.services, 0xf75);
        assert!(s.service(0) && s.service(6) && s.service(7) && s.service(9));
        assert!(!s.service(10));
        assert_eq!(
            s.services_list(),
            "registration required, deregistration required, priority cell, \
             never minimum mode, system services, voice, circuit data, SNDCP, advanced link"
        );
    }

    #[test]
    fn access_assign_fields() {
        let a = AccessAssign::parse(0b11_000000_000000, false);
        assert_eq!(
            a.summary(),
            "ACCESS-ASSIGN  DL not assigned  UL not assigned"
        );
        let a = AccessAssign::parse(0b00_001001_001001, false);
        assert_eq!(
            a.summary(),
            "ACCESS-ASSIGN  DL common control  UL common  access A/9 A/9"
        );
        assert!(!a.traffic());
        let a = AccessAssign::parse(0b01_000111_010011, false);
        assert!(a.traffic());
        assert_eq!(
            a.summary(),
            "ACCESS-ASSIGN  DL traffic 7  UL common and assigned  access B/3"
        );
        let a = AccessAssign::parse(0b01_000111_010011, true);
        assert!(!a.traffic());
        assert_eq!(a.dl_usage_marker(), None);
    }

    #[test]
    fn resource_null_and_with_ssi() {
        let null = bits_of("0000000000010000100000000000000000000000000000000000000000000000");
        let MacPdu::Resource(r) = MacPdu::parse(&null) else {
            panic!()
        };
        assert_eq!(r.address, Address::Null);
        assert_eq!(r.length_indication, 2);
        assert_eq!(MacPdu::parse(&null).name(), "MAC-RESOURCE null");
        let mut b = vec![0u8; 124];
        b[13..16].copy_from_slice(&[0, 0, 1]);
        let ssi = 1_234_567u32;
        for k in 0..24 {
            b[16 + k] = (ssi >> (23 - k) & 1) as u8;
        }
        b[4..6].copy_from_slice(&[0, 1]);
        assert_eq!(
            MacPdu::parse(&b).summary(),
            "MAC-RESOURCE  SSI 1234567  0 octets  encrypted 1"
        );
        b[0..4].copy_from_slice(&[1, 0, 0, 1]);
        assert_eq!(MacPdu::parse(&b), MacPdu::AccessDefine);
        b[0..3].copy_from_slice(&[0, 1, 1]);
        assert_eq!(MacPdu::parse(&b), MacPdu::End);
        b[0..2].copy_from_slice(&[1, 1]);
        assert_eq!(MacPdu::parse(&b), MacPdu::DBlock);
    }

    #[test]
    fn the_service_bits_become_explicit_capabilities() {
        // Voice (bit 6), SNDCP (9), encryption (10) and advanced link (11).
        let services = 1 << 5 | 1 << 2 | 1 << 1 | 1;
        let caps = CellCapabilities::from_services(services);
        assert!(caps.voice);
        assert!(caps.sndcp);
        assert!(caps.encryption);
        assert!(caps.advanced_link);
        assert!(!caps.circuit_data);
        assert!(!caps.registration_required);
        assert_eq!(
            caps.labels(),
            [
                "voice",
                "SNDCP",
                "radio interface encryption",
                "advanced link"
            ]
        );
        assert_eq!(
            caps.list(),
            "voice, SNDCP, radio interface encryption, advanced link"
        );
        assert_eq!(
            CellCapabilities::from_services(0),
            CellCapabilities::default()
        );
    }
}
