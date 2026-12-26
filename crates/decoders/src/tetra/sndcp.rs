//! TETRA SNDCP, downlink (ETSI EN 300 392-2 V3.8.1, clause 28.4): the SN PDU type, the NSAPI,
//! the fields of the PDP context activation and deactivation and, for SN-DATA and SN-UNITDATA
//! without header compression, the header of the IP packet (version, addresses, protocol, TCP
//! and UDP ports).
//!
//! Fields transcribed from the SN PDU description tables (28.4.4) and the information element
//! codings (28.4.5, tables 28.112, 28.116, 28.121, 28.122, 28.125, 28.126, 28.127). Type 2
//! elements have a P-bit after the O-bit, type 3 and 4 elements an M-bit, a 4-bit identifier
//! and an 11-bit length (annex E, as in MM and CMCE).
//!
//! osmo-tetra-sq5bpf (`rx_tl_sdu`) prints the name, the NSAPI, PCOMP, DCOMP and the IP version
//! and header length for every SN PDU type, as if they were all SN-DATA, and takes the TTL
//! (octet 8 of the IP header) for the protocol (octet 9); here the IP header is read only from
//! SN-DATA and SN-UNITDATA. tetra-bluestation does not implement SNDCP.

use std::fmt;
use std::net::{Ipv4Addr, Ipv6Addr};

use super::l3::{Party, Type3Element, type3_list};
use super::reader::Reader;

/// Names of the SN PDU types on the downlink (table 28.121).
const SN_NAMES: [&str; 16] = [
    "SN-ACTIVATE PDP CONTEXT ACCEPT",
    "SN-DEACTIVATE PDP CONTEXT ACCEPT",
    "SN-DEACTIVATE PDP CONTEXT DEMAND",
    "SN-ACTIVATE PDP CONTEXT REJECT",
    "SN-UNITDATA",
    "SN-DATA",
    "SN-DATA TRANSMIT REQUEST",
    "SN-DATA TRANSMIT RESPONSE",
    "SN-END OF DATA",
    "SN-RECONNECT",
    "SN-PAGE REQUEST",
    "SN-NOT SUPPORTED",
    "SN-DATA PRIORITY",
    "SN-MODIFY",
    "SN reserved 14",
    "SN reserved 15",
];

/// Names of the SNDCP type 3/4 element identifiers (table 28.127).
const TYPE3_NAMES: [&str; 6] = [
    "DCOMP negotiation",
    "protocol configuration options",
    "data priority details",
    "QoS",
    "NSAPI additional",
    "NSAPI for reconnection",
];

/// Type 4 elements of SNDCP: NSAPI additional and NSAPI for reconnection.
const TYPE4: [u8; 2] = [4, 5];

pub fn sn_pdu_name(t: u8) -> &'static str {
    SN_NAMES[usize::from(t & 15)]
}

/// Activation reject cause (28.4.5.3).
pub fn reject_cause(c: u8) -> &'static str {
    match c {
        0 => "undefined",
        1 => "MS not provisioned for packet data",
        2 => "IPv4 not supported",
        3 => "IPv6 not supported",
        4 => "IPv4 dynamic address negotiation not supported",
        5 => "IPv6 stateful address autoconfiguration not supported",
        6 => "IPv6 stateless address autoconfiguration not supported",
        7 => "dynamic address pool empty",
        8 => "static address not correct",
        9 => "static address in use",
        10 => "static address not allowed",
        11 => "static IP address congestion",
        12 => "packet data not supported in this location area",
        13 => "packet data not supported on this network",
        14 => "temporary rejection",
        15 => "packet data MS type not supported",
        16 => "SNDCP version not supported",
        17 => "mobile IPv4 not supported",
        18 => "mobile IPv4 co-located care-of addresses not supported",
        19 => "maximum allowed PDP contexts per ITSI exceeded",
        20 => "user authentication failed",
        21 => "activation rejected by external PDN",
        22 => "access point name index not correct",
        23 => "requested minimum peak throughput not available",
        24 => "scheduled access not supported",
        25 => "requested schedule not available",
        26 => "requested QoS not available",
        27 => "secondary PDP contexts not supported",
        28 => "primary PDP context does not exist",
        29 => "asymmetric QoS not supported",
        30 => "automatic QoS filter not supported",
        31 => "specified QoS filter not supported",
        32 => "QoS filter type not supported",
        33 => "QoS filter not available for primary PDP context",
        34 => "SNDCP service temporarily not available",
        _ => "reserved cause",
    }
}

/// Transmit response reject cause (table 28.125).
pub fn transmit_reject_cause(c: u8) -> &'static str {
    match c {
        0 => "undefined",
        1 => "unknown NSAPI",
        2 => "system resources not available",
        23 => "requested minimum peak throughput not available",
        25 => "requested schedule not available",
        34 => "SNDCP service temporarily not available",
        _ => "reserved cause",
    }
}

/// READY timer (table 28.112).
pub fn ready_timer(v: u8) -> &'static str {
    const T: [&str; 16] = [
        "reserved", "200 ms", "500 ms", "700 ms", "1 s", "2 s", "3 s", "5 s", "10 s", "20 s",
        "30 s", "60 s", "120 s", "180 s", "300 s", "reserved",
    ];
    T[usize::from(v & 15)]
}

/// STANDBY timer (table 28.122).
pub fn standby_timer(v: u8) -> &'static str {
    const T: [&str; 16] = [
        "reserved", "10 s", "30 s", "1 min", "5 min", "10 min", "30 min", "1 h", "2 h", "3 h",
        "6 h", "12 h", "24 h", "48 h", "72 h", "forever",
    ];
    T[usize::from(v & 15)]
}

/// RESPONSE_WAIT timer (table 28.116).
pub fn response_wait_timer(v: u8) -> &'static str {
    const T: [&str; 16] = [
        "400 ms", "600 ms", "800 ms", "1 s", "2 s", "3 s", "4 s", "5 s", "10 s", "15 s", "20 s",
        "30 s", "40 s", "50 s", "60 s", "reserved",
    ];
    T[usize::from(v & 15)]
}

/// Maximum transmission unit in octets (28.4.5), `None` if reserved.
pub fn mtu_octets(v: u8) -> Option<u16> {
    match v {
        1 => Some(296),
        2 => Some(576),
        3 => Some(1006),
        4 => Some(1500),
        5 => Some(2002),
        _ => None,
    }
}

/// Header compression (PCOMP, 28.4.5).
pub fn pcomp_name(v: u8) -> &'static str {
    const T: [&str; 12] = [
        "no compression",
        "Van Jacobson compressed TCP/IP",
        "Van Jacobson non-compressed TCP/IP",
        "FULL_HEADER",
        "COMPRESSED_TCP",
        "COMPRESSED_TCP_NODELTA",
        "COMPRESSED_NON_TCP",
        "COMPRESSED_RTP_8",
        "COMPRESSED_RTP_16",
        "COMPRESSED_UDP_8",
        "COMPRESSED_UDP_16",
        "CONTEXT_STATE",
    ];
    T.get(usize::from(v)).copied().unwrap_or("reserved")
}

/// Data compression (DCOMP, 28.4.5).
pub fn dcomp_name(v: u8) -> &'static str {
    const T: [&str; 5] = [
        "no compression",
        "V.42bis",
        "BSD",
        "predictor",
        "BSD uncompressible packet",
    ];
    T.get(usize::from(v)).copied().unwrap_or("reserved")
}

/// Name of an IP protocol number (the common ones).
pub fn ip_protocol_name(p: u8) -> Option<&'static str> {
    Some(match p {
        1 => "ICMP",
        2 => "IGMP",
        4 => "IP-in-IP",
        6 => "TCP",
        17 => "UDP",
        41 => "IPv6",
        47 => "GRE",
        50 => "ESP",
        51 => "AH",
        58 => "ICMPv6",
        132 => "SCTP",
        _ => return None,
    })
}

/// Address of an IP header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IpAddress {
    V4(Ipv4Addr),
    V6(Ipv6Addr),
}

impl fmt::Display for IpAddress {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            IpAddress::V4(a) => write!(f, "{a}"),
            IpAddress::V6(a) => write!(f, "{a}"),
        }
    }
}

/// The header of the IP packet carried by an SN-DATA or SN-UNITDATA (IPv4: RFC 791, IPv6:
/// RFC 8200), with the ports of a TCP or UDP header that follows it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IpHeader {
    Packet {
        version: u8,
        source: IpAddress,
        destination: IpAddress,
        /// Protocol (IPv4) or next header (IPv6).
        protocol: u8,
        /// Total length in octets (IPv4) or payload length plus 40 (IPv6).
        length: u16,
        /// IPv4 only: header checksum right (IPv6 has none).
        checksum_ok: Option<bool>,
        /// IPv4 only: a fragment after the first one (the ports are not there).
        later_fragment: bool,
        /// Source and destination port of TCP or UDP, if the packet carries their header.
        ports: Option<(u16, u16)>,
    },
    /// Version 4 or 6 but shorter than its header.
    Truncated { version: u8, octets: usize },
    /// Another version (or an empty N-PDU).
    Other { version: Option<u8> },
}

impl IpHeader {
    /// From the N-PDU bits (whole octets; trailing bits ignored).
    pub fn parse(bits: &[u8]) -> IpHeader {
        let bytes: Vec<u8> = bits
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| c.iter().fold(0u8, |a, &b| a << 1 | (b & 1)))
            .collect();
        let Some(&first) = bytes.first() else {
            return IpHeader::Other { version: None };
        };
        let version = first >> 4;
        let truncated = IpHeader::Truncated {
            version,
            octets: bytes.len(),
        };
        let be16 = |i: usize| u16::from_be_bytes([bytes[i], bytes[i + 1]]);
        let ports = |protocol: u8, at: usize| {
            (matches!(protocol, 6 | 17) && bytes.len() >= at + 4).then(|| (be16(at), be16(at + 2)))
        };
        match version {
            4 => {
                let ihl = usize::from(first & 15) * 4;
                if ihl < 20 || bytes.len() < ihl {
                    return truncated;
                }
                let sum = (0..ihl)
                    .step_by(2)
                    .fold(0u32, |a, i| a + u32::from(be16(i)));
                let sum = (sum & 0xffff) + (sum >> 16);
                let sum = (sum & 0xffff) + (sum >> 16);
                let protocol = bytes[9];
                let later_fragment = be16(6) & 0x1fff != 0;
                let addr = |i: usize| {
                    IpAddress::V4(Ipv4Addr::new(
                        bytes[i],
                        bytes[i + 1],
                        bytes[i + 2],
                        bytes[i + 3],
                    ))
                };
                IpHeader::Packet {
                    version,
                    source: addr(12),
                    destination: addr(16),
                    protocol,
                    length: be16(2),
                    checksum_ok: Some(sum == 0xffff),
                    later_fragment,
                    ports: if later_fragment {
                        None
                    } else {
                        ports(protocol, ihl)
                    },
                }
            }
            6 => {
                if bytes.len() < 40 {
                    return truncated;
                }
                let addr = |i: usize| {
                    let mut a = [0u8; 16];
                    a.copy_from_slice(&bytes[i..i + 16]);
                    IpAddress::V6(Ipv6Addr::from(a))
                };
                let protocol = bytes[6];
                IpHeader::Packet {
                    version,
                    source: addr(8),
                    destination: addr(24),
                    protocol,
                    length: be16(4).saturating_add(40),
                    checksum_ok: None,
                    later_fragment: false,
                    ports: ports(protocol, 40),
                }
            }
            v => IpHeader::Other { version: Some(v) },
        }
    }
}

impl fmt::Display for IpHeader {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            IpHeader::Packet {
                version,
                source,
                destination,
                protocol,
                length,
                checksum_ok,
                later_fragment,
                ports,
            } => {
                let proto = ip_protocol_name(*protocol)
                    .map_or_else(|| format!("protocol {protocol}"), str::to_string);
                match ports {
                    Some((s, d)) => {
                        write!(f, "IPv{version} {source}:{s} -> {destination}:{d}  {proto}")?
                    }
                    None => write!(f, "IPv{version} {source} -> {destination}  {proto}")?,
                }
                write!(f, "  {length} octets")?;
                if *later_fragment {
                    write!(f, "  (fragment)")?;
                }
                if *checksum_ok == Some(false) {
                    write!(f, "  (header checksum error)")?;
                }
                Ok(())
            }
            IpHeader::Truncated { version, octets } => {
                write!(f, "IPv{version} header truncated ({octets} octets)")
            }
            IpHeader::Other { version: Some(v) } => write!(f, "IP version {v}"),
            IpHeader::Other { version: None } => write!(f, "empty N-PDU"),
        }
    }
}

/// SN-ACTIVATE PDP CONTEXT ACCEPT (28.4.4.1).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActivateAccept {
    pub nsapi: u8,
    pub priority_max: u8,
    pub ready: u8,
    pub standby: u8,
    pub response_wait: u8,
    /// Type identifier in accept (table 28.126): 0 no address, 1 static, 2 dynamic.
    pub address_type: u8,
    pub address: Option<Ipv4Addr>,
    pub pcomp_negotiation: u8,
    pub mtu: u8,
    pub endpoint: Option<u16>,
    /// SwMI IPv6 information and SwMI mobile IPv4 information (type 2, not decoded).
    pub ipv6_info: bool,
    pub mobile_ipv4_info: bool,
    pub elements: Vec<Type3Element>,
}

/// SN-DEACTIVATE PDP CONTEXT DEMAND or ACCEPT (28.4.4.7, 28.4.4.8).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Deactivate {
    /// 0 all NSAPIs, 1 the one given.
    pub deactivation_type: u8,
    pub nsapi: Option<u8>,
    pub endpoint: Option<u16>,
}

/// SN-DATA or SN-UNITDATA (28.4.4.4, 28.4.4.14).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Data {
    pub nsapi: u8,
    pub pcomp: u8,
    pub dcomp: u8,
    /// The IP header, if the N-PDU is not compressed.
    pub ip: Option<IpHeader>,
    pub npdu_bits: usize,
}

/// An SN PDU of the downlink.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SnPdu {
    ActivateAccept(ActivateAccept),
    DeactivateAccept(Deactivate),
    DeactivateDemand(Deactivate),
    ActivateReject {
        nsapi: u8,
        cause: u8,
        elements: Vec<Type3Element>,
    },
    UnitData(Data),
    Data(Data),
    TransmitRequest {
        nsapi: u8,
        enhanced: bool,
        endpoint: Option<u16>,
    },
    TransmitResponse {
        nsapi: u8,
        /// `None` if accepted, the reject cause otherwise.
        reject: Option<u8>,
        endpoint: Option<u16>,
    },
    EndOfData {
        immediate_service_change: bool,
    },
    Reconnect {
        nsapi: Option<u8>,
        enhanced: bool,
    },
    PageRequest {
        nsapi: u8,
        reply_requested: bool,
        endpoint: Option<u16>,
    },
    NotSupported {
        pdu_type: u8,
    },
    /// SN-DATA PRIORITY: sub-type only (0 acknowledgement, 1 information, 2 request).
    DataPriority {
        sub_type: u8,
    },
    /// SN-MODIFY: sub-type and NSAPI only.
    Modify {
        sub_type: u8,
        nsapi: u8,
    },
    Reserved(u8),
}

/// An SNDCP PDU, with the MS it is addressed to (the TM-SDU address, set by the upper MAC).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sndcp {
    pub pdu: SnPdu,
    pub destination: Option<Party>,
}

/// The type 2 SNDCP network endpoint identifier, after an O-bit: `Some(None)` if absent.
fn endpoint(r: &mut Reader) -> Option<Option<u16>> {
    if r.remaining() == 0 || !r.flag()? {
        return Some(None);
    }
    Some(r.optional(16)?.map(|v| v as u16))
}

/// A type 2 element longer than 32 bits, skipped: whether it was there.
fn skip_type2(r: &mut Reader, n: usize) -> Option<bool> {
    let present = r.flag()?;
    if present {
        r.skip(n)?;
    }
    Some(present)
}

/// The type 3/4 elements after the O-bit and the type 2 elements (`None` if the O-bit is 0).
fn elements(r: &mut Reader) -> Vec<Type3Element> {
    type3_list(r, &TYPE4)
}

fn accept(r: &mut Reader) -> Option<ActivateAccept> {
    let nsapi = r.take(4)? as u8;
    let priority_max = r.take(3)? as u8;
    let ready = r.take(4)? as u8;
    let standby = r.take(4)? as u8;
    let response_wait = r.take(4)? as u8;
    let address_type = r.take(3)? as u8;
    let address = if matches!(address_type, 1 | 2) {
        Some(Ipv4Addr::from(r.take(32)?))
    } else {
        None
    };
    let pcomp_negotiation = r.take(8)? as u8;
    // Bit 1 (least significant): Van Jacobson state slots; bit 2: the RFC 2507 parameters.
    if pcomp_negotiation & 1 != 0 {
        r.skip(8)?;
    }
    if pcomp_negotiation & 2 != 0 {
        r.skip(8 + 16 + 8 + 8 + 8)?;
    }
    let mtu = r.take(3)? as u8;
    let mut a = ActivateAccept {
        nsapi,
        priority_max,
        ready,
        standby,
        response_wait,
        address_type,
        address,
        pcomp_negotiation,
        mtu,
        endpoint: None,
        ipv6_info: false,
        mobile_ipv4_info: false,
        elements: Vec::new(),
    };
    if r.remaining() > 0 && r.flag()? {
        a.endpoint = r.optional(16)?.map(|v| v as u16);
        a.ipv6_info = skip_type2(r, 98)?;
        a.mobile_ipv4_info = skip_type2(r, 71)?;
        a.elements = elements(r);
    }
    Some(a)
}

fn deactivate(r: &mut Reader) -> Option<Deactivate> {
    let deactivation_type = r.take(8)? as u8;
    let nsapi = if deactivation_type == 0 {
        None
    } else {
        Some(r.take(4)? as u8)
    };
    Some(Deactivate {
        deactivation_type,
        nsapi,
        endpoint: endpoint(r)?,
    })
}

fn data(r: &mut Reader) -> Option<Data> {
    let nsapi = r.take(4)? as u8;
    let pcomp = r.take(4)? as u8;
    let dcomp = r.take(4)? as u8;
    let npdu = r.rest();
    Some(Data {
        nsapi,
        pcomp,
        dcomp,
        ip: (pcomp == 0 && dcomp == 0).then(|| IpHeader::parse(npdu)),
        npdu_bits: npdu.len(),
    })
}

impl SnPdu {
    /// From the bits after the protocol discriminator.
    pub(crate) fn parse(r: &mut Reader) -> Option<SnPdu> {
        let t = r.take(4)? as u8;
        Some(match t {
            0 => SnPdu::ActivateAccept(accept(r)?),
            1 => SnPdu::DeactivateAccept(deactivate(r)?),
            2 => SnPdu::DeactivateDemand(deactivate(r)?),
            3 => {
                let nsapi = r.take(4)? as u8;
                let cause = r.take(8)? as u8;
                let elements = if r.remaining() > 0 && r.flag()? {
                    elements(r)
                } else {
                    Vec::new()
                };
                SnPdu::ActivateReject {
                    nsapi,
                    cause,
                    elements,
                }
            }
            4 => SnPdu::UnitData(data(r)?),
            5 => SnPdu::Data(data(r)?),
            6 => {
                let nsapi = r.take(4)? as u8;
                r.skip(1)?; // logical link status (uplink only)
                let enhanced = r.flag()?;
                // With the enhanced service a resource request of variable length follows:
                // the type 2 elements are not read.
                let endpoint = if enhanced { None } else { endpoint(r)? };
                SnPdu::TransmitRequest {
                    nsapi,
                    enhanced,
                    endpoint,
                }
            }
            7 => {
                let nsapi = r.take(4)? as u8;
                let accepted = r.flag()?;
                let reject = if accepted {
                    None
                } else {
                    Some(r.take(8)? as u8)
                };
                SnPdu::TransmitResponse {
                    nsapi,
                    reject,
                    endpoint: endpoint(r)?,
                }
            }
            8 => SnPdu::EndOfData {
                immediate_service_change: r.flag()?,
            },
            9 => {
                let data_to_send = r.flag()?;
                let nsapi = if data_to_send {
                    Some(r.take(4)? as u8)
                } else {
                    None
                };
                SnPdu::Reconnect {
                    nsapi,
                    enhanced: r.flag()?,
                }
            }
            10 => SnPdu::PageRequest {
                nsapi: r.take(4)? as u8,
                reply_requested: r.flag()?,
                endpoint: endpoint(r)?,
            },
            11 => SnPdu::NotSupported {
                pdu_type: r.take(4)? as u8,
            },
            12 => SnPdu::DataPriority {
                sub_type: r.take(4)? as u8,
            },
            13 => SnPdu::Modify {
                sub_type: r.take(4)? as u8,
                nsapi: r.take(4)? as u8,
            },
            t => SnPdu::Reserved(t),
        })
    }

    pub fn pdu_type(&self) -> u8 {
        match self {
            SnPdu::ActivateAccept(_) => 0,
            SnPdu::DeactivateAccept(_) => 1,
            SnPdu::DeactivateDemand(_) => 2,
            SnPdu::ActivateReject { .. } => 3,
            SnPdu::UnitData(_) => 4,
            SnPdu::Data(_) => 5,
            SnPdu::TransmitRequest { .. } => 6,
            SnPdu::TransmitResponse { .. } => 7,
            SnPdu::EndOfData { .. } => 8,
            SnPdu::Reconnect { .. } => 9,
            SnPdu::PageRequest { .. } => 10,
            SnPdu::NotSupported { .. } => 11,
            SnPdu::DataPriority { .. } => 12,
            SnPdu::Modify { .. } => 13,
            SnPdu::Reserved(t) => *t,
        }
    }

    pub fn name(&self) -> &'static str {
        sn_pdu_name(self.pdu_type())
    }

    /// The NSAPI of the PDU, if it has one.
    pub fn nsapi(&self) -> Option<u8> {
        match self {
            SnPdu::ActivateAccept(a) => Some(a.nsapi),
            SnPdu::DeactivateAccept(d) | SnPdu::DeactivateDemand(d) => d.nsapi,
            SnPdu::ActivateReject { nsapi, .. }
            | SnPdu::TransmitRequest { nsapi, .. }
            | SnPdu::TransmitResponse { nsapi, .. }
            | SnPdu::PageRequest { nsapi, .. }
            | SnPdu::Modify { nsapi, .. } => Some(*nsapi),
            SnPdu::UnitData(d) | SnPdu::Data(d) => Some(d.nsapi),
            SnPdu::Reconnect { nsapi, .. } => *nsapi,
            _ => None,
        }
    }

    /// True for the PDP context PDUs (activation, deactivation, reject).
    pub fn is_context(&self) -> bool {
        self.pdu_type() <= 3
    }

    /// The fields after the name.
    pub fn detail(&self) -> String {
        let ep = |e: &Option<u16>| e.map_or(String::new(), |e| format!("  endpoint {e:04X}"));
        let els = |e: &[Type3Element]| {
            e.iter()
                .map(|e| {
                    let name = TYPE3_NAMES
                        .get(usize::from(e.identifier))
                        .copied()
                        .unwrap_or("reserved");
                    format!("  {name} ({} bits)", e.payload.len())
                })
                .collect::<String>()
        };
        match self {
            SnPdu::ActivateAccept(a) => {
                let address = match (a.address_type, a.address) {
                    (0, _) => "no address".to_string(),
                    (1, Some(ip)) => format!("IPv4 {ip} (static)"),
                    (2, Some(ip)) => format!("IPv4 {ip} (dynamic)"),
                    (t, _) => format!("address type {t} (reserved)"),
                };
                let mtu = mtu_octets(a.mtu).map_or_else(
                    || format!("MTU {} (reserved)", a.mtu),
                    |m| format!("MTU {m}"),
                );
                let pcomp = if a.pcomp_negotiation == 0 {
                    String::new()
                } else {
                    format!("  header compression {:02X}", a.pcomp_negotiation)
                };
                let mut extra = String::new();
                if a.ipv6_info {
                    extra += "  SwMI IPv6 information";
                }
                if a.mobile_ipv4_info {
                    extra += "  SwMI mobile IPv4 information";
                }
                format!(
                    "NSAPI {}  {address}  {mtu}  priority max {}  ready {}  standby {}  \
                     response wait {}{pcomp}{}{extra}{}",
                    a.nsapi,
                    a.priority_max,
                    ready_timer(a.ready),
                    standby_timer(a.standby),
                    response_wait_timer(a.response_wait),
                    ep(&a.endpoint),
                    els(&a.elements)
                )
            }
            SnPdu::DeactivateAccept(d) | SnPdu::DeactivateDemand(d) => {
                let what = match (d.deactivation_type, d.nsapi) {
                    (0, _) => "all NSAPIs".to_string(),
                    (1, Some(n)) => format!("NSAPI {n}"),
                    (t, Some(n)) => format!("type {t} (reserved)  NSAPI {n}"),
                    (t, None) => format!("type {t} (reserved)"),
                };
                format!("{what}{}", ep(&d.endpoint))
            }
            SnPdu::ActivateReject {
                nsapi,
                cause,
                elements,
            } => format!(
                "NSAPI {nsapi}  cause {cause} ({}){}",
                reject_cause(*cause),
                els(elements)
            ),
            SnPdu::UnitData(d) | SnPdu::Data(d) => {
                let mut s = format!("NSAPI {}", d.nsapi);
                if d.pcomp != 0 {
                    s += &format!("  PCOMP {} ({})", d.pcomp, pcomp_name(d.pcomp));
                }
                if d.dcomp != 0 {
                    s += &format!("  DCOMP {} ({})", d.dcomp, dcomp_name(d.dcomp));
                }
                match &d.ip {
                    Some(ip) => s += &format!("  {ip}"),
                    None => s += &format!("  {} bits compressed", d.npdu_bits),
                }
                s
            }
            SnPdu::TransmitRequest {
                nsapi,
                enhanced,
                endpoint,
            } => format!(
                "NSAPI {nsapi}{}{}",
                if *enhanced { "  enhanced service" } else { "" },
                ep(endpoint)
            ),
            SnPdu::TransmitResponse {
                nsapi,
                reject,
                endpoint,
            } => {
                let outcome = match reject {
                    None => "accepted".to_string(),
                    Some(c) => format!("rejected: {c} ({})", transmit_reject_cause(*c)),
                };
                format!("NSAPI {nsapi}  {outcome}{}", ep(endpoint))
            }
            SnPdu::EndOfData {
                immediate_service_change,
            } => if *immediate_service_change {
                "immediate service change"
            } else {
                "no service change"
            }
            .to_string(),
            SnPdu::Reconnect { nsapi, enhanced } => {
                let n =
                    nsapi.map_or_else(|| "no data to send".to_string(), |n| format!("NSAPI {n}"));
                format!("{n}{}", if *enhanced { "  enhanced service" } else { "" })
            }
            SnPdu::PageRequest {
                nsapi,
                reply_requested,
                endpoint,
            } => format!(
                "NSAPI {nsapi}  {}{}",
                if *reply_requested {
                    "reply requested"
                } else {
                    "no reply"
                },
                ep(endpoint)
            ),
            SnPdu::NotSupported { pdu_type } => {
                format!("for {}", sn_pdu_name(*pdu_type))
            }
            SnPdu::DataPriority { sub_type } => {
                let s = match sub_type {
                    0 => "acknowledgement",
                    1 => "information",
                    2 => "request",
                    _ => "reserved",
                };
                format!("{s} (fields not decoded)")
            }
            SnPdu::Modify { sub_type, nsapi } => {
                let s = match sub_type {
                    0 => "request",
                    1 => "response",
                    3 => "availability",
                    4 => "usage",
                    _ => "reserved",
                };
                format!("{s}  NSAPI {nsapi} (fields not decoded)")
            }
            SnPdu::Reserved(_) => String::new(),
        }
    }
}

impl Sndcp {
    pub(crate) fn parse(r: &mut Reader) -> Option<Sndcp> {
        SnPdu::parse(r).map(|pdu| Sndcp {
            pdu,
            destination: None,
        })
    }

    /// Name, destination and fields: `SN-DATA  to SSI 4242  NSAPI 5  IPv4 ...`.
    pub fn summary(&self) -> String {
        let to = self
            .destination
            .map_or(String::new(), |p| format!("  to {p}"));
        let detail = self.pdu.detail();
        let sep = if detail.is_empty() { "" } else { "  " };
        format!("{}{to}{sep}{detail}", self.pdu.name())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push(b: &mut Vec<u8>, v: u64, n: usize) {
        b.extend(
            (0..n)
                .rev()
                .map(|k| (v.checked_shr(k as u32).unwrap_or(0) & 1) as u8),
        );
    }

    fn bytes(b: &mut Vec<u8>, data: &[u8]) {
        for &x in data {
            push(b, u64::from(x), 8);
        }
    }

    fn parse(bits: &[u8]) -> Option<SnPdu> {
        SnPdu::parse(&mut Reader::new(bits))
    }

    /// IPv4 header with a correct checksum.
    fn ipv4(protocol: u8, src: [u8; 4], dst: [u8; 4], payload: &[u8]) -> Vec<u8> {
        let total = 20 + payload.len() as u16;
        let mut h = vec![
            0x45,
            0,
            (total >> 8) as u8,
            total as u8,
            0x12,
            0x34,
            0x40,
            0,
            64,
            protocol,
            0,
            0,
        ];
        h.extend_from_slice(&src);
        h.extend_from_slice(&dst);
        let sum = (0..20).step_by(2).fold(0u32, |a, i| {
            a + u32::from(u16::from_be_bytes([h[i], h[i + 1]]))
        });
        let sum = (sum & 0xffff) + (sum >> 16);
        let c = !((sum & 0xffff) + (sum >> 16)) as u16;
        h[10] = (c >> 8) as u8;
        h[11] = c as u8;
        h.extend_from_slice(payload);
        h
    }

    fn sn_data(t: u64, nsapi: u64, pcomp: u64, dcomp: u64, npdu: &[u8]) -> Vec<u8> {
        let mut b = Vec::new();
        push(&mut b, t, 4);
        push(&mut b, nsapi, 4);
        push(&mut b, pcomp, 4);
        push(&mut b, dcomp, 4);
        bytes(&mut b, npdu);
        b
    }

    #[test]
    fn sn_data_with_an_ipv4_udp_packet() {
        let ip = ipv4(
            17,
            [10, 1, 2, 3],
            [192, 168, 7, 9],
            &[0x13, 0x88, 0x00, 0x35, 0, 12, 0, 0, 1, 2, 3, 4],
        );
        let p = parse(&sn_data(5, 3, 0, 0, &ip)).unwrap();
        assert_eq!(p.name(), "SN-DATA");
        assert_eq!(p.nsapi(), Some(3));
        assert_eq!(
            p.detail(),
            "NSAPI 3  IPv4 10.1.2.3:5000 -> 192.168.7.9:53  UDP  32 octets"
        );
        let SnPdu::Data(d) = p else { panic!() };
        assert_eq!(d.npdu_bits, 32 * 8);
    }

    #[test]
    fn sn_unitdata_with_tcp_icmp_and_an_unknown_protocol() {
        let tcp = ipv4(6, [1, 2, 3, 4], [5, 6, 7, 8], &[0x00, 0x50, 0xC0, 0x01]);
        let p = parse(&sn_data(4, 14, 0, 0, &tcp)).unwrap();
        assert_eq!(p.name(), "SN-UNITDATA");
        assert!(!p.is_context());
        assert_eq!(
            p.detail(),
            "NSAPI 14  IPv4 1.2.3.4:80 -> 5.6.7.8:49153  TCP  24 octets"
        );
        let icmp = ipv4(1, [1, 2, 3, 4], [5, 6, 7, 8], &[8, 0, 0, 0]);
        assert_eq!(
            parse(&sn_data(4, 1, 0, 0, &icmp)).unwrap().detail(),
            "NSAPI 1  IPv4 1.2.3.4 -> 5.6.7.8  ICMP  24 octets"
        );
        let other = ipv4(200, [1, 2, 3, 4], [5, 6, 7, 8], &[]);
        assert!(
            parse(&sn_data(4, 1, 0, 0, &other))
                .unwrap()
                .detail()
                .ends_with("protocol 200  20 octets")
        );
        // UDP without room for the ports.
        let short = ipv4(17, [1, 2, 3, 4], [5, 6, 7, 8], &[0x13, 0x88, 0x00]);
        assert_eq!(
            parse(&sn_data(4, 1, 0, 0, &short)).unwrap().detail(),
            "NSAPI 1  IPv4 1.2.3.4 -> 5.6.7.8  UDP  23 octets"
        );
    }

    #[test]
    fn ipv4_checksum_options_and_fragments() {
        let mut bad = ipv4(17, [10, 0, 0, 1], [10, 0, 0, 2], &[0, 1, 0, 2]);
        bad[11] ^= 1;
        assert!(
            IpHeader::parse(&bits_of(&bad))
                .to_string()
                .ends_with("(header checksum error)")
        );
        // A later fragment: no ports even if the protocol is UDP.
        let mut frag = ipv4(17, [10, 0, 0, 1], [10, 0, 0, 2], &[0, 1, 0, 2]);
        frag[6] = 0x00;
        frag[7] = 0x10;
        frag[10] = 0;
        frag[11] = 0;
        let fixed = ipv4_fix(frag);
        assert_eq!(
            IpHeader::parse(&bits_of(&fixed)).to_string(),
            "IPv4 10.0.0.1 -> 10.0.0.2  UDP  24 octets  (fragment)"
        );
        // The first fragment (more fragments set, offset 0) keeps the ports.
        let mut first = ipv4(17, [10, 0, 0, 1], [10, 0, 0, 2], &[0, 1, 0, 2]);
        first[6] = 0x20;
        first[10] = 0;
        first[11] = 0;
        assert_eq!(
            IpHeader::parse(&bits_of(&ipv4_fix(first))).to_string(),
            "IPv4 10.0.0.1:1 -> 10.0.0.2:2  UDP  24 octets"
        );
        // IHL 6: the ports start after the 4 option octets.
        let mut opt = ipv4(17, [10, 0, 0, 1], [10, 0, 0, 2], &[1, 1, 1, 1, 0, 7, 0, 9]);
        opt[0] = 0x46;
        opt[10] = 0;
        opt[11] = 0;
        let opt = ipv4_fix_n(opt, 24);
        assert_eq!(
            IpHeader::parse(&bits_of(&opt)).to_string(),
            "IPv4 10.0.0.1:7 -> 10.0.0.2:9  UDP  28 octets"
        );
    }

    fn bits_of(data: &[u8]) -> Vec<u8> {
        let mut b = Vec::new();
        bytes(&mut b, data);
        b
    }

    fn ipv4_fix(h: Vec<u8>) -> Vec<u8> {
        ipv4_fix_n(h, 20)
    }

    /// Recomputes the checksum of a header of `n` octets.
    fn ipv4_fix_n(mut h: Vec<u8>, n: usize) -> Vec<u8> {
        h[10] = 0;
        h[11] = 0;
        let sum = (0..n).step_by(2).fold(0u32, |a, i| {
            a + u32::from(u16::from_be_bytes([h[i], h[i + 1]]))
        });
        let sum = (sum & 0xffff) + (sum >> 16);
        let c = !((sum & 0xffff) + (sum >> 16)) as u16;
        h[10] = (c >> 8) as u8;
        h[11] = c as u8;
        h
    }

    #[test]
    fn ipv6_truncated_other_versions_and_compression() {
        let mut v6 = vec![0x60, 0, 0, 0, 0, 8, 17, 64];
        v6.extend_from_slice(&[0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
        v6.extend_from_slice(&[0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2]);
        v6.extend_from_slice(&[0x04, 0x00, 0x04, 0x01, 0, 8, 0, 0]);
        assert_eq!(
            IpHeader::parse(&bits_of(&v6)).to_string(),
            "IPv6 2001:db8::1:1024 -> fe80::2:1025  UDP  48 octets"
        );
        assert_eq!(
            IpHeader::parse(&bits_of(&v6[..39])).to_string(),
            "IPv6 header truncated (39 octets)"
        );
        let v4 = ipv4(6, [1, 1, 1, 1], [2, 2, 2, 2], &[]);
        assert_eq!(
            IpHeader::parse(&bits_of(&v4[..19])).to_string(),
            "IPv4 header truncated (19 octets)"
        );
        // IHL below 5 is not a valid header.
        assert_eq!(
            IpHeader::parse(&bits_of(&[
                0x44, 0, 0, 20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
            ]))
            .to_string(),
            "IPv4 header truncated (20 octets)"
        );
        assert_eq!(
            IpHeader::parse(&bits_of(&[0x50, 1])).to_string(),
            "IP version 5"
        );
        assert_eq!(IpHeader::parse(&[1, 0, 1]).to_string(), "empty N-PDU");
        // Compressed: no IP header.
        let p = parse(&sn_data(5, 2, 1, 0, &v4)).unwrap();
        assert_eq!(
            p.detail(),
            "NSAPI 2  PCOMP 1 (Van Jacobson compressed TCP/IP)  160 bits compressed"
        );
        let p = parse(&sn_data(5, 2, 0, 1, &v4)).unwrap();
        assert_eq!(
            p.detail(),
            "NSAPI 2  DCOMP 1 (V.42bis)  160 bits compressed"
        );
        assert_eq!(pcomp_name(11), "CONTEXT_STATE");
        assert_eq!(pcomp_name(12), "reserved");
        assert_eq!(dcomp_name(4), "BSD uncompressible packet");
        assert_eq!(dcomp_name(5), "reserved");
    }

    fn accept_bits(address_type: u64, pcomp: u64, tail: impl FnOnce(&mut Vec<u8>)) -> Vec<u8> {
        let mut b = Vec::new();
        push(&mut b, 0, 4); // SN-ACTIVATE PDP CONTEXT ACCEPT
        push(&mut b, 5, 4); // NSAPI
        push(&mut b, 4, 3); // PDU priority max
        push(&mut b, 8, 4); // READY 10 s
        push(&mut b, 7, 4); // STANDBY 1 h
        push(&mut b, 3, 4); // RESPONSE_WAIT 1 s
        push(&mut b, address_type, 3);
        if matches!(address_type, 1 | 2) {
            push(&mut b, 0x0A00_0107, 32); // 10.0.1.7
        }
        push(&mut b, pcomp, 8);
        if pcomp & 1 != 0 {
            push(&mut b, 0xFF, 8);
        }
        if pcomp & 2 != 0 {
            push(&mut b, u64::MAX, 48);
        }
        push(&mut b, 4, 3); // MTU 1500
        tail(&mut b);
        b
    }

    #[test]
    fn activate_accept_with_address_and_timers() {
        let p = parse(&accept_bits(2, 0, |b| push(b, 0, 1))).unwrap();
        assert_eq!(p.name(), "SN-ACTIVATE PDP CONTEXT ACCEPT");
        assert!(p.is_context());
        assert_eq!(
            p.detail(),
            "NSAPI 5  IPv4 10.0.1.7 (dynamic)  MTU 1500  priority max 4  ready 10 s  \
             standby 1 h  response wait 1 s"
        );
        // Static address, without the O-bit at all.
        let p = parse(&accept_bits(1, 0, |_| {})).unwrap();
        assert!(
            p.detail().contains("IPv4 10.0.1.7 (static)"),
            "{}",
            p.detail()
        );
        // No address.
        let p = parse(&accept_bits(0, 0, |_| {})).unwrap();
        assert!(
            p.detail().starts_with("NSAPI 5  no address  MTU 1500"),
            "{}",
            p.detail()
        );
        let p = parse(&accept_bits(3, 0, |_| {})).unwrap();
        assert!(
            p.detail().contains("address type 3 (reserved)"),
            "{}",
            p.detail()
        );
        // Truncated before the MTU.
        let mut b = accept_bits(2, 0, |_| {});
        b.truncate(b.len() - 1);
        assert_eq!(parse(&b), None);
    }

    #[test]
    fn activate_accept_compression_parameters_and_optional_elements() {
        // Both compression bits: 8 + 48 bits skipped before the MTU.
        let p = parse(&accept_bits(2, 3, |b| {
            push(b, 1, 1); // O-bit
            push(b, 1, 1); // P: endpoint
            push(b, 0xBEEF, 16);
            push(b, 0, 1); // P: SwMI IPv6 information
            push(b, 1, 1); // P: SwMI mobile IPv4 information
            push(b, 0, 71);
            push(b, 1, 1); // M: QoS
            push(b, 3, 4);
            push(b, 5, 11);
            push(b, 0, 5);
            push(b, 1, 1); // M: NSAPI additional (type 4)
            push(b, 4, 4);
            push(b, 6 + 4, 11);
            push(b, 1, 6);
            push(b, 9, 4);
            push(b, 0, 1); // M: end
        }))
        .unwrap();
        assert_eq!(
            p.detail(),
            "NSAPI 5  IPv4 10.0.1.7 (dynamic)  MTU 1500  priority max 4  ready 10 s  \
             standby 1 h  response wait 1 s  header compression 03  endpoint BEEF  \
             SwMI mobile IPv4 information  QoS (5 bits)  NSAPI additional (4 bits)"
        );
        let SnPdu::ActivateAccept(a) = p else {
            panic!()
        };
        assert!(!a.ipv6_info && a.mobile_ipv4_info);
        assert_eq!(a.elements[1].repeat, 1);
        // Only bit 1: 8 bits skipped.
        let p = parse(&accept_bits(0, 1, |b| {
            push(b, 1, 1);
            push(b, 0, 1);
            push(b, 1, 1); // SwMI IPv6 information
            push(b, 0, 98);
            push(b, 0, 1);
            push(b, 1, 1); // M: data priority details
            push(b, 2, 4);
            push(b, 24, 11);
            push(b, 0, 24);
            push(b, 0, 1);
        }))
        .unwrap();
        assert!(
            p.detail().ends_with(
                "header compression 01  SwMI IPv6 information  data priority details (24 bits)"
            ),
            "{}",
            p.detail()
        );
        // Only bit 2: 48 bits skipped.
        let p = parse(&accept_bits(0, 2, |_| {})).unwrap();
        assert!(p.detail().contains("MTU 1500"), "{}", p.detail());
    }

    #[test]
    fn deactivation_demand_and_accept() {
        let mut b = Vec::new();
        push(&mut b, 2, 4);
        push(&mut b, 0, 8);
        let p = parse(&b).unwrap();
        assert_eq!(p.name(), "SN-DEACTIVATE PDP CONTEXT DEMAND");
        assert_eq!((p.detail().as_str(), p.nsapi()), ("all NSAPIs", None));
        let mut b = Vec::new();
        push(&mut b, 1, 4);
        push(&mut b, 1, 8);
        push(&mut b, 6, 4);
        push(&mut b, 1, 1); // O-bit
        push(&mut b, 1, 1);
        push(&mut b, 0x0102, 16);
        push(&mut b, 0, 1); // reserved type 2 element absent
        let p = parse(&b).unwrap();
        assert_eq!(p.name(), "SN-DEACTIVATE PDP CONTEXT ACCEPT");
        assert_eq!(p.detail(), "NSAPI 6  endpoint 0102");
        assert_eq!(p.nsapi(), Some(6));
        let mut b = Vec::new();
        push(&mut b, 2, 4);
        push(&mut b, 9, 8);
        push(&mut b, 2, 4);
        assert_eq!(parse(&b).unwrap().detail(), "type 9 (reserved)  NSAPI 2");
        // Type 1 without the NSAPI.
        let mut b = Vec::new();
        push(&mut b, 2, 4);
        push(&mut b, 1, 8);
        assert_eq!(parse(&b), None);
    }

    #[test]
    fn activation_reject_with_cause() {
        let mut b = Vec::new();
        push(&mut b, 3, 4);
        push(&mut b, 2, 4);
        push(&mut b, 7, 8);
        let p = parse(&b).unwrap();
        assert_eq!(p.name(), "SN-ACTIVATE PDP CONTEXT REJECT");
        assert!(p.is_context());
        assert_eq!(p.detail(), "NSAPI 2  cause 7 (dynamic address pool empty)");
        push(&mut b, 1, 1); // O-bit
        push(&mut b, 1, 1); // M: protocol configuration options
        push(&mut b, 1, 4);
        push(&mut b, 16, 11);
        push(&mut b, 0, 16);
        push(&mut b, 0, 1);
        assert_eq!(
            parse(&b).unwrap().detail(),
            "NSAPI 2  cause 7 (dynamic address pool empty)  protocol configuration options (16 bits)"
        );
        assert_eq!(reject_cause(0), "undefined");
        assert_eq!(reject_cause(34), "SNDCP service temporarily not available");
        assert_eq!(reject_cause(35), "reserved cause");
    }

    #[test]
    fn transmit_response_page_reconnect_and_others() {
        let mut b = Vec::new();
        push(&mut b, 7, 4);
        push(&mut b, 3, 4);
        push(&mut b, 1, 1);
        assert_eq!(parse(&b).unwrap().detail(), "NSAPI 3  accepted");
        let mut b = Vec::new();
        push(&mut b, 7, 4);
        push(&mut b, 3, 4);
        push(&mut b, 0, 1);
        push(&mut b, 2, 8);
        assert_eq!(
            parse(&b).unwrap().detail(),
            "NSAPI 3  rejected: 2 (system resources not available)"
        );
        let mut b = Vec::new();
        push(&mut b, 6, 4);
        push(&mut b, 4, 4);
        push(&mut b, 0, 1);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 1, 1);
        push(&mut b, 0xABCD, 16);
        let p = parse(&b).unwrap();
        assert_eq!(
            (p.name(), p.detail().as_str()),
            ("SN-DATA TRANSMIT REQUEST", "NSAPI 4  endpoint ABCD")
        );
        let mut b = Vec::new();
        push(&mut b, 6, 4);
        push(&mut b, 4, 4);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        push(&mut b, 0x3F, 6);
        assert_eq!(parse(&b).unwrap().detail(), "NSAPI 4  enhanced service");
        let mut b = Vec::new();
        push(&mut b, 10, 4);
        push(&mut b, 9, 4);
        push(&mut b, 1, 1);
        let p = parse(&b).unwrap();
        assert_eq!(
            (p.name(), p.detail().as_str()),
            ("SN-PAGE REQUEST", "NSAPI 9  reply requested")
        );
        let mut b = Vec::new();
        push(&mut b, 9, 4);
        push(&mut b, 1, 1);
        push(&mut b, 12, 4);
        push(&mut b, 0, 1);
        let p = parse(&b).unwrap();
        assert_eq!((p.detail().as_str(), p.nsapi()), ("NSAPI 12", Some(12)));
        let mut b = Vec::new();
        push(&mut b, 9, 4);
        push(&mut b, 0, 1);
        push(&mut b, 1, 1);
        assert_eq!(
            parse(&b).unwrap().detail(),
            "no data to send  enhanced service"
        );
        let mut b = Vec::new();
        push(&mut b, 8, 4);
        push(&mut b, 1, 1);
        assert_eq!(parse(&b).unwrap().detail(), "immediate service change");
        let mut b = Vec::new();
        push(&mut b, 11, 4);
        push(&mut b, 6, 4);
        assert_eq!(parse(&b).unwrap().detail(), "for SN-DATA TRANSMIT REQUEST");
        let mut b = Vec::new();
        push(&mut b, 13, 4);
        push(&mut b, 1, 4);
        push(&mut b, 2, 4);
        assert_eq!(
            parse(&b).unwrap().detail(),
            "response  NSAPI 2 (fields not decoded)"
        );
        let mut b = Vec::new();
        push(&mut b, 12, 4);
        push(&mut b, 2, 4);
        assert_eq!(parse(&b).unwrap().detail(), "request (fields not decoded)");
        let mut b = Vec::new();
        push(&mut b, 14, 4);
        let p = parse(&b).unwrap();
        assert_eq!((p.name(), p.pdu_type()), ("SN reserved 14", 14));
    }

    #[test]
    fn timer_and_mtu_tables() {
        assert_eq!(
            (ready_timer(1), ready_timer(14), ready_timer(15)),
            ("200 ms", "300 s", "reserved")
        );
        assert_eq!((standby_timer(1), standby_timer(15)), ("10 s", "forever"));
        assert_eq!(
            (response_wait_timer(0), response_wait_timer(14)),
            ("400 ms", "60 s")
        );
        assert_eq!(
            (1..=7).map(mtu_octets).collect::<Vec<_>>(),
            [
                Some(296),
                Some(576),
                Some(1006),
                Some(1500),
                Some(2002),
                None,
                None
            ]
        );
        assert_eq!(
            transmit_reject_cause(23),
            "requested minimum peak throughput not available"
        );
        assert_eq!(transmit_reject_cause(3), "reserved cause");
    }

    #[test]
    fn summary_with_the_destination() {
        let ip = ipv4(17, [10, 1, 2, 3], [10, 9, 9, 9], &[0, 1, 0, 2]);
        let s = Sndcp {
            pdu: parse(&sn_data(5, 1, 0, 0, &ip)).unwrap(),
            destination: Some(Party::Ssi(4242)),
        };
        assert_eq!(
            s.summary(),
            "SN-DATA  to SSI 4242  NSAPI 1  IPv4 10.1.2.3:1 -> 10.9.9.9:2  UDP  24 octets"
        );
        let mut b = Vec::new();
        push(&mut b, 15, 4);
        let s = Sndcp {
            pdu: parse(&b).unwrap(),
            destination: None,
        };
        assert_eq!(s.summary(), "SN reserved 15");
    }
}
