//! AX.25 and APRS: from the 1200-baud AFSK symbols to the packets.
//!
//! The chain is `AfskChannel` (in `heterodyne-dsp`) → NRZI decoding → [`HdlcDecoder`] (flags,
//! bit stuffing, FCS check) → [`Frame`] (addresses and information field) → [`Content`]
//! (position, message, status, weather, objects, items, telemetry). [`AprsReceiver`] joins
//! them, from the wideband signal.

mod ax25;
mod crc;
mod hdlc;
mod info;
mod mice;
mod receiver;

pub use ax25::{Address, Frame};
pub use crc::fcs;
pub use hdlc::{HdlcDecoder, HdlcStats};
pub use info::{Content, Position, Telemetry, Weather, parse_aprs, parse_info};
pub use mice::MicEStatus;
pub use receiver::{AprsReceiver, DEFAULT_BANDWIDTH_HZ, Packet, Stats};

/// PID of APRS packets (no layer 3).
pub const PID_NO_LAYER3: u8 = 0xF0;
/// Control of a UI (Unnumbered Information) frame, without the P/F bit.
pub const CONTROL_UI: u8 = 0x03;
