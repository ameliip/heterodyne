//! ACARS: from 2400 bit/s MSK audio to aircraft messages.
//!
//! The chain is `MskChannel` (in `heterodyne-dsp`: channel filter, AM envelope, coherent
//! MSK modem) → [`AcarsDecoder`] (sync, characters with parity, BCS and correction) →
//! [`Message`] (registration, flight, label, text). [`AcarsReceiver`] joins them, from the
//! wideband. [`Assembler`] merges the blocks (ETB) of the same message into one only.

mod assembler;
mod content;
mod crc;
mod decoder;
mod message;
mod receiver;

pub use assembler::{
    Assembled, Assembler, DOWNLINK_TIMEOUT_S, Status as AssemblyStatus, UPLINK_TIMEOUT_S,
};
pub use content::{Content, Oooi, PositionReport, parse_content};
pub use crc::bcs;
pub use decoder::{AcarsDecoder, Block, Stats as DecoderStats, correct};
pub use message::Message;
pub use receiver::{AcarsReceiver, DEFAULT_BANDWIDTH_HZ, Received, Stats};
