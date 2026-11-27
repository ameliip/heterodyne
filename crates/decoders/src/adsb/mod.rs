//! ADS-B and Mode S at 1090 MHz: parity verification, message content, aircraft list.
//!
//! The chain is [`AdsbReceiver`]: the pulse demodulator of `heterodyne-dsp`
//! ([`ModeSDemod`](heterodyne_dsp::modem::ModeSDemod)) proposes the candidates, [`Frame::check`]
//! accepts or discards them with the parity, [`Frame::content`] interprets them and [`Tracker`]
//! keeps the state of each aircraft and resolves the CPR positions.

mod cpr;
mod crc;
mod fields;
mod message;
mod receiver;
mod tracker;

pub use cpr::{Cpr, distance_km, global as cpr_global, local as cpr_local, nl as cpr_nl};
pub use crc::{crc24, single_bit_error, syndrome};
pub use fields::{altitude_ac12, altitude_ac13, callsign, squawk};
pub use message::{Content, Frame, Parity, Speed, frame_bits};
pub use receiver::{AdsbReceiver, Received};
pub use tracker::{Aircraft, AircraftStatus, KNOWN_FOR_S, Tracker};

/// Frequency of Mode S and ADS-B replies.
pub const ADSB_FREQ_HZ: f64 = 1_090_000_000.0;
