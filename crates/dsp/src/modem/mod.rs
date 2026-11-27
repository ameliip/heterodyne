//! Blocks common to the digital modems: from channel samples to bits.
//!
//! The typical chain is [`FskReceiver`] (which joins [`FskDemod`], [`LevelTracker`] and
//! [`ClockRecovery`]) followed by [`SyncSearch`] on the bits; [`Channel`] adds the channel
//! filter in front. The single blocks stay usable on their own: clock recovery, for
//! example, serves any two-level waveform centered on zero.
//!
//! [`ModeSDemod`] is the standalone pulse modem of Mode S (ADS-B). [`AfskChannel`] is the
//! 1200 baud Bell 202 AFSK modem of AX.25 (APRS) on an FM channel.
//! [`MskChannel`] is the 2400 bit/s MSK modem of ACARS on an AM channel.
//! [`Fsk4Receiver`] receives two- or four-level FSK with the symbol rate changing halfway
//! through the transmission, as in FLEX.
//! [`DqpskReceiver`] receives the π/4-DQPSK of TETRA (differential detection, feedforward
//! clock and frequency recovery) and delivers the symbols with their instant.
//! [`OokChannel`] receives the OOK of ISM sensors and delivers pulse and gap durations
//! ([`PulseTrain`]): the bits are decided by the decoder of each device.

mod afsk;
mod channel;
mod clock;
mod dqpsk;
mod fsk;
mod fsk4;
mod mode_s;
mod msk;
mod ook;
mod sync;

pub use afsk::{AFSK_BAUD, AFSK_MARK_HZ, AFSK_SPACE_HZ, AfskChannel, AfskDemod};
pub use channel::{Channel, ChannelError};
pub use clock::ClockRecovery;
pub use dqpsk::{DqpskReceiver, DqpskSymbol, dibit_phase, rrc};
pub use fsk::{FskDemod, FskReceiver, LevelTracker};
pub use fsk4::{Fsk4Receiver, four_level};
pub use mode_s::{MODE_S_LONG_BITS, MODE_S_SHORT_BITS, ModeSCandidate, ModeSDemod, ModeSStats};
pub use msk::{MSK_BAUD, MSK_CENTER_HZ, MskChannel, MskDemod};
pub use ook::{
    OOK_DEFAULT_BW_HZ, OOK_END_GAP_US, OOK_MAX_PULSES, OokChannel, OokDemod, OokPulse, PulseTrain,
};
pub use sync::{SyncHit, SyncSearch};
