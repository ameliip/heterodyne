//! ISM sensors in OOK (433.92 MHz): weather stations, thermometers, remotes.
//!
//! The [`OokChannel`](heterodyne_dsp::modem::OokChannel) modem gives the durations of pulses
//! and gaps; each device reads them with its coding ([`Coding`]: PPM or PWM) and checks the
//! bits, with the rules of the rtl_433 decoders whose model and field names it repeats. It
//! reads the Nexus, Prologue and Rubicson (thermometers and hygrometers) and the generic
//! PT2262/EV1527 remotes.

mod bits;
mod devices;
mod receiver;

pub use bits::{BitRows, Coding, crc8, slice};
pub use devices::{
    DEVICES, Device, Reading, Value, generic_remote, nexus, prologue, rows_hex, rubicson,
};
pub use receiver::{IsmReceiver, Received, Stats, decode_train, width_groups};
