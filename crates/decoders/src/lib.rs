//! Digital decoders: from demodulated samples to the transmitted data.
//!
//! Every decoder is streaming, like the blocks of `heterodyne-dsp`: the result does not depend
//! on how the input is split into blocks.

pub mod acars;
pub mod adsb;
pub mod aprs;
pub mod dmr;
pub mod edacs;
pub mod flex;
pub mod ism;
pub mod pocsag;
pub mod rds;
pub mod tetra;
