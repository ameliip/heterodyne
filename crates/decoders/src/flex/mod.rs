//! FLEX (Motorola paging system, ARIB STD-43A): from the 2FSK and 4FSK symbols to the
//! pages.
//!
//! Frames of 1.875 s with the sync and the FIW at 1600 baud on two levels and the data part
//! at 1600 or 3200 baud on two or four levels (1600, 3200 or 6400 bit/s), in one, two or
//! four phases. [`FlexReceiver`] puts together the channel filter, the modem
//! ([`heterodyne_dsp::modem::Fsk4Receiver`]) e [`FlexDecoder`].
//!
//! It does not do (known limits): joining the fragments of a long alphanumeric message over
//! several frames, expanding group messages to the capcodes assigned by the instructions,
//! checking the K and S checks of the messages, reading the extra BIWs (date and time).

mod bch;
mod decoder;
mod page;
mod receiver;

pub use bch::{checksum_ok, correct};
pub use decoder::{FlexDecoder, HEADER_BAUD, Message, Mode, Stats};
pub use page::{
    Content, Fragment, GROUP_CAPCODE_MAX, GROUP_CAPCODE_MIN, NUMERIC_DIGITS, PHASE_WORDS, Page,
};
pub use receiver::{DEFAULT_BANDWIDTH_HZ, FlexReceiver, Received};
