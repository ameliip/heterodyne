//! POCSAG (ITU-R M.584): from the FSK receiver bits to the messages.
//!
//! [`PocsagDecoder`] receives the bits as they come out of `FskReceiver` (bit 1 = high
//! frequency) and finds the polarity by itself: the sync word arrives negated when, as per
//! the standard, bit 1 is transmitted on the low frequency.

mod bch;
mod decoder;
mod message;
mod receiver;

pub use bch::{Codeword, correct};
pub use decoder::{PocsagDecoder, Stats};
pub use message::{Content, ContentMode, Message, alpha_text, numeric_text};
pub use receiver::{DEFAULT_BANDWIDTH_HZ, PocsagReceiver, Received};

/// Sync word of each batch.
pub const SYNC: u32 = 0x7CD2_15D8;
/// Fill word.
pub const IDLE: u32 = 0x7A89_C197;
/// Rates provided by the standard.
pub const BAUD_RATES: [f64; 3] = [512.0, 1200.0, 2400.0];
