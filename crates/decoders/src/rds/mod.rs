//! RDS (Radio Data System, IEC 62106): the data that accompany FM transmissions.
//!
//! Three stages: [`RdsDemod`] extracts the bits from the FM multiplex (57 kHz subcarrier),
//! [`BlockSync`] finds the 26-bit blocks and checks their errors, [`Station`] collects
//! from the groups what the station declares: identification, name, text.
//! [`RdsDecoder`] puts them in sequence.

mod block;
mod demod;
mod station;

pub use block::{BlockSync, Group};
pub use demod::RdsDemod;
pub use station::Station;

/// Subcarrier frequency, third harmonic of the stereo pilot.
pub const SUBCARRIER_HZ: f64 = 57_000.0;
/// Bits per second: the subcarrier divided by 48.
pub const BIT_RATE: f64 = SUBCARRIER_HZ / 48.0;

/// Complete decoder: from the FM multiplex to the station data.
pub struct RdsDecoder {
    demod: RdsDemod,
    sync: BlockSync,
    station: Station,
    bits: Vec<bool>,
}

impl RdsDecoder {
    /// `mpx_rate` is the sampling frequency of the multiplex, that is of the output of the
    /// FM discriminator. It must exceed 125 kHz so that the subcarrier fits.
    pub fn new(mpx_rate: f64) -> Self {
        RdsDecoder {
            demod: RdsDemod::new(mpx_rate),
            sync: BlockSync::default(),
            station: Station::default(),
            bits: Vec::new(),
        }
    }

    /// Processes a stretch of multiplex. Returns how many groups it received.
    pub fn process(&mut self, mpx: &[f32]) -> usize {
        self.bits.clear();
        self.demod.process(mpx, &mut self.bits);
        let mut groups = 0;
        for bit in &self.bits {
            if let Some(group) = self.sync.push(*bit) {
                self.station.update(&group);
                groups += 1;
            }
        }
        groups
    }

    pub fn station(&self) -> &Station {
        &self.station
    }

    pub fn sync(&self) -> &BlockSync {
        &self.sync
    }
}
