//! Complete TETRA receiver: from an IQ channel to the bursts of the continuous downlink.

use heterodyne_core::Cf32;
use heterodyne_dsp::ddc::Ddc;
use heterodyne_dsp::modem::{ChannelError, DqpskReceiver, DqpskSymbol};

use super::burst::{Burst, TETRA_BAUD, TETRA_ROLLOFF};
use super::sync::{BurstSync, SyncStats};

/// Channel filter width: the 25 kHz channel (the signal occupies 24.3 kHz; the matched
/// filter does the rest).
pub const DEFAULT_BANDWIDTH_HZ: f64 = 30_000.0;
/// Minimum samples per symbol at the output of the channel filter.
const MIN_SAMPLES_PER_SYMBOL: f64 = 4.0;

/// Receiver statistics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stats {
    /// Demodulated symbols.
    pub symbols: u64,
    /// Estimated carrier frequency offset, in Hz.
    pub freq_offset_hz: f64,
    /// Average quality of the differential constellation (0-1) on the locked symbols.
    pub quality: f64,
    /// NCO jumps of a quarter of the symbol rate (4500 Hz) to leave an image: needed only
    /// with the carrier more than 2250 Hz away from the channel.
    pub alias_jumps: u64,
    pub sync: SyncStats,
}

/// Channel filter, π/4-DQPSK modem and burst synchronization.
pub struct TetraReceiver {
    ddc: Ddc,
    modem: DqpskReceiver,
    sync: BurstSync,
    sample_rate: f64,
    iq: Vec<Cf32>,
    symbols: Vec<DqpskSymbol>,
}

impl TetraReceiver {
    /// Channel at `offset_hz` from the centre of a band sampled at `sample_rate`.
    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
    ) -> Result<TetraReceiver, ChannelError> {
        if !(bandwidth_hz.is_finite() && bandwidth_hz >= 25_000.0) {
            return Err(ChannelError::new(
                "the TETRA channel must be at least 25 kHz wide",
            ));
        }
        if sample_rate < MIN_SAMPLES_PER_SYMBOL * TETRA_BAUD {
            return Err(ChannelError::new(format!(
                "TETRA requires at least {:.0} kS/s",
                MIN_SAMPLES_PER_SYMBOL * TETRA_BAUD / 1e3
            )));
        }
        if offset_hz.abs() + bandwidth_hz / 2.0 >= sample_rate / 2.0 {
            return Err(ChannelError::new(format!(
                "channel at {:.1} kHz from the centre outside the ±{:.1} kHz band",
                offset_hz / 1e3,
                sample_rate / 2e3
            )));
        }
        let ddc = Ddc::new(
            sample_rate,
            offset_hz,
            bandwidth_hz,
            MIN_SAMPLES_PER_SYMBOL * TETRA_BAUD,
        );
        let modem = DqpskReceiver::new(ddc.out_rate(), TETRA_BAUD, TETRA_ROLLOFF);
        Ok(TetraReceiver {
            ddc,
            modem,
            sync: BurstSync::new(),
            sample_rate,
            iq: Vec::new(),
            symbols: Vec::new(),
        })
    }

    /// Receiver on the standard 25 kHz channel.
    pub fn standard(sample_rate: f64, offset_hz: f64) -> Result<TetraReceiver, ChannelError> {
        Self::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ)
    }

    /// Processes a block of wideband samples and queues the complete bursts.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Burst>) {
        self.iq.clear();
        self.ddc.process(input, &mut self.iq);
        self.symbols.clear();
        self.modem.process(&self.iq, &mut self.symbols);
        for s in &self.symbols {
            let at_s = self.ddc.input_position(s.at) / self.sample_rate;
            self.sync.push(s.dibit, at_s, out);
        }
    }

    /// End of the stream: delivers the last burst if it is complete.
    pub fn finish(&mut self, out: &mut Vec<Burst>) {
        self.sync.finish(out);
    }

    pub fn stats(&self) -> Stats {
        Stats {
            symbols: self.modem.symbols(),
            freq_offset_hz: self.modem.frequency_offset() * self.ddc.out_rate(),
            quality: self.modem.locked_quality(),
            alias_jumps: self.modem.alias_jumps(),
            sync: self.sync.stats(),
        }
    }

    /// True if the receiver is locked to the timeslots.
    pub fn locked(&self) -> bool {
        self.sync.locked()
    }
}
