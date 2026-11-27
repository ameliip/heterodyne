//! A complete FSK channel: from the wideband signal to the symbols.

use std::fmt;

use heterodyne_core::Cf32;

use super::FskReceiver;
use crate::ddc::Ddc;

/// Minimum samples per symbol at the channel filter output.
const MIN_SAMPLES_PER_SYMBOL: f64 = 8.0;

/// Channel parameters not usable with the given source.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChannelError(String);

impl fmt::Display for ChannelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ChannelError {}

impl ChannelError {
    pub fn new(text: impl Into<String>) -> Self {
        ChannelError(text.into())
    }
}

/// An FSK channel: channel filter ([`Ddc`]) and [`FskReceiver`]. Used by the `fsk` and
/// `pocsag` CLI commands and by the app engine.
pub struct Channel {
    ddc: Ddc,
    rx: FskReceiver,
    iq: Vec<Cf32>,
    soft: Vec<f32>,
    /// Channel samples handed to the receiver at a time: about one symbol, so the receiver
    /// state can be read symbol by symbol.
    step: usize,
}

impl Channel {
    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
        baud: f64,
    ) -> Result<Channel, ChannelError> {
        let err = |text: String| Err(ChannelError(text));
        if !(baud.is_finite() && baud > 0.0) {
            return err("the baud rate must be positive".into());
        }
        if !(bandwidth_hz.is_finite() && bandwidth_hz > baud) {
            return err(format!(
                "the channel must be wider than the symbol rate ({baud} baud)"
            ));
        }
        if offset_hz.abs() + bandwidth_hz / 2.0 >= sample_rate / 2.0 {
            return err(format!(
                "the channel at {:+.0} Hz from the center ({:.0} Hz wide) is outside ±{:.0} Hz",
                offset_hz,
                bandwidth_hz,
                sample_rate / 2.0
            ));
        }
        let ddc = Ddc::new(
            sample_rate,
            offset_hz,
            bandwidth_hz,
            MIN_SAMPLES_PER_SYMBOL * baud,
        );
        let samples_per_symbol = ddc.out_rate() / baud;
        if samples_per_symbol < 4.0 {
            return err(format!(
                "{baud} baud is too much for {:.0} kS/s: at least 4 samples per symbol are needed",
                sample_rate / 1e3
            ));
        }
        Ok(Channel {
            rx: FskReceiver::new(ddc.out_rate(), baud),
            ddc,
            iq: Vec::new(),
            soft: Vec::new(),
            step: samples_per_symbol as usize,
        })
    }

    pub fn samples_per_symbol(&self) -> f64 {
        self.ddc.out_rate() / self.rx.nominal_baud()
    }

    /// Processes a wideband block and delivers the symbols one at a time, with the receiver
    /// in the state in which it produced them.
    pub fn process(&mut self, input: &[Cf32], mut on_symbol: impl FnMut(f32, &FskReceiver)) {
        self.iq.clear();
        self.ddc.process(input, &mut self.iq);
        for chunk in self.iq.chunks(self.step) {
            self.soft.clear();
            self.rx.process(chunk, &mut self.soft);
            for symbol in &self.soft {
                on_symbol(*symbol, &self.rx);
            }
        }
    }
}
