//! Complete POCSAG receiver: from the wideband signal to the messages, at the requested rates.

use heterodyne_core::Cf32;
use heterodyne_dsp::modem::{Channel, ChannelError};

use super::{BAUD_RATES, Message, PocsagDecoder, Stats};

/// Default channel filter width, in Hz.
pub const DEFAULT_BANDWIDTH_HZ: f64 = 12_500.0;

/// A message with the rate at which it was received.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Received {
    pub baud: u32,
    pub message: Message,
}

/// One receiver per rate: FSK channel and decoder.
struct Lane {
    baud: f64,
    channel: Channel,
    decoder: PocsagDecoder,
}

/// POCSAG channel at the given rates (usually 512, 1200 and 2400 together).
pub struct PocsagReceiver {
    lanes: Vec<Lane>,
    scratch: Vec<Message>,
}

impl PocsagReceiver {
    /// A receiver on the channel at `offset_hz` from the band center, with all three
    /// standard rates.
    pub fn standard(sample_rate: f64, offset_hz: f64) -> Result<Self, ChannelError> {
        Self::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ, &BAUD_RATES)
    }

    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
        bauds: &[f64],
    ) -> Result<Self, ChannelError> {
        let lanes = bauds
            .iter()
            .map(|&baud| {
                Ok(Lane {
                    baud,
                    channel: Channel::new(sample_rate, offset_hz, bandwidth_hz, baud)?,
                    decoder: PocsagDecoder::new(),
                })
            })
            .collect::<Result<Vec<_>, ChannelError>>()?;
        Ok(PocsagReceiver {
            lanes,
            scratch: Vec::new(),
        })
    }

    /// Processes a wideband block; the completed messages go to `out`.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Received>) {
        for lane in &mut self.lanes {
            let (decoder, scratch) = (&mut lane.decoder, &mut self.scratch);
            lane.channel
                .process(input, |soft, _| decoder.push(soft > 0.0, scratch));
            drain(lane.baud, scratch, out);
        }
    }

    /// Closes the messages still open: to be called at the end of the stream.
    pub fn finish(&mut self, out: &mut Vec<Received>) {
        for lane in &mut self.lanes {
            lane.decoder.finish(&mut self.scratch);
            drain(lane.baud, &mut self.scratch, out);
        }
    }

    /// Batches locked by all the rates together.
    pub fn batches(&self) -> u32 {
        self.lanes.iter().map(|l| l.decoder.stats().batches).sum()
    }

    /// Counters of each rate.
    pub fn stats(&self) -> impl Iterator<Item = (f64, Stats)> + '_ {
        self.lanes.iter().map(|l| (l.baud, l.decoder.stats()))
    }
}

fn drain(baud: f64, from: &mut Vec<Message>, out: &mut Vec<Received>) {
    out.extend(from.drain(..).map(|message| Received {
        baud: baud as u32,
        message,
    }));
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    /// The `pocsag` preset gives the same messages as the `pocsag` command, whatever the
    /// block size, and the other rates lock nothing.
    #[test]
    fn decodes_the_preset_regardless_of_block_size() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("pocsag").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        // The preset is centered at 466 MHz; the 1200 baud channel is at 465.96 MHz.
        let offset = -40_000.0;
        let run = |size: usize| {
            let mut reader = Reader::open(&out.meta).unwrap();
            let mut rx = PocsagReceiver::new(fs, offset, 12_500.0, &BAUD_RATES).unwrap();
            let mut got = Vec::new();
            let mut block = vec![Cf32::default(); size];
            loop {
                let n = reader.read(&mut block).unwrap();
                if n == 0 {
                    break;
                }
                rx.process(&block[..n], &mut got);
            }
            rx.finish(&mut got);
            got
        };
        let a = run(65_536);
        let b = run(10_000);
        assert_eq!(a, b);
        assert_eq!(a.len(), 4, "{a:?}");
        assert!(a.iter().all(|r| r.baud == 1200));
        assert_eq!(a[0].message.address, 1_234_567);
    }

    #[test]
    fn refuses_a_channel_outside_the_band() {
        assert!(PocsagReceiver::standard(250_000.0, 200_000.0).is_err());
    }
}
