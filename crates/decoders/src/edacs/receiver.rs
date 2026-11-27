//! EDACS receiver: from wideband I/Q to decoded control-channel frames, at both the
//! standard 9600 baud and the narrowband 4800 baud profile.

use heterodyne_core::Cf32;
use heterodyne_dsp::modem::{Channel, ChannelError};

use super::{
    CcwWord, EdacsDecoder, EdacsEvent, EdacsFrame, FRAME_BITS, MessageParser, MessageStats, Stats,
};

/// Channel filter width for the 9600 baud profile, in Hz.
pub const DEFAULT_BANDWIDTH_HZ: f64 = 12_500.0;
/// Channel filter width for the narrowband 4800 baud profile, in Hz.
pub const NARROW_BANDWIDTH_HZ: f64 = 7_500.0;

/// EDACS symbol rate.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum EdacsBaudRate {
    /// Standard EDACS: 9600 baud, ±3 kHz deviation, 12.5 kHz channel, 30 ms frame.
    #[default]
    Baud9600,
    /// Narrowband EDACS: 4800 baud, ±1.5 kHz deviation, 7.5 kHz channel, 60 ms frame.
    Baud4800,
}

impl EdacsBaudRate {
    pub const ALL: [EdacsBaudRate; 2] = [EdacsBaudRate::Baud9600, EdacsBaudRate::Baud4800];

    pub fn baud(self) -> f64 {
        match self {
            EdacsBaudRate::Baud9600 => 9_600.0,
            EdacsBaudRate::Baud4800 => 4_800.0,
        }
    }

    pub fn bandwidth_hz(self) -> f64 {
        match self {
            EdacsBaudRate::Baud9600 => DEFAULT_BANDWIDTH_HZ,
            EdacsBaudRate::Baud4800 => NARROW_BANDWIDTH_HZ,
        }
    }

    /// Frame length in bits; the framing does not change with the symbol rate.
    pub fn frame_bits(self) -> usize {
        FRAME_BITS
    }

    pub fn from_baud(baud: u32) -> Option<Self> {
        match baud {
            9_600 => Some(EdacsBaudRate::Baud9600),
            4_800 => Some(EdacsBaudRate::Baud4800),
            _ => None,
        }
    }
}

/// A frame with the time it ended, in seconds from the start of the stream.
#[derive(Debug, Clone, PartialEq)]
pub struct Received {
    pub at_s: f64,
    pub frame: EdacsFrame,
}

/// EDACS channel: filter, FSK receiver and frame decoder.
pub struct EdacsReceiver {
    channel: Channel,
    decoder: EdacsDecoder,
    parser: MessageParser,
    scratch: Vec<EdacsFrame>,
    baud_rate: EdacsBaudRate,
    /// Symbols pushed to the decoder so far.
    symbols: u64,
}

impl EdacsReceiver {
    /// A 9600 baud receiver on the channel at `offset_hz` from the band center.
    pub fn new(sample_rate: f64, offset_hz: f64) -> Result<Self, ChannelError> {
        Self::with_baud(sample_rate, offset_hz, EdacsBaudRate::default())
    }

    pub fn with_baud(
        sample_rate: f64,
        offset_hz: f64,
        baud_rate: EdacsBaudRate,
    ) -> Result<Self, ChannelError> {
        Self::with_baud_and_bandwidth(sample_rate, offset_hz, baud_rate, baud_rate.bandwidth_hz())
    }

    /// Like [`EdacsReceiver::with_baud`], with an explicit channel filter width. The width
    /// only affects selectivity: framing and symbol rate stay those of `baud_rate`.
    pub fn with_baud_and_bandwidth(
        sample_rate: f64,
        offset_hz: f64,
        baud_rate: EdacsBaudRate,
        bandwidth_hz: f64,
    ) -> Result<Self, ChannelError> {
        Ok(EdacsReceiver {
            channel: Channel::new(sample_rate, offset_hz, bandwidth_hz, baud_rate.baud())?,
            decoder: EdacsDecoder::new(),
            parser: MessageParser::new(),
            scratch: Vec::new(),
            baud_rate,
            symbols: 0,
        })
    }

    /// Processes a wideband block; frames completed inside it go to `frames`, the control
    /// channel messages they carry to `events`.
    pub fn process(
        &mut self,
        input: &[Cf32],
        frames: &mut Vec<Received>,
        events: &mut Vec<EdacsEvent>,
    ) {
        let EdacsReceiver {
            channel,
            decoder,
            parser,
            scratch,
            baud_rate,
            symbols,
        } = self;
        channel.process(input, |soft, _| {
            *symbols += 1;
            decoder.push(soft > 0.0, scratch);
            if !scratch.is_empty() {
                // A frame ends at this symbol: timestamp it before the next block starts.
                let at_s = *symbols as f64 / baud_rate.baud();
                for frame in scratch.drain(..) {
                    let start = events.len();
                    for word in frame.distinct() {
                        if word.ok {
                            parser.push(CcwWord::from_raw(word.data), at_s, events);
                        } else {
                            // A lost word could have been the continuation of a pending
                            // header: keep that header with what it has, never pair it with
                            // the next word by force.
                            parser.abort(at_s, events);
                        }
                    }
                    for event in &mut events[start..] {
                        event.inverted = frame.inverted;
                    }
                    frames.push(Received { at_s, frame });
                }
            }
        });
    }

    /// End of stream: an incomplete frame is discarded.
    pub fn finish(&mut self) {
        self.decoder.finish();
        self.parser.finish();
    }

    pub fn stats(&self) -> Stats {
        self.decoder.stats()
    }

    /// Counters for the control-channel messages.
    pub fn messages(&self) -> MessageStats {
        self.parser.stats()
    }

    pub fn baud_rate(&self) -> EdacsBaudRate {
        self.baud_rate
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    fn decode(
        name: &str,
        offset: f64,
        baud_rate: EdacsBaudRate,
        block: usize,
    ) -> (Vec<Received>, Vec<EdacsEvent>, Stats) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset(name).unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut rx = EdacsReceiver::with_baud(fs, offset, baud_rate).unwrap();
        let mut got = Vec::new();
        let mut events = Vec::new();
        let mut buf = vec![Cf32::default(); block];
        loop {
            let n = reader.read(&mut buf).unwrap();
            if n == 0 {
                break;
            }
            rx.process(&buf[..n], &mut got, &mut events);
        }
        rx.finish();
        (got, events, rx.stats())
    }

    fn distinct(frame: &EdacsFrame) -> [u32; 3] {
        let w = frame.distinct();
        assert!(w.iter().all(|w| w.ok), "{w:?}");
        [w[0].data, w[1].data, w[2].data]
    }

    fn expected(name: &str, index: usize) -> Vec<[u32; 3]> {
        let scenario = heterodyne_sim::preset(name).unwrap();
        heterodyne_sim::edacs_signal_frames(&scenario.signals[index].modulation)
            .iter()
            .map(|f| [f.a, f.b, f.c])
            .collect()
    }

    fn expected_messages(name: &str, index: usize) -> Vec<String> {
        let scenario = heterodyne_sim::preset(name).unwrap();
        heterodyne_sim::edacs_signal_messages(&scenario.signals[index].modulation)
            .iter()
            .map(ToString::to_string)
            .collect()
    }

    #[test]
    fn decodes_the_standard_preset_in_every_channel() {
        for (offset, index) in [(-40_000.0, 0), (40_000.0, 1), (100_000.0, 2), (70_000.0, 3)] {
            let want = expected("edacs", index);
            let (got, events, stats) = decode("edacs", offset, EdacsBaudRate::Baud9600, 65_536);
            let frames: Vec<_> = got.iter().map(|r| distinct(&r.frame)).collect();
            assert_eq!(frames, want, "offset {offset}");
            assert_eq!(stats.frames as usize, want.len());
            assert_eq!(stats.words_failed, 0);
            let messages: Vec<_> = events.iter().map(|e| e.message.to_string()).collect();
            assert_eq!(
                messages,
                expected_messages("edacs", index),
                "offset {offset}"
            );
        }
    }

    #[test]
    fn decodes_the_narrowband_preset() {
        for (offset, index) in [(-30_000.0, 0), (30_000.0, 1)] {
            let want = expected("edacs_4800", index);
            let (got, events, stats) =
                decode("edacs_4800", offset, EdacsBaudRate::Baud4800, 65_536);
            let frames: Vec<_> = got.iter().map(|r| distinct(&r.frame)).collect();
            assert_eq!(frames, want, "offset {offset}");
            assert_eq!(stats.frames as usize, want.len());
            let messages: Vec<_> = events.iter().map(|e| e.message.to_string()).collect();
            assert_eq!(
                messages,
                expected_messages("edacs_4800", index),
                "offset {offset}"
            );
        }
    }

    #[test]
    fn output_does_not_depend_on_block_size() {
        let a = decode("edacs", -40_000.0, EdacsBaudRate::Baud9600, 1);
        let b = decode("edacs", -40_000.0, EdacsBaudRate::Baud9600, 4_096);
        assert_eq!(a, b);
        let a = decode("edacs_4800", 30_000.0, EdacsBaudRate::Baud4800, 1);
        let b = decode("edacs_4800", 30_000.0, EdacsBaudRate::Baud4800, 4_096);
        assert_eq!(a, b);
    }

    #[test]
    fn refuses_a_channel_outside_the_band() {
        assert!(EdacsReceiver::new(100_000.0, 80_000.0).is_err());
        assert!(EdacsReceiver::with_baud(20_000.0, 0.0, EdacsBaudRate::Baud9600).is_err());
    }
}
