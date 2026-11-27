//! ACARS receiver: from wideband to messages.

use heterodyne_core::Cf32;
use heterodyne_dsp::modem::{ChannelError, MSK_BAUD, MskChannel};

use super::{AcarsDecoder, DecoderStats, Message};

/// Default channel filter width, in Hz: the ACARS channel is 25 kHz wide and the AM
/// occupies ±2.4 kHz; the rest leaves margin for tuning error.
pub const DEFAULT_BANDWIDTH_HZ: f64 = 12_500.0;

/// A received message.
#[derive(Debug, Clone, PartialEq)]
pub struct Received {
    /// Instant of the signal at which the block closed, in seconds from the start.
    pub at_s: f64,
    pub message: Message,
    /// Carrier level in the channel at the end of the block, in dBFS.
    pub level_dbfs: f32,
}

/// Maximum distance between two copies of the same message decoded by the two branches of
/// the demodulator, in seconds.
const SAME_MESSAGE_S: f64 = 0.05;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Decoder counters of the branch that delivered more blocks.
    pub decoder: DecoderStats,
    /// Blocks with a correct BCS but unreadable fields.
    pub unreadable: u32,
    /// Messages delivered.
    pub messages: u32,
}

/// An ACARS channel: MSK modem on AM, blocks, fields.
///
/// The modem has two branches (see `MskChannel::process`): each has its own decoder, and a
/// message decoded by both comes out only once.
pub struct AcarsReceiver {
    channel: MskChannel,
    decoders: [AcarsDecoder; 2],
    bits: [u64; 2],
    /// Last delivered message, to discard the copy from the other branch.
    last: Option<(f64, Message)>,
    unreadable: u32,
    messages: u32,
}

impl AcarsReceiver {
    /// A receiver on the channel at `offset_hz` from the band center.
    pub fn new(sample_rate: f64, offset_hz: f64, bandwidth_hz: f64) -> Result<Self, ChannelError> {
        Ok(AcarsReceiver {
            channel: MskChannel::new(sample_rate, offset_hz, bandwidth_hz)?,
            decoders: [AcarsDecoder::new(), AcarsDecoder::new()],
            bits: [0; 2],
            last: None,
            unreadable: 0,
            messages: 0,
        })
    }

    pub fn standard(sample_rate: f64, offset_hz: f64) -> Result<Self, ChannelError> {
        Self::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ)
    }

    /// Processes a wideband block; completed messages go into `out`.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Received>) {
        let (decoders, bits, unreadable) =
            (&mut self.decoders, &mut self.bits, &mut self.unreadable);
        let mut done = Vec::new();
        self.channel.process(input, |branch, soft, level| {
            bits[branch] += 1;
            let decoder = &mut decoders[branch];
            if let Some(block) = decoder.push(soft > 0.0) {
                match Message::parse(&block) {
                    Some(message) => {
                        done.push(Received {
                            at_s: bits[branch] as f64 / MSK_BAUD,
                            message,
                            level_dbfs: level,
                        });
                    }
                    None => *unreadable += 1,
                }
            }
            decoder.in_block()
        });
        for r in done {
            let copy = self.last.as_ref().is_some_and(|(at, m)| {
                (r.at_s - at).abs() < SAME_MESSAGE_S && same_content(m, &r.message)
            });
            if copy {
                continue;
            }
            self.last = Some((r.at_s, r.message.clone()));
            self.messages += 1;
            out.push(r);
        }
    }

    pub fn stats(&self) -> Stats {
        let [a, b] = [self.decoders[0].stats(), self.decoders[1].stats()];
        Stats {
            decoder: if a.blocks >= b.blocks { a } else { b },
            unreadable: self.unreadable,
            messages: self.messages,
        }
    }
}

/// The same message, apart from the corrected bits.
fn same_content(a: &Message, b: &Message) -> bool {
    Message {
        corrected_bits: 0,
        ..a.clone()
    } == Message {
        corrected_bits: 0,
        ..b.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    fn run(path: &std::path::Path, offset: f64, size: usize) -> (Vec<Received>, Stats) {
        let mut reader = Reader::open(path).unwrap();
        let fs = reader.sample_rate();
        let mut rx = AcarsReceiver::standard(fs, offset).unwrap();
        let mut got = Vec::new();
        let mut block = vec![Cf32::default(); size];
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            rx.process(&block[..n], &mut got);
        }
        (got, rx.stats())
    }

    /// The `acars` preset gives the same messages whatever the block size; the wrong
    /// bit of the fifth message is corrected; the weak channel gives its two.
    #[test]
    fn decodes_the_preset_regardless_of_block_size() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("acars").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let (a, stats) = run(&out.meta, -100_000.0, 65_536);
        let (b, _) = run(&out.meta, -100_000.0, 7_777);
        let strip = |v: &[Received]| v.iter().map(|r| r.message.clone()).collect::<Vec<_>>();
        assert_eq!(strip(&a), strip(&b));
        assert_eq!(a.len(), 5, "{a:#?}");
        assert_eq!(stats.messages, 5);
        let m = &a[0].message;
        assert_eq!((m.reg.as_str(), m.flight.as_str()), ("I-AAAA", "AZ0123"));
        assert_eq!(m.text, "#DFB/PROVA HETERODYNE ACARS");
        assert_eq!(a[1].message.ack, Some('1'));
        assert!(a[2].message.text.is_empty());
        assert!(a[3].message.etb);
        assert_eq!(a[3].message.text, "3N01 POSRPT\r\n/POS N12123E012345");
        assert_eq!(a[4].message.corrected_bits, 1);
        assert_eq!(a[4].message.text, "UN BIT SBAGLIATO DA CORREGGERE");
        assert!(a.windows(2).all(|w| w[0].at_s < w[1].at_s));
        assert!(a[0].level_dbfs > -45.0 && a[0].level_dbfs < -35.0);

        let (weak, _) = run(&out.meta, 100_000.0, 65_536);
        assert_eq!(weak.len(), 2, "{weak:#?}");
        assert_eq!(weak[0].message.label, "_d");
        assert_eq!(weak[1].message.text, "SEGNALE DEBOLE");
        let (none, _) = run(&out.meta, 0.0, 65_536);
        assert!(none.is_empty());
    }

    /// The third channel of the preset (+50 kHz) carries messages with content: OOOI, position
    /// and label 44 events, routes; the `/POS` block of the strong channel gives a position.
    #[test]
    fn reads_the_content_of_the_preset_messages() {
        use super::super::Content;
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("acars").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let (data, stats) = run(&out.meta, 50_000.0, 65_536);
        assert_eq!(stats.messages, 6, "{data:#?}");
        let summaries: Vec<Option<String>> = data
            .iter()
            .map(|r| r.message.content().map(|c| c.summary()))
            .collect();
        let want = [
            "OOOI  ZZZZ>YYYY  OUT 05:42  OFF 05:54  ON 06:30  IN 06:41",
            "POS  12.2050 N  12.5750 E  35000 ft  ZZZZ>YYYY  10:54  ETA 11:30",
            "OOOI  ZZZZ>YYYY  OFF 10:54  ETA 11:30",
            "OOOI  ZZZZ>YYYY",
            "OOOI  ?>YYYY  ETA 14:15",
            "OOOI  ?>YYYY  ETA 12:34",
        ];
        for (got, want) in summaries.iter().zip(want) {
            assert_eq!(got.as_deref(), Some(want), "{summaries:#?}");
        }
        assert!(matches!(
            data[1].message.content(),
            Some(Content::Position(_))
        ));

        let (strong, _) = run(&out.meta, -100_000.0, 65_536);
        let contents: Vec<_> = strong.iter().filter_map(|r| r.message.content()).collect();
        assert_eq!(contents.len(), 1, "{contents:#?}");
        assert_eq!(contents[0].summary(), "POS  12.1230 N  12.3450 E");
        // The weak channel has nothing to read.
        let (weak, _) = run(&out.meta, 100_000.0, 65_536);
        assert!(weak.iter().all(|r| r.message.content().is_none()));
    }

    #[test]
    fn refuses_a_channel_outside_the_band() {
        assert!(AcarsReceiver::standard(250_000.0, 120_000.0).is_err());
        assert!(AcarsReceiver::new(250_000.0, 0.0, 3_000.0).is_err());
    }
}
