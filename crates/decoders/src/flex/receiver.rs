//! Complete FLEX receiver: from the wideband signal to the pages.

use heterodyne_core::Cf32;
use heterodyne_dsp::ddc::Ddc;
use heterodyne_dsp::modem::{ChannelError, Fsk4Receiver};

use super::decoder::{FlexDecoder, HEADER_BAUD, Message, Stats};

/// Default channel filter width, in Hz: the levels at ±4800 Hz with the symbols at
/// 3200 baud, plus the tuning error.
pub const DEFAULT_BANDWIDTH_HZ: f64 = 20_000.0;
/// Minimum samples per symbol at the highest rate (3200 baud).
const MIN_SAMPLES_PER_SYMBOL: f64 = 16.0;

/// A page with the end instant of the frame, in seconds from the start of the stream.
#[derive(Debug, Clone, PartialEq)]
pub struct Received {
    pub at_s: f64,
    pub message: Message,
}

/// FLEX channel: channel filter, two- and four-level modem, decoder.
pub struct FlexReceiver {
    ddc: Ddc,
    modem: Fsk4Receiver,
    decoder: FlexDecoder,
    iq: Vec<Cf32>,
    scratch: Vec<Message>,
    /// Channel samples processed.
    samples: u64,
}

impl FlexReceiver {
    pub fn standard(sample_rate: f64, offset_hz: f64) -> Result<Self, ChannelError> {
        Self::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ)
    }

    pub fn new(sample_rate: f64, offset_hz: f64, bandwidth_hz: f64) -> Result<Self, ChannelError> {
        if !(bandwidth_hz.is_finite() && bandwidth_hz > 2.0 * HEADER_BAUD) {
            return Err(ChannelError::new(format!(
                "FLEX channel must be at least {:.1} kHz wide",
                2.0 * HEADER_BAUD / 1e3
            )));
        }
        if offset_hz.abs() + bandwidth_hz / 2.0 >= sample_rate / 2.0 {
            return Err(ChannelError::new(format!(
                "channel at {:+.0} Hz from center ({:.0} Hz wide) is outside the ±{:.0} Hz band",
                offset_hz,
                bandwidth_hz,
                sample_rate / 2.0
            )));
        }
        let ddc = Ddc::new(
            sample_rate,
            offset_hz,
            bandwidth_hz,
            MIN_SAMPLES_PER_SYMBOL * 2.0 * HEADER_BAUD,
        );
        if ddc.out_rate() < 4.0 * 2.0 * HEADER_BAUD {
            return Err(ChannelError::new(format!(
                "{:.0} kS/s are too few for FLEX: at least {:.1} kS/s are needed",
                sample_rate / 1e3,
                8.0 * HEADER_BAUD / 1e3
            )));
        }
        Ok(FlexReceiver {
            modem: Fsk4Receiver::new(ddc.out_rate(), &[HEADER_BAUD, 2.0 * HEADER_BAUD]),
            ddc,
            decoder: FlexDecoder::new(),
            iq: Vec::new(),
            scratch: Vec::new(),
            samples: 0,
        })
    }

    /// Processes a wideband block; the pages of finished frames go to `out`.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Received>) {
        self.iq.clear();
        self.ddc.process(input, &mut self.iq);
        let rate = self.ddc.out_rate();
        for x in &self.iq {
            self.samples += 1;
            let Some(soft) = self.modem.push(*x) else {
                continue;
            };
            self.decoder.push(soft, &mut self.scratch);
            if let Some(pattern) = self.decoder.take_training() {
                self.modem.train(pattern, 64);
            }
            // The modem follows the decoder: rate and levels change at the right symbol.
            let baud = self.decoder.baud();
            if baud != self.modem.baud() {
                self.modem.set_baud(baud);
            }
            self.modem.set_hold(self.decoder.hold());
            if !self.scratch.is_empty() {
                let at_s = self.samples as f64 / rate;
                out.extend(
                    self.scratch
                        .drain(..)
                        .map(|message| Received { at_s, message }),
                );
            }
        }
    }

    pub fn stats(&self) -> Stats {
        self.decoder.stats()
    }

    /// Tuning error and deviation measured on the last sync, in Hz.
    pub fn offset_hz(&self) -> f64 {
        self.modem.offset_hz()
    }

    pub fn deviation_hz(&self) -> f64 {
        self.modem.deviation_hz()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flex::{Content, Fragment};
    use heterodyne_core::sigmf::Reader;

    fn decode(name: &str, offset: f64, block: usize) -> (Vec<Received>, Stats) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset(name).unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut rx = FlexReceiver::standard(reader.sample_rate(), offset).unwrap();
        let mut got = Vec::new();
        let mut buf = vec![Cf32::default(); block];
        loop {
            let n = reader.read(&mut buf).unwrap();
            if n == 0 {
                break;
            }
            rx.process(&buf[..n], &mut got);
        }
        (got, rx.stats())
    }

    fn alpha(r: &Received) -> &str {
        match &r.message.page.content {
            Content::Alpha { text, fragment, .. } => {
                assert_eq!(*fragment, Fragment::Complete);
                text
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn decodes_every_mode_of_the_preset_regardless_of_block_size() {
        let (a, stats) = decode("flex", 50_000.0, 65_536);
        let (b, _) = decode("flex", 50_000.0, 10_000);
        assert_eq!(a, b);
        assert_eq!(stats.frames, 1);
        assert_eq!(a.len(), 5, "{a:?}");
        // K and S checks pass on alphanumerics and numerics, are absent on tones and shorts.
        let checks: Vec<_> = a.iter().map(|r| r.message.page.checked).collect();
        assert_eq!(checks, [Some(true), Some(true), None, None, Some(true)]);
        assert_eq!(a[0].message.page.capcode, 1_234_567);
        assert_eq!(alpha(&a[0]), "Prova Heterodyne: FLEX 1600");
        assert_eq!((a[0].message.cycle, a[0].message.frame), (3, 10));
        assert_eq!(
            a[1].message.page.content,
            Content::Numeric("0612-345 678".into())
        );
        assert_eq!(a[2].message.page.content, Content::Tone);
        assert_eq!(a[3].message.page.content, Content::Short("911".into()));
        assert_eq!(a[4].message.page.capcode, 123_456_789);
        assert!(a[4].message.page.long_address);
        assert_eq!(alpha(&a[4]), "Capcode lungo");

        let (got, _) = decode("flex", -50_000.0, 65_536);
        let phases: Vec<char> = got.iter().map(|r| r.message.phase).collect();
        assert_eq!(phases, ['A', 'C', 'C']);
        assert_eq!(alpha(&got[1]), "Fase C a quattro livelli");
        assert_eq!(
            got[2].message.page.content,
            Content::Numeric("[112] 3456".into())
        );
        assert_eq!(got[0].message.mode.label(), "3200/4");

        let (got, _) = decode("flex", 100_000.0, 65_536);
        assert_eq!(got.len(), 4, "{got:?}");
        assert_eq!(got[0].message.mode.label(), "6400/4");
        assert_eq!(alpha(&got[2]), "Tre");
        assert_eq!(got[3].message.phase, 'D');
        assert_eq!(got[3].message.page.capcode, 2_500_000_000);
        assert_eq!(
            got[3].message.page.content,
            Content::Numeric("4444 5555".into())
        );

        let (got, stats) = decode("flex", -100_000.0, 65_536);
        assert_eq!(stats.frames, 2);
        assert_eq!(got.len(), 3, "{got:?}");
        assert!(alpha(&got[0]).ends_with("UVWXY"));
        assert_eq!((got[1].message.cycle, got[1].message.frame), (0, 0));
        assert_eq!(alpha(&got[2]), "Fase C");
        assert_eq!(got[2].message.phase, 'C');
    }

    #[test]
    fn refuses_a_channel_outside_the_band() {
        assert!(FlexReceiver::standard(250_000.0, 120_000.0).is_err());
        assert!(FlexReceiver::standard(20_000.0, 0.0).is_err());
    }
}
