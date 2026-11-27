//! AX.25/APRS receiver: from the wideband signal to the packets.

use heterodyne_core::Cf32;
use heterodyne_dsp::modem::{AFSK_BAUD, AfskChannel, ChannelError};

use super::{Content, Frame, HdlcDecoder, HdlcStats, parse_aprs};

/// Default channel filter width, in Hz: narrow FM with ±3 kHz deviation and the
/// 2200 Hz tones occupies about 10 kHz.
pub const DEFAULT_BANDWIDTH_HZ: f64 = 16_000.0;

/// A received packet.
#[derive(Debug, Clone, PartialEq)]
pub struct Packet {
    /// Instant of the signal at which the frame closed, in seconds from the beginning.
    pub at_s: f64,
    pub frame: Frame,
    /// APRS content, for UI frames with PID 0xF0.
    pub content: Option<Content>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    pub hdlc: HdlcStats,
    /// Frames with a correct FCS but invalid addresses.
    pub bad_addresses: u32,
    /// Delivered packets.
    pub packets: u32,
}

/// 1200-baud AFSK channel: modem, NRZI, HDLC and AX.25.
pub struct AprsReceiver {
    channel: AfskChannel,
    hdlc: HdlcDecoder,
    /// Tone of the previous symbol, for NRZI.
    previous: bool,
    symbols: u64,
    frames: Vec<Vec<u8>>,
    bad_addresses: u32,
    packets: u32,
}

impl AprsReceiver {
    /// A receiver on the channel at `offset_hz` from the centre of the band.
    pub fn new(sample_rate: f64, offset_hz: f64, bandwidth_hz: f64) -> Result<Self, ChannelError> {
        Ok(AprsReceiver {
            channel: AfskChannel::new(sample_rate, offset_hz, bandwidth_hz)?,
            hdlc: HdlcDecoder::new(),
            previous: false,
            symbols: 0,
            frames: Vec::new(),
            bad_addresses: 0,
            packets: 0,
        })
    }

    pub fn standard(sample_rate: f64, offset_hz: f64) -> Result<Self, ChannelError> {
        Self::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ)
    }

    /// Processes a wideband block; the completed packets are appended to `out`.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Packet>) {
        let (hdlc, previous, symbols, frames) = (
            &mut self.hdlc,
            &mut self.previous,
            &mut self.symbols,
            &mut self.frames,
        );
        let mut closed = Vec::new();
        self.channel.process(input, |soft| {
            *symbols += 1;
            let tone = soft > 0.0;
            // NRZI: the same tone is a 1, a tone change is a 0.
            let before = frames.len();
            hdlc.push(tone == *previous, frames);
            *previous = tone;
            if frames.len() > before {
                closed.push(*symbols);
            }
        });
        for (bytes, at) in self.frames.drain(..).zip(closed) {
            match Frame::parse(&bytes) {
                Some(frame) => {
                    let content = frame
                        .is_aprs()
                        .then(|| parse_aprs(&frame.dest.call, &frame.info));
                    self.packets += 1;
                    out.push(Packet {
                        at_s: at as f64 / AFSK_BAUD,
                        frame,
                        content,
                    });
                }
                None => self.bad_addresses += 1,
            }
        }
    }

    pub fn stats(&self) -> Stats {
        Stats {
            hdlc: self.hdlc.stats(),
            bad_addresses: self.bad_addresses,
            packets: self.packets,
        }
    }

    /// Mean jitter of the clock transitions (see `ClockRecovery::jitter`).
    pub fn jitter(&self) -> f32 {
        self.channel.jitter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    /// The `aprs` preset gives the same packets whatever the block size, with the content
    /// read; a channel without a signal gives none.
    #[test]
    fn decodes_the_preset_regardless_of_block_size() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("aprs").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let run = |offset: f64, size: usize| {
            let mut reader = Reader::open(&out.meta).unwrap();
            let mut rx = AprsReceiver::standard(fs, offset).unwrap();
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
        };
        let (a, stats) = run(-50_000.0, 65_536);
        let (b, _) = run(-50_000.0, 7_777);
        assert_eq!(a, b);
        assert_eq!(a.len(), 6, "{a:?}");
        assert_eq!(stats.packets, 6);
        assert_eq!(a[0].frame.header(), "IW1ABC-9>APRS,WIDE1-1*,WIDE2-1");
        assert!(matches!(a[0].content, Some(Content::Position { .. })));
        assert!(matches!(a[3].content, Some(Content::Message { .. })));
        assert!(matches!(a[5].content, Some(Content::Weather { .. })));
        // The times increase and fall inside the transmission (0.3-3.4 s).
        assert!(a.windows(2).all(|w| w[0].at_s < w[1].at_s));
        assert!(a[0].at_s > 0.3 && a[5].at_s < 3.5);

        // The channel of the weak station, once its band is removed, does not see the strong one.
        let (weak, _) = run(30_000.0, 65_536);
        assert_eq!(weak.len(), 2);
        let (none, _) = run(-100_000.0, 65_536);
        assert!(none.is_empty());
    }

    /// The `aprs-objects` preset gives eight packets: four objects, two items, two
    /// telemetry reports, all read.
    #[test]
    fn reads_objects_items_and_telemetry_of_the_preset() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("aprs-objects").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut rx = AprsReceiver::standard(reader.sample_rate(), -50_000.0).unwrap();
        let mut got = Vec::new();
        let mut block = vec![Cf32::default(); 65_536];
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            rx.process(&block[..n], &mut got);
        }
        let kinds: Vec<&str> = got
            .iter()
            .map(|p| match &p.content {
                Some(Content::Object { .. }) => "object",
                Some(Content::Item { .. }) => "item",
                Some(Content::Telemetry(_)) => "telemetry",
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(
            kinds,
            [
                "object",
                "object",
                "object",
                "object",
                "item",
                "item",
                "telemetry",
                "telemetry"
            ]
        );
        let Some(Content::Object { name, live, .. }) = &got[1].content else {
            unreachable!()
        };
        assert_eq!((name.as_str(), *live), ("PROVA-1", false));
        let Some(Content::Telemetry(t)) = &got[7].content else {
            unreachable!()
        };
        assert_eq!((t.sequence, t.comment.as_str()), (Some(491), "Cabina"));
    }

    #[test]
    fn refuses_a_channel_outside_the_band() {
        assert!(AprsReceiver::standard(250_000.0, 200_000.0).is_err());
        assert!(AprsReceiver::new(250_000.0, 0.0, 5_000.0).is_err());
    }
}
