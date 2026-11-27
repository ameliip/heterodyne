//! Complete ADS-B receiver: from the wideband signal to messages with the aircraft updated.

use heterodyne_core::Cf32;
use heterodyne_dsp::modem::{ModeSDemod, ModeSStats};

use super::message::{Content, Frame, frame_bits};
use super::tracker::Tracker;

/// A received message.
#[derive(Debug, Clone, PartialEq)]
pub struct Received {
    /// Start of the preamble in seconds from the beginning of the stream.
    pub at_s: f64,
    pub frame: Frame,
    pub content: Content,
    /// Position produced by this message, if any.
    pub position: Option<(f64, f64)>,
    /// Pulse level in dBFS.
    pub level_dbfs: f32,
    /// Ratio between pulses and the mean noise magnitude, in dB.
    pub snr_db: f32,
    /// Weak bit flipped by the receiver to make the parity check out.
    pub flipped: Option<usize>,
}

/// Weakest bits tried one at a time when the parity does not check out.
const WEAK_BITS: usize = 5;

/// Demodulator, parity verification and tracker together.
#[derive(Debug)]
pub struct AdsbReceiver {
    demod: ModeSDemod,
    tracker: Tracker,
    sample_rate: f64,
    /// Messages accepted per format (DF 0-31).
    pub by_df: [u64; 32],
    /// Messages corrected by one bit with the syndrome.
    pub corrected: u64,
    /// Messages recovered by flipping a weak bit.
    pub flipped: u64,
}

impl AdsbReceiver {
    /// The signal must be in band: the demodulator only looks at the magnitude.
    pub fn new(sample_rate: f64) -> Result<Self, String> {
        Ok(AdsbReceiver {
            demod: ModeSDemod::new(sample_rate)?,
            tracker: Tracker::new(),
            sample_rate,
            by_df: [0; 32],
            corrected: 0,
            flipped: 0,
        })
    }

    pub fn tracker(&self) -> &Tracker {
        &self.tracker
    }

    pub fn tracker_mut(&mut self) -> &mut Tracker {
        &mut self.tracker
    }

    /// Sets (or clears) the station position: anchors the local CPR decoding.
    pub fn set_reference_position(&mut self, pos: Option<(f64, f64)>) {
        self.tracker.set_reference_position(pos);
    }

    /// Station position in use: the configured one or the one estimated from global fixes.
    pub fn effective_reference(&self) -> Option<(f64, f64)> {
        self.tracker.effective_reference()
    }

    pub fn demod_stats(&self) -> ModeSStats {
        self.demod.stats()
    }

    pub fn messages(&self) -> u64 {
        self.by_df.iter().sum()
    }

    /// Processes a block; the received messages are appended to `out`.
    pub fn process(&mut self, samples: &[Cf32], out: &mut Vec<Received>) {
        let fs = self.sample_rate;
        let AdsbReceiver {
            demod,
            tracker,
            by_df,
            corrected,
            flipped,
            ..
        } = self;
        demod.process(samples, |cand| {
            let at_s = cand.start / fs;
            let known = |icao| tracker.is_known(icao, at_s);
            let mut flip = None;
            let frame = match Frame::check(&cand.bytes, known) {
                Some(f) => f,
                None => {
                    // One weak bit at a time, outside the 5 of the format; not for
                    // DF11, whose parity accepts 128 values and would give too many false ones.
                    let df = cand.bytes[0] >> 3;
                    let len = frame_bits(df).filter(|_| df != 11)?;
                    cand.weakest(len, WEAK_BITS + 5)
                        .into_iter()
                        .filter(|i| *i >= 5)
                        .take(WEAK_BITS)
                        .find_map(|i| {
                            let mut b = cand.bytes;
                            b[i / 8] ^= 0x80 >> (i % 8);
                            let f = Frame::check(&b, known)?;
                            flip = Some(i);
                            Some(f)
                        })?
                }
            };
            let content = frame.content();
            let position = tracker.update(&frame, &content, at_s);
            by_df[usize::from(frame.df)] += 1;
            if matches!(frame.parity, super::Parity::Corrected(_)) {
                *corrected += 1;
            }
            if flip.is_some() {
                *flipped += 1;
            }
            let level = cand.level.max(1e-9);
            out.push(Received {
                at_s,
                level_dbfs: 20.0 * level.log10(),
                snr_db: 20.0 * (level / cand.noise.max(1e-9)).log10(),
                frame: frame.clone(),
                content,
                position,
                flipped: flip,
            });
            Some(frame.bits)
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    /// The `adsb` preset gives the same messages whatever the block size, and the
    /// two aircraft end up in the tracker with callsign, altitude, speed and position.
    #[test]
    fn decodes_the_preset_regardless_of_block_size() {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("adsb").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let run = |size: usize| {
            let mut reader = Reader::open(&out.meta).unwrap();
            let mut rx = AdsbReceiver::new(reader.sample_rate()).unwrap();
            let mut got = Vec::new();
            let mut block = vec![Cf32::default(); size];
            loop {
                let n = reader.read(&mut block).unwrap();
                if n == 0 {
                    break;
                }
                rx.process(&block[..n], &mut got);
            }
            (got, rx)
        };
        let (a, rx) = run(65_536);
        let (b, _) = run(10_000);
        assert_eq!(a, b);
        assert_eq!(a.len(), 13, "{a:#?}");

        let strong = rx.tracker().get(0x300ABC).unwrap();
        assert_eq!(strong.callsign.as_deref(), Some("AZA1234"));
        assert_eq!(strong.squawk, Some(0o1234));
        assert_eq!(strong.altitude_ft, Some(34950));
        let (lat, lon) = strong.position.unwrap();
        assert!((lat - 12.1026).abs() < 1e-4 && (lon - 12.2043).abs() < 1e-4);
        assert_eq!(strong.ground_speed_kt.map(f64::round), Some(450.0));

        let weak = rx.tracker().get(0x4CA2D1).unwrap();
        assert_eq!(weak.callsign.as_deref(), Some("RYR56XK"));
        assert_eq!(weak.squawk, Some(0o7000));
        let (lat, lon) = weak.position.unwrap();
        assert!((lat - 12.5019).abs() < 1e-4 && (lon - 12.6024).abs() < 1e-4);
        assert_eq!(weak.vertical_rate_fpm, Some(1536));
    }

    #[test]
    fn refuses_a_rate_below_two_megasamples() {
        assert!(AdsbReceiver::new(1_024_000.0).is_err());
    }
}
