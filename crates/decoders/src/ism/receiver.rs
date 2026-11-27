//! ISM sensor receiver: OOK channel, then every transmission read by all the devices.

use heterodyne_core::Cf32;
use heterodyne_dsp::modem::{ChannelError, OokChannel, PulseTrain};

use super::bits::slice;
use super::devices::{DEVICES, Reading};

/// A reading output by a transmission.
#[derive(Debug, Clone, PartialEq)]
pub struct Received {
    /// Start of the transmission, in seconds from the start of the stream.
    pub at_s: f64,
    pub reading: Reading,
    /// How many times the same reading came out of the transmission (remotes repeat
    /// the code and each repetition is a message of its own).
    pub repeats: usize,
    pub level_dbfs: f32,
    pub snr_db: f32,
    /// Carrier frequency relative to the channel center, in Hz.
    pub offset_hz: f32,
}

/// Receiver counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// OOK transmissions seen and how many were read by at least one device.
    pub trains: u64,
    pub decoded: u64,
    pub readings: u64,
}

/// Readings of a transmission, all the distinct ones with how many times they came out.
/// Devices with lower priority are tried first; if one reads, the later ones do not.
pub fn decode_train(train: &PulseTrain) -> Vec<(Reading, usize)> {
    let mut priorities: Vec<u8> = DEVICES.iter().map(|d| d.priority).collect();
    priorities.sort_unstable();
    priorities.dedup();
    for priority in priorities {
        let mut out: Vec<(Reading, usize)> = Vec::new();
        for dev in DEVICES.iter().filter(|d| d.priority == priority) {
            for bits in slice(&train.pulses, &dev.coding) {
                if let Some(r) = (dev.decode)(&bits) {
                    match out.iter_mut().find(|(seen, _)| *seen == r) {
                        Some((_, n)) => *n += 1,
                        None => out.push((r, 1)),
                    }
                }
            }
        }
        if !out.is_empty() {
            return out;
        }
    }
    Vec::new()
}

/// OOK channel and sensor decoding.
pub struct IsmReceiver {
    channel: OokChannel,
    trains: Vec<PulseTrain>,
    stats: Stats,
}

impl IsmReceiver {
    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
    ) -> Result<IsmReceiver, ChannelError> {
        Ok(IsmReceiver {
            channel: OokChannel::new(sample_rate, offset_hz, bandwidth_hz)?,
            trains: Vec::new(),
            stats: Stats::default(),
        })
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Processes a wideband block: queues the readings to `out` and the transmissions that
    /// no device read to `unknown`.
    pub fn process(
        &mut self,
        input: &[Cf32],
        out: &mut Vec<Received>,
        unknown: &mut Vec<PulseTrain>,
    ) {
        self.channel.process(input, &mut self.trains);
        self.drain(out, unknown);
    }

    /// Closes the current transmission (end of the stream).
    pub fn finish(&mut self, out: &mut Vec<Received>, unknown: &mut Vec<PulseTrain>) {
        self.channel.flush(&mut self.trains);
        self.drain(out, unknown);
    }

    fn drain(&mut self, out: &mut Vec<Received>, unknown: &mut Vec<PulseTrain>) {
        for train in self.trains.drain(..) {
            self.stats.trains += 1;
            let readings = decode_train(&train);
            if readings.is_empty() {
                unknown.push(train);
                continue;
            }
            self.stats.decoded += 1;
            for (reading, repeats) in readings {
                self.stats.readings += 1;
                out.push(Received {
                    at_s: train.start_s,
                    reading,
                    repeats,
                    level_dbfs: train.level_dbfs,
                    snr_db: train.snr_db(),
                    offset_hz: train.offset_hz,
                });
            }
        }
    }
}

/// Typical durations of a series (pulses or gaps), grouped within 20%: mean value and
/// count, starting from the most frequent. To describe the transmissions not read.
pub fn width_groups(widths: impl IntoIterator<Item = f32>) -> Vec<(f32, usize)> {
    let mut sorted: Vec<f32> = widths.into_iter().collect();
    sorted.sort_by(f32::total_cmp);
    let mut groups: Vec<(f32, usize)> = Vec::new();
    let mut start = 0;
    for i in 1..=sorted.len() {
        if i == sorted.len() || sorted[i] > sorted[start] * 1.2 {
            let n = i - start;
            if n > 0 {
                let mean = sorted[start..i].iter().sum::<f32>() / n as f32;
                groups.push((mean, n));
            }
            start = i;
        }
    }
    groups.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.total_cmp(&b.0)));
    groups
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_dsp::modem::OokPulse;

    fn ppm(bits: &str, short: f32, long: f32) -> Vec<OokPulse> {
        bits.chars()
            .map(|c| OokPulse {
                pulse_us: 500.0,
                gap_us: if c == '1' { long } else { short },
            })
            .collect()
    }

    fn train(pulses: Vec<OokPulse>) -> PulseTrain {
        PulseTrain {
            start_s: 1.0,
            pulses,
            level_dbfs: -20.0,
            noise_dbfs: -50.0,
            offset_hz: 0.0,
        }
    }

    fn hex_bits(hex: &str, len: usize) -> String {
        hex.chars()
            .flat_map(|c| {
                let v = c.to_digit(16).unwrap();
                (0..4)
                    .rev()
                    .map(move |i| if v >> i & 1 == 1 { '1' } else { '0' })
            })
            .take(len)
            .collect()
    }

    #[test]
    fn a_nexus_transmission_gives_one_reading() {
        // Pulse and sync at the head, 12 packets of 36 bits, each closed by a
        // pulse and a sync gap, as in the real recording.
        let mut pulses = vec![OokPulse {
            pulse_us: 500.0,
            gap_us: 3900.0,
        }];
        for k in 0..12 {
            pulses.extend(ppm(&hex_bits("5e811ef19", 36), 950.0, 1930.0));
            pulses.push(OokPulse {
                pulse_us: 500.0,
                gap_us: if k == 11 { 20_000.0 } else { 3900.0 },
            });
        }
        let out = decode_train(&train(pulses));
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].0.model, "Nexus-TH");
        assert_eq!(out[0].1, 1);
    }

    #[test]
    fn remote_repeats_are_counted_once() {
        let mut pulses = Vec::new();
        for _ in 0..5 {
            for c in hex_bits("ec323f8", 25).chars() {
                let long = c == '0';
                pulses.push(OokPulse {
                    pulse_us: if long { 1404.0 } else { 464.0 },
                    gap_us: if long { 464.0 } else { 1404.0 },
                });
            }
            pulses.last_mut().unwrap().gap_us = 14_000.0;
        }
        let out = decode_train(&train(pulses));
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].0.model, "Generic-Remote");
        assert_eq!(out[0].1, 5);
    }

    #[test]
    fn widths_are_grouped() {
        let g = width_groups([500.0, 510.0, 1000.0, 990.0, 1010.0, 4000.0]);
        assert_eq!(g.len(), 3);
        assert_eq!(g[0].1, 3);
        assert!((g[0].0 - 1000.0).abs() < 1.0);
        assert!((g[1].0 - 505.0).abs() < 1.0);
    }
}
