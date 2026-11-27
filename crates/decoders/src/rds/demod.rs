//! From the FM multiplex to the RDS bits.
//!
//! The 57 kHz subcarrier is suppressed and amplitude-modulated by biphase symbols (each bit
//! is a positive half period followed by a negative one, or vice versa). Here it is brought
//! to zero frequency, its phase is reconstructed with a Costas loop and one value per bit is
//! read. The bit clock does not have to be searched separately: by construction it is the
//! subcarrier divided by 48, so it follows the phase just reconstructed; only the fixed
//! phase shift between the two remains to be found.

use std::f64::consts::TAU;

use heterodyne_core::Cf32;
use heterodyne_dsp::ddc::Ddc;
use heterodyne_dsp::fir::Fir;

use super::{BIT_RATE, SUBCARRIER_HZ};

/// Channel width around the subcarrier: the signal occupies ±2.4 kHz of it.
const CHANNEL_HZ: f64 = 5_000.0;
/// Minimum sampling frequency after the conversion: 16 samples per bit.
const MIN_BASEBAND_RATE: f64 = 16.0 * BIT_RATE;
/// Proportional gain of the Costas loop, in radians per unit of error.
const LOOP_GAIN: f32 = 0.02;
/// Bit clock phase shifts that are compared.
const PHASES: usize = 16;
/// Weight of each new value in the average of each phase shift (about 100 bits of memory).
const PHASE_AVERAGING: f32 = 0.01;
/// A phase shift replaces another only if it is better by this factor.
const PHASE_HYSTERESIS: f32 = 1.15;
/// Weight of each sample in the level estimate (about 50 ms).
const LEVEL_AVERAGING: f32 = 1e-3;

pub struct RdsDemod {
    ddc: Ddc,
    /// Nominal subcarrier radians per baseband sample.
    carrier_step: f64,
    input: Vec<Cf32>,
    baseband: Vec<Cf32>,
    /// Mean baseband power, to make the loop independent of the level.
    level: f32,
    phase: f32,
    freq: f32,
    matched: Fir<f32>,
    /// Position in the bit clock, in bits; only the fractional part counts.
    bit_phase: f64,
    /// Mean matched filter amplitude for each phase shift.
    eye: [f32; PHASES],
    best: usize,
    previous: (f64, f32),
    last_bit: bool,
}

impl RdsDemod {
    /// `mpx_rate`: sampling frequency of the incoming multiplex.
    pub fn new(mpx_rate: f64) -> Self {
        assert!(
            mpx_rate > 2.0 * (SUBCARRIER_HZ + CHANNEL_HZ),
            "multiplex sampled too slowly for RDS"
        );
        let ddc = Ddc::new(mpx_rate, SUBCARRIER_HZ, CHANNEL_HZ, MIN_BASEBAND_RATE);
        let rate = ddc.out_rate();
        // Filter matched to the biphase symbol: half a bit with one sign, half with the other.
        let len = ((rate / BIT_RATE).round() as usize).max(2);
        let taps: Vec<f32> = (0..len)
            .map(|i| {
                let sign = if 2 * i + 1 < len {
                    -1.0
                } else if 2 * i + 1 > len {
                    1.0
                } else {
                    0.0
                };
                sign / len as f32
            })
            .collect();
        RdsDemod {
            ddc,
            carrier_step: TAU * SUBCARRIER_HZ / rate,
            input: Vec::new(),
            baseband: Vec::new(),
            level: 0.0,
            phase: 0.0,
            freq: 0.0,
            matched: Fir::new(&taps),
            bit_phase: 0.0,
            eye: [0.0; PHASES],
            best: 0,
            previous: (0.0, 0.0),
            last_bit: false,
        }
    }

    /// Offset of the reconstructed subcarrier from the nominal 57 kHz, in Hz. It reflects
    /// the sampling clock error.
    pub fn carrier_offset_hz(&self) -> f64 {
        f64::from(self.freq) / self.carrier_step * SUBCARRIER_HZ
    }

    /// Processes a stretch of multiplex and queues in `bits` the data bits received (already
    /// stripped of the differential coding).
    pub fn process(&mut self, mpx: &[f32], bits: &mut Vec<bool>) {
        self.input.clear();
        self.input.extend(mpx.iter().map(|x| Cf32::new(*x, 0.0)));
        self.baseband.clear();
        self.ddc.process(&self.input, &mut self.baseband);
        for i in 0..self.baseband.len() {
            let sample = self.baseband[i];
            if let Some(bit) = self.push(sample) {
                bits.push(bit);
            }
        }
    }

    fn push(&mut self, sample: Cf32) -> Option<bool> {
        let power = sample.norm_sqr();
        if self.level == 0.0 {
            self.level = power;
        }
        self.level += (power - self.level) * LEVEL_AVERAGING;
        let x = sample / self.level.max(1e-20).sqrt();

        // Costas loop: for two-phase modulation the product of the two components
        // vanishes when the phase is right, whatever the sign of the symbol.
        let v = x * Cf32::from_polar(1.0, -self.phase);
        let error = (v.re * v.im).clamp(-1.0, 1.0);
        self.freq += LOOP_GAIN * LOOP_GAIN / 4.0 * error;
        let advance = self.freq + LOOP_GAIN * error;
        self.phase = (self.phase + advance).rem_euclid(std::f32::consts::TAU);

        let y = self.matched.push(v.re);
        // The bit clock advances by a forty-eighth of the reconstructed subcarrier.
        let bit_phase = self.bit_phase + (self.carrier_step + f64::from(advance)) / (48.0 * TAU);
        self.bit_phase = bit_phase.fract();
        let (before, y_before) = self.previous;
        self.previous = (self.bit_phase, y);

        let slot = ((self.bit_phase * PHASES as f64) as usize).min(PHASES - 1);
        self.eye[slot] += (y.abs() - self.eye[slot]) * PHASE_AVERAGING;
        if self.eye[slot] > PHASE_HYSTERESIS * self.eye[self.best] {
            self.best = slot;
        }

        // The bit is read at the instant the clock crosses the chosen phase shift,
        // interpolating between the two samples on either side.
        let target = (self.best as f64 + 0.5) / PHASES as f64;
        let distance = |phase: f64| (phase - target + 0.5).rem_euclid(1.0) - 0.5;
        let (d0, d1) = (distance(before), distance(self.bit_phase));
        if !(d0 < 0.0 && d1 >= 0.0) {
            return None;
        }
        let t = (-d0 / (d1 - d0)) as f32;
        let bit = y_before + (y - y_before) * t > 0.0;
        let data = bit != self.last_bit;
        self.last_bit = bit;
        Some(data)
    }
}

#[cfg(test)]
mod tests {
    use super::super::block::encode_block;
    use super::super::{BlockSync, RdsDecoder, Station};
    use super::*;

    /// 0A groups that transmit the name `name` (8 characters), one per pair of characters.
    fn name_groups(pi: u16, name: &str) -> Vec<[u16; 4]> {
        name.as_bytes()
            .chunks(2)
            .enumerate()
            .map(|(segment, pair)| {
                let b = (5 << 5) | segment as u16;
                [pi, b, 0xE0E0, u16::from_be_bytes([pair[0], pair[1]])]
            })
            .collect()
    }

    /// Synthetic multiplex: 19 kHz pilot, 57 kHz RDS subcarrier and noise.
    /// `clock_error` shifts all the frequencies as a receiver with an out-of-tune
    /// crystal would.
    fn multiplex(
        groups: &[[u16; 4]],
        repeats: usize,
        rate: f64,
        clock_error: f64,
        noise: f32,
    ) -> Vec<f32> {
        let mut bits = Vec::new();
        for _ in 0..repeats {
            for group in groups {
                for (index, data) in group.iter().enumerate() {
                    let word = encode_block(*data, index);
                    bits.extend((0..26).rev().map(|i| (word >> i) & 1 == 1));
                }
            }
        }
        // Differential coding: a 1 inverts the level.
        let mut level = false;
        let levels: Vec<bool> = bits
            .iter()
            .map(|bit| {
                level ^= bit;
                level
            })
            .collect();
        let scale = 1.0 + clock_error;
        let total = (levels.len() as f64 / (BIT_RATE * scale) * rate) as usize;
        let mut seed = 0x9E37_79B9u32;
        let mut random = || {
            // Sum of four uniform values: close enough to a Gaussian for a test.
            (0..4)
                .map(|_| {
                    seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
                })
                .sum::<f32>()
                * 1.73
        };
        (0..total)
            .map(|n| {
                let t = n as f64 / rate * scale;
                let position = t * BIT_RATE;
                let index = (position as usize).min(levels.len() - 1);
                let first_half = position.fract() < 0.5;
                let symbol = if levels[index] == first_half {
                    1.0
                } else {
                    -1.0
                };
                // Subcarrier phase deliberately shifted with respect to the bit clock.
                let carrier = (TAU * SUBCARRIER_HZ * t + 1.0).sin();
                let pilot = 0.1 * (TAU * 19_000.0 * t).sin();
                (0.04 * symbol * carrier + pilot) as f32 + noise * random()
            })
            .collect()
    }

    fn decode(mpx: &[f32], rate: f64, chunk: usize) -> (Station, BlockSync, f64) {
        let mut decoder = RdsDecoder::new(rate);
        for part in mpx.chunks(chunk) {
            decoder.process(part);
        }
        let offset = decoder.demod.carrier_offset_hz();
        (decoder.station, decoder.sync, offset)
    }

    #[test]
    fn decodes_a_clean_station() {
        let rate = 240_000.0;
        let groups = name_groups(0x5123, "TEST  FM");
        let mpx = multiplex(&groups, 10, rate, 0.0, 0.0);
        let (station, sync, offset) = decode(&mpx, rate, 4096);
        assert_eq!(station.ps().as_deref(), Some("TEST  FM"));
        assert_eq!(station.pi(), Some(0x5123));
        assert_eq!(station.pty(), Some(5));
        let (checked, valid) = sync.block_counts();
        assert!(checked >= 120, "blocks checked: {checked}");
        assert_eq!(valid, checked);
        assert!(offset.abs() < 0.2, "offset {offset} Hz");
    }

    #[test]
    fn follows_a_receiver_clock_error_through_noise() {
        // 80 ppm are 4.6 Hz on the subcarrier; noise equal to the RDS signal (0.04 of
        // peak) over the whole multiplex band.
        let rate = 300_000.0;
        let groups = name_groups(0x5219, "CAPITAL ");
        let mpx = multiplex(&groups, 25, rate, 80e-6, 0.03);
        let (station, sync, offset) = decode(&mpx, rate, 10_000);
        assert_eq!(station.ps().as_deref(), Some("CAPITAL "));
        assert_eq!(station.pi(), Some(0x5219));
        let (checked, valid) = sync.block_counts();
        assert!(
            valid as f64 >= 0.98 * checked as f64 && checked >= 300,
            "{valid} valid blocks out of {checked}"
        );
        assert!((offset - 4.56).abs() < 0.5, "offset {offset} Hz");
    }

    #[test]
    fn result_does_not_depend_on_how_the_input_is_split() {
        let rate = 240_000.0;
        let mpx = multiplex(&name_groups(0x1234, "ABCDEFGH"), 6, rate, 0.0, 0.01);
        let bits = |chunk: usize| {
            let mut demod = RdsDemod::new(rate);
            let mut out = Vec::new();
            for part in mpx.chunks(chunk) {
                demod.process(part, &mut out);
            }
            out
        };
        assert_eq!(bits(1000), bits(77_777));
    }
}
