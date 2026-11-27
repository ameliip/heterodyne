//! From pulse durations to bits: the PPM and PWM codings of ISM sensors, with the same
//! rules as the rtl_433 "pulse slicers".

use heterodyne_dsp::modem::OokPulse;

/// Maximum rows of a message, as in rtl_433: beyond it, the last row is emptied and
/// reused.
const MAX_ROWS: usize = 50;

/// Bits of a message split into rows: each repetition of a packet is a row.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BitRows {
    rows: Vec<Vec<bool>>,
}

impl BitRows {
    pub fn from_rows(rows: Vec<Vec<bool>>) -> BitRows {
        BitRows { rows }
    }

    pub fn rows(&self) -> &[Vec<bool>] {
        &self.rows
    }

    pub fn add_bit(&mut self, bit: bool) {
        if self.rows.is_empty() {
            self.rows.push(Vec::new());
        }
        if let Some(row) = self.rows.last_mut() {
            row.push(bit);
        }
    }

    /// Closes the current row and opens a new one (even if the current one is empty).
    pub fn add_row(&mut self) {
        if self.rows.is_empty() {
            self.rows.push(Vec::new());
        }
        if self.rows.len() < MAX_ROWS {
            self.rows.push(Vec::new());
        } else if let Some(row) = self.rows.last_mut() {
            row.clear();
        }
    }

    /// Bits of a row as bytes, the first bit in the highest bit, with trailing zeros.
    pub fn bytes(&self, row: usize) -> Vec<u8> {
        let mut out = vec![0u8; self.rows[row].len().div_ceil(8)];
        for (i, b) in self.rows[row].iter().enumerate() {
            if *b {
                out[i / 8] |= 0x80 >> (i % 8);
            }
        }
        out
    }

    /// How many rows equal row `row` (including itself).
    pub fn count_repeats(&self, row: usize) -> usize {
        self.rows.iter().filter(|r| **r == self.rows[row]).count()
    }

    /// First row at least `min_bits` long that appears at least `min_repeats` times.
    pub fn find_repeated_row(&self, min_repeats: usize, min_bits: usize) -> Option<usize> {
        (0..self.rows.len())
            .find(|&i| self.rows[i].len() >= min_bits && self.count_repeats(i) >= min_repeats)
    }
}

/// Pulse coding of a device, with durations in microseconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Coding {
    /// Identical pulses, the bit is in the gap: short = 0, long = 1. A gap longer than
    /// `gap` (but below `reset`) opens a new row; from `reset` upwards the message ends.
    Ppm {
        short: f32,
        long: f32,
        gap: f32,
        reset: f32,
    },
    /// The bit is in the pulse duration: short = 1, long = 0 (rtl_433 convention).
    /// With `tolerance` the durations are valid only within ±`tolerance`, and an out-of-range
    /// pulse opens a new row; without it, only the midpoint counts. A gap beyond `gap` (if
    /// any) opens a new row, beyond `reset` the message ends.
    Pwm {
        short: f32,
        long: f32,
        gap: Option<f32>,
        reset: f32,
        tolerance: Option<f32>,
    },
}

/// Reads a transmission with a coding; returns one message for each stretch
/// closed by a `reset` gap (or by the end of the transmission).
pub fn slice(pulses: &[OokPulse], coding: &Coding) -> Vec<BitRows> {
    match *coding {
        Coding::Ppm {
            short,
            long,
            gap,
            reset,
        } => slice_ppm(pulses, short, long, gap, reset),
        Coding::Pwm {
            short,
            long,
            gap,
            reset,
            tolerance,
        } => slice_pwm(pulses, short, long, gap, reset, tolerance),
    }
}

fn slice_ppm(pulses: &[OokPulse], short: f32, long: f32, gap: f32, reset: f32) -> Vec<BitRows> {
    let mid = (short + long) / 2.0;
    let mut out = Vec::new();
    let mut bits = BitRows::default();
    for (n, p) in pulses.iter().enumerate() {
        let g = p.gap_us;
        if g < mid {
            bits.add_bit(false);
        } else if g < gap {
            bits.add_bit(true);
        } else if g < reset {
            bits.add_row();
        }
        let end = n + 1 == pulses.len() || g >= reset;
        let data = bits.rows.first().is_some_and(|r| !r.is_empty()) || bits.rows.len() > 1;
        if end && data {
            out.push(std::mem::take(&mut bits));
        }
    }
    out
}

fn slice_pwm(
    pulses: &[OokPulse],
    short: f32,
    long: f32,
    gap: Option<f32>,
    reset: f32,
    tolerance: Option<f32>,
) -> Vec<BitRows> {
    let (one, zero) = match tolerance {
        Some(t) => ((short - t, short + t), (long - t, long + t)),
        None => {
            let mid = (short + long) / 2.0;
            ((0.0, mid), (mid, f32::INFINITY))
        }
    };
    let mut out = Vec::new();
    let mut bits = BitRows::default();
    for (n, p) in pulses.iter().enumerate() {
        let w = p.pulse_us;
        if w > one.0 && w < one.1 {
            bits.add_bit(true);
        } else if w > zero.0 && w < zero.1 {
            bits.add_bit(false);
        } else if w <= one.0 {
            // Spurious pulse, too short: ignored.
        } else {
            bits.add_row();
        }
        let end = n + 1 == pulses.len() || p.gap_us > reset;
        if end && !bits.rows.is_empty() {
            out.push(std::mem::take(&mut bits));
        } else if gap.is_some_and(|g| p.gap_us > g)
            && bits.rows.last().is_some_and(|r| !r.is_empty())
        {
            bits.add_row();
        }
    }
    out
}

/// CRC-8 without reflection and without final xor, as rtl_433 `crc8()`.
pub fn crc8(data: &[u8], poly: u8, init: u8) -> u8 {
    let mut r = init;
    for &b in data {
        r ^= b;
        for _ in 0..8 {
            r = if r & 0x80 != 0 {
                (r << 1) ^ poly
            } else {
                r << 1
            };
        }
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(pulse_us: f32, gap_us: f32) -> OokPulse {
        OokPulse { pulse_us, gap_us }
    }

    fn row(text: &str) -> Vec<bool> {
        text.chars().map(|c| c == '1').collect()
    }

    #[test]
    fn ppm_reads_gaps_rows_and_messages() {
        let coding = Coding::Ppm {
            short: 1000.0,
            long: 2000.0,
            gap: 3000.0,
            reset: 5000.0,
        };
        let pulses = [
            p(500.0, 4000.0), // empty row at the head, as in rtl_433
            p(500.0, 990.0),
            p(500.0, 1950.0),
            p(500.0, 1000.0),
            p(500.0, 3900.0),
            p(500.0, 2010.0),
            p(500.0, 9000.0), // end of the first message
            p(500.0, 1000.0),
        ];
        let out = slice(&pulses, &coding);
        assert_eq!(out.len(), 2);
        assert_eq!(out[0].rows(), &[row(""), row("010"), row("1")]);
        assert_eq!(out[1].rows(), &[row("0")]);
    }

    #[test]
    fn pwm_with_tolerance_ignores_glitches_and_splits_on_bad_widths() {
        let coding = Coding::Pwm {
            short: 464.0,
            long: 1404.0,
            gap: None,
            reset: 1800.0,
            tolerance: Some(200.0),
        };
        let pulses = [
            p(400.0, 1000.0),
            p(1300.0, 400.0),
            p(100.0, 400.0),  // too short: ignored
            p(900.0, 500.0),  // out of range: new row
            p(500.0, 9000.0), // end
            p(1400.0, 400.0),
        ];
        let out = slice(&pulses, &coding);
        assert_eq!(out.len(), 2);
        assert_eq!(out[0].rows(), &[row("10"), row("1")]);
        assert_eq!(out[1].rows(), &[row("0")]);
        assert_eq!(out[0].bytes(0), vec![0x80]);
    }

    #[test]
    fn repeated_rows_and_crc() {
        let b = BitRows::from_rows(vec![row(""), row("1011"), row("1011"), row("101")]);
        assert_eq!(b.count_repeats(1), 2);
        assert_eq!(b.find_repeated_row(2, 4), Some(1));
        assert_eq!(b.find_repeated_row(3, 4), None);
        // A message followed by its CRC gives a zero remainder.
        let msg = [0x4b, 0x80, 0x10, 0xf0];
        let c = crc8(&msg, 0x31, 0x6c);
        assert_eq!(crc8(&[msg[0], msg[1], msg[2], msg[3], c], 0x31, 0x6c), 0);
    }
}
