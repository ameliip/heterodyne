//! HDLC: from the bits (NRZI already removed) to the frames, with FCS checking.

use super::crc::fcs;

/// Minimum length of an AX.25 frame with FCS: two addresses, control and FCS.
const MIN_FRAME_BYTES: usize = 7 + 7 + 1 + 2;
/// Beyond this length (two addresses, 8 digipeaters, PID, 256 information bytes, FCS)
/// the frame is discarded: it was noise, or a transmission without flags.
const MAX_FRAME_BYTES: usize = 7 * 10 + 2 + 256 + 2 + 32;

/// Decoder counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HdlcStats {
    /// Frames with a correct FCS.
    pub frames: u32,
    /// Complete frames (between two flags, plausible length) with a wrong FCS.
    pub bad_fcs: u32,
    /// Aborts (seven 1s in a row) during a frame.
    pub aborts: u32,
}

/// Streaming HDLC decoder: one bit at a time, in arrival order.
///
/// It recognises the flag `01111110`, removes the zero inserted after five 1s and, between two
/// flags, if the length is plausible and the FCS checks out, delivers the frame bytes without
/// the FCS.
pub struct HdlcDecoder {
    bits: Vec<bool>,
    ones: u32,
    /// After a flag: the bits that follow belong to a frame.
    in_frame: bool,
    stats: HdlcStats,
}

impl Default for HdlcDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl HdlcDecoder {
    pub fn new() -> Self {
        HdlcDecoder {
            bits: Vec::with_capacity(8 * 64),
            ones: 0,
            in_frame: false,
            stats: HdlcStats::default(),
        }
    }

    pub fn stats(&self) -> HdlcStats {
        self.stats
    }

    /// Accepts a bit; if it closes a valid frame, appends it to `out` (without FCS).
    pub fn push(&mut self, bit: bool, out: &mut Vec<Vec<u8>>) {
        if bit {
            self.ones += 1;
            if self.ones >= 7 {
                // Seven 1s: abort. Wait for the next flag.
                if self.in_frame {
                    self.stats.aborts += 1;
                }
                self.in_frame = false;
                self.bits.clear();
            } else if self.in_frame {
                self.bits.push(true);
            }
            return;
        }
        let ones = std::mem::take(&mut self.ones);
        match ones {
            6 => {
                // Flag. Among the accumulated bits there are the initial 0 and the six 1s: they
                // are not data.
                if self.in_frame {
                    let keep = self.bits.len().saturating_sub(6);
                    self.bits.truncate(keep);
                    self.close(out);
                }
                self.in_frame = true;
                self.bits.clear();
            }
            // Zero inserted after five 1s: it is not data.
            5 => {}
            _ => {
                if self.in_frame {
                    self.bits.push(false);
                    if self.bits.len() > 8 * MAX_FRAME_BYTES {
                        self.in_frame = false;
                        self.bits.clear();
                    }
                }
            }
        }
    }

    /// Closes the accumulated frame (without the final flag).
    fn close(&mut self, out: &mut Vec<Vec<u8>>) {
        // The 0 that precedes the six 1s of the flag is the last of the remaining bits.
        self.bits.pop();
        if !self.bits.len().is_multiple_of(8) || self.bits.len() < 8 * MIN_FRAME_BYTES {
            return;
        }
        let mut bytes: Vec<u8> = self
            .bits
            .chunks(8)
            .map(|c| {
                c.iter()
                    .enumerate()
                    .fold(0u8, |a, (i, b)| a | u8::from(*b) << i)
            })
            .collect();
        let body = bytes.len() - 2;
        let received = u16::from_le_bytes([bytes[body], bytes[body + 1]]);
        if fcs(&bytes[..body]) == received {
            bytes.truncate(body);
            self.stats.frames += 1;
            out.push(bytes);
        } else {
            self.stats.bad_fcs += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Bits of a frame (with FCS) with stuffing, preceded and followed by flags.
    fn line_bits(frame: &[u8], flags_before: usize, flags_after: usize) -> Vec<bool> {
        let flag = |bits: &mut Vec<bool>| bits.extend((0..8).map(|i| 0x7Eu8 >> i & 1 == 1));
        let mut bits = Vec::new();
        for _ in 0..flags_before {
            flag(&mut bits);
        }
        let mut data = frame.to_vec();
        data.extend_from_slice(&fcs(frame).to_le_bytes());
        let mut ones = 0;
        for byte in data {
            for i in 0..8 {
                let bit = byte >> i & 1 == 1;
                bits.push(bit);
                if bit {
                    ones += 1;
                    if ones == 5 {
                        bits.push(false);
                        ones = 0;
                    }
                } else {
                    ones = 0;
                }
            }
        }
        for _ in 0..flags_after {
            flag(&mut bits);
        }
        bits
    }

    fn run(bits: &[bool]) -> (Vec<Vec<u8>>, HdlcStats) {
        let mut d = HdlcDecoder::new();
        let mut out = Vec::new();
        for b in bits {
            d.push(*b, &mut out);
        }
        (out, d.stats())
    }

    fn frame_with_runs() -> Vec<u8> {
        // Bytes full of 1s put the stuffing to the test.
        let mut f: Vec<u8> = (0..20u8).map(|i| 0x40 + i).collect();
        f.extend_from_slice(&[0xFF, 0xFF, 0x7E, 0xFE, 0x3F]);
        f
    }

    #[test]
    fn decodes_a_frame_with_stuffed_bits() {
        let frame = frame_with_runs();
        let (out, stats) = run(&line_bits(&frame, 4, 2));
        assert_eq!(out, vec![frame]);
        assert_eq!(stats.frames, 1);
        assert_eq!(stats.bad_fcs, 0);
    }

    #[test]
    fn a_single_flag_between_frames_is_enough() {
        let (a, b) = (frame_with_runs(), (0..30u8).collect::<Vec<_>>());
        let mut bits = line_bits(&a, 3, 1);
        // The final flag of the first is also the initial one of the second.
        let second = line_bits(&b, 1, 2);
        bits.extend_from_slice(&second[8..]);
        let (out, _) = run(&bits);
        assert_eq!(out, vec![a, b]);
    }

    #[test]
    fn rejects_a_flipped_bit_and_counts_it() {
        let frame = frame_with_runs();
        let mut bits = line_bits(&frame, 4, 2);
        bits[8 * 4 + 37] ^= true;
        let (out, stats) = run(&bits);
        assert!(out.is_empty());
        assert_eq!(stats.bad_fcs + stats.aborts, 1);
    }

    #[test]
    fn ignores_idle_flags_and_short_junk() {
        let (out, stats) = run(&line_bits(&[1, 2, 3], 10, 10));
        assert!(out.is_empty());
        assert_eq!(stats, HdlcStats::default());
    }

    #[test]
    fn an_abort_drops_the_frame_in_progress() {
        let frame = frame_with_runs();
        let mut bits = line_bits(&frame, 3, 0);
        bits.truncate(8 * 3 + 100);
        bits.extend([true; 8]);
        bits.extend(line_bits(&frame, 2, 2));
        let (out, stats) = run(&bits);
        assert_eq!(out, vec![frame]);
        assert_eq!(stats.aborts, 1);
    }
}
