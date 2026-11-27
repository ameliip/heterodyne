//! ProVoice traffic-channel encoder for simulated scenarios: 48-bit sync words followed by
//! 144-bit IMBE codewords, at the GFSK symbol rate of the control channel.
//!
//! The decoder lives in `heterodyne-decoders` and does not share this code: the parity is
//! computed here by polynomial division, there by syndrome lookup. The 88 information bits
//! use the layout documented in `edacs/imbe.rs`: voiced flag, pitch, gain, unvoiced mask and
//! eight band amplitudes.

use serde::{Deserialize, Serialize};

/// Traffic-channel sync word, matching the decoder's simulator constant.
pub const PROVOICE_SYNC: u64 = 0xAAAA_AA5A_3C96;
/// Length of the sync word, in bits.
pub const PROVOICE_SYNC_BITS: u32 = 48;
/// Information bits of one IMBE frame.
pub const PROVOICE_INFO_BITS: usize = 88;
/// Coded bits of one IMBE frame.
pub const PROVOICE_CODEWORD_BITS: usize = 144;
/// Bits of one traffic frame.
pub const PROVOICE_FRAME_BITS: usize = PROVOICE_SYNC_BITS as usize + PROVOICE_CODEWORD_BITS;
/// Alternating bits before the first frame.
pub const PROVOICE_PREAMBLE_BITS: usize = 3840;
/// Alternating bits after the last frame.
pub const PROVOICE_TAIL_BITS: usize = 96;

const GOLAY_GENERATOR: u32 = 0xC75;

/// One 20 ms voice frame as the scenario describes it.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ImbeFrame {
    /// Fundamental frequency of the voiced frame, 40..400 Hz.
    pub pitch_hz: f64,
    /// Amplitude, 0..1.
    pub amplitude: f64,
    /// Voiced (a harmonic series) or unvoiced (band noise).
    #[serde(default = "yes")]
    pub voiced: bool,
    /// Bands marked unvoiced inside a voiced frame, bit 0 = lowest band.
    #[serde(default)]
    pub unvoiced_bands: u8,
    /// How many consecutive frames carry these parameters.
    #[serde(default = "one")]
    pub repeat: usize,
}

fn yes() -> bool {
    true
}

fn one() -> usize {
    1
}

impl ImbeFrame {
    /// The 88 information bits of the frame.
    pub fn info(&self) -> [u8; PROVOICE_INFO_BITS] {
        let pitch = pitch_index(self.pitch_hz);
        let mut bands = [0u8; 8];
        let mut unvoiced = self.unvoiced_bands;
        if self.voiced {
            bands[band_of(pitch_hz(pitch))] = 255;
        } else {
            bands = [255; 8];
            unvoiced = 0xFF;
        }
        let gain = (self.amplitude.clamp(0.0, 1.0) * 255.0).round() as u8;
        let mut bits = [0u8; PROVOICE_INFO_BITS];
        bits[0] = u8::from(self.voiced);
        write_bits(&mut bits, 1, 7, u32::from(pitch));
        write_bits(&mut bits, 8, 8, u32::from(gain));
        write_bits(&mut bits, 16, 8, u32::from(unvoiced));
        for (band, &amplitude) in bands.iter().enumerate() {
            write_bits(&mut bits, 24 + band * 8, 8, u32::from(amplitude));
        }
        bits
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(self.pitch_hz.is_finite() && (40.0..=400.0).contains(&self.pitch_hz)) {
            return Err("pitch_hz must be between 40 and 400".into());
        }
        if !(self.amplitude.is_finite() && (0.0..=1.0).contains(&self.amplitude)) {
            return Err("amplitude must be between 0 and 1".into());
        }
        if self.repeat == 0 || self.repeat > 1_000 {
            return Err("repeat must be between 1 and 1000".into());
        }
        Ok(())
    }
}

/// Fundamental frequency of a pitch index, matching the decoder.
pub fn pitch_hz(index: u8) -> f64 {
    40.0 * 10f64.powf(f64::from(index) / 127.0)
}

/// Nearest pitch index for a frequency.
pub fn pitch_index(freq_hz: f64) -> u8 {
    let value = 127.0 * (freq_hz.clamp(40.0, 400.0) / 40.0).log10();
    value.round().clamp(0.0, 127.0) as u8
}

/// Band that contains `freq_hz`.
pub fn band_of(freq_hz: f64) -> usize {
    const EDGES: [f64; 9] = [
        0.0, 500.0, 1_000.0, 1_500.0, 2_000.0, 2_500.0, 3_000.0, 3_500.0, 4_000.0,
    ];
    EDGES
        .windows(2)
        .position(|edge| freq_hz < edge[1])
        .unwrap_or(7)
}

fn write_bits(bits: &mut [u8], start: usize, count: usize, value: u32) {
    for i in 0..count {
        bits[start + i] = ((value >> (count - 1 - i)) & 1) as u8;
    }
}

fn read_bits(bits: &[u8], start: usize, count: usize) -> u32 {
    let mut value = 0;
    for &bit in &bits[start..start + count] {
        value = value << 1 | u32::from(bit & 1);
    }
    value
}

fn golay_syndrome(word: u32) -> u32 {
    let mut rem = word;
    for bit in (11..23).rev() {
        if rem >> bit & 1 == 1 {
            rem ^= GOLAY_GENERATOR << (bit - 11);
        }
    }
    rem & 0x7FF
}

fn golay_encode(info: u32) -> u32 {
    let info = info & 0xFFF;
    info << 11 | golay_syndrome(info << 11)
}

/// Systematic Hamming(15,11), as in the decoder: parity in positions 1, 2, 4 and 8.
fn hamming_encode(info: u32) -> u32 {
    let mut code = 0u32;
    let mut data_index = 0;
    for position in 1u32..=15 {
        if position.is_power_of_two() {
            continue;
        }
        let bit = info >> (10 - data_index) & 1;
        code |= bit << (15 - position);
        data_index += 1;
    }
    for k in 0..4 {
        let mut parity = 0;
        for position in 1u32..=15 {
            if position & (1 << k) != 0 && !position.is_power_of_two() {
                parity ^= code >> (15 - position) & 1;
            }
        }
        code |= parity << (15 - (1 << k));
    }
    code
}

/// The 144 coded bits of one frame.
pub fn provoice_codeword(info: &[u8; PROVOICE_INFO_BITS]) -> Vec<bool> {
    let mut coded = Vec::with_capacity(PROVOICE_CODEWORD_BITS);
    for block in 0..4 {
        let word = golay_encode(read_bits(info, block * 12, 12));
        coded.extend((0..23).rev().map(|bit| word >> bit & 1 == 1));
    }
    for block in 0..3 {
        let word = hamming_encode(read_bits(info, 48 + block * 11, 11));
        coded.extend((0..15).rev().map(|bit| word >> bit & 1 == 1));
    }
    coded.extend(info[81..88].iter().map(|&bit| bit != 0));
    coded
}

/// Sync word followed by the codeword.
pub fn provoice_frame_bits(info: &[u8; PROVOICE_INFO_BITS]) -> Vec<bool> {
    let mut bits = Vec::with_capacity(PROVOICE_FRAME_BITS);
    bits.extend(
        (0..PROVOICE_SYNC_BITS)
            .rev()
            .map(|i| PROVOICE_SYNC >> i & 1 == 1),
    );
    bits.extend(provoice_codeword(info));
    bits
}

/// Frames after expanding `repeat`, in transmission order.
pub fn expanded_frames(frames: &[ImbeFrame]) -> Vec<ImbeFrame> {
    frames
        .iter()
        .flat_map(|frame| std::iter::repeat_n(*frame, frame.repeat))
        .collect()
}

/// The 88 information bits expected from each transmitted frame.
pub fn provoice_signal_infos(frames: &[ImbeFrame]) -> Vec<[u8; PROVOICE_INFO_BITS]> {
    expanded_frames(frames)
        .iter()
        .map(ImbeFrame::info)
        .collect()
}

/// Alternating preamble, the frames and an alternating tail.
pub fn provoice_bits(frames: &[ImbeFrame]) -> Vec<bool> {
    let expanded = expanded_frames(frames);
    let mut bits = Vec::with_capacity(
        PROVOICE_PREAMBLE_BITS + expanded.len() * PROVOICE_FRAME_BITS + PROVOICE_TAIL_BITS,
    );
    bits.extend((0..PROVOICE_PREAMBLE_BITS).map(|i| i % 2 == 0));
    bits.extend(
        expanded
            .iter()
            .flat_map(|frame| provoice_frame_bits(&frame.info())),
    );
    bits.extend((0..PROVOICE_TAIL_BITS).map(|i| i % 2 == 0));
    bits
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> ImbeFrame {
        ImbeFrame {
            pitch_hz: 400.0,
            amplitude: 0.8,
            voiced: true,
            unvoiced_bands: 0,
            repeat: 2,
        }
    }

    #[test]
    fn info_bits_follow_the_documented_layout() {
        let info = frame().info();
        assert_eq!(info[0], 1);
        assert_eq!(read_bits(&info, 1, 7), u32::from(pitch_index(400.0)));
        assert_eq!(read_bits(&info, 8, 8), 204);
        assert_eq!(read_bits(&info, 16, 8), 0);
        assert_eq!(read_bits(&info, 24, 8), 255);
        assert_eq!(read_bits(&info, 32, 8), 0);
    }

    #[test]
    fn codeword_and_frame_have_the_expected_length() {
        let coded = provoice_codeword(&frame().info());
        assert_eq!(coded.len(), PROVOICE_CODEWORD_BITS);
        let bits = provoice_frame_bits(&frame().info());
        assert_eq!(bits.len(), PROVOICE_FRAME_BITS);
        let sync: Vec<bool> = (0..PROVOICE_SYNC_BITS)
            .rev()
            .map(|i| PROVOICE_SYNC >> i & 1 == 1)
            .collect();
        assert_eq!(&bits[..PROVOICE_SYNC_BITS as usize], sync.as_slice());
    }

    #[test]
    fn repeats_expand_the_voice_frames() {
        let bits = provoice_bits(&[frame()]);
        assert_eq!(
            bits.len(),
            PROVOICE_PREAMBLE_BITS + 2 * PROVOICE_FRAME_BITS + PROVOICE_TAIL_BITS
        );
        assert_eq!(provoice_signal_infos(&[frame()]).len(), 2);
    }

    #[test]
    fn validates_the_generator_parameters() {
        assert!(frame().validate().is_ok());
        let mut bad = frame();
        bad.pitch_hz = 20.0;
        assert!(bad.validate().is_err());
        bad = frame();
        bad.amplitude = 1.5;
        assert!(bad.validate().is_err());
        bad = frame();
        bad.repeat = 0;
        assert!(bad.validate().is_err());
    }
}
