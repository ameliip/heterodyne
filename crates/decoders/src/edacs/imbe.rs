//! IMBE voice codec at the TIA-102.BABA rate: 88 information bits every 20 ms, 8 kHz
//! synthesis, protected by Golay(23,12), Hamming(15,11) and seven raw bits.
//!
//! The proprietary IMBE codebooks are not public. This module therefore implements a
//! parametric decoder with the same bit budget and the same FEC layout, designed so that the
//! simulator's encoder and this decoder agree bit for bit: the 88 bits carry an overall
//! voiced flag, a pitch index, a gain index, an eight-band voiced/unvoiced mask and eight
//! band amplitudes. The synthesis is a harmonic oscillator bank with phase and amplitude
//! continuity for the voiced bands and band-weighted noise for the unvoiced ones. Audio from
//! a real ProVoice transmission is not guaranteed to be intelligible; the framing, the FEC
//! and the audio path are.
//!
//! Layout of the 88 information bits (bit 0 transmitted first):
//!
//! | bits | field |
//! |---|---|
//! | 0 | `voiced` |
//! | 1..8 | pitch index (7 bits) |
//! | 8..16 | gain index (8 bits) |
//! | 16..24 | unvoiced band mask (8 bits, band 0 = lowest) |
//! | 24..88 | eight band amplitudes, 8 bits each |
//!
//! The 144-bit codeword is `u0..u3` Golay(23,12), `u4..u6` Hamming(15,11) and `u7` seven raw
//! bits, each block carrying its information bits most significant first.

use std::f64::consts::TAU;

/// Synthesis sample rate, in Hz.
pub const IMBE_RATE_HZ: f64 = 8_000.0;
/// Samples in one 20 ms frame.
pub const IMBE_FRAME_SAMPLES: usize = 160;
/// Frame duration, in seconds.
pub const IMBE_FRAME_S: f64 = 0.020;
/// Information bits in a frame.
pub const IMBE_INFO_BITS: usize = 88;
/// Coded bits in a frame: 4 × 23 + 3 × 15 + 7.
pub const IMBE_CODEWORD_BITS: usize = 144;
/// Frames in a 180 ms ProVoice superframe.
pub const IMBE_SUPERFRAME_FRAMES: usize = 9;
/// Superframe duration, in seconds.
pub const IMBE_SUPERFRAME_S: f64 = 0.180;
/// Spectral bands of the amplitude model.
pub const IMBE_BANDS: usize = 8;
/// Edges of the eight bands, in Hz.
pub const IMBE_BAND_EDGES_HZ: [f64; IMBE_BANDS + 1] = [
    0.0, 500.0, 1_000.0, 1_500.0, 2_000.0, 2_500.0, 3_000.0, 3_500.0, 4_000.0,
];
/// Maximum number of harmonics kept by the synthesizer.
const MAX_HARMONICS: usize = 64;
/// Corrections tolerated in one frame before it is repeated or muted.
pub const IMBE_MAX_FRAME_ERRORS: u8 = 3;
/// Bad frames repeated before muting.
pub const IMBE_MAX_REPEATS: u8 = 2;

const GOLAY_BITS: usize = 23;
const GOLAY_INFO: usize = 12;
const GOLAY_GENERATOR: u32 = 0xC75;
const GOLAY_SYNDROMES: usize = 1 << 11;
const HAMMING_BITS: usize = 15;
const HAMMING_INFO: usize = 11;

const VOICED_BIT: usize = 0;
const PITCH_SHIFT: usize = 1;
const PITCH_BITS: usize = 7;
const GAIN_SHIFT: usize = 8;
const GAIN_BITS: usize = 8;
const MASK_SHIFT: usize = 16;
const MASK_BITS: usize = 8;
const AMPS_SHIFT: usize = 24;
const AMP_BITS: usize = 8;

/// Quality of one decoded frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameStatus {
    /// No correction was needed.
    Good,
    /// The frame was recovered, with this many corrected bits.
    Corrected(u8),
    /// The frame was unusable and the previous one was repeated.
    Repeated,
    /// The frame was unusable and no previous frame was available.
    Muted,
}

impl FrameStatus {
    pub fn ok(self) -> bool {
        matches!(self, FrameStatus::Good | FrameStatus::Corrected(_))
    }
}

/// Counters of one [`ImbeDecoder`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImbeStats {
    pub frames: u32,
    pub good: u32,
    pub corrected: u32,
    pub repeated: u32,
    pub muted: u32,
    /// Total bits corrected by the FEC.
    pub corrected_bits: u64,
}

/// The 88 information bits of one frame, as the synthesis sees them.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImbeParams {
    /// Overall voiced flag: false makes the whole frame noise.
    pub voiced: bool,
    /// Pitch index, 0..=127.
    pub pitch: u8,
    /// Gain index, 0..=255.
    pub gain: u8,
    /// One bit per band: set means the band is unvoiced.
    pub unvoiced: u8,
    /// Per-band amplitude index, 0..=255.
    pub bands: [u8; IMBE_BANDS],
}

impl ImbeParams {
    /// Fundamental frequency of the pitch index, from 40 Hz to 400 Hz.
    pub fn pitch_hz(&self) -> f64 {
        pitch_hz(self.pitch)
    }

    /// Linear gain of the gain index.
    pub fn gain_linear(&self) -> f64 {
        f64::from(self.gain) / 255.0
    }

    /// Packs the parameters into the 88 information bits.
    pub fn to_bits(&self) -> [u8; IMBE_INFO_BITS] {
        let mut bits = [0u8; IMBE_INFO_BITS];
        bits[VOICED_BIT] = u8::from(self.voiced);
        write_bits(&mut bits, PITCH_SHIFT, PITCH_BITS, u32::from(self.pitch));
        write_bits(&mut bits, GAIN_SHIFT, GAIN_BITS, u32::from(self.gain));
        write_bits(&mut bits, MASK_SHIFT, MASK_BITS, u32::from(self.unvoiced));
        for (band, &amplitude) in self.bands.iter().enumerate() {
            write_bits(
                &mut bits,
                AMPS_SHIFT + band * AMP_BITS,
                AMP_BITS,
                u32::from(amplitude),
            );
        }
        bits
    }

    /// Reads the parameters from the 88 information bits.
    pub fn from_bits(bits: &[u8; IMBE_INFO_BITS]) -> Self {
        let mut bands = [0u8; IMBE_BANDS];
        for (band, amplitude) in bands.iter_mut().enumerate() {
            *amplitude = read_bits(bits, AMPS_SHIFT + band * AMP_BITS, AMP_BITS) as u8;
        }
        ImbeParams {
            voiced: bits[VOICED_BIT] != 0,
            pitch: read_bits(bits, PITCH_SHIFT, PITCH_BITS) as u8,
            gain: read_bits(bits, GAIN_SHIFT, GAIN_BITS) as u8,
            unvoiced: read_bits(bits, MASK_SHIFT, MASK_BITS) as u8,
            bands,
        }
    }

    /// A voiced frame with a single harmonic in the band of `freq_hz`, useful for the
    /// simulator and for tests.
    pub fn tone(freq_hz: f64, amplitude: f64) -> Self {
        let pitch = pitch_index(freq_hz);
        let mut bands = [0u8; IMBE_BANDS];
        bands[band_of(pitch_hz(pitch))] = 255;
        ImbeParams {
            voiced: true,
            pitch,
            gain: gain_index(amplitude),
            unvoiced: 0,
            bands,
        }
    }

    /// An unvoiced frame: band-weighted noise at `amplitude`.
    pub fn noise(amplitude: f64) -> Self {
        ImbeParams {
            voiced: false,
            pitch: pitch_index(200.0),
            gain: gain_index(amplitude),
            unvoiced: 0xFF,
            bands: [255; IMBE_BANDS],
        }
    }
}

/// Fundamental frequency of a pitch index.
pub fn pitch_hz(index: u8) -> f64 {
    40.0 * 10f64.powf(f64::from(index) / 127.0)
}

/// Nearest pitch index for a frequency, clamped to the 40..400 Hz range.
pub fn pitch_index(freq_hz: f64) -> u8 {
    let value = 127.0 * (freq_hz.max(40.0) / 40.0).log10();
    value.round().clamp(0.0, 127.0) as u8
}

/// Linear gain of a gain index.
pub fn gain_linear(index: u8) -> f64 {
    f64::from(index) / 255.0
}

/// Gain index for a linear amplitude.
pub fn gain_index(amplitude: f64) -> u8 {
    (amplitude.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// Band that contains `freq_hz`.
pub fn band_of(freq_hz: f64) -> usize {
    IMBE_BAND_EDGES_HZ
        .windows(2)
        .position(|edge| freq_hz < edge[1])
        .unwrap_or(IMBE_BANDS - 1)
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
    for bit in (11..GOLAY_BITS).rev() {
        if rem >> bit & 1 == 1 {
            rem ^= GOLAY_GENERATOR << (bit - 11);
        }
    }
    rem & (GOLAY_SYNDROMES as u32 - 1)
}

fn golay_encode(info: u32) -> u32 {
    let info = info & ((1 << GOLAY_INFO) - 1);
    let parity = golay_syndrome(info << 11);
    info << 11 | parity
}

/// Systematic Hamming(15,11): parity bits in 1-based positions 1, 2, 4 and 8, data bits in
/// the remaining positions, most significant data bit in position 3.
fn hamming_encode(info: u32) -> u32 {
    let mut code = 0u32;
    let mut data_index = 0;
    for position in 1..=HAMMING_BITS {
        if position.is_power_of_two() {
            continue;
        }
        let bit = info >> (10 - data_index) & 1;
        code |= bit << (HAMMING_BITS - position);
        data_index += 1;
    }
    for k in 0..4 {
        let mut parity = 0;
        for position in 1..=HAMMING_BITS {
            if position & (1 << k) != 0 && !position.is_power_of_two() {
                parity ^= code >> (HAMMING_BITS - position) & 1;
            }
        }
        code |= parity << (HAMMING_BITS - (1 << k));
    }
    code
}

fn hamming_syndrome(word: u32) -> u32 {
    let mut syndrome = 0;
    for position in 1..=HAMMING_BITS {
        if word >> (HAMMING_BITS - position) & 1 == 1 {
            syndrome ^= position as u32;
        }
    }
    syndrome
}

/// Encoder and decoder of the 144-bit ProVoice/IMBE codeword.
pub struct ImbeFec {
    /// Error pattern for each Golay syndrome; the code is perfect, so every syndrome has a
    /// pattern of weight at most three.
    golay: Vec<u32>,
}

impl Default for ImbeFec {
    fn default() -> Self {
        Self::new()
    }
}

impl ImbeFec {
    /// Builds the syndrome table: 1 + 23 + 253 + 1771 patterns.
    pub fn new() -> Self {
        let mut golay = vec![0u32; GOLAY_SYNDROMES];
        for i in 0..GOLAY_BITS {
            golay[golay_syndrome(1 << i) as usize] = 1 << i;
        }
        for i in 0..GOLAY_BITS {
            for j in (i + 1)..GOLAY_BITS {
                golay[golay_syndrome(1 << i | 1 << j) as usize] = 1 << i | 1 << j;
            }
        }
        for i in 0..GOLAY_BITS {
            for j in (i + 1)..GOLAY_BITS {
                for k in (j + 1)..GOLAY_BITS {
                    golay[golay_syndrome(1 << i | 1 << j | 1 << k) as usize] =
                        1 << i | 1 << j | 1 << k;
                }
            }
        }
        ImbeFec { golay }
    }

    /// Encodes 88 information bits into the 144 transmitted bits.
    pub fn encode(&self, info: &[u8; IMBE_INFO_BITS]) -> [u8; IMBE_CODEWORD_BITS] {
        let mut coded = [0u8; IMBE_CODEWORD_BITS];
        let mut offset = 0;
        for block in 0..4 {
            let word = golay_encode(read_bits(info, block * GOLAY_INFO, GOLAY_INFO));
            write_bits(&mut coded, offset, GOLAY_BITS, word);
            offset += GOLAY_BITS;
        }
        for block in 0..3 {
            let start = 4 * GOLAY_INFO + block * HAMMING_INFO;
            let word = hamming_encode(read_bits(info, start, HAMMING_INFO));
            write_bits(&mut coded, offset, HAMMING_BITS, word);
            offset += HAMMING_BITS;
        }
        let raw = 4 * GOLAY_INFO + 3 * HAMMING_INFO;
        coded[offset..offset + 7].copy_from_slice(&info[raw..raw + 7]);
        coded
    }

    /// Decodes the 144 bits, correcting up to three errors per Golay block and one per
    /// Hamming block. Returns the information bits and the number of corrected bits.
    pub fn decode(&self, coded: &[u8; IMBE_CODEWORD_BITS]) -> ([u8; IMBE_INFO_BITS], u8) {
        let mut info = [0u8; IMBE_INFO_BITS];
        let mut corrected = 0u8;
        let mut offset = 0;
        for block in 0..4 {
            let word = read_bits(coded, offset, GOLAY_BITS);
            offset += GOLAY_BITS;
            let syndrome = golay_syndrome(word);
            let pattern = self.golay[syndrome as usize];
            let fixed = word ^ pattern;
            let (word, errors) = if golay_syndrome(fixed) == 0 {
                (fixed, pattern.count_ones() as u8)
            } else {
                (word, 0)
            };
            corrected = corrected.saturating_add(errors);
            write_bits(&mut info, block * GOLAY_INFO, GOLAY_INFO, word >> 11);
        }
        for block in 0..3 {
            let word = read_bits(coded, offset, HAMMING_BITS);
            offset += HAMMING_BITS;
            let syndrome = hamming_syndrome(word);
            let (word, errors) = if syndrome == 0 {
                (word, 0)
            } else {
                let fixed = word ^ 1 << (HAMMING_BITS - syndrome as usize);
                if hamming_syndrome(fixed) == 0 {
                    (fixed, 1)
                } else {
                    (word, 0)
                }
            };
            corrected = corrected.saturating_add(errors);
            let start = 4 * GOLAY_INFO + block * HAMMING_INFO;
            let mut value = 0;
            let mut data_index = 0;
            for position in 1..=HAMMING_BITS {
                if position.is_power_of_two() {
                    continue;
                }
                let bit = word >> (HAMMING_BITS - position) & 1;
                value |= bit << (10 - data_index);
                data_index += 1;
            }
            write_bits(&mut info, start, HAMMING_INFO, value);
        }
        let raw = 4 * GOLAY_INFO + 3 * HAMMING_INFO;
        info[raw..raw + 7].copy_from_slice(&coded[offset..offset + 7]);
        (info, corrected)
    }
}

/// One band-pass biquad for the unvoiced noise.
#[derive(Debug, Clone, Copy, Default)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    x1: f64,
    x2: f64,
    y1: f64,
    y2: f64,
}

impl Biquad {
    fn bandpass(sample_rate: f64, low: f64, high: f64) -> Self {
        let center = (low + high) / 2.0;
        let w0 = TAU * center / sample_rate;
        let alpha = w0.sin() / 2.0;
        let a0 = 1.0 + alpha;
        Biquad {
            b0: alpha / a0,
            b1: 0.0,
            b2: -alpha / a0,
            a1: -2.0 * w0.cos() / a0,
            a2: (1.0 - alpha) / a0,
            ..Biquad::default()
        }
    }

    fn process(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

/// Harmonic synthesizer with phase and amplitude continuity across frames.
pub struct ImbeSynthesizer {
    phases: [f64; MAX_HARMONICS],
    amplitudes: [f64; MAX_HARMONICS],
    noise: [Biquad; IMBE_BANDS],
    random: u32,
}

impl Default for ImbeSynthesizer {
    fn default() -> Self {
        Self::new()
    }
}

impl ImbeSynthesizer {
    pub fn new() -> Self {
        let mut noise = [Biquad::default(); IMBE_BANDS];
        for (band, filter) in noise.iter_mut().enumerate() {
            let low = IMBE_BAND_EDGES_HZ[band].max(150.0);
            let high = IMBE_BAND_EDGES_HZ[band + 1].min(3_800.0);
            *filter = Biquad::bandpass(IMBE_RATE_HZ, low, high.max(low + 100.0));
        }
        ImbeSynthesizer {
            phases: [0.0; MAX_HARMONICS],
            amplitudes: [0.0; MAX_HARMONICS],
            noise,
            random: 0x9E37_79B9,
        }
    }

    /// Forgets the previous frame, so the next one starts from silence.
    pub fn reset(&mut self) {
        *self = ImbeSynthesizer::new();
    }

    fn white(&mut self) -> f64 {
        let mut x = self.random;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.random = x;
        f64::from(x) / f64::from(u32::MAX) * 2.0 - 1.0
    }

    /// Synthesizes one 20 ms frame at 8 kHz. `gain` scales the whole frame and is used for
    /// the decaying repeat of a lost frame.
    pub fn synthesize(
        &mut self,
        params: &ImbeParams,
        gain: f64,
        out: &mut [f32; IMBE_FRAME_SAMPLES],
    ) {
        let f0 = params.pitch_hz();
        let harmonics = ((IMBE_RATE_HZ / 2.0 / f0).floor() as usize).clamp(1, MAX_HARMONICS);
        let gain_linear = params.gain_linear() * gain;
        let mut target = [0.0f64; MAX_HARMONICS];
        let mut active = 0usize;
        for (index, value) in target.iter_mut().enumerate().take(harmonics) {
            let frequency = (index + 1) as f64 * f0;
            let band = band_of(frequency);
            if params.voiced && params.unvoiced >> band & 1 == 0 {
                let band_amplitude = f64::from(params.bands[band]) / 255.0;
                *value = gain_linear * band_amplitude;
                if *value > 1e-6 {
                    active += 1;
                }
            }
        }
        let norm = (active as f64).sqrt().max(1.0);
        for value in &mut target {
            *value /= norm;
        }
        let mut noise_gain = [0.0f64; IMBE_BANDS];
        for (band, gain) in noise_gain.iter_mut().enumerate() {
            let unvoiced = !params.voiced || params.unvoiced >> band & 1 == 1;
            let amplitude = f64::from(params.bands[band]) / 255.0;
            if unvoiced {
                *gain = gain_linear * amplitude * 0.35;
            }
        }
        for (sample, value) in out.iter_mut().enumerate() {
            let frac = (sample + 1) as f64 / IMBE_FRAME_SAMPLES as f64;
            let mut signal = 0.0;
            for (index, target) in target.iter().enumerate() {
                let amplitude = self.amplitudes[index] + (target - self.amplitudes[index]) * frac;
                if amplitude.abs() < 1e-6 && self.amplitudes[index].abs() < 1e-6 {
                    continue;
                }
                self.phases[index] += TAU * (index + 1) as f64 * f0 / IMBE_RATE_HZ;
                if self.phases[index] >= TAU {
                    self.phases[index] -= TAU;
                }
                signal += amplitude * self.phases[index].sin();
            }
            if noise_gain.iter().any(|&gain| gain > 0.0) {
                let white = self.white();
                for (band, &gain) in noise_gain.iter().enumerate() {
                    if gain > 0.0 {
                        signal += gain * self.noise[band].process(white);
                    }
                }
            }
            *value = signal.clamp(-1.0, 1.0) as f32;
        }
        self.amplitudes = target;
    }

    /// Writes silence without losing the oscillator phases.
    pub fn silence(&mut self, out: &mut [f32; IMBE_FRAME_SAMPLES]) {
        out.fill(0.0);
        self.amplitudes = [0.0; MAX_HARMONICS];
    }
}

/// FEC and synthesis of one ProVoice voice stream.
pub struct ImbeDecoder {
    fec: ImbeFec,
    synth: ImbeSynthesizer,
    last: Option<ImbeParams>,
    last_info: [u8; IMBE_INFO_BITS],
    last_corrected: u8,
    repeats: u8,
    stats: ImbeStats,
}

impl Default for ImbeDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ImbeDecoder {
    pub fn new() -> Self {
        ImbeDecoder {
            fec: ImbeFec::new(),
            synth: ImbeSynthesizer::new(),
            last: None,
            last_info: [0; IMBE_INFO_BITS],
            last_corrected: 0,
            repeats: 0,
            stats: ImbeStats::default(),
        }
    }

    /// Information bits recovered from the last codeword, before the repeat/mute decision.
    pub fn last_info(&self) -> &[u8; IMBE_INFO_BITS] {
        &self.last_info
    }

    /// Corrections applied to the last codeword.
    pub fn last_corrected(&self) -> u8 {
        self.last_corrected
    }

    /// Decodes one 144-bit codeword into 160 samples at 8 kHz. A frame with too many
    /// corrections repeats the previous one; after [`IMBE_MAX_REPEATS`] the output is muted.
    pub fn decode(
        &mut self,
        coded: &[u8; IMBE_CODEWORD_BITS],
        out: &mut [f32; IMBE_FRAME_SAMPLES],
    ) -> FrameStatus {
        let (info, corrected) = self.fec.decode(coded);
        self.last_info = info;
        self.last_corrected = corrected;
        self.stats.frames += 1;
        self.stats.corrected_bits += u64::from(corrected);
        if corrected <= IMBE_MAX_FRAME_ERRORS {
            let params = ImbeParams::from_bits(&info);
            self.last = Some(params);
            self.repeats = 0;
            self.synth.synthesize(&params, 1.0, out);
            if corrected == 0 {
                self.stats.good += 1;
                FrameStatus::Good
            } else {
                self.stats.corrected += 1;
                FrameStatus::Corrected(corrected)
            }
        } else if let Some(params) = self.last {
            if self.repeats < IMBE_MAX_REPEATS {
                self.repeats += 1;
                let gain = 0.7f64.powi(i32::from(self.repeats));
                self.synth.synthesize(&params, gain, out);
                self.stats.repeated += 1;
                FrameStatus::Repeated
            } else {
                self.synth.silence(out);
                self.stats.muted += 1;
                FrameStatus::Muted
            }
        } else {
            self.synth.silence(out);
            self.stats.muted += 1;
            FrameStatus::Muted
        }
    }

    pub fn stats(&self) -> ImbeStats {
        self.stats
    }

    pub fn reset(&mut self) {
        self.synth.reset();
        self.last = None;
        self.repeats = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn infos() -> Vec<[u8; IMBE_INFO_BITS]> {
        let mut out = Vec::new();
        for seed in 0..8u32 {
            let mut bits = [0u8; IMBE_INFO_BITS];
            let mut x = 0x1234_5678u32.wrapping_add(seed.wrapping_mul(0x9E37_79B9));
            for bit in &mut bits {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                *bit = (x & 1) as u8;
            }
            bits[1..8].copy_from_slice(&[0, 1, 0, 1, 0, 1, 1]);
            out.push(bits);
        }
        out
    }

    fn syndrome_zero(word: u32) -> bool {
        golay_syndrome(word) == 0
    }

    #[test]
    fn golay_codewords_are_systematic_and_valid() {
        for info in [0u32, 1, 0xABC, 0xFFF] {
            let word = golay_encode(info);
            assert_eq!(word >> 11, info);
            assert!(syndrome_zero(word), "{word:#x}");
        }
    }

    #[test]
    fn hamming_codewords_have_zero_syndrome() {
        for info in [0u32, 1, 0x5A5, 0x7FF] {
            let word = hamming_encode(info);
            assert_eq!(hamming_syndrome(word), 0, "{word:#x}");
        }
    }

    #[test]
    fn fec_round_trip_is_exact() {
        let fec = ImbeFec::new();
        for info in infos() {
            let coded = fec.encode(&info);
            let (decoded, corrected) = fec.decode(&coded);
            assert_eq!(decoded, info);
            assert_eq!(corrected, 0);
        }
    }

    #[test]
    fn golay_corrects_up_to_three_bits() {
        let fec = ImbeFec::new();
        for info in infos() {
            let coded = fec.encode(&info);
            let mut damaged = coded;
            for i in [0, 7, 18] {
                damaged[i] ^= 1;
            }
            let (decoded, corrected) = fec.decode(&damaged);
            assert_eq!(decoded, info);
            assert_eq!(corrected, 3);
        }
    }

    #[test]
    fn hamming_corrects_one_bit() {
        let fec = ImbeFec::new();
        for info in infos() {
            let coded = fec.encode(&info);
            for i in [
                4 * GOLAY_BITS,
                4 * GOLAY_BITS + 10,
                4 * GOLAY_BITS + 2 * HAMMING_BITS + 6,
            ] {
                let mut damaged = coded;
                damaged[i] ^= 1;
                let (decoded, corrected) = fec.decode(&damaged);
                assert_eq!(decoded, info);
                assert_eq!(corrected, 1);
            }
        }
    }

    #[test]
    fn params_round_trip_through_the_bits() {
        let params = ImbeParams::tone(437.0, 0.8);
        assert_eq!(ImbeParams::from_bits(&params.to_bits()), params);
        let noise = ImbeParams::noise(0.5);
        assert_eq!(ImbeParams::from_bits(&noise.to_bits()), noise);
        let mut mixed = params;
        mixed.unvoiced = 0xA5;
        mixed.bands = [10, 20, 30, 40, 50, 60, 70, 80];
        assert_eq!(ImbeParams::from_bits(&mixed.to_bits()), mixed);
    }

    #[test]
    fn a_tone_synthesizes_at_the_requested_frequency() {
        let params = ImbeParams::tone(400.0, 0.9);
        let mut synth = ImbeSynthesizer::new();
        let mut out = [0.0f32; IMBE_FRAME_SAMPLES];
        synth.synthesize(&params, 1.0, &mut out);
        let crossings = out.windows(2).filter(|w| w[0] <= 0.0 && w[1] > 0.0).count();
        assert!((7..=8).contains(&crossings), "crossings {crossings}");
        let rms = (out.iter().map(|s| s * s).sum::<f32>() / out.len() as f32).sqrt();
        assert!(rms > 0.3, "rms {rms}");
    }

    #[test]
    fn noise_is_not_silent() {
        let params = ImbeParams::noise(0.7);
        let mut synth = ImbeSynthesizer::new();
        let mut out = [0.0f32; IMBE_FRAME_SAMPLES];
        synth.synthesize(&params, 1.0, &mut out);
        let rms = (out.iter().map(|s| s * s).sum::<f32>() / out.len() as f32).sqrt();
        assert!(rms > 0.05, "rms {rms}");
    }

    #[test]
    fn too_many_errors_repeat_then_mute() {
        let fec = ImbeFec::new();
        let info = ImbeParams::tone(400.0, 0.8).to_bits();
        let coded = fec.encode(&info);
        let mut damaged = coded;
        for i in [0, 1, 2, 23, 24, 25] {
            damaged[i] ^= 1;
        }
        let mut decoder = ImbeDecoder::new();
        let mut out = [0.0f32; IMBE_FRAME_SAMPLES];
        assert_eq!(decoder.decode(&coded, &mut out), FrameStatus::Good);
        assert!(out.iter().any(|&s| s != 0.0));
        assert_eq!(decoder.decode(&damaged, &mut out), FrameStatus::Repeated);
        assert!(out.iter().any(|&s| s != 0.0));
        assert_eq!(decoder.decode(&damaged, &mut out), FrameStatus::Repeated);
        assert_eq!(decoder.decode(&damaged, &mut out), FrameStatus::Muted);
        assert!(out.iter().all(|&s| s == 0.0));
        assert_eq!(decoder.stats().frames, 4);
        assert_eq!(decoder.stats().repeated, 2);
        assert_eq!(decoder.stats().muted, 1);
    }
}
