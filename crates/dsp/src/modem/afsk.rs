//! Bell 202 AFSK modem (1200 baud, tones at 1200 and 2200 Hz) on an FM channel, as in
//! AX.25 and APRS: from channel samples to symbols.

use std::f64::consts::{PI, TAU};

use heterodyne_core::Cf32;

use super::{ChannelError, ClockRecovery};
use crate::ddc::Ddc;
use crate::demod::FmDemod;
use crate::fir::Fir;

/// Symbol rate of Bell 202.
pub const AFSK_BAUD: f64 = 1200.0;
/// "mark" tone (1) and "space" tone (0).
pub const AFSK_MARK_HZ: f64 = 1200.0;
pub const AFSK_SPACE_HZ: f64 = 2200.0;
/// Minimum audio sample rate: 40 samples per symbol at 1200 baud.
const MIN_AUDIO_RATE: f64 = 48_000.0;
/// Deviation the discriminator normalizes to: the absolute level does not count.
const FM_SCALE_HZ: f64 = 3000.0;
/// Time constants of the level control of each tone: nearly immediate attack, release in
/// a quarter of a second (like the "E" demodulator of Dire Wolf).
const AGC_ATTACK_S: f64 = 30e-6;
const AGC_DECAY_S: f64 = 0.25;
/// Minimum swing of a tone: avoids amplifying nothing.
const AGC_FLOOR: f32 = 1e-4;
/// Band-pass before the correlators: from the mark tone minus this fraction of the symbol
/// rate to the space tone plus the same, about 8 symbols long (as in Dire Wolf).
const PREFILTER_MARGIN: f64 = 0.155;
const PREFILTER_SPAN_SYMBOLS: f64 = 8.0;
/// Filter after mixing: root raised cosine, 2.8 symbols, 0.2 roll-off.
const RRC_SPAN_SYMBOLS: f64 = 2.8;
const RRC_ROLLOFF: f64 = 0.2;
/// Minimum channel filter width: two 2200 Hz tones with the deviation.
const MIN_BANDWIDTH_HZ: f64 = 8_000.0;

/// Correlator on one tone: mixes with the tone, averages over one symbol, returns the
/// amplitude normalized between the recent minimum and maximum (about -0.5 to +0.5).
///
/// Each tone has its own level control: pre-emphasis or de-emphasis of the transceivers
/// makes one tone even 6-9 dB stronger than the other, and without normalization the tail
/// of the strong tone covers the weak one.
struct Tone {
    phase: f64,
    step: f64,
    i: Fir<f32>,
    q: Fir<f32>,
    peak: f32,
    valley: f32,
    attack: f32,
    decay: f32,
}

impl Tone {
    fn new(freq_hz: f64, rate: f64, lowpass: &[f32]) -> Self {
        Tone {
            phase: 0.0,
            step: TAU * freq_hz / rate,
            i: Fir::new(lowpass),
            q: Fir::new(lowpass),
            peak: 0.0,
            valley: 0.0,
            attack: (1.0 - (-1.0 / (AGC_ATTACK_S * rate)).exp()) as f32,
            decay: (1.0 - (-1.0 / (AGC_DECAY_S * rate)).exp()) as f32,
        }
    }

    #[inline]
    fn push(&mut self, x: f32) -> f32 {
        let (sin, cos) = self.phase.sin_cos();
        self.phase = (self.phase + self.step) % TAU;
        let i = self.i.push(x * cos as f32);
        let q = self.q.push(x * sin as f32);
        let amp = (i * i + q * q).sqrt();
        let up = if amp > self.peak {
            self.attack
        } else {
            self.decay
        };
        self.peak += up * (amp - self.peak);
        let down = if amp < self.valley {
            self.attack
        } else {
            self.decay
        };
        self.valley += down * (amp - self.valley);
        (amp - 0.5 * (self.peak + self.valley)) / (self.peak - self.valley).max(AGC_FLOOR)
    }
}

/// AFSK demodulator: from the audio (already FM demodulated) to the symbols, one per
/// symbol period, positive for the mark tone and negative for space.
///
/// Two correlators (one per tone, one-symbol window), each normalized by its own level
/// control, and their difference; clock recovery works on the zero crossings of that
/// difference. With the NRZI of AX.25 only a change of tone from one symbol to the next
/// counts, so the polarity does not matter.
pub struct AfskDemod {
    prefilter: Fir<f32>,
    mark: Tone,
    space: Tone,
    clock: ClockRecovery,
}

impl AfskDemod {
    /// `audio_rate` must give at least 4 samples per symbol and stay above twice the
    /// highest tone.
    pub fn new(audio_rate: f64, baud: f64) -> Self {
        let sps = audio_rate / baud;
        let lowpass = root_raised_cosine(sps, RRC_SPAN_SYMBOLS, RRC_ROLLOFF);
        let prefilter = bandpass(
            (AFSK_MARK_HZ - PREFILTER_MARGIN * baud) / audio_rate,
            (AFSK_SPACE_HZ + PREFILTER_MARGIN * baud) / audio_rate,
            (PREFILTER_SPAN_SYMBOLS * sps).round() as usize | 1,
        );
        AfskDemod {
            prefilter: Fir::new(&prefilter),
            mark: Tone::new(AFSK_MARK_HZ, audio_rate, &lowpass),
            space: Tone::new(AFSK_SPACE_HZ, audio_rate, &lowpass),
            clock: ClockRecovery::new(audio_rate / baud),
        }
    }

    /// Accepts one audio sample; returns the symbol once its center has passed.
    #[inline]
    pub fn push(&mut self, audio: f32) -> Option<f32> {
        let audio = self.prefilter.push(audio);
        let mark = self.mark.push(audio);
        let space = self.space.push(audio);
        self.clock.push(mark - space)
    }

    /// Mean offset of the transitions, in symbol fractions (see `ClockRecovery::jitter`).
    pub fn jitter(&self) -> f32 {
        self.clock.jitter()
    }

    /// Symbol rate measured relative to the nominal one (1.0 = exact).
    pub fn clock_ratio(&self, audio_rate: f64, baud: f64) -> f64 {
        audio_rate / baud / self.clock.samples_per_symbol()
    }
}

/// Hamming-window band-pass between `low` and `high` (in fractions of the sample rate),
/// gain 1 at the band center.
fn bandpass(low: f64, high: f64, taps: usize) -> Vec<f32> {
    let mid = (taps - 1) as f64 / 2.0;
    let sinc = |x: f64| {
        if x == 0.0 {
            1.0
        } else {
            (PI * x).sin() / (PI * x)
        }
    };
    let mut h: Vec<f64> = (0..taps)
        .map(|n| {
            let t = n as f64 - mid;
            let ideal = 2.0 * high * sinc(2.0 * high * t) - 2.0 * low * sinc(2.0 * low * t);
            let window = 0.54 - 0.46 * (TAU * n as f64 / (taps - 1).max(1) as f64).cos();
            ideal * window
        })
        .collect();
    let centre = PI * (low + high);
    let (re, im) = h.iter().enumerate().fold((0.0, 0.0), |(re, im), (n, v)| {
        let a = centre * (n as f64 - mid);
        (re + v * a.cos(), im + v * a.sin())
    });
    let gain = re.hypot(im).max(1e-12);
    h.iter_mut().for_each(|v| *v /= gain);
    h.into_iter().map(|v| v as f32).collect()
}

/// Root raised cosine, `span` symbols, normalized to unity gain at DC.
fn root_raised_cosine(sps: f64, span: f64, beta: f64) -> Vec<f32> {
    let taps = ((span * sps).round() as usize).max(1) | 1;
    let mid = (taps - 1) as f64 / 2.0;
    let h: Vec<f64> = (0..taps)
        .map(|n| {
            let t = (n as f64 - mid) / sps;
            if t.abs() < 1e-9 {
                1.0 - beta + 4.0 * beta / PI
            } else if (t.abs() - 1.0 / (4.0 * beta)).abs() < 1e-9 {
                beta / 2f64.sqrt()
                    * ((1.0 + 2.0 / PI) * (PI / (4.0 * beta)).sin()
                        + (1.0 - 2.0 / PI) * (PI / (4.0 * beta)).cos())
            } else {
                ((PI * t * (1.0 - beta)).sin() + 4.0 * beta * t * (PI * t * (1.0 + beta)).cos())
                    / (PI * t * (1.0 - (4.0 * beta * t).powi(2)))
            }
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.into_iter().map(|v| (v / sum) as f32).collect()
}

/// An AFSK channel on FM: channel filter, discriminator and [`AfskDemod`].
pub struct AfskChannel {
    ddc: Ddc,
    fm: FmDemod,
    demod: AfskDemod,
    iq: Vec<Cf32>,
}

impl AfskChannel {
    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
    ) -> Result<AfskChannel, ChannelError> {
        if !(bandwidth_hz.is_finite() && bandwidth_hz >= MIN_BANDWIDTH_HZ) {
            return Err(ChannelError::new(format!(
                "the AFSK channel must be at least {:.0} kHz wide",
                MIN_BANDWIDTH_HZ / 1e3
            )));
        }
        if offset_hz.abs() + bandwidth_hz / 2.0 >= sample_rate / 2.0 {
            return Err(ChannelError::new(format!(
                "the channel at {:+.0} Hz from the center ({:.0} Hz wide) is outside ±{:.0} Hz",
                offset_hz,
                bandwidth_hz,
                sample_rate / 2.0
            )));
        }
        let ddc = Ddc::new(sample_rate, offset_hz, bandwidth_hz, MIN_AUDIO_RATE);
        let rate = ddc.out_rate();
        if rate / AFSK_BAUD < 4.0 || rate < 2.5 * AFSK_SPACE_HZ {
            return Err(ChannelError::new(format!(
                "{:.0} kS/s are too few for 1200 baud AFSK",
                sample_rate / 1e3
            )));
        }
        Ok(AfskChannel {
            fm: FmDemod::new(rate, FM_SCALE_HZ),
            demod: AfskDemod::new(rate, AFSK_BAUD),
            ddc,
            iq: Vec::new(),
        })
    }

    /// Sample rate of the demodulated audio.
    pub fn audio_rate(&self) -> f64 {
        self.ddc.out_rate()
    }

    /// Processes a wideband block and delivers the symbols, one at a time.
    pub fn process(&mut self, input: &[Cf32], mut on_symbol: impl FnMut(f32)) {
        self.iq.clear();
        self.ddc.process(input, &mut self.iq);
        for x in &self.iq {
            let audio = self.fm.process(*x);
            if let Some(symbol) = self.demod.push(audio) {
                on_symbol(symbol);
            }
        }
    }

    pub fn jitter(&self) -> f32 {
        self.demod.jitter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// AFSK audio of a symbol sequence (true = mark), with continuous phase.
    fn audio(symbols: &[bool], rate: f64, baud: f64) -> Vec<f32> {
        let mut phase = 0.0f64;
        let total = (symbols.len() as f64 * rate / baud) as usize;
        (0..total)
            .map(|n| {
                let k = ((n as f64 * baud / rate) as usize).min(symbols.len() - 1);
                let f = if symbols[k] {
                    AFSK_MARK_HZ
                } else {
                    AFSK_SPACE_HZ
                };
                phase = (phase + TAU * f / rate) % TAU;
                phase.sin() as f32
            })
            .collect()
    }

    fn pattern(n: usize) -> Vec<bool> {
        let mut state = 0x1234_5678u32;
        (0..n)
            .map(|i| {
                if i < 32 {
                    return i % 2 == 0;
                }
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                state & 1 == 1
            })
            .collect()
    }

    /// Searches the expected sequence inside the received symbols (regardless of sign) and
    /// counts the errors after lock. The last symbols stay in the filters (about 7 symbols
    /// of delay) and are not counted.
    fn errors_after(want: &[bool], got: &[bool], skip: usize) -> usize {
        let want = &want[skip..want.len() - 16];
        let count = |invert: bool| {
            (0..=got.len() - want.len())
                .map(|shift| {
                    want.iter()
                        .zip(&got[shift..])
                        .filter(|(a, b)| (**a == **b) == invert)
                        .count()
                })
                .min()
                .unwrap()
        };
        count(true).min(count(false))
    }

    #[test]
    fn recovers_symbols_at_common_audio_rates() {
        let symbols = pattern(800);
        for rate in [48_000.0, 50_000.0, 48_762.0] {
            let mut demod = AfskDemod::new(rate, AFSK_BAUD);
            let got: Vec<bool> = audio(&symbols, rate, AFSK_BAUD)
                .into_iter()
                .filter_map(|x| demod.push(x))
                .map(|s| s > 0.0)
                .collect();
            assert!(
                got.len().abs_diff(symbols.len()) <= 2,
                "{rate}: {}",
                got.len()
            );
            assert_eq!(errors_after(&symbols, &got, 24), 0, "{rate}");
        }
    }

    #[test]
    fn tolerates_a_clock_error_of_half_a_percent() {
        let symbols = pattern(3000);
        let rate = 48_000.0;
        let mut demod = AfskDemod::new(rate, AFSK_BAUD);
        let got: Vec<bool> = audio(&symbols, rate, AFSK_BAUD * 1.005)
            .into_iter()
            .filter_map(|x| demod.push(x))
            .map(|s| s > 0.0)
            .collect();
        assert_eq!(errors_after(&symbols, &got, 24), 0);
        let ratio = demod.clock_ratio(rate, AFSK_BAUD);
        assert!((ratio - 1.005).abs() < 0.003, "{ratio}");
    }

    #[test]
    fn channel_rejects_bad_parameters() {
        assert!(AfskChannel::new(250_000.0, 0.0, 4_000.0).is_err());
        assert!(AfskChannel::new(250_000.0, 120_000.0, 16_000.0).is_err());
        assert!(AfskChannel::new(250_000.0, -50_000.0, 16_000.0).is_ok());
    }
}
