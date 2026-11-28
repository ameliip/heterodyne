//! Synthesis of IQ samples from a [`Scenario`].

use std::f64::consts::{PI, TAU};

use heterodyne_core::Cf32;
use heterodyne_core::units::{db_to_amplitude, db_to_power};

use crate::acars::{MskAudio, acars_bits};
use crate::adsb::mode_s_chips;
use crate::aprs::{APRS_BAUD, APRS_MARK_HZ, APRS_SPACE_HZ};
use crate::dmr::DmrWave;
use crate::flex::flex_frame_symbols;
use crate::rng::Rng;
use crate::scenario::{
    CTCSS_DEFAULT_LEVEL, FskParams, ImpulseNoise, Modulation, Scenario, ScenarioError, Signal,
    acars_bursts, flex_mode, flex_signal_frames, mode_s_frames, ook_timeline,
};
use crate::tetra::TetraWave;

/// Samples produced for each call to the sink.
pub const BLOCK_SIZE: usize = 65_536;

/// Duration of the attack and release ramp of burst signals, to avoid splatter.
const RAMP_S: f64 = 0.002;
/// Raised-cosine ramps of the keyed tones.
const KEYING_RAMP_S: f64 = 0.005;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenStats {
    pub total_samples: u64,
    /// Maximum of |I| and |Q| over the whole file: above 1.0 an integer format clips.
    pub peak_amplitude: f32,
}

struct SignalState<'a> {
    signal: &'a Signal,
    amplitude: f64,
    start: u64,
    end: u64,
    ramp: u64,
    /// Instantaneous carrier phase in radians.
    phase: f64,
    /// Radians per sample corresponding to 1 Hz.
    rad_per_hz: f64,
    tone_phase: Vec<f64>,
    tone_step: Vec<f64>,
    /// Keying of the tones, `[on, off]` in seconds.
    keying: Option<[f64; 2]>,
    /// NFM sub-audio tone: phase, step in radians per sample, deviation in Hz.
    ctcss: Option<(f64, f64, f64)>,
    /// AFSK tone phase in radians (APRS only).
    afsk_phase: f64,
    /// Bits of a digital signal, modulator parameters and symbols per sample.
    bits: Vec<bool>,
    fsk: Option<FskParams>,
    symbols_per_sample: f64,
    /// Mode S messages: half-microsecond chips with pulse of each, and spacing in µs.
    chips: Vec<Vec<bool>>,
    interval_us: f64,
    /// Duration of one sample in µs.
    sample_us: f64,
    /// ACARS bursts: start in seconds from the beginning of the signal, duration and MSK audio.
    acars: Vec<(f64, f64, MskAudio)>,
    /// First ACARS burst not finished yet.
    acars_next: usize,
    /// FLEX symbols: end instant (from the beginning of the signal, in seconds) and frequency
    /// offset in Hz; the first not finished yet.
    flex: Vec<(f64, f64)>,
    flex_next: usize,
    /// Carrier-on intervals of an OOK signal (in seconds from the beginning of the signal)
    /// and the first not finished yet.
    ook: Vec<(f64, f64)>,
    ook_next: usize,
    /// Carrier and frequency of a DMR signal.
    dmr: Option<DmrWave>,
    /// Complex envelope of a TETRA signal, with the offset relative to the main carrier:
    /// (0.0, wave) for the main carrier, plus the traffic carriers of multi-carrier
    /// trunking.
    tetra: Vec<(f64, TetraWave)>,
    sample_rate: f64,
}

impl<'a> SignalState<'a> {
    fn new(signal: &'a Signal, sc: &Scenario, total: u64) -> Self {
        let (start, end) = signal.sample_range(sc.sample_rate, total);
        let rad_per_hz = TAU / sc.sample_rate;
        let whole_file = start == 0 && end == total;
        let pulsed = matches!(signal.modulation, Modulation::Adsb { .. });
        let pulsed = pulsed
            || matches!(
                signal.modulation,
                Modulation::Acars { .. } | Modulation::Ook { .. } | Modulation::Tetra { .. }
            );
        let ramp = if whole_file || pulsed {
            0
        } else {
            ((RAMP_S * sc.sample_rate) as u64).min((end - start) / 2)
        };
        let tones = signal.modulation.tones_hz();
        SignalState {
            signal,
            amplitude: db_to_amplitude(signal.level_dbfs),
            start,
            end,
            ramp,
            phase: 0.0,
            rad_per_hz,
            tone_phase: vec![0.0; tones.len()],
            tone_step: tones.iter().map(|f| f * rad_per_hz).collect(),
            keying: match signal.modulation {
                Modulation::Am {
                    keying_s: Some(k), ..
                }
                | Modulation::Nfm {
                    keying_s: Some(k), ..
                } => Some(k),
                _ => None,
            },
            ctcss: match signal.modulation {
                Modulation::Nfm {
                    deviation_hz,
                    ctcss_hz: Some(hz),
                    ctcss_level,
                    ..
                } => Some((
                    0.0,
                    hz * rad_per_hz,
                    deviation_hz * ctcss_level.unwrap_or(CTCSS_DEFAULT_LEVEL),
                )),
                _ => None,
            },
            afsk_phase: 0.0,
            bits: signal.modulation.bits(),
            fsk: signal.modulation.fsk_params(),
            symbols_per_sample: match (signal.modulation.fsk_params(), &signal.modulation) {
                (Some(p), _) => p.baud / sc.sample_rate,
                (None, Modulation::Aprs { .. }) => APRS_BAUD / sc.sample_rate,
                _ => 0.0,
            },
            chips: mode_s_frames(&signal.modulation)
                .iter()
                .map(|f| mode_s_chips(&f.sent))
                .collect(),
            interval_us: match signal.modulation {
                Modulation::Adsb { interval_s, .. } => interval_s * 1e6,
                _ => 0.0,
            },
            sample_us: 1e6 / sc.sample_rate,
            acars: acars_audio(&signal.modulation),
            acars_next: 0,
            flex: flex_symbols(&signal.modulation),
            flex_next: 0,
            ook: ook_timeline(&signal.modulation).0,
            ook_next: 0,
            dmr: dmr_wave(&signal.modulation),
            tetra: {
                let ppm = match signal.modulation {
                    Modulation::Tetra { clock_ppm, .. } => clock_ppm,
                    _ => 0.0,
                };
                crate::scenario::tetra_trunk_carriers(&signal.modulation)
                    .map(|carriers| {
                        carriers
                            .into_iter()
                            .map(|(rel, tx)| (rel, TetraWave::new(&tx, ppm)))
                            .collect()
                    })
                    .unwrap_or_else(|| {
                        crate::scenario::tetra_signal_tx(&signal.modulation)
                            .map(|tx| vec![(0.0, TetraWave::new(&tx, ppm))])
                            .unwrap_or_default()
                    })
            },
            sample_rate: sc.sample_rate,
        }
    }

    /// Integral of the FLEX frequency offset over `[t0, t1)` from the beginning of the
    /// signal, in cycles: the phase stays exact even when a symbol changes mid-sample.
    fn flex_cycles(&mut self, t0: f64, t1: f64) -> f64 {
        let mut cycles = 0.0;
        let mut a = t0;
        while a < t1 {
            let Some(&(end, shift)) = self.flex.get(self.flex_next) else {
                break;
            };
            let b = end.min(t1);
            if b > a {
                cycles += shift * (b - a);
                a = b;
            }
            if end <= t1 {
                self.flex_next += 1;
            }
        }
        cycles
    }

    /// ACARS signal amplitude at instant `t` from the beginning of the signal: carrier with
    /// the MSK audio in AM during a burst (with the ramps at the edges), nothing outside.
    fn acars_gain(&mut self, t: f64, depth: f64) -> f64 {
        while self
            .acars
            .get(self.acars_next)
            .is_some_and(|(start, len, _)| t >= start + len)
        {
            self.acars_next += 1;
        }
        let Some((start, len, audio)) = self.acars.get(self.acars_next) else {
            return 0.0;
        };
        let into = t - start;
        if into < 0.0 {
            return 0.0;
        }
        let edge = into.min(len - into);
        let ramp = if edge >= RAMP_S {
            1.0
        } else {
            0.5 - 0.5 * (PI * edge / RAMP_S).cos()
        };
        ramp * (1.0 + depth * audio.at(into))
    }

    /// Fraction of the interval `[t0, t1)` (seconds from the beginning of the signal) with the
    /// OOK carrier on: the edges also fall mid-sample.
    fn ook_coverage(&mut self, t0: f64, t1: f64) -> f64 {
        while self
            .ook
            .get(self.ook_next)
            .is_some_and(|(_, end)| *end <= t0)
        {
            self.ook_next += 1;
        }
        let mut on = 0.0;
        for &(a, b) in &self.ook[self.ook_next..] {
            if a >= t1 {
                break;
            }
            on += b.min(t1) - a.max(t0);
        }
        on / (t1 - t0)
    }

    /// Fraction of sample `n` covered by Mode S pulses.
    fn pulse_coverage(&self, n: u64) -> f64 {
        let t0 = (n - self.start) as f64 * self.sample_us;
        let t1 = t0 + self.sample_us;
        let first = (t0 / self.interval_us).floor() as usize;
        let last = (t1 / self.interval_us).floor() as usize;
        let mut on = 0.0;
        for k in first..=last.min(self.chips.len().saturating_sub(1)) {
            let chips = &self.chips[k];
            let base = k as f64 * self.interval_us;
            let (a, b) = (t0 - base, t1 - base);
            let mut t = a.max(0.0);
            while t < b {
                let chip = (t * 2.0).floor();
                let next = ((chip + 1.0) / 2.0).min(b);
                if (chip as usize) < chips.len() && chips[chip as usize] {
                    on += next - t;
                }
                t = next;
            }
        }
        on / self.sample_us
    }

    /// Raised-cosine envelope at the burst edges.
    fn envelope(&self, n: u64) -> f64 {
        let from_edge = (n - self.start).min(self.end - 1 - n);
        if from_edge >= self.ramp {
            1.0
        } else {
            0.5 - 0.5 * (PI * (from_edge as f64 + 0.5) / self.ramp as f64).cos()
        }
    }

    /// Normalized modulating signal in [-1, 1]; advances the tone phases.
    fn modulating(&mut self, n: u64) -> f64 {
        let mut m = 0.0;
        for (ph, step) in self.tone_phase.iter_mut().zip(&self.tone_step) {
            m += ph.sin();
            *ph = (*ph + step) % TAU;
        }
        let gate = match self.keying {
            Some(k) => keying_gate(k, (n - self.start) as f64 / self.sample_rate),
            None => 1.0,
        };
        gate * m / self.tone_phase.len().max(1) as f64
    }

    fn add_to(&mut self, block: &mut [Cf32], block_start: u64) {
        let lo = self.start.max(block_start);
        let hi = self.end.min(block_start + block.len() as u64);
        if !self.tetra.is_empty() {
            // Linear modulation: the complex envelope is multiplied by the carrier, one
            // for each carrier of the signal (the main one plus the traffic carriers).
            for n in lo..hi {
                let t = (n - self.start) as f64 / self.sample_rate;
                let a = self.amplitude * self.envelope(n);
                let out = &mut block[(n - block_start) as usize];
                for (rel, wave) in &self.tetra {
                    let (re, im) = wave.at(t);
                    let ph =
                        (n - self.start) as f64 * (self.signal.offset_hz + rel) * self.rad_per_hz;
                    let (sin, cos) = ph.sin_cos();
                    out.re += (a * (re * cos - im * sin)) as f32;
                    out.im += (a * (re * sin + im * cos)) as f32;
                }
            }
            return;
        }
        for n in lo..hi {
            // `gain` scales the amplitude, `freq` is the instantaneous frequency in Hz.
            let (gain, freq) = if let Some(p) = self.fsk {
                let symbol = ((n - self.start) as f64 * self.symbols_per_sample) as usize;
                let high = self.bits[symbol.min(self.bits.len() - 1)] != p.invert;
                let shift = if high {
                    p.deviation_hz
                } else {
                    -p.deviation_hz
                };
                (1.0, self.signal.offset_hz + shift)
            } else {
                match self.signal.modulation {
                    Modulation::Carrier => (1.0, self.signal.offset_hz),
                    Modulation::Am { depth, .. } => {
                        (1.0 + depth * self.modulating(n), self.signal.offset_hz)
                    }
                    Modulation::Nfm { deviation_hz, .. } => {
                        let mut freq = self.signal.offset_hz + deviation_hz * self.modulating(n);
                        if let Some((phase, step, deviation)) = &mut self.ctcss {
                            freq += *deviation * phase.sin();
                            *phase = (*phase + *step) % TAU;
                        }
                        (1.0, freq)
                    }
                    Modulation::Adsb { .. } => (self.pulse_coverage(n), self.signal.offset_hz),
                    Modulation::Aprs { deviation_hz, .. } => {
                        // The audio is a phase-continuous tone that switches from 1200 to 2200 Hz
                        // at every symbol change; FM turns it into instantaneous frequency.
                        let symbol = ((n - self.start) as f64 * self.symbols_per_sample) as usize;
                        let mark = self.bits[symbol.min(self.bits.len() - 1)];
                        let tone = if mark { APRS_MARK_HZ } else { APRS_SPACE_HZ };
                        self.afsk_phase = (self.afsk_phase + tone * self.rad_per_hz) % TAU;
                        (
                            1.0,
                            self.signal.offset_hz + deviation_hz * self.afsk_phase.sin(),
                        )
                    }
                    Modulation::Acars { depth, .. } => {
                        let t = (n - self.start) as f64 / self.sample_rate;
                        (self.acars_gain(t, depth), self.signal.offset_hz)
                    }
                    Modulation::Flex { .. } => {
                        let t0 = (n - self.start) as f64 / self.sample_rate;
                        let t1 = t0 + 1.0 / self.sample_rate;
                        let shift = self.flex_cycles(t0, t1) * self.sample_rate;
                        (1.0, self.signal.offset_hz + shift)
                    }
                    Modulation::Ook { .. } => {
                        let t0 = (n - self.start) as f64 / self.sample_rate;
                        let t1 = t0 + 1.0 / self.sample_rate;
                        (self.ook_coverage(t0, t1), self.signal.offset_hz)
                    }
                    Modulation::Dmr { .. } => {
                        // Frequency at mid-sample: the filter makes it slow compared with the
                        // sampling (at least 6 samples per symbol).
                        let t = ((n - self.start) as f64 + 0.5) / self.sample_rate;
                        let wave = self.dmr.as_mut().expect("prepared in new");
                        let (gain, shift) = wave.at(t);
                        (gain, self.signal.offset_hz + shift)
                    }
                    Modulation::Tetra { .. } => unreachable!("handled above"),
                    Modulation::Fsk { .. }
                    | Modulation::Pocsag { .. }
                    | Modulation::Edacs { .. }
                    | Modulation::ProVoice { .. } => {
                        unreachable!("the digital modulations have FSK parameters")
                    }
                }
            };
            let a = self.amplitude * gain * self.envelope(n);
            let (sin, cos) = self.phase.sin_cos();
            let out = &mut block[(n - block_start) as usize];
            out.re += (a * cos) as f32;
            out.im += (a * sin) as f32;
            self.phase = (self.phase + freq * self.rad_per_hz) % TAU;
        }
    }
}

/// Impulsive noise: Poisson arrivals, constant amplitude and random phase within each impulse.
/// It has its own generator, so the Gaussian noise of the scenario does not change.
struct Impulses {
    rng: Rng,
    amplitude: f32,
    width: u64,
    /// Mean spacing in samples.
    mean_gap: f64,
    /// Start of the next impulse, in samples from the beginning of the file.
    next: u64,
    phase: f32,
}

impl Impulses {
    fn new(imp: &ImpulseNoise, sample_rate: f64, seed: u64) -> Self {
        let mut rng = Rng::new(seed ^ 0x1A9_0153_5E00_0000);
        let mean_gap = sample_rate / imp.rate_hz;
        let next = (-rng.uniform().ln() * mean_gap) as u64;
        let phase = (TAU * rng.uniform()) as f32;
        Impulses {
            rng,
            amplitude: db_to_amplitude(imp.level_dbfs) as f32,
            width: ((imp.width_us * 1e-6 * sample_rate).round() as u64).max(1),
            mean_gap,
            next,
            phase,
        }
    }

    fn add_to(&mut self, block: &mut [Cf32], block_start: u64) {
        let block_end = block_start + block.len() as u64;
        while self.next < block_end {
            let impulse = Cf32::from_polar(self.amplitude, self.phase);
            let from = self.next.max(block_start);
            let to = (self.next + self.width).min(block_end);
            for n in from..to {
                block[(n - block_start) as usize] += impulse;
            }
            if self.next + self.width > block_end {
                // It continues in the next block.
                return;
            }
            self.next += self.width + (-self.rng.uniform().ln() * self.mean_gap) as u64;
            self.phase = (TAU * self.rng.uniform()) as f32;
        }
    }
}

/// Waveform of a `dmr` signal.
fn dmr_wave(modulation: &Modulation) -> Option<DmrWave> {
    let Modulation::Dmr {
        deviation_hz,
        clock_ppm,
        ..
    } = modulation
    else {
        return None;
    };
    let tx = crate::scenario::dmr_signal_tx(modulation).ok()?;
    Some(DmrWave::new(&tx, *deviation_hz, *clock_ppm))
}

/// Symbols of all frames of a `flex` signal: end instant and offset in Hz.
fn flex_symbols(modulation: &Modulation) -> Vec<(f64, f64)> {
    let (
        Some(mode),
        Modulation::Flex {
            deviation_hz,
            clock_ppm,
            ..
        },
    ) = (flex_mode(modulation), modulation)
    else {
        return Vec::new();
    };
    let ratio = 1.0 + clock_ppm * 1e-6;
    let mut t = 0.0;
    let mut out = Vec::new();
    for frame in flex_signal_frames(modulation) {
        for (baud, level) in flex_frame_symbols(mode, &frame) {
            t += 1.0 / (baud * ratio);
            out.push((t, f64::from(level) / 3.0 * deviation_hz));
        }
    }
    out
}

/// MSK audio of each burst of an `acars` signal, with the errors given in the scenario.
fn acars_audio(modulation: &Modulation) -> Vec<(f64, f64, MskAudio)> {
    let Modulation::Acars {
        prekey_bits,
        clock_ppm,
        messages,
        errors,
        ..
    } = modulation
    else {
        return Vec::new();
    };
    let ratio = 1.0 + clock_ppm * 1e-6;
    acars_bursts(modulation)
        .into_iter()
        .zip(messages.iter().enumerate())
        .map(|((start, len), (i, m))| {
            let flips: Vec<_> = errors
                .iter()
                .filter(|e| e.message == i)
                .map(|e| (e.byte, e.bit))
                .collect();
            let bits = acars_bits(m, *prekey_bits, &flips);
            (start, len, MskAudio::new(&bits, ratio))
        })
        .collect()
}

/// Generates the scenario in blocks of [`BLOCK_SIZE`] samples, passing each block to `sink`.
pub fn generate<E>(
    sc: &Scenario,
    mut sink: impl FnMut(&[Cf32]) -> Result<(), E>,
) -> Result<GenStats, E>
where
    E: From<ScenarioError>,
{
    sc.validate()?;
    let total = sc.total_samples();
    let mut states: Vec<_> = sc
        .signals
        .iter()
        .map(|s| SignalState::new(s, sc, total))
        .collect();
    // Complex noise: the total power splits equally between I and Q.
    let noise_sigma = sc.noise_dbfs.map(|db| (db_to_power(db) / 2.0).sqrt());
    let mut rng = Rng::new(sc.seed);
    let mut impulses = sc
        .impulse_noise
        .map(|imp| Impulses::new(&imp, sc.sample_rate, sc.seed));

    let mut block = vec![Cf32::default(); BLOCK_SIZE];
    let mut peak = 0f32;
    let mut done = 0u64;
    while done < total {
        let len = BLOCK_SIZE.min((total - done) as usize);
        let block = &mut block[..len];
        match noise_sigma {
            Some(sigma) => {
                for s in block.iter_mut() {
                    *s = Cf32::new(
                        (sigma * rng.gaussian()) as f32,
                        (sigma * rng.gaussian()) as f32,
                    );
                }
            }
            None => block.fill(Cf32::default()),
        }
        for st in &mut states {
            st.add_to(block, done);
        }
        if let Some(imp) = &mut impulses {
            imp.add_to(block, done);
        }
        for s in block.iter() {
            peak = peak.max(s.re.abs()).max(s.im.abs());
        }
        sink(block)?;
        done += len as u64;
    }
    Ok(GenStats {
        total_samples: total,
        peak_amplitude: peak,
    })
}

/// Gain of keyed tones at `t` seconds from the start of the signal: 1 during the first
/// `on` seconds of every `on + off`, 0 in the rest, with raised-cosine ramps inside `on`.
pub(crate) fn keying_gate([on, off]: [f64; 2], t: f64) -> f64 {
    let tau = t % (on + off);
    if tau >= on {
        return 0.0;
    }
    let edge = tau.min(on - tau);
    if edge >= KEYING_RAMP_S {
        1.0
    } else {
        0.5 - 0.5 * (std::f64::consts::PI * edge / KEYING_RAMP_S).cos()
    }
}
