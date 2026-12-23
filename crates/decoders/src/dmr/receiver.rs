//! Complete DMR receivers: from an IQ channel or discriminator audio to bursts.

use heterodyne_core::Cf32;
use heterodyne_dsp::ddc::Ddc;
use heterodyne_dsp::modem::{ChannelError, Fsk4Receiver};
use heterodyne_dsp::resample::Resampler;

use super::calls::{CallTracker, Event};
use super::decoder::{Burst, CsbkDiagnostic, DmrDecoder, Polarity, Stats};
use super::link::FRAME_SYMBOLS;
use super::voice::Vocoder;

/// Symbols per second.
pub const DMR_BAUD: f64 = 4800.0;
/// Deviation of the outer levels, in Hz (the inner ones are at a third).
pub const DMR_DEVIATION_HZ: f64 = 1944.0;
/// Default channel filter width: the 12.5 kHz channel.
pub const DEFAULT_BANDWIDTH_HZ: f64 = 12_500.0;
/// Modem working rate: 10 samples per symbol.
const WORK_RATE: f64 = 48_000.0;
/// Minimum samples per symbol.
const MIN_SAMPLES_PER_SYMBOL: f64 = 6.0;
/// Minimum power, relative to the one measured on the last sync, for the IQ signal to count
/// as present: 10 dB below.
const GATE_POWER: f32 = 0.1;
/// Mean audio amplitude, relative to the deviation measured on the last sync, within which
/// the signal counts as present: below it there is a silent pause, above it the noise of a
/// discriminator without carrier.
const GATE_AUDIO: (f32, f32) = (0.25, 2.5);
/// Pause after which the clock is searched from scratch: more than the 30 ms between two
/// bursts of a terminal, which the clock crosses without losing phase.
const RESTART_S: f64 = 0.05;
/// Symbols before the end of the sync (included) that are re-read when it is found: half a
/// burst, the sync and the CACH (12 + 49 + 5 + 24).
const RETIME_SYMBOLS: usize = 90;
/// Search of the sync instant around the modem one, in symbols.
const RETIME_SPAN: f64 = 0.75;
/// Symbols before the end of the sync needed to re-read in full the burst of one slot earlier
/// (288).
const LOOKBACK_SYMBOLS: usize = 288 + 90;
const RETIME_STEP: f64 = 0.05;

/// A burst with its instant: end of the sync, in seconds from the start of the stream.
#[derive(Debug, Clone, PartialEq)]
pub struct Received {
    pub at_s: f64,
    pub burst: Burst,
}

/// Modem and decoder, common to both receivers.
///
/// Between the bursts of a terminal the carrier is off, and between two transmissions the
/// signal is missing for a while: there the modem receives the centre of the levels instead
/// of noise, so the clock goes on without being pulled by random zero crossings (the levels
/// stay those of the last sync). After a pause longer than [`RESTART_S`] the clock is
/// searched from scratch.
struct Core {
    modem: Fsk4Receiver,
    decoder: DmrDecoder,
    rate: f64,
    /// Samples delivered to the modem.
    samples: u64,
    scratch: Vec<Burst>,
    calls: CallTracker,
    events: Vec<Event>,
    /// Signal level (power for IQ, amplitude around the centre for audio), averaged over about
    /// half a symbol, and its value at the last sync.
    level: f32,
    level_coef: f32,
    reference: Option<f32>,
    /// Consecutive samples without signal, and how many are needed to search the clock from
    /// scratch.
    absent: u64,
    restart_after: u64,
    /// The level is a power (IQ input).
    is_iq: bool,
    /// Output of the symbol filter (moving average one symbol long, like the one of the
    /// modem) over the last samples, to re-read the symbols before a sync with the right
    /// clock (see [`Core::retime`]).
    trail: Vec<f32>,
    trail_count: u64,
    average: Vec<f32>,
    average_sum: f64,
    average_pos: usize,
}

impl Core {
    fn new(rate: f64, polarity: Polarity, is_iq: bool) -> Self {
        Core {
            modem: {
                let mut modem = Fsk4Receiver::new(rate, &[DMR_BAUD]);
                modem.set_four_level_timing(true);
                modem
            },
            decoder: DmrDecoder::new(polarity),
            rate,
            samples: 0,
            scratch: Vec::new(),
            calls: CallTracker::default(),
            events: Vec::new(),
            level: 0.0,
            level_coef: (DMR_BAUD / (4.0 * rate)) as f32,
            reference: None,
            absent: 0,
            restart_after: (RESTART_S * rate) as u64,
            is_iq,
            trail: vec![0.0; ((LOOKBACK_SYMBOLS as f64 + 48.0) * rate / DMR_BAUD).ceil() as usize],
            trail_count: 0,
            average: vec![0.0; ((rate / DMR_BAUD).round() as usize).max(1)],
            average_sum: 0.0,
            average_pos: 0,
        }
    }

    /// Value of the symbol filter at instant `t` (in samples, interpolated), if it is still in
    /// memory.
    fn trail_at(&self, t: f64) -> Option<f32> {
        let newest = self.trail_count as f64 - 1.0;
        let oldest = self.trail_count as f64 - self.trail.len() as f64;
        if !(t >= oldest.max(0.0) && t <= newest) {
            return None;
        }
        let i = t.floor();
        let frac = (t - i) as f32;
        let n = self.trail.len();
        let a = self.trail[i as usize % n];
        let b = if frac > 0.0 {
            self.trail[(i as usize + 1) % n]
        } else {
            a
        };
        Some(a + frac * (b - a))
    }

    /// Re-reads the symbols that precede a sync just found (`pattern`: bit `k` = symbol `k`
    /// places before the last one, 1 for high frequency) with the right instant: the one in
    /// which the 23 symbols of the sync before the last one, all on the outer levels, line up
    /// best. The modem locks the clock only during the first burst of a transmission, so its
    /// first half, read earlier, would be sampled badly.
    fn retime(&mut self, pattern: u64) {
        let p = self.rate / DMR_BAUD;
        let now = self.trail_count as f64 - 1.0;
        let center = self.modem.offset_hz() as f32;
        let score = |t: f64| -> Option<f64> {
            let mut sum = 0.0;
            for k in 1..24 {
                let v = self.trail_at(t - k as f64 * p)? - center;
                sum += f64::from(if pattern >> k & 1 == 1 { v } else { -v });
            }
            Some(sum)
        };
        let steps = (RETIME_SPAN / RETIME_STEP).round() as i32;
        let mut best: Option<(f64, f64)> = None;
        let mut scores = Vec::with_capacity(2 * steps as usize + 1);
        for i in -steps..=steps {
            let t = now + f64::from(i) * RETIME_STEP * p;
            let sc = score(t);
            scores.push(sc);
            if let Some(v) = sc
                && best.is_none_or(|(_, b)| v > b)
            {
                best = Some((t, v));
            }
        }
        let Some((mut t, _)) = best else {
            return;
        };
        // Vertex of the parabola on the three points around the maximum.
        let i = ((t - now) / (RETIME_STEP * p)).round() as i32 + steps;
        if i > 0
            && (i as usize) + 1 < scores.len()
            && let (Some(a), Some(b), Some(c)) = (
                scores[i as usize - 1],
                scores[i as usize],
                scores[i as usize + 1],
            )
        {
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                t += (0.5 * (a - c) / den).clamp(-0.5, 0.5) * RETIME_STEP * p;
            }
        }
        let values: Vec<Option<f32>> = (0..RETIME_SYMBOLS)
            .map(|j| self.trail_at(t - j as f64 * p))
            .collect();
        self.decoder.retime(&values);
        // The first burst of a transmission, if its sync went by before the modem locked the
        // clock: one frame (repeater) or one slot earlier.
        for offset in [144u64, 288] {
            if !self.decoder.wants_lookback(offset) {
                continue;
            }
            let sync_end = t - offset as f64 * p;
            let frame: Option<Vec<f32>> = (0..FRAME_SYMBOLS)
                .map(|i| self.trail_at(sync_end + (i as f64 - 89.0) * p))
                .collect();
            if let Some(frame) = frame {
                self.decoder.lookback(offset, &frame, &mut self.scratch);
            }
        }
    }

    /// A sample of instantaneous frequency; `power` is the power of the IQ sample (absent for
    /// audio).
    #[inline]
    fn push(&mut self, hz: f32, power: Option<f32>, out: &mut Vec<Received>) {
        let center = self.modem.offset_hz() as f32;
        let level = power.unwrap_or((hz - center).abs());
        self.level += (level - self.level) * self.level_coef;
        let present = self.reference.is_none_or(|r| match power {
            Some(_) => self.level > GATE_POWER * r,
            None => self.level > GATE_AUDIO.0 * r && self.level < GATE_AUDIO.1 * r,
        });
        let hz = if present {
            if self.absent > self.restart_after {
                self.modem.restart();
                self.decoder.release_hold();
            }
            self.absent = 0;
            hz
        } else {
            self.absent += 1;
            center
        };
        self.average_sum += f64::from(hz) - f64::from(self.average[self.average_pos]);
        self.average[self.average_pos] = hz;
        self.average_pos = (self.average_pos + 1) % self.average.len();
        if self.average_pos == 0 {
            // Recompute on every round, to avoid accumulating rounding errors.
            self.average_sum = self.average.iter().map(|v| f64::from(*v)).sum();
        }
        let n = self.trail.len();
        self.trail[self.trail_count as usize % n] =
            (self.average_sum / self.average.len() as f64) as f32;
        self.trail_count += 1;
        let soft = self.modem.push_hz(hz);
        self.symbol(soft, out);
    }

    #[inline]
    fn symbol(&mut self, soft: Option<f32>, out: &mut Vec<Received>) {
        self.samples += 1;
        if soft.is_none() {
            return;
        }
        // The decoder measures the levels by itself on every sync: it receives the symbols in
        // Hz, without the modem normalisation, which during the search changes from one symbol
        // to the next.
        let symbol = self.modem.last_symbol_hz();
        self.decoder.push(symbol, self.samples, &mut self.scratch);
        if let Some(pattern) = self.decoder.take_training() {
            self.retime(pattern);
            self.modem.train(pattern, 24);
            self.modem.align(24);
            let deviation = self.modem.deviation_hz() as f32;
            self.decoder
                .set_measure(self.modem.offset_hz() as f32, deviation);
            // For audio the level is the amplitude around the centre: for four-level data
            // about two thirds of the deviation.
            self.reference = Some(if self.is_iq { self.level } else { deviation });
        }
        self.modem.set_hold(self.decoder.hold());
        self.drain(out);
    }

    fn drain(&mut self, out: &mut Vec<Received>) {
        let rate = self.rate;
        for (at, slc) in self.decoder.take_short_lcs() {
            self.calls
                .push_short_lc(at as f64 / rate, slc, &mut self.events);
        }
        for burst in self.scratch.drain(..) {
            let received = Received {
                at_s: burst.at as f64 / rate,
                burst,
            };
            self.calls.push(&received, &mut self.events);
            out.push(received);
        }
    }

    fn finish(&mut self, out: &mut Vec<Received>) {
        self.decoder.finish(&mut self.scratch);
        self.drain(out);
        self.calls.finish(&mut self.events);
    }
}

/// DMR channel from an IQ band: channel filter, 4FSK modem, burst decoder.
pub struct DmrReceiver {
    ddc: Ddc,
    core: Core,
    iq: Vec<Cf32>,
    /// Previous sample and Hz per radian, for the discriminator.
    prev: Cf32,
    hz_per_rad: f32,
}

impl DmrReceiver {
    pub fn standard(sample_rate: f64, offset_hz: f64) -> Result<Self, ChannelError> {
        Self::new(sample_rate, offset_hz, DEFAULT_BANDWIDTH_HZ, Polarity::Auto)
    }

    pub fn new(
        sample_rate: f64,
        offset_hz: f64,
        bandwidth_hz: f64,
        polarity: Polarity,
    ) -> Result<Self, ChannelError> {
        if !(bandwidth_hz.is_finite() && bandwidth_hz >= 2.0 * DMR_DEVIATION_HZ + DMR_BAUD / 2.0) {
            return Err(ChannelError::new(
                "the DMR channel must be at least 6.3 kHz wide",
            ));
        }
        if offset_hz.abs() + bandwidth_hz / 2.0 >= sample_rate / 2.0 {
            return Err(ChannelError::new(format!(
                "the channel at {:+.0} Hz (width {:.0} Hz) is outside the ±{:.0} Hz band",
                offset_hz,
                bandwidth_hz,
                sample_rate / 2.0
            )));
        }
        let ddc = Ddc::new(sample_rate, offset_hz, bandwidth_hz, WORK_RATE);
        if ddc.out_rate() < MIN_SAMPLES_PER_SYMBOL * DMR_BAUD {
            return Err(ChannelError::new(format!(
                "{:.0} kS/s are too few for DMR: at least {:.1} kS/s are needed",
                sample_rate / 1e3,
                MIN_SAMPLES_PER_SYMBOL * DMR_BAUD / 1e3
            )));
        }
        Ok(DmrReceiver {
            core: Core::new(ddc.out_rate(), polarity, true),
            hz_per_rad: (ddc.out_rate() / std::f64::consts::TAU) as f32,
            ddc,
            iq: Vec::new(),
            prev: Cf32::new(1.0, 0.0),
        })
    }

    /// Processes a wideband block; the decided bursts go to `out`.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Received>) {
        self.iq.clear();
        self.ddc.process(input, &mut self.iq);
        for x in &self.iq {
            let d = *x * self.prev.conj();
            self.prev = *x;
            let hz = d.im.atan2(d.re) * self.hz_per_rad;
            self.core.push(hz, Some(x.norm_sqr()), out);
        }
    }

    /// End of stream: the bursts pending the polarity choice come out.
    pub fn finish(&mut self, out: &mut Vec<Received>) {
        self.core.finish(out);
    }

    pub fn stats(&self) -> Stats {
        self.core.decoder.stats()
    }

    /// Level 2 events completed so far (calls, CSBK, Short LC).
    pub fn take_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.core.events)
    }

    /// Supplies the system id from C_SYS_Parms as an additional CSBK CRC mask.
    pub fn set_csbk_system_id(&mut self, system_id: Option<u16>) {
        self.core.decoder.set_csbk_system_id(system_id);
    }

    /// CSBK CRC diagnostics and auto-learned mask notices since the last call.
    pub fn take_csbk_diagnostics(&mut self) -> Vec<CsbkDiagnostic> {
        self.core.decoder.take_csbk_diagnostics()
    }

    /// CSBK CRC mask learned automatically in this session, if any.
    pub fn csbk_learned_mask(&self) -> Option<u16> {
        self.core.decoder.csbk_learned_mask()
    }

    /// Polarity chosen, if already chosen.
    pub fn inverted(&self) -> Option<bool> {
        self.core.decoder.inverted()
    }

    /// Installs an optional AMBE+2 vocoder; `None` leaves the signalling-only state.
    pub fn set_vocoder(&mut self, vocoder: Option<Box<dyn Vocoder>>) {
        self.core.calls.set_vocoder(vocoder);
    }

    pub fn has_vocoder(&self) -> bool {
        self.core.calls.has_vocoder()
    }

    /// Takes the PCM decoded since the last call, for live playback.
    pub fn take_pcm(&mut self) -> Vec<f32> {
        self.core.calls.take_pcm()
    }

    /// Takes the PCM decoded since the last call, one buffer per slot (index 0 = slot 1,
    /// 1 = slot 2, 2 = no slot).
    pub fn take_pcm_slots(&mut self) -> [Vec<f32>; 3] {
        self.core.calls.take_pcm_slots()
    }

    /// Takes the PCM decoded since the last call for one timeslot (1 or 2).
    pub fn take_pcm_timeslot(&mut self, timeslot: u8) -> Vec<f32> {
        self.core.calls.take_pcm_timeslot(timeslot)
    }
}

/// DMR from the audio of an FM discriminator (scanner and SDR program recordings), at any
/// sample rate: the audio is brought to 48 kHz. Offset and deviation of the bursts are in the
/// audio unit (full scale 1).
pub struct DmrAudioReceiver {
    resampler: Option<Resampler>,
    core: Core,
    buf: Vec<f32>,
    /// Input audio rate.
    in_rate: f64,
}

impl DmrAudioReceiver {
    pub fn new(audio_rate: f64, polarity: Polarity) -> Result<Self, ChannelError> {
        if !(audio_rate.is_finite() && audio_rate >= 8000.0) {
            return Err(ChannelError::new(
                "discriminator audio must be sampled at 8 kHz or more",
            ));
        }
        let resampler = (audio_rate != WORK_RATE).then(|| Resampler::new(audio_rate, WORK_RATE));
        Ok(DmrAudioReceiver {
            resampler,
            core: Core::new(WORK_RATE, polarity, false),
            buf: Vec::new(),
            in_rate: audio_rate,
        })
    }

    /// Processes an audio block; the decided bursts go to `out`.
    pub fn process(&mut self, audio: &[f32], out: &mut Vec<Received>) {
        let input = match &mut self.resampler {
            Some(r) => {
                self.buf.clear();
                r.process(audio, &mut self.buf);
                &self.buf[..]
            }
            None => audio,
        };
        for &x in input {
            self.core.push(x, None, out);
        }
    }

    pub fn finish(&mut self, out: &mut Vec<Received>) {
        self.core.finish(out);
    }

    pub fn stats(&self) -> Stats {
        self.core.decoder.stats()
    }

    /// Level 2 events completed so far (calls, CSBK, Short LC).
    pub fn take_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.core.events)
    }

    /// Supplies the system id from C_SYS_Parms as an additional CSBK CRC mask.
    pub fn set_csbk_system_id(&mut self, system_id: Option<u16>) {
        self.core.decoder.set_csbk_system_id(system_id);
    }

    /// CSBK CRC diagnostics and auto-learned mask notices since the last call.
    pub fn take_csbk_diagnostics(&mut self) -> Vec<CsbkDiagnostic> {
        self.core.decoder.take_csbk_diagnostics()
    }

    /// CSBK CRC mask learned automatically in this session, if any.
    pub fn csbk_learned_mask(&self) -> Option<u16> {
        self.core.decoder.csbk_learned_mask()
    }

    pub fn inverted(&self) -> Option<bool> {
        self.core.decoder.inverted()
    }

    /// Input audio rate.
    pub fn audio_rate(&self) -> f64 {
        self.in_rate
    }

    /// Installs an optional AMBE+2 vocoder; `None` leaves the default signalling-only state.
    pub fn set_vocoder(&mut self, vocoder: Option<Box<dyn Vocoder>>) {
        self.core.calls.set_vocoder(vocoder);
    }

    pub fn has_vocoder(&self) -> bool {
        self.core.calls.has_vocoder()
    }

    /// Takes the PCM decoded since the last call, for live playback.
    pub fn take_pcm(&mut self) -> Vec<f32> {
        self.core.calls.take_pcm()
    }

    /// Takes the PCM decoded since the last call, one buffer per slot (index 0 = slot 1,
    /// 1 = slot 2, 2 = no slot).
    pub fn take_pcm_slots(&mut self) -> [Vec<f32>; 3] {
        self.core.calls.take_pcm_slots()
    }

    /// Takes the PCM decoded since the last call for one timeslot (1 or 2).
    pub fn take_pcm_timeslot(&mut self, timeslot: u8) -> Vec<f32> {
        self.core.calls.take_pcm_timeslot(timeslot)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmr::{Call, CallEnd, DataType, Station};
    use heterodyne_core::sigmf::Reader;
    use heterodyne_sim::{DmrOptions, DmrWave, dmr_transmission};

    fn decode(offset: f64, block: usize) -> (Vec<Received>, Stats) {
        let (got, stats, _) = decode_events(offset, block);
        (got, stats)
    }

    fn decode_events(offset: f64, block: usize) -> (Vec<Received>, Stats, Vec<Event>) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("dmr").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut rx = DmrReceiver::standard(reader.sample_rate(), offset).unwrap();
        let mut got = Vec::new();
        let mut buf = vec![Cf32::default(); block];
        loop {
            let n = reader.read(&mut buf).unwrap();
            if n == 0 {
                break;
            }
            rx.process(&buf[..n], &mut got);
        }
        rx.finish(&mut got);
        let events = rx.take_events();
        (got, rx.stats(), events)
    }

    fn summary(got: &[Received]) -> Vec<String> {
        got.iter()
            .filter(|r| r.burst.synced)
            .map(|r| match (&r.burst.slot_type, r.burst.voice) {
                (_, true) => "voice".to_string(),
                (Some(st), false) => format!("{} {}", st.color_code, st.data_type.label()),
                (None, false) => "bad".to_string(),
            })
            .collect()
    }

    #[test]
    fn reads_every_burst_of_the_preset_regardless_of_block_size() {
        let (a, stats) = decode(-112_500.0, 65_536);
        let (b, _) = decode(-112_500.0, 7_000);
        assert_eq!(a, b);
        // 30 bursts: 15 per slot, six of them voice without sync per superframe.
        assert_eq!(a.len(), 30);
        assert_eq!((stats.data, stats.voice, stats.bad_slot_type), (18, 2, 0));
        assert_eq!((stats.voice_tracked, stats.voice_missed), (10, 0));
        assert!(
            a.iter()
                .all(|r| r.burst.station == Station::Bs && !r.burst.inverted)
        );
        // Slot 1 and slot 2 alternating: CSBK, CSBK, VLC, IDLE, voice, CSBK...
        assert_eq!(
            summary(&a)[..6],
            ["1 CSBK", "1 CSBK", "1 VLC", "1 IDLE", "voice", "1 CSBK"]
        );
        // One burst every 30 ms.
        for w in a.windows(2) {
            let step = w[1].at_s - w[0].at_s;
            assert!((step / 0.03 - (step / 0.03).round()).abs() < 0.01, "{step}");
        }
        assert!((a[0].burst.deviation - 1730.0).abs() < 60.0);
        // The B-F voices have the EMB with the color code, the slot from the CACH, the
        // embedded LC in E.
        let tracked: Vec<_> = a.iter().filter(|r| !r.burst.synced).collect();
        assert!(tracked.iter().all(|r| {
            r.burst.slot == Some(0) && r.burst.emb.is_some_and(|e| e.color_code == 1)
        }));
        assert_eq!(
            tracked
                .iter()
                .filter(|r| r.burst.embedded_lc.is_some())
                .count(),
            2
        );

        let (got, _, events) = decode_events(-112_500.0, 65_536);
        let calls: Vec<&Call> = events
            .iter()
            .filter_map(|e| match e {
                Event::Call(c) => Some(c),
                _ => None,
            })
            .collect();
        assert_eq!(calls.len(), 1);
        let lc = calls[0].lc.unwrap();
        assert_eq!((lc.dst, lc.src, lc.is_group()), (100, 22, true));
        assert_eq!(calls[0].voice_bursts, 12);
        assert_eq!(calls[0].end, CallEnd::Terminator);
        let csbks = events
            .iter()
            .filter(|e| matches!(e, Event::Csbk(_)))
            .count();
        assert_eq!(csbks, 3);
        let slc = events.iter().find_map(|e| match e {
            Event::ShortLc { slc, .. } => Some(*slc),
            _ => None,
        });
        assert_eq!(
            slc.map(|s| s.describe()),
            Some("SLC C_SYS_Parms: Small  network 3 site 5  flag 1".to_string())
        );
        drop(got);

        let (got, _, events) = decode_events(125_000.0, 65_536);
        assert_eq!(summary(&got), ["13 VLC", "13 VLC", "voice", "13 TLC"]);
        assert!(got.iter().all(|r| r.burst.station == Station::Ms));
        let Some(Event::Call(c)) = events.first() else {
            panic!("{events:?}");
        };
        let lc = c.lc.unwrap();
        assert_eq!(
            (lc.dst, lc.src, lc.is_group(), c.voice_bursts),
            (2017, 3002, false, 6)
        );
        let (got, _, events) = decode_events(50_000.0, 65_536);
        assert_eq!(summary(&got), ["3 VLC", "voice", "3 TLC"]);
        assert!(got.iter().all(|r| r.burst.station == Station::Dm2));
        let Some(Event::Call(c)) = events.first() else {
            panic!("{events:?}");
        };
        let lc = c.lc.unwrap();
        assert_eq!((lc.dst, lc.src, lc.emergency()), (9, 4321, true));
        let (got, stats) = decode(0.0, 65_536);
        assert!(got.is_empty());
        assert_eq!(stats.data + stats.voice, 0);
    }

    /// Discriminator audio: instantaneous frequency in Hz divided by `scale`, at `rate`.
    fn audio(rate: f64, scale: f32, noise: f32) -> Vec<f32> {
        let tokens = |t: &[&str]| t.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let tx = dmr_transmission(
            "ms",
            7,
            &tokens(&["vlc", "voice", "voice", "tlc"]),
            &[],
            &DmrOptions::default(),
        )
        .unwrap();
        let mut wave = DmrWave::new(&tx, 1944.0, 30.0);
        let lead = (0.1 * rate) as usize;
        let n = (wave.duration_s() * rate) as usize;
        let mut seed = 1u32;
        let mut out = vec![0.0f32; lead];
        for k in 0..n {
            let (gain, hz) = wave.at(k as f64 / rate);
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            let r = (seed >> 9) as f32 / (1 << 23) as f32 - 0.5;
            // Between the bursts, the silence of a receiver with the squelch closed (plus a
            // little noise).
            out.push((gain * hz) as f32 / scale + noise * r);
        }
        out
    }

    #[test]
    fn reads_discriminator_audio_at_any_rate_and_polarity() {
        for (rate, scale) in [(48_000.0, 6000.0), (8000.0, -9000.0), (44_100.0, -4000.0)] {
            let mut rx = DmrAudioReceiver::new(rate, Polarity::Auto).unwrap();
            let mut got = Vec::new();
            for chunk in audio(rate, scale, 0.02).chunks(1000) {
                rx.process(chunk, &mut got);
            }
            rx.finish(&mut got);
            assert_eq!(rx.inverted(), Some(scale < 0.0), "{rate}");
            assert_eq!(
                summary(&got),
                ["7 VLC", "voice", "voice", "7 TLC"],
                "{rate}"
            );
            // The instant is that of the input audio: the end of the first sync falls at
            // 0.1 s plus 6 + 78 symbols, plus the modem delay.
            let first = 0.1 + 84.0 / 4800.0;
            assert!(
                (got[0].at_s - first).abs() < 0.002,
                "{rate} {}",
                got[0].at_s
            );
        }
        assert!(DmrAudioReceiver::new(4000.0, Polarity::Auto).is_err());
    }

    /// Audio of a terminal with the given `tokens`, starting after `lead_s` of silence with a
    /// little noise; `tuning` shifts the frequency (in audio units).
    fn ms_audio(tokens: &[&str], lead_s: f64, ppm: f64, tuning: f32, seed: u32) -> Vec<f32> {
        let tokens: Vec<String> = tokens.iter().map(|s| s.to_string()).collect();
        let tx = dmr_transmission("ms", 9, &tokens, &[], &DmrOptions::default()).unwrap();
        let mut wave = DmrWave::new(&tx, 1944.0, ppm);
        let rate = 48_000.0;
        let lead = (lead_s * rate) as usize;
        let n = (wave.duration_s() * rate) as usize;
        let mut seed = seed;
        let mut noise = || {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            (seed >> 9) as f32 / (1 << 23) as f32 - 0.5
        };
        let mut out: Vec<f32> = (0..lead).map(|_| 0.05 * noise()).collect();
        for k in 0..n {
            let (gain, hz) = wave.at(k as f64 / rate);
            out.push((gain * hz) as f32 / 6000.0 + gain as f32 * tuning + 0.05 * noise());
        }
        out
    }

    fn decode_audio(audio: &[f32]) -> (Vec<Received>, Vec<Event>, Stats) {
        let mut rx = DmrAudioReceiver::new(48_000.0, Polarity::Auto).unwrap();
        let mut got = Vec::new();
        for chunk in audio.chunks(4096) {
            rx.process(chunk, &mut got);
        }
        rx.finish(&mut got);
        (got, rx.take_events(), rx.stats())
    }

    #[test]
    fn the_first_burst_of_a_transmission_is_read_whatever_the_clock_phase() {
        // The header arrives before the modem locks the clock: it is re-read (or found again)
        // with the clock of the first sync.
        for i in 0..24u32 {
            let lead = 0.1 + f64::from(i) * 0.37 / 4800.0;
            let ppm = f64::from(i % 5) * 50.0 - 100.0;
            let tuning = (i % 3) as f32 * 0.05 - 0.05;
            let audio = ms_audio(&["vlc", "voice", "tlc"], lead, ppm, tuning, i + 1);
            let (got, events, _) = decode_audio(&audio);
            let first = got.iter().find(|r| r.burst.synced).unwrap();
            assert!(
                matches!(first.burst.content, crate::dmr::Content::VoiceHeader(_)),
                "{i}: {:?}",
                first.burst
            );
            let Some(Event::Call(c)) = events.first() else {
                panic!("{i}: {events:?}");
            };
            assert!(c.header, "{i}");
        }
    }

    #[test]
    fn a_first_burst_whose_sync_came_before_the_clock_lock_is_found_again() {
        // With this start the sync of the header goes by before the modem locks the clock (it
        // is not found); it is found again by re-reading 288 symbols before the voice.
        let text = r#"
name = "primo"
sample_rate = 300000.0
center_freq = 430500000.0
duration_s = 1.2
seed = 8
noise_dbfs = -75
[[signals]]
label = "dmr"
offset_hz = 50739.7
level_dbfs = -30.0
start_s = 0.08401
[signals.modulation]
type = "dmr"
station = "ms"
color_code = 5
slot1 = ["vlc=1234,5678", "voice=1234,5678", "tlc=1234,5678"]
deviation_hz = 1993.4
clock_ppm = -149.5
"#;
        let scenario = heterodyne_sim::Scenario::from_toml(text).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut rx = DmrReceiver::standard(reader.sample_rate(), 50_739.7).unwrap();
        let mut got = Vec::new();
        let mut buf = vec![Cf32::default(); 65_536];
        loop {
            let n = reader.read(&mut buf).unwrap();
            if n == 0 {
                break;
            }
            rx.process(&buf[..n], &mut got);
        }
        rx.finish(&mut got);
        assert_eq!(rx.stats().recovered, 1);
        let first = got.iter().find(|r| r.burst.synced).unwrap();
        assert!(
            matches!(first.burst.content, crate::dmr::Content::VoiceHeader(lc) if lc.dst == 1234),
            "{:?}",
            first.burst
        );
        assert!((first.at_s - 0.1625 + 0.06).abs() < 0.002, "{}", first.at_s);
    }

    #[test]
    fn a_call_without_header_is_followed_from_its_first_superframe() {
        // Without a header the polarity is decided from the EMB of the first B burst; the B-F
        // bursts already gone are re-read.
        for (i, scale) in [1.0f32, -1.0].into_iter().enumerate() {
            let audio: Vec<f32> = ms_audio(&["voice", "voice", "tlc"], 0.1, 30.0, 0.0, 7)
                .iter()
                .map(|v| v * scale)
                .collect();
            let (got, events, stats) = decode_audio(&audio);
            assert_eq!(stats.voice_tracked, 10, "{i}");
            assert_eq!(
                got.iter().filter(|r| r.burst.embedded_lc.is_some()).count(),
                2,
                "{i}"
            );
            let Some(Event::Call(c)) = events.first() else {
                panic!("{i}: {events:?}");
            };
            assert_eq!((c.voice_bursts, c.lc.map(|l| l.dst)), (12, Some(100)));
        }
    }

    #[test]
    fn refuses_a_channel_outside_the_band_or_too_narrow() {
        assert!(DmrReceiver::standard(300_000.0, 145_000.0).is_err());
        assert!(DmrReceiver::standard(20_000.0, 0.0).is_err());
        assert!(DmrReceiver::new(300_000.0, 0.0, 5000.0, Polarity::Auto).is_err());
        assert_eq!(DataType::from_label("tlc"), Some(DataType::TerminatorLc));
    }
}
