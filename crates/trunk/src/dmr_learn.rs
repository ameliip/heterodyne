//! Learning the DMR channel table from observed grants and traffic.
//!
//! A control channel announces a channel number, timeslot, target and source, but not the
//! traffic frequency. The learner remembers active grants and, when a traffic receiver hears a
//! voice LC with the same timeslot and participants, votes the frequency it was tuned to for
//! that channel. The wideband scanner finds candidate traffic carriers from the spectrum and
//! runs a [`DmrReceiver`] on each one.

use std::collections::BTreeMap;

use heterodyne_core::Cf32;
use heterodyne_decoders::dmr::{
    AmbeNativeVocoder, Content, DEFAULT_BANDWIDTH_HZ, DmrReceiver, Event, Polarity,
};
use heterodyne_dsp::spectrum::Spectrum;

use super::dmr::{DmrChannelTable, DmrTableError};

/// How long a grant stays available for matching a traffic observation.
const GRANT_TTL_S: f64 = 6.0;
/// Frequency bucket used to vote, in Hz.
const VOTE_BUCKET_HZ: f64 = 500.0;
/// FFT points used to look for candidate carriers.
const FFT_SIZE: usize = 2048;
/// Candidate carriers followed at once.
const MAX_CANDIDATES: usize = 8;
/// A new spectrum peak updates a candidate within this distance.
const CANDIDATE_MATCH_HZ: f64 = 6_000.0;
/// Two candidate peaks must be at least this far apart.
const CANDIDATE_SPACING_HZ: f64 = 15_000.0;
/// Candidates not seen in the spectrum for this long are dropped.
const CANDIDATE_TTL_S: f64 = 5.0;
/// A carrier must stand this many dB above the noise floor of the FFT row.
const PEAK_THRESHOLD_DB: f32 = 10.0;
/// Frequencies within this distance of the control channel are ignored.
const CONTROL_EXCLUDE_HZ: f64 = 20_000.0;

#[derive(Debug, Clone, Copy)]
struct ActiveGrant {
    channel: u16,
    timeslot: u8,
    target: u32,
    source: u32,
    at_s: f64,
}

/// Pure learning state: active grants, frequency votes and the resulting channel table.
#[derive(Debug, Clone, Default)]
pub struct DmrLearner {
    grants: Vec<ActiveGrant>,
    votes: BTreeMap<u16, BTreeMap<i64, (u32, f64)>>,
    table: DmrChannelTable,
    known: DmrChannelTable,
    timeout_s: f64,
    control_color_code: Option<u8>,
}

impl DmrLearner {
    pub fn new() -> Self {
        DmrLearner {
            grants: Vec::new(),
            votes: BTreeMap::new(),
            table: DmrChannelTable::new(),
            known: DmrChannelTable::new(),
            timeout_s: GRANT_TTL_S,
            control_color_code: None,
        }
    }

    /// Explicitly configured channels are never overwritten by learning.
    pub fn set_known(&mut self, table: DmrChannelTable) {
        self.known = table;
    }

    /// Restores a previously learned table (its entries are then re-reported only on change).
    pub fn set_learned(&mut self, table: DmrChannelTable) {
        self.table = table;
        self.votes.clear();
    }

    /// Colour code advertised by the control channel, used to reject traffic from other sites.
    pub fn set_color_code(&mut self, color_code: Option<u8>) {
        self.control_color_code = color_code;
    }

    pub fn table(&self) -> &DmrChannelTable {
        &self.table
    }

    /// Records an over-the-air absolute channel/frequency mapping in the learned table.
    /// Returns the channel and frequency when the entry is new or changed; explicit entries win.
    pub fn observe_channel_frequency(&mut self, channel: u16, freq_hz: f64) -> Option<(u16, f64)> {
        if !freq_hz.is_finite() || freq_hz <= 0.0 || self.known.get(channel).is_some() {
            return None;
        }
        let previous = self.table.get(channel);
        if self.table.set(channel, freq_hz).is_err() {
            return None;
        }
        let changed = previous.is_none_or(|hz| (hz - freq_hz).abs() > 0.5);
        changed.then_some((channel, freq_hz))
    }

    pub fn observe_grant(
        &mut self,
        channel: u16,
        timeslot: u8,
        target: u32,
        source: u32,
        at_s: f64,
    ) {
        self.expire(at_s);
        if let Some(grant) = self
            .grants
            .iter_mut()
            .find(|g| g.channel == channel && g.timeslot == timeslot.max(1))
        {
            grant.target = target;
            grant.source = source;
            grant.at_s = at_s;
        } else {
            self.grants.push(ActiveGrant {
                channel,
                timeslot: timeslot.max(1),
                target,
                source,
                at_s,
            });
        }
    }

    /// Observes a voice LC on a traffic frequency. Returns the channel and frequency when the
    /// table has a new or changed learned entry.
    pub fn observe_voice(
        &mut self,
        timeslot: u8,
        dst: u32,
        src: u32,
        freq_hz: f64,
        at_s: f64,
    ) -> Option<(u16, f64)> {
        self.observe_voice_with_cc(timeslot, dst, src, freq_hz, at_s, None)
    }

    /// Like [`DmrLearner::observe_voice`], also checking the traffic colour code when known.
    pub fn observe_voice_with_cc(
        &mut self,
        timeslot: u8,
        dst: u32,
        src: u32,
        freq_hz: f64,
        at_s: f64,
        color_code: Option<u8>,
    ) -> Option<(u16, f64)> {
        if !freq_hz.is_finite() || freq_hz <= 0.0 {
            return None;
        }
        if let (Some(want), Some(seen)) = (self.control_color_code, color_code)
            && want != seen
        {
            return None;
        }
        self.expire(at_s);
        let grant = self
            .grants
            .iter()
            .filter(|g| {
                (timeslot == 0 || g.timeslot == timeslot)
                    && ((g.target == dst && (g.source == src || g.source == 0))
                        || (g.target == src && g.source == dst))
            })
            .max_by(|a, b| a.at_s.total_cmp(&b.at_s))?
            .channel;
        if self.known.get(grant).is_some() {
            return None;
        }
        let bucket = (freq_hz / VOTE_BUCKET_HZ).round() as i64;
        let entry = self
            .votes
            .entry(grant)
            .or_default()
            .entry(bucket)
            .or_insert((0, 0.0));
        entry.0 += 1;
        entry.1 += freq_hz;
        let best = {
            let buckets = self.votes.get(&grant)?;
            let current = self
                .table
                .get(grant)
                .map(|hz| (hz / VOTE_BUCKET_HZ).round() as i64);
            buckets
                .iter()
                .max_by(|(ba, (ca, _)), (bb, (cb, _))| {
                    ca.cmp(cb).then_with(|| {
                        let prefer_a = current == Some(**ba);
                        let prefer_b = current == Some(**bb);
                        prefer_a.cmp(&prefer_b)
                    })
                })
                .map(|(_, (count, sum))| (*count, sum / f64::from(*count)))?
        };
        let freq = best.1;
        let previous = self.table.get(grant);
        if self.table.set(grant, freq).is_err() {
            return None;
        }
        let previous_bucket = previous.map(|hz| (hz / VOTE_BUCKET_HZ).round() as i64);
        let new_bucket = (freq / VOTE_BUCKET_HZ).round() as i64;
        (previous_bucket != Some(new_bucket)).then_some((grant, freq))
    }

    fn expire(&mut self, now_s: f64) {
        let timeout = self.timeout_s;
        self.grants.retain(|g| now_s - g.at_s <= timeout);
    }

    /// Merges the learned channels into an explicit table (explicit entries win).
    pub fn merged(&self, explicit: &DmrChannelTable) -> Result<DmrChannelTable, DmrTableError> {
        let mut table = explicit.clone();
        for (channel, hz) in self.table.entries() {
            if table.get(channel).is_none() {
                table.set(channel, hz)?;
            }
        }
        Ok(table)
    }
}

/// A voice-LC observation on a traffic carrier found by the wideband scanner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DmrObservation {
    pub timeslot: u8,
    pub dst: u32,
    pub src: u32,
    pub freq_hz: f64,
    pub at_s: f64,
    pub color_code: Option<u8>,
}

struct Candidate {
    offset_hz: f64,
    rx: DmrReceiver,
    last_seen_s: f64,
}

/// Wideband FFT and candidate traffic receivers, shared by any number of DMR control channels.
pub struct DmrWidebandScanner {
    scanner: Spectrum,
    db: Vec<f32>,
    iq: Vec<Cf32>,
    candidates: Vec<Candidate>,
}

impl DmrWidebandScanner {
    pub fn new() -> Self {
        DmrWidebandScanner {
            scanner: Spectrum::new(FFT_SIZE),
            db: vec![0.0; FFT_SIZE],
            iq: Vec::new(),
            candidates: Vec::new(),
        }
    }

    /// Drops buffered IQ and candidate receivers (call when center or sample rate changes).
    pub fn clear(&mut self) {
        self.iq.clear();
        self.candidates.clear();
    }

    /// Feeds one wideband block once, excluding every control offset, and returns the traffic
    /// voice-LC observations heard on the candidate carriers.
    pub fn process(
        &mut self,
        sample_rate: f64,
        input: &[Cf32],
        center_freq: f64,
        control_offsets_hz: &[f64],
        now_s: f64,
    ) -> Vec<DmrObservation> {
        let mut observations = Vec::new();
        if input.is_empty() || sample_rate <= 0.0 {
            return observations;
        }
        self.iq.extend_from_slice(input);
        if self.iq.len() >= FFT_SIZE {
            let start = self.iq.len() - FFT_SIZE;
            let window = self.iq[start..].to_vec();
            self.iq.clear();
            self.scanner.process(&window, &mut self.db);
            let peaks = self.find_peaks(sample_rate, control_offsets_hz);
            self.update_candidates(sample_rate, &peaks, now_s);
        }
        let mut received = Vec::new();
        for candidate in &mut self.candidates {
            received.clear();
            candidate.rx.process(input, &mut received);
            let freq_hz = center_freq + candidate.offset_hz;
            for r in &received {
                let lc = match &r.burst.content {
                    Content::VoiceHeader(lc) if lc.is_voice() => Some(lc),
                    _ => r.burst.embedded_lc.as_ref().filter(|lc| lc.is_voice()),
                };
                let Some(lc) = lc else {
                    continue;
                };
                let timeslot = r.burst.slot.map_or(0, |slot| slot + 1);
                let color_code = r
                    .burst
                    .emb
                    .as_ref()
                    .map(|emb| emb.color_code)
                    .or_else(|| r.burst.slot_type.as_ref().map(|st| st.color_code));
                observations.push(DmrObservation {
                    timeslot,
                    dst: lc.dst,
                    src: lc.src,
                    freq_hz,
                    at_s: now_s,
                    color_code,
                });
            }
        }
        observations
    }

    fn find_peaks(&self, sample_rate: f64, control_offsets_hz: &[f64]) -> Vec<f64> {
        let mut sorted = self.db.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let noise = sorted[sorted.len() / 2];
        let threshold = noise + PEAK_THRESHOLD_DB;
        let mut peaks = Vec::new();
        let len = self.db.len();
        for i in 2..len - 2 {
            let value = self.db[i];
            if value < threshold
                || value < self.db[i - 1]
                || value < self.db[i + 1]
                || value < self.db[i - 2]
                || value < self.db[i + 2]
            {
                continue;
            }
            let offset = self.scanner.bin_freq(i, sample_rate);
            if control_offsets_hz
                .iter()
                .any(|control| (offset - control).abs() < CONTROL_EXCLUDE_HZ)
            {
                continue;
            }
            peaks.push((value, offset));
        }
        peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut chosen: Vec<f64> = Vec::new();
        for (_, offset) in peaks {
            if chosen
                .iter()
                .any(|other| (offset - other).abs() < CANDIDATE_SPACING_HZ)
            {
                continue;
            }
            chosen.push(offset);
            if chosen.len() >= MAX_CANDIDATES {
                break;
            }
        }
        chosen
    }

    fn update_candidates(&mut self, sample_rate: f64, peaks: &[f64], now_s: f64) {
        self.candidates
            .retain(|c| now_s - c.last_seen_s <= CANDIDATE_TTL_S);
        for &offset in peaks {
            if let Some(candidate) = self
                .candidates
                .iter_mut()
                .find(|c| (c.offset_hz - offset).abs() < CANDIDATE_MATCH_HZ)
            {
                candidate.last_seen_s = now_s;
                continue;
            }
            if self.candidates.len() >= MAX_CANDIDATES {
                let oldest = self
                    .candidates
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| a.last_seen_s.total_cmp(&b.last_seen_s))
                    .map(|(index, _)| index);
                if let Some(index) = oldest {
                    self.candidates.remove(index);
                }
            }
            if let Ok(rx) =
                DmrReceiver::new(sample_rate, offset, DEFAULT_BANDWIDTH_HZ, Polarity::Auto)
            {
                self.candidates.push(Candidate {
                    offset_hz: offset,
                    rx,
                    last_seen_s: now_s,
                });
            }
        }
    }
}

impl Default for DmrWidebandScanner {
    fn default() -> Self {
        Self::new()
    }
}

/// Single-control-channel wideband scanner feeding a [`DmrLearner`] (used by the CLI).
pub struct DmrLearnerScanner {
    shared: DmrWidebandScanner,
    learner: DmrLearner,
    last_learned: DmrChannelTable,
}

impl DmrLearnerScanner {
    pub fn new() -> Self {
        DmrLearnerScanner {
            shared: DmrWidebandScanner::new(),
            learner: DmrLearner::new(),
            last_learned: DmrChannelTable::new(),
        }
    }

    pub fn set_known(&mut self, table: DmrChannelTable) {
        self.learner.set_known(table);
    }

    pub fn seed_learned(&mut self, table: DmrChannelTable) {
        self.learner.set_learned(table);
        self.last_learned = self.learner.table().clone();
    }

    pub fn set_color_code(&mut self, color_code: Option<u8>) {
        self.learner.set_color_code(color_code);
    }

    pub fn learner(&self) -> &DmrLearner {
        &self.learner
    }

    pub fn observe_grant(
        &mut self,
        channel: u16,
        timeslot: u8,
        target: u32,
        source: u32,
        at_s: f64,
    ) {
        self.learner
            .observe_grant(channel, timeslot, target, source, at_s);
    }

    /// Learned entries that changed since the previous call.
    pub fn take_learned(&mut self) -> Vec<(u16, f64)> {
        let mut changed = Vec::new();
        for (channel, hz) in self.learner.table().entries() {
            if self.last_learned.get(channel) != Some(hz) {
                changed.push((channel, hz));
            }
        }
        if !changed.is_empty() {
            self.last_learned = self.learner.table().clone();
        }
        changed
    }

    /// Feeds a wideband block and updates candidates and learned frequencies.
    pub fn process(
        &mut self,
        sample_rate: f64,
        input: &[Cf32],
        center_freq: f64,
        control_offset_hz: f64,
        now_s: f64,
    ) {
        let observations =
            self.shared
                .process(sample_rate, input, center_freq, &[control_offset_hz], now_s);
        for observation in observations {
            let _ = self.learner.observe_voice_with_cc(
                observation.timeslot,
                observation.dst,
                observation.src,
                observation.freq_hz,
                observation.at_s,
                observation.color_code,
            );
        }
    }
}

impl Default for DmrLearnerScanner {
    fn default() -> Self {
        Self::new()
    }
}

/// Receiver tuned to the traffic frequency of the effective DMR call.
pub struct DmrTraffic {
    rx: DmrReceiver,
    freq_hz: f64,
    received: Vec<heterodyne_decoders::dmr::Received>,
}

impl DmrTraffic {
    pub fn new(sample_rate: f64, center_freq: f64, freq_hz: f64) -> Result<Self, String> {
        let mut rx = DmrReceiver::new(
            sample_rate,
            freq_hz - center_freq,
            DEFAULT_BANDWIDTH_HZ,
            Polarity::Auto,
        )
        .map_err(|e| format!("DMR traffic receiver: {e}"))?;
        rx.set_vocoder(Some(Box::new(AmbeNativeVocoder::new())));
        Ok(DmrTraffic {
            rx,
            freq_hz,
            received: Vec::new(),
        })
    }

    pub fn freq_hz(&self) -> f64 {
        self.freq_hz
    }

    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Event>) {
        self.received.clear();
        self.rx.process(input, &mut self.received);
        out.extend(self.rx.take_events());
    }

    pub fn finish(&mut self, out: &mut Vec<Event>) {
        self.received.clear();
        self.rx.finish(&mut self.received);
        out.extend(self.rx.take_events());
    }

    pub fn take_pcm(&mut self) -> Vec<f32> {
        self.rx.take_pcm()
    }

    /// Takes the PCM decoded since the last call, one buffer per slot (index 0 = slot 1,
    /// 1 = slot 2, 2 = no slot), to keep simultaneous calls separate.
    pub fn take_pcm_slots(&mut self) -> [Vec<f32>; 3] {
        self.rx.take_pcm_slots()
    }

    /// Takes the PCM decoded since the last call for one timeslot (1 or 2).
    pub fn take_pcm_timeslot(&mut self, timeslot: u8) -> Vec<f32> {
        self.rx.take_pcm_timeslot(timeslot)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn learns_channel_frequency_from_matching_grant_and_traffic() {
        let mut learner = DmrLearner::new();
        learner.observe_grant(3, 2, 100, 22, 0.0);
        // Wrong timeslot or participants do not match.
        assert_eq!(learner.observe_voice(1, 100, 22, 430_112_500.0, 0.1), None);
        assert_eq!(learner.observe_voice(2, 100, 23, 430_112_500.0, 0.1), None);
        let learned = learner.observe_voice(2, 100, 22, 430_112_500.0, 0.2);
        assert_eq!(learned, Some((3, 430_112_500.0)));
        // Votes from other observers average out the frequency estimate.
        assert_eq!(learner.observe_voice(2, 100, 22, 430_112_600.0, 0.3), None);
        let (_, hz) = learner.table().get(3).map(|hz| (3, hz)).unwrap();
        assert!((hz - 430_112_550.0).abs() < 1.0);
    }

    #[test]
    fn absolute_channel_frequencies_are_learned_unless_explicit() {
        let mut learner = DmrLearner::new();
        assert_eq!(
            learner.observe_channel_frequency(12, 450_000_000.0),
            Some((12, 450_000_000.0))
        );
        assert_eq!(learner.observe_channel_frequency(12, 450_000_000.0), None);
        assert_eq!(
            learner.observe_channel_frequency(13, 450_012_500.0),
            Some((13, 450_012_500.0))
        );
        learner.set_known(DmrChannelTable::from_entries([(14, 451_000_000.0)]).unwrap());
        assert_eq!(learner.observe_channel_frequency(14, 450_000_000.0), None);
        assert_eq!(learner.table().get(14), None);
    }

    #[test]
    fn known_channels_are_not_learned_and_grants_expire() {
        let mut learner = DmrLearner::new();
        learner.set_known(DmrChannelTable::from_entries([(1, 430_000_000.0)]).unwrap());
        learner.observe_grant(1, 1, 100, 22, 0.0);
        assert_eq!(learner.observe_voice(1, 100, 22, 430_100_000.0, 0.1), None);
        learner.observe_grant(2, 1, 200, 33, 1.0);
        assert_eq!(
            learner.observe_voice(1, 200, 33, 430_200_000.0, 5.0),
            Some((2, 430_200_000.0))
        );
        let mut learner = DmrLearner::new();
        learner.observe_grant(2, 1, 200, 33, 1.0);
        assert_eq!(learner.observe_voice(1, 200, 33, 430_200_000.0, 8.0), None);
    }
}
