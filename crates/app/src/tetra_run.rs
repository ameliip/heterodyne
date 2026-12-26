//! TETRA in the engine: one π/4-DQPSK receiver for every VFO that asks for it, one event
//! per call and the decoded ACELP voice on the VFO's audio. It does not depend on graphics:
//! it is tested with hand-built blocks.
//!
//! The chain is the same as the `cli` (`crates/cli/src/tetra.rs`): the receiver gives the
//! bursts, the MAC low level the blocks, the MAC high level the TM-SDU and the level 3 the
//! calls; the traffic tracker follows the traffic and collects the TCH blocks, decoded here
//! into speech as they arrive. The voice comes out at 8 kHz and is resampled to the engine's
//! [`AUDIO_RATE`], buffered and mixed into the VFO's audio a block at a time.
//!
//! The multi-carrier trunk tracker (`heterodyne-trunk`) runs on top of the same chain: the
//! TM-SDU stream of the main (control) carrier feeds the [`Tracker`], which follows the calls
//! assigned to another carrier. For each traffic carrier it starts a [`TrafficRun`] and the
//! decoded voice of every followed call is buffered per call, so the listened VFO can play the
//! voice of a single selected call instead of mixing every timeslot.

use std::collections::{BTreeSet, HashMap};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use heterodyne_core::Cf32;
use heterodyne_decoders::tetra::coding::{decode_tch_full, decode_tch_half};
use heterodyne_decoders::tetra::l3::{Cmce, L3, Mle, Mm};
use heterodyne_decoders::tetra::voice::AcelpDecoder;
use heterodyne_decoders::tetra::{
    Burst, Call, CallTracker, Channel, Content, LowerMac, MacBlock, MacPdu, TchBlock,
    TetraReceiver, TmSdu, TrafficEvent, TrafficTracker, UpperEvent, UpperMac,
};
use heterodyne_dsp::AUDIO_RATE;
use heterodyne_dsp::resample::Resampler;
use heterodyne_trunk::{Action, Follow, Tracker, TrafficRun};

use crate::events::{Event, PANEL_CAPACITY};
use crate::iq_history::IqHistory;
use crate::tetra::{
    ActivityEvent, CellDetails, CurrentCall, MmEventData, NeighbourCellView, SdsEventData,
    TetraLock, TetraStatus, TimeslotKind, TimeslotState, TrunkCall, TrunkReport, cell_event, event,
    is_cell_event, is_security_event, mm_event, sds_event, security_event, security_text,
    sndcp_event, status_event,
};

/// Codec output rate (ACELP works at 8 kHz).
const VOICE_RATE: f64 = 8_000.0;
/// Upper bound of a voice buffer, in samples at [`AUDIO_RATE`]: one second. The oldest
/// samples are dropped, like the audio queue, so a carrier with many calls cannot grow the
/// buffer without end.
const MAX_PENDING: usize = 48_000;
/// Number of traffic carriers the trunk tracker can follow at once.
const TRUNK_MAX_CHANNELS: usize = 4;
/// Wideband samples kept to pre-roll a newly started traffic carrier: a little more than
/// one TETRA multiframe (72 timeslots ≈ 1.02 s), so the receiver always finds a sync burst
/// in the history and locks before the call's first voice is lost.
const PREROLL_S: f64 = 1.1;

/// A traffic carrier that delivers no TCH block of a followed call for this long is closed,
/// with its calls: it covers a release (D-RELEASE) that was not decoded.
const TRAFFIC_IDLE_S: f64 = 30.0;

fn unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// The decoded voice of one call: an ACELP codec, a resampler to the engine rate and the
/// buffer of samples still to be played. Each call has its own because the codec keeps its
/// state across frames.
struct Voice {
    codec: AcelpDecoder,
    resampler: Resampler,
    /// 8 kHz samples decoded in a segment, resampled before they reach `pending`.
    pcm8: Vec<f32>,
    resampled: Vec<f32>,
    /// Decoded voice at [`AUDIO_RATE`], waiting to be played.
    pending: Vec<f32>,
}

impl Voice {
    fn new() -> Voice {
        Voice {
            codec: AcelpDecoder::new(),
            resampler: Resampler::new(VOICE_RATE, AUDIO_RATE),
            pcm8: Vec::new(),
            resampled: Vec::new(),
            pending: Vec::new(),
        }
    }

    /// Decodes the TCH blocks of a segment into speech and appends it, resampled, to the
    /// buffer.
    fn push_blocks(&mut self, blocks: &[TchBlock]) {
        for block in blocks {
            let frames = if block.half == 0 {
                decode_tch_full(&block.bits)
            } else {
                decode_tch_half(&block.bits)
            };
            for (frame, &bfi) in frames.frames.iter().zip(&frames.bfi) {
                let mut out = [0i16; 240];
                self.codec.decode(frame, bfi, &mut out);
                self.pcm8
                    .extend(out.iter().map(|&sample| f32::from(sample) / 32768.0));
            }
        }
        self.resampled.clear();
        self.resampler.process(&self.pcm8, &mut self.resampled);
        self.pending.extend_from_slice(&self.resampled);
        self.pcm8.clear();
        if self.pending.len() > MAX_PENDING {
            let excess = self.pending.len() - MAX_PENDING;
            self.pending.drain(..excess);
        }
    }

    /// Takes up to `out.len()` samples from the buffer, padding with silence when empty.
    fn audio(&mut self, out: &mut [f32]) {
        let n = out.len().min(self.pending.len());
        out[..n].copy_from_slice(&self.pending[..n]);
        out[n..].fill(0.0);
        self.pending.drain(..n);
    }
}

/// TETRA decoding in flight on the channel of a VFO.
pub struct TetraRun {
    rx: TetraReceiver,
    mac: LowerMac,
    upper: UpperMac,
    tracker: CallTracker,
    traffic: TrafficTracker,
    /// The voice of the calls on the VFO's own carrier (no trunking involved).
    own: Voice,
    /// Offset from the band center the receiver was built for.
    offset_hz: f64,
    /// Band sample rate, to start the traffic carriers.
    sample_rate: f64,
    /// The multi-carrier trunk tracker, fed with the TM-SDU of this (main) carrier.
    trunk: Tracker,
    /// One receiver per followed traffic carrier.
    runs: HashMap<u16, TrafficRun>,
    /// Per carrier: the sample count (see `samples`) of its last follow or TCH block.
    active_at: HashMap<u16, u64>,
    /// Per carrier: usage marker → call id.
    markers: HashMap<u16, HashMap<u8, u16>>,
    /// The voice of each followed call, by call id.
    voice: HashMap<u16, Voice>,
    /// The call the user chose to listen to; `None` means automatic (highest priority).
    selected: Option<u16>,
    /// Talkgroups held: the automatic selection prefers them over the priority order.
    hold: BTreeSet<u16>,
    /// Talkgroups locked out: the automatic selection skips them.
    lockout: BTreeSet<u16>,
    /// Per-talkgroup priority overrides, set from the UI.
    priority: HashMap<u16, u8>,
    /// Samples delivered to the decoder: gives the signal time for the load.
    samples: u64,
    /// Time spent decoding, in seconds, for the load.
    busy_s: f64,
    /// Recent wideband samples (about [`PREROLL_S`]), to pre-roll a newly started traffic
    /// carrier.
    history: IqHistory,
    /// Set when the trunk tracker followed a call; the engine reads it to trigger an IQ
    /// capture. Cleared when read.
    followed: bool,
    // Scratch buffers, reused at every block.
    bursts: Vec<Burst>,
    blocks: Vec<MacBlock>,
    upper_events: Vec<UpperEvent>,
    traffic_events: Vec<TrafficEvent>,
    closed: Vec<Call>,
    /// Unified stream of calls, SDS and MM, oldest first.
    activity: Vec<ActivityEvent>,
    /// Text of the last D-NWRK-BROADCAST EXT: an event only when it changes.
    last_broadcast_ext: Option<String>,
    /// Traffic events of a traffic carrier, collected per block (scratch).
    run_events: Vec<TrafficEvent>,
}

impl TetraRun {
    /// Channel 30 kHz wide on the VFO (the default width of the decoder).
    /// Input sample rate the decoder was built for.
    #[cfg(test)]
    pub fn sample_rate(&self) -> f64 {
        self.sample_rate
    }

    pub fn start(sample_rate: f64, offset_hz: f64) -> Result<TetraRun, String> {
        let rx = TetraReceiver::standard(sample_rate, offset_hz)
            .map_err(|e| format!("TETRA not started: {e}"))?;
        Ok(TetraRun {
            rx,
            mac: LowerMac::new(),
            upper: UpperMac::new(),
            tracker: CallTracker::new(),
            traffic: TrafficTracker::new(),
            own: Voice::new(),
            offset_hz,
            sample_rate,
            trunk: Tracker::new(TRUNK_MAX_CHANNELS),
            runs: HashMap::new(),
            active_at: HashMap::new(),
            markers: HashMap::new(),
            voice: HashMap::new(),
            selected: None,
            hold: BTreeSet::new(),
            lockout: BTreeSet::new(),
            priority: HashMap::new(),
            samples: 0,
            busy_s: 0.0,
            history: IqHistory::new((sample_rate * PREROLL_S) as usize),
            followed: false,
            bursts: Vec::new(),
            blocks: Vec::new(),
            upper_events: Vec::new(),
            traffic_events: Vec::new(),
            closed: Vec::new(),
            activity: Vec::new(),
            last_broadcast_ext: None,
            run_events: Vec::new(),
        })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// Chooses which followed call to listen to; `None` means automatic (the highest
    /// priority).
    pub fn select(&mut self, call: Option<u16>) {
        self.selected = call;
    }

    /// Applies a trunk command to one talkgroup: sets its hold, lockout and/or priority.
    /// `None` leaves a value unchanged.
    pub fn apply(
        &mut self,
        call: u16,
        hold: Option<bool>,
        lockout: Option<bool>,
        priority: Option<u8>,
    ) {
        match hold {
            Some(true) => self.hold.insert(call),
            Some(false) => self.hold.remove(&call),
            None => false,
        };
        match lockout {
            Some(true) => self.lockout.insert(call),
            Some(false) => self.lockout.remove(&call),
            None => false,
        };
        if let Some(priority) = priority {
            self.priority.insert(call, priority);
        }
    }

    /// Decoder CPU load: time spent decoding divided by signal time.
    pub fn load(&self) -> f32 {
        if self.samples == 0 {
            0.0
        } else {
            (self.busy_s / (self.samples as f64 / self.sample_rate)) as f32
        }
    }

    /// The lock state of the cell, for the UI: off (no signal), receiving (bursts but no
    /// BSCH yet) or locked (cell identity known), with the modem quality, carrier offset,
    /// the channel BER and the decoder load.
    pub fn status(&self) -> TetraStatus {
        let stats = self.rx.stats();
        let cell = self.mac.cell();
        let lock = match cell {
            Some(cell) => TetraLock::Locked {
                mcc: cell.mcc,
                mnc: cell.mnc,
                colour_code: cell.colour_code,
            },
            None if stats.sync.locks > 0 => TetraLock::Receiving,
            None => TetraLock::Off,
        };
        let reading = !matches!(lock, TetraLock::Off);
        let mac = self.mac.stats();
        let sysinfo = self.mac.sysinfo();
        let mut neighbours: Vec<NeighbourCellView> = self
            .upper
            .neighbours()
            .map(|n| NeighbourCellView {
                id: n.id,
                carrier: n.carrier,
                freq_hz: sysinfo.map(|si| n.downlink_hz(si.band, si.offset)),
                colour_code: match (cell, sysinfo) {
                    (Some(c), Some(si)) if n.carrier == si.main_carrier => Some(c.colour_code),
                    _ => None,
                },
                signal_dbm: None,
                mcc: n.mcc,
                mnc: n.mnc,
                location_area: n.location_area,
                same_network: cell.and_then(|c| c.same_network(n.mcc, n.mnc)),
                load: n.load,
                reselection: n.reselection,
                synchronised: n.synchronised,
                carrier_extension: n.carrier_extension,
                max_tx_power: n.max_tx_power,
                min_rx_level: n.min_rx_level,
                subscriber_class: n.subscriber_class,
                services: n.services,
                timeshare: n.timeshare,
                frame_offset: n.frame_offset,
            })
            .collect();
        neighbours.sort_by_key(|n| n.carrier);
        let network_mismatches = neighbours
            .iter()
            .filter(|n| n.same_network == Some(false))
            .count();
        TetraStatus {
            lock,
            quality: reading.then_some(stats.quality),
            freq_offset_hz: reading.then_some(stats.freq_offset_hz),
            ber: (mac.coded_bits > 0).then_some(mac.corrected as f32 / mac.coded_bits as f32),
            cpu_load: self.load(),
            location_area: sysinfo.map(|si| si.location_area),
            main_carrier: sysinfo.map(|si| si.main_carrier),
            main_freq_hz: sysinfo.map(|si| si.downlink_hz()),
            system_code: cell.map(|c| c.system_code),
            cell_details: cell.map(|c| CellDetails {
                extended_colour_code: c.extended_colour_code,
                sharing_mode: c.sharing_mode,
                reserved_frames: c.reserved_frames,
                u_plane_dtx: c.u_plane_dtx,
                frame18_extension: c.frame18_extension,
                neighbour_broadcast: c.neighbour_broadcast,
                cell_service_level: c.cell_service_level,
                late_entry: c.late_entry,
            }),
            duplex_spacing: sysinfo.map(|si| si.duplex_spacing),
            reverse: sysinfo.map(|si| si.reverse),
            common_scch: sysinfo.map(|si| si.common_scch),
            ms_tx_power: sysinfo.map(|si| si.ms_tx_power),
            rxlev_access_min: sysinfo.map(|si| si.rxlev_access_min),
            access_parameter: sysinfo.map(|si| si.access_parameter),
            radio_downlink_timeout: sysinfo.map(|si| si.radio_downlink_timeout),
            hyperframe: sysinfo.and_then(|si| si.hyperframe),
            cck_id: sysinfo.and_then(|si| si.cck_id),
            subscriber_class: sysinfo.map(|si| si.subscriber_class),
            option_field: sysinfo.map(|si| si.option_field),
            option_value: sysinfo.map(|si| si.option_value),
            capabilities: sysinfo.map(|si| si.capabilities()),
            cell_load: self.upper.network_load(),
            network_reselection: self.upper.network_reselection(),
            network_mismatches,
            neighbours,
            activity: self.activity.clone(),
        }
    }

    /// The followed calls and which one is playing, for the UI.
    pub fn report(&self) -> TrunkReport {
        let effective = self.effective();
        let mut calls: Vec<TrunkCall> = self
            .trunk
            .following()
            .filter(|(id, _)| self.voice.contains_key(*id))
            .map(|(id, c)| TrunkCall {
                call: *id,
                priority: self.priority.get(id).copied().unwrap_or(c.priority),
                carrier: c.carrier,
                freq_hz: c.freq_hz,
                timeslots: c.timeslots,
                marker: c.marker,
                encrypted: c.encrypted,
                unix_s: 0,
                selected: effective == Some(*id),
                hold: self.hold.contains(id),
                lockout: self.lockout.contains(id),
            })
            .collect();
        calls.sort_by_key(|c| (c.carrier, c.call));
        TrunkReport {
            calls,
            selected: effective,
            timeslots: self.timeslots(effective),
            current: effective.and_then(|id| self.current(id)),
        }
    }

    /// The carrier whose timeslots the grid shows: the effective call's carrier, or the
    /// first followed call's carrier.
    fn grid_carrier(&self, effective: Option<u16>) -> Option<u16> {
        if let Some(id) = effective
            && let Some((_, c)) = self.trunk.following().find(|(i, _)| **i == id)
        {
            return Some(c.carrier);
        }
        self.trunk.following().map(|(_, c)| c.carrier).next()
    }

    /// The four timeslots (TN 1-4) of the grid carrier: for each one, the followed call
    /// whose channel allocation covers it.
    fn timeslots(&self, effective: Option<u16>) -> [TimeslotState; 4] {
        let mut slots = [TimeslotState::default(); 4];
        let Some(carrier) = self.grid_carrier(effective) else {
            return slots;
        };
        for (index, slot) in slots.iter_mut().enumerate() {
            let bit = 0b1000u8 >> index;
            if let Some((id, c)) = self
                .trunk
                .following()
                .find(|(_, c)| c.carrier == carrier && c.timeslots & bit != 0)
            {
                slot.state = TimeslotKind::Traffic;
                slot.marker = Some(c.marker);
                slot.owner = Some(*id);
            }
        }
        slots
    }

    /// The live caller identity of the effective call, from the control carrier's call
    /// tracker.
    fn current(&self, effective: u16) -> Option<CurrentCall> {
        self.tracker
            .open()
            .iter()
            .find(|c| c.id == effective)
            .map(|c| CurrentCall {
                call: c.id,
                called: c.called,
                calling: c.calling,
                priority: c.priority,
                encrypted: c.encrypted,
            })
    }

    /// Decoded voice of the calls on the VFO's own carrier, still waiting to be played.
    #[cfg(test)]
    pub fn pending(&self) -> &[f32] {
        &self.own.pending
    }

    /// Number of traffic carrier receivers running.
    #[cfg(test)]
    pub fn traffic_runs(&self) -> usize {
        self.runs.len()
    }

    /// Processes a wideband block: each closed call goes to `out` as an event, on the channel
    /// at `center_freq` plus the VFO's offset; the decoded voice waits in the buffers.
    pub fn process(&mut self, block: &[Cf32], center_freq: f64, out: &mut Vec<Event>) {
        let started = Instant::now();
        self.rx.process(block, &mut self.bursts);
        self.handle_bursts(center_freq, out);
        self.process_runs(block);
        self.record(block);
        self.samples += block.len() as u64;
        self.close_idle_carriers();
        self.busy_s += started.elapsed().as_secs_f64();
    }

    /// End of the stream: delivers the last burst, the open traffic segments and the still
    /// open calls.
    pub fn finish(&mut self, center_freq: f64, out: &mut Vec<Event>) {
        self.rx.finish(&mut self.bursts);
        self.handle_bursts(center_freq, out);
        self.mac.finish();
        self.upper.finish();
        self.traffic.finish(&mut self.traffic_events);
        self.drain_traffic();
        self.tracker.finish(&mut self.closed);
        self.drain_calls(center_freq, out);
        self.finish_runs();
        let mut actions = Vec::new();
        self.trunk.finish(&mut actions);
        for action in actions {
            if let Action::Drop { call } = action {
                self.drop(call);
            }
        }
    }

    /// Takes up to `out.len()` samples of decoded voice from the buffer, in order, padding
    /// with silence when the buffer is empty. The VFO's demodulated audio is replaced: a
    /// digital voice decoder plays only the speech it decoded. When the trunk tracker follows
    /// calls, the selected one is played; otherwise the calls on the VFO's own carrier.
    pub fn audio(&mut self, out: &mut [f32]) {
        if let Some(call) = self.effective()
            && let Some(voice) = self.voice.get_mut(&call)
        {
            voice.audio(out);
            return;
        }
        self.own.audio(out);
    }

    /// Bursts → MAC low → blocks → MAC high → TM-SDU → level 3 → calls, the traffic and the
    /// trunk tracker.
    fn handle_bursts(&mut self, center_freq: f64, out: &mut Vec<Event>) {
        for burst in self.bursts.drain(..) {
            self.mac.push(&burst, &mut self.blocks);
        }
        for block in std::mem::take(&mut self.blocks) {
            if let Some(Content::Mac(MacPdu::SysInfo(si))) = block.content {
                self.traffic.set_sysinfo(si);
                self.trunk.set_sysinfo(si);
            }
            self.traffic.block(&block, &mut self.traffic_events);
            self.drain_traffic();
            self.upper.push(&block, &mut self.upper_events);
            for e in std::mem::take(&mut self.upper_events) {
                if let UpperEvent::Sdu(sdu) = &e {
                    self.traffic.sdu(sdu, &mut self.traffic_events);
                    self.drain_traffic();
                    self.tracker.push(sdu, &mut self.closed);
                    self.track(sdu, center_freq);
                    if let Some(L3::Cmce(Cmce::SdsData(d))) = &sdu.l3 {
                        let at = unix_s();
                        let ev = sds_event(d, center_freq + self.offset_hz, at);
                        self.push_activity(ActivityEvent::Sds(SdsEventData {
                            unix_s: at,
                            detail: ev.detail.clone(),
                            summary: ev.content.clone(),
                            notes: ev.notes.clone(),
                        }));
                        out.push(ev);
                    }
                    if let Some(L3::Cmce(Cmce::Status(st))) = &sdu.l3 {
                        let at = unix_s();
                        let ev = status_event(st, center_freq + self.offset_hz, at);
                        self.push_activity(ActivityEvent::Status(SdsEventData {
                            unix_s: at,
                            detail: ev.detail.clone(),
                            summary: ev.content.clone(),
                            notes: ev.notes.clone(),
                        }));
                        out.push(ev);
                    }
                    self.mm_and_mle(sdu, center_freq + self.offset_hz, out);
                    // Packet data: every SN PDU in the activity stream; only the PDP context
                    // PDUs (activation, deactivation, reject) in the event panel and log, so
                    // that a data transfer does not flood them.
                    if let Some(L3::Sndcp(sn)) = &sdu.l3 {
                        let at = unix_s();
                        self.push_activity(ActivityEvent::Data(MmEventData {
                            unix_s: at,
                            detail: sn.summary(),
                        }));
                        if sn.pdu.is_context() {
                            out.push(sndcp_event(sn, center_freq + self.offset_hz, at));
                        }
                    }
                }
            }
            self.drain_calls(center_freq, out);
        }
    }

    /// A TM-SDU of the main carrier: feeds the trunk tracker and wires its actions.
    fn track(&mut self, sdu: &TmSdu, center_freq: f64) {
        let mut actions = Vec::new();
        self.trunk.push(sdu, &mut actions);
        for action in actions {
            match action {
                Action::Follow(f) => {
                    self.followed = true;
                    self.follow(f, center_freq);
                }
                Action::Drop { call } => self.drop(call),
            }
        }
    }

    /// True once, right after the trunk tracker followed a call: the engine reads it to
    /// trigger an IQ capture. Cleared when read.
    pub fn take_followed(&mut self) -> bool {
        std::mem::take(&mut self.followed)
    }

    /// Follows a call on another carrier: starts its [`TrafficRun`] and records the marker.
    /// A newly started receiver is pre-rolled with the recent band history so its burst sync
    /// locks before the call's first voice; the segments recovered by the pre-roll belong to
    /// earlier traffic and are discarded.
    fn follow(&mut self, f: Follow, center_freq: f64) {
        if !self.runs.contains_key(&f.carrier) {
            let offset = f.freq_hz - center_freq;
            match TrafficRun::start(self.sample_rate, offset) {
                Ok(run) => {
                    self.runs.insert(f.carrier, run);
                }
                Err(e) => {
                    // TEMP: trunk diagnostics.
                    eprintln!(
                        "TETRA-TRUNK follow failed carrier={} offset={:.0} Hz: {e}",
                        f.carrier, offset
                    );
                    return;
                }
            }
            if !self.history.is_empty() {
                self.run_events.clear();
                if let Some(run) = self.runs.get_mut(&f.carrier) {
                    let (older, newer) = self.history.as_slices();
                    run.process(older, &mut self.run_events);
                    run.process(newer, &mut self.run_events);
                }
                self.run_events.clear();
            }
        }
        self.active_at.insert(f.carrier, self.samples);
        self.markers
            .entry(f.carrier)
            .or_default()
            .insert(f.marker, f.call);
        self.voice.entry(f.call).or_insert_with(Voice::new);
        // TEMP: trunk diagnostics.
        eprintln!(
            "TETRA-TRUNK follow call={} carrier={} freq={:.4} MHz TN={:04b} marker={} runs={}",
            f.call,
            f.carrier,
            f.freq_hz / 1e6,
            f.timeslots,
            f.marker,
            self.runs.len()
        );
    }

    /// Drops a call: its marker and its voice go away, and so does the receiver of a carrier
    /// no other call uses.
    fn drop(&mut self, call: u16) {
        // TEMP: trunk diagnostics.
        eprintln!("TETRA-TRUNK drop call={call}");
        for markers in self.markers.values_mut() {
            markers.retain(|_, c| *c != call);
        }
        self.voice.remove(&call);
        let unused: Vec<u16> = self
            .runs
            .keys()
            .filter(|carrier| self.markers.get(carrier).is_none_or(HashMap::is_empty))
            .copied()
            .collect();
        for carrier in unused {
            self.close_carrier(carrier);
        }
    }

    /// Closes the carriers that delivered no TCH block of a followed call for
    /// [`TRAFFIC_IDLE_S`]: their release was missed.
    fn close_idle_carriers(&mut self) {
        let idle = (TRAFFIC_IDLE_S * self.sample_rate) as u64;
        let stale: Vec<u16> = self
            .runs
            .keys()
            .filter(|carrier| {
                let at = self.active_at.get(carrier).copied().unwrap_or(0);
                self.samples.saturating_sub(at) > idle
            })
            .copied()
            .collect();
        for carrier in stale {
            self.close_carrier(carrier);
        }
    }

    /// Stops the receiver of a carrier and forgets the calls still marked on it.
    fn close_carrier(&mut self, carrier: u16) {
        self.runs.remove(&carrier);
        self.active_at.remove(&carrier);
        for call in self
            .markers
            .remove(&carrier)
            .unwrap_or_default()
            .into_values()
        {
            let elsewhere = self
                .markers
                .values()
                .any(|m| m.values().any(|c| *c == call));
            if !elsewhere {
                self.voice.remove(&call);
            }
        }
    }

    /// The traffic carriers: each TCH block becomes the voice of the call that owns its
    /// marker as soon as it arrives, like the VFO's own carrier, so the head of a
    /// transmission is not lost to the pending cap or delayed by a whole transmission.
    fn process_runs(&mut self, block: &[Cf32]) {
        let mut done: Vec<(u16, TrafficEvent)> = Vec::new();
        for (carrier, run) in &mut self.runs {
            self.run_events.clear();
            run.process(block, &mut self.run_events);
            done.extend(self.run_events.drain(..).map(|e| (*carrier, e)));
        }
        for (carrier, event) in done {
            self.push_event(carrier, event);
        }
    }

    /// Appends the last wideband block to the history, dropping the oldest samples past
    /// [`PREROLL_S`].
    fn record(&mut self, block: &[Cf32]) {
        self.history.push(block);
    }

    /// Decodes one traffic event of a carrier: a TCH block becomes the voice of the call
    /// that owns its usage marker, as soon as it arrives.
    fn push_event(&mut self, carrier: u16, event: TrafficEvent) {
        let TrafficEvent::Block {
            at_s,
            slot,
            time,
            channel: Channel::Tch,
            half,
            marker: Some(marker),
            bits,
        } = event
        else {
            return;
        };
        let Some(call) = self
            .markers
            .get(&carrier)
            .and_then(|m| m.get(&marker))
            .copied()
        else {
            return;
        };
        self.active_at.insert(carrier, self.samples);
        if let Some(voice) = self.voice.get_mut(&call) {
            voice.push_blocks(&[TchBlock {
                at_s,
                slot,
                time,
                half,
                bits,
            }]);
        }
    }

    /// End of the stream: the last traffic events of every traffic carrier.
    fn finish_runs(&mut self) {
        let mut done: Vec<(u16, TrafficEvent)> = Vec::new();
        for (carrier, run) in &mut self.runs {
            self.run_events.clear();
            run.finish(&mut self.run_events);
            done.extend(self.run_events.drain(..).map(|e| (*carrier, e)));
        }
        for (carrier, event) in done {
            self.push_event(carrier, event);
        }
    }

    /// The traffic events of the VFO's own carrier. Each TCH block becomes voice as soon as
    /// it arrives, so the head of a transmission is not lost to the pending cap (which keeps
    /// only about one second) or delayed by a whole transmission. Only the blocks whose usage
    /// marker already belongs to a call are decoded: segments without a call (the simulator's
    /// random traffic) carry no speech worth playing, like the `cli`, which decodes only the
    /// calls' TCH. A finished segment goes to its call for the reporting.
    fn drain_traffic(&mut self) {
        for e in std::mem::take(&mut self.traffic_events) {
            match e {
                TrafficEvent::Block {
                    at_s,
                    slot,
                    time,
                    channel: Channel::Tch,
                    half,
                    marker,
                    bits,
                } => {
                    let Some(m) = marker else { continue };
                    if self.traffic.marker_call(m).is_none() {
                        continue;
                    }
                    self.own.push_blocks(&[TchBlock {
                        at_s,
                        slot,
                        time,
                        half,
                        bits,
                    }]);
                }
                TrafficEvent::End(segment) => self.tracker.traffic(&segment),
                _ => {}
            }
        }
    }

    /// Closed calls become events, at the channel frequency.
    fn drain_calls(&mut self, center_freq: f64, out: &mut Vec<Event>) {
        let freq_hz = center_freq + self.offset_hz;
        let now = unix_s();
        let closed: Vec<Call> = std::mem::take(&mut self.closed);
        for call in closed {
            let row = TrunkCall {
                call: call.id,
                priority: call.priority.unwrap_or(0),
                carrier: call.carrier.unwrap_or(0),
                freq_hz,
                timeslots: call.timeslots.unwrap_or(0),
                marker: call.marker.unwrap_or(0),
                encrypted: call.encrypted == Some(true),
                unix_s: now,
                selected: false,
                hold: false,
                lockout: false,
            };
            self.push_activity(ActivityEvent::Voice(row));
            out.push(event(&call, freq_hz, now));
        }
    }

    /// Appends to the activity stream, dropping the oldest rows beyond the panel capacity.
    /// MM and MLE PDUs of a TM-SDU: activity stream rows and events.
    fn mm_and_mle(&mut self, sdu: &TmSdu, freq_hz: f64, out: &mut Vec<Event>) {
        let at = unix_s();
        match &sdu.l3 {
            // Security PDUs: every one in the activity stream (type and clear fields); only
            // the outcome of an authentication and disable/enable in the event panel.
            Some(L3::Mm(mm)) if mm.is_security() => {
                self.push_activity(ActivityEvent::Sec(MmEventData {
                    unix_s: at,
                    detail: security_text(mm, sdu.ssi),
                }));
                if is_security_event(mm) {
                    out.push(security_event(mm, sdu.ssi, freq_hz, at));
                }
            }
            // A PDU cut short: in the stream only.
            Some(L3::Mm(mm @ Mm::Truncated(_))) => {
                self.push_activity(ActivityEvent::Mm(MmEventData {
                    unix_s: at,
                    detail: format!("MM {}", mm.detail()),
                }));
            }
            Some(L3::Mm(mm)) if !matches!(mm, Mm::Other { .. }) => {
                let ev = mm_event(mm, freq_hz, at);
                self.push_activity(ActivityEvent::Mm(MmEventData {
                    unix_s: at,
                    detail: ev.detail.clone(),
                }));
                out.push(ev);
            }
            // MLE: the events in the stream, the cell changes in the event panel; the
            // extended broadcast (periodic) only in the panel, and only when it changes.
            Some(L3::Mle(mle)) => {
                if mle.is_event() {
                    self.push_activity(ActivityEvent::Cell(MmEventData {
                        unix_s: at,
                        detail: mle.detail(),
                    }));
                }
                let new_ext = matches!(mle, Mle::BroadcastExt(_))
                    && self.last_broadcast_ext.as_deref() != Some(mle.detail().as_str());
                if new_ext {
                    self.last_broadcast_ext = Some(mle.detail());
                }
                if is_cell_event(mle) || new_ext {
                    out.push(cell_event(mle, freq_hz, at));
                }
            }
            _ => {}
        }
    }

    fn push_activity(&mut self, event: ActivityEvent) {
        self.activity.push(event);
        if self.activity.len() > PANEL_CAPACITY {
            self.activity.remove(0);
        }
    }

    /// The call that is actually played: the selection if still followed, otherwise the
    /// highest-priority followed call.
    fn effective(&self) -> Option<u16> {
        if let Some(call) = self.selected
            && self.voice.contains_key(&call)
        {
            return Some(call);
        }
        self.highest_priority()
    }

    /// The followed calls available for playback, as `(priority, id)`: the locked-out ones
    /// are excluded, and when any call is held only the held ones remain. The priority is the
    /// UI override when set, otherwise the D-SETUP one.
    fn playable(&self) -> Vec<(u8, u16)> {
        let mut calls: Vec<(u8, u16)> = self
            .trunk
            .following()
            .filter(|(id, _)| self.voice.contains_key(*id))
            .filter(|(id, _)| !self.lockout.contains(*id))
            .map(|(id, c)| (self.priority.get(id).copied().unwrap_or(c.priority), *id))
            .collect();
        let held: Vec<(u8, u16)> = calls
            .iter()
            .copied()
            .filter(|(_, id)| self.hold.contains(id))
            .collect();
        if !held.is_empty() {
            calls = held;
        }
        calls
    }

    /// The highest-priority followed call, ties broken by the lowest id.
    fn highest_priority(&self) -> Option<u16> {
        let mut calls = self.playable();
        calls.sort_by_key(|&(priority, id)| (std::cmp::Reverse(priority), id));
        calls.into_iter().map(|(_, id)| id).next()
    }
}

/// Brings a VFO's decoding in line with the request and its channel. With `restart` it
/// restarts from scratch (center changed); with the channel moved or `wanted` false the old
/// decoding closes too, and its still open calls come out as events in `out`. Returns the
/// error if the new decoding cannot start (sample rate too low for TETRA, channel outside
/// the band).
pub fn sync_tetra(
    run: &mut Option<TetraRun>,
    wanted: bool,
    restart: bool,
    sample_rate: f64,
    offset_hz: f64,
    center_freq: f64,
    out: &mut Vec<Event>,
) -> Option<String> {
    let moved = run.as_ref().is_some_and(|r| r.offset_hz() != offset_hz);
    if restart || moved || !wanted {
        if let Some(old) = run.as_mut() {
            old.finish(center_freq, out);
        }
        *run = None;
    }
    if wanted && run.is_none() {
        match TetraRun::start(sample_rate, offset_hz) {
            Ok(started) => *run = Some(started),
            Err(e) => return Some(e),
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tuning centre for the sync tests.
    const CENTER_HZ: f64 = 472_400_000.0;

    fn follow_on(carrier: u16, call: u16, marker: u8) -> Follow {
        Follow {
            call,
            carrier,
            timeslots: 0b0100,
            marker,
            freq_hz: CENTER_HZ + 25_000.0,
        }
    }

    #[test]
    fn a_traffic_carrier_stops_when_its_last_call_is_dropped() {
        let mut run = TetraRun::start(200_000.0, 0.0).unwrap();
        run.follow(follow_on(7, 20, 11), CENTER_HZ);
        run.follow(follow_on(7, 21, 12), CENTER_HZ);
        assert_eq!(run.traffic_runs(), 1);
        // Another call still uses the carrier: its receiver keeps running.
        run.drop(20);
        assert_eq!(run.traffic_runs(), 1);
        run.drop(21);
        assert_eq!(run.traffic_runs(), 0);
        assert!(run.voice.is_empty());
        // The carrier can be followed again later.
        run.follow(follow_on(7, 22, 13), CENTER_HZ);
        assert_eq!(run.traffic_runs(), 1);
    }

    #[test]
    fn an_idle_traffic_carrier_is_closed_after_the_timeout() {
        let mut run = TetraRun::start(200_000.0, 0.0).unwrap();
        run.follow(follow_on(7, 20, 11), CENTER_HZ);
        let idle = (TRAFFIC_IDLE_S * 200_000.0) as u64;
        run.samples += idle;
        run.close_idle_carriers();
        assert_eq!(run.traffic_runs(), 1);
        run.samples += 1;
        run.close_idle_carriers();
        assert_eq!(run.traffic_runs(), 0);
        assert!(run.voice.is_empty());
        assert!(run.markers.is_empty());
    }

    #[test]
    fn mm_and_mle_pdus_go_to_the_right_rows_and_events() {
        use heterodyne_decoders::tetra::l3::{
            Authentication, BroadcastExt, ChannelCharacteristics, ChannelClass, L3, Mle, Mm,
            NewCell, PrepareFail,
        };
        use heterodyne_decoders::tetra::pdu::Address;

        let mut run = TetraRun::start(200_000.0, 0.0).unwrap();
        let sdu = |l3: L3| TmSdu {
            at_s: 0.0,
            slot: 0,
            time: None,
            channel: Channel::SchF,
            address: Address::Ssi(1_060_033),
            ssi: Some(1_060_033),
            encryption_mode: 0,
            fragments: 1,
            chan_alloc: None,
            slot_grant: None,
            bits: Vec::new(),
            llc: None,
            l3: Some(l3),
        };
        let mut out = Vec::new();
        let feed = |run: &mut TetraRun, l3: L3, out: &mut Vec<Event>| {
            run.mm_and_mle(&sdu(l3), 462_250_000.0, out);
        };
        // Authentication demand: a SEC row with the SSI, no event.
        let demand = Authentication::Demand {
            elements: Vec::new(),
        };
        feed(&mut run, L3::Mm(Mm::Authentication(demand)), &mut out);
        assert!(out.is_empty());
        // Result: row and TETRA AUTH event.
        let result = Authentication::Result {
            success: true,
            mutual: false,
            elements: Vec::new(),
        };
        feed(&mut run, L3::Mm(Mm::Authentication(result)), &mut out);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].protocol, "TETRA AUTH");
        assert_eq!(
            out[0].detail,
            "D-AUTHENTICATION RESULT  successful  SSI 1060033"
        );
        assert_eq!(out[0].freq_hz, 462_250_000.0);
        // A truncated security PDU is SEC; another truncated MM is MM; neither is an event.
        feed(&mut run, L3::Mm(Mm::Truncated(1)), &mut out);
        feed(&mut run, L3::Mm(Mm::Truncated(5)), &mut out);
        assert_eq!(out.len(), 1);
        // D-NEW CELL: CELL row and TETRA CELL event; D-RESTORE FAIL: row only.
        let new_cell = Mle::NewCell(NewCell {
            channel_command: 1,
            sdu: None,
        });
        feed(&mut run, L3::Mle(new_cell), &mut out);
        feed(&mut run, L3::Mle(Mle::RestoreFail(3)), &mut out);
        assert_eq!(out.len(), 2);
        assert_eq!(out[1].protocol, "TETRA CELL");
        assert_eq!(out[1].detail, "D-NEW CELL  change channel immediately");
        let fail = Mle::PrepareFail(PrepareFail {
            cause: 2,
            sdu: None,
        });
        feed(&mut run, L3::Mle(fail), &mut out);
        assert_eq!(out.len(), 3);
        assert_eq!(
            out.remove(2).detail,
            "D-PREPARE FAIL  MS not allowed on cell"
        );
        // Extended broadcast: no row, an event the first time and when it changes.
        let ext = BroadcastExt::default();
        feed(&mut run, L3::Mle(Mle::BroadcastExt(ext.clone())), &mut out);
        feed(&mut run, L3::Mle(Mle::BroadcastExt(ext.clone())), &mut out);
        assert_eq!(out.len(), 3);
        let mut changed = ext;
        changed.classes.push(ChannelClass {
            id: 1,
            characteristics: ChannelCharacteristics {
                modulation: 0,
                bandwidth: 0,
                max_ms_power: 4,
                min_rx_level: 3,
            },
            relative_power: 16,
        });
        feed(
            &mut run,
            L3::Mle(Mle::BroadcastExt(changed.clone())),
            &mut out,
        );
        feed(&mut run, L3::Mle(Mle::BroadcastExt(changed)), &mut out);
        assert_eq!(out.len(), 4);
        assert!(out[3].detail.contains("class 1"), "{}", out[3].detail);

        let rows: Vec<String> = run.activity.iter().map(ActivityEvent::copy_line).collect();
        let badges: Vec<&str> = run.activity.iter().map(ActivityEvent::badge).collect();
        assert_eq!(
            badges,
            ["SEC", "SEC", "SEC", "MM", "CELL", "CELL", "CELL"],
            "{rows:?}"
        );
        assert!(
            rows[0].ends_with("D-AUTHENTICATION DEMAND  challenge and seed present  SSI 1060033")
        );
        assert!(rows[2].ends_with("D-AUTHENTICATION  (truncated)  SSI 1060033"));
        assert!(
            rows[3].ends_with("MM D-LOCATION UPDATE ACCEPT  (truncated)"),
            "{}",
            rows[3]
        );
        assert!(rows[5].ends_with("D-RESTORE FAIL  restoration cannot be done on cell"));
    }

    #[test]
    fn a_tch_block_is_decoded_as_soon_as_it_arrives() {
        use heterodyne_decoders::tetra::l3::{BasicService, Cmce, L3, Setup};
        use heterodyne_decoders::tetra::pdu::{AccessAssign, Address, TdmaTime};

        let mut run = TetraRun::start(200_000.0, 0.0).unwrap();

        // A D-SETUP to the group 9001 with the usage marker 11 maps marker 11 to call 12.
        let setup = TmSdu {
            at_s: 0.0,
            slot: 0,
            time: Some(TdmaTime {
                tn: 1,
                fn_: 1,
                mn: 1,
            }),
            channel: Channel::SchF,
            address: Address::SsiUsage(9001, 11),
            ssi: Some(9001),
            encryption_mode: 0,
            fragments: 1,
            chan_alloc: None,
            slot_grant: None,
            bits: Vec::new(),
            llc: None,
            l3: Some(L3::Cmce(Cmce::Setup(Setup {
                call: 12,
                timeout: 0,
                hook: false,
                duplex: false,
                service: BasicService(0),
                grant: 0,
                permission: false,
                priority: 0,
                notification: None,
                temporary: None,
                calling: None,
                facility: Vec::new(),
            }))),
        };
        run.traffic.sdu(&setup, &mut run.traffic_events);
        run.drain_traffic();

        // The AACH marks timeslot 2 as traffic with marker 11, then a full TCH block arrives.
        let aach = MacBlock {
            at_s: 0.0,
            slot: 1,
            time: Some(TdmaTime {
                tn: 2,
                fn_: 1,
                mn: 1,
            }),
            channel: Channel::Aach,
            half: 0,
            ok: true,
            corrected: 0,
            info: Vec::new(),
            content: Some(Content::AccessAssign(AccessAssign::parse(
                0b10_001011_000000,
                false,
            ))),
        };
        run.traffic.block(&aach, &mut run.traffic_events);
        run.drain_traffic();

        let tch = MacBlock {
            at_s: 0.0,
            slot: 1,
            time: Some(TdmaTime {
                tn: 2,
                fn_: 1,
                mn: 1,
            }),
            channel: Channel::Tch,
            half: 0,
            ok: false,
            corrected: 0,
            info: vec![0u8; 432],
            content: None,
        };
        run.traffic.block(&tch, &mut run.traffic_events);
        run.drain_traffic();

        // No segment has ended: the voice is already decoded, because the block is decoded
        // as it arrives instead of waiting for the end of the transmission.
        assert!(
            !run.pending().is_empty(),
            "the TCH block was not decoded in streaming"
        );
    }

    #[test]
    fn sync_reports_a_channel_that_cannot_start() {
        let mut run = None;
        let mut out = Vec::new();
        // 30 kHz of channel do not fit at ±115 kHz with the center at 115 kHz.
        let e = sync_tetra(
            &mut run, true, false, 250_000.0, 115_000.0, CENTER_HZ, &mut out,
        )
        .unwrap();
        assert!(e.starts_with("TETRA not started: "), "{e}");
        assert!(run.is_none());
        // Sample rate too low for the 18 kbaud modem.
        let e = sync_tetra(&mut run, true, false, 40_000.0, 0.0, CENTER_HZ, &mut out).unwrap();
        assert!(e.starts_with("TETRA not started: "), "{e}");
        // After an error a good request starts and the error goes away.
        assert_eq!(
            sync_tetra(&mut run, true, false, 250_000.0, 0.0, CENTER_HZ, &mut out),
            None
        );
        assert!(run.is_some());
        // A channel that cannot start still closes the old one.
        let e = sync_tetra(
            &mut run, true, false, 250_000.0, 115_000.0, CENTER_HZ, &mut out,
        );
        assert!(e.is_some() && run.is_none());
    }
}
