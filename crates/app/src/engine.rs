//! Receive engine: runs on its own thread, sends ready spectrum rows to the UI,
//! runs all VFOs on the same stream, mixes and plays those being listened to and records those
//! that ask for it.
//!
//! Samples come from a [`Source`]: it sets the pace, whether a receiver or a
//! recording played back in real time.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, OnceLock};
use std::thread::JoinHandle;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use anyhow::{Context, Result};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::{DataType, Meta, Writer};
use heterodyne_core::wav::WavWriter;
use heterodyne_decoders::pocsag::{Content, ContentMode, PocsagReceiver, Received};
use heterodyne_decoders::rds::RdsDecoder;
use heterodyne_dsp::spectrum::Spectrum;
use heterodyne_dsp::{AUDIO_RATE, Mode, NrConfig, Vfo, VfoConfig, VoiceConfig};
use heterodyne_source::rtl_tcp::{DEFAULT_SAMPLE_RATE, R820T_GAINS_DB};
use heterodyne_source::{
    FULL_FREQ_RANGE_HZ, FileOptions, Gain, Source, SourceInfo, SourceSpec, Tuning, open, read_full,
};
use heterodyne_trunk::{DmrSite, DmrWidebandScanner, LcnTable};

use crate::acars::{AIRCRAFT_TTL_S, AcarsReport, AircraftTable};
use crate::acars_run::{AcarsRun, Closing, sync_acars};
use crate::adsb::{AdsbReport, REPORT_EVERY_S};
use crate::adsb_run::{AdsbRun, sync_adsb};
use crate::aprs::{AprsReport, STATION_TTL_S, StationTable};
use crate::aprs_run::{AprsRun, sync_aprs};
use crate::audio::{AudioOut, AudioReport};
use crate::config::Paths;
use crate::dmr::{DmrReport, DmrStatus};
use crate::dmr_run::{DmrRun, sync_dmr};
use crate::edacs::{EdacsReport, EdacsStatus};
use crate::edacs_run::{EdacsRun, sync_edacs};
use crate::events::{Event, EventLog};
use crate::flex_run::{FlexRun, sync_flex};
use crate::iq_history::IqHistory;
use crate::ism_run::{IsmRun, sync_ism};
use crate::mixer::{MixInput, Mixer};
use crate::recording::{
    audio_file_name, audio_present, hold_blocks, iq_file_stem, next_closed_blocks, should_write,
};
use crate::tetra::{TetraStatus, TrunkReport};
use crate::tetra_run::{TetraRun, sync_tetra};
use crate::voice_settings::{audio_after_close_s, voice_config};

/// Number of bins in each spectrum row.
pub const FFT_SIZE: usize = 2048;
/// Spectrum rows produced per second.
pub const ROWS_PER_SECOND: f64 = 40.0;
/// Source name when the engine is idle.
pub const IDLE_SOURCE_NAME: &str = "no source";
/// Interval between attempts to reopen a failed audio stream.
const AUDIO_RETRY: std::time::Duration = std::time::Duration::from_secs(2);

/// A VFO as requested by the UI.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VfoSpec {
    pub id: u32,
    pub config: VfoConfig,
    /// Its audio goes to the audio device (it is not muted). Any number at a time: the mixer
    /// sums them.
    pub listen: bool,
    /// Linear volume of its audio in the mix, from 0 to 1 (before the master volume).
    pub volume: f32,
    /// It is the VFO selected in the UI: the trunking panels follow it.
    pub selected: bool,
    /// Its audio is saved to a WAV file.
    pub record: bool,
    /// When recording, does not write stretches with the squelch closed.
    pub skip_silence: bool,
    /// Voice band-pass and de-emphasis (NFM and AM), for listening and recording.
    pub voice_filter: bool,
    /// Automatic notch of narrow carriers in the NFM channel, before the demodulator.
    pub auto_notch: bool,
    /// Noise blanker threshold in dB above the mean power; `None` = off.
    pub noise_blanker: Option<f64>,
    /// Noise reduction of the audio, for listening and recording; `None` = off (always off
    /// in WFM).
    pub noise_reduction: Option<NrConfig>,
    /// Decodes POCSAG (512, 1200 and 2400 baud) on the VFO channel.
    pub pocsag: bool,
    /// Decodes APRS (AFSK at 1200 baud) on the VFO channel.
    pub aprs: bool,
    /// Decodes ACARS (MSK at 2400 bit/s on AM, 12.5 kHz channel) on the VFO channel.
    pub acars: bool,
    /// Decodes FLEX (1600, 3200 and 6400 bit/s, 20 kHz channel) on the VFO channel.
    pub flex: bool,
    /// Decodes ISM sensors (OOK at 433.92 MHz, 300 kHz channel) on the VFO channel.
    pub ism: bool,
    /// Decodes TETRA (π/4-DQPSK at 18 kbaud, 25 kHz channel) on the VFO channel.
    pub tetra: bool,
    /// Decodes EDACS (GFSK at 9600/4800 baud) and trunk tracking with analog NFM voice.
    pub edacs: bool,
    /// Decodes DMR (4FSK at 4800 baud, 12.5 kHz channel) on the VFO channel with the native
    /// AMBE+2 vocoder.
    pub dmr: bool,
    /// Call to listen to among those followed by the trunk tracker; `None` for the
    /// automatic choice (the highest priority).
    pub selected_call: Option<u16>,
}

/// Orders from the UI to the engine.
#[derive(Debug, Clone)]
pub enum Command {
    /// Complete list of VFOs: the engine creates, updates and removes accordingly.
    Vfos(Vec<VfoSpec>),
    /// Linear volume from 0 to 1.
    Volume(f32),
    /// New band center frequency, in Hz. Receivers only.
    CenterFreq(f64),
    Gain(Gain),
    Ppm(i32),
    /// Starts or stops wideband recording to a SigMF file.
    RecordIq(bool),
    /// Turns ADS-B decoding on the wideband on or off (center near 1090 MHz).
    Adsb(bool),
    /// Receiver station position for local CPR decoding and the radar; `None`
    /// goes back to the automatic estimate from global fixes.
    StationPosition(Option<(f64, f64)>),
    /// Changes hold, lockout and/or priority of a talkgroup in the trunk tracker shown by the
    /// trunking panels (see [`trunk_index`]). `None` leaves the value as it is.
    Trunk {
        call: u16,
        hold: Option<bool>,
        lockout: Option<bool>,
        priority: Option<u8>,
    },
    /// Replaces the EDACS trunk tracker LCN table (`0` as frequency removes the entry).
    EdacsTable(Vec<(u8, f64)>),
    /// Replaces the DMR control-channel site profiles.
    DmrSites(Vec<DmrSite>),
    /// Turns learning on or off for the DMR receivers currently running.
    DmrLearn(bool),
    /// Opens (or replaces) the source: the engine closes the current one, opens `spec`
    /// with `tuning` and resumes reading.
    OpenSource {
        spec: SourceSpec,
        tuning: Tuning,
    },
    /// Closes the current source: the engine goes back to idle, waiting for the next
    /// `OpenSource`.
    CloseSource,
    /// New sample rate of the receiver, in S/s, applied without closing the source: the VFOs
    /// keep their frequency and their audio, decoders and the IQ recording start again at the
    /// new rate. When idle it becomes the rate of the idle band.
    SampleRate(f64),
    /// Closes the source, recordings and decoders and terminates the engine thread.
    Shutdown,
}

/// RDS data of the station a WFM VFO is tuned to.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct RdsStatus {
    /// Program identification.
    pub pi: Option<u16>,
    /// Station name, with `_` in place of characters not yet received.
    pub name: String,
    /// RadioText ricevuto finora.
    pub text: String,
}

/// VFO status reported to the UI.
#[derive(Debug, Clone)]
pub struct VfoStatus {
    pub id: u32,
    /// Power in the channel in dBFS.
    pub level_dbfs: f32,
    pub squelch_open: bool,
    /// Secondi registrati finora, se sta registrando.
    pub recorded_s: Option<f32>,
    /// Present once at least one RDS group has arrived.
    pub rds: Option<RdsStatus>,
    /// Percentage of the channel samples blanked so far, while the noise blanker is on.
    pub blanked_pct: Option<f32>,
    /// Mean change of level from the noise reduction, in dB, while it is on.
    pub nr_db: Option<f32>,
    /// Number of narrow lines currently notched by the automatic notch, while it is on.
    pub auto_notch_lines: Option<usize>,
    /// The FM station is broadcasting in stereo (19 kHz pilot present).
    pub stereo: bool,
    /// TETRA cell status, when the VFO decodes it.
    pub tetra: Option<TetraStatus>,
    /// EDACS control channel status, when the VFO decodes it.
    pub edacs: Option<EdacsStatus>,
    /// DMR status, when the VFO decodes it.
    pub dmr: Option<DmrStatus>,
}

/// An update from the engine to the UI.
pub struct Frame {
    /// Spettro in dBFS, da -fs/2 a +fs/2.
    pub db: Vec<f32>,
    pub vfos: Vec<VfoStatus>,
    /// Last recording error, if any.
    pub recording_error: Option<String>,
    /// Samples lost by the source since startup.
    pub dropped_samples: u64,
    /// Present only in the last update: why the source stopped.
    pub source_error: Option<String>,
    /// Band center frequency this spectrum refers to.
    pub center_freq: f64,
    /// The source is sampling the antenna directly, without a tuner.
    pub direct_sampling: bool,
    /// Last failed command to the receiver.
    pub control_error: Option<String>,
    /// Audio output status, if there is a device.
    pub audio: Option<AudioReport>,
    /// Wideband seconds recorded so far, if IQ recording is running.
    pub iq_recorded_s: Option<f32>,
    /// Messages decoded since the previous update.
    pub events: Vec<Event>,
    /// Aircraft table and counters, about once a second with ADS-B on; once only,
    /// with `enabled` false, if it does not start.
    pub adsb: Option<AdsbReport>,
    /// APRS station table and counters, about once a second while a VFO
    /// has APRS on.
    pub aprs: Option<AprsReport>,
    /// ACARS aircraft table and counters, about once a second while a VFO
    /// has ACARS on.
    pub acars: Option<AcarsReport>,
    /// Calls followed by the TETRA trunk tracker of the VFO the panels follow (see
    /// [`trunk_index`]), and the selected call.
    pub trunk: Option<TrunkReport>,
    /// System, LCN table and calls of the EDACS trunk tracker of the VFO the panels follow.
    pub edacs: Option<EdacsReport>,
    /// Latest DMR call of the VFO the panels follow.
    pub dmr: Option<DmrReport>,
    /// Information about the current source: name, sample rate, center and whether it is
    /// live. When idle the name is "no source".
    pub info: SourceInfo,
    /// Gain scale of the current tuner; empty if it does not know it.
    pub gains_db: Vec<f64>,
}

pub struct Engine {
    pub info: SourceInfo,
    /// Receiver settings at startup.
    pub tuning: Tuning,
    /// Tuner gain scale in dB; empty if the source does not know it.
    pub gains_db: Vec<f64>,
    pub frames: async_channel::Receiver<Frame>,
    pub commands: Sender<Command>,
    /// Audio device format, or the reason there is no audio.
    pub audio_status: Arc<OnceLock<String>>,
    /// Handle of the engine thread, joined on drop.
    thread: Option<JoinHandle<()>>,
}

impl Engine {
    /// The engine started without a source.
    pub fn source_is_idle(&self) -> bool {
        self.info.name == IDLE_SOURCE_NAME
    }

    /// Starts the processing thread with explicit per-user directories. With `source` set to
    /// `None` the engine starts idle and waits for an `OpenSource` command; otherwise it processes
    /// the given source at once.
    pub fn start_with_paths(
        source: Option<Box<dyn Source>>,
        tuning: Tuning,
        vfos: Vec<VfoSpec>,
        volume: f32,
        paths: Paths,
    ) -> Result<Engine> {
        let info = match &source {
            Some(source) => source.info().clone(),
            None => idle_info(
                tuning.center_freq.unwrap_or(100_000_000.0),
                tuning.sample_rate.unwrap_or(DEFAULT_SAMPLE_RATE),
            ),
        };
        let gains_db = match &source {
            Some(source) => source.gains_db(),
            None => R820T_GAINS_DB.to_vec(),
        };
        let (frame_tx, frames) = async_channel::bounded(64);
        let (commands, command_rx) = channel();
        let audio_status = Arc::new(OnceLock::new());
        let worker = Worker {
            source,
            frames: frame_tx,
            commands: command_rx,
            audio_status: audio_status.clone(),
            specs: vfos,
            volume,
            info: info.clone(),
            gains_db: gains_db.clone(),
            edacs_table: LcnTable::default(),
            dmr_sites: Vec::new(),
            paths,
        };
        let thread = std::thread::Builder::new()
            .name("engine".into())
            .spawn(move || worker.run())
            .context("starting the engine thread")?;
        Ok(Engine {
            info,
            tuning,
            gains_db,
            frames,
            commands,
            audio_status,
            thread: Some(thread),
        })
    }
}

impl Drop for Engine {
    fn drop(&mut self) {
        // Unblock any pending frame send, then ask the worker to finalize recordings and
        // decoders and wait for it so shutdown closes files cleanly.
        self.frames.close();
        let _ = self.commands.send(Command::Shutdown);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// A VFO running inside the engine.
struct Slot {
    spec: VfoSpec,
    vfo: Vfo,
    /// WFM only.
    rds: Option<RdsDecoder>,
    /// POCSAG decoding, if requested, with the offset it was built at.
    pocsag: Option<(PocsagReceiver, f64)>,
    /// APRS decoding, if requested, and why it did not start.
    aprs: Option<AprsRun>,
    aprs_error: Option<String>,
    /// ACARS decoding, if requested, and why it did not start.
    acars: Option<AcarsRun>,
    acars_error: Option<String>,
    /// FLEX decoding, if requested. No pages pending: closing it is just dropping it.
    flex: Option<FlexRun>,
    /// ISM decoding, if requested. No readings pending: closing it is just dropping it.
    ism: Option<IsmRun>,
    /// TETRA decoding, if requested, with the voice for the VFO.
    tetra: Option<TetraRun>,
    /// EDACS decoding and trunk tracker, if requested.
    edacs: Option<EdacsRun>,
    /// DMR decoding and trunk tracker, if requested.
    dmr: Option<DmrRun>,
    writer: Option<WavWriter>,
    /// The file being written has two channels: the mode decides it at startup.
    writer_stereo: bool,
    recorded_samples: u64,
    /// Consecutive blocks that ended with the squelch closed (for "skip silence").
    closed_blocks: u32,
    /// Queue of its audio towards the mixer, while it is listened to.
    mix: MixInput,
}

/// Voice processing a VFO spec asks for.
fn spec_voice(spec: &VfoSpec) -> VoiceConfig {
    voice_config(&spec.config, spec.voice_filter, spec.noise_blanker)
}

/// A VFO ready to work, with its voice processing and noise reduction; in WFM with stereo
/// and with its RDS decoder.
fn build_vfo(
    sample_rate: f64,
    config: VfoConfig,
    voice: VoiceConfig,
    nr: Option<NrConfig>,
    auto_notch: bool,
) -> (Vfo, Option<RdsDecoder>) {
    let mut vfo = Vfo::new(sample_rate, config);
    vfo.set_voice(voice);
    // Called even when off: the VFO keeps the last second of audio, so that switching the
    // noise reduction on later is crossfaded without a hole.
    vfo.set_noise_reduction(nr);
    vfo.set_auto_notch(auto_notch);
    let rds = (config.mode == Mode::Wfm).then(|| {
        vfo.enable_mpx();
        vfo.enable_stereo();
        RdsDecoder::new(vfo.channel_rate())
    });
    (vfo, rds)
}

impl Slot {
    fn new(spec: VfoSpec, sample_rate: f64) -> Slot {
        let (vfo, rds) = build_vfo(
            sample_rate,
            spec.config,
            spec_voice(&spec),
            spec.noise_reduction,
            spec.auto_notch,
        );
        Slot {
            spec,
            vfo,
            rds,
            pocsag: None,
            aprs: None,
            aprs_error: None,
            acars: None,
            acars_error: None,
            flex: None,
            ism: None,
            tetra: None,
            edacs: None,
            dmr: None,
            writer: None,
            writer_stereo: false,
            recorded_samples: 0,
            closed_blocks: u32::MAX,
            mix: MixInput::default(),
        }
    }

    /// Puts the block of audio in the queue towards the mixer if the VFO is listened to;
    /// otherwise empties the queue, so a VFO taken off mute starts again without old audio.
    fn queue_audio(&mut self, pcm: &[f32]) {
        if self.spec.listen {
            self.mix.feed(pcm, self.vfo.stereo_difference());
        } else {
            self.mix.reset();
        }
    }

    /// Applies a new VFO configuration. Squelch and offset change in place, so filters and
    /// demodulator keep their state and the audio has no click; a new mode or bandwidth
    /// needs a new VFO, built with the voice processing of the spec. The voice settings
    /// change in place too (squelch tail kept, no hole in the audio), and so does the noise
    /// reduction (the level keeps the noise estimate, a new method is crossfaded in). Moving
    /// to another
    /// channel forgets the RDS station, changing only the squelch keeps it.
    fn set_config(&mut self, sample_rate: f64, spec: &VfoSpec) {
        let config = spec.config;
        let voice = spec_voice(spec);
        let old = self.vfo.config().offset_hz;
        if self.vfo.reconfigure(config) {
            if old != config.offset_hz {
                self.restart_rds();
            }
            self.vfo.set_voice(voice);
            self.vfo.set_noise_reduction(spec.noise_reduction);
            self.vfo.set_auto_notch(spec.auto_notch);
        } else {
            (self.vfo, self.rds) = build_vfo(
                sample_rate,
                config,
                voice,
                spec.noise_reduction,
                spec.auto_notch,
            );
        }
    }

    /// Builds the DSP and the decoders again for a new input sample rate. The recording and
    /// the queue towards the mixer stay, so listening and the WAV file go on; messages and
    /// calls still open are closed with `center_freq`.
    #[allow(clippy::too_many_arguments)]
    fn rebuild(
        &mut self,
        sample_rate: f64,
        center_freq: f64,
        table: &LcnTable,
        dmr_sites: &[DmrSite],
        sink: &mut Sink,
        error: &mut Option<String>,
        acars: &mut Closing<'_>,
    ) {
        (self.vfo, self.rds) = build_vfo(
            sample_rate,
            self.spec.config,
            spec_voice(&self.spec),
            self.spec.noise_reduction,
            self.spec.auto_notch,
        );
        self.sync_pocsag(sample_rate, center_freq, true, sink, error);
        self.sync_aprs(sample_rate, true);
        self.sync_acars(sample_rate, true, acars, sink, error);
        self.sync_flex(sample_rate, true, error);
        self.sync_ism(sample_rate, true, error);
        self.sync_tetra(sample_rate, center_freq, true, sink, error);
        self.sync_edacs(sample_rate, center_freq, true, table, sink, error);
        self.sync_dmr(sample_rate, center_freq, true, dmr_sites, sink, error);
    }

    /// Forgets the station received so far: do this when the VFO changes frequency.
    fn restart_rds(&mut self) {
        if self.rds.is_some() {
            self.rds = Some(RdsDecoder::new(self.vfo.channel_rate()));
        }
    }

    fn rds_status(&self) -> Option<RdsStatus> {
        let station = self.rds.as_ref()?.station();
        (station.groups() > 0).then(|| RdsStatus {
            pi: station.pi(),
            name: station.ps_partial(),
            text: station.radiotext(),
        })
    }

    /// Closes the POCSAG messages still open and delivers the events.
    fn finish_pocsag(&mut self, center_freq: f64, sink: &mut Sink, error: &mut Option<String>) {
        let Some((rx, offset)) = &mut self.pocsag else {
            return;
        };
        let mut done = Vec::new();
        rx.finish(&mut done);
        let freq = center_freq + *offset;
        for received in done {
            sink.emit(pocsag_event(&received, freq), error);
        }
    }

    /// Brings POCSAG decoding in line with the request and with the VFO channel.
    /// A message open before a channel change is closed and delivered.
    /// `center_freq` is the band center the closed events were heard at.
    fn sync_pocsag(
        &mut self,
        sample_rate: f64,
        center_freq: f64,
        restart: bool,
        sink: &mut Sink,
        error: &mut Option<String>,
    ) {
        let offset = self.spec.config.offset_hz;
        let stale = self
            .pocsag
            .as_ref()
            .is_some_and(|(_, built_at)| restart || *built_at != offset);
        if stale || (!self.spec.pocsag && self.pocsag.is_some()) {
            self.finish_pocsag(center_freq, sink, error);
            self.pocsag = None;
        }
        if self.spec.pocsag && self.pocsag.is_none() {
            match PocsagReceiver::standard(sample_rate, offset) {
                Ok(rx) => self.pocsag = Some((rx, offset)),
                Err(e) => *error = Some(format!("POCSAG not started: {e}")),
            }
        }
    }

    /// Brings APRS decoding in line with the request and with the VFO channel.
    fn sync_aprs(&mut self, sample_rate: f64, restart: bool) {
        sync_aprs(
            &mut self.aprs,
            &mut self.aprs_error,
            self.spec.aprs,
            restart,
            sample_rate,
            self.spec.config.offset_hz,
        );
    }

    /// Brings FLEX decoding in line with the request and with the VFO channel; if it does
    /// not start, the error goes where recording errors go.
    fn sync_flex(&mut self, sample_rate: f64, restart: bool, error: &mut Option<String>) {
        if let Some(e) = sync_flex(
            &mut self.flex,
            self.spec.flex,
            restart,
            sample_rate,
            self.spec.config.offset_hz,
        ) {
            *error = Some(e);
        }
    }

    /// Brings ISM decoding in line with the request and with the VFO channel; if it does
    /// not start, the error goes where recording errors go.
    fn sync_ism(&mut self, sample_rate: f64, restart: bool, error: &mut Option<String>) {
        if let Some(e) = sync_ism(
            &mut self.ism,
            self.spec.ism,
            restart,
            sample_rate,
            self.spec.config.offset_hz,
        ) {
            *error = Some(e);
        }
    }

    /// Brings TETRA decoding in line with the request and with the VFO channel; it closes
    /// and delivers open calls when it moves or turns off, and the error goes where
    /// recording errors go.
    /// `center_freq` is the band center the closed events were heard at.
    fn sync_tetra(
        &mut self,
        sample_rate: f64,
        center_freq: f64,
        restart: bool,
        sink: &mut Sink,
        error: &mut Option<String>,
    ) {
        let mut out = Vec::new();
        if let Some(e) = sync_tetra(
            &mut self.tetra,
            self.spec.tetra,
            restart,
            sample_rate,
            self.spec.config.offset_hz,
            center_freq,
            &mut out,
        ) {
            *error = Some(e);
        }
        if let Some(run) = self.tetra.as_mut() {
            run.select(self.spec.selected_call);
        }
        for event in out {
            sink.emit(event, error);
        }
    }

    /// Closes TETRA decoding and delivers the calls still open.
    fn finish_tetra(&mut self, center_freq: f64, sink: &mut Sink, error: &mut Option<String>) {
        let Some(run) = &mut self.tetra else {
            return;
        };
        let mut out = Vec::new();
        run.finish(center_freq, &mut out);
        for event in out {
            sink.emit(event, error);
        }
    }

    /// Brings EDACS decoding in line with the request and with the VFO channel, using the
    /// current LCN table; it closes and delivers open calls when it moves or turns off.
    /// `center_freq` is the band center the closed events were heard at.
    fn sync_edacs(
        &mut self,
        sample_rate: f64,
        center_freq: f64,
        restart: bool,
        table: &LcnTable,
        sink: &mut Sink,
        error: &mut Option<String>,
    ) {
        let mut out = Vec::new();
        if let Some(e) = sync_edacs(
            &mut self.edacs,
            self.spec.edacs,
            restart,
            sample_rate,
            self.spec.config.offset_hz,
            center_freq,
            table,
            &mut out,
        ) {
            *error = Some(e);
        }
        if let Some(run) = self.edacs.as_mut() {
            run.select(self.spec.selected_call);
        }
        for event in out {
            sink.emit(event, error);
        }
    }

    /// Closes EDACS decoding and delivers the calls still open.
    fn finish_edacs(&mut self, center_freq: f64, sink: &mut Sink, error: &mut Option<String>) {
        let Some(run) = &mut self.edacs else {
            return;
        };
        let mut out = Vec::new();
        run.finish(center_freq, &mut out);
        for event in out {
            sink.emit(event, error);
        }
    }

    /// Brings DMR decoding in line with the request and with the VFO channel; it closes and
    /// delivers open calls when it moves or turns off.
    #[allow(clippy::too_many_arguments)]
    fn sync_dmr(
        &mut self,
        sample_rate: f64,
        center_freq: f64,
        restart: bool,
        sites: &[DmrSite],
        sink: &mut Sink,
        error: &mut Option<String>,
    ) {
        let mut site = site_for(sites, center_freq + self.spec.config.offset_hz);
        if let Some(run) = self.dmr.as_ref() {
            let current = run.site();
            if site.learned.is_empty() && current.learn {
                site.learned = current.learned.clone();
            }
            if site.color_code.is_none() {
                site.color_code = current.color_code;
            }
            if site.network.is_none() {
                site.network = current.network;
            }
            if site.site.is_none() {
                site.site = current.site;
            }
        }
        let mut out = Vec::new();
        if let Some(e) = sync_dmr(
            &mut self.dmr,
            self.spec.dmr,
            restart,
            sample_rate,
            self.spec.config.offset_hz,
            center_freq,
            site.clone(),
            &mut out,
        ) {
            *error = Some(e);
        }
        if let Some(run) = self.dmr.as_mut() {
            run.set_site(site);
            run.select(self.spec.selected_call);
        }
        for event in out {
            sink.emit(event, error);
        }
    }

    /// Closes DMR decoding and delivers the calls still open.
    fn finish_dmr(&mut self, center_freq: f64, sink: &mut Sink, error: &mut Option<String>) {
        let Some(run) = &mut self.dmr else {
            return;
        };
        let mut out = Vec::new();
        run.finish(center_freq, &mut out);
        for event in out {
            sink.emit(event, error);
        }
    }

    /// Brings ACARS decoding in line with the request and with the VFO channel. ETB
    /// blocks waiting for the continuation, if decoding closes, come out as events.
    fn sync_acars(
        &mut self,
        sample_rate: f64,
        restart: bool,
        closing: &mut Closing<'_>,
        sink: &mut Sink,
        error: &mut Option<String>,
    ) {
        sync_acars(
            &mut self.acars,
            &mut self.acars_error,
            self.spec.acars,
            restart,
            sample_rate,
            self.spec.config.offset_hz,
            closing,
        );
        for event in closing.out.drain(..) {
            sink.emit(event, error);
        }
    }

    /// Closes ACARS messages still waiting for the continuation and delivers the events.
    fn finish_acars(
        &mut self,
        closing: &mut Closing<'_>,
        sink: &mut Sink,
        error: &mut Option<String>,
    ) {
        let Some(run) = &mut self.acars else {
            return;
        };
        run.finish(closing);
        for event in closing.out.drain(..) {
            sink.emit(event, error);
        }
    }

    fn stop_recording(&mut self) {
        if let Some(writer) = self.writer.take() {
            let _ = writer.finish();
        }
        self.recorded_samples = 0;
    }

    /// Closes the VFO for good: the audio recording ends and every decoder delivers what is
    /// still open, as heard at `center_freq`.
    fn close(
        &mut self,
        center_freq: f64,
        sink: &mut Sink,
        error: &mut Option<String>,
        acars: &mut Closing<'_>,
    ) {
        self.stop_recording();
        self.finish_pocsag(center_freq, sink, error);
        self.finish_acars(acars, sink, error);
        self.finish_tetra(center_freq, sink, error);
        self.finish_edacs(center_freq, sink, error);
        self.finish_dmr(center_freq, sink, error);
    }
}

/// Closes everything the source fed: the IQ recording and every VFO (see [`Slot::close`]).
/// The slots stay in place; the caller decides whether to clear them.
fn close_all(
    iq: &mut Option<IqRecording>,
    slots: &mut [Slot],
    center_freq: f64,
    sink: &mut Sink,
    error: &mut Option<String>,
    acars: &mut Closing<'_>,
) {
    finish_iq(iq, error);
    for slot in slots {
        slot.close(center_freq, sink, error, acars);
    }
}

/// The source information shown while no source is open.
fn idle_info(center_freq: f64, sample_rate: f64) -> SourceInfo {
    SourceInfo {
        name: IDLE_SOURCE_NAME.to_string(),
        sample_rate,
        center_freq,
        freq_range_hz: FULL_FREQ_RANGE_HZ,
        live: false,
    }
}

/// Outgoing events: they go to the log at once and to the UI with the next update.
struct Sink {
    events: Vec<Event>,
    log: EventLog,
}

impl Sink {
    fn emit(&mut self, event: Event, error: &mut Option<String>) {
        if let Err(e) = self.log.write(&event) {
            *error = Some(format!("event log not written: {e}"));
        }
        self.events.push(event);
    }
}

fn now_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// Event for a POCSAG message received on the channel at `freq_hz`.
fn pocsag_event(received: &Received, freq_hz: f64) -> Event {
    let m = &received.message;
    let (kind, text) = match m.content(ContentMode::Auto) {
        Content::Tone => ("TONE", String::new()),
        Content::Numeric(t) => ("NUM", t),
        Content::Alpha(t) => ("ALPHA", t),
    };
    let mut notes = Vec::new();
    if m.corrected_bits > 0 {
        notes.push(format!("{} corrected bits", m.corrected_bits));
    }
    if m.bad_codewords > 0 {
        notes.push(format!("{} unreadable codewords", m.bad_codewords));
    }
    Event {
        unix_s: now_s(),
        freq_hz,
        protocol: "POCSAG",
        detail: format!(
            "{}  RIC {}  F{}  {kind}",
            received.baud, m.address, m.function
        ),
        text,
        content: String::new(),
        notes: notes.join(", "),
    }
}

struct Worker {
    source: Option<Box<dyn Source>>,
    frames: async_channel::Sender<Frame>,
    commands: Receiver<Command>,
    audio_status: Arc<OnceLock<String>>,
    specs: Vec<VfoSpec>,
    volume: f32,
    /// Information about the current source (when idle, the stopped engine's).
    info: SourceInfo,
    /// Gain scale of the current tuner.
    gains_db: Vec<f64>,
    /// LCN table of the EDACS trunk tracker, shared by all VFOs.
    edacs_table: LcnTable,
    /// DMR site profiles, keyed by control-channel frequency.
    dmr_sites: Vec<DmrSite>,
    /// Per-user settings, log and recordings directories.
    paths: Paths,
}

/// Directory of the audio recordings in the current user's data directories.
pub fn recordings_dir() -> PathBuf {
    Paths::platform().recordings_dir
}

/// Directory of the daily event logs in the current user's log directory.
pub fn event_log_dir() -> PathBuf {
    Paths::platform().log_dir
}

/// Opens the recording file of a VFO: two channels in WFM, mono otherwise.
/// Also returns whether it has two channels.
fn open_writer(
    recordings_dir: &Path,
    spec: &VfoSpec,
    center_freq: f64,
) -> std::io::Result<(WavWriter, bool)> {
    let dir = recordings_dir;
    std::fs::create_dir_all(dir)?;
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let name = audio_file_name(
        now,
        center_freq + spec.config.offset_hz,
        spec.config.mode.name(),
    );
    let path = dir.join(name);
    let stereo = spec.config.mode == Mode::Wfm;
    let writer = if stereo {
        WavWriter::create_stereo(&path, AUDIO_RATE as u32)
    } else {
        WavWriter::create(&path, AUDIO_RATE as u32)
    };
    Ok((writer?, stereo))
}

/// Wideband recording in progress.
struct IqRecording {
    writer: Writer,
    datatype: DataType,
    sample_rate: f64,
    center_freq: f64,
    source_name: String,
}

impl IqRecording {
    /// Opens a new file in the recordings directory. From the receiver it saves in `cu8`, its
    /// native format; from a recording played back in `cf32_le`, to avoid losing precision.
    fn start(recordings_dir: &Path, info: &SourceInfo, center_freq: f64) -> Result<IqRecording> {
        let dir = recordings_dir;
        std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let datatype = if info.live {
            DataType::Cu8
        } else {
            DataType::Cf32Le
        };
        Ok(IqRecording {
            writer: Writer::create(&dir.join(iq_file_stem(now, center_freq)), datatype)?,
            datatype,
            sample_rate: info.sample_rate,
            center_freq,
            source_name: info.name.clone(),
        })
    }

    fn seconds(&self) -> f32 {
        (self.writer.samples_written() as f64 / self.sample_rate) as f32
    }

    /// Closes the file and writes its metadata.
    fn finish(self) -> Result<()> {
        let mut meta = Meta::new(self.datatype, self.sample_rate, self.center_freq);
        meta.global.recorder = Some(format!("heterodyne {}", env!("CARGO_PKG_VERSION")));
        meta.global.description = Some(format!("Recording from {}", self.source_name));
        self.writer.finish(meta)?;
        Ok(())
    }
}

/// Closes the IQ recording, if any, reporting any error.
fn finish_iq(iq: &mut Option<IqRecording>, error: &mut Option<String>) {
    if let Some(recording) = iq.take()
        && let Err(e) = recording.finish()
    {
        *error = Some(format!("IQ recording not closed: {e:#}"));
    }
}

/// Wideband seconds held in memory before the trigger.
const CAPTURE_PRE_S: f64 = 2.0;
/// Wideband seconds written after the trigger.
const CAPTURE_POST_S: f64 = 20.0;

/// Automatic IQ recording of a TETRA call: a pre-roll in memory plus a tail written
/// after the trigger, to capture the D-SETUP on the MCCH and the voice on the traffic
/// carrier without recording non-stop.
struct CallCapture {
    /// Pre-roll samples.
    pre: IqHistory,
    post_left: usize,
    recording: Option<IqRecording>,
    /// Directory where triggered captures are saved.
    recordings_dir: PathBuf,
}

impl CallCapture {
    fn new(sample_rate: f64, recordings_dir: PathBuf) -> Self {
        CallCapture {
            pre: IqHistory::new((sample_rate * CAPTURE_PRE_S) as usize),
            post_left: 0,
            recording: None,
            recordings_dir,
        }
    }

    /// Closes a capture in progress, if any, without rewinding the pre-roll.
    fn finish(&mut self, error: &mut Option<String>) {
        if let Some(recording) = self.recording.take()
            && let Err(e) = recording.finish()
        {
            *error = Some(format!("call recording not closed: {e:#}"));
        }
        self.post_left = 0;
    }

    /// Feeds a block; with `trigger` it starts a capture (pre-roll + tail), if there
    /// is not already one running. The pre-roll is kept only while `armed` (a VFO that can
    /// trigger is running); otherwise it is dropped, while a capture in progress still
    /// writes its tail.
    fn feed(
        &mut self,
        block: &[Cf32],
        armed: bool,
        trigger: bool,
        info: &SourceInfo,
        center_freq: f64,
        error: &mut Option<String>,
    ) {
        if trigger && self.recording.is_none() {
            match IqRecording::start(&self.recordings_dir, info, center_freq) {
                Ok(mut rec) => {
                    let (older, newer) = self.pre.as_slices();
                    for part in [older, newer] {
                        if !part.is_empty()
                            && let Err(e) = rec.writer.write(part)
                        {
                            *error = Some(format!("call recording interrupted: {e:#}"));
                            break;
                        }
                    }
                    eprintln!(
                        "TETRA-TRUNK capture start {:.1}s pre-roll + {:.1}s tail",
                        self.pre.len() as f64 / info.sample_rate,
                        CAPTURE_POST_S
                    );
                    self.recording = Some(rec);
                    self.post_left = (info.sample_rate * CAPTURE_POST_S) as usize;
                }
                Err(e) => *error = Some(format!("call recording not started: {e:#}")),
            }
        }
        if armed {
            self.pre.push(block);
        } else {
            self.pre.clear();
        }
        if let Some(rec) = &mut self.recording {
            if let Err(e) = rec.writer.write(block) {
                *error = Some(format!("call recording interrupted: {e:#}"));
                self.finish(error);
            } else {
                self.post_left = self.post_left.saturating_sub(block.len());
                if self.post_left == 0 {
                    eprintln!("TETRA-TRUNK capture done");
                    self.finish(error);
                }
            }
        }
    }
}

/// Context for closing pending ACARS messages: center frequency they were heard
/// at, clock and aircraft table.
fn acars_closing<'a>(
    center_freq: f64,
    clock: &Instant,
    table: &'a mut AircraftTable,
) -> Closing<'a> {
    Closing {
        center_freq,
        now_s: clock.elapsed().as_secs_f64(),
        table,
        out: Vec::new(),
    }
}

/// Picks the DMR site profile matching a control frequency, auto-creating an empty one.
fn site_for(sites: &[DmrSite], control_hz: f64) -> DmrSite {
    if let Some(site) = sites.iter().find(|site| site.matches_control(control_hz)) {
        return site.clone();
    }
    if let Some(site) = sites.iter().find(|site| site.control_hz <= 0.0) {
        let mut site = site.clone();
        site.control_hz = control_hz;
        if site.name == "DMR site" && control_hz > 0.0 {
            site.name = format!("{:.4} MHz", control_hz / 1e6);
        }
        return site;
    }
    DmrSite::new(control_hz)
}

/// Aligns the running VFOs with the requested list, keeping the state of unchanged ones.
#[allow(clippy::too_many_arguments)]
fn apply_specs(
    slots: &mut Vec<Slot>,
    specs: &[VfoSpec],
    sample_rate: f64,
    center_freq: f64,
    table: &LcnTable,
    dmr_sites: &[DmrSite],
    recordings_dir: &Path,
    sink: &mut Sink,
    error: &mut Option<String>,
    acars: &mut Closing<'_>,
) {
    let specs = active_specs(specs, sample_rate);
    slots.retain_mut(|slot| {
        let keep = specs.iter().any(|spec| spec.id == slot.spec.id);
        if !keep {
            slot.close(center_freq, sink, error, acars);
        }
        keep
    });
    for spec in &specs {
        let index = match slots.iter().position(|slot| slot.spec.id == spec.id) {
            Some(index) => {
                slots[index].set_config(sample_rate, spec);
                index
            }
            None => {
                slots.push(Slot::new(*spec, sample_rate));
                slots.len() - 1
            }
        };
        let slot = &mut slots[index];
        slot.spec = *spec;
        slot.sync_pocsag(sample_rate, center_freq, false, sink, error);
        slot.sync_aprs(sample_rate, false);
        slot.sync_acars(sample_rate, false, acars, sink, error);
        slot.sync_flex(sample_rate, false, error);
        slot.sync_ism(sample_rate, false, error);
        slot.sync_tetra(sample_rate, center_freq, false, sink, error);
        slot.sync_edacs(sample_rate, center_freq, false, table, sink, error);
        slot.sync_dmr(sample_rate, center_freq, false, dmr_sites, sink, error);
        match (spec.record, slot.writer.is_some()) {
            (true, false) => match open_writer(recordings_dir, spec, center_freq) {
                Ok((writer, stereo)) => {
                    slot.writer = Some(writer);
                    slot.writer_stereo = stereo;
                }
                Err(e) => *error = Some(format!("recording not started: {e}")),
            },
            (false, true) => slot.stop_recording(),
            _ => {}
        }
    }
}

/// The VFOs the engine runs at `sample_rate`: those whose channel lies inside the sampled band,
/// with the channel narrowed when it is too wide for the rate. The others keep their frequency
/// in the UI and wait, without audio or decoders, until the band covers them again.
fn active_specs(specs: &[VfoSpec], sample_rate: f64) -> Vec<VfoSpec> {
    specs
        .iter()
        .filter(|spec| spec.config.fits(sample_rate))
        .map(|spec| VfoSpec {
            config: spec.config.fitted_to(sample_rate),
            ..*spec
        })
        .collect()
}

/// Status frame sent when the source changes without producing spectrum: it tells the UI
/// the new info, the gain scale and any opening error.
#[allow(clippy::too_many_arguments)]
fn notice_frame(
    info: SourceInfo,
    gains_db: Vec<f64>,
    center_freq: f64,
    direct_sampling: bool,
    control_error: Option<String>,
    source_error: Option<String>,
    recording_error: Option<String>,
    audio: Option<AudioReport>,
    iq_recorded_s: Option<f32>,
    events: Vec<Event>,
) -> Frame {
    Frame {
        db: vec![-200.0; FFT_SIZE],
        vfos: Vec::new(),
        recording_error,
        dropped_samples: 0,
        source_error,
        center_freq,
        direct_sampling,
        control_error,
        audio,
        iq_recorded_s,
        events,
        adsb: None,
        aprs: None,
        acars: None,
        trunk: None,
        edacs: None,
        dmr: None,
        info,
        gains_db,
    }
}

/// Index of the VFO whose trunk tracker the trunking panels show, among those `wants` accepts:
/// the selected VFO if it is one of them, otherwise the first of them.
pub fn trunk_index<'a>(
    specs: impl IntoIterator<Item = &'a VfoSpec>,
    wants: impl Fn(&VfoSpec) -> bool,
) -> Option<usize> {
    let mut first = None;
    for (index, spec) in specs.into_iter().enumerate() {
        if !wants(spec) {
            continue;
        }
        if spec.selected {
            return Some(index);
        }
        first.get_or_insert(index);
    }
    first
}

/// Nominal audio samples in an input block of `input_samples` at `sample_rate`: the audio
/// clock of the mixer, independent of how many samples each VFO emits.
fn block_audio_samples(input_samples: usize, sample_rate: f64) -> usize {
    ((input_samples as f64 * AUDIO_RATE / sample_rate).round() as usize).max(1)
}

/// The mixer inputs: the queue and the volume of each VFO being listened to.
fn listened(slots: &mut [Slot]) -> impl Iterator<Item = (&mut MixInput, f32)> {
    slots
        .iter_mut()
        .filter(|slot| slot.spec.listen)
        .map(|slot| (&mut slot.mix, slot.spec.volume))
}

impl Worker {
    fn run(mut self) {
        let recordings = self.paths.recordings_dir.clone();
        let log_dir = self.paths.log_dir.clone();
        let mut fs = self.info.sample_rate;
        let mut center_freq = self.info.center_freq;
        let mut control_error = None;
        let mut hop = ((fs / ROWS_PER_SECOND).round() as usize).max(1);
        let mut spectrum = Spectrum::new(FFT_SIZE);
        // Sliding window: always holds at least one whole FFT even when hop < FFT_SIZE.
        let mut keep = hop.max(FFT_SIZE);
        let mut window = vec![Cf32::default(); keep];
        let mut block = vec![Cf32::default(); hop];
        let mut db = vec![0f32; FFT_SIZE];
        let mut power = vec![0f32; FFT_SIZE];
        let mut info = self.info.clone();
        let mut gains_db = std::mem::take(&mut self.gains_db);
        let mut specs = std::mem::take(&mut self.specs);
        // Rate of the idle band: the last one asked for, so the next source finds the VFOs
        // already checked against it.
        let mut idle_rate = if self.source.is_none() {
            fs
        } else {
            DEFAULT_SAMPLE_RATE
        };

        // The audio stream is born and dies on this thread.
        let mut audio = match AudioOut::open() {
            Ok(out) => {
                out.set_volume(self.volume);
                let _ = self.audio_status.set(out.description.clone());
                Some(out)
            }
            Err(error) => {
                let _ = self.audio_status.set(format!("unavailable ({error:#})"));
                None
            }
        };
        let mut audio_retry_at = Instant::now();
        let mut recording_error = None;
        let mut sink = Sink {
            events: Vec::new(),
            log: EventLog::new(log_dir),
        };
        let mut slots: Vec<Slot> = Vec::new();
        let clock = Instant::now();
        let mut acars_table = AircraftTable::default();
        apply_specs(
            &mut slots,
            &specs,
            fs,
            center_freq,
            &self.edacs_table,
            &self.dmr_sites,
            &recordings,
            &mut sink,
            &mut recording_error,
            &mut acars_closing(center_freq, &clock, &mut acars_table),
        );
        let mut received = Vec::new();
        let mut adsb_received: Vec<heterodyne_decoders::adsb::Received> = Vec::new();
        let mut adsb_events = Vec::new();
        let mut adsb_wanted = false;
        let mut adsb: Option<AdsbRun> = None;
        let mut adsb_error: Option<String> = None;
        // Station position for the local CPR anchor.
        let mut station_position: Option<(f64, f64)> = None;
        // A report without decoding must be sent to the UI (off or not started).
        let mut adsb_notice = false;
        let mut adsb_report_at = Instant::now();
        let mut aprs_packets = Vec::new();
        let mut aprs_table = StationTable::default();
        let mut aprs_report_at = Instant::now();
        let mut aprs_pruned_at = 0.0;
        let mut acars_received = Vec::new();
        let mut flex_received = Vec::new();
        let mut acars_report_at = Instant::now();
        let mut acars_pruned_at = 0.0;
        let mut pcm = Vec::new();
        let mut mixer = Mixer::new();
        let mut iq: Option<IqRecording> = None;
        let mut capture = CallCapture::new(fs, recordings.clone());
        let mut dmr_scanner = DmrWidebandScanner::new();
        // Two-channel interleaved audio, for stereo files.
        let mut frames = Vec::new();

        // Set to go idle at the next command check, with the reason the source stopped.
        let mut go_idle: Option<Option<String>> = None;

        loop {
            loop {
                // Goes idle after a closed, failed or stopped source: the slots are already
                // closed; they start again on the idle band so the next source finds them.
                if let Some(source_error) = go_idle.take() {
                    self.source = None;
                    slots.clear();
                    adsb = None;
                    adsb_error = None;
                    info = idle_info(center_freq, idle_rate);
                    gains_db = R820T_GAINS_DB.to_vec();
                    fs = info.sample_rate;
                    hop = ((fs / ROWS_PER_SECOND).round() as usize).max(1);
                    keep = hop.max(FFT_SIZE);
                    window = vec![Cf32::default(); keep];
                    block = vec![Cf32::default(); hop];
                    capture.finish(&mut recording_error);
                    capture = CallCapture::new(fs, recordings.clone());
                    dmr_scanner.clear();
                    apply_specs(
                        &mut slots,
                        &specs,
                        fs,
                        center_freq,
                        &self.edacs_table,
                        &self.dmr_sites,
                        &recordings,
                        &mut sink,
                        &mut recording_error,
                        &mut acars_closing(center_freq, &clock, &mut acars_table),
                    );
                    let frame = notice_frame(
                        info.clone(),
                        gains_db.clone(),
                        center_freq,
                        false,
                        control_error.clone(),
                        source_error,
                        recording_error.clone(),
                        audio.as_ref().map(AudioOut::report),
                        iq.as_ref().map(IqRecording::seconds),
                        std::mem::take(&mut sink.events),
                    );
                    if self.frames.send_blocking(frame).is_err() {
                        // The UI is gone: nobody can send commands any more.
                        close_all(
                            &mut iq,
                            &mut slots,
                            center_freq,
                            &mut sink,
                            &mut recording_error,
                            &mut acars_closing(center_freq, &clock, &mut acars_table),
                        );
                        capture.finish(&mut recording_error);
                        return;
                    }
                }
                // When idle, with no pending commands, wait for the next command; with an
                // active source, move on to reading samples.
                let cmd = match self.commands.try_recv() {
                    Ok(cmd) => cmd,
                    Err(TryRecvError::Empty) => {
                        if self.source.is_none() {
                            match self.commands.recv() {
                                Ok(cmd) => cmd,
                                Err(_) => {
                                    close_all(
                                        &mut iq,
                                        &mut slots,
                                        center_freq,
                                        &mut sink,
                                        &mut recording_error,
                                        &mut acars_closing(center_freq, &clock, &mut acars_table),
                                    );
                                    return;
                                }
                            }
                        } else {
                            break;
                        }
                    }
                    Err(TryRecvError::Disconnected) => {
                        close_all(
                            &mut iq,
                            &mut slots,
                            center_freq,
                            &mut sink,
                            &mut recording_error,
                            &mut acars_closing(center_freq, &clock, &mut acars_table),
                        );
                        return;
                    }
                };
                match cmd {
                    Command::Vfos(new_specs) => {
                        specs = new_specs;
                        apply_specs(
                            &mut slots,
                            &specs,
                            fs,
                            center_freq,
                            &self.edacs_table,
                            &self.dmr_sites,
                            &recordings,
                            &mut sink,
                            &mut recording_error,
                            &mut acars_closing(center_freq, &clock, &mut acars_table),
                        );
                    }
                    Command::Volume(volume) => {
                        self.volume = volume;
                        if let Some(out) = &audio {
                            out.set_volume(volume);
                        }
                    }
                    Command::CenterFreq(hz) => {
                        // Messages and calls still open were heard at the previous center: the
                        // decoders restarted below close them with that frequency.
                        let previous_center = center_freq;
                        center_freq = hz;
                        if let Some(source) = self.source.as_mut() {
                            control_error = source.set_center_freq(hz).err().map(|e| e.to_string());
                            center_freq = source.info().center_freq;
                        }
                        // A SigMF file declares a single center frequency: if it changes,
                        // the IQ recording continues in a new file.
                        if iq.is_some() {
                            finish_iq(&mut iq, &mut recording_error);
                            match IqRecording::start(&recordings, &info, center_freq) {
                                Ok(recording) => iq = Some(recording),
                                Err(e) => {
                                    recording_error =
                                        Some(format!("IQ recording not started: {e:#}"));
                                }
                            }
                        }
                        if adsb_wanted {
                            sync_adsb(
                                &mut adsb,
                                &mut adsb_error,
                                true,
                                true,
                                fs,
                                center_freq,
                                station_position,
                            );
                            adsb_notice = adsb.is_none();
                        }
                        // Every VFO now looks at another frequency.
                        dmr_scanner.clear();
                        for slot in &mut slots {
                            slot.restart_rds();
                            slot.sync_pocsag(
                                fs,
                                previous_center,
                                true,
                                &mut sink,
                                &mut recording_error,
                            );
                            slot.sync_aprs(fs, true);
                            slot.sync_acars(
                                fs,
                                true,
                                &mut acars_closing(previous_center, &clock, &mut acars_table),
                                &mut sink,
                                &mut recording_error,
                            );
                            slot.sync_flex(fs, true, &mut recording_error);
                            slot.sync_ism(fs, true, &mut recording_error);
                            slot.sync_tetra(
                                fs,
                                previous_center,
                                true,
                                &mut sink,
                                &mut recording_error,
                            );
                            slot.sync_edacs(
                                fs,
                                previous_center,
                                true,
                                &self.edacs_table,
                                &mut sink,
                                &mut recording_error,
                            );
                            slot.sync_dmr(
                                fs,
                                previous_center,
                                true,
                                &self.dmr_sites,
                                &mut sink,
                                &mut recording_error,
                            );
                        }
                    }
                    Command::Gain(gain) => {
                        if let Some(source) = self.source.as_mut() {
                            control_error = source.set_gain(gain).err().map(|e| e.to_string());
                        }
                    }
                    Command::Ppm(ppm) => {
                        if let Some(source) = self.source.as_mut() {
                            control_error = source.set_ppm(ppm).err().map(|e| e.to_string());
                        }
                    }
                    Command::RecordIq(true) => {
                        if self.source.is_some() && iq.is_none() {
                            match IqRecording::start(&recordings, &info, center_freq) {
                                Ok(recording) => iq = Some(recording),
                                Err(e) => {
                                    recording_error =
                                        Some(format!("IQ recording not started: {e:#}"));
                                }
                            }
                        }
                    }
                    Command::RecordIq(false) => finish_iq(&mut iq, &mut recording_error),
                    Command::Adsb(wanted) => {
                        adsb_wanted = wanted;
                        sync_adsb(
                            &mut adsb,
                            &mut adsb_error,
                            wanted,
                            false,
                            fs,
                            center_freq,
                            station_position,
                        );
                        adsb_notice = wanted && adsb.is_none();
                        adsb_report_at = Instant::now();
                    }
                    Command::StationPosition(pos) => {
                        station_position = pos;
                        if let Some(run) = &mut adsb {
                            run.set_reference_position(pos);
                        }
                        adsb_report_at = Instant::now();
                    }
                    Command::Trunk {
                        call,
                        hold,
                        lockout,
                        priority,
                    } => {
                        let followed = trunk_index(slots.iter().map(|slot| &slot.spec), |spec| {
                            spec.tetra || spec.edacs || spec.dmr
                        });
                        if let Some(slot) = followed.and_then(|index| slots.get_mut(index)) {
                            if let Some(run) = slot.tetra.as_mut() {
                                run.apply(call, hold, lockout, priority);
                            }
                            if let Some(run) = slot.edacs.as_mut() {
                                run.apply(call, hold, lockout, priority);
                            }
                            if let Some(run) = slot.dmr.as_mut() {
                                run.apply(call, hold, lockout, priority);
                            }
                        }
                    }
                    Command::EdacsTable(entries) => match LcnTable::from_entries(entries) {
                        Ok(table) => {
                            self.edacs_table = table.clone();
                            control_error = None;
                            for slot in &mut slots {
                                if let Some(run) = slot.edacs.as_mut() {
                                    run.set_table(table.clone());
                                }
                            }
                        }
                        Err(error) => control_error = Some(format!("LCN table: {error}")),
                    },
                    Command::DmrSites(sites) => {
                        self.dmr_sites = sites;
                        control_error = None;
                        for slot in &mut slots {
                            if !slot.spec.dmr {
                                continue;
                            }
                            let site =
                                site_for(&self.dmr_sites, center_freq + slot.spec.config.offset_hz);
                            if let Some(run) = slot.dmr.as_mut() {
                                run.set_site(site);
                            } else {
                                slot.sync_dmr(
                                    fs,
                                    center_freq,
                                    false,
                                    &self.dmr_sites,
                                    &mut sink,
                                    &mut recording_error,
                                );
                            }
                        }
                    }
                    Command::DmrLearn(enabled) => {
                        for slot in &mut slots {
                            if let Some(run) = slot.dmr.as_mut() {
                                run.set_learn(enabled);
                            }
                        }
                    }
                    Command::OpenSource { spec, tuning } => {
                        // Closes the current source, then opens the requested one.
                        close_all(
                            &mut iq,
                            &mut slots,
                            center_freq,
                            &mut sink,
                            &mut recording_error,
                            &mut acars_closing(center_freq, &clock, &mut acars_table),
                        );
                        self.source = None;
                        slots.clear();
                        adsb = None;
                        adsb_error = None;
                        match open(
                            &spec,
                            &tuning,
                            FileOptions {
                                looped: true,
                                realtime: true,
                            },
                        ) {
                            Ok(source) => {
                                info = source.info().clone();
                                gains_db = source.gains_db();
                                fs = info.sample_rate;
                                center_freq = info.center_freq;
                                hop = ((fs / ROWS_PER_SECOND).round() as usize).max(1);
                                keep = hop.max(FFT_SIZE);
                                window = vec![Cf32::default(); keep];
                                block = vec![Cf32::default(); hop];
                                capture.finish(&mut recording_error);
                                capture = CallCapture::new(fs, recordings.clone());
                                dmr_scanner.clear();
                                self.source = Some(source);
                                control_error = None;
                                apply_specs(
                                    &mut slots,
                                    &specs,
                                    fs,
                                    center_freq,
                                    &self.edacs_table,
                                    &self.dmr_sites,
                                    &recordings,
                                    &mut sink,
                                    &mut recording_error,
                                    &mut acars_closing(center_freq, &clock, &mut acars_table),
                                );
                            }
                            Err(error) => {
                                // Stays idle: the source did not open.
                                control_error = Some(error.to_string());
                                go_idle = Some(None);
                            }
                        }
                    }
                    Command::SampleRate(rate) => {
                        let rate = match heterodyne_source::check_sample_rate(rate) {
                            Ok(rate) => f64::from(rate),
                            Err(error) => {
                                control_error = Some(error.to_string());
                                continue;
                            }
                        };
                        match self.source.as_mut() {
                            Some(source) => {
                                if let Err(error) = source.set_sample_rate(rate) {
                                    control_error = Some(error.to_string());
                                    continue;
                                }
                                info = source.info().clone();
                            }
                            None => {
                                idle_rate = rate;
                                info = idle_info(center_freq, rate);
                            }
                        }
                        control_error = None;
                        fs = info.sample_rate;
                        hop = ((fs / ROWS_PER_SECOND).round() as usize).max(1);
                        keep = hop.max(FFT_SIZE);
                        window = vec![Cf32::default(); keep];
                        block = vec![Cf32::default(); hop];
                        capture.finish(&mut recording_error);
                        capture = CallCapture::new(fs, recordings.clone());
                        dmr_scanner.clear();
                        // A SigMF file declares a single sample rate: the IQ recording goes on
                        // in a new file.
                        if iq.is_some() {
                            finish_iq(&mut iq, &mut recording_error);
                            match IqRecording::start(&recordings, &info, center_freq) {
                                Ok(recording) => iq = Some(recording),
                                Err(e) => {
                                    recording_error =
                                        Some(format!("IQ recording not started: {e:#}"));
                                }
                            }
                        }
                        if adsb_wanted {
                            sync_adsb(
                                &mut adsb,
                                &mut adsb_error,
                                true,
                                true,
                                fs,
                                center_freq,
                                station_position,
                            );
                            adsb_notice = adsb.is_none();
                        }
                        // The VFOs still inside the band are rebuilt in place; the ones now
                        // outside are closed and the ones back inside started by apply_specs.
                        let active = active_specs(&specs, fs);
                        for slot in &mut slots {
                            if let Some(spec) = active.iter().find(|spec| spec.id == slot.spec.id) {
                                slot.spec = *spec;
                                slot.rebuild(
                                    fs,
                                    center_freq,
                                    &self.edacs_table,
                                    &self.dmr_sites,
                                    &mut sink,
                                    &mut recording_error,
                                    &mut acars_closing(center_freq, &clock, &mut acars_table),
                                );
                            }
                        }
                        apply_specs(
                            &mut slots,
                            &specs,
                            fs,
                            center_freq,
                            &self.edacs_table,
                            &self.dmr_sites,
                            &recordings,
                            &mut sink,
                            &mut recording_error,
                            &mut acars_closing(center_freq, &clock, &mut acars_table),
                        );
                        // Idle, no spectrum follows: the UI learns the new band from a notice.
                        if self.source.is_none() {
                            let frame = notice_frame(
                                info.clone(),
                                gains_db.clone(),
                                center_freq,
                                false,
                                control_error.clone(),
                                None,
                                recording_error.clone(),
                                audio.as_ref().map(AudioOut::report),
                                iq.as_ref().map(IqRecording::seconds),
                                std::mem::take(&mut sink.events),
                            );
                            if self.frames.send_blocking(frame).is_err() {
                                close_all(
                                    &mut iq,
                                    &mut slots,
                                    center_freq,
                                    &mut sink,
                                    &mut recording_error,
                                    &mut acars_closing(center_freq, &clock, &mut acars_table),
                                );
                                capture.finish(&mut recording_error);
                                return;
                            }
                        }
                    }
                    Command::CloseSource => {
                        close_all(
                            &mut iq,
                            &mut slots,
                            center_freq,
                            &mut sink,
                            &mut recording_error,
                            &mut acars_closing(center_freq, &clock, &mut acars_table),
                        );
                        control_error = None;
                        go_idle = Some(None);
                    }
                    Command::Shutdown => {
                        close_all(
                            &mut iq,
                            &mut slots,
                            center_freq,
                            &mut sink,
                            &mut recording_error,
                            &mut acars_closing(center_freq, &clock, &mut acars_table),
                        );
                        capture.finish(&mut recording_error);
                        return;
                    }
                }
            }

            // The command loop only breaks out with an active source.
            let Some(source) = self.source.as_mut() else {
                continue;
            };
            // Reading waits for samples: it is the source that paces time.
            let stop = match read_full(source.as_mut(), &mut block) {
                Ok(n) if n == block.len() => None,
                Ok(_) => Some("the source ended".to_string()),
                Err(error) => Some(error.to_string()),
            };
            if let Some(reason) = stop {
                close_all(
                    &mut iq,
                    &mut slots,
                    center_freq,
                    &mut sink,
                    &mut recording_error,
                    &mut acars_closing(center_freq, &clock, &mut acars_table),
                );
                // The engine stays alive and goes idle: a new OpenSource can follow.
                go_idle = Some(Some(reason));
                continue;
            }

            if let Some(recording) = &mut iq
                && let Err(e) = recording.writer.write(&block)
            {
                recording_error = Some(format!("IQ recording interrupted: {e}"));
                finish_iq(&mut iq, &mut None);
            }

            if let Some(run) = &mut adsb {
                run.process(&block, &mut adsb_received, &mut adsb_events);
                for event in adsb_events.drain(..) {
                    sink.emit(event, &mut recording_error);
                }
            }

            let mut tetra_trigger = false;
            // One wideband scan per block, shared by every DMR VFO in learn mode.
            let dmr_control_offsets: Vec<f64> = slots
                .iter()
                .filter_map(|slot| {
                    slot.dmr
                        .as_ref()
                        .filter(|run| run.learns())
                        .map(|run| run.offset_hz())
                })
                .collect();
            let dmr_observations = if dmr_control_offsets.is_empty() {
                Vec::new()
            } else {
                dmr_scanner.process(
                    fs,
                    &block,
                    center_freq,
                    &dmr_control_offsets,
                    clock.elapsed().as_secs_f64(),
                )
            };
            // Audio samples per block come from the input duration, not from the first VFO:
            // noise reduction emits its frames in bursts, so a VFO's block length varies.
            let audio_block = block_audio_samples(block.len(), fs);
            for slot in &mut slots {
                pcm.clear();
                slot.vfo.process(&block, &mut pcm);
                if let Some(rds) = &mut slot.rds {
                    rds.process(slot.vfo.mpx());
                }
                if let Some((rx, offset)) = &mut slot.pocsag {
                    received.clear();
                    rx.process(&block, &mut received);
                    for message in received.drain(..) {
                        let freq = center_freq + *offset;
                        sink.emit(pocsag_event(&message, freq), &mut recording_error);
                    }
                }
                if let Some(run) = &mut slot.aprs {
                    let mut events = Vec::new();
                    run.process(
                        &block,
                        center_freq,
                        clock.elapsed().as_secs_f64(),
                        &mut aprs_packets,
                        &mut aprs_table,
                        &mut events,
                    );
                    for event in events {
                        sink.emit(event, &mut recording_error);
                    }
                }
                if let Some(run) = &mut slot.acars {
                    let mut events = Vec::new();
                    run.process(
                        &block,
                        center_freq,
                        clock.elapsed().as_secs_f64(),
                        &mut acars_received,
                        &mut acars_table,
                        &mut events,
                    );
                    for event in events {
                        sink.emit(event, &mut recording_error);
                    }
                }
                if let Some(run) = &mut slot.flex {
                    let mut events = Vec::new();
                    run.process(&block, center_freq, &mut flex_received, &mut events);
                    for event in events {
                        sink.emit(event, &mut recording_error);
                    }
                }
                if let Some(run) = &mut slot.ism {
                    let mut events = Vec::new();
                    run.process(&block, center_freq, &mut events);
                    for event in events {
                        sink.emit(event, &mut recording_error);
                    }
                }
                if let Some(run) = &mut slot.tetra {
                    let mut events = Vec::new();
                    run.process(&block, center_freq, &mut events);
                    for event in events {
                        sink.emit(event, &mut recording_error);
                    }
                    // The decoded voice takes the place of the demodulator audio.
                    run.audio(&mut pcm);
                    tetra_trigger |= run.take_followed();
                }
                if let Some(run) = &mut slot.edacs {
                    let mut events = Vec::new();
                    run.process(&block, center_freq, &mut events);
                    for event in events {
                        sink.emit(event, &mut recording_error);
                    }
                    // The NFM voice of the followed call takes the place of the VFO audio.
                    run.audio(&mut pcm);
                    tetra_trigger |= run.take_followed();
                }
                if let Some(run) = &mut slot.dmr {
                    let mut events = Vec::new();
                    run.process(&block, center_freq, &dmr_observations, &mut events);
                    for event in events {
                        sink.emit(event, &mut recording_error);
                    }
                    // Decoded AMBE+2 voice takes the place of the VFO audio when available.
                    run.audio(&mut pcm);
                }
                slot.queue_audio(&pcm);
                slot.closed_blocks = next_closed_blocks(
                    slot.closed_blocks,
                    audio_present(slot.vfo.squelch_open(), &pcm),
                );
                // The squelch tail and the noise reduction keep sound in the audio for a while
                // after the closing: "skip silence" writes that much more.
                let after_close_s =
                    audio_after_close_s(slot.vfo.voice(), slot.vfo.noise_reduction_lag_s());
                let write = should_write(
                    slot.spec.skip_silence,
                    slot.closed_blocks,
                    hold_blocks(after_close_s, block.len() as f64 / fs),
                );
                if write && let Some(writer) = &mut slot.writer {
                    let samples = if slot.writer_stereo {
                        // If the mode changed meanwhile the difference is missing: the two
                        // channels become equal.
                        let difference = slot.vfo.stereo_difference();
                        frames.clear();
                        for (index, mono) in pcm.iter().enumerate() {
                            let side = difference.get(index).copied().unwrap_or(0.0);
                            frames.extend([mono + side, mono - side]);
                        }
                        &frames
                    } else {
                        &pcm
                    };
                    match writer.write(samples) {
                        Ok(()) => slot.recorded_samples += pcm.len() as u64,
                        Err(e) => {
                            recording_error = Some(format!("recording interrupted: {e}"));
                            slot.stop_recording();
                        }
                    }
                }
            }

            // One push per block with the sum of the VFOs being listened to (silence if all are
            // muted, so the audio clock keeps running).
            if let Some(out) = &mut audio
                && !slots.is_empty()
            {
                mixer.play(audio_block, listened(&mut slots), out);
            }

            capture.feed(
                &block,
                slots.iter().any(|s| s.tetra.is_some() || s.edacs.is_some()),
                tetra_trigger,
                &info,
                center_freq,
                &mut recording_error,
            );

            window.copy_within(hop.., 0);
            window[keep - hop..].copy_from_slice(&block);
            // Power average of all whole FFTs contained in the block.
            power.fill(0.0);
            let segments = keep / FFT_SIZE;
            for segment in window.as_chunks::<FFT_SIZE>().0.iter().take(segments) {
                spectrum.process(segment, &mut db);
                for (p, d) in power.iter_mut().zip(&db) {
                    *p += 10f32.powf(d / 10.0);
                }
            }
            let adsb_report = if let Some(run) = &adsb {
                (adsb_report_at.elapsed().as_secs_f64() >= REPORT_EVERY_S).then(|| {
                    adsb_report_at = Instant::now();
                    run.report()
                })
            } else if adsb_notice {
                adsb_notice = false;
                Some(AdsbReport {
                    error: adsb_error.clone(),
                    effective_station: station_position,
                    ..AdsbReport::default()
                })
            } else {
                None
            };
            let aprs_report = if slots.iter().any(|slot| slot.spec.aprs) {
                let now = clock.elapsed().as_secs_f64();
                if now - aprs_pruned_at >= 10.0 {
                    aprs_pruned_at = now;
                    aprs_table.prune(now, STATION_TTL_S);
                }
                (aprs_report_at.elapsed().as_secs_f64() >= crate::aprs::REPORT_EVERY_S).then(|| {
                    aprs_report_at = Instant::now();
                    let load: f32 = slots
                        .iter()
                        .filter_map(|slot| slot.aprs.as_ref().map(AprsRun::load))
                        .sum();
                    let error = slots.iter().find_map(|slot| slot.aprs_error.clone());
                    aprs_table.report(now, load, error)
                })
            } else {
                // No VFO with APRS: the table is no longer needed.
                if !aprs_table.is_empty() {
                    aprs_table.clear();
                }
                None
            };
            let acars_report = if slots.iter().any(|slot| slot.spec.acars) {
                let now = clock.elapsed().as_secs_f64();
                if now - acars_pruned_at >= 10.0 {
                    acars_pruned_at = now;
                    acars_table.prune(now, AIRCRAFT_TTL_S);
                }
                (acars_report_at.elapsed().as_secs_f64() >= crate::acars::REPORT_EVERY_S).then(
                    || {
                        acars_report_at = Instant::now();
                        let load: f32 = slots
                            .iter()
                            .filter_map(|slot| slot.acars.as_ref().map(AcarsRun::load))
                            .sum();
                        let error = slots.iter().find_map(|slot| slot.acars_error.clone());
                        acars_table.report(now, load, error)
                    },
                )
            } else {
                // No VFO with ACARS: the table is no longer needed.
                if !acars_table.is_empty() {
                    acars_table.clear();
                }
                None
            };
            let trunk = trunk_index(slots.iter().map(|slot| &slot.spec), |spec| spec.tetra)
                .and_then(|index| slots[index].tetra.as_ref().map(TetraRun::report));
            let edacs = trunk_index(slots.iter().map(|slot| &slot.spec), |spec| spec.edacs)
                .and_then(|index| slots[index].edacs.as_ref().map(EdacsRun::report));
            let dmr = trunk_index(slots.iter().map(|slot| &slot.spec), |spec| spec.dmr)
                .and_then(|index| slots[index].dmr.as_ref().map(DmrRun::report));
            // A failed audio stream (device unplugged) plays nothing: try to reopen it, at most
            // once every AUDIO_RETRY.
            if audio.as_ref().is_some_and(AudioOut::failed) && Instant::now() >= audio_retry_at {
                audio_retry_at = Instant::now() + AUDIO_RETRY;
                if let Ok(out) = AudioOut::open() {
                    out.set_volume(self.volume);
                    audio = Some(out);
                }
            }
            let frame = Frame {
                db: power
                    .iter()
                    .map(|p| 10.0 * (p / segments as f32).max(1e-20).log10())
                    .collect(),
                vfos: slots
                    .iter()
                    .map(|slot| VfoStatus {
                        id: slot.spec.id,
                        level_dbfs: slot.vfo.level_dbfs() as f32,
                        squelch_open: slot.vfo.squelch_open(),
                        recorded_s: slot
                            .writer
                            .is_some()
                            .then_some((slot.recorded_samples as f64 / AUDIO_RATE) as f32),
                        rds: slot.rds_status(),
                        blanked_pct: slot
                            .vfo
                            .voice()
                            .noise_blanker
                            .is_some()
                            .then(|| (100.0 * slot.vfo.blanked_fraction()) as f32),
                        nr_db: slot.vfo.noise_reduction_db().map(|db| db as f32),
                        auto_notch_lines: slot
                            .vfo
                            .auto_notch()
                            .then(|| slot.vfo.auto_notch_lines()),
                        stereo: slot.vfo.stereo_locked(),
                        tetra: slot.tetra.as_ref().map(TetraRun::status),
                        edacs: slot.edacs.as_ref().map(EdacsRun::status),
                        dmr: slot.dmr.as_ref().map(DmrRun::status),
                    })
                    .collect(),
                recording_error: recording_error.clone(),
                dropped_samples: self.source.as_ref().map_or(0, |s| s.dropped_samples()),
                source_error: None,
                center_freq,
                direct_sampling: self
                    .source
                    .as_ref()
                    .is_some_and(|source| source.is_direct_sampling()),
                control_error: control_error.clone(),
                audio: audio.as_ref().map(AudioOut::report),
                iq_recorded_s: iq.as_ref().map(IqRecording::seconds),
                events: std::mem::take(&mut sink.events),
                adsb: adsb_report,
                aprs: aprs_report,
                acars: acars_report,
                trunk,
                edacs,
                dmr,
                info: info.clone(),
                gains_db: gains_db.clone(),
            };
            match self.frames.try_send(frame) {
                Ok(()) => {}
                // UI late: the spectrum row is lost, the events stay for the next one.
                // The report with the table is redone in a second; the error one is retried.
                Err(async_channel::TrySendError::Full(frame)) => {
                    adsb_notice |= frame.adsb.is_some_and(|report| !report.enabled);
                    sink.events = frame.events;
                }
                Err(async_channel::TrySendError::Closed(_)) => {
                    close_all(
                        &mut iq,
                        &mut slots,
                        center_freq,
                        &mut sink,
                        &mut recording_error,
                        &mut acars_closing(center_freq, &clock, &mut acars_table),
                    );
                    return;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use heterodyne_core::sigmf::{DataType, Meta, Writer};

    use super::*;

    const RATE: f64 = 48_000.0;

    /// Source that delivers a fixed number of samples, then reports the end of the stream.
    struct EndingSource {
        info: SourceInfo,
        left: usize,
    }

    impl Source for EndingSource {
        fn info(&self) -> &SourceInfo {
            &self.info
        }

        fn read(&mut self, out: &mut [Cf32]) -> heterodyne_source::Result<usize> {
            let n = out.len().min(self.left);
            out[..n].fill(Cf32::default());
            self.left -= n;
            Ok(n)
        }
    }

    fn next_frame(engine: &Engine, accept: impl Fn(&Frame) -> bool) -> Frame {
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline {
            match engine.frames.try_recv() {
                Ok(frame) if accept(&frame) => return frame,
                Ok(_) => {}
                Err(async_channel::TryRecvError::Empty) => {
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(async_channel::TryRecvError::Closed) => panic!("the engine thread ended"),
            }
        }
        panic!("no matching frame within the deadline");
    }

    /// Writes a short constant recording at [`RATE`], centered on 145 MHz.
    fn write_tone(dir: &std::path::Path) -> PathBuf {
        let mut writer =
            Writer::create(&dir.join("tone"), DataType::Cf32Le).expect("create recording");
        writer
            .write(&vec![Cf32::new(0.5, 0.0); RATE as usize / 4])
            .expect("write samples");
        writer
            .finish(Meta::new(DataType::Cf32Le, RATE, 145e6))
            .expect("finish recording")
            .0
    }

    fn test_paths(dir: &std::path::Path) -> Paths {
        Paths::new(dir.join("config"), dir.join("logs"), dir.join("recordings"))
    }

    fn open_command(path: PathBuf) -> Command {
        Command::OpenSource {
            spec: SourceSpec::File(path),
            tuning: Tuning::default(),
        }
    }

    /// An NFM VFO spec with the given audio and trunk settings.
    fn mix_spec(id: u32, listen: bool, volume: f32, selected: bool) -> VfoSpec {
        VfoSpec {
            id,
            config: VfoConfig::new(
                0.0,
                Mode::Nfm {
                    deviation_hz: 2_500.0,
                },
            ),
            listen,
            volume,
            selected,
            record: false,
            skip_silence: false,
            voice_filter: false,
            auto_notch: false,
            noise_blanker: None,
            noise_reduction: None,
            pocsag: false,
            aprs: false,
            acars: false,
            flex: false,
            ism: false,
            tetra: false,
            edacs: false,
            dmr: false,
            selected_call: None,
        }
    }

    /// Live receiver stand-in: a carrier `tone_hz` from the center at whatever rate it is set
    /// to, the rates it was asked for, and refusal of rates the RTL2832U does not have.
    struct RtlLike {
        info: SourceInfo,
        tone_hz: f64,
        phase: f64,
        rates: Arc<std::sync::Mutex<Vec<f64>>>,
    }

    impl RtlLike {
        fn start(rate: f64, tone_hz: f64) -> (Box<dyn Source>, Arc<std::sync::Mutex<Vec<f64>>>) {
            let rates = Arc::new(std::sync::Mutex::new(Vec::new()));
            let source = RtlLike {
                info: SourceInfo {
                    name: "rtl test".into(),
                    sample_rate: rate,
                    center_freq: 462_000_000.0,
                    freq_range_hz: FULL_FREQ_RANGE_HZ,
                    live: true,
                },
                tone_hz,
                phase: 0.0,
                rates: rates.clone(),
            };
            (Box::new(source), rates)
        }
    }

    impl Source for RtlLike {
        fn info(&self) -> &SourceInfo {
            &self.info
        }

        fn read(&mut self, out: &mut [Cf32]) -> heterodyne_source::Result<usize> {
            let step = std::f64::consts::TAU * self.tone_hz / self.info.sample_rate;
            for sample in out.iter_mut() {
                *sample = Cf32::from_polar(0.5, self.phase as f32);
                self.phase = (self.phase + step) % std::f64::consts::TAU;
            }
            // Roughly real time, so the engine does not race through frames.
            std::thread::sleep(Duration::from_secs_f64(
                out.len() as f64 / self.info.sample_rate / 4.0,
            ));
            Ok(out.len())
        }

        fn set_sample_rate(&mut self, rate: f64) -> heterodyne_source::Result<()> {
            let rate = f64::from(heterodyne_source::check_sample_rate(rate)?);
            self.rates.lock().unwrap().push(rate);
            self.info.sample_rate = rate;
            Ok(())
        }
    }

    fn wfm_at(id: u32, offset_hz: f64) -> VfoSpec {
        VfoSpec {
            config: VfoConfig {
                bandwidth_hz: Some(250_000.0),
                ..VfoConfig::new(offset_hz, Mode::Wfm)
            },
            ..nfm_at(id, offset_hz)
        }
    }

    fn nfm_at(id: u32, offset_hz: f64) -> VfoSpec {
        VfoSpec {
            config: VfoConfig {
                bandwidth_hz: Some(12_500.0),
                ..VfoConfig::new(
                    offset_hz,
                    Mode::Nfm {
                        deviation_hz: 2_500.0,
                    },
                )
            },
            ..mix_spec(id, true, 1.0, id == 1)
        }
    }

    /// Next frame at `rate` with spectrum, skipping the ones still at the previous rate.
    fn frame_at(engine: &Engine, rate: f64) -> Frame {
        // The first frames after a change can still be filling the new window.
        let _ = next_frame(engine, |f| f.info.sample_rate == rate && !f.vfos.is_empty());
        next_frame(engine, |f| f.info.sample_rate == rate && !f.vfos.is_empty())
    }

    fn level(frame: &Frame, id: u32) -> Option<f32> {
        frame
            .vfos
            .iter()
            .find(|status| status.id == id)
            .map(|status| status.level_dbfs)
    }

    #[test]
    fn a_sample_rate_change_keeps_the_vfos_on_their_frequency() {
        // Carrier 200 kHz above the center: VFO 1 sits on it, VFO 2 on empty spectrum.
        let (source, rates) = RtlLike::start(2_400_000.0, 200_000.0);
        let data = tempfile::tempdir().unwrap();
        let engine = Engine::start_with_paths(
            Some(source),
            Tuning::default(),
            vec![nfm_at(1, 200_000.0), nfm_at(2, -50_000.0), wfm_at(3, 0.0)],
            0.0,
            test_paths(data.path()),
        )
        .unwrap();
        let before = frame_at(&engine, 2_400_000.0);
        assert!(
            level(&before, 1).unwrap() > -20.0,
            "{:?}",
            level(&before, 1)
        );
        assert!(level(&before, 2).unwrap() < -40.0);

        // Built again at 1.024 MS/s, VFO 1 still finds the carrier: with the old filters it
        // would look 469 kHz away.
        engine
            .commands
            .send(Command::SampleRate(1_024_000.0))
            .unwrap();
        let after = frame_at(&engine, 1_024_000.0);
        assert!(level(&after, 1).unwrap() > -20.0, "{:?}", level(&after, 1));
        assert!(level(&after, 2).unwrap() < -40.0);
        assert_eq!(after.db.len(), FFT_SIZE);
        assert_eq!(after.control_error, None);

        // At 250 kS/s VFO 1 (200 kHz) is outside the ±125 kHz band: it stops, VFO 2 goes on.
        engine
            .commands
            .send(Command::SampleRate(250_000.0))
            .unwrap();
        let narrow = frame_at(&engine, 250_000.0);
        assert_eq!(level(&narrow, 1), None);
        assert!(level(&narrow, 2).is_some());
        // The 250 kHz WFM channel fills the band: it is narrowed, not rebuilt as it was.
        assert!(level(&narrow, 3).is_some());

        // Back to a wide band, VFO 1 starts again on the same frequency.
        engine
            .commands
            .send(Command::SampleRate(2_048_000.0))
            .unwrap();
        let wide = frame_at(&engine, 2_048_000.0);
        assert!(level(&wide, 1).unwrap() > -20.0, "{:?}", level(&wide, 1));

        // A rate the RTL2832U does not have changes nothing and is reported.
        engine
            .commands
            .send(Command::SampleRate(500_000.0))
            .unwrap();
        let refused = next_frame(&engine, |f| f.control_error.is_some());
        assert_eq!(refused.info.sample_rate, 2_048_000.0);
        assert_eq!(
            *rates.lock().unwrap(),
            [1_024_000.0, 250_000.0, 2_048_000.0]
        );
    }

    #[test]
    fn a_source_that_cannot_change_rate_keeps_running_and_reports_it() {
        let dir = tempfile::tempdir().unwrap();
        let path = write_tone(dir.path());
        let engine = Engine::start_with_paths(
            None,
            Tuning::default(),
            vec![mix_spec(1, true, 1.0, true)],
            0.0,
            test_paths(dir.path()),
        )
        .unwrap();
        engine.commands.send(open_command(path)).unwrap();
        let _ = next_frame(&engine, |f| {
            f.info.name != IDLE_SOURCE_NAME && !f.vfos.is_empty()
        });
        engine
            .commands
            .send(Command::SampleRate(1_024_000.0))
            .unwrap();
        let frame = next_frame(&engine, |f| f.control_error.is_some());
        assert_eq!(frame.info.sample_rate, RATE);
        assert!(
            frame.control_error.unwrap().contains("sample rate"),
            "the error names what could not change"
        );
    }

    #[test]
    fn idle_the_sample_rate_sets_the_band_and_the_vfos_in_it() {
        let data = tempfile::tempdir().unwrap();
        let engine = Engine::start_with_paths(
            None,
            Tuning::default(),
            vec![nfm_at(1, 200_000.0)],
            0.0,
            test_paths(data.path()),
        )
        .unwrap();
        assert_eq!(engine.info.sample_rate, DEFAULT_SAMPLE_RATE);
        assert!(engine.source_is_idle());
        engine
            .commands
            .send(Command::SampleRate(250_000.0))
            .unwrap();
        let frame = next_frame(&engine, |f| f.info.sample_rate == 250_000.0);
        assert_eq!(frame.info.name, IDLE_SOURCE_NAME);
        assert_eq!(frame.control_error, None);
        engine
            .commands
            .send(Command::SampleRate(500_000.0))
            .unwrap();
        // A rate the RTL2832U does not have never reaches the idle band.
        engine
            .commands
            .send(Command::SampleRate(1_024_000.0))
            .unwrap();
        next_frame(&engine, |f| {
            assert_ne!(f.info.sample_rate, 500_000.0);
            f.info.sample_rate == 1_024_000.0
        });

        // After a source closes, the idle band keeps the rate asked for.
        let dir = tempfile::tempdir().expect("temp dir");
        engine
            .commands
            .send(open_command(write_tone(dir.path())))
            .unwrap();
        next_frame(&engine, |f| f.info.name != IDLE_SOURCE_NAME);
        engine.commands.send(Command::CloseSource).unwrap();
        let closed = next_frame(&engine, |f| f.info.name == IDLE_SOURCE_NAME);
        assert_eq!(closed.info.sample_rate, 1_024_000.0);
    }

    #[test]
    fn idle_the_engine_starts_at_the_saved_sample_rate() {
        let tuning = Tuning {
            sample_rate: Some(1_024_000.0),
            ..Tuning::default()
        };
        let data = tempfile::tempdir().unwrap();
        let engine =
            Engine::start_with_paths(None, tuning, Vec::new(), 0.0, test_paths(data.path()))
                .unwrap();
        assert_eq!(engine.info.sample_rate, 1_024_000.0);
    }

    #[test]
    fn active_specs_hold_back_the_vfos_outside_the_band_and_narrow_wide_ones() {
        let mut wfm = nfm_at(3, 0.0);
        wfm.config = VfoConfig {
            bandwidth_hz: Some(250_000.0),
            ..VfoConfig::new(0.0, Mode::Wfm)
        };
        let specs = [nfm_at(1, 200_000.0), nfm_at(2, -50_000.0), wfm];
        let ids = |rate| -> Vec<u32> { active_specs(&specs, rate).iter().map(|s| s.id).collect() };
        assert_eq!(ids(2_400_000.0), [1, 2, 3]);
        assert_eq!(ids(250_000.0), [2, 3]);
        let narrow = active_specs(&specs, 250_000.0);
        assert_eq!(narrow[1].config.bandwidth_hz(), 200_000.0);
        assert_eq!(narrow[0], specs[1], "a VFO that fits is left as it is");
        assert_eq!(active_specs(&specs, 2_400_000.0)[2], wfm);
    }

    #[test]
    fn rebuilding_a_slot_moves_dsp_and_decoders_to_the_new_rate() {
        let dir = tempfile::tempdir().unwrap();
        let mut sink = Sink {
            events: Vec::new(),
            log: EventLog::new(dir.path().to_path_buf()),
        };
        let mut error = None;
        let mut table = AircraftTable::default();
        let clock = Instant::now();
        let mut spec = nfm_at(1, 25_000.0);
        spec.tetra = true;
        spec.pocsag = true;
        let mut slot = Slot::new(spec, 2_400_000.0);
        slot.sync_tetra(2_400_000.0, 462e6, false, &mut sink, &mut error);
        slot.sync_pocsag(2_400_000.0, 462e6, false, &mut sink, &mut error);
        assert_eq!(slot.tetra.as_ref().unwrap().sample_rate(), 2_400_000.0);
        assert_eq!(slot.vfo.channel_rate(), 50_000.0);
        slot.writer = Some(WavWriter::create(&dir.path().join("a.wav"), 48_000).unwrap());
        slot.mix.feed(&[0.25; 64], &[]);
        let queued = slot.mix.len();

        slot.rebuild(
            1_024_000.0,
            462e6,
            &LcnTable::default(),
            &[],
            &mut sink,
            &mut error,
            &mut acars_closing(462e6, &clock, &mut table),
        );
        assert_eq!(error, None);
        assert_eq!(slot.tetra.as_ref().unwrap().sample_rate(), 1_024_000.0);
        assert_eq!(slot.vfo.channel_rate(), 51_200.0);
        assert!(slot.pocsag.is_some());
        assert_eq!(slot.vfo.config(), &spec.config);
        // Listening and the audio file go on.
        assert!(slot.writer.is_some());
        assert_eq!(slot.mix.len(), queued);
    }

    /// Counts what reaches the audio device.
    #[derive(Default)]
    struct CountingSink {
        pushes: Vec<(Vec<f32>, Vec<f32>)>,
    }

    impl crate::mixer::AudioSink for CountingSink {
        fn push(&mut self, audio: &[f32], difference: &[f32]) {
            self.pushes.push((audio.to_vec(), difference.to_vec()));
        }
    }

    #[test]
    fn the_mix_sums_the_listened_vfos_with_their_volume_once_per_block() {
        let fs = 250_000.0;
        let mut slots = vec![
            Slot::new(mix_spec(1, true, 1.0, true), fs),
            Slot::new(mix_spec(2, false, 1.0, false), fs),
            Slot::new(mix_spec(3, true, 0.5, false), fs),
        ];
        let mut mixer = Mixer::new();
        let mut sink = CountingSink::default();
        let n = 480;
        for block in 0..4 {
            for slot in &mut slots {
                slot.queue_audio(&vec![0.2; n]);
            }
            assert!(slots[1].mix.is_empty(), "a muted VFO queues nothing");
            mixer.play(n, listened(&mut slots), &mut sink);
            assert_eq!(sink.pushes.len(), block + 1, "one push per block");
        }
        // After the cushion: 0.2 + 0.5 × 0.2, the muted one left out; two VFOs, so mono.
        let (audio, difference) = sink.pushes.last().unwrap();
        assert_eq!(audio.len(), n);
        assert!(
            audio.iter().all(|&s| (s - 0.3).abs() < 1e-6),
            "{:?}",
            &audio[..4]
        );
        assert!(difference.is_empty());
    }

    #[test]
    fn the_audio_clock_is_the_input_duration_at_every_sample_rate() {
        for fs in [
            250_000.0,
            1_024_000.0,
            1_400_000.0,
            1_800_000.0,
            1_920_000.0,
            2_048_000.0,
            2_400_000.0,
            2_560_000.0,
            2_880_000.0,
            3_200_000.0,
        ] {
            let hop = ((fs / ROWS_PER_SECOND).round() as usize).max(1);
            assert_eq!(block_audio_samples(hop, fs), 1200, "{fs} S/s");
        }
        assert_eq!(block_audio_samples(1000, 48_000.0), 1000);
        assert_eq!(block_audio_samples(1, 250_000.0), 1);
    }

    #[test]
    fn vfos_with_bursty_block_lengths_mix_on_the_nominal_clock() {
        let fs = 250_000.0;
        let mut slots = vec![
            Slot::new(mix_spec(1, true, 1.0, true), fs),
            Slot::new(mix_spec(2, true, 1.0, false), fs),
        ];
        let mut mixer = Mixer::new();
        let mut sink = CountingSink::default();
        let n = block_audio_samples(6250, fs);
        let mut fed = 0;
        for block in 0..40 {
            let next = fed + 1200;
            let burst = next / 768 * 768 - fed / 768 * 768;
            fed = next;
            slots[0].queue_audio(&vec![0.2; burst]);
            slots[1].queue_audio(&vec![0.1; 1200]);
            mixer.play(n, listened(&mut slots), &mut sink);
            if block > 0 {
                let (audio, _) = sink.pushes.last().unwrap();
                assert_eq!(sink.pushes.last().unwrap().0.len(), 1200);
                assert!(
                    audio.iter().all(|&s| (s - 0.3).abs() < 1e-6),
                    "hole at block {block}",
                );
            }
        }
    }

    #[test]
    fn muting_a_vfo_empties_its_queue_and_unmuting_restarts_it() {
        let mut slot = Slot::new(mix_spec(1, true, 1.0, true), 250_000.0);
        slot.queue_audio(&[0.1; 100]);
        assert_eq!(slot.mix.len(), crate::mixer::CUSHION + 100);
        slot.spec.listen = false;
        slot.queue_audio(&[0.1; 100]);
        assert!(slot.mix.is_empty());
        slot.spec.listen = true;
        slot.queue_audio(&[0.1; 100]);
        assert_eq!(slot.mix.len(), crate::mixer::CUSHION + 100);
    }

    #[test]
    fn a_muted_vfo_does_not_turn_the_only_listened_one_to_mono() {
        let mut slots = vec![
            Slot::new(mix_spec(1, true, 1.0, true), 250_000.0),
            Slot::new(mix_spec(2, false, 1.0, false), 250_000.0),
        ];
        assert_eq!(listened(&mut slots).count(), 1);
        let mut mixer = Mixer::new();
        let mut sink = CountingSink::default();
        mixer.play(64, listened(&mut slots), &mut sink);
        assert_eq!(sink.pushes[0].1.len(), 64, "stereo kept");
    }

    #[test]
    fn all_muted_still_plays_a_block_of_silence() {
        let mut slots = vec![Slot::new(mix_spec(1, false, 1.0, true), 250_000.0)];
        let mut mixer = Mixer::new();
        let mut sink = CountingSink::default();
        slots[0].queue_audio(&[0.5; 64]);
        mixer.play(64, listened(&mut slots), &mut sink);
        assert_eq!(sink.pushes.len(), 1);
        assert_eq!(sink.pushes[0].0, vec![0.0; 64]);
    }

    #[test]
    fn the_trunking_panels_follow_the_selected_vfo() {
        let tetra = |id, selected| VfoSpec {
            tetra: true,
            ..mix_spec(id, true, 1.0, selected)
        };
        let nfm = |id, selected| mix_spec(id, true, 1.0, selected);
        let is_tetra = |spec: &VfoSpec| spec.tetra;
        // The selected one, even when it is not the first.
        let specs = [tetra(1, false), tetra(2, true)];
        assert_eq!(trunk_index(&specs, is_tetra), Some(1));
        // Listening does not matter: the selected one wins even when muted.
        let specs = [
            tetra(1, false),
            VfoSpec {
                listen: false,
                ..tetra(2, true)
            },
        ];
        assert_eq!(trunk_index(&specs, is_tetra), Some(1));
        // A selected VFO without the decoder: the first one that has it.
        let specs = [nfm(1, true), tetra(2, false), tetra(3, false)];
        assert_eq!(trunk_index(&specs, is_tetra), Some(1));
        // Nobody with the decoder.
        let specs = [nfm(1, true), nfm(2, false)];
        assert_eq!(trunk_index(&specs, is_tetra), None);
        assert_eq!(trunk_index(&[], is_tetra), None);
    }

    #[test]
    fn call_capture_keeps_a_pre_roll_only_while_armed() {
        let info = idle_info(145e6, DEFAULT_SAMPLE_RATE);
        let block = vec![Cf32::new(0.1, 0.0); 4096];
        let mut error = None;
        let data = tempfile::tempdir().unwrap();
        let mut capture = CallCapture::new(10_000.0, test_paths(data.path()).recordings_dir);
        capture.feed(&block, false, false, &info, 145e6, &mut error);
        assert!(capture.pre.is_empty(), "no trunk VFO: nothing is buffered");
        for _ in 0..10 {
            capture.feed(&block, true, false, &info, 145e6, &mut error);
        }
        assert_eq!(capture.pre.len(), 20_000, "2 s at 10 kS/s");
        capture.feed(&block, false, false, &info, 145e6, &mut error);
        assert!(capture.pre.is_empty(), "disarmed: the pre-roll is dropped");
        assert!(error.is_none());
    }

    #[test]
    fn a_squelch_change_keeps_the_vfo_running() {
        let fs = 250_000.0;
        let tone: Vec<Cf32> = (0..fs as usize)
            .map(|n| Cf32::from_polar(0.1, (n as f64 * 0.37).sin() as f32 * 2.0))
            .collect();
        let (first, second) = tone.split_at(tone.len() / 2);
        let mut config = VfoConfig::new(
            0.0,
            Mode::Nfm {
                deviation_hz: 5_000.0,
            },
        );
        let mut spec = VfoSpec {
            id: 1,
            config,
            listen: true,
            volume: 1.0,
            selected: false,
            record: false,
            skip_silence: false,
            voice_filter: true,
            auto_notch: false,
            noise_blanker: None,
            noise_reduction: None,
            pocsag: false,
            aprs: false,
            acars: false,
            flex: false,
            ism: false,
            tetra: false,
            edacs: false,
            dmr: false,
            selected_call: None,
        };
        let mut slot = Slot::new(spec, fs);
        assert_eq!(
            *slot.vfo.voice(),
            spec_voice(&spec),
            "voice set at creation"
        );
        assert!(slot.vfo.voice().squelch_tail);
        let mut reference = Vfo::new(fs, config);
        reference.set_voice(spec_voice(&spec));
        let (mut a, mut b) = (Vec::new(), Vec::new());
        reference.process(first, &mut a);
        slot.vfo.process(first, &mut b);

        // A threshold the signal always exceeds: rebuilding the VFO would restart filters
        // and demodulator, and the audio would differ from the uninterrupted one.
        config.squelch_dbfs = Some(-60.0);
        spec.config = config;
        slot.set_config(fs, &spec);
        assert_eq!(slot.vfo.config().squelch_dbfs, Some(-60.0));
        reference.process(second, &mut a);
        slot.vfo.process(second, &mut b);
        assert_eq!(a, b);

        // The voice settings change in place.
        spec.voice_filter = false;
        spec.noise_blanker = Some(12.0);
        slot.set_config(fs, &spec);
        assert_eq!(*slot.vfo.voice(), spec_voice(&spec));
        assert_eq!(slot.vfo.voice().highpass_hz, None);
        assert_eq!(
            slot.vfo.voice().noise_blanker.map(|nb| nb.threshold_db),
            Some(12.0)
        );

        // So does the noise reduction.
        let nr = |method, level_db| Some(NrConfig { method, level_db });
        spec.noise_reduction = nr(heterodyne_dsp::NrMethod::Spectral, 15.0);
        slot.set_config(fs, &spec);
        assert_eq!(slot.vfo.noise_reduction(), spec.noise_reduction);
        spec.noise_reduction = nr(heterodyne_dsp::NrMethod::Spectral, 25.0);
        slot.set_config(fs, &spec);
        assert_eq!(slot.vfo.noise_reduction(), spec.noise_reduction);

        // A new bandwidth needs a new chain, which gets the voice settings again.
        config.bandwidth_hz = Some(25_000.0);
        spec.config = config;
        slot.set_config(fs, &spec);
        assert_eq!(slot.vfo.config().bandwidth_hz, Some(25_000.0));
        assert_eq!(*slot.vfo.voice(), spec_voice(&spec));
        assert!(slot.vfo.voice().noise_blanker.is_some());
        assert_eq!(slot.vfo.noise_reduction(), spec.noise_reduction);

        // WFM has no voice processing at all.
        spec.config = VfoConfig::new(0.0, Mode::Wfm);
        slot.set_config(fs, &spec);
        assert!(slot.vfo.voice().is_off());
        assert_eq!(slot.vfo.noise_reduction(), None);
    }

    #[test]
    fn a_failed_open_leaves_the_engine_idle_and_ready() {
        let data = tempfile::tempdir().expect("temp dir");
        let engine = Engine::start_with_paths(
            None,
            Tuning::default(),
            Vec::new(),
            0.0,
            test_paths(data.path()),
        )
        .expect("starts");
        let dir = tempfile::tempdir().expect("temp dir");
        engine
            .commands
            .send(open_command(dir.path().join("missing.sigmf-meta")))
            .unwrap();
        let failed = next_frame(&engine, |frame| frame.control_error.is_some());
        assert_eq!(failed.info.name, IDLE_SOURCE_NAME);
        assert!(failed.source_error.is_none());

        engine
            .commands
            .send(open_command(write_tone(dir.path())))
            .unwrap();
        let running = next_frame(&engine, |frame| frame.info.name != IDLE_SOURCE_NAME);
        assert!(running.control_error.is_none());

        engine.commands.send(Command::CloseSource).unwrap();
        let closed = next_frame(&engine, |frame| frame.info.name == IDLE_SOURCE_NAME);
        assert!(closed.control_error.is_none());
        assert!(closed.source_error.is_none());
    }

    #[test]
    fn engine_survives_the_end_of_the_source_and_opens_another() {
        let source = EndingSource {
            info: SourceInfo {
                name: "ending".to_string(),
                sample_rate: RATE,
                center_freq: 100e6,
                freq_range_hz: FULL_FREQ_RANGE_HZ,
                live: false,
            },
            left: 10_000,
        };
        let data = tempfile::tempdir().expect("temp dir");
        let engine = Engine::start_with_paths(
            Some(Box::new(source)),
            Tuning::default(),
            Vec::new(),
            0.0,
            test_paths(data.path()),
        )
        .expect("engine starts");

        let stopped = next_frame(&engine, |frame| frame.source_error.is_some());
        assert_eq!(stopped.info.name, IDLE_SOURCE_NAME);

        let dir = tempfile::tempdir().expect("temp dir");
        let meta_path = write_tone(dir.path());

        engine
            .commands
            .send(open_command(meta_path))
            .expect("engine still listening");
        let running = next_frame(&engine, |frame| {
            frame.source_error.is_none() && frame.info.name != IDLE_SOURCE_NAME
        });
        assert_eq!(running.info.sample_rate, RATE);
        assert_eq!(running.center_freq, 145e6);
    }

    #[test]
    fn skip_silence_recording_starts_the_timer_on_an_open_squelch() {
        let (source, _) = RtlLike::start(2_400_000.0, 200_000.0);
        let data = tempfile::tempdir().expect("temp dir");
        let paths = test_paths(data.path());
        let mut spec = nfm_at(1, 200_000.0);
        spec.record = true;
        spec.skip_silence = true;
        let engine = Engine::start_with_paths(
            Some(source),
            Tuning::default(),
            vec![spec],
            0.0,
            paths.clone(),
        )
        .expect("engine starts");

        let frame = next_frame(&engine, |frame| {
            frame
                .vfos
                .iter()
                .any(|status| status.recorded_s.is_some_and(|seconds| seconds > 0.0))
        });
        assert!(
            frame.vfos[0]
                .recorded_s
                .is_some_and(|seconds| seconds > 0.0)
        );
        drop(engine);

        let files: Vec<_> = std::fs::read_dir(&paths.recordings_dir)
            .expect("recordings dir")
            .flatten()
            .collect();
        assert_eq!(files.len(), 1);
        assert!(files[0].metadata().expect("metadata").len() > 44);
    }
}
