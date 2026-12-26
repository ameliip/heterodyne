//! Workspace shell: persistent top bar (source, S-meter, view selector), the shared VFO and
//! engine state, and the view dispatcher. The Radio view itself lives in `radio.rs`.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::mpsc::{RecvTimeoutError, Sender, channel};

use gpui_kit::component::IndexPath;
use gpui_kit::component::Root;
use gpui_kit::component::WindowExt;
use gpui_kit::component::input::{InputEvent, InputState};
use gpui_kit::component::searchable_list::{SearchableListItem, SearchableVec};
use gpui_kit::component::select::{SelectEvent, SelectState};
use gpui_kit::component::slider::{SliderEvent, SliderState, SliderValue};
use gpui_kit::*;
use heterodyne_decoders::adsb::ADSB_FREQ_HZ;
use heterodyne_dsp::{Mode, VfoConfig};
use heterodyne_source::{Gain, SourceInfo, SourceSpec, Tuning, step_gain};

use crate::acars::AcarsReport;
use crate::adsb::AdsbReport;
use crate::aprs::AprsReport;
use crate::audio::AudioReport;
use crate::config::{
    AppConfig, Bookmark, DmrConfig, DmrSiteConfig, EdacsConfig, RadioConfig, SourceConfig,
    StationConfig,
};
use crate::dmr::DmrReport;
use crate::edacs::EdacsReport;
use crate::engine::{Command, Engine, Frame, VfoSpec, VfoStatus, recordings_dir};
use crate::events::Panel;
use crate::scope::ViewRange;
use crate::tetra::{ActivityFilter, TrunkReport};
use crate::ui::aviation::AviationView;
use crate::ui::radio::{RadioView, bookmark_manager_overlay};
use crate::ui::theme::{BACKGROUND, CYAN, GRID, PANEL, TEXT};
use crate::ui::trunking::TrunkingView;
use crate::ui::vfo_bar::{source_readout, vfo_pills};
use crate::ui::voice::VoiceView;
use crate::ui::widgets::button;
use crate::update::AvailableUpdate;
use crate::voice_settings::{
    NB_THRESHOLD_DEFAULT_DB, NR_LEVEL_DEFAULT_DB, NrChoice, clamp_nr_level, clamp_threshold,
    nr_config, step_nr_level, step_threshold,
};

/// Maximum number of simultaneous VFOs.
pub(crate) const MAX_VFOS: usize = 8;
/// Tuning step with the mouse, in Hz.
const TUNE_STEP_HZ: f64 = 100.0;
/// Quiet time before the settings are written after the last change, in milliseconds.
const CONFIG_SAVE_DEBOUNCE_MS: u64 = 800;
/// Height from the top edge that reveals the fullscreen window controls, in pixels.
const FULLSCREEN_REVEAL_HEIGHT: f32 = 44.0;

/// A settings write asked by the UI: radio/source changes are debounced, station and bookmarks
/// are written right away.
enum SaveRequest {
    Debounced(AppConfig),
    Now(AppConfig),
    /// Synchronous write used when the window closes or the app quits.
    Flush(AppConfig, Sender<()>),
}

/// Starts the background writer that debounces the settings and never blocks the UI thread.
fn spawn_config_saver() -> Sender<SaveRequest> {
    let (tx, rx) = channel();
    std::thread::spawn(move || {
        let debounce = std::time::Duration::from_millis(CONFIG_SAVE_DEBOUNCE_MS);
        let mut pending: Option<AppConfig> = None;
        loop {
            let request = if pending.is_some() {
                match rx.recv_timeout(debounce) {
                    Ok(request) => Some(request),
                    Err(RecvTimeoutError::Timeout) => {
                        if let Some(config) = pending.take() {
                            config.save();
                        }
                        None
                    }
                    Err(RecvTimeoutError::Disconnected) => {
                        if let Some(config) = pending.take() {
                            config.save();
                        }
                        break;
                    }
                }
            } else {
                match rx.recv() {
                    Ok(request) => Some(request),
                    Err(_) => break,
                }
            };
            match request {
                Some(SaveRequest::Debounced(config)) => pending = Some(config),
                Some(SaveRequest::Now(config)) => {
                    pending = None;
                    config.save();
                }
                Some(SaveRequest::Flush(config, done)) => {
                    pending = None;
                    config.save();
                    let _ = done.send(());
                }
                None => {}
            }
        }
    });
    tx
}

/// The selectable top-level views of the workspace.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppView {
    Radio,
    Trunking,
    Aviation,
    Voice,
}

impl AppView {
    const ALL: [AppView; 4] = [
        AppView::Radio,
        AppView::Trunking,
        AppView::Aviation,
        AppView::Voice,
    ];

    fn label(self) -> &'static str {
        match self {
            AppView::Radio => "Radio",
            AppView::Trunking => "Trunking",
            AppView::Aviation => "Aviation",
            AppView::Voice => "Digital Voice",
        }
    }

    fn id(self) -> &'static str {
        match self {
            AppView::Radio => "view-radio",
            AppView::Trunking => "view-trunking",
            AppView::Aviation => "view-aviation",
            AppView::Voice => "view-voice",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SourceKind {
    Usb,
    Tcp,
}

impl SourceKind {
    /// Parses the value stored in the config, accepting any case.
    fn from_config(name: &str) -> Option<Self> {
        match name.to_ascii_lowercase().as_str() {
            "usb" => Some(Self::Usb),
            "tcp" => Some(Self::Tcp),
            _ => None,
        }
    }

    /// Value written to the config.
    fn config_name(self) -> &'static str {
        match self {
            Self::Usb => "Usb",
            Self::Tcp => "Tcp",
        }
    }
}

/// A connected RTL-SDR dongle as offered by the source dropdown.
#[derive(Clone)]
pub(crate) struct Dongle {
    pub(crate) index: u32,
    pub(crate) label: SharedString,
}

impl SearchableListItem for Dongle {
    type Value = u32;

    fn title(&self) -> SharedString {
        self.label.clone()
    }

    fn value(&self) -> &Self::Value {
        &self.index
    }
}

/// A sample rate offered by the Radio card dropdown, in S/s.
#[derive(Clone)]
pub(crate) struct RateChoice {
    pub(crate) rate: u32,
    pub(crate) label: SharedString,
}

impl SearchableListItem for RateChoice {
    type Value = u32;

    fn title(&self) -> SharedString {
        self.label.clone()
    }

    fn value(&self) -> &Self::Value {
        &self.rate
    }
}

/// Text of a sample rate in the dropdown: kS/s below 1 MS/s, MS/s with the digits needed above;
/// the rates where an RTL-SDR may lose samples are marked.
pub(crate) fn rate_label(rate: f64) -> String {
    let text = if rate < 1e6 {
        format!("{} kS/s", trim_decimals(rate / 1e3))
    } else {
        format!("{} MS/s", trim_decimals(rate / 1e6))
    };
    if heterodyne_source::is_unstable_sample_rate(rate) {
        format!("{text}  unstable")
    } else {
        text
    }
}

/// Up to three decimals, without trailing zeros.
fn trim_decimals(value: f64) -> String {
    let text = format!("{value:.3}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// The choices of the sample rate dropdown.
fn rate_choices() -> Vec<RateChoice> {
    heterodyne_source::SAMPLE_RATES
        .iter()
        .map(|rate| RateChoice {
            rate: *rate as u32,
            label: rate_label(*rate).into(),
        })
        .collect()
}

/// Lists the RTL-SDR dongles currently plugged in; empty without native USB support or on error.
#[cfg(feature = "rtlsdr")]
fn enumerate_dongles() -> Vec<Dongle> {
    heterodyne_source::rtlsdr::list_devices()
        .unwrap_or_default()
        .into_iter()
        .map(|device| Dongle {
            index: device.index,
            label: format!("{}: {}", device.index, device.name).into(),
        })
        .collect()
}

#[cfg(not(feature = "rtlsdr"))]
fn enumerate_dongles() -> Vec<Dongle> {
    Vec::new()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ModeKind {
    Nfm,
    Wfm,
    Am,
    Usb,
    Lsb,
    Cw,
}

impl ModeKind {
    pub(crate) fn label(self) -> &'static str {
        match self {
            ModeKind::Nfm => "NFM",
            ModeKind::Wfm => "WFM",
            ModeKind::Am => "AM",
            ModeKind::Usb => "USB",
            ModeKind::Lsb => "LSB",
            ModeKind::Cw => "CW",
        }
    }

    /// Parses the mode stored in the config, accepting any case.
    pub(crate) fn from_config(name: &str) -> Option<Self> {
        match name.to_ascii_uppercase().as_str() {
            "NFM" | "FM" => Some(Self::Nfm),
            "WFM" => Some(Self::Wfm),
            "AM" => Some(Self::Am),
            "USB" => Some(Self::Usb),
            "LSB" => Some(Self::Lsb),
            "CW" => Some(Self::Cw),
            _ => None,
        }
    }

    /// Selectable channel widths, in Hz, and the index of the default one.
    pub(crate) fn bandwidths(self) -> (&'static [f64], usize) {
        match self {
            ModeKind::Nfm => (&[6_250.0, 12_500.0, 25_000.0], 1),
            ModeKind::Wfm => (&[150_000.0, 200_000.0, 250_000.0], 1),
            ModeKind::Am => (&[6_000.0, 8_330.0, 10_000.0], 2),
            ModeKind::Usb | ModeKind::Lsb => (&[2_400.0, 2_700.0, 3_000.0], 1),
            ModeKind::Cw => (&[200.0, 500.0, 1_000.0], 1),
        }
    }
}

/// Ordering of the Bookmark Manager list; `Custom` keeps the file order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BookmarkSort {
    Custom,
    NameAsc,
    NameDesc,
    FreqAsc,
    FreqDesc,
}

impl BookmarkSort {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Custom => "Custom",
            Self::NameAsc => "Name A→Z",
            Self::NameDesc => "Name Z→A",
            Self::FreqAsc => "Freq ↑",
            Self::FreqDesc => "Freq ↓",
        }
    }

    pub(crate) fn next(self) -> Self {
        match self {
            Self::Custom => Self::NameAsc,
            Self::NameAsc => Self::NameDesc,
            Self::NameDesc => Self::FreqAsc,
            Self::FreqAsc => Self::FreqDesc,
            Self::FreqDesc => Self::Custom,
        }
    }
}

/// VFO state as seen by the user.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct VfoState {
    pub(crate) id: u32,
    pub(crate) offset_hz: f64,
    pub(crate) kind: ModeKind,
    pub(crate) bandwidth_index: usize,
    pub(crate) squelch_dbfs: Option<f64>,
    pub(crate) recording: bool,
    pub(crate) skip_silence: bool,
    /// Voice band-pass and de-emphasis (NFM and AM).
    pub(crate) voice_filter: bool,
    /// Automatic notch of narrow carriers in the NFM channel.
    pub(crate) auto_notch: bool,
    /// Noise blanker on; the threshold is kept while it is off.
    pub(crate) noise_blanker: bool,
    pub(crate) nb_threshold_db: f64,
    /// Noise reduction method; the level is kept while it is off.
    pub(crate) nr: NrChoice,
    pub(crate) nr_level_db: f64,
    /// POCSAG decoding on this VFO's channel.
    pub(crate) pocsag: bool,
    /// APRS decoding on this VFO's channel.
    pub(crate) aprs: bool,
    /// ACARS decoding on this VFO's channel.
    pub(crate) acars: bool,
    /// FLEX decoding on this VFO's channel.
    pub(crate) flex: bool,
    /// ISM sensor decoding on this VFO's channel.
    pub(crate) ism: bool,
    /// TETRA decoding on this VFO's channel.
    pub(crate) tetra: bool,
    /// EDACS decoding and trunk tracking on this VFO's channel.
    pub(crate) edacs: bool,
    /// DMR decoding on this VFO's channel.
    pub(crate) dmr: bool,
    /// Call to listen to among those followed by the trunk tracker; `None` = automatic.
    pub(crate) selected_call: Option<u16>,
    /// Volume of its audio in the mix, from 0 to 1 (before the master volume).
    pub(crate) volume: f32,
    /// Its audio is left out of the mix.
    pub(crate) muted: bool,
}

/// Step of the VFO volume for one notch of the mouse wheel over its pill.
pub(crate) const VFO_VOLUME_STEP: f32 = 0.05;

/// The VFO list as the engine wants it: every VFO not muted is listened to, with its volume;
/// `active` is the selected one, followed by the trunking panels.
pub(crate) fn vfo_specs(vfos: &[VfoState], active: usize) -> Vec<VfoSpec> {
    vfos.iter()
        .enumerate()
        .map(|(index, vfo)| VfoSpec {
            id: vfo.id,
            config: vfo.config(),
            listen: !vfo.muted,
            volume: vfo.volume,
            selected: index == active,
            record: vfo.recording,
            skip_silence: vfo.skip_silence,
            voice_filter: vfo.voice_filter,
            auto_notch: vfo.auto_notch,
            noise_blanker: vfo.nb_threshold(),
            noise_reduction: vfo.nr_config(),
            pocsag: vfo.pocsag,
            aprs: vfo.aprs,
            acars: vfo.acars,
            flex: vfo.flex,
            ism: vfo.ism,
            tetra: vfo.tetra,
            edacs: vfo.edacs,
            dmr: vfo.dmr,
            selected_call: vfo.selected_call,
        })
        .collect()
}

/// A new VFO with the settings of `from` (tuning, voice processing, volume and mute), the
/// decoders and the recording off, at `offset_hz`.
pub(crate) fn added_vfo(from: &VfoState, id: u32, offset_hz: f64) -> VfoState {
    VfoState {
        id,
        offset_hz,
        recording: false,
        pocsag: false,
        aprs: false,
        acars: false,
        flex: false,
        ism: false,
        tetra: false,
        edacs: false,
        dmr: false,
        selected_call: None,
        ..*from
    }
}

/// The `[radio]` section saved for `vfo`, with the center frequency and the master volume.
fn radio_config(center_freq_hz: f64, master_volume: f32, vfo: &VfoState) -> RadioConfig {
    RadioConfig {
        center_freq_hz,
        vfo_offset_hz: vfo.offset_hz,
        mode: vfo.kind.label().to_string(),
        bandwidth_index: vfo.bandwidth_index,
        squelch_dbfs: vfo.squelch_dbfs,
        volume: master_volume,
        skip_silence: vfo.skip_silence,
        voice_filter: Some(vfo.voice_filter),
        auto_notch: vfo.auto_notch,
        noise_blanker: vfo.noise_blanker,
        nb_threshold_db: Some(vfo.nb_threshold_db),
        noise_reduction: Some(vfo.nr.config_name().to_string()),
        nr_level_db: Some(vfo.nr_level_db),
        vfo_volume: Some(vfo.volume),
        muted: vfo.muted,
    }
}

/// A VFO volume from the settings: missing or invalid = full volume.
fn saved_vfo_volume(volume: Option<f32>) -> f32 {
    match volume {
        Some(v) if v.is_finite() => v.clamp(0.0, 1.0),
        _ => 1.0,
    }
}

/// Parses the LCN table text (`1=866.025, 2=866.0375`) into entries in MHz.
fn parse_lcn_table(text: &str) -> Result<Vec<(u8, f64)>, String> {
    let mut entries = Vec::new();
    for item in text.split([',', ';', '\n']) {
        let item = item.trim();
        if item.is_empty() {
            continue;
        }
        let (lcn, freq) = item
            .split_once('=')
            .ok_or_else(|| format!("invalid LCN entry: {item} (expected LCN=MHz)"))?;
        let lcn: u8 = lcn
            .trim()
            .parse()
            .map_err(|_| format!("invalid LCN: {}", lcn.trim()))?;
        let mhz: f64 = freq
            .trim()
            .parse()
            .map_err(|_| format!("invalid frequency: {}", freq.trim()))?;
        entries.push((lcn, mhz * 1e6));
    }
    Ok(entries)
}

/// Formats a DMR control frequency in Hz as MHz for the profile editor.
fn format_dmr_control_mhz(hz: f64) -> String {
    if hz > 0.0 {
        format!("{:.4}", hz / 1e6)
    } else {
        String::new()
    }
}

/// Parses the control frequency in MHz (`420.41875` or `420.41875MHz`); empty means unbound.
fn parse_dmr_control_mhz(text: &str) -> Result<f64, String> {
    let mut value = text.trim();
    if value.is_empty() {
        return Ok(0.0);
    }
    for suffix in ["MHz", "mhz", "M"] {
        if let Some(stripped) = value.strip_suffix(suffix) {
            value = stripped.trim();
            break;
        }
    }
    let mhz: f64 = value
        .parse()
        .map_err(|_| format!("invalid DMR control frequency: {}", text.trim()))?;
    if !mhz.is_finite() || mhz <= 0.0 {
        return Err(format!("invalid DMR control frequency: {}", text.trim()));
    }
    Ok(mhz * 1e6)
}

/// Formats channel/frequency entries in the configurable table text format.
fn format_dmr_entries(entries: impl IntoIterator<Item = (u16, f64)>) -> String {
    let mut table = heterodyne_trunk::DmrChannelTable::new();
    for (channel, hz) in entries {
        let _ = table.set(channel, hz);
    }
    table.to_string()
}

/// Builds engine site profiles from the persisted configuration text.
fn dmr_sites_from_config(
    sites: &[DmrSiteConfig],
) -> Result<Vec<heterodyne_trunk::DmrSite>, String> {
    let mut out = Vec::new();
    for site in sites {
        let table = heterodyne_trunk::DmrChannelTable::parse(&site.table)
            .map_err(|error| format!("DMR table ({}): {error}", site.name))?;
        let learned = heterodyne_trunk::DmrChannelTable::parse(&site.learned)
            .map_err(|error| format!("DMR learned table ({}): {error}", site.name))?;
        out.push(heterodyne_trunk::DmrSite {
            name: site.name.clone(),
            control_hz: site.control_hz,
            table,
            learned,
            learn: site.learn,
            color_code: site.color_code,
            network: site.network,
            site: site.site,
        });
    }
    Ok(out)
}

impl VfoState {
    /// Noise blanker threshold for the engine; `None` while the blanker is off.
    pub(crate) fn nb_threshold(&self) -> Option<f64> {
        self.noise_blanker.then_some(self.nb_threshold_db)
    }

    /// Noise reduction for the engine; `None` while off and in WFM.
    pub(crate) fn nr_config(&self) -> Option<heterodyne_dsp::NrConfig> {
        nr_config(&self.config(), self.nr, self.nr_level_db)
    }

    pub(crate) fn bandwidth_hz(&self) -> f64 {
        self.kind.bandwidths().0[self.bandwidth_index]
    }

    pub(crate) fn config(&self) -> VfoConfig {
        let bw = self.bandwidth_hz();
        let mode = match self.kind {
            // Typical deviation: 2.5 kHz in 12.5 kHz channels, 5 kHz in 25 kHz ones.
            ModeKind::Nfm => Mode::Nfm {
                deviation_hz: bw * 0.2,
            },
            ModeKind::Wfm => Mode::Wfm,
            ModeKind::Am => Mode::Am,
            ModeKind::Usb => Mode::Usb,
            ModeKind::Lsb => Mode::Lsb,
            ModeKind::Cw => Mode::Cw { pitch_hz: 700.0 },
        };
        VfoConfig {
            offset_hz: self.offset_hz,
            mode,
            bandwidth_hz: Some(bw),
            squelch_dbfs: self.squelch_dbfs,
        }
    }

    /// Edges of the received band, as offsets from the band center.
    pub(crate) fn band(&self) -> (f64, f64) {
        self.config().edges_hz()
    }

    /// The channel lies outside the band sampled at `sample_rate`: the engine does not run the
    /// VFO (no audio, no decoders) until the band covers it again.
    pub(crate) fn out_of_band(&self, sample_rate: f64) -> bool {
        !self.config().fits(sample_rate)
    }
}

pub struct Workspace {
    pub(crate) engine: Engine,
    /// Last settings snapshot, including the bookmarks not exposed elsewhere.
    config: AppConfig,
    /// Channel to the background settings writer.
    save_tx: Sender<SaveRequest>,
    /// Currently selected top-level view.
    view: AppView,
    /// State owned only by the Radio view.
    pub(crate) radio: RadioView,
    /// Horizontal scroll of the Radio view's top bar card row.
    pub(crate) top_bar_scroll: ScrollHandle,
    /// Grab offset of the top bar scrollbar thumb while it is being dragged, if any.
    pub(crate) top_bar_drag: Option<f32>,
    /// Whether the Radio top bar cards overflow horizontally and need the scrollbar.
    pub(crate) top_bar_overflow: bool,
    /// Vertical scroll of the Trunking lists.
    pub(crate) scroll_talkgroups: ScrollHandle,
    pub(crate) scroll_neighbours: ScrollHandle,
    pub(crate) scroll_activity: ScrollHandle,
    /// Vertical scroll of the Trunking cell panels.
    pub(crate) scroll_cell: ScrollHandle,
    pub(crate) scroll_node: ScrollHandle,
    pub(crate) scroll_cell_data: ScrollHandle,
    /// State owned only by the Trunking view.
    #[allow(dead_code)]
    // No local state yet: hold/lockout/priority live in the engine commands.
    pub(crate) trunking: TrunkingView,
    /// State owned only by the Aviation view.
    #[allow(dead_code)] // Radar center/zoom state arrives in a later block.
    pub(crate) aviation: AviationView,
    /// State owned only by the Digital Voice view.
    #[allow(dead_code)] // No extra state yet: it all lives in the workspace reports.
    pub(crate) voice: VoiceView,
    pub(crate) vfos: Vec<VfoState>,
    /// Index in `vfos` of the selected one: the panels show it and the commands modify it.
    pub(crate) active: usize,
    /// VFO whose volume bar is being dragged, if any.
    pub(crate) pill_drag: Option<usize>,
    next_id: u32,
    pub(crate) status: HashMap<u32, VfoStatus>,
    pub(crate) audio: Option<AudioReport>,
    /// Seconds of wideband recorded, if IQ recording is in progress.
    pub(crate) iq_recorded_s: Option<f32>,
    /// Messages from the digital decoders, for the panel.
    pub(crate) events: Panel,
    /// ADS-B decoding enabled (on the wideband, not per VFO).
    pub(crate) adsb: bool,
    /// Latest aircraft table arrived from the engine.
    pub(crate) adsb_report: Option<AdsbReport>,
    /// Receiver station position for the local CPR anchor and the radar; `None` lets the
    /// engine estimate it from the global fixes.
    pub(crate) station_position: Option<(f64, f64)>,
    /// Text fields for the manual latitude and longitude.
    pub(crate) station_lat_input: Entity<InputState>,
    pub(crate) station_lon_input: Entity<InputState>,
    /// Feedback of the auto-locate request, shown under the radar title.
    pub(crate) station_status: Option<String>,
    /// An auto-locate request is in flight.
    pub(crate) locating: bool,
    /// The inputs must be refilled from `station_position` on the next render.
    pub(crate) station_inputs_dirty: bool,
    /// Results of the background auto-locate requests.
    locate_tx: async_channel::Sender<Result<(f64, f64), String>>,
    /// Latest APRS stations table arrived from the engine.
    pub(crate) aprs_report: Option<AprsReport>,
    /// Latest ACARS aircraft table arrived from the engine.
    pub(crate) acars_report: Option<AcarsReport>,
    /// Latest calls followed by the TETRA trunk tracker of the selected VFO (or the first TETRA
    /// one).
    pub(crate) trunk_report: Option<TrunkReport>,
    /// Which activity kinds the Activity Stream shows.
    pub(crate) activity_filter: ActivityFilter,
    /// The selected Activity Stream row (time and copied line), copied again by Ctrl+C.
    pub(crate) activity_selected: Option<(u64, String)>,
    /// Keyboard focus of the Activity Stream, so Ctrl+C reaches it after a click on a row.
    pub(crate) activity_focus: FocusHandle,
    /// Latest EDACS tracker state of the selected VFO (or the first EDACS one).
    pub(crate) edacs_report: Option<EdacsReport>,
    /// Latest DMR call state of the selected VFO (or the first DMR one).
    pub(crate) dmr_report: Option<DmrReport>,
    /// Text-editing state of the EDACS LCN table (`1=866.025, 2=866.0375, ...`).
    pub(crate) edacs_table_input: Entity<InputState>,
    /// Current EDACS LCN table text, kept in sync with the input for the settings snapshot.
    edacs_table_text: String,
    /// Text-editing state of the selected DMR profile name.
    pub(crate) dmr_name_input: Entity<InputState>,
    /// Current DMR profile name text.
    pub(crate) dmr_name_text: String,
    /// Text-editing state of the DMR control frequency in MHz.
    pub(crate) dmr_control_input: Entity<InputState>,
    /// Current DMR control frequency text.
    pub(crate) dmr_control_text: String,
    /// Text-editing state of the DMR channel table (`1=430.1000, 2=430.1125, ...`).
    pub(crate) dmr_table_input: Entity<InputState>,
    /// Current DMR channel table text, kept in sync with the input for the settings snapshot.
    pub(crate) dmr_table_text: String,
    /// Whether DMR learn mode is enabled for the selected profile.
    pub(crate) dmr_learn: bool,
    /// DMR site profiles, one per control channel.
    pub(crate) dmr_sites: Vec<DmrSiteConfig>,
    /// Index of the DMR site profile being edited.
    pub(crate) dmr_selected: usize,
    /// The table/name/control inputs must be refilled from their texts on the next render.
    pub(crate) dmr_input_dirty: bool,
    /// A delete of the selected DMR site is waiting for confirmation.
    pub(crate) dmr_delete_pending: bool,
    /// Whether the full Bookmark Manager overlay is open.
    pub(crate) bookmark_manager_open: bool,
    /// Keyboard focus of the manager panel, so Esc can close it.
    pub(crate) bookmark_manager_focus: FocusHandle,
    /// Vertical scroll position of the manager list.
    pub(crate) bookmark_scroll: ScrollHandle,
    /// First bookmark shown by the compact card window.
    pub(crate) bookmark_card_offset: usize,
    /// Search text of the manager, by name or frequency.
    pub(crate) bookmark_search_input: Entity<InputState>,
    /// Group filter of the manager, `None` for "All".
    pub(crate) bookmark_group_filter: Option<String>,
    /// Whether the group filter dropdown is expanded.
    pub(crate) bookmark_group_menu_open: bool,
    /// Current sort order of the manager list.
    pub(crate) bookmark_sort: BookmarkSort,
    /// Saved index being edited inline, if any.
    pub(crate) bookmark_edit: Option<usize>,
    /// Inline edit fields: name, frequency in MHz and group.
    pub(crate) bookmark_edit_name_input: Entity<InputState>,
    pub(crate) bookmark_edit_freq_input: Entity<InputState>,
    pub(crate) bookmark_edit_group_input: Entity<InputState>,
    /// Index into `BOOKMARK_MODES` of the mode being edited.
    pub(crate) bookmark_edit_mode: usize,
    /// Index into the mode's selectable bandwidths being edited.
    pub(crate) bookmark_edit_bandwidth: usize,
    pub(crate) recording_error: Option<String>,
    dropped_samples: u64,
    /// Why the source stopped, if it stopped.
    source_error: Option<String>,
    /// Frequency at the band center: changes when the receiver is retuned.
    pub(crate) center_freq: f64,
    /// The source is sampling the antenna directly, so tuner gain and AGC are bypassed.
    pub(crate) direct_sampling: bool,
    pub(crate) gain: Gain,
    /// Manual gain remembered while AGC is on, so turning AGC off restores it.
    pub(crate) manual_gain: f64,
    ppm: i32,
    control_error: Option<String>,
    pub(crate) volume: f32,
    /// Current source info, updated from the engine frames.
    pub(crate) source_info: SourceInfo,
    /// Current tuner gain scale, updated from the engine frames.
    pub(crate) gains_db: Vec<f64>,
    /// Source selected in the Radio card, and the rtl_tcp endpoint.
    pub(crate) source_kind: SourceKind,
    pub(crate) source_host: String,
    pub(crate) source_port: String,
    /// Text-editing states for the host and port fields; the strings above are
    /// kept in sync through their `InputEvent::Change` subscriptions.
    pub(crate) source_host_input: Entity<InputState>,
    pub(crate) source_port_input: Entity<InputState>,
    /// Connected dongles for the source dropdown, and the index of the selected one.
    pub(crate) source_device_index: u32,
    /// Dropdown state for the dongle picker.
    pub(crate) source_device_select: Entity<SelectState<SearchableVec<Dongle>>>,
    /// RTL-SDR sample rate chosen in the Radio card, in S/s, and its dropdown.
    pub(crate) sample_rate: f64,
    pub(crate) sample_rate_select: Entity<SelectState<SearchableVec<RateChoice>>>,
    /// Whether a source is currently open (drives the Start/Stop buttons).
    pub(crate) running: bool,
    /// Slider states, normalized to 0..1; the real range lives in the views.
    pub(crate) bandwidth_slider: Entity<SliderState>,
    pub(crate) squelch_slider: Entity<SliderState>,
    pub(crate) gain_slider: Entity<SliderState>,
    pub(crate) volume_slider: Entity<SliderState>,
    /// Whether the hover-revealed fullscreen window bar is shown.
    fullscreen_bar_visible: bool,
    /// Newer version announced by the last background update check, if any.
    available_update: Option<AvailableUpdate>,
}

/// Gain to fall back to when leaving AGC: the tuner step closest to mid-range.
fn manual_gain_default(scale: &[f64]) -> f64 {
    let (min, max) = match (scale.first(), scale.last()) {
        (Some(min), Some(max)) => (*min, *max),
        _ => (0.0, 50.0),
    };
    let mid = (min + max) * 0.5;
    scale
        .iter()
        .copied()
        .min_by(|a, b| (a - mid).abs().total_cmp(&(b - mid).abs()))
        .unwrap_or(mid)
}

/// Nearest gain step offered by the tuner; `db` itself when the scale is unknown.
fn snap_gain(scale: &[f64], db: f64) -> f64 {
    scale
        .iter()
        .copied()
        .min_by(|a, b| (a - db).abs().total_cmp(&(b - db).abs()))
        .unwrap_or(db)
}

impl Workspace {
    pub const INITIAL_VOLUME: f32 = 0.3;

    /// Starting VFO: a single one, band center, NFM, squelch closed on the noise.
    pub fn initial_vfos() -> Vec<VfoSpec> {
        let config = AppConfig::load();
        let state = Self::initial_state_from(&config.radio);
        vfo_specs(&[state], 0)
    }

    pub(crate) fn initial_state() -> VfoState {
        VfoState {
            id: 1,
            offset_hz: 0.0,
            kind: ModeKind::Nfm,
            bandwidth_index: 1,
            squelch_dbfs: Some(-50.0),
            recording: false,
            skip_silence: false,
            voice_filter: true,
            auto_notch: false,
            noise_blanker: false,
            nb_threshold_db: NB_THRESHOLD_DEFAULT_DB,
            nr: NrChoice::Off,
            nr_level_db: NR_LEVEL_DEFAULT_DB,
            pocsag: false,
            aprs: false,
            acars: false,
            flex: false,
            ism: false,
            tetra: false,
            edacs: false,
            dmr: false,
            selected_call: None,
            volume: 1.0,
            muted: false,
        }
    }

    /// Applies the saved radio settings to a fresh VFO; missing or invalid values keep the
    /// defaults.
    pub(crate) fn initial_state_from(radio: &RadioConfig) -> VfoState {
        let mut state = Self::initial_state();
        if radio.mode.is_empty() {
            return state;
        }
        state.kind = ModeKind::from_config(&radio.mode).unwrap_or(state.kind);
        let (widths, default_index) = state.kind.bandwidths();
        state.bandwidth_index = if radio.bandwidth_index < widths.len() {
            radio.bandwidth_index
        } else {
            default_index
        };
        match radio.squelch_dbfs {
            Some(db) if db.is_finite() && (-100.0..=0.0).contains(&db) => {
                state.squelch_dbfs = Some(db);
            }
            Some(_) => {}
            None => state.squelch_dbfs = None,
        }
        if radio.vfo_offset_hz.is_finite() {
            state.offset_hz = radio.vfo_offset_hz;
        }
        state.skip_silence = radio.skip_silence;
        state.voice_filter = radio.voice_filter.unwrap_or(true);
        state.auto_notch = radio.auto_notch;
        state.noise_blanker = radio.noise_blanker;
        if let Some(db) = radio.nb_threshold_db {
            state.nb_threshold_db = clamp_threshold(db);
        }
        if let Some(name) = &radio.noise_reduction {
            state.nr = NrChoice::from_config(name).unwrap_or_default();
        }
        if let Some(db) = radio.nr_level_db {
            state.nr_level_db = clamp_nr_level(db);
        }
        state.volume = saved_vfo_volume(radio.vfo_volume);
        state.muted = radio.muted;
        state
    }

    pub fn new(engine: Engine, window: &mut Window, cx: &mut Context<Self>) -> Self {
        // Save immediately before the window closes or the app quits: a debounced write could
        // otherwise be lost on exit.
        let weak = cx.entity().downgrade();
        window.on_window_should_close(cx, move |_, cx| {
            let _ = weak.update(cx, |view, _| view.flush_config());
            true
        });
        cx.on_app_quit(|this, _| {
            this.flush_config();
            async {}
        })
        .detach();

        let radio = RadioView::new(engine.info.sample_rate);
        let trunking = TrunkingView::new();
        let aviation = AviationView::new();
        let voice = VoiceView::new();

        // The saved station position prefills the manual fields and is sent to the engine so
        // ADS-B can anchor single-frame CPR fixes from the first message.
        let config = AppConfig::load();
        let station_position = config.station();
        let (station_lat, station_lon) = station_position.map_or_else(
            || (String::new(), String::new()),
            |(lat, lon)| (format!("{lat:.5}"), format!("{lon:.5}")),
        );
        let station_lat_input = cx.new(|cx| InputState::new(window, cx).default_value(station_lat));
        let station_lon_input = cx.new(|cx| InputState::new(window, cx).default_value(station_lon));

        // Sliders normalized to 0..1: the real range is decided by the views at render
        // time and the subscriptions below map the fraction back to the real value.
        let bandwidth_slider = cx.new(|_| SliderState::new().min(0.0).max(1.0).step(0.001));
        let squelch_slider = cx.new(|_| SliderState::new().min(0.0).max(1.0).step(0.001));
        let gain_slider = cx.new(|_| SliderState::new().min(0.0).max(1.0).step(0.001));
        let volume_slider = cx.new(|_| SliderState::new().min(0.0).max(1.0).step(0.001));

        // Host and port of the rtl_tcp source: the editing state lives here so focus and
        // selection survive a repaint, and the change events keep the plain strings in sync.
        // The stored values are only applied when they are valid.
        let radio_saved = !config.radio.mode.is_empty();
        let source_saved = !config.source.kind.is_empty();
        let source_kind = SourceKind::from_config(&config.source.kind).unwrap_or(SourceKind::Usb);
        let mut source_host = "127.0.0.1".to_string();
        let mut source_port = "1234".to_string();
        if source_saved {
            if !config.source.host.trim().is_empty() {
                source_host = config.source.host.clone();
            }
            if config.source.port.parse::<u16>().is_ok() {
                source_port = config.source.port.clone();
            }
        }
        let source_host_input =
            cx.new(|cx| InputState::new(window, cx).default_value(source_host.clone()));
        let source_port_input =
            cx.new(|cx| InputState::new(window, cx).default_value(source_port.clone()));
        let edacs_table_text = config.edacs.lcn_table.clone();
        let edacs_table_input =
            cx.new(|cx| InputState::new(window, cx).default_value(edacs_table_text.clone()));
        let dmr_sites = config.dmr.sites.clone();
        let dmr_selected = 0;
        let dmr_name_text = dmr_sites
            .first()
            .map(|site| site.name.clone())
            .unwrap_or_default();
        let dmr_control_text = dmr_sites
            .first()
            .map(|site| format_dmr_control_mhz(site.control_hz))
            .unwrap_or_default();
        let dmr_table_text = dmr_sites
            .first()
            .map(|site| site.table.clone())
            .unwrap_or_default();
        let dmr_learn = dmr_sites.first().is_some_and(|site| site.learn);
        let dmr_name_input =
            cx.new(|cx| InputState::new(window, cx).default_value(dmr_name_text.clone()));
        let dmr_control_input =
            cx.new(|cx| InputState::new(window, cx).default_value(dmr_control_text.clone()));
        let dmr_table_input =
            cx.new(|cx| InputState::new(window, cx).default_value(dmr_table_text.clone()));
        let bookmark_search_input = cx.new(|cx| InputState::new(window, cx));
        let bookmark_edit_name_input = cx.new(|cx| InputState::new(window, cx));
        let bookmark_edit_freq_input = cx.new(|cx| InputState::new(window, cx));
        let bookmark_edit_group_input = cx.new(|cx| InputState::new(window, cx));
        let bookmark_manager_focus = cx.focus_handle();
        let activity_focus = cx.focus_handle();

        // The dongle dropdown lists what is plugged in now. The saved index is kept when that
        // dongle is present; otherwise the first connected one is selected.
        let dongles = enumerate_dongles();
        let configured_index = if source_saved {
            config.source.device_index
        } else {
            dongles.first().map_or(0, |dongle| dongle.index)
        };
        let source_device_index = if source_saved
            && (dongles.is_empty()
                || dongles
                    .iter()
                    .any(|dongle| dongle.index == configured_index))
        {
            configured_index
        } else {
            dongles
                .first()
                .map_or(configured_index, |dongle| dongle.index)
        };
        let selected_index = dongles
            .iter()
            .position(|dongle| dongle.index == source_device_index)
            .map(IndexPath::new);
        let source_device_select = cx.new(|cx| {
            SelectState::new(
                SearchableVec::new(dongles.clone()),
                selected_index,
                window,
                cx,
            )
        });

        // The saved sample rate; a receiver opened from the command line imposes its own.
        let sample_rate = if engine.info.live
            && heterodyne_source::check_sample_rate(engine.info.sample_rate).is_ok()
        {
            engine.info.sample_rate
        } else {
            config.source.sample_rate()
        };
        let rates = rate_choices();
        let selected_rate = rates
            .iter()
            .position(|choice| f64::from(choice.rate) == sample_rate)
            .map(IndexPath::new);
        let sample_rate_select =
            cx.new(|cx| SelectState::new(SearchableVec::new(rates), selected_rate, window, cx));
        // Idle, the band already has the saved width, so the VFOs outside it show at once.
        if engine.source_is_idle() && engine.info.sample_rate != sample_rate {
            let _ = engine.commands.send(Command::SampleRate(sample_rate));
        }

        cx.subscribe(&bandwidth_slider, |this, _state, event, cx| {
            if let SliderEvent::Change(SliderValue::Single(frac)) = event {
                let (list, _) = this.vfos[this.active].kind.bandwidths();
                let last = list.len().saturating_sub(1);
                let index = ((f64::from(*frac) * last as f64).round() as usize).min(last);
                this.set_bandwidth(list[index]);
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&squelch_slider, |this, _state, event, cx| {
            if let SliderEvent::Change(SliderValue::Single(frac)) = event {
                this.set_squelch(-100.0 + f64::from(*frac) * 100.0);
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&gain_slider, |this, _state, event, cx| {
            if let SliderEvent::Change(SliderValue::Single(frac)) = event {
                let (min, max) = this.gain_range();
                this.set_gain(min + f64::from(*frac) * (max - min));
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&volume_slider, |this, _state, event, cx| {
            if let SliderEvent::Change(SliderValue::Single(frac)) = event {
                this.set_volume(*frac);
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&source_host_input, |this, state, event, cx| {
            if matches!(event, InputEvent::Change) {
                this.source_host = state.read(cx).value().to_string();
                this.schedule_save();
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&source_port_input, |this, state, event, cx| {
            if matches!(event, InputEvent::Change) {
                this.source_port = state.read(cx).value().to_string();
                this.schedule_save();
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&source_device_select, |this, _state, event, cx| {
            if let SelectEvent::Confirm(Some(index)) = event {
                this.source_device_index = *index;
                this.schedule_save();
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&sample_rate_select, |this, _state, event, cx| {
            if let SelectEvent::Confirm(Some(rate)) = event {
                this.set_sample_rate(f64::from(*rate));
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&edacs_table_input, |this, state, event, cx| {
            if matches!(event, InputEvent::Change) {
                this.edacs_table_text = state.read(cx).value().to_string();
                this.schedule_save();
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&dmr_name_input, |this, state, event, cx| {
            if matches!(event, InputEvent::Change) {
                this.dmr_name_text = state.read(cx).value().to_string();
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&dmr_control_input, |this, state, event, cx| {
            if matches!(event, InputEvent::Change) {
                this.dmr_control_text = state.read(cx).value().to_string();
                cx.notify();
            }
        })
        .detach();
        cx.subscribe(&dmr_table_input, |this, state, event, cx| {
            if matches!(event, InputEvent::Change) {
                this.dmr_table_text = state.read(cx).value().to_string();
                cx.notify();
            }
        })
        .detach();

        // The repaint starts only when the engine delivers new data.
        let frames = engine.frames.clone();
        cx.spawn(async move |this, cx| {
            while let Ok(first) = frames.recv().await {
                let mut batch = vec![first];
                while let Ok(more) = frames.try_recv() {
                    batch.push(more);
                }
                let alive = this.update(cx, |view, cx| {
                    view.ingest(batch);
                    cx.notify();
                });
                if alive.is_err() {
                    break;
                }
            }
        })
        .detach();

        // Notify-only update check: at most once a day, on a background thread so the UI
        // never waits for the network.
        if config.update.check_automatically
            && crate::update::is_due(config.update.last_checked_unix, crate::update::now_unix())
        {
            let checked_at = crate::update::now_unix();
            let (update_tx, update_rx) = async_channel::bounded(1);
            let _ = std::thread::Builder::new()
                .name("update-check".into())
                .spawn(move || {
                    let result = crate::update::check(env!("CARGO_PKG_VERSION"));
                    let _ = update_tx.send_blocking((checked_at, result));
                });
            cx.spawn(async move |this, cx| {
                if let Ok((checked_at, result)) = update_rx.recv().await {
                    let _ = this.update(cx, |view, cx| {
                        view.apply_update_check(checked_at, result);
                        cx.notify();
                    });
                }
            })
            .detach();
        }

        // Auto-locate runs `curl` on a plain thread; its result comes back through this
        // channel and is applied on the UI thread.
        let (locate_tx, locate_rx) = async_channel::unbounded();
        cx.spawn(async move |this, cx| {
            while let Ok(result) = locate_rx.recv().await {
                let alive = this.update(cx, |view, cx| {
                    view.locating = false;
                    match result {
                        Ok((lat, lon)) => view.set_station_position(Some((lat, lon)), cx),
                        Err(error) => {
                            view.station_status = Some(format!("Auto-locate failed: {error}"));
                            cx.notify();
                        }
                    }
                });
                if alive.is_err() {
                    break;
                }
            }
        })
        .detach();

        // Tell the engine the saved station before ADS-B can start.
        let _ = engine
            .commands
            .send(Command::StationPosition(station_position));

        let saved_manual = (source_saved
            && config.source.manual_gain_db.is_finite()
            && config.source.manual_gain_db >= 0.0)
            .then(|| snap_gain(&engine.gains_db, config.source.manual_gain_db));
        let initial_gain = if source_saved {
            if config.source.agc {
                Gain::Auto
            } else {
                Gain::Db(
                    saved_manual.unwrap_or_else(|| Self::manual_gain_default(&engine.gains_db)),
                )
            }
        } else {
            engine.tuning.gain
        };
        let manual_gain = saved_manual.unwrap_or(match initial_gain {
            Gain::Db(db) => db,
            Gain::Auto => Self::manual_gain_default(&engine.gains_db),
        });
        let ppm = if source_saved {
            config.source.ppm.clamp(-200, 200)
        } else {
            engine.tuning.ppm
        };
        let volume = if radio_saved
            && config.radio.volume.is_finite()
            && (0.0..=1.0).contains(&config.radio.volume)
        {
            config.radio.volume
        } else {
            Self::INITIAL_VOLUME
        };
        let center_freq = if radio_saved
            && config.radio.center_freq_hz.is_finite()
            && config.radio.center_freq_hz > 0.0
        {
            config.radio.center_freq_hz
        } else {
            engine.info.center_freq
        };

        // Apply the restored receiver state to the engine before the first frame.
        if radio_saved {
            let _ = engine.commands.send(Command::CenterFreq(center_freq));
            let _ = engine.commands.send(Command::Volume(volume));
        }
        if source_saved {
            let _ = engine.commands.send(Command::Gain(initial_gain));
            let _ = engine.commands.send(Command::Ppm(ppm));
        }
        if !edacs_table_text.trim().is_empty()
            && let Ok(entries) = parse_lcn_table(&edacs_table_text)
        {
            let _ = engine.commands.send(Command::EdacsTable(entries));
        }
        if let Ok(sites) = dmr_sites_from_config(&dmr_sites) {
            let _ = engine.commands.send(Command::DmrSites(sites));
        }

        let initial_vfo = Self::initial_state_from(&config.radio);
        Workspace {
            config,
            save_tx: spawn_config_saver(),
            view: AppView::Radio,
            radio,
            trunking,
            aviation,
            voice,
            vfos: vec![initial_vfo],
            active: 0,
            pill_drag: None,
            next_id: 2,
            status: HashMap::new(),
            audio: None,
            iq_recorded_s: None,
            events: Panel::default(),
            adsb: false,
            adsb_report: None,
            station_position,
            station_lat_input,
            station_lon_input,
            station_status: None,
            locating: false,
            station_inputs_dirty: false,
            locate_tx,
            aprs_report: None,
            acars_report: None,
            trunk_report: None,
            activity_filter: ActivityFilter::All,
            activity_selected: None,
            activity_focus,
            edacs_report: None,
            dmr_report: None,
            edacs_table_input,
            edacs_table_text,
            dmr_name_input,
            dmr_name_text,
            dmr_control_input,
            dmr_control_text,
            dmr_table_input,
            dmr_table_text,
            dmr_learn,
            dmr_sites,
            dmr_selected,
            dmr_input_dirty: false,
            dmr_delete_pending: false,
            top_bar_scroll: ScrollHandle::new(),
            top_bar_drag: None,
            top_bar_overflow: false,
            scroll_talkgroups: ScrollHandle::new(),
            scroll_neighbours: ScrollHandle::new(),
            scroll_activity: ScrollHandle::new(),
            scroll_cell: ScrollHandle::new(),
            scroll_node: ScrollHandle::new(),
            scroll_cell_data: ScrollHandle::new(),
            bookmark_manager_open: false,
            bookmark_manager_focus,
            bookmark_scroll: ScrollHandle::new(),
            bookmark_card_offset: 0,
            bookmark_search_input,
            bookmark_group_filter: None,
            bookmark_group_menu_open: false,
            bookmark_sort: BookmarkSort::Custom,
            bookmark_edit: None,
            bookmark_edit_name_input,
            bookmark_edit_freq_input,
            bookmark_edit_group_input,
            bookmark_edit_mode: 1,
            bookmark_edit_bandwidth: 1,
            recording_error: None,
            dropped_samples: 0,
            source_error: None,
            center_freq,
            direct_sampling: false,
            gain: initial_gain,
            manual_gain,
            ppm,
            control_error: None,
            volume,
            source_info: engine.info.clone(),
            gains_db: engine.gains_db.clone(),
            source_kind,
            source_host,
            source_port,
            source_host_input,
            source_port_input,
            source_device_index,
            source_device_select,
            sample_rate,
            sample_rate_select,
            running: engine.info.name != crate::engine::IDLE_SOURCE_NAME,
            bandwidth_slider,
            squelch_slider,
            gain_slider,
            volume_slider,
            fullscreen_bar_visible: false,
            available_update: None,
            engine,
        }
    }

    /// Writes the current settings synchronously, flushing any pending debounced write.
    fn flush_config(&mut self) {
        let config = self.snapshot_config();
        self.config = config.clone();
        let (done, wait) = channel();
        let _ = self.save_tx.send(SaveRequest::Flush(config, done));
        let _ = wait.recv_timeout(std::time::Duration::from_millis(500));
    }

    /// Current settings, ready to be written.
    fn snapshot_config(&self) -> AppConfig {
        let vfo = &self.vfos[self.active];
        let station = match self.station_position {
            Some((lat, lon)) => StationConfig {
                lat: Some(lat),
                lon: Some(lon),
            },
            None => StationConfig::default(),
        };
        AppConfig {
            station_lat: None,
            station_lon: None,
            station,
            source: SourceConfig {
                kind: self.source_kind.config_name().to_string(),
                host: self.source_host.clone(),
                port: self.source_port.clone(),
                device_index: self.source_device_index,
                ppm: self.ppm,
                agc: self.gain == Gain::Auto,
                manual_gain_db: self.manual_gain,
                sample_rate_hz: Some(self.sample_rate),
            },
            radio: radio_config(self.center_freq, self.volume, vfo),
            edacs: EdacsConfig {
                lcn_table: self.edacs_table_text.clone(),
            },
            dmr: DmrConfig {
                sites: self.dmr_sites.clone(),
                channel_table: String::new(),
                learn: false,
            },
            bookmarks: self.config.bookmarks.clone(),
            update: self.config.update.clone(),
        }
    }

    /// Queues a debounced settings write; the background thread writes after the last change.
    pub(crate) fn schedule_save(&mut self) {
        let config = self.snapshot_config();
        self.config = config.clone();
        let _ = self.save_tx.send(SaveRequest::Debounced(config));
    }

    /// Writes the settings right away, used for station and bookmarks.
    fn save_config_now(&mut self) {
        let config = self.snapshot_config();
        self.config = config.clone();
        let _ = self.save_tx.send(SaveRequest::Now(config));
    }

    /// Records the result of a background update check and shows a notice when a newer
    /// version is available. Errors are ignored silently.
    fn apply_update_check(
        &mut self,
        checked_at: u64,
        result: Result<Option<AvailableUpdate>, String>,
    ) {
        self.config.update.last_checked_unix = Some(checked_at);
        if self.config.update.check_automatically
            && let Ok(Some(update)) = result
        {
            self.available_update = Some(update);
        }
        self.schedule_save();
    }

    /// Enables or disables automatic update checks from the top bar.
    pub(crate) fn toggle_update_checks(&mut self, cx: &mut Context<Self>) {
        self.config.update.check_automatically = !self.config.update.check_automatically;
        if !self.config.update.check_automatically {
            self.available_update = None;
        }
        self.schedule_save();
        cx.notify();
    }

    /// Saved bookmarks, in file order.
    pub(crate) fn bookmarks(&self) -> &[Bookmark] {
        &self.config.bookmarks
    }

    /// Replaces the saved bookmarks and persists them immediately.
    pub(crate) fn set_bookmarks(&mut self, bookmarks: Vec<Bookmark>) {
        self.config.bookmarks = bookmarks;
        self.save_config_now();
    }

    /// Absolute frequency of the VFO currently being listened to.
    pub(crate) fn active_freq(&self) -> f64 {
        self.center_freq + self.vfos[self.active].offset_hz
    }

    /// Saves the active VFO with an automatic name and group, returning its saved index.
    pub(crate) fn add_bookmark_auto(&mut self) -> usize {
        let vfo = &self.vfos[self.active];
        let freq_hz = self.center_freq + vfo.offset_hz;
        let mode = vfo.kind.label().to_string();
        let group = if vfo.tetra {
            "TETRA"
        } else if vfo.edacs {
            "EDACS"
        } else if vfo.dmr {
            "DMR"
        } else if vfo.pocsag || vfo.aprs || vfo.acars || vfo.flex {
            "Trunking"
        } else {
            "General"
        };
        let bookmark = Bookmark {
            name: format!("{:.4} MHz ({mode})", freq_hz / 1e6),
            freq_hz,
            mode,
            bandwidth_index: vfo.bandwidth_index,
            group: group.to_string(),
            squelch_dbfs: vfo.squelch_dbfs,
        };
        let mut bookmarks = self.config.bookmarks.clone();
        bookmarks.push(bookmark);
        let index = bookmarks.len() - 1;
        self.set_bookmarks(bookmarks);
        index
    }

    /// Applies the inline edit fields to a saved bookmark.
    pub(crate) fn update_bookmark(
        &mut self,
        index: usize,
        name: String,
        freq_hz: f64,
        mode: String,
        bandwidth_index: usize,
        group: String,
    ) {
        let mut bookmarks = self.config.bookmarks.clone();
        let Some(bookmark) = bookmarks.get_mut(index) else {
            return;
        };
        bookmark.name = name;
        bookmark.freq_hz = freq_hz;
        bookmark.mode = mode;
        bookmark.bandwidth_index = bandwidth_index;
        bookmark.group = if group.trim().is_empty() {
            "General".to_string()
        } else {
            group.trim().to_string()
        };
        self.set_bookmarks(bookmarks);
    }

    /// Removes a bookmark by its index in the saved list.
    pub(crate) fn remove_bookmark(&mut self, index: usize) {
        if index >= self.config.bookmarks.len() {
            return;
        }
        let mut bookmarks = self.config.bookmarks.clone();
        bookmarks.remove(index);
        if self
            .bookmark_group_filter
            .as_ref()
            .is_some_and(|group| !bookmarks.iter().any(|bookmark| &bookmark.group == group))
        {
            self.bookmark_group_filter = None;
        }
        if self
            .bookmark_edit
            .is_some_and(|edit| edit >= bookmarks.len())
        {
            self.bookmark_edit = None;
        }
        self.set_bookmarks(bookmarks);
    }

    /// Recalls a bookmark on the active VFO and persists the new tuning.
    pub(crate) fn apply_bookmark(&mut self, index: usize, cx: &mut Context<Self>) {
        let Some(bookmark) = self.config.bookmarks.get(index).cloned() else {
            return;
        };
        self.set_active_freq(bookmark.freq_hz);
        if let Some(kind) = ModeKind::from_config(&bookmark.mode) {
            self.vfos[self.active].kind = kind;
            let (widths, default_index) = kind.bandwidths();
            self.vfos[self.active].bandwidth_index = if bookmark.bandwidth_index < widths.len() {
                bookmark.bandwidth_index
            } else {
                default_index
            };
        }
        match bookmark.squelch_dbfs {
            Some(db) if db.is_finite() && (-100.0..=0.0).contains(&db) => {
                self.vfos[self.active].squelch_dbfs = Some(db);
            }
            Some(_) => {}
            None => self.vfos[self.active].squelch_dbfs = None,
        }
        self.clamp_vfo();
        self.send_vfo();
        self.schedule_save();
        cx.notify();
    }

    /// Manual gain range in dB, from the current tuner scale.
    pub(crate) fn gain_range(&self) -> (f64, f64) {
        if self.gains_db.is_empty() {
            (0.0, 50.0)
        } else {
            (self.gains_db[0], self.gains_db[self.gains_db.len() - 1])
        }
    }

    /// Gain to fall back to when leaving AGC: the tuner step closest to mid-range.
    fn manual_gain_default(scale: &[f64]) -> f64 {
        manual_gain_default(scale)
    }

    /// Nearest gain step offered by the tuner; `db` itself when the scale is unknown.
    fn snap_gain(&self, db: f64) -> f64 {
        snap_gain(&self.gains_db, db)
    }

    fn ingest(&mut self, frames: Vec<Frame>) {
        if self.view == AppView::Radio {
            self.radio.rows_in_window += frames.len() as u32;
        }
        let mut newest = None;
        for frame in frames {
            self.dropped_samples = frame.dropped_samples;
            self.audio = frame.audio;
            self.iq_recorded_s = frame.iq_recorded_s;
            self.direct_sampling = frame.direct_sampling;
            let source_changed = frame.info.name != self.source_info.name;
            // The source info and gain scale follow the engine; a change of sample rate resets
            // the spectrum zoom to the whole band.
            if frame.info.sample_rate != self.source_info.sample_rate {
                self.radio.view_range = ViewRange::full(frame.info.sample_rate);
            }
            self.source_info = frame.info.clone();
            self.gains_db = frame.gains_db.clone();
            self.running = frame.info.name != crate::engine::IDLE_SOURCE_NAME;
            // A new source may not reach the previous center: retune it to its own limits. Its
            // gain scale may also differ, so the manual value is snapped to the new steps.
            if source_changed {
                let clamped = self.source_info.clamp_freq(self.center_freq);
                if clamped != self.center_freq {
                    self.center_freq = clamped;
                    let _ = self.engine.commands.send(Command::CenterFreq(clamped));
                }
                self.manual_gain = self.snap_gain(self.manual_gain);
            }
            // The center is decided by the view; the engine corrects it only if a command fails.
            if frame.control_error.is_some() {
                self.center_freq = frame.center_freq;
            }
            self.control_error = frame.control_error;
            for event in frame.events {
                self.events.push(event);
            }
            // A report that arrived after shutdown is stale: it is ignored.
            if self.adsb
                && let Some(report) = frame.adsb
            {
                self.adsb_report = Some(report);
            }
            // Same as for ADS-B: a report that arrived after the last channel was turned off
            // is stale.
            if self.vfos.iter().any(|vfo| vfo.aprs)
                && let Some(report) = frame.aprs
            {
                self.aprs_report = Some(report);
            }
            if self.vfos.iter().any(|vfo| vfo.acars)
                && let Some(report) = frame.acars
            {
                self.acars_report = Some(report);
            }
            // The engine sends the trunk tracker state at every update: it is taken as is
            // (nothing when no VFO decodes TETRA).
            self.trunk_report = frame.trunk;
            self.edacs_report = frame.edacs;
            self.dmr_report = frame.dmr;
            // A stopped source leaves the engine idle: the error stays on screen until the next
            // frame, which comes from a new or closed source.
            self.source_error = frame.source_error;
            if self.source_error.is_some() {
                // It carries no spectrum: the screen stays as it was.
                continue;
            }
            self.status = frame
                .vfos
                .iter()
                .map(|status| (status.id, status.clone()))
                .collect();
            self.recording_error = frame.recording_error;
            // Spectrum work is skipped outside the Radio view: the latest spectrum and the
            // waterfall image keep their last Radio frame.
            if self.view == AppView::Radio {
                self.radio.waterfall.push_row(&frame.db);
                newest = Some(frame.db);
            }
        }
        if self.view == AppView::Radio
            && let Some(db) = newest
        {
            self.radio.latest = Arc::new(db);
            self.radio.mark_image_dirty();
        }
    }

    /// Sends the engine the updated VFO list: every VFO not muted is listened to, the active
    /// one is the selected one.
    fn send_vfo(&self) {
        let specs = vfo_specs(&self.vfos, self.active);
        let _ = self.engine.commands.send(Command::Vfos(specs));
    }

    /// Selects a VFO: the Tuning, Gain/Volume/Squelch, Voice and Decoders panels and the
    /// trunking panels show it.
    pub(crate) fn select_vfo(&mut self, index: usize) {
        if index < self.vfos.len() && index != self.active {
            self.active = index;
            self.send_vfo();
            self.schedule_save();
        }
    }

    /// Mutes or unmutes a VFO.
    pub(crate) fn toggle_mute(&mut self, index: usize) {
        if let Some(vfo) = self.vfos.get_mut(index) {
            vfo.muted = !vfo.muted;
            self.send_vfo();
            self.schedule_save();
        }
    }

    /// Sets the volume of a VFO in the mix, clamped to 0..1.
    pub(crate) fn set_vfo_volume(&mut self, index: usize, volume: f32) {
        let Some(vfo) = self.vfos.get_mut(index) else {
            return;
        };
        let volume = volume.clamp(0.0, 1.0);
        if volume != vfo.volume {
            vfo.volume = volume;
            self.send_vfo();
            self.schedule_save();
        }
    }

    /// Adds a VFO at the center of the view, with the settings of the active one.
    pub(crate) fn add_vfo(&mut self) {
        if self.vfos.len() >= MAX_VFOS {
            return;
        }
        let offset = self.radio.view_range.freq_at(0.5);
        let vfo = added_vfo(&self.vfos[self.active], self.next_id, offset);
        self.next_id += 1;
        self.vfos.push(vfo);
        self.active = self.vfos.len() - 1;
        self.clamp_vfo();
        self.send_vfo();
    }

    /// Removes the active VFO, unless it is the only one.
    pub(crate) fn remove_vfo(&mut self) {
        if self.vfos.len() > 1 {
            self.vfos.remove(self.active);
            self.active = self.active.min(self.vfos.len() - 1);
            self.send_vfo();
        }
    }

    pub(crate) fn toggle_skip_silence(&mut self) {
        self.vfos[self.active].skip_silence = !self.vfos[self.active].skip_silence;
        self.schedule_save();
        self.send_vfo();
    }

    /// Turns the voice band-pass and de-emphasis of the active VFO on or off, without
    /// restarting it: the audio goes on without a hole.
    pub(crate) fn toggle_voice_filter(&mut self) {
        self.vfos[self.active].voice_filter = !self.vfos[self.active].voice_filter;
        self.schedule_save();
        self.send_vfo();
    }

    /// Turns the automatic notch of the active VFO on or off without restarting it.
    pub(crate) fn toggle_auto_notch(&mut self) {
        self.vfos[self.active].auto_notch = !self.vfos[self.active].auto_notch;
        self.schedule_save();
        self.send_vfo();
    }

    /// Turns the noise blanker of the active VFO on or off.
    pub(crate) fn toggle_noise_blanker(&mut self) {
        self.vfos[self.active].noise_blanker = !self.vfos[self.active].noise_blanker;
        self.schedule_save();
        self.send_vfo();
    }

    /// Moves the noise blanker threshold of the active VFO by `delta` dB; it applies in
    /// place while the blanker runs.
    pub(crate) fn step_nb_threshold(&mut self, delta: f64) {
        let vfo = &mut self.vfos[self.active];
        vfo.nb_threshold_db = step_threshold(vfo.nb_threshold_db, delta);
        self.schedule_save();
        self.send_vfo();
    }

    /// Chooses the noise reduction of the active VFO (off, spectral subtraction, RNNoise):
    /// the engine crossfades from the old method to the new one, without a hole.
    pub(crate) fn set_nr(&mut self, choice: NrChoice) {
        if self.vfos[self.active].nr == choice {
            return;
        }
        self.vfos[self.active].nr = choice;
        self.schedule_save();
        self.send_vfo();
    }

    /// Moves the noise reduction level of the active VFO by `delta` dB; it applies in place
    /// while the noise reduction runs, keeping its noise estimate.
    pub(crate) fn step_nr_level(&mut self, delta: f64) {
        let vfo = &mut self.vfos[self.active];
        vfo.nr_level_db = step_nr_level(vfo.nr_level_db, delta);
        self.schedule_save();
        self.send_vfo();
    }

    /// Starts or stops POCSAG decoding. The engine reports the state.
    pub(crate) fn toggle_pocsag(&mut self) {
        self.vfos[self.active].pocsag = !self.vfos[self.active].pocsag;
        self.send_vfo();
    }

    /// Turns APRS on or off on the active VFO; once the last one is off, the table disappears.
    pub(crate) fn toggle_aprs(&mut self) {
        self.vfos[self.active].aprs = !self.vfos[self.active].aprs;
        if !self.vfos.iter().any(|vfo| vfo.aprs) {
            self.aprs_report = None;
        }
        self.send_vfo();
    }

    /// Turns FLEX on or off on the active VFO.
    pub(crate) fn toggle_flex(&mut self) {
        self.vfos[self.active].flex = !self.vfos[self.active].flex;
        self.send_vfo();
    }

    /// Turns ISM sensors on or off on the active VFO.
    pub(crate) fn toggle_ism(&mut self) {
        self.vfos[self.active].ism = !self.vfos[self.active].ism;
        self.send_vfo();
    }

    /// Turns TETRA on or off on the active VFO.
    pub(crate) fn toggle_tetra(&mut self) {
        self.vfos[self.active].tetra = !self.vfos[self.active].tetra;
        self.send_vfo();
    }

    /// Turns EDACS on or off on the active VFO.
    pub(crate) fn toggle_edacs(&mut self) {
        self.vfos[self.active].edacs = !self.vfos[self.active].edacs;
        self.send_vfo();
    }

    /// Turns DMR on or off on the active VFO.
    pub(crate) fn toggle_dmr(&mut self) {
        self.vfos[self.active].dmr = !self.vfos[self.active].dmr;
        self.send_vfo();
    }

    /// Reads the LCN table from its text field and sends it to the engine.
    pub(crate) fn apply_edacs_table(&mut self, cx: &mut Context<Self>) {
        let text = self.edacs_table_input.read(cx).value().to_string();
        self.edacs_table_text = text.clone();
        match parse_lcn_table(&text) {
            Ok(entries) => {
                let _ = self.engine.commands.send(Command::EdacsTable(entries));
            }
            Err(error) => self.control_error = Some(error),
        }
        self.schedule_save();
    }

    /// Explicitly saves the control channel shown in the DMR report as a site profile.
    pub(crate) fn save_dmr_site(&mut self) {
        let Some(report) = self.dmr_report.clone() else {
            return;
        };
        if report.control_hz <= 0.0 {
            return;
        }
        if !report.is_trunked_control() {
            self.control_error =
                Some("Save site: no DMR trunked control signalling heard".to_string());
            return;
        }
        let matching = self.dmr_sites.iter().position(|site| {
            (site.control_hz - report.control_hz).abs() <= heterodyne_trunk::SITE_MATCH_HZ
        });
        let use_input = matching.is_none_or(|index| index == self.dmr_selected);
        let table = if use_input {
            if self.dmr_table_text.trim().is_empty() {
                format_dmr_entries(report.explicit_table.iter().copied())
            } else {
                match heterodyne_trunk::DmrChannelTable::parse(&self.dmr_table_text) {
                    Ok(table) => table.to_string(),
                    Err(error) => {
                        self.control_error = Some(error.to_string());
                        return;
                    }
                }
            }
        } else {
            self.dmr_sites[matching.unwrap()].table.clone()
        };
        let learned = format_dmr_entries(report.learned_table.iter().copied());
        let input_name = self.dmr_name_text.trim().to_string();
        let index = match matching {
            Some(index) => {
                let site = &mut self.dmr_sites[index];
                site.table = table;
                site.learned = learned;
                site.learn = report.learn;
                site.color_code = report.color_code;
                site.network = report.network;
                site.site = report.site_id;
                if index == self.dmr_selected && !input_name.is_empty() {
                    site.name = input_name;
                } else if site.name.is_empty() && !report.site_name.is_empty() {
                    site.name = report.site_name.clone();
                }
                index
            }
            None => {
                let name = if input_name.is_empty() {
                    report.site_name.clone()
                } else {
                    input_name
                };
                self.dmr_sites.push(DmrSiteConfig {
                    name,
                    control_hz: report.control_hz,
                    color_code: report.color_code,
                    network: report.network,
                    site: report.site_id,
                    table,
                    learned,
                    learn: report.learn,
                });
                self.dmr_sites.len() - 1
            }
        };
        self.dmr_selected = index;
        let site = self.dmr_sites[index].clone();
        self.dmr_name_text = site.name;
        self.dmr_control_text = format_dmr_control_mhz(site.control_hz);
        self.dmr_table_text = site.table;
        self.dmr_learn = site.learn;
        self.dmr_delete_pending = false;
        self.dmr_input_dirty = true;
        match dmr_sites_from_config(&self.dmr_sites) {
            Ok(sites) => {
                self.control_error = None;
                let _ = self.engine.commands.send(Command::DmrSites(sites));
            }
            Err(error) => self.control_error = Some(error),
        }
        self.schedule_save();
    }

    pub(crate) fn select_dmr_site(
        &mut self,
        index: usize,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let Some(site) = self.dmr_sites.get(index) else {
            return;
        };
        self.dmr_selected = index;
        self.dmr_delete_pending = false;
        self.dmr_name_text = site.name.clone();
        self.dmr_control_text = format_dmr_control_mhz(site.control_hz);
        self.dmr_table_text = site.table.clone();
        self.dmr_learn = site.learn;
        let name = self.dmr_name_text.clone();
        let control = self.dmr_control_text.clone();
        let table = self.dmr_table_text.clone();
        self.dmr_name_input
            .update(cx, |state, cx| state.set_value(name, window, cx));
        self.dmr_control_input
            .update(cx, |state, cx| state.set_value(control, window, cx));
        self.dmr_table_input
            .update(cx, |state, cx| state.set_value(table, window, cx));
        self.dmr_input_dirty = false;
        let _ = self.engine.commands.send(Command::DmrLearn(self.dmr_learn));
        self.schedule_save();
    }

    /// Applies the selected DMR profile fields (name, control MHz and channel table).
    pub(crate) fn apply_dmr_site(&mut self, cx: &mut Context<Self>) {
        let name = self.dmr_name_input.read(cx).value().to_string();
        let control = self.dmr_control_input.read(cx).value().to_string();
        let table = self.dmr_table_input.read(cx).value().to_string();
        self.dmr_name_text = name.clone();
        self.dmr_control_text = control.clone();
        self.dmr_table_text = table.clone();
        if self.dmr_selected >= self.dmr_sites.len() {
            self.control_error = Some("No DMR site selected".to_string());
            return;
        }
        let name = name.trim().to_string();
        if name.is_empty() {
            self.control_error = Some("DMR site name is empty".to_string());
            return;
        }
        let control_hz = match parse_dmr_control_mhz(&control) {
            Ok(hz) => hz,
            Err(error) => {
                self.control_error = Some(error);
                return;
            }
        };
        let table = match heterodyne_trunk::DmrChannelTable::parse(&table) {
            Ok(table) => table.to_string(),
            Err(error) => {
                self.control_error = Some(error.to_string());
                return;
            }
        };
        let site = &mut self.dmr_sites[self.dmr_selected];
        site.name = name;
        site.control_hz = control_hz;
        site.table = table;
        let site = site.clone();
        self.dmr_name_text = site.name;
        self.dmr_control_text = format_dmr_control_mhz(site.control_hz);
        self.dmr_table_text = site.table;
        self.dmr_input_dirty = true;
        self.dmr_delete_pending = false;
        match dmr_sites_from_config(&self.dmr_sites) {
            Ok(sites) => {
                self.control_error = None;
                let _ = self.engine.commands.send(Command::DmrSites(sites));
            }
            Err(error) => self.control_error = Some(error),
        }
        self.schedule_save();
    }

    pub(crate) fn request_delete_dmr_site(&mut self) {
        self.dmr_delete_pending = self.dmr_selected < self.dmr_sites.len();
    }

    pub(crate) fn cancel_delete_dmr_site(&mut self) {
        self.dmr_delete_pending = false;
    }

    /// Removes the selected DMR site profile and sends the remaining profiles to the engine.
    pub(crate) fn remove_dmr_site(&mut self) {
        self.dmr_delete_pending = false;
        if self.dmr_selected >= self.dmr_sites.len() {
            return;
        }
        self.dmr_sites.remove(self.dmr_selected);
        if self.dmr_selected >= self.dmr_sites.len() {
            self.dmr_selected = self.dmr_sites.len().saturating_sub(1);
        }
        if let Some(site) = self.dmr_sites.get(self.dmr_selected) {
            self.dmr_name_text = site.name.clone();
            self.dmr_control_text = format_dmr_control_mhz(site.control_hz);
            self.dmr_table_text = site.table.clone();
            self.dmr_learn = site.learn;
        } else {
            self.dmr_name_text.clear();
            self.dmr_control_text.clear();
            self.dmr_table_text.clear();
            self.dmr_learn = false;
        }
        self.dmr_input_dirty = true;
        if let Ok(sites) = dmr_sites_from_config(&self.dmr_sites) {
            let _ = self.engine.commands.send(Command::DmrSites(sites));
        }
        self.schedule_save();
    }

    /// Enables or disables DMR channel-table learning for the selected site profile.
    pub(crate) fn toggle_dmr_learn(&mut self) {
        self.dmr_learn = !self.dmr_learn;
        if let Some(site) = self.dmr_sites.get_mut(self.dmr_selected) {
            site.learn = self.dmr_learn;
        }
        if let Ok(sites) = dmr_sites_from_config(&self.dmr_sites) {
            let _ = self.engine.commands.send(Command::DmrSites(sites));
        }
        let _ = self.engine.commands.send(Command::DmrLearn(self.dmr_learn));
        self.schedule_save();
    }

    /// Moves to the next call among those of the trunk tracker; `None` returns to automatic.
    pub(crate) fn next_call(&mut self) {
        let Some(report) = &self.trunk_report else {
            return;
        };
        let mut options: Vec<Option<u16>> = vec![None];
        options.extend(report.calls.iter().map(|c| Some(c.call)));
        let current = self.vfos[self.active].selected_call;
        let pos = options.iter().position(|o| *o == current).unwrap_or(0);
        self.vfos[self.active].selected_call = options[(pos + 1) % options.len()];
        self.send_vfo();
    }

    /// Selects the trunked call whose audio the engine should play; `None` returns to automatic.
    pub(crate) fn select_call(&mut self, call: Option<u16>) {
        self.vfos[self.active].selected_call = call;
        self.send_vfo();
    }

    /// Holds or releases a talkgroup of the trunk tracker.
    pub(crate) fn set_call_hold(&mut self, call: u16, hold: bool) {
        let _ = self.engine.commands.send(Command::Trunk {
            call,
            hold: Some(hold),
            lockout: None,
            priority: None,
        });
    }

    /// Locks out or re-admits a talkgroup of the trunk tracker.
    pub(crate) fn set_call_lockout(&mut self, call: u16, lockout: bool) {
        let _ = self.engine.commands.send(Command::Trunk {
            call,
            hold: None,
            lockout: Some(lockout),
            priority: None,
        });
    }

    /// Sets the priority of a talkgroup of the trunk tracker.
    pub(crate) fn set_call_priority(&mut self, call: u16, priority: u8) {
        let _ = self.engine.commands.send(Command::Trunk {
            call,
            hold: None,
            lockout: None,
            priority: Some(priority),
        });
    }

    /// Turns ACARS on or off on the active VFO; once the last one is off, the table disappears.
    pub(crate) fn toggle_acars(&mut self) {
        self.vfos[self.active].acars = !self.vfos[self.active].acars;
        if !self.vfos.iter().any(|vfo| vfo.acars) {
            self.acars_report = None;
        }
        self.send_vfo();
    }

    /// Turns ADS-B on or off: the table disappears right away, the new one arrives from the engine.
    pub(crate) fn toggle_adsb(&mut self) {
        self.adsb = !self.adsb;
        if !self.adsb {
            self.adsb_report = None;
        }
        let _ = self.engine.commands.send(Command::Adsb(self.adsb));
    }

    /// Sets (or clears) the receiver station: persists it, tells the engine and refreshes the
    /// manual fields on the next render.
    pub(crate) fn set_station_position(&mut self, pos: Option<(f64, f64)>, cx: &mut Context<Self>) {
        self.station_position = pos;
        self.locating = false;
        self.station_status = None;
        self.station_inputs_dirty = true;
        self.config.set_station(pos);
        self.save_config_now();
        let _ = self.engine.commands.send(Command::StationPosition(pos));
        cx.notify();
    }

    /// Refills the latitude and longitude fields after a programmatic change.
    pub(crate) fn sync_station_inputs(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if !std::mem::take(&mut self.station_inputs_dirty) {
            return;
        }
        let (lat, lon) = self.station_position.map_or_else(
            || (String::new(), String::new()),
            |(lat, lon)| (format!("{lat:.5}"), format!("{lon:.5}")),
        );
        self.station_lat_input
            .update(cx, |state, cx| state.set_value(lat, window, cx));
        self.station_lon_input
            .update(cx, |state, cx| state.set_value(lon, window, cx));
    }

    /// Asks the public-IP service for the station position on a background thread.
    pub(crate) fn auto_locate_station(&mut self, cx: &mut Context<Self>) {
        if self.locating {
            return;
        }
        self.locating = true;
        self.station_status = Some("Locating...".to_string());
        let tx = self.locate_tx.clone();
        let _ = std::thread::spawn(move || {
            let _ = tx.send_blocking(crate::config::locate_station());
        });
        cx.notify();
    }

    /// Switches to the Aviation view and starts ADS-B on 1090 MHz. If ADS-B is already on,
    /// the button just turns it off.
    pub fn activate_adsb_aviation(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if self.adsb {
            self.toggle_adsb();
            cx.notify();
            return;
        }
        let this = cx.entity();
        window.open_alert_dialog(cx, move |alert, _, _| {
            let this = this.clone();
            alert
                .title("Enable ADS-B")
                .description(
                    "Switch to Aviation view, tune to 1090.000 MHz, and start the ADS-B decoder?",
                )
                .confirm()
                .on_ok(move |_, _, cx| {
                    this.update(cx, |view, cx| {
                        view.set_view(AppView::Aviation, cx);
                        view.set_center(ADSB_FREQ_HZ);
                        if !view.adsb {
                            view.toggle_adsb();
                        }
                        cx.notify();
                    });
                    true
                })
        });
        // The dialog is stored in `Root`; this view renders the dialog layer, so it must
        // repaint too or the alert would only exist off-screen.
        cx.notify();
    }

    /// Selects a top-level view.
    pub fn set_view(&mut self, view: AppView, cx: &mut Context<Self>) {
        if self.view != view {
            self.view = view;
            cx.notify();
        }
    }

    pub(crate) fn toggle_iq_recording(&mut self) {
        let start = self.iq_recorded_s.is_none();
        let _ = self.engine.commands.send(Command::RecordIq(start));
    }

    pub(crate) fn toggle_recording(&mut self) {
        self.vfos[self.active].recording = !self.vfos[self.active].recording;
        self.send_vfo();
    }

    /// Left click: if it falls in another VFO's band it selects it, otherwise it tunes the
    /// active one.
    pub(crate) fn click_at_x(&mut self, x: f32, width: f32) {
        let hz = self.radio.view_range.freq_at((x / width) as f64);
        let inside = |vfo: &VfoState| {
            let (lo, hi) = vfo.band();
            (lo..=hi).contains(&hz)
        };
        let other = (0..self.vfos.len()).find(|i| *i != self.active && inside(&self.vfos[*i]));
        match other {
            Some(index) if !inside(&self.vfos[self.active]) => {
                self.active = index;
                self.radio.drag_tunes = false;
                self.send_vfo();
            }
            _ => {
                self.radio.drag_tunes = true;
                self.tune_to_x(x, width);
            }
        }
    }

    /// Keeps the active VFO's channel inside the sampled band.
    fn clamp_vfo(&mut self) {
        let half = self.source_info.sample_rate / 2.0;
        let (lo, hi) = self.vfos[self.active].band();
        if lo < -half {
            self.vfos[self.active].offset_hz += -half - lo;
        } else if hi > half {
            self.vfos[self.active].offset_hz -= hi - half;
        }
    }

    pub(crate) fn tune_to_x(&mut self, x: f32, width: f32) {
        let center = self.center_freq;
        let absolute = center + self.radio.view_range.freq_at((x / width) as f64);
        self.vfos[self.active].offset_hz =
            (absolute / TUNE_STEP_HZ).round() * TUNE_STEP_HZ - center;
        self.clamp_vfo();
        self.send_vfo();
        self.schedule_save();
    }

    pub(crate) fn set_mode(&mut self, kind: ModeKind) {
        if self.vfos[self.active].kind != kind {
            self.vfos[self.active].kind = kind;
            self.vfos[self.active].bandwidth_index = kind.bandwidths().1;
            self.clamp_vfo();
            self.send_vfo();
            self.schedule_save();
        }
    }

    /// Sets the band center from the frequency editor, clamped to the source range.
    pub(crate) fn set_center(&mut self, hz: f64) {
        self.center_freq = self.source_info.clamp_freq(hz);
        let _ = self
            .engine
            .commands
            .send(Command::CenterFreq(self.center_freq));
        self.schedule_save();
    }

    /// Sets the absolute frequency of the active VFO from the frequency editor. With the VFO on
    /// the band center this retunes the receiver; otherwise it moves the VFO inside the sampled
    /// band and recenters the receiver only when the VFO would leave it.
    pub(crate) fn set_active_freq(&mut self, hz: f64) {
        let hz = self.source_info.clamp_freq(hz);
        if self.vfos[self.active].offset_hz == 0.0 {
            self.set_center(hz);
            return;
        }
        self.vfos[self.active].offset_hz = hz - self.center_freq;
        let half = self.source_info.sample_rate / 2.0;
        let (lo, hi) = self.vfos[self.active].band();
        if lo < -half || hi > half {
            // The VFO would leave the sampled band: retune the receiver onto it.
            self.vfos[self.active].offset_hz = 0.0;
            self.center_freq = hz;
            let _ = self.engine.commands.send(Command::CenterFreq(hz));
        }
        self.send_vfo();
        self.schedule_save();
    }

    /// Sets the active VFO bandwidth to the nearest preset of its mode.
    pub(crate) fn set_bandwidth(&mut self, hz: f64) {
        let (list, _) = self.vfos[self.active].kind.bandwidths();
        let index = list
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - hz).abs().total_cmp(&(b.1 - hz).abs()))
            .map_or(0, |(index, _)| index);
        if self.vfos[self.active].bandwidth_index != index {
            self.vfos[self.active].bandwidth_index = index;
            self.clamp_vfo();
            self.send_vfo();
            self.schedule_save();
        }
    }

    /// Sets the squelch threshold; below -100 dBFS it turns off.
    pub(crate) fn set_squelch(&mut self, dbfs: f64) {
        self.vfos[self.active].squelch_dbfs = (dbfs > -100.0).then_some(dbfs.min(0.0));
        self.send_vfo();
        self.schedule_save();
    }

    /// Sets a manual gain in dB, snapped to the nearest tuner step, and leaves AGC.
    pub(crate) fn set_gain(&mut self, db: f64) {
        let db = self.snap_gain(db);
        self.manual_gain = db;
        self.gain = Gain::Db(db);
        let _ = self.engine.commands.send(Command::Gain(self.gain));
        self.schedule_save();
    }

    /// Returns to automatic gain control; the manual value is remembered.
    pub(crate) fn set_gain_auto(&mut self) {
        self.gain = Gain::Auto;
        let _ = self.engine.commands.send(Command::Gain(self.gain));
        self.schedule_save();
    }

    /// Sets the output volume, clamped to 0..1.
    pub(crate) fn set_volume(&mut self, volume: f32) {
        self.volume = volume.clamp(0.0, 1.0);
        let _ = self.engine.commands.send(Command::Volume(self.volume));
        self.schedule_save();
    }

    /// Opens the source selected in the Radio card with the current center and settings.
    pub(crate) fn open_selected_source(&mut self) {
        let spec = match self.source_kind {
            SourceKind::Usb => SourceSpec::RtlSdr(self.source_device_index),
            SourceKind::Tcp => {
                let host = self.source_host.trim();
                let host = if host.is_empty() { "127.0.0.1" } else { host };
                let port = self.source_port.trim();
                let port = if port.is_empty() { "1234" } else { port };
                SourceSpec::RtlTcp(format!("{host}:{port}"))
            }
        };
        let tuning = Tuning {
            center_freq: Some(self.center_freq),
            sample_rate: Some(self.sample_rate),
            gain: self.gain,
            ppm: self.ppm,
        };
        self.running = true;
        let _ = self
            .engine
            .commands
            .send(Command::OpenSource { spec, tuning });
    }

    /// Chooses the RTL-SDR sample rate: applied at once to a running receiver (or to the idle
    /// band), and used by the next Start. Rates the RTL2832U refuses are ignored.
    pub(crate) fn set_sample_rate(&mut self, rate: f64) {
        if heterodyne_source::check_sample_rate(rate).is_err() || !self.sample_rate_enabled() {
            return;
        }
        if rate != self.sample_rate {
            self.sample_rate = rate;
            let _ = self.engine.commands.send(Command::SampleRate(rate));
            self.schedule_save();
        }
    }

    /// The sample rate can be chosen: idle or with a receiver, not while a recording plays.
    pub(crate) fn sample_rate_enabled(&self) -> bool {
        !self.running || self.source_info.live
    }

    /// Closes the current source and brings the engine back to idle.
    pub(crate) fn close_source(&mut self) {
        self.running = false;
        let _ = self.engine.commands.send(Command::CloseSource);
    }

    /// 0..1 fraction of the active VFO bandwidth, mapped onto the preset index so that the
    /// first is 0.0, the middle 0.5 and the last 1.0 for every mode.
    fn bandwidth_frac(&self) -> f64 {
        let (list, _) = self.vfos[self.active].kind.bandwidths();
        let last = list.len().saturating_sub(1).max(1) as f64;
        self.vfos[self.active].bandwidth_index as f64 / last
    }

    /// 0..1 fraction of the squelch threshold in -100..0 dBFS.
    fn squelch_frac(&self) -> f64 {
        (self.vfos[self.active].squelch_dbfs.unwrap_or(-100.0) + 100.0) / 100.0
    }

    /// 0..1 fraction of the gain within the tuner range.
    fn gain_frac(&self) -> f64 {
        let (min, max) = self.gain_range();
        // While AGC is on the thumb stays where the manual value left it.
        let value = match self.gain {
            Gain::Auto => self.manual_gain,
            Gain::Db(db) => db,
        };
        let value = value.clamp(min, max);
        let span = (max - min).max(1.0);
        ((value - min) / span).clamp(0.0, 1.0)
    }

    /// 0..1 fraction of the volume.
    fn volume_frac(&self) -> f64 {
        f64::from(self.volume)
    }

    /// Aligns every slider value with the current state (call it on every render).
    pub(crate) fn sync_sliders(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let bandwidth = self.bandwidth_slider.clone();
        let squelch = self.squelch_slider.clone();
        let gain = self.gain_slider.clone();
        let volume = self.volume_slider.clone();
        Self::set_slider(&bandwidth, self.bandwidth_frac() as f32, window, cx);
        Self::set_slider(&squelch, self.squelch_frac() as f32, window, cx);
        Self::set_slider(&gain, self.gain_frac() as f32, window, cx);
        Self::set_slider(&volume, self.volume_frac() as f32, window, cx);
    }

    /// Updates a normalized slider only if the value changed.
    fn set_slider(
        state: &Entity<SliderState>,
        frac: f32,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let current = state.read(cx).value().end();
        if (current - frac).abs() > 1e-4 {
            state.update(cx, |state, cx| state.set_value(frac, window, cx));
        }
    }

    // The step_* helpers below are the fine-grained bridge to the engine. The card widgets use
    // the absolute set_* counterparts; these stay for the Voice/Trunking views (UI-3/UI-4).
    #[allow(dead_code)]
    fn step_bandwidth(&mut self, delta: isize) {
        let count = self.vfos[self.active].kind.bandwidths().0.len() as isize;
        self.vfos[self.active].bandwidth_index =
            (self.vfos[self.active].bandwidth_index as isize + delta).clamp(0, count - 1) as usize;
        self.clamp_vfo();
        self.send_vfo();
        self.schedule_save();
    }

    /// Moves the squelch threshold by `delta` dB; below -100 dBFS the squelch turns off.
    #[allow(dead_code)]
    fn step_squelch(&mut self, delta: f64) {
        let next = self.vfos[self.active].squelch_dbfs.unwrap_or(-105.0) + delta;
        self.vfos[self.active].squelch_dbfs = (next >= -100.0).then_some(next.min(0.0));
        self.send_vfo();
        self.schedule_save();
    }

    /// Moves the center of the received band; the VFOs stay where they are on screen.
    #[allow(dead_code)]
    fn step_center(&mut self, delta_hz: f64) {
        self.center_freq = self.source_info.clamp_freq(self.center_freq + delta_hz);
        let _ = self
            .engine
            .commands
            .send(Command::CenterFreq(self.center_freq));
        self.schedule_save();
    }

    #[allow(dead_code)]
    fn step_gain(&mut self, steps: i32) {
        let next = step_gain(&self.gains_db, self.gain, steps);
        self.gain = next;
        if let Gain::Db(db) = next {
            self.manual_gain = db;
        }
        let _ = self.engine.commands.send(Command::Gain(self.gain));
        self.schedule_save();
    }

    #[allow(dead_code)]
    fn step_ppm(&mut self, delta: i32) {
        self.ppm = (self.ppm + delta).clamp(-200, 200);
        let _ = self.engine.commands.send(Command::Ppm(self.ppm));
        self.schedule_save();
    }

    #[allow(dead_code)]
    fn step_volume(&mut self, delta: f32) {
        self.volume = (self.volume + delta).clamp(0.0, 1.0);
        let _ = self.engine.commands.send(Command::Volume(self.volume));
        self.schedule_save();
    }

    fn status(&self) -> String {
        let info = &self.source_info;
        let cursor = match self.radio.cursor_hz {
            Some(hz) => format!("{:.4} MHz", (self.center_freq + hz) / 1e6),
            None => "-".to_string(),
        };
        let recording = match &self.recording_error {
            Some(error) => format!("   |   {error}"),
            None => {
                let active: Vec<String> = self
                    .vfos
                    .iter()
                    .enumerate()
                    .filter_map(|(index, vfo)| {
                        let seconds = self.status.get(&vfo.id)?.recorded_s?;
                        Some(format!("VFO {} {seconds:.0} s", index + 1))
                    })
                    .collect();
                if active.is_empty() {
                    String::new()
                } else {
                    format!(
                        "   |   REC {} in {}",
                        active.join(", "),
                        recordings_dir().display()
                    )
                }
            }
        };
        let iq = self.iq_recorded_s.map_or(String::new(), |seconds| {
            format!("   |   REC IQ {seconds:.0} s")
        });
        let source = match (&self.source_error, &self.control_error) {
            (Some(error), _) => format!("   |   SOURCE STOPPED: {error}"),
            (None, Some(error)) => format!("   |   {error}"),
            (None, None) if info.live => format!("   |   dropped {}", self.dropped_samples),
            (None, None) => String::new(),
        };
        // Rate correction and audio interruptions: gaps and discarded samples.
        let audio = self.audio.map_or(String::new(), |a| {
            if a.failed {
                return "   DEVICE LOST, reopening".to_string();
            }
            format!(
                "   {:+.0} ppm   gaps {}   discarded {}",
                a.correction_ppm, a.underruns, a.dropped
            )
        });
        // Source, S-meter and level are drawn by `source_readout`; number, level and squelch of
        // each VFO are on its pill.
        format!(
            "|   cursor {}   zoom {:.1}x   |   audio {}{}   |   {:.0} rows/s   {:.0} renders/s{}{}{}",
            cursor,
            self.radio.view_range.zoom_factor(),
            self.engine
                .audio_status
                .get()
                .map_or("starting", |s| s.as_str()),
            audio,
            self.radio.rows_per_second,
            self.radio.renders_per_second,
            source,
            recording,
            iq,
        )
    }

    /// Persistent top bar: one pill per VFO (with "+" to add one) and the view selector.
    fn top_bar(&self, cx: &mut Context<Self>) -> Div {
        let mut bar = div()
            .flex()
            .items_center()
            .gap_2()
            .px_3()
            .py_1()
            .bg(rgb(PANEL))
            .border_b_1()
            .border_color(rgb(GRID))
            .child(vfo_pills(self, cx))
            .child(div().flex_1());

        for view in AppView::ALL {
            bar = bar.child(button(
                view.id(),
                view.label(),
                self.view == view,
                cx.listener(move |this, _: &ClickEvent, _, cx| {
                    this.set_view(view, cx);
                }),
            ));
        }
        let checks = self.config.update.check_automatically;
        bar = bar.child(button(
            "update-check-toggle",
            if checks {
                "Updates: On"
            } else {
                "Updates: Off"
            },
            checks,
            cx.listener(|this, _: &ClickEvent, _, cx| this.toggle_update_checks(cx)),
        ));

        bar
    }

    /// Bottom status bar: source, S-meter and dBFS of the selected VFO on the left, then
    /// cursor, zoom, audio and frame rates.
    fn status_bar(&self) -> Div {
        div()
            .flex()
            .items_center()
            .gap_3()
            .px_3()
            .py_1()
            .bg(rgb(PANEL))
            .border_t_1()
            .border_color(rgb(GRID))
            .child(source_readout(self))
            .child(
                div()
                    .overflow_hidden()
                    .whitespace_nowrap()
                    .child(self.status()),
            )
    }
}

impl Drop for Workspace {
    fn drop(&mut self) {
        self.flush_config();
    }
}

/// Whether the fullscreen window controls should be revealed for a pointer at `mouse_y`.
fn fullscreen_bar_visible(fullscreen: bool, mouse_y: f32) -> bool {
    fullscreen && mouse_y <= FULLSCREEN_REVEAL_HEIGHT
}

impl Render for Workspace {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        for image in self.radio.to_drop.drain(..) {
            let _ = window.drop_image(image);
        }
        self.radio.sync_image();
        self.radio.to_drop.append(&mut self.radio.retired);
        if self.view == AppView::Radio {
            self.radio.update_rates();
        }
        let manager = bookmark_manager_overlay(self, window, cx);
        let fullscreen = window.is_fullscreen();
        if !fullscreen {
            self.fullscreen_bar_visible = false;
        }
        let fullscreen_bar = (fullscreen && self.fullscreen_bar_visible).then(|| {
            div()
                .absolute()
                .top_0()
                .left_0()
                .right_0()
                .flex()
                .items_center()
                .justify_end()
                .gap_1()
                .px_2()
                .py_1()
                .bg(rgb(PANEL))
                .border_b_1()
                .border_color(rgb(GRID))
                .child(button(
                    "fullscreen-close",
                    "Close",
                    false,
                    cx.listener(|this, _: &ClickEvent, window, _| {
                        this.flush_config();
                        window.remove_window();
                    }),
                ))
                .child(button(
                    "fullscreen-minimize",
                    "Minimize",
                    false,
                    cx.listener(|_, _: &ClickEvent, window, _| window.minimize_window()),
                ))
                .child(button(
                    "fullscreen-exit",
                    "Exit Full Screen",
                    false,
                    cx.listener(|_, _: &ClickEvent, window, _| window.toggle_fullscreen()),
                ))
        });

        let update_banner = self.available_update.as_ref().map(|update| {
            let release_url = update.release_url.clone();
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_3()
                .px_3()
                .py_1()
                .bg(rgb(PANEL))
                .border_b_1()
                .border_color(rgb(CYAN))
                .text_color(rgb(TEXT))
                .child(format!(
                    "Update available: v{} — notify-only check",
                    update.version
                ))
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(button(
                            "update-dismiss",
                            "Dismiss",
                            false,
                            cx.listener(|this, _: &ClickEvent, _, cx| {
                                this.available_update = None;
                                cx.notify();
                            }),
                        ))
                        .child(button(
                            "update-open-release",
                            "Open release page",
                            true,
                            move |_: &ClickEvent, _, cx| cx.open_url(&release_url),
                        )),
                )
        });

        div()
            .relative()
            .size_full()
            .flex()
            .flex_col()
            .bg(rgb(BACKGROUND))
            .text_color(rgb(TEXT))
            .text_sm()
            .on_mouse_move(cx.listener(|this, event: &MouseMoveEvent, window, cx| {
                let visible =
                    fullscreen_bar_visible(window.is_fullscreen(), f32::from(event.position.y));
                if visible != this.fullscreen_bar_visible {
                    this.fullscreen_bar_visible = visible;
                    cx.notify();
                }
            }))
            .child(self.top_bar(cx))
            .children(update_banner)
            .child(match self.view {
                AppView::Radio => RadioView::render(self, window, cx),
                AppView::Trunking => TrunkingView::render(self, window, cx),
                AppView::Aviation => AviationView::render(self, window, cx),
                AppView::Voice => VoiceView::render(self, window, cx),
            })
            .child(self.status_bar())
            .children(fullscreen_bar)
            .children(manager)
            // `gpui-component` keeps dialogs in `Root`, but `Root` only paints the view: the
            // dialog layer must be rendered by the child view, otherwise `open_alert_dialog`
            // silently accumulates dialogs that never reach the screen.
            .children(Root::render_dialog_layer(window, cx))
    }
}

#[cfg(test)]
mod tests {
    use super::{
        ModeKind, VfoState, Workspace, added_vfo, format_dmr_control_mhz, fullscreen_bar_visible,
        manual_gain_default, parse_dmr_control_mhz, radio_config, rate_choices, rate_label,
        saved_vfo_volume, snap_gain, vfo_specs,
    };
    use crate::config::RadioConfig;

    fn vfo(id: u32, volume: f32, muted: bool) -> VfoState {
        VfoState {
            id,
            volume,
            muted,
            ..Workspace::initial_state()
        }
    }

    #[test]
    fn dmr_control_frequency_text_round_trips_and_rejects_bad_values() {
        assert_eq!(format_dmr_control_mhz(0.0), "");
        assert_eq!(format_dmr_control_mhz(420_418_800.0), "420.4188");
        assert_eq!(parse_dmr_control_mhz("").unwrap(), 0.0);
        assert!((parse_dmr_control_mhz("420.41875").unwrap() - 420_418_750.0).abs() < 1.0);
        assert!((parse_dmr_control_mhz(" 420.41875 MHz ").unwrap() - 420_418_750.0).abs() < 1.0);
        assert!(parse_dmr_control_mhz("boh").is_err());
        assert!(parse_dmr_control_mhz("-1").is_err());
        assert!(parse_dmr_control_mhz("NaN").is_err());
    }

    #[test]
    fn every_vfo_not_muted_is_listened_to_with_its_volume() {
        let vfos = [vfo(1, 1.0, false), vfo(2, 0.4, true), vfo(3, 0.7, false)];
        let specs = vfo_specs(&vfos, 2);
        let listen: Vec<bool> = specs.iter().map(|s| s.listen).collect();
        assert_eq!(listen, [true, false, true]);
        let volume: Vec<f32> = specs.iter().map(|s| s.volume).collect();
        assert_eq!(volume, [1.0, 0.4, 0.7]);
        let selected: Vec<bool> = specs.iter().map(|s| s.selected).collect();
        assert_eq!(
            selected,
            [false, false, true],
            "only the active one is selected"
        );
        assert_eq!(specs.iter().map(|s| s.id).collect::<Vec<_>>(), [1, 2, 3]);
    }

    #[test]
    fn add_vfo_copies_volume_and_mute_but_not_decoders_or_recording() {
        let mut from = vfo(1, 0.35, true);
        from.tetra = true;
        from.recording = true;
        from.selected_call = Some(7);
        from.nr_level_db = 21.0;
        let new = added_vfo(&from, 9, 12_500.0);
        assert_eq!((new.id, new.offset_hz), (9, 12_500.0));
        assert_eq!((new.volume, new.muted), (0.35, true));
        assert_eq!(new.nr_level_db, 21.0);
        assert!(!new.tetra && !new.recording);
        assert_eq!(new.selected_call, None);
    }

    #[test]
    fn volume_and_mute_come_back_from_the_settings() {
        let radio = RadioConfig {
            mode: "NFM".to_string(),
            vfo_volume: Some(0.25),
            muted: true,
            ..RadioConfig::default()
        };
        let state = Workspace::initial_state_from(&radio);
        assert_eq!((state.volume, state.muted), (0.25, true));
        // A fresh file: full volume, not muted.
        let state = Workspace::initial_state_from(&RadioConfig::default());
        assert_eq!((state.volume, state.muted), (1.0, false));
        assert_eq!(saved_vfo_volume(None), 1.0);
        assert_eq!(saved_vfo_volume(Some(f32::NAN)), 1.0);
        assert_eq!(saved_vfo_volume(Some(1.7)), 1.0);
        assert_eq!(saved_vfo_volume(Some(-0.2)), 0.0);
        // What is saved comes back the same.
        let mut vfo = Workspace::initial_state();
        vfo.volume = 0.4;
        vfo.muted = true;
        let saved = radio_config(145e6, 0.7, &vfo);
        assert_eq!(
            (saved.vfo_volume, saved.muted, saved.volume),
            (Some(0.4), true, 0.7)
        );
        let back = Workspace::initial_state_from(&saved);
        assert_eq!((back.volume, back.muted), (0.4, true));
    }

    #[test]
    fn leaving_agc_restores_a_usable_gain() {
        let scale = &heterodyne_source::rtl_tcp::R820T_GAINS_DB;
        let gain = manual_gain_default(scale);
        assert!((24.0..=26.0).contains(&gain), "{gain} dB");
        // No scale: the middle of the 0..50 dB fallback range.
        assert_eq!(manual_gain_default(&[]), 25.0);
    }

    #[test]
    fn manual_gain_snaps_to_the_tuner_scale() {
        let scale = &[0.0, 0.9, 1.4, 19.7, 25.4, 49.6];
        assert_eq!(snap_gain(scale, 25.0), 25.4);
        assert_eq!(snap_gain(scale, 0.1), 0.0);
        // No scale: keep the requested value so the readout matches the command.
        assert_eq!(snap_gain(&[], 33.3), 33.3);
    }

    #[test]
    fn sample_rates_read_as_ks_or_ms_and_the_highest_are_marked_unstable() {
        assert_eq!(rate_label(250_000.0), "250 kS/s");
        assert_eq!(rate_label(300_000.0), "300 kS/s");
        assert_eq!(rate_label(1_024_000.0), "1.024 MS/s");
        assert_eq!(rate_label(1_400_000.0), "1.4 MS/s");
        assert_eq!(rate_label(1_920_000.0), "1.92 MS/s");
        assert_eq!(rate_label(2_400_000.0), "2.4 MS/s");
        assert_eq!(rate_label(2_560_000.0), "2.56 MS/s");
        assert_eq!(rate_label(2_880_000.0), "2.88 MS/s  unstable");
        assert_eq!(rate_label(3_200_000.0), "3.2 MS/s  unstable");
        let choices = rate_choices();
        assert_eq!(choices.len(), 10);
        assert_eq!(choices[0].rate, 250_000);
        assert_eq!(choices[9].rate, 3_200_000);
        assert_eq!(choices[6].label.as_ref(), "2.4 MS/s");
    }

    #[test]
    fn a_vfo_is_out_of_band_when_its_channel_leaves_the_sampled_band() {
        // 25 kHz NFM, as for TETRA at 462.475 MHz with the center at 462 MHz.
        let mut vfo = vfo(1, 1.0, false);
        vfo.kind = ModeKind::Nfm;
        vfo.bandwidth_index = 2;
        vfo.offset_hz = 475_000.0;
        assert!(!vfo.out_of_band(2_400_000.0));
        assert!(!vfo.out_of_band(1_024_000.0));
        assert!(vfo.out_of_band(250_000.0));
        // The channel edge counts, not just the carrier.
        vfo.offset_hz = 112_500.0;
        assert!(!vfo.out_of_band(250_000.0));
        vfo.offset_hz = 112_600.0;
        assert!(vfo.out_of_band(250_000.0));
        vfo.offset_hz = -112_600.0;
        assert!(vfo.out_of_band(250_000.0));
        // USB occupies only the upper side.
        vfo.kind = ModeKind::Usb;
        vfo.bandwidth_index = 2;
        vfo.offset_hz = 122_000.0;
        assert_eq!(vfo.band(), (122_000.0, 125_000.0));
        assert!(!vfo.out_of_band(250_000.0));
    }

    #[test]
    fn fullscreen_bar_reveals_only_at_the_top_in_fullscreen() {
        assert!(fullscreen_bar_visible(true, 0.0));
        assert!(fullscreen_bar_visible(true, 44.0));
        assert!(!fullscreen_bar_visible(true, 44.1));
        assert!(!fullscreen_bar_visible(false, 0.0));
    }
}
