//! DMR in the app: how a decoded call becomes an event of the panel and of the log, and the
//! state shown by the Digital Voice view. Only presentation logic, no graphics and no engine.

use heterodyne_decoders::dmr::{Call, CsbkTier, DataEvent, Event as DmrEvent, VoiceState};
use heterodyne_trunk::{DmrCall, DmrDataRevert, DmrNeighbor, DmrPreamble};

use crate::events::Event;

fn slot_text(slot: Option<u8>) -> String {
    slot.map_or_else(|| "---".to_string(), |s| format!("TS{}", s + 1))
}

/// A DMR call as shown by the Digital Voice view.
#[derive(Debug, Clone, PartialEq)]
pub struct DmrCallView {
    pub station: String,
    pub slot: Option<u8>,
    pub color_code: Option<u8>,
    /// LC description (`group 100 from 22 [LC header]`, `ids not read`, ...).
    pub ids: String,
    pub voice_bursts: u32,
    pub start_s: f64,
    pub end_s: f64,
    pub header: bool,
    pub terminator: bool,
    pub pi: bool,
    pub encrypted: bool,
    pub end: &'static str,
    pub voice_state: VoiceState,
    pub pcm_samples: usize,
    /// Trunked (control-channel) call fields.
    pub channel: Option<u16>,
    pub target: Option<u32>,
    pub source: Option<u32>,
    pub group: bool,
    pub data: bool,
    pub emergency: bool,
    pub late_entry: bool,
    pub freq_hz: Option<f64>,
    pub priority: u8,
    pub selected: bool,
    pub hold: bool,
    pub lockout: bool,
    pub tier: &'static str,
}

impl DmrCallView {
    pub fn from_call(call: &Call) -> Self {
        let ids = call
            .lc
            .as_ref()
            .map_or_else(|| "ids not read".to_string(), |lc| lc.describe());
        let encrypted = call.pi || call.lc.as_ref().is_some_and(|lc| lc.encrypted());
        DmrCallView {
            station: call.station.label().to_string(),
            slot: call.slot,
            color_code: call.color_code,
            ids,
            voice_bursts: call.voice_bursts,
            start_s: call.start_s,
            end_s: call.end_s,
            header: call.header,
            terminator: call.terminator,
            pi: call.pi,
            encrypted,
            end: call.end.label(),
            voice_state: call.voice_state,
            pcm_samples: call.pcm.len(),
            channel: None,
            target: None,
            source: None,
            group: true,
            data: false,
            emergency: false,
            late_entry: false,
            freq_hz: None,
            priority: 1,
            selected: false,
            hold: false,
            lockout: false,
            tier: "DMR",
        }
    }

    /// A trunked call tracked from control-channel grants.
    pub fn from_tracked(call: &DmrCall, selected: bool, hold: bool, lockout: bool) -> Self {
        let tier = match call.tier {
            CsbkTier::ConnectPlus => "CON+",
            CsbkTier::CapacityPlus => "CAP+",
            CsbkTier::TierIii => "Tier III",
            CsbkTier::Standard => "DMR",
            CsbkTier::Other => "DMR",
        };
        let what = if call.group { "TG" } else { "ID" };
        DmrCallView {
            station: tier.to_string(),
            slot: Some(call.timeslot.saturating_sub(1) & 1),
            color_code: None,
            ids: format!("{what} {}  from {}", call.target, call.source),
            voice_bursts: 0,
            start_s: call.last_s,
            end_s: call.last_s,
            header: false,
            terminator: false,
            pi: false,
            encrypted: call.encrypted,
            end: "active",
            voice_state: VoiceState::CodecNotEnabled,
            pcm_samples: 0,
            channel: Some(call.channel),
            target: Some(call.target),
            source: Some(call.source),
            group: call.group,
            data: call.data,
            emergency: call.emergency,
            late_entry: call.late_entry,
            freq_hz: call.freq_hz,
            priority: call.priority,
            selected,
            hold,
            lockout,
            tier,
        }
    }

    /// Stable id used by the trunking panel commands.
    pub fn call_id(&self) -> Option<u16> {
        self.channel.map(|channel| {
            channel
                .wrapping_mul(2)
                .wrapping_add(u16::from(self.slot.unwrap_or(0) & 1))
        })
    }

    /// One line of the trunked call list.
    pub fn trunk_line(&self) -> String {
        let mark = if self.selected { "▶" } else { " " };
        let freq = self
            .freq_hz
            .map_or_else(|| "---".to_string(), |hz| format!("{:.4} MHz", hz / 1e6));
        let slot = self.slot.map_or(0, |s| s + 1);
        let mut flags = vec![self.tier];
        if self.emergency {
            flags.push("EMERG");
        }
        if self.data {
            flags.push("DATA");
        }
        if self.encrypted {
            flags.push("ENC");
        }
        format!(
            "{mark} CH {:>3} TS{}  {}  {}  priority {:>2}  {freq}",
            self.channel.unwrap_or(0),
            slot,
            self.ids,
            flags.join(" "),
            self.priority
        )
    }

    pub fn duration_s(&self) -> f64 {
        self.end_s - self.start_s
    }

    /// The identity of the call: station, slot, color code and LC.
    pub fn identity(&self) -> String {
        let cc = self
            .color_code
            .map_or_else(|| "CC ?".to_string(), |cc| format!("CC {cc}"));
        format!(
            "{} {}  {}  {}",
            self.station,
            slot_text(self.slot),
            cc,
            self.ids
        )
    }

    /// One line for the caller panel.
    pub fn line(&self) -> String {
        let mut flags = Vec::new();
        if self.header {
            flags.push("header");
        }
        if self.terminator {
            flags.push("terminator");
        }
        if self.pi {
            flags.push("PI");
        }
        if self.encrypted && !self.pi {
            flags.push("encrypted");
        }
        let flags = if flags.is_empty() {
            String::new()
        } else {
            format!("  {}", flags.join(" + "))
        };
        format!(
            "{}  {} voice bursts  {:.2} s  {}{}  voice: {}",
            self.identity(),
            self.voice_bursts,
            self.duration_s(),
            self.end,
            flags,
            self.voice_state.label()
        )
    }
}

/// One entry of the DMR trunking call log.
#[derive(Debug, Clone, PartialEq)]
pub struct DmrLogEntry {
    pub at_s: f64,
    pub text: String,
}

/// Latest DMR call state of the VFO the panels follow, plus the trunk tracker view.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DmrReport {
    pub current: Option<DmrCallView>,
    pub calls: u64,
    /// Bursts actually decoded from the control channel (0 while only tuned/waiting).
    pub bursts: u64,
    pub tracked: Vec<DmrCallView>,
    pub selected: Option<u16>,
    pub system_id: Option<u16>,
    pub site_id: Option<u16>,
    pub neighbors: Vec<DmrNeighbor>,
    pub preamble: Option<DmrPreamble>,
    pub data_revert: Option<DmrDataRevert>,
    pub last_csbk: Option<String>,
    pub csbk_count: u64,
    pub short_lc_count: u64,
    pub table: Vec<(u16, Option<f64>)>,
    pub explicit_table: Vec<(u16, f64)>,
    pub learned_table: Vec<(u16, f64)>,
    pub learn: bool,
    pub site_name: String,
    pub control_hz: f64,
    pub color_code: Option<u8>,
    pub network: Option<u16>,
    pub log: Vec<DmrLogEntry>,
}

impl DmrReport {
    /// True when the receiver heard trunking signalling (CSBK or Short LC), not just a
    /// direct-mode voice call.
    pub fn is_trunked_control(&self) -> bool {
        self.csbk_count > 0 || self.short_lc_count > 0
    }

    pub fn header(&self) -> String {
        match self.tracked.len() {
            0 => "DMR calls   waiting for grants".to_string(),
            n => format!("DMR calls   {n} followed"),
        }
    }

    pub fn site_line(&self) -> String {
        let system = self
            .system_id
            .map_or_else(|| "-".to_string(), |id| format!("{id:04X}"));
        let site = self
            .site_id
            .map_or_else(|| "-".to_string(), |id| id.to_string());
        let last = self.last_csbk.clone().unwrap_or_else(|| "none".to_string());
        format!(
            "System {system}  site {site}  CSBK {}  last {last}",
            self.csbk_count
        )
    }
}

/// DMR state of a VFO, for the Digital Voice view.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DmrStatus {
    pub bursts: u64,
    pub voice_bursts: u64,
    pub calls: u64,
    pub voice_frames: u64,
    pub voice_corrected: u64,
    pub voice_encrypted: u64,
    pub last_color_code: Option<u8>,
    pub load: f32,
    /// False in the default build: frames are extracted/checked, speech is not synthesized.
    pub codec_enabled: bool,
    pub messages: u64,
    /// CSBK/LC bursts that failed content decoding (BPTC or CRC).
    pub content_bad: u64,
    pub system_id: Option<u16>,
    pub site_id: Option<u16>,
    pub followed_freq_hz: Option<f64>,
}

impl DmrStatus {
    pub fn sync_label(&self) -> &'static str {
        if self.bursts == 0 {
            "waiting"
        } else if self.codec_enabled {
            "receiving"
        } else {
            "receiving (signalling only)"
        }
    }

    pub fn codec_label(&self) -> &'static str {
        if self.codec_enabled {
            "AMBE+2 active"
        } else {
            "AMBE+2 not enabled (signalling only)"
        }
    }
}

/// Event for a DMR call, CSBK or Short LC heard on the channel at `freq_hz`.
pub fn event(event: &DmrEvent, freq_hz: f64, unix_s: u64) -> Event {
    match event {
        DmrEvent::Call(call) => {
            let view = DmrCallView::from_call(call);
            let mut notes = Vec::new();
            if view.encrypted {
                notes.push("encrypted".to_string());
            }
            if view.pcm_samples > 0 {
                notes.push(format!("{} PCM samples", view.pcm_samples));
            }
            Event {
                unix_s,
                freq_hz,
                protocol: "DMR",
                detail: view.identity(),
                text: view.line(),
                content: String::new(),
                notes: notes.join(", "),
            }
        }
        DmrEvent::Csbk(c) => {
            let slot = slot_text(c.slot);
            let cc = c
                .color_code
                .map_or_else(|| "CC ?".to_string(), |cc| format!("CC {cc}"));
            let notes = if c.corrected > 0 {
                format!("{} bits corrected", c.corrected)
            } else {
                String::new()
            };
            Event {
                unix_s,
                freq_hz,
                protocol: "DMR",
                detail: format!("{} {}  {}  CSBK", c.station.label(), slot, cc),
                text: c.csbk.describe(),
                content: String::new(),
                notes,
            }
        }
        DmrEvent::ShortLc { at_s, slc } => Event {
            unix_s,
            freq_hz,
            protocol: "DMR",
            detail: "Short LC".to_string(),
            text: format!("{at_s:.2} s  {}", slc.describe()),
            content: String::new(),
            notes: String::new(),
        },
        DmrEvent::Data(DataEvent::Data(p))
            if p.kind == heterodyne_decoders::dmr::PacketKind::Proprietary =>
        {
            Event {
                unix_s,
                freq_hz,
                protocol: "DMR",
                detail: "data proprietary".to_string(),
                text: format!(
                    "{:.2} s  SAP {}  MFID 0x{:02X}  {} bytes  {}",
                    p.at_s,
                    p.sap,
                    p.mfid.unwrap_or(0),
                    p.payload.len(),
                    p.payload
                        .iter()
                        .map(|b| format!("{b:02X}"))
                        .collect::<Vec<_>>()
                        .join(" ")
                ),
                content: String::new(),
                notes: if p.corrected > 0 {
                    format!("{} bits corrected", p.corrected)
                } else {
                    String::new()
                },
            }
        }
        DmrEvent::Data(DataEvent::Data(p)) => Event {
            unix_s,
            freq_hz,
            protocol: "DMR",
            detail: format!("data {}", p.kind.label()),
            text: p.text.clone().unwrap_or_else(|| {
                format!(
                    "{:.2} s  {} to {} from {}  {} bytes",
                    p.at_s,
                    if p.group { "TG" } else { "ID" },
                    p.dst,
                    p.src,
                    p.payload.len()
                )
            }),
            content: String::new(),
            notes: if p.corrected > 0 {
                format!("{} bits corrected", p.corrected)
            } else {
                String::new()
            },
        },
        DmrEvent::Data(DataEvent::Sms(m)) => Event {
            unix_s,
            freq_hz,
            protocol: "DMR",
            detail: format!("SMS {} to {}", m.encoding, m.dst),
            text: m.text.clone(),
            content: String::new(),
            notes: String::new(),
        },
        DmrEvent::Data(DataEvent::Location(l)) => Event {
            unix_s,
            freq_hz,
            protocol: "DMR",
            detail: format!("{} location", l.source.label()),
            text: format!("{:.2} s  {:.5}, {:.5}", l.at_s, l.latitude, l.longitude),
            content: String::new(),
            notes: String::new(),
        },
        DmrEvent::Data(DataEvent::Lrrp(l)) => Event {
            unix_s,
            freq_hz,
            protocol: "DMR",
            detail: "LRRP report".to_string(),
            text: format!("{:.2} s  {:.5}, {:.5}", l.at_s, l.latitude, l.longitude),
            content: String::new(),
            notes: String::new(),
        },
        DmrEvent::Data(DataEvent::Telemetry(t)) => Event {
            unix_s,
            freq_hz,
            protocol: "DMR",
            detail: format!("telemetry service {}", t.service_type),
            text: format!("{:.2} s  {} payload bytes", t.at_s, t.payload.len()),
            content: String::new(),
            notes: String::new(),
        },
        DmrEvent::Mbc(m) => Event {
            unix_s,
            freq_hz,
            protocol: "DMR",
            detail: "MBC".to_string(),
            text: m.header.describe(),
            content: String::new(),
            notes: format!(
                "{} blocks, CRC {}",
                m.blocks.len(),
                if m.crc_ok { "ok" } else { "bad" }
            ),
        },
    }
}
