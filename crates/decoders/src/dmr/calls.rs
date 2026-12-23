//! Level 2 events: a voice call (from the header or the embedded LC to the terminator),
//! a CSBK, a repeater Short LC.

use super::apps::{
    DataEvent, DataPacket, LocationReport, LocationSource, LrrpReport, PacketKind, SmsMessage,
    TelemetryReport, decode_defined_text, decode_text, parse_lip_location, parse_lrrp,
    parse_nmea_payload, strip_message_crc32, udt_payload,
};
use super::cach::ShortLc;
use super::csbk::Csbk;
use super::data::{
    DataBlock, DataFormat, DataHeader, MbcContinuation, UdtFormat, mbc_continuation_crc_ok,
};
use super::decoder::Burst;
use super::lc::{FLCO_TERMINATOR_DATA, Lc};
use super::link::Content;
use super::receiver::Received;
use super::slot_type::DataType;
use super::sync::Station;
use super::voice::Vocoder;

/// Silence of one slot after which the call is considered finished, in seconds: a
/// superframe lasts 0.36 s and 60 ms pass between two bursts of the same slot.
pub const CALL_TIMEOUT_S: f64 = 1.0;

/// Where the LC of a call comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcSource {
    Header,
    Embedded,
    Terminator,
}

impl LcSource {
    pub fn label(self) -> &'static str {
        match self {
            LcSource::Header => "header",
            LcSource::Embedded => "embedded",
            LcSource::Terminator => "terminator",
        }
    }
}

/// How a call ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CallEnd {
    /// The terminator.
    Terminator,
    /// The slot went silent or passed to something else without a terminator.
    Lost,
    /// Another call in the same slot.
    Replaced,
    /// The stream ended.
    StreamEnd,
}

impl CallEnd {
    pub fn label(self) -> &'static str {
        match self {
            CallEnd::Terminator => "terminator",
            CallEnd::Lost => "lost",
            CallEnd::Replaced => "replaced",
            CallEnd::StreamEnd => "stream end",
        }
    }
}

/// State of the voice synthesis of a call.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VoiceState {
    /// No vocoder was supplied: only signalling and the extracted frames are available.
    #[default]
    CodecNotEnabled,
    /// A vocoder was supplied but no frames were synthesized yet.
    NoFrames,
    /// At least one frame was synthesized into [`Call::pcm`].
    Decoded,
    /// The call is encrypted (EMB PI or LC flag): no PCM is decoded.
    Encrypted,
}

impl VoiceState {
    pub fn label(self) -> &'static str {
        match self {
            VoiceState::CodecNotEnabled => "codec not enabled (signalling only)",
            VoiceState::NoFrames => "no voice frames",
            VoiceState::Decoded => "decoded",
            VoiceState::Encrypted => "encrypted (excluded)",
        }
    }
}

/// A voice call.
#[derive(Debug, Clone, PartialEq)]
pub struct Call {
    /// Slot (0 = slot 1); `None` for a terminal talking to a repeater.
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub start_s: f64,
    pub end_s: f64,
    pub lc: Option<Lc>,
    pub lc_source: Option<LcSource>,
    /// Voice bursts seen (A-F included).
    pub voice_bursts: u32,
    pub header: bool,
    pub terminator: bool,
    /// The EMB PI says the voice is encrypted.
    pub pi: bool,
    pub end: CallEnd,
    /// Decoded 8 kHz mono PCM (empty unless [`VoiceState::Decoded`]).
    pub pcm: Vec<f32>,
    /// Voice synthesis state of the call.
    pub voice_state: VoiceState,
}

impl Call {
    pub fn duration_s(&self) -> f64 {
        self.end_s - self.start_s
    }
}

/// A CSBK.
#[derive(Debug, Clone, PartialEq)]
pub struct CsbkEvent {
    pub at_s: f64,
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub csbk: Csbk,
    pub corrected: u32,
}

/// A completed multi-block CSBK (header plus continuation blocks).
#[derive(Debug, Clone, PartialEq)]
pub struct MbcEvent {
    pub at_s: f64,
    pub slot: Option<u8>,
    pub station: Station,
    pub color_code: Option<u8>,
    pub header: Csbk,
    pub blocks: Vec<MbcContinuation>,
    /// Assembled continuation payload: the content bytes of every block (last-block flag
    /// cleared, final CRC removed).
    pub payload: Vec<u8>,
    pub crc_ok: bool,
}

/// A level 2 event.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    Call(Call),
    Csbk(CsbkEvent),
    ShortLc { at_s: f64, slc: ShortLc },
    Data(DataEvent),
    Mbc(MbcEvent),
}

struct OpenData {
    header: DataHeader,
    blocks: Vec<DataBlock>,
    corrected: u32,
}

struct OpenMbc {
    header: Csbk,
    blocks: Vec<MbcContinuation>,
}

struct Open {
    call: Call,
    last_s: f64,
}

/// Groups the bursts into calls (one per slot) and into events.
#[derive(Default)]
pub struct CallTracker {
    /// Slot 1, slot 2 and no slot.
    open: [Option<Open>; 3],
    last_short_lc: Option<String>,
    /// Optional speech synthesizer (the CLI and app install the native AMBE+2 vocoder).
    vocoder: Option<Box<dyn Vocoder>>,
    data: [Option<OpenData>; 3],
    mbc: [Option<OpenMbc>; 3],
    encrypted: [bool; 3],
    /// PCM decoded in real time per slot (slot 1, slot 2 and no slot), for live playback
    /// while calls are still open.
    live_pcm: [Vec<f32>; 3],
}

fn same_talk(a: &Lc, b: &Lc) -> bool {
    a.flco == b.flco && a.dst == b.dst && a.src == b.src
}

fn take_text(header: &DataHeader, payload: &[u8]) -> Option<(String, &'static str)> {
    match header.format {
        DataFormat::Udt => {
            let format = header.udt_format.unwrap_or(UdtFormat::Binary);
            let encoding = match format {
                UdtFormat::Iso7 => "ISO-7",
                UdtFormat::Iso8 => "ISO-8",
                UdtFormat::Utf16Be => "UTF-16BE",
                UdtFormat::Nmea => "NMEA",
                _ => return None,
            };
            decode_text(format, payload, header.sap).map(|t| (t, encoding))
        }
        DataFormat::DefinedShortData => {
            let format = header.defined_data.unwrap_or(0);
            decode_defined_text(format, payload).map(|t| (t, "defined"))
        }
        _ => None,
    }
}

fn emit_packet(
    b: &Burst,
    t: f64,
    header: &DataHeader,
    kind: PacketKind,
    payload: Vec<u8>,
    corrected: u32,
    out: &mut Vec<Event>,
) {
    if header.encrypted() {
        return;
    }
    let sms = take_text(header, &payload);
    let text = sms.as_ref().map(|(t, _)| t.clone());
    let raw_payload = payload.clone();
    let location = parse_nmea_payload(&payload);
    let lrrp = parse_lrrp(&payload);
    let packet = DataPacket {
        at_s: t,
        slot: b.slot,
        station: b.station,
        color_code: b.color_code(),
        kind,
        sap: header.sap,
        group: header.group,
        src: header.src,
        dst: header.dst,
        blocks: header.blocks,
        emergency: header.emergency,
        mfid: header.mfid,
        payload,
        text: text.clone(),
        corrected,
    };
    out.push(Event::Data(DataEvent::Data(packet)));
    if let Some((text, encoding)) = sms {
        out.push(Event::Data(DataEvent::Sms(SmsMessage {
            at_s: t,
            slot: b.slot,
            station: b.station,
            color_code: b.color_code(),
            src: header.src,
            dst: header.dst,
            group: header.group,
            text,
            encoding,
            bytes: Vec::new(),
        })));
    }
    if let Some((latitude, longitude, altitude_m, speed_kmh, course_deg)) = location {
        out.push(Event::Data(DataEvent::Location(LocationReport {
            at_s: t,
            slot: b.slot,
            station: b.station,
            color_code: b.color_code(),
            source: LocationSource::Nmea,
            src: header.src,
            dst: header.dst,
            latitude,
            longitude,
            altitude_m,
            speed_kmh,
            course_deg,
            raw: raw_payload.clone(),
        })));
    }
    if let Some(l) = lrrp {
        out.push(Event::Data(DataEvent::Lrrp(LrrpReport {
            at_s: t,
            slot: b.slot,
            station: b.station,
            color_code: b.color_code(),
            src: header.src,
            dst: header.dst,
            latitude: l.latitude,
            longitude: l.longitude,
            altitude_m: l.altitude_m,
            speed_kmh: l.speed_kmh,
            course_deg: l.course_deg,
            raw: raw_payload.clone(),
        })));
        out.push(Event::Data(DataEvent::Location(LocationReport {
            at_s: t,
            slot: b.slot,
            station: b.station,
            color_code: b.color_code(),
            source: LocationSource::Lrrp,
            src: header.src,
            dst: header.dst,
            latitude: l.latitude,
            longitude: l.longitude,
            altitude_m: l.altitude_m,
            speed_kmh: l.speed_kmh,
            course_deg: l.course_deg,
            raw: raw_payload,
        })));
    }
}

impl CallTracker {
    /// Installs an optional speech synthesizer; `None` leaves the compliant default
    /// (signalling only, no PCM).
    pub fn set_vocoder(&mut self, vocoder: Option<Box<dyn Vocoder>>) {
        self.vocoder = vocoder;
    }

    pub fn has_vocoder(&self) -> bool {
        self.vocoder.is_some()
    }

    /// Takes all the PCM decoded since the last call, merging the slots, for live playback.
    pub fn take_pcm(&mut self) -> Vec<f32> {
        let slots = self.take_pcm_slots();
        slots.into_iter().flatten().collect()
    }

    /// Takes the PCM decoded since the last call, one buffer per slot (index 0 = slot 1,
    /// 1 = slot 2, 2 = no slot), so simultaneous calls can be routed separately.
    pub fn take_pcm_slots(&mut self) -> [Vec<f32>; 3] {
        std::mem::take(&mut self.live_pcm)
    }

    /// Takes the PCM decoded since the last call for one timeslot (1 or 2; other values
    /// take the no-slot buffer).
    pub fn take_pcm_timeslot(&mut self, timeslot: u8) -> Vec<f32> {
        let index = match timeslot {
            1 => 0,
            2 => 1,
            _ => 2,
        };
        std::mem::take(&mut self.live_pcm[index])
    }

    fn key(slot: Option<u8>) -> usize {
        slot.map_or(2, |s| usize::from(s & 1))
    }

    fn close(&mut self, key: usize, end: CallEnd, at_s: Option<f64>, out: &mut Vec<Event>) {
        if let Some(o) = self.open[key].take() {
            let mut call = o.call;
            call.end = end;
            call.end_s = at_s.unwrap_or(o.last_s);
            out.push(Event::Call(call));
        }
    }

    fn open_call(&mut self, key: usize, b: &Burst, at_s: f64, lc: Option<(Lc, LcSource)>) {
        // Any live audio still queued for this slot belongs to the previous call.
        self.live_pcm[key].clear();
        let encrypted = lc.as_ref().is_some_and(|(l, _)| l.encrypted());
        let voice_state = if encrypted {
            VoiceState::Encrypted
        } else if self.vocoder.is_some() {
            VoiceState::NoFrames
        } else {
            VoiceState::CodecNotEnabled
        };
        self.open[key] = Some(Open {
            call: Call {
                slot: b.slot,
                station: b.station,
                color_code: b.color_code(),
                start_s: at_s,
                end_s: at_s,
                lc_source: lc.map(|l| l.1),
                lc: lc.map(|l| l.0),
                voice_bursts: 0,
                header: false,
                terminator: false,
                pi: false,
                end: CallEnd::Lost,
                pcm: Vec::new(),
                voice_state,
            },
            last_s: at_s,
        });
    }

    pub fn push_short_lc(&mut self, at_s: f64, slc: ShortLc, out: &mut Vec<Event>) {
        // Reported when the message changes, not the slot counter it carries.
        let text = slc.describe();
        if self.last_short_lc.as_ref() != Some(&text) {
            self.last_short_lc = Some(text);
            out.push(Event::ShortLc { at_s, slc });
        }
    }

    /// A burst; completed events go to `out`.
    pub fn push(&mut self, r: &Received, out: &mut Vec<Event>) {
        let (b, t) = (&r.burst, r.at_s);
        for key in 0..3 {
            if self.open[key]
                .as_ref()
                .is_some_and(|o| t - o.last_s > CALL_TIMEOUT_S)
            {
                self.close(key, CallEnd::Lost, None, out);
            }
        }
        let key = Self::key(b.slot);
        if let Content::Csbk(c) = &b.content {
            out.push(Event::Csbk(CsbkEvent {
                at_s: t,
                slot: b.slot,
                station: b.station,
                color_code: b.color_code(),
                csbk: *c,
                corrected: b.content_corrected,
            }));
            if matches!(b.data_type(), Some(DataType::MbcHeader)) {
                if c.last_block {
                    self.mbc[key] = None;
                } else {
                    self.mbc[key] = Some(OpenMbc {
                        header: *c,
                        blocks: Vec::new(),
                    });
                }
            }
            // A CSBK in the slot closes a voice call open there.
            self.close(key, CallEnd::Lost, None, out);
            return;
        }
        match &b.content {
            Content::VoiceHeader(lc) => {
                if let Some(o) = &mut self.open[key] {
                    if o.call.lc.as_ref().is_some_and(|l| same_talk(l, lc)) {
                        o.last_s = t;
                        o.call.header = true;
                        o.call.lc_source = Some(LcSource::Header);
                        return;
                    }
                    self.close(key, CallEnd::Replaced, Some(t), out);
                }
                self.open_call(key, b, t, Some((*lc, LcSource::Header)));
                if let Some(o) = &mut self.open[key] {
                    o.call.header = true;
                }
            }
            // The terminator of a data transmission does not close a voice call.
            Content::Terminator(lc) if lc.flco == FLCO_TERMINATOR_DATA => {}
            Content::Terminator(lc) => match self.open[key].take() {
                Some(o) => {
                    let mut call = o.call;
                    if call.lc.is_none() {
                        call.lc = Some(*lc);
                        call.lc_source = Some(LcSource::Terminator);
                    }
                    call.terminator = true;
                    call.end = CallEnd::Terminator;
                    call.end_s = t;
                    out.push(Event::Call(call));
                }
                None => out.push(Event::Call(Call {
                    slot: b.slot,
                    station: b.station,
                    color_code: b.color_code(),
                    start_s: t,
                    end_s: t,
                    lc: Some(*lc),
                    lc_source: Some(LcSource::Terminator),
                    voice_bursts: 0,
                    header: false,
                    terminator: true,
                    pi: false,
                    end: CallEnd::Terminator,
                    pcm: Vec::new(),
                    voice_state: if lc.encrypted() {
                        VoiceState::Encrypted
                    } else if self.vocoder.is_some() {
                        VoiceState::NoFrames
                    } else {
                        VoiceState::CodecNotEnabled
                    },
                })),
            },
            Content::MbcContinuation(m) => {
                if let Some(open) = &mut self.mbc[key] {
                    open.blocks.push(*m);
                    if m.last_block {
                        let open = self.mbc[key].take().expect("open MBC");
                        let crc_ok = mbc_continuation_crc_ok(&open.blocks);
                        let mut payload = Vec::new();
                        for block in &open.blocks {
                            payload.extend_from_slice(&block.data());
                        }
                        out.push(Event::Mbc(MbcEvent {
                            at_s: t,
                            slot: b.slot,
                            station: b.station,
                            color_code: b.color_code(),
                            header: open.header,
                            blocks: open.blocks,
                            payload,
                            crc_ok,
                        }));
                    }
                }
                if let Some(o) = &mut self.open[key] {
                    o.last_s = t;
                }
            }
            Content::PiHeader(_) => {
                self.encrypted[key] = true;
                if let Some(o) = &mut self.open[key] {
                    o.last_s = t;
                }
            }
            Content::DataHeader(h) => {
                if h.encrypted() || self.encrypted[key] {
                    self.data[key] = None;
                    return;
                }
                match h.format {
                    DataFormat::Proprietary => {
                        let payload = h.manufacturer_data.map(|d| d.to_vec()).unwrap_or_default();
                        emit_packet(
                            b,
                            t,
                            h,
                            PacketKind::Proprietary,
                            payload,
                            b.content_corrected,
                            out,
                        );
                    }
                    DataFormat::ShortData => {
                        let payload = h.status_precoded.unwrap_or(0).to_be_bytes().to_vec();
                        emit_packet(
                            b,
                            t,
                            h,
                            PacketKind::ShortData,
                            payload,
                            b.content_corrected,
                            out,
                        );
                    }
                    _ => {
                        self.data[key] = Some(OpenData {
                            header: h.clone(),
                            blocks: Vec::new(),
                            corrected: b.content_corrected,
                        });
                    }
                }
                if let Some(o) = &mut self.open[key] {
                    o.last_s = t;
                }
            }
            Content::Usbd(u) => {
                if !self.encrypted[key] {
                    let payload = u.payload.to_vec();
                    out.push(Event::Data(DataEvent::Telemetry(TelemetryReport {
                        at_s: t,
                        slot: b.slot,
                        station: b.station,
                        color_code: b.color_code(),
                        service_type: u.service_type,
                        payload: payload.clone(),
                    })));
                    if u.service_type == 0
                        && let Some((latitude, longitude)) = parse_lip_location(&payload)
                    {
                        out.push(Event::Data(DataEvent::Location(LocationReport {
                            at_s: t,
                            slot: b.slot,
                            station: b.station,
                            color_code: b.color_code(),
                            source: LocationSource::Gps,
                            src: 0,
                            dst: 0,
                            latitude,
                            longitude,
                            altitude_m: None,
                            speed_kmh: None,
                            course_deg: None,
                            raw: payload,
                        })));
                    }
                }
                if let Some(o) = &mut self.open[key] {
                    o.last_s = t;
                }
            }
            Content::DataBlock(block) => {
                let mut finished = None;
                if let Some(open) = &mut self.data[key] {
                    open.blocks.push(block.clone());
                    open.corrected += block.corrected;
                    let want = if open.header.blocks == 0 {
                        1
                    } else {
                        usize::from(open.header.blocks)
                    };
                    if open.blocks.len() >= want {
                        finished = self.data[key].take();
                    }
                }
                if let Some(open) = finished {
                    match open.header.format {
                        DataFormat::Udt => {
                            let raw_blocks: Vec<Vec<u8>> = open
                                .blocks
                                .iter()
                                .filter(|b| b.rate == super::data::DataRate::Rate12)
                                .map(|b| b.raw.clone())
                                .collect();
                            if raw_blocks.len() == open.blocks.len()
                                && let Some(payload) = udt_payload(&open.header, &raw_blocks)
                            {
                                emit_packet(
                                    b,
                                    t,
                                    &open.header,
                                    PacketKind::Udt,
                                    payload,
                                    open.corrected,
                                    out,
                                );
                            }
                        }
                        DataFormat::DefinedShortData => {
                            let mut payload: Vec<u8> = open
                                .blocks
                                .iter()
                                .flat_map(|b| b.raw.iter().copied())
                                .collect();
                            let pad = usize::from(open.header.pad_octet_count);
                            if pad > 0 && !payload.is_empty() {
                                let bits = payload.len() * 8 - pad.min(payload.len() * 8);
                                let keep = bits.div_ceil(8).min(payload.len());
                                payload.truncate(keep);
                                if !bits.is_multiple_of(8)
                                    && let Some(last) = payload.last_mut()
                                {
                                    *last &= 0xFFu8 << (8 - bits % 8);
                                }
                            }
                            emit_packet(
                                b,
                                t,
                                &open.header,
                                PacketKind::DefinedShortData,
                                payload,
                                open.corrected,
                                out,
                            );
                        }
                        DataFormat::Confirmed | DataFormat::Unconfirmed | DataFormat::RawData => {
                            let confirmed = open.header.format == DataFormat::Confirmed
                                || (open.header.format == DataFormat::RawData
                                    && (open.header.response_requested || open.header.sarq));
                            let mut payload: Option<Vec<u8>> = Some(Vec::new());
                            for block in &open.blocks {
                                let bytes = if confirmed {
                                    block.confirmed().map(|c| c.data)
                                } else {
                                    Some(block.raw.clone())
                                };
                                match (bytes, payload.as_mut()) {
                                    (Some(d), Some(p)) => p.extend_from_slice(&d),
                                    _ => {
                                        payload = None;
                                        break;
                                    }
                                }
                            }
                            if let Some(mut payload) = payload
                                && strip_message_crc32(&mut payload)
                            {
                                let pad = usize::from(open.header.pad_octet_count);
                                let keep = payload.len().saturating_sub(pad);
                                payload.truncate(keep);
                                let kind = match open.header.format {
                                    DataFormat::Confirmed => PacketKind::Confirmed,
                                    DataFormat::Unconfirmed => PacketKind::Unconfirmed,
                                    _ => PacketKind::RawData,
                                };
                                emit_packet(b, t, &open.header, kind, payload, open.corrected, out);
                            }
                        }
                        _ => {}
                    }
                }
                if let Some(o) = &mut self.open[key] {
                    o.last_s = t;
                }
            }
            _ if b.voice => {
                // Embedded signalling also carries talker-alias blocks (FLCO outside the
                // voice call opcodes): only a voice LC identifies the call and can replace
                // it. Alias blocks must not split the call or mark it encrypted.
                if let (Some(lc), Some(o)) = (&b.embedded_lc, &self.open[key])
                    && lc.is_voice()
                    && o.call
                        .lc
                        .as_ref()
                        .is_some_and(|l| l.is_voice() && !same_talk(l, lc))
                {
                    self.close(key, CallEnd::Replaced, Some(t), out);
                }
                if self.open[key].is_none() {
                    self.open_call(key, b, t, None);
                }
                let Self {
                    open,
                    vocoder,
                    live_pcm,
                    ..
                } = self;
                let o = open[key].as_mut().expect("open");
                o.last_s = t;
                o.call.end_s = t;
                o.call.voice_bursts += 1;
                if o.call.color_code.is_none() {
                    o.call.color_code = b.color_code();
                }
                if b.emb.as_ref().is_some_and(|e| e.pi) {
                    o.call.pi = true;
                }
                if o.call.lc.is_none()
                    && let Some(lc) = b.embedded_lc.filter(|l| l.is_voice())
                {
                    o.call.lc = Some(lc);
                    o.call.lc_source = Some(LcSource::Embedded);
                }
                let encrypted_lc = o
                    .call
                    .lc
                    .as_ref()
                    .is_some_and(|l| l.is_voice() && l.encrypted());
                if o.call.pi || encrypted_lc {
                    o.call.voice_state = VoiceState::Encrypted;
                    o.call.pcm.clear();
                    live_pcm[key].clear();
                } else if let (Some(vocoder), Some(frames)) = (vocoder.as_mut(), b.voice_frames) {
                    let mut decoded = false;
                    for frame in frames {
                        if let Some(samples) = vocoder.decode(&frame.bits) {
                            let samples: Vec<f32> =
                                samples.iter().map(|&s| f32::from(s) / 32768.0).collect();
                            o.call.pcm.extend_from_slice(&samples);
                            live_pcm[key].extend_from_slice(&samples);
                            decoded = true;
                        }
                    }
                    if decoded {
                        o.call.voice_state = VoiceState::Decoded;
                    }
                }
            }
            _ => {
                // Another data burst: PI header and the like stay in the call, whatever
                // marks the slot as free closes it.
                if matches!(b.data_type(), Some(DataType::Idle)) {
                    self.close(key, CallEnd::Lost, None, out);
                    self.encrypted[key] = false;
                    self.data[key] = None;
                    self.mbc[key] = None;
                } else if let Some(o) = &mut self.open[key] {
                    o.last_s = t;
                }
            }
        }
    }

    /// End of stream: the open calls come out.
    pub fn finish(&mut self, out: &mut Vec<Event>) {
        for key in 0..3 {
            self.close(key, CallEnd::StreamEnd, None, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::emb::Emb;
    use super::super::lc::FLCO_GROUP_VOICE;
    use super::super::slot_type::SlotType;
    use super::super::voice::{VOICE_FRAME_SAMPLES, VoiceFrame};
    use super::*;

    struct TestVocoder;

    impl Vocoder for TestVocoder {
        fn decode(&mut self, _frame: &[u8; 49]) -> Option<[i16; VOICE_FRAME_SAMPLES]> {
            Some([100; VOICE_FRAME_SAMPLES])
        }
    }

    fn voice_burst(pi: bool) -> Burst {
        Burst {
            at: 0,
            station: Station::Ms,
            voice: true,
            slot_type: None,
            sync_errors: 0,
            inverted: false,
            offset: 0.0,
            deviation: 0.0,
            synced: false,
            slot: Some(0),
            voice_index: Some(1),
            cach: None,
            emb: Some(Emb {
                color_code: 1,
                pi,
                lcss: 1,
                corrected: 0,
            }),
            embedded_lc: None,
            content: Content::None,
            content_corrected: 0,
            voice_bits: None,
            voice_frames: Some(
                [VoiceFrame {
                    bits: [0; 49],
                    corrected: 0,
                }; 3],
            ),
        }
    }

    fn close_one(tracker: &mut CallTracker) -> Call {
        let mut out = Vec::new();
        tracker.push(
            &Received {
                at_s: 0.0,
                burst: voice_burst(false),
            },
            &mut out,
        );
        tracker.finish(&mut out);
        let mut calls = out.into_iter().filter_map(|e| match e {
            Event::Call(c) => Some(c),
            _ => None,
        });
        calls.next().expect("a call")
    }

    #[test]
    fn default_build_leaves_call_audio_as_signalling_only() {
        let mut tracker = CallTracker::default();
        let call = close_one(&mut tracker);
        assert_eq!(call.voice_state, VoiceState::CodecNotEnabled);
        assert!(call.pcm.is_empty());
    }

    #[test]
    fn vocoder_pcm_is_buffered_per_call_and_encrypted_frames_are_excluded() {
        let mut tracker = CallTracker::default();
        tracker.set_vocoder(Some(Box::new(TestVocoder)));
        let call = close_one(&mut tracker);
        assert_eq!(call.voice_state, VoiceState::Decoded);
        assert_eq!(call.pcm.len(), 3 * VOICE_FRAME_SAMPLES);
        assert!(call.pcm.iter().all(|&s| s == 100.0 / 32768.0));

        let mut tracker = CallTracker::default();
        tracker.set_vocoder(Some(Box::new(TestVocoder)));
        let mut out = Vec::new();
        tracker.push(
            &Received {
                at_s: 0.0,
                burst: voice_burst(true),
            },
            &mut out,
        );
        tracker.finish(&mut out);
        let call = out.into_iter().find_map(|e| match e {
            Event::Call(c) => Some(c),
            _ => None,
        });
        let call = call.expect("a call");
        assert!(call.pi);
        assert_eq!(call.voice_state, VoiceState::Encrypted);
        assert!(call.pcm.is_empty());
    }

    #[test]
    fn live_pcm_is_kept_separate_per_timeslot() {
        let mut tracker = CallTracker::default();
        tracker.set_vocoder(Some(Box::new(TestVocoder)));
        let mut out = Vec::new();
        let mut ts1 = voice_burst(false);
        ts1.slot = Some(0);
        let mut ts2 = voice_burst(false);
        ts2.slot = Some(1);
        tracker.push(
            &Received {
                at_s: 0.0,
                burst: ts1,
            },
            &mut out,
        );
        tracker.push(
            &Received {
                at_s: 0.06,
                burst: ts2,
            },
            &mut out,
        );
        let slots = tracker.take_pcm_slots();
        assert_eq!(slots[0].len(), 3 * VOICE_FRAME_SAMPLES);
        assert_eq!(slots[1].len(), 3 * VOICE_FRAME_SAMPLES);
        assert!(slots[2].is_empty());

        let mut ts1 = voice_burst(false);
        ts1.slot = Some(0);
        let mut ts2 = voice_burst(false);
        ts2.slot = Some(1);
        tracker.push(
            &Received {
                at_s: 0.12,
                burst: ts1,
            },
            &mut out,
        );
        tracker.push(
            &Received {
                at_s: 0.18,
                burst: ts2,
            },
            &mut out,
        );
        assert_eq!(tracker.take_pcm_timeslot(1).len(), 3 * VOICE_FRAME_SAMPLES);
        assert_eq!(tracker.take_pcm_timeslot(2).len(), 3 * VOICE_FRAME_SAMPLES);
        assert!(tracker.take_pcm_timeslot(1).is_empty());
    }

    #[test]
    fn talker_alias_blocks_do_not_split_or_encrypt_a_voice_call() {
        let mut tracker = CallTracker::default();
        tracker.set_vocoder(Some(Box::new(TestVocoder)));
        let mut out = Vec::new();
        let mut first = voice_burst(false);
        first.embedded_lc = Some(Lc {
            protect: false,
            flco: FLCO_GROUP_VOICE,
            fid: 0,
            options: 0,
            dst: 222,
            src: 2233191,
        });
        tracker.push(
            &Received {
                at_s: 0.0,
                burst: first,
            },
            &mut out,
        );
        // A talker-alias block arrives in the embedded signalling container with a
        // non-voice FLCO and the encrypted bit set by the text bytes.
        let mut alias = voice_burst(false);
        alias.embedded_lc = Some(Lc {
            protect: true,
            flco: 4,
            fid: 0,
            options: 0x40,
            dst: 4805939,
            src: 4672834,
        });
        tracker.push(
            &Received {
                at_s: 0.24,
                burst: alias,
            },
            &mut out,
        );
        // Audio is available live, before the call closes.
        assert_eq!(tracker.take_pcm().len(), 6 * VOICE_FRAME_SAMPLES);
        tracker.finish(&mut out);
        let calls: Vec<Call> = out
            .into_iter()
            .filter_map(|e| match e {
                Event::Call(c) => Some(c),
                _ => None,
            })
            .collect();
        assert_eq!(calls.len(), 1);
        assert_eq!(calls[0].voice_state, VoiceState::Decoded);
        assert_eq!(calls[0].pcm.len(), 6 * VOICE_FRAME_SAMPLES);
        assert_eq!(calls[0].lc.map(|l| l.dst), Some(222));
    }

    fn tokens(t: &[&str]) -> Vec<String> {
        t.iter().map(|s| s.to_string()).collect()
    }

    fn level_to_dibit(level: i8) -> u8 {
        match level {
            3 => 1,
            1 => 0,
            -1 => 2,
            -3 => 3,
            other => panic!("unexpected level {other}"),
        }
    }

    fn data_transmission(t: &[&str]) -> heterodyne_sim::DmrTx {
        heterodyne_sim::dmr_transmission(
            "ms",
            1,
            &tokens(t),
            &[],
            &heterodyne_sim::DmrOptions::default(),
        )
        .expect("transmission")
    }

    fn decode_data_bursts(tx: &heterodyne_sim::DmrTx) -> Vec<(Content, Vec<u8>)> {
        let mut out = Vec::new();
        for (index, truth) in tx.bursts.iter().enumerate() {
            if truth.voice {
                continue;
            }
            let start = truth.sync_end_s as usize - 78;
            let mut dibits = Vec::with_capacity(132);
            for level in &tx.levels[start..start + 132] {
                dibits.push(level_to_dibit(level.expect("burst level")));
            }
            let (content, corrected) =
                super::super::link::data_content(&dibits, DataType::from_bits(truth.data_type));
            assert_eq!(corrected, 0, "burst {index}");
            let expected = truth.content.clone().unwrap_or_default();
            match &content {
                Content::PiHeader(h) => assert_eq!(h.to_bytes().as_slice(), expected.as_slice()),
                Content::DataHeader(h) => assert_eq!(h.to_bytes().as_slice(), expected.as_slice()),
                Content::Usbd(u) => assert_eq!(u.to_bytes().as_slice(), expected.as_slice()),
                Content::MbcContinuation(m) => {
                    assert_eq!(m.to_bytes().as_slice(), expected.as_slice())
                }
                Content::DataBlock(block) => assert_eq!(block.raw.as_slice(), expected.as_slice()),
                Content::Csbk(c) => assert_eq!(c.to_bytes().as_slice(), expected.as_slice()),
                Content::VoiceHeader(lc) | Content::Terminator(lc) => {
                    assert_eq!(lc.to_bytes().as_slice(), expected.as_slice())
                }
                Content::None | Content::Failed => {
                    panic!("burst {index} not decoded: {content:?}")
                }
            }
            out.push((content, expected));
        }
        out
    }

    fn tracker_events(tx: &heterodyne_sim::DmrTx) -> Vec<Event> {
        let mut tracker = CallTracker::default();
        let mut out = Vec::new();
        for (index, truth) in tx.bursts.iter().enumerate() {
            if truth.voice {
                continue;
            }
            let start = truth.sync_end_s as usize - 78;
            let mut dibits = Vec::with_capacity(132);
            for level in &tx.levels[start..start + 132] {
                dibits.push(level_to_dibit(level.expect("burst level")));
            }
            let data_type = DataType::from_bits(truth.data_type);
            let (content, corrected) = super::super::link::data_content(&dibits, data_type);
            let burst = Burst {
                at: 0,
                station: Station::Ms,
                voice: false,
                slot_type: Some(SlotType {
                    color_code: truth.color_code,
                    data_type,
                    corrected: 0,
                }),
                sync_errors: 0,
                inverted: false,
                offset: 0.0,
                deviation: 0.0,
                synced: true,
                slot: Some(0),
                voice_index: None,
                cach: None,
                emb: None,
                embedded_lc: None,
                content,
                content_corrected: corrected,
                voice_bits: None,
                voice_frames: None,
            };
            tracker.push(
                &Received {
                    at_s: index as f64 * 0.06,
                    burst,
                },
                &mut out,
            );
        }
        tracker.finish(&mut out);
        out
    }

    #[test]
    fn c1_simulator_data_bursts_decode_to_their_truth() {
        let tx = data_transmission(&[
            "usbd=loc",
            "mbch",
            "mbcc",
            "r12",
            "r34",
            "r1",
            "data=udt,iso8,HELLO",
            "data=unconfirmed,r12,hex:0102030405060708090a0b0c0d0e0f1011121314",
            "data=confirmed,r34,hex:0a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425",
            "data=confirmed,r1,hex:0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f30313233343536",
            "data=udt,nmea",
            "data=udt,lrrp",
            "pi",
        ]);
        let decoded = decode_data_bursts(&tx);
        assert_eq!(decoded.len(), tx.bursts.len());
        let events = tracker_events(&tx);
        assert!(
            events
                .iter()
                .any(|e| matches!(e, Event::Mbc(m) if m.crc_ok))
        );
        assert!(
            events
                .iter()
                .any(|e| matches!(e, Event::Data(DataEvent::Telemetry(_))))
        );
    }

    #[test]
    fn c2_udt_text_location_lrrp_and_encryption_suppression() {
        let tx = data_transmission(&[
            "data=udt,iso8,HELLO,100,22",
            "data=udt,iso7,HELLO",
            "data=udt,utf16be,HI",
            "data=udt,nmea",
            "data=udt,lrrp",
            "data=udt,iso8,SECRET,x",
            "pi",
            "data=udt,iso8,HIDDEN",
        ]);
        let events = tracker_events(&tx);
        let sms: Vec<&SmsMessage> = events
            .iter()
            .filter_map(|e| match e {
                Event::Data(DataEvent::Sms(m)) => Some(m),
                _ => None,
            })
            .collect();
        let texts: Vec<&str> = sms.iter().map(|m| m.text.as_str()).collect();
        assert_eq!(texts, ["HELLO", "HELLO", "HI"]);
        assert!(sms.iter().all(|m| m.src == 22 && m.dst == 100));
        assert!(sms.iter().any(|m| m.encoding == "ISO-8"));
        assert!(sms.iter().any(|m| m.encoding == "ISO-7"));
        assert!(sms.iter().any(|m| m.encoding == "UTF-16BE"));
        assert!(!texts.contains(&"SECRET"));
        assert!(!texts.contains(&"HIDDEN"));

        let packets: Vec<&DataPacket> = events
            .iter()
            .filter_map(|e| match e {
                Event::Data(DataEvent::Data(p)) => Some(p),
                _ => None,
            })
            .collect();
        assert!(packets.iter().all(|p| p.text.as_deref() != Some("SECRET")));
        assert!(packets.iter().all(|p| p.text.as_deref() != Some("HIDDEN")));
        assert!(
            packets
                .iter()
                .any(|p| p.kind == PacketKind::Udt && p.text.as_deref() == Some("HELLO"))
        );

        let locations: Vec<&LocationReport> = events
            .iter()
            .filter_map(|e| match e {
                Event::Data(DataEvent::Location(l)) => Some(l),
                _ => None,
            })
            .collect();
        let nmea = locations
            .iter()
            .find(|l| l.source == LocationSource::Nmea)
            .expect("NMEA location");
        assert!((nmea.latitude - 48.1173).abs() < 0.001);
        assert!((nmea.longitude - 11.5167).abs() < 0.001);
        let lrrp = locations
            .iter()
            .find(|l| l.source == LocationSource::Lrrp)
            .expect("LRRP location");
        assert!((lrrp.latitude - 45.0).abs() < 0.0001);
        assert!((lrrp.longitude - 9.0).abs() < 0.0001);
        assert!(events.iter().any(
            |e| matches!(e, Event::Data(DataEvent::Lrrp(l)) if (l.latitude - 45.0).abs() < 0.0001)
        ));
    }

    #[test]
    fn c2_confirmed_and_unconfirmed_rate_blocks_reassemble_packets() {
        let tx = data_transmission(&[
            "data=unconfirmed,r12,hex:0102030405060708090a0b0c0d0e0f101112131415161718",
            "data=unconfirmed,r34,hex:0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425",
            "data=unconfirmed,r1,hex:0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f303132333435363738393a3b3c3d3e3f40",
            "data=confirmed,r12,hex:0102030405060708090a0b0c0d0e0f101112131415161718",
            "data=confirmed,r34,hex:0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425",
            "data=confirmed,r1,hex:0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f303132333435363738393a3b3c3d3e3f40",
        ]);
        let events = tracker_events(&tx);
        let packets: Vec<&DataPacket> = events
            .iter()
            .filter_map(|e| match e {
                Event::Data(DataEvent::Data(p)) => Some(p),
                _ => None,
            })
            .collect();
        assert_eq!(packets.len(), 6);
        let expected = [
            (PacketKind::Unconfirmed, 24usize),
            (PacketKind::Unconfirmed, 37),
            (PacketKind::Unconfirmed, 64),
            (PacketKind::Confirmed, 24),
            (PacketKind::Confirmed, 37),
            (PacketKind::Confirmed, 64),
        ];
        for (packet, (kind, len)) in packets.iter().zip(expected) {
            assert_eq!(packet.kind, kind);
            assert_eq!(packet.payload.len(), len);
            assert_eq!(packet.payload[0], 1);
            assert_eq!(packet.payload[len - 1], len as u8);
        }
        assert_eq!(packets[0].blocks, 3);
        assert_eq!(packets[1].blocks, 3);
        assert_eq!(packets[2].blocks, 3);
        assert_eq!(packets[3].blocks, 3);
        assert_eq!(packets[4].blocks, 3);
        assert_eq!(packets[5].blocks, 4);
    }

    #[test]
    fn proprietary_packet_keeps_mfid_and_does_not_invent_addresses() {
        let header = DataHeader {
            format: DataFormat::Proprietary,
            group: false,
            response_requested: false,
            sap: 4,
            pad_octet_count: 0,
            dst: 0,
            src: 0,
            fmf: false,
            blocks: 0,
            ns: None,
            resync: false,
            fsn: 0,
            udt_format: None,
            emergency: false,
            appended_blocks: 0,
            pad_nibbles: 0,
            protect: false,
            opcode: None,
            defined_data: None,
            response_class: None,
            response_type: None,
            response_status: None,
            source_port: None,
            destination_port: None,
            sarq: false,
            status_precoded: None,
            mfid: Some(0x68),
            manufacturer_data: Some([0x51, 0x02, 0x00, 0x00, 0x4B, 0x60]),
        };
        let mut out = Vec::new();
        emit_packet(
            &voice_burst(false),
            1.0,
            &header,
            PacketKind::Proprietary,
            header.manufacturer_data.unwrap().to_vec(),
            5,
            &mut out,
        );
        let packet = out
            .iter()
            .find_map(|event| match event {
                Event::Data(DataEvent::Data(packet)) => Some(packet),
                _ => None,
            })
            .expect("proprietary packet");
        assert_eq!(packet.kind, PacketKind::Proprietary);
        assert_eq!(packet.mfid, Some(0x68));
        assert_eq!((packet.dst, packet.src), (0, 0));
        assert_eq!(packet.payload, [0x51, 0x02, 0x00, 0x00, 0x4B, 0x60]);
        assert_eq!(packet.corrected, 5);
    }

    #[test]
    fn c2_usbd_telemetry_and_gps_location() {
        let tx = data_transmission(&["usbd=loc", "usbd=9,hex:010203040506070800"]);
        let events = tracker_events(&tx);
        let telemetry: Vec<&TelemetryReport> = events
            .iter()
            .filter_map(|e| match e {
                Event::Data(DataEvent::Telemetry(t)) => Some(t),
                _ => None,
            })
            .collect();
        assert_eq!(telemetry.len(), 2);
        assert_eq!(telemetry[0].service_type, 0);
        assert_eq!(telemetry[1].service_type, 9);
        let location = events.iter().find_map(|e| match e {
            Event::Data(DataEvent::Location(l)) if l.source == LocationSource::Gps => Some(l),
            _ => None,
        });
        let location = location.expect("GPS location from USBD");
        assert!((location.latitude - 45.0).abs() < 0.0001);
        assert!((location.longitude - 9.0).abs() < 0.0001);
    }
}
