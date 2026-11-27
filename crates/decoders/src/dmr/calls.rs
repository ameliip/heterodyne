//! Level 2 events: a voice call (from the header or the embedded LC to the terminator),
//! a CSBK, a repeater Short LC.

use super::cach::ShortLc;
use super::csbk::Csbk;
use super::decoder::Burst;
use super::lc::{FLCO_TERMINATOR_DATA, Lc};
use super::link::Content;
use super::receiver::Received;
use super::slot_type::DataType;
use super::sync::Station;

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

/// A level 2 event.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    Call(Call),
    Csbk(CsbkEvent),
    ShortLc { at_s: f64, slc: ShortLc },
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
}

fn same_talk(a: &Lc, b: &Lc) -> bool {
    a.flco == b.flco && a.dst == b.dst && a.src == b.src
}

impl CallTracker {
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
        if let Content::Csbk(c) = &b.content {
            out.push(Event::Csbk(CsbkEvent {
                at_s: t,
                slot: b.slot,
                station: b.station,
                color_code: b.color_code(),
                csbk: *c,
                corrected: b.content_corrected,
            }));
            // A CSBK in the slot closes a voice call open there.
            self.close(Self::key(b.slot), CallEnd::Lost, None, out);
            return;
        }
        let key = Self::key(b.slot);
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
                })),
            },
            _ if b.voice => {
                if let (Some(lc), Some(o)) = (&b.embedded_lc, &self.open[key])
                    && o.call.lc.as_ref().is_some_and(|l| !same_talk(l, lc))
                {
                    self.close(key, CallEnd::Replaced, Some(t), out);
                }
                if self.open[key].is_none() {
                    self.open_call(key, b, t, None);
                }
                let o = self.open[key].as_mut().expect("open");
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
                    && let Some(lc) = b.embedded_lc
                {
                    o.call.lc = Some(lc);
                    o.call.lc_source = Some(LcSource::Embedded);
                }
            }
            _ => {
                // Another data burst: PI header and the like stay in the call, whatever
                // marks the slot as free closes it.
                if matches!(b.data_type(), Some(DataType::Idle)) {
                    self.close(key, CallEnd::Lost, None, out);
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
