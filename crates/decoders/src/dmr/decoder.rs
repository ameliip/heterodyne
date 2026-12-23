//! From symbols to bursts: sync search, polarity, slot type, CACH and contents; the B-F
//! voice bursts of a superframe (without sync) are read from the EMB at the expected time.

use heterodyne_dsp::modem::four_level;

use super::cach::{Cach, ShortLc, ShortLcAssembler, decode_cach};
use super::csbk::{CsbkCrcError, format_csbk_crc_failure};
use super::emb::{Emb, decode_emb, decode_emb_expected, fragment};
use super::lc::Lc;
use super::link::{
    BURST_SYMBOLS, CACH_SYMBOLS, Content, FRAME_SYMBOLS, data_content, data_content_with_masks,
    dibits,
};
use super::slot_type::{DataType, SlotType};
use super::sync::{SYNC_SYMBOLS, Station, SyncMatch, find_sync, level_dibit};
use super::voice::{self, VOICE_BITS, VOICE_FRAMES, VoiceFrame};

/// Slot type symbols on each side of the sync (10 bits).
const SLOT_TYPE_SYMBOLS: usize = 5;
/// Symbols remembered (3.4 s): enough to re-read the B-F voice bursts that arrived while the
/// polarity was not decided yet (usually within two superframes, 3456 symbols).
const HISTORY: usize = 16_384;
/// Symbols between two bursts of the same slot (30 ms of burst and 30 ms of the other slot or
/// of silence).
const SLOT_PERIOD: u64 = 288;
/// Symbols from one frame of a repeater to the next.
const FRAME_PERIOD: u64 = 144;
/// Sync-less frames of a repeater after which the CACH is no longer read.
const GRID_FRAMES: u32 = 40;
/// Voice bursts in a row without EMB or sync after which the slot is no longer followed.
const MAX_MISSES: u8 = 3;
/// Maximum errors (out of 24 symbols) to recognise the voice sync without looking for it.
const MAX_BLIND_SYNC_ERRORS: u32 = 5;
/// Symbols without syncs after which the modem goes back to tracking the levels on its own:
/// two voice superframes (a superframe has a single sync every 360 ms, 1728 symbols).
const HOLD_SYMBOLS: u64 = 2 * 1728 + 64;
/// Points of a burst for the polarity in which it would be data: a slot type that checks out
/// is strong evidence (a voice burst read as data makes it check out once in 20), one that
/// does not is weak (with a weak signal even real data get the slot type wrong).
const VOTE_PASS: i32 = 4;
const VOTE_FAIL: i32 = -1;
/// Extra points if the content too (LC with Reed-Solomon, CSBK with CRC) checks out: it is
/// not chance, and one burst alone is enough to decide the polarity.
const VOTE_CONTENT: i32 = 8;
/// Points for the polarity in which a burst with sync would be voice (A), if 288 symbols
/// later there is the EMB of a B burst: without errors ([`VOTE_EMB_CLEAN`], a random word is
/// so once in a thousand) or with one bit corrected ([`VOTE_EMB`], once in sixty); if there
/// is none, nothing. Thus a call without a header decides the polarity at the first B burst,
/// instead of after eight superframes.
const VOTE_EMB_CLEAN: i32 = 8;
const VOTE_EMB: i32 = 4;
/// Score lead with which a polarity is chosen (or changed) automatically: two right slot
/// types, or eight voice bursts in a row.
const POLARITY_MARGIN: i32 = 8;
/// Bursts kept waiting for the polarity choice; beyond that the normal polarity is chosen.
const MAX_PENDING: usize = 256;

/// How to choose the symbol polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Polarity {
    /// From the slot types: with the wrong polarity the voice bursts read as data and their
    /// slot type almost never checks out.
    #[default]
    Auto,
    Normal,
    Inverted,
}

/// A burst.
#[derive(Debug, Clone, PartialEq)]
pub struct Burst {
    /// Time reference passed to [`DmrDecoder::push`] with the last symbol of the sync (or of
    /// where it would be, for the bursts without one).
    pub at: u64,
    pub station: Station,
    pub voice: bool,
    /// Data bursts only; `None` if the Golay check fails.
    pub slot_type: Option<SlotType>,
    /// Sync symbols out of level.
    pub sync_errors: u32,
    /// Polarity with which the burst was read.
    pub inverted: bool,
    /// Offset and deviation of the outer levels measured on the sync (see
    /// [`DmrDecoder::set_measure`]).
    pub offset: f32,
    pub deviation: f32,
    /// The burst has a sync found; the B-F voice bursts do not.
    pub synced: bool,
    /// Time slot (0 = slot 1, 1 = slot 2): from the CACH for a repeater, from the sync in
    /// direct mode; `None` for a terminal talking to a repeater or if unknown.
    pub slot: Option<u8>,
    /// Position in the voice superframe (0 = A, with the sync, 5 = F).
    pub voice_index: Option<u8>,
    /// CACH that precedes the burst (repeaters only, synced bursts only).
    pub cach: Option<Cach>,
    /// EMB of the B-F bursts.
    pub emb: Option<Emb>,
    /// Embedded LC completed by this burst (the E burst).
    pub embedded_lc: Option<Lc>,
    /// Content of the data bursts.
    pub content: Content,
    /// Bits corrected by the content codes.
    pub content_corrected: u32,
    /// Voice bursts only: the 216 voice bits around sync/EMB, before de-interleaving.
    pub voice_bits: Option<[u8; VOICE_BITS]>,
    /// Voice bursts only: the three AMBE+2 49-bit frames of the burst.
    pub voice_frames: Option<[VoiceFrame; VOICE_FRAMES]>,
}

impl Burst {
    /// Color code of the burst, from the slot type or from the EMB.
    pub fn color_code(&self) -> Option<u8> {
        self.slot_type
            .as_ref()
            .map(|s| s.color_code)
            .or(self.emb.as_ref().map(|e| e.color_code))
    }

    /// Data type, for the data bursts.
    pub fn data_type(&self) -> Option<DataType> {
        self.slot_type.as_ref().map(|s| s.data_type)
    }
}

/// Decoder counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    pub symbols: u64,
    pub voice: u64,
    pub data: u64,
    /// Data bursts whose slot type does not check out.
    pub bad_slot_type: u64,
    /// Bits corrected in the slot types read.
    pub corrected: u64,
    /// B-F voice bursts read from the EMB, and voice burst slots where nothing was found.
    pub voice_tracked: u64,
    pub voice_missed: u64,
    /// LC and CSBK (header, terminator, CSBK) read and the ones that do not check out.
    pub content_ok: u64,
    pub content_bad: u64,
    /// Complete Short LCs.
    pub short_lc: u64,
    /// Complete embedded LCs.
    pub embedded_lc: u64,
    /// Synced bursts recovered by re-reading the symbols before the first sync of a
    /// transmission (see [`DmrDecoder::lookback`]).
    pub recovered: u64,
    /// Voice frames decoded and bits corrected by their Golay codes.
    pub voice_frames: u64,
    pub voice_corrected: u64,
    /// Voice frames in bursts whose EMB marks the call as encrypted (PI).
    pub voice_encrypted: u64,
}

/// Diagnostics produced by CSBK content decoding, to be forwarded to the UI/log.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CsbkDiagnostic {
    CrcFailure {
        bytes: [u8; 10],
        stored_crc: u16,
        calculated_crc: u16,
        xor_mask: u16,
    },
    MaskLearned {
        mask: u16,
    },
}

/// A sync whose following symbols are awaited (up to the end of the burst).
struct Candidate {
    found: SyncMatch,
    /// Centre and deviation of the levels measured on the sync.
    mid: f32,
    half: f32,
    at: u64,
    /// Absolute index of the last symbol of the burst.
    end: u64,
    offset: f32,
    deviation: f32,
}

/// A synced burst, waiting for the polarity to be decided.
struct Pending {
    burst: Burst,
    /// Raw symbols of CACH and burst.
    raw: Vec<f32>,
    mid: f32,
    half: f32,
    end: u64,
}

/// Polarity evidence pending: the B burst that follows (if any) a possible A burst.
struct Probe {
    /// Absolute index of the last symbol of the A burst.
    end: u64,
    /// Polarity in which the burst would be voice.
    inverted_if_voice: bool,
}

/// Sync family: the repeater, terminal and direct mode slots are not mixed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Class {
    Bs,
    Ms,
    Dm,
}

impl Class {
    fn of(station: Station) -> Class {
        match station {
            Station::Bs => Class::Bs,
            Station::Ms => Class::Ms,
            Station::Dm1 | Station::Dm2 => Class::Dm,
        }
    }
}

/// A slot with a voice call in progress, whose bursts are awaited.
#[derive(Clone)]
struct Track {
    station: Station,
    class: Class,
    slot: u8,
    /// Absolute index of the last symbol of the next burst.
    end: u64,
    /// Position of the next burst in the superframe (0 = A).
    index: u8,
    color_code: Option<u8>,
    mid: f32,
    half: f32,
    offset: f32,
    deviation: f32,
    misses: u8,
    fragments: [[u8; 32]; 4],
    have: u8,
}

/// The frame rhythm of a repeater: one CACH every 144 symbols.
struct Grid {
    mid: f32,
    half: f32,
    /// Last symbol of the most recent frame already read.
    end: u64,
    /// Slot of the burst of that frame.
    slot: Option<u8>,
    /// Frames read since the last sync.
    idle: u32,
}

/// DMR burst decoder: receives the modem symbols and delivers the bursts.
///
/// The symbols may be in any unit, even without normalisation (for example in Hz): the
/// levels are measured on every sync, and with those the surrounding symbols are read.
///
/// After a sync it asks the modem to re-measure the levels on the 24 symbols
/// ([`DmrDecoder::take_training`]) and to keep them steady ([`DmrDecoder::hold`]), because
/// the average of four-level data would shift them. The voice and data syncs are the
/// inverse of each other, so the burst type depends on the polarity; in automatic mode the
/// bursts stay pending until the polarity is decided.
///
/// A burst comes out 54 symbols after the end of the sync, when complete. After a voice
/// burst with sync (A) or a voice header the decoder follows the slot: the B-F bursts,
/// without sync, are read at the expected times (every 288 symbols) and accepted if the EMB
/// checks out.
pub struct DmrDecoder {
    polarity: Polarity,
    history: Vec<f32>,
    ats: Vec<u64>,
    count: u64,
    candidate: Option<Candidate>,
    training: Option<u64>,
    since_sync: u64,
    /// Score of the two polarities ([`VOTE_PASS`] for a slot type that checks out,
    /// [`VOTE_FAIL`] for one that does not), in the polarity in which that burst would be
    /// data.
    score_normal: i32,
    score_inverted: i32,
    decided: Option<bool>,
    pending: Vec<Pending>,
    probes: Vec<Probe>,
    /// Absolute indices of the last symbol of the most recent synced bursts.
    sync_ends: Vec<u64>,
    stats: Stats,
    slc: ShortLcAssembler,
    grid: Option<Grid>,
    tracks: Vec<Track>,
    /// Last color code seen in a slot type.
    last_color_code: Option<u8>,
    short_lcs: Vec<(u64, ShortLc)>,
    /// Extra CSBK CRC mask from the current system id (C_SYS_Parms), when known.
    csbk_system_mask: Option<u16>,
    /// CSBK CRC mask learned automatically in this session.
    csbk_learned_mask: Option<u16>,
    /// Consecutive CSBK CRC failures with the same XOR mask.
    csbk_fail_mask: Option<u16>,
    csbk_fail_count: u32,
    csbk_diagnostics: Vec<CsbkDiagnostic>,
}

impl DmrDecoder {
    pub fn new(polarity: Polarity) -> Self {
        DmrDecoder {
            polarity,
            history: vec![0.0; HISTORY],
            ats: vec![0; HISTORY],
            count: 0,
            candidate: None,
            training: None,
            since_sync: HOLD_SYMBOLS,
            score_normal: 0,
            score_inverted: 0,
            decided: match polarity {
                Polarity::Auto => None,
                Polarity::Normal => Some(false),
                Polarity::Inverted => Some(true),
            },
            pending: Vec::new(),
            probes: Vec::new(),
            sync_ends: Vec::new(),
            stats: Stats::default(),
            slc: ShortLcAssembler::default(),
            grid: None,
            tracks: Vec::new(),
            last_color_code: None,
            short_lcs: Vec::new(),
            csbk_system_mask: None,
            csbk_learned_mask: None,
            csbk_fail_mask: None,
            csbk_fail_count: 0,
            csbk_diagnostics: Vec::new(),
        }
    }

    /// Supplies the current system id (from C_SYS_Parms) as an extra CSBK CRC mask.
    pub fn set_csbk_system_id(&mut self, system_id: Option<u16>) {
        self.csbk_system_mask = system_id;
    }

    /// The CSBK CRC mask learned automatically in this session, if any.
    pub fn csbk_learned_mask(&self) -> Option<u16> {
        self.csbk_learned_mask
    }

    /// Diagnostics from CSBK CRC failures and mask auto-learning.
    pub fn take_csbk_diagnostics(&mut self) -> Vec<CsbkDiagnostic> {
        std::mem::take(&mut self.csbk_diagnostics)
    }

    fn csbk_extra_masks(&self) -> Vec<u16> {
        let mut masks = Vec::new();
        if let Some(mask) = self.csbk_system_mask {
            masks.push(mask);
        }
        if let Some(mask) = self.csbk_learned_mask {
            masks.push(mask);
        }
        masks
    }

    fn note_csbk_crc_failure(&mut self, error: &CsbkCrcError) -> bool {
        let xor_mask = error.stored_crc ^ error.calculated_crc;
        let line = format_csbk_crc_failure(
            &error.bytes,
            error.stored_crc,
            error.calculated_crc,
            xor_mask,
        );
        eprintln!("DMR CSBK CRC bad: {line}");
        self.csbk_diagnostics.push(CsbkDiagnostic::CrcFailure {
            bytes: error.bytes,
            stored_crc: error.stored_crc,
            calculated_crc: error.calculated_crc,
            xor_mask,
        });
        if self.csbk_fail_mask == Some(xor_mask) {
            self.csbk_fail_count = self.csbk_fail_count.saturating_add(1);
        } else {
            self.csbk_fail_mask = Some(xor_mask);
            self.csbk_fail_count = 1;
        }
        if self.csbk_learned_mask.is_none() && self.csbk_fail_count >= 5 {
            self.csbk_learned_mask = Some(xor_mask);
            self.csbk_diagnostics
                .push(CsbkDiagnostic::MaskLearned { mask: xor_mask });
            eprintln!("Learned CSBK CRC mask: 0x{xor_mask:04X}");
            return true;
        }
        false
    }

    fn note_csbk_crc_success(&mut self) {
        self.csbk_fail_mask = None;
        self.csbk_fail_count = 0;
    }

    /// Accepts a symbol; `at` is a time reference from the caller (for example the sample
    /// number), reported in the bursts. The decided bursts go to `out`.
    pub fn push(&mut self, symbol: f32, at: u64, out: &mut Vec<Burst>) {
        let start = out.len();
        self.push_symbol(symbol, at, out);
        if out.len() > start + 1 {
            out[start..].sort_by_key(|b| b.at);
        }
    }

    /// Short LCs completed from the CACHs, with the time reference of the burst: to be taken
    /// after every symbol (or in blocks).
    pub fn take_short_lcs(&mut self) -> Vec<(u64, ShortLc)> {
        std::mem::take(&mut self.short_lcs)
    }

    fn push_symbol(&mut self, symbol: f32, at: u64, out: &mut Vec<Burst>) {
        let p = self.count;
        self.history[p as usize % HISTORY] = symbol;
        self.ats[p as usize % HISTORY] = at;
        self.count += 1;
        self.stats.symbols += 1;
        self.since_sync = self.since_sync.saturating_add(1);
        if !self.probes.is_empty() {
            self.check_probes(out);
        }

        if let Some(c) = &self.candidate {
            if p == c.end {
                let c = self.candidate.take().expect("there");
                self.finish_candidate(c, out);
                self.service(out);
            }
            return;
        }
        self.service(out);
        if self.count < (SYNC_SYMBOLS + SLOT_TYPE_SYMBOLS) as u64 {
            return;
        }
        let mut window = [0.0f32; SYNC_SYMBOLS];
        for (k, w) in window.iter_mut().enumerate() {
            *w = self.recent(SYNC_SYMBOLS - 1 - k);
        }
        let Some(found) = find_sync(&window) else {
            return;
        };
        // The levels are measured on the sync itself: the modem is trained only now.
        let (mid, half) = (
            (found.high + found.low) / 2.0,
            (found.high - found.low) / 2.0,
        );
        let mut pattern = 0u64;
        let signs = super::sync::sync_signs(found.station.data_sync());
        for (k, s) in signs.iter().rev().enumerate() {
            let high = (*s > 0.0) == found.data_sign;
            pattern |= u64::from(high) << k;
        }
        self.training = Some(pattern);
        self.since_sync = 0;
        self.note_sync_end(p + 54);
        // The burst ends 54 symbols after the sync (and all of it must be there first).
        self.candidate = Some(Candidate {
            found,
            mid,
            half,
            at,
            end: p + 54,
            offset: 0.0,
            deviation: 0.0,
        });
    }

    /// Symbol `k` places before the last one (0 = the last).
    fn recent(&self, k: usize) -> f32 {
        self.history[(self.count as usize - 1 - k) % HISTORY]
    }

    /// Symbol with absolute index `p`.
    fn sym(&self, p: u64) -> f32 {
        self.history[p as usize % HISTORY]
    }

    /// Raw symbols of the frame (CACH and burst) that ends with absolute index `end`, if they
    /// are all still there.
    fn window(&self, end: u64) -> Option<Vec<f32>> {
        let first = end as i64 - (FRAME_SYMBOLS as i64 - 1);
        (end < self.count && self.count as i64 - first <= HISTORY as i64).then(|| {
            (first..=end as i64)
                .map(|p| if p < 0 { 0.0 } else { self.sym(p as u64) })
                .collect()
        })
    }

    /// Sequence with which to re-measure the modem levels on the last 24 symbols, as soon as
    /// a sync is found (bit `k` = symbol `k` places before the last one, 1 for high
    /// frequency), to be passed to `Fsk4Receiver::train`.
    pub fn take_training(&mut self) -> Option<u64> {
        self.training.take()
    }

    /// Replaces the most recent symbols with those re-read by the receiver with the right
    /// clock (`values[j]` = symbol `j` places before the last one; `None` keeps what is
    /// there), as soon as a sync is found, and re-measures the levels of the current burst on
    /// them.
    pub fn retime(&mut self, values: &[Option<f32>]) {
        let Some(c) = &self.candidate else {
            return;
        };
        // They are accepted only if the re-read sync is the same and not worse.
        let mut window = [0.0f32; SYNC_SYMBOLS];
        for (k, w) in window.iter_mut().enumerate() {
            let j = SYNC_SYMBOLS - 1 - k;
            *w = values.get(j).copied().flatten().unwrap_or(self.recent(j));
        }
        let Some(found) = find_sync(&window) else {
            return;
        };
        if found.station != c.found.station
            || found.data_sign != c.found.data_sign
            || found.errors > c.found.errors
        {
            return;
        }
        for (j, v) in values.iter().enumerate() {
            if let Some(v) = v
                && (j as u64) < self.count
            {
                let p = self.count - 1 - j as u64;
                self.history[p as usize % HISTORY] = *v;
            }
        }
        let (mid, half) = (
            (found.high + found.low) / 2.0,
            (found.high - found.low) / 2.0,
        );
        if let Some(c) = &mut self.candidate {
            c.found = found;
            c.mid = mid;
            c.half = half;
        }
    }

    /// Levels measured by the modem after training, reported in the current burst.
    pub fn set_measure(&mut self, offset: f32, deviation: f32) {
        if let Some(c) = &mut self.candidate {
            c.offset = offset;
            c.deviation = deviation;
        }
    }

    /// Stops holding the modem levels steady until the next sync: the signal disappeared for
    /// a while.
    pub fn release_hold(&mut self) {
        self.since_sync = HOLD_SYMBOLS;
    }

    /// Whether the modem must hold the levels steady: after a sync, as long as they arrive.
    pub fn hold(&self) -> bool {
        self.since_sync < HOLD_SYMBOLS
    }

    fn note_sync_end(&mut self, end: u64) {
        if self.sync_ends.len() >= 8 {
            self.sync_ends.remove(0);
        }
        self.sync_ends.push(end);
    }

    /// Whether it is worth looking for a sync lost `offset` symbols before the one just found
    /// (a frame, 144, or a slot, 288): there was no synced burst there.
    pub fn wants_lookback(&self, offset: u64) -> bool {
        let Some(c) = &self.candidate else {
            return false;
        };
        let Some(end) = c.end.checked_sub(offset) else {
            return false;
        };
        end >= FRAME_SYMBOLS as u64
            && self.count.saturating_sub(end) + FRAME_SYMBOLS as u64 <= HISTORY as u64
            && !self.sync_ends.iter().any(|e| e.abs_diff(end) <= 8)
    }

    /// Looks for a sync lost `offset` symbols before the one just found, on the symbols
    /// re-read by the receiver with the right clock (`values`: the whole frame, CACH and
    /// burst, from the oldest): it is the first burst of a transmission, gone by before the
    /// modem locked the clock. Only a sync of the same family with a slot type that checks
    /// out is accepted.
    pub fn lookback(&mut self, offset: u64, values: &[f32], out: &mut Vec<Burst>) {
        if !self.wants_lookback(offset) || values.len() != FRAME_SYMBOLS {
            return;
        }
        let Some(current) = &self.candidate else {
            return;
        };
        let class = Class::of(current.found.station);
        let end = current.end - offset;
        let mut window = [0.0f32; SYNC_SYMBOLS];
        window.copy_from_slice(&values[CACH_SYMBOLS + 54..CACH_SYMBOLS + 78]);
        let Some(found) = find_sync(&window) else {
            return;
        };
        if Class::of(found.station) != class {
            return;
        }
        let (mid, half) = (
            (found.high + found.low) / 2.0,
            (found.high - found.low) / 2.0,
        );
        let word = values[CACH_SYMBOLS + 49..CACH_SYMBOLS + 54]
            .iter()
            .chain(&values[CACH_SYMBOLS + 78..CACH_SYMBOLS + 83])
            .map(|v| slice((v - mid) / half, found.data_sign))
            .fold(0u32, |acc, d| acc << 2 | u32::from(d));
        let inverted_if_data = !found.data_sign;
        if SlotType::decode(word).is_none() || self.decided.is_some_and(|d| d != inverted_if_data) {
            return;
        }
        let c = Candidate {
            found,
            mid,
            half,
            at: self.ats[(end - 54) as usize % HISTORY],
            end,
            offset: current.offset,
            deviation: current.deviation,
        };
        self.note_sync_end(end);
        self.stats.recovered += 1;
        self.finish_candidate_raw(c, values.to_vec(), out);
    }

    fn finish_candidate(&mut self, c: Candidate, out: &mut Vec<Burst>) {
        let Some(raw) = self.window(c.end) else {
            return;
        };
        self.finish_candidate_raw(c, raw, out);
    }

    fn finish_candidate_raw(&mut self, c: Candidate, raw: Vec<f32>, out: &mut Vec<Burst>) {
        let burst = &raw[CACH_SYMBOLS..];
        // Slot type assuming the burst is data: 5 symbols before the sync and 5 after.
        let word = burst[49..54]
            .iter()
            .chain(&burst[78..83])
            .map(|v| slice((v - c.mid) / c.half, c.found.data_sign))
            .fold(0u32, |acc, d| acc << 2 | u32::from(d));
        let slot_type = SlotType::decode(word);
        // In this polarity the burst would be data.
        let inverted_if_data = !c.found.data_sign;
        let mut vote = if slot_type.is_some() {
            VOTE_PASS
        } else {
            VOTE_FAIL
        };
        if let Some(st) = &slot_type
            && !matches!(st.data_type, DataType::Idle | DataType::Reserved(_))
        {
            let d = dibits(burst, c.mid, c.half, inverted_if_data);
            if !matches!(data_content(&d, st.data_type).0, Content::Failed) {
                vote += VOTE_CONTENT;
            }
        }
        self.add_vote(inverted_if_data, vote);
        if self.decided.is_none() {
            self.probes.push(Probe {
                end: c.end,
                inverted_if_voice: !inverted_if_data,
            });
        }
        let burst = Burst {
            at: c.at,
            station: c.found.station,
            voice: false,
            slot_type,
            sync_errors: c.found.errors,
            inverted: inverted_if_data,
            offset: c.offset,
            deviation: c.deviation,
            synced: true,
            slot: None,
            voice_index: None,
            cach: None,
            emb: None,
            embedded_lc: None,
            content: Content::None,
            content_corrected: 0,
            voice_bits: None,
            voice_frames: None,
        };
        self.decide();
        self.pending.push(Pending {
            burst,
            raw,
            mid: c.mid,
            half: c.half,
            end: c.end,
        });
        match self.decided {
            Some(inverted) => self.flush(inverted, out),
            None if self.pending.len() > MAX_PENDING => self.flush(false, out),
            None => {}
        }
    }

    fn add_vote(&mut self, inverted: bool, vote: i32) {
        if inverted {
            self.score_inverted += vote;
        } else {
            self.score_normal += vote;
        }
    }

    /// Chooses (or changes) the polarity automatically, if one of the two leads.
    fn decide(&mut self) {
        if self.polarity == Polarity::Auto {
            let lead = self.score_inverted - self.score_normal;
            if lead >= POLARITY_MARGIN {
                self.decided = Some(true);
            } else if lead <= -POLARITY_MARGIN {
                self.decided = Some(false);
            }
        }
        if self.decided.is_some() {
            self.probes.clear();
        }
    }

    /// Looks at the B bursts after the possible A bursts still without polarity, as soon as
    /// they are there.
    fn check_probes(&mut self, out: &mut Vec<Burst>) {
        let mut i = 0;
        let mut voted = false;
        while i < self.probes.len() {
            let probe = &self.probes[i];
            let end = probe.end + SLOT_PERIOD;
            if self.count < end + 2 {
                i += 1;
                continue;
            }
            let inverted = probe.inverted_if_voice;
            self.probes.remove(i);
            let vote = match self.window(end + 1) {
                Some(wide) => {
                    let (mid, half) = burst_levels(&wide[11..143]).unwrap_or((0.0, 1.0));
                    let best = [10usize, 11, 12]
                        .iter()
                        .filter_map(|start| {
                            let center = &wide[start + 54..start + 78];
                            decode_emb(&dibits(center, mid, half, inverted))
                                .filter(|e| e.corrected <= 1 && emb_plausible(e, 1))
                                .map(|e| e.corrected)
                        })
                        .min();
                    match best {
                        Some(0) => VOTE_EMB_CLEAN,
                        Some(_) => VOTE_EMB,
                        // No evidence: the slot type that does not check out already gives it.
                        None => 0,
                    }
                }
                None => 0,
            };
            self.add_vote(inverted, vote);
            voted = true;
        }
        if voted {
            self.decide();
            if let Some(inverted) = self.decided
                && !self.pending.is_empty()
            {
                self.flush(inverted, out);
            }
        }
    }

    /// Delivers the pending bursts with the chosen polarity, in time order; before each one
    /// it reads the B-F bursts and the CACHs that precede it, as if the polarity had been
    /// decided from the start.
    fn flush(&mut self, inverted: bool, out: &mut Vec<Burst>) {
        let mut pending = std::mem::take(&mut self.pending);
        pending.sort_by_key(|p| p.end);
        for Pending {
            mut burst,
            raw,
            mid,
            half,
            end,
        } in pending
        {
            // In real time the followed slots are read up to where the sync is found,
            // 54 symbols before the end of the burst.
            self.service_until(end.saturating_sub(54), inverted, out);
            // `burst.inverted` is the polarity in which the burst would be data.
            let data = burst.inverted == inverted;
            burst.inverted = inverted;
            if data {
                self.stats.data += 1;
                match &burst.slot_type {
                    Some(st) => self.stats.corrected += u64::from(st.corrected),
                    None => self.stats.bad_slot_type += 1,
                }
            } else {
                burst.voice = true;
                burst.slot_type = None;
                self.stats.voice += 1;
            }
            self.apply(&mut burst, &raw, mid, half, end);
            out.push(burst);
        }
        self.service_until(self.count, inverted, out);
    }

    /// Level 2 of a synced burst, with the polarity decided: CACH and slot, content and
    /// update of the followed slots.
    fn apply(&mut self, b: &mut Burst, raw: &[f32], mid: f32, half: f32, end: u64) {
        let d = dibits(raw, mid, half, b.inverted);
        let class = Class::of(b.station);
        b.slot = match b.station {
            Station::Bs => {
                b.cach = decode_cach(&d[..CACH_SYMBOLS]);
                if let Some(c) = &b.cach
                    && let Some(slc) = self.slc.push(c)
                {
                    self.stats.short_lc += 1;
                    self.short_lcs.push((b.at, slc));
                }
                let predicted = self.grid.as_ref().and_then(|g| {
                    let frames = end.saturating_sub(g.end) / FRAME_PERIOD;
                    g.slot.map(|s| s ^ (frames & 1) as u8)
                });
                let slot = b.cach.map(|c| c.tact.slot).or(predicted);
                self.grid = Some(Grid {
                    mid,
                    half,
                    end,
                    slot,
                    idle: 0,
                });
                slot
            }
            Station::Ms => None,
            Station::Dm1 => Some(0),
            Station::Dm2 => Some(1),
        };
        let frame = &d[CACH_SYMBOLS..];
        if b.voice {
            b.voice_index = Some(0);
            let encrypted = b.emb.as_ref().is_some_and(|e| e.pi);
            let (bits, frames) = self.decode_voice(frame, encrypted);
            b.voice_bits = bits;
            b.voice_frames = frames;
        } else if let Some(st) = &b.slot_type {
            self.last_color_code = Some(st.color_code);
            let extra_masks = self.csbk_extra_masks();
            let (mut content, mut corrected, mut crc_error) =
                data_content_with_masks(frame, st.data_type, &extra_masks);
            if matches!(st.data_type, DataType::Csbk | DataType::MbcHeader) {
                let mut crc_bad = false;
                if let Some(error) = crc_error.take() {
                    crc_bad = true;
                    let learned = self.note_csbk_crc_failure(&error);
                    if learned {
                        let extra_masks = self.csbk_extra_masks();
                        let (retry, retry_corrected, retry_error) =
                            data_content_with_masks(frame, st.data_type, &extra_masks);
                        content = retry;
                        corrected = retry_corrected;
                        if retry_error.is_none() {
                            crc_bad = false;
                        }
                    }
                }
                if matches!(content, Content::Csbk(_)) && !crc_bad {
                    self.note_csbk_crc_success();
                }
            }
            match content {
                Content::None => {}
                Content::Failed => self.stats.content_bad += 1,
                _ => self.stats.content_ok += 1,
            }
            b.content = content;
            b.content_corrected = corrected;
        }
        // Followed slot: the voice with sync (A) or the header opens one, any other data
        // burst closes it.
        let Some(slot) = b.slot.or((class != Class::Bs).then_some(0)) else {
            return;
        };
        let old = self
            .tracks
            .iter()
            .position(|t| t.class == class && t.slot == slot)
            .map(|i| self.tracks.remove(i));
        let (index, color_code) = if b.voice {
            (1, old.and_then(|t| t.color_code).or(self.last_color_code))
        } else if matches!(b.content, Content::VoiceHeader(_)) {
            (0, b.slot_type.as_ref().map(|s| s.color_code))
        } else {
            return;
        };
        self.tracks.push(Track {
            station: b.station,
            class,
            slot,
            end: end + SLOT_PERIOD,
            index,
            color_code,
            mid,
            half,
            offset: b.offset,
            deviation: b.deviation,
            misses: 0,
            fragments: [[0; 32]; 4],
            have: 0,
        });
    }

    /// Reads the CACHs of the sync-less frames and the B-F voice bursts at the expected
    /// times.
    fn service(&mut self, out: &mut Vec<Burst>) {
        if let Some(inverted) = self.decided {
            self.service_until(self.count, inverted, out);
        }
    }

    /// Like [`DmrDecoder::service`], up to symbol `limit` (excluded).
    fn service_until(&mut self, limit: u64, inverted: bool, out: &mut Vec<Burst>) {
        self.service_grid(limit, inverted);
        let mut i = 0;
        while i < self.tracks.len() {
            let mut t = self.tracks[i].clone();
            while limit >= t.end + 2 && t.misses < MAX_MISSES {
                self.read_track(&mut t, inverted, out);
            }
            if t.misses >= MAX_MISSES {
                self.tracks.remove(i);
            } else {
                self.tracks[i] = t;
                i += 1;
            }
        }
    }

    fn service_grid(&mut self, limit: u64, inverted: bool) {
        while let Some(g) = &self.grid {
            let next = g.end + FRAME_PERIOD;
            if limit < next + 2 {
                return;
            }
            if g.idle >= GRID_FRAMES {
                self.grid = None;
                return;
            }
            let (mid, half) = (g.mid, g.half);
            let cach = self
                .window(next)
                .and_then(|w| decode_cach(&dibits(&w[..CACH_SYMBOLS], mid, half, inverted)));
            let at = self.ats[(next as usize - (BURST_SYMBOLS - 1 - 54)) % HISTORY];
            if let Some(c) = &cach
                && let Some(slc) = self.slc.push(c)
            {
                self.stats.short_lc += 1;
                self.short_lcs.push((at, slc));
            }
            if let Some(g) = &mut self.grid {
                g.end = next;
                g.slot = cach.map(|c| c.tact.slot).or(g.slot.map(|s| s ^ 1));
                g.idle += 1;
            }
        }
    }

    /// Reads the voice burst expected from `t` (with a one-symbol tolerance) and emits it if
    /// it is recognised; updates the time and the position.
    fn read_track(&mut self, t: &mut Track, inverted: bool, out: &mut Vec<Burst>) {
        let index = t.index;
        let next_index = (index + 1) % 6;
        let Some(wide) = self.window(t.end + 1) else {
            // The time is too far gone: the superframe goes on without us.
            t.end += SLOT_PERIOD;
            t.index = next_index;
            t.misses += 1;
            return;
        };
        // The levels of a voice burst (random data, the four levels equally likely) are
        // measured on the burst itself: the mean of the highest fifth and of the lowest fifth
        // gives the outer levels, and follows the drifts between one sync and the next.
        let (mid, half) = burst_levels(&wide[11..143]).unwrap_or((t.mid, t.half));
        let expected: Vec<u8> = (0..SYNC_SYMBOLS)
            .map(|k| (t.station.voice_sync() >> (46 - 2 * k) & 3) as u8)
            .collect();
        let mut best: Option<(u32, i64, Option<Emb>)> = None;
        for shift in [0i64, -1, 1] {
            let start = (11 + shift) as usize;
            let center = &wide[start + 54..start + 78];
            let dib = dibits(center, mid, half, inverted);
            let candidate = if index == 0 {
                let errors = dib.iter().zip(&expected).filter(|(a, b)| a != b).count() as u32;
                (errors <= MAX_BLIND_SYNC_ERRORS).then_some((errors, None))
            } else {
                match t.color_code {
                    Some(cc) => decode_emb_expected(&dib, cc, expected_lcss(index)),
                    None => {
                        decode_emb(&dib).filter(|e| e.corrected == 0 && emb_plausible(e, index))
                    }
                }
                .map(|e| (e.corrected, Some(e)))
            };
            if let Some((score, emb)) = candidate
                && best.as_ref().is_none_or(|b| score < b.0)
            {
                best = Some((score, shift, emb));
            }
        }
        let Some((score, shift, emb)) = best else {
            // The EMB does not check out: if the slot was healthy the embedded LC fragment is
            // read anyway (in the expected LCSS) and its codes verify it.
            let mut embedded_lc = None;
            if t.misses == 0 && t.color_code.is_some() && (1..=4).contains(&index) {
                let start = 11;
                let dib = dibits(&wide[start + 54..start + 78], mid, half, inverted);
                t.fragments[usize::from(index) - 1] = fragment(&dib);
                t.have |= 1 << (index - 1);
                if index == 4 && t.have == 0xF {
                    embedded_lc = super::emb::decode_embedded_lc(&t.fragments);
                }
            }
            if index == 4 {
                t.have = 0;
            }
            if let Some(lc) = embedded_lc {
                self.stats.embedded_lc += 1;
                self.stats.voice_tracked += 1;
                let frame = dibits(&wide[11..143], mid, half, inverted);
                let (voice_bits, voice_frames) = self.decode_voice(&frame, false);
                out.push(Burst {
                    at: self.ats[(t.end as usize - 54) % HISTORY],
                    station: t.station,
                    voice: true,
                    slot_type: None,
                    sync_errors: 0,
                    inverted,
                    offset: t.offset,
                    deviation: t.deviation,
                    synced: false,
                    slot: (t.class != Class::Ms).then_some(t.slot),
                    voice_index: Some(index),
                    cach: None,
                    emb: None,
                    embedded_lc: Some(lc),
                    content: Content::None,
                    content_corrected: 0,
                    voice_bits,
                    voice_frames,
                });
                t.end += SLOT_PERIOD;
                t.index = next_index;
                return;
            }
            self.stats.voice_missed += 1;
            t.misses += 1;
            t.end += SLOT_PERIOD;
            t.index = next_index;
            return;
        };
        let end = (t.end as i64 + shift) as u64;
        let start = (11 + shift) as usize;
        let at = self.ats[(end as usize - 54) % HISTORY];
        let mut embedded_lc = None;
        if let Some(e) = &emb {
            if t.color_code.is_none() {
                t.color_code = Some(e.color_code);
            }
            let dib = dibits(&wide[start + 54..start + 78], mid, half, inverted);
            if (1..=4).contains(&index) && e.lcss == [1u8, 3, 3, 2][usize::from(index) - 1] {
                t.fragments[usize::from(index) - 1] = fragment(&dib);
                t.have |= 1 << (index - 1);
            }
            if index == 4 && t.have == 0xF {
                embedded_lc = super::emb::decode_embedded_lc(&t.fragments);
                self.stats.embedded_lc += u64::from(embedded_lc.is_some());
            }
        }
        if index == 0 || index == 4 {
            t.have = 0;
        }
        let frame = dibits(&wide[start..start + 132], mid, half, inverted);
        let encrypted = emb.as_ref().is_some_and(|e| e.pi);
        let (voice_bits, voice_frames) = self.decode_voice(&frame, encrypted);
        self.stats.voice_tracked += 1;
        out.push(Burst {
            at,
            station: t.station,
            voice: true,
            slot_type: None,
            sync_errors: if index == 0 { score } else { 0 },
            inverted,
            offset: t.offset,
            deviation: t.deviation,
            synced: false,
            slot: (t.class != Class::Ms).then_some(t.slot),
            voice_index: Some(index),
            cach: None,
            emb,
            embedded_lc,
            content: Content::None,
            content_corrected: 0,
            voice_bits,
            voice_frames,
        });
        t.misses = 0;
        t.end = end + SLOT_PERIOD;
        t.index = next_index;
    }

    /// Extracts and decodes the voice frames of a 132-dibit burst, updating the counters.
    fn decode_voice(
        &mut self,
        frame: &[u8],
        encrypted: bool,
    ) -> (Option<[u8; VOICE_BITS]>, Option<[VoiceFrame; VOICE_FRAMES]>) {
        let Some(bits) = voice::extract_bits(frame) else {
            return (None, None);
        };
        let frames = voice::decode_bits(&bits);
        self.stats.voice_frames += frames.len() as u64;
        self.stats.voice_corrected += frames.iter().map(|f| u64::from(f.corrected)).sum::<u64>();
        if encrypted {
            self.stats.voice_encrypted += frames.len() as u64;
        }
        (Some(bits), Some(frames))
    }

    /// End of stream: the bursts still pending come out with the leading polarity (normal on
    /// a tie).
    pub fn finish(&mut self, out: &mut Vec<Burst>) {
        let inverted = self
            .decided
            .unwrap_or(self.score_inverted > self.score_normal);
        self.flush(inverted, out);
    }

    /// Polarity chosen, if already chosen.
    pub fn inverted(&self) -> Option<bool> {
        self.decided
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }
}

/// Centre and half-deviation of the outer levels measured on a voice burst: the mean of the
/// highest fifth and of the lowest fifth of the symbols.
fn burst_levels(symbols: &[f32]) -> Option<(f32, f32)> {
    let mut v = symbols.to_vec();
    v.sort_by(f32::total_cmp);
    let n = v.len() / 5;
    if n == 0 {
        return None;
    }
    let low = v[..n].iter().sum::<f32>() / n as f32;
    let high = v[v.len() - n..].iter().sum::<f32>() / n as f32;
    (high > low).then_some(((high + low) / 2.0, (high - low) / 2.0))
}

/// Possible LCSS values of a voice burst: the embedded LC fragment (1, 3, 3, 2 in the B-E
/// bursts) or none (0).
fn expected_lcss(index: u8) -> &'static [u8] {
    match index {
        1 => &[0, 1],
        2 | 3 => &[0, 3],
        4 => &[0, 2],
        _ => &[0],
    }
}

/// Is the EMB the one of a burst at position `index` of the superframe?
fn emb_plausible(e: &Emb, index: u8) -> bool {
    expected_lcss(index).contains(&e.lcss)
}

/// Dibit of a normalised symbol, negated if `straight` is false.
#[inline]
fn slice(soft: f32, straight: bool) -> u8 {
    level_dibit(four_level(if straight { soft } else { -soft }))
}

#[cfg(test)]
mod tests {
    use super::super::slot_type::DataType;
    use super::super::sync::dibit_level;
    use super::*;

    /// Symbols of a burst: 49 arbitrary dibits, slot type, sync, slot type, 49 dibits.
    fn burst(station: Station, voice: bool, cc: u8, dt: DataType, seed: &mut u32) -> Vec<f32> {
        let mut dibits = Vec::new();
        let mut random = |n: usize, dibits: &mut Vec<u8>| {
            for _ in 0..n {
                *seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
                dibits.push((*seed >> 16) as u8 & 3);
            }
        };
        random(49, &mut dibits);
        let st = SlotType::encode(cc, dt);
        let sync = if voice {
            station.voice_sync()
        } else {
            station.data_sync()
        };
        if voice {
            random(5, &mut dibits);
        } else {
            dibits.extend((0..5).map(|k| (st >> (18 - 2 * k) & 3) as u8));
        }
        dibits.extend((0..24).map(|k| (sync >> (46 - 2 * k) & 3) as u8));
        if voice {
            random(5, &mut dibits);
        } else {
            dibits.extend((5..10).map(|k| (st >> (18 - 2 * k) & 3) as u8));
        }
        random(49, &mut dibits);
        dibits
            .iter()
            .map(|d| f32::from(dibit_level(*d)) / 3.0)
            .collect()
    }

    fn run(dec: &mut DmrDecoder, symbols: &[f32]) -> Vec<Burst> {
        let mut out = Vec::new();
        for (i, s) in symbols.iter().enumerate() {
            dec.push(*s, i as u64, &mut out);
            dec.take_training();
        }
        dec.finish(&mut out);
        out
    }

    #[test]
    fn csbk_auto_learns_a_constant_crc_mask_after_five_failures() {
        let mut dec = DmrDecoder::new(Polarity::Normal);
        let error = CsbkCrcError {
            bytes: [0x80, 0x28, 1, 2, 3, 4, 5, 6, 7, 8],
            stored_crc: 0x1234 ^ 0x4567,
            expected_crc: 0,
            calculated_crc: 0x4567,
            mask: super::super::crc::MASK_CSBK,
        };
        for _ in 0..4 {
            assert!(!dec.note_csbk_crc_failure(&error));
        }
        assert_eq!(dec.csbk_learned_mask(), None);
        assert!(dec.note_csbk_crc_failure(&error));
        assert_eq!(dec.csbk_learned_mask(), Some(0x1234));
        let diagnostics = dec.take_csbk_diagnostics();
        assert!(diagnostics.contains(&CsbkDiagnostic::MaskLearned { mask: 0x1234 }));
        dec.set_csbk_system_id(Some(0x0002));
        assert!(dec.csbk_extra_masks().contains(&0x0002));
        assert!(dec.csbk_extra_masks().contains(&0x1234));
    }

    #[test]
    fn reads_data_and_voice_bursts_and_their_slot_type() {
        let mut seed = 1;
        let mut symbols = Vec::new();
        for i in 0..6 {
            symbols.extend(burst(Station::Bs, i % 3 == 2, 3, DataType::Idle, &mut seed));
        }
        let out = run(&mut DmrDecoder::new(Polarity::Auto), &symbols);
        assert_eq!(out.len(), 6);
        for (i, b) in out.iter().enumerate() {
            assert_eq!(b.station, Station::Bs);
            assert_eq!(b.voice, i % 3 == 2);
            assert!(!b.inverted);
            assert_eq!(b.at, (132 * i + 49 + 5 + 23) as u64);
            if !b.voice {
                let st = b.slot_type.unwrap();
                assert_eq!((st.color_code, st.data_type), (3, DataType::Idle));
            }
        }
    }

    #[test]
    fn voice_bursts_before_a_late_polarity_decision_are_read_again() {
        // Call of a terminal without a header, with the EMB of every B burst at two bit
        // errors: the EMB is not enough for the polarity, which is decided only at the
        // terminator. The C-F bursts of the superframes already gone are then re-read from
        // the history.
        use super::super::emb::decode_emb;
        use heterodyne_sim::{DmrOptions, dmr_transmission};
        let tokens: Vec<String> = ["voice", "voice", "voice", "tlc"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let tx = dmr_transmission("ms", 6, &tokens, &[], &DmrOptions::default()).unwrap();
        let mut levels: Vec<i8> = tx.levels.iter().map(|l| l.unwrap_or(0)).collect();
        let mut b_bursts = 0;
        for b in tx.bursts.iter().filter(|b| b.voice && b.voice_index == 1) {
            let first = b.sync_end_s.round() as usize - 24;
            let center: Vec<u8> = levels[first..first + 24]
                .iter()
                .map(|l| slice(f32::from(*l) / 3.0, true))
                .collect();
            assert_eq!(decode_emb(&center).map(|e| e.color_code), Some(6));
            // +3 and +1 (−1 and −3) differ by one bit: two symbols, two bits.
            for l in &mut levels[first..first + 2] {
                *l = match *l {
                    3 => 1,
                    1 => 3,
                    -1 => -3,
                    _ => -1,
                };
            }
            b_bursts += 1;
        }
        assert_eq!(b_bursts, 3);
        let symbols: Vec<f32> = levels.iter().map(|l| f32::from(*l) / 3.0).collect();
        let mut dec = DmrDecoder::new(Polarity::Auto);
        let out = run(&mut dec, &symbols);
        assert_eq!(dec.inverted(), Some(false));
        // C, D, E, F of three superframes (the Bs, at two errors, count only with a known
        // color code).
        assert!(dec.stats().voice_tracked >= 12, "{:?}", dec.stats());
        // The embedded LC of the first superframe is missing (its B, without a known color
        // code, is not read); those of the other two are there.
        assert_eq!(out.iter().filter(|b| b.embedded_lc.is_some()).count(), 2);
    }

    #[test]
    fn decides_the_polarity_as_soon_as_a_protected_field_checks_out() {
        // A header with its Reed-Solomon is enough on its own; without a header the EMB of
        // the first B burst is enough.
        use heterodyne_sim::{DmrOptions, dmr_transmission};
        for (tokens, burst) in [(["vlc", "voice"], 0usize), (["voice", "voice"], 1)] {
            let tokens: Vec<String> = tokens.iter().map(|s| s.to_string()).collect();
            let tx = dmr_transmission("ms", 2, &tokens, &[], &DmrOptions::default()).unwrap();
            let until = tx.bursts[burst].sync_end_s.round() as usize + 54 + 4;
            for sign in [1.0f32, -1.0] {
                let symbols: Vec<f32> = tx.levels[..until]
                    .iter()
                    .map(|l| sign * f32::from(l.unwrap_or(0)) / 3.0)
                    .collect();
                let mut dec = DmrDecoder::new(Polarity::Auto);
                let mut out = Vec::new();
                for (i, s) in symbols.iter().enumerate() {
                    dec.push(*s, i as u64, &mut out);
                    dec.take_training();
                }
                assert_eq!(dec.inverted(), Some(sign < 0.0), "{tokens:?} {sign}");
            }
        }
    }

    #[test]
    fn chooses_the_polarity_from_the_slot_types() {
        let mut seed = 7;
        let mut symbols = Vec::new();
        // A call: lots of voice, then the terminator.
        for i in 0..12 {
            let dt = if i == 11 {
                DataType::TerminatorLc
            } else {
                DataType::Idle
            };
            symbols.extend(burst(Station::Ms, i < 11, 13, dt, &mut seed));
        }
        let inverted: Vec<f32> = symbols.iter().map(|s| -s).collect();
        for (input, want_inverted) in [(&symbols, false), (&inverted, true)] {
            let mut dec = DmrDecoder::new(Polarity::Auto);
            let out = run(&mut dec, input);
            assert_eq!(out.len(), 12);
            assert_eq!(dec.inverted(), Some(want_inverted));
            assert!(
                out[..11]
                    .iter()
                    .all(|b| b.voice && b.inverted == want_inverted)
            );
            let st = out[11].slot_type.unwrap();
            assert_eq!((st.color_code, st.data_type), (13, DataType::TerminatorLc));
        }
        // Forced and wrong polarity: voice turns into data with the wrong slot type.
        let mut dec = DmrDecoder::new(Polarity::Inverted);
        let out = run(&mut dec, &symbols);
        assert!(out[..11].iter().all(|b| !b.voice));
        assert!(dec.stats().bad_slot_type >= 10);
    }

    #[test]
    fn extracts_the_voice_frames_of_a_superframe_and_marks_encrypted_ones() {
        use heterodyne_sim::{DmrOptions, dmr_transmission};
        let tokens = vec!["voice=100,22,x".to_string()];
        let tx = dmr_transmission("ms", 2, &tokens, &[], &DmrOptions::default()).unwrap();
        let symbols: Vec<f32> = tx
            .levels
            .iter()
            .map(|l| f32::from(l.unwrap_or(0)) / 3.0)
            .collect();
        let mut dec = DmrDecoder::new(Polarity::Normal);
        let out = run(&mut dec, &symbols);
        for want in tx.bursts.iter().filter(|b| b.voice) {
            let got = out
                .iter()
                .find(|b| b.voice && b.voice_index == Some(want.voice_index))
                .expect("voice burst");
            assert!(got.voice_bits.is_some());
            let frames = got.voice_frames.expect("frames");
            assert_eq!(frames.map(|f| f.bits), want.voice_payload.unwrap());
            assert_eq!(frames.iter().map(|f| f.corrected).sum::<u32>(), 0);
        }
        // Six bursts (A-F), three frames each; B-F carry the PI flag in the EMB.
        assert_eq!(dec.stats().voice_frames, 18);
        assert_eq!(dec.stats().voice_corrected, 0);
        assert_eq!(dec.stats().voice_encrypted, 15);
    }
}
