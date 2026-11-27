//! FLEX frame decoder: from the modem symbols to the pages.

use heterodyne_dsp::modem::four_level;

use super::bch::{checksum_ok, correct};
use super::page::{PHASE_WORDS, Page, PhaseStats, Word, read_phase};

/// Symbol rate of sync 1 and of the FIW.
pub const HEADER_BAUD: f64 = 1600.0;
/// Second half of word A and word B of sync 1 (bit 1 = high frequency).
const MARKER: u32 = 0x5939_5555;
/// Differing bits allowed in the marker and between the mode code and its negation.
const SYNC_TOLERANCE: u32 = 3;
/// Bits of sync 1 between the end of the search window and the FIW.
const SYNC1_TAIL: u32 = 16;

/// Mode of the data part of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mode {
    /// Bits per second: 1600, 3200 or 6400.
    pub bps: u32,
    /// Levels: 2 or 4.
    pub levels: u8,
}

/// Modes with the first half of their word A (bit 1 = high frequency).
const MODES: [(u32, Mode); 4] = [
    (
        0x78F3,
        Mode {
            bps: 1600,
            levels: 2,
        },
    ),
    (
        0x84E7,
        Mode {
            bps: 3200,
            levels: 2,
        },
    ),
    (
        0x4F97,
        Mode {
            bps: 3200,
            levels: 4,
        },
    ),
    (
        0x215F,
        Mode {
            bps: 6400,
            levels: 4,
        },
    ),
];

impl Mode {
    /// Symbols per second of the data part.
    pub fn baud(self) -> f64 {
        if self.bps == 1600 || (self.bps == 3200 && self.levels == 4) {
            1600.0
        } else {
            3200.0
        }
    }

    /// Symbols in `ms` milliseconds of the data part.
    fn symbols(self, ms: u32) -> u32 {
        self.baud() as u32 * ms / 1000
    }

    /// Phases present, in letter order.
    pub fn phases(self) -> &'static [char] {
        match (self.bps, self.levels) {
            (1600, _) => &['A'],
            (3200, _) => &['A', 'C'],
            _ => &['A', 'B', 'C', 'D'],
        }
    }

    /// For example `6400/4`.
    pub fn label(self) -> String {
        format!("{}/{}", self.bps, self.levels)
    }
}

/// A page with the frame it comes from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    pub mode: Mode,
    /// Cycle (0-14) and frame (0-127) from the FIW.
    pub cycle: u8,
    pub frame: u8,
    pub phase: char,
    pub page: Page,
}

/// Decoder counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Frames with valid sync and FIW.
    pub frames: u32,
    /// Syncs followed by an unreadable FIW.
    pub bad_fiw: u32,
    /// Words read in the phases present, corrected and unreadable.
    pub words: u32,
    pub corrected: u32,
    pub bad: u32,
    pub pages: u32,
    /// Pages discarded because of unreadable or misplaced words.
    pub bad_pages: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Sync1,
    Sync1Tail,
    Fiw,
    Sync2,
    Data,
}

/// FLEX decoder. Receives the normalized modem symbols (±1 the outer levels, positive =
/// high frequency) and finds the polarity by itself. After each symbol the receiver must
/// bring the modem to the rate [`FlexDecoder::baud`] and hold its levels if
/// [`FlexDecoder::hold`] is true.
pub struct FlexDecoder {
    state: State,
    window: u64,
    mode: Mode,
    inverted: bool,
    count: u32,
    fiw: u32,
    cycle: u8,
    frame: u8,
    /// Bits received for each phase, already in their place in the words.
    phases: [[u32; PHASE_WORDS]; 4],
    data_bits: usize,
    toggle: bool,
    /// Sync just found, to be passed to the modem to measure the levels.
    training: Option<u64>,
    stats: Stats,
}

impl Default for FlexDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FlexDecoder {
    pub fn new() -> Self {
        FlexDecoder {
            state: State::Sync1,
            window: 0,
            mode: MODES[0].1,
            inverted: false,
            count: 0,
            fiw: 0,
            cycle: 0,
            frame: 0,
            phases: [[0; PHASE_WORDS]; 4],
            data_bits: 0,
            toggle: false,
            training: None,
            stats: Stats::default(),
        }
    }

    /// Symbol rate the modem must have for the next symbol.
    pub fn baud(&self) -> f64 {
        match self.state {
            State::Sync2 | State::Data => self.mode.baud(),
            _ => HEADER_BAUD,
        }
    }

    /// True inside the data part: the modem levels must be held.
    pub fn hold(&self) -> bool {
        matches!(self.state, State::Sync2 | State::Data)
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// The last 64 received symbols (bit 0 the most recent, 1 = high frequency) when
    /// they have just been recognized as sync: the receiver passes them to
    /// [`heterodyne_dsp::modem::Fsk4Receiver::train`].
    pub fn take_training(&mut self) -> Option<u64> {
        self.training.take()
    }

    /// Processes a symbol; the pages of a finished frame go to `out`.
    pub fn push(&mut self, soft: f32, out: &mut Vec<Message>) {
        let soft = if self.inverted { -soft } else { soft };
        let bit = soft > 0.0;
        match self.state {
            State::Sync1 => {
                // The polarity is decided here: the window is looked at as is and negated.
                self.window = self.window << 1 | u64::from(bit);
                if let Some(mode) = sync_mode(self.window) {
                    (self.mode, self.inverted) = (mode, false);
                } else if let Some(mode) = sync_mode(!self.window) {
                    (self.mode, self.inverted) = (mode, true);
                } else {
                    return;
                }
                self.training = Some(self.window);
                self.state = State::Sync1Tail;
                self.count = 0;
            }
            State::Sync1Tail => {
                self.count += 1;
                if self.count == SYNC1_TAIL {
                    self.state = State::Fiw;
                    self.count = 0;
                    self.fiw = 0;
                }
            }
            State::Fiw => {
                self.fiw |= u32::from(bit) << self.count;
                self.count += 1;
                if self.count == 32 {
                    self.read_fiw();
                }
            }
            State::Sync2 => {
                self.count += 1;
                if self.count >= self.mode.symbols(25) {
                    self.state = State::Data;
                    self.count = 0;
                    self.data_bits = 0;
                    self.toggle = false;
                    self.phases = [[0; PHASE_WORDS]; 4];
                }
            }
            State::Data => {
                self.data_symbol(soft);
                self.count += 1;
                if self.count >= self.mode.symbols(1760) {
                    self.finish_frame(out);
                }
            }
        }
    }

    fn read_fiw(&mut self) {
        match correct(self.fiw) {
            Some((info, _)) if checksum_ok(info) => {
                self.cycle = (info >> 4 & 0xF) as u8;
                self.frame = (info >> 8 & 0x7F) as u8;
                self.stats.frames += 1;
                self.state = State::Sync2;
                self.count = 0;
            }
            _ => {
                self.stats.bad_fiw += 1;
                self.restart();
            }
        }
    }

    fn restart(&mut self) {
        self.state = State::Sync1;
        self.window = 0;
        self.inverted = false;
        self.count = 0;
    }

    /// Places the bits of a symbol in their place: at 1600 baud and four levels the first
    /// bit goes to phase A and the second to C; at 3200 baud the symbols alternate between
    /// phases A (and B) and C (and D), as in ARIB STD-43A and in multimon-ng FLEX_NEXT (the
    /// old multimon-ng FLEX calls B the second phase at 3200 bit/s on four levels). In each
    /// phase every block of 256 bits carries bit 0 of eight words, then bit 1, and so on.
    fn data_symbol(&mut self, soft: f32) {
        let (a, b) = if self.mode.levels == 4 {
            let level = four_level(soft);
            (level > 1, level == 1 || level == 2)
        } else {
            (soft > 0.0, false)
        };
        let c = self.data_bits;
        if c >= PHASE_WORDS * 32 {
            return;
        }
        let word = (c >> 8) * 8 + (c & 7);
        let bit = (c >> 3) & 31;
        let (first, second) = match (self.toggle, self.mode.baud() == 3200.0) {
            (true, _) => (2, 3),
            (false, true) => (0, 1),
            (false, false) => (0, 2),
        };
        self.phases[first][word] |= u32::from(a) << bit;
        self.phases[second][word] |= u32::from(b) << bit;
        if self.mode.baud() == 3200.0 {
            self.toggle = !self.toggle;
            if !self.toggle {
                self.data_bits += 1;
            }
        } else {
            self.data_bits += 1;
        }
    }

    fn finish_frame(&mut self, out: &mut Vec<Message>) {
        for &letter in self.mode.phases() {
            let raw = &self.phases[(letter as u8 - b'A') as usize];
            let words: Vec<Word> = raw
                .iter()
                .map(|w| match correct(*w) {
                    Some((info, corrected)) => Word {
                        info,
                        ok: true,
                        corrected,
                    },
                    None => Word::default(),
                })
                .collect();
            self.stats.words += PHASE_WORDS as u32;
            self.stats.corrected += words.iter().filter(|w| w.corrected > 0).count() as u32;
            self.stats.bad += words.iter().filter(|w| !w.ok).count() as u32;
            let mut pages = Vec::new();
            let mut phase_stats = PhaseStats::default();
            read_phase(&words, &mut phase_stats, &mut pages);
            self.stats.bad_pages += phase_stats.bad_pages;
            self.stats.pages += pages.len() as u32;
            out.extend(pages.into_iter().map(|page| Message {
                mode: self.mode,
                cycle: self.cycle,
                frame: self.frame,
                phase: letter,
                page,
            }));
        }
        self.restart();
    }
}

/// Mode indicated by a 64-bit window ending with sync 1 (word A,
/// word B, first half of A negated), if present.
fn sync_mode(window: u64) -> Option<Mode> {
    let marker = (window >> 16) as u32;
    let code = (window >> 48) as u32;
    let code_inverted = !(window as u32) & 0xFFFF;
    if (marker ^ MARKER).count_ones() > SYNC_TOLERANCE
        || (code ^ code_inverted).count_ones() > SYNC_TOLERANCE
    {
        return None;
    }
    MODES
        .iter()
        .map(|(c, mode)| ((c ^ code).count_ones(), *mode))
        .filter(|(d, _)| *d <= SYNC_TOLERANCE)
        .min_by_key(|(d, _)| *d)
        .map(|(_, mode)| mode)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sync_window_gives_the_mode_with_some_errors() {
        for (code, mode) in MODES {
            let window =
                u64::from(code) << 48 | u64::from(MARKER) << 16 | u64::from(!code & 0xFFFF);
            assert_eq!(sync_mode(window), Some(mode));
            assert_eq!(sync_mode(window ^ 0x0001_0000_0100_0002), Some(mode));
            assert_eq!(sync_mode(!window), None);
            // Too many errors in the marker.
            assert_eq!(sync_mode(window ^ 0x0000_000F_0000_0000), None);
        }
        // The alternating preamble is not a sync.
        assert_eq!(sync_mode(0xAAAA_AAAA_AAAA_AAAA), None);
        assert_eq!(sync_mode(0x5555_5555_5555_5555), None);
    }
}
