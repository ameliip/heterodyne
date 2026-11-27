//! What a station declares about itself, collected group after group.

use super::Group;

const PS_LEN: usize = 8;
const RT_LEN: usize = 64;
/// Early end of the RadioText.
const RT_END: u8 = 0x0D;

/// RDS characters from 0x80 to 0x9F (base table): the most common accented letters.
const ACCENTED: [char; 32] = [
    'á', 'à', 'é', 'è', 'í', 'ì', 'ó', 'ò', 'ú', 'ù', 'Ñ', 'Ç', 'Ş', 'ß', '¡', 'Ĳ', 'â', 'ä', 'ê',
    'ë', 'î', 'ï', 'ô', 'ö', 'û', 'ü', 'ñ', 'ç', 'ş', 'ǧ', 'ı', 'ĳ',
];

/// Translates an RDS character. Those outside the known table parts become `?`.
fn rds_char(code: u8) -> char {
    match code {
        0x20..=0x7E => char::from(code),
        0x80..=0x9F => ACCENTED[usize::from(code - 0x80)],
        _ => '?',
    }
}

/// Translates a sequence of RDS characters; `missing` stands for the ones not received.
///
/// Some stations transmit the accented letters in UTF-8 instead of the RDS table:
/// a valid multi-byte UTF-8 sequence is read as such. In the RDS table the same
/// pairs would be symbol combinations that do not occur in real text.
fn decode_text(codes: &[Option<u8>], missing: char) -> String {
    let mut text = String::with_capacity(codes.len());
    let mut i = 0;
    while i < codes.len() {
        let Some(code) = codes[i] else {
            text.push(missing);
            i += 1;
            continue;
        };
        let len = match code {
            0xC2..=0xDF => 2,
            0xE0..=0xEF => 3,
            _ => 1,
        };
        let sequence: Option<Vec<u8>> = codes
            .get(i..i + len)
            .and_then(|s| s.iter().copied().collect());
        match sequence.as_deref().map(std::str::from_utf8) {
            Some(Ok(decoded)) if len > 1 => {
                text.push_str(decoded);
                i += len;
            }
            _ => {
                text.push(rds_char(code));
                i += 1;
            }
        }
    }
    text
}

/// State of an RDS station.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Station {
    /// Identifiers seen and how many times: a wrong block now and then passes the
    /// check, so the most frequent one wins.
    pi_votes: Vec<(u16, u32)>,
    pty: Option<u8>,
    ps: [Option<u8>; PS_LEN],
    rt: [Option<u8>; RT_LEN],
    /// RadioText A/B flag: when it changes the text is new.
    rt_flag: Option<bool>,
    groups: u64,
    /// Groups per type: index = type number times 2, plus 1 for version B.
    by_type: [u32; 32],
}

impl Default for Station {
    fn default() -> Self {
        Station {
            pi_votes: Vec::new(),
            pty: None,
            ps: [None; PS_LEN],
            rt: [None; RT_LEN],
            rt_flag: None,
            groups: 0,
            by_type: [0; 32],
        }
    }
}

impl Station {
    /// Updates the state with a group. It uses the valid blocks even if others are missing.
    pub fn update(&mut self, group: &Group) {
        self.groups += 1;
        if let Some(pi) = group.blocks[0] {
            match self.pi_votes.iter_mut().find(|(seen, _)| *seen == pi) {
                Some((_, votes)) => *votes += 1,
                None => self.pi_votes.push((pi, 1)),
            }
        }
        // Group type, version and addresses are in block B.
        let Some(b) = group.blocks[1] else {
            return;
        };
        let kind = usize::from(b >> 11);
        self.by_type[kind] += 1;
        self.pty = Some(((b >> 5) & 0x1F) as u8);
        let version_b = kind & 1 == 1;
        match kind >> 1 {
            // Station name: two characters per group in block D.
            0 => {
                if let Some(d) = group.blocks[3] {
                    let at = usize::from(b & 3) * 2;
                    self.ps[at] = Some((d >> 8) as u8);
                    self.ps[at + 1] = Some(d as u8);
                }
            }
            // RadioText: four characters per group (C and D), two in version B (D).
            2 => {
                let flag = b & 0x10 != 0;
                if self.rt_flag.is_some_and(|previous| previous != flag) {
                    self.rt = [None; RT_LEN];
                }
                self.rt_flag = Some(flag);
                let segment = usize::from(b & 0x0F);
                let mut put = |at: usize, word: Option<u16>| {
                    if let Some(word) = word {
                        self.rt[at] = Some((word >> 8) as u8);
                        self.rt[at + 1] = Some(word as u8);
                    }
                };
                if version_b {
                    put(segment * 2, group.blocks[3]);
                } else {
                    put(segment * 4, group.blocks[2]);
                    put(segment * 4 + 2, group.blocks[3]);
                }
            }
            _ => {}
        }
    }

    /// Program identification (PI): the one seen most so far.
    pub fn pi(&self) -> Option<u16> {
        self.pi_votes
            .iter()
            .max_by_key(|(_, votes)| *votes)
            .map(|(pi, _)| *pi)
    }

    /// Program type (PTY), from 0 to 31.
    pub fn pty(&self) -> Option<u8> {
        self.pty
    }

    /// Station name (PS), only when all 8 characters have arrived.
    pub fn ps(&self) -> Option<String> {
        self.ps
            .iter()
            .all(Option::is_some)
            .then(|| decode_text(&self.ps, '_'))
    }

    /// Station name with `_` in place of the characters not yet received.
    pub fn ps_partial(&self) -> String {
        decode_text(&self.ps, '_')
    }

    /// RadioText received so far, with `_` in the missing stretches and no trailing spaces.
    /// Empty if none has arrived.
    pub fn radiotext(&self) -> String {
        let end = self
            .rt
            .iter()
            .position(|c| *c == Some(RT_END))
            .unwrap_or(RT_LEN);
        let Some(last) = self.rt[..end].iter().rposition(Option::is_some) else {
            return String::new();
        };
        decode_text(&self.rt[..=last], '_').trim_end().to_string()
    }

    /// Groups received with at least one valid block.
    pub fn groups(&self) -> u64 {
        self.groups
    }

    /// Groups received per type, for example `("0A", 307)`, only the types seen.
    pub fn group_types(&self) -> Vec<(String, u32)> {
        self.by_type
            .iter()
            .enumerate()
            .filter(|(_, count)| **count > 0)
            .map(|(kind, count)| {
                let version = if kind & 1 == 1 { 'B' } else { 'A' };
                (format!("{}{version}", kind >> 1), *count)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn group(a: u16, b: u16, c: u16, d: u16) -> Group {
        Group {
            blocks: [Some(a), Some(b), Some(c), Some(d)],
            c_prime: false,
        }
    }

    /// The four 0A groups really received at 88.9 MHz (data of blocks A, B, C, D).
    const REAL_PS: [[u16; 4]; 4] = [
        [0x5219, 0x0548, 0xCDCD, 0x2043],
        [0x5219, 0x0549, 0x1ACD, 0x4150],
        [0x5219, 0x054A, 0xCDCD, 0x4954],
        [0x5219, 0x054F, 0xCDCD, 0x414C],
    ];

    #[test]
    fn collects_the_station_name_from_real_groups() {
        let mut station = Station::default();
        for g in &REAL_PS[..3] {
            station.update(&group(g[0], g[1], g[2], g[3]));
        }
        assert_eq!(station.ps(), None);
        assert_eq!(station.ps_partial(), " CAPIT__");
        let g = REAL_PS[3];
        station.update(&group(g[0], g[1], g[2], g[3]));
        assert_eq!(station.ps().as_deref(), Some(" CAPITAL"));
        assert_eq!(station.pi(), Some(0x5219));
        assert_eq!(station.pty(), Some(10));
        assert_eq!(station.group_types(), vec![("0A".to_string(), 4)]);
    }

    #[test]
    fn radiotext_fills_in_and_restarts_when_the_flag_flips() {
        let mut station = Station::default();
        // Group 2A, segments 0 and 1: "Ciao a tutti".
        let b = |segment: u16, flag: u16| (4 << 11) | (flag << 4) | segment;
        let w = |text: &str| u16::from_be_bytes([text.as_bytes()[0], text.as_bytes()[1]]);
        station.update(&group(1, b(0, 0), w("Ci"), w("ao")));
        station.update(&group(1, b(2, 0), w("tu"), w("tt")));
        assert_eq!(station.radiotext(), "Ciao____tutt");
        station.update(&group(1, b(1, 0), w(" a"), w("  ")));
        assert_eq!(station.radiotext(), "Ciao a  tutt");
        // The 0x0D character ends the text.
        station.update(&group(1, b(3, 0), 0x690D, w("zz")));
        assert_eq!(station.radiotext(), "Ciao a  tutti");
        station.update(&group(1, b(0, 1), w("Nu"), w("ov")));
        assert_eq!(station.radiotext(), "Nuov");
    }

    #[test]
    fn uses_what_is_valid_in_a_damaged_group() {
        let mut station = Station::default();
        // Block A is missing: the name is updated anyway.
        station.update(&Group {
            blocks: [None, Some(0x0548), None, Some(0x2043)],
            c_prime: false,
        });
        assert_eq!(station.ps_partial(), " C______");
        assert_eq!(station.pi(), None);
        // Block B is missing: the group type is unknown, only the PI counts.
        station.update(&Group {
            blocks: [Some(0x5219), None, None, Some(0x4150)],
            c_prime: false,
        });
        assert_eq!(station.ps_partial(), " C______");
        assert_eq!(station.pi(), Some(0x5219));
    }

    #[test]
    fn the_most_seen_pi_wins() {
        let mut station = Station::default();
        for pi in [0x5219, 0x1234, 0x5219] {
            station.update(&Group {
                blocks: [Some(pi), None, None, None],
                c_prime: false,
            });
        }
        assert_eq!(station.pi(), Some(0x5219));
    }

    #[test]
    fn utf8_sent_by_some_stations_is_recognised() {
        // Seen live at 88.9 MHz: "Si è spento il sole" with the è transmitted in UTF-8.
        let codes: Vec<Option<u8>> = "Si è spento".bytes().map(Some).collect();
        assert_eq!(decode_text(&codes, '_'), "Si è spento");
        // The same letter according to the RDS table.
        assert_eq!(decode_text(&[Some(b'S'), Some(0x83)], '_'), "Sè");
        // UTF-8 sequence broken by a missing character or by the end: the table is used.
        assert_eq!(decode_text(&[Some(0xC3), None, Some(b'a')], '_'), "?_a");
        assert_eq!(decode_text(&[Some(b'a'), Some(0xC3)], '_'), "a?");
    }

    #[test]
    fn accented_letters_are_translated() {
        assert_eq!(rds_char(0x83), 'è');
        assert_eq!(rds_char(0x41), 'A');
        assert_eq!(rds_char(0x05), '?');
    }
}
