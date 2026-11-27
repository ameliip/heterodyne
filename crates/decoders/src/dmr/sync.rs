//! DMR syncs (ETSI TS 102 361-1, 9.1.1): 48 bits, that is 24 symbols all on the outer
//! levels, in the middle of every burst that does not carry the EMB.

/// Symbols of a sync.
pub const SYNC_SYMBOLS: usize = 24;

/// Who transmits, according to the sync.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Station {
    /// Repeater (base station), two slots and CACH.
    Bs,
    /// Terminal talking to a repeater (mobile station).
    Ms,
    /// Direct mode TDMA, slot 1.
    Dm1,
    /// Direct mode TDMA, slot 2.
    Dm2,
}

impl Station {
    pub const ALL: [Station; 4] = [Station::Bs, Station::Ms, Station::Dm1, Station::Dm2];

    pub fn label(self) -> &'static str {
        match self {
            Station::Bs => "BS",
            Station::Ms => "MS",
            Station::Dm1 => "DM1",
            Station::Dm2 => "DM2",
        }
    }

    /// Sync of the data bursts, 48 bits starting from the most significant.
    pub fn data_sync(self) -> u64 {
        match self {
            Station::Bs => 0xDFF5_7D75_DF5D,
            Station::Ms => 0xD5D7_F77F_D757,
            Station::Dm1 => 0xF7FD_D5DD_FD55,
            Station::Dm2 => 0xD755_7F5F_F7F5,
        }
    }

    /// Sync of the voice bursts: it is the data one with the symbols inverted, so with the
    /// wrong polarity one reads as the other.
    pub fn voice_sync(self) -> u64 {
        invert(self.data_sync())
    }
}

/// Inverts the polarity of a 48-bit sequence: +3 ↔ −3 (dibit 01 ↔ 11).
pub fn invert(bits48: u64) -> u64 {
    bits48 ^ 0xAAAA_AAAA_AAAA
}

/// Level of a dibit: 01 = +3, 00 = +1, 10 = −1, 11 = −3.
#[inline]
pub fn dibit_level(dibit: u8) -> i8 {
    let magnitude = if dibit & 1 == 1 { 3 } else { 1 };
    if dibit & 2 == 0 {
        magnitude
    } else {
        -magnitude
    }
}

/// Dibit of a level (from 0, the lowest, to 3, as
/// [`heterodyne_dsp::modem::four_level`]).
#[inline]
pub fn level_dibit(level: u8) -> u8 {
    [0b11, 0b10, 0b00, 0b01][usize::from(level & 3)]
}

/// Signs of the 24 symbols of a sync, +1 for the positive levels.
pub fn sync_signs(bits48: u64) -> [f32; SYNC_SYMBOLS] {
    let mut out = [0.0; SYNC_SYMBOLS];
    for (i, o) in out.iter_mut().enumerate() {
        let dibit = (bits48 >> (46 - 2 * i)) & 3;
        *o = f32::from(dibit_level(dibit as u8).signum());
    }
    out
}

/// Symbols that may be misplaced in an accepted sync.
pub const MAX_SYNC_ERRORS: u32 = 8;
/// Maximum root mean square deviation of the symbols from the outer level, in fractions of
/// deviation.
const MAX_SPREAD: f32 = 0.55;

/// A sync found on the last 24 symbols.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SyncMatch {
    pub station: Station,
    /// Sign with which the symbols follow the data sync: `true` if normal.
    pub data_sign: bool,
    /// Symbols that do not fall on the right outer level.
    pub errors: u32,
    /// Root mean square deviation of the symbols from the outer level, in fractions of
    /// deviation.
    pub spread: f32,
    /// Outer levels and centre measured on the sync, in the unit of the received symbols.
    pub high: f32,
    pub low: f32,
}

/// Looks for a sync in the last 24 symbols (`window[23]` is the most recent).
///
/// The levels are measured on the sync itself (mean of the positive and of the negative
/// symbols), so neither the deviation nor the offset need to be known. A symbol is an error
/// if, measured against those levels, it does not exceed 2/3 of the deviation on the right
/// side (where a 4FSK puts the threshold between inner and outer level).
pub fn find_sync(window: &[f32; SYNC_SYMBOLS]) -> Option<SyncMatch> {
    let mut best: Option<SyncMatch> = None;
    for station in Station::ALL {
        let signs = sync_signs(station.data_sync());
        let corr: f32 = window.iter().zip(&signs).map(|(w, p)| w * p).sum();
        let data_sign = corr >= 0.0;
        let s = if data_sign { 1.0 } else { -1.0 };
        let (mut hi, mut lo, mut n_hi) = (0.0f32, 0.0f32, 0u32);
        for (w, p) in window.iter().zip(&signs) {
            if p * s > 0.0 {
                hi += w;
                n_hi += 1;
            } else {
                lo += w;
            }
        }
        let n_lo = SYNC_SYMBOLS as u32 - n_hi;
        if n_hi == 0 || n_lo == 0 {
            continue;
        }
        let (high, low) = (hi / n_hi as f32, lo / n_lo as f32);
        if high <= low {
            continue;
        }
        let (mid, half) = ((high + low) / 2.0, (high - low) / 2.0);
        let mut errors = 0;
        let mut spread = 0.0f32;
        for (w, p) in window.iter().zip(&signs) {
            let v = p * s * (w - mid) / half;
            if v < 2.0 / 3.0 {
                errors += 1;
            }
            spread += (v - 1.0) * (v - 1.0);
        }
        let spread = (spread / SYNC_SYMBOLS as f32).sqrt();
        if errors > MAX_SYNC_ERRORS || spread > MAX_SPREAD {
            continue;
        }
        let found = SyncMatch {
            station,
            data_sign,
            errors,
            spread,
            high,
            low,
        };
        if best.is_none_or(|b| (errors, spread) < (b.errors, b.spread)) {
            best = Some(found);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn levels(bits48: u64, scale: f32, offset: f32) -> [f32; SYNC_SYMBOLS] {
        let mut out = [0.0; SYNC_SYMBOLS];
        for (i, o) in out.iter_mut().enumerate() {
            let dibit = ((bits48 >> (46 - 2 * i)) & 3) as u8;
            *o = f32::from(dibit_level(dibit)) / 3.0 * scale + offset;
        }
        out
    }

    #[test]
    fn voice_and_data_syncs_are_inverses() {
        // Values from table 9.2 of TS 102 361-1.
        assert_eq!(Station::Bs.voice_sync(), 0x755F_D7DF_75F7);
        assert_eq!(Station::Ms.voice_sync(), 0x7F7D_5DD5_7DFD);
        assert_eq!(Station::Dm1.voice_sync(), 0x5D57_7F77_57FF);
        assert_eq!(Station::Dm2.voice_sync(), 0x7DFF_D5F5_5D5F);
        assert_eq!(dibit_level(0b01), 3);
        assert_eq!(dibit_level(0b00), 1);
        assert_eq!(dibit_level(0b10), -1);
        assert_eq!(dibit_level(0b11), -3);
        for level in 0..4 {
            assert_eq!(
                dibit_level(level_dibit(level)),
                [-3, -1, 1, 3][usize::from(level)]
            );
        }
    }

    #[test]
    fn finds_every_sync_with_any_scale_offset_and_sign() {
        for station in Station::ALL {
            for (bits, data) in [(station.data_sync(), true), (station.voice_sync(), false)] {
                for (scale, offset) in [(1.0, 0.0), (1944.0, -400.0), (-0.3, 0.1)] {
                    let m = find_sync(&levels(bits, scale, offset)).unwrap();
                    assert_eq!(m.station, station);
                    // A negative scale is an inverted polarity.
                    assert_eq!(m.data_sign, data == (scale > 0.0), "{station:?} {scale}");
                    assert_eq!(m.errors, 0);
                    assert!(m.spread < 1e-4);
                }
            }
        }
    }

    #[test]
    fn tolerates_a_few_wrong_symbols_but_not_inner_levels() {
        let mut w = levels(Station::Ms.data_sync(), 1.0, 0.0);
        w[3] = -w[3];
        w[10] *= 0.2;
        let m = find_sync(&w).unwrap();
        assert_eq!((m.station, m.data_sign, m.errors), (Station::Ms, true, 2));
        // A sequence of inner levels only, with the same signs, is not a sync: the levels
        // are measured on the sync, but here half of the symbols are at 1/3.
        let mut w = levels(Station::Bs.data_sync(), 1.0, 0.0);
        for (i, v) in w.iter_mut().enumerate() {
            if i % 2 == 0 {
                *v /= 3.0;
            }
        }
        assert!(find_sync(&w).is_none());
    }
}
