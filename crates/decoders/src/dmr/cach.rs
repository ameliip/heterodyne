//! Repeater CACH (ETSI TS 102 361-1, 9.1.1): 12 dibits ahead of every burst, with the
//! TACT (7 bits, Hamming (7,4): access type, slot, LCSS) and 17 Short LC bits, which
//! assemble over 4 consecutive CACHs.

use super::crc::{bits_to_u64, crc8_remainder};
use super::fec::{HAMMING_7_4, HAMMING_17_12_3};

/// Position of the 24 bits of a CACH in the 24-bit word (after deinterleaving): the first
/// 7 are the TACT, the other 17 the Short LC.
const INTERLEAVE: [usize; 24] = [
    0, 7, 8, 9, 1, 10, 11, 12, 2, 13, 14, 15, 3, 16, 4, 17, 18, 19, 5, 20, 21, 22, 6, 23,
];

/// The TACT of a CACH.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tact {
    /// Access type: the channel is busy inbound.
    pub access: bool,
    /// Time slot of the burst that follows (0 = slot 1, 1 = slot 2).
    pub slot: u8,
    /// Position of the Short LC fragment: 0 single, 1 first, 3 intermediate, 2 last.
    pub lcss: u8,
    /// Bits corrected by the Hamming code (0 or 1).
    pub corrected: u32,
}

/// A CACH read: the TACT and the 17 Short LC bits (0 or 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cach {
    pub tact: Tact,
    pub payload: [u8; 17],
}

/// Reads a CACH from its 12 dibits; `None` if the TACT checks fail.
pub fn decode_cach(dibits: &[u8]) -> Option<Cach> {
    debug_assert_eq!(dibits.len(), 12);
    let mut bits = [0u8; 24];
    for (i, d) in dibits.iter().enumerate() {
        bits[INTERLEAVE[2 * i]] = d >> 1 & 1;
        bits[INTERLEAVE[2 * i + 1]] = d & 1;
    }
    let word = bits[..7].iter().fold(0u32, |w, b| w << 1 | u32::from(*b));
    let (word, corrected) = HAMMING_7_4.correct(word)?;
    let info = HAMMING_7_4.info(word) as u8;
    let mut payload = [0u8; 17];
    payload.copy_from_slice(&bits[7..]);
    Some(Cach {
        tact: Tact {
            access: info & 8 != 0,
            slot: info >> 2 & 1,
            lcss: info & 3,
            corrected,
        },
        payload,
    })
}

/// Network and site decoded from a Short LC system parameters message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SystemParms {
    pub network: u16,
    pub site: u16,
    pub flag: bool,
}

/// A Short LC (36 bits with CRC-8): SLCO and 24 content bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ShortLc {
    pub slco: u8,
    /// The 32 bits after the SLCO, right-justified (24 significant).
    pub data: u32,
}

impl ShortLc {
    /// Extracts network and site from C_SYS_Parms / P_SYS_Parms (SLCO 2 or 3).
    pub fn system_parms(&self) -> Option<SystemParms> {
        if !matches!(self.slco, 2 | 3) {
            return None;
        }
        let d = self.data;
        let bits = |from: u32, n: u32| (d >> (24 - from - n)) & ((1 << n) - 1);
        let model = bits(0, 2);
        let (net_bits, site_bits) = match model {
            0 => (9, 3),
            1 => (7, 5),
            2 => (4, 8),
            _ => (2, 10),
        };
        Some(SystemParms {
            network: (bits(2, net_bits) + 1) as u16,
            site: (bits(2 + net_bits, site_bits) + 1) as u16,
            flag: bits(14, 1) != 0,
        })
    }

    /// Description of the messages that can be read.
    pub fn describe(&self) -> String {
        let d = self.data;
        let bits = |from: u32, n: u32| (d >> (24 - from - n)) & ((1 << n) - 1);
        match self.slco {
            0 => "null SLC".into(),
            1 => {
                let act = |v: u32| match v {
                    0 => "idle".to_string(),
                    2 => "group CSBK".into(),
                    3 => "individual CSBK".into(),
                    8 => "group voice".into(),
                    9 => "individual voice".into(),
                    10 => "individual data".into(),
                    11 => "group data".into(),
                    12 => "group emergency".into(),
                    13 => "individual emergency".into(),
                    v => format!("reserved {v:X}"),
                };
                format!(
                    "SLC activity: TS1 {} hash {}, TS2 {} hash {}",
                    act(bits(0, 4)),
                    bits(8, 8),
                    act(bits(4, 4)),
                    bits(16, 8)
                )
            }
            2 | 3 => {
                let model = bits(0, 2);
                let name = match model {
                    0 => "Tiny",
                    1 => "Small",
                    2 => "Large",
                    _ => "Huge",
                };
                let parms = self.system_parms().expect("system parameters");
                let which = if self.slco == 2 {
                    "C_SYS_Parms"
                } else {
                    "P_SYS_Parms"
                };
                format!(
                    "SLC {which}: {name}  network {} site {}  flag {}",
                    parms.network,
                    parms.site,
                    u8::from(parms.flag)
                )
            }
            9 => format!(
                "SLC Con+ traffic channel: network {} site {}",
                bits(4, 8),
                bits(12, 8)
            ),
            0xA => format!(
                "SLC Con+ control channel: network {} site {}",
                bits(4, 8),
                bits(12, 8)
            ),
            s => format!("SLC {s:#X} {d:06X}"),
        }
    }
}

/// Assembles the Short LC fragments of consecutive CACHs.
#[derive(Debug, Default)]
pub struct ShortLcAssembler {
    fragments: [[u8; 17]; 4],
    count: usize,
    open: bool,
}

impl ShortLcAssembler {
    /// Adds the CACH read; returns the Short LC when the last fragment arrives and
    /// everything checks out (Hamming and CRC).
    pub fn push(&mut self, cach: &Cach) -> Option<ShortLc> {
        match cach.tact.lcss {
            1 => {
                self.count = 0;
                self.open = true;
            }
            3 if self.open => {
                self.count += 1;
            }
            2 if self.open => {
                self.count = 3;
            }
            _ => {
                self.open = false;
                return None;
            }
        }
        if self.count > 3 {
            self.open = false;
            return None;
        }
        self.fragments[self.count] = cach.payload;
        if cach.tact.lcss != 2 {
            return None;
        }
        self.open = false;
        if self.count != 3 {
            return None;
        }
        let mut raw = [0u8; 68];
        for (j, f) in self.fragments.iter().enumerate() {
            raw[17 * j..17 * j + 17].copy_from_slice(f);
        }
        let mut dei = [0u8; 68];
        for (i, d) in dei.iter_mut().enumerate().take(67) {
            *d = raw[(i * 4) % 67];
        }
        dei[67] = raw[67];
        let mut info = Vec::with_capacity(36);
        for g in 0..3 {
            let word = dei[17 * g..17 * g + 17]
                .iter()
                .fold(0u32, |w, b| w << 1 | u32::from(*b));
            let (word, _) = HAMMING_17_12_3.correct(word)?;
            for k in 0..17 {
                dei[17 * g + k] = (word >> (16 - k) & 1) as u8;
            }
            let v = HAMMING_17_12_3.info(word);
            info.extend((0..12).map(|k| (v >> (11 - k) & 1) as u8));
        }
        // The fourth row is the column parity of the three corrected rows (as in
        // MMDVMHost): one more check on top of the CRC-8.
        if (0..17).any(|c| dei[c] ^ dei[17 + c] ^ dei[34 + c] != dei[51 + c]) {
            return None;
        }
        if crc8_remainder(&info) != 0 {
            return None;
        }
        Some(ShortLc {
            slco: bits_to_u64(&info[..4]) as u8,
            data: bits_to_u64(&info[4..28]) as u32,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// CACH from TACT and payload, in over-the-air order.
    fn make(access: bool, slot: u8, lcss: u8, payload: &[u8; 17]) -> [u8; 12] {
        let info = u32::from(access) << 3 | u32::from(slot) << 2 | u32::from(lcss);
        let word = HAMMING_7_4.encode(info);
        let mut cd = [0u8; 24];
        for (i, b) in cd.iter_mut().enumerate().take(7) {
            *b = (word >> (6 - i) & 1) as u8;
        }
        cd[7..].copy_from_slice(payload);
        let mut air = [0u8; 24];
        for (k, a) in air.iter_mut().enumerate() {
            *a = cd[INTERLEAVE[k]];
        }
        let mut out = [0u8; 12];
        for (i, o) in out.iter_mut().enumerate() {
            *o = air[2 * i] << 1 | air[2 * i + 1];
        }
        out
    }

    #[test]
    fn tact_roundtrip_with_one_error() {
        let p = [1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 1, 0, 0, 1, 0, 1, 1];
        let mut d = make(true, 1, 3, &p);
        let c = decode_cach(&d).unwrap();
        assert_eq!((c.tact.access, c.tact.slot, c.tact.lcss), (true, 1, 3));
        assert_eq!(c.payload, p);
        d[0] ^= 2;
        assert_eq!(decode_cach(&d).unwrap().tact.corrected, 1);
    }

    #[test]
    fn short_lc_system_parameters_extract_network_and_site() {
        // Small model, network 2, site 5, flag 1.
        let data = (1u32 << 22) | (1u32 << 15) | (4u32 << 10) | (1u32 << 9);
        let slc = ShortLc { slco: 2, data };
        let parms = slc.system_parms().unwrap();
        assert_eq!((parms.network, parms.site, parms.flag), (2, 5, true));
        assert_eq!(
            slc.describe(),
            "SLC C_SYS_Parms: Small  network 2 site 5  flag 1"
        );
        assert!(ShortLc { slco: 0, data }.system_parms().is_none());
    }

    #[test]
    fn short_lc_assembles_from_four_cach() {
        // SLCO 0xA (Con+ control channel) network 5, site 9.
        let mut info = Vec::new();
        info.extend(super::super::crc::u64_to_bits(0xA, 4));
        info.extend(super::super::crc::u64_to_bits(0, 4));
        info.extend(super::super::crc::u64_to_bits(5, 8));
        info.extend(super::super::crc::u64_to_bits(9, 8));
        info.extend(super::super::crc::u64_to_bits(0, 4));
        let rem = crc8_remainder(&info);
        info.extend(super::super::crc::u64_to_bits(u64::from(rem), 8));
        assert_eq!(info.len(), 36);
        let mut dei = [0u8; 68];
        for g in 0..3 {
            let v = info[12 * g..12 * g + 12]
                .iter()
                .fold(0u32, |w, b| w << 1 | u32::from(*b));
            let w = HAMMING_17_12_3.encode(v);
            for k in 0..17 {
                dei[17 * g + k] = (w >> (16 - k) & 1) as u8;
            }
        }
        for c in 0..17 {
            dei[51 + c] = dei[c] ^ dei[17 + c] ^ dei[34 + c];
        }
        let mut raw = [0u8; 68];
        for i in 0..67 {
            raw[(i * 4) % 67] = dei[i];
        }
        raw[67] = dei[67];
        let mut asm = ShortLcAssembler::default();
        let mut got = None;
        for (j, lcss) in [1u8, 3, 3, 2].into_iter().enumerate() {
            let mut p = [0u8; 17];
            p.copy_from_slice(&raw[17 * j..17 * j + 17]);
            let d = make(false, 0, lcss, &p);
            got = asm.push(&decode_cach(&d).unwrap());
        }
        let slc = got.unwrap();
        assert_eq!(slc.slco, 0xA);
        // A wrong bit in the column parity row: rejected.
        let mut bad = raw;
        bad[(60 * 4) % 67] ^= 1;
        let mut asm = ShortLcAssembler::default();
        let mut got = None;
        for (j, lcss) in [1u8, 3, 3, 2].into_iter().enumerate() {
            let mut p = [0u8; 17];
            p.copy_from_slice(&bad[17 * j..17 * j + 17]);
            got = asm.push(&decode_cach(&make(false, 0, lcss, &p)).unwrap());
        }
        assert_eq!(got, None);
        assert_eq!(slc.describe(), "SLC Con+ control channel: network 5 site 9");
    }
}
