//! Rate 3/4 trellis code of DMR data continuation blocks (ETSI TS 102 361-1, B.2.4).

/// Branch sequences of the 8-state trellis.
const BRANCH: u64 = 0xc30f_965a_4b87_1ed2;

fn branch_dibits(state: u8, tribit: u8) -> u8 {
    let state = state & 7;
    let shift = (state & 1) * 2 + (state & 4);
    let seq = ((state >> 1) ^ (state >> 2)) & 1;
    ((BRANCH >> (32 * u32::from(seq) + 4 * u32::from((tribit + shift) & 7))) & 0xF) as u8
}

fn deinterleave(bits: &[u8; 196]) -> [u8; 98] {
    let mut bytes = [0u8; 25];
    for (i, b) in bytes.iter_mut().enumerate() {
        let mut v = 0u8;
        for k in 0..8 {
            let idx = i * 8 + k;
            if idx < 196 {
                v = v << 1 | (bits[idx] & 1);
            } else {
                v <<= 1;
            }
        }
        *b = v;
    }
    let mut d = [0u8; 98];
    let mut i = 0usize;
    for r in (0..8).step_by(2) {
        let mut j = r;
        while j < 98 {
            let b = bytes[i >> 2] >> (4 - 2 * (i & 3));
            d[j] = (b >> 2) & 3;
            d[j + 1] = b & 3;
            i += 2;
            j += 8;
        }
    }
    d
}

/// Decodes the 196 burst information bits into the 18 trellis payload octets, or `None` if
/// the trellis path does not end in the zero state.
pub fn decode(bits: &[u8; 196]) -> Option<[u8; 18]> {
    let d = deinterleave(bits);
    const INF: i32 = i32::MAX / 4;
    let mut costs = [INF; 8];
    costs[0] = 0;
    // For each step k, state and input, the predecessor state and the input.
    let mut prev_state = [[0u8; 8]; 49];
    let mut prev_input = [[0u8; 8]; 49];
    for k in 0..49 {
        let mut next = [INF; 8];
        for (state, &state_cost) in costs.iter().enumerate() {
            if state_cost >= INF {
                continue;
            }
            let inputs: &[u8] = if k == 48 {
                &[0]
            } else {
                &[0, 1, 2, 3, 4, 5, 6, 7]
            };
            for &input in inputs {
                let pair = branch_dibits(state as u8, input);
                let cost = i32::from(d[2 * k] != pair >> 2) + i32::from(d[2 * k + 1] != pair & 3);
                let total = state_cost + cost;
                let ns = input as usize;
                if total < next[ns] {
                    next[ns] = total;
                    prev_state[k][ns] = state as u8;
                    prev_input[k][ns] = input;
                }
            }
        }
        costs = next;
    }
    if costs[0] >= INF {
        return None;
    }
    let mut inputs = [0u8; 49];
    let mut state = 0usize;
    for k in (0..49).rev() {
        inputs[k] = prev_input[k][state];
        state = prev_state[k][state] as usize;
    }
    // 48 tribits (144 bits) into 18 octets, MSB first.
    let mut out = [0u8; 18];
    for (k, input) in inputs.iter().take(48).enumerate() {
        let v = input & 7;
        for bit in 0..3 {
            let pos = 3 * k + bit;
            if (v >> (2 - bit)) & 1 == 1 {
                out[pos / 8] |= 0x80 >> (pos % 8);
            }
        }
    }
    Some(out)
}

#[cfg(test)]
/// Encoder used only to cross-check the decoder in unit tests.
pub fn encode(data: &[u8; 18]) -> [u8; 196] {
    let mut state = 0u8;
    let mut d = [0u8; 98];
    for k in 0..49 {
        let input = if k < 48 {
            let pos = 3 * k;
            let hi = u16::from(data[pos / 8]);
            let lo = data.get(pos / 8 + 1).copied().unwrap_or(0);
            let v = (hi << 8 | u16::from(lo)) >> (13 - (pos & 7));
            (v & 7) as u8
        } else {
            0
        };
        let pair = branch_dibits(state, input);
        d[2 * k] = pair >> 2;
        d[2 * k + 1] = pair & 3;
        state = input;
    }
    let mut bytes = [0u8; 25];
    let mut i = 0usize;
    for r in (0..8).step_by(2) {
        let mut j = r;
        while j < 98 {
            let pair = (d[j] << 2) | d[j + 1];
            if i & 3 == 0 {
                bytes[i >> 2] |= (pair & 0xF) << 4;
            } else {
                bytes[i >> 2] |= pair & 0xF;
            }
            i += 2;
            j += 8;
        }
    }
    let mut bits = [0u8; 196];
    for (idx, bit) in bits.iter_mut().enumerate() {
        *bit = (bytes[idx / 8] >> (7 - idx % 8)) & 1;
    }
    bits
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trellis_roundtrip_and_single_dibit_error() {
        let data: [u8; 18] = [
            0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
            0x77, 0x88, 0x99, 0xAA,
        ];
        let bits = encode(&data);
        assert_eq!(decode(&bits), Some(data));
        let mut damaged = bits;
        // Flip one transmitted bit in the middle.
        damaged[70] ^= 1;
        assert_eq!(decode(&damaged), Some(data));
    }
}
