//! ACELP speech decoder (ETSI EN 300 395-2, the TETRA 4.567 kbit/s codec).
//!
//! A faithful, bit-exact translation of the fixed-point reference code distributed with the
//! standard (`sdec_tet.c`, `sub_sc_d.c`, `sub_dsp.c`, `fbas_tet.c`, `fexp_tet.c`,
//! `fmat_tet.c`, `tetra_op.c` and their tables). Only the decoder side is here: the encoder
//! lives in the simulator.
//!
//! The codec works at 8 kHz, 240 samples per 30 ms frame, with a 137-bit serial frame made
//! of 3 split-VQ LSP indices (8+9+9 bits) and, for each of the 4 subframes, a pitch index
//! (8 bits the first, 5 the others), a 14-bit algebraic codebook index, a global pulse sign,
//! a pulse shift and a 6-bit energy index.
//!
//! The fixed-point operators follow the ETSI "basic operators" conventions (Q15 etc.) and
//! saturate exactly like the C reference. They are free functions operating on `i16`/`i32`.

// The codebook tables are included from a generated file.
include!("voice_tables.rs");

type Word16 = i16;
type Word32 = i32;

// Frame constants (sdec_tet.c).
const L_FRAME: usize = 240;
const L_SUBFR: usize = 60;
const P: usize = 10; // LPC order.
const PP1: usize = 11;
const PIT_MIN: Word16 = 20;
const PIT_MAX: Word16 = 143;
const L_INTER: usize = 15;
const PARM_SIZE: usize = 23;

// LPC bandwidth expansion factors for the noise filter (Q15: 0.75, 0.85).
const GAMMA3: Word16 = 24576;
const GAMMA4: Word16 = 27853;

/// Initial LSP values (cosine domain, Q15).
const LSP_INIT: [Word16; P] = [
    30000, 26000, 21000, 15000, 8000, 0, -8000, -15000, -21000, -26000,
];

//------------------------------------------------------------------------------
// Basic operators (tetra_op.c).
//------------------------------------------------------------------------------

const MIN_32: Word32 = i32::MIN;
const MAX_32: Word32 = i32::MAX;
const MIN_16: Word16 = i16::MIN;
const MAX_16: Word16 = i16::MAX;

#[inline]
fn sature(x: Word32) -> Word16 {
    if x > 0x7fff {
        MAX_16
    } else if x < -0x8000 {
        MIN_16
    } else {
        x as Word16
    }
}

#[inline]
fn add(a: Word16, b: Word16) -> Word16 {
    sature(Word32::from(a) + Word32::from(b))
}

#[inline]
fn sub(a: Word16, b: Word16) -> Word16 {
    sature(Word32::from(a) - Word32::from(b))
}

#[inline]
fn mult(a: Word16, b: Word16) -> Word16 {
    sature((Word32::from(a) * Word32::from(b)) >> 15)
}

#[inline]
fn extract_h(l: Word32) -> Word16 {
    (l >> 16) as Word16
}

#[inline]
fn extract_l(l: Word32) -> Word16 {
    l as Word16
}

#[inline]
fn shr(v: Word16, n: Word16) -> Word16 {
    if n < 0 {
        shl(v, -n)
    } else if n >= 15 {
        if v < 0 { -1 } else { 0 }
    } else {
        v >> n
    }
}

#[inline]
fn shl(v: Word16, n: Word16) -> Word16 {
    if n < 0 {
        shr(v, -n)
    } else {
        let result = Word32::from(v).wrapping_mul(1i32.wrapping_shl(n as u32));
        if (n > 15 && v != 0) || result != Word32::from(result as Word16) {
            if v > 0 { MAX_16 } else { MIN_16 }
        } else {
            result as Word16
        }
    }
}

#[inline]
fn round_(l: Word32) -> Word16 {
    extract_h(l_add(l, 0x8000))
}

#[inline]
fn norm_l(l: Word32) -> Word16 {
    if l == 0 {
        0
    } else if l == -1 {
        31
    } else {
        let mut x = if l < 0 { !l } else { l };
        let mut n = 0;
        while x < 0x4000_0000 {
            x <<= 1;
            n += 1;
        }
        n
    }
}

#[inline]
fn l_add(a: Word32, b: Word32) -> Word32 {
    let out = a.wrapping_add(b);
    if ((a ^ b) & MIN_32) == 0 && ((out ^ a) & MIN_32) != 0 {
        if a < 0 { MIN_32 } else { MAX_32 }
    } else {
        out
    }
}

#[inline]
fn l_sub(a: Word32, b: Word32) -> Word32 {
    let out = a.wrapping_sub(b);
    if ((a ^ b) & MIN_32) != 0 && ((out ^ a) & MIN_32) != 0 {
        if a < 0 { MIN_32 } else { MAX_32 }
    } else {
        out
    }
}

#[inline]
fn l_negate(a: Word32) -> Word32 {
    if a == MIN_32 { MAX_32 } else { -a }
}

#[inline]
fn l_deposit_h(v: Word16) -> Word32 {
    Word32::from(v) << 16
}

#[inline]
fn l_deposit_l(v: Word16) -> Word32 {
    Word32::from(v)
}

#[inline]
fn l_mult(a: Word16, b: Word16) -> Word32 {
    let out = Word32::from(a) * Word32::from(b);
    if out != 0x4000_0000 { out * 2 } else { MAX_32 }
}

#[inline]
fn l_mult0(a: Word16, b: Word16) -> Word32 {
    Word32::from(a) * Word32::from(b)
}

#[inline]
fn l_mac(c: Word32, a: Word16, b: Word16) -> Word32 {
    l_add(c, l_mult(a, b))
}

#[inline]
fn l_mac0(c: Word32, a: Word16, b: Word16) -> Word32 {
    l_add(c, l_mult0(a, b))
}

#[inline]
fn l_msu(c: Word32, a: Word16, b: Word16) -> Word32 {
    l_sub(c, l_mult(a, b))
}

#[inline]
fn l_msu0(c: Word32, a: Word16, b: Word16) -> Word32 {
    l_sub(c, l_mult0(a, b))
}

#[inline]
fn l_shl(v: Word32, n: Word16) -> Word32 {
    if n <= 0 {
        l_shr(v, -n)
    } else {
        let mut x = v;
        for _ in 0..n {
            if x > 0x3fff_ffff {
                return MAX_32;
            }
            if x < -0x4000_0000 {
                return MIN_32;
            }
            x *= 2;
        }
        x
    }
}

#[inline]
fn l_shr(v: Word32, n: Word16) -> Word32 {
    if n < 0 {
        l_shl(v, -n)
    } else if n >= 31 {
        if v < 0 { -1 } else { 0 }
    } else {
        v >> n
    }
}

#[inline]
fn l_shr_r(v: Word32, n: Word16) -> Word32 {
    if n > 31 {
        0
    } else {
        let out = l_shr(v, n);
        if n > 0 && (v & (1i32 << (n - 1))) != 0 {
            out.wrapping_add(1)
        } else {
            out
        }
    }
}

//------------------------------------------------------------------------------
// Extended basic functions (fbas_tet.c, fexp_tet.c).
//------------------------------------------------------------------------------

#[inline]
fn add_sh(l: Word32, v: Word16, shift: Word16) -> Word32 {
    l_add(l, Word32::from(v) << shift)
}

#[inline]
fn sub_sh(l: Word32, v: Word16, shift: Word16) -> Word32 {
    l_sub(l, Word32::from(v) << shift)
}

#[inline]
fn sub_sh16(l: Word32, v: Word16) -> Word32 {
    l_sub(l, Word32::from(v) << 16)
}

#[inline]
fn load_sh(v: Word16, shift: Word16) -> Word32 {
    Word32::from(v) << shift
}

#[inline]
fn load_sh16(v: Word16) -> Word32 {
    Word32::from(v) << 16
}

#[inline]
fn store_hi(l: Word32, shift: Word16) -> Word16 {
    extract_l(l_shr(l, 16 - shift))
}

#[inline]
fn bin2int(no_of_bits: usize, bits: &[u8]) -> Word16 {
    let mut value: Word16 = 0;
    for &b in bits.iter().take(no_of_bits) {
        value = shl(value, 1);
        if b == 1 {
            value = add(value, 1);
        }
    }
    value
}

#[inline]
fn l_extract(l: Word32, hi: &mut Word16, lo: &mut Word16) {
    *hi = extract_h(l_shl(l, 1));
    *lo = extract_l(sub_sh(l, *hi, 15));
}

#[inline]
fn mpy_mix(hi1: Word16, lo1: Word16, lo2: Word16) -> Word32 {
    let p1 = extract_h(l_mult0(lo1, lo2));
    let l = l_mult0(hi1, lo2);
    add_sh(l, p1, 1)
}

//------------------------------------------------------------------------------
// Mathematic functions (fmat_tet.c).
//------------------------------------------------------------------------------

#[inline]
fn log2(mut l_x: Word32, exp: &mut Word16, frac: &mut Word16) {
    if l_x <= 0 {
        *exp = 0;
        *frac = 0;
        return;
    }
    let e = norm_l(l_x);
    l_x = l_shl(l_x, e);
    *exp = 30 - e;
    l_x = l_shr(l_x, 9);
    let mut i = extract_h(l_x);
    l_x = l_shr(l_x, 1);
    let a = extract_l(l_x) & 0x7fff;
    i = sub(i, 32);
    let i = i as usize;
    let mut l_y = l_deposit_h(TAB_LOG2[i]);
    let tmp = sub(TAB_LOG2[i], TAB_LOG2[i + 1]);
    l_y = l_msu(l_y, tmp, a);
    *frac = extract_h(l_y);
}

#[inline]
fn pow2(exp: Word16, frac: Word16) -> Word32 {
    let mut l_x = l_deposit_l(frac);
    l_x = l_shl(l_x, 6);
    let i = extract_h(l_x) as usize;
    l_x = l_shr(l_x, 1);
    let a = extract_l(l_x) & 0x7fff;
    let mut l_x = l_deposit_h(TAB_POW2[i]);
    let tmp = sub(TAB_POW2[i], TAB_POW2[i + 1]);
    l_x = l_msu(l_x, tmp, a);
    let e = 30 - exp;
    l_shr_r(l_x, e)
}

//------------------------------------------------------------------------------
// General signal processing (sub_dsp.c).
//------------------------------------------------------------------------------

/// LPC spectral expansion factors: `fac[0] = gamma`, `fac[i] = fac[i-1] * gamma`.
fn fac_pond(gamma: Word16, fac: &mut [Word16; P]) {
    fac[0] = gamma;
    for i in 1..P {
        fac[i] = round_(l_mult(fac[i - 1], gamma));
    }
}

/// Coefficients of F1(z) or F2(z) from the LSPs (Q24, `f` has 6 words).
fn get_lsp_pol(lsp: &[Word16], f: &mut [Word32; 6]) {
    f[0] = load_sh(4096, 12); // f[0] = 1.0 in Q24
    f[1] = sub_sh(0, lsp[0], 10); // f[1] = -2.0*lsp[0]
    let mut lsp_i = 2usize;
    for i in 2..=5 {
        f[i] = f[i - 2];
        let mut k = i;
        for _ in 1..i {
            let (mut hi, mut lo) = (0i16, 0i16);
            l_extract(f[k - 1], &mut hi, &mut lo);
            let t = l_shl(mpy_mix(hi, lo, lsp[lsp_i]), 1);
            f[k] = l_sub(l_add(f[k], f[k - 2]), t);
            k -= 1;
        }
        // The inner loop leaves `k` at 1: f[1] -= 2.0*lsp[lsp_i].
        f[1] = sub_sh(f[1], lsp[lsp_i], 10);
        lsp_i += 2;
    }
}

/// LPC coefficients from the LSPs in the cosine domain (order 10).
fn lsp_az(lsp: &[Word16], a: &mut [Word16]) {
    let mut f1 = [0i32; 6];
    let mut f2 = [0i32; 6];
    get_lsp_pol(&lsp[0..], &mut f1);
    get_lsp_pol(&lsp[1..], &mut f2);
    for i in (1..=5).rev() {
        f1[i] = l_add(f1[i], f1[i - 1]);
        f2[i] = l_sub(f2[i], f2[i - 1]);
    }
    a[0] = 4096;
    let mut j = 10;
    for i in 1..=5 {
        let t = l_add(f1[i], f2[i]);
        a[i] = extract_l(l_shr_r(t, 13));
        let t = l_sub(f1[i], f2[i]);
        a[j] = extract_l(l_shr_r(t, 13));
        j -= 1;
    }
}

/// LPC interpolation for the 4 subframes (a has 44 words, 4 × 11).
fn int_lpc4(lsp_old: &[Word16; P], lsp_new: &[Word16; P], a: &mut [Word16; PP1 * 4]) {
    let mut fac_new = 8192i16; // 1/4
    let mut fac_old = 24576i16; // 3/4
    let mut lsp = [0i16; P];
    let mut j = 0usize;
    while j < 33 {
        for i in 0..P {
            let t = l_mac(l_mult(lsp_old[i], fac_old), lsp_new[i], fac_new);
            lsp[i] = extract_h(t);
        }
        lsp_az(&lsp, &mut a[j..j + PP1]);
        fac_old = sub(fac_old, 8192);
        fac_new = add(fac_new, 8192);
        j += 11;
    }
    lsp_az(lsp_new, &mut a[33..44]);
}

/// Spectral expansion of the LPC coefficients.
fn pond_ai(a: &[Word16], fac: &[Word16; P], a_exp: &mut [Word16; PP1]) {
    a_exp[0] = a[0];
    for i in 1..=P {
        a_exp[i] = round_(l_mult(a[i], fac[i - 1]));
    }
}

/// Energy of the impulse response of 1/A(z) on 60 points (Q20).
fn lpc_gain(a: &[Word16]) -> Word32 {
    let mut h = [0i16; 60];
    h[0] = 1024; // 1.0 in Q10
    // Syn_Filt(a, h, h, 60, &h[1], 0): zero-state synthesis of h itself.
    let mut tmp = [0i16; 80];
    tmp[..P].copy_from_slice(&h[1..1 + P]); // mem = &h[1], which is zero
    for i in 0..60 {
        let mut s = load_sh(h[i], 12);
        for j in 1..=P {
            s = l_msu0(s, a[j], tmp[i + P - j]);
        }
        s = add_sh(s, 1, 11);
        tmp[i + P] = extract_h(l_shl(s, 4));
    }
    let mut ener = 0i32;
    for i in 0..60 {
        ener = l_mac0(ener, tmp[i + P], tmp[i + P]);
    }
    ener
}

//------------------------------------------------------------------------------
// Source codec subroutines (sub_sc_d.c).
//------------------------------------------------------------------------------

/// Fractional interpolation +1/3 with 32 coefficients (Q15 result).
fn inter32_1_3(win: &[Word16]) -> Word16 {
    const COEF: [Word16; 32] = [
        -47, 59, -84, 125, -183, 263, -366, 500, -672, 893, -1185, 1587, -2182, 3179, -5287, 13496,
        27072, -6669, 3688, -2452, 1758, -1304, 981, -739, 553, -407, 294, -207, 142, -96, 66, -49,
    ];
    let mut s = 0i32;
    for i in 0..32 {
        s = l_mac0(s, win[i], COEF[i]);
    }
    round_(l_add(s, s))
}

/// Fractional interpolation -1/3 with 32 coefficients (Q15 result).
fn inter32_m1_3(win: &[Word16]) -> Word16 {
    const COEF: [Word16; 32] = [
        -49, 66, -96, 142, -207, 294, -407, 553, -739, 981, -1304, 1758, -2452, 3688, -6669, 27072,
        13496, -5287, 3179, -2182, 1587, -1185, 893, -672, 500, -366, 263, -183, 125, -84, 59, -47,
    ];
    let mut s = 0i32;
    for i in 0..32 {
        s = l_mac0(s, win[i], COEF[i]);
    }
    round_(l_add(s, s))
}

/// Split-VQ LSP decoding (3 codebooks).
fn d_lsp334(indice: &[Word16; 3], lsp: &mut [Word16; P], lsp_old: &[Word16; P]) {
    let p = indice[0] as usize * 3;
    lsp[0] = DICO1_CLSP[p];
    lsp[1] = DICO1_CLSP[p + 1];
    lsp[2] = DICO1_CLSP[p + 2];

    let p = indice[1] as usize * 3;
    lsp[3] = DICO2_CLSP[p];
    lsp[4] = DICO2_CLSP[p + 1];
    lsp[5] = DICO2_CLSP[p + 2];

    let p = indice[2] as usize * 4;
    lsp[6] = DICO3_CLSP[p];
    lsp[7] = DICO3_CLSP[p + 1];
    lsp[8] = DICO3_CLSP[p + 2];
    lsp[9] = DICO3_CLSP[p + 3];

    // Minimum distance between lsp[2] and lsp[3].
    let mut temp = sub(917, lsp[2]);
    temp = add(temp, lsp[3]);
    if temp > 0 {
        temp = shr(temp, 1);
        lsp[2] = add(lsp[2], temp);
        lsp[3] = sub(lsp[3], temp);
    }
    // Minimum distance between lsp[5] and lsp[6].
    let mut temp = sub(1245, lsp[5]);
    temp = add(temp, lsp[6]);
    if temp > 0 {
        temp = shr(temp, 1);
        lsp[5] = add(lsp[5], temp);
        lsp[6] = sub(lsp[6], temp);
    }
    // Keep the old values if out of order.
    let mut out_of_order = false;
    for i in 0..9 {
        if lsp[i] <= lsp[i + 1] {
            out_of_order = true;
        }
    }
    if out_of_order {
        lsp.copy_from_slice(lsp_old);
    }
}

/// Decode the innovative codebook (4 pulses). `f` is the 124-word buffer whose first 64 words
/// are zero and `f[64..]` is the noise filter `F[]`.
fn d_d4i60(index: Word16, sign: Word16, shift: Word16, f: &[Word16], cod: &mut [Word16; L_SUBFR]) {
    const Q11_GAIN_I0: Word16 = 2896;
    let pos0 = shl(index & 31, 1) as usize;
    let pos1 = add(shr(index & 224, 2), 2) as usize;
    let pos2 = add(shr(index & 1792, 5), 4) as usize;
    let pos3 = add(shr(index & 14336, 8), 6) as usize;
    let shift = shift as usize;
    for (i, c) in cod.iter_mut().enumerate() {
        let base = 64 + i - shift;
        let mut l = l_mult0(f[base - pos0], Q11_GAIN_I0);
        l = sub_sh(l, f[base - pos1], 11);
        l = add_sh(l, f[base - pos2], 11);
        l = sub_sh(l, f[base - pos3], 11);
        if sign != 0 {
            l = l_negate(l);
        }
        *c = store_hi(l, 5);
    }
}

/// Decode the pitch and codebook gains (Q12).
fn dec_ener(
    index: Word16,
    bfi: Word16,
    a: &[Word16],
    prd_lt: &[Word16],
    code: &[Word16],
    last_ener_pit: &mut Word16,
    last_ener_cod: &mut Word16,
) -> (Word16, Word16) {
    // Energy of the impulse response of 1/A(z).
    let mut l_tmp = lpc_gain(a);
    let exp_lpc = norm_l(l_tmp);
    let ener_lpc = extract_h(l_shl(l_tmp, exp_lpc));

    // Energy of the adaptive codebook.
    l_tmp = 1;
    for &x in prd_lt {
        l_tmp = l_mac0(l_tmp, x, x);
    }
    let mut exp_plt = norm_l(l_tmp);
    let ener_plt = extract_h(l_shl(l_tmp, exp_plt));

    // ener_plt = Log2(ener_plt * ener_lpc).
    l_tmp = l_mult0(ener_plt, ener_lpc);
    exp_plt = add(exp_plt, exp_lpc);
    let (mut exp, mut frac) = (0i16, 0i16);
    log2(l_tmp, &mut exp, &mut frac);
    l_tmp = load_sh16(exp);
    l_tmp = add_sh(l_tmp, frac, 1);
    l_tmp = sub_sh16(l_tmp, exp_plt);
    l_tmp = add_sh(l_tmp, 1710, 8); // +6.68 in Q16
    l_tmp = l_shr(l_tmp, 8);
    let ener_plt = extract_l(l_tmp);

    // Energy coming from the code.
    l_tmp = 0;
    for &x in code {
        l_tmp = l_mac0(l_tmp, x, x);
    }
    let ener_c = extract_h(l_tmp);
    l_tmp = l_mult0(ener_c, ener_lpc);
    log2(l_tmp, &mut exp, &mut frac);
    l_tmp = load_sh16(exp);
    l_tmp = add_sh(l_tmp, frac, 1);
    l_tmp = sub_sh16(l_tmp, exp_lpc);
    l_tmp = sub_sh(l_tmp, 4434, 8); // -17.32 in Q16
    l_tmp = l_shr(l_tmp, 8);
    let ener_c = extract_l(l_tmp);

    if bfi != 0 {
        *last_ener_pit = {
            let v = sub(*last_ener_pit, 128);
            if v < 0 { 0 } else { v }
        };
        *last_ener_cod = {
            let v = sub(*last_ener_cod, 128);
            if v < 0 { 0 } else { v }
        };
    } else {
        // pred_pit = 0.50*last_ener_pit + 0.25*last_ener_cod - 3.0 (Q8).
        let mut l = load_sh(*last_ener_pit, 8);
        l = add_sh(l, *last_ener_cod, 7);
        l = sub_sh(l, 768, 9);
        if l < 0 {
            l = 0;
        }
        let pred_pit = store_hi(l, 7);
        // pred_cod = 0.50*last_ener_cod + 0.25*last_ener_pit - 3.0.
        let mut l = load_sh(*last_ener_cod, 8);
        l = add_sh(l, *last_ener_pit, 7);
        l = sub_sh(l, 768, 9);
        if l < 0 {
            l = 0;
        }
        let pred_cod = store_hi(l, 7);

        let j = shl(index, 1) as usize;
        *last_ener_pit = add(T_QUA_ENER[j], pred_pit);
        *last_ener_cod = add(T_QUA_ENER[j + 1], pred_cod);
        if *last_ener_pit > 6912 {
            *last_ener_pit = 6912;
        }
        if *last_ener_cod > 6400 {
            *last_ener_cod = 6400;
        }
    }

    // gain_pit = pow2(0.5*(last_ener_pit - ener_plt)) saturating to 1.2 (Q12).
    let mut l = load_sh(*last_ener_pit, 6);
    l = sub_sh(l, ener_plt, 6);
    l = add_sh(l, 12, 15);
    let (mut e, mut f) = (0i16, 0i16);
    l_extract(l, &mut e, &mut f);
    let mut gain_pit_l = pow2(e, f);
    if gain_pit_l > 4915 {
        gain_pit_l = 4915;
    }
    let gain_pit = extract_l(gain_pit_l);

    // gain_cod = pow2(0.5*(last_ener_cod - ener_c)).
    let mut l = load_sh(*last_ener_cod, 6);
    l = sub_sh(l, ener_c, 6);
    let (mut e, mut f) = (0i16, 0i16);
    l_extract(l, &mut e, &mut f);
    let gain_cod = extract_l(pow2(e, f));

    (gain_pit, gain_cod)
}

/// Serial bits (137 + bfi) to parameters (bfi + 23).
fn bits2prm(bits: &[u8], prm: &mut [Word16; 24]) {
    const BITNO: [usize; 23] = [
        8, 9, 9, // split VQ LSP
        8, 14, 1, 1, 6, // subframe 1
        5, 14, 1, 1, 6, // subframe 2
        5, 14, 1, 1, 6, // subframe 3
        5, 14, 1, 1, 6, // subframe 4
    ];
    prm[0] = Word16::from(bits[0]); // BFI
    let mut offset = 1usize;
    for (i, &n) in BITNO.iter().enumerate() {
        prm[i + 1] = bin2int(n, &bits[offset..offset + n]);
        offset += n;
    }
}

/// Post-processing: multiply the output speech by two with saturation.
fn post_process(signal: &mut [Word16]) {
    for s in signal {
        *s = add(*s, *s);
    }
}

//------------------------------------------------------------------------------
// Decoder state and entry point.
//------------------------------------------------------------------------------

/// Buffer layout for the excitation history. The interpolation filters read up to
/// `T0 + 16` samples of history, so a 16-sample zero pad precedes the 158 samples kept
/// between frames. `OFF` is where the current frame's excitation starts.
const HIST: usize = PIT_MAX as usize + L_INTER + 16; // 174
const OFF: usize = HIST;
const BUF_LEN: usize = HIST + L_FRAME; // 414
/// Number of history samples carried between frames.
const KEEP: usize = PIT_MAX as usize + L_INTER; // 158

/// A TETRA ACELP speech decoder (8 kHz output).
pub struct AcelpDecoder {
    exc: [Word16; BUF_LEN],
    lspold: [Word16; P],
    lspnew: [Word16; P],
    mem_syn: [Word16; P],
    old_parm: [Word16; PARM_SIZE],
    old_t0: Word16,
    last_ener_cod: Word16,
    last_ener_pit: Word16,
    f_gamma3: [Word16; P],
    f_gamma4: [Word16; P],
}

impl Default for AcelpDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl AcelpDecoder {
    pub fn new() -> Self {
        let mut d = AcelpDecoder {
            exc: [0; BUF_LEN],
            lspold: LSP_INIT,
            lspnew: [0; P],
            mem_syn: [0; P],
            old_parm: [0; PARM_SIZE],
            old_t0: 60,
            last_ener_cod: 0,
            last_ener_pit: 0,
            f_gamma3: [0; P],
            f_gamma4: [0; P],
        };
        fac_pond(GAMMA3, &mut d.f_gamma3);
        fac_pond(GAMMA4, &mut d.f_gamma4);
        d
    }

    /// Decode one 137-bit codec frame (`bits` plus a BFI in `bfi`) into `out` (240 samples).
    pub fn decode(&mut self, bits: &[u8; 137], bfi: bool, out: &mut [i16; L_FRAME]) {
        let mut serial = [0u8; 138];
        serial[0] = u8::from(bfi);
        serial[1..].copy_from_slice(bits);

        let mut prm = [0i16; 24];
        bits2prm(&serial, &mut prm);

        let bfi = prm[0];
        let lsp_indice = [prm[1], prm[2], prm[3]];

        if bfi == 0 {
            d_lsp334(&lsp_indice, &mut self.lspnew, &self.lspold);
            self.old_parm.copy_from_slice(&prm[1..24]);
        } else {
            for i in 1..P {
                self.lspnew[i] = self.lspold[i];
            }
            prm[1..24].copy_from_slice(&self.old_parm);
        }

        let subframe_params = &prm[4..24];

        // LPC interpolation for the 4 subframes.
        let mut a_t = [0i16; PP1 * 4];
        int_lpc4(&self.lspold, &self.lspnew, &mut a_t);
        self.lspold = self.lspnew;

        let mut ap3 = [0i16; PP1];
        let mut ap4 = [0i16; PP1];
        let mut code = [0i16; L_SUBFR];
        let mut last_t0 = self.old_t0;
        let mut t0_min = 0i16;

        for (i_subfr, chunk) in subframe_params.as_chunks::<5>().0.iter().enumerate() {
            let index = chunk[0];
            let (t0, t0_frac) = if i_subfr == 0 {
                if bfi == 0 {
                    if index < 197 {
                        let i = mult(add(index, 2), 10923);
                        let t0 = add(i, 19);
                        let i = sub(58, add(t0, add(t0, t0)));
                        (t0, add(index, i))
                    } else {
                        (sub(index, 112), 0)
                    }
                } else {
                    (self.old_t0, 0)
                }
            } else if bfi == 0 {
                let i = sub(mult(add(index, 2), 10923), 1);
                (add(t0_min, i), sub(index, add(add(i, add(i, i)), 2)))
            } else {
                (self.old_t0, 0)
            };

            if i_subfr == 0 {
                let mut m = sub(t0, 5);
                if m < PIT_MIN {
                    m = PIT_MIN;
                }
                let mut mx = add(m, 9);
                if mx > PIT_MAX {
                    mx = PIT_MAX;
                    m = sub(mx, 9);
                }
                t0_min = m;
            }
            last_t0 = t0;

            // Adaptive codebook vector into the current subframe.
            let write_base = OFF + i_subfr * L_SUBFR;
            let t0u = t0 as usize;
            if t0_frac == 0 {
                for i in 0..L_SUBFR {
                    let v = self.exc[write_base + i - t0u];
                    self.exc[write_base + i] = v;
                }
            } else if t0_frac == 1 {
                for i in 0..L_SUBFR {
                    let start = write_base + i - t0u - 16;
                    let v = inter32_1_3(&self.exc[start..start + 32]);
                    self.exc[write_base + i] = v;
                }
            } else {
                for i in 0..L_SUBFR {
                    let start = write_base + i - t0u - 15;
                    let v = inter32_m1_3(&self.exc[start..start + 32]);
                    self.exc[write_base + i] = v;
                }
            }

            // Noise filter F[] and algebraic codebook.
            pond_ai(
                &a_t[i_subfr * PP1..i_subfr * PP1 + PP1],
                &self.f_gamma3,
                &mut ap3,
            );
            pond_ai(
                &a_t[i_subfr * PP1..i_subfr * PP1 + PP1],
                &self.f_gamma4,
                &mut ap4,
            );

            let mut fbuf = [0i16; 64 + L_SUBFR];
            fbuf[64..64 + PP1].copy_from_slice(&ap3);
            // Syn_Filt(Ap4, F, F, L_subfr, &F[pp1], 0): zero-state, in place.
            let mut tmp = [0i16; 80];
            // mem = F[11..21] which was just zeroed.
            for i in 0..L_SUBFR {
                let mut s = load_sh(fbuf[64 + i], 12);
                for j in 1..=P {
                    s = l_msu0(s, ap4[j], tmp[i + P - j]);
                }
                s = add_sh(s, 1, 11);
                tmp[i + P] = extract_h(l_shl(s, 4));
            }
            fbuf[64..64 + L_SUBFR].copy_from_slice(&tmp[P..P + L_SUBFR]);
            // Pitch contribution with a fixed gain of 0.8.
            for i in t0u..L_SUBFR {
                let temp = mult(fbuf[64 + i - t0u], 26216);
                fbuf[64 + i] = add(fbuf[64 + i], temp);
            }

            d_d4i60(chunk[1], chunk[2], chunk[3], &fbuf, &mut code);

            // Gains.
            let (gain_pit, gain_code) = dec_ener(
                chunk[4],
                bfi,
                &a_t[i_subfr * PP1..i_subfr * PP1 + PP1],
                &self.exc[write_base..write_base + L_SUBFR],
                &code,
                &mut self.last_ener_pit,
                &mut self.last_ener_cod,
            );

            // Total excitation: exc = gain_pit*exc + gain_code*code (Q12 -> Q0).
            for (i, &c) in code.iter().enumerate() {
                let l = l_mac0(l_mult0(self.exc[write_base + i], gain_pit), c, gain_code);
                self.exc[write_base + i] = extract_l(l_shr_r(l, 12));
            }

            // Synthesis.
            let exc_sub = self.exc[write_base..write_base + L_SUBFR].to_vec();
            let mut y = [0i16; L_SUBFR];
            let mut tmp = [0i16; 80];
            tmp[..P].copy_from_slice(&self.mem_syn);
            for i in 0..L_SUBFR {
                let mut s = load_sh(exc_sub[i], 12);
                for j in 1..=P {
                    s = l_msu0(s, a_t[i_subfr * PP1 + j], tmp[i + P - j]);
                }
                s = add_sh(s, 1, 11);
                tmp[i + P] = extract_h(l_shl(s, 4));
            }
            y.copy_from_slice(&tmp[P..P + L_SUBFR]);
            out[i_subfr * L_SUBFR..i_subfr * L_SUBFR + L_SUBFR].copy_from_slice(&y);
            self.mem_syn.copy_from_slice(&tmp[L_SUBFR..L_SUBFR + P]);
        }

        // Shift the excitation history left by one frame.
        for i in 0..KEEP {
            self.exc[16 + i] = self.exc[OFF + L_FRAME - KEEP + i];
        }
        self.old_t0 = last_t0;

        post_process(out);
    }
}

#[cfg(test)]
mod tests {
    use super::AcelpDecoder;

    include!("voice_vectors.rs");

    #[test]
    fn decodes_the_reference_frames_bit_exactly() {
        // The vectors come from the ETSI reference `scoder` on a synthetic speech input; the
        // decoder must reproduce the reference synthesis sample for sample.
        let mut dec = AcelpDecoder::new();
        for (bits, pcm) in [
            (&FRAME_0_BITS, &FRAME_0_PCM),
            (&FRAME_1_BITS, &FRAME_1_PCM),
            (&FRAME_2_BITS, &FRAME_2_PCM),
            (&FRAME_3_BITS, &FRAME_3_PCM),
            (&FRAME_4_BITS, &FRAME_4_PCM),
        ] {
            let mut out = [0i16; 240];
            dec.decode(bits, false, &mut out);
            assert_eq!(&out, pcm);
        }
    }

    #[test]
    fn full_voice_loop_is_bit_exact() {
        // The whole chain: codec frames -> TCH/S channel (generator encoder) -> channel decode
        // -> ACELP decode -> PCM, compared to the reference synthesis.
        let mut dec = AcelpDecoder::new();
        for (f0, f1, p0, p1) in [
            (&FRAME_0_BITS, &FRAME_1_BITS, &FRAME_0_PCM, &FRAME_1_PCM),
            (&FRAME_2_BITS, &FRAME_3_BITS, &FRAME_2_PCM, &FRAME_3_PCM),
        ] {
            let coded = heterodyne_sim::tetra_codes::encode_tch_full(&[*f0, *f1]);
            let got = super::super::coding::decode_tch_full(&coded);
            assert_eq!(got.bfi, vec![false, false]);
            for (frame, pcm) in [(0, p0), (1, p1)] {
                let mut out = [0i16; 240];
                dec.decode(&got.frames[frame], false, &mut out);
                assert_eq!(&out, pcm);
            }
        }
    }
}
