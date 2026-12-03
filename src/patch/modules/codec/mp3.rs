//! (v0.8.140) MP3: MPEG-1 Layer III (ISO/IEC 11172-3), written here (encoder and decoder).
//! (v0.8.142) And MPEG-2 Layer III at the lower rates (ISO/IEC 13818-3: 22.05 / 24 / 16 kHz,
//! one granule a frame, the scalefactors in four partitions) and MPEG-2.5 (11.025 / 12 / 8 kHz)
//! — LAME codes a low bitrate there (see `lame_out_rate`).
//!
//! Encoder: the polyphase filterbank, then per subband an MDCT over two granules (576 lines a
//! granule) with long, start, short (3 × 192 lines) or stop windows and the aliasing
//! butterflies; block switching on attacks (the input high-passed at fs / 4, nine sub-blocks a
//! granule, a sub-block's peak 4.4 × the one two before — as LAME); the psychoacoustic model
//! (`psy`, model 2) per granule, long and short, giving each scalefactor band its allowed
//! noise (with the threshold in quiet); the encoder's low-pass by bitrate (LAME's table, × 1.5
//! for mono); quantisation |xr|^¾ with the global gain and scalefactors found by the
//! standard's two loops — the inner one the gain that fits the bits, the outer one amplifying
//! the bands whose noise is over their allowance until none is, or the scalefactors run out —
//! the Huffman code lengths of the standard's tables counted per region (the reference
//! encoder's region division, the cheapest table per region, count1 table A or B) and the
//! scalefactors' lengths; CBR frames with padding; the bit reservoir (LAME's targets: the
//! perceptual entropy decides a granule's share, at most 60 % of the reservoir; 10 % saved
//! while it is not full); joint stereo (mid / side) for the sound when its sides are alike.
//!
//! Decoder: dequantisation |ix|^(4/3)·2^((gain − 210)/4)·2^(−scalefactor), the inverse
//! butterflies, IMDCT with the windows and overlap, the polyphase synthesis.
//!
//! In parallel: the granules' analysis runs in groups, each warmed on the granules before it
//! (filterbank, the model's two spectra before, the block types run in order first) — exactly
//! the sequential state; the rate control runs in groups of whole reservoir chunks (v0.8.141:
//! the reservoir starts again every CHUNK frames from a model's level it never falls below —
//! see CHUNK); the decoder's groups are warmed on the two granules before.

use super::mp3tab::*;
use super::pqmf::{self, Synth};
use super::psy::{self, Psy};
use super::Engine;
use rayon::prelude::*;
use std::sync::OnceLock;

const NORM: u8 = 0;
const START: u8 = 1;
const SHORT: u8 = 2;
const STOP: u8 = 3;
/// Engine stream index of the first input sample (zeros before it).
const PAD: u64 = 4096;
/// Masking offsets (dB) for tonal / noise-like partitions: LAME's (its model's 8 … 17.3 dB
/// signal-to-mask range), not model 2's 29 / 6 — measured against LAME 3.100 (DECISIONS 382).
const TMN: f32 = 17.3;
const NMT: f32 = 8.0;
/// The coder's delay (samples): polyphase analysis and synthesis 481, MDCT overlap 576.
pub const DELAY: usize = 481 + 576;
/// LAME's low-pass by total bitrate (kbps, Hz).
const LOWPASS: [(u32, f64); 17] = [
    (8, 2000.0), (16, 3700.0), (24, 3900.0), (32, 5500.0), (40, 7000.0), (48, 7500.0), (56, 10000.0), (64, 11000.0), (80, 13500.0), (96, 15100.0), (112, 15600.0), (128, 17000.0), (160, 17500.0), (192, 18600.0), (224, 19400.0), (256, 19700.0), (320, 20500.0),
];

/// LAME's entry of `LOWPASS` for a bitrate (its nearestBitrateFullIndex: the nearer of the two
/// around it, a tie the upper).
fn lowpass_entry(kbps: u32) -> usize {
    for i in 0..16 {
        let (lo, hi) = (LOWPASS[i].0, LOWPASS[i + 1].0);
        if hi > kbps {
            return if hi - kbps > kbps.saturating_sub(lo) { i } else { i + 1 };
        }
    }
    16
}

/// LAME's low-pass for a CBR bitrate (Hz, before the output rate's limits): its table's, × 1.5
/// for mono.
pub fn lame_lowpass(kbps: u32, ch: usize) -> f64 {
    LOWPASS[lowpass_entry(kbps)].1 * if ch == 1 { 1.5 } else { 1.0 }
}

/// The rate LAME 3.100 codes a CBR bitrate at when no output rate is asked for (its command
/// line's default, lame_init_params): the low-pass (at most half the input rate), then
/// optimum_samplefreq — mono from 44.1 kHz: 8 kbps → 8 kHz (MPEG-2.5), 16 and 24 → 16 kHz,
/// 32 → 22.05 kHz, 40 → 24 kHz (MPEG-2), 48 and 56 → 32 kHz, from 64 on 44.1 kHz (measured
/// with LAME 3.100 itself).
pub fn lame_out_rate(kbps: u32, ch: usize, fs_in: f64) -> f64 {
    let mut lp = lame_lowpass(kbps, ch);
    if 2.0 * lp > fs_in {
        lp = fs_in / 2.0;
    }
    let (lp, fin) = (lp as i32, fs_in as i32);
    // the input's own rate (the nearest MPEG rate at or under it)
    let mut s = [48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000].into_iter().find(|&r| fin >= r).unwrap_or(44100);
    // the rate for the low-pass ("if possible, sfb21 should NOT be used")
    for (edge, r) in [(15960, 44100), (15250, 32000), (11220, 24000), (9970, 22050), (7230, 16000), (5420, 12000), (4510, 11025), (3970, 8000)] {
        if lp <= edge {
            s = r;
        }
    }
    if fin < s {
        // a valid rate just above the input's (no upsampling past it)
        s = [(44100, 48000), (32000, 44100), (24000, 32000), (22050, 24000), (16000, 22050), (12000, 16000), (11025, 12000), (8000, 11025)].into_iter().find(|&(above, _)| fin > above).map_or(8000, |p| p.1);
    }
    s as f64
}

struct Tabs {
    /// Long windows by block type (0, 1, 3; 2 unused), the short window.
    win: [[f32; 36]; 4],
    win_s: [f32; 12],
    cos_l: [[f32; 36]; 18],
    cos_s: [[f32; 12]; 6],
    cs: [f32; 8],
    ca: [f32; 8],
    /// |ix|^(4/3).
    pow43: Vec<f32>,
}

fn tabs() -> &'static Tabs {
    static T: OnceLock<Tabs> = OnceLock::new();
    T.get_or_init(|| {
        let pi = std::f64::consts::PI;
        let mut win = [[0.0f32; 36]; 4];
        for i in 0..36 {
            win[0][i] = (pi / 36.0 * (i as f64 + 0.5)).sin() as f32;
        }
        for i in 0..36 {
            win[1][i] = match i {
                0..=17 => (pi / 36.0 * (i as f64 + 0.5)).sin(),
                18..=23 => 1.0,
                24..=29 => (pi / 12.0 * (i as f64 - 18.0 + 0.5)).sin(),
                _ => 0.0,
            } as f32;
            win[3][i] = match i {
                0..=5 => 0.0,
                6..=11 => (pi / 12.0 * (i as f64 - 6.0 + 0.5)).sin(),
                12..=17 => 1.0,
                _ => (pi / 36.0 * (i as f64 + 0.5)).sin(),
            } as f32;
        }
        let mut win_s = [0.0f32; 12];
        for (i, w) in win_s.iter_mut().enumerate() {
            *w = (pi / 12.0 * (i as f64 + 0.5)).sin() as f32;
        }
        let mut cos_l = [[0.0f32; 36]; 18];
        for (k, row) in cos_l.iter_mut().enumerate() {
            for (i, v) in row.iter_mut().enumerate() {
                *v = (pi / 72.0 * (2 * i + 1 + 18) as f64 * (2 * k + 1) as f64).cos() as f32;
            }
        }
        let mut cos_s = [[0.0f32; 12]; 6];
        for (k, row) in cos_s.iter_mut().enumerate() {
            for (i, v) in row.iter_mut().enumerate() {
                *v = (pi / 24.0 * (2 * i + 1 + 6) as f64 * (2 * k + 1) as f64).cos() as f32;
            }
        }
        let c = [-0.6, -0.535, -0.33, -0.185, -0.095, -0.041, -0.0142, -0.0037f64];
        let mut cs = [0.0f32; 8];
        let mut ca = [0.0f32; 8];
        for i in 0..8 {
            let s = (1.0 + c[i] * c[i]).sqrt();
            cs[i] = (1.0 / s) as f32;
            ca[i] = (c[i] / s) as f32;
        }
        let pow43 = (0..8207).map(|i| (i as f64).powf(4.0 / 3.0) as f32).collect();
        Tabs { win, win_s, cos_l, cos_s, cs, ca, pow43 }
    })
}

/// 2^(x / 4).
#[inline(always)]
fn p2q(x: i32) -> f32 {
    (0.25 * x as f32).exp2()
}

// ---------------------------------------------------------------------------
// Huffman bit counting
// ---------------------------------------------------------------------------

/// The code lengths packed for counting a region in one pass (as LAME's): per group of
/// candidate tables (by the region's largest value) the tables' lengths in 16-bit fields of
/// one word, by x · dim + y; the escape families (16 and 24) by min(x, 15) · 16 + min(y, 15);
/// count1 tables A and B. (A region of at most 288 pairs sums under 2¹⁶ in every field.)
struct Huff {
    groups: [(Vec<u64>, usize, usize); 6],
    esc: Vec<u32>,
    c1: [u32; 16],
}

fn huff() -> &'static Huff {
    static H: OnceLock<Huff> = OnceLock::new();
    H.get_or_init(|| {
        let group = |ts: &[usize]| -> (Vec<u64>, usize, usize) {
            let dim = BIG[ts[0]].1;
            let v = (0..dim * dim).map(|i| ts.iter().enumerate().fold(0u64, |acc, (k, &t)| acc | (BIG[t].0[i] as u64) << (16 * k))).collect();
            (v, dim, ts.len())
        };
        Huff {
            groups: [group(&[1]), group(&[2, 3]), group(&[5, 6]), group(&[7, 8, 9]), group(&[10, 11, 12]), group(&[13, 15])],
            esc: (0..256).map(|i| T16L[i] as u32 | (T24L[i] as u32) << 16).collect(),
            c1: std::array::from_fn(|i| T32L[i] as u32 | (T33L[i] as u32) << 16),
        }
    })
}

/// Bits of the pairs `ix` with the cheapest table. As LAME: the largest value picks the
/// smallest group of tables that holds it (1; 2–3; 5–6; 7–9; 10–12; 13, 15), counted in one
/// pass; past 15 the escape tables with the fewest linbits of each family.
fn best_bits(ix: &[u32]) -> u32 {
    let mx = ix.iter().copied().max().unwrap_or(0);
    if mx == 0 {
        return 0;
    }
    let h = huff();
    let gi = match mx {
        1 => 0,
        2 => 1,
        3 => 2,
        4 | 5 => 3,
        6 | 7 => 4,
        8..=15 => 5,
        _ => 6,
    };
    if gi < 6 {
        let (tab, dim, n) = (&h.groups[gi].0, h.groups[gi].1, h.groups[gi].2);
        let mut acc = 0u64;
        for p in ix.chunks_exact(2) {
            acc += tab[p[0] as usize * dim + p[1] as usize];
        }
        return (0..n).map(|k| ((acc >> (16 * k)) & 0xFFFF) as u32).min().unwrap_or(0);
    }
    // escape tables: the fewest linbits that reach mx in each family (the lengths count the
    // escape value 15's code; the linbits come with each value from 15 up)
    let need = mx - 15;
    let (mut acc, mut cnt) = (0u32, 0u32);
    for p in ix.chunks_exact(2) {
        let (x, y) = (p[0], p[1]);
        acc += h.esc[(x.min(15) * 16 + y.min(15)) as usize];
        cnt += u32::from(x >= 15) + u32::from(y >= 15);
    }
    let mut best = u32::MAX;
    for (k, fam) in [16usize, 24].into_iter().enumerate() {
        if let Some(t) = (fam..fam + 8).find(|&t| (1u32 << BIG[t].2) > need) {
            best = best.min(((acc >> (16 * k)) & 0xFFFF) + BIG[t].2 * cnt);
        }
    }
    best
}

/// Huffman bits of a granule's values in coding order (big values in regions, count1 quads).
/// `short`: window-switching granule (region 0 = the first `s3` values — three short bands of
/// the three windows: 36, or 72 at 8 kHz — region 1 the rest).
fn count_bits(ix: &[u32; 576], short: bool, s3: usize, sfb_l: &[usize; 23]) -> u32 {
    count_bits_max(ix, short, s3, sfb_l, u32::MAX).unwrap_or(u32::MAX)
}

/// As `count_bits`, None as soon as the count passes `limit` (a trial that does not fit is
/// not counted to its end: the parts only add).
fn count_bits_max(ix: &[u32; 576], short: bool, s3: usize, sfb_l: &[usize; 23], limit: u32) -> Option<u32> {
    // (the scans from the end skip 16 values at a time while they all qualify)
    let mut last = 576;
    while last >= 16 && ix[last - 16..last].iter().all(|&v| v == 0) {
        last -= 16;
    }
    while last > 0 && ix[last - 1] == 0 {
        last -= 1;
    }
    // count1: quads of 0 / 1 from the end of the big values
    let mut bv = last;
    while bv >= 16 && ix[bv - 16..bv].iter().all(|&v| v <= 1) {
        bv -= 16;
    }
    while bv > 0 && ix[bv - 1] <= 1 {
        bv -= 1;
    }
    bv = (bv + 1) & !1;
    let mut c1_end = bv;
    while c1_end < last {
        c1_end += 4;
    }
    let mut bits = 0;
    if c1_end > bv {
        let c1_end = c1_end.min(576);
        let c1 = &huff().c1;
        let mut acc = 0u32;
        let mut i = bv;
        // (whole quads inside the granule, then the one past its end if any)
        while i + 4 <= c1_end.min(576) {
            let v = (ix[i].min(1) << 3) | (ix[i + 1].min(1) << 2) | (ix[i + 2].min(1) << 1) | ix[i + 3].min(1);
            acc += c1[v as usize];
            i += 4;
        }
        while i < c1_end {
            let q = |k: usize| if k < 576 { ix[k].min(1) } else { 0 };
            let v = (q(i) << 3) | (q(i + 1) << 2) | (q(i + 2) << 1) | q(i + 3);
            acc += c1[v as usize];
            i += 4;
        }
        bits += (acc & 0xFFFF).min(acc >> 16);
    }
    if bits > limit {
        return None;
    }
    if bv == 0 {
        return Some(bits);
    }
    let (r1, r2) = if short {
        (s3.min(bv), bv)
    } else {
        // the reference encoder's division by the bands the big values reach
        let scfb = (1..23).find(|&s| sfb_l[s] >= bv).unwrap_or(22);
        let (c0, c1) = SUBDV[scfb];
        let mut r0 = c0 as i64;
        while r0 >= 0 && sfb_l[r0 as usize + 1] > bv {
            r0 -= 1;
        }
        if r0 < 0 {
            r0 = c0 as i64;
        }
        let mut r1 = c1 as i64;
        while r1 >= 0 && sfb_l[(r0 + r1) as usize + 2] > bv {
            r1 -= 1;
        }
        if r1 < 0 {
            r1 = c1 as i64;
        }
        (sfb_l[r0 as usize + 1].min(bv), sfb_l[(r0 + r1) as usize + 2].min(bv))
    };
    bits += best_bits(&ix[..r1]);
    if bits > limit {
        return None;
    }
    if r2 > r1 {
        bits += best_bits(&ix[r1..r2]);
        if bits > limit {
            return None;
        }
    }
    if bv > r2 {
        bits += best_bits(&ix[r2..bv]);
    }
    (bits <= limit).then_some(bits)
}

// ---------------------------------------------------------------------------
// Quantisation (the two loops)
// ---------------------------------------------------------------------------

/// A granule (one channel) ready to code.
#[derive(Clone)]
pub struct GrIn {
    /// Lines: long blocks in frequency order; short blocks window by window (192 each).
    xr: Vec<f32>,
    bt: u8,
    /// Allowed noise per band: long 22, short 13 × 3 (band-major).
    xmin: Vec<f32>,
    pe: f32,
}

/// A coded granule: its dequantised lines and the bits it took.
#[derive(Clone, Default)]
pub struct GrOut {
    pub xr: Vec<f32>,
    pub bits: u32,
}

/// Bands of a granule: (first line, end line, scalefactor index, window), in coding order.
fn bands(bt: u8, fsi: usize) -> Vec<(usize, usize, usize, usize)> {
    if bt == SHORT {
        let s = &SFB_S[fsi];
        let mut v = Vec::new();
        for b in 0..13 {
            for w in 0..3 {
                v.push((w * 192 + s[b], w * 192 + s[b + 1], b, w));
            }
        }
        v
    } else {
        let l = &SFB_L[fsi];
        (0..22).map(|b| (l[b], l[b + 1], b, 0)).collect()
    }
}

/// The bands by sample rate (long, short), made once.
fn bands_of(bt: u8, fsi: usize) -> &'static [(usize, usize, usize, usize)] {
    static B: OnceLock<[[Vec<(usize, usize, usize, usize)>; 2]; 9]> = OnceLock::new();
    let t = B.get_or_init(|| std::array::from_fn(|f| [bands(NORM, f), bands(SHORT, f)]));
    &t[fsi][usize::from(bt == SHORT)]
}

/// Most bands a granule has (short: 13 × 3).
const NB: usize = 39;
/// The step exponents' range (gain − 210 − scalefactors): the tables' offset and size.
const SH_OFF: i32 = 300;
const SH_N: usize = 512;

/// 2^(−0.1875 · sh) (quantising) and 2^(0.25 · sh) (the step), by sh + SH_OFF.
fn sh_tabs() -> &'static ([f32; SH_N], [f32; SH_N]) {
    static T: OnceLock<([f32; SH_N], [f32; SH_N])> = OnceLock::new();
    T.get_or_init(|| {
        let k = std::array::from_fn(|i| (-0.1875 * (i as i32 - SH_OFF) as f32).exp2());
        let s = std::array::from_fn(|i| p2q(i as i32 - SH_OFF));
        (k, s)
    })
}

/// A granule's lines held in coding order (a short granule's band by band, window by window;
/// a long one's as they are): its bands are runs of positions, and the values are counted
/// as they lie.
struct Quant<'a> {
    g: &'a GrIn,
    /// (first position, end position, scalefactor index, window) per band.
    bands: &'static [(usize, usize, usize, usize)],
    xrpow: [f32; 576],
    /// |xr|, and the largest |xr|^¾ per band.
    axr: [f32; 576],
    xmax: [f32; NB],
    sfb_l: &'a [usize; 23],
    short: bool,
    /// MPEG-2 / 2.5 (the scalefactors in partitions); a short granule's region 0 (values).
    lsf: bool,
    s3: usize,
    /// Short granules: the line of each position.
    perm: Option<&'static [u16; 576]>,
}

/// The bands as runs of coding-order positions, by block kind and sample rate.
fn coded_bands(bt: u8, fsi: usize) -> &'static [(usize, usize, usize, usize)] {
    static B: OnceLock<[Vec<(usize, usize, usize, usize)>; 9]> = OnceLock::new();
    if bt != SHORT {
        return bands_of(bt, fsi);
    }
    &B.get_or_init(|| {
        std::array::from_fn(|f| {
            let mut k = 0;
            bands_of(SHORT, f)
                .iter()
                .map(|&(a, b, s, w)| {
                    k += b - a;
                    (k - (b - a), k, s, w)
                })
                .collect()
        })
    })[fsi]
}

/// The coding order of a short granule's lines, by sample rate.
fn short_perm(fsi: usize) -> &'static [u16; 576] {
    static P: OnceLock<[[u16; 576]; 9]> = OnceLock::new();
    &P.get_or_init(|| {
        std::array::from_fn(|f| {
            let mut p = [0u16; 576];
            let mut k = 0;
            for &(a, b, _, _) in bands_of(SHORT, f) {
                for i in a..b {
                    p[k] = i as u16;
                    k += 1;
                }
            }
            p
        })
    })[fsi]
}

/// One trial: global gain, scalefactor scale, scalefactors (per band of `bands`), its bits and
/// noise (per band, and its measures against the allowance).
#[derive(Clone, Copy)]
struct Trial {
    gg: i32,
    sfs: i32,
    sf: [i32; NB],
    part2: u32,
    part3: u32,
    over: u32,
    over_noise: f32,
    tot_noise: f32,
    noise: [f32; NB],
}

/// A band's noise and its ratio to the allowance by its step exponent: a band's quantised
/// values depend on nothing else, so a band whose exponent did not change is not counted again
/// (LAME's prev_noise).
struct NoiseCache {
    sh: [i32; NB],
    n: [f32; NB],
    r: [f32; NB],
}

impl NoiseCache {
    fn new() -> Self {
        NoiseCache { sh: [i32::MIN; NB], n: [0.0; NB], r: [0.0; NB] }
    }
}

#[inline]
fn sh_of(gg: i32, sfs: i32, sf: i32) -> i32 {
    gg - 210 - 2 * (1 + sfs) * sf
}

impl<'a> Quant<'a> {
    fn new(g: &'a GrIn, fsi: usize) -> Self {
        let short = g.bt == SHORT;
        let bands = coded_bands(g.bt, fsi);
        let perm = short.then(|| short_perm(fsi));
        let line = |k: usize| perm.map_or(k, |p| p[k] as usize);
        let mut xrpow = [0.0f32; 576];
        let mut axr = [0.0f32; 576];
        for k in 0..576 {
            axr[k] = g.xr[line(k)].abs();
            // ((v0.8.158) a zero line (|x| is never −0) without the `powf` call: 0^¾ = +0
            // exactly, the value it gave)
            xrpow[k] = if axr[k] == 0.0 { 0.0 } else { axr[k].powf(0.75) };
        }
        let mut xmax = [0.0f32; NB];
        for (bi, &(a, b, _, _)) in bands.iter().enumerate() {
            xmax[bi] = xrpow[a..b].iter().fold(0.0f32, |m, &v| m.max(v));
        }
        Quant { g, bands, xrpow, axr, xmax, sfb_l: &SFB_L[fsi], short, lsf: fsi >= 3, s3: 3 * SFB_S[fsi][3], perm }
    }
    /// Each position's step exponent less the gain, as an index of the quantising table:
    /// sh − gain + SH_OFF for scalefactors `sf`, scale `sfs` (made once a search).
    fn offsets(&self, sfs: i32, sf: &[i32]) -> [i32; 576] {
        let mut e = [0i32; 576];
        for (bi, &(a, b, _, _)) in self.bands.iter().enumerate() {
            e[a..b].fill(sh_of(0, sfs, sf[bi]) + SH_OFF);
        }
        e
    }
    /// Quantise with gain `gg` (the scalefactors' offsets `e`) into `ix`; false (and `ix` not
    /// to be read) when a value is too big for the tables. (One pass over the positions, each
    /// step looked up by its exponent: it vectorises.)
    fn quantize(&self, gg: i32, e: &[i32; 576], ix: &mut [u32; 576]) -> bool {
        let qk = &sh_tabs().0;
        let mut mx = 0i32;
        for k in 0..576 {
            // SAFETY: the index is masked into the table (the exponents lie within it anyway).
            let kv = unsafe { *qk.get_unchecked(((gg + e[k]) & (SH_N as i32 - 1)) as usize) };
            // a whole number ≥ 0, held under 10⁹ (anything that large is out of the tables
            // all the same) so that it converts to i32 in one instruction, and the largest is
            // taken as integers (a reduction that vectorises). (v0.8.158) The conversion
            // truncates, which is the floor this took before: the value is ≥ 0.4054 (|x|^¾ ≥ 0
            // times a step > 0, plus 0.4054), or NaN / +∞ — min gives 10⁹ for those, as it gave
            // for their floor — and 10⁹ is exact in f32; so trunc(min(v, 10⁹)) =
            // min(floor(v), 10⁹) for every value, one instruction (the rounding) less.
            let f = (self.xrpow[k] * kv + 0.4054).min(1.0e9);
            // SAFETY: f is finite and within 0.4054 … 10⁹ (min returns 10⁹ for a NaN); the
            // conversion drops its fraction.
            let v = unsafe { f.to_int_unchecked::<i32>() };
            mx = mx.max(v);
            ix[k] = v as u32;
        }
        mx <= 8206
    }
    /// The lowest gain whose largest value fits the tables (no smaller one can).
    fn gain_floor(&self) -> i32 {
        let m = self.xrpow.iter().fold(0.0f32, |a, &b| a.max(b));
        if m <= 0.0 {
            return 0;
        }
        (210.0 + (m.log2() - 8206f32.log2()) / 0.1875).floor().clamp(0.0, 255.0) as i32
    }
    /// Huffman bits of the values (in coding order).
    fn part3(&self, ix: &[u32; 576]) -> u32 {
        count_bits(ix, self.short, self.s3, self.sfb_l)
    }
    /// The same if they are at most `avail`.
    fn part3_max(&self, ix: &[u32; 576], avail: u32) -> Option<u32> {
        count_bits_max(ix, self.short, self.s3, self.sfb_l, avail)
    }
    /// Scalefactor bits (the cheapest scalefac_compress), None if they do not fit any.
    fn part2(&self, sf: &[i32]) -> Option<u32> {
        if self.lsf {
            // MPEG-2: four partitions of bands, each scalefactor in its partition's slen —
            // the bits its largest value needs (LAME's mpeg2_scale_bitcount, table 0)
            let mut mx = [0i32; 4];
            for (bi, &(_, _, s, _)) in self.bands.iter().enumerate() {
                let part = if self.short { s / 3 } else { [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 4][s.min(21)] };
                if part < 4 {
                    mx[part] = mx[part].max(sf[bi]);
                }
            }
            let nr = if self.short { &LSF_NR_S } else { &LSF_NR_L };
            let mut bits = 0;
            for p in 0..4 {
                if mx[p] > LSF_MAX[p] {
                    return None;
                }
                bits += (32 - (mx[p] as u32).leading_zeros()) * nr[p] as u32;
            }
            return Some(bits);
        }
        let (n1, n2, split) = if self.short { (18u32, 18u32, 6usize) } else { (11, 10, 11) };
        let (mut m1, mut m2) = (0, 0);
        for (bi, &(_, _, s, _)) in self.bands.iter().enumerate() {
            let v = sf[bi];
            if self.short && s >= 12 || !self.short && s >= 21 {
                continue;
            }
            if s < split {
                m1 = m1.max(v);
            } else {
                m2 = m2.max(v);
            }
        }
        SLEN.iter().filter(|&&(a, b)| m1 < (1 << a) && m2 < (1 << b)).map(|&(a, b)| n1 * a + n2 * b).min()
    }
    /// Noise per band and its measures against the allowance, into `t` (whose gain, scale
    /// and scalefactors `ix` was quantised with).
    fn noise(&self, ix: &[u32; 576], t: &mut Trial, nc: &mut NoiseCache) {
        let tb = tabs();
        let qs = &sh_tabs().1;
        let (mut over, mut on, mut tn) = (0u32, 0.0f32, 0.0f32);
        for (bi, &(a, b, s, _)) in self.bands.iter().enumerate() {
            let sh = sh_of(t.gg, t.sfs, t.sf[bi]);
            if nc.sh[bi] != sh {
                let step = qs[(sh + SH_OFF) as usize];
                let mut n = 0.0f32;
                for i in a..b {
                    let d = self.axr[i] - tb.pow43[ix[i] as usize] * step;
                    n += d * d;
                }
                nc.sh[bi] = sh;
                nc.n[bi] = n;
                nc.r[bi] = (n.max(1e-30) / self.g.xmin[bi].max(1e-30)).log10() * 10.0;
            }
            t.noise[bi] = nc.n[bi];
            // (the band without a scalefactor — 21 long, 12 short — is not judged: it cannot
            // be amplified, as LAME's model leaves it out)
            if s >= if self.short { 12 } else { 21 } {
                continue;
            }
            let r = nc.r[bi];
            if r > 0.0 {
                over += 1;
                on += r;
            }
            tn += r;
        }
        t.over = over;
        t.over_noise = on;
        t.tot_noise = tn;
    }
    /// The smallest gain from `from` whose bits fit `avail` (None if none does): step by step
    /// up from it after amplifying, a binary search the first time. `ix`: the values at the
    /// gain found.
    fn inner(&self, from: i32, sfs: i32, sf: &[i32], avail: u32, ix: &mut [u32; 576], work: &mut [u32; 576]) -> Option<(i32, u32)> {
        let e = self.offsets(sfs, sf);
        let fits = |gg: i32, w: &mut [u32; 576]| -> Option<u32> {
            if !self.quantize(gg, &e, w) {
                return None;
            }
            self.part3_max(w, avail)
        };
        if from > 0 {
            // after amplifying: as LAME's outer loop, the gain raised a step at a time from the
            // last one until the bits fit (it rises a step or a few)
            for gg in from..256 {
                if let Some(b) = fits(gg, ix) {
                    return Some((gg, b));
                }
            }
            return None;
        }
        let (mut lo, mut hi) = (self.gain_floor(), 255);
        if lo > 255 {
            return None;
        }
        // the last trial that fitted (its gain, bits); at the top gain with no scalefactors
        // every value quantises to 0 when the largest does (it always fits then: 0 bits)
        let mut ok: Option<(i32, u32)> = None;
        let top_zero = from == 0 && sf.iter().all(|&v| v == 0) && {
            let k = sh_tabs().0[(sh_of(255, sfs, 0) + SH_OFF) as usize];
            // ((v0.8.158) m ≥ 0 and never NaN (a max from 0), k > 0: the value is ≥ 0.4054,
            // whose floor is 0 exactly when it is below 1)
            self.xmax.iter().all(|&m| m * k + 0.4054 < 1.0)
        };
        if !top_zero {
            let b = fits(hi, work)?;
            ix.copy_from_slice(work);
            ok = Some((hi, b));
        }
        while lo < hi {
            let mid = (lo + hi) / 2;
            if let Some(b) = fits(mid, work) {
                hi = mid;
                ix.copy_from_slice(work);
                ok = Some((mid, b));
            } else {
                lo = mid + 1;
            }
        }
        match ok {
            Some((g, b)) if g == lo => Some((lo, b)),
            _ => {
                let b = fits(lo, ix)?;
                Some((lo, b))
            }
        }
    }
}

fn better(c: &Trial, b: &Trial) -> bool {
    c.over < b.over || (c.over == b.over && c.over_noise < b.over_noise) || (c.over == b.over && c.over_noise == b.over_noise && c.tot_noise < b.tot_noise)
}

/// Code one granule of one channel within `max_bits`.
pub fn code_granule(g: &GrIn, max_bits: u32, fsi: usize) -> GrOut {
    if g.xr.iter().all(|&v| v == 0.0) {
        return GrOut { xr: vec![0.0; 576], bits: 0 };
    }
    let short = g.bt == SHORT;
    let q = Quant::new(g, fsi);
    let nb = q.bands.len();
    let mut ix = [0u32; 576];
    let mut work = [0u32; 576];
    let mut nc = NoiseCache::new();
    let Some((gg, p3)) = q.inner(0, 0, &[0i32; NB][..nb], max_bits, &mut ix, &mut work) else {
        return GrOut { xr: vec![0.0; 576], bits: 0 };
    };
    let mut cur = Trial { gg, sfs: 0, sf: [0; NB], part2: 0, part3: p3, over: 0, over_noise: 0.0, tot_noise: 0.0, noise: [0.0; NB] };
    q.noise(&ix, &mut cur, &mut nc);
    let mut best = cur;
    let mut best_ix = ix;
    let mut age = 0;
    // bands that carry no scalefactor (21 long, 12 short) cannot be amplified
    let amp_ok = |bi: usize| {
        let s = q.bands[bi].2;
        if short {
            s < 12
        } else {
            s < 21
        }
    };
    // scalefactors past their lengths
    let lim = |bi: usize| {
        let s = q.bands[bi].2;
        if short {
            if s < 6 {
                15
            } else {
                7
            }
        } else if s < 11 {
            15
        } else {
            7
        }
    };
    for _ in 0..16 {
        if cur.over == 0 {
            break;
        }
        // amplify every band whose noise is over its allowance
        let mut any = false;
        for bi in 0..nb {
            if amp_ok(bi) && cur.noise[bi] > g.xmin[bi] {
                cur.sf[bi] += 1;
                any = true;
            }
        }
        if !any {
            break;
        }
        // scalefactors past their lengths: once to the coarser scale, else stop
        if (0..nb).any(|bi| cur.sf[bi] > lim(bi)) {
            if cur.sfs == 0 {
                cur.sfs = 1;
                for v in cur.sf[..nb].iter_mut() {
                    *v = (*v + 1) / 2;
                }
            } else {
                break;
            }
        }
        let Some(p2) = q.part2(&cur.sf[..nb]) else { break };
        if p2 >= max_bits {
            break;
        }
        let Some((gg, p3)) = q.inner(cur.gg, cur.sfs, &cur.sf[..nb], max_bits - p2, &mut ix, &mut work) else { break };
        cur.gg = gg;
        cur.part2 = p2;
        cur.part3 = p3;
        q.noise(&ix, &mut cur, &mut nc);
        if better(&cur, &best) {
            best = cur;
            best_ix = ix;
            age = 0;
        } else {
            age += 1;
            if age > 3 && best.over == 0 {
                break;
            }
        }
    }
    // with every band under its allowance, the coarsest gain that keeps them so (LAME's CBR
    // judges a quantisation without distorted bands by its noise and bits together, and keeps
    // the bits a granule does not need: the reservoir, full, throws them away)
    if best.over == 0 {
        let mut t = best;
        let mut found: Option<[u32; 576]> = None;
        let e = q.offsets(best.sfs, &best.sf[..nb]);
        let (mut lo, mut hi) = (best.gg, 255);
        while lo < hi {
            let mid = (lo + hi + 1) / 2;
            t.gg = mid;
            if q.quantize(mid, &e, &mut ix) && {
                q.noise(&ix, &mut t, &mut nc);
                t.over == 0
            } {
                lo = mid;
                found = Some(ix);
            } else {
                hi = mid - 1;
            }
        }
        if lo > best.gg {
            // (the last trial that kept them: at lo)
            let fix = found.expect("a coarser trial was kept");
            best.gg = lo;
            best.part3 = q.part3(&fix);
            best_ix = fix;
        }
    }
    // dequantise the best
    let tb = tabs();
    let qs = &sh_tabs().1;
    let mut xr = vec![0.0f32; 576];
    for (bi, &(a, b, _, _)) in q.bands.iter().enumerate() {
        let step = qs[(sh_of(best.gg, best.sfs, best.sf[bi]) + SH_OFF) as usize];
        for k in a..b {
            let i = q.perm.map_or(k, |p| p[k] as usize);
            let v = tb.pow43[best_ix[k] as usize] * step;
            xr[i] = if g.xr[i] < 0.0 { -v } else { v };
        }
    }
    GrOut { xr, bits: best.part2 + best.part3 }
}

// ---------------------------------------------------------------------------
// Bit reservoir (CBR)
// ---------------------------------------------------------------------------

/// Bits a granule's channels may take: (targets per channel, max) for the reservoir as the
/// granule sees it, `resv_g` (LAME's ResvMaxBits: in its CBR loop the first granule of a frame
/// sees the level, the second the level less the first's bits plus a granule's mean — "the
/// saved bits used in the 1st granule"; so no granule spends bits the frame does not have).
pub(crate) fn targets(resv_g: i32, resv_max: i32, mean: i32, pe: &[f32]) -> (Vec<u32>, u32) {
    let ch = pe.len() as i32;
    let mut tb = mean;
    let add;
    if resv_g * 10 > resv_max * 9 {
        add = resv_g - resv_max * 9 / 10;
        tb += add;
    } else {
        add = 0;
        if resv_max > 0 {
            tb -= mean / 10;
        }
    }
    let mut extra = resv_g.min(resv_max * 6 / 10) - add;
    extra = extra.max(0);
    let max_bits = (tb + extra).min(7680);
    let mut targ: Vec<i32> = (0..ch).map(|_| (tb / ch).min(4095)).collect();
    let mut addb: Vec<i32> = Vec::new();
    let mut bits = 0;
    for c in 0..ch as usize {
        let t = targ[c];
        let mut a = (t as f32 * pe[c] / 700.0) as i32 - t;
        a = a.min(mean * 3 / 4).max(0);
        if a + t > 4095 {
            a = (4095 - t).max(0);
        }
        bits += a;
        addb.push(a);
    }
    if bits > extra && bits > 0 {
        for a in addb.iter_mut() {
            *a = extra * *a / bits;
        }
    }
    for c in 0..ch as usize {
        targ[c] += addb[c];
    }
    let sum: i32 = targ.iter().sum();
    if sum > 7680 {
        for t in targ.iter_mut() {
            *t = *t * 7680 / sum;
        }
    }
    (targ.iter().map(|&t| t.max(0) as u32).collect(), max_bits.max(0) as u32)
}

/// Frames per reservoir chunk. The bit reservoir runs on from frame to frame as LAME's (its
/// targets, its stuffing), but every CHUNK frames (by the stream's frame index) it starts again
/// from the level of a model of it in which every granule spends its whole allowance — a level
/// the true one never falls below (each frame of the true chain keeps to at least the model's
/// level after it), the difference stuffed. So the chunks code apart, in parallel, and the
/// result does not depend on how the stream is cut into calls or groups (DECISIONS 385).
pub(crate) const CHUNK: u64 = 32;

/// Groups of whole reservoir chunks for the parallel passes: ranges of the call's frames
/// [0, n) (stream frame index f0 + f) that start where a chunk starts, but the first.
pub(crate) fn chunk_groups(f0: u64, n: usize) -> Vec<std::ops::Range<usize>> {
    let c = CHUNK as usize;
    // the first chunk start after the call's first frame
    let first = c - (f0 % CHUNK) as usize;
    let mut pts = vec![0usize];
    let mut s = first;
    while s < n {
        pts.push(s);
        s += c;
    }
    pts.push(n);
    let segs = pts.len() - 1;
    let g = (rayon::current_num_threads() * 2).min(segs).max(1);
    (0..g).map(|i| pts[i * segs / g]..pts[(i + 1) * segs / g]).filter(|r| !r.is_empty()).collect()
}

/// The reservoir model's frame from level `resv`: each granule spending its allowance (LAME's
/// targets, at most 4095 bits a channel). (bits per granule — one granule a frame in MPEG-2,
/// the second 0 — level after).
fn model_frame(gr: &[Vec<GrIn>], fb: &FrameBits, resv: i32) -> ([i32; 2], i32) {
    let mut r = resv;
    let mut sp = [0i32; 2];
    for (k, g) in gr.iter().enumerate() {
        let pe: Vec<f32> = g.iter().map(|c| c.pe).collect();
        let seen = if k == 0 { r } else { r + fb.mean };
        let (targ, _) = targets(seen, fb.resv_max, fb.mean, &pe);
        sp[k] = targ.iter().map(|&t| t.min(4095) as i32).sum();
        r -= sp[k];
    }
    (sp, stuff(r + gr.len() as i32 * fb.mean, fb.resv_max))
}

/// The level after a frame's stuffing (LAME's ResvFrameEnd): the odd bits (byte alignment),
/// then what the reservoir cannot keep. (The targets never spend more than the frame has.)
fn stuff(r: i32, resv_max: i32) -> i32 {
    debug_assert!(r >= 0, "reservoir {r}");
    let r = r.max(0);
    (r - r % 8).min(resv_max)
}

/// One frame's rate control from reservoir level `resv` (LAME 3.100's CBR loop and
/// ResvFrameEnd), keeping the level after it at `floor` or above (the reservoir model's level
/// after the frame, whose granules spent `mspend`): coded granules [gr][ch], level after.
fn code_frame(gr: &[Vec<GrIn>], fb: &FrameBits, resv: i32, fsi: usize, floor: i32, mspend: [i32; 2]) -> (Vec<Vec<GrOut>>, i32) {
    let mut r = resv;
    let mut out: Vec<Vec<GrOut>> = vec![Vec::new(); gr.len()];
    // what the frame may spend and stay at the floor (at least what the model spent: the
    // level is at or above the model's), the first granule leaving the second the model's
    let total = resv + gr.len() as i32 * fb.mean - floor;
    let mut spent = 0i32;
    for (k, g) in gr.iter().enumerate() {
        let pe: Vec<f32> = g.iter().map(|c| c.pe).collect();
        let seen = if k == 0 { r } else { r + fb.mean };
        let (mut targ, _) = targets(seen, fb.resv_max, fb.mean, &pe);
        for t in targ.iter_mut() {
            *t = (*t).min(4095);
        }
        let cap = if k == 0 { total - mspend[1] } else { total - spent }.max(0) as u64;
        let sum: u64 = targ.iter().map(|&t| t as u64).sum();
        if sum > cap {
            for t in targ.iter_mut() {
                *t = (*t as u64 * cap / sum) as u32;
            }
        }
        for (c, gi) in g.iter().enumerate() {
            let o = code_granule(gi, targ[c], fsi);
            r -= o.bits as i32;
            spent += o.bits as i32;
            out[k].push(o);
        }
    }
    (out, stuff(r + gr.len() as i32 * fb.mean, fb.resv_max))
}

/// A frame's bit budget: main data bits per granule, reservoir limit.
#[derive(Clone, Copy)]
struct FrameBits {
    mean: i32,
    resv_max: i32,
}

// ---------------------------------------------------------------------------
// The engine
// ---------------------------------------------------------------------------

/// Persistent decoder state of one channel: the IMDCT overlap and the synthesis filterbank.
#[derive(Clone)]
struct Dec {
    ov: [[f32; 18]; 32],
    syn: Synth,
}

impl Default for Dec {
    fn default() -> Self {
        Dec { ov: [[0.0; 18]; 32], syn: Synth::default() }
    }
}

impl Dec {
    /// Decode a granule's lines (block type `bt`) to 576 samples (16-bit units). (The IMDCT
    /// runs across the 32 subbands, each sum in its own order: it vectorises.)
    fn granule(&mut self, xr_in: &[f32], bt: u8, out: &mut Vec<f32>) {
        let tb = tabs();
        let mut xr = [0.0f32; 576];
        xr.copy_from_slice(&xr_in[..576]);
        if bt != SHORT {
            for sb in 1..32 {
                for i in 0..8 {
                    let (a, b) = (xr[18 * sb - 1 - i], xr[18 * sb + i]);
                    xr[18 * sb - 1 - i] = a * tb.cs[i] - b * tb.ca[i];
                    xr[18 * sb + i] = b * tb.cs[i] + a * tb.ca[i];
                }
            }
        }
        // y[i][sb]: the windowed IMDCT output of each subband
        let mut y = [[0.0f32; 32]; 36];
        if bt == SHORT {
            for w in 0..3 {
                // lines of the window by k, across the subbands
                let xt: [[f32; 32]; 6] = std::array::from_fn(|k| std::array::from_fn(|sb| xr[w * 192 + 6 * sb + k]));
                for i in 0..12 {
                    let mut acc = [0.0f32; 32];
                    for (k, row) in xt.iter().enumerate() {
                        let c = tb.cos_s[k][i];
                        for sb in 0..32 {
                            acc[sb] += row[sb] * c;
                        }
                    }
                    let ws = tb.win_s[i];
                    let yi = &mut y[6 + 6 * w + i];
                    for sb in 0..32 {
                        yi[sb] += acc[sb] * ws;
                    }
                }
            }
        } else {
            let w = &tb.win[bt as usize];
            let xt: [[f32; 32]; 18] = std::array::from_fn(|k| std::array::from_fn(|sb| xr[18 * sb + k]));
            for (i, yi) in y.iter_mut().enumerate() {
                let mut acc = [0.0f32; 32];
                for (k, row) in xt.iter().enumerate() {
                    let c = tb.cos_l[k][i];
                    for sb in 0..32 {
                        acc[sb] += row[sb] * c;
                    }
                }
                for sb in 0..32 {
                    yi[sb] = acc[sb] * w[i];
                }
            }
        }
        let mut sbs = [[0.0f32; 32]; 18];
        for i in 0..18 {
            for sb in 0..32 {
                let mut v = self.ov[sb][i] + y[i][sb];
                // frequency inversion of the odd subbands
                if sb & 1 == 1 && i & 1 == 1 {
                    v = -v;
                }
                sbs[i][sb] = v * 32768.0;
                self.ov[sb][i] = y[18 + i][sb];
            }
        }
        let mut o = [0.0f32; 32];
        for s in sbs.iter() {
            self.syn.run(s, &mut o);
            out.extend_from_slice(&o);
        }
    }
}

/// One granule's analysis for one channel (the model's states carried in `an`).
#[derive(Clone)]
struct Ana {
    long: Psy,
    short: Psy,
    /// The last granule analysed and its subband samples.
    sb: Option<(u64, [[f32; 32]; 18])>,
}

pub struct Mp3 {
    fs: f64,
    fsi: usize,
    /// MPEG-2 / 2.5: one granule a frame.
    lsf: bool,
    ch: usize,
    lowpass: bool,
    hist: Vec<Vec<f32>>,
    base: u64,
    /// Next granule (index) whose attack flag is to be found, whose block type is to be fixed,
    /// and to be coded (frames: even).
    g_att: u64,
    g_enc: u64,
    att: Vec<Vec<bool>>,
    /// Block types fixed (per channel) for granules from `g_enc`; the type before.
    bts: Vec<Vec<u8>>,
    old: Vec<u8>,
    primed: bool,
    ana: Vec<Ana>,
    /// The reservoir's level and its model's (see CHUNK).
    resv: i32,
    model: i32,
    slot_acc: f64,
    dec: Vec<Dec>,
    skip: usize,
    /// Energy of a full-scale sine in a granule's lines (the threshold in quiet's 96 dB).
    e_fs: f32,
    /// Made once: the threshold in quiet per long band and per short band; the long and short
    /// models' partitions to bands; the low-pass by cutoff (each bitrate's).
    ath_l: Vec<f32>,
    ath_s: Vec<f32>,
    lmap: psy::BandMap,
    smap: psy::BandMap,
    tapers: Vec<(f64, Vec<(usize, f32)>, Vec<(usize, f32)>)>,
}

/// Engine stream index of granule g's first new input sample (its subband samples' newest).
#[inline]
fn t_of(g: u64) -> u64 {
    PAD + 576 * g
}

impl Mp3 {
    pub fn new(fs: f64, ch: usize, lowpass: bool) -> Self {
        // (a rate of none of the tables: 44.1 kHz's)
        let fsi = SFB_RATES.iter().position(|&r| r == fs).unwrap_or(0);
        let mut m = Mp3 {
            fs,
            fsi,
            lsf: fsi >= 3,
            ch,
            lowpass,
            hist: vec![vec![0.0; PAD as usize]; ch],
            base: 0,
            g_att: 0,
            g_enc: 0,
            att: vec![Vec::new(); ch],
            bts: vec![Vec::new(); ch],
            old: vec![NORM; ch],
            primed: false,
            ana: vec![Ana { long: Psy::new(1024, fs, TMN, NMT).with_minval_lame().with_masking_lower(-7.4), short: Psy::new(256, fs, TMN, NMT).with_masking_lower(-7.4), sb: None }; ch],
            resv: 0,
            model: 0,
            slot_acc: 0.0,
            dec: vec![Dec::default(); ch],
            skip: DELAY,
            e_fs: 1.0,
            ath_l: Vec::new(),
            ath_s: Vec::new(),
            lmap: psy::BandMap::default(),
            smap: psy::BandMap::default(),
            tapers: Vec::new(),
        };
        // the threshold in quiet's reference: a full-scale 1 kHz sine's line energy
        let x: Vec<f32> = (0..PAD as usize + 576 * 6).map(|i| (32767.0 * (2.0 * std::f64::consts::PI * 1000.0 * i as f64 / fs).sin()) as f32).collect();
        let mut e = 0.0f32;
        for g in 2..5u64 {
            let (p, c) = (m.subbands(&x, 0, g - 1), m.subbands(&x, 0, g));
            let xr = m.mdct(&p, &c, NORM);
            e += xr.iter().map(|v| v * v).sum::<f32>();
        }
        m.e_fs = e / 3.0;
        // the tables of the analysis
        let ath_k = m.e_fs;
        let (sl, ss) = (&SFB_L[fsi], &SFB_S[fsi]);
        m.ath_l = (0..22).map(|b| ath_min(sl[b] as f64 * fs / 1152.0, sl[b + 1] as f64 * fs / 1152.0, ath_k)).collect();
        m.ath_s = (0..13).map(|b| ath_min(ss[b] as f64 * fs / 384.0, ss[b + 1] as f64 * fs / 384.0, ath_k / 3.0)).collect();
        m.lmap = m.ana[0].long.band_map(&sl.iter().map(|&l| l as f64 * fs / 1152.0).collect::<Vec<_>>());
        m.smap = m.ana[0].short.band_map(&ss.iter().map(|&l| l as f64 * fs / 384.0).collect::<Vec<_>>());
        let rates = m.kbps_list();
        m.tapers = rates.iter().map(|&k| m.cutoff(k)).map(|c| {
            let (l, s) = m.taper(c);
            (c, l, s)
        }).collect();
        m
    }

    /// Subband samples (normalised) of granule g: [18][32], odd subbands' odd samples negated.
    fn subbands(&self, h: &[f32], base: u64, g: u64) -> [[f32; 32]; 18] {
        let mut s = [[0.0f32; 32]; 18];
        for (b, row) in s.iter_mut().enumerate() {
            let t = (t_of(g) - base) as usize + 32 * b;
            pqmf::analyze(h, t, row);
            for (sb, v) in row.iter_mut().enumerate() {
                *v /= 32768.0;
                if sb & 1 == 1 && b & 1 == 1 {
                    *v = -*v;
                }
            }
        }
        s
    }

    /// Lines of a granule with block type `bt` from its subband samples and the granule before's.
    /// (Across the 32 subbands, each sum in its own order: it vectorises.)
    fn mdct(&self, prev: &[[f32; 32]; 18], cur: &[[f32; 32]; 18], bt: u8) -> Vec<f32> {
        let tb = tabs();
        let mut xr = vec![0.0f32; 576];
        let z = |i: usize| if i < 18 { &prev[i] } else { &cur[i - 18] };
        if bt == SHORT {
            for w in 0..3 {
                let mut acc = [[0.0f32; 32]; 6];
                for i in 0..12 {
                    let zi = z(6 + 6 * w + i);
                    let ws = tb.win_s[i];
                    let wz: [f32; 32] = std::array::from_fn(|sb| ws * zi[sb]);
                    for (k, a) in acc.iter_mut().enumerate() {
                        let c = tb.cos_s[k][i];
                        for sb in 0..32 {
                            a[sb] += wz[sb] * c;
                        }
                    }
                }
                for (k, a) in acc.iter().enumerate() {
                    for sb in 0..32 {
                        xr[w * 192 + 6 * sb + k] = a[sb] / 3.0;
                    }
                }
            }
        } else {
            let w = &tb.win[bt as usize];
            let mut acc = [[0.0f32; 32]; 18];
            for i in 0..36 {
                let zi = z(i);
                let wi = w[i];
                let wz: [f32; 32] = std::array::from_fn(|sb| wi * zi[sb]);
                for (k, a) in acc.iter_mut().enumerate() {
                    let c = tb.cos_l[k][i];
                    for sb in 0..32 {
                        a[sb] += wz[sb] * c;
                    }
                }
            }
            for (k, a) in acc.iter().enumerate() {
                for sb in 0..32 {
                    xr[18 * sb + k] = a[sb] / 9.0;
                }
            }
        }
        if bt != SHORT {
            for sb in 1..32 {
                for i in 0..8 {
                    let (a, b) = (xr[18 * sb - 1 - i], xr[18 * sb + i]);
                    xr[18 * sb - 1 - i] = a * tb.cs[i] + b * tb.ca[i];
                    xr[18 * sb + i] = b * tb.cs[i] - a * tb.ca[i];
                }
            }
        }
        xr
    }

    /// Attack in granule g's new samples (LAME's detector: the input high-passed at fs / 4,
    /// nine sub-blocks of 64, a sub-block's peak 4.4 × the one two before).
    fn attack(h: &[f32], base: u64, g: u64) -> bool {
        // 21-tap half-band high-pass (windowed sinc), centred: its even side taps are zero
        // (left out: adding 0 · x changes no |sum| of finite samples)
        const HP0: f32 = 0.5;
        const HPO: [(usize, f32); 5] = [(1, -0.3172), (3, 0.1028), (5, -0.0538), (7, 0.0286), (9, -0.0128)];
        let start = (t_of(g) - base) as usize - 256 - 128;
        let mut peaks = [1.0f32; 11];
        for (sbk, p) in peaks.iter_mut().enumerate() {
            let c0 = start + 64 * sbk;
            // the 64 outputs together, each tap added in its order
            let mut s: [f32; 64] = std::array::from_fn(|i| HP0 * h[c0 + i]);
            for &(k, w) in &HPO {
                let (lo, hi) = (&h[c0 - k..c0 - k + 64], &h[c0 + k..c0 + k + 64]);
                for i in 0..64 {
                    s[i] += w * (lo[i] + hi[i]);
                }
            }
            *p = s.iter().fold(*p, |m, v| m.max(v.abs()));
        }
        (2..11).any(|i| peaks[i] > 4.4 * peaks[i - 2])
    }

    /// The models' states before granule `g` (a group's first), as if granules g − 3 … g − 1
    /// had been analysed: the long model's spectra of g − 3 and g − 2 and its whole block g − 1
    /// (whose thresholds the pre-echo control of g reads), the short model's last two blocks of
    /// g − 1 (the block types do not touch these).
    fn warm(&self, ana: &mut [Ana], h: &[Vec<f32>], base: u64, g: u64) {
        let (mut en, mut th) = (Vec::new(), Vec::new());
        for (c, a) in ana.iter_mut().enumerate() {
            for w in [3u64, 2] {
                let t = (t_of(g - w) - base) as usize;
                a.long.spectrum(&h[c][t - 768..t + 256]);
            }
            let t = (t_of(g - 1) - base) as usize;
            a.long.block(&h[c][t - 768..t + 256], &mut en, &mut th, true);
            for w in 1..3 {
                let cc = t - 448 + 192 * w;
                a.short.spectrum(&h[c][cc - 128..cc + 128]);
            }
        }
    }

    /// Analysis of granule g (all channels) with its block types: the lines, the allowed noise,
    /// the perceptual entropy.
    fn analyse(&self, ana: &mut [Ana], h: &[Vec<f32>], base: u64, g: u64, bts: &[u8], cutoff: f64) -> Vec<GrIn> {
        let taper = self.tapers.iter().find(|t| t.0 == cutoff);
        let mut out = Vec::with_capacity(self.ch);
        let (mut en, mut th, mut be, mut btt) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for c in 0..self.ch {
            let bt = bts[c];
            let short = bt == SHORT;
            // the granule before's subband samples: kept from the last granule analysed
            let prev = match ana[c].sb {
                Some((pg, ref s)) if pg + 1 == g => *s,
                _ if g > 0 => self.subbands(&h[c], base, g - 1),
                _ => [[0.0; 32]; 18],
            };
            let cur = self.subbands(&h[c], base, g);
            ana[c].sb = Some((g, cur));
            let mut xr = self.mdct(&prev, &cur, bt);
            // the encoder's low-pass: lines above it gone, a cosine taper over the last 5 %
            if let Some(tp) = taper {
                let list = if short { &tp.2 } else { &tp.1 };
                for w in 0..if short { 3 } else { 1 } {
                    for &(j, k) in list {
                        xr[w * 192 * usize::from(short) + j] *= k;
                    }
                }
            }
            // the model: long FFT centred on the MDCT window, three short ones on the short
            // windows (a granule of another type keeps only the short model's state)
            let t = (t_of(g) - base) as usize;
            let a = &mut ana[c];
            let pe = a.long.block(&h[c][t - 768..t + 256], &mut en, &mut th, true);
            let bnds = bands_of(bt, self.fsi);
            let mut xmin = Vec::with_capacity(bnds.len());
            if short {
                let mut short_r = [[0.0f32; 13]; 3];
                for (w, sr) in short_r.iter_mut().enumerate() {
                    let cc = t - 448 + 192 * w;
                    let (mut e2, mut t2) = (Vec::new(), Vec::new());
                    a.short.block(&h[c][cc - 128..cc + 128], &mut e2, &mut t2, false);
                    self.smap.apply(&e2, &t2, &mut be, &mut btt);
                    for b in 0..13 {
                        sr[b] = btt[b] / be[b].max(1e-9);
                    }
                }
                for &(a0, b0, s, w) in bnds {
                    let e: f32 = xr[a0..b0].iter().map(|v| v * v).sum();
                    // (a short window holds a third of a granule's samples)
                    xmin.push((short_r[w][s].min(1.0) * e).max(self.ath_s[s]));
                }
            } else {
                for w in 1..3 {
                    let cc = t - 448 + 192 * w;
                    a.short.spectrum(&h[c][cc - 128..cc + 128]);
                }
                self.lmap.apply(&en, &th, &mut be, &mut btt);
                for (bi, &(a0, b0, _, _)) in bnds.iter().enumerate() {
                    let e: f32 = xr[a0..b0].iter().map(|v| v * v).sum();
                    let r = (btt[bi] / be[bi].max(1e-9)).min(1.0);
                    xmin.push((r * e).max(self.ath_l[bi]));
                }
            }
            out.push(GrIn { xr, bt, xmin, pe });
        }
        out
    }

    /// The encoder's low-pass at `cutoff`: (lines of a long granule, of a short window) and
    /// their gains, those under 1.
    fn taper(&self, cutoff: f64) -> (Vec<(usize, f32)>, Vec<(usize, f32)>) {
        let fs = self.fs;
        let mk = |lines: usize| -> Vec<(usize, f32)> {
            if cutoff >= fs / 2.0 {
                return Vec::new();
            }
            let per = fs / 2.0 / lines as f64;
            (0..lines)
                .filter_map(|j| {
                    let f = (j as f64 + 0.5) * per;
                    let k = if f >= cutoff {
                        0.0
                    } else if f > 0.95 * cutoff {
                        (0.5 + 0.5 * (std::f64::consts::PI * (f - 0.95 * cutoff) / (0.05 * cutoff)).cos()) as f32
                    } else {
                        1.0
                    };
                    (k < 1.0).then_some((j, k))
                })
                .collect()
        };
        (mk(576), mk(192))
    }

    /// The bitrates of this rate's MPEG version (MPEG-2.5: LAME's, up to 64 kbps).
    fn kbps_list(&self) -> &'static [u32] {
        if !self.lsf {
            &KBPS_V1
        } else if self.fsi >= 6 {
            &KBPS_V2[..8]
        } else {
            &KBPS_V2
        }
    }

    /// The knob's bitrate as one of this version's (nearest, log distance).
    fn snap(&self, k: f32) -> u32 {
        let l = k.max(1.0).ln();
        *self.kbps_list().iter().min_by(|a, b| ((**a as f32).ln() - l).abs().total_cmp(&((**b as f32).ln() - l).abs())).unwrap()
    }

    fn cutoff(&self, kbps: u32) -> f64 {
        if !self.lowpass {
            return self.fs;
        }
        lame_lowpass(kbps, self.ch).min(20500.0).min(self.fs / 2.0)
    }
}

/// Threshold in quiet over a band (energy in the granule's lines): a sine at the band's lowest
/// point of the curve (`e_fs`: a full-scale sine's energy, 96 dB).
fn ath_min(lo: f64, hi: f64, e_fs: f32) -> f32 {
    let mut m = f64::MAX;
    let mut f = lo.max(20.0);
    while f <= hi.max(lo + 1.0) {
        m = m.min(psy::ath_db(f));
        f += (hi - lo).max(1.0) / 8.0;
    }
    e_fs * 10f32.powf((m as f32 - 96.0) / 10.0)
}

impl Engine for Mp3 {
    fn run(&mut self, x: &[Vec<f32>], kbps: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]) {
        // (performance log / simtest PROF=1 sections)
        let mut pm = crate::prof::start();
        let call0 = self.base + self.hist[0].len() as u64;
        for (h, c) in self.hist.iter_mut().zip(x) {
            h.extend_from_slice(c);
        }
        let end = self.base + self.hist[0].len() as u64;
        // attack flags of the granules whose detector window is in (to t + 330)
        let mut new_g = Vec::new();
        while t_of(self.g_att) + 330 + 20 <= end {
            new_g.push(self.g_att);
            self.g_att += 1;
        }
        let (base, hist) = (self.base, &self.hist);
        let flags: Vec<Vec<bool>> = new_g.par_iter().map(|&g| hist.iter().map(|h| Mp3::attack(h, base, g)).collect()).collect();
        for f in &flags {
            for (c, &a) in f.iter().enumerate() {
                self.att[c].push(a);
            }
        }
        // block types, in order: a granule's is fixed once the next one's attack is known
        // (LAME's state machine: short on an attack, start before, stop after)
        let have = self.att[0].len();
        if self.g_enc == 0 && self.bts[0].is_empty() && have > 0 && !self.primed {
            for c in 0..self.ch {
                self.old[c] = if self.att[c][0] { SHORT } else { NORM };
            }
            self.primed = true;
        }
        for c in 0..self.ch {
            let done = self.bts[c].len();
            for i in done..have.saturating_sub(1) {
                let a_next = self.att[c][i + 1];
                // `old`: the type this granule had before the next one was seen
                let mut cur = self.old[c];
                let mut next_old = NORM;
                if !a_next {
                    if cur == SHORT {
                        next_old = STOP;
                    }
                } else {
                    next_old = SHORT;
                    if cur == NORM {
                        cur = START;
                    }
                    if cur == STOP {
                        cur = SHORT;
                    }
                }
                self.bts[c].push(cur);
                self.old[c] = next_old;
            }
        }
        // whole frames whose types are fixed (granules a frame: 2, MPEG-2 / 2.5 one)
        let gpf: usize = if self.lsf { 1 } else { 2 };
        let nfix = self.bts[0].len();
        let nfr = nfix / gpf;
        if nfr > 0 {
            let g0 = self.g_enc;
            let stereo = self.ch == 2;
            // frame budgets, in order (padding for 44.1 kHz): side information 17 / 32 bytes
            // (MPEG-2: 9 / 17), a frame 144 (72) slots × bitrate / rate
            let side = match (self.lsf, stereo) {
                (false, true) => 256,
                (false, false) | (true, true) => 136,
                (true, false) => 72,
            };
            let spf = if self.lsf { 72.0 } else { 144.0 };
            let fbits: Vec<(FrameBits, f64)> = (0..nfr as u64)
                .map(|f| {
                    let t = t_of(g0 + gpf as u64 * f);
                    let k = self.snap(kbps(t.saturating_sub(call0).min(u32::MAX as u64) as usize));
                    let slots = spf * k as f64 * 1000.0 / self.fs;
                    let mut b = slots.floor();
                    self.slot_acc += slots - b;
                    if self.slot_acc >= 1.0 {
                        self.slot_acc -= 1.0;
                        b += 1.0;
                    }
                    let frame = (b * 8.0) as i32;
                    let mean = (frame - side - 32) / gpf as i32;
                    // LAME 3.100's ResvFrameBegin: its default buffer of 8 × 1440 bits (not the
                    // strict ISO one) less the frame, at most main_data_begin's 9 bits of bytes
                    // (MPEG-2: 8 bits)
                    let resv_max = (8 * 1440 - frame).clamp(0, 8 * 256 * gpf as i32 - 8);
                    (FrameBits { mean, resv_max: resv_max - resv_max % 8 }, self.cutoff(k))
                })
                .collect();
            let gs = chunk_groups(g0 / gpf as u64, nfr);
            pm.lap(71, "codec attack+types");
            let me = &*self;
            // analysis of each frame's granules (groups warmed on the two granules before)
            let analysed: Vec<(Vec<Fr>, Vec<Ana>)> = gs
                .par_iter()
                .enumerate()
                .map(|(gi, r)| {
                    let mut ana = me.ana.clone();
                    let first = g0 + (gpf * r.start) as u64;
                    if gi > 0 {
                        me.warm(&mut ana, &me.hist, me.base, first);
                    }
                    let mut v = Vec::with_capacity(r.len());
                    for f in r.clone() {
                        let mut grs: Vec<Vec<GrIn>> = Vec::with_capacity(gpf);
                        for k in 0..gpf {
                            let g = g0 + (gpf * f + k) as u64;
                            let bt: Vec<u8> = (0..me.ch).map(|c| me.bts[c][(g - g0) as usize]).collect();
                            grs.push(me.analyse(&mut ana, &me.hist, me.base, g, &bt, fbits[f].1));
                        }
                        let ms = stereo && mid_side(&mut grs);
                        v.push(Fr { gr: grs, ms });
                    }
                    (v, ana)
                })
                .collect();
            let frames: Vec<&Fr> = analysed.iter().flat_map(|a| a.0.iter()).collect();
            pm.lap(67, "codec analysis");
            // the reservoir model over the call's frames, in order (cheap: no coding)
            let mut model = Vec::with_capacity(nfr + 1);
            let mut mspend = Vec::with_capacity(nfr);
            let mut lm = self.model;
            for (f, fr) in frames.iter().enumerate() {
                model.push(lm);
                let (sp, after) = model_frame(&fr.gr, &fbits[f].0, lm);
                mspend.push(sp);
                lm = after;
            }
            model.push(lm);
            // rate control, the groups' chunks in parallel: a chunk starts at the model's level
            let resv0 = self.resv;
            let fsi = self.fsi;
            let f0 = g0 / gpf as u64;
            let coded_g: Vec<(Vec<Vec<Vec<GrOut>>>, i32)> = gs
                .par_iter()
                .map(|r| {
                    let mut lv = resv0;
                    let v = r
                        .clone()
                        .map(|f| {
                            if (f0 + f as u64).is_multiple_of(CHUNK) {
                                // (the true level is never below the model's: the excess stuffed)
                                debug_assert!(f == r.start || lv >= model[f], "level {lv} under the model's {}", model[f]);
                                lv = model[f];
                            }
                            let (o, after) = code_frame(&frames[f].gr, &fbits[f].0, lv, fsi, model[f + 1], mspend[f]);
                            lv = after;
                            o
                        })
                        .collect();
                    (v, lv)
                })
                .collect();
            let resv_after = coded_g.last().map(|g| g.1).unwrap_or(resv0);
            let coded: Vec<Vec<Vec<GrOut>>> = coded_g.into_iter().flat_map(|g| g.0).collect();
            pm.lap(68, "codec rate");
            // decoding (groups warmed on the two granules before: the overlap and the
            // synthesis' 16 vectors come out exact)
            let decoded: Vec<(Vec<Vec<f32>>, Vec<Dec>)> = gs
                .par_iter()
                .enumerate()
                .map(|(gi, r)| {
                    // (a group's first granule g: its state after g − 2 and g − 1 decoded from
                    // nothing — or, when the call has fewer granules before it (MPEG-2, a chunk
                    // starting at the call's second frame), from the call's starting state)
                    let g_first = gpf * r.start;
                    let mut dec = if gi == 0 || g_first < 2 { me.dec.clone() } else { vec![Dec::default(); me.ch] };
                    let mut tmp = Vec::new();
                    if gi > 0 {
                        for gw in g_first.saturating_sub(2)..g_first {
                            let (pf, k) = (gw / gpf, gw % gpf);
                            for c in 0..me.ch {
                                let bt = frames[pf].gr[k][c].bt;
                                let xr = unms(&coded[pf][k], c, frames[pf].ms);
                                tmp.clear();
                                dec[c].granule(&xr, bt, &mut tmp);
                            }
                        }
                    }
                    let mut o = vec![Vec::with_capacity(r.len() * 576 * gpf); me.ch];
                    for f in r.clone() {
                        for k in 0..gpf {
                            for c in 0..me.ch {
                                let bt = frames[f].gr[k][c].bt;
                                let xr = unms(&coded[f][k], c, frames[f].ms);
                                dec[c].granule(&xr, bt, &mut o[c]);
                            }
                        }
                    }
                    (o, dec)
                })
                .collect();
            pm.lap(70, "codec decode");
            self.resv = resv_after;
            self.model = lm;
            if let Some(l) = analysed.last() {
                self.ana = l.1.clone();
            }
            if let Some(l) = decoded.last() {
                self.dec = l.1.clone();
            }
            for g in &decoded {
                for (c, o) in out.iter_mut().enumerate() {
                    let v = &g.0[c];
                    let s = self.skip.min(v.len());
                    o.extend_from_slice(&v[s..]);
                }
                let s = self.skip.min(g.0[0].len());
                self.skip -= s;
            }
            for c in 0..self.ch {
                self.bts[c].drain(..gpf * nfr);
                self.att[c].drain(..gpf * nfr);
            }
            self.g_enc += (gpf * nfr) as u64;
        }
        // keep the input the next granules need (two granules before the next to code, and
        // the windows' reach)
        let keep_from = t_of(self.g_enc).saturating_sub(5 * 576 + 1024).max(self.base);
        let d = (keep_from - self.base) as usize;
        for h in self.hist.iter_mut() {
            h.drain(..d);
        }
        self.base = keep_from;
    }
    /// A granule is coded once its type is fixed — once the next granule's attack is known
    /// (its detector reaches 350 samples into it) — and with its frame's others: at most 349
    /// samples into a granule, a frame of granules waiting, and the coder's delay.
    fn lag(&self) -> usize {
        349 + 576 * if self.lsf { 1 } else { 2 } + DELAY
    }
}

/// A frame's analysed granules [granule][channel] (two; MPEG-2 one) and whether they are
/// mid / side.
struct Fr {
    gr: Vec<Vec<GrIn>>,
    ms: bool,
}

/// Mid / side (joint stereo) for a frame whose two channels are alike: both granules' lines
/// as M = (L + R) / √2, S = (L − R) / √2 when the side carries under 35 % of the mid's
/// energy and the block types agree; the allowed noise the lower of the two sides'. True when
/// done.
fn mid_side(pair: &mut [Vec<GrIn>]) -> bool {
    let alike = pair.iter().all(|g| {
        let (l, r) = (&g[0], &g[1]);
        if l.bt != r.bt {
            return false;
        }
        let (mut m, mut s) = (0.0f32, 0.0f32);
        for i in 0..576 {
            m += (l.xr[i] + r.xr[i]).powi(2);
            s += (l.xr[i] - r.xr[i]).powi(2);
        }
        s < 0.35 * m
    });
    if !alike {
        return false;
    }
    let k = std::f32::consts::FRAC_1_SQRT_2;
    for g in pair.iter_mut() {
        let (a, b) = g.split_at_mut(1);
        let (l, r) = (&mut a[0], &mut b[0]);
        for i in 0..576 {
            let (x, y) = (l.xr[i], r.xr[i]);
            l.xr[i] = (x + y) * k;
            r.xr[i] = (x - y) * k;
        }
        for (p, q) in l.xmin.iter_mut().zip(r.xmin.iter_mut()) {
            let m = p.min(*q);
            *p = m;
            *q = m;
        }
    }
    true
}

/// The decoded lines of channel c of a coded granule, mid / side turned back to L / R.
fn unms(g: &[GrOut], c: usize, ms: bool) -> Vec<f32> {
    if !ms {
        return g[c].xr.clone();
    }
    let k = std::f32::consts::FRAC_1_SQRT_2;
    let sg = if c == 0 { 1.0 } else { -1.0 };
    g[0].xr.iter().zip(&g[1].xr).map(|(m, s)| (m + sg * s) * k).collect()
}

#[cfg(test)]
mod tests {
    use super::super::mp2::tests::{music, snr_through};
    use super::*;

    #[test]
    fn hybrid_filterbank_alone_reconstructs() {
        // every granule coded with all the bits it wants: near the filterbank's own error
        let x = music(44100);
        let snr = snr_through(&mut Mp3::new(44100.0, 1, false), &x, 320.0, 3000);
        assert!(snr > 15.0, "{snr:.1} dB");
    }

    #[test]
    fn layer3_codes_better_with_more_bits() {
        let x = music(44100);
        let lo = snr_through(&mut Mp3::new(44100.0, 1, true), &x, 48.0, 3000);
        let hi = snr_through(&mut Mp3::new(44100.0, 1, true), &x, 192.0, 3000);
        assert!(hi > lo + 3.0 && lo > 3.0, "48 kbps {lo:.1} dB, 192 kbps {hi:.1} dB");
    }

    /// (v0.8.142) LAME 3.100's own choice of rate (`lame -m m -b K` on a 44.1 kHz file, run
    /// here: "Resampling: input 44.1 kHz output 8 kHz" …).
    #[test]
    fn the_rate_is_lames_for_each_bitrate() {
        for (k, want) in [(8, 8000.0), (16, 16000.0), (24, 16000.0), (32, 22050.0), (40, 24000.0), (48, 32000.0), (56, 32000.0), (64, 44100.0), (128, 44100.0), (320, 44100.0)] {
            assert_eq!(lame_out_rate(k, 1, 44100.0), want, "{k} kbps");
        }
        // stereo from 48 kHz (the sound): the table without the mono × 1.5
        for (k, want) in [(32, 16000.0), (64, 24000.0), (96, 32000.0), (112, 44100.0), (128, 48000.0)] {
            assert_eq!(lame_out_rate(k, 2, 48000.0), want, "{k} kbps stereo");
        }
    }

    /// (v0.8.142) MPEG-2 and MPEG-2.5 Layer III (one granule a frame, the scalefactors in
    /// partitions) code, better with more bits.
    #[test]
    fn mpeg2_layer3_codes_better_with_more_bits() {
        for fs in [16000.0, 22050.0, 8000.0] {
            let x: Vec<f32> = super::super::mp2::tests::music((fs * 1.5) as usize).iter().enumerate().map(|(i, v)| v * 0.5 + 3000.0 * (i as f32 * 2000.0 / fs as f32 * std::f32::consts::TAU).sin()).collect();
            let lo = snr_through(&mut Mp3::new(fs, 1, true), &x, 8.0, 3000);
            let hi = snr_through(&mut Mp3::new(fs, 1, true), &x, 64.0, 3000);
            assert!(hi > lo + 3.0 && lo > 1.0, "{fs} Hz: 8 kbps {lo:.1} dB, 64 kbps {hi:.1} dB");
        }
    }

    #[test]
    fn huffman_counts_a_known_pair() {
        // table 1: (1, 1) is 3 bits + 2 signs, (1, 0) 2 bits + 1 sign; zeros take no table
        assert_eq!(best_bits(&[1, 1]), 5);
        assert_eq!(best_bits(&[1, 0]), 3);
        assert_eq!(best_bits(&[0, 0]), 0);
        // escape: 20 is 15 + 5: table 18 (3 linbits) or 24 (4 linbits), with the sign
        assert_eq!(best_bits(&[20, 0]), (T16L[240] as u32 + 3).min(T24L[240] as u32 + 4));
    }
}
