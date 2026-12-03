//! (v0.8.140) AAC-LC (MPEG-4 Audio, ISO/IEC 14496-3, low complexity profile), written here
//! (encoder and decoder).
//!
//! Encoder: frames of 1024 samples, an MDCT over 2048 with the sine window — long, long-start,
//! eight short (8 × 128 lines) or long-stop on attacks (the detector as the MP3 coder's, on
//! the short windows' span); the psychoacoustic model (`psy`, 2048- and 256-point FFTs,
//! tone-masking-noise 18 dB / noise-masking-tone 6 dB as the standard's informative model)
//! giving each scalefactor band its allowed noise (with the threshold in quiet); the
//! bandwidth by bitrate per channel (FFmpeg's native AAC encoder's formula); quantisation
//! |x|^¾ with a scalefactor per band (one window group per short window) found by two loops —
//! a common gain fitting the bits, the bands over their allowance amplified 3 dB a round, the
//! scalefactors' differences within ±60; the noiseless coding's bits counted exactly: the
//! eleven spectral codebooks (quads and pairs, signs, escapes) with the sections chosen by a
//! trellis over the bands, the scalefactor codebook's differences, section and side
//! information, the ADTS header; CBR with the bit reservoir (6144 bits a channel); mid / side
//! for the sound when its sides are alike. Decoder: dequantisation, IMDCT with the windows,
//! overlap-add. In parallel as the MP3 coder (groups warmed on the frames before; the reservoir
//! in chunks from its model's level, v0.8.141).

use super::aactab::*;
use super::mdct::Mdct;
use super::psy::{self, Psy};
use super::Engine;
use rayon::prelude::*;
use std::sync::OnceLock;

const ONLY_LONG: u8 = 0;
const LONG_START: u8 = 1;
const EIGHT_SHORT: u8 = 2;
const LONG_STOP: u8 = 3;
const PAD: u64 = 4096;
/// Decoded sample k is input sample k − 1024 (the overlap).
pub const DELAY: usize = 1024;

struct Tabs {
    long: Mdct,
    short: Mdct,
    pow43: Vec<f32>,
    /// The long windows by window sequence and the short window (made once).
    lwin: Vec<Vec<f32>>,
    swin: Vec<f32>,
}

fn tabs() -> &'static Tabs {
    static T: OnceLock<Tabs> = OnceLock::new();
    T.get_or_init(|| {
        let pi = std::f64::consts::PI;
        // (the rising halves of the long (1024) and short (128) sine windows)
        let wl: Vec<f32> = (0..1024).map(|i| (pi / 2048.0 * (i as f64 + 0.5)).sin() as f32).collect();
        let ws: Vec<f32> = (0..128).map(|i| (pi / 256.0 * (i as f64 + 0.5)).sin() as f32).collect();
        let lwin = (0..4).map(|q| long_window(&wl, &ws, q)).collect();
        let swin = (0..256).map(|i| if i < 128 { ws[i] } else { ws[255 - i] }).collect();
        Tabs { long: Mdct::new(2048), short: Mdct::new(256), pow43: (0..8192).map(|i| (i as f64).powf(4.0 / 3.0) as f32).collect(), lwin, swin }
    })
}

/// The long window of a window sequence (2048 values) from the windows' rising halves.
fn long_window(wl: &[f32], ws: &[f32], seq: u8) -> Vec<f32> {
    let mut w = vec![0.0f32; 2048];
    for i in 0..1024 {
        // first half: long rising, or (stop) zeros, the short rise, ones
        w[i] = if seq == LONG_STOP {
            match i {
                0..=447 => 0.0,
                448..=575 => ws[i - 448],
                _ => 1.0,
            }
        } else {
            wl[i]
        };
        // second half: long falling, or (start) ones, the short fall, zeros
        w[1024 + i] = if seq == LONG_START {
            match i {
                0..=447 => 1.0,
                448..=575 => ws[127 - (i - 448)],
                _ => 0.0,
            }
        } else {
            wl[1023 - i]
        };
    }
    w
}

/// Bands: (first line, end line, window) in coding order; long: one window.
fn bands(seq: u8, long_off: &[usize]) -> Vec<(usize, usize, usize)> {
    if seq == EIGHT_SHORT {
        let mut v = Vec::new();
        for w in 0..8 {
            for b in 0..SWB_OFFSET_128_48.len() - 1 {
                v.push((w * 128 + SWB_OFFSET_128_48[b], w * 128 + SWB_OFFSET_128_48[b + 1], w));
            }
        }
        v
    } else {
        long_off.windows(2).map(|p| (p[0], p[1], 0)).collect()
    }
}

// ---------------------------------------------------------------------------
// Noiseless coding: bits
// ---------------------------------------------------------------------------

/// Escape bits of a codebook 11 value ≥ 16: N − 4 ones, a zero, N bits (N = ⌊log₂ v⌋).
#[inline]
fn esc_bits(v: u32) -> u32 {
    if v < 16 {
        0
    } else {
        let n = 31 - v.leading_zeros();
        2 * n - 3
    }
}

/// Bits of values `q` (signed) with spectral codebook `cb` (1…11); None if out of its range.
/// (The reference `band_bits` is checked against.)
#[cfg(test)]
fn book_bits(q: &[i32], cb: usize) -> Option<u32> {
    let (len, dim, mx, signed) = BOOKS[cb - 1];
    let mut bits = 0u32;
    for c in q.chunks(dim) {
        let mut idx = 0usize;
        for &v in c {
            let a = v.unsigned_abs();
            if cb != 11 && a > mx {
                return None;
            }
            if signed {
                idx = idx * (2 * mx as usize + 1) + (v + mx as i32) as usize;
            } else {
                let a = a.min(16);
                idx = idx * (mx as usize + 1) + a as usize;
                if v != 0 {
                    bits += 1;
                }
                if cb == 11 {
                    bits += esc_bits(v.unsigned_abs());
                }
            }
        }
        bits += len[idx] as u32;
    }
    Some(bits)
}

/// Candidate codebooks for a band whose largest |value| is `m`. (`band_bits` gives them so.)
#[cfg(test)]
fn candidates(m: u32) -> &'static [usize] {
    match m {
        0 => &[0],
        1 => &[1, 2, 3, 4],
        2 => &[3, 4, 5, 6],
        3 | 4 => &[5, 6, 7, 8],
        5..=7 => &[7, 8, 9, 10],
        8..=12 => &[9, 10, 11],
        _ => &[11],
    }
}

/// The spectral codebooks packed by index layout (two books whose values index alike, their
/// code lengths in the low and high 16 bits of one word — a band's sum stays under 2¹⁶):
/// 1|2 signed quads, 3|4 unsigned quads, 5|6 signed pairs, 7|8 and 9|10 unsigned pairs; 11.
struct Packs {
    lay: [Vec<u32>; 6],
}

fn packs() -> &'static Packs {
    static P: OnceLock<Packs> = OnceLock::new();
    P.get_or_init(|| {
        let two = |a: usize, b: usize| -> Vec<u32> { BOOKS[a - 1].0.iter().zip(BOOKS[b - 1].0).map(|(&x, &y)| x as u32 | (y as u32) << 16).collect() };
        Packs { lay: [two(1, 2), two(3, 4), two(5, 6), two(7, 8), two(9, 10), BOOKS[10].0.iter().map(|&x| x as u32).collect()] }
    })
}

/// Packed lengths of signed quads (books 1|2): Σ over the quads.
#[inline]
fn quads_signed(q: &[i32], t: &[u32]) -> u32 {
    let mut acc = 0u32;
    for c in q.chunks_exact(4) {
        acc += t[(((c[0] + 1) * 3 + c[1] + 1) * 3 + c[2] + 1) as usize * 3 + (c[3] + 1) as usize];
    }
    acc
}

/// Packed lengths of unsigned quads (books 3|4) and the values that are not zero (sign bits).
#[inline]
fn quads_unsigned(q: &[i32], t: &[u32]) -> (u32, u32) {
    let (mut acc, mut nz) = (0u32, 0u32);
    for c in q.chunks_exact(4) {
        let a = |v: i32| v.unsigned_abs() as usize;
        acc += t[((a(c[0]) * 3 + a(c[1])) * 3 + a(c[2])) * 3 + a(c[3])];
        nz += c.iter().map(|&v| u32::from(v != 0)).sum::<u32>();
    }
    (acc, nz)
}

/// Packed lengths of signed pairs (books 5|6).
#[inline]
fn pairs_signed(q: &[i32], t: &[u32]) -> u32 {
    let mut acc = 0u32;
    for c in q.chunks_exact(2) {
        acc += t[(c[0] + 4) as usize * 9 + (c[1] + 4) as usize];
    }
    acc
}

/// Packed lengths of unsigned pairs of `base` values (books 7|8, 9|10) and the values that
/// are not zero.
#[inline]
fn pairs_unsigned(q: &[i32], t: &[u32], base: usize) -> (u32, u32) {
    let (mut acc, mut nz) = (0u32, 0u32);
    for c in q.chunks_exact(2) {
        acc += t[c[0].unsigned_abs() as usize * base + c[1].unsigned_abs() as usize];
        nz += u32::from(c[0] != 0) + u32::from(c[1] != 0);
    }
    (acc, nz)
}

/// Book 11's lengths, escapes and sign bits.
#[inline]
fn pairs_esc(q: &[i32], t: &[u32]) -> u32 {
    let mut acc = 0u32;
    for c in q.chunks_exact(2) {
        let (x, y) = (c[0].unsigned_abs(), c[1].unsigned_abs());
        acc += t[x.min(16) as usize * 17 + y.min(16) as usize] + esc_bits(x) + esc_bits(y) + u32::from(x != 0) + u32::from(y != 0);
    }
    acc
}

/// A band's own bits with each of its candidate codebooks (those `candidates` gives for its
/// largest |value| `m`, whose ranges hold every value): as `book_bits`, two books a pass (their
/// lengths packed), the sign bits counted with them. The count of candidates.
fn band_bits(q: &[i32], m: u32, out: &mut [(usize, u32); 4]) -> usize {
    let lo = |s: u32| s & 0xFFFF;
    let hi = |s: u32| s >> 16;
    let pk = &packs().lay;
    match m {
        0 => {
            out[0] = (0, 0);
            1
        }
        1 => {
            let s = quads_signed(q, &pk[0]);
            let (u, nz) = quads_unsigned(q, &pk[1]);
            *out = [(1, lo(s)), (2, hi(s)), (3, lo(u) + nz), (4, hi(u) + nz)];
            4
        }
        2 => {
            let (u, nz) = quads_unsigned(q, &pk[1]);
            let s = pairs_signed(q, &pk[2]);
            *out = [(3, lo(u) + nz), (4, hi(u) + nz), (5, lo(s)), (6, hi(s))];
            4
        }
        3 | 4 => {
            let s = pairs_signed(q, &pk[2]);
            let (u, nz) = pairs_unsigned(q, &pk[3], 8);
            *out = [(5, lo(s)), (6, hi(s)), (7, lo(u) + nz), (8, hi(u) + nz)];
            4
        }
        5..=7 => {
            let (u, nz) = pairs_unsigned(q, &pk[3], 8);
            let (w, _) = pairs_unsigned(q, &pk[4], 13);
            *out = [(7, lo(u) + nz), (8, hi(u) + nz), (9, lo(w) + nz), (10, hi(w) + nz)];
            4
        }
        8..=12 => {
            let (w, nz) = pairs_unsigned(q, &pk[4], 13);
            out[0] = (9, lo(w) + nz);
            out[1] = (10, hi(w) + nz);
            out[2] = (11, pairs_esc(q, &pk[5]));
            3
        }
        _ => {
            out[0] = (11, pairs_esc(q, &pk[5]));
            1
        }
    }
}

/// Section and spectral bits of one window group's bands (`ms`: each band's largest
/// |value|): the trellis over codebooks, a new section costing its header. (A band's best
/// way in is the same book's, or the cheapest of all plus a header; only the total is needed —
/// the bands without a codebook are the all-zero ones whichever path is taken.)
fn sections_bits(q: &[i32], bands: &[(usize, usize, usize)], ms: &[u32], short: bool) -> u32 {
    let hdr = if short { 4 + 3 } else { 4 + 5 };
    if bands.is_empty() {
        return 0;
    }
    let inf = u32::MAX / 4;
    let mut prev = [inf; 12];
    let mut own = [(0usize, 0u32); 4];
    for (b, &(a, z, _)) in bands.iter().enumerate() {
        let n = band_bits(&q[a..z], ms[b], &mut own);
        let min_all = prev.iter().copied().min().unwrap_or(inf);
        let mut cur = [inf; 12];
        for &(cb, o) in &own[..n] {
            let into = if b == 0 { hdr } else { prev[cb].min(min_all + hdr) };
            cur[cb] = into + o;
        }
        prev = cur;
    }
    prev.iter().copied().min().unwrap_or(0)
}

// ---------------------------------------------------------------------------
// Quantisation
// ---------------------------------------------------------------------------

#[derive(Clone)]
pub struct FrIn {
    spec: Vec<f32>,
    seq: u8,
    xmin: Vec<f32>,
    pe: f32,
}

#[derive(Clone, Default)]
pub struct FrOut {
    spec: Vec<f32>,
    bits: u32,
}

/// 2^(−0.1875 · (sf − 100)) (quantising) and 2^(0.25 · (sf − 100)) (the step), by sf.
fn sf_tabs() -> &'static ([f32; 256], [f32; 256]) {
    static T: OnceLock<([f32; 256], [f32; 256])> = OnceLock::new();
    T.get_or_init(|| (std::array::from_fn(|i| (-0.1875 * (i as i32 - 100) as f32).exp2()), std::array::from_fn(|i| (0.25 * (i as i32 - 100) as f32).exp2())))
}

/// Most bands of a frame (eight short windows of 14).
const NBA: usize = 112;

/// Code one channel's frame within `max_bits`.
fn code_ch(f: &FrIn, max_bits: u32, long_off: &[usize]) -> FrOut {
    if f.spec.iter().all(|&v| v == 0.0) {
        return FrOut { spec: vec![0.0; 1024], bits: 8 + 14 };
    }
    let short = f.seq == EIGHT_SHORT;
    let bnds = bands(f.seq, long_off);
    let nb = bnds.len();
    let per_group = if short { SWB_OFFSET_128_48.len() - 1 } else { nb };
    // ((v0.8.158) a zero line without the `powf` call: |±0| = +0, and 0^¾ = +0 exactly, the
    // value it gave)
    let xrpow: Vec<f32> = f.spec.iter().map(|v| if *v == 0.0 { 0.0 } else { v.abs().powf(0.75) }).collect();
    // −1 where the line is negative, else 0
    let sgn: Vec<i32> = f.spec.iter().map(|&v| -i32::from(v < 0.0)).collect();
    // each band's largest |value|^¾ (×k, +c and floor keep the order of the values)
    let xmax: Vec<f32> = bnds.iter().map(|&(a, b, _)| xrpow[a..b].iter().fold(0.0f32, |x, &y| x.max(y))).collect();
    let side = 8 + if short { 15 } else { 11 } + 3;
    let tb = tabs();
    let (qk, qs) = sf_tabs();
    // quantise with scalefactors sf[b]: values, each band's largest |value|, and their bits
    // (None: a value out of range or scalefactor differences beyond ±60)
    let quant = |sf: &[i32], q: &mut [i32; 1024], ms: &mut [u32; NBA], limit: u32| -> Option<u32> {
        for (bi, &(a, b, _)) in bnds.iter().enumerate() {
            let k = qk[sf[bi] as usize];
            if (xmax[bi] * k + 0.4054).floor() > 8191.0 {
                return None;
            }
            let mut m = 0i32;
            for ((o, &x), &sg) in q[a..b].iter_mut().zip(&xrpow[a..b]).zip(&sgn[a..b]) {
                // SAFETY: within 0 … 8191 (the band's largest was checked just above).
                // ((v0.8.158) the conversion truncates, which is the floor this took before:
                // the value is ≥ 0.4054 — |x|^¾ ≥ 0 times a step > 0, plus 0.4054)
                let v = unsafe { (x * k + 0.4054).to_int_unchecked::<i32>() };
                m = m.max(v);
                // (the sign: −v where the line is negative, as (v ^ s) − s with s = −1)
                *o = (v ^ sg) - sg;
            }
            ms[bi] = m as u32;
        }
        let mut bits = side;
        let mut last: Option<i32> = None;
        for g in 0..nb / per_group {
            let g0 = g * per_group;
            bits += sections_bits(q, &bnds[g0..g0 + per_group], &ms[g0..g0 + per_group], short);
            // (a trial over its bits is not counted to its end: the parts only add)
            if bits > limit {
                return None;
            }
            for j in g0..g0 + per_group {
                if ms[j] == 0 {
                    continue;
                }
                let s = sf[j];
                let d = match last {
                    None => 0,
                    Some(l) => s - l,
                };
                if d.abs() > 60 {
                    return None;
                }
                bits += SF_BITS[(d + 60) as usize] as u32;
                last = Some(s);
            }
        }
        Some(bits)
    };
    // (no gain below the one that keeps a band's largest value within 8191: its own part)
    let floor0: Vec<Option<i32>> = xmax.iter().map(|&m| (m > 0.0).then(|| (100.0 + (m.log2() - 8191f32.log2()) / 0.1875).floor() as i32)).collect();
    let mut q = [0i32; 1024];
    let mut ms = [0u32; NBA];
    // inner loop: the common gain (smallest that fits); `q`: the values at the gain found
    let inner = |amp: &[i32], from: i32, q: &mut [i32; 1024], ms: &mut [u32; NBA]| -> Option<(i32, u32)> {
        let sf = |g: i32| -> [i32; NBA] {
            let mut v = [0i32; NBA];
            for (o, &a) in v.iter_mut().zip(amp) {
                *o = (g - a).clamp(0, 255);
            }
            v
        };
        let (mut wq, mut wm) = ([0i32; 1024], [0u32; NBA]);
        let fits = |g: i32, q: &mut [i32; 1024], ms: &mut [u32; NBA]| quant(&sf(g), q, ms, max_bits).filter(|&b| b <= max_bits);
        let floor = floor0.iter().zip(amp).map(|(f, &a)| f.map_or(0, |f| f + a)).max().unwrap_or(0).clamp(0, 255);
        if from > 0 {
            // after amplifying: the gain raised a step at a time from the last one (as the MP3
            // coder's outer loop; none below the floor can fit)
            for g in from.max(floor)..256 {
                if let Some(b) = fits(g, q, ms) {
                    return Some((g, b));
                }
            }
            return None;
        }
        let (mut lo, mut hi) = (floor, 255);
        if lo > 255 {
            return None;
        }
        let b = fits(hi, &mut wq, &mut wm)?;
        let mut ok = (hi, b);
        q.copy_from_slice(&wq);
        ms.copy_from_slice(&wm);
        while lo < hi {
            let mid = (lo + hi) / 2;
            if let Some(b) = fits(mid, &mut wq, &mut wm) {
                hi = mid;
                ok = (mid, b);
                q.copy_from_slice(&wq);
                ms.copy_from_slice(&wm);
            } else {
                lo = mid + 1;
            }
        }
        // (the last trial that fitted is at lo: hi only moves to a fitting gain)
        debug_assert_eq!(ok.0, lo);
        Some(ok)
    };
    // noise per band, and its measures against the allowance (a band's values depend only
    // on its scalefactor: one not changed is not counted again)
    let mut nc: Vec<(i32, f32, f32)> = vec![(i32::MIN, 0.0, 0.0); nb];
    let mut noise = |sf: &[i32], q: &[i32; 1024], nz: &mut [f32; NBA]| -> (u32, f32, f32) {
        let (mut over, mut on, mut tn) = (0u32, 0.0f32, 0.0f32);
        for (bi, &(a, b, _)) in bnds.iter().enumerate() {
            if nc[bi].0 != sf[bi] {
                let step = qs[sf[bi] as usize];
                let mut n = 0.0f32;
                for i in a..b {
                    let d = f.spec[i].abs() - tb.pow43[q[i].unsigned_abs() as usize] * step;
                    n += d * d;
                }
                nc[bi] = (sf[bi], n, 10.0 * (n.max(1e-30) / f.xmin[bi].max(1e-30)).log10());
            }
            let (_, n, r) = nc[bi];
            if r > 0.0 {
                over += 1;
                on += r;
            }
            tn += r;
            nz[bi] = n;
        }
        (over, on, tn)
    };
    let mut amp = [0i32; NBA];
    let Some((mut g, mut bits)) = inner(&amp[..nb], 0, &mut q, &mut ms) else {
        return FrOut { spec: vec![0.0; 1024], bits: 8 + 14 };
    };
    let sf_of = |amp: &[i32], g: i32| -> [i32; NBA] {
        let mut v = [0i32; NBA];
        for (o, &a) in v.iter_mut().zip(amp) {
            *o = (g - a).clamp(0, 255);
        }
        v
    };
    let mut nz = [0.0f32; NBA];
    let (mut over, mut on, mut tn) = noise(&sf_of(&amp[..nb], g), &q, &mut nz);
    let mut best = (over, on, tn, sf_of(&amp[..nb], g), q, bits);
    let mut age = 0;
    for _ in 0..12 {
        if over == 0 {
            break;
        }
        let mut any = false;
        for bi in 0..nb {
            if nz[bi] > f.xmin[bi] && amp[bi] < 60 {
                amp[bi] += 2;
                any = true;
            }
        }
        if !any {
            break;
        }
        let Some((g2, b2)) = inner(&amp[..nb], g, &mut q, &mut ms) else { break };
        g = g2;
        bits = b2;
        (over, on, tn) = noise(&sf_of(&amp[..nb], g), &q, &mut nz);
        let better = over < best.0 || (over == best.0 && on < best.1) || (over == best.0 && on == best.1 && tn < best.2);
        if better {
            best = (over, on, tn, sf_of(&amp[..nb], g), q, bits);
            age = 0;
        } else {
            age += 1;
            if age > 3 && best.0 == 0 {
                break;
            }
        }
    }
    let (_, _, _, sf, q, bits) = best;
    let mut spec = vec![0.0f32; 1024];
    for (bi, &(a, b, _)) in bnds.iter().enumerate() {
        let step = qs[sf[bi] as usize];
        for i in a..b {
            let v = tb.pow43[q[i].unsigned_abs() as usize] * step;
            spec[i] = if q[i] < 0 { -v } else { v };
        }
    }
    FrOut { spec, bits }
}

/// A frame (all channels) and whether it is mid / side.
struct Fr {
    ch: Vec<FrIn>,
    ms: bool,
}

#[derive(Clone, Copy)]
struct Budget {
    mean: i32,
    resv_max: i32,
    long_n: usize,
}

/// The reservoir model's frame from level `resv` (see the MP3 coder's CHUNK): the channels
/// spending their whole allowance. (bits, level after).
fn model_frame(fr: &Fr, bd: &Budget, resv: i32) -> (i32, i32) {
    let pe: Vec<f32> = fr.ch.iter().map(|c| c.pe * 576.0 / 1024.0).collect();
    let (targ, _) = super::mp3::targets(resv, bd.resv_max, bd.mean, &pe);
    let sp: i32 = targ.iter().map(|&t| t.min(6144) as i32).sum();
    let r = (resv + bd.mean - sp).clamp(0, bd.resv_max.max(0));
    (sp, r - r % 8)
}

/// One frame's rate control from reservoir level `resv`, keeping the level after it at
/// `floor` or above (the reservoir model's level after the frame): the coded channels and the
/// level after.
fn code_frame(fr: &Fr, bd: &Budget, resv: i32, long_off: &[usize], floor: i32) -> (Vec<FrOut>, i32) {
    // (the perceptual entropy of 1024 lines against the MP3 targets' 576)
    let pe: Vec<f32> = fr.ch.iter().map(|c| c.pe * 576.0 / 1024.0).collect();
    // (the reservoir as LAME's first granule sees it: the frame never spends more than its
    // own bits and the reservoir's)
    let (mut targ, _) = super::mp3::targets(resv, bd.resv_max, bd.mean, &pe);
    for t in targ.iter_mut() {
        *t = (*t).min(6144);
    }
    // what keeps the level at the floor (at least the model's spending: the level is at or
    // above the model's)
    let cap = (resv + bd.mean - floor).max(0) as u64;
    let sum: u64 = targ.iter().map(|&t| t as u64).sum();
    if sum > cap {
        for t in targ.iter_mut() {
            *t = (*t as u64 * cap / sum) as u32;
        }
    }
    let mut used = 0i32;
    let mut out = Vec::with_capacity(fr.ch.len());
    for (c, f) in fr.ch.iter().enumerate() {
        let o = code_ch(f, targ[c], long_off);
        used += o.bits as i32;
        out.push(o);
    }
    let _ = bd.long_n;
    let r = (resv + bd.mean - used).clamp(0, bd.resv_max.max(0));
    (out, r - r % 8)
}

// ---------------------------------------------------------------------------
// The engine
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Ana {
    long: Psy,
    short: Psy,
}

#[derive(Clone)]
struct Dec {
    ov: Vec<f32>,
}

impl Dec {
    fn frame(&mut self, spec: &[f32], seq: u8, out: &mut Vec<f32>) {
        let t = tabs();
        let mut y = vec![0.0f32; 2048];
        if seq == EIGHT_SHORT {
            let ws = &t.swin;
            let mut b = vec![0.0f32; 256];
            for w in 0..8 {
                t.short.inverse(&spec[w * 128..w * 128 + 128], &mut b);
                for i in 0..256 {
                    y[448 + 128 * w + i] += b[i] * ws[i] * (2.0 / 256.0);
                }
            }
        } else {
            let wl = &t.lwin[seq as usize];
            t.long.inverse(spec, &mut y);
            for i in 0..2048 {
                y[i] *= wl[i] * (2.0 / 2048.0);
            }
        }
        for i in 0..1024 {
            out.push(self.ov[i] + y[i]);
            self.ov[i] = y[1024 + i];
        }
    }
}

pub struct Aac {
    fs: f64,
    ch: usize,
    lowpass: bool,
    long_off: &'static [usize],
    hist: Vec<Vec<f32>>,
    base: u64,
    f_att: u64,
    f_enc: u64,
    att: Vec<bool>,
    seqs: Vec<u8>,
    old: u8,
    primed: bool,
    ana: Vec<Ana>,
    /// The reservoir's level and its model's (see the MP3 coder's CHUNK).
    resv: i32,
    model: i32,
    acc: f64,
    dec: Vec<Dec>,
    skip: usize,
    e_fs: f32,
    /// Made once: the threshold in quiet per long band and per short band; the long and short
    /// models' partitions to bands; the low-pass by cutoff (each bitrate's).
    ath_l: Vec<f32>,
    ath_s: Vec<f32>,
    lmap: psy::BandMap,
    smap: psy::BandMap,
    tapers: Vec<(f64, Vec<(usize, f32)>, Vec<(usize, f32)>)>,
}

#[inline]
fn t_of(f: u64) -> u64 {
    PAD + 1024 * f
}

impl Aac {
    pub fn new(fs: f64, ch: usize, lowpass: bool) -> Self {
        let long_off: &'static [usize] = if fs == 32000.0 { &SWB_OFFSET_1024_32 } else { &SWB_OFFSET_1024_48 };
        let mut a = Aac {
            fs,
            ch,
            lowpass,
            long_off,
            hist: vec![vec![0.0; PAD as usize]; ch],
            base: 0,
            f_att: 0,
            f_enc: 0,
            att: Vec::new(),
            seqs: Vec::new(),
            old: ONLY_LONG,
            primed: false,
            ana: vec![Ana { long: Psy::new(2048, fs, 18.0, 6.0), short: Psy::new(256, fs, 18.0, 6.0) }; ch],
            resv: 0,
            model: 0,
            acc: 0.0,
            dec: vec![Dec { ov: vec![0.0; 1024] }; ch],
            skip: DELAY,
            e_fs: 1.0,
            ath_l: Vec::new(),
            ath_s: Vec::new(),
            lmap: psy::BandMap::default(),
            smap: psy::BandMap::default(),
            tapers: Vec::new(),
        };
        // the threshold in quiet's reference: a full-scale 1 kHz sine's spectrum energy
        let x: Vec<f32> = (0..2048).map(|i| (32767.0 * (2.0 * std::f64::consts::PI * 1000.0 * i as f64 / fs).sin()) as f32).collect();
        let s = a.spectrum(&x, 0, ONLY_LONG);
        a.e_fs = s.iter().map(|v| v * v).sum();
        // the tables of the analysis
        a.ath_l = long_off.windows(2).map(|w| ath(w[0] as f64 * fs / 2048.0, w[1] as f64 * fs / 2048.0, a.e_fs)).collect();
        a.ath_s = SWB_OFFSET_128_48.windows(2).map(|w| ath(w[0] as f64 * fs / 256.0, w[1] as f64 * fs / 256.0, a.e_fs / 8.0)).collect();
        a.lmap = a.ana[0].long.band_map(&long_off.iter().map(|&l| l as f64 * fs / 2048.0).collect::<Vec<_>>());
        a.smap = a.ana[0].short.band_map(&SWB_OFFSET_128_48.iter().map(|&l| l as f64 * fs / 256.0).collect::<Vec<_>>());
        let mut rates: Vec<u32> = super::bitrates(2).0.to_vec();
        rates.extend_from_slice(super::bitrates(2).1);
        a.tapers = rates.iter().map(|&k| a.cutoff(k)).map(|c| {
            let (l, s) = a.taper(c);
            (c, l, s)
        }).collect();
        a
    }

    /// Spectrum (×2: the standard's IMDCT scale 2 / N) of the 2048 samples from `x[at]`.
    fn spectrum(&self, x: &[f32], at: usize, seq: u8) -> Vec<f32> {
        let t = tabs();
        let mut spec = vec![0.0f32; 1024];
        if seq == EIGHT_SHORT {
            let ws = &t.swin;
            for w in 0..8 {
                let s0 = at + 448 + 128 * w;
                let xw: Vec<f32> = (0..256).map(|i| x[s0 + i] * ws[i] * 2.0).collect();
                t.short.forward(&xw, &mut spec[w * 128..w * 128 + 128]);
            }
        } else {
            let wl = &t.lwin[seq as usize];
            let xw: Vec<f32> = (0..2048).map(|i| x[at + i] * wl[i] * 2.0).collect();
            t.long.forward(&xw, &mut spec);
        }
        spec
    }

    fn cutoff(&self, kbps: u32) -> f64 {
        if !self.lowpass {
            return self.fs;
        }
        // FFmpeg's native AAC encoder (AAC_CUTOFF_FROM_BITRATE), per channel
        let b = kbps as f64 * 1000.0 / self.ch as f64;
        (b / 5.0).max(b * 15.0 / 32.0 - 5500.0).min(3000.0 + b / 4.0).min(12000.0 + b / 16.0).min(22000.0).min(self.fs / 2.0)
    }

    /// Attack in frame f's short windows' span (as the MP3 coder's detector).
    fn attack(h: &[f32], base: u64, f: u64) -> bool {
        // (the MP3 coder's high-pass: its zero taps left out, the outputs together)
        const HP0: f32 = 0.5;
        const HPO: [(usize, f32); 5] = [(1, -0.3172), (3, 0.1028), (5, -0.0538), (7, 0.0286), (9, -0.0128)];
        let start = (t_of(f) - base) as usize - 768;
        let mut peaks = [1.0f32; 10];
        for (k, p) in peaks.iter_mut().enumerate() {
            let c0 = start + 128 * k;
            let mut s: [f32; 128] = std::array::from_fn(|i| HP0 * h[c0 + i]);
            for &(j, w) in &HPO {
                let (lo, hi) = (&h[c0 - j..c0 - j + 128], &h[c0 + j..c0 + j + 128]);
                for i in 0..128 {
                    s[i] += w * (lo[i] + hi[i]);
                }
            }
            *p = s.iter().fold(*p, |m, v| m.max(v.abs()));
        }
        (2..10).any(|i| peaks[i] > 4.4 * peaks[i - 2])
    }

    /// The models' states before frame `f` (a group's first), as if frames f − 3 … f − 1 had
    /// been analysed (see the MP3 coder's `warm`): the long model's spectra of f − 3 and f − 2
    /// and its whole block f − 1, the short model's last two windows of f − 1.
    fn warm(&self, ana: &mut [Ana], h: &[Vec<f32>], base: u64, f: u64) {
        let (mut en, mut th) = (Vec::new(), Vec::new());
        for (c, a) in ana.iter_mut().enumerate() {
            for w in [3u64, 2] {
                let at = (t_of(f - w) - base) as usize - 1024;
                a.long.spectrum(&h[c][at..at + 2048]);
            }
            let at = (t_of(f - 1) - base) as usize - 1024;
            a.long.block(&h[c][at..at + 2048], &mut en, &mut th, true);
            for w in 6..8 {
                let s0 = at + 448 + 128 * w;
                a.short.spectrum(&h[c][s0..s0 + 256]);
            }
        }
    }

    fn analyse(&self, ana: &mut [Ana], h: &[Vec<f32>], base: u64, f: u64, seq: u8, cutoff: f64) -> Vec<FrIn> {
        let at = (t_of(f) - base) as usize - 1024;
        let taper = self.tapers.iter().find(|t| t.0 == cutoff);
        let mut out = Vec::with_capacity(self.ch);
        let (mut en, mut th, mut be, mut bt) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for c in 0..self.ch {
            let mut spec = self.spectrum(&h[c], at, seq);
            let short = seq == EIGHT_SHORT;
            // the encoder's low-pass (the lines whose gain is under 1)
            if let Some(tp) = taper {
                let (list, lines, nw) = if short { (&tp.2, 128, 8) } else { (&tp.1, 1024, 1) };
                for w in 0..nw {
                    for &(j, k) in list {
                        spec[w * lines + j] *= k;
                    }
                }
            }
            let a = &mut ana[c];
            let pe = a.long.block(&h[c][at..at + 2048], &mut en, &mut th, true);
            let bnds = bands(seq, self.long_off);
            let mut xmin = Vec::with_capacity(bnds.len());
            if short {
                let nbw = SWB_OFFSET_128_48.len() - 1;
                let mut ratio = [[0.0f32; 14]; 8];
                for (w, r) in ratio.iter_mut().enumerate() {
                    let s0 = at + 448 + 128 * w;
                    let (mut e2, mut t2) = (Vec::new(), Vec::new());
                    a.short.block(&h[c][s0..s0 + 256], &mut e2, &mut t2, false);
                    self.smap.apply(&e2, &t2, &mut be, &mut bt);
                    for (k, v) in r[..nbw].iter_mut().enumerate() {
                        *v = (bt[k] / be[k].max(1e-9)).min(1.0);
                    }
                }
                for (bi, &(a0, b0, w)) in bnds.iter().enumerate() {
                    let e: f32 = spec[a0..b0].iter().map(|v| v * v).sum();
                    // (a short window holds an eighth of a frame's samples)
                    xmin.push((ratio[w][bi % nbw] * e).max(self.ath_s[bi % nbw]));
                }
            } else {
                self.lmap.apply(&en, &th, &mut be, &mut bt);
                for (bi, &(a0, b0, _)) in bnds.iter().enumerate() {
                    let e: f32 = spec[a0..b0].iter().map(|v| v * v).sum();
                    let r = (bt[bi] / be[bi].max(1e-9)).min(1.0);
                    xmin.push((r * e).max(self.ath_l[bi]));
                }
                // (the short model keeps its spectra current: its last two windows)
                for w in 6..8 {
                    let s0 = at + 448 + 128 * w;
                    a.short.spectrum(&h[c][s0..s0 + 256]);
                }
            }
            out.push(FrIn { spec, seq, xmin, pe });
        }
        out
    }

    /// The encoder's low-pass at `cutoff`: (lines of a long frame, of a short window) and their
    /// gains, those under 1.
    fn taper(&self, cutoff: f64) -> (Vec<(usize, f32)>, Vec<(usize, f32)>) {
        let fs = self.fs;
        let mk = |lines: usize| -> Vec<(usize, f32)> {
            if cutoff >= fs / 2.0 {
                return Vec::new();
            }
            let per = fs / 2.0 / lines as f64;
            (0..lines)
                .filter_map(|j| {
                    let fr = (j as f64 + 0.5) * per;
                    let k = if fr >= cutoff {
                        0.0
                    } else if fr > 0.95 * cutoff {
                        (0.5 + 0.5 * (std::f64::consts::PI * (fr - 0.95 * cutoff) / (0.05 * cutoff)).cos()) as f32
                    } else {
                        1.0
                    };
                    (k < 1.0).then_some((j, k))
                })
                .collect()
        };
        (mk(1024), mk(128))
    }
}

/// Threshold in quiet over a band: a sine at the curve's lowest point in it.
fn ath(lo: f64, hi: f64, e_fs: f32) -> f32 {
    let mut m = f64::MAX;
    let mut f = lo.max(20.0);
    while f <= hi.max(lo + 1.0) {
        m = m.min(psy::ath_db(f));
        f += (hi - lo).max(1.0) / 8.0;
    }
    e_fs * 10f32.powf((m as f32 - 96.0) / 10.0)
}

/// Mid / side for a frame whose channels are alike (M = (L + R) / 2, S = (L − R) / 2).
fn mid_side(fr: &mut [FrIn]) -> bool {
    if fr.len() != 2 || fr[0].seq != fr[1].seq {
        return false;
    }
    let (mut m, mut s) = (0.0f32, 0.0f32);
    for i in 0..1024 {
        m += (fr[0].spec[i] + fr[1].spec[i]).powi(2);
        s += (fr[0].spec[i] - fr[1].spec[i]).powi(2);
    }
    if s >= 0.35 * m {
        return false;
    }
    let (a, b) = fr.split_at_mut(1);
    let (l, r) = (&mut a[0], &mut b[0]);
    for i in 0..1024 {
        let (x, y) = (l.spec[i], r.spec[i]);
        l.spec[i] = 0.5 * (x + y);
        r.spec[i] = 0.5 * (x - y);
    }
    for (p, q) in l.xmin.iter_mut().zip(r.xmin.iter_mut()) {
        // (half the amplitude: a quarter of the allowed energy)
        let v = 0.25 * p.min(*q);
        *p = v;
        *q = v;
    }
    true
}

impl Engine for Aac {
    fn run(&mut self, x: &[Vec<f32>], kbps: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]) {
        // (performance log / simtest PROF=1 sections)
        let mut pm = crate::prof::start();
        let call0 = self.base + self.hist[0].len() as u64;
        for (h, c) in self.hist.iter_mut().zip(x) {
            h.extend_from_slice(c);
        }
        let end = self.base + self.hist[0].len() as u64;
        // attack flags (any channel: one window sequence for both)
        let mut new_f = Vec::new();
        while t_of(self.f_att) + 512 + 20 <= end {
            new_f.push(self.f_att);
            self.f_att += 1;
        }
        let (base, hist) = (self.base, &self.hist);
        let flags: Vec<bool> = new_f.par_iter().map(|&f| hist.iter().any(|h| Aac::attack(h, base, f))).collect();
        self.att.extend(flags);
        if !self.primed && !self.att.is_empty() {
            self.old = if self.att[0] { EIGHT_SHORT } else { ONLY_LONG };
            self.primed = true;
        }
        // window sequences, fixed once the next frame's attack is known
        while self.seqs.len() + 1 < self.att.len() {
            let i = self.seqs.len();
            let mut cur = self.old;
            let next = if !self.att[i + 1] {
                if cur == EIGHT_SHORT {
                    LONG_STOP
                } else {
                    ONLY_LONG
                }
            } else {
                if cur == ONLY_LONG {
                    cur = LONG_START;
                }
                if cur == LONG_STOP {
                    cur = EIGHT_SHORT;
                }
                EIGHT_SHORT
            };
            self.seqs.push(cur);
            self.old = next;
        }
        let nfr = self.seqs.len();
        if nfr > 0 {
            let f0 = self.f_enc;
            let stereo = self.ch == 2;
            let budgets: Vec<(Budget, f64)> = (0..nfr as u64)
                .map(|f| {
                    let k = super::snap_kbps(2, stereo, kbps(t_of(f0 + f).saturating_sub(call0) as usize));
                    let bits = k as f64 * 1000.0 * 1024.0 / self.fs;
                    let mut b = bits.floor();
                    self.acc += bits - b;
                    if self.acc >= 1.0 {
                        self.acc -= 1.0;
                        b += 1.0;
                    }
                    // ADTS header, element header(s), END
                    let over = 56 + 7 + 3 + if stereo { 3 } else { 0 };
                    let frame = b as i32;
                    (Budget { mean: frame - over, resv_max: (6144 * self.ch as i32 - frame).max(0), long_n: self.long_off.len() - 1 }, self.cutoff(k))
                })
                .collect();
            let gs = super::mp3::chunk_groups(f0, nfr);
            pm.lap(71, "codec attack+types");
            let me = &*self;
            let analysed: Vec<(Vec<Fr>, Vec<Ana>)> = gs
                .par_iter()
                .enumerate()
                .map(|(gi, r)| {
                    let mut ana = me.ana.clone();
                    let first = f0 + r.start as u64;
                    if gi > 0 {
                        me.warm(&mut ana, &me.hist, me.base, first);
                    }
                    let v = r
                        .clone()
                        .map(|f| {
                            let mut ch = me.analyse(&mut ana, &me.hist, me.base, f0 + f as u64, me.seqs[f], budgets[f].1);
                            let ms = stereo && mid_side(&mut ch);
                            Fr { ch, ms }
                        })
                        .collect();
                    (v, ana)
                })
                .collect();
            let frames: Vec<&Fr> = analysed.iter().flat_map(|a| a.0.iter()).collect();
            pm.lap(67, "codec analysis");
            // the reservoir model in order, then the groups' chunks in parallel (as the MP3
            // coder: a chunk starts at the model's level)
            let mut model = Vec::with_capacity(nfr + 1);
            let mut lm = self.model;
            for (f, fr) in frames.iter().enumerate() {
                model.push(lm);
                lm = model_frame(fr, &budgets[f].0, lm).1;
            }
            model.push(lm);
            let resv0 = self.resv;
            let lo = self.long_off;
            let coded_g: Vec<(Vec<Vec<FrOut>>, i32)> = gs
                .par_iter()
                .map(|r| {
                    let mut lv = resv0;
                    let v = r
                        .clone()
                        .map(|f| {
                            if (f0 + f as u64).is_multiple_of(super::mp3::CHUNK) {
                                // (the true level is never below the model's: the excess stuffed)
                                debug_assert!(f == r.start || lv >= model[f], "level {lv} under the model's {}", model[f]);
                                lv = model[f];
                            }
                            let (o, after) = code_frame(frames[f], &budgets[f].0, lv, lo, model[f + 1]);
                            lv = after;
                            o
                        })
                        .collect();
                    (v, lv)
                })
                .collect();
            let resv_after = coded_g.last().map(|g| g.1).unwrap_or(resv0);
            let coded: Vec<Vec<FrOut>> = coded_g.into_iter().flat_map(|g| g.0).collect();
            pm.lap(68, "codec rate");
            let unms = |f: usize, c: usize| -> Vec<f32> {
                if !frames[f].ms {
                    return coded[f][c].spec.clone();
                }
                let sg = if c == 0 { 1.0 } else { -1.0 };
                coded[f][0].spec.iter().zip(&coded[f][1].spec).map(|(m, s)| m + sg * s).collect()
            };
            let decoded: Vec<(Vec<Vec<f32>>, Vec<Dec>)> = gs
                .par_iter()
                .enumerate()
                .map(|(gi, r)| {
                    let mut dec = if gi == 0 { me.dec.clone() } else { vec![Dec { ov: vec![0.0; 1024] }; me.ch] };
                    if gi > 0 {
                        let pf = r.start - 1;
                        let mut tmp = Vec::new();
                        for (c, d) in dec.iter_mut().enumerate() {
                            d.frame(&unms(pf, c), frames[pf].ch[c].seq, &mut tmp);
                        }
                    }
                    let mut o = vec![Vec::with_capacity(r.len() * 1024); me.ch];
                    for f in r.clone() {
                        for (c, d) in dec.iter_mut().enumerate() {
                            d.frame(&unms(f, c), frames[f].ch[c].seq, &mut o[c]);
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
                    o.extend(v[s..].iter().map(|y| y.clamp(-32768.0, 32767.0)));
                }
                let s = self.skip.min(g.0[0].len());
                self.skip -= s;
            }
            self.seqs.drain(..nfr);
            self.att.drain(..nfr);
            self.f_enc += nfr as u64;
        }
        let keep_from = t_of(self.f_enc).saturating_sub(5 * 1024).max(self.base);
        let d = (keep_from - self.base) as usize;
        for h in self.hist.iter_mut() {
            h.drain(..d);
        }
        self.base = keep_from;
    }
    /// A frame is coded once its window sequence is fixed — once the next frame's attack is
    /// known (its detector reaches 532 samples into it): at most 531 samples into a frame, a
    /// frame waiting, and the coder's delay.
    fn lag(&self) -> usize {
        531 + 1024 + DELAY
    }
}

#[cfg(test)]
mod tests {
    use super::super::mp2::tests::{music, snr_through};
    use super::*;

    #[test]
    fn aac_codes_better_with_more_bits() {
        let x = music(44100);
        let lo = snr_through(&mut Aac::new(44100.0, 1, true), &x, 32.0, 4000);
        let hi = snr_through(&mut Aac::new(44100.0, 1, true), &x, 128.0, 4000);
        assert!(hi > lo + 3.0 && lo > 3.0, "32 kbps {lo:.1} dB, 128 kbps {hi:.1} dB");
    }

    #[test]
    fn codebooks_count_signs_and_escapes() {
        // book 11: 20 is 16 + escape (N = 4: 5 bits), one sign
        let b = book_bits(&[20, 0], 11).unwrap();
        assert_eq!(b, BITS11[16 * 17] as u32 + 1 + 5);
        // book 1 (signed quads): (0, 0, 0, 0)
        assert_eq!(book_bits(&[0, 0, 0, 0], 1).unwrap(), BITS1[40] as u32);
        assert!(book_bits(&[2, 0, 0, 0], 1).is_none());
    }

    #[test]
    fn packed_band_bits_are_each_books_bits() {
        // random bands of every range: the packed count gives each candidate book's bits
        let mut r = 99u32;
        let mut rnd = |n: u32| {
            r = r.wrapping_mul(1664525).wrapping_add(1013904223);
            (r >> 8) % n
        };
        for m in [1u32, 2, 3, 4, 6, 9, 12, 13, 20, 300] {
            for _ in 0..50 {
                let len = 4 * (1 + rnd(8) as usize);
                let q: Vec<i32> = (0..len).map(|_| {
                    let a = rnd(m + 1) as i32;
                    if rnd(2) == 0 { -a } else { a }
                }).collect();
                let mx = q.iter().map(|v| v.unsigned_abs()).max().unwrap();
                let mut out = [(0usize, 0u32); 4];
                let n = band_bits(&q, mx, &mut out);
                assert_eq!(n, candidates(mx).len());
                for &(cb, b) in &out[..n] {
                    let want = if cb == 0 { 0 } else { book_bits(&q, cb).unwrap() };
                    assert_eq!(b, want, "book {cb} on {q:?}");
                }
            }
        }
    }
}
