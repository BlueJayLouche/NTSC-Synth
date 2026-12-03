//! Graphical EQ: five bands of audio-style equalisation applied to the
//! signal (the composite / synth voltage stream at the composite sample
//! rate), with a choice of where it acts.
//!
//! * **Bands** — each one: on / off, type (bell, low / high shelf, low /
//!   high cut, notch, band pass, all-pass), frequency, gain, width (Q) and,
//!   for the cuts, the slope (6 / 12 / 24 / 48 dB per octave). Biquad
//!   sections (RBJ cookbook, bilinear transform) in double precision, run in
//!   series like an analog EQ: minimum phase, so boosts and cuts also shift
//!   the phase (a bell near the colour subcarrier changes the hue, a low cut
//!   tilts the sync and blanking levels, resonant cuts ring).
//! * **Where it acts** — *Lines*: everything, picture lines only (the
//!   vertical interval passes untouched), a line range or a single line,
//!   numbered per frame (1–525 / 625) or per field (the same lines in both
//!   fields). *Part of each line*: the whole line (sync, burst and all), the
//!   active picture only, or the blanking only (sync, porches, burst). The
//!   filters always run on the whole signal (as a real EQ does); a switch
//!   puts the EQ's output in place of the input where it acts, with an
//!   adjustable switching edge.
//! * **Mix / output** — dry / wet mix and output gain (inside the selected
//!   area only).
//! * **Analyzer** — optional spectrum of the input and / or output behind
//!   the curve on the module face (`Viz::Eq`).
//!
//! The patch bay draws the response curve from the same `design()` the
//! engine uses, so the curve is the filter that runs. All settings are
//! modulatable. Band settings follow the patch's modulation rate
//! (`Patch::mod_rate`): a modulated band is redesigned at that rate (only
//! that band, only while it is modulated; designs computed in parallel, a
//! compact coefficient table per chunk that stays in cache) and runs as a
//! state-variable filter, which stays stable under per-sample changes
//! (biquads do not); unmodulated bands keep their biquads. Mix and output gain follow the same rate; where
//! it acts (lines, part, edge) is read at the start of every line.

use super::desc;
use crate::patch::{port, Category, Desc, Io, Module, Port, Raster, Tick, Viz};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use rustfft::{num_complex::Complex32, Fft, FftPlanner};
use std::sync::Arc;

pub const BANDS: usize = 5;
/// Parameter keys per band: on, type, frequency, gain, width, slope.
pub const BK: [[&str; 6]; BANDS] = [
    ["b1_on", "b1_type", "b1_f", "b1_g", "b1_q", "b1_slope"],
    ["b2_on", "b2_type", "b2_f", "b2_g", "b2_q", "b2_slope"],
    ["b3_on", "b3_type", "b3_f", "b3_g", "b3_q", "b3_slope"],
    ["b4_on", "b4_type", "b4_f", "b4_g", "b4_q", "b4_slope"],
    ["b5_on", "b5_type", "b5_f", "b5_g", "b5_q", "b5_slope"],
];
const GROUPS: [&str; BANDS] = ["Band 1", "Band 2", "Band 3", "Band 4", "Band 5"];
pub const TYPES: &[&str] = &["Bell (peak)", "Low shelf", "High shelf", "Low cut (high-pass)", "High cut (low-pass)", "Notch", "Band pass", "All-pass (phase)"];
pub const TYPE_SHORT: &[&str] = &["Bell", "Low shelf", "High shelf", "Low cut", "High cut", "Notch", "Band pass", "All-pass"];
pub const SLOPES: &[&str] = &["6 dB/oct", "12 dB/oct", "24 dB/oct", "48 dB/oct"];
/// Does the band type use the gain setting?
pub fn has_gain(t: usize) -> bool {
    t <= 2
}
/// Does the band type use the slope setting?
pub fn has_slope(t: usize) -> bool {
    t == 3 || t == 4
}
pub const F_MIN: f32 = 10.0;
pub const F_MAX: f32 = 9.0e6;
pub const G_MAX: f32 = 36.0;
pub const Q_MIN: f32 = 0.1;
pub const Q_MAX: f32 = 40.0;
/// Display ranges (± dB) of the face's choice "range".
pub const RANGES: [f32; 4] = [6.0, 12.0, 24.0, 48.0];
/// Analyzer: log-spaced points sent to the face.
const AN_POINTS: usize = 320;
const AN_FFT: usize = 16384;
const AN_WINDOWS: usize = 12;

/// One band's settings.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Band {
    pub on: bool,
    pub kind: usize,
    pub f: f32,
    pub g: f32,
    pub q: f32,
    pub slope: usize,
}

/// Normalised biquad coefficients (a0 = 1; run in transposed direct form II).
#[derive(Clone, Copy, Debug, Default)]
pub struct Biquad {
    pub b0: f64,
    pub b1: f64,
    pub b2: f64,
    pub a1: f64,
    pub a2: f64,
}

impl Biquad {
    #[inline(always)]
    fn norm(b0: f64, b1: f64, b2: f64, a0: f64, a1: f64, a2: f64) -> Self {
        let r = 1.0 / a0;
        Biquad { b0: b0 * r, b1: b1 * r, b2: b2 * r, a1: a1 * r, a2: a2 * r }
    }
    /// Complex response at normalised angular frequency w (rad / sample).
    pub fn resp(&self, w: f64) -> (f64, f64) {
        // H = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2), z^-1 = e^{-jw}
        let (c1, s1) = (w.cos(), -w.sin());
        let (c2, s2) = ((2.0 * w).cos(), -(2.0 * w).sin());
        let nr = self.b0 + self.b1 * c1 + self.b2 * c2;
        let ni = self.b1 * s1 + self.b2 * s2;
        let dr = 1.0 + self.a1 * c1 + self.a2 * c2;
        let di = self.a1 * s1 + self.a2 * s2;
        let d = dr * dr + di * di;
        ((nr * dr + ni * di) / d, (ni * dr - nr * di) / d)
    }
}

/// Up to four biquad sections (no allocation): `s[..n]`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Secs {
    pub n: usize,
    pub s: [Biquad; 4],
}

impl Secs {
    fn one(b: Biquad) -> Self {
        let mut s = Secs { n: 1, ..Default::default() };
        s.s[0] = b;
        s
    }
}

/// A section that passes the signal unchanged.
const IDENT: Biquad = Biquad { b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0 };

/// Biquad sections of one band at sample rate `fs` (empty = no effect).
pub fn design(b: &Band, fs: f64) -> Vec<Biquad> {
    let s = design_arr(b, fs, false);
    s.s[..s.n].to_vec()
}

/// `design` without allocation. `keep`: a flat bell / shelf (0 dB) gives a
/// pass-through section instead of none, so the section count does not
/// change while a modulated gain passes through 0 dB (no state reset).
pub fn design_arr(b: &Band, fs: f64, keep: bool) -> Secs {
    design_c(b, fs, keep, &mut DCache::default())
}

/// The last frequency / gain a band was designed with and what was derived
/// from them: consecutive designs of a modulated band where only one setting
/// moves skip recomputing the others (same values, same results).
#[derive(Clone, Copy)]
pub struct DCache {
    f: f32,
    cw: f64,
    sw: f64,
    w0: f64,
    g: f32,
    a: f64,
}

impl Default for DCache {
    fn default() -> Self {
        DCache { f: f32::NAN, cw: 0.0, sw: 0.0, w0: 0.0, g: f32::NAN, a: 1.0 }
    }
}

/// sin and cos of x in [0, π] (filter angles): polynomials after reducing
/// to |y| ≤ π/4 (two-part π/2 and π for accuracy); within ~2e-16 of the
/// library functions and several times faster (coefficient design of a
/// modulated band runs once per sample at the finest modulation rate).
#[inline]
pub fn sincos(x: f64) -> (f64, f64) {
    #[inline(always)]
    fn sp(y: f64) -> f64 {
        let z = y * y;
        // y − y³/3! + … − y¹⁵/15!
        y * (1.0
            + z * (-1.0 / 6.0
                + z * (1.0 / 120.0
                    + z * (-1.0 / 5040.0
                        + z * (1.0 / 362_880.0 + z * (-1.0 / 39_916_800.0 + z * (1.0 / 6_227_020_800.0 + z * (-1.0 / 1_307_674_368_000.0))))))))
    }
    #[inline(always)]
    fn cp(y: f64) -> f64 {
        let z = y * y;
        // 1 − y²/2! + … + y¹⁶/16!
        1.0 + z
            * (-0.5
                + z * (1.0 / 24.0
                    + z * (-1.0 / 720.0
                        + z * (1.0 / 40_320.0
                            + z * (-1.0 / 3_628_800.0
                                + z * (1.0 / 479_001_600.0 + z * (-1.0 / 87_178_291_200.0 + z * (1.0 / 20_922_789_888_000.0))))))))
    }
    const PIO2_HI: f64 = 1.570_796_326_794_896_6;
    const PIO2_LO: f64 = 6.123_233_995_736_766e-17;
    const PI_HI: f64 = 3.141_592_653_589_793;
    const PI_LO: f64 = 1.224_646_799_147_353_2e-16;
    if x <= std::f64::consts::FRAC_PI_4 {
        (sp(x), cp(x))
    } else if x <= 3.0 * std::f64::consts::FRAC_PI_4 {
        let y = (x - PIO2_HI) - PIO2_LO;
        (cp(y), -sp(y))
    } else {
        let y = (x - PI_HI) - PI_LO;
        (-sp(y), -cp(y))
    }
}

/// One state-variable filter section (topology-preserving transform, after
/// A. Simper / Cytomic): the same frequency response as the band's biquad
/// (both are the bilinear transform of the same analog filter, prewarped at
/// its frequency) but, unlike a biquad, it stays stable when its settings
/// change every sample — so modulated bands use it, like an analog EQ whose
/// pots are swept. `one`: a first-order section (6 dB / octave cuts).
#[derive(Clone, Copy, Debug, Default)]
pub struct Svf {
    a1: f64,
    a2: f64,
    a3: f64,
    m0: f64,
    m1: f64,
    m2: f64,
    one: bool,
}

/// Up to four state-variable sections: `s[..n]`.
#[derive(Clone, Copy, Debug, Default)]
pub struct SvfSecs {
    pub n: usize,
    pub s: [Svf; 4],
}

impl Svf {
    fn two(g: f64, k: f64, m0: f64, m1: f64, m2: f64) -> Self {
        let a1 = 1.0 / (1.0 + g * (g + k));
        let a2 = g * a1;
        Svf { a1, a2, a3: g * a2, m0, m1, m2, one: false }
    }
}

/// One sample through state-variable sections in series.
#[inline(always)]
pub fn svf_run(s: &[Svf], st: &mut [(f64, f64)], x: f64) -> f64 {
    let mut v0 = x;
    for (c, z) in s.iter().zip(st.iter_mut()) {
        v0 = if c.one {
            let v = (v0 - z.0) * c.a1;
            let lp = v + z.0;
            z.0 = lp + v;
            c.m0 * v0 + c.m2 * lp
        } else {
            let v3 = v0 - z.1;
            let v1 = c.a1 * z.0 + c.a2 * v3;
            let v2 = z.1 + c.a2 * z.0 + c.a3 * v3;
            z.0 = 2.0 * v1 - z.0;
            z.1 = 2.0 * v2 - z.1;
            c.m0 * v0 + c.m1 * v1 + c.m2 * v2
        };
    }
    v0
}

/// State-variable sections of a band (see `Svf`); the cache keeps the
/// prewarped frequency and the gain factor between consecutive designs.
pub fn design_svf(b: &Band, fs: f64, c: &mut DCache) -> SvfSecs {
    let mut out = SvfSecs::default();
    if !b.on {
        return out;
    }
    if b.f.to_bits() != c.f.to_bits() {
        let f = (b.f as f64).clamp(1.0, 0.495 * fs);
        // tan(π f / fs) (the angle is below π/2)
        let (sn, cs) = sincos(std::f64::consts::PI * f / fs);
        c.w0 = sn / cs;
        c.f = b.f;
    }
    let t = c.w0;
    if b.kind <= 2 && b.g.to_bits() != c.g.to_bits() {
        c.a = 10f64.powf(b.g as f64 / 40.0);
        c.g = b.g;
    }
    let a = c.a;
    let q = (b.q as f64).clamp(Q_MIN as f64, Q_MAX as f64);
    let k = 1.0 / q;
    let put = |out: &mut SvfSecs, s: Svf| {
        out.s[out.n] = s;
        out.n += 1;
    };
    // (a bell / shelf at 0 dB keeps its section: its output is then exactly
    // the input, and a modulated gain passing 0 dB does not restart it)
    match b.kind {
        0 => put(&mut out, Svf::two(t, 1.0 / (q * a), 1.0, (1.0 / (q * a)) * (a * a - 1.0), 0.0)),
        1 => put(&mut out, Svf::two(t / a.sqrt(), k, 1.0, k * (a - 1.0), a * a - 1.0)),
        2 => put(&mut out, Svf::two(t * a.sqrt(), k, a * a, k * (1.0 - a) * a, 1.0 - a * a)),
        3 | 4 => {
            let hp = b.kind == 3;
            if b.slope == 0 {
                let g1 = t / (1.0 + t);
                let (m0, m2) = if hp { (1.0, -1.0) } else { (0.0, 1.0) };
                put(&mut out, Svf { a1: g1, a2: 0.0, a3: 0.0, m0, m1: 0.0, m2, one: true });
                return out;
            }
            let qs: &[f64] = match b.slope {
                1 => &[std::f64::consts::FRAC_1_SQRT_2],
                2 => &[0.541_196_1, 1.306_563],
                _ => &[0.509_795_6, 0.601_344_9, 0.899_976_2, 2.562_915_4],
            };
            let n = qs.len();
            for (i, &qb) in qs.iter().enumerate() {
                let qq = if i == n - 1 { qb * q / std::f64::consts::FRAC_1_SQRT_2 } else { qb };
                let kk = 1.0 / qq;
                put(&mut out, if hp { Svf::two(t, kk, 1.0, -kk, -1.0) } else { Svf::two(t, kk, 0.0, 0.0, 1.0) });
            }
        }
        5 => put(&mut out, Svf::two(t, k, 1.0, -k, 0.0)),
        6 => put(&mut out, Svf::two(t, k, 0.0, k, 0.0)),
        _ => put(&mut out, Svf::two(t, k, 1.0, -2.0 * k, 0.0)),
    }
    out
}

/// `design_arr` with a cache (see `DCache`).
pub fn design_c(b: &Band, fs: f64, keep: bool, c: &mut DCache) -> Secs {
    if !b.on {
        return Secs::default();
    }
    if b.f.to_bits() != c.f.to_bits() {
        let f = (b.f as f64).clamp(1.0, 0.495 * fs);
        c.w0 = 2.0 * std::f64::consts::PI * f / fs;
        (c.sw, c.cw) = sincos(c.w0);
        c.f = b.f;
    }
    let (w0, cw, sw) = (c.w0, c.cw, c.sw);
    let q = (b.q as f64).clamp(Q_MIN as f64, Q_MAX as f64);
    let alpha = sw / (2.0 * q);
    // the gain only matters to bells and shelves
    if b.kind <= 2 && b.g.to_bits() != c.g.to_bits() {
        c.a = 10f64.powf(b.g as f64 / 40.0);
        c.g = b.g;
    }
    let a = c.a;
    match b.kind {
        0..=2 if b.g == 0.0 => {
            // exactly flat
            if keep {
                Secs::one(IDENT)
            } else {
                Secs::default()
            }
        }
        0 => Secs::one(Biquad::norm(1.0 + alpha * a, -2.0 * cw, 1.0 - alpha * a, 1.0 + alpha / a, -2.0 * cw, 1.0 - alpha / a)),
        1 => {
            let sa = 2.0 * a.sqrt() * alpha;
            Secs::one(Biquad::norm(
                a * ((a + 1.0) - (a - 1.0) * cw + sa),
                2.0 * a * ((a - 1.0) - (a + 1.0) * cw),
                a * ((a + 1.0) - (a - 1.0) * cw - sa),
                (a + 1.0) + (a - 1.0) * cw + sa,
                -2.0 * ((a - 1.0) + (a + 1.0) * cw),
                (a + 1.0) + (a - 1.0) * cw - sa,
            ))
        }
        2 => {
            let sa = 2.0 * a.sqrt() * alpha;
            Secs::one(Biquad::norm(
                a * ((a + 1.0) + (a - 1.0) * cw + sa),
                -2.0 * a * ((a - 1.0) + (a + 1.0) * cw),
                a * ((a + 1.0) + (a - 1.0) * cw - sa),
                (a + 1.0) - (a - 1.0) * cw + sa,
                2.0 * ((a - 1.0) - (a + 1.0) * cw),
                (a + 1.0) - (a - 1.0) * cw - sa,
            ))
        }
        3 | 4 => {
            let hp = b.kind == 3;
            if b.slope == 0 {
                // first order (6 dB / octave): no resonance
                let k = (w0 * 0.5).tan();
                let a1 = (k - 1.0) / (k + 1.0);
                return if hp {
                    let g = 1.0 / (1.0 + k);
                    Secs::one(Biquad { b0: g, b1: -g, b2: 0.0, a1, a2: 0.0 })
                } else {
                    let g = k / (1.0 + k);
                    Secs::one(Biquad { b0: g, b1: g, b2: 0.0, a1, a2: 0.0 })
                };
            }
            // Butterworth sections; the width (Q) sets the resonance of the
            // last (sharpest) one: Q 0.707 = plain Butterworth
            let qs: &[f64] = match b.slope {
                1 => &[std::f64::consts::FRAC_1_SQRT_2],
                2 => &[0.541_196_1, 1.306_563],
                _ => &[0.509_795_6, 0.601_344_9, 0.899_976_2, 2.562_915_4],
            };
            let n = qs.len();
            let mut out = Secs { n, ..Default::default() };
            for (i, &qb) in qs.iter().enumerate() {
                out.s[i] = {
                    let qq = if i == n - 1 { qb * q / std::f64::consts::FRAC_1_SQRT_2 } else { qb };
                    let al = sw / (2.0 * qq);
                    if hp {
                        Biquad::norm((1.0 + cw) * 0.5, -(1.0 + cw), (1.0 + cw) * 0.5, 1.0 + al, -2.0 * cw, 1.0 - al)
                    } else {
                        Biquad::norm((1.0 - cw) * 0.5, 1.0 - cw, (1.0 - cw) * 0.5, 1.0 + al, -2.0 * cw, 1.0 - al)
                    }
                };
            }
            out
        }
        5 => Secs::one(Biquad::norm(1.0, -2.0 * cw, 1.0, 1.0 + alpha, -2.0 * cw, 1.0 - alpha)),
        6 => Secs::one(Biquad::norm(alpha, 0.0, -alpha, 1.0 + alpha, -2.0 * cw, 1.0 - alpha)),
        _ => Secs::one(Biquad::norm(1.0 - alpha, -2.0 * cw, 1.0 + alpha, 1.0 + alpha, -2.0 * cw, 1.0 - alpha)),
    }
}

/// The bands of a parameter set (unmodulated values: the patch bay's view).
pub fn bands_of(ps: &ParamSet) -> [Band; BANDS] {
    std::array::from_fn(|i| {
        let k = &BK[i];
        Band { on: ps.on(k[0]), kind: ps.idx(k[1]), f: ps.get(k[2]), g: ps.get(k[3]), q: ps.get(k[4]), slope: ps.idx(k[5]) }
    })
}

/// Complex response of a list of sections at frequency f.
pub fn resp_of(secs: &[Biquad], f: f64, fs: f64) -> (f64, f64) {
    let w = 2.0 * std::f64::consts::PI * f / fs;
    secs.iter().fold((1.0, 0.0), |(r, i), s| {
        let (a, b) = s.resp(w);
        (r * a - i * b, r * b + i * a)
    })
}

/// Total response in dB of the EQ as it acts inside its area: output gain
/// × (dry · (1 − mix) + EQ · mix).
pub fn total_db(secs: &[Biquad], f: f64, fs: f64, mix: f64, out_db: f64) -> f64 {
    let (r, i) = resp_of(secs, f, fs);
    let (r, i) = (1.0 - mix + mix * r, mix * i);
    20.0 * (r * r + i * i).sqrt().max(1e-12).log10() + out_db
}

/// Runs the sections in series over `x` into `y`. The common section counts
/// get a version with the states in registers (a fixed-size array the
/// compiler unrolls): much faster than a loop over a Vec.
fn cascade(secs: &[Biquad], st: &mut [(f64, f64)], x: &[f32], y: &mut [f64]) {
    #[cfg(all(target_arch = "x86_64", target_feature = "avx512f"))]
    if secs.len() >= 5 && secs.len() <= 16 && x.len() >= 16 {
        // SAFETY: AVX-512F is enabled at compile time (cfg above)
        unsafe { wave512(secs, st, x, y) };
        return;
    }
    macro_rules! fixed {
        ($($n:literal)*) => {
            match secs.len() {
                0 => {
                    for (o, &v) in y.iter_mut().zip(x) {
                        *o = v as f64;
                    }
                }
                $($n => run::<$n>(secs.try_into().unwrap(), st.try_into().unwrap(), x, y),)*
                _ => {
                    for (o, &v) in y.iter_mut().zip(x) {
                        let mut w = v as f64;
                        for (s, z) in secs.iter().zip(st.iter_mut()) {
                            let t = s.b0 * w + z.0;
                            z.0 = s.b1 * w - s.a1 * t + z.1;
                            z.1 = s.b2 * w - s.a2 * t;
                            w = t;
                        }
                        *o = w;
                    }
                }
            }
        };
    }
    fixed!(1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20);
}

/// Wavefront cascade with AVX-512 (up to 16 sections, one f64 lane each):
/// section k works on sample m − k while section k + 1 works on sample
/// m − k − 1, so all sections step together in one vector operation instead
/// of one after another (the time per sample no longer grows with the number
/// of sections). Same operations per section and sample as `run` (separate
/// multiply and add, same order), so the result is bit-identical. Lanes
/// whose sample is outside the input (filling / draining the wavefront)
/// keep their state. Needs `x.len() >= 16`.
#[cfg(all(target_arch = "x86_64", target_feature = "avx512f"))]
#[target_feature(enable = "avx512f")]
unsafe fn wave512(secs: &[Biquad], st: &mut [(f64, f64)], x: &[f32], y: &mut [f64]) {
    use std::arch::x86_64::*;
    let n = secs.len();
    let len = x.len();
    let lane = |f: &dyn Fn(&Biquad) -> f64, h: usize| -> __m512d {
        let mut a = [0.0f64; 8];
        for (k, v) in a.iter_mut().enumerate() {
            if let Some(s) = secs.get(h * 8 + k) {
                *v = f(s);
            }
        }
        _mm512_loadu_pd(a.as_ptr())
    };
    let stl = |f: &dyn Fn(&(f64, f64)) -> f64, h: usize| -> __m512d {
        let mut a = [0.0f64; 8];
        for (k, v) in a.iter_mut().enumerate() {
            if let Some(s) = st.get(h * 8 + k) {
                *v = f(s);
            }
        }
        _mm512_loadu_pd(a.as_ptr())
    };
    let (b0a, b1a, b2a, a1a, a2a) = (lane(&|s| s.b0, 0), lane(&|s| s.b1, 0), lane(&|s| s.b2, 0), lane(&|s| s.a1, 0), lane(&|s| s.a2, 0));
    let (b0b, b1b, b2b, a1b, a2b) = (lane(&|s| s.b0, 1), lane(&|s| s.b1, 1), lane(&|s| s.b2, 1), lane(&|s| s.a1, 1), lane(&|s| s.a2, 1));
    let (mut s0a, mut s1a, mut s0b, mut s1b) = (stl(&|z| z.0, 0), stl(&|z| z.1, 0), stl(&|z| z.0, 1), stl(&|z| z.1, 1));
    let (mut ta, mut tb) = (_mm512_setzero_pd(), _mm512_setzero_pd());
    let two = n > 8;
    let out_lane = n - 1;
    let mut buf = [0.0f64; 16];
    // one step; `mask` = lanes that take a real sample (all in the steady state)
    macro_rules! step {
        ($m:expr, $ma:expr, $mb:expr) => {{
            let m = $m;
            let xv = _mm512_set1_pd(if m < len { *x.get_unchecked(m) as f64 } else { 0.0 });
            // inputs: lane 0 the new sample, lane k the previous step's output of section k − 1
            let wa = _mm512_castsi512_pd(_mm512_alignr_epi64::<7>(_mm512_castpd_si512(ta), _mm512_castpd_si512(xv)));
            let t = _mm512_add_pd(_mm512_mul_pd(b0a, wa), s0a);
            let n0 = _mm512_add_pd(_mm512_sub_pd(_mm512_mul_pd(b1a, wa), _mm512_mul_pd(a1a, t)), s1a);
            let n1 = _mm512_sub_pd(_mm512_mul_pd(b2a, wa), _mm512_mul_pd(a2a, t));
            let (ma, mb): (__mmask8, __mmask8) = ($ma, $mb);
            if two {
                let wb = _mm512_castsi512_pd(_mm512_alignr_epi64::<7>(_mm512_castpd_si512(tb), _mm512_castpd_si512(ta)));
                let u = _mm512_add_pd(_mm512_mul_pd(b0b, wb), s0b);
                let m0 = _mm512_add_pd(_mm512_sub_pd(_mm512_mul_pd(b1b, wb), _mm512_mul_pd(a1b, u)), s1b);
                let m1 = _mm512_sub_pd(_mm512_mul_pd(b2b, wb), _mm512_mul_pd(a2b, u));
                s0b = _mm512_mask_mov_pd(s0b, mb, m0);
                s1b = _mm512_mask_mov_pd(s1b, mb, m1);
                tb = _mm512_mask_mov_pd(tb, mb, u);
            }
            s0a = _mm512_mask_mov_pd(s0a, ma, n0);
            s1a = _mm512_mask_mov_pd(s1a, ma, n1);
            ta = _mm512_mask_mov_pd(ta, ma, t);
        }};
    }
    // lanes k (0..16) active at step m: m − k in [0, len)
    let masks = |m: usize| -> (__mmask8, __mmask8) {
        let mut bits = 0u16;
        for k in 0..n {
            if m >= k && m - k < len {
                bits |= 1 << k;
            }
        }
        (bits as u8, (bits >> 8) as u8)
    };
    let emit = |m: usize, ta: __m512d, tb: __m512d, buf: &mut [f64; 16], y: &mut [f64]| {
        _mm512_storeu_pd(buf.as_mut_ptr(), ta);
        if two {
            _mm512_storeu_pd(buf.as_mut_ptr().add(8), tb);
        }
        *y.get_unchecked_mut(m + 1 - n) = buf[out_lane];
    };
    for m in 0..n - 1 {
        let (ma, mb) = masks(m);
        step!(m, ma, mb);
    }
    for m in n - 1..len {
        step!(m, 0xff, 0xff);
        if two {
            emit(m, ta, tb, &mut buf, y);
        } else {
            // the output lane straight from the register
            let v = _mm512_castsi512_pd(_mm512_permutexvar_epi64(_mm512_set1_epi64(out_lane as i64), _mm512_castpd_si512(ta)));
            *y.get_unchecked_mut(m + 1 - n) = _mm512_cvtsd_f64(v);
        }
    }
    for m in len..len + n - 1 {
        let (ma, mb) = masks(m);
        step!(m, ma, mb);
        emit(m, ta, tb, &mut buf, y);
    }
    let mut a = [0.0f64; 16];
    let mut b = [0.0f64; 16];
    _mm512_storeu_pd(a.as_mut_ptr(), s0a);
    _mm512_storeu_pd(a.as_mut_ptr().add(8), s0b);
    _mm512_storeu_pd(b.as_mut_ptr(), s1a);
    _mm512_storeu_pd(b.as_mut_ptr().add(8), s1b);
    for k in 0..n {
        st[k] = (a[k], b[k]);
    }
}

#[inline(always)]
fn run<const N: usize>(c: &[Biquad; N], st: &mut [(f64, f64); N], x: &[f32], y: &mut [f64]) {
    let c = *c;
    let mut s = *st;
    for (o, &v) in y.iter_mut().zip(x) {
        // transposed direct form II, section after section
        let mut w = v as f64;
        for k in 0..N {
            let t = c[k].b0 * w + s[k].0;
            s[k].0 = c[k].b1 * w - c[k].a1 * t + s[k].1;
            s[k].1 = c[k].b2 * w - c[k].a2 * t;
            w = t;
        }
        *o = w;
    }
    *st = s;
}

const EQ_IN: [Port; 1] = [port("in", "In")];
const EQ_OUT: [Port; 1] = [port("out", "Out")];

pub struct Eq {
    d: Desc,
    p: ParamSet,
    fs: f64,
    /// Current bands (after modulation) and their sections: all bands'
    /// sections in series in `secs`, band b at `rng[b]` (start, count);
    /// `keep[b]`: band b is modulated — it then has no sections in `secs`
    /// and runs as state-variable filters (`svf_st[b]` = their states).
    cur: [Band; BANDS],
    keep: [bool; BANDS],
    rng: [(usize, usize); BANDS],
    secs: Vec<Biquad>,
    /// Section states (s1, s2), same order as `secs`.
    st: Vec<(f64, f64)>,
    /// Modulated bands: state-variable filter states (ic1eq, ic2eq) per section.
    svf_st: [Vec<(f64, f64)>; BANDS],
    /// Switch position (0 = input, 1 = EQ output).
    gate: f64,
    /// Filtered line (scratch).
    wet: Vec<f64>,
    /// Analyzer: input / output samples of the current frame.
    an_in: Vec<f32>,
    an_out: Vec<f32>,
    fft: Option<(Arc<dyn Fft<f32>>, Vec<f32>)>,
    out_viz: Option<Viz>,
    /// (v0.8.123) Parameter indices (the tick path reads `Tick::p`).
    ix: EqIx,
    /// (v0.8.123) Tick path: the modulated bands' design caches (exact:
    /// the same values give the same coefficients).
    dc: [DCache; BANDS],
    /// (v0.8.123) Tick path: the knob values (bits) and modulated set the
    /// last sample had — the same again: the bands stand as they are, the
    /// modulated bands' sections and the output gain are reused (`tk_sv`,
    /// `tk_og`). Cleared at each frame's start (`tick_begin`) and by `reset`.
    tk_key: Option<([u32; crate::patch::TICK_P], u64)>,
    tk_sv: [SvfSecs; BANDS],
    tk_og: f64,
}

/// (v0.8.123) The EQ's parameter indices.
#[derive(Clone, Copy)]
struct EqIx {
    apply: usize,
    part: usize,
    a: usize,
    b: usize,
    count: usize,
    edge: usize,
    mix: usize,
    out: usize,
    analyzer: usize,
    bands: [[usize; 6]; BANDS],
}

impl EqIx {
    fn of(p: &ParamSet) -> Self {
        let idx = |k: &str| p.0.iter().position(|q| q.key == k).unwrap();
        EqIx {
            apply: idx("apply"),
            part: idx("part"),
            a: idx("line_a"),
            b: idx("line_b"),
            count: idx("count"),
            edge: idx("edge"),
            mix: idx("mix"),
            out: idx("out"),
            analyzer: idx("analyzer"),
            bands: std::array::from_fn(|b| std::array::from_fn(|j| idx(BK[b][j]))),
        }
    }
}

impl Eq {
    pub fn new() -> Self {
        let d = Desc {
            frame_only: false,
            modulatable: true,
            viz: true,
            ..desc(
                "eq",
                Category::Process,
                "Graphical EQ: five audio-style bands (bell, shelves, cuts with 6–48 dB/oct slopes, notch, band pass, all-pass) on the signal, drawn as a curve you can drag on the module face. Choose where it acts: everything, the picture lines, a line range or one line, and the whole line, its active picture or its blanking (sync, burst). Minimum phase like an analog EQ, so it also shifts the phase (hue near the subcarrier, tilt on sync).",
                &EQ_IN,
                &EQ_OUT,
                Some(0),
            )
        };
        let defaults: [(usize, f32, f32); BANDS] = [(1, 100.0e3, 0.707), (0, 500.0e3, 1.0), (0, 1.5e6, 1.0), (0, 3.58e6, 2.0), (2, 5.0e6, 0.707)];
        let mut v = vec![
            Param::choice("apply", "Lines", &["Everything", "Picture lines (skip the vertical interval)", "Line range", "Single line"], 0),
            Param::choice("part", "Part of each line", &["Whole line (sync, burst…)", "Active picture only", "Blanking only (sync, burst)"], 0),
            Param::int("line_a", "First line / the line", 1, 625, 100),
            Param::int("line_b", "Last line", 1, 625, 200),
            Param::choice("count", "Line numbers", &["Frame (1–525 / 625)", "Per field (both fields)"], 0),
            Param::log("edge", "Switching edge", 1.0, 5000.0, 50.0, "ns"),
            Param::float("mix", "Mix (dry -> EQ)", 0.0, 100.0, 100.0, "%"),
            Param::float("out", "Output gain", -24.0, 24.0, 0.0, "dB"),
            Param::choice("size", "Display size", super::viz::SIZE_LABELS, 1),
            Param::choice("range", "Display range", &["±6 dB", "±12 dB", "±24 dB", "±48 dB"], 2),
            Param::log("view_lo", "Display from", 10.0, 1.0e6, 1.0e3, "Hz"),
            Param::choice("analyzer", "Analyzer", &["Off", "Input", "Output", "Input + output"], 0),
        ];
        for (i, &(t, f, q)) in defaults.iter().enumerate() {
            let k = &BK[i];
            let g = GROUPS[i];
            v.push(Param::toggle(k[0], "On", true).in_group(g));
            v.push(Param::choice(k[1], "Type", TYPES, t).in_group(g));
            v.push(Param::log(k[2], "Frequency", F_MIN, F_MAX, f, "Hz").in_group(g));
            v.push(Param::float(k[3], "Gain", -G_MAX, G_MAX, 0.0, "dB").in_group(g));
            v.push(Param::log(k[4], "Width (Q)", Q_MIN, Q_MAX, q, "").in_group(g));
            v.push(Param::choice(k[5], "Slope (cuts)", SLOPES, 1).in_group(g));
        }
        let p = ParamSet::new(v);
        let cur = bands_of(&p);
        let ix = EqIx::of(&p);
        let mut e = Eq {
            d,
            p,
            fs: 14.318e6,
            cur,
            keep: [false; BANDS],
            rng: [(0, 0); BANDS],
            secs: Vec::new(),
            st: Vec::new(),
            svf_st: Default::default(),
            gate: 0.0,
            wet: Vec::new(),
            an_in: Vec::new(),
            an_out: Vec::new(),
            fft: None,
            out_viz: None,
            ix,
            dc: [DCache::default(); BANDS],
            tk_key: None,
            tk_sv: [SvfSecs::default(); BANDS],
            tk_og: 1.0,
        };
        e.rebuild_all();
        e
    }

    /// Designs every band from scratch (states at rest).
    fn rebuild_all(&mut self) {
        self.secs.clear();
        self.st.clear();
        for b in 0..BANDS {
            let sx = design_arr(&self.cur[b], self.fs, false);
            self.rng[b] = (self.secs.len(), sx.n);
            self.secs.extend_from_slice(&sx.s[..sx.n]);
            self.keep[b] = false;
        }
        self.st = vec![(0.0, 0.0); self.secs.len()];
        self.svf_st = Default::default();
    }

    /// Band b now uses `bd` with sections `sx`. Same section count: the
    /// coefficients change and the filter states carry on (smooth knob moves
    /// and modulation); a different count restarts this band's sections at
    /// rest (the other bands keep theirs).
    fn apply_band(&mut self, b: usize, bd: Band, sx: &Secs, keep: bool) {
        let (st0, cnt) = self.rng[b];
        if sx.n == cnt {
            self.secs[st0..st0 + cnt].copy_from_slice(&sx.s[..cnt]);
        } else {
            let mut secs = Vec::with_capacity(self.secs.len() + 4);
            let mut st = Vec::with_capacity(self.secs.len() + 4);
            for c in 0..BANDS {
                let (a, k) = self.rng[c];
                let start = secs.len();
                if c == b {
                    secs.extend_from_slice(&sx.s[..sx.n]);
                    st.extend(std::iter::repeat_n((0.0, 0.0), sx.n));
                    self.rng[c] = (start, sx.n);
                } else {
                    secs.extend_from_slice(&self.secs[a..a + k]);
                    st.extend_from_slice(&self.st[a..a + k]);
                    self.rng[c] = (start, k);
                }
            }
            self.secs = secs;
            self.st = st;
        }
        self.cur[b] = bd;
        self.keep[b] = keep;
    }

    /// An unmodulated band: redesigned only when its settings changed.
    fn set_band(&mut self, b: usize, bd: Band) {
        if bd != self.cur[b] || self.keep[b] {
            let sx = design_arr(&bd, self.fs, false);
            self.apply_band(b, bd, &sx, false);
            self.svf_st[b].clear();
        }
    }

    /// Analyzer spectrum of `x` (dB re 1 V sine) at AN_POINTS log-spaced
    /// frequencies from f_lo to fs/2.
    fn spectrum(&mut self, x: &[f32], f_lo: f64) -> Vec<f32> {
        use rayon::prelude::*;
        if self.fft.is_none() {
            let fft = FftPlanner::<f32>::new().plan_fft_forward(AN_FFT);
            let w: Vec<f32> = (0..AN_FFT).map(|i| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / AN_FFT as f32).cos()).collect();
            self.fft = Some((fft, w));
        }
        let (fft, win) = self.fft.as_ref().unwrap();
        let half = AN_FFT / 2;
        if x.len() < AN_FFT {
            return vec![-200.0; AN_POINTS];
        }
        let span = x.len() - AN_FFT;
        let wsum: f32 = win.iter().sum();
        let norm = (2.0 / wsum).powi(2);
        let pw = (0..AN_WINDOWS)
            .into_par_iter()
            .map(|k| {
                let st = span * k / (AN_WINDOWS - 1).max(1);
                let mut c: Vec<Complex32> = (0..AN_FFT).map(|i| Complex32::new(x[st + i] * win[i], 0.0)).collect();
                fft.process(&mut c);
                c[..half].iter().map(|z| z.norm_sqr() * norm).collect::<Vec<f32>>()
            })
            .reduce(
                || vec![0.0; half],
                |mut a, b| {
                    for (p, q) in a.iter_mut().zip(b) {
                        *p += q;
                    }
                    a
                },
            );
        let hz_bin = self.fs / AN_FFT as f64;
        let f_hi = self.fs * 0.5;
        let lr = (f_hi / f_lo).ln();
        (0..AN_POINTS)
            .map(|j| {
                let fa = f_lo * (lr * j as f64 / AN_POINTS as f64).exp();
                let fb = f_lo * (lr * (j + 1) as f64 / AN_POINTS as f64).exp();
                let (ba, bb) = ((fa / hz_bin).round() as usize, (fb / hz_bin).round() as usize);
                let ba = ba.clamp(1, half - 1);
                let bb = bb.clamp(ba + 1, half);
                // the strongest bin in the point's span (a sine reads its level)
                let p = pw[ba..bb].iter().cloned().fold(0.0f32, f32::max) / AN_WINDOWS as f32;
                10.0 * p.max(1e-20).log10()
            })
            .collect()
    }
}

impl Default for Eq {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for Eq {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.tk_key = None;
        self.fs = std.fs;
        self.st.iter_mut().for_each(|s| *s = (0.0, 0.0));
        self.gate = 0.0;
        self.an_in.clear();
        self.an_out.clear();
        self.out_viz = None;
        self.cur = bands_of(&self.p);
        self.rebuild_all();
    }
    fn take_viz(&mut self) -> Option<Viz> {
        self.out_viz.take()
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        if io.outs.is_empty() {
            return;
        }
        let Some(x) = io.input(0) else {
            io.outs[0].fill(0.0);
            return;
        };
        let (spl, flen) = (io.r.spl, io.r.frame_len);
        let (act0, act1) = (io.r.act0, io.r.act1);
        let idx = |k: &str| self.p.0.iter().position(|p| p.key == k).unwrap();
        // parameter sources (bands, mix and output gain read at the
        // modulation rate, the rest at every line start)
        let pv: Vec<_> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i)).collect();
        let (i_apply, i_part, i_a, i_b, i_count, i_edge, i_mix, i_out) =
            (idx("apply"), idx("part"), idx("line_a"), idx("line_b"), idx("count"), idx("edge"), idx("mix"), idx("out"));
        let bi: Vec<[usize; 6]> = BK.iter().map(|k| std::array::from_fn(|j| idx(k[j]))).collect();
        let r = io.r;
        let out = std::mem::take(&mut io.outs[0]);
        let mut pos = (io.abs % flen as u64) as usize;
        let mut wet = std::mem::take(&mut self.wet);
        // Bands: unmodulated ones keep their filters for the whole block;
        // modulated ones are redesigned at the patch's modulation rate (every
        // `hold` samples), only those bands, and only while they are
        // modulated. The filters run over the whole block first; the gate /
        // mix below then works per line.
        let hold = io.hold.clamp(1, spl);
        let band_at = |b: usize, j: usize| -> Band {
            let k = &bi[b];
            Band {
                on: pv[k[0]].at(j) >= 0.5,
                kind: pv[k[1]].at(j).round().max(0.0) as usize,
                f: pv[k[2]].at(j),
                g: pv[k[3]].at(j),
                q: pv[k[4]].at(j),
                slope: pv[k[5]].at(j).round().max(0.0) as usize,
            }
        };
        let mb: Vec<usize> = (0..BANDS).filter(|&b| bi[b].iter().any(|&j| !pv[j].is_const())).collect();
        for b in 0..BANDS {
            if !mb.contains(&b) {
                self.set_band(b, band_at(b, 0));
            }
        }
        // modulated bands leave the fixed cascade (their state-variable
        // filters run after it, below)
        for &b in &mb {
            if !self.keep[b] {
                let bd = self.cur[b];
                self.apply_band(b, bd, &Secs::default(), true);
                self.svf_st[b].clear();
            }
        }
        wet.resize(n, 0.0);
        cascade(&self.secs, &mut self.st, &x[..n], &mut wet);
        if !mb.is_empty() {
            use rayon::prelude::*;
            // chunk: its coefficient table stays in the CPU cache
            const CH: usize = 1024;
            let pos0 = pos;
            let fs = self.fs;
            let nb = mb.len();
            let mut groups: Vec<(usize, usize)> = Vec::new();
            let mut tab: Vec<SvfSecs> = Vec::new();
            let mut j0 = 0;
            let mut pm = crate::prof::start();
            while j0 < n {
                let j1 = (j0 + CH).min(n);
                // hold groups: from each line start, every `hold` samples
                groups.clear();
                let mut j = j0;
                // position in the line, stepped (no division per group)
                let mut xx = (pos0 + j0) % spl;
                let mut xh = xx % hold;
                while j < j1 {
                    let len = (hold - xh).min(spl - xx).min(j1 - j);
                    groups.push((j, len));
                    j += len;
                    xx += len;
                    xh += len;
                    if xx == spl {
                        xx = 0;
                        xh = 0;
                    } else if xh == hold {
                        xh = 0;
                    }
                }
                pm.lap(3, "eq mod groups");
                // every group's filters for the modulated bands (independent
                // of the filter states: in parallel, runs of 64 groups per
                // task, each with a design cache per band)
                tab.resize(groups.len() * nb, SvfSecs::default());
                const RUN: usize = 64;
                let fill = |(d, gs): (&mut [SvfSecs], &[(usize, usize)])| {
                    let mut cache = [DCache::default(); BANDS];
                    for (gi, &(j, _)) in gs.iter().enumerate() {
                        for (m, &b) in mb.iter().enumerate() {
                            d[gi * nb + m] = design_svf(&band_at(b, j), fs, &mut cache[m]);
                        }
                    }
                };
                if groups.len() > RUN {
                    tab.par_chunks_mut(nb * RUN).zip(groups.par_chunks(RUN)).for_each(fill);
                } else {
                    fill((&mut tab[..], &groups[..]));
                }
                pm.lap(5, "eq mod design");
                // then the filters run through the groups in order
                for (g, &(j, len)) in groups.iter().enumerate() {
                    for (m, &b) in mb.iter().enumerate() {
                        let sv = &tab[g * nb + m];
                        let st = &mut self.svf_st[b];
                        if st.len() != sv.n {
                            // sections added / removed (on, type, slope): this band restarts at rest
                            *st = vec![(0.0, 0.0); sv.n];
                        }
                    }
                    for w in wet[j..j + len].iter_mut() {
                        let mut v = *w;
                        for (m, &b) in mb.iter().enumerate() {
                            let sv = &tab[g * nb + m];
                            v = svf_run(&sv.s[..sv.n], &mut self.svf_st[b], v);
                        }
                        *w = v;
                    }
                }
                if let Some(&(j, _)) = groups.last() {
                    for &b in &mb {
                        self.cur[b] = band_at(b, j);
                    }
                }
                pm.lap(42, "eq mod filters");
                j0 = j1;
            }
            // a filter pushed beyond the double range restarts at rest
            for &b in &mb {
                if self.svf_st[b].iter().any(|z| !z.0.is_finite() || !z.1.is_finite()) {
                    self.svf_st[b].iter_mut().for_each(|z| *z = (0.0, 0.0));
                }
            }
        }
        let (mix_m, og_m) = (!pv[i_mix].is_const(), !pv[i_out].is_const());
        // one line (or the part of it in this block) at a time
        let mut i = 0;
        while i < n {
            let (l, xs) = (pos / spl, pos % spl);
            let seg = (spl - xs).min(n - i);
            // settings for this line (modulation read at its start)
            let at = |j: usize| pv[j].at(i);
            let part = at(i_part).round().max(0.0) as usize;
            let mut mix = (at(i_mix) as f64 * 0.01).clamp(0.0, 1.0);
            let mut og_db = at(i_out);
            let mut og = 10f64.powf(og_db as f64 / 20.0);
            let edge = at(i_edge) as f64 * 1e-9 * self.fs;
            let step = if edge <= 1.0 { 1.0 } else { 1.0 / edge };
            // line selection
            let per_field = at(i_count).round() as usize == 1;
            let num = if per_field { r.field_line_no[l] } else { l + 1 };
            let a = at(i_a).round().max(1.0) as usize;
            let b = at(i_b).round().max(1.0) as usize;
            let sel = match at(i_apply).round() as usize {
                0 => true,
                1 => r.row_of_line[l] >= 0,
                2 => num >= a.min(b) && num <= a.max(b),
                _ => num == a,
            };
            let xin = &x[i..i + seg];
            let o = &mut out[i..i + seg];
            // the filters ran all the time (as a real EQ does)
            let wl = &wet[i..i + seg];
            if self.secs.is_empty() && mb.is_empty() && og == 1.0 && !mix_m && !og_m {
                // flat: the input passes bit for bit (also −0.0)
                o.copy_from_slice(xin);
                // (the switch follows: where it stands at the end of the segment)
                let xl = xs + seg - 1;
                let in_part = match part {
                    0 => true,
                    1 => xl >= act0 && xl < act1,
                    _ => xl < act0 || xl >= act1,
                };
                self.gate = if sel && in_part { 1.0 } else { 0.0 };
            } else {
                for j in 0..seg {
                    let xj = xs + j;
                    let in_part = match part {
                        0 => true,
                        1 => xj >= act0 && xj < act1,
                        _ => xj < act0 || xj >= act1,
                    };
                    let target = if sel && in_part { 1.0 } else { 0.0 };
                    if self.gate != target {
                        self.gate = if self.gate < target { (self.gate + step).min(1.0) } else { (self.gate - step).max(0.0) };
                    }
                    // modulated mix / output gain (at the modulation rate)
                    if mix_m {
                        mix = (pv[i_mix].at(i + j) as f64 * 0.01).clamp(0.0, 1.0);
                    }
                    if og_m {
                        let v = pv[i_out].at(i + j);
                        if v != og_db {
                            og_db = v;
                            og = 10f64.powf(v as f64 / 20.0);
                        }
                    }
                    // outside the area the input passes bit for bit
                    o[j] = if self.gate == 0.0 {
                        xin[j]
                    } else {
                        let dry = xin[j] as f64;
                        let w = og * (dry + mix * (wl[j] - dry));
                        let y = (dry + self.gate * (w - dry)) as f32;
                        // never a non-finite value downstream (it would
                        // poison every module and display state after it)
                        if y.is_finite() {
                            y
                        } else {
                            xin[j]
                        }
                    };
                }
            }
            i += seg;
            pos += seg;
            if pos == flen {
                pos = 0;
            }
        }
        self.wet = wet;
        // denormal / runaway guard (an unstable setting must not poison the state)
        for z in self.st.iter_mut() {
            if !z.0.is_finite() || !z.1.is_finite() {
                *z = (0.0, 0.0);
            }
            if z.0.abs() < 1e-30 {
                z.0 = 0.0;
            }
            if z.1.abs() < 1e-30 {
                z.1 = 0.0;
            }
        }
        // analyzer: collect a frame, then one spectrum per frame
        let an = self.p.idx("analyzer");
        if an > 0 {
            self.an_in.extend_from_slice(&x[..n]);
            self.an_out.extend_from_slice(&out[..n]);
            if self.an_in.len() >= flen {
                let f_lo = (self.p.get("view_lo") as f64).min(self.fs * 0.25);
                let a_in = std::mem::take(&mut self.an_in);
                let a_out = std::mem::take(&mut self.an_out);
                let inp = if an == 1 || an == 3 { self.spectrum(&a_in, f_lo) } else { Vec::new() };
                let outp = if an >= 2 { self.spectrum(&a_out, f_lo) } else { Vec::new() };
                self.out_viz = Some(Viz::Eq { inp, out: outp, f_lo: f_lo as f32, f_hi: (self.fs * 0.5) as f32 });
            }
        } else {
            self.an_in.clear();
            self.an_out.clear();
        }
        io.outs[0] = out;
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
    /// (v0.8.123) In a 1-sample feedback loop the EQ ticks (it ran as
    /// 1-sample blocks there: ~1.7 µs a sample, the whole frame 0.8 s).
    fn can_tick(&self) -> bool {
        true
    }
    fn tick_begin(&mut self, _std: &Standard, _r: &Raster, _abs: u64, _frame: u64) {
        // (the block path may have moved the bands since)
        self.tk_key = None;
    }
    /// One sample: `process` on a 1-sample block, step for step (the same
    /// arithmetic, in the same order), with the knob values from the engine
    /// (`t.p`, modulation applied; `t.modded`: the modulated ones, as
    /// `PV::is_const` there).
    fn tick(&mut self, t: &mut Tick, r: &Raster) {
        if !t.has_in[0] {
            t.outs[0] = 0.0;
            return;
        }
        let x = t.ins[0];
        let ix = self.ix;
        let p = t.p;
        let md = |i: usize| i < 64 && t.modded >> i & 1 != 0;
        let band_at = |b: usize| -> Band {
            let k = &ix.bands[b];
            Band {
                on: p[k[0]] >= 0.5,
                kind: p[k[1]].round().max(0.0) as usize,
                f: p[k[2]],
                g: p[k[3]],
                q: p[k[4]],
                slope: p[k[5]].round().max(0.0) as usize,
            }
        };
        // bands: unmodulated ones in the cascade (redesigned when changed),
        // modulated ones as state-variable filters after it
        let mb: [bool; BANDS] = std::array::from_fn(|b| ix.bands[b].iter().any(|&j| md(j)));
        let any_mb = mb.iter().any(|&m| m);
        // (the same knobs as the last sample: all of this did nothing then)
        let key = (p.map(f32::to_bits), t.modded);
        let same = self.tk_key == Some(key);
        if !same {
            for b in 0..BANDS {
                if !mb[b] {
                    self.set_band(b, band_at(b));
                }
            }
            for b in 0..BANDS {
                if mb[b] && !self.keep[b] {
                    let bd = self.cur[b];
                    self.apply_band(b, bd, &Secs::default(), true);
                    self.svf_st[b].clear();
                }
            }
            self.tk_og = 10f64.powf(p[ix.out] as f64 / 20.0);
        }
        let mut wet = 0.0f64;
        cascade(&self.secs, &mut self.st, std::slice::from_ref(&x), std::slice::from_mut(&mut wet));
        if any_mb {
            for b in 0..BANDS {
                if mb[b] {
                    if !same {
                        self.tk_sv[b] = design_svf(&band_at(b), self.fs, &mut self.dc[b]);
                    }
                    let sv = self.tk_sv[b];
                    let st = &mut self.svf_st[b];
                    if st.len() != sv.n {
                        // sections added / removed (on, type, slope): this band restarts at rest
                        *st = vec![(0.0, 0.0); sv.n];
                    }
                    wet = svf_run(&sv.s[..sv.n], st, wet);
                }
            }
            for b in 0..BANDS {
                if mb[b] {
                    self.cur[b] = band_at(b);
                    // a filter pushed beyond the double range restarts at rest
                    if self.svf_st[b].iter().any(|z| !z.0.is_finite() || !z.1.is_finite()) {
                        self.svf_st[b].iter_mut().for_each(|z| *z = (0.0, 0.0));
                    }
                }
            }
        }
        // the line's settings, the switch and the mix (as `process`)
        let (l, xs) = (t.line, t.x);
        let part = p[ix.part].round().max(0.0) as usize;
        let mix = (p[ix.mix] as f64 * 0.01).clamp(0.0, 1.0);
        let og = self.tk_og;
        let edge = p[ix.edge] as f64 * 1e-9 * self.fs;
        let step = if edge <= 1.0 { 1.0 } else { 1.0 / edge };
        let per_field = p[ix.count].round() as usize == 1;
        let num = if per_field { r.field_line_no[l] } else { l + 1 };
        let a = p[ix.a].round().max(1.0) as usize;
        let b = p[ix.b].round().max(1.0) as usize;
        let sel = match p[ix.apply].round() as usize {
            0 => true,
            1 => r.row_of_line[l] >= 0,
            2 => num >= a.min(b) && num <= a.max(b),
            _ => num == a,
        };
        let in_part = match part {
            0 => true,
            1 => xs >= r.act0 && xs < r.act1,
            _ => xs < r.act0 || xs >= r.act1,
        };
        let target = if sel && in_part { 1.0 } else { 0.0 };
        let y = if self.secs.is_empty() && !any_mb && og == 1.0 && !md(ix.mix) && !md(ix.out) {
            // flat: the input passes bit for bit (also −0.0)
            self.gate = target;
            x
        } else {
            if self.gate != target {
                self.gate = if self.gate < target { (self.gate + step).min(1.0) } else { (self.gate - step).max(0.0) };
            }
            // outside the area the input passes bit for bit
            if self.gate == 0.0 {
                x
            } else {
                let dry = x as f64;
                let w = og * (dry + mix * (wet - dry));
                let y = (dry + self.gate * (w - dry)) as f32;
                if y.is_finite() {
                    y
                } else {
                    x
                }
            }
        };
        t.outs[0] = y;
        self.tk_key = Some(key);
        // denormal / runaway guard (an unstable setting must not poison the state)
        for z in self.st.iter_mut() {
            if !z.0.is_finite() || !z.1.is_finite() {
                *z = (0.0, 0.0);
            }
            if z.0.abs() < 1e-30 {
                z.0 = 0.0;
            }
            if z.1.abs() < 1e-30 {
                z.1 = 0.0;
            }
        }
        // analyzer: collect a frame, then one spectrum per frame
        let an = self.p.0[ix.analyzer].value.round().max(0.0) as usize;
        if an > 0 {
            self.an_in.push(x);
            self.an_out.push(y);
            if self.an_in.len() >= r.frame_len {
                let f_lo = (self.p.get("view_lo") as f64).min(self.fs * 0.25);
                let a_in = std::mem::take(&mut self.an_in);
                let a_out = std::mem::take(&mut self.an_out);
                let inp = if an == 1 || an == 3 { self.spectrum(&a_in, f_lo) } else { Vec::new() };
                let outp = if an >= 2 { self.spectrum(&a_out, f_lo) } else { Vec::new() };
                self.out_viz = Some(Viz::Eq { inp, out: outp, f_lo: f_lo as f32, f_hi: (self.fs * 0.5) as f32 });
            }
        } else {
            self.an_in.clear();
            self.an_out.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (v0.8.123) The tick path (1-sample feedback loops) is `process` on
    /// 1-sample blocks, bit for bit: bands set, a band's frequency
    /// modulated (every sample, and every 16), the switch, mix and gain.
    #[test]
    fn tick_is_process_on_one_sample_blocks() {
        use crate::patch::{PMod, Raster, Tick};
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        for case in 0..4 {
            let mut a = Eq::new();
            let mut b = Eq::new();
            for e in [&mut a, &mut b] {
                e.reset(&std);
                e.p.set("b3_g", 12.0);
                e.p.set("b4_g", -6.0);
                if case == 3 {
                    for (k, v) in [("mix", 80.0), ("edge", 300.0), ("part", 1.0), ("apply", 1.0), ("out", 3.0)] {
                        e.p.set(k, v);
                    }
                }
            }
            let fi = a.p.0.iter().position(|q| q.key == "b2_f").unwrap();
            let depth = if case == 1 || case == 2 { 0.2 } else { 0.0 };
            let hold = if case == 2 { 16 } else { 1 };
            let (min, max, _) = crate::patch::param_range(&a.p.0[fi]);
            let k = depth * (max / min).ln();
            b.tick_begin(&std, &r, 0, 0);
            let mut held = 0.0f32;
            for j in 0..r.spl * 40 {
                let x = (j as f32 * 0.37).sin() * 0.5 + if (j / 300) % 2 == 0 { 0.3 } else { -0.2 };
                // the modulation read at the start of each hold group (as
                // `exec` hands it to a 1-sample block, and the tick path)
                let xs = j % r.spl;
                if xs % hold == 0 {
                    held = (j as f32 * 0.003).sin();
                }
                // the block path: a 1-sample block
                let sig = [held];
                let mut pm: Vec<PMod> = (0..a.p.0.len()).map(|_| PMod { sig: None, depth: 0.0 }).collect();
                if depth != 0.0 {
                    pm[fi] = PMod { sig: Some(&sig[..]), depth };
                }
                let xin = [x];
                let ins = [Some(&xin[..])];
                let mut out = [0.0f32];
                let mut audio = (Vec::new(), Vec::new());
                let used = [true];
                let mut io = Io { std: &std, r: &r, abs: j as u64, frame: 0, n: 1, ins: &ins, outs: vec![&mut out[..]], band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
                a.process(&mut io);
                // the tick path: the knob values as the engine makes them
                let mut t = Tick::default();
                t.has_in[0] = true;
                t.ins[0] = x;
                for (i, q) in b.p.0.iter().enumerate() {
                    t.p[i] = q.value;
                }
                if depth != 0.0 {
                    t.p[fi] = (b.p.0[fi].value * (k * held).exp()).clamp(min, max);
                    t.modded = 1 << fi;
                }
                t.abs = j as u64;
                t.line = j / r.spl;
                t.x = xs;
                b.tick(&mut t, &r);
                assert_eq!(out[0].to_bits(), t.outs[0].to_bits(), "case {case} sample {j}: {} vs {}", out[0], t.outs[0]);
            }
        }
    }

    fn band(kind: usize, f: f32, g: f32, q: f32, slope: usize) -> Band {
        Band { on: true, kind, f, g, q, slope }
    }
    fn db(b: &Band, f: f64) -> f64 {
        let fs = 14.318e6;
        total_db(&design(b, fs), f, fs, 1.0, 0.0)
    }

    /// The state-variable sections are the same filter as the biquads:
    /// impulse responses agree (constant settings), for every type / slope.
    #[test]
    fn svf_matches_biquad() {
        let fs = 14.318e6;
        for kind in 0..8 {
            for slope in 0..4 {
                for &(f, g, q) in &[(1.0e6f32, 9.0f32, 1.0f32), (20.0e3, -12.0, 0.707), (5.0e6, 6.0, 4.0), (300.0, 3.0, 2.0)] {
                    let b = Band { on: true, kind, f, g, q, slope };
                    let bq = design(&b, fs);
                    let sv = design_svf(&b, fs, &mut DCache::default());
                    assert_eq!(bq.len(), sv.n, "kind {kind} slope {slope}");
                    let mut st = vec![(0.0, 0.0); bq.len()];
                    let mut sst = vec![(0.0, 0.0); sv.n];
                    let mut worst = 0.0f64;
                    for i in 0..4000 {
                        let x = if i == 0 { 1.0 } else { 0.0 };
                        let mut w = x;
                        for (c, z) in bq.iter().zip(st.iter_mut()) {
                            let t = c.b0 * w + z.0;
                            z.0 = c.b1 * w - c.a1 * t + z.1;
                            z.1 = c.b2 * w - c.a2 * t;
                            w = t;
                        }
                        let v = svf_run(&sv.s[..sv.n], &mut sst, x);
                        worst = worst.max((w - v).abs());
                    }
                    assert!(worst < 1e-9, "kind {kind} slope {slope} f {f}: {worst}");
                }
            }
        }
    }

    /// Settings swept every sample (an oscillator at video rate on the
    /// frequency, the gain and the width): the output stays finite and bounded.
    #[test]
    fn svf_stable_under_fast_modulation() {
        let fs = 14.318e6;
        for kind in 0..8 {
            let mut st = vec![(0.0, 0.0); 4];
            let mut c = DCache::default();
            let mut peak = 0.0f64;
            for i in 0..400_000 {
                let ph = i as f64 * 0.37; // ~0.85 MHz modulation
                let b = Band {
                    on: true,
                    kind,
                    f: (10.0 * (6.0e5f64).powf(0.5 + 0.5 * ph.sin())) as f32,
                    g: (24.0 * (ph * 1.3).cos()) as f32,
                    q: (0.2 + 19.0 * (0.5 + 0.5 * (ph * 0.7).sin())) as f32,
                    slope: 3,
                };
                let sv = design_svf(&b, fs, &mut c);
                st.resize(sv.n, (0.0, 0.0));
                let x = if (i / 50) % 2 == 0 { 1.0 } else { -0.3 };
                let y = svf_run(&sv.s[..sv.n], &mut st, x);
                assert!(y.is_finite(), "kind {kind} at {i}");
                peak = peak.max(y.abs());
            }
            assert!(peak < 1.0e4, "kind {kind}: peak {peak}");
        }
    }

    #[test]
    fn cached_design_is_exact() {
        // a sequence of settings where single values move: the cached
        // design gives exactly what a fresh design gives
        let mut c = DCache::default();
        let mut x = 0x1234_5678u64;
        let mut rnd = || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut b = Band { on: true, kind: 0, f: 1e6, g: 3.0, q: 1.0, slope: 1 };
        for _ in 0..20_000 {
            match (rnd() * 5.0) as usize {
                0 => b.f = (10.0 * 1e6f64.powf(rnd())) as f32,
                1 => b.g = (rnd() * 72.0 - 36.0) as f32,
                2 => b.q = (0.1 + rnd() * 10.0) as f32,
                3 => b.kind = (rnd() * 8.0) as usize,
                _ => b.slope = (rnd() * 4.0) as usize,
            }
            let a = design_c(&b, 14.318e6, true, &mut c);
            let r = design_arr(&b, 14.318e6, true);
            assert_eq!(a.n, r.n);
            for k in 0..a.n {
                let (p, q) = (a.s[k], r.s[k]);
                assert!([p.b0, p.b1, p.b2, p.a1, p.a2].iter().zip([q.b0, q.b1, q.b2, q.a1, q.a2]).all(|(u, v)| u.to_bits() == v.to_bits()));
            }
        }
    }

    #[test]
    fn sincos_matches_library() {
        let mut worst = 0.0f64;
        for i in 0..=200_000 {
            let x = std::f64::consts::PI * 0.4975 * 2.0 * i as f64 / 200_000.0;
            let (s, c) = sincos(x);
            worst = worst.max((s - x.sin()).abs()).max((c - x.cos()).abs());
        }
        // tiny angles (low frequencies): relative accuracy of sin
        for e in 1..12 {
            let x = 10f64.powi(-e);
            let (s, c) = sincos(x);
            assert!(((s - x.sin()) / x).abs() < 1e-15 && (c - x.cos()).abs() < 2e-16);
        }
        assert!(worst < 4e-16, "{worst}");
    }

    #[test]
    fn responses() {
        // bell: the gain at its frequency, flat far away
        let b = band(0, 1.0e6, 9.0, 1.0, 0);
        assert!((db(&b, 1.0e6) - 9.0).abs() < 0.01);
        assert!(db(&b, 10.0e3).abs() < 0.05);
        // shelves: the gain far on their side, flat on the other
        let ls = band(1, 100.0e3, -12.0, 0.707, 0);
        assert!((db(&ls, 100.0) + 12.0).abs() < 0.05 && db(&ls, 5.0e6).abs() < 0.05);
        let hs = band(2, 1.0e6, 6.0, 0.707, 0);
        assert!((db(&hs, 6.5e6) - 6.0).abs() < 0.2 && db(&hs, 1.0e3).abs() < 0.05);
        // cuts: −3 dB at the corner (Butterworth), the slope an octave or more away
        for (slope, per_oct) in [(0usize, 6.0), (1, 12.0), (2, 24.0), (3, 48.0)] {
            let lp = band(4, 500.0e3, 0.0, 0.707, slope);
            assert!((db(&lp, 500.0e3) + 3.01).abs() < 0.1, "slope {slope}: {}", db(&lp, 500.0e3));
            // (well below Nyquist: the bilinear transform steepens near it)
            let lp2 = band(4, 100.0e3, 0.0, 0.707, slope);
            let d = db(&lp2, 600.0e3) - db(&lp2, 1.2e6);
            assert!((d - per_oct).abs() < 0.5 + 0.04 * per_oct, "slope {slope}: {d}");
            let hp = band(3, 500.0e3, 0.0, 0.707, slope);
            assert!((db(&hp, 500.0e3) + 3.01).abs() < 0.1);
            assert!(db(&hp, 5.0e6).abs() < 0.1);
        }
        // notch: deep at its frequency
        assert!(db(&band(5, 3.58e6, 0.0, 4.0, 0), 3.58e6) < -60.0);
        // band pass: 0 dB at the centre
        assert!(db(&band(6, 1.0e6, 0.0, 2.0, 0), 1.0e6).abs() < 0.01);
        // all-pass: flat everywhere
        let ap = band(7, 2.0e6, 0.0, 1.0, 0);
        for f in [1.0e3, 1.0e6, 2.0e6, 6.0e6] {
            assert!(db(&ap, f).abs() < 1e-6);
        }
        // a bell at 0 dB is no filter at all
        assert!(design(&band(0, 1.0e6, 0.0, 1.0, 0), 14.318e6).is_empty());
    }
}
#[cfg(test)]
#[test]
/// The cascade (fixed-size versions, and the AVX-512 wavefront when compiled
/// in) gives exactly the result of the simple per-sample loop; prints its speed.
fn cascade_exact() {
    let fs = 14.318e6;
    for nb in [1usize, 2, 4, 11] {
        let b = Band { on: true, kind: 0, f: 1e6, g: 6.0, q: 1.0, slope: 1 };
        let secs: Vec<Biquad> = (0..nb).flat_map(|_| design(&b, fs)).collect();
        let mut st = vec![(0.0, 0.0); nb];
        let x: Vec<f32> = (0..910).map(|i| (i as f32 * 0.1).sin()).collect();
        let mut y = vec![0.0; 910];
        let t = std::time::Instant::now();
        for _ in 0..525 * 20 {
            cascade(&secs, &mut st, &x, &mut y);
        }
        eprintln!("{nb} sections: {:.2} ms/frame", t.elapsed().as_secs_f64() * 1e3 / 20.0);
        // exactness against the plain loop
        let mut st2 = vec![(0.0, 0.0); nb];
        let mut st3 = vec![(0.0, 0.0); nb];
        let (mut y2, mut y3) = (vec![0.0; 910], vec![0.0; 910]);
        for _ in 0..3 {
            cascade(&secs, &mut st2, &x, &mut y2);
            for (o, &v) in y3.iter_mut().zip(&x) {
                let mut w = v as f64;
                for (s, z) in secs.iter().zip(st3.iter_mut()) {
                    let t = s.b0 * w + z.0;
                    z.0 = s.b1 * w - s.a1 * t + z.1;
                    z.1 = s.b2 * w - s.a2 * t;
                    w = t;
                }
                *o = w;
            }
            assert!(y2.iter().zip(&y3).all(|(a, b)| a.to_bits() == b.to_bits()));
            assert!(st2.iter().zip(&st3).all(|(a, b)| a.0.to_bits() == b.0.to_bits() && a.1.to_bits() == b.1.to_bits()));
        }
    }
}
