//! Luma / colour processors and the pattern wipe — after the analog image
//! processors (Sandin Image Processor, EMS Spectron, Fairlight CVI, the
//! colourisers behind Scanimate) and the vision mixer's pattern generator.
//! All work per sample (no frame store, no delay; every setting can be
//! modulated at video rate) on picture signals (R, G, B, 0…1).
//!
//! * **Colour by brightness bands**: the picture's brightness cut into N
//!   bands (comparators), each given a colour from a palette — the
//!   colouriser look (thermal-camera, Scanimate colours); colour cycling
//!   moves the palette through the bands.
//! * **Luma folding**: the brightness amplified around a centre and folded
//!   back at black and white (a video wavefolder): gradients turn into
//!   several bright / dark bands, contours.
//! * **Solarize**: the tone curve bent at a threshold (Sabattier effect):
//!   highlights or shadows inverted, or a Λ / V curve.
//! * **Colour background (matte)**: the switcher's matte / wash generator:
//!   a solid colour, linear / radial / four-corner washes, hue sweep;
//!   hue cycling and spinning.
//! * **Pattern wipe**: the vision mixer's wipe pattern generator between two
//!   pictures, with the full pattern set, positioner, aspect, rotation,
//!   repeat, soft edge and coloured border; output 4 = the key.

use super::{desc, hash01, turn_rad, Blk, Kernel, Phases, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;

const IN3: [crate::patch::Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];
const OUT3: [crate::patch::Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];

/// Picture aspect (4:3).
const ASPECT: f32 = 4.0 / 3.0;

/// A choice / count parameter's value as an index (f32::round is a library
/// call: too slow per sample).
#[inline(always)]
pub(crate) fn ix(v: f32) -> usize {
    (v + 0.5).max(0.0) as usize
}

/// A rounded count (≥ `min`).
#[inline(always)]
pub(crate) fn cnt(v: f32, min: f32) -> f32 {
    (v + 0.5).floor().max(min)
}

/// x modulo m (m > 0), in [0, m) (rem_euclid is a library call).
#[inline(always)]
pub(crate) fn wrap(x: f32, m: f32) -> f32 {
    x - m * (x / m).floor()
}

#[inline(always)]
fn luma(r: f32, g: f32, b: f32) -> f32 {
    0.299 * r + 0.587 * g + 0.114 * b
}

#[inline(always)]
pub(crate) fn smooth(e0: f32, e1: f32, x: f32) -> f32 {
    if e1 <= e0 {
        return if x < e0 { 0.0 } else { 1.0 };
    }
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// HSL (hue in turns, saturation, lightness 0…1) → RGB.
#[inline(always)]
pub fn hsl(h: f32, s: f32, l: f32) -> [f32; 3] {
    let h = h - h.floor();
    let c = (1.0 - (2.0 * l - 1.0).abs()) * s.clamp(0.0, 1.0);
    let f = |n: f32| {
        let k = (n + h * 12.0) % 12.0;
        l - c * 0.5 * (k - 3.0).min(9.0 - k).clamp(-1.0, 1.0)
    };
    [f(0.0), f(8.0), f(4.0)]
}

/// These kernels are written as `prep` (parameters → a small struct of
/// hoisted values, once per block / per modulated sample) and `px` (one
/// sample from them). `pxk!` makes the `Kernel` methods: `sample` preps per
/// sample (modulation), `block` once per block (the per-sample parameter
/// handling was most of the cost).
///
/// `pxk!(ni, no, [i, j…])`: parameters i, j… are speeds (see
/// `Kernel::rates`); the kernel then needs a `ph: Phases` field, and `prep`
/// gets their travelled amounts (`ph[k]`, speed unit × s) for the frame the
/// block / sample belongs to (zeros without speeds).
///
/// (v0.8.123) `pxk!(ni, no, [i, j…], cached)`: `sample` keeps what `prep`
/// made in a `qc: Prepped<Q>` field (the kernel needs one) while the knobs
/// and travelled amounts stay the same, bit for bit — for the kernels whose
/// `prep` is costly (palettes, sines): in a 1-sample feedback loop `sample`
/// runs on every sample. The kernels are stateless otherwise (`pure`).
macro_rules! pxk {
    ($ni:expr, $no:expr) => {
        $crate::patch::modules::lumafx::pxk!(@k $ni, $no, |_s: &Self, _fi: u64| [0.0f64; 4], plain);
    };
    ($ni:expr, $no:expr, [$($r:expr),+]) => {
        $crate::patch::modules::lumafx::pxk!(@r [$($r),+]);
        $crate::patch::modules::lumafx::pxk!(@k $ni, $no, |s: &Self, fi: u64| -> [f64; 4] { std::array::from_fn(|k| s.ph.get(fi, k)) }, plain);
    };
    ($ni:expr, $no:expr, [$($r:expr),+], cached) => {
        $crate::patch::modules::lumafx::pxk!(@r [$($r),+]);
        $crate::patch::modules::lumafx::pxk!(@k $ni, $no, |s: &Self, fi: u64| -> [f64; 4] { std::array::from_fn(|k| s.ph.get(fi, k)) }, cached);
    };
    (@r [$($r:expr),+]) => {
        fn rates(&self) -> &[usize] {
            &[$($r),+]
        }
        fn phases(&mut self, fi: u64, ph: &[f64]) {
            self.ph.set(fi, ph);
        }
    };
    (@k $ni:expr, $no:expr, $phf:expr, plain) => {
        fn sample(&mut self, t: &mut Tick, r: &Raster) {
            let ph = ($phf)(&*self, t.abs / r.frame_len.max(1) as u64);
            let q = self.prep(&t.p, &ph);
            let mut i = [0.0f32; 6];
            i[..$ni].copy_from_slice(&t.ins[..$ni]);
            let o = self.px(&q, i, t.line, t.x, r);
            t.outs[..$no].copy_from_slice(&o[..$no]);
        }
        $crate::patch::modules::lumafx::pxk!(@b $ni, $no, $phf);
    };
    (@k $ni:expr, $no:expr, $phf:expr, cached) => {
        fn sample(&mut self, t: &mut Tick, r: &Raster) {
            let ph = ($phf)(&*self, t.abs / r.frame_len.max(1) as u64);
            // (compared as bits: -0.0 and NaN prepare as themselves)
            let key = (t.p.map(f32::to_bits), ph.map(f64::to_bits));
            if self.qc.key != Some(key) {
                self.qc.q = Some(self.prep(&t.p, &ph));
                self.qc.key = Some(key);
            }
            let Some(q) = self.qc.q.as_ref() else { return };
            let mut i = [0.0f32; 6];
            i[..$ni].copy_from_slice(&t.ins[..$ni]);
            let o = self.px(q, i, t.line, t.x, r);
            t.outs[..$no].copy_from_slice(&o[..$no]);
        }
        $crate::patch::modules::lumafx::pxk!(@b $ni, $no, $phf);
    };
    (@b $ni:expr, $no:expr, $phf:expr) => {
        fn pure(&self) -> bool {
            true
        }
        fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
            true
        }
        fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
            true
        }
        fn block(&mut self, b: &Blk, _h: &[bool], ins: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
            let r = b.r;
            let ph = ($phf)(&*self, b.abs / r.frame_len.max(1) as u64);
            let q = self.prep(p, &ph);
            let n = o.first().map_or(0, |v| v.len());
            let mut iv: [&[f32]; 6] = [&[]; 6];
            for (k, s) in ins.iter().take($ni).enumerate() {
                iv[k] = s;
            }
            let no = o.len().min($no);
            let me = &*self;
            // (v0.8.159) by line segments (from the block's line position `b.lx`, as
            // `Blk::each` steps it): per segment the inputs and outputs sliced to its length,
            // then its samples with the line fixed and x counting up — no per-sample position
            // step and wrap test, no per-sample index checks against the whole block. The same
            // samples, the same (line, x) each, in the same order.
            let (spl, flen) = (r.spl, r.frame_len);
            let (mut line, mut x0) = b.lx;
            let mut j = 0;
            while j < n {
                let len = (spl - x0).min(n - j);
                let mut is: [&[f32]; 6] = [&[]; 6];
                for (d, s) in is.iter_mut().zip(&iv).take($ni) {
                    *d = &s[j..j + len];
                }
                let mut os: [&mut [f32]; 4] = Default::default();
                for (k, ok) in o.iter_mut().take(no).enumerate() {
                    os[k] = &mut ok[j..j + len];
                }
                for t in 0..len {
                    let mut i = [0.0f32; 6];
                    // ((v0.8.161) a module without inputs: an empty range, as meant)
                    #[allow(clippy::reversed_empty_ranges)]
                    for k in 0..$ni {
                        i[k] = is[k][t];
                    }
                    let v = me.px(&q, i, line, x0 + t, r);
                    for k in 0..no {
                        os[k][t] = v[k];
                    }
                }
                j += len;
                x0 += len;
                if x0 == spl {
                    x0 = 0;
                    line += 1;
                    if line * spl >= flen {
                        line = 0;
                    }
                }
            }
        }
    };
}

pub(crate) use pxk;

/// (v0.8.123) What a `pxk!(…, cached)` kernel last prepared, and from which
/// knob values and travelled amounts (as bits).
#[derive(Clone)]
pub(crate) struct Prepped<Q> {
    pub(crate) key: Option<([u32; crate::patch::TICK_P], [u64; 4])>,
    pub(crate) q: Option<Q>,
}

impl<Q> Default for Prepped<Q> {
    fn default() -> Self {
        Prepped { key: None, q: None }
    }
}

/// Picture position of a raster sample: (u, v) = (0…1 left → right, 0…1
/// top → bottom), None outside the active picture.
#[inline(always)]
pub(crate) fn pic_pos(r: &Raster, line: usize, x: usize) -> Option<(f32, f32)> {
    let u = r.x_of(x);
    let v = *r.y_of_line.get(line)?;
    ((0.0..=1.0).contains(&u) && (0.0..=1.0).contains(&v)).then_some((u, v))
}

// ---------------------------------------------------------------------------
// Colour by brightness bands
// ---------------------------------------------------------------------------

// ((v0.8.163) `PALETTES`, `palette`, `FOLDS`, `fold`, `PATTERNS` and `pattern` pub: the Help
// tab's figures draw them)
pub const PALETTES: &[&str] = &["Rainbow", "Thermal (ironbow)", "Heat", "Scanimate", "Neon", "Ocean", "Grey steps", "Hue span (below)"];

/// Gradient stops (position 0…1 implied evenly).
fn stops(p: usize) -> &'static [[f32; 3]] {
    match p {
        1 => &[[0.0, 0.0, 0.0], [0.13, 0.0, 0.45], [0.55, 0.0, 0.6], [0.88, 0.2, 0.2], [1.0, 0.6, 0.0], [1.0, 0.95, 0.4], [1.0, 1.0, 1.0]],
        2 => &[[0.0, 0.0, 0.0], [0.6, 0.0, 0.0], [1.0, 0.35, 0.0], [1.0, 0.85, 0.1], [1.0, 1.0, 1.0]],
        3 => &[[0.05, 0.1, 0.6], [0.0, 0.85, 1.0], [0.1, 1.0, 0.3], [1.0, 1.0, 0.0], [1.0, 0.2, 0.8], [1.0, 0.15, 0.1], [1.0, 1.0, 1.0]],
        4 => &[[1.0, 0.0, 0.8], [0.0, 1.0, 1.0], [1.0, 1.0, 0.0], [0.2, 1.0, 0.2], [0.4, 0.3, 1.0]],
        5 => &[[0.0, 0.03, 0.15], [0.0, 0.2, 0.45], [0.0, 0.55, 0.65], [0.3, 0.9, 0.9], [0.9, 1.0, 1.0]],
        _ => &[[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]],
    }
}

/// Palette colour at x (0…1; wraps).
pub fn palette(p: usize, x: f32, hue0: f32, span: f32, sat: f32) -> [f32; 3] {
    let x = x - x.floor();
    match p {
        0 => hsl(x * 0.85, sat, 0.5),
        7 => hsl(hue0 + x * span, sat, 0.5),
        6 => [x; 3],
        _ => {
            let s = stops(p);
            let f = x * (s.len() - 1) as f32;
            let i = (f as usize).min(s.len() - 2);
            let t = f - i as f32;
            let c = [s[i][0] + t * (s[i + 1][0] - s[i][0]), s[i][1] + t * (s[i + 1][1] - s[i][1]), s[i][2] + t * (s[i + 1][2] - s[i][2])];
            // saturation: towards the colour's grey
            let y = luma(c[0], c[1], c[2]);
            [y + sat * (c[0] - y), y + sat * (c[1] - y), y + sat * (c[2] - y)]
        }
    }
}

#[derive(Clone)]
struct Bands {
    ph: Phases,
    qc: Prepped<BandsQ>,
}

/// Bands, prepared: (bands, low, 1 / range, softness, keep, mix, colours).
#[derive(Clone)]
struct BandsQ {
    n: f32,
    lo: f32,
    inv: f32,
    soft: f32,
    keep: bool,
    mix: f32,
    cols: Vec<[f32; 3]>,
}

impl Bands {
    fn prep(&self, p: &[f32], ph: &[f64; 4]) -> BandsQ {
        let (n, pal, lo, hi, off, _cyc, soft, sat, keep, mix, h0, span) =
            (cnt(p[0], 1.0), ix(p[1]), p[2], p[3], p[4], p[5], p[6].clamp(0.0, 1.0), p[7], p[8] >= 0.5, p[9].clamp(0.0, 1.0), p[10] / 360.0, p[11] / 360.0);
        // the cycle (bands / s) travelled, as a fraction of the palette
        let shift = off / 360.0 + ((ph[0] / n as f64) % 1.0) as f32;
        let cols = (0..n as usize).map(|k| palette(pal, if n > 1.0 { k as f32 / n } else { 0.0 } + shift, h0, span, sat)).collect();
        BandsQ { n, lo, inv: 1.0 / (hi - lo).max(1e-4), soft, keep, mix, cols }
    }
    #[inline(always)]
    fn px(&self, q: &BandsQ, i: [f32; 6], _line: usize, _x: usize, _r: &Raster) -> [f32; 4] {
        let (r, g, b) = (i[0], i[1], i[2]);
        let y = luma(r, g, b);
        let x = ((y - q.lo) * q.inv).clamp(0.0, 0.999_99);
        // which band, and how far into it
        let f = x * q.n;
        let k = f.floor();
        let fr = f - k;
        let last = q.cols.len() - 1;
        let ki = (k as usize).min(last);
        let mut c = q.cols[ki];
        // soft edges: blend into the next band over the last `soft` of it
        if q.soft > 0.0 && fr > 1.0 - q.soft && ki < last {
            let c2 = q.cols[ki + 1];
            let a = smooth(1.0 - q.soft, 1.0, fr);
            for i in 0..3 {
                c[i] += a * (c2[i] - c[i]);
            }
        }
        if q.keep {
            // the picture's brightness, the band's colour
            let cy = luma(c[0], c[1], c[2]).max(1e-4);
            let s = y / cy;
            c = [c[0] * s, c[1] * s, c[2] * s];
        }
        [r + q.mix * (c[0] - r), g + q.mix * (c[1] - g), b + q.mix * (c[2] - b), 0.0]
    }
}

impl Kernel for Bands {
    pxk!(3, 3, [5], cached);
}

fn bands() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "bands",
            Category::Motion,
            "Colour by brightness bands (the colouriser of the analog image processors): the brightness between Low and High is cut into Bands, each painted a colour of the Palette (Rainbow, Thermal, Heat, Scanimate, Neon, Ocean, Grey steps, or a Hue span: start and width). Offset turns the palette; Cycle moves the colours through the bands (bands per second: colour cycling). Softness blends each band into the next. Keep brightness: the band's colour at the picture's own brightness. Mix: with the original.",
            &IN3,
            &OUT3,
            Some(0),
        ),
        ParamSet::new(vec![
            Param::int("n", "Bands", 1, 32, 8),
            Param::choice("pal", "Palette", PALETTES, 1),
            Param::float("lo", "Low", 0.0, 1.0, 0.0, ""),
            Param::float("hi", "High", 0.0, 1.0, 1.0, ""),
            Param::float("off", "Offset", 0.0, 360.0, 0.0, "°"),
            Param::float("cyc", "Cycle", -20.0, 20.0, 0.0, "/s"),
            Param::float("soft", "Softness", 0.0, 1.0, 0.0, ""),
            Param::float("sat", "Saturation", 0.0, 1.5, 1.0, ""),
            Param::toggle("keep", "Keep brightness", false),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
            Param::float("h0", "Hue span: start", 0.0, 360.0, 200.0, "°").in_group("Hue span"),
            Param::float("span", "Hue span: width", -720.0, 720.0, 180.0, "°").in_group("Hue span"),
        ]),
        Bands { ph: Phases::default(), qc: Prepped::default() },
    ))
}

// ---------------------------------------------------------------------------
// Luma folding
// ---------------------------------------------------------------------------

pub const FOLDS: &[&str] = &["Triangle (hard fold)", "Sine (soft fold)", "Wrap (sawtooth)", "Reflect once (clip-fold)"];
const FOLD_ON: &[&str] = &["Brightness (colour kept)", "R, G, B each", "Brightness -> grey"];

/// Fold `x` (any value) back into 0…1.
#[inline(always)]
pub fn fold(shape: usize, x: f32) -> f32 {
    match shape {
        1 => 0.5 - 0.5 * (std::f32::consts::PI * x).cos(),
        2 => x - x.floor(),
        3 => {
            if x > 1.0 {
                (2.0 - x).max(0.0)
            } else if x < 0.0 {
                (-x).min(1.0)
            } else {
                x
            }
        }
        _ => {
            let f = wrap(x, 2.0);
            if f > 1.0 {
                2.0 - f
            } else {
                f
            }
        }
    }
}

#[derive(Clone)]
struct Fold;

impl Fold {
    fn prep(&self, p: &[f32], _ph: &[f64; 4]) -> [f32; 6] {
        [p[0], p[1], p[2], ix(p[3]) as f32, ix(p[4]) as f32, p[5].clamp(0.0, 1.0)]
    }
    #[inline(always)]
    fn px(&self, q: &[f32; 6], i: [f32; 6], _line: usize, _x: usize, _r: &Raster) -> [f32; 4] {
        let (gain, centre, bias, shape, on, mix) = (q[0], q[1], q[2], q[3] as usize, q[4] as usize, q[5]);
        let f = |x: f32| fold(shape, centre + gain * (x - centre) + bias);
        let (r, g, b) = (i[0], i[1], i[2]);
        let o = match on {
            1 => [f(r), f(g), f(b)],
            2 => [f(luma(r, g, b)); 3],
            _ => {
                let y = luma(r, g, b);
                let d = f(y) - y;
                [r + d, g + d, b + d]
            }
        };
        [r + mix * (o[0] - r), g + mix * (o[1] - g), b + mix * (o[2] - b), 0.0]
    }
}

impl Kernel for Fold {
    pxk!(3, 3);
}

fn luma_fold() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "fold",
            Category::Motion,
            "Luma folding (a video wavefolder): the brightness amplified by Gain around Centre, shifted by Bias, and folded back whenever it would pass black or white — a gradient becomes several bright and dark bands (contours); sweep Bias for moving contour lines. Shape: triangle (hard folds), sine (soft), wrap (sawtooth: jumps back to black), reflect once. On: the brightness (colour differences kept), each of R, G, B (colour contours), or the brightness as grey. Mix: with the original.",
            &IN3,
            &OUT3,
            Some(0),
        ),
        ParamSet::new(vec![
            Param::log("gain", "Gain", 0.25, 32.0, 3.0, "×"),
            Param::float("centre", "Centre", 0.0, 1.0, 0.5, ""),
            Param::float("bias", "Bias", -4.0, 4.0, 0.0, ""),
            Param::choice("shape", "Shape", FOLDS, 0),
            Param::choice("on", "On", FOLD_ON, 0),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
        ]),
        Fold,
    ))
}

// ---------------------------------------------------------------------------
// Solarize
// ---------------------------------------------------------------------------

const SOLAR: &[&str] = &["Invert highlights (above)", "Invert shadows (below)", "Λ curve (peak at threshold)", "V curve (dip at threshold)"];

#[derive(Clone)]
struct Solar;

impl Solar {
    fn prep(&self, p: &[f32], _ph: &[f64; 4]) -> [f32; 8] {
        let thr = p[0].clamp(0.0, 1.0);
        // the Λ / V curves' slopes below and above the threshold
        [thr, ix(p[1]) as f32, p[2].max(0.0), p[3], ix(p[4]) as f32, p[5].clamp(0.0, 1.0), 1.0 / thr.max(1e-3), 1.0 / (1.0 - thr).max(1e-3)]
    }
    #[inline(always)]
    fn px(&self, q: &[f32; 8], i: [f32; 6], _line: usize, _x: usize, _r: &Raster) -> [f32; 4] {
        let (thr, mode, soft, gain, on, mix, kl, kh) = (q[0], q[1] as usize, q[2], q[3], q[4] as usize, q[5], q[6], q[7]);
        // a rounded |d| (softness: the knee's radius)
        let sabs = |d: f32| if soft > 0.0 { (d * d + soft * soft).sqrt() - soft } else { d.abs() };
        let f = |x: f32| -> f32 {
            let d = x - thr;
            let k = if d < 0.0 { kl } else { kh };
            match mode {
                // reflected about the threshold above it (continuous)
                0 => thr - gain * sabs(d.max(0.0)) + d.min(0.0),
                1 => thr + gain * sabs(d.min(0.0)) + d.max(0.0),
                // Λ: white at the threshold; V: black there
                2 => 1.0 - gain * k * sabs(d),
                _ => gain * k * sabs(d),
            }
        };
        let (r, g, b) = (i[0], i[1], i[2]);
        let o = match on {
            1 => [f(r), f(g), f(b)],
            _ => {
                let y = luma(r, g, b);
                let d = f(y) - y;
                [r + d, g + d, b + d]
            }
        };
        [r + mix * (o[0] - r), g + mix * (o[1] - g), b + mix * (o[2] - b), 0.0]
    }
}

impl Kernel for Solar {
    pxk!(3, 3);
}

fn solarize() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "solarize",
            Category::Motion,
            "Solarize (the Sabattier effect): the tone curve bent at Threshold — highlights inverted (bright parts turn dark), shadows inverted, or a Λ / V curve (both sides stretched: white / black at the threshold). Softness rounds the knee. Gain: steepness of the inverted part. On: the brightness (colours kept) or each of R, G, B (colour solarization). Mix: with the original.",
            &IN3,
            &OUT3,
            Some(0),
        ),
        ParamSet::new(vec![
            Param::float("thr", "Threshold", 0.0, 1.0, 0.5, ""),
            Param::choice("mode", "Curve", SOLAR, 0),
            Param::float("soft", "Softness", 0.0, 0.5, 0.0, ""),
            Param::float("gain", "Gain", 0.0, 4.0, 1.0, "×"),
            Param::choice("on", "On", &["Brightness (colour kept)", "R, G, B each"], 1),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
        ]),
        Solar,
    ))
}

// ---------------------------------------------------------------------------
// Colour background (matte / wash generator)
// ---------------------------------------------------------------------------

const MATTES: &[&str] = &["Solid colour", "Linear wash (two colours)", "Radial wash", "Four corners", "Hue sweep (rainbow)", "Diamond wash"];

#[derive(Clone)]
struct Matte {
    ph: Phases,
    qc: Prepped<MatteQ>,
}

/// Matte, prepared: mode, colours (1, 2 and their hue-turned versions),
/// wash sin / cos, centre, 1 / spread, steps.
#[derive(Clone, Copy)]
struct MatteQ {
    mode: usize,
    cols: [[f32; 3]; 4],
    sc: (f32, f32),
    cx: f32,
    cy: f32,
    ispread: f32,
    steps: f32,
    h1: f32,
    s1: f32,
    l1: f32,
}

impl Matte {
    fn prep(&self, p: &[f32], ph: &[f64; 4]) -> MatteQ {
        // hue cycle and spin travelled (°)
        let cyc = (ph[0] % 360.0) as f32 / 360.0;
        let ang = p[8].to_radians() + turn_rad(ph[1]);
        let cols = [hsl(p[1] / 360.0 + cyc, p[2], p[3]), hsl(p[4] / 360.0 + cyc, p[5], p[6]), hsl(p[1] / 360.0 + cyc + 0.33, p[2], p[3]), hsl(p[4] / 360.0 + cyc + 0.33, p[5], p[6])];
        MatteQ { mode: ix(p[0]), cols, sc: ang.sin_cos(), cx: p[10], cy: p[11], ispread: 1.0 / p[12].max(0.01), steps: cnt(p[13], 0.0), h1: p[1] / 360.0 + cyc, s1: p[2], l1: p[3] }
    }
    #[inline(always)]
    fn px(&self, q: &MatteQ, _i: [f32; 6], line: usize, x: usize, r: &Raster) -> [f32; 4] {
        let Some((u, v)) = pic_pos(r, line, x) else {
            return [0.0; 4];
        };
        let [c1, c2, c3, c4] = q.cols;
        let (s, c) = q.sc;
        let (x, y) = ((u - q.cx) * ASPECT, v - q.cy);
        let steps = q.steps;
        let qz = |a: f32| if steps >= 2.0 { (a.clamp(0.0, 1.0) * steps).floor().min(steps - 1.0) / (steps - 1.0) } else { a.clamp(0.0, 1.0) };
        let lerp = |a: [f32; 3], b: [f32; 3], k: f32| [a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]), a[2] + k * (b[2] - a[2])];
        let o = match q.mode {
            1 => lerp(c1, c2, qz(0.5 + (c * x + s * y) * q.ispread)),
            2 => lerp(c1, c2, qz((x * x + y * y).sqrt() * q.ispread)),
            // four corners: c1 top left, c2 bottom right, their hue-turned
            // versions at the other two
            3 => lerp(lerp(c1, c3, qz(u)), lerp(c4, c2, qz(u)), qz(v)),
            4 => hsl(q.h1 + (c * x + s * y) * q.ispread, q.s1, q.l1),
            5 => lerp(c1, c2, qz((x.abs() + y.abs()) * q.ispread)),
            _ => c1,
        };
        [o[0], o[1], o[2], 0.0]
    }
}

impl Kernel for Matte {
    pxk!(0, 3, [7, 9], cached);
}

fn matte() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "matte",
            Category::Motion,
            "Colour background (the switcher's matte / wash generator): a solid colour, a linear wash between two colours (angle, spread), a radial or diamond wash (from Centre), four corners, or a hue sweep across the picture. Colours as hue / saturation / lightness. Hue cycle turns both hues (°/s), Spin turns the wash (°/s). Steps: the wash in flat bands (0 = smooth).",
            &[],
            &OUT3,
            None,
        ),
        ParamSet::new(vec![
            Param::choice("mode", "Mode", MATTES, 1),
            Param::float("h1", "Colour 1 hue", 0.0, 360.0, 230.0, "°"),
            Param::float("s1", "Colour 1 saturation", 0.0, 1.0, 0.8, ""),
            Param::float("l1", "Colour 1 lightness", 0.0, 1.0, 0.25, ""),
            Param::float("h2", "Colour 2 hue", 0.0, 360.0, 290.0, "°"),
            Param::float("s2", "Colour 2 saturation", 0.0, 1.0, 0.8, ""),
            Param::float("l2", "Colour 2 lightness", 0.0, 1.0, 0.55, ""),
            Param::float("cyc", "Hue cycle", -360.0, 360.0, 0.0, "°/s"),
            Param::float("angle", "Angle", -180.0, 180.0, 90.0, "°"),
            Param::float("spin", "Spin", -360.0, 360.0, 0.0, "°/s"),
            Param::float("cx", "Centre X", -0.5, 1.5, 0.5, ""),
            Param::float("cy", "Centre Y", -0.5, 1.5, 0.5, ""),
            Param::log("spread", "Spread", 0.05, 4.0, 1.0, ""),
            Param::int("steps", "Steps", 0, 32, 0),
        ]),
        Matte { ph: Phases::default(), qc: Prepped::default() },
    ))
}

// ---------------------------------------------------------------------------
// Pattern wipe
// ---------------------------------------------------------------------------

/// The wipe patterns (index stored in patches: append only).
pub const PATTERNS: &[&str] = &[
    "Horizontal (left -> right)",
    "Vertical (top -> bottom)",
    "Diagonal (top left -> bottom right)",
    "Diagonal (top right -> bottom left)",
    "Barn doors (vertical split)",
    "Barn doors (horizontal split)",
    "Corner (top left)",
    "Corner (top right)",
    "Corner (bottom left)",
    "Corner (bottom right)",
    "Box (iris)",
    "Diamond",
    "Circle / ellipse",
    "Cross (+)",
    "Diagonal cross (×)",
    "Triangle",
    "Hexagon",
    "Star (5 points)",
    "Heart",
    "Clock (rotary sweep)",
    "Fan (two-sided sweep)",
    "Spiral",
    "Venetian blinds (horizontal)",
    "Venetian blinds (vertical)",
    "Checkerboard",
    "Random squares (matrix)",
    "Zigzag edge",
    "Wavy edge",
];

/// Pattern value W at aspect-true coordinates (x, y) centred on the
/// positioner (picture height = 1): 0…1, the wipe covers W < position.
/// `n` = count for blinds / squares / checker / edges / spiral.
#[inline(always)]
pub fn pattern(k: usize, x: f32, y: f32, ext: f32, n: f32) -> f32 {
    use std::f32::consts::{PI, TAU};
    let hx = ASPECT * 0.5;
    // picture fractions (0…1) from the centred coordinates
    let (u, v) = (x / ASPECT + 0.5, y + 0.5);
    let r = (x * x + y * y).sqrt();
    let th = x.atan2(-y); // 0 at 12 o'clock, clockwise
    match k {
        0 => u,
        1 => v,
        2 => 0.5 * (u + v),
        3 => 0.5 * ((1.0 - u) + v),
        4 => (x.abs() / hx).min(1.0),
        5 => (y.abs() * 2.0).min(1.0),
        6 => u.max(v),
        7 => (1.0 - u).max(v),
        8 => u.max(1.0 - v),
        9 => (1.0 - u).max(1.0 - v),
        10 => (x.abs() / hx).max(y.abs() * 2.0) / ext,
        11 => (x.abs() / hx + y.abs() * 2.0) * 0.5 / ext,
        12 => r / (ext * 0.5 * (1.0 + ASPECT * ASPECT).sqrt()),
        13 => ((x.abs() / hx).min(y.abs() * 2.0)) / ext,
        14 => (((x + y).abs()).min((x - y).abs()) / std::f32::consts::SQRT_2) / (0.48 * ext),
        15 => {
            // equilateral triangle, flat side up, point down (y is down
            // here): the farthest of three edges (at the bottom corners: 0.83)
            let a = [(0.0f32, -1.0f32), (0.866, 0.5), (-0.866, 0.5)];
            let d = a.iter().map(|(ax, ay)| ax * x + ay * y).fold(f32::MIN, f32::max);
            d / (ext * 0.83)
        }
        16 => {
            let d = [(1.0f32, 0.0f32), (0.5, 0.866), (-0.5, 0.866)].iter().map(|(ax, ay)| (ax * x + ay * y).abs()).fold(0.0, f32::max);
            d / (ext * 0.77)
        }
        17 => {
            // a 5-point star: the radius over the star's radius at that
            // angle (0.24…1), scaled so the star's inner corners reach the
            // picture's corners at 1
            let rs = 0.62 + 0.38 * (5.0 * th).cos();
            r * 0.24 / (rs * ext * 0.834)
        }
        18 => {
            // heart (polar heart curve, notch at the centre, point down):
            // r_h = 2 − 2 sin θ + sin θ·√|cos θ| / (sin θ + 1.4), y up; the
            // notch's depth limited (r_h ≥ 0.5) so the heart fills the
            // picture at 1
            let yy = -y;
            let t = yy.atan2(x);
            let (st, ct) = t.sin_cos();
            let rh = (2.0 - 2.0 * st + st * ct.abs().sqrt() / (st + 1.4)).max(0.5);
            r * 0.5 / (rh * ext * 0.834)
        }
        19 => wrap(th, TAU) / TAU,
        20 => th.abs() / PI,
        21 => {
            // a spiral: angle + radius
            let turns = n.max(1.0) * 0.25;
            ((wrap(th, TAU) / TAU) + r / ext * turns) / (1.0 + turns)
        }
        22 => (v * n.max(1.0)).fract(),
        23 => (u * n.max(1.0)).fract(),
        24 => {
            let (cx, cy) = ((u * n.max(1.0)).floor(), (v * n.max(1.0) / ASPECT).floor());
            let par = wrap(cx + cy, 2.0);
            0.5 * (par + (u * n.max(1.0)).fract())
        }
        25 => {
            let m = n.max(1.0);
            let (cx, cy) = ((u * m).floor(), (v * m / ASPECT * 1.0).floor());
            hash01(((cx as i64 as u64) << 20) ^ (cy as i64 as u64) ^ 0x5eed) as f32
        }
        26 => {
            let tri = 1.0 - 2.0 * ((v * n.max(1.0)).fract() - 0.5).abs();
            u * 0.85 + 0.15 * tri
        }
        27 => u * 0.85 + 0.075 * (1.0 + (TAU * v * n.max(1.0)).sin()),
        _ => u,
    }
}

#[derive(Clone)]
struct Wipe {
    ph: Phases,
    qc: Prepped<WipeQ>,
}

/// Wipe, prepared.
#[derive(Clone, Copy)]
struct WipeQ {
    pos: f32,
    pat: usize,
    soft: f32,
    bw: f32,
    border: [f32; 3],
    cx: f32,
    cy: f32,
    sq_aspect: f32,
    rx: f32,
    ry: f32,
    n: f32,
    rev: bool,
    sc: (f32, f32),
    ext: f32,
}

impl Wipe {
    fn prep(&self, p: &[f32], ph: &[f64; 4]) -> WipeQ {
        let (cx, cy, aspect) = (p[7], p[8], p[9].max(0.05));
        // angle + spin travelled
        let ang = p[10].to_radians() + turn_rad(ph[0]);
        // iris patterns are scaled so 1 reaches the farthest corner (moved
        // off centre, stretched or turned: more)
        let ext = (1.0 + 2.0 * (cx - 0.5).abs().max((cy - 0.5).abs())) * aspect.max(1.0 / aspect).sqrt() * (1.0 + 0.42 * (2.0 * ang).sin().abs());
        WipeQ {
            pos: p[0].clamp(0.0, 1.0),
            pat: ix(p[1]).min(PATTERNS.len() - 1),
            soft: p[2].max(0.0),
            bw: p[3].max(0.0),
            border: hsl(p[4] / 360.0, p[5], p[6]),
            cx,
            cy,
            sq_aspect: aspect.sqrt(),
            rx: cnt(p[12], 1.0),
            ry: cnt(p[13], 1.0),
            n: p[14],
            rev: p[15] >= 0.5,
            sc: ang.sin_cos(),
            ext,
        }
    }
    #[inline(always)]
    fn px(&self, q: &WipeQ, i: [f32; 6], line: usize, x: usize, r: &Raster) -> [f32; 4] {
        let (a, b) = ([i[0], i[1], i[2]], [i[3], i[4], i[5]]);
        let Some((u, v)) = pic_pos(r, line, x) else {
            // outside the picture: A
            return [a[0], a[1], a[2], 0.0];
        };
        // positioner, repeat, aspect, rotation
        let (mut x, mut y) = (u, v);
        if q.rx > 1.0 || q.ry > 1.0 {
            x = (x * q.rx).fract();
            y = (y * q.ry).fract();
        }
        let (x, y) = ((x - q.cx) * ASPECT, y - q.cy);
        let (s, c) = q.sc;
        let (xr, yr) = ((c * x + s * y) / q.sq_aspect, (-s * x + c * y) * q.sq_aspect);
        let mut w = pattern(q.pat, xr, yr, q.ext, q.n);
        if q.rev {
            w = 1.0 - w;
        }
        // the edge at e (border inside it, then B); `pos` 0 = all A, 1 = all B
        let (soft, bw) = (q.soft, q.bw);
        let e = q.pos * (1.0 + bw + soft) - soft * 0.5;
        let h = soft * 0.5;
        let k_edge = 1.0 - smooth(e - h, e + h, w);
        let inner = e - bw;
        let k_b = if bw > 0.0 { 1.0 - smooth(inner - h, inner + h, w) } else { k_edge };
        let k_bd = (k_edge - k_b).max(0.0);
        let mut o = [0.0f32; 4];
        for i in 0..3 {
            o[i] = a[i] * (1.0 - k_edge) + q.border[i] * k_bd + b[i] * k_b;
        }
        o[3] = k_edge;
        o
    }
}

impl Kernel for Wipe {
    pxk!(6, 4, [11], cached);
}

fn wipe() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "wipe",
            Category::Motion,
            "Pattern wipe (the vision mixer's wipe generator) from picture A to picture B: Position 0 = A, 1 = B (modulate it: an LFO or a ramp makes the transition). Patterns: horizontal, vertical, diagonals, barn doors, corners, box, diamond, circle / ellipse, crosses, triangle, hexagon, star, heart, clock and fan sweeps, spiral, venetian blinds, checkerboard, random squares, zigzag and wavy edges. Centre X / Y: the positioner. Aspect stretches the pattern (ellipse from the circle), Rotate / Spin turn it, Repeat X / Y multiply it across the picture, Count: blinds, squares, zigzags, spiral turns. Softness: soft edge; Border: a coloured band along the edge (width, hue, saturation, lightness). Reverse: the other direction. Out 4: the key (where B and the border are).",
            &[port("ar", "A R"), port("ag", "A G"), port("ab", "A B"), port("br", "B R"), port("bg", "B G"), port("bb", "B B")],
            &[port("r", "R"), port("g", "G"), port("b", "B"), port("key", "Key")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::float("pos", "Position", 0.0, 1.0, 0.5, ""),
            Param::choice("pat", "Pattern", PATTERNS, 12),
            Param::float("soft", "Softness", 0.0, 0.5, 0.02, ""),
            Param::float("bw", "Border width", 0.0, 0.3, 0.0, ""),
            Param::float("bh", "Border hue", 0.0, 360.0, 45.0, "°").in_group("Border"),
            Param::float("bs", "Border saturation", 0.0, 1.0, 0.9, "").in_group("Border"),
            Param::float("bl", "Border lightness", 0.0, 1.0, 0.55, "").in_group("Border"),
            Param::float("cx", "Centre X", -0.5, 1.5, 0.5, "").in_group("Positioner"),
            Param::float("cy", "Centre Y", -0.5, 1.5, 0.5, "").in_group("Positioner"),
            Param::log("aspect", "Aspect", 0.1, 10.0, 1.0, "").in_group("Positioner"),
            Param::float("rot", "Rotate", -180.0, 180.0, 0.0, "°").in_group("Positioner"),
            Param::float("spin", "Spin", -360.0, 360.0, 0.0, "°/s").in_group("Positioner"),
            Param::int("rx", "Repeat X", 1, 16, 1).in_group("Positioner"),
            Param::int("ry", "Repeat Y", 1, 16, 1).in_group("Positioner"),
            Param::float("n", "Count", 1.0, 64.0, 8.0, "").in_group("Positioner"),
            Param::toggle("rev", "Reverse", false),
        ]),
        Wipe { ph: Phases::default(), qc: Prepped::default() },
    ))
}

/// The modules of this file: (id, browser name). Category: Motion.
pub fn list() -> Vec<(&'static str, &'static str)> {
    vec![
        ("bands", "Colour by brightness bands"),
        ("fold", "Luma folding (wavefolder)"),
        ("solarize", "Solarize"),
        ("matte", "Colour background (matte)"),
        ("wipe", "Pattern wipe"),
    ]
}

/// Make a module of this file by id (None: not one of them).
pub fn make(kind: &str, _std: &Standard) -> Option<Box<dyn Module>> {
    Some(match kind {
        "bands" => bands(),
        "fold" => luma_fold(),
        "solarize" => solarize(),
        "matte" => matte(),
        "wipe" => wipe(),
        _ => return None,
    })
}

/// The browser's RGB badges (see `modules::rgb_io`): (RGB in, RGB out),
/// None for ids not of this file.
pub fn rgb_io(id: &str) -> Option<(bool, bool)> {
    match id {
        "bands" | "fold" | "solarize" | "wipe" => Some((true, true)),
        "matte" => Some((false, true)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tick(ins: &[f32], p: &[f32]) -> Tick {
        let mut t = Tick::default();
        t.ins[..ins.len()].copy_from_slice(ins);
        t.p[..p.len()].copy_from_slice(p);
        t
    }

    fn raster() -> (Standard, Raster) {
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        (std, r)
    }

    #[test]
    fn bands_step_and_fold_and_solarize() {
        let (_s, r) = raster();
        // 4 grey-step bands: brightness 0.3 → band 1 → 1/4 grey
        let mut k = Bands { ph: Phases::default(), qc: Prepped::default() };
        let mut t = tick(&[0.3, 0.3, 0.3], &[4.0, 6.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0]);
        k.sample(&mut t, &r);
        assert!((t.outs[0] - 0.25).abs() < 1e-4, "{}", t.outs[0]);
        // folding: gain 3 around 0.5: 0.9 → 1.7 → folded to 0.3
        let mut f = Fold;
        let mut t = tick(&[0.9, 0.9, 0.9], &[3.0, 0.5, 0.0, 0.0, 1.0, 1.0]);
        f.sample(&mut t, &r);
        assert!((t.outs[1] - 0.3).abs() < 1e-4, "{}", t.outs[1]);
        // solarize highlights at 0.5: 0.8 → 0.2, 0.3 stays
        let mut s = Solar;
        let mut t = tick(&[0.8, 0.3, 0.5], &[0.5, 0.0, 0.0, 1.0, 1.0, 1.0]);
        s.sample(&mut t, &r);
        assert!((t.outs[0] - 0.2).abs() < 1e-5 && (t.outs[1] - 0.3).abs() < 1e-5 && (t.outs[2] - 0.5).abs() < 1e-5, "{:?}", &t.outs[..3]);
    }

    /// Every pattern: position 0 shows A everywhere, 1 shows B everywhere,
    /// 0.5 some of each (sampled over the picture).
    #[test]
    fn wipe_patterns_cover_from_a_to_b() {
        let (_s, r) = raster();
        let mut wk = Wipe { ph: Phases::default(), qc: Prepped::default() };
        let lines: Vec<usize> = (0..r.lines).filter(|&l| r.row_of_line[l] >= 0).step_by(9).collect();
        let xs: Vec<usize> = (r.act0..r.act1).step_by(23).collect();
        for pat in 0..PATTERNS.len() {
            for (pos, want) in [(0.0f32, 0.0f32), (1.0, 1.0), (0.5, -1.0)] {
                let p = [pos, pat as f32, 0.02, 0.0, 45.0, 0.9, 0.55, 0.5, 0.5, 1.0, 0.0, 0.0, 1.0, 1.0, 8.0, 0.0];
                let mut sum = 0.0;
                let mut cnt = 0.0;
                for &l in &lines {
                    for &x in &xs {
                        let mut t = tick(&[0.0, 0.0, 0.0, 1.0, 1.0, 1.0], &p);
                        t.line = l;
                        t.x = x;
                        wk.sample(&mut t, &r);
                        sum += t.outs[3];
                        cnt += 1.0;
                    }
                }
                let m = sum / cnt;
                if want >= 0.0 {
                    assert!((m - want).abs() < 0.02, "{} at {pos}: key mean {m}", PATTERNS[pat]);
                } else {
                    assert!(m > 0.03 && m < 0.97, "{} at 0.5: key mean {m}", PATTERNS[pat]);
                }
            }
        }
    }

    #[test]
    fn matte_wash_and_blanking() {
        let (_s, r) = raster();
        let mut m = Matte { ph: Phases::default(), qc: Prepped::default() };
        let l = (0..r.lines).find(|&l| r.row_of_line[l] == 240).unwrap();
        let p = [1.0, 0.0, 1.0, 0.5, 240.0, 1.0, 0.5, 0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 0.0];
        let at = |m: &mut Matte, line: usize, x: usize| {
            let mut t = tick(&[], &p);
            t.line = line;
            t.x = x;
            m.sample(&mut t, &r);
            [t.outs[0], t.outs[1], t.outs[2]]
        };
        // angle 0: left = colour 1 (red), right = colour 2 (blue)
        let left = at(&mut m, l, r.act0 + 2);
        let right = at(&mut m, l, r.act1 - 3);
        assert!(left[0] > 0.8 && left[2] < 0.2, "{left:?}");
        assert!(right[2] > 0.8 && right[0] < 0.2, "{right:?}");
        // the vertical interval: black
        assert_eq!(at(&mut m, 2, 400), [0.0; 3]);
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    #[test]
    #[ignore]
    fn bench_lumafx() {
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let n = r.frame_len;
        let a: Vec<f32> = (0..n).map(|i| (i % 97) as f32 / 97.0).collect();
        let ins: Vec<&[f32]> = vec![&a, &a, &a];
        let mut o0 = vec![0.0f32; n];
        let mut o1 = vec![0.0f32; n];
        let mut o2 = vec![0.0f32; n];
        let p = [3.0, 0.5, 0.0, 0.0, 0.0, 1.0];
        let mut run = |name: &str, k: &mut dyn FnMut(&Blk, &mut Vec<&mut [f32]>)| {
            let t0 = std::time::Instant::now();
            for _ in 0..10 {
                let b = Blk::new(&r, 0, 0);
                let mut o: Vec<&mut [f32]> = vec![&mut o0, &mut o1, &mut o2];
                k(&b, &mut o);
            }
            eprintln!("{name}: {:.2} ms/frame", t0.elapsed().as_secs_f64() * 1e3 / 10.0);
        };
        let mut f = Fold;
        run("fold", &mut |b, o| f.block(b, &[true; 3], &ins, &p, o));
        let mut s = Solar;
        run("solar", &mut |b, o| s.block(b, &[true; 3], &ins, &[0.5, 0.0, 0.0, 1.0, 1.0, 1.0], o));
        // sample() alone
        run("solar sample", &mut |_b, o| {
            let mut t = Tick::default();
            t.p[..6].copy_from_slice(&[0.5, 0.0, 0.0, 1.0, 1.0, 1.0]);
            let mut s = Solar;
            for j in 0..o[0].len() {
                t.ins[0] = ins[0][j];
                t.ins[1] = ins[1][j];
                t.ins[2] = ins[2][j];
                s.sample(&mut t, &r);
                o[0][j] = t.outs[0];
            }
        });
        // the solarize curve inline (parameters hoisted)
        run("solar inline", &mut |_b, o| {
            let (thr, gain) = (0.5f32, 1.0f32);
            for j in 0..o[0].len() {
                for c in 0..3 {
                    let x = ins[c][j];
                    let d = x - thr;
                    let v = thr - gain * d.max(0.0).abs() + d.min(0.0);
                    o[c][j] = v;
                }
            }
        });
        // the bare loop: copying through a Tick, no work
        run("copy", &mut |b, o| {
            let mut t = Tick::default();
            b.each(o[0].len(), |j, line, x| {
                t.ins[0] = ins[0][j];
                t.line = line;
                t.x = x;
                t.outs[0] = t.ins[0] * 2.0;
                o[0][j] = t.outs[0];
            });
        });
    }
}
