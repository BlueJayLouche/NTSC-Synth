//! Colour modules: colorizer, RGB colorizer, cosine palettes, HSV ↔ RGB,
//! RGB levels.

use super::{desc, Blk, Kernel, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};

/// HSV (h in cycles, s, v) -> RGB.
#[inline(always)]
pub fn hsv(h: f32, s: f32, v: f32) -> (f32, f32, f32) {
    let mut h = (h - h.floor()) * 6.0;
    // a tiny negative hue gives h - floor(h) = 1.0 exactly in f32: that is hue 0
    if h >= 6.0 {
        h = 0.0;
    }
    let i = h.floor();
    let f = h - i;
    let p = v * (1.0 - s);
    let q = v * (1.0 - s * f);
    let t = v * (1.0 - s * (1.0 - f));
    // (v0.8.159) the sector's colour by selects instead of a 6-way branch (the loops calling
    // this can then vectorise): each channel picks among v, p, q, t — computed as before — the
    // value the sector's arm picked (sector 0: v t p, 1: q v p, 2: p v t, 3: p q v, 4: t p v,
    // else v p q; a NaN hue is sector 0, `as i32` as before)
    let k = i as i32;
    let r = if k == 1 {
        q
    } else if k == 2 || k == 3 {
        p
    } else if k == 4 {
        t
    } else {
        v
    };
    let g = if k == 0 {
        t
    } else if k == 1 || k == 2 {
        v
    } else if k == 3 {
        q
    } else {
        p
    };
    let b = if k == 0 || k == 1 {
        p
    } else if k == 2 {
        t
    } else if k == 3 || k == 4 {
        v
    } else {
        q
    };
    (r, g, b)
}

#[derive(Clone)]
struct Colorizer;

#[inline(always)]
fn colorize(x: f32, hue: f32, spread: f32, sat: f32, bright: f32, mode: usize) -> (f32, f32, f32) {
    let v = match mode {
        0 => bright,
        1 => bright * x.clamp(0.0, 1.0),
        _ => bright * (1.0 - x.clamp(0.0, 1.0)),
    };
    hsv(hue + spread * x, sat.clamp(0.0, 1.0), v)
}

impl Kernel for Colorizer {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let (r, g, b) = colorize(t.ins[0], t.p[0], t.p[1], t.p[2], t.p[3], t.p[4].round() as usize);
        t.outs[0] = r;
        t.outs[1] = g;
        t.outs[2] = b;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let mode = p[4].round() as usize;
        let [o0, o1, o2] = o else { return };
        // ((v0.8.159) input and outputs zipped: no index checks — the same samples)
        for (((&x, r), g), b) in i[0].iter().zip(o0.iter_mut()).zip(o1.iter_mut()).zip(o2.iter_mut()) {
            (*r, *g, *b) = colorize(x, p[0], p[1], p[2], p[3], mode);
        }
    }
}

pub fn colorizer() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "colorizer",
            Category::Color,
            "Turns one signal into colour: the input moves around the hue circle (spread = hue cycles per volt) starting at the picked colour (on the field: across = hue, up = towards white, down = towards black; or the knobs). Brightness can be constant or follow the input.",
            &[port("in", "In")],
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::float("hue", "Hue", 0.0, 1.0, 0.0, ""),
            Param::float("spread", "Spread", -4.0, 4.0, 1.0, "cyc/V"),
            Param::float("sat", "Saturation", 0.0, 1.0, 1.0, ""),
            Param::float("bright", "Brightness", 0.0, 2.0, 1.0, ""),
            Param::choice("vmode", "Brightness from", &["Constant", "Input", "Inverted input"], 0),
        ]),
        Colorizer,
    ))
}

/// RGB colorizer: colours an RGB picture, RGB out.
#[derive(Clone)]
struct RgbColorizer;

/// One pixel of the RGB colorizer (parameter order of `rgb_colorizer()`).
#[inline(always)]
fn rgb_colorize(r: f32, g: f32, b: f32, p: &[f32]) -> (f32, f32, f32) {
    rgb_colorize_in(p[0].round() as usize, r, g, b, p)
}

/// (v0.8.159) `rgb_colorize` with its mode given (`p[0].round() as usize`, as it took it): the
/// block calls it with the mode a constant per loop (see `RgbColorizer::block`).
#[inline(always)]
fn rgb_colorize_in(mode: usize, r: f32, g: f32, b: f32, p: &[f32]) -> (f32, f32, f32) {
    let (hue, sat, bright, spread, mix, vmode) = (p[1] * (1.0 / 360.0), p[2].clamp(0.0, 1.0), p[3], p[4], p[5], p[6].round() as usize);
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    let v = if vmode == 0 { bright * y.clamp(0.0, 1.0) } else { bright };
    let (cr, cg, cb) = match mode {
        // brightness → around the colour circle from the picked colour
        0 => hsv(hue + spread * y, sat, v),
        // the picked colour at the picture's brightness
        1 => hsv(hue, sat, v),
        // the picture's own colours: hue turned, saturation and brightness scaled
        _ => {
            let [h, s0, v0, _] = rgb_to_hsv(r, g, b);
            hsv(h + hue, s0 * sat, v0 * bright)
        }
    };
    (r + mix * (cr - r), g + mix * (cg - g), b + mix * (cb - b))
}

impl Kernel for RgbColorizer {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let (r, g, b) = rgb_colorize(t.ins[0], t.ins[1], t.ins[2], &t.p);
        t.outs[0] = r;
        t.outs[1] = g;
        t.outs[2] = b;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let [o0, o1, o2] = o else { return };
        // (v0.8.159) inputs and outputs zipped (no index checks), the loop made once per mode
        // with the mode a constant in it (`run` always inlined: Gradient and Tint without the
        // Hue shift's branch, so their loops vectorise) — each pixel's arithmetic the same
        #[inline(always)]
        fn run(mode: usize, i: &[&[f32]], p: &[f32], o0: &mut [f32], o1: &mut [f32], o2: &mut [f32]) {
            let ins = i[0].iter().zip(i[1]).zip(i[2]);
            for (((&r, &g), &b), ((or, og), ob)) in ins.zip(o0.iter_mut().zip(o1.iter_mut()).zip(o2.iter_mut())) {
                (*or, *og, *ob) = rgb_colorize_in(mode, r, g, b, p);
            }
        }
        match p[0].round() as usize {
            0 => run(0, i, p, o0, o1, o2),
            1 => run(1, i, p, o0, o1, o2),
            m => run(m, i, p, o0, o1, o2),
        }
    }
}

pub fn rgb_colorizer() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "rgb_colorizer",
            Category::Color,
            "Colours an RGB picture, RGB out. Pick the colour on the field (across: hue; up: towards white; down: towards black) or with the knobs. Gradient: the picture's brightness moves around the colour circle from the picked colour (Spread = turns per volt). Tint: the picked colour at the picture's brightness. Hue shift: the picture's own colours with the hue turned and saturation / brightness scaled. Mix blends with the input.",
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::choice("mode", "Mode", &["Gradient", "Tint", "Hue shift"], 0),
            Param::float("hue", "Hue", 0.0, 360.0, 0.0, "°"),
            Param::float("sat", "Saturation", 0.0, 1.0, 1.0, ""),
            Param::float("bright", "Brightness", 0.0, 2.0, 1.0, ""),
            Param::float("spread", "Spread", -4.0, 4.0, 1.0, "cyc/V"),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
            Param::choice("vmode", "Brightness from", &["Input", "Constant"], 0),
        ]),
        RgbColorizer,
    ))
}

// ---------------------------------------------------------------------------
// Cosine palettes
// ---------------------------------------------------------------------------

/// Cosine palettes (Iñigo Quílez): colour(t) = a + b·cos(2π(c·t + d)) per
/// R, G, B — the seven classic sets (a, b, c, d; each R, G, B).
pub const COS_PRESETS: &[[[f32; 3]; 4]] = &[
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 1.0], [0.00, 0.33, 0.67]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 1.0], [0.00, 0.10, 0.20]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 1.0], [0.30, 0.20, 0.20]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 0.5], [0.80, 0.90, 0.30]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 0.7, 0.4], [0.00, 0.15, 0.20]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [2.0, 1.0, 0.0], [0.50, 0.20, 0.25]],
    [[0.8, 0.5, 0.4], [0.2, 0.4, 0.2], [2.0, 1.0, 1.0], [0.00, 0.25, 0.25]],
];

/// Coefficient keys of the cosine palette (a, b, c, d × R, G, B).
pub const COS_KEYS: [&str; 12] = ["ar", "ag", "ab", "br", "bg", "bb", "cr", "cg", "cb", "dr", "dg", "db"];

/// Colour of the cosine palette `k` (a, b, c, d in `k[0..12]`) at t.
#[inline(always)]
pub fn cos_palette(k: &[f32], t: f32) -> (f32, f32, f32) {
    let ch = |i: usize| k[i] + k[3 + i] * crate::stages::filt::cos2pi(k[6 + i] * t + k[9 + i]);
    (ch(0), ch(1), ch(2))
}

#[derive(Clone)]
struct CosPal;

/// Palette position: phase, + the picture's brightness (input patched),
/// + the position across the picture (Grad).
#[inline(always)]
fn cos_t(p: &[f32], has: bool, r: f32, g: f32, b: f32, xpos: f32) -> f32 {
    let mut t = p[14];
    if has {
        t += 0.299 * r + 0.587 * g + 0.114 * b;
    }
    if p[13] >= 0.5 {
        t += xpos;
    }
    t
}

impl Kernel for CosPal {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let has = t.has_in[0] || t.has_in[1] || t.has_in[2];
        let tt = cos_t(&t.p, has, t.ins[0], t.ins[1], t.ins[2], r.x_of(t.x));
        let (cr, cg, cb) = cos_palette(&t.p[1..13], tt);
        t.outs[0] = cr;
        t.outs[1] = cg;
        t.outs[2] = cb;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let has = h[0] || h[1] || h[2];
        let [o0, o1, o2] = o else { return };
        // (v0.8.159) by line segments (from the block's x, `b.lx`): each segment's inputs,
        // outputs and its stretch of the raster's `x_tab` (what `x_of` reads for x < spl)
        // zipped — no per-sample position step, no index checks. The same samples, each with
        // its own x position, in the same order.
        let (spl, n) = (b.r.spl, o0.len());
        let mut x0 = b.lx.1;
        let mut j = 0;
        while j < n {
            let len = (spl - x0).min(n - j);
            let e = j + len;
            let ins = i[0][j..e].iter().zip(&i[1][j..e]).zip(&i[2][j..e]).zip(&b.r.x_tab[x0..x0 + len]);
            let outs = o0[j..e].iter_mut().zip(o1[j..e].iter_mut()).zip(o2[j..e].iter_mut());
            for ((((&r, &g), &bb), &xp), ((or, og), ob)) in ins.zip(outs) {
                let tt = cos_t(p, has, r, g, bb, xp);
                (*or, *og, *ob) = cos_palette(&p[1..13], tt);
            }
            j = e;
            // (a segment ends at its line's end, or the block's)
            x0 = 0;
        }
    }
}

pub fn cos_palettes() -> Box<dyn Module> {
    let mut ps = vec![Param::choice("preset", "Palette", &["Palette 1", "Palette 2", "Palette 3", "Palette 4", "Palette 5", "Palette 6", "Palette 7"], 0)];
    let names = ["a", "b", "c", "d"];
    let rgb = ["R", "G", "B"];
    for (i, k) in COS_KEYS.iter().enumerate() {
        let label: &'static str = Box::leak(format!("{} {}", names[i / 3], rgb[i % 3]).into_boxed_str());
        let (lo, hi) = if i / 3 == 2 { (-4.0, 4.0) } else { (-2.0, 2.0) };
        ps.push(Param::float(k, label, lo, hi, COS_PRESETS[0][i / 3][i % 3], ""));
    }
    ps.push(Param::toggle("grad", "Grad (across the picture)", false));
    ps.push(Param::float("phase", "Phase", -1.0, 1.0, 0.0, ""));
    Box::new(Simple::new(
        desc(
            "cospal",
            Category::Color,
            "Cosine palettes (as Vsynth's COS PALETTES; Iñigo Quílez's a + b·cos(2π(c·t + d))): colours an RGB picture by its brightness (t = luma + phase), or, with nothing patched, makes a solid colour (t = phase). Grad adds the position across the picture (a gradient). Palette loads one of seven sets into the twelve coefficients, which can then be edited; <-/-> step through them.",
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            Some(0),
        ),
        ParamSet::new(ps),
        CosPal,
    ))
}

#[derive(Clone)]
struct Hsv2Rgb;

impl Kernel for Hsv2Rgb {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let s = if t.has_in[1] { t.ins[1] } else { t.p[0] };
        let v = if t.has_in[2] { t.ins[2] } else { t.p[1] };
        let (r, g, b) = hsv(t.ins[0] + t.p[2], s.clamp(0.0, 1.0), v);
        t.outs[0] = r;
        t.outs[1] = g;
        t.outs[2] = b;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let [o0, o1, o2] = o else { return };
        // ((v0.8.159) inputs and outputs zipped: no index checks — the same samples)
        let ins = i[0].iter().zip(i[1]).zip(i[2]);
        for (((&hh, &si), &vi), ((or, og), ob)) in ins.zip(o0.iter_mut().zip(o1.iter_mut()).zip(o2.iter_mut())) {
            let s = if h[1] { si } else { p[0] };
            let v = if h[2] { vi } else { p[1] };
            (*or, *og, *ob) = hsv(hh + p[2], s.clamp(0.0, 1.0), v);
        }
    }
}

pub fn hsv2rgb() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "hsv2rgb",
            Category::Color,
            "Hue (1 V = one turn of the colour circle), saturation and value signals -> R, G, B. Unpatched S / V use the knobs.",
            &[port("h", "Hue"), port("s", "Sat"), port("v", "Value")],
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::float("s", "Saturation", 0.0, 1.0, 1.0, ""),
            Param::float("v", "Value", 0.0, 2.0, 1.0, ""),
            Param::float("hue", "Hue shift", 0.0, 1.0, 0.0, ""),
        ]),
        Hsv2Rgb,
    ))
}

#[derive(Clone)]
struct Rgb2Hsv;

#[inline(always)]
fn rgb_to_hsv(r: f32, g: f32, b: f32) -> [f32; 4] {
    let mx = r.max(g).max(b);
    let mn = r.min(g).min(b);
    let d = mx - mn;
    let h = if d <= 1e-9 {
        0.0
    } else if mx == r {
        ((g - b) / d).rem_euclid(6.0) / 6.0
    } else if mx == g {
        ((b - r) / d + 2.0) / 6.0
    } else {
        ((r - g) / d + 4.0) / 6.0
    };
    [h, if mx > 1e-9 { d / mx } else { 0.0 }, mx, 0.299 * r + 0.587 * g + 0.114 * b]
}

impl Kernel for Rgb2Hsv {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let o = rgb_to_hsv(t.ins[0], t.ins[1], t.ins[2]);
        t.outs[..4].copy_from_slice(&o);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], _p: &[f32], o: &mut [&mut [f32]]) {
        for j in 0..i[0].len() {
            let v = rgb_to_hsv(i[0][j], i[1][j], i[2][j]);
            for (k, out) in o.iter_mut().enumerate().take(4) {
                out[j] = v[k];
            }
        }
    }
}

pub fn rgb2hsv() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "rgb2hsv",
            Category::Color,
            "R, G, B -> hue (0…1), saturation, value and luma (Rec.601).",
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            &[port("h", "Hue"), port("s", "Sat"), port("v", "Value"), port("y", "Luma")],
            Some(0),
        ),
        ParamSet::new(vec![]),
        Rgb2Hsv,
    ))
}

#[derive(Clone)]
struct RgbLevels;

impl Kernel for RgbLevels {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let m = t.p[6];
        for c in 0..3 {
            t.outs[c] = m * (t.p[c] * t.ins[c] + t.p[3 + c]);
        }
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let m = p[6];
        for (c, out) in o.iter_mut().enumerate().take(3) {
            let (g, off, x) = (p[c], p[3 + c], i[c]);
            for (j, y) in out.iter_mut().enumerate() {
                *y = m * (g * x[j] + off);
            }
        }
    }
}

pub fn rgb_levels() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "rgb_levels",
            Category::Color,
            "Gain and offset per channel (negative gain inverts a channel), then a master level.",
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::float("gr", "R gain", -2.0, 2.0, 1.0, ""),
            Param::float("gg", "G gain", -2.0, 2.0, 1.0, ""),
            Param::float("gb", "B gain", -2.0, 2.0, 1.0, ""),
            Param::float("or", "R offset", -1.0, 1.0, 0.0, ""),
            Param::float("og", "G offset", -1.0, 1.0, 0.0, ""),
            Param::float("ob", "B offset", -1.0, 1.0, 0.0, ""),
            Param::float("master", "Master", 0.0, 2.0, 1.0, ""),
        ]),
        RgbLevels,
    ))
}
