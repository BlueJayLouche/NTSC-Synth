//! Mixers: 4-channel mixer, blend (A/B with modes), VCA / ring modulator,
//! keyers (mono and RGB).

use super::{desc, Blk, Kernel, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};

#[derive(Clone)]
struct Mixer;

impl Kernel for Mixer {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let s = t.p[0] * t.ins[0] + t.p[1] * t.ins[1] + t.p[2] * t.ins[2] + t.p[3] * t.ins[3];
        t.outs[0] = t.p[4] * s + t.p[5];
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (a, b, c, d) = (i[0], i[1], i[2], i[3]);
        for (j, y) in o[0].iter_mut().enumerate() {
            let s = p[0] * a[j] + p[1] * b[j] + p[2] * c[j] + p[3] * d[j];
            *y = p[4] * s + p[5];
        }
    }
}

pub fn mixer() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "mixer",
            Category::Mix,
            "Four inputs with level controls (negative = inverted), master level and offset. Patch an output back into an input for feedback.",
            &[port("in1", "In 1"), port("in2", "In 2"), port("in3", "In 3"), port("in4", "In 4")],
            &[port("out", "Out")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::float("l1", "Level 1", -2.0, 2.0, 0.5, ""),
            Param::float("l2", "Level 2", -2.0, 2.0, 0.5, ""),
            Param::float("l3", "Level 3", -2.0, 2.0, 0.5, ""),
            Param::float("l4", "Level 4", -2.0, 2.0, 0.5, ""),
            Param::float("master", "Master", 0.0, 2.0, 1.0, ""),
            Param::float("offset", "Offset", -1.0, 1.0, 0.0, "V"),
        ]),
        Mixer,
    ))
}

pub const BLEND_MODES: &[&str] = &["Crossfade", "Add", "Subtract", "Multiply", "Difference", "Screen", "Lighten (max)", "Darken (min)", "Overlay"];

#[inline(always)]
pub fn blend_op(mode: usize, a: f32, b: f32) -> f32 {
    match mode {
        1 => a + b,
        2 => a - b,
        3 => a * b,
        4 => (a - b).abs(),
        5 => 1.0 - (1.0 - a) * (1.0 - b),
        6 => a.max(b),
        7 => a.min(b),
        8 => {
            if a < 0.5 {
                2.0 * a * b
            } else {
                1.0 - 2.0 * (1.0 - a) * (1.0 - b)
            }
        }
        _ => b,
    }
}

#[derive(Clone)]
struct Blend;

impl Kernel for Blend {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let (a, b) = (t.ins[0], t.ins[1]);
        let mode = t.p[0].round() as usize;
        // the fade input adds to the amount knob
        let k = (t.p[1] + if t.has_in[2] { t.ins[2] } else { 0.0 }).clamp(0.0, 1.0);
        let y = blend_op(mode, a, b);
        t.outs[0] = a + k * (y - a);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let mode = p[0].round() as usize;
        let (a, b, f) = (i[0], i[1], i[2]);
        // one loop per mode (the match is hoisted out of the loop)
        macro_rules! go {
            ($m:expr) => {
                if h[2] {
                    for (j, y) in o[0].iter_mut().enumerate() {
                        let k = (p[1] + f[j]).clamp(0.0, 1.0);
                        *y = a[j] + k * (blend_op($m, a[j], b[j]) - a[j]);
                    }
                } else {
                    let k = (p[1] + 0.0).clamp(0.0, 1.0);
                    for (j, y) in o[0].iter_mut().enumerate() {
                        *y = a[j] + k * (blend_op($m, a[j], b[j]) - a[j]);
                    }
                }
            };
        }
        match mode {
            0 => go!(0),
            1 => go!(1),
            2 => go!(2),
            3 => go!(3),
            4 => go!(4),
            5 => go!(5),
            6 => go!(6),
            7 => go!(7),
            8 => go!(8),
            m => go!(m),
        }
    }
}

pub fn blend() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "blend",
            Category::Mix,
            "A/B blend: crossfade or a blend mode applied by Amount (0 = A, 1 = full effect). The Fade input adds to Amount (a video-rate wipe / key).",
            &[port("a", "A"), port("b", "B"), port("fade", "Fade")],
            &[port("out", "Out")],
            Some(0),
        ),
        ParamSet::new(vec![Param::choice("mode", "Mode", BLEND_MODES, 0), Param::float("amount", "Amount", 0.0, 1.0, 0.5, "")]),
        Blend,
    ))
}

#[derive(Clone)]
struct Vca;

impl Kernel for Vca {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let cv = if t.has_in[1] { t.ins[1] } else { 1.0 };
        t.outs[0] = t.ins[0] * (t.p[1] + t.p[0] * cv);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (x, cv) = (i[0], i[1]);
        if h[1] {
            for (j, y) in o[0].iter_mut().enumerate() {
                *y = x[j] * (p[1] + p[0] * cv[j]);
            }
        } else {
            let g = p[1] + p[0] * 1.0;
            for (j, y) in o[0].iter_mut().enumerate() {
                *y = x[j] * g;
            }
        }
    }
}

pub fn vca() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "vca",
            Category::Mix,
            "Voltage-controlled amplifier: out = in × (bias + gain × cv). Bias 0 = ring modulator (four-quadrant multiplier).",
            &[port("in", "In"), port("cv", "CV")],
            &[port("out", "Out")],
            Some(0),
        ),
        ParamSet::new(vec![Param::float("gain", "Gain", -2.0, 2.0, 1.0, ""), Param::float("bias", "Bias", -1.0, 1.0, 0.0, "")]),
        Vca,
    ))
}

/// Key amount 0…1 from a key signal.
#[inline(always)]
fn key_amount(k: f32, thr: f32, soft: f32, inv: bool) -> f32 {
    let a = ((k - thr) / soft.max(1e-4) + 0.5).clamp(0.0, 1.0);
    if inv {
        1.0 - a
    } else {
        a
    }
}

#[derive(Clone)]
struct Keyer;

impl Kernel for Keyer {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let k = if t.has_in[2] { t.ins[2] } else { t.ins[0] };
        let a = key_amount(k, t.p[0], t.p[1], t.p[2] >= 0.5);
        t.outs[0] = t.ins[1] + a * (t.ins[0] - t.ins[1]);
        t.outs[1] = a;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (fg, bg) = (i[0], i[1]);
        let key = if h[2] { i[2] } else { i[0] };
        let inv = p[2] >= 0.5;
        let (o0, o1) = o.split_at_mut(1);
        for j in 0..fg.len() {
            let a = key_amount(key[j], p[0], p[1], inv);
            o0[0][j] = bg[j] + a * (fg[j] - bg[j]);
            o1[0][j] = a;
        }
    }
}

pub fn keyer() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "keyer",
            Category::Mix,
            "Keys the foreground over the background where the key signal is above the threshold (no key patched: the foreground keys itself — luma key). Also outputs the key (0…1).",
            &[port("fg", "Foreground"), port("bg", "Background"), port("key", "Key")],
            &[port("out", "Out"), port("key", "Key out")],
            Some(1),
        ),
        ParamSet::new(vec![
            Param::float("thr", "Threshold", -0.5, 1.5, 0.5, "V"),
            Param::float("soft", "Softness", 0.001, 1.0, 0.05, "V"),
            Param::toggle("inv", "Invert", false),
        ]),
        Keyer,
    ))
}

#[derive(Clone)]
struct KeyerRgb;

impl Kernel for KeyerRgb {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let k = if t.has_in[6] { t.ins[6] } else { 0.299 * t.ins[0] + 0.587 * t.ins[1] + 0.114 * t.ins[2] };
        let a = key_amount(k, t.p[0], t.p[1], t.p[2] >= 0.5);
        for c in 0..3 {
            t.outs[c] = t.ins[3 + c] + a * (t.ins[c] - t.ins[3 + c]);
        }
        t.outs[3] = a;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let inv = p[2] >= 0.5;
        let [o0, o1, o2, o3] = o else { return };
        for j in 0..i[0].len() {
            let k = if h[6] { i[6][j] } else { 0.299 * i[0][j] + 0.587 * i[1][j] + 0.114 * i[2][j] };
            let a = key_amount(k, p[0], p[1], inv);
            o0[j] = i[3][j] + a * (i[0][j] - i[3][j]);
            o1[j] = i[4][j] + a * (i[1][j] - i[4][j]);
            o2[j] = i[5][j] + a * (i[2][j] - i[5][j]);
            o3[j] = a;
        }
    }
}

pub fn keyer_rgb() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "keyer_rgb",
            Category::Mix,
            "RGB keyer: foreground R, G, B over background R, G, B where the key is above the threshold (no key patched: the foreground's luma).",
            &[
                port("fr", "FG R"),
                port("fg", "FG G"),
                port("fb", "FG B"),
                port("br", "BG R"),
                port("bg", "BG G"),
                port("bb", "BG B"),
                port("key", "Key"),
            ],
            &[port("r", "R"), port("g", "G"), port("b", "B"), port("key", "Key out")],
            Some(3),
        ),
        ParamSet::new(vec![
            Param::float("thr", "Threshold", -0.5, 1.5, 0.5, "V"),
            Param::float("soft", "Softness", 0.001, 1.0, 0.05, "V"),
            Param::toggle("inv", "Invert", false),
        ]),
        KeyerRgb,
    ))
}
