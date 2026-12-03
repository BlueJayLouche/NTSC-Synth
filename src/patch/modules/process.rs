//! Per-sample processors: shaper (wavefolder / quantiser…), filter,
//! sample & hold, delay, math (A op B).

use super::{desc, Blk, Kernel, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;

// ---------------------------------------------------------------------------
// Shaper
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Shaper;

impl Kernel for Shaper {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let p = &t.p;
        let (f, pre, poff, amt, post, oo) = (p[0].round() as usize, p[1], p[2], p[3], p[4], p[5]);
        let x = pre * t.ins[0] + poff;
        t.outs[0] = post * shape_fn(f, x, amt) + oo;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (f, pre, poff, amt, post, oo) = (p[0].round() as usize, p[1], p[2], p[3], p[4], p[5]);
        let x = i[0];
        // one loop per function (the match folds away inside each)
        macro_rules! go {
            ($f:expr) => {
                for (j, y) in o[0].iter_mut().enumerate() {
                    *y = post * shape_fn($f, pre * x[j] + poff, amt) + oo;
                }
            };
        }
        match f {
            0 => go!(0),
            1 => go!(1),
            2 => go!(2),
            3 => go!(3),
            4 => go!(4),
            5 => go!(5),
            6 => go!(6),
            7 => go!(7),
            8 => go!(8),
            9 => go!(9),
            f => go!(f),
        }
    }
}

/// The shaper's transfer function `f` at x (amount = its setting).
#[inline(always)]
fn shape_fn(f: usize, x: f32, amt: f32) -> f32 {
    match f {
        1 => 1.0 - x,
        2 => x.abs(),
        3 => {
            // triangle wavefolder into 0…1
            let z = x * (1.0 + amt * 7.0) * 0.5;
            1.0 - ((z - z.floor()) * 2.0 - 1.0).abs()
        }
        4 => {
            let steps = 2.0 + (amt * 30.0).round();
            (x * steps).floor() / (steps - 1.0)
        }
        5 => {
            if x > amt {
                1.0
            } else {
                0.0
            }
        }
        6 => x.clamp(0.0, 1.0),
        7 => 0.5 - 0.5 * (std::f32::consts::PI * x * (1.0 + amt * 7.0)).cos(),
        8 => x.max(0.0).powf(2f32.powf((amt - 0.5) * 4.0)),
        9 => x - x.floor(),
        _ => x,
    }
}

pub fn shaper() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "shaper",
            Category::Process,
            "x = in × gain + offset, then a function (amount = its setting: fold depth, quantiser steps, threshold, gamma…), then output gain and offset.",
            &[port("in", "In")],
            &[port("out", "Out")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::choice(
                "func",
                "Function",
                &["Linear", "Invert (1 − x)", "Rectify |x|", "Wavefolder", "Quantise (posterise)", "Threshold", "Clip 0…1", "Sine shaper", "Gamma", "Wrap (fract)"],
                0,
            ),
            Param::float("gain", "Input gain", -4.0, 4.0, 1.0, ""),
            Param::float("off", "Input offset", -1.0, 1.0, 0.0, "V"),
            Param::float("amount", "Amount", 0.0, 1.0, 0.5, ""),
            Param::float("post", "Output gain", -2.0, 2.0, 1.0, ""),
            Param::float("ooff", "Output offset", -1.0, 1.0, 0.0, "V"),
        ]),
        Shaper,
    ))
}

// ---------------------------------------------------------------------------
// Filter (state-variable, 12 dB/oct)
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Filter {
    fs: f64,
    ic1: f32,
    ic2: f32,
    key: (f32, f32),
    a: [f32; 4],
    prev: f32,
}

impl Filter {
    /// Coefficients for (fc, res), recomputed only when they change.
    #[inline(always)]
    fn coeffs(&mut self, fc: f32, res: f32) {
        if (fc, res) != self.key {
            self.key = (fc, res);
            let g = (std::f64::consts::PI * (fc as f64 / self.fs).min(0.49)).tan() as f32;
            let k = 2.0 - 2.0 * res.clamp(0.0, 0.995);
            let a1 = 1.0 / (1.0 + g * (g + k));
            self.a = [a1, g * a1, g * g * a1, k];
        }
    }
    /// One sample -> (lp, bp, hp, edge).
    #[inline(always)]
    fn step(&mut self, v0: f32, eg: f32) -> [f32; 4] {
        let [a1, a2, a3, k] = self.a;
        let v3 = v0 - self.ic2;
        let v1 = a1 * self.ic1 + a2 * v3;
        let v2 = self.ic2 + a2 * self.ic1 + a3 * v3;
        self.ic1 = 2.0 * v1 - self.ic1;
        self.ic2 = 2.0 * v2 - self.ic2;
        let e = eg * (v0 - self.prev);
        self.prev = v0;
        [v2, v1, v0 - k * v1 - v2, e]
    }
}

impl Kernel for Filter {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        if self.fs != std.fs {
            // another standard: the coefficients are for the old sample rate
            self.fs = std.fs;
            self.key = (f32::NAN, 0.0);
        }
        // a non-finite input must not stay in the integrators
        if !self.ic1.is_finite() || !self.ic2.is_finite() || !self.prev.is_finite() {
            self.ic1 = 0.0;
            self.ic2 = 0.0;
            self.prev = 0.0;
        }
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        self.coeffs(t.p[0], t.p[1]);
        let o = self.step(t.ins[0], t.p[2]);
        t.outs[..4].copy_from_slice(&o);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        self.coeffs(p[0], p[1]);
        let [o0, o1, o2, o3] = o else { return };
        for (j, &x) in i[0].iter().enumerate() {
            let v = self.step(x, p[2]);
            o0[j] = v[0];
            o1[j] = v[1];
            o2[j] = v[2];
            o3[j] = v[3];
        }
    }
    fn reset(&mut self, std: &Standard) {
        self.fs = std.fs;
        self.key = (f32::NAN, 0.0);
        self.ic1 = 0.0;
        self.ic2 = 0.0;
        self.prev = 0.0;
    }
}

pub fn filter() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "filter",
            Category::Process,
            "Resonant state-variable filter running along the scan line: low-pass smears / softens, high-pass and band-pass outline, resonance rings. Edge = difference between successive samples × gain.",
            &[port("in", "In")],
            &[port("lp", "Low-pass"), port("bp", "Band-pass"), port("hp", "High-pass"), port("edge", "Edge")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::log("fc", "Cut-off", 5.0e3, 7.0e6, 1.0e6, "Hz"),
            Param::float("res", "Resonance", 0.0, 0.99, 0.2, ""),
            Param::float("edge", "Edge gain", 0.0, 20.0, 4.0, ""),
        ]),
        Filter { fs: 14.3e6, ic1: 0.0, ic2: 0.0, key: (f32::NAN, 0.0), a: [0.0; 4], prev: 0.0 },
    ))
}

// ---------------------------------------------------------------------------
// Sample & hold
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct SampleHold {
    held: f32,
    clk_prev: f32,
    line_buf: Vec<f32>,
}

impl SampleHold {
    /// One sample. `clk` = the clock input (0 when unpatched).
    #[allow(clippy::too_many_arguments)]
    #[inline(always)]
    fn step(&mut self, r: &Raster, line: usize, xp: usize, x: f32, clk: f32, hx: f32, hy: usize, mode: usize) -> f32 {
        // horizontal hold
        let take = if mode == 1 {
            let c = clk;
            let edge = self.clk_prev < 0.5 && c >= 0.5;
            self.clk_prev = c;
            edge
        } else {
            let k = xp as f32 - r.act0 as f32;
            k <= 0.0 || (k / hx).floor() != ((k - 1.0) / hx).floor()
        };
        if take {
            self.held = x;
        }
        // vertical hold: the first line of each block of `hy` lines (per field)
        let lf = r.line_in_field[line];
        if hy > 1 {
            if lf % hy == 0 {
                self.line_buf[xp] = self.held;
                self.held
            } else {
                self.line_buf[xp]
            }
        } else {
            self.held
        }
    }
}

impl Kernel for SampleHold {
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let (hx, hy, mode) = (t.p[0].max(1.0), t.p[1].max(1.0).round() as usize, t.p[2].round() as usize);
        if self.line_buf.len() != r.spl {
            self.line_buf = vec![0.0; r.spl];
        }
        t.outs[0] = self.step(r, t.line, t.x, t.ins[0], t.ins[1], hx, hy, mode);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (hx, hy, mode) = (p[0].max(1.0), p[1].max(1.0).round() as usize, p[2].round() as usize);
        if self.line_buf.len() != b.r.spl {
            self.line_buf = vec![0.0; b.r.spl];
        }
        let (xs, clk) = (i[0], i[1]);
        let o0 = &mut *o[0];
        b.each(o0.len(), |j, line, x| o0[j] = self.step(b.r, line, x, xs[j], clk[j], hx, hy, mode));
    }
}

pub fn sample_hold() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "sh",
            Category::Process,
            "Sample & hold: holds the input for a block of samples (or until the next clock rising edge) and repeats lines vertically — pixelation, mosaic, stepped modulation.",
            &[port("in", "In"), port("clock", "Clock")],
            &[port("out", "Out")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::log("hx", "Width", 1.0, 512.0, 12.0, "smp"),
            Param::int("hy", "Height", 1, 64, 4),
            Param::choice("mode", "Horizontal", &["Grid", "Clock input"], 0),
        ]),
        SampleHold { held: 0.0, clk_prev: 0.0, line_buf: Vec::new() },
    ))
}

// ---------------------------------------------------------------------------
// Delay
// ---------------------------------------------------------------------------

/// Longest delay (frames).
const MAX_FRAMES: usize = 4;

#[derive(Clone)]
struct Delay {
    buf: Vec<f32>,
    w: usize,
    flen: usize,
    spl: usize,
}

impl Delay {
    /// Delay in samples (clamped to the buffer) for these settings.
    #[inline(always)]
    fn delay_of(&self, time: f32, unit: usize) -> f32 {
        let scale = match unit {
            0 => 1.0,
            1 => self.spl as f32,
            2 => self.flen as f32 * 0.5,
            _ => self.flen as f32,
        };
        let n = self.buf.len();
        // (from 0: time 0 is no delay — the input itself; below one sample
        // the tap interpolates between the input and the last sample.
        // Before v0.8.98 the delay was at least one sample)
        let d = time * scale;
        if d.is_finite() { d.clamp(0.0, (n - 2) as f32) } else { 0.0 }
    }
}

impl Kernel for Delay {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        let flen = std.samples_per_frame();
        if self.flen != flen {
            self.flen = flen;
            self.spl = std.spl;
            self.buf = vec![0.0; MAX_FRAMES * flen + 4];
            self.w = 0;
        }
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let (time, unit, mix, fb) = (t.p[0], t.p[1].round() as usize, t.p[2], t.p[3]);
        let n = self.buf.len();
        let d = self.delay_of(time, unit);
        let di = d.floor() as usize;
        let fr = d - di as f32;
        let x = t.ins[0];
        // (tap 0 is the input itself: not written to the ring yet)
        let a = if di == 0 { x } else { self.buf[(self.w + n - di) % n] };
        let b = self.buf[(self.w + n - di - 1) % n];
        let y = a + fr * (b - a);
        let wv = x + fb * y;
        // a non-finite value would circulate in the ring for good
        self.buf[self.w] = if wv.is_finite() { wv } else { 0.0 };
        self.w = (self.w + 1) % n;
        t.outs[0] = x + mix * (y - x);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    /// Constant delay: the read taps and write head step through the ring
    /// without a division per sample.
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (time, unit, mix, fb) = (p[0], p[1].round() as usize, p[2], p[3]);
        let n = self.buf.len();
        let d = self.delay_of(time, unit);
        let di = d.floor() as usize;
        let fr = d - di as f32;
        let mut w = self.w;
        let mut ia = (w + n - di) % n;
        let mut ib = (w + n - di - 1) % n;
        let buf = &mut self.buf;
        // (below one sample the first tap is the input itself)
        let now = di == 0;
        for (j, &x) in i[0].iter().enumerate() {
            let a = if now { x } else { buf[ia] };
            let b = buf[ib];
            let y = a + fr * (b - a);
            let wv = x + fb * y;
            buf[w] = if wv.is_finite() { wv } else { 0.0 };
            o[0][j] = x + mix * (y - x);
            w += 1;
            if w == n {
                w = 0;
            }
            ia += 1;
            if ia == n {
                ia = 0;
            }
            ib += 1;
            if ib == n {
                ib = 0;
            }
        }
        self.w = w;
    }
}

pub fn delay() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "delay",
            Category::Time,
            "Delay line up to 4 frames: in samples (ghosts, comb), lines (vertical echo), fields or frames (trails). Mix = dry/wet, feedback = repeated echoes. Put it in a feedback cable for a deliberately longer loop.",
            &[port("in", "In")],
            &[port("out", "Out")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::float("time", "Time", 0.0, 1000.0, 1.0, ""),
            Param::choice("unit", "Unit", &["Samples", "Lines", "Fields", "Frames"], 3),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
            Param::float("fb", "Feedback", -0.99, 0.99, 0.0, ""),
        ]),
        Delay { buf: Vec::new(), w: 0, flen: 0, spl: 0 },
    ))
}

// ---------------------------------------------------------------------------
// Math
// ---------------------------------------------------------------------------

pub const MATH_OPS: &[&str] = &[
    "A + B",
    "A − B",
    "A × B",
    "A ÷ B",
    "Min",
    "Max",
    "|A − B|",
    "Average",
    "A mod B",
    "A ^ B (power)",
    "A > B (gate)",
    "A < B (gate)",
    "Hypot √(A² + B²)",
    "Angle atan2(A, B) (turns)",
    "A AND B (both > ½)",
    "A OR B",
    "A XOR B",
];

/// A op B. Division / modulo by (near) zero gives 0; power keeps A's sign
/// (|A|^B, 0 for 0^negative).
#[inline(always)]
fn math_op(op: usize, a: f32, b: f32) -> f32 {
    let gate = |c: bool| if c { 1.0 } else { 0.0 };
    match op {
        0 => a + b,
        1 => a - b,
        2 => a * b,
        3 => {
            if b.abs() > 1e-6 {
                a / b
            } else {
                0.0
            }
        }
        4 => a.min(b),
        5 => a.max(b),
        6 => (a - b).abs(),
        7 => 0.5 * (a + b),
        8 => {
            if b.abs() > 1e-6 {
                a.rem_euclid(b)
            } else {
                0.0
            }
        }
        9 => {
            let m = a.abs();
            let v = if m == 0.0 { 0.0 } else { m.powf(b).copysign(a) };
            // a tiny base to a negative power overflows: 0, like 0^negative
            if v.is_finite() {
                v
            } else {
                0.0
            }
        }
        10 => gate(a > b),
        11 => gate(a < b),
        12 => a.hypot(b),
        13 => a.atan2(b) * (0.5 / std::f32::consts::PI),
        14 => gate(a > 0.5 && b > 0.5),
        15 => gate(a > 0.5 || b > 0.5),
        _ => gate((a > 0.5) != (b > 0.5)),
    }
}

/// (v0.8.139) The comparator's state with hysteresis (owner: "For 2 wouldn't
/// be better to just add hystersis to the math module?"): the A > B gate
/// goes high when gain A·A − B rises above +h/2 and low when it falls below
/// −h/2, holding in between — a comparator with positive feedback (a
/// Schmitt trigger, thresholds symmetric about B as with the MAX921's
/// hysteresis pin): one clean switch for a noisy or slow crossing. h = 0:
/// the plain comparator, as before (no state).
#[derive(Clone)]
struct Math {
    gate: bool,
    /// The previous sample had hysteresis (h > 0): the gate holds a state.
    /// At the first sample with hysteresis after one without, the gate
    /// starts from that sample's A > B (the plain comparator's output the
    /// moment before): samples without hysteresis keep nothing.
    prev_on: bool,
    /// Hysteresis on the face (`begin`) or modulated (`tick_modded`): the
    /// kernel keeps a state this frame.
    knob_on: bool,
    modded: bool,
}

/// Math parameter index of the hysteresis (appended: `math()` order).
const MATH_HYST: usize = 6;

impl Math {
    fn new() -> Self {
        Math { gate: false, prev_on: false, knob_on: false, modded: false }
    }
    /// (out, A > B gate) with hysteresis `p[MATH_HYST]` > 0: the gate
    /// operations (A > B; A < B its inverted output) and the gate output
    /// from the held comparator.
    #[inline(always)]
    fn at_hyst(&mut self, p: &[f32], op: usize, a_in: f32, b_in: Option<f32>) -> (f32, f32) {
        let a = p[1] * a_in;
        let b = match b_in {
            Some(x) => p[2] * x,
            None => p[3],
        };
        let d = a - b;
        let h = 0.5 * p[MATH_HYST];
        // (no branches on the data: a noisy input near B would mispredict them)
        self.gate = if !self.prev_on { a > b } else { (d > h) | (self.gate & !(d < -h)) };
        self.prev_on = true;
        let g = self.gate;
        let v = match op {
            10 => g as u8 as f32,
            11 => (!g) as u8 as f32,
            _ => math_op(op, a, b),
        };
        (p[4] * v + p[5], g as u8 as f32)
    }
    /// (out, A > B gate) for raw inputs; `b_in` = the B input if patched.
    #[inline(always)]
    fn at(p: &[f32], a_in: f32, b_in: Option<f32>) -> (f32, f32) {
        let a = p[1] * a_in;
        let b = match b_in {
            Some(x) => p[2] * x,
            None => p[3],
        };
        (p[4] * math_op(p[0].round() as usize, a, b) + p[5], if a > b { 1.0 } else { 0.0 })
    }
}

impl Kernel for Math {
    /// Without hysteresis (on the face and unmodulated) each sample stands
    /// alone; with it the comparator remembers its state.
    fn pure(&self) -> bool {
        !(self.knob_on || self.modded)
    }
    fn line_parallel(&self, p: &ParamSet, _h: &[bool], m: &[usize]) -> bool {
        p.0[MATH_HYST].value <= 0.0 && !m.contains(&MATH_HYST)
    }
    fn begin(&mut self, _std: &Standard, _r: &Raster, _abs: u64, _frame: u64, p: &ParamSet) {
        self.knob_on = p.0[MATH_HYST].value > 0.0;
        self.modded = false;
    }
    fn tick_modded(&mut self, modded: u64) {
        self.modded = modded & (1 << MATH_HYST) != 0;
        if !(self.knob_on || self.modded) {
            // a frame without hysteresis anywhere (it may run in pieces on copies)
            self.prev_on = false;
        }
    }
    fn reset(&mut self, _std: &Standard) {
        (self.gate, self.prev_on) = (false, false);
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let b = if t.has_in[1] { Some(t.ins[1]) } else { None };
        let (y, g) = if t.p[MATH_HYST] > 0.0 {
            self.at_hyst(&t.p, t.p[0].round() as usize, t.ins[0], b)
        } else {
            self.prev_on = false;
            Self::at(&t.p, t.ins[0], b)
        };
        t.outs[0] = y;
        t.outs[1] = g;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (o0, o1) = o.split_at_mut(1);
        let n = i[0].len();
        let (a, b) = (&i[0][..n], &i[1][..n]);
        let (o0, o1) = (&mut o0[0][..n], &mut o1[0][..n]);
        if p[MATH_HYST] > 0.0 {
            let op = p[0].round() as usize;
            if h[1] {
                for j in 0..n {
                    (o0[j], o1[j]) = self.at_hyst(p, op, a[j], Some(b[j]));
                }
            } else {
                for j in 0..n {
                    (o0[j], o1[j]) = self.at_hyst(p, op, a[j], None);
                }
            }
            return;
        }
        self.prev_on = false;
        // one loop per operation (the match folds away inside each), B patched or not
        macro_rules! go {
            ($op:expr) => {{
                let mut q: [f32; 6] = std::array::from_fn(|k| p.get(k).copied().unwrap_or(0.0));
                q[0] = $op as f32;
                if h[1] {
                    for j in 0..n {
                        (o0[j], o1[j]) = Self::at(&q, a[j], Some(b[j]));
                    }
                } else {
                    for j in 0..n {
                        (o0[j], o1[j]) = Self::at(&q, a[j], None);
                    }
                }
            }};
        }
        match p[0].round() as usize {
            0 => go!(0),
            1 => go!(1),
            2 => go!(2),
            3 => go!(3),
            6 => go!(6),
            _ => go!(p[0].round() as usize),
        }
    }
}

pub fn math() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "math",
            Category::Process,
            "Two-signal math: out = (gain A·A) op B, then output gain and offset. B = the B input × gain B, or the B value knob when B is unpatched. Operations: + − × ÷, min / max, difference, average, modulo, power, comparisons (gates), hypot, angle, logic. ÷ or mod by 0 gives 0. The second output is the A > B gate. Hysteresis (V, on gain A·A against B): the A > B gate goes high when gain A·A rises above B + half of it and low when it falls below B − half of it, holding in between — a Schmitt trigger: one clean switch for a noisy or slow crossing; the A > B operation is that gate, A < B its inverse (high below B − half, low above B + half). 0: the plain comparator (A equal to B then gives 0 on both A > B and A < B; with hysteresis they are always each other's inverse).",
            &[port("a", "A"), port("b", "B")],
            &[port("out", "Out"), port("gt", "A > B")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::choice("op", "Operation", MATH_OPS, 0),
            Param::float("ga", "Gain A", -4.0, 4.0, 1.0, ""),
            Param::float("gb", "Gain B", -4.0, 4.0, 1.0, ""),
            Param::float("b", "B value", -4.0, 4.0, 0.5, ""),
            Param::float("post", "Output gain", -4.0, 4.0, 1.0, ""),
            Param::float("off", "Output offset", -2.0, 2.0, 0.0, "V"),
            Param::float("hyst", "Hysteresis", 0.0, 1.0, 0.0, "V"),
        ]),
        Math::new(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (v0.8.139) Hysteresis. A slow ramp with ±0.05 V of ripple crossing B: with h = 0.2 the
    /// A > B gate rises once, at the first sample above B + 0.1, and falls once, at the first
    /// below B − 0.1 (A < B its inverse); without hysteresis it chatters. The block path gives
    /// the sample path's bits over blocks with h switched 0 / 0.1 / 0 / 0.2 (the state across
    /// blocks, the restart from A > B); at h = 0 every operation is `Math::at`'s.
    #[test]
    fn math_hysteresis() {
        let n = 4000;
        let a: Vec<f32> = (0..n)
            .map(|k| {
                let r = if k < n / 2 { k as f32 / (n / 2) as f32 } else { 2.0 - k as f32 / (n / 2) as f32 };
                r + [0.05, -0.05, 0.0][k % 3]
            })
            .collect();
        let zero = vec![0.0f32; n];
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let bk = Blk::new(&r, 0, 0);
        let run = |op: f32, h: f32| -> (Vec<f32>, Vec<f32>) {
            let p = [op, 1.0, 1.0, 0.5, 1.0, 0.0, h];
            let mut m = Math::new();
            let (mut y, mut g) = (vec![0.0f32; n], vec![0.0f32; n]);
            m.block(&bk, &[true, false], &[&a, &zero], &p, &mut [&mut y, &mut g]);
            (y, g)
        };
        let edges = |g: &[f32], up: bool| -> Vec<usize> { (1..g.len()).filter(|&k| (g[k] > 0.5) == up && (g[k - 1] > 0.5) != up).collect() };
        let (_, g0) = run(10.0, 0.0);
        assert!(edges(&g0, true).len() > 3, "no hysteresis: chatter expected");
        let (y, g) = run(10.0, 0.2);
        let (ups, downs) = (edges(&g, true), edges(&g, false));
        assert_eq!((ups.len(), downs.len()), (1, 1), "one rise, one fall");
        let first_above = (0..n).find(|&k| a[k] - 0.5 > 0.1).unwrap();
        let first_below = (n / 2..n).find(|&k| a[k] - 0.5 < -0.1).unwrap();
        assert_eq!((ups[0], downs[0]), (first_above, first_below), "switch points");
        assert_eq!(y, g, "A > B is the gate");
        let (y11, _) = run(11.0, 0.2);
        assert!(y11.iter().zip(&g).all(|(u, v)| *u == 1.0 - *v), "A < B is its inverse");
        // the block path against the sample path, blocks of 1000 with h switched
        for op in [10.0f32, 11.0, 0.0] {
            let hs = [0.0f32, 0.1, 0.0, 0.2];
            let mut mb = Math::new();
            let mut ms = Math::new();
            for (q, &h) in hs.iter().enumerate() {
                let p = [op, 1.0, 1.0, 0.5, 1.0, 0.0, h];
                let (lo, hi) = (q * 1000, (q + 1) * 1000);
                let (mut y, mut g) = (vec![0.0f32; 1000], vec![0.0f32; 1000]);
                mb.block(&bk, &[true, false], &[&a[lo..hi], &zero[lo..hi]], &p, &mut [&mut y, &mut g]);
                for j in 0..1000 {
                    let mut t = Tick::default();
                    t.ins[0] = a[lo + j];
                    t.has_in[0] = true;
                    t.p[..7].copy_from_slice(&p);
                    ms.sample(&mut t, &r);
                    assert_eq!((t.outs[0].to_bits(), t.outs[1].to_bits()), (y[j].to_bits(), g[j].to_bits()), "op {op} h {h} sample {}", lo + j);
                }
            }
        }
        for op in 0..MATH_OPS.len() {
            let p = [op as f32, 1.3, 0.7, 0.25, -1.5, 0.1, 0.0];
            let mut m = Math::new();
            let (mut y, mut g) = (vec![0.0f32; n], vec![0.0f32; n]);
            m.block(&bk, &[true, true], &[&a, &zero], &p, &mut [&mut y, &mut g]);
            for j in 0..n {
                let (u, v) = Math::at(&p, a[j], Some(0.0));
                assert_eq!((u.to_bits(), v.to_bits()), (y[j].to_bits(), g[j].to_bits()), "op {op} at h = 0");
            }
        }
    }

    /// Time 0 is no delay (the input itself, before v0.8.98 one sample
    /// late); half a sample interpolates; whole samples step.
    #[test]
    fn delay_time_zero_is_no_delay() {
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let x: Vec<f32> = (0..64).map(|k| ((k * 7919) % 13) as f32).collect();
        for (time, want) in [(0.0f32, 0.0f32), (0.5, 0.5), (1.0, 1.0), (3.0, 3.0)] {
            let mut d = Delay { buf: Vec::new(), w: 0, flen: 0, spl: 0 };
            d.begin(&std, &r, 0, 0, &ParamSet::default());
            let mut y = vec![0.0f32; x.len()];
            let b = Blk::new(&r, 0, 0);
            d.block(&b, &[], &[&x], &[time, 0.0, 1.0, 0.0], &mut [&mut y]);
            for k in 4..x.len() {
                let (i, f) = (want.floor() as usize, want.fract());
                let e = x[k - i] + f * (x[k - i - 1] - x[k - i]);
                assert!((y[k] - e).abs() < 1e-6, "time {time}: y[{k}] {} want {e}", y[k]);
            }
        }
    }
}
