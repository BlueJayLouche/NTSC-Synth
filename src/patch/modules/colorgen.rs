//! (v0.8.138) Colour generator: the subcarrier one colour has, locked to the
//! house subcarrier as an Encoder makes it — its phase and amplitude (NTSC,
//! PAL) or its frequency (SECAM) — with the colour burst it is read against
//! and the colour's luminance. (Owner: "a analog Color generator. What it
//! generates is basically the frequency/phase a specific color should have
//! … a HUE rectangle to chose Hue and tone of the output color … a phase
//! knob in the module that is modulable? X, Y of the hue table should be
//! modulable knobs too".)
//!
//! The arithmetic is the Encoder's (`ntsc_signal::encoder`), sample for
//! sample: the subcarrier's phase at each line's first sample from the
//! stream sample count (`Standard::sc_phase`), the in-line phase from the
//! same carrier tables, NTSC's I / Q rotated onto the U / V axes, PAL's V
//! switched line by line (`pal_vswitch`), the burst at 180° (NTSC) or
//! ±135° (PAL), the picture and burst envelopes with the standard's rise
//! times; SECAM's FM line by line (Db on one line, Dr on the next) with the
//! LF pre-emphasis, the 0 / 0 / 180° phase sequence reversed every second
//! field, the anti-bell filter. Not the Encoder's: its colour-difference
//! low-pass (a field of one colour has none to pass; a colour modulated at
//! video rate here changes as fast as the modulation).

use super::{desc, Blk, Kernel, Simple};
use crate::dsp::{carrier_tables, cos_acc, rc_step, Biquad};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::{ColorSystem, LineInfo, Standard};
use std::f64::consts::PI;

/// Parameter indices (`colorgen()` order).
const X: usize = 0;
const Y: usize = 1;
const PHASE: usize = 2;

/// I / Q onto U / V (33°), as the Encoder.
const SIN33: f32 = 0.544_639_04;
const COS33: f32 = 0.838_670_6;

/// The field's colour at (x, y), R, G, B 0…1: hue across (x: one turn of
/// the colour circle, red at 0 and 1), down white → full colour (y = 0.5) →
/// black — the Colorizers' field.
pub fn field_rgb(x: f32, y: f32) -> (f32, f32, f32) {
    let y = y.clamp(0.0, 1.0);
    let (s, v) = if y < 0.5 { (2.0 * y, 1.0) } else { (1.0, 2.0 - 2.0 * y) };
    super::color::hsv(x, s, v)
}

/// What a colour is to the colour system: luminance and the two colour
/// signals (NTSC: U and V from I and Q, as the Encoder rotates them; PAL: U,
/// V; SECAM: Db, Dr).
#[derive(Clone, Copy, Default)]
struct Col {
    y: f32,
    c1: f32,
    c2: f32,
}

fn colour_of(sys: ColorSystem, x: f32, y: f32) -> Col {
    let (r, g, b) = field_rgb(x, y);
    let yy = 0.299 * r + 0.587 * g + 0.114 * b;
    let (c1, c2) = match sys {
        ColorSystem::Ntsc => {
            let ii = 0.595_716 * r - 0.274_453 * g - 0.321_263 * b;
            let q = 0.211_456 * r - 0.522_591 * g + 0.311_135 * b;
            (q * COS33 - ii * SIN33, ii * COS33 + q * SIN33)
        }
        ColorSystem::Pal => (0.492_111 * (b - yy), 0.877_283 * (r - yy)),
        ColorSystem::Secam => (1.505 * (b - yy), -1.902 * (r - yy)),
    };
    Col { y: yy, c1, c2 }
}

/// Per standard: tables of the Encoder's.
#[derive(Clone, Default)]
struct Tabs {
    spl: usize,
    flen: u64,
    lines: usize,
    color: Option<ColorSystem>,
    table: [Vec<LineInfo>; 2],
    /// In-line carrier phase (sin, cos) of sample k.
    bs: Vec<f32>,
    bc: Vec<f32>,
    /// Burst (NTSC / PAL) or carrier (SECAM: burst start to the end of the
    /// active line) envelope; the picture gates (full line, first half,
    /// second half); SECAM: the step at the start of the active line that
    /// splits its carrier into burst and chroma.
    benv: Vec<f32>,
    gates: [Vec<f32>; 3],
    split: Vec<f32>,
    /// Nonzero range of `benv`.
    br: (usize, usize),
    span: f32,
    v_black: f32,
    burst_amp: f32,
    /// SECAM: sample rate, LF pre-emphasis (first order: b0, b1, a1), the
    /// anti-bell filter (a fresh one per line), carrier amplitude, rest
    /// frequencies and deviations (Db, Dr).
    fs: f64,
    pre: (f32, f32, f32),
    bell: Option<Biquad>,
    m0: f64,
    fdb: (f64, f64),
    fdr: (f64, f64),
}

impl Tabs {
    fn new(std: &Standard) -> Tabs {
        let spl = std.spl;
        let (bs, bc) = carrier_tables(std.sc_num, std.sc_den, spl);
        let secam = std.color == ColorSystem::Secam;
        let b0 = std.burst_start;
        let b1 = if secam { std.active_end } else { b0 + std.burst_cycles / std.fsc };
        let benv: Vec<f32> = (0..spl).map(|k| (rc_step(std.t_of(k as f64) - b0, std.burst_rise) - rc_step(std.t_of(k as f64) - b1, std.burst_rise)) as f32).collect();
        let a = benv.iter().position(|&v| v != 0.0).unwrap_or(0);
        let b = benv.iter().rposition(|&v| v != 0.0).map_or(0, |i| i + 1);
        let h = 1.0 / std.fh;
        let gate = |t0: f64, t1: f64| -> Vec<f32> { (0..spl).map(|k| (rc_step(std.t_of(k as f64) - t0, std.blank_rise) - rc_step(std.t_of(k as f64) - t1, std.blank_rise)) as f32).collect() };
        Tabs {
            spl,
            flen: (spl * std.lines) as u64,
            lines: std.lines,
            color: Some(std.color),
            table: [std.line_table(0), std.line_table(1)],
            bs,
            bc,
            benv,
            gates: [gate(std.active_start, std.active_end), gate(std.active_start, h * 0.5), gate(h * 0.5 + 6.6e-6, std.active_end)],
            split: (0..spl).map(|k| rc_step(std.t_of(k as f64) - std.active_start, std.blank_rise) as f32).collect(),
            br: (a, b),
            span: std.v_white - std.v_black,
            v_black: std.v_black,
            burst_amp: std.burst_amp,
            fs: std.fs,
            pre: {
                let b = Biquad::lead_lag(85e3, 255e3, std.fs);
                (b.b0, b.b1, b.a1)
            },
            bell: secam.then(|| Biquad::secam_antibell(4.286e6, std.fs)),
            m0: 0.115 * (std.v_white - std.v_black) as f64,
            fdb: (std.secam_fob, std.secam_dfob),
            fdr: (std.secam_for, std.secam_dfor),
        }
    }
}

/// The line being made (from the stream sample count of its first sample).
#[derive(Clone, Default)]
struct LineSt {
    n0: Option<u64>,
    li: Option<LineInfo>,
    /// Subcarrier phase at the line's first sample: sin, cos.
    s0: f32,
    c0: f32,
    /// PAL V switch / SECAM Db (+1) or Dr (−1) line.
    alt: f32,
    /// SECAM: the FM's start phase (cycles: 0 or ½, the 0 / 0 / 180°
    /// sequence) and its running state, at sample `next`.
    ph_start: f64,
    ph: f64,
    z1: f32,
    bell: Option<Biquad>,
    next: usize,
}

/// SECAM line kinds: (Db line, start phase ½, picture gate (3: none), carrier).
type LineKind = (bool, bool, u8, bool);

#[derive(Clone)]
struct ColorGen {
    t: std::sync::Arc<Tabs>,
    std: Option<Standard>,
    ln: LineSt,
    /// SECAM, knobs unmodulated (the block path): each kind of line's carrier
    /// (burst start to the end of the line), made once for the knobs `lkey` —
    /// the arithmetic of `secam_step` along the line, so the same values.
    lines: std::collections::HashMap<LineKind, std::sync::Arc<Vec<f32>>>,
    lkey: (f32, f32, f32),
    /// The present line's carrier from `lines` (looked up once a line).
    held: Option<std::sync::Arc<Vec<f32>>>,
    /// Cache: the colour of the knobs last seen, the phase's sin / cos.
    ckey: (f32, f32),
    col: Col,
    pkey: f32,
    ps: f32,
    pc: f32,
}

impl ColorGen {
    fn new() -> Self {
        ColorGen {
            t: Default::default(),
            std: None,
            ln: LineSt::default(),
            lines: Default::default(),
            lkey: (f32::NAN, f32::NAN, f32::NAN),
            held: None,
            ckey: (f32::NAN, f32::NAN),
            col: Col::default(),
            pkey: f32::NAN,
            ps: 0.0,
            pc: 1.0,
        }
    }

    fn set_std(&mut self, std: &Standard) {
        if self.std.as_ref().is_none_or(|s| s.system != std.system) || self.t.spl != std.spl {
            self.t = std::sync::Arc::new(Tabs::new(std));
            self.std = Some(std.clone());
            self.ln = LineSt::default();
            self.ckey = (f32::NAN, f32::NAN);
            self.lines.clear();
        }
    }

    /// SECAM with the knobs held (the block path): the outputs at a sample
    /// from the carrier of its kind of line, made once (`lines`; per sample
    /// only an index: no lookup, no reference count).
    fn secam_held(&mut self, abs: u64, line: usize, x: usize, px: f32, py: f32, deg: f32) -> [f32; 3] {
        let n0 = abs - x as u64;
        if self.ln.n0 != Some(n0) {
            self.start_line(n0, line);
        }
        if self.ckey != (px, py) {
            self.ckey = (px, py);
            self.col = colour_of(ColorSystem::Secam, px, py);
        }
        self.pkey = deg;
        if self.lkey != (px, py, deg) {
            self.lkey = (px, py, deg);
            self.lines.clear();
            self.held = None;
        }
        let ColorGen { t, ln, col, lines, held, .. } = self;
        let t = &**t;
        let Some(li) = ln.li else { return [0.0; 3] };
        let genv = li.video.map_or(0.0, |(_, g)| t.gates[g as usize][x]);
        let luma = genv * (t.v_black + t.span * col.y);
        let (k0, k1) = t.br;
        if !li.burst || x < k0 || x >= k1 {
            return [0.0, 0.0, luma];
        }
        let tmpl = held.get_or_insert_with(|| {
            let kind: LineKind = (ln.alt > 0.0, ln.ph_start > 0.25, li.video.map_or(3, |(_, g)| g as u8), li.burst);
            lines
                .entry(kind)
                .or_insert_with(|| {
                    let mut l = LineSt { ph: ln.ph_start, z1: 0.0, bell: t.bell.clone(), next: k0, ..ln.clone() };
                    std::sync::Arc::new((k0..k1).map(|k| secam_step(t, &mut l, *col, deg, li, k)).collect())
                })
                .clone()
        });
        let out = tmpl[x - k0];
        let sp = t.split[x];
        [out * sp, out * (1.0 - sp), luma]
    }

    /// The line starting at stream sample `n0` (frame line `line`).
    fn start_line(&mut self, n0: u64, line: usize) {
        let (t, std) = (&self.t, self.std.as_ref().expect("set_std ran"));
        let frame = n0 / t.flen.max(1);
        let li = t.table[(frame % 2) as usize].get(line).copied();
        let ph0 = 2.0 * PI * std.sc_phase(n0);
        let alt = std.pal_vswitch(frame, line);
        let abs_line = frame * t.lines as u64 + line as u64;
        let field_inv = std.field_of(line + 1) as u64;
        let ph_start = if (abs_line % 3 == 2) as u64 ^ field_inv == 1 { 0.5 } else { 0.0 };
        self.ln = LineSt { n0: Some(n0), li, s0: ph0.sin() as f32, c0: ph0.cos() as f32, alt, ph_start, ph: ph_start, z1: 0.0, bell: None, next: 0 };
        self.held = None;
    }

    /// The outputs (chroma, burst, luma) at stream sample `abs`, frame line
    /// `line`, sample `x`, with the knobs at (px, py) and the phase `deg`.
    #[inline]
    fn at(&mut self, abs: u64, line: usize, x: usize, px: f32, py: f32, deg: f32) -> [f32; 3] {
        let n0 = abs - x as u64;
        if self.ln.n0 != Some(n0) {
            self.start_line(n0, line);
        }
        let sys = self.t.color.unwrap_or(ColorSystem::Ntsc);
        if self.ckey != (px, py) {
            self.ckey = (px, py);
            self.col = colour_of(sys, px, py);
        }
        if self.pkey != deg {
            self.pkey = deg;
            let (s, c) = (deg as f64 * PI / 180.0).sin_cos();
            (self.ps, self.pc) = (s as f32, c as f32);
        }
        let ColorGen { t, ln, col, pkey, ps, pc, .. } = self;
        let t = &**t;
        let Some(li) = ln.li else { return [0.0; 3] };
        let genv = li.video.map_or(0.0, |(_, g)| t.gates[g as usize][x]);
        let col = *col;
        let luma = genv * (t.v_black + t.span * col.y);
        match sys {
            ColorSystem::Ntsc | ColorSystem::Pal => {
                let (bc, bs) = (t.bc[x], t.bs[x]);
                let (s0, c0) = (ln.s0, ln.c0);
                // the house subcarrier here (as the Encoder's): sin, cos
                let sn = s0 * bc + c0 * bs;
                let cs = c0 * bc - s0 * bs;
                let alt = ln.alt;
                let mut burst = 0.0;
                if li.burst {
                    let a = t.burst_amp;
                    let v = match sys {
                        ColorSystem::Ntsc => -a * sn,
                        _ => a * std::f32::consts::FRAC_1_SQRT_2 * (-sn + alt * cs),
                    };
                    burst = t.benv[x] * v;
                }
                let mut chroma = 0.0;
                if genv != 0.0 {
                    // the colour's subcarrier: the house one shifted by Phase
                    let (ps, pc) = (*ps, *pc);
                    let (snp, csp) = (sn * pc + cs * ps, cs * pc - sn * ps);
                    let (u, v) = if sys == ColorSystem::Ntsc { (col.c1, col.c2) } else { (col.c1, alt * col.c2) };
                    chroma = genv * t.span * (u * snp + v * csp);
                }
                [chroma, burst, luma]
            }
            ColorSystem::Secam => {
                let (k0, k1) = t.br;
                if !li.burst || x < k0 || x >= k1 {
                    return [0.0, 0.0, luma];
                }
                // the FM runs along the line from the carrier's start: catch up
                // to here when the samples before were not made (same knobs)
                let deg = *pkey;
                if ln.next != x || ln.bell.is_none() {
                    if ln.next > x || ln.bell.is_none() {
                        *ln = LineSt { ph: ln.ph_start, z1: 0.0, bell: t.bell.clone(), next: k0, ..ln.clone() };
                    }
                    while ln.next < x {
                        let k = ln.next;
                        secam_step(t, ln, col, deg, li, k);
                    }
                }
                let out = secam_step(t, ln, col, deg, li, x);
                let sp = t.split[x];
                [out * sp, out * (1.0 - sp), luma]
            }
        }
    }
}

/// One sample of SECAM's FM carrier at line sample `k` (the next one), as
/// the Encoder's `secam_chroma_jobs`: the colour difference (Db or Dr by the
/// line) inside the picture gate, LF pre-emphasis, the instantaneous
/// frequency, the phase (+ Phase, degrees), the anti-bell filter, the
/// carrier envelope.
#[inline]
fn secam_step(t: &Tabs, ln: &mut LineSt, col: Col, deg: f32, li: LineInfo, k: usize) -> f32 {
    let db = ln.alt > 0.0;
    let (f0, df) = if db { t.fdb } else { t.fdr };
    let genv = li.video.map_or(0.0, |(_, g)| t.gates[g as usize][k]);
    let dv = if db { col.c1 } else { col.c2 } * genv;
    let (b0, b1, a1) = t.pre;
    let y = b0 * dv + ln.z1;
    ln.z1 = b1 * dv - a1 * y;
    let f = (f0 + df * y as f64).clamp(3.9e6, 4.756e6);
    ln.ph += f / t.fs;
    let carrier = t.m0 * cos_acc(2.0 * PI * ln.ph + deg as f64 * PI / 180.0);
    let out = ln.bell.as_mut().map_or(0.0, |b| b.tick(carrier as f32)) * t.benv[k];
    ln.next = k + 1;
    out
}

impl Kernel for ColorGen {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        self.set_std(std);
    }
    fn reset(&mut self, std: &Standard) {
        self.std = None;
        self.set_std(std);
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let o = self.at(t.abs, t.line, t.x, t.p[X], t.p[Y], t.p[PHASE]);
        t.outs[..3].copy_from_slice(&o);
    }
    /// NTSC / PAL: each sample from its position and the knobs (what it keeps
    /// are caches); SECAM's FM carries along each line.
    fn pure(&self) -> bool {
        self.t.color != Some(ColorSystem::Secam)
    }
    /// Lines are independent (SECAM's FM starts again on every line).
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], _i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let n = o[0].len();
        let (px, py, deg) = (p[X], p[Y], p[PHASE]);
        let secam = self.t.color == Some(ColorSystem::Secam);
        b.each(n, |j, line, x| {
            let v = if secam { self.secam_held(b.abs + j as u64, line, x, px, py, deg) } else { self.at(b.abs + j as u64, line, x, px, py, deg) };
            for (k, out) in o.iter_mut().enumerate().take(3) {
                out[j] = v[k];
            }
        });
    }
}

pub fn colorgen() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "colorgen",
            Category::Generator,
            "Colour generator: the subcarrier one colour has, locked to the house subcarrier as the Encoder makes it. NTSC and PAL: the colour is the subcarrier's phase (hue) and amplitude (saturation), PAL's V axis switching line by line; SECAM: its frequency — Db on one line, Dr on the next, each moving its line's FM carrier (4.250 / 4.406 MHz at rest), with the Encoder's pre-emphasis and bell filter. The field picks the colour: hue across (X), white → full colour → black down (Y, the tone). Phase: the colour's subcarrier shifted against the burst — NTSC: the hue turns; PAL: the receiver's delay line cancels a shift both lines share into a loss of saturation (what PAL is for); SECAM: a steady shift is nothing to FM, a moving one is a frequency, so a hue. Chroma: the colour's subcarrier in the picture (blanked as the Encoder blanks it). Burst: the reference on the back porch (NTSC 180°, PAL ±135°; SECAM the carriers at rest). Luma: the colour's luminance, black level included. Chroma + Burst + Luma + the Sync / ramp generator's Comp. sync: what an Encoder makes of a field of this colour.",
            &[],
            &[port("chroma", "Chroma"), port("burst", "Burst"), port("luma", "Luma")],
            None,
        ),
        ParamSet::new(vec![
            Param::float("x", "X (hue)", 0.0, 1.0, 0.0, ""),
            Param::float("y", "Y (tone)", 0.0, 1.0, 0.5, ""),
            Param::float("phase", "Phase", -180.0, 180.0, 0.0, "°"),
        ]),
        ColorGen::new(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::encoder::{encoder_params, EncSrc, Encoder};
    use crate::standard::System;

    /// One frame of the module's outputs (frame `f` of the stream), knobs (x, y, phase).
    fn frame(std: &Standard, f: u64, x: f32, y: f32, deg: f32) -> [Vec<f32>; 3] {
        let r = Raster::new(std);
        let mut k = ColorGen::new();
        k.reset(std);
        let n = r.frame_len;
        let mut o = [vec![0.0f32; n], vec![0.0f32; n], vec![0.0f32; n]];
        let abs = f * n as u64;
        for p in 0..n {
            let v = k.at(abs + p as u64, p / std.spl, p % std.spl, x, y, deg);
            for c in 0..3 {
                o[c][p] = v[c];
            }
        }
        o
    }

    /// SECAM's held-knob path (each kind of line's carrier made once) gives the values of the
    /// sample path (the carrier stepped along every line), over two frames.
    #[test]
    fn secam_held_lines_are_the_stepped_ones() {
        let std = Standard::new(System::SecamL);
        let n = std.spl * std.lines;
        for f in 0..2u64 {
            let (mut a, mut b) = (ColorGen::new(), ColorGen::new());
            a.reset(&std);
            b.reset(&std);
            let abs = f * n as u64;
            for p in 0..n {
                let (l, x) = (p / std.spl, p % std.spl);
                let u = a.at(abs + p as u64, l, x, 0.37, 0.62, 25.0);
                let v = b.secam_held(abs + p as u64, l, x, 0.37, 0.62, 25.0);
                assert_eq!(u, v, "frame {f} line {l} sample {x}");
            }
        }
    }

    /// Chroma + Burst + Luma + composite sync is the Encoder's picture of a field of that colour
    /// (colour on, no test signals): inside the picture and in the bursts, every system, frames 0
    /// and 1 (the PAL / SECAM line sequences, NTSC's subcarrier phase from frame to frame), within
    /// 0.1 mV (found: 0.2 µV; SECAM's saturated red 38 µV — rounding).
    #[test]
    fn colour_generator_is_the_encoders_colour() {
        for sys in System::ALL {
            let std = Standard::new(sys);
            let r = Raster::new(&std);
            let cs = super::super::syncsep::csync_table(&std);
            let mut enc = Encoder::new(std.clone());
            let mut ep = encoder_params();
            for kk in ["vits", "cc", "teletext", "wss", "vitc", "vir"] {
                ep.set(kk, 0.0);
            }
            for (x, y) in [(0.0f32, 0.5f32), (0.37, 0.62), (0.71, 0.3)] {
                let (rr, gg, bb) = field_rgb(x, y);
                for f in 0..2u64 {
                    let n = r.frame_len;
                    let planes = [vec![rr; n], vec![gg; n], vec![bb; n]];
                    let mut out = vec![0.0f32; std.samples_per_frame()];
                    enc.abs_sample = f * n as u64;
                    enc.frame_index = f;
                    enc.encode_slices(EncSrc::Raster([&planes[0], &planes[1], &planes[2]]), &mut out, None, &ep);
                    let g = frame(&std, f, x, y, 0.0);
                    // inside the picture, away from its edges (2 µs), and in the bursts
                    let (a, b) = ((std.active_start + 2e-6) * std.fs, (std.active_end - 2e-6) * std.fs);
                    let mut worst = 0.0f32;
                    let table = std.line_table(f % 2);
                    for p in 0..n {
                        let k = (p % std.spl) as f64 - std.lead as f64;
                        let li = &table[p / std.spl];
                        let inside = li.video.is_some_and(|(_, gt)| gt as usize == 0) && k > a && k < b;
                        let in_burst = li.burst && std.color != ColorSystem::Secam && k < (std.active_start - 0.5e-6) * std.fs;
                        if inside || in_burst {
                            let mine = g[0][p] + g[1][p] + g[2][p] + cs[p];
                            worst = worst.max((mine - out[p]).abs());
                        }
                    }
                    assert!(worst < 1e-4, "{sys:?} colour ({x}, {y}) frame {f}: {worst} V from the Encoder's");
                }
            }
        }
    }
}
