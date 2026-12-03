//! Pattern generators of the analog motion-graphics era: Lissajous /
//! oscilloscope graphics, moiré / interference patterns, the tunnel
//! (zoom-through), the starfield / particle field.
//!
//! * **Lissajous** draws what an XY oscilloscope (or a vector display: the
//!   Atari / Vectrex look) shows: a beam moved by two (three, in depth)
//!   oscillators at frequency ratios, with phase drift (the figure seems
//!   to turn in 3D), damping (the harmonograph's decaying spiral), or the
//!   module's X / Y / Z inputs (Z = brightness, as on a scope). The trace
//!   is drawn as a beam: where it moves slowly it is brighter.
//! * **Moiré** overlays two gratings (lines, rings, spokes, grids, dots,
//!   spirals) that differ slightly in pitch, angle or centre: the beat
//!   between them is the moiré, travelling as they drift / turn.
//! * **Tunnel**: perspective (depth = 1 / radius) of a ringed / checkered
//!   / spiral wall, round, square, hexagonal or diamond, flying through,
//!   twisting, with a wandering vanishing point and fog or light at the end.
//! * **Starfield**: stars flying out of the centre (with warp streaks),
//!   dots, falling snow with parallax, drifting particles, or a burst.
//!
//! The beam drawings are picture effects (splats in linear light, gamma
//! back); moiré and tunnel are per-sample generators (no frame store,
//! every setting modulatable at video rate).

use super::digital::{picfx_with, Effect, FxCtx, Img};
use super::lumafx::{cnt, hsl, ix, pic_pos, pxk, smooth, wrap, Prepped};
use super::phosphor::GammaLut;
use super::scanproc::{small_blur, splat3};
use super::{desc, hash01, turn_rad, Blk, Kernel, Phase, Phases, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use rayon::prelude::*;
use std::f32::consts::{PI, TAU};

const ASPECT: f32 = 4.0 / 3.0;
const OUT3: [crate::patch::Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];
const WAVES: &[&str] = &["Sine", "Triangle", "Square", "Sawtooth"];

#[inline(always)]
fn wave(k: usize, p: f32) -> f32 {
    let f = p - p.floor();
    match k {
        1 => 1.0 - 4.0 * (f - 0.5).abs(),
        2 => {
            if f < 0.5 {
                1.0
            } else {
                -1.0
            }
        }
        3 => 2.0 * f - 1.0,
        _ => (TAU * f).sin(),
    }
}

/// Polylines drawn as a beam into linear RGB light: the points split among
/// threads, each into its own interleaved picture, summed.
struct Pen {
    part: Vec<Vec<f32>>,
    acc: [Vec<f32>; 3],
    lut: GammaLut,
    tmp: Vec<f32>,
}

/// One beam point: position (px) and colour × energy for the segment that
/// starts there; `jump` = the beam is blanked from the previous point.
#[derive(Clone, Copy)]
struct Pt {
    x: f32,
    y: f32,
    c: [f32; 3],
    jump: bool,
}

impl Pen {
    fn new() -> Self {
        Pen { part: Vec::new(), acc: Default::default(), lut: GammaLut::new(2.2), tmp: Vec::new() }
    }

    /// Draw the segments between successive points (each carrying its
    /// start point's colour × energy; split into pixel steps; `sb` = speed
    /// brightness: 1 = energy per segment fixed, 0 = per pixel of length).
    fn draw(&mut self, pts: &[Pt], w: usize, h: usize, sb: f32) {
        // (one group per ~20 000 points: each group costs a whole picture
        // to clear and sum)
        let groups = rayon::current_num_threads().clamp(1, 4).min((pts.len() / 20_000).max(1));
        self.part.resize_with(groups, Vec::new);
        let n = pts.len();
        self.part.par_iter_mut().enumerate().for_each(|(gi, buf)| {
            buf.clear();
            buf.resize(w * h * 3, 0.0);
            let (k0, k1) = (gi * n / groups, (gi + 1) * n / groups);
            for k in k0..k1 {
                let p = pts[k];
                if !p.x.is_finite() {
                    continue;
                }
                let q = if k + 1 < n && !pts[k + 1].jump && pts[k + 1].x.is_finite() { pts[k + 1] } else { p };
                let (dx, dy) = (q.x - p.x, q.y - p.y);
                let len = (dx * dx + dy * dy).sqrt();
                let steps = (len.ceil() as usize).clamp(1, 2048);
                let per = ((1.0 - sb) * len.max(1.0) + sb) / steps as f32;
                let c = [p.c[0] * per, p.c[1] * per, p.c[2] * per];
                for s in 0..steps {
                    let f = (s as f32 + 0.5) / steps as f32;
                    splat3(buf, w, h, p.x + dx * f, p.y + dy * f, c);
                }
            }
        });
        for a in self.acc.iter_mut() {
            a.clear();
            a.resize(w * h, 0.0);
        }
        let parts = &self.part;
        let [a0, a1, a2] = &mut self.acc;
        a0.par_iter_mut().zip(a1.par_iter_mut()).zip(a2.par_iter_mut()).enumerate().with_min_len(8192).for_each(|(i, ((r, g), b))| {
            for pb in parts {
                *r += pb[3 * i];
                *g += pb[3 * i + 1];
                *b += pb[3 * i + 2];
            }
        });
    }

    /// Beam size (Gaussian σ px), then light → video.
    fn finish(&mut self, img: &mut Img, spot: f32, blur: &mut super::digital::Blur) {
        let (w, h) = (img.w, img.h);
        for c in 0..3 {
            if spot > 1.2 {
                blur.gauss(&mut self.acc[c], w, h, spot, spot);
            } else if spot > 0.2 {
                small_blur(&mut self.acc[c], w, h, spot, &mut self.tmp);
            }
            let lut = &self.lut;
            img.c[c].par_iter_mut().zip(self.acc[c].par_iter()).with_min_len(8192).for_each(|(o, &a)| *o = lut.enc(a).min(1.5));
        }
    }
}

// ---------------------------------------------------------------------------
// Lissajous / oscilloscope graphics
// ---------------------------------------------------------------------------

const LIS_SRC: &[&str] = &["Oscillators", "X / Y / Z inputs (scope XY mode)"];
const LIS_COL: &[&str] = &["One colour", "By depth", "Rainbow along the trace", "Phosphor green", "Amber"];

struct Lissajous {
    pen: Pen,
    pts: Vec<Pt>,
    blur: super::digital::Blur,
    /// Phase drift and 3D spin travelled (°; integrated frame by frame so
    /// turning their knobs changes the speed, see `Kernel::rates`).
    drift_ph: Phase,
    spin_ph: Phase,
}

impl Effect for Lissajous {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let (wf, hf) = (w as f32, h as f32);
        let dt = 1.0 / cx.frame_rate.max(1.0);
        let src = ix(p[0]);
        let (rx, ry, rz, cyc, ph, wv) = (p[1], p[2], p[3], p[4].max(0.0), p[5].to_radians(), ix(p[7]));
        let drift = turn_rad(self.drift_ph.at(cx.frame, p[6], dt));
        let spin = turn_rad(self.spin_ph.at(cx.frame, p[8], dt));
        let (tilt, sx, sy, rot) = (p[9].to_radians(), p[10], p[11], p[12].to_radians());
        let npts = (p[13] as usize).clamp(100, 400_000);
        let (spot, inten, sb, hue, sat, cmode, damp) = (p[14].max(0.0), p[15].max(0.0), p[16].clamp(0.0, 1.0), p[17] / 360.0, p[18], ix(p[19]), p[20].max(0.0));
        let (ss, sc) = spin.sin_cos();
        let (ts, tc) = tilt.sin_cos();
        let (rs, rc) = rot.sin_cos();
        let phase0 = ph + drift;
        // energy per point: a trace drawn over the whole frame at full
        // intensity puts ~ (picture area / trace length) of light per pixel
        let e0 = inten * 1500.0 / npts as f32;
        let base_col = match cmode {
            3 => [0.25, 1.0, 0.35],
            4 => [1.0, 0.62, 0.1],
            _ => hsl(hue, sat, 0.5),
        };
        // the inputs in scan order (rows, left to right), every k-th
        let inputs = src == 1;
        let total = w * h;
        let stride = (total / npts).max(1);
        let lin = |v: f32| v.max(0.0).powf(2.2);
        self.pts.clear();
        self.pts.extend((0..npts).map(|k| {
            let t = k as f32 / npts as f32;
            let (x, y, z, zi) = if inputs {
                let i = (k * stride).min(total - 1);
                // signal 0…1 → −1…1; Z = brightness (0…1), 1 when ≤ 0 (an
                // unpatched Z reads 0)
                let zz = img.c[2][i];
                (2.0 * img.c[0][i] - 1.0, 2.0 * img.c[1][i] - 1.0, 0.0, if zz > 0.0 { lin(zz) } else { 1.0 })
            } else {
                let a = TAU * cyc * t;
                let d = (-damp * t).exp();
                (d * wave(wv, rx * a / TAU), d * wave(wv, (ry * a + phase0) / TAU), d * wave(wv, rz * a / TAU), 1.0)
            };
            // 3D: turn about the vertical axis (spin), then tilt; slight
            // perspective
            let (x1, z1) = (sc * x + ss * z, -ss * x + sc * z);
            let (y1, z2) = (tc * y - ts * z1, ts * y + tc * z1);
            let persp = 1.0 / (1.0 + 0.25 * z2);
            let (x2, y2) = (x1 * persp * sx, y1 * persp * sy);
            let (x3, y3) = (rc * x2 - rs * y2, rs * x2 + rc * y2);
            // picture: ±1 = ±0.45 of the height
            let px = (x3 * 0.45 / ASPECT + 0.5) * wf - 0.5;
            let py = (0.5 - y3 * 0.45) * hf - 0.5;
            let col = match cmode {
                1 => hsl(hue + 0.3 * z2, sat, 0.5),
                2 => hsl(hue + t * cyc.max(1.0), sat, 0.5),
                _ => base_col,
            };
            let e = e0 * zi * if cmode == 1 { 0.6 + 0.4 * (1.0 - z2) } else { 1.0 };
            Pt { x: px, y: py, c: [col[0] * e, col[1] * e, col[2] * e], jump: false }
        }));
        self.pen.draw(&self.pts, w, h, sb);
        self.pen.finish(img, spot, &mut self.blur);
    }
}

fn lissajous() -> Box<dyn Module> {
    picfx_with(
        "lissajous",
        Category::Motion,
        "Lissajous / oscilloscope graphics: the trace of a beam moved by oscillators (an XY scope, a vector display). X / Y ratio: the frequencies (3 : 2, 5 : 4…), Z ratio: a third one in depth; Cycles: base periods drawn per frame; Phase, and Phase drift (°/s: the figure seems to turn). Waveform: sine, triangle (polygons), square (dots), saw. 3D: Spin (°/s) about the vertical axis, Tilt; Size X / Y, Rotate. Damping: the trace decays along the frame (a harmonograph's spiral). Source: the module's oscillators, or its X / Y / Z inputs read in scan order (XY mode; Z = brightness). Beam: points per frame, spot, intensity, speed brightness (slow parts brighter, as on a scope); colour: one, by depth, rainbow along the trace, phosphor green, amber. Patch into Afterglow for the scope's persistence.",
        &[port("x", "X"), port("y", "Y"), port("z", "Z (brightness)")],
        &OUT3,
        vec![
            Param::choice("src", "Source", LIS_SRC, 0),
            Param::float("rx", "X ratio", 0.0, 16.0, 3.0, ""),
            Param::float("ry", "Y ratio", 0.0, 16.0, 2.0, ""),
            Param::float("rz", "Z ratio", 0.0, 16.0, 1.0, ""),
            Param::log("cyc", "Cycles per frame", 0.05, 50.0, 1.0, ""),
            Param::float("ph", "Phase", -180.0, 180.0, 90.0, "°"),
            Param::float("drift", "Phase drift", -360.0, 360.0, 30.0, "°/s"),
            Param::choice("wave", "Waveform", WAVES, 0),
            Param::float("spin", "3D spin", -360.0, 360.0, 0.0, "°/s").in_group("Shape"),
            Param::float("tilt", "3D tilt", -90.0, 90.0, 0.0, "°").in_group("Shape"),
            Param::float("sx", "Size X", 0.0, 2.0, 1.0, "").in_group("Shape"),
            Param::float("sy", "Size Y", 0.0, 2.0, 1.0, "").in_group("Shape"),
            Param::float("rot", "Rotate", -180.0, 180.0, 0.0, "°").in_group("Shape"),
            Param::log("pts", "Points per frame", 500.0, 400_000.0, 20_000.0, "").in_group("Beam"),
            Param::float("spot", "Spot size", 0.0, 6.0, 0.8, "px").in_group("Beam"),
            Param::log("int", "Intensity", 0.05, 20.0, 1.0, "×").in_group("Beam"),
            Param::float("sb", "Speed brightness", 0.0, 1.0, 1.0, "").in_group("Beam"),
            Param::float("hue", "Hue", 0.0, 360.0, 140.0, "°").in_group("Beam"),
            Param::float("sat", "Saturation", 0.0, 1.0, 0.8, "").in_group("Beam"),
            Param::choice("cmode", "Colour", LIS_COL, 3).in_group("Beam"),
            Param::float("damp", "Damping", 0.0, 10.0, 0.0, "").in_group("Shape"),
        ],
        Box::new(Lissajous { pen: Pen::new(), pts: Vec::new(), blur: super::digital::Blur::new(), drift_ph: Phase::default(), spin_ph: Phase::default() }),
    )
}

// ---------------------------------------------------------------------------
// Moiré / interference
// ---------------------------------------------------------------------------

const GRATINGS: &[&str] = &["Lines", "Rings", "Spokes", "Grid", "Dots", "Spiral"];
const COMBINE: &[&str] = &["Multiply (moiré)", "Add", "Difference", "XOR (hard)", "Lighten (max)"];
const MCOL: &[&str] = &["Two colours", "A red, B cyan", "Rainbow by value"];

/// One grating, prepared: type, frequency, rotation sin / cos, phase
/// offset (drift), centre.
#[derive(Clone, Copy)]
struct Grating {
    kind: usize,
    f: f32,
    sc: (f32, f32),
    ph: f32,
    cx: f32,
    cy: f32,
}

impl Grating {
    /// `drift` = cycles drifted, `spun` = degrees spun so far (integrated
    /// speeds, see `Kernel::rates`).
    fn new(p: &[f32], drift: f64, spun: f64) -> Self {
        let ang = p[2].to_radians() + turn_rad(spun);
        Grating { kind: ix(p[0]), f: p[1], sc: ang.sin_cos(), ph: (drift % 1.0) as f32, cx: p[5], cy: p[6] }
    }
    /// 0…1 at picture position (u, v).
    #[inline(always)]
    fn at(&self, u: f32, v: f32, sharp: f32) -> f32 {
        let (x, y) = ((u - self.cx) * ASPECT, v - self.cy);
        let (s, c) = self.sc;
        let (xr, yr) = (c * x + s * y, -s * x + c * y);
        let cosw = |p: f32| 0.5 + 0.5 * (TAU * p).cos();
        let g = match self.kind {
            1 => cosw(self.f * (x * x + y * y).sqrt() - self.ph),
            2 => cosw(cnt(self.f, 1.0) * (yr.atan2(xr) / TAU) - self.ph),
            3 => cosw(self.f * xr - self.ph) * cosw(self.f * yr),
            4 => {
                let a = cosw(self.f * xr - self.ph);
                let b = cosw(self.f * yr);
                (a * b * 4.0).min(1.0) * 0.999
            }
            5 => cosw(self.f * (x * x + y * y).sqrt() + 3.0 * yr.atan2(xr) / TAU - self.ph),
            _ => cosw(self.f * xr - self.ph),
        };
        // sharpness: sine → square
        if sharp > 0.0 {
            let k = 1.0 / (1.0 - sharp.min(0.99));
            ((g - 0.5) * k + 0.5).clamp(0.0, 1.0)
        } else {
            g
        }
    }
}

#[derive(Clone)]
struct Moire {
    ph: Phases,
    qc: Prepped<MoireQ>,
}

#[derive(Clone, Copy)]
struct MoireQ {
    a: Grating,
    b: Grating,
    comb: usize,
    sharp: f32,
    cmode: usize,
    c1: [f32; 3],
    c2: [f32; 3],
    hue: f32,
    sat: f32,
    bright: f32,
}

impl Moire {
    fn prep(&self, p: &[f32], ph: &[f64; 4]) -> MoireQ {
        MoireQ {
            a: Grating::new(&p[0..7], ph[0], ph[1]),
            b: Grating::new(&p[7..14], ph[2], ph[3]),
            comb: ix(p[14]),
            sharp: p[15].clamp(0.0, 1.0),
            cmode: ix(p[16]),
            c1: hsl(p[17] / 360.0, p[19], 0.08),
            c2: hsl(p[18] / 360.0, p[19], 0.6),
            hue: p[17] / 360.0,
            sat: p[19],
            bright: p[20],
        }
    }
    #[inline(always)]
    fn px(&self, q: &MoireQ, _i: [f32; 6], line: usize, x: usize, r: &Raster) -> [f32; 4] {
        let Some((u, v)) = pic_pos(r, line, x) else {
            return [0.0; 4];
        };
        let (a, b) = (q.a.at(u, v, q.sharp), q.b.at(u, v, q.sharp));
        let m = match q.comb {
            1 => 0.5 * (a + b),
            2 => (a - b).abs(),
            3 => {
                if (a >= 0.5) != (b >= 0.5) {
                    1.0
                } else {
                    0.0
                }
            }
            4 => a.max(b),
            _ => a * b,
        };
        let o = match q.cmode {
            1 => [a * q.bright, b * q.bright * 0.9, b * q.bright],
            2 => {
                let c = hsl(q.hue + m, q.sat, 0.5);
                [c[0] * m * q.bright, c[1] * m * q.bright, c[2] * m * q.bright]
            }
            _ => {
                let k = m * q.bright;
                [q.c1[0] + k * (q.c2[0] - q.c1[0]), q.c1[1] + k * (q.c2[1] - q.c1[1]), q.c1[2] + k * (q.c2[2] - q.c1[2])]
            }
        };
        [o[0], o[1], o[2], 0.0]
    }
}

impl Kernel for Moire {
    // A drift, A spin, B drift, B spin
    pxk!(0, 3, [3, 4, 10, 11], cached);
}

/// One grating's parameters (keys and labels per grating: A = 0, B = 1).
fn grating_params(n: usize, kind: usize, f: f32, ang: f32) -> Vec<Param> {
    const K: [[&str; 7]; 2] = [["a_type", "a_f", "a_ang", "a_drift", "a_spin", "a_cx", "a_cy"], ["b_type", "b_f", "b_ang", "b_drift", "b_spin", "b_cx", "b_cy"]];
    const L: [[&str; 7]; 2] = [
        ["A pattern", "A frequency", "A angle", "A drift", "A spin", "A centre X", "A centre Y"],
        ["B pattern", "B frequency", "B angle", "B drift", "B spin", "B centre X", "B centre Y"],
    ];
    let g = ["Grating A", "Grating B"][n];
    let (k, l) = (K[n], L[n]);
    vec![
        Param::choice(k[0], l[0], GRATINGS, kind).in_group(g),
        Param::log(k[1], l[1], 0.5, 300.0, f, "").in_group(g),
        Param::float(k[2], l[2], -180.0, 180.0, ang, "°").in_group(g),
        Param::float(k[3], l[3], -20.0, 20.0, 0.0, "/s").in_group(g),
        Param::float(k[4], l[4], -90.0, 90.0, 0.0, "°/s").in_group(g),
        Param::float(k[5], l[5], -0.5, 1.5, 0.5, "").in_group(g),
        Param::float(k[6], l[6], -0.5, 1.5, 0.5, "").in_group(g),
    ]
}

fn moire() -> Box<dyn Module> {
    let mut ps = grating_params(0, 1, 40.0, 0.0);
    ps.extend(grating_params(1, 1, 40.0, 0.0));
    // B's ring centre moved a little: the classic two-centre ring moiré
    ps[12].default = 0.56;
    ps[12].value = 0.56;
    ps.extend([
        Param::choice("comb", "Combine", COMBINE, 0),
        Param::float("sharp", "Sharpness", 0.0, 1.0, 0.0, ""),
        Param::choice("cmode", "Colour", MCOL, 0),
        Param::float("h1", "Hue 1", 0.0, 360.0, 220.0, "°"),
        Param::float("h2", "Hue 2", 0.0, 360.0, 50.0, "°"),
        Param::float("sat", "Saturation", 0.0, 1.0, 0.7, ""),
        Param::float("bright", "Brightness", 0.0, 2.0, 1.0, ""),
    ]);
    Box::new(Simple::new(
        desc(
            "moire",
            Category::Motion,
            "Moiré / interference: two gratings (lines, rings, spokes, grid, dots, spiral), each with frequency (cycles per picture height; spokes: count), angle, drift (cycles/s), spin (°/s) and centre, combined by multiply (the moiré beat), add, difference, XOR (hard black / white), lighten. Small differences in pitch, angle or centre make the large moving moiré. Sharpness: sine -> square gratings. Colour: two colours, A red / B cyan, or a rainbow by value.",
            &[],
            &OUT3,
            None,
        ),
        ParamSet::new(ps),
        Moire { ph: Phases::default(), qc: Prepped::default() },
    ))
}

// ---------------------------------------------------------------------------
// Tunnel / zoom-through
// ---------------------------------------------------------------------------

const TSHAPE: &[&str] = &["Round", "Square", "Hexagon", "Diamond", "Star"];
const TPAT: &[&str] = &["Rings", "Checker", "Spiral stripes", "Segments", "Smooth (colour only)"];

#[derive(Clone)]
struct Tunnel {
    ph: Phases,
    qc: Prepped<TunnelQ>,
}

#[derive(Clone, Copy)]
struct TunnelQ {
    shape: usize,
    travel: f32,
    turn: f32,
    twist: f32,
    rings: f32,
    segs: f32,
    pat: usize,
    cx: f32,
    cy: f32,
    fog: f32,
    hue: f32,
    hd: f32,
    sat: f32,
    bright: f32,
    soft: f32,
}

impl Tunnel {
    /// `ph` = distance flown, degrees turned, wobble cycles (integrated
    /// speeds).
    fn prep(&self, p: &[f32], ph: &[f64; 4]) -> TunnelQ {
        // the vanishing point wanders (a Lissajous path; wrapped every 10
        // cycles, where 1.3 × 10 is whole too, so both sines stay continuous)
        let wob = p[9];
        let wt = TAU * (ph[2] % 10.0) as f32;
        TunnelQ {
            shape: ix(p[0]),
            travel: ph[0] as f32,
            turn: turn_rad(ph[1]),
            twist: p[3].to_radians(),
            rings: p[4],
            segs: cnt(p[5], 1.0),
            pat: ix(p[6]),
            cx: p[7] + wob * 0.25 * wt.sin(),
            cy: p[8] + wob * 0.2 * (1.3 * wt).sin(),
            fog: p[11],
            hue: p[12] / 360.0,
            hd: p[13],
            sat: p[14],
            bright: p[15],
            soft: p[16].clamp(0.001, 1.0),
        }
    }
    #[inline(always)]
    fn px(&self, q: &TunnelQ, _i: [f32; 6], line: usize, x: usize, r: &Raster) -> [f32; 4] {
        let Some((u, v)) = pic_pos(r, line, x) else {
            return [0.0; 4];
        };
        let (x, y) = ((u - q.cx) * ASPECT, v - q.cy);
        let th = y.atan2(x);
        // the cross-section's "radius" (the wall's distance in that direction)
        let rad = match q.shape {
            1 => x.abs().max(y.abs()),
            2 => {
                let a = wrap(th, PI / 3.0) - PI / 6.0;
                (x * x + y * y).sqrt() * a.cos() / (PI / 6.0).cos()
            }
            3 => (x.abs() + y.abs()) * 0.75,
            4 => (x * x + y * y).sqrt() * (0.75 + 0.25 * (5.0 * th).cos()),
            _ => (x * x + y * y).sqrt(),
        }
        .max(1e-4);
        // depth along the tunnel
        let z = 0.25 / rad;
        let d = z + q.travel;
        let ang = (th + q.turn + q.twist * d) / TAU;
        let s = q.soft;
        let sq = |p: f32| smooth(0.5 - s * 0.5, 0.5 + s * 0.5, 0.5 + 0.5 * (TAU * p).cos());
        let pv = match q.pat {
            1 => {
                let (a, b) = (sq(d * q.rings), sq(ang * q.segs));
                (a - b).abs()
            }
            2 => sq(d * q.rings + ang * q.segs),
            3 => sq(ang * q.segs),
            4 => 1.0,
            _ => sq(d * q.rings),
        };
        // fog (> 0: dark far away) / light at the end (< 0)
        let far = 1.0 - (-z * 0.15).exp();
        let k = if q.fog >= 0.0 { 1.0 - q.fog * far } else { 1.0 };
        let glow = if q.fog < 0.0 { -q.fog * far } else { 0.0 };
        let c = hsl(q.hue + q.hd * d * 0.1, q.sat, 0.5);
        let b = q.bright * pv * k;
        [c[0] * b + glow, c[1] * b + glow, c[2] * b + glow, 0.0]
    }
}

impl Kernel for Tunnel {
    // speed, turn, wobble speed
    pxk!(0, 3, [1, 2, 10], cached);
}

fn tunnel() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "tunnel",
            Category::Motion,
            "Tunnel / zoom-through: a tunnel seen from inside (depth = 1 / distance from the vanishing point): round, square, hexagonal, diamond or star-shaped; its wall in rings, checker, spiral stripes, segments, or smooth colour. Speed: flight through (depth units/s; negative = backwards). Turn: the tunnel rolls (°/s); Twist: it corkscrews (° per depth unit). Rings per depth unit, Segments around. Centre X / Y: the vanishing point; Wobble: it wanders (amount, speed). Fog: far parts dark (negative: light at the end). Colour: hue, hue change with depth (colour cycling as you fly), saturation, brightness; Softness: soft or hard stripes.",
            &[],
            &OUT3,
            None,
        ),
        ParamSet::new(vec![
            Param::choice("shape", "Shape", TSHAPE, 0),
            Param::float("speed", "Speed", -20.0, 20.0, 2.0, "/s"),
            Param::float("turn", "Turn", -360.0, 360.0, 20.0, "°/s"),
            Param::float("twist", "Twist", -360.0, 360.0, 0.0, "°"),
            Param::float("rings", "Rings", 0.0, 20.0, 2.0, ""),
            Param::int("segs", "Segments", 1, 64, 8),
            Param::choice("pat", "Wall pattern", TPAT, 1),
            Param::float("cx", "Centre X", 0.0, 1.0, 0.5, ""),
            Param::float("cy", "Centre Y", 0.0, 1.0, 0.5, ""),
            Param::float("wob", "Wobble", 0.0, 1.0, 0.0, ""),
            Param::float("wobs", "Wobble speed", 0.0, 5.0, 0.3, "Hz"),
            Param::float("fog", "Fog / light", -1.0, 1.0, 0.7, ""),
            Param::float("hue", "Hue", 0.0, 360.0, 200.0, "°"),
            Param::float("hd", "Hue with depth", -10.0, 10.0, 1.0, ""),
            Param::float("sat", "Saturation", 0.0, 1.0, 0.8, ""),
            Param::float("bright", "Brightness", 0.0, 2.0, 1.0, ""),
            Param::float("soft", "Softness", 0.0, 1.0, 0.3, ""),
        ]),
        Tunnel { ph: Phases::default(), qc: Prepped::default() },
    ))
}

// ---------------------------------------------------------------------------
// Starfield / particles
// ---------------------------------------------------------------------------

const STAR_MODES: &[&str] = &["Warp (fly through, streaks)", "Fly through (dots)", "Snow (falling, parallax)", "Drifting particles", "Burst (from the centre)"];
const STAR_COL: &[&str] = &["White", "Blue-white (star colours)", "Random tints", "One hue"];

struct Stars {
    pen: Pen,
    pts: Vec<Pt>,
    blur: super::digital::Blur,
    /// Speed and wind travelled (integrated frame by frame, so changing
    /// them changes the motion's speed instead of moving every star).
    sp_ph: Phase,
    wind_ph: Phase,
}

impl Effect for Stars {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let (wf, hf) = (w as f32, h as f32);
        let time = (cx.frame as f64 / cx.frame_rate.max(1.0)) as f32;
        let dt = (1.0 / cx.frame_rate.max(1.0)) as f32;
        let (mode, count, speed, streak, spot, bright, cmode, hue) = (ix(p[0]), (p[1] as usize).clamp(1, 20_000), p[2], p[3].max(0.0), p[4].max(0.0), p[5].max(0.0), ix(p[6]), p[7] / 360.0);
        let (ccx, ccy, depth, twinkle) = (p[8], p[9], p[10].max(0.05), p[11].clamp(0.0, 1.0));
        // distance travelled at `speed` / `wind` so far (s × speed)
        let sp = self.sp_ph.at(cx.frame, speed, dt as f64) as f32;
        let wd = self.wind_ph.at(cx.frame, p[12], dt as f64) as f32;
        let to_px = |x: f32, y: f32| ((x / ASPECT + ccx) * wf - 0.5, (y + ccy) * hf - 0.5);
        self.pts.clear();
        for i in 0..count {
            let hsh = |k: u64| hash01(((i as u64) << 8) ^ k ^ 0x51a7);
            let (r1, r2, r3, r4) = (hsh(1), hsh(2), hsh(3), hsh(4));
            let col = match cmode {
                1 => {
                    // star colours: mostly white, some blue, some orange
                    let t = r4;
                    if t < 0.6 {
                        [1.0, 1.0, 1.0]
                    } else if t < 0.85 {
                        [0.7, 0.8, 1.0]
                    } else {
                        [1.0, 0.8, 0.55]
                    }
                }
                2 => hsl(r4, 0.7, 0.6),
                3 => hsl(hue, 0.8, 0.55),
                _ => [1.0; 3],
            };
            let tw = 1.0 - twinkle * hsh(5 + (time * 12.0) as u64 * 31);
            // (position now, position a moment ago) and brightness
            let (now, before, b) = match mode {
                0 | 1 => {
                    // a star at (x0, y0) on a plane at depth z ∈ (0, 1], flying in
                    let (x0, y0) = ((r1 * 2.0 - 1.0) * ASPECT * 0.5 * depth, (r2 * 2.0 - 1.0) * 0.5 * depth);
                    let z = 1.0 - (r3 + sp * 0.1).rem_euclid(1.0) * 0.98;
                    let zb = (z + speed * 0.1 * dt * streak * 4.0).min(1.0);
                    let pr = |z: f32| (x0 * 0.1 / z, y0 * 0.1 / z);
                    (pr(z), if mode == 0 { pr(zb) } else { pr(z) }, (1.0 - z).powi(2) + 0.05)
                }
                2 => {
                    // snow: each flake at a random depth (layer 0.4…1),
                    // nearer ones faster and brighter
                    let layer = 0.4 + r3 * 0.6;
                    let y = (r2 + sp * 0.1 * layer).rem_euclid(1.0) - 0.5;
                    let x = (r1 + wd * 0.05 * layer + 0.01 * (TAU * (0.3 * time + r4)).sin()).rem_euclid(1.0) - 0.5;
                    let yb = y - speed * 0.1 * dt * layer * streak * 3.0;
                    ((x * ASPECT, y), (x * ASPECT, yb), layer)
                }
                3 => {
                    // drifting: slow wandering (a slow sine per axis)
                    let f = |a: f32, ph: f32| 0.08 * (TAU * (0.07 * sp * (0.5 + a) + ph)).sin();
                    let x = ((r1 + f(r3, r4) + wd * 0.02).rem_euclid(1.0) - 0.5) * ASPECT;
                    let y = (r2 + f(r4, r3) + 0.03 * sp * (r3 - 0.5)).rem_euclid(1.0) - 0.5;
                    ((x, y), (x, y), 0.5 + 0.5 * r3)
                }
                _ => {
                    // burst: out along a random direction, accelerating, fading
                    let a = TAU * r1;
                    let tt = (r2 + sp * 0.1).rem_euclid(1.0);
                    let rr = tt * tt * depth;
                    let rb = ((tt - speed * 0.1 * dt * streak * 4.0).max(0.0)).powi(2) * depth;
                    let (s, c) = a.sin_cos();
                    ((c * rr, s * rr), (c * rb, s * rb), (1.0 - tt).powf(1.5))
                }
            };
            let e = bright * b * tw * 2.0;
            let (x1, y1) = to_px(before.0, before.1);
            let (x2, y2) = to_px(now.0, now.1);
            let c = [col[0] * e, col[1] * e, col[2] * e];
            // a streak: from the earlier position to now (energy spread along)
            self.pts.push(Pt { x: x1, y: y1, c, jump: true });
            self.pts.push(Pt { x: x2, y: y2, c, jump: false });
        }
        // (speed brightness 0: a streak is as bright all along as a dot)
        self.pen.draw(&self.pts, w, h, 0.0);
        self.pen.finish(img, spot, &mut self.blur);
    }
}

fn starfield() -> Box<dyn Module> {
    picfx_with(
        "starfield",
        Category::Motion,
        "Starfield / particle field: stars flying out of the vanishing point (warp: with streaks; or dots), snow falling in parallax layers (wind), drifting particles, or a burst from the centre. Count, speed (negative: backwards), streak length, star size, brightness, colour (white, star colours, random tints, one hue), centre (the vanishing point / burst origin), spread / depth, twinkle, wind (snow / drift).",
        &[],
        &OUT3,
        vec![
            Param::choice("mode", "Mode", STAR_MODES, 0),
            Param::log("count", "Count", 10.0, 20_000.0, 800.0, ""),
            Param::float("speed", "Speed", -10.0, 10.0, 2.0, ""),
            Param::float("streak", "Streak length", 0.0, 4.0, 1.0, ""),
            Param::float("size", "Star size", 0.0, 4.0, 0.7, "px"),
            Param::log("bright", "Brightness", 0.05, 10.0, 1.0, "×"),
            Param::choice("col", "Colour", STAR_COL, 1),
            Param::float("hue", "Hue", 0.0, 360.0, 200.0, "°"),
            Param::float("cx", "Centre X", 0.0, 1.0, 0.5, ""),
            Param::float("cy", "Centre Y", 0.0, 1.0, 0.5, ""),
            Param::log("depth", "Spread", 0.1, 10.0, 1.0, ""),
            Param::float("twinkle", "Twinkle", 0.0, 1.0, 0.0, ""),
            Param::float("wind", "Wind", -5.0, 5.0, 0.0, ""),
        ],
        Box::new(Stars { pen: Pen::new(), pts: Vec::new(), blur: super::digital::Blur::new(), sp_ph: Phase::default(), wind_ph: Phase::default() }),
    )
}

/// The modules of this file: (id, browser name). Category: Motion.
pub fn list() -> Vec<(&'static str, &'static str)> {
    vec![
        ("lissajous", "Lissajous / oscilloscope graphics"),
        ("moire", "Moiré / interference"),
        ("tunnel", "Tunnel / zoom-through"),
        ("starfield", "Starfield / particle field"),
    ]
}

/// Make a module of this file by id (None: not one of them).
pub fn make(kind: &str, _std: &Standard) -> Option<Box<dyn Module>> {
    Some(match kind {
        "lissajous" => lissajous(),
        "moire" => moire(),
        "tunnel" => tunnel(),
        "starfield" => starfield(),
        _ => return None,
    })
}

/// The browser's RGB badges (see `modules::rgb_io`): (RGB in, RGB out),
/// None for ids not of this file.
pub fn rgb_io(id: &str) -> Option<(bool, bool)> {
    match id {
        "lissajous" | "moire" | "tunnel" | "starfield" => Some((false, true)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lit(img: &Img) -> usize {
        img.c[1].iter().filter(|&&v| v > 0.2).count()
    }

    /// A 1 : 1 Lissajous at 90° is a circle: light on a ring, none at the
    /// centre; 0° phase: a diagonal line (much fewer pixels).
    #[test]
    fn lissajous_circle_and_line() {
        let (w, h) = (120, 90);
        let mut fx = Lissajous { pen: Pen::new(), pts: Vec::new(), blur: super::super::digital::Blur::new(), drift_ph: Phase::default(), spin_ph: Phase::default() };
        let mut p: Vec<f32> = vec![0.0, 1.0, 1.0, 0.0, 1.0, 90.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 4000.0, 0.0, 1.0, 1.0, 140.0, 0.8, 3.0, 0.0];
        let mut im = Img::new(w, h);
        fx.run(&mut im, &p, &FxCtx::plain(0, false));
        let centre = im.c[1][45 * w + 60];
        // the ring's top: 0.45 of the height above the centre
        let top = (0..h).map(|y| im.c[1][y * w + 60]).enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
        assert!(centre < 0.05, "centre lit {centre}");
        assert!((top as i32 - (45 - 40) as i32).abs() <= 2 || (top as i32 - (45 + 40) as i32).abs() <= 2, "top at {top}");
        let ring = lit(&im);
        p[5] = 0.0;
        let mut line = Img::new(w, h);
        fx.run(&mut line, &p, &FxCtx::plain(0, false));
        assert!(lit(&line) * 2 < ring, "line {} ring {ring}", lit(&line));
    }

    #[test]
    fn moire_and_tunnel_render() {
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let l = (0..r.lines).find(|&l| r.row_of_line[l] == 200).unwrap();
        // A lines, B rings with a moved centre: values vary across the
        // picture
        let m = Moire { ph: Phases::default(), qc: Prepped::default() };
        let mut p: Vec<f32> = vec![0.0; 21];
        p[1] = 20.0;
        p[5] = 0.5;
        p[6] = 0.5;
        p[7] = 1.0;
        p[8] = 20.0;
        p[12] = 0.56;
        p[13] = 0.5;
        p[17] = 220.0;
        p[18] = 50.0;
        p[19] = 0.7;
        p[20] = 1.0;
        let q = m.prep(&p, &[0.0; 4]);
        let vals: Vec<f32> = (r.act0..r.act1).step_by(5).map(|x| m.px(&q, [0.0; 6], l, x, &r)[1]).collect();
        let (mn, mx) = vals.iter().fold((f32::MAX, f32::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
        assert!(mx - mn > 0.3, "{mn} {mx}");
        // tunnel: dark (fogged) at the vanishing point, lit away from it
        let t = Tunnel { ph: Phases::default(), qc: Prepped::default() };
        let mut tp: Vec<f32> = vec![0.0, 0.0, 0.0, 0.0, 2.0, 8.0, 4.0, 0.5, 0.5, 0.0, 0.0, 1.0, 200.0, 0.0, 0.8, 1.0, 0.3];
        let tq = t.prep(&tp, &[0.0; 4]);
        let lc = (0..r.lines).find(|&l| r.row_of_line[l] == 240).unwrap();
        let mid = (r.act0 + r.act1) / 2;
        let c = t.px(&tq, [0.0; 6], lc, mid, &r);
        let e = t.px(&tq, [0.0; 6], lc, r.act0 + 10, &r);
        assert!(c[2] < 0.1 && e[2] > 0.3, "centre {c:?} edge {e:?}");
        tp[11] = -1.0;
        let tq = t.prep(&tp, &[0.0; 4]);
        let c2 = t.px(&tq, [0.0; 6], lc, mid, &r);
        assert!(c2[0] > 0.8, "no light at the end {c2:?}");
    }

    /// Stars: warp draws something, moving between frames.
    #[test]
    fn stars_move() {
        let (w, h) = (160, 120);
        let mut fx = Stars { pen: Pen::new(), pts: Vec::new(), blur: super::super::digital::Blur::new(), sp_ph: Phase::default(), wind_ph: Phase::default() };
        let p: Vec<f32> = vec![0.0, 300.0, 2.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.5, 0.5, 1.0, 0.0, 0.0];
        let mut a = Img::new(w, h);
        let mut b = Img::new(w, h);
        fx.run(&mut a, &p, &FxCtx::plain(10, false));
        fx.run(&mut b, &p, &FxCtx::plain(11, false));
        let sa: f32 = a.c[0].iter().sum();
        assert!(sa > 1.0, "nothing drawn {sa}");
        let diff: f32 = a.c[0].iter().zip(&b.c[0]).map(|(x, y)| (x - y).abs()).sum();
        assert!(diff > 0.1 * sa, "not moving");
    }
}
