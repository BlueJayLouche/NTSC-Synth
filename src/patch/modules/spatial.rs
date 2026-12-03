//! Frame-store processors (three channels each, e.g. R, G, B — any
//! signals): transform (rotate / zoom / move), mirror / kaleidoscope,
//! scroll / RGB offset, displace.
//!
//! Each input is written into a frame store as it arrives; an output sample
//! reads the store at a transformed picture position. In normal use the
//! whole frame is stored before it is read (no delay, like a digital video
//! effect working on the current picture); inside a 1-sample feedback loop
//! positions not yet written this frame hold last frame's picture. Samples
//! outside the active picture pass the input through (sync and blanking
//! stay intact).

use super::desc;
use crate::patch::{port, Category, Desc, Io, Module, Port, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Transform,
    Mirror,
    Scroll,
    Displace,
}

const EDGES: &[&str] = &["Wrap", "Mirror", "Clamp", "Black"];
const IN3: [Port; 3] = [port("a", "In 1 (R)"), port("b", "In 2 (G)"), port("c", "In 3 (B)")];
const IN5: [Port; 5] = [port("a", "In 1 (R)"), port("b", "In 2 (G)"), port("c", "In 3 (B)"), port("dx", "Displace X"), port("dy", "Displace Y")];
const OUT3: [Port; 3] = [port("a", "Out 1 (R)"), port("b", "Out 2 (G)"), port("c", "Out 3 (B)")];

pub struct Spatial {
    kind: Kind,
    d: Desc,
    p: ParamSet,
    store: [Vec<f32>; 3],
    raster: Option<Raster>,
    fs: f64,
    /// Tick mode: stream position of the run start (`tick_begin`).
    tick_abs: u64,
    /// Read-position cache for constant settings (see `MapCache`).
    cache: Option<MapCache>,
    /// Spin / scroll travelled (see `Travel`).
    tr: Travel,
    /// (v0.8.123) Tick mode: the last rotation angle (bits) and its sine /
    /// cosine (a still angle: not recomputed every sample).
    tk_sc: Option<(u32, (f32, f32))>,
}

/// Spin (°) / scroll (picture sizes) travelled, integrated block by block:
/// at a sample `tau` s into the block the amount is `acc + speed × tau`,
/// and the next block starts from where the last sample got to (a new speed
/// changes the rate, not the position: speed × stream time would leap by
/// Δspeed × time).
#[derive(Clone, Copy, Debug, Default)]
struct Travel {
    acc: [f64; 2],
    /// Stream time (s) of the block start the amounts are at.
    t0: f64,
    /// Speeds at the last sample (carried to the next block).
    sp: [f32; 2],
    init: bool,
}

impl Travel {
    /// A block starts at stream time `t0`.
    fn begin(&mut self, t0: f64) {
        if self.init && t0 >= self.t0 {
            for k in 0..2 {
                self.acc[k] += self.sp[k] as f64 * (t0 - self.t0);
            }
        }
        self.t0 = t0;
        self.init = true;
    }
    /// Amount k at `tau` s into the block with speed `speed`.
    #[inline(always)]
    fn at(&self, k: usize, speed: f32, tau: f64) -> f64 {
        self.acc[k] + speed as f64 * tau
    }
}

/// While a module's settings are constant (no modulation, no spin /
/// scroll speed, no displacement inputs) its read position for each raster
/// sample is the same every frame, so the position math (the expensive
/// part: trig, floors, edge folding) is done once and reused. The cached
/// values are exactly what the per-sample code computes.
struct MapCache {
    /// Parameter values and travelled amounts (bits), and frame length, the
    /// cache was built for.
    key: (Vec<u32>, usize),
    /// Transform / Mirror: per frame position, store index (u32::MAX =
    /// outside) and interpolation fraction.
    full: Vec<(u32, f32)>,
    /// Scroll (separable, per channel): per line sample k the column part
    /// (k0, f), per line the source line (None = outside).
    cols: [Vec<Option<(usize, f32)>>; 3],
    rows: [Vec<Option<usize>>; 3],
}

/// A travelled angle (°, double) reduced to one turn (−360…360°, sign kept).
#[inline(always)]
fn deg360(d: f64) -> f32 {
    (d % 360.0) as f32
}

impl Spatial {
    pub fn new(kind: Kind) -> Self {
        let (id, help, params): (&'static str, &'static str, Vec<Param>) = match kind {
            Kind::Transform => (
                "transform",
                "Rotate, zoom and move the picture (3 channels). Spin rotates continuously (°/s). Edge: what is outside the picture.",
                vec![
                    Param::float("angle", "Angle", -360.0, 360.0, 0.0, "°"),
                    Param::log("zoom", "Zoom", 0.1, 10.0, 1.0, "×"),
                    Param::float("x", "X", -1.0, 1.0, 0.0, ""),
                    Param::float("y", "Y", -1.0, 1.0, 0.0, ""),
                    Param::float("spin", "Spin", -360.0, 360.0, 0.0, "°/s"),
                    Param::choice("edge", "Edge", EDGES, 0),
                ],
            ),
            Kind::Mirror => (
                "mirror",
                "Mirror halves / quarters, or a kaleidoscope with N segments around the centre.",
                vec![
                    Param::choice("mode", "Mode", &["Left -> right", "Right -> left", "Top -> bottom", "Bottom -> top", "Quad", "Kaleidoscope"], 5),
                    Param::int("seg", "Segments", 2, 24, 6),
                    Param::float("angle", "Angle", -180.0, 180.0, 0.0, "°"),
                    Param::float("cx", "Centre X", 0.0, 1.0, 0.5, ""),
                    Param::float("cy", "Centre Y", 0.0, 1.0, 0.5, ""),
                    Param::float("spin", "Spin", -360.0, 360.0, 0.0, "°/s"),
                ],
            ),
            Kind::Scroll => (
                "scroll",
                "Moves each channel separately (RGB offset / colour fringing) plus a common scroll speed (picture widths / heights per second).",
                vec![
                    Param::float("xr", "R / 1 X", -1.0, 1.0, 0.02, ""),
                    Param::float("yr", "R / 1 Y", -1.0, 1.0, 0.0, ""),
                    Param::float("xg", "G / 2 X", -1.0, 1.0, 0.0, ""),
                    Param::float("yg", "G / 2 Y", -1.0, 1.0, 0.0, ""),
                    Param::float("xb", "B / 3 X", -1.0, 1.0, -0.02, ""),
                    Param::float("yb", "B / 3 Y", -1.0, 1.0, 0.0, ""),
                    Param::float("sx", "Speed X", -2.0, 2.0, 0.0, "/s"),
                    Param::float("sy", "Speed Y", -2.0, 2.0, 0.0, "/s"),
                    Param::choice("edge", "Edge", EDGES, 0),
                ],
            ),
            Kind::Displace => (
                "displace",
                "Warps the picture by two signals: each sample reads from (x + amount × DX, y + amount × DY). Patch oscillators, noise or the picture itself.",
                vec![
                    Param::float("ax", "Amount X", -0.5, 0.5, 0.05, ""),
                    Param::float("ay", "Amount Y", -0.5, 0.5, 0.05, ""),
                    Param::choice("edge", "Edge", EDGES, 0),
                ],
            ),
        };
        let ins: &[Port] = if kind == Kind::Displace { &IN5 } else { &IN3 };
        let d = desc(id, Category::Spatial, help, ins, &OUT3, Some(0));
        Spatial { kind, d, p: ParamSet::new(params), store: Default::default(), raster: None, fs: 14.3e6, tick_abs: 0, cache: None, tr: Travel::default(), tk_sc: None }
    }

    /// Source picture position (u, v) for output position (u, v), channel c.
    /// `time` = seconds since the block start (see `Travel`): the travelled
    /// amounts are formed in double and reduced to their period, so a stream
    /// running for hours does not lose precision (in single precision the
    /// time step after a day would be 7.8 ms: visible jumps and tearing).
    /// `sc` = (sin, cos) of the current transform / kaleidoscope angle.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn map(&self, c: usize, u: f32, v: f32, p: &[f32], time: f64, dx: f32, dy: f32, sc: (f32, f32)) -> (f32, f32) {
        const A: f32 = 4.0 / 3.0;
        match self.kind {
            Kind::Transform => {
                let (s, co) = sc;
                let (x, y) = ((u - 0.5) * A - p[2] * A * 0.5, (v - 0.5) - p[3] * 0.5);
                let z = p[1].max(1e-3);
                let (xr, yr) = ((co * x + s * y) / z, (-s * x + co * y) / z);
                (xr / A + 0.5, yr + 0.5)
            }
            Kind::Mirror => {
                let mode = p[0].round() as usize;
                let (cx, cy) = (p[3], p[4]);
                match mode {
                    0 => (if u > cx { 2.0 * cx - u } else { u }, v),
                    1 => (if u < cx { 2.0 * cx - u } else { u }, v),
                    2 => (u, if v > cy { 2.0 * cy - v } else { v }),
                    3 => (u, if v < cy { 2.0 * cy - v } else { v }),
                    4 => (if u > cx { 2.0 * cx - u } else { u }, if v > cy { 2.0 * cy - v } else { v }),
                    _ => {
                        let seg = p[1].round().max(2.0);
                        let (x, y) = ((u - cx) * A, v - cy);
                        let r = (x * x + y * y).sqrt();
                        let a0 = (p[2] + deg360(self.tr.at(0, p[5], time))).to_radians();
                        let mut a = y.atan2(x) - a0;
                        let w = std::f32::consts::TAU / seg;
                        a = a.rem_euclid(w);
                        if a > w * 0.5 {
                            a = w - a;
                        }
                        let a = a + a0;
                        (r * a.cos() / A + cx, r * a.sin() + cy)
                    }
                }
            }
            Kind::Scroll => {
                let (ox, oy) = (p[2 * c], p[2 * c + 1]);
                // wrap / mirror edges repeat every 1 / 2 picture sizes: the
                // travelled distance is reduced mod 2 (exact in double), so
                // it keeps full precision however long the stream runs
                let rep = p[8].round() as usize <= 1;
                let travel = |k: usize, speed: f32| {
                    let d = self.tr.at(k, speed, time);
                    (if rep { d % 2.0 } else { d }) as f32
                };
                (u - ox - travel(0, p[6]), v - oy - travel(1, p[7]))
            }
            Kind::Displace => (u + p[0] * dx, v + p[1] * dy),
        }
    }

    /// Angle (radians) of the rotation / kaleidoscope at `time`.
    #[inline(always)]
    fn angle(&self, p: &[f32], time: f64) -> f32 {
        match self.kind {
            Kind::Transform => (p[0] + deg360(self.tr.at(0, p[4], time))).to_radians(),
            Kind::Mirror => (p[2] + deg360(self.tr.at(0, p[5], time))).to_radians(),
            _ => 0.0,
        }
    }

    fn edge_mode(&self, p: &[f32]) -> usize {
        match self.kind {
            Kind::Transform => p[5].round() as usize,
            Kind::Scroll => p[8].round() as usize,
            Kind::Displace => p[2].round() as usize,
            Kind::Mirror => 2,
        }
    }

    /// Read positions for constant settings `p` (time 0, no displacement):
    /// the same calls the per-sample path makes.
    fn build_cache(&self, r: &Raster, p: &[f32; 16], key: (Vec<u32>, usize)) -> MapCache {
        use rayon::prelude::*;
        let edge = self.edge_mode(p);
        let sc = self.angle(p, 0.0).sin_cos();
        let mut mc = MapCache { key, full: Vec::new(), cols: Default::default(), rows: Default::default() };
        if self.kind == Kind::Scroll {
            // separable: the horizontal source position depends only on the
            // sample in the line, the vertical one only on the line
            for c in 0..3 {
                mc.cols[c] = (0..r.spl)
                    .map(|k| {
                        let su = self.map(c, r.x_tab[k], 0.0, p, 0.0, 0.0, 0.0, sc).0;
                        Self::fold(su, edge).map(|u| Self::col_at(r, u))
                    })
                    .collect();
                mc.rows[c] = (0..r.lines)
                    .map(|l| {
                        let sv = self.map(c, 0.0, r.y_of_line[l], p, 0.0, 0.0, 0.0, sc).1;
                        Self::fold(sv, edge).map(|v| Self::line_at(r, v))
                    })
                    .collect();
            }
        } else {
            let mut full = vec![(u32::MAX, 0.0f32); r.frame_len];
            full.par_chunks_mut(r.spl).enumerate().for_each(|(line, row)| {
                if line >= r.lines {
                    return;
                }
                let v = r.y_of_line[line];
                for (k, e) in row.iter_mut().enumerate() {
                    if r.blank[line * r.spl + k] != 0 {
                        continue;
                    }
                    let (su, sv) = self.map(0, r.x_tab[k], v, p, 0.0, 0.0, 0.0, sc);
                    if let Some((i, f)) = Self::locate(r, su, sv, edge) {
                        *e = (i as u32, f);
                    }
                }
            });
            mc.full = full;
        }
        mc
    }

    /// Read channel c of the store at picture position (u, v).
    #[inline(always)]
    fn read(&self, r: &Raster, c: usize, u: f32, v: f32, edge: usize) -> f32 {
        match Self::locate(r, u, v, edge) {
            Some((i, f)) => self.tap(c, i, f),
            None => 0.0,
        }
    }

    /// Store index and interpolation fraction for picture position (u, v)
    /// (None = outside, for the "Black" edge). Shared by all channels that
    /// read the same position.
    #[inline(always)]
    fn locate(r: &Raster, u: f32, v: f32, edge: usize) -> Option<(usize, f32)> {
        let fix = |t: f32| Self::fold(t, edge);
        let (Some(u), Some(v)) = (fix(u), fix(v)) else { return None };
        let line = Self::line_at(r, v);
        let (k0, f) = Self::col_at(r, u);
        Some((line * r.spl + k0, f))
    }

    /// Edge folding of one coordinate (None = outside, "Black" edge).
    #[inline(always)]
    fn fold(t: f32, edge: usize) -> Option<f32> {
        match edge {
            0 => Some(t - t.floor()),
            1 => {
                let m = t.rem_euclid(2.0);
                Some(if m > 1.0 { 2.0 - m } else { m })
            }
            2 => Some(t.clamp(0.0, 1.0)),
            _ => {
                if (0.0..=1.0).contains(&t) {
                    Some(t)
                } else {
                    None
                }
            }
        }
    }

    /// Source line for a folded vertical position.
    #[inline(always)]
    fn line_at(r: &Raster, v: f32) -> usize {
        let row = ((v * r.height as f32) as usize).min(r.height - 1);
        r.line_of_row[row]
    }

    /// Sample within the line and fraction for a folded horizontal position.
    #[inline(always)]
    fn col_at(r: &Raster, u: f32) -> (usize, f32) {
        let k = r.act0 as f32 + u * (r.act1 - r.act0 - 1) as f32;
        let k0 = k.floor();
        (k0 as usize, k - k0)
    }

    /// Linear interpolation of channel c at (index, fraction).
    #[inline(always)]
    fn tap(&self, c: usize, i: usize, f: f32) -> f32 {
        let s = &self.store[c];
        let a = s[i];
        let b = s[(i + 1).min(s.len() - 1)];
        a + f * (b - a)
    }
}

impl Module for Spatial {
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
        let r = Raster::new(std);
        for s in self.store.iter_mut() {
            *s = vec![0.0; r.frame_len];
        }
        self.raster = Some(r);
        self.fs = std.fs;
    }
    fn process(&mut self, io: &mut Io) {
        let r = self.raster.take().unwrap();
        let n = io.n;
        let pos0 = io.pos0();
        let flen = r.frame_len;
        // 1. store the inputs
        for c in 0..3 {
            if let Some(x) = io.input(c) {
                // ring copy in at most two pieces (no modulo per sample)
                let mut j = 0;
                while j < x.len() {
                    let at = (pos0 + j) % flen;
                    let len = (flen - at).min(x.len() - j);
                    self.store[c][at..at + len].copy_from_slice(&x[j..j + len]);
                    j += len;
                }
            }
        }
        // 2. read transformed. Every output sample depends only on the
        //    (now complete) store and its own position / modulation, so the
        //    block is split across threads; results are identical.
        let np = self.p.0.len();
        let pvs: Vec<_> = (0..np).map(|i| io.pv(&self.p, i)).collect();
        let dxs = io.input(3);
        let dys = io.input(4);
        let ins: [Option<&[f32]>; 3] = [io.input(0), io.input(1), io.input(2)];
        let (abs, fs) = (io.abs, self.fs);
        // Parameters: constant ones are set once, modulated ones per sample.
        let modded: Vec<usize> = (0..np).filter(|&i| !pvs[i].is_const()).collect();
        let mut p0 = [0f32; 16];
        for (i, pv) in pvs.iter().enumerate().take(16) {
            p0[i] = pv.base;
        }
        // Stream time is only used through "speed × time" terms; when those
        // speeds are constant zero the product is +0 / −0 whatever the time,
        // so it is not computed.
        let speed_ix: &[usize] = match self.kind {
            Kind::Transform => &[4],
            Kind::Mirror => &[5],
            Kind::Scroll => &[6, 7],
            Kind::Displace => &[],
        };
        let need_time = speed_ix.iter().any(|&i| modded.contains(&i) || p0[i] != 0.0);
        // travelled amounts: carried on to this block's start
        self.tr.begin(abs as f64 / fs);
        let edge_const = !modded.contains(&match self.kind {
            Kind::Transform => 5,
            Kind::Scroll => 8,
            Kind::Displace => 2,
            Kind::Mirror => usize::MAX,
        });
        const CH: usize = 8192;
        // constant settings: build / reuse the read-position cache
        let cacheable = modded.is_empty() && !need_time && self.kind != Kind::Displace;
        if cacheable {
            // (the amount travelled is part of the settings: speed 0 holds
            // the angle / scroll where it stopped)
            let mut kb: Vec<u32> = p0[..np.min(16)].iter().map(|v| v.to_bits()).collect();
            kb.extend(self.tr.acc.iter().flat_map(|a| {
                let b = a.to_bits();
                [b as u32, (b >> 32) as u32]
            }));
            let key = (kb, flen);
            if self.cache.as_ref().is_none_or(|c| c.key != key) {
                self.cache = Some(self.build_cache(&r, &p0, key));
            }
        } else {
            self.cache = None;
        }
        let mut per: Vec<Vec<&mut [f32]>> = (0..n.div_ceil(CH)).map(|_| Vec::with_capacity(3)).collect();
        for o in io.outs.iter_mut().take(3) {
            for (c, part) in o[..n].chunks_mut(CH).enumerate() {
                per[c].push(part);
            }
        }
        let this = &*self;
        let run = |ci: usize, outs: &mut Vec<&mut [f32]>| {
            let mut p = p0;
            let edge0 = this.edge_mode(&p0);
            let mut last_ang = f32::NAN;
            let mut sc = (0.0f32, 1.0f32);
            let j0 = ci * CH;
            let j1 = (j0 + CH).min(n);
            // raster position, stepped incrementally (no divisions per sample)
            let mut pos = (pos0 + j0) % flen;
            let (mut line, mut k) = (pos / r.spl, pos % r.spl);
            for j in j0..j1 {
                let jj = j - j0;
                if j > j0 {
                    pos += 1;
                    k += 1;
                    if k == r.spl {
                        k = 0;
                        line += 1;
                        if pos == flen {
                            pos = 0;
                            line = 0;
                        }
                    }
                }
                for &i in &modded {
                    p[i] = pvs[i].at(j);
                }
                if r.blank[pos] != 0 {
                    for c in 0..3 {
                        outs[c][jj] = ins[c].map(|s| s[j]).unwrap_or(0.0);
                    }
                    continue;
                }
                if let Some(mc) = &this.cache {
                    if this.kind == Kind::Scroll {
                        for c in 0..3 {
                            outs[c][jj] = match (ins[c].is_some(), mc.rows[c][line], mc.cols[c][k]) {
                                (true, Some(sl), Some((k0, f))) => this.tap(c, sl * r.spl + k0, f),
                                _ => 0.0,
                            };
                        }
                    } else {
                        let (i, f) = mc.full[pos];
                        for c in 0..3 {
                            outs[c][jj] = if ins[c].is_some() && i != u32::MAX { this.tap(c, i as usize, f) } else { 0.0 };
                        }
                    }
                    continue;
                }
                let time = if need_time { j as f64 / fs } else { 0.0 };
                let (u, v) = (r.x_tab[k], r.y_of_line[line]);
                let dx = dxs.map(|s| s[j]).unwrap_or(0.0);
                let dy = dys.map(|s| s[j]).unwrap_or(0.0);
                let edge = if edge_const { edge0 } else { this.edge_mode(&p) };
                let ang = this.angle(&p, time);
                if ang != last_ang {
                    last_ang = ang;
                    sc = ang.sin_cos();
                }
                // the same position for every channel except per-channel scroll
                if this.kind != Kind::Scroll {
                    let (su, sv) = this.map(0, u, v, &p, time, dx, dy, sc);
                    let at = Self::locate(&r, su, sv, edge);
                    for c in 0..3 {
                        outs[c][jj] = match (ins[c].is_some(), at) {
                            (false, _) => 0.0,
                            (true, Some((i, f))) => this.tap(c, i, f),
                            (true, None) => 0.0,
                        };
                    }
                } else {
                    for c in 0..3 {
                        if ins[c].is_none() {
                            outs[c][jj] = 0.0;
                            continue;
                        }
                        let (su, sv) = this.map(c, u, v, &p, time, dx, dy, sc);
                        outs[c][jj] = this.read(&r, c, su, sv, edge);
                    }
                }
            }
        };
        if n >= 4 * CH {
            use rayon::prelude::*;
            per.par_iter_mut().enumerate().for_each(|(ci, outs)| run(ci, outs));
        } else {
            for (ci, outs) in per.iter_mut().enumerate() {
                run(ci, outs);
            }
        }
        // the speeds at the block's last sample carry the motion on
        for (k, &i) in speed_ix.iter().enumerate() {
            self.tr.sp[k] = if n > 0 { pvs[i].at(n - 1) } else { p0[i] };
        }
        self.raster = Some(r);
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
    fn can_tick(&self) -> bool {
        true
    }
    fn tick_begin(&mut self, _std: &Standard, _r: &Raster, abs: u64, _frame: u64) {
        self.tick_abs = abs;
        self.tr.begin(abs as f64 / self.fs);
    }
    fn tick(&mut self, t: &mut Tick, r: &Raster) {
        let pos = t.line * r.spl + t.x;
        for c in 0..3 {
            if t.has_in[c] {
                self.store[c][pos] = t.ins[c];
            }
        }
        if r.blank[pos] != 0 {
            for c in 0..3 {
                t.outs[c] = t.ins[c];
            }
            return;
        }
        let time = t.abs.saturating_sub(self.tick_abs) as f64 / self.fs;
        let (u, v) = (r.x_of(t.x), r.y_of_line[t.line]);
        let p = &t.p;
        // speeds now carry on into the next run
        match self.kind {
            Kind::Transform => self.tr.sp[0] = p[4],
            Kind::Mirror => self.tr.sp[0] = p[5],
            Kind::Scroll => self.tr.sp = [p[6], p[7]],
            Kind::Displace => {}
        }
        let edge = self.edge_mode(p);
        // (v0.8.123) the sine / cosine again while the angle stays the same
        let ang = self.angle(p, time);
        let sc = match self.tk_sc {
            Some((a, sc)) if a == ang.to_bits() => sc,
            _ => {
                let sc = ang.sin_cos();
                self.tk_sc = Some((ang.to_bits(), sc));
                sc
            }
        };
        let mut o = [0.0f32; 3];
        if self.kind == Kind::Scroll {
            for c in 0..3 {
                if t.has_in[c] {
                    let (su, sv) = self.map(c, u, v, p, time, t.ins[3], t.ins[4], sc);
                    o[c] = self.read(r, c, su, sv, edge);
                }
            }
        } else if t.has_in[..3].iter().any(|&h| h) {
            // (v0.8.123) the same position for every channel: mapped and
            // located once (as the block path), read per channel
            let (su, sv) = self.map(0, u, v, p, time, t.ins[3], t.ins[4], sc);
            if let Some((i, f)) = Self::locate(r, su, sv, edge) {
                for c in 0..3 {
                    if t.has_in[c] {
                        o[c] = self.tap(c, i, f);
                    }
                }
            }
        }
        t.outs[..3].copy_from_slice(&o);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Spin / scroll carry on from where they are when the speed changes
    /// (no leap by Δspeed × stream time).
    #[test]
    fn travel_carries_on_at_a_new_speed() {
        let mut t = Travel::default();
        t.begin(100.0);
        assert_eq!(t.at(0, 90.0, 0.5), 45.0);
        t.sp[0] = 90.0;
        t.begin(101.0);
        assert_eq!(t.at(0, 90.0, 0.0), 90.0);
        // turned down to 10 °/s: 90° + 5°, not 10 × 101 s
        assert_eq!(t.at(0, 10.0, 0.5), 95.0);
        // a stream restart (time going back) keeps the amount
        t.sp[0] = 10.0;
        t.begin(0.0);
        assert_eq!(t.at(0, 10.0, 0.0), 90.0);
    }
}
