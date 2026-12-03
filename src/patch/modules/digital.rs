//! Digital picture effects (on R, G, B): blur, mosaic, JPEG compression
//! artefacts, datamosh, 3×3 convolution, edges, degrader, dither, temporal
//! filter, chemical oscillator; and `PicFx`, the raster <-> picture wrapper
//! other picture modules use too.
//!
//! They work on the picture, not the waveform: each frame the three raster
//! planes are sampled into a 720-pixel-wide picture (both fields woven), the
//! effect runs on that, and the result is put back on the raster (as the
//! picture devices do). Parameters (and their modulation jacks) are read once
//! per frame, at its first sample. Like every whole-frame module, a feedback
//! loop through one of these steps by frames.

use super::{desc, hash01};
use crate::patch::{port, Category, Desc, Io, Module, Port, Raster};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use rayon::prelude::*;

const IN3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];
const IN3K: [Port; 4] = [port("r", "R"), port("g", "G"), port("b", "B"), port("key", "Keyframe")];
const OUT3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];

/// A picture: three planes (R, G, B), row-major, `w` × `h`.
#[derive(Clone, Default)]
pub struct Img {
    pub w: usize,
    pub h: usize,
    pub c: [Vec<f32>; 3],
    /// Optional 4th plane (a matte / key) for effects with a 4th output.
    pub aux: Vec<f32>,
    /// Optional outputs 4–6 (three more planes: the temporal filter's
    /// high-pass R, G, B).
    pub more: [Vec<f32>; 3],
    /// Picture inputs after the first three (in port order, the trigger
    /// input left out): their planes, empty when unpatched.
    pub ext: Vec<Vec<f32>>,
}

impl Img {
    pub fn new(w: usize, h: usize) -> Self {
        Img { w, h, c: [vec![0.0; w * h], vec![0.0; w * h], vec![0.0; w * h]], aux: vec![0.0; w * h], more: Default::default(), ext: Vec::new() }
    }
    /// Bilinear read of all three planes at (x, y), edges clamped.
    #[inline(always)]
    pub fn bilinear3(&self, x: f32, y: f32) -> [f32; 3] {
        let x = x.clamp(0.0, (self.w - 1) as f32);
        let y = y.clamp(0.0, (self.h - 1) as f32);
        let (x0, y0) = (x as usize, y as usize);
        let (x1, y1) = ((x0 + 1).min(self.w - 1), (y0 + 1).min(self.h - 1));
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let (i00, i01, i10, i11) = (y0 * self.w + x0, y0 * self.w + x1, y1 * self.w + x0, y1 * self.w + x1);
        let mut o = [0f32; 3];
        for (c, v) in o.iter_mut().enumerate() {
            let p = &self.c[c];
            let a = p[i00] + fx * (p[i01] - p[i00]);
            let b = p[i10] + fx * (p[i11] - p[i10]);
            *v = a + fy * (b - a);
        }
        o
    }

    /// Bilinear read of plane `c` at (x, y), edges clamped.
    #[inline(always)]
    pub fn bilinear(&self, c: usize, x: f32, y: f32) -> f32 {
        let x = x.clamp(0.0, (self.w - 1) as f32);
        let y = y.clamp(0.0, (self.h - 1) as f32);
        let (x0, y0) = (x as usize, y as usize);
        let (x1, y1) = ((x0 + 1).min(self.w - 1), (y0 + 1).min(self.h - 1));
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let p = &self.c[c];
        let a = p[y0 * self.w + x0] + fx * (p[y0 * self.w + x1] - p[y0 * self.w + x0]);
        let b = p[y1 * self.w + x0] + fx * (p[y1 * self.w + x1] - p[y1 * self.w + x0]);
        a + fy * (b - a)
    }
}

/// What an effect gets besides the picture.
pub struct FxCtx<'a> {
    /// Stream frame number.
    pub frame: u64,
    /// The Keyframe / trigger input rose this frame.
    pub trig: bool,
    /// Per picture row: when the beam scans it, as a fraction of the frame
    /// period from the frame's start (both fields: interlaced rows of the
    /// second field come half a frame later). Empty: unknown (tests).
    pub row_t: &'a [f32],
    /// Frames per second of the standard.
    pub frame_rate: f64,
    /// The 4th output (`Img::aux`) is patched (effects may skip it).
    pub aux_used: bool,
    /// The signal standard and each picture row's frame line (transmission
    /// order), for effects that model the signal itself (subcarrier phase,
    /// levels). None / empty: unknown (tests).
    pub std: Option<&'a Standard>,
    pub line_of_row: &'a [usize],
    /// The inputs as raster signals (whole lines, sync and burst included),
    /// for effects that decode a signal themselves. None: tests.
    pub raw: Option<RawIn<'a>>,
}

/// A frame of the module's inputs as raster samples.
pub struct RawIn<'a> {
    /// Per input (None: unpatched), the block (one frame, from `pos0`).
    pub ins: Vec<Option<&'a [f32]>>,
    /// Frame position of the block's first sample, its stream sample index.
    pub pos0: usize,
    pub abs: u64,
    pub frame_len: usize,
    pub spl: usize,
    /// Per picture column: raster sample k0 and fraction (to k0 + 1).
    pub col: &'a [(usize, f32)],
}

impl RawIn<'_> {
    /// Block index of frame position `i` (line · spl + k).
    #[inline(always)]
    pub fn idx(&self, i: usize) -> usize {
        (i + self.frame_len - self.pos0 % self.frame_len) % self.frame_len
    }
    /// Stream sample index of frame position `i`.
    #[inline(always)]
    pub fn abs_of(&self, i: usize) -> u64 {
        self.abs + self.idx(i) as u64
    }
}

impl FxCtx<'_> {
    /// A context without raster timing (tests): rows scanned top to bottom
    /// over the frame, 29.97 frames/s.
    pub fn plain(frame: u64, trig: bool) -> FxCtx<'static> {
        FxCtx { frame, trig, row_t: &[], frame_rate: 30000.0 / 1001.0, aux_used: true, std: None, line_of_row: &[], raw: None }
    }
    /// Scan time of row `y` of `h` (fraction of the frame period).
    pub fn row_time(&self, y: usize, h: usize) -> f32 {
        self.row_t.get(y).copied().unwrap_or((y as f32 + 0.5) / h.max(1) as f32)
    }
}

/// A digital picture effect: one frame in place.
pub trait Effect: Send {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx);
    fn reset(&mut self) {}
    /// Text settings of the node (text, font name…; see `Module::set_data`).
    fn set_data(&mut self, _s: &str) {}
    /// Live values for the module face (`Module::take_viz`).
    fn viz(&mut self) -> Option<crate::patch::Viz> {
        None
    }
}

/// Module wrapper: raster <-> picture, parameters once per frame.
pub struct PicFx {
    d: Desc,
    p: ParamSet,
    fx: Box<dyn Effect>,
    raster: Option<Raster>,
    img: Img,
    /// Per picture column: raster sample (k0) and fraction.
    col: Vec<(usize, f32)>,
    /// Per line sample: picture columns (i0, i1) and fraction.
    lin: Vec<(usize, usize, f32)>,
    trig_prev: f32,
    /// Per row: scan time in the frame (see `FxCtx::row_t`), frame rate.
    row_t: Vec<f32>,
    frame_rate: f64,
    std: Option<Standard>,
}

impl PicFx {
    fn new(d: Desc, p: ParamSet, fx: Box<dyn Effect>) -> Self {
        PicFx { d, p, fx, raster: None, img: Img::default(), col: Vec::new(), lin: Vec::new(), trig_prev: 0.0, row_t: Vec::new(), frame_rate: 29.97, std: None }
    }
    /// (v0.8.163) The module's effect itself: the Help tab's figures run a new module's effect
    /// on a test picture with the settings shown (what the module does to that picture).
    pub fn effect_mut(&mut self) -> &mut dyn Effect {
        &mut *self.fx
    }
}

impl Module for PicFx {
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
        let (w, spl) = (r.width, r.spl);
        // sampling tables (the same interpolation as Raster::to_fields /
        // rasterize, precomputed)
        self.col = (0..w)
            .map(|x| {
                let k = r.k_of_px(x as f64);
                let k0 = k.floor().clamp(0.0, (spl - 2) as f64);
                (k0 as usize, (k - k0).clamp(0.0, 1.0) as f32)
            })
            .collect();
        self.lin = (0..spl)
            .map(|k| {
                let x = r.px_of_k[k];
                let (i0, f) = if x <= 0.0 {
                    (0usize, 0.0f32)
                } else if x as usize >= w - 1 {
                    (w - 1, 0.0)
                } else {
                    (x as usize, (x - (x as usize) as f64) as f32)
                };
                (i0, (i0 + 1).min(w - 1), f)
            })
            .collect();
        self.img = Img::new(w, r.height);
        // when the beam scans each row: its frame line (lines are numbered
        // in transmission order) at mid-line
        self.row_t = (0..r.height).map(|row| (r.line_of_row[row] as f32 + 0.5) / r.lines as f32).collect();
        self.frame_rate = std.frame_rate;
        self.std = Some(std.clone());
        self.raster = Some(r);
        self.fx.reset();
    }
    fn process(&mut self, io: &mut Io) {
        let r = self.raster.as_ref().unwrap();
        let (w, spl) = (r.width, r.spl);
        let pos0 = io.pos0();
        // only whole frames make a picture (loops through this step by frames)
        // ((v0.8.157) no frame of zeros for an unpatched input: it was never read — such a
        // plane is zeroed below without sampling)
        let at = |plane: &[f32], i: usize| -> f32 {
            // frame position i -> block index
            let j = (i + r.frame_len - pos0) % r.frame_len;
            plane.get(j).copied().unwrap_or(0.0)
        };
        // (v0.8.157) one picture row from its line: the line's block index found once (the
        // `at` mapping of its first sample) and the line read as a slice — the same samples
        // `at` gives (frame positions base + k, k < spl, are block indices jl + k while the
        // line does not run over the block's end), the same arithmetic. Before, two `%` and
        // a bounds-checked read per tap (≈ 7–9 ms a module a frame). A line that runs over
        // the block's end (a block not starting on a line: the frame wraps inside it) or past
        // a short input: per sample through `at`, as before.
        let row_in = |src: &[f32], row: usize, dst: &mut [f32], col: &[(usize, f32)]| {
            let base = r.line_of_row[row] * spl;
            let jl = (base + r.frame_len - pos0) % r.frame_len;
            if jl + spl <= src.len().min(r.frame_len) {
                let line = &src[jl..jl + spl];
                for (d, &(k0, f)) in dst.iter_mut().zip(col) {
                    let a = line[k0];
                    let b = line[k0 + 1];
                    *d = a + f * (b - a);
                }
            } else {
                for (d, &(k0, f)) in dst.iter_mut().zip(col) {
                    let a = at(src, base + k0);
                    let b = at(src, base + k0 + 1);
                    *d = a + f * (b - a);
                }
            }
        };
        // 1. raster -> picture
        let col = &self.col;
        for c in 0..3 {
            // (an unpatched input: zeros, no sampling — generators)
            let Some(src) = io.input(c) else {
                self.img.c[c].par_iter_mut().with_min_len(16384).for_each(|v| *v = 0.0);
                continue;
            };
            self.img.c[c].par_chunks_mut(w).enumerate().for_each(|(row, dst)| row_in(src, row, dst, col));
        }
        // more picture inputs (not the trigger): into `ext`
        let tix = self.d.ins.iter().position(|p| matches!(p.key, "key" | "reset" | "trig"));
        let extra: Vec<usize> = (3..self.d.ins.len()).filter(|&k| Some(k) != tix).collect();
        self.img.ext.resize(extra.len(), Vec::new());
        for (e, &k) in extra.iter().enumerate() {
            let pl = &mut self.img.ext[e];
            match io.input(k) {
                Some(src) => {
                    pl.resize(w * self.img.h, 0.0);
                    // ((v0.8.157) by rows, as R, G, B above)
                    pl.par_chunks_mut(w).enumerate().for_each(|(row, dst)| row_in(src, row, dst, col));
                }
                None => pl.clear(),
            }
        }
        // 2. the effect (parameters at the frame's first sample)
        let p: Vec<f32> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i).at(0)).collect();
        let mut trig = false;
        // the trigger input: Keyframe / Reset (by key, wherever it sits)
        let ti = self.d.ins.iter().position(|p| matches!(p.key, "key" | "reset" | "trig"));
        if let Some(t) = ti.and_then(|i| io.input(i)) {
            for &v in t {
                if self.trig_prev < 0.5 && v >= 0.5 {
                    trig = true;
                }
                self.trig_prev = v;
            }
        }
        let aux_used = io.used.get(3).copied().unwrap_or(false);
        let raw = RawIn { ins: (0..self.d.ins.len()).map(|k| io.input(k)).collect(), pos0, abs: io.abs, frame_len: r.frame_len, spl, col: &self.col };
        let cx = FxCtx { frame: io.frame, trig, row_t: &self.row_t, frame_rate: self.frame_rate, aux_used, std: self.std.as_ref(), line_of_row: &r.line_of_row, raw: Some(raw) };
        self.fx.run(&mut self.img, &p, &cx);
        // 3. picture -> raster (lines without picture: 0)
        let (img, lin) = (&self.img, &self.lin);
        let six = io.outs.len() == 6;
        let flen = r.frame_len;
        for (c, out) in io.outs.iter_mut().enumerate().take(6) {
            // (v0.8.157) an output no cable takes (`Io::used`: the engine gives it a scratch
            // buffer nobody reads, as `fx.rs`' modules and others skip theirs) is not made
            if !io.used.get(c).copied().unwrap_or(true) {
                continue;
            }
            let pl = match c {
                0..=2 => &img.c[c],
                3 if !six => &img.aux,
                _ => &img.more[c - 3],
            };
            if pl.len() < w * img.h {
                out.fill(0.0);
                continue;
            }
            // (v0.8.157) by runs of a line: sample j is frame position (pos0 + j) % frame_len
            // as before, found once per chunk and then stepped (the frame is whole lines:
            // a run ends at its line's end, the frame's end wrapping to 0) — no `%` / `/` per
            // sample; each sample the same interpolation of the same row as before. Chunks of
            // 8 lines in parallel (was 4096 samples).
            out.par_chunks_mut(8 * spl).enumerate().for_each(|(ci, o)| {
                let mut i = (pos0 + ci * 8 * spl) % flen;
                let mut j = 0;
                while j < o.len() {
                    let (line, k0) = (i / spl, i % spl);
                    let len = (spl - k0).min(o.len() - j);
                    let seg = &mut o[j..j + len];
                    let row = r.row_of_line[line];
                    if row < 0 {
                        seg.fill(0.0);
                    } else {
                        let s = &pl[row as usize * w..(row as usize + 1) * w];
                        for (d, &(i0, i1, f)) in seg.iter_mut().zip(&lin[k0..k0 + len]) {
                            *d = s[i0] + (s[i1] - s[i0]) * f;
                        }
                    }
                    j += len;
                    i += len;
                    if i == flen {
                        i = 0;
                    }
                }
            });
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
    fn set_data(&mut self, s: &str) {
        self.fx.set_data(s);
    }
    fn take_viz(&mut self) -> Option<crate::patch::Viz> {
        self.fx.viz()
    }
}

fn picfx(id: &'static str, help: &'static str, ins: &[Port], params: Vec<Param>, fx: Box<dyn Effect>) -> Box<dyn Module> {
    picfx_with(id, Category::Digital, help, ins, &OUT3, params, fx)
}

/// A picture-effect module with its own category and outputs (R, G, B and
/// optionally a 4th: the effect's `aux` plane, or 4–6: its `more` planes).
pub fn picfx_with(id: &'static str, cat: Category, help: &'static str, ins: &[Port], outs: &[Port], params: Vec<Param>, fx: Box<dyn Effect>) -> Box<dyn Module> {
    let mut d = desc(id, cat, help, ins, outs, Some(0));
    d.frame_only = true;
    Box::new(PicFx::new(d, ParamSet::new(params), fx))
}

// ---------------------------------------------------------------------------
// Blur
// ---------------------------------------------------------------------------

/// Box blur of every row (radius r, edges clamped), src -> dst.
fn box_rows(src: &[f32], dst: &mut [f32], w: usize, r: usize) {
    if r == 0 {
        dst.copy_from_slice(src);
        return;
    }
    let inv = 1.0 / (2 * r + 1) as f64;
    // (v0.8.158) four rows per task, run side by side (`box_rows4`): their f64 running sums
    // are independent chains, so the core overlaps them instead of waiting on one add per
    // pixel; each row's own sequence of operations is unchanged
    dst.par_chunks_mut(4 * w).zip(src.par_chunks(4 * w)).for_each(|(d, s)| box_rows4(s, d, w, r, inv));
}

/// One row of `box_rows` with the edges clamped per tap (the reference form).
fn box_row(s: &[f32], d: &mut [f32], w: usize, r: usize, inv: f64) {
    let at = |i: isize| s[i.clamp(0, w as isize - 1) as usize] as f64;
    let mut acc: f64 = (-(r as isize)..=r as isize).map(at).sum();
    for x in 0..w {
        d[x] = (acc * inv) as f32;
        acc += at(x as isize + r as isize + 1) - at(x as isize - r as isize);
    }
}

/// (v0.8.158) `box_row` on four rows at once (`s`, `d`: up to 4 rows of `w`). With w ≥ 2r + 2
/// the clamps are resolved per region instead of per tap: for x < r the leaving tap
/// (x − r) clamps to s[0] while the entering one (x + r + 1 ≤ 2r < w − 1) is inside; for
/// r ≤ x < w − r − 1 both are inside; beyond, the entering tap clamps to s[w − 1] and the
/// leaving one (x − r ≥ w − 2r − 1 ≥ 1) is inside — the same samples `at` reads, so every
/// row's `d[x] = acc·inv; acc += at(x+r+1) − at(x−r)` sequence, and its start (`box_row`'s
/// sum), are exactly the reference's. Fewer rows, or a radius ≥ half the row: `box_row`.
fn box_rows4(s: &[f32], d: &mut [f32], w: usize, r: usize, inv: f64) {
    if d.len() != 4 * w || w < 2 * r + 2 {
        for (d, s) in d.chunks_mut(w).zip(s.chunks(w)) {
            box_row(s, d, w, r, inv);
        }
        return;
    }
    let init = |s: &[f32]| -> f64 { (-(r as isize)..=r as isize).map(|i| s[i.clamp(0, w as isize - 1) as usize] as f64).sum() };
    let (s0, s1, s2, s3) = (&s[..w], &s[w..2 * w], &s[2 * w..3 * w], &s[3 * w..4 * w]);
    let (d0, rest) = d.split_at_mut(w);
    let (d1, rest) = rest.split_at_mut(w);
    let (d2, d3) = rest.split_at_mut(w);
    let (mut a0, mut a1, mut a2, mut a3) = (init(s0), init(s1), init(s2), init(s3));
    // left edge: the leaving tap is s[0]
    for x in 0..r {
        d0[x] = (a0 * inv) as f32;
        a0 += s0[x + r + 1] as f64 - s0[0] as f64;
        d1[x] = (a1 * inv) as f32;
        a1 += s1[x + r + 1] as f64 - s1[0] as f64;
        d2[x] = (a2 * inv) as f32;
        a2 += s2[x + r + 1] as f64 - s2[0] as f64;
        d3[x] = (a3 * inv) as f32;
        a3 += s3[x + r + 1] as f64 - s3[0] as f64;
    }
    // interior: x = r + i, entering s[x + r + 1] = hi[i], leaving s[x − r] = lo[i]
    let m = w - 2 * r - 1;
    let (lo0, hi0, o0) = (&s0[..m], &s0[2 * r + 1..2 * r + 1 + m], &mut d0[r..r + m]);
    let (lo1, hi1, o1) = (&s1[..m], &s1[2 * r + 1..2 * r + 1 + m], &mut d1[r..r + m]);
    let (lo2, hi2, o2) = (&s2[..m], &s2[2 * r + 1..2 * r + 1 + m], &mut d2[r..r + m]);
    let (lo3, hi3, o3) = (&s3[..m], &s3[2 * r + 1..2 * r + 1 + m], &mut d3[r..r + m]);
    for i in 0..m {
        o0[i] = (a0 * inv) as f32;
        a0 += hi0[i] as f64 - lo0[i] as f64;
        o1[i] = (a1 * inv) as f32;
        a1 += hi1[i] as f64 - lo1[i] as f64;
        o2[i] = (a2 * inv) as f32;
        a2 += hi2[i] as f64 - lo2[i] as f64;
        o3[i] = (a3 * inv) as f32;
        a3 += hi3[i] as f64 - lo3[i] as f64;
    }
    // right edge: the entering tap is s[w − 1]
    for x in w - r - 1..w {
        d0[x] = (a0 * inv) as f32;
        a0 += s0[w - 1] as f64 - s0[x - r] as f64;
        d1[x] = (a1 * inv) as f32;
        a1 += s1[w - 1] as f64 - s1[x - r] as f64;
        d2[x] = (a2 * inv) as f32;
        a2 += s2[w - 1] as f64 - s2[x - r] as f64;
        d3[x] = (a3 * inv) as f32;
        a3 += s3[w - 1] as f64 - s3[x - r] as f64;
    }
}

fn transpose(src: &[f32], dst: &mut [f32], w: usize, h: usize) {
    dst.par_chunks_mut(h).enumerate().for_each(|(x, col)| {
        for (y, v) in col.iter_mut().enumerate() {
            *v = src[y * w + x];
        }
    });
}

/// Box radii of three passes approximating a Gaussian of `sigma`.
pub(crate) fn gauss_boxes(sigma: f32) -> [usize; 3] {
    let n = 3.0;
    let wi = (12.0 * sigma * sigma / n + 1.0).sqrt();
    let mut wl = wi.floor() as i32;
    if wl % 2 == 0 {
        wl -= 1;
    }
    let wu = wl + 2;
    let m = ((12.0 * sigma * sigma - n * (wl * wl) as f32 - 4.0 * n * wl as f32 - 3.0 * n) / (-4.0 * wl as f32 - 4.0)).round() as i32;
    let mut out = [0usize; 3];
    for (i, o) in out.iter_mut().enumerate() {
        let s = if (i as i32) < m { wl } else { wu };
        *o = ((s.max(1) - 1) / 2) as usize;
    }
    out
}

pub(crate) struct Blur {
    tmp: Vec<f32>,
    tmp2: Vec<f32>,
}

impl Blur {
    pub(crate) fn new() -> Self {
        Blur { tmp: Vec::new(), tmp2: Vec::new() }
    }
    /// Gaussian blur (three box passes) of one plane, `sx` / `sy` pixels.
    pub(crate) fn gauss(&mut self, p: &mut [f32], w: usize, h: usize, sx: f32, sy: f32) {
        let (hr, vr) = (if sx > 0.3 { gauss_boxes(sx) } else { [0; 3] }, if sy > 0.3 { gauss_boxes(sy) } else { [0; 3] });
        self.separable(p, w, h, &hr, &vr);
    }
    /// Separable blur of one plane: horizontal radii then vertical radii.
    pub(crate) fn separable(&mut self, p: &mut [f32], w: usize, h: usize, hr: &[usize], vr: &[usize]) {
        self.tmp.resize(w * h, 0.0);
        self.tmp2.resize(w * h, 0.0);
        // (v0.8.158) the horizontal passes alternate between the two scratch planes instead of
        // copying each result back into `p` (`cur`: 0 = p, 1 = tmp, 2 = tmp2 holds the
        // picture); a radius-0 pass (a copy) is skipped — the same planes, without the copies
        let mut cur = 0u8;
        for &r in hr {
            if r == 0 {
                continue;
            }
            cur = match cur {
                0 => {
                    box_rows(p, &mut self.tmp, w, r);
                    1
                }
                1 => {
                    box_rows(&self.tmp, &mut self.tmp2, w, r);
                    2
                }
                _ => {
                    box_rows(&self.tmp2, &mut self.tmp, w, r);
                    1
                }
            };
        }
        if vr.iter().any(|&r| r > 0) {
            match cur {
                0 => transpose(p, &mut self.tmp, w, h),
                1 => {
                    transpose(&self.tmp, &mut self.tmp2, w, h);
                    std::mem::swap(&mut self.tmp, &mut self.tmp2);
                }
                _ => transpose(&self.tmp2, &mut self.tmp, w, h),
            }
            for &r in vr {
                if r == 0 {
                    continue; // (v0.8.158) a copy: skipped
                }
                box_rows(&self.tmp, &mut self.tmp2, h, r);
                std::mem::swap(&mut self.tmp, &mut self.tmp2);
            }
            transpose(&self.tmp, p, h, w);
        } else if cur == 1 {
            p.copy_from_slice(&self.tmp);
        } else if cur == 2 {
            p.copy_from_slice(&self.tmp2);
        }
    }
}

impl Effect for Blur {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (mode, radius, angle, cx, cy, mix) = (p[0].round() as usize, p[1].max(0.0), p[2].to_radians(), p[3], p[4], p[5].clamp(0.0, 1.0));
        if radius <= 0.0 || mix <= 0.0 {
            return;
        }
        let (w, h) = (img.w, img.h);
        let orig = if mix < 1.0 { Some(img.clone()) } else { None };
        let g = gauss_boxes(radius);
        let bx = radius.round() as usize;
        match mode {
            0 | 1 | 2 | 3 => {
                let (hr, vr): (Vec<usize>, Vec<usize>) = match mode {
                    0 => (g.to_vec(), g.to_vec()),
                    1 => (vec![bx], vec![bx]),
                    2 => (g.to_vec(), vec![]),
                    _ => (vec![], g.to_vec()),
                };
                for c in 0..3 {
                    let mut pl = std::mem::take(&mut img.c[c]);
                    self.separable(&mut pl, w, h, &hr, &vr);
                    img.c[c] = pl;
                }
            }
            _ => {
                // tap blurs: directional, radial (zoom), spin. Long blurs run
                // as three 8-tap passes of growing extent (1/16, 1/4, 1): a
                // smooth kernel at a third of the taps, without the stepped
                // copies a few wide taps would leave.
                let full = ((radius * 2.0).ceil() as usize).clamp(4, 64);
                let passes: Vec<(f32, usize)> = if full <= 16 { vec![(1.0, full)] } else { vec![(1.0 / 16.0, 8), (0.25, 8), (1.0, 8)] };
                let (ccx, ccy) = (cx * (w - 1) as f32, cy * (h - 1) as f32);
                let (dx, dy) = (angle.cos(), angle.sin());
                let spin = radius / (0.5 * h as f32);
                for (ext, taps) in passes {
                    // per tap: the map (x, y) -> centre + M·(x − centre) + offset
                    let tab: Vec<[f32; 6]> = (0..taps)
                        .map(|t| {
                            let u = (t as f32 / (taps - 1) as f32 - 0.5) * ext; // −½ … ½ of this pass
                            match mode {
                                4 => [1.0, 0.0, 0.0, 1.0, dx * u * 2.0 * radius, dy * u * 2.0 * radius],
                                5 => {
                                    let k = 1.0 + u * radius / 50.0;
                                    [k, 0.0, 0.0, k, 0.0, 0.0]
                                }
                                _ => {
                                    let (sn, cs) = (u * spin).sin_cos();
                                    [cs, -sn, sn, cs, 0.0, 0.0]
                                }
                            }
                        })
                        .collect();
                    let src = img.clone();
                    let inv = 1.0 / taps as f32;
                    let (p0, rest) = img.c.split_at_mut(1);
                    let (p1, p2) = rest.split_at_mut(1);
                    p0[0].par_chunks_mut(w).zip(p1[0].par_chunks_mut(w)).zip(p2[0].par_chunks_mut(w)).enumerate().for_each(|(y, ((r0, r1), r2))| {
                        let ry = y as f32 - ccy;
                        for x in 0..w {
                            let rx = x as f32 - ccx;
                            let mut acc = [0f32; 3];
                            for m in &tab {
                                let v = src.bilinear3(ccx + m[0] * rx + m[1] * ry + m[4], ccy + m[2] * rx + m[3] * ry + m[5]);
                                acc[0] += v[0];
                                acc[1] += v[1];
                                acc[2] += v[2];
                            }
                            r0[x] = acc[0] * inv;
                            r1[x] = acc[1] * inv;
                            r2[x] = acc[2] * inv;
                        }
                    });
                }
            }
        }
        if let Some(o) = orig {
            for c in 0..3 {
                for (v, a) in img.c[c].iter_mut().zip(&o.c[c]) {
                    *v = a + mix * (*v - a);
                }
            }
        }
    }
}

pub fn blur() -> Box<dyn Module> {
    picfx(
        "blur",
        "Blur the picture: Gaussian, Box, Horizontal or Vertical only, Directional (along the angle), Radial (zoom from the centre) or Spin (around the centre). Radius in pixels (radial: zoom strength, spin: arc). Mix = dry / wet.",
        &IN3,
        vec![
            Param::choice("mode", "Type", &["Gaussian", "Box", "Horizontal", "Vertical", "Directional", "Radial (zoom)", "Spin"], 0),
            Param::float("radius", "Radius", 0.0, 64.0, 3.0, "px"),
            Param::float("angle", "Angle", -180.0, 180.0, 0.0, "°"),
            Param::float("cx", "Centre X", 0.0, 1.0, 0.5, ""),
            Param::float("cy", "Centre Y", 0.0, 1.0, 0.5, ""),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
        ],
        Box::new(Blur { tmp: Vec::new(), tmp2: Vec::new() }),
    )
}

// ---------------------------------------------------------------------------
// Mosaic
// ---------------------------------------------------------------------------

struct Mosaic {
    sum: Vec<[f64; 3]>,
    cnt: Vec<u32>,
    cell: Vec<u32>,
    /// (v0.8.158) kept between frames: per pixel the distance from its cell's centre; per
    /// cell its average colour (and centre, "sample" mode)
    dist: Vec<f32>,
    avg: Vec<[f32; 3]>,
    centre: Vec<(f32, f32)>,
    /// (v0.8.159) "sample" mode's copy of the input picture (its planes), kept between frames
    src: Img,
}

impl Effect for Mosaic {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (mode, size, aspect, gap, ox, oy) = (p[0].round() as usize, p[1].max(1.0), p[2].clamp(0.1, 10.0), p[3].clamp(0.0, 0.9), p[4], p[5]);
        let (w, h) = (img.w, img.h);
        let (cw, ch) = (size, size * aspect);
        let (ox, oy) = (ox * cw, oy * ch);
        // cell of each pixel: (index, distance from the cell centre / cell
        // half-size for the gap / dot shape)
        let ncx = (w as f32 / cw).ceil() as i64 + 3;
        let ncy = (h as f32 / ch).ceil() as i64 + 3;
        let locate = |x: f32, y: f32| -> (u32, f32, (f32, f32)) {
            let (x, y) = (x + ox, y + oy);
            match mode {
                2 => {
                    // hexagons (pointy top), cell width cw
                    let s = cw / 3f32.sqrt();
                    let q = (3f32.sqrt() / 3.0 * x - y / 3.0) / s;
                    let r = (2.0 / 3.0 * y) / (s * aspect);
                    let (mut rq, mut rr, rs) = (q.round(), r.round(), (-q - r).round());
                    let (dq, dr, ds) = ((rq - q).abs(), (rr - r).abs(), (rs + q + r).abs());
                    if dq > dr && dq > ds {
                        rq = -rr - rs;
                    } else if dr > ds {
                        rr = -rq - rs;
                    }
                    let id = ((rr as i64 + 2).rem_euclid(ncy * 2)) * (ncx * 2) + (rq as i64 + (rr as i64) / 2 + 2).rem_euclid(ncx * 2);
                    let ccx = s * 3f32.sqrt() * (rq + rr / 2.0) - ox;
                    let ccy = s * aspect * 1.5 * rr - oy;
                    (id as u32, 0.0, (ccx, ccy))
                }
                _ => {
                    let row = (y / ch).floor();
                    let shift = if mode == 3 && (row as i64).rem_euclid(2) == 1 { 0.5 * cw } else { 0.0 };
                    let col = ((x + shift) / cw).floor();
                    let (fx, fy) = ((x + shift) / cw - col, y / ch - row);
                    let d = if mode == 4 {
                        ((fx - 0.5).powi(2) + (fy - 0.5).powi(2)).sqrt() * 2.0
                    } else {
                        (fx - 0.5).abs().max((fy - 0.5).abs()) * 2.0
                    };
                    let id = (row as i64 + 1).rem_euclid(ncy) * ncx + (col as i64 + 1).rem_euclid(ncx);
                    (id as u32, d, ((col + 0.5) * cw - shift - ox, (row + 0.5) * ch - oy))
                }
            }
        };
        let ncell = (ncx * ncy * 4) as usize;
        self.sum.clear();
        self.sum.resize(ncell, [0.0; 3]);
        self.cnt.clear();
        self.cnt.resize(ncell, 0);
        self.cell.resize(w * h, 0);
        self.dist.resize(w * h, 0.0);
        // cell of every pixel (parallel), then the per-cell sums
        // (v0.8.158) squares / bricks / dots: `locate`'s row part (row, shift, fy, the row's
        // share of the id, the centre's y) is made once per row and its column part (col, fx,
        // the column's share of the id, the centre's x) once per column (two tables: the brick
        // rows' half-cell shift, or not), with `locate`'s own expressions — per pixel only the
        // distance (the same expression of the same fx, fy) and the id's sum remain. Hexagons
        // keep `locate` per pixel.
        let rect = mode != 2;
        let (cols0, cols1): (Vec<(i64, f32, f32)>, Vec<(i64, f32, f32)>) = if rect {
            let tab = |shift: f32| -> Vec<(i64, f32, f32)> {
                (0..w)
                    .map(|x| {
                        let x = x as f32 + 0.5 + ox;
                        let col = ((x + shift) / cw).floor();
                        let fx = (x + shift) / cw - col;
                        ((col as i64 + 1).rem_euclid(ncx), fx, (col + 0.5) * cw - shift - ox)
                    })
                    .collect()
            };
            (tab(0.0), if mode == 3 { tab(0.5 * cw) } else { Vec::new() })
        } else {
            (Vec::new(), Vec::new())
        };
        let row_part = |y: usize| -> (bool, f32, i64, f32) {
            let y = y as f32 + 0.5 + oy;
            let row = (y / ch).floor();
            let odd = mode == 3 && (row as i64).rem_euclid(2) == 1;
            (odd, y / ch - row, (row as i64 + 1).rem_euclid(ncy) * ncx, (row + 0.5) * ch - oy)
        };
        if rect {
            self.cell.par_chunks_mut(w).zip(self.dist.par_chunks_mut(w)).enumerate().for_each(|(y, (cr, dr))| {
                let (odd, fy, rid, _) = row_part(y);
                let cols = if odd { &cols1 } else { &cols0 };
                for ((c, d), &(cid, fx, _)) in cr.iter_mut().zip(dr.iter_mut()).zip(cols) {
                    *d = if mode == 4 {
                        ((fx - 0.5).powi(2) + (fy - 0.5).powi(2)).sqrt() * 2.0
                    } else {
                        (fx - 0.5).abs().max((fy - 0.5).abs()) * 2.0
                    };
                    *c = (((rid + cid) as u32) as usize).min(ncell - 1) as u32;
                }
            });
        } else {
            self.cell.par_chunks_mut(w).zip(self.dist.par_chunks_mut(w)).enumerate().for_each(|(y, (cr, dr))| {
                for x in 0..w {
                    let (id, d, _) = locate(x as f32 + 0.5, y as f32 + 0.5);
                    cr[x] = (id as usize).min(ncell - 1) as u32;
                    dr[x] = d;
                }
            });
        }
        if mode == 1 {
            // (the centre of a cell: the last of its pixels in raster order sets it, as before)
            self.centre.clear();
            self.centre.resize(ncell, (0.0, 0.0));
            for y in 0..h {
                let cy = row_part(y).3;
                for (x, &(_, _, cx)) in cols0.iter().enumerate() {
                    self.centre[self.cell[y * w + x] as usize] = (cx, cy);
                }
            }
        } else {
            for i in 0..w * h {
                let id = self.cell[i] as usize;
                let s = &mut self.sum[id];
                for c in 0..3 {
                    s[c] += img.c[c][i] as f64;
                }
                self.cnt[id] += 1;
            }
            // (v0.8.158) each cell's average once (the very division each of its pixels made)
            self.avg.clear();
            self.avg.extend(self.sum.iter().zip(&self.cnt).map(|(s, &k)| std::array::from_fn(|c| (s[c] / k.max(1) as f64) as f32)));
        }
        // ((v0.8.159) "sample" mode: the input planes copied into a picture kept between frames
        // — the same values `bilinear` reads (it reads only w, h and the planes) — instead of a
        // whole clone of the picture each frame)
        let src = if mode == 1 {
            let s = &mut self.src;
            (s.w, s.h) = (img.w, img.h);
            for (d, c) in s.c.iter_mut().zip(&img.c) {
                d.clear();
                d.extend_from_slice(c);
            }
            Some(&self.src)
        } else {
            None
        };
        // (v0.8.158) the output in parallel over the rows (each pixel is its own)
        let (cell, dist, avg, centre) = (&self.cell, &self.dist, &self.avg, &self.centre);
        let [c0, c1, c2] = &mut img.c;
        c0.par_chunks_mut(w).zip(c1.par_chunks_mut(w)).zip(c2.par_chunks_mut(w)).enumerate().for_each(|(y, ((r0, r1), r2))| {
            for (x, ((v0, v1), v2)) in r0.iter_mut().zip(r1.iter_mut()).zip(r2.iter_mut()).enumerate() {
                let i = y * w + x;
                let id = cell[i] as usize;
                let off = match mode {
                    4 => dist[i] > 1.0 - gap,
                    2 => false,
                    _ => gap > 0.0 && dist[i] > 1.0 - gap,
                };
                for (c, v) in [v0, v1, v2].into_iter().enumerate() {
                    *v = if off {
                        0.0
                    } else if let Some(s) = &src {
                        let (sx, sy) = centre[id];
                        s.bilinear(c, sx, sy)
                    } else {
                        avg[id][c]
                    };
                }
            }
        });
    }
}

pub fn mosaic() -> Box<dyn Module> {
    picfx(
        "mosaic",
        "Mosaic / pixelate: Squares (block average), Squares (sampled centre), Hexagons, Bricks, Dots (LED wall). Size in pixels, aspect = tile height / width, gap = dark grout between tiles (dots: dot size), offset moves the tile grid.",
        &IN3,
        vec![
            Param::choice("mode", "Tiles", &["Squares (average)", "Squares (sample)", "Hexagons", "Bricks", "Dots (LED)"], 0),
            Param::log("size", "Size", 2.0, 160.0, 12.0, "px"),
            Param::log("aspect", "Aspect", 0.25, 4.0, 1.0, ""),
            Param::float("gap", "Gap", 0.0, 0.9, 0.0, ""),
            Param::float("ox", "Offset X", 0.0, 1.0, 0.0, ""),
            Param::float("oy", "Offset Y", 0.0, 1.0, 0.0, ""),
        ],
        Box::new(Mosaic { sum: Vec::new(), cnt: Vec::new(), cell: Vec::new(), dist: Vec::new(), avg: Vec::new(), centre: Vec::new(), src: Img::new(0, 0) }),
    )
}

// ---------------------------------------------------------------------------
// JPEG
// ---------------------------------------------------------------------------

/// ITU T.81 Annex K example tables (luma, chroma), natural order.
const QL: [f32; 64] = [
    16., 11., 10., 16., 24., 40., 51., 61., 12., 12., 14., 19., 26., 58., 60., 55., 14., 13., 16., 24., 40., 57., 69., 56., 14., 17., 22., 29., 51., 87., 80., 62., 18., 22., 37., 56., 68., 109.,
    103., 77., 24., 35., 55., 64., 81., 104., 113., 92., 49., 64., 78., 87., 103., 121., 120., 101., 72., 92., 95., 98., 112., 100., 103., 99.,
];
const QC: [f32; 64] = [
    17., 18., 24., 47., 99., 99., 99., 99., 18., 21., 26., 66., 99., 99., 99., 99., 24., 26., 56., 99., 99., 99., 99., 99., 47., 66., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99.,
    99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99., 99.,
];

/// libjpeg quality scaling of a base table.
fn qtable(base: &[f32; 64], quality: f32) -> [f32; 64] {
    let q = quality.clamp(1.0, 100.0);
    let scale = if q < 50.0 { 5000.0 / q } else { 200.0 - 2.0 * q };
    let mut t = [0f32; 64];
    for i in 0..64 {
        t[i] = ((base[i] * scale + 50.0) / 100.0).floor().clamp(1.0, 255.0);
    }
    t
}

struct Dct {
    /// cos table c[u][x] with the DCT normalisation.
    c: [[f32; 8]; 8],
    /// (v0.8.158) the same table transposed: ct[x][u] = c[u][x]
    ct: [[f32; 8]; 8],
}

// (v0.8.158) The four 8-point stages put the output index innermost: the 8 outputs of a row
// advance together (one vector), each with its own sum in its own order — term 0 first, then
// + term 1, …, + term 7, every term the same product (same operands, same order) as before.
// The former `(0..8).map(..).sum()` folded from −0.0, and −0.0 + p = p exactly (p is a
// product, so never a signalling NaN): starting from the first product is the same value.
impl Dct {
    fn new() -> Self {
        let mut c = [[0f32; 8]; 8];
        for (u, row) in c.iter_mut().enumerate() {
            let a = if u == 0 { (1.0f32 / 8.0).sqrt() } else { (2.0f32 / 8.0).sqrt() };
            for (x, v) in row.iter_mut().enumerate() {
                *v = a * ((2 * x + 1) as f32 * u as f32 * std::f32::consts::PI / 16.0).cos();
            }
        }
        let mut ct = [[0f32; 8]; 8];
        for (u, row) in c.iter().enumerate() {
            for (x, &v) in row.iter().enumerate() {
                ct[x][u] = v;
            }
        }
        Dct { c, ct }
    }
    fn fwd(&self, b: &[f32; 64]) -> [f32; 64] {
        // t[y][u] = Σx c[u][x]·b[y][x]
        let mut t = [0f32; 64];
        for y in 0..8 {
            let mut r = [0f32; 8];
            for u in 0..8 {
                r[u] = self.ct[0][u] * b[y * 8];
            }
            for x in 1..8 {
                let bv = b[y * 8 + x];
                for u in 0..8 {
                    r[u] += self.ct[x][u] * bv;
                }
            }
            t[y * 8..y * 8 + 8].copy_from_slice(&r);
        }
        // o[v][u] = Σy c[v][y]·t[y][u]
        let mut o = [0f32; 64];
        for v in 0..8 {
            let mut r = [0f32; 8];
            for u in 0..8 {
                r[u] = self.c[v][0] * t[u];
            }
            for y in 1..8 {
                let cv = self.c[v][y];
                for u in 0..8 {
                    r[u] += cv * t[y * 8 + u];
                }
            }
            o[v * 8..v * 8 + 8].copy_from_slice(&r);
        }
        o
    }
    fn inv(&self, k: &[f32; 64]) -> [f32; 64] {
        // t[y][u] = Σv c[v][y]·k[v][u]
        let mut t = [0f32; 64];
        for y in 0..8 {
            let mut r = [0f32; 8];
            for u in 0..8 {
                r[u] = self.c[0][y] * k[u];
            }
            for v in 1..8 {
                let cv = self.c[v][y];
                for u in 0..8 {
                    r[u] += cv * k[v * 8 + u];
                }
            }
            t[y * 8..y * 8 + 8].copy_from_slice(&r);
        }
        // o[y][x] = Σu c[u][x]·t[y][u]
        let mut o = [0f32; 64];
        for y in 0..8 {
            let mut r = [0f32; 8];
            for x in 0..8 {
                r[x] = self.c[0][x] * t[y * 8];
            }
            for u in 1..8 {
                let tv = t[y * 8 + u];
                for x in 0..8 {
                    r[x] += self.c[u][x] * tv;
                }
            }
            o[y * 8..y * 8 + 8].copy_from_slice(&r);
        }
        o
    }
}

struct Jpeg {
    dct: Dct,
    /// (v0.8.158) kept between frames (every element is rewritten before it is read): the
    /// Y / Cb / Cr planes, the subsampled chroma plane, and `plane`'s per-block coefficients
    bufs: [Vec<f32>; 4],
    coefs: Vec<[f32; 64]>,
    blocks: Vec<[f32; 64]>,
}

impl Jpeg {
    /// Compress / decompress one plane (w × h, 0..255 around 128) in 8×8
    /// blocks whose grid starts at (-sx, -sy); glitches corrupt blocks.
    #[allow(clippy::too_many_arguments)]
    fn plane(&mut self, pl: &mut [f32], w: usize, h: usize, q: &[f32; 64], sx: usize, sy: usize, glitch: f32, gtype: usize, seed: u64) {
        let bw = (w + sx).div_ceil(8);
        let bh = (h + sy).div_ceil(8);
        // (v0.8.158) the blocks read `pl` itself (it was copied first): it is only written at
        // the end, after every block has been read; the per-block coefficient buffers are kept
        // in the struct and fully rewritten (the same values in the same blocks)
        let src = &*pl;
        let at = |x: isize, y: isize| src[(y.clamp(0, h as isize - 1) as usize) * w + x.clamp(0, w as isize - 1) as usize];
        let dct = &self.dct;
        // quantised coefficients of every block (kept for "copy" glitches)
        self.coefs.resize(bw * bh, [0f32; 64]);
        self.coefs.par_iter_mut().enumerate().for_each(|(bi, k)| {
            let (bx, by) = (bi % bw, bi / bw);
            let mut b = [0f32; 64];
            for y in 0..8 {
                for x in 0..8 {
                    b[y * 8 + x] = at((bx * 8 + x) as isize - sx as isize, (by * 8 + y) as isize - sy as isize) - 128.0;
                }
            }
            let f = dct.fwd(&b);
            for i in 0..64 {
                k[i] = (f[i] / q[i]).round();
            }
        });
        let coefs = &self.coefs;
        self.blocks.resize(bw * bh, [0f32; 64]);
        self.blocks.par_iter_mut().enumerate().for_each(|(bi, ob)| {
            *ob = {
                let mut k = coefs[bi];
                if glitch > 0.0 {
                    let hsh = |salt: u64| hash01(seed ^ (bi as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ salt.wrapping_mul(0xD6E8_FEB8_6659_FD93));
                    if hsh(1) < glitch {
                        let t = if gtype == 0 { (hsh(2) * 3.0) as usize } else { gtype - 1 };
                        match t {
                            0 => k[0] += (hsh(3) - 0.5) * 2.0 * 600.0 / q[0], // DC jump
                            1 => {
                                // garbage in a few AC coefficients
                                for s in 0..4u64 {
                                    let i = 1 + (hsh(10 + s) * 63.0) as usize;
                                    k[i.min(63)] += (hsh(20 + s) - 0.5) * 2.0 * 300.0 / q[i.min(63)];
                                }
                            }
                            _ => {
                                // copy of an earlier block (stuck / smeared data)
                                let back = 1 + (hsh(4) * 6.0) as usize;
                                k = coefs[bi.saturating_sub(back)];
                            }
                        }
                    }
                }
                let mut d = [0f32; 64];
                for i in 0..64 {
                    d[i] = k[i] * q[i];
                }
                dct.inv(&d)
            };
        });
        let out = &self.blocks;
        pl.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
            let by = (y + sy) / 8;
            let iy = (y + sy) % 8;
            for (x, v) in row.iter_mut().enumerate() {
                let (bx, ix) = ((x + sx) / 8, (x + sx) % 8);
                *v = out[by * bw + bx][iy * 8 + ix] + 128.0;
            }
        });
    }
}

impl Effect for Jpeg {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (quality, sub, gens, shift, glitch, gtype, anim) =
            (p[0], p[1].round() as usize, (p[2].round() as usize).clamp(1, 10), p[3].round().clamp(0.0, 7.0) as usize, p[4].clamp(0.0, 1.0), p[5].round() as usize, p[6] >= 0.5);
        let (w, h) = (img.w, img.h);
        let (ql, qc) = (qtable(&QL, quality), qtable(&QC, quality));
        // chroma subsampling factors (x, y)
        let (fx, fy) = match sub {
            0 => (1, 1),
            1 => (2, 1),
            2 => (2, 2),
            _ => (4, 1),
        };
        let seed = if anim { cx.frame.wrapping_mul(0x2545_F491_4F6C_DD1D) } else { 0x1234_5678 };
        for g in 0..gens {
            // RGB (0..1) -> YCbCr (0..255, JFIF)
            let n = w * h;
            // (v0.8.158) the planes are the struct's (every element is written below)
            let [mut y, mut cb, mut cr, mut sm] = std::mem::take(&mut self.bufs);
            y.resize(n, 0.0);
            cb.resize(n, 0.0);
            cr.resize(n, 0.0);
            y.par_iter_mut().zip(cb.par_iter_mut()).zip(cr.par_iter_mut()).enumerate().with_min_len(4096).for_each(|(i, ((yv, cbv), crv))| {
                let (r, gg, b) = (img.c[0][i] * 255.0, img.c[1][i] * 255.0, img.c[2][i] * 255.0);
                *yv = 0.299 * r + 0.587 * gg + 0.114 * b;
                *cbv = -0.168_736 * r - 0.331_264 * gg + 0.5 * b + 128.0;
                *crv = 0.5 * r - 0.418_688 * gg - 0.081_312 * b + 128.0;
            });
            let s = (g * shift) % 8;
            let gseed = seed ^ (g as u64) << 48;
            self.plane(&mut y, w, h, &ql, s, s, glitch, gtype, gseed);
            // chroma at reduced resolution (box average), then replicated back
            let (cw, chh) = (w.div_ceil(fx), h.div_ceil(fy));
            for (pi, pl) in [&mut cb, &mut cr].into_iter().enumerate() {
                // (v0.8.158) the box average and the replication run over the rows in parallel
                // (each output element is its own: the same sums in the same order); the
                // replication finds the source row once per row and the column by a shift
                // (fx is 1, 2 or 4: xx >> log2 fx = xx / fx)
                sm.resize(cw * chh, 0.0);
                let src: &[f32] = pl;
                sm.par_chunks_mut(cw).enumerate().for_each(|(yy, row)| {
                    for (xx, v) in row.iter_mut().enumerate() {
                        let (mut a, mut k) = (0.0, 0.0);
                        for dy in 0..fy {
                            for dx in 0..fx {
                                let (x, y2) = (xx * fx + dx, yy * fy + dy);
                                if x < w && y2 < h {
                                    a += src[y2 * w + x];
                                    k += 1.0;
                                }
                            }
                        }
                        *v = a / k;
                    }
                });
                self.plane(&mut sm, cw, chh, &qc, s / fx, s / fy, glitch, gtype, gseed ^ (pi as u64 + 1) << 40);
                let sh = fx.trailing_zeros();
                let smr = &sm;
                pl.par_chunks_mut(w).enumerate().for_each(|(yy, row)| {
                    let srow = &smr[(yy / fy) * cw..(yy / fy + 1) * cw];
                    for (xx, v) in row.iter_mut().enumerate() {
                        *v = srow[xx >> sh];
                    }
                });
            }
            // back to RGB, clamped like a decoder
            let (p0, rest) = img.c.split_at_mut(1);
            let (p1, p2) = rest.split_at_mut(1);
            p0[0].par_iter_mut().zip(p1[0].par_iter_mut()).zip(p2[0].par_iter_mut()).enumerate().with_min_len(4096).for_each(|(i, ((ro, go), bo))| {
                let (yv, b, r) = (y[i], cb[i] - 128.0, cr[i] - 128.0);
                *ro = ((yv + 1.402 * r) / 255.0).clamp(0.0, 1.0);
                *go = ((yv - 0.344_136 * b - 0.714_136 * r) / 255.0).clamp(0.0, 1.0);
                *bo = ((yv + 1.772 * b) / 255.0).clamp(0.0, 1.0);
            });
            self.bufs = [y, cb, cr, sm];
        }
    }
}

pub fn jpeg() -> Box<dyn Module> {
    picfx(
        "jpeg",
        "JPEG compression artefacts: 8×8 DCT blocks quantised at the quality setting (libjpeg tables), chroma subsampling, repeated compression (generation loss; shift moves the block grid each time), and corrupted blocks (DC jumps, garbage coefficients, copied blocks) like damaged files.",
        &IN3,
        vec![
            Param::float("quality", "Quality", 1.0, 100.0, 15.0, ""),
            Param::choice("sub", "Chroma", &["4:4:4", "4:2:2", "4:2:0", "4:1:1"], 2),
            Param::int("gens", "Generations", 1, 10, 1),
            Param::int("shift", "Grid shift / gen.", 0, 7, 0),
            Param::float("glitch", "Corrupt blocks", 0.0, 1.0, 0.0, ""),
            Param::choice("gtype", "Corruption", &["Mixed", "DC jumps", "Garbage coefficients", "Copied blocks"], 0),
            Param::toggle("anim", "New corruption every frame", true),
        ],
        Box::new(Jpeg { dct: Dct::new(), bufs: Default::default(), coefs: Vec::new(), blocks: Vec::new() }),
    )
}

// ---------------------------------------------------------------------------
// Datamosh
// ---------------------------------------------------------------------------

struct Datamosh {
    prev_in: Option<Img>,
    prev_out: Option<Img>,
    vecs: Vec<(i32, i32)>,
    since_key: u64,
}

fn luma(img: &Img) -> Vec<f32> {
    (0..img.w * img.h).map(|i| 0.299 * img.c[0][i] + 0.587 * img.c[1][i] + 0.114 * img.c[2][i]).collect()
}

impl Effect for Datamosh {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let bs = [8usize, 16, 32][(p[0].round() as usize).min(2)];
        let range = p[1].round().clamp(1.0, 64.0) as i32;
        let interval = p[2].round().max(0.0) as u64;
        let resid = p[3].clamp(0.0, 1.0);
        let bloom = p[4] >= 0.5;
        let (w, h) = (img.w, img.h);
        let key = self.prev_in.as_ref().is_none_or(|pi| pi.w != w || pi.h != h) || cx.trig || (interval > 0 && self.since_key + 1 >= interval);
        if key {
            // I-frame: the picture as it is
            self.prev_in = Some(img.clone());
            self.prev_out = Some(img.clone());
            self.since_key = 0;
            self.vecs.clear();
            return;
        }
        self.since_key += 1;
        let prev_in = self.prev_in.take().unwrap();
        let prev_out = self.prev_out.take().unwrap();
        let (bw, bh) = (w.div_ceil(bs), h.div_ceil(bs));
        // motion vectors: best match of each current block in the previous
        // input (three-step search on luma); "bloom" keeps the old vectors
        if !bloom || self.vecs.len() != bw * bh {
            let (lc, lp) = (luma(img), luma(&prev_in));
            let sad = |bx: usize, by: usize, vx: i32, vy: i32, best: f32| -> f32 {
                let mut s = 0.0;
                for y in by * bs..((by + 1) * bs).min(h) {
                    let sy = (y as i32 + vy).clamp(0, h as i32 - 1) as usize;
                    for x in bx * bs..((bx + 1) * bs).min(w) {
                        let sx = (x as i32 + vx).clamp(0, w as i32 - 1) as usize;
                        s += (lc[y * w + x] - lp[sy * w + sx]).abs();
                    }
                    if s >= best {
                        return s;
                    }
                }
                s
            };
            self.vecs = (0..bw * bh)
                .into_par_iter()
                .map(|bi| {
                    let (bx, by) = (bi % bw, bi / bw);
                    let (mut cxv, mut cyv) = (0i32, 0i32);
                    let mut best = sad(bx, by, 0, 0, f32::MAX);
                    let mut step = (range / 2).max(1);
                    loop {
                        let (ox, oy) = (cxv, cyv);
                        for dy in [-step, 0, step] {
                            for dx in [-step, 0, step] {
                                let (vx, vy) = (ox + dx, oy + dy);
                                if (dx, dy) == (0, 0) || vx.abs() > range || vy.abs() > range {
                                    continue;
                                }
                                let s = sad(bx, by, vx, vy, best);
                                if s < best {
                                    best = s;
                                    cxv = vx;
                                    cyv = vy;
                                }
                            }
                        }
                        if step == 1 {
                            break;
                        }
                        step /= 2;
                    }
                    (cxv, cyv)
                })
                .collect();
        }
        // P-frame: move the previous *output* by the vectors, plus a share
        // of the residual (0 = pure mosh, 1 = clean picture)
        let cur = img.clone();
        let vecs = &self.vecs;
        for c in 0..3 {
            let (po, pi, cu) = (&prev_out.c[c], &prev_in.c[c], &cur.c[c]);
            img.c[c].par_chunks_mut(w).enumerate().for_each(|(y, row)| {
                for (x, o) in row.iter_mut().enumerate() {
                    let (vx, vy) = vecs[(y / bs) * bw + x / bs];
                    let sy = (y as i32 + vy).clamp(0, h as i32 - 1) as usize;
                    let sx = (x as i32 + vx).clamp(0, w as i32 - 1) as usize;
                    let si = sy * w + sx;
                    *o = po[si] + resid * (cu[y * w + x] - pi[si]);
                }
            });
        }
        self.prev_in = Some(cur);
        self.prev_out = Some(img.clone());
    }
    fn reset(&mut self) {
        self.prev_in = None;
        self.prev_out = None;
        self.vecs.clear();
    }
}

pub fn datamosh() -> Box<dyn Module> {
    picfx(
        "datamosh",
        "Datamosh: estimates block motion between frames (like a video codec's P-frames) and moves the previous output along it instead of showing the new picture — pixels smear and bleed with the motion. A keyframe (every N frames, or on a Keyframe input rising edge) shows a clean picture again. Residual = how much of the real change leaks through; Bloom repeats the last motion forever.",
        &IN3K,
        vec![
            Param::choice("block", "Block size", &["8", "16", "32"], 1),
            Param::int("range", "Search range", 1, 64, 12),
            Param::int("interval", "Keyframe every (0 = never)", 0, 600, 0),
            Param::float("resid", "Residual", 0.0, 1.0, 0.0, ""),
            Param::toggle("bloom", "Bloom (repeat motion)", false),
        ],
        Box::new(Datamosh { prev_in: None, prev_out: None, vecs: Vec::new(), since_key: 0 }),
    )
}

// ---------------------------------------------------------------------------
// 3×3 convolution
// ---------------------------------------------------------------------------

/// 3×3 convolution presets (row-major, top row first), as the classic
/// image-kernel set (setosa.io "Image Kernels").
pub const CONV3_PRESETS: &[(&str, [f32; 9])] = &[
    ("Identity", [0., 0., 0., 0., 1., 0., 0., 0., 0.]),
    ("Box Blur", [1. / 9.; 9]),
    ("Gaussian Blur", [1. / 16., 2. / 16., 1. / 16., 2. / 16., 4. / 16., 2. / 16., 1. / 16., 2. / 16., 1. / 16.]),
    ("Edge 1", [1., 0., -1., 0., 0., 0., -1., 0., 1.]),
    ("Edge 2", [0., -1., 0., -1., 4., -1., 0., -1., 0.]),
    ("Outline", [-1., -1., -1., -1., 8., -1., -1., -1., -1.]),
    ("Bottom Sobel", [-1., -2., -1., 0., 0., 0., 1., 2., 1.]),
    ("Top Sobel", [1., 2., 1., 0., 0., 0., -1., -2., -1.]),
    ("Left Sobel", [1., 0., -1., 2., 0., -2., 1., 0., -1.]),
    ("Right Sobel", [-1., 0., 1., -2., 0., 2., -1., 0., 1.]),
    ("Sharpen", [0., -1., 0., -1., 5., -1., 0., -1., 0.]),
    ("Emboss", [-2., -1., 0., -1., 1., 1., 0., 1., 2.]),
];

/// Coefficient keys of the 3×3 convolution (row-major).
pub const CONV3_KEYS: [&str; 9] = ["k0", "k1", "k2", "k3", "k4", "k5", "k6", "k7", "k8"];

struct Conv3 {
    src: Img,
}

impl Effect for Conv3 {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let k: [f32; 9] = std::array::from_fn(|i| p[i]);
        let width = p[10].clamp(0.1, 32.0);
        let (w, h) = (img.w, img.h);
        // (v0.8.158) only the three planes the kernel reads are copied (into kept buffers; the
        // whole picture with its extra planes was cloned)
        self.src.w = w;
        self.src.h = h;
        for c in 0..3 {
            self.src.c[c].clone_from(&img.c[c]);
        }
        let src = &self.src;
        let int = width.fract() == 0.0;
        let wi = width as isize;
        // (v0.8.158) the taps with a non-zero weight, in the order the loops visited them
        // (zero weights were skipped there too): (i, j, weight)
        let taps: Vec<(usize, usize, f32)> = (0..9).filter(|&t| k[t] != 0.0).map(|t| (t % 3, t / 3, k[t])).collect();
        for c in 0..3 {
            let sp = &src.c[c];
            img.c[c].par_chunks_mut(w).enumerate().for_each(|(y, row)| {
                if int {
                    // (v0.8.158) per pixel acc = 0, then += weight·sample tap by tap: kept in
                    // `row` between taps and run tap by tap over the row (the same additions
                    // in the same order per pixel); a tap's source row is found once per row,
                    // its columns clamped only where they leave the picture
                    row.iter_mut().for_each(|o| *o = 0.0f32);
                    for &(i, j, kv) in &taps {
                        let yy = (y as isize + (j as isize - 1) * wi).clamp(0, h as isize - 1) as usize;
                        let sr = &sp[yy * w..yy * w + w];
                        let d = (i as isize - 1) * wi;
                        // inside: 0 ≤ x + d ≤ w − 1
                        let lo = (-d).clamp(0, w as isize) as usize;
                        let hi = (w as isize - d).clamp(lo as isize, w as isize) as usize;
                        for x in (0..lo).chain(hi..w) {
                            let xx = (x as isize + d).clamp(0, w as isize - 1) as usize;
                            row[x] += kv * sr[xx];
                        }
                        let s0 = (lo as isize + d) as usize;
                        for (o, &v) in row[lo..hi].iter_mut().zip(&sr[s0..s0 + (hi - lo)]) {
                            *o += kv * v;
                        }
                    }
                } else {
                    for (x, o) in row.iter_mut().enumerate() {
                        let mut acc = 0.0f32;
                        for &(i, j, kv) in &taps {
                            let v = src.bilinear(c, x as f32 + (i as f32 - 1.0) * width, y as f32 + (j as f32 - 1.0) * width);
                            acc += kv * v;
                        }
                        *o = acc;
                    }
                }
            });
        }
    }
}

pub fn conv3() -> Box<dyn Module> {
    let mut ps: Vec<Param> = CONV3_KEYS.iter().enumerate().map(|(i, k)| Param::float(k, ["Top left", "Top", "Top right", "Left", "Centre", "Right", "Bottom left", "Bottom", "Bottom right"][i], -16.0, 16.0, CONV3_PRESETS[0].1[i], "")).collect();
    ps.push(Param::choice("preset", "Kernel", &["Identity", "Box Blur", "Gaussian Blur", "Edge 1", "Edge 2", "Outline", "Bottom Sobel", "Top Sobel", "Left Sobel", "Right Sobel", "Sharpen", "Emboss"], 0));
    ps.push(Param::log("width", "Width", 0.1, 32.0, 1.0, "px"));
    picfx(
        "conv3",
        "3×3 convolution: each pixel becomes the weighted sum of its 3×3 neighbourhood (the nine coefficients, top row first). Kernel loads a preset (blurs, edges, Sobel directions, sharpen, emboss) into the coefficients, which can then be edited. Width spaces the taps (pixels; fractions interpolate).",
        &IN3,
        ps,
        Box::new(Conv3 { src: Img::default() }),
    )
}

// ---------------------------------------------------------------------------
// Edges (high-pass + comparator)
// ---------------------------------------------------------------------------

struct Edges {
    blur: Blur,
    lo: [Vec<f32>; 3],
}

#[inline(always)]
fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    if e1 <= e0 {
        return if x >= e0 { 1.0 } else { 0.0 };
    }
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl Effect for Edges {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (cutoff, thr, smooth, bw) = (p[0].clamp(0.005, 1.0), p[1], p[2].max(0.0), p[3] >= 0.5);
        let (w, h) = (img.w, img.h);
        // spatial high-pass: the picture minus its Gaussian blur (higher
        // cutoff = narrower blur = finer edges)
        let sigma = (0.25 / cutoff).clamp(0.3, 60.0);
        let g = gauss_boxes(sigma);
        for c in 0..3 {
            self.lo[c].clone_from(&img.c[c]);
            let mut pl = std::mem::take(&mut self.lo[c]);
            self.blur.separable(&mut pl, w, h, &g, &g);
            self.lo[c] = pl;
        }
        let (e0, e1) = (thr - smooth, thr + smooth);
        // (a step's high-pass peaks at half the step: ×10 puts a 0.1 step at 0.5)
        const GAIN: f32 = 10.0;
        let lo = &self.lo;
        let [r, gg, b] = &mut img.c;
        r.par_iter_mut().zip(gg.par_iter_mut()).zip(b.par_iter_mut()).enumerate().for_each(|(i, ((r, g), b))| {
            let hp = [*r - lo[0][i], *g - lo[1][i], *b - lo[2][i]];
            if bw {
                let y = (0.299 * hp[0] + 0.587 * hp[1] + 0.114 * hp[2]).abs() * GAIN;
                let k = smoothstep(e0, e1, y);
                (*r, *g, *b) = (k, k, k);
            } else {
                *r = smoothstep(e0, e1, hp[0].abs() * GAIN);
                *g = smoothstep(e0, e1, hp[1].abs() * GAIN);
                *b = smoothstep(e0, e1, hp[2].abs() * GAIN);
            }
        });
    }
}

pub fn edges() -> Box<dyn Module> {
    picfx(
        "edges",
        "Edges: a spatial high-pass (the picture minus its blur; Cutoff: higher = finer edges) into a comparator (Threshold, Smooth = soft edge of the threshold). B&W: edges of the brightness, white on black; off: each colour's own edges.",
        &IN3,
        vec![
            Param::log("cutoff", "Cutoff", 0.005, 1.0, 0.09, ""),
            Param::float("thr", "Threshold", 0.0, 1.0, 0.5, ""),
            Param::float("smooth", "Smooth", 0.0, 0.5, 0.06, ""),
            Param::toggle("bw", "B&W", true),
        ],
        Box::new(Edges { blur: Blur { tmp: Vec::new(), tmp2: Vec::new() }, lo: Default::default() }),
    )
}

// ---------------------------------------------------------------------------
// Degrader (bit depth)
// ---------------------------------------------------------------------------

struct Degrader;

/// Quantise 0…1 to `levels` steps (values clamped to the range first).
#[inline(always)]
fn quant(v: f32, levels: f32) -> f32 {
    (v.clamp(0.0, 1.0) * (levels - 1.0)).round() / (levels - 1.0)
}

impl Effect for Degrader {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (bits, luma) = (p[0].clamp(1.0, 16.0), p[1] >= 0.5);
        // fractional bits: 2^bits levels (rounded), at least 2
        let levels = 2f32.powf(bits).round().max(2.0);
        let [r, g, b] = &mut img.c;
        r.par_iter_mut().zip(g.par_iter_mut()).zip(b.par_iter_mut()).for_each(|((r, g), b)| {
            if luma {
                // brightness only: the colour differences stay
                let y = 0.299 * *r + 0.587 * *g + 0.114 * *b;
                let d = quant(y, levels) - y;
                *r += d;
                *g += d;
                *b += d;
            } else {
                *r = quant(*r, levels);
                *g = quant(*g, levels);
                *b = quant(*b, levels);
            }
        });
    }
}

pub fn degrader() -> Box<dyn Module> {
    picfx(
        "degrader",
        "Degrader: bit depth reduction. Bits per colour (fractional values allowed: 2^bits levels); RGB = every colour quantised, Luma = only the brightness (colours kept).",
        &IN3,
        vec![Param::float("bits", "Bits", 1.0, 16.0, 8.0, "bit"), Param::choice("mode", "Mode", &["RGB", "Luma"], 0)],
        Box::new(Degrader),
    )
}

// ---------------------------------------------------------------------------
// Dither
// ---------------------------------------------------------------------------

/// Dither algorithms (order of the "algo" choice).
const DITHERS: &[&str] = &[
    "None (quantise)",
    "Bayer 2×2",
    "Bayer 4×4",
    "Bayer 8×8",
    "Clustered dot 4×4 (halftone)",
    "Clustered dot 8×8 (halftone)",
    "White noise",
    "Blue noise (64×64)",
    "Interleaved gradient noise",
    "Floyd–Steinberg",
    "False Floyd–Steinberg",
    "Jarvis–Judice–Ninke",
    "Stucki",
    "Burkes",
    "Sierra",
    "Two-row Sierra",
    "Sierra Lite",
    "Atkinson",
];

/// Error-diffusion kernels: (dx, dy, weight) and the divisor (Atkinson
/// spreads only 6/8 of the error).
fn diffusion(algo: usize) -> (&'static [(i32, i32, f32)], f32) {
    match algo {
        9 => (&[(1, 0, 7.), (-1, 1, 3.), (0, 1, 5.), (1, 1, 1.)], 16.),
        10 => (&[(1, 0, 3.), (0, 1, 3.), (1, 1, 2.)], 8.),
        11 => (&[(1, 0, 7.), (2, 0, 5.), (-2, 1, 3.), (-1, 1, 5.), (0, 1, 7.), (1, 1, 5.), (2, 1, 3.), (-2, 2, 1.), (-1, 2, 3.), (0, 2, 5.), (1, 2, 3.), (2, 2, 1.)], 48.),
        12 => (&[(1, 0, 8.), (2, 0, 4.), (-2, 1, 2.), (-1, 1, 4.), (0, 1, 8.), (1, 1, 4.), (2, 1, 2.), (-2, 2, 1.), (-1, 2, 2.), (0, 2, 4.), (1, 2, 2.), (2, 2, 1.)], 42.),
        13 => (&[(1, 0, 8.), (2, 0, 4.), (-2, 1, 2.), (-1, 1, 4.), (0, 1, 8.), (1, 1, 4.), (2, 1, 2.)], 32.),
        14 => (&[(1, 0, 5.), (2, 0, 3.), (-2, 1, 2.), (-1, 1, 4.), (0, 1, 5.), (1, 1, 4.), (2, 1, 2.), (-1, 2, 2.), (0, 2, 3.), (1, 2, 2.)], 32.),
        15 => (&[(1, 0, 4.), (2, 0, 3.), (-2, 1, 1.), (-1, 1, 2.), (0, 1, 3.), (1, 1, 2.), (2, 1, 1.)], 16.),
        16 => (&[(1, 0, 2.), (-1, 1, 1.), (0, 1, 1.)], 4.),
        _ => (&[(1, 0, 1.), (2, 0, 1.), (-1, 1, 1.), (0, 1, 1.), (1, 1, 1.), (0, 2, 1.)], 8.),
    }
}

/// Bayer matrix of size 2^n (thresholds 0…1, centred in their step):
/// M(2s) = [[4M, 4M+2], [4M+3, 4M+1]].
fn bayer(n: u32) -> Vec<f32> {
    let mut m = vec![0u32];
    let mut s = 1usize;
    for _ in 0..n {
        let s2 = s * 2;
        let mut nm = vec![0u32; s2 * s2];
        for y in 0..s {
            for x in 0..s {
                let v = 4 * m[y * s + x];
                nm[y * s2 + x] = v;
                nm[y * s2 + x + s] = v + 2;
                nm[(y + s) * s2 + x] = v + 3;
                nm[(y + s) * s2 + x + s] = v + 1;
            }
        }
        m = nm;
        s = s2;
    }
    m.iter().map(|&v| (v as f32 + 0.5) / (s * s) as f32).collect()
}

/// Clustered-dot (halftone) threshold matrix of size s: dots grow from the
/// cell centre (thresholds by distance), on a 45° grid.
fn clustered(s: usize) -> Vec<f32> {
    let mut idx: Vec<(f32, usize)> = (0..s * s)
        .map(|i| {
            let (x, y) = ((i % s) as f32 + 0.5, (i / s) as f32 + 0.5);
            // two dot centres per tile (a 45° screen): the nearer counts
            let c = s as f32;
            let d1 = ((x - c * 0.25).powi(2) + (y - c * 0.25).powi(2)).min((x - c * 0.75).powi(2) + (y - c * 0.75).powi(2));
            let d2 = ((x - c * 0.75).powi(2) + (y - c * 0.25).powi(2)).min((x - c * 0.25).powi(2) + (y - c * 0.75).powi(2));
            // the first dot pair fills first (light), the second after (dark)
            (if d1 <= d2 { d1 } else { 1e3 + c * c - d2 }, i)
        })
        .collect();
    idx.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let mut m = vec![0f32; s * s];
    for (rank, &(_, i)) in idx.iter().enumerate() {
        m[i] = (rank as f32 + 0.5) / (s * s) as f32;
    }
    m
}

/// 64×64 blue-noise threshold tile (void-and-cluster style: each point goes
/// in the largest void of a toroidal Gaussian energy field; its insertion
/// rank is its threshold). Built once.
fn blue_noise() -> &'static [f32] {
    static T: std::sync::OnceLock<Vec<f32>> = std::sync::OnceLock::new();
    T.get_or_init(|| {
        const S: usize = 64;
        let sigma2 = 2.0 * 1.9f32 * 1.9;
        // toroidal Gaussian kernel around (0, 0)
        let ker: Vec<f32> = (0..S * S)
            .map(|i| {
                let (x, y) = ((i % S) as f32, (i / S) as f32);
                let (dx, dy) = (x.min(S as f32 - x), y.min(S as f32 - y));
                (-(dx * dx + dy * dy) / sigma2).exp()
            })
            .collect();
        let mut energy = vec![0f32; S * S];
        let mut taken = vec![false; S * S];
        let mut m = vec![0f32; S * S];
        for rank in 0..S * S {
            // the emptiest place (ties: a fixed pseudo-random order)
            let mut best = usize::MAX;
            let mut be = f32::MAX;
            for i in 0..S * S {
                if !taken[i] {
                    let e = energy[i] + hash01(i as u64 ^ 0xB10E) * 1e-6;
                    if e < be {
                        be = e;
                        best = i;
                    }
                }
            }
            taken[best] = true;
            m[best] = (rank as f32 + 0.5) / (S * S) as f32;
            let (bx, by) = (best % S, best / S);
            for y in 0..S {
                let ky = (y + S - by) % S;
                for x in 0..S {
                    energy[y * S + x] += ker[ky * S + (x + S - bx) % S];
                }
            }
        }
        m
    })
}

struct Dither {
    tabs: Vec<(usize, Vec<f32>)>,
    /// (v0.8.158) error diffusion's error rows (three per plane, reused in turn) and the mono
    /// luma plane, kept between frames
    err: [Vec<f32>; 3],
    luma: Vec<f32>,
}

impl Dither {
    /// Threshold matrix for an ordered algorithm (cached), with its size.
    fn matrix(&mut self, algo: usize) -> (usize, &[f32]) {
        if !self.tabs.iter().any(|t| t.0 == algo) {
            let m = match algo {
                1 => bayer(1),
                2 => bayer(2),
                3 => bayer(3),
                4 => clustered(4),
                _ => clustered(8),
            };
            self.tabs.push((algo, m));
        }
        let m = &self.tabs.iter().find(|t| t.0 == algo).unwrap().1;
        ((m.len() as f64).sqrt() as usize, m)
    }
}

impl Effect for Dither {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (algo, bits, mono, amount, serp, anim) = (p[0].round().max(0.0) as usize, p[1].clamp(1.0, 8.0), p[2] >= 0.5, p[3].clamp(0.0, 1.0), p[4] >= 0.5, p[5] >= 0.5);
        let levels = 2f32.powf(bits).round().max(2.0);
        let q = levels - 1.0;
        let (w, h) = (img.w, img.h);
        if mono {
            // brightness, then the same in every colour
            // (v0.8.158) into a kept plane, rows in parallel (the same expression per pixel);
            // the plane swaps with R's (R's old plane is kept for the next frame)
            let mut y = std::mem::take(&mut self.luma);
            y.resize(w * h, 0.0);
            {
                let [c0, c1, c2] = &img.c;
                y.par_chunks_mut(w).zip(c0.par_chunks(w)).zip(c1.par_chunks(w)).zip(c2.par_chunks(w)).for_each(|(((y, r), g), b)| {
                    for (((y, &r), &g), &b) in y.iter_mut().zip(r).zip(g).zip(b) {
                        *y = 0.299 * r + 0.587 * g + 0.114 * b;
                    }
                });
            }
            self.luma = std::mem::replace(&mut img.c[0], y);
        }
        let chans = if mono { 1 } else { 3 };
        let frame = if anim { cx.frame } else { 0 };
        match algo {
            0..=8 => {
                // threshold per pixel t ∈ (0, 1): out = floor(v·q + t) / q;
                // amount blends the threshold towards ½ (plain rounding)
                let (ms, mat): (usize, Vec<f32>) = match algo {
                    0 | 6 | 8 => (0, Vec::new()),
                    7 => (64, blue_noise().to_vec()),
                    _ => {
                        let (s, m) = self.matrix(algo);
                        (s, m.to_vec())
                    }
                };
                let (ox, oy) = ((frame * 17 % 64) as usize, (frame * 41 % 64) as usize);
                // (v0.8.158) the matrix sizes are 2, 4, 8 (Bayer, clustered) and 64 (blue
                // noise), all powers of two: `& (ms − 1)` is `% ms`
                let mm = ms.wrapping_sub(1);
                debug_assert!(ms == 0 || ms.is_power_of_two());
                for c in 0..chans {
                    img.c[c].par_chunks_mut(w).enumerate().for_each(|(y, row)| {
                        for (x, v) in row.iter_mut().enumerate() {
                            let t = match algo {
                                0 => 0.5,
                                6 => hash01((frame << 40) ^ ((c as u64) << 36) ^ ((y * w + x) as u64)),
                                8 => {
                                    // Jimenez's interleaved gradient noise
                                    let (fx, fy) = ((x + ox) as f32, (y + oy) as f32);
                                    let f = 52.982_918 * (0.067_110_56 * fx + 0.005_837_15 * fy).fract();
                                    f.fract()
                                }
                                _ => {
                                    let (xx, yy) = if algo == 7 { (x + ox, y + oy) } else { (x, y) };
                                    mat[(yy & mm) * ms + (xx & mm)]
                                }
                            };
                            let t = 0.5 + (t - 0.5) * amount;
                            *v = ((v.clamp(0.0, 1.0) * q + t).floor().min(q)) / q;
                        }
                    });
                }
            }
            _ => {
                // error diffusion, every colour on its own (in parallel)
                let (ker, div) = diffusion(algo);
                // (v0.8.158) the error plane is three rows used in turn (row y + dy is
                // err[(y + dy) % 3]; a row is zeroed when it comes into use, so it holds exactly
                // what the full zeroed plane held); taps reaching below the picture are dropped
                // per row and, away from the side edges (2 ≤ x < w − 2: every tap's dx is within
                // ±2), the side test is skipped — the same taps added in the same order. The
                // divisors 16, 8, 32, 4 are powers of two: (err·wt)·(1/div) is exactly
                // (err·wt)/div; 48 and 42 keep the division.
                let pow2 = (div.to_bits() & 0x007f_ffff) == 0;
                let idiv = 1.0 / div;
                for e in self.err.iter_mut().take(chans) {
                    e.clear();
                    e.resize(3 * w, 0.0);
                }
                let planes: Vec<(&mut Vec<f32>, &mut Vec<f32>)> = img.c.iter_mut().zip(self.err.iter_mut()).take(chans).collect();
                planes.into_par_iter().for_each(|(pl, e)| {
                    let mut taps: Vec<(isize, usize, f32)> = Vec::with_capacity(ker.len());
                    for y in 0..h {
                        let rev = serp && y % 2 == 1;
                        // row y + 2 comes into use (its slot held row y − 1, done)
                        if y + 2 < h {
                            let r = (y + 2) % 3;
                            e[r * w..(r + 1) * w].iter_mut().for_each(|v| *v = 0.0);
                        }
                        taps.clear();
                        taps.extend(ker.iter().filter(|&&(_, dy, _)| ((y as i32 + dy) as usize) < h).map(|&(dx, dy, wt)| {
                            ((if rev { -dx } else { dx }) as isize, ((y + dy as usize) % 3) * w, wt)
                        }));
                        let row = &mut pl[y * w..(y + 1) * w];
                        let cur = (y % 3) * w;
                        for i in 0..w {
                            let x = if rev { w - 1 - i } else { i };
                            let v = row[x] + e[cur + x];
                            let o = (v.clamp(0.0, 1.0) * q).round() / q;
                            let err = (v - o) * amount;
                            row[x] = o;
                            if x >= 2 && x + 2 < w {
                                for &(dx, ro, wt) in &taps {
                                    let t = &mut e[ro + (x as isize + dx) as usize];
                                    *t += if pow2 { err * wt * idiv } else { err * wt / div };
                                }
                            } else {
                                for &(dx, ro, wt) in &taps {
                                    let xx = x as isize + dx;
                                    if xx >= 0 && (xx as usize) < w {
                                        e[ro + xx as usize] += if pow2 { err * wt * idiv } else { err * wt / div };
                                    }
                                }
                            }
                        }
                    }
                });
            }
        }
        if mono {
            let [c0, c1, c2] = &mut img.c;
            c1.clone_from(c0);
            c2.clone_from(c0);
        }
    }
}

pub fn dither() -> Box<dyn Module> {
    picfx(
        "dither",
        "Dithering to a few levels per colour (Bits): ordered (Bayer 2×2 / 4×4 / 8×8, clustered-dot halftone), noise (white, blue, interleaved gradient) or error diffusion (Floyd–Steinberg, False Floyd–Steinberg, Jarvis–Judice–Ninke, Stucki, Burkes, Sierra, Two-row Sierra, Sierra Lite, Atkinson). Mono: the brightness only, in black and white / grey. Amount scales the dither (0 = plain rounding). Serpentine: error diffusion alternates direction per row. Animate: the noise patterns move every frame.",
        &IN3,
        vec![
            Param::choice("algo", "Algorithm", DITHERS, 9),
            Param::float("bits", "Bits", 1.0, 8.0, 1.0, "bit"),
            Param::toggle("mono", "Mono", false),
            Param::float("amount", "Amount", 0.0, 1.0, 1.0, ""),
            Param::toggle("serp", "Serpentine", true),
            Param::toggle("anim", "Animate noise", false),
        ],
        Box::new(Dither { tabs: Vec::new(), err: Default::default(), luma: Vec::new() }),
    )
}

// ---------------------------------------------------------------------------
// Temporal filter (multimode, per pixel across frames)
// ---------------------------------------------------------------------------

struct Temporal {
    lp: [Vec<f32>; 3],
}

impl Effect for Temporal {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (k, gain, off) = (p[0].clamp(0.0, 1.0), p[1], p[2]);
        let n = img.w * img.h;
        for c in 0..3 {
            if self.lp[c].len() != n {
                self.lp[c].clone_from(&img.c[c]);
            }
            img.more[c].resize(n, 0.0);
            let lp = &mut self.lp[c];
            let (x, hp) = (&mut img.c[c], &mut img.more[c]);
            x.par_iter_mut().zip(lp.par_iter_mut()).zip(hp.par_iter_mut()).for_each(|((x, l), h)| {
                // one-pole low-pass per pixel over frames; high-pass = the rest
                *l += k * (*x - *l);
                *h = (*x - *l) * gain + off;
                *x = *l;
            });
        }
    }
    fn reset(&mut self) {
        self.lp = Default::default();
    }
}

pub fn temporal() -> Box<dyn Module> {
    picfx_with(
        "tfilter",
        Category::Time,
        "Temporal multimode filter: every pixel filtered over time (frames). Low-pass out (trails, smoothed motion) and high-pass out (only what changes: moving edges). Cutoff: how much of each new frame gets in (1 = all, small = long trails). The high-pass gets a gain and an offset (0.5 shows it around mid-grey).",
        &IN3,
        &[port("lr", "LP R"), port("lg", "LP G"), port("lb", "LP B"), port("hr", "HP R"), port("hg", "HP G"), port("hb", "HP B")],
        vec![Param::log("cutoff", "Cutoff", 0.001, 1.0, 0.2, ""), Param::float("hp_gain", "HP gain", 0.0, 8.0, 1.0, "×"), Param::float("hp_off", "HP offset", 0.0, 1.0, 0.0, "")],
        Box::new(Temporal { lp: Default::default() }),
    )
}

// ---------------------------------------------------------------------------
// Chemical oscillator (Belousov–Zhabotinsky reaction, video feedback)
// ---------------------------------------------------------------------------

/// Three-chemical cyclic reaction (the classic BZ cellular simulation:
/// each chemical grows by eating the next and is eaten by the previous),
/// run as video feedback: every frame the last state is moved (X / Y),
/// turned (Rot) and zoomed, averaged over each pixel's 3×3 neighbours, then
/// reacts: a' = a + s·a·(b − c), b' = b + s·b·(c − a), c' = c + s·c·(a − b).
/// Waves, rings and spirals travel through it.
struct Chem {
    st: [Vec<f32>; 3],
    tmp: [Vec<f32>; 3],
    seeded: bool,
    re_last: f32,
}

impl Chem {
    fn seed(&mut self, n: usize, frame: u64) {
        for c in 0..3 {
            self.st[c] = (0..n).map(|i| hash01(((frame + 1) << 34) ^ ((c as u64) << 30) ^ i as u64)).collect();
        }
        self.seeded = true;
    }
}

impl Effect for Chem {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (speed, disrupt, sx, sy, rot, zoom, lim, rgb, re) = (p[0], p[1].max(0.0), p[2], p[3], p[4].to_radians(), p[5].max(0.05), p[6].max(0.0), p[7] >= 0.5, p[8]);
        let (w, h) = (img.w, img.h);
        let n = w * h;
        if !self.seeded || self.st[0].len() != n || re != self.re_last || cx.trig {
            self.seed(n, cx.frame);
        }
        self.re_last = re;
        // 1. feedback transform of the last state (wraps around)
        let (ccx, ccy) = (w as f32 * 0.5, h as f32 * 0.5);
        let (cs, sn) = (rot.cos(), rot.sin());
        let identity = sx == 0.0 && sy == 0.0 && rot == 0.0 && zoom == 1.0;
        for c in 0..3 {
            self.tmp[c].resize(n, 0.0);
            if identity {
                self.tmp[c].copy_from_slice(&self.st[c]);
            }
        }
        if !identity {
            // (v0.8.158) the movement map (where a pixel's content was) is computed once per
            // pixel and used for the three planes (it was computed per plane: the same
            // expressions on the same inputs); `% w` / `% h` of a value ≤ w (≤ h) become a
            // compare-and-subtract (rem_euclid can round up to exactly w; NaN → 0 as before)
            let src = &self.st;
            let [t0, t1, t2] = &mut self.tmp;
            t0.par_chunks_mut(w).zip(t1.par_chunks_mut(w)).zip(t2.par_chunks_mut(w)).enumerate().for_each(|(y, ((o0, o1), o2))| {
                for (x, ((o0, o1), o2)) in o0.iter_mut().zip(o1.iter_mut()).zip(o2.iter_mut()).enumerate() {
                    // where this pixel's content was a frame ago
                    let (dx, dy) = ((x as f32 - ccx - sx) / zoom, (y as f32 - ccy - sy) / zoom);
                    let (u, v) = (cs * dx + sn * dy + ccx, -sn * dx + cs * dy + ccy);
                    let (u, v) = (u.rem_euclid(w as f32), v.rem_euclid(h as f32));
                    let wrap = |i: usize, n: usize| if i >= n { i - n } else { i };
                    let (x0, y0) = (wrap(u as usize, w), wrap(v as usize, h));
                    let (x1, y1) = (wrap(x0 + 1, w), wrap(y0 + 1, h));
                    let (fx, fy) = (u.fract(), v.fract());
                    for (src, o) in src.iter().zip([o0, o1, o2]) {
                        let a = src[y0 * w + x0] + fx * (src[y0 * w + x1] - src[y0 * w + x0]);
                        let b = src[y1 * w + x0] + fx * (src[y1 * w + x1] - src[y1 * w + x0]);
                        *o = a + fy * (b - a);
                    }
                }
            });
        }
        // 2. neighbourhood average + reaction (+ disruption, speed limit)
        let t = &self.tmp;
        let frame = cx.frame;
        let [s0, s1, s2] = &mut self.st;
        s0.par_chunks_mut(w).zip(s1.par_chunks_mut(w)).zip(s2.par_chunks_mut(w)).enumerate().for_each(|(y, ((r0, r1), r2))| {
            let ys = [(y + h - 1) % h, y, (y + 1) % h];
            // (v0.8.158) the neighbourhood's three rows of each plane sliced once per row, and
            // the columns' wrap only at the two edge pixels (inside: x − 1, x, x + 1 directly) —
            // the same nine values added in the same order
            let rows: [[&[f32]; 3]; 3] = std::array::from_fn(|c| std::array::from_fn(|k| &t[c][ys[k] * w..ys[k] * w + w]));
            let mut px = |x: usize, xs: [usize; 3]| {
                let mut m = [0f32; 3];
                for (c, mc) in m.iter_mut().enumerate() {
                    let mut acc = 0.0;
                    for row in &rows[c] {
                        for &xx in &xs {
                            acc += row[xx];
                        }
                    }
                    *mc = acc * (1.0 / 9.0);
                }
                let (a, b, c) = (m[0], m[1], m[2]);
                let mut na = a + speed * a * (b - c);
                let mut nb = b + speed * b * (c - a);
                let mut nc = c + speed * c * (a - b);
                if disrupt > 0.0 {
                    let k = ((frame << 40) ^ ((y * w + x) as u64)) * 3;
                    na += disrupt * (hash01(k) - 0.5);
                    nb += disrupt * (hash01(k + 1) - 0.5);
                    nc += disrupt * (hash01(k + 2) - 0.5);
                }
                // speed limit: at most `lim` change per frame
                // (t[c][y·w + x]: ys[1] = y)
                let pa = rows[0][1][x];
                let pb = rows[1][1][x];
                let pc = rows[2][1][x];
                r0[x] = (pa + (na - pa).clamp(-lim, lim)).clamp(0.0, 1.0);
                r1[x] = (pb + (nb - pb).clamp(-lim, lim)).clamp(0.0, 1.0);
                r2[x] = (pc + (nc - pc).clamp(-lim, lim)).clamp(0.0, 1.0);
            };
            if w >= 3 {
                px(0, [w - 1, 0, 1]);
                for x in 1..w - 1 {
                    px(x, [x - 1, x, x + 1]);
                }
                px(w - 1, [w - 2, w - 1, 0]);
            } else {
                for x in 0..w {
                    px(x, [(x + w - 1) % w, x, (x + 1) % w]);
                }
            }
        });
        // 3. out: the three chemicals as R, G, B (or the first as grey)
        for c in 0..3 {
            img.c[c].clone_from(&self.st[if rgb { c } else { 0 }]);
        }
    }
    fn reset(&mut self) {
        self.seeded = false;
    }
}

pub fn chemical() -> Box<dyn Module> {
    picfx_with(
        "chem",
        Category::Generator,
        "Chemical oscillator (in the spirit of Vsynth's, after the Belousov–Zhabotinsky reaction): three chemicals that eat each other in a cycle, simulated as video feedback — travelling waves, rings and spirals. Speed: reaction rate. Disrupt: random noise added every frame. X / Y (px), Rot (°) and Zoom move the last frame before each step (drift, swirl, tunnel). Speedlim: the most any pixel may change per frame (1 = free). RGB: the three chemicals as R, G, B (off: the first as grey). Re: flip to start over (or a rising Reset input).",
        &[port("reset", "Reset")],
        &OUT3,
        vec![
            Param::float("speed", "Speed", 0.0, 3.0, 1.0, ""),
            Param::float("disrupt", "Disrupt", 0.0, 1.0, 0.0, ""),
            Param::float("x", "X", -8.0, 8.0, 0.0, "px"),
            Param::float("y", "Y", -8.0, 8.0, 0.0, "px"),
            Param::float("rot", "Rot", -10.0, 10.0, 0.0, "°"),
            Param::float("zoom", "Zoom", 0.8, 1.25, 1.0, "×"),
            Param::float("speedlim", "Speedlim", 0.0, 1.0, 1.0, ""),
            Param::toggle("rgb", "RGB", true),
            Param::toggle("re", "Re (flip to restart)", false),
        ],
        Box::new(Chem { st: Default::default(), tmp: Default::default(), seeded: false, re_last: 0.0 }),
    )
}
