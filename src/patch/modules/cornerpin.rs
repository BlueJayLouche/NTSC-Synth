//! Corner pin: the picture placed onto any four-cornered shape — stick it to
//! a wall, a screen, a box side in the background picture — by moving its
//! four corners (on the module face's handles, or with the corner knobs and
//! their modulation jacks).
//!
//! - **Mapping**: Perspective (a homography: straight lines stay straight,
//!   like a flat surface seen in perspective) or Bilinear (the corners pulled
//!   independently: a twisted, non-flat patch).
//! - **Direction**: Pin (the whole picture onto the corners) or Unpin (the
//!   corners' area of the picture stretched back to the full frame:
//!   flatten a screen / sign filmed at an angle).
//! - **Content**: source crop; zoom, offset, 90° rotations and flips inside
//!   the shape; what shows beyond the picture's edges (transparent, tiled,
//!   mirror-tiled, edge pixels).
//! - **Compositing**: over the BG inputs, black or the unpinned picture
//!   itself; edge softness (anti-aliasing / feather, convex shapes),
//!   opacity, blend mode; supersampling for small / steep shapes.
//! - **Alignment grid**: a grid and / or outline drawn on the shape (for
//!   lining up a projection or a surface), and the shape's matte on Key.

use super::digital::{picfx_with, Effect, FxCtx, Img};
use crate::patch::{port, Category, Module, Viz};
use crate::stage::Param;
use rayon::prelude::*;

pub const MAPPINGS: &[&str] = &["Perspective", "Bilinear"];
pub const DIRECTIONS: &[&str] = &["Pin picture onto the corners", "Unpin: corners' area to full frame"];
pub const EDGES: &[&str] = &["Transparent", "Repeat (tile)", "Mirror tile", "Edge pixels"];
pub const ROTATIONS: &[&str] = &["0°", "90°", "180°", "270°"];
pub const FLIPS: &[&str] = &["None", "Horizontal", "Vertical", "Both"];
pub const BLENDS: &[&str] = &["Over", "Add", "Multiply", "Screen", "Difference"];
pub const BACKS: &[&str] = &["BG inputs (black if unpatched)", "Black", "The picture, unpinned"];
pub const GRIDS: &[&str] = &["Off", "Grid", "Outline", "Grid + outline"];
pub const QUALITY: &[&str] = &["Bilinear", "Supersampled 2×2"];

/// Corner parameter keys (x, y): top left, top right, bottom right, bottom
/// left (picture coordinates: 0…1, y down).
pub const CORNER_KEYS: [(&str, &str); 4] = [("tl_x", "tl_y"), ("tr_x", "tr_y"), ("br_x", "br_y"), ("bl_x", "bl_y")];
/// Where the corners start (inset a little so the face handles are easy
/// to grab).
pub const CORNER_DEFAULTS: [(f32, f32); 4] = [(0.1, 0.1), (0.9, 0.1), (0.9, 0.9), (0.1, 0.9)];

// parameter indices
const C0: usize = 0; // 8 corner values
const MAPPING: usize = 8;
const DIRECTION: usize = 9;
const CROP_L: usize = 10;
const CROP_R: usize = 11;
const CROP_T: usize = 12;
const CROP_B: usize = 13;
const ZOOM: usize = 14;
const OFF_X: usize = 15;
const OFF_Y: usize = 16;
const ROTATE: usize = 17;
const FLIP: usize = 18;
const EDGE: usize = 19;
const SOFT: usize = 20;
const OPACITY: usize = 21;
const BLEND: usize = 22;
const BACK: usize = 23;
const QUAL: usize = 24;
const GRID: usize = 25;
const GRID_N: usize = 26;
const GRID_W: usize = 27;
const GRID_L: usize = 28;

fn params() -> Vec<Param> {
    let labels = [("TL X", "TL Y"), ("TR X", "TR Y"), ("BR X", "BR Y"), ("BL X", "BL Y")];
    let mut v = Vec::new();
    for k in 0..4 {
        v.push(Param::float(CORNER_KEYS[k].0, labels[k].0, -1.0, 2.0, CORNER_DEFAULTS[k].0, "").in_group("Corners"));
        v.push(Param::float(CORNER_KEYS[k].1, labels[k].1, -1.0, 2.0, CORNER_DEFAULTS[k].1, "").in_group("Corners"));
    }
    v.extend([
        Param::choice("mapping", "Mapping", MAPPINGS, 0).in_group("Mapping"),
        Param::choice("direction", "Direction", DIRECTIONS, 0).in_group("Mapping"),
        Param::float("crop_l", "Crop left", 0.0, 0.49, 0.0, "").in_group("Source"),
        Param::float("crop_r", "Crop right", 0.0, 0.49, 0.0, "").in_group("Source"),
        Param::float("crop_t", "Crop top", 0.0, 0.49, 0.0, "").in_group("Source"),
        Param::float("crop_b", "Crop bottom", 0.0, 0.49, 0.0, "").in_group("Source"),
        Param::log("zoom", "Content zoom", 0.1, 10.0, 1.0, "×").in_group("Content"),
        Param::float("off_x", "Content X", -2.0, 2.0, 0.0, "").in_group("Content"),
        Param::float("off_y", "Content Y", -2.0, 2.0, 0.0, "").in_group("Content"),
        Param::choice("rotate", "Content rotation", ROTATIONS, 0).in_group("Content"),
        Param::choice("flip", "Flip", FLIPS, 0).in_group("Content"),
        Param::choice("edge", "Beyond the edges", EDGES, 0).in_group("Content"),
        Param::float("soft", "Edge softness", 0.0, 64.0, 1.0, "px").in_group("Compositing"),
        Param::float("opacity", "Opacity", 0.0, 1.0, 1.0, "").in_group("Compositing"),
        Param::choice("blend", "Blend", BLENDS, 0).in_group("Compositing"),
        Param::choice("back", "Background", BACKS, 0).in_group("Compositing"),
        Param::choice("quality", "Quality", QUALITY, 0).in_group("Compositing"),
        Param::choice("grid", "Alignment grid", GRIDS, 0).in_group("Grid"),
        Param::int("grid_n", "Grid cells", 1, 32, 8).in_group("Grid"),
        Param::float("grid_w", "Grid line width", 0.5, 6.0, 1.0, "px").in_group("Grid"),
        Param::float("grid_l", "Grid brightness", 0.0, 1.0, 1.0, "").in_group("Grid"),
    ]);
    v
}

/// A plane-to-plane perspective map: (s, t) in the unit square -> the quad
/// (x, y) = ((a s + b t + c) / w, (d s + e t + f) / w), w = g s + h t + 1
/// (Heckbert's square-to-quad), and its adjugate for the way back.
#[derive(Clone, Copy, Debug)]
pub struct Homography {
    m: [f64; 9],
    inv: [f64; 9],
    det: f64,
}

impl Homography {
    /// Unit square (0,0) (1,0) (1,1) (0,1) -> `q` (TL, TR, BR, BL).
    pub fn square_to_quad(q: &[(f64, f64); 4]) -> Option<Self> {
        let [(x0, y0), (x1, y1), (x2, y2), (x3, y3)] = *q;
        let (dx1, dx2, dx3) = (x1 - x2, x3 - x2, x0 - x1 + x2 - x3);
        let (dy1, dy2, dy3) = (y1 - y2, y3 - y2, y0 - y1 + y2 - y3);
        let den = dx1 * dy2 - dx2 * dy1;
        let (g, h) = if dx3.abs() < 1e-12 && dy3.abs() < 1e-12 {
            (0.0, 0.0)
        } else {
            if den.abs() < 1e-12 {
                return None;
            }
            ((dx3 * dy2 - dx2 * dy3) / den, (dx1 * dy3 - dx3 * dy1) / den)
        };
        let m = [x1 - x0 + g * x1, x3 - x0 + h * x3, x0, y1 - y0 + g * y1, y3 - y0 + h * y3, y0, g, h, 1.0];
        let [a, b, c, d, e, f, g, h, i] = m;
        let inv = [e * i - f * h, c * h - b * i, b * f - c * e, f * g - d * i, a * i - c * g, c * d - a * f, d * h - e * g, b * g - a * h, a * e - b * d];
        let det = a * inv[0] + b * inv[3] + c * inv[6];
        if det.abs() < 1e-15 || !det.is_finite() {
            return None;
        }
        Some(Homography { m, inv, det })
    }
    #[inline(always)]
    pub fn forward(&self, s: f64, t: f64) -> (f64, f64) {
        let m = &self.m;
        let w = m[6] * s + m[7] * t + 1.0;
        ((m[0] * s + m[1] * t + m[2]) / w, (m[3] * s + m[4] * t + m[5]) / w)
    }
    /// (s, t) of quad point (x, y); None behind the horizon (the mirror
    /// image of the plane).
    #[inline(always)]
    pub fn inverse(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        let v = &self.inv;
        let w = v[6] * x + v[7] * y + v[8];
        if w * self.det <= 0.0 {
            return None;
        }
        Some(((v[0] * x + v[1] * y + v[2]) / w, (v[3] * x + v[4] * y + v[5]) / w))
    }
}

#[inline(always)]
fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

/// (s, t) of point `p` in the bilinear patch through `q` (TL, TR, BR, BL)
/// (inverse bilinear interpolation; the root inside the patch).
#[inline]
pub fn inv_bilinear(q: &[(f64, f64); 4], p: (f64, f64)) -> Option<(f64, f64)> {
    let (a, b, c, d) = (q[0], q[1], q[2], q[3]);
    let e = (b.0 - a.0, b.1 - a.1);
    let f = (d.0 - a.0, d.1 - a.1);
    let g = (a.0 - b.0 + c.0 - d.0, a.1 - b.1 + c.1 - d.1);
    let h = (p.0 - a.0, p.1 - a.1);
    let k2 = cross(g, f);
    let k1 = cross(e, f) + cross(h, g);
    let k0 = cross(h, e);
    let s_of = |t: f64| {
        let (dx, dy) = (e.0 + g.0 * t, e.1 + g.1 * t);
        if dx.abs() >= dy.abs() {
            (h.0 - f.0 * t) / dx
        } else {
            (h.1 - f.1 * t) / dy
        }
    };
    let inside = |s: f64, t: f64| (-1e-9..=1.0 + 1e-9).contains(&s) && (-1e-9..=1.0 + 1e-9).contains(&t);
    if k2.abs() < 1e-12 * (k1.abs() + 1.0) {
        if k1.abs() < 1e-15 {
            return None;
        }
        let t = -k0 / k1;
        let s = s_of(t);
        return (s.is_finite() && t.is_finite()).then_some((s, t));
    }
    let disc = k1 * k1 - 4.0 * k0 * k2;
    if disc < 0.0 {
        return None;
    }
    let w = disc.sqrt();
    let ik2 = 0.5 / k2;
    let t = (-k1 - w) * ik2;
    let s = s_of(t);
    if inside(s, t) {
        return Some((s, t));
    }
    let t2 = (-k1 + w) * ik2;
    let s2 = s_of(t2);
    if inside(s2, t2) {
        return Some((s2, t2));
    }
    // outside the patch: the root nearer to it (soft edges, grids)
    let dist = |s: f64, t: f64| (s.clamp(0.0, 1.0) - s).abs() + (t.clamp(0.0, 1.0) - t).abs();
    let (a1, a2) = (dist(s, t), dist(s2, t2));
    let r = if a1 <= a2 { (s, t) } else { (s2, t2) };
    (r.0.is_finite() && r.1.is_finite()).then_some(r)
}

/// Content coordinate after the edge rule; None = transparent.
#[inline(always)]
fn edge(v: f64, mode: usize) -> Option<f64> {
    match mode {
        1 => Some(v.rem_euclid(1.0)),
        2 => {
            let m = v.rem_euclid(2.0);
            Some(if m > 1.0 { 2.0 - m } else { m })
        }
        3 => Some(v.clamp(0.0, 1.0)),
        _ => (0.0..=1.0).contains(&v).then_some(v),
    }
}

/// Bilinear read of three planes at pixel position (x, y), edges clamped.
#[inline(always)]
fn sample3(src: &[Vec<f32>; 3], w: usize, h: usize, x: f64, y: f64) -> [f32; 3] {
    let x = x.clamp(0.0, (w - 1) as f64);
    let y = y.clamp(0.0, (h - 1) as f64);
    let (x0, y0) = (x as usize, y as usize);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    let (fx, fy) = ((x - x0 as f64) as f32, (y - y0 as f64) as f32);
    let mut o = [0.0f32; 3];
    for c in 0..3 {
        let p = &src[c];
        let a = p[y0 * w + x0] + fx * (p[y0 * w + x1] - p[y0 * w + x0]);
        let b = p[y1 * w + x0] + fx * (p[y1 * w + x1] - p[y1 * w + x0]);
        o[c] = a + fy * (b - a);
    }
    o
}

#[inline(always)]
fn blend(mode: usize, bg: f32, fg: f32) -> f32 {
    match mode {
        1 => bg + fg,
        2 => bg * fg,
        3 => 1.0 - (1.0 - bg) * (1.0 - fg),
        4 => (bg - fg).abs(),
        _ => fg,
    }
}

/// Everything the per-pixel work needs for a frame.
struct Setup {
    /// Corners in pixels (TL, TR, BR, BL).
    q: [(f64, f64); 4],
    hom: Option<Homography>,
    bilinear: bool,
    unpin: bool,
    /// Convex: per-edge (origin, inward unit normal) for soft edges.
    edges: Option<[((f64, f64), (f64, f64)); 4]>,
    crop: [f64; 4],
    zoom: f64,
    off: (f64, f64),
    rot: usize,
    flip: usize,
    edge: usize,
    soft: f64,
    grid: usize,
    grid_n: f64,
    grid_w: f64,
}

impl Setup {
    /// Quad (s, t) of output pixel position (x, y) (pixels), Pin mode.
    #[inline(always)]
    fn st(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        if self.bilinear {
            inv_bilinear(&self.q, (x, y))
        } else {
            self.hom.as_ref()?.inverse(x, y)
        }
    }
    /// Content (s, t) -> source pixel position (or transparent).
    #[inline(always)]
    fn content(&self, s: f64, t: f64, w: usize, h: usize) -> Option<(f64, f64)> {
        let (mut s, mut t) = ((s - 0.5) / self.zoom + 0.5 - self.off.0, (t - 0.5) / self.zoom + 0.5 - self.off.1);
        // rotations about the middle (clockwise), then flips
        for _ in 0..self.rot {
            (s, t) = (t, 1.0 - s);
        }
        if self.flip & 1 != 0 {
            s = 1.0 - s;
        }
        if self.flip & 2 != 0 {
            t = 1.0 - t;
        }
        let s = edge(s, self.edge)?;
        let t = edge(t, self.edge)?;
        let [l, r, tp, b] = self.crop;
        let u = l + s * (1.0 - l - r);
        let v = tp + t * (1.0 - tp - b);
        Some((u * w as f64 - 0.5, v * h as f64 - 0.5))
    }
    /// Coverage of output pixel position (x, y) given its quad (s, t).
    #[inline(always)]
    fn cover(&self, x: f64, y: f64, st: (f64, f64)) -> f64 {
        if self.unpin {
            return 1.0;
        }
        match &self.edges {
            Some(es) if self.soft > 0.0 => {
                let mut d = f64::MAX;
                for &(o, n) in es {
                    d = d.min((x - o.0) * n.0 + (y - o.1) * n.1);
                }
                (d / self.soft + 0.5).clamp(0.0, 1.0)
            }
            _ => {
                let inside = (0.0..=1.0).contains(&st.0) && (0.0..=1.0).contains(&st.1);
                if inside {
                    1.0
                } else {
                    0.0
                }
            }
        }
    }
}

#[derive(Default)]
pub struct CornerPin {
    viz: Vec<f32>,
    /// Last frame's input planes, reused for this frame's output (no
    /// allocation per frame).
    spare: [Vec<f32>; 3],
    keybuf: Vec<f32>,
}

impl Effect for CornerPin {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        if w < 2 || h < 2 {
            return;
        }
        let pf = |i: usize| p.get(i).copied().unwrap_or(0.0) as f64;
        let pi = |i: usize| pf(i).round().max(0.0) as usize;
        self.viz = p[C0..C0 + 8].to_vec();
        let q: [(f64, f64); 4] = std::array::from_fn(|k| (pf(C0 + 2 * k) * w as f64, pf(C0 + 2 * k + 1) * h as f64));
        // convex (all turns one way): soft edges from the edge lines
        let area: f64 = (0..4).map(|k| cross(q[k], q[(k + 1) % 4])).sum::<f64>() * 0.5;
        let turns: Vec<f64> = (0..4)
            .map(|k| {
                let (a, b, c) = (q[k], q[(k + 1) % 4], q[(k + 2) % 4]);
                cross((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1))
            })
            .collect();
        let convex = area.abs() > 1e-6 && (turns.iter().all(|&t| t > 0.0) || turns.iter().all(|&t| t < 0.0));
        let edges = convex.then(|| {
            let sgn = area.signum();
            std::array::from_fn(|k| {
                let (a, b) = (q[k], q[(k + 1) % 4]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let l = (dx * dx + dy * dy).sqrt().max(1e-9);
                // inward normal (y down: a clockwise-on-screen quad has area > 0)
                (a, (-dy / l * sgn, dx / l * sgn))
            })
        });
        let st = Setup {
            q,
            hom: Homography::square_to_quad(&q),
            bilinear: pi(MAPPING) == 1,
            unpin: pi(DIRECTION) == 1,
            edges,
            crop: [pf(CROP_L), pf(CROP_R), pf(CROP_T), pf(CROP_B)].map(|v| v.clamp(0.0, 0.49)),
            zoom: pf(ZOOM).max(0.01),
            off: (pf(OFF_X), pf(OFF_Y)),
            rot: pi(ROTATE) % 4,
            flip: pi(FLIP) % 4,
            edge: pi(EDGE),
            soft: pf(SOFT).max(0.0),
            grid: pi(GRID),
            grid_n: pf(GRID_N).round().max(1.0),
            grid_w: pf(GRID_W).max(0.1),
        };
        let opacity = pf(OPACITY).clamp(0.0, 1.0) as f32;
        let mode = pi(BLEND);
        let back = pi(BACK);
        let ss = pi(QUAL) == 1;
        let grid_l = pf(GRID_L) as f32;
        // the picture to pin (read while the output is written)
        let src: [Vec<f32>; 3] = std::mem::take(&mut img.c);
        let bg_in = img.ext.len() >= 3 && img.ext[..3].iter().all(|e| e.len() == w * h);
        // (every sample is written: no clearing)
        let mut out = std::mem::take(&mut self.spare);
        for o in &mut out {
            o.resize(w * h, 0.0);
        }
        let mut key = std::mem::take(&mut self.keybuf);
        key.resize(w * h, 0.0);
        let subs: &[(f64, f64)] = if ss { &[(-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25)] } else { &[(0.0, 0.0)] };
        let ext = &img.ext;
        {
            let [o0, o1, o2] = &mut out;
            o0.par_chunks_mut(w)
                .zip(o1.par_chunks_mut(w))
                .zip(o2.par_chunks_mut(w))
                .zip(key.par_chunks_mut(w))
                .enumerate()
                .for_each(|(y, (((r0, r1), r2), kr))| {
                    for x in 0..w {
                        let i = y * w + x;
                        let bg = match back {
                            0 if bg_in => [ext[0][i], ext[1][i], ext[2][i]],
                            2 => [src[0][i], src[1][i], src[2][i]],
                            _ => [0.0; 3],
                        };
                        // premultiplied colour and coverage over the subsamples
                        let mut acc = [0.0f32; 3];
                        let mut cov = 0.0f32;
                        let mut on_grid = 0.0f32;
                        for &(dx, dy) in subs {
                            let (px, py) = (x as f64 + 0.5 + dx, y as f64 + 0.5 + dy);
                            let (qs, a) = if st.unpin {
                                // output = the unit square; the picture is read at the quad
                                let (s, t) = (px / w as f64, py / h as f64);
                                ((s, t), 1.0)
                            } else {
                                match st.st(px, py) {
                                    Some(qs) => (qs, st.cover(px, py, qs)),
                                    None => continue,
                                }
                            };
                            if a <= 0.0 {
                                continue;
                            }
                            // (pixels just outside the shape, softened in: its edge)
                            let qc = if st.unpin { qs } else { (qs.0.clamp(0.0, 1.0), qs.1.clamp(0.0, 1.0)) };
                            let Some((cx, cy)) = st.content(qc.0, qc.1, w, h) else { continue };
                            let (sx, sy) = if st.unpin {
                                // content coordinate -> the quad in the picture
                                let (u, v) = ((cx + 0.5) / w as f64, (cy + 0.5) / h as f64);
                                let pt = if st.bilinear {
                                    let (a0, b0, c0, d0) = (st.q[0], st.q[1], st.q[2], st.q[3]);
                                    let x = a0.0 * (1.0 - u) * (1.0 - v) + b0.0 * u * (1.0 - v) + c0.0 * u * v + d0.0 * (1.0 - u) * v;
                                    let y = a0.1 * (1.0 - u) * (1.0 - v) + b0.1 * u * (1.0 - v) + c0.1 * u * v + d0.1 * (1.0 - u) * v;
                                    Some((x, y))
                                } else {
                                    st.hom.as_ref().map(|hm| hm.forward(u, v))
                                };
                                match pt {
                                    Some((x, y)) => (x - 0.5, y - 0.5),
                                    None => continue,
                                }
                            } else {
                                (cx, cy)
                            };
                            let c = sample3(&src, w, h, sx, sy);
                            let a = a as f32;
                            for k in 0..3 {
                                acc[k] += c[k] * a;
                            }
                            cov += a;
                            // alignment grid / outline (pin: on the shape)
                            if st.grid > 0 && !st.unpin {
                                // local scale of (s, t) per pixel: a step to the side
                                let d = st.st(px + 1.0, py).zip(st.st(px, py + 1.0));
                                if let Some(((s1, t1), (s2, t2))) = d {
                                    let n = st.grid_n;
                                    let fs = ((s1 - qs.0).abs() + (s2 - qs.0).abs()).max(1e-9) * n;
                                    let ft = ((t1 - qs.1).abs() + (t2 - qs.1).abs()).max(1e-9) * n;
                                    let ds = ((qs.0 * n) - (qs.0 * n).round()).abs() / fs;
                                    let dt = ((qs.1 * n) - (qs.1 * n).round()).abs() / ft;
                                    let edge_s = qs.0.min(1.0 - qs.0) * n / fs;
                                    let edge_t = qs.1.min(1.0 - qs.1) * n / ft;
                                    let hw = st.grid_w * 0.5;
                                    let inner = matches!(st.grid, 1 | 3) && (ds < hw || dt < hw);
                                    let outline = matches!(st.grid, 2 | 3) && (edge_s < hw || edge_t < hw);
                                    if inner || outline {
                                        on_grid += a;
                                    }
                                }
                            }
                        }
                        let ns = subs.len() as f32;
                        let a = cov / ns * opacity;
                        let fg = if cov > 0.0 { acc.map(|v| v / cov) } else { [0.0; 3] };
                        let g = on_grid / ns;
                        let px = |k: usize| {
                            let f = fg[k] + (grid_l - fg[k]) * g.min(1.0);
                            bg[k] + a * (blend(mode, bg[k], f) - bg[k])
                        };
                        r0[x] = px(0);
                        r1[x] = px(1);
                        r2[x] = px(2);
                        kr[x] = a;
                    }
                });
        }
        img.c = out;
        self.keybuf = std::mem::replace(&mut img.aux, key);
        self.spare = src;
    }
    fn viz(&mut self) -> Option<Viz> {
        (!self.viz.is_empty()).then(|| Viz::Values(self.viz.clone()))
    }
}

pub fn cornerpin() -> Box<dyn Module> {
    picfx_with(
        "cornerpin",
        Category::Spatial,
        "Corner pin: the picture placed onto any four corners — stick it to a wall, a screen, the side of a box in the BG picture. Drag the corners on the face (inside the shape: move it all; an edge: its two corners; Shift: fine; double-click a corner: snap it to the frame's corner) or turn / modulate the corner knobs. Mapping: Perspective (a flat surface seen at an angle) or Bilinear (corners pulled freely). Direction Unpin: the corners' area stretched back to the full frame (flatten a screen filmed at an angle). Content: crop, zoom, offset, rotation, flip, and what shows beyond the picture's edges. Compositing: over the BG inputs, black or the unpinned picture; edge softness, opacity, blend mode, supersampling. Alignment grid: a grid / outline on the shape for lining things up. Key: the shape's matte.",
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("bgr", "BG R"), port("bgg", "BG G"), port("bgb", "BG B")],
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("k", "Key")],
        params(),
        Box::new(CornerPin::default()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn defaults() -> Vec<f32> {
        params().iter().map(|p| p.value).collect()
    }

    #[test]
    #[ignore]
    fn bench_pin() {
        let (w, h) = (754, 486);
        for q in 0..2 {
            let mut im = Img::new(w, h);
            im.c = std::array::from_fn(|_| (0..w * h).map(|i| (i % 7) as f32 / 7.0).collect());
            let mut p = defaults();
            p[QUAL] = q as f32;
            let mut fx = CornerPin::default();
            let t = std::time::Instant::now();
            for f in 0..10 {
                fx.run(&mut im, &p, &FxCtx::plain(f, false));
            }
            eprintln!("corner pin q{q}: {:.2} ms/frame", t.elapsed().as_secs_f64() * 100.0);
        }
    }

    #[test]
    fn homography_maps_corners_and_back() {
        let q = [(10.0, 20.0), (300.0, 5.0), (280.0, 200.0), (30.0, 230.0)];
        let h = Homography::square_to_quad(&q).unwrap();
        for (k, &(s, t)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].iter().enumerate() {
            let (x, y) = h.forward(s, t);
            assert!((x - q[k].0).abs() < 1e-9 && (y - q[k].1).abs() < 1e-9);
        }
        let (x, y) = h.forward(0.3, 0.7);
        let (s, t) = h.inverse(x, y).unwrap();
        assert!((s - 0.3).abs() < 1e-9 && (t - 0.7).abs() < 1e-9);
        let (s, t) = inv_bilinear(&q, (0.5 * (q[0].0 + q[1].0), 0.5 * (q[0].1 + q[1].1))).unwrap();
        assert!((s - 0.5).abs() < 1e-9 && t.abs() < 1e-9);
    }

    /// Full-frame corners with no softness and one sample: the picture
    /// comes out as it went in; the key is 1.
    #[test]
    fn full_frame_pin_is_the_identity() {
        let (w, h) = (64, 48);
        let mut im = Img::new(w, h);
        for c in 0..3 {
            im.c[c] = (0..w * h).map(|i| ((i * (c + 1)) % 23) as f32 / 23.0).collect();
        }
        let orig = im.c.clone();
        let mut p = defaults();
        for (k, &(x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].iter().enumerate() {
            p[2 * k] = x;
            p[2 * k + 1] = y;
        }
        p[SOFT] = 0.0;
        p[QUAL] = 0.0;
        for mapping in 0..2 {
            p[MAPPING] = mapping as f32;
            let mut img = Img { c: orig.clone(), ..Img::new(w, h) };
            CornerPin::default().run(&mut img, &p, &FxCtx::plain(0, false));
            for c in 0..3 {
                for i in 0..w * h {
                    assert!((img.c[c][i] - orig[c][i]).abs() < 1e-4, "mapping {mapping} plane {c} px {i}");
                }
            }
            assert!(img.aux.iter().all(|&k| (k - 1.0).abs() < 1e-6));
        }
    }

    /// A smaller quad: inside shows the picture's middle, outside the BG;
    /// pinning then unpinning with the same corners gives the picture back
    /// (inside the shape).
    #[test]
    fn pin_then_unpin_round_trips() {
        let (w, h) = (96, 72);
        let ramp: [Vec<f32>; 3] = std::array::from_fn(|c| (0..w * h).map(|i| if c == 0 { (i % w) as f32 / w as f32 } else { (i / w) as f32 / h as f32 }).collect());
        let mut p = defaults();
        let corners = [(0.15, 0.2), (0.85, 0.1), (0.8, 0.9), (0.2, 0.8)];
        for (k, &(x, y)) in corners.iter().enumerate() {
            p[2 * k] = x;
            p[2 * k + 1] = y;
        }
        p[QUAL] = 0.0;
        let mut a = Img { c: ramp.clone(), ..Img::new(w, h) };
        a.ext = vec![vec![0.5; w * h], vec![0.5; w * h], vec![0.5; w * h]];
        CornerPin::default().run(&mut a, &p, &FxCtx::plain(0, false));
        // outside: the BG; the key is 0 there
        assert_eq!(a.c[0][2 * w + 2], 0.5);
        assert_eq!(a.aux[2 * w + 2], 0.0);
        // the shape's middle shows the picture's middle
        let hm = Homography::square_to_quad(&corners.map(|(x, y)| (x as f64 * w as f64, y as f64 * h as f64))).unwrap();
        let (mx, my) = hm.forward(0.5, 0.5);
        let i = my as usize * w + mx as usize;
        assert!((a.c[0][i] - 0.5).abs() < 0.03 && (a.c[1][i] - 0.5).abs() < 0.03);
        // unpin it again
        p[DIRECTION] = 1.0;
        let mut b = Img { c: a.c.clone(), ..Img::new(w, h) };
        CornerPin::default().run(&mut b, &p, &FxCtx::plain(0, false));
        let mut worst = 0.0f32;
        for y in 8..h - 8 {
            for x in 8..w - 8 {
                worst = worst.max((b.c[0][y * w + x] - ramp[0][y * w + x]).abs());
            }
        }
        assert!(worst < 0.03, "round trip error {worst}");
    }
}
