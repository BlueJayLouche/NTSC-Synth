//! Scan-processor effects (after the Rutt/Etra Scan Processor and
//! Scanimate): the picture is redrawn by an electron beam whose deflection
//! the effect bends, and filmed off the tube.
//!
//! How those machines worked: the input video (a camera on artwork, or any
//! video) set the beam intensity (Z), and the monitor's horizontal /
//! vertical sweep ramps were not fixed but processed — summed with control
//! voltages, with the video itself (Rutt/Etra: brightness added to the
//! vertical deflection lifts each scan line where the picture is bright,
//! the "landscape" of lines), multiplied by sine / cosine (rotation),
//! scaled (zoom, squash, flip), bent by function generators (Scanimate's
//! bends, twists and ripples). Fewer, spaced sweeps leave the lines visible.
//! A camera re-scanned the CRT (the colour came later, from a colouriser).
//!
//! Here: every scan line of the effect is a path of the beam (one point per
//! picture column, or per row for vertical lines), its position computed by
//! the module's deflection, its intensity read from the picture. The path
//! is drawn with sub-pixel splats in linear light; a beam that moves faster
//! leaves less light per pixel (energy per picture sample is constant:
//! stretched parts dim, bunched-up parts brighten, as on the tube — *Speed
//! brightness* sets how much). *Spot* blurs the drawn lines to the beam's
//! size. Overlapping lines add up. For the long glow of the tube, patch the
//! output into Afterglow.

use super::digital::{picfx_with, Blur, Effect, FxCtx, Img};
use super::phosphor::GammaLut;
use super::{turn_rad, Phase};
use crate::patch::{port, Category, Module, Port};
use crate::stage::Param;
use crate::standard::Standard;
use rayon::prelude::*;

const IN3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];
const OUT3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];

/// Picture aspect (width / height) of the 720 × h picture (4:3).
const ASPECT: f32 = 4.0 / 3.0;

/// Which effect.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    /// Rutt/Etra raster displacement.
    Displace,
    /// Line-only / wireframe.
    Lines,
    /// Bend / twist / ripple.
    Bend,
    /// Zoom / squash / rotate by deflection.
    Deflect,
}

const Z_MODES: &[&str] = &["Video (colour)", "Video brightness (monochrome)", "Constant (solid lines)"];
const DRAW: &[&str] = &["Horizontal lines", "Vertical lines", "Mesh (both)"];
const SOURCES: &[&str] = &["Luma", "R", "G", "B", "Inverted luma"];
const WAVES: &[&str] = &["Sine", "Triangle", "Square", "Sawtooth"];
const BENDS: &[&str] = &["Arc (half sine)", "Parabola", "S-curve (full sine)", "Corner (V)"];

/// The beam drawing, shared by the four effects.
struct Beam {
    /// Per channel: the light drawn (linear).
    acc: [Vec<f32>; 3],
    /// The picture in linear light.
    lin: [Vec<f32>; 3],
    /// Displacement source (Rutt/Etra), smoothed.
    hmap: Vec<f32>,
    /// Per group: the rows of its band [r0, r1).
    band: Vec<(usize, usize)>,
    /// Per group of lines drawn in parallel: its own light (R, G, B
    /// interleaved), summed into `acc` at the end.
    part: Vec<Vec<f32>>,
    /// Per group: its lines' points (reused).
    pts: Vec<Vec<BeamPt>>,
    /// Scratch for the small blur.
    pts_tmp: Vec<f32>,
    blur: Blur,
    lut: Option<GammaLut>,
}

/// A point of a beam line: position (px; x NaN = blanked) and the light it
/// carries (linear R, G, B × beam current).
#[derive(Clone, Copy)]
struct BeamPt {
    x: f32,
    y: f32,
    c: [f32; 3],
}

impl BeamPt {
    const OFF: BeamPt = BeamPt { x: f32::NAN, y: f32::NAN, c: [0.0; 3] };
}

/// A drawing request: `n` lines across the picture (rows, or columns when
/// `vertical`), each sampled at every pixel along it.
struct Pass {
    n: usize,
    vertical: bool,
    /// The lines moved by this fraction of their spacing (they wrap round:
    /// a line leaving at the bottom comes back at the top). Each line
    /// carries the picture where it is now (the raster moves over a still
    /// picture).
    off: f32,
}

impl Pass {
    /// Place of line `li` across the picture (0…1).
    #[inline(always)]
    fn v(&self, li: usize, n: usize) -> f32 {
        let v = (li as f32 + 0.5 + self.off) / n as f32;
        v - v.floor()
    }
}

impl Beam {
    fn new() -> Self {
        Beam { acc: Default::default(), lin: Default::default(), hmap: Vec::new(), band: Vec::new(), part: Vec::new(), pts: Vec::new(), pts_tmp: Vec::new(), blur: Blur::new(), lut: None }
    }

    /// The picture into linear light (gamma 2.2).
    fn linearise(&mut self, img: &Img) {
        self.ensure_lut();
        let lut = self.lut.as_ref().unwrap();
        for c in 0..3 {
            self.lin[c].resize(img.w * img.h, 0.0);
            self.lin[c].par_iter_mut().zip(img.c[c].par_iter()).with_min_len(8192).for_each(|(l, &v)| *l = lut.dec(v));
        }
    }

    /// (v0.8.159) The gamma table (made once).
    fn ensure_lut(&mut self) {
        if self.lut.is_none() {
            self.lut = Some(GammaLut::new(2.2));
        }
    }

    fn clear(&mut self, n: usize) {
        for a in self.acc.iter_mut() {
            a.clear();
            a.resize(n, 0.0);
        }
    }

    /// Draw `pass`: `map(u, v)` (picture fractions 0…1: u along the line, v
    /// the line's place) gives the beam position in pixels (None = blanked);
    /// `z` = how the intensity is taken; `gain` the beam current; `sb` the
    /// speed brightness (1 = energy per sample constant, 0 = constant line
    /// brightness). (v0.8.159) `raw`: the picture (gamma) when it was not made linear
    /// (`linearise`) — each point's sample is then made linear where it is read, with the same
    /// table: the same value `lin` holds.
    #[allow(clippy::too_many_arguments)]
    fn draw<F: Fn(f32, f32) -> Option<(f32, f32)> + Sync>(&mut self, w: usize, h: usize, pass: Pass, map: &F, zmode: usize, gain: f32, sb: f32, key: Option<f32>, raw: Option<&[Vec<f32>; 3]>) {
        let (along, across) = if pass.vertical { (h, w) } else { (w, h) };
        let n = pass.n.clamp(1, across);
        // the lines in groups (one per thread), each drawn into its own band
        // of rows (the rows its points reach), the bands then summed: a
        // group costs only the rows it touches. Per group: one sweep computes
        // every point of its lines (position, the picture sample under the
        // line × intensity mode, key, beam current) and the band they reach;
        // then they are drawn. (`map` is a generic: inlined per effect.)
        let groups = rayon::current_num_threads().clamp(1, 16).min(n);
        self.part.resize_with(groups, Vec::new);
        self.band.resize(groups, (0, 0));
        self.pts.resize_with(groups, Vec::new);
        let pass = &pass;
        let lin = &self.lin;
        let lut = self.lut.as_ref().unwrap();
        self.part.par_iter_mut().zip(self.band.par_iter_mut()).zip(self.pts.par_iter_mut()).enumerate().for_each(|(gi, ((buf, band), pts))| {
            let (l0, l1) = (gi * n / groups, (gi + 1) * n / groups);
            let (mut y0, mut y1) = (f32::MAX, f32::MIN);
            pts.clear();
            pts.reserve((l1 - l0) * along);
            let inv_along = 1.0 / along as f32;
            for li in l0..l1 {
                let v = pass.v(li, n);
                let line_px = ((v * across as f32) as usize).min(across - 1);
                for k in 0..along {
                    let u = (k as f32 + 0.5) * inv_along;
                    let Some((x, y)) = map(u, v) else {
                        pts.push(BeamPt::OFF);
                        continue;
                    };
                    let si = if pass.vertical { k * w + line_px } else { line_px * w + k };
                    let rgb = match raw {
                        Some(c) => [lut.dec(c[0][si]), lut.dec(c[1][si]), lut.dec(c[2][si])],
                        None => [lin[0][si], lin[1][si], lin[2][si]],
                    };
                    let z = match (zmode, key) {
                        (0, None) => rgb,
                        _ => {
                            let yl = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2];
                            if key.is_some_and(|t| yl < t) {
                                [0.0; 3]
                            } else {
                                match zmode {
                                    0 => rgb,
                                    1 => [yl; 3],
                                    _ => [1.0; 3],
                                }
                            }
                        }
                    };
                    if z[0] + z[1] + z[2] > 0.0 {
                        y0 = y0.min(y);
                        y1 = y1.max(y);
                    }
                    pts.push(BeamPt { x, y, c: [z[0] * gain, z[1] * gain, z[2] * gain] });
                }
            }
            buf.clear();
            if y0 > y1 {
                *band = (0, 0);
                return;
            }
            // (a splat touches its row and the next; a segment's middle can
            // reach a row beyond a dark end point: one row of margin)
            let r0 = ((y0.floor() - 1.0).max(0.0) as usize).min(h);
            let r1 = ((y1.floor() + 3.0).max(0.0) as usize).min(h);
            *band = (r0, r1);
            let bh = r1 - r0;
            buf.resize(bh * w * 3, 0.0);
            if bh == 0 {
                return;
            }
            let off = r0 as f32;
            for row in pts.chunks(along) {
                for k in 0..along {
                    let p = row[k];
                    if !p.x.is_finite() || p.c[0] + p.c[1] + p.c[2] <= 0.0 {
                        continue;
                    }
                    // to the next point (the last one: a pixel's worth)
                    let q = if k + 1 < along && row[k + 1].x.is_finite() { row[k + 1] } else { p };
                    let (dx, dy) = (q.x - p.x, q.y - p.y);
                    let py = p.y - off;
                    let l2 = dx * dx + dy * dy;
                    if l2 <= 1.0 {
                        // (the usual case: one splat at the segment's middle;
                        // energy per sample, or per pixel of path)
                        let per = if sb < 1.0 { (1.0 - sb) * l2.sqrt().max(1.0) + sb } else { 1.0 };
                        splat3(buf, w, bh, p.x + 0.5 * dx, py + 0.5 * dy, [p.c[0] * per, p.c[1] * per, p.c[2] * per]);
                        continue;
                    }
                    let len = l2.sqrt();
                    let steps = (len.ceil() as usize).clamp(1, 4096);
                    let per = ((1.0 - sb) * len + sb) / steps as f32;
                    let zz = [p.c[0] * per, p.c[1] * per, p.c[2] * per];
                    let inv = 1.0 / steps as f32;
                    for s in 0..steps {
                        let f = (s as f32 + 0.5) * inv;
                        splat3(buf, w, bh, p.x + dx * f, py + dy * f, zz);
                    }
                }
            }
        });
        // sum the bands into the channels, row by row
        let (parts, bands) = (&self.part, &self.band);
        let [a0, a1, a2] = &mut self.acc;
        a0.par_chunks_mut(w).zip(a1.par_chunks_mut(w)).zip(a2.par_chunks_mut(w)).enumerate().for_each(|(y, ((r, g), b))| {
            for (pb, &(r0, r1)) in parts.iter().zip(bands) {
                if y < r0 || y >= r1 {
                    continue;
                }
                let src = &pb[(y - r0) * w * 3..(y - r0 + 1) * w * 3];
                for x in 0..w {
                    r[x] += src[3 * x];
                    g[x] += src[3 * x + 1];
                    b[x] += src[3 * x + 2];
                }
            }
        });
    }

    /// Spot size, then back to video (gamma).
    fn finish(&mut self, img: &mut Img, spot: f32) {
        let (w, h) = (img.w, img.h);
        let lut = self.lut.as_ref().unwrap();
        let mut tmp = std::mem::take(&mut self.pts_tmp);
        for c in 0..3 {
            if spot > 1.2 {
                self.blur.gauss(&mut self.acc[c], w, h, spot, spot);
            } else if spot > 0.2 {
                // the small spot's 3-tap kernel, its column pass writing the
                // video directly (one pass less)
                let a = (0.5 * spot * spot).min(1.0 / 3.0);
                let m = 1.0 - 2.0 * a;
                tmp.resize(w * h, 0.0);
                tmp.par_chunks_mut(w).zip(self.acc[c].par_chunks(w)).for_each(|(d, s)| {
                    for x in 0..w {
                        let l = s[x.saturating_sub(1)];
                        let r = s[(x + 1).min(w - 1)];
                        d[x] = m * s[x] + a * (l + r);
                    }
                });
                let t = &tmp;
                img.c[c].par_chunks_mut(w).enumerate().for_each(|(y, d)| {
                    let (u, cc, dn) = (&t[y.saturating_sub(1) * w..][..w], &t[y * w..][..w], &t[(y + 1).min(h - 1) * w..][..w]);
                    for x in 0..w {
                        d[x] = lut.enc(m * cc[x] + a * (u[x] + dn[x])).min(1.5);
                    }
                });
                continue;
            }
            img.c[c].par_iter_mut().zip(self.acc[c].par_iter()).with_min_len(8192).for_each(|(o, &a)| *o = lut.enc(a).min(1.5));
        }
        self.pts_tmp = tmp;
    }
}

/// Add `v` (R, G, B) at (x, y) (pixel centres at integers), bilinear, into
/// an interleaved R, G, B picture.
#[inline(always)]
pub(crate) fn splat3(acc: &mut [f32], w: usize, h: usize, x: f32, y: f32, v: [f32; 3]) {
    if !(x > -1.0 && y > -1.0 && x < w as f32 && y < h as f32) {
        return;
    }
    let (fx, fy) = (x.floor(), y.floor());
    let (tx, ty) = (x - fx, y - fy);
    let (ix, iy) = (fx as isize, fy as isize);
    let wts = [(1.0 - tx) * (1.0 - ty), tx * (1.0 - ty), (1.0 - tx) * ty, tx * ty];
    if ix >= 0 && iy >= 0 && (ix as usize) + 1 < w && (iy as usize) + 1 < h {
        // inside: the four taps without per-tap checks
        let i0 = 3 * (iy as usize * w + ix as usize);
        let i1 = i0 + 3 * w;
        if let (Some(a), Some(b)) = (acc.get_mut(i0..i0 + 6).map(|s| s as *mut [f32]), acc.get_mut(i1..i1 + 6).map(|s| s as *mut [f32])) {
            // (two disjoint rows of the same buffer)
            let (a, b) = unsafe { (&mut *a, &mut *b) };
            for c in 0..3 {
                a[c] += v[c] * wts[0];
                a[3 + c] += v[c] * wts[1];
                b[c] += v[c] * wts[2];
                b[3 + c] += v[c] * wts[3];
            }
        }
        return;
    }
    let mut add = |xx: isize, yy: isize, wgt: f32| {
        if xx >= 0 && yy >= 0 && (xx as usize) < w && (yy as usize) < h {
            let i = 3 * (yy as usize * w + xx as usize);
            acc[i] += v[0] * wgt;
            acc[i + 1] += v[1] * wgt;
            acc[i + 2] += v[2] * wgt;
        }
    };
    add(ix, iy, wts[0]);
    add(ix + 1, iy, wts[1]);
    add(ix, iy + 1, wts[2]);
    add(ix + 1, iy + 1, wts[3]);
}

/// A small Gaussian (σ ≤ 1.2 px) as a 3-tap kernel [a, 1 − 2a, a] each way
/// (variance 2a = σ²), in place.
pub(crate) fn small_blur(p: &mut [f32], w: usize, h: usize, sigma: f32, tmp: &mut Vec<f32>) {
    let a = (0.5 * sigma * sigma).min(1.0 / 3.0);
    let m = 1.0 - 2.0 * a;
    tmp.resize(w * h, 0.0);
    // rows
    tmp.par_chunks_mut(w).zip(p.par_chunks(w)).for_each(|(d, s)| {
        for x in 0..w {
            let l = s[x.saturating_sub(1)];
            let r = s[(x + 1).min(w - 1)];
            d[x] = m * s[x] + a * (l + r);
        }
    });
    // columns
    let t = &*tmp;
    p.par_chunks_mut(w).enumerate().for_each(|(y, d)| {
        let (u, c, dn) = (&t[y.saturating_sub(1) * w..][..w], &t[y * w..][..w], &t[(y + 1).min(h - 1) * w..][..w]);
        for x in 0..w {
            d[x] = m * c[x] + a * (u[x] + dn[x]);
        }
    });
}

/// Waveform `wave` at phase `p` (cycles), −1…1.
#[inline(always)]
fn wave(wave: usize, p: f32) -> f32 {
    let f = p - p.floor();
    match wave {
        1 => 1.0 - 4.0 * (f - 0.5).abs(),
        2 => {
            if f < 0.5 {
                1.0
            } else {
                -1.0
            }
        }
        3 => 2.0 * f - 1.0,
        _ => (std::f32::consts::TAU * f).sin(),
    }
}

struct Scan {
    kind: Kind,
    beam: Beam,
    /// Speeds integrated frame by frame (scroll; spin, ripple X / Y speed):
    /// a new speed carries on from where the motion is, instead of jumping
    /// by Δspeed × running time (see `Kernel::rates`).
    ph: [Phase; 3],
}

impl Effect for Scan {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let (wf, hf) = (w as f32, h as f32);
        let dt = 1.0 / cx.frame_rate.max(1.0);
        let fr = cx.frame;
        // (v0.8.159) the whole picture is made linear only where it is all read (Rutt/Etra's
        // relief), or where the lines' points are as many as the picture's pixels; else each
        // drawn point's sample is made linear where it is read (`draw`'s `raw`: the same
        // values) — scan lines read only their lines
        self.beam.ensure_lut();
        self.beam.clear(w * h);
        let ci = |v: f32, n: usize| (v.round().max(0.0) as usize).min(n - 1);
        // the last five parameters are common: lines, Z, spot, brightness,
        // speed brightness
        let np = p.len();
        let (lines, zmode, spot, gain, sb) = (p[np - 5].round().max(1.0) as usize, ci(p[np - 4], Z_MODES.len()), p[np - 3].max(0.0), p[np - 2].max(0.0), p[np - 1].clamp(0.0, 1.0));
        match self.kind {
            Kind::Displace => {
                self.beam.linearise(img);
                // amount (picture heights), source, smoothing, tilt, lean, draw
                let (amt, src, smooth, tilt, lean, draw) = (p[0], ci(p[1], SOURCES.len()), p[2].max(0.0), p[3].clamp(0.0, 1.0), p[4], ci(p[5], DRAW.len()));
                // the displacement map
                let lin = &self.beam.lin;
                let lut = self.beam.lut.as_ref().unwrap();
                self.beam.hmap.resize(w * h, 0.0);
                self.beam.hmap.par_iter_mut().enumerate().with_min_len(8192).for_each(|(i, hv)| {
                    let y = 0.299 * lin[0][i] + 0.587 * lin[1][i] + 0.114 * lin[2][i];
                    // (displacement follows the signal level: gamma back)
                    let v = match src {
                        1 => lin[0][i],
                        2 => lin[1][i],
                        3 => lin[2][i],
                        _ => y,
                    };
                    let v = lut.enc(v);
                    *hv = if src == 4 { 1.0 - v } else { v };
                });
                if smooth > 0.35 {
                    self.beam.blur.gauss(&mut self.beam.hmap, w, h, smooth, smooth);
                }
                let hm = std::mem::take(&mut self.beam.hmap);
                let height = |u: f32, v: f32| {
                    let (x, y) = (((u * wf) as usize).min(w - 1), ((v * hf) as usize).min(h - 1));
                    hm[y * w + x]
                };
                // the plane seen at a slant (tilt = 1: flat on), lines lifted
                // by the height, leaning sideways by `lean`
                let map = |u: f32, v: f32, vert: bool| -> Option<(f32, f32)> {
                    let (uu, vv) = if vert { (v, u) } else { (u, v) };
                    let hv = height(uu, vv);
                    let y = 0.5 + (vv - 0.5) * tilt - amt * hv;
                    let x = uu + lean * amt * hv / ASPECT;
                    Some((x * wf - 0.5, y * hf - 0.5))
                };
                if draw != 1 {
                    self.beam.draw(w, h, Pass { n: lines, vertical: false, off: 0.0 }, &|u, v| map(u, v, false), zmode, gain, sb, None, None);
                }
                if draw != 0 {
                    let cols = ((lines as f32 * ASPECT).round() as usize).max(1);
                    self.beam.draw(w, h, Pass { n: cols, vertical: true, off: 0.0 }, &|u, v| map(u, v, true), zmode, gain, sb, None, None);
                }
                self.beam.hmap = hm;
            }
            Kind::Lines => {
                // draw, key threshold, scroll (lines / s), snap to rows
                let (draw, thr, scroll, snap) = (ci(p[0], DRAW.len()), p[1], p[2], p[3] >= 0.5);
                let key = (thr > 0.0).then_some(thr.powf(2.2));
                // the lines travel `scroll` spacings per second over the
                // still picture (integrated in double: exact however long it
                // runs, and a new speed moves on from where they are)
                let off = self.ph[0].at(fr, scroll, dt).rem_euclid(1.0) as f32;
                let n = lines.max(1);
                // snapped: each line on a whole row / column (crisp, no
                // shimmer as it moves: it steps a row at a time); else at
                // its exact place (smooth, split over two rows in between)
                let sn = |a: f32| if snap { (a + 0.5).floor() } else { a };
                let mh = |u: f32, v: f32| Some((u * wf - 0.5, sn(v * hf - 0.5)));
                let mv = |u: f32, v: f32| Some((sn(v * wf - 0.5), u * hf - 0.5));
                let cols = ((n as f32 * ASPECT).round() as usize).max(1);
                // (the points drawn: `draw`'s lines (clamped as there) × their length)
                let pts = if draw != 1 { n.clamp(1, h) * w } else { 0 } + if draw != 0 { cols.clamp(1, w) * h } else { 0 };
                let raw = self.lin_or_raw(img, pts);
                if draw != 1 {
                    self.beam.draw(w, h, Pass { n, vertical: false, off }, &mh, zmode, gain, sb, key, raw);
                }
                if draw != 0 {
                    self.beam.draw(w, h, Pass { n: cols, vertical: true, off }, &mv, zmode, gain, sb, key, raw);
                }
            }
            Kind::Bend => {
                // bend amount, bend shape, twist (° top to bottom), spin (°/s),
                // ripple X (amount, cycles, speed), ripple Y (…), waveform
                let (bend, shape, twist) = (p[0], ci(p[1], BENDS.len()), p[2].to_radians());
                let (rx, rxf, ry, ryf, wv) = (p[4], p[5], p[7], p[8], ci(p[10], WAVES.len()));
                // spun (°) and ripple cycles travelled
                let base = turn_rad(self.ph[0].at(fr, p[3], dt));
                let phx = self.ph[1].at(fr, p[6], dt).rem_euclid(1.0) as f32;
                let phy = self.ph[2].at(fr, p[9], dt).rem_euclid(1.0) as f32;
                // everything that depends on the line alone (twist, ripple X)
                // or on the column alone (bend, ripple Y) is tabled once per
                // frame: per point only a few multiply-adds remain
                let n = lines.clamp(1, h);
                let per_line: Vec<(f32, f32, f32)> = (0..n)
                    .map(|li| {
                        let v = (li as f32 + 0.5) / n as f32;
                        // twist: each line turned about the centre, the angle
                        // growing down the picture; ripple X: pushed sideways
                        let (s, c) = (base + twist * (v - 0.5)).sin_cos();
                        (s, c, rx * wave(wv, rxf * v + phx) * 0.5)
                    })
                    .collect();
                let per_col: Vec<f32> = (0..w)
                    .map(|k| {
                        let u = (k as f32 + 0.5) / wf;
                        // bend: the lines curve (the middle of each line
                        // moves); ripple Y: columns pushed up and down
                        let b = match shape {
                            1 => 1.0 - 4.0 * (u - 0.5) * (u - 0.5),
                            2 => (std::f32::consts::TAU * u).sin(),
                            3 => 1.0 - 2.0 * (u - 0.5).abs(),
                            _ => (std::f32::consts::PI * u).sin(),
                        };
                        ry * wave(wv, ryf * u + phy) * 0.5 - bend * b
                    })
                    .collect();
                let (pl, pc) = (&per_line, &per_col);
                let map = move |u: f32, v: f32| -> Option<(f32, f32)> {
                    let li = ((v * n as f32) as usize).min(n - 1);
                    let k = ((u * wf) as usize).min(w - 1);
                    let (s, c, dx) = pl[li];
                    // centred, aspect-true units
                    let x = (u - 0.5) * ASPECT + dx;
                    let y = v - 0.5 + pc[k];
                    let (xr, yr) = (c * x - s * y, s * x + c * y);
                    Some(((xr / ASPECT + 0.5) * wf - 0.5, (yr + 0.5) * hf - 0.5))
                };
                let raw = self.lin_or_raw(img, lines.clamp(1, h) * w);
                self.beam.draw(w, h, Pass { n: lines, vertical: false, off: 0.0 }, &map, zmode, gain, sb, None, raw);
            }
            Kind::Deflect => {
                // H size, V size, rotate (°), spin (°/s), X, Y, H linearity, V linearity
                let (hs, vs, rot, px, py, hl, vl) = (p[0], p[1], p[2].to_radians(), p[4], p[5], p[6], p[7]);
                let a = rot + turn_rad(self.ph[0].at(fr, p[3], dt));
                let (s, c) = a.sin_cos();
                // a ramp −0.5…0.5 bent by a cubic (ends fixed): linearity > 0
                // crowds the picture in the middle, < 0 at the edges
                let lin_r = |t: f32, k: f32| t + k * (t * t * t * 4.0 - t);
                let map = move |u: f32, v: f32| -> Option<(f32, f32)> {
                    let x = lin_r(u - 0.5, hl) * hs * ASPECT;
                    let y = lin_r(v - 0.5, vl) * vs;
                    let (xr, yr) = (c * x - s * y + px * ASPECT * 0.5, s * x + c * y + py * 0.5);
                    Some(((xr / ASPECT + 0.5) * wf - 0.5, (yr + 0.5) * hf - 0.5))
                };
                let raw = self.lin_or_raw(img, lines.clamp(1, h) * w);
                self.beam.draw(w, h, Pass { n: lines, vertical: false, off: 0.0 }, &map, zmode, gain, sb, None, raw);
            }
        }
        self.beam.finish(img, spot);
    }
}

impl Scan {
    /// (v0.8.159) Where `pts` points will be drawn: the picture made linear when they are at
    /// least as many as its pixels (None: `draw` reads `lin`), else the picture itself, each
    /// point's sample made linear as it is read.
    fn lin_or_raw<'a>(&mut self, img: &'a Img, pts: usize) -> Option<&'a [Vec<f32>; 3]> {
        if pts >= img.w * img.h {
            self.beam.linearise(img);
            None
        } else {
            Some(&img.c)
        }
    }
}

/// The common parameters (last five, in this order: see `Scan::run`).
fn common(lines: i32) -> Vec<Param> {
    vec![
        Param::int("lines", "Lines", 2, 576, lines).in_group("Beam"),
        Param::choice("z", "Intensity (Z)", Z_MODES, 0).in_group("Beam"),
        Param::float("spot", "Spot size", 0.0, 6.0, 0.6, "px").in_group("Beam"),
        Param::log("gain", "Beam current", 0.1, 10.0, 1.0, "×").in_group("Beam"),
        Param::float("sb", "Speed brightness", 0.0, 1.0, 1.0, "").in_group("Beam"),
    ]
}

fn module(kind: Kind) -> Box<dyn Module> {
    let (id, help, mut ps): (&'static str, &'static str, Vec<Param>) = match kind {
        Kind::Displace => (
            "rutt",
            "Raster displacement (Rutt/Etra): the picture's brightness lifts the scan lines — bright parts rise, the picture becomes a landscape of lines. Amount: how far (picture heights; negative pushes down). Source: what lifts them. Smoothing: softens the relief (px). Tilt: the plane seen at a slant (1 = flat on, smaller = lower view). Lean: the lift also pushes sideways. Draw: horizontal lines, vertical lines or a mesh. Beam: number of lines, intensity from the video (colour or monochrome) or constant, spot size, beam current, speed brightness (a beam moving faster leaves less light: steep slopes dim, as on the tube). Patch into Afterglow for the tube's glow.",
            vec![
                Param::float("amt", "Amount", -1.0, 1.0, 0.18, ""),
                Param::choice("src", "Source", SOURCES, 0),
                Param::float("smooth", "Smoothing", 0.0, 20.0, 1.5, "px"),
                Param::float("tilt", "Tilt (plane)", 0.0, 1.0, 0.7, ""),
                Param::float("lean", "Lean", -2.0, 2.0, 0.0, ""),
                Param::choice("draw", "Draw", DRAW, 0),
            ],
        ),
        Kind::Lines => (
            "scanlines",
            "Line-only / wireframe: only some scan lines are drawn, with black between them — the raster made visible. Lines: how many across the picture. Draw: horizontal lines, vertical lines, or a grid (wireframe). Key: lines are drawn only where the picture is brighter than this (0 = everywhere). Scroll: the lines travel over the still picture (spacings per second), each showing the picture where it is now. Snap lines to rows: each line on a whole row (crisp; it steps a row at a time), off: at its exact place (smooth motion, a line between two rows is shared by both). Intensity from the video (colour or monochrome) or constant (solid lines); spot size, beam current, speed brightness.",
            vec![
                Param::choice("draw", "Draw", DRAW, 0),
                Param::float("key", "Key (brightness)", 0.0, 1.0, 0.0, ""),
                Param::float("scroll", "Scroll", -20.0, 20.0, 0.0, "/s"),
                Param::toggle("snap", "Snap lines to rows", true),
            ],
        ),
        Kind::Bend => (
            "bend",
            "Bend / twist / ripple (Scanimate-style deflection waveforms). Bend: the scan lines curve (shape: arc, parabola, S-curve, V corner; amount in picture heights). Twist: each line turned about the centre, the angle growing from top to bottom (°), Spin: the whole raster turning (°/s). Ripple X: the lines pushed sideways by a wave travelling down the picture (amount, cycles per picture, speed in cycles/s); Ripple Y: the columns pushed up and down by a wave across. Waveform: sine, triangle, square, sawtooth. The beam: where lines bunch up the picture brightens, where they spread it dims (speed brightness).",
            vec![
                Param::float("bend", "Bend", -0.5, 0.5, 0.0, ""),
                Param::choice("shape", "Bend shape", BENDS, 0),
                Param::float("twist", "Twist", -720.0, 720.0, 0.0, "°"),
                Param::float("spin", "Spin", -360.0, 360.0, 0.0, "°/s"),
                Param::float("rx", "Ripple X amount", -0.5, 0.5, 0.05, ""),
                Param::float("rxf", "Ripple X cycles", 0.0, 40.0, 3.0, ""),
                Param::float("rxs", "Ripple X speed", -10.0, 10.0, 0.5, "Hz"),
                Param::float("ry", "Ripple Y amount", -0.5, 0.5, 0.0, ""),
                Param::float("ryf", "Ripple Y cycles", 0.0, 40.0, 3.0, ""),
                Param::float("rys", "Ripple Y speed", -10.0, 10.0, 0.0, "Hz"),
                Param::choice("wave", "Waveform", WAVES, 0),
            ],
        ),
        Kind::Deflect => (
            "deflect",
            "Zoom / squash / rotate by deflection: the sweep ramps themselves scaled (H size, V size; negative = flipped), turned (sine / cosine multipliers: Rotate, Spin °/s), moved (X, Y) and bent out of linearity (H / V linearity: an S or a bow in the ramp — the picture crowds at the edges or the middle). Unlike a digital zoom the beam keeps its energy: a squashed raster gets brighter, a stretched one dimmer (speed brightness), and the lines stay lines (zoom in: they spread apart; Lines sets how many).",
            vec![
                Param::float("hs", "H size", -3.0, 3.0, 1.0, ""),
                Param::float("vs", "V size", -3.0, 3.0, 1.0, ""),
                Param::float("rot", "Rotate", -180.0, 180.0, 0.0, "°"),
                Param::float("spin", "Spin", -360.0, 360.0, 0.0, "°/s"),
                Param::float("x", "X", -2.0, 2.0, 0.0, ""),
                Param::float("y", "Y", -2.0, 2.0, 0.0, ""),
                Param::float("hl", "H linearity", -1.0, 1.0, 0.0, ""),
                Param::float("vl", "V linearity", -1.0, 1.0, 0.0, ""),
            ],
        ),
    };
    let lines = match kind {
        Kind::Displace => 96,
        Kind::Lines => 60,
        _ => 576,
    };
    ps.extend(common(lines));
    picfx_with(id, Category::Motion, help, &IN3, &OUT3, ps, Box::new(Scan { kind, beam: Beam::new(), ph: Default::default() }))
}

/// The modules of this file: (id, browser name). Category: Motion.
pub fn list() -> Vec<(&'static str, &'static str)> {
    vec![
        ("rutt", "Raster displacement (Rutt/Etra)"),
        ("scanlines", "Line-only / wireframe"),
        ("bend", "Bend / twist / ripple"),
        ("deflect", "Zoom / squash / rotate (deflection)"),
    ]
}

/// Make a module of this file by id (None: not one of them).
pub fn make(kind: &str, _std: &Standard) -> Option<Box<dyn Module>> {
    let k = match kind {
        "rutt" => Kind::Displace,
        "scanlines" => Kind::Lines,
        "bend" => Kind::Bend,
        "deflect" => Kind::Deflect,
        _ => return None,
    };
    Some(module(k))
}

/// The browser's RGB badges (see `modules::rgb_io`): (RGB in, RGB out),
/// None for ids not of this file.
pub fn rgb_io(id: &str) -> Option<(bool, bool)> {
    match id {
        "rutt" | "scanlines" | "bend" | "deflect" => Some((true, true)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(kind: Kind, p: &[f32], img: &mut Img) {
        let mut s = Scan { kind, beam: Beam::new(), ph: Default::default() };
        s.run(img, p, &FxCtx::plain(0, false));
    }

    fn flat(w: usize, h: usize, v: f32) -> Img {
        let mut im = Img::new(w, h);
        for c in 0..3 {
            im.c[c].iter_mut().for_each(|x| *x = v);
        }
        im
    }

    /// Deflection at size 1 with every line: the picture comes back (the
    /// beam's energy per sample = one pixel's light).
    #[test]
    fn identity_deflection_keeps_the_picture() {
        let (w, h) = (64, 48);
        let mut im = flat(w, h, 0.5);
        run(Kind::Deflect, &[1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 576.0, 0.0, 0.0, 1.0, 1.0], &mut im);
        let mid = im.c[1][24 * w + 32];
        assert!((mid - 0.5).abs() < 0.01, "{mid}");
        // squashed to half height: twice the light per line pair → brighter
        let mut sq = flat(w, h, 0.5);
        run(Kind::Deflect, &[1.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 576.0, 0.0, 0.0, 1.0, 1.0], &mut sq);
        let m2 = sq.c[1][24 * w + 32];
        let top = sq.c[1][2 * w + 32];
        assert!(m2 > 0.6, "squashed not brighter: {m2}");
        assert!(top < 0.01, "outside the squashed raster: {top}");
    }

    /// Rutt/Etra: a bright square lifts its lines (light above where the
    /// lines are on a dark picture).
    #[test]
    fn bright_areas_lift_the_lines() {
        let (w, h) = (80, 60);
        let mut im = flat(w, h, 0.2);
        for y in 20..40 {
            for x in 30..50 {
                for c in 0..3 {
                    im.c[c][y * w + x] = 1.0;
                }
            }
        }
        let p = [0.15, 0.0, 0.0, 1.0, 0.0, 0.0, 12.0, 2.0, 0.0, 1.0, 1.0];
        run(Kind::Displace, &p, &mut im);
        // the line through row ~32 (spacing 5) is lifted by ~0.15·60 ≈ 9 rows
        // inside the square: light near row 23 at x 40, none there at x 10
        let col = |x: usize| (0..h).map(|y| im.c[1][y * w + x]).collect::<Vec<_>>();
        let (inside, outside) = (col(40), col(10));
        let lit_in: Vec<usize> = (0..h).filter(|&y| inside[y] > 0.3).collect();
        let lit_out: Vec<usize> = (0..h).filter(|&y| outside[y] > 0.05).collect();
        assert!(!lit_in.is_empty() && !lit_out.is_empty());
        // the lines inside are higher (smaller y) than outside
        assert!(lit_in[0] + 5 < lit_out[0] + 9 && lit_in.iter().any(|&y| !lit_out.contains(&y)), "in {lit_in:?} out {lit_out:?}");
        // spaced lines: dark rows between them outside the square
        assert!((0..h).any(|y| outside[y] < 0.01));
    }

    /// Line-only: n lines drawn with dark gaps; key hides dark parts.
    #[test]
    fn line_only_draws_spaced_lines() {
        let (w, h) = (40, 40);
        let mut im = flat(w, h, 0.8);
        run(Kind::Lines, &[0.0, 0.0, 0.0, 1.0, 8.0, 0.0, 0.0, 1.0, 1.0], &mut im);
        let lit = (0..h).filter(|&y| im.c[0][y * w + 20] > 0.3).count();
        assert!((7..=16).contains(&lit), "{lit} lit rows");
        let mut dark = flat(w, h, 0.1);
        run(Kind::Lines, &[0.0, 0.5, 0.0, 1.0, 8.0, 0.0, 0.0, 1.0, 1.0], &mut dark);
        assert!(dark.c[0].iter().all(|&v| v < 1e-3));
    }

    /// Scrolling lines move over a still picture: a tenth of a spacing (one
    /// row) per frame at frame rate / 10 spacings per second, every line carrying the
    /// picture where it is (a vertical ramp: a line's brightness = its
    /// height), lines wrapping from the bottom to the top.
    #[test]
    fn scrolling_lines_move_over_the_picture() {
        let (w, h) = (40, 80);
        let mut im0 = flat(w, h, 0.0);
        for y in 0..h {
            for c in 0..3 {
                for x in 0..w {
                    im0.c[c][y * w + x] = y as f32 / h as f32;
                }
            }
        }
        let fr = 30000.0f32 / 1001.0;
        let mut p = [0.0, 0.0, fr / 10.0, 0.0, 8.0, 0.0, 0.0, 1.0, 1.0];
        let mut s = Scan { kind: Kind::Lines, beam: Beam::new(), ph: Default::default() };
        let mut lit_rows = |f: u64, p: &[f32]| {
            let mut im = Img::new(w, h);
            im.c = im0.c.clone();
            s.run(&mut im, p, &FxCtx::plain(f, false));
            // the rows each line lands on (brightness-weighted centre of
            // each lit run) and its brightness
            let col: Vec<f32> = (0..h).map(|y| im.c[0][y * w + 20]).collect();
            (0..h).filter(|&y| col[y] > 0.02 && (y == 0 || col[y] > col[y - 1]) && (y + 1 == h || col[y] >= col[y + 1])).map(|y| (y, col[y])).collect::<Vec<_>>()
        };
        let a = lit_rows(0, &p);
        let b = lit_rows(1, &p);
        // 8 lines, spacing 10 rows: one row further each frame
        assert!(a.len() >= 7 && b.len() >= 7, "{a:?} {b:?}");
        let (ya, yb) = (a[2].0 as i32, b[2].0 as i32);
        assert_eq!(yb - ya, 1, "moved {ya} -> {yb}");
        // each line shows the picture where it is now: down the ramp the
        // lines get brighter, and a line moved down got brighter (it would
        // stay the same if it carried the picture of where it was)
        assert!(b.windows(2).all(|p| p[1].1 > p[0].1), "{b:?}");
        assert!(b[2].1 > a[2].1 * 1.01, "line 2: {} -> {}", a[2].1, b[2].1);
        // twice the speed: two rows on from where it was (speed × running
        // time would leap to row ya + 4)
        p[2] = fr / 5.0;
        let c = lit_rows(2, &p);
        assert_eq!(c[2].0 as i32 - yb, 2, "{b:?} -> {c:?}");
    }

    /// Twist turns lines: a horizontal white line in the middle stays, one
    /// at the top is turned (light off its row).
    #[test]
    fn twist_turns_the_lines() {
        let (w, h) = (64, 48);
        let mut im = flat(w, h, 0.0);
        for x in 0..w {
            for c in 0..3 {
                im.c[c][4 * w + x] = 1.0;
            }
        }
        let mut p = vec![0.0f32; 11];
        p[1] = 0.0;
        p[2] = 90.0; // twist
        p.extend([576.0, 0.0, 0.0, 1.0, 1.0]);
        run(Kind::Bend, &p, &mut im);
        let on_row: f32 = (0..w).map(|x| im.c[0][4 * w + x]).sum();
        let total: f32 = im.c[0].iter().sum();
        assert!(total > 1.0 && on_row < 0.5 * total, "row {on_row} total {total}");
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    #[test]
    #[ignore]
    fn bench_scan() {
        let (w, h) = (720, 486);
        for (kind, p) in [
            (Kind::Bend, vec![0.15, 0.0, 60.0, 0.0, 0.04, 3.0, 0.5, 0.0, 3.0, 0.0, 0.0, 576.0, 0.0, 0.6, 1.0, 1.0]),
            (Kind::Displace, vec![0.18, 0.0, 1.5, 0.7, 0.0, 0.0, 96.0, 0.0, 0.6, 1.0, 1.0]),
            (Kind::Deflect, vec![1.0, 1.17, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 576.0, 0.0, 0.6, 1.0, 1.0]),
        ] {
            let mut s = Scan { kind, beam: Beam::new(), ph: Default::default() };
            let mut img = Img::new(w, h);
            let mut tt = [0.0f64; 4];
            eprintln!("{kind:?}");
            for f in 0..10 {
                for c in 0..3 {
                    for (i, v) in img.c[c].iter_mut().enumerate() {
                        *v = ((i + f * 7) % 97) as f32 / 97.0;
                    }
                }
                let t0 = std::time::Instant::now();
                s.run(&mut img, &p, &FxCtx::plain(f as u64, false));
                tt[0] += t0.elapsed().as_secs_f64();
            }
            eprintln!("{kind:?}: {:.2} ms/frame", tt[0] * 1e3 / 10.0);
        }
    }
}
