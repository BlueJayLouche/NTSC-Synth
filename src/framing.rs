//! Source framing: live crop / zoom / pan of a video file into the 4:3
//! picture of the standard.
//!
//! ffmpeg delivers each file frame as a fixed-size "canvas"
//! (`source::CANVAS_W`×`CANVAS_H`, the whole source picture stretched to it;
//! its display aspect comes separately as `dar`; see `source::VideoSource`).
//! This module maps that canvas into the Rec.601 raster (704 active pixels inside 720, non-square
//! pixels) with user controls that can change every frame without restarting
//! ffmpeg:
//!
//! * `mode`  — Fit (whole picture, letter/pillar-boxed), Fill (crop to 4:3,
//!   no bars), Stretch (fill, aspect ignored).
//! * `aspect` — source display aspect: from the file, or forced (for files
//!   with a wrong / missing aspect flag, e.g. anamorphic DVD rips).
//! * `zoom`  — extra magnification (crop further in).
//! * `pan_x`, `pan_y` — position of the visible window inside the picture,
//!   −100 % … +100 % of the available travel (+ = look right / down). When
//!   the picture is smaller than the raster (Fit + bars), panning moves the
//!   picture inside the raster instead.
//! * `crop_l/r/t/b` — cut off the source picture's edges first (the rest is
//!   the picture the modes frame); `hsize`, `vsize` — its size on the
//!   raster each way (squash / stretch, as a monitor's H / V size).
//!
//! Resampling is separable with a Catmull-Rom cubic widened by the
//! down-scaling ratio (anti-aliased), coefficients cached per geometry, rows
//! in parallel. Cost ≈ 1 ms per new source picture on the target machine.

use crate::stage::{FieldImage, Param, ParamSet};
use rayon::prelude::*;

pub const MODES: &[&str] = &["Fit (whole picture, bars)", "Fill (crop to 4:3)", "Stretch"];
pub const ASPECTS: &[&str] = &["From file", "4:3", "16:9", "1.85:1", "2.39:1"];

pub fn framing_params() -> ParamSet {
    ParamSet::new(vec![
        Param::choice("mode", "Framing", MODES, 0),
        Param::choice("aspect", "Source aspect", ASPECTS, 0),
        Param::float("zoom", "Zoom", 1.0, 4.0, 1.0, "×"),
        Param::float("pan_x", "Position X", -100.0, 100.0, 0.0, "%"),
        Param::float("pan_y", "Position Y", -100.0, 100.0, 0.0, "%"),
        // crop of the source picture (before the framing: the rest is the
        // picture Fit / Fill / Stretch work with) and its size on the
        // raster (squash / stretch each way, as a monitor's H / V size);
        // in a file loaded into RAM all of it is done once by ffmpeg
        Param::float("crop_l", "Crop left", 0.0, 45.0, 0.0, "%"),
        Param::float("crop_r", "Crop right", 0.0, 45.0, 0.0, "%"),
        Param::float("crop_t", "Crop top", 0.0, 45.0, 0.0, "%"),
        Param::float("crop_b", "Crop bottom", 0.0, 45.0, 0.0, "%"),
        Param::float("hsize", "H size", 0.25, 4.0, 1.0, "×"),
        Param::float("vsize", "V size", 0.25, 4.0, 1.0, "×"),
    ])
}

/// The crop: (left, top, width, height) of the kept part, fractions of
/// the source picture.
pub fn crop(p: &ParamSet) -> (f64, f64, f64, f64) {
    let c = |k: &str| (p.get(k) as f64 / 100.0).clamp(0.0, 0.45);
    let (l, r, t, b) = (c("crop_l"), c("crop_r"), c("crop_t"), c("crop_b"));
    (l, t, (1.0 - l - r).max(0.05), (1.0 - t - b).max(0.05))
}

/// Active picture: 704 Rec.601 pixels starting at x = 8 of the 720 raster.
const ACT_X0: usize = 8;
const ACT_W: usize = 704;

/// The display aspect after the Source aspect setting (`dar`: the file's).
pub fn eff_dar(dar: f64, p: &ParamSet) -> f64 {
    match p.idx("aspect") {
        1 => 4.0 / 3.0,
        2 => 16.0 / 9.0,
        3 => 1.85,
        4 => 2.39,
        _ => dar,
    }
}

/// Where the picture goes: its displayed width, height and centre (x, y)
/// in raster units (picture height = 1, width 4/3, centre 0), for display
/// aspect `dar` and the framing settings.
pub fn place(dar: f64, p: &ParamSet) -> (f64, f64, f64, f64) {
    let a = 4.0 / 3.0;
    let zoom = (p.get("zoom") as f64).max(0.01);
    // the cropped picture's display aspect
    let (_, _, fw, fh) = crop(p);
    let dar = dar * fw / fh;
    // displayed size of the source picture (width, height) in raster units
    let (dw, dh) = match p.idx("mode") {
        1 => {
            let k = (a / dar).max(1.0);
            (dar * k, k)
        }
        2 => (a, 1.0),
        _ => {
            let k = (a / dar).min(1.0);
            (dar * k, k)
        }
    };
    let (dw, dh) = (dw * zoom * (p.get("hsize") as f64).max(0.01), dh * zoom * (p.get("vsize") as f64).max(0.01));
    // travel: half the size difference; pan ±100 % spans it
    let px = -(p.get("pan_x") as f64 / 100.0) * (dw - a) * 0.5;
    let py = -(p.get("pan_y") as f64 / 100.0) * (dh - 1.0) * 0.5;
    (dw, dh, px, py)
}

/// A file's pictures stored already in the raster's form (see
/// `media`): `w` samples (the active picture's raster samples from `k0`)
/// × `h` rows, made by ffmpeg with `vf` (scale, crop and pad: the framing).
#[derive(Clone, Debug, PartialEq)]
pub struct RasterFmt {
    pub w: usize,
    pub h: usize,
    pub k0: usize,
    pub vf: String,
}

/// The ffmpeg filter that puts a picture where the framer would, straight
/// on the raster's sample grid: raster sample k is at Rec.601 pixel
/// `px0 + b·k`; the active picture is pixels 8…712 (704); `h` rows.
pub fn raster_fmt(px0: f64, b: f64, spl: usize, h: usize, dar: f64, p: &ParamSet) -> RasterFmt {
    let a = 4.0 / 3.0;
    let rnd = |v: f64| v.round() as i64;
    // the active samples: pixels 8…712 (an even count: 4:2:0 storage)
    let k0 = ((ACT_X0 as f64 - px0) / b).ceil().max(0.0) as usize;
    let k1 = (((ACT_X0 + ACT_W) as f64 - px0) / b).floor().min(spl as f64 - 1.0) as usize;
    let w = ((k1 + 1 - k0) / 2 * 2).max(2);
    let (dw, dh, cx, cy) = place(eff_dar(dar, p), p);
    // output x of raster unit u: the framer's column i (unit (i + ½)/704
    // of the width) sits at pixel 8 + i (pixel centres at whole numbers);
    // sample k0 + j is at pixel px0 + b·(k0 + j), its centre at output j + ½
    let ox = |u: f64| ((u + a / 2.0) / a * ACT_W as f64 + ACT_X0 as f64 - 0.5 - (px0 + b * k0 as f64)) / b + 0.5;
    let (x0, y0) = (rnd(ox(cx - dw / 2.0)), rnd((cy - dh / 2.0 + 0.5) * h as f64));
    let (sw, sh) = (rnd(dw / a * ACT_W as f64 / b).max(1), rnd(dh * h as f64).max(1));
    let (wi, hi) = (w as i64, h as i64);
    // the part of the scaled picture inside the raster, and where it goes
    // (cropped and padded at full chroma resolution: any pixel position)
    let (cxs, cys) = ((-x0).max(0), (-y0).max(0));
    let (cw, ch) = ((sw - cxs).min(wi - x0.max(0)), (sh - cys).min(hi - y0.max(0)));
    let col = ":out_color_matrix=bt601:out_range=tv";
    let vf = if cw < 1 || ch < 1 {
        // nothing of it on screen: black
        format!("scale={w}:{h}{col},drawbox=0:0:{w}:{h}:black:t=fill")
    } else {
        // (the source crop first, when there is one)
        let (cl, ct, fw, fh) = crop(p);
        let pre = if (cl, ct, fw, fh) == (0.0, 0.0, 1.0, 1.0) { String::new() } else { format!("crop=w=iw*{fw:.6}:h=ih*{fh:.6}:x=iw*{cl:.6}:y=ih*{ct:.6},") };
        format!("{pre}scale={sw}:{sh}:flags=lanczos{col},format=yuv444p,crop={cw}:{ch}:{cxs}:{cys}:exact=1,pad={w}:{h}:{}:{}:black", x0.max(0), y0.max(0))
    };
    RasterFmt { w, h, k0, vf }
}

/// A source picture for the framer.
#[derive(Clone, Copy)]
pub enum Src<'a> {
    /// RGB24, `sw` × `sh`.
    Rgb24(&'a [u8]),
    /// 8-bit YUV 4:2:0 planar (limited-range BT.601), `sw` × `sh`.
    Yuv420(&'a [u8]),
}

/// Precomputed 1-D resampling kernel for one output coordinate.
#[derive(Clone, Default)]
struct Taps {
    first: usize,
    w: Vec<f32>,
}

#[derive(Default)]
pub struct Framer {
    key: Vec<u64>,
    cols: Vec<Taps>,
    rows: Vec<Taps>,
    /// Raster rectangle covered by the source picture.
    pic: [usize; 4],
    /// Horizontal pass result: canvas rows × ACT_W × 3 (RGB path).
    tmp: Vec<f32>,
    /// YUV sources: the chroma kernels.
    cols_c: Vec<Taps>,
    rows_c: Vec<Taps>,
    /// The column kernels packed (YUV path).
    pk_y: Packed,
    pk_c: Packed,
    /// (v0.8.157) The caller's picture generation whose horizontal pass `tmp` holds (None:
    /// none known — after a `render` without one, or a new design): a field of the same
    /// picture and framing (the feeder draws its two fields in two calls) reuses it.
    h_gen: Option<u64>,
}

/// Column kernels with one tap count (the longest; shorter ones padded with
/// zero weights, shifted to stay inside the row): a fixed inner loop.
#[derive(Default)]
struct Packed {
    nt: usize,
    first: Vec<u32>,
    w: Vec<f32>,
    /// Each kernel's weight sum (< 1 where taps fell off the picture).
    sum: Vec<f32>,
}

impl Packed {
    fn of(cols: &[Taps], n_src: usize) -> Packed {
        let nt = cols.iter().map(|t| t.w.len()).max().unwrap_or(0).min(n_src);
        let mut p = Packed { nt, first: Vec::with_capacity(cols.len()), w: vec![0.0; cols.len() * nt], sum: Vec::with_capacity(cols.len()) };
        for (x, t) in cols.iter().enumerate() {
            let f = t.first.min(n_src - nt.max(1).min(n_src));
            p.first.push(f as u32);
            for (k, &v) in t.w.iter().enumerate() {
                let at = t.first + k - f;
                if at < nt {
                    p.w[x * nt + at] = v;
                }
            }
            p.sum.push(t.w.iter().sum());
        }
        p
    }
}

/// Catmull-Rom cubic (a = −0.5).
#[inline]
fn cubic(x: f64) -> f64 {
    let x = x.abs();
    if x < 1.0 {
        1.5 * x * x * x - 2.5 * x * x + 1.0
    } else if x < 2.0 {
        -0.5 * x * x * x + 2.5 * x * x - 4.0 * x + 2.0
    } else {
        0.0
    }
}

/// Kernels for `n_out` output samples: output i samples the source at pixel
/// coordinate `c0 + (i + 0.5)·step - 0.5` (source has `n_src` pixels).
/// Source samples outside the picture count as black (picture edge fades).
fn kernels(n_out: usize, n_src: usize, c0: f64, step: f64) -> Vec<Taps> {
    let sc = step.abs().max(1.0); // widen when down-scaling
    let r = 2.0 * sc;
    (0..n_out)
        .map(|i| {
            let c = c0 + (i as f64 + 0.5) * step - 0.5;
            let a = (c - r).ceil() as i64;
            let b = (c + r).floor() as i64;
            let mut w: Vec<f64> = (a..=b).map(|k| cubic((k as f64 - c) / sc)).collect();
            let sum: f64 = w.iter().sum();
            if sum.abs() > 1e-9 {
                w.iter_mut().for_each(|v| *v /= sum);
            }
            // clip to the source; dropped taps = black
            let lo = a.max(0);
            let hi = b.min(n_src as i64 - 1);
            if hi < lo {
                return Taps { first: 0, w: Vec::new() };
            }
            let w = w[(lo - a) as usize..=(hi - a) as usize].iter().map(|&v| v as f32).collect();
            Taps { first: lo as usize, w }
        })
        .collect()
}

impl Framer {
    /// Render the canvas `src` (RGB8, `sw`×`sh`, display aspect `dar`) into
    /// `out` (`out_w`×`out_h` RGB f32, 0..1), per the framing params.
    #[allow(clippy::too_many_arguments)]
    pub fn render(&mut self, src: &[u8], sw: usize, sh: usize, dar: f64, p: &ParamSet, out_w: usize, out_h: usize, out: &mut FieldImage) {
        self.render_src(Src::Rgb24(src), sw, sh, dar, p, out_w, out_h, out);
    }

    /// `render` from either picture format (RGB24, or a RAM clip's YUV 4:2:0:
    /// only the rows the kernels reach are converted, each once).
    #[allow(clippy::too_many_arguments)]
    pub fn render_src(&mut self, src: Src, sw: usize, sh: usize, dar: f64, p: &ParamSet, out_w: usize, out_h: usize, out: &mut FieldImage) {
        self.render_rows(src, sw, sh, dar, p, out_w, out_h, out, None, None);
    }

    /// `render_src` of only the rows of one field (`rows` = (525-line,
    /// field)): the other rows of `out` are left as they are (a field image
    /// is read only at its own rows). None: every row.
    /// (v0.8.157) `gen`: the caller's generation of `src` with these settings (the feeder's
    /// picture counter, new for every new picture or framing): a call with the generation of
    /// the call before skips the horizontal pass (its result, `tmp`, is that picture's already:
    /// the same values). None: unknown (the pass is made).
    #[allow(clippy::too_many_arguments)]
    pub fn render_rows(&mut self, src: Src, sw: usize, sh: usize, dar: f64, p: &ParamSet, out_w: usize, out_h: usize, out: &mut FieldImage, rows: Option<(bool, usize)>, gen: Option<u64>) {
        let need = match src {
            Src::Rgb24(b) => b.len() >= sw * sh * 3,
            Src::Yuv420(b) => b.len() >= sw * sh * 3 / 2,
        };
        if out.w != out_w || out.h != out_h || out.rgb.len() != out_w * out_h * 3 {
            out.rgb.clear();
            out.rgb.resize(out_w * out_h * 3, 0.0);
        }
        out.w = out_w;
        out.h = out_h;
        out.pic = [0, 0, out_w, out_h];
        let want = move |y: usize| rows.is_none_or(|(s5, k)| crate::encoder::row_field(s5, y) == k);
        // the rows drawn start black (nothing outside the picture)
        out.rgb.par_chunks_mut(out_w * 3).enumerate().with_min_len(16).for_each(|(y, r)| {
            if want(y) {
                r.fill(0.0);
            }
        });
        if sw == 0 || sh == 0 || !need || out_w < ACT_X0 + ACT_W {
            return;
        }
        let dar = match p.idx("aspect") {
            1 => 4.0 / 3.0,
            2 => 16.0 / 9.0,
            3 => 1.85,
            4 => 2.39,
            _ => dar,
        };
        let key: Vec<u64> = [
            sw as f64,
            sh as f64,
            dar,
            out_h as f64,
            p.idx("mode") as f64,
            p.get("zoom") as f64,
            p.get("pan_x") as f64,
            p.get("pan_y") as f64,
            p.get("crop_l") as f64,
            p.get("crop_r") as f64,
            p.get("crop_t") as f64,
            p.get("crop_b") as f64,
            p.get("hsize") as f64,
            p.get("vsize") as f64,
        ]
        .iter()
        .map(|v| v.to_bits())
        .collect();
        if key != self.key {
            self.key = key;
            self.design(sw, sh, dar, p, out_h);
        }
        out.pic = self.pic;
        if let Src::Yuv420(b) = src {
            self.render_yuv(b, sw, sh, out_w, out, &want);
            return;
        }
        // horizontal pass: all canvas rows that the vertical kernels touch
        let (r0, r1) = self
            .rows
            .iter()
            .filter(|t| !t.w.is_empty())
            .fold((usize::MAX, 0), |(a, b), t| (a.min(t.first), b.max(t.first + t.w.len())));
        if r0 >= r1 {
            return;
        }
        self.tmp.resize(sh * ACT_W * 3, 0.0);
        let cols = &self.cols;
        // (v0.8.157) skipped for a second field of the same picture (`gen`, see above)
        if gen.is_none() || gen != self.h_gen {
            // (v0.8.157) each canvas row converted to f32 once (a scratch row per thread),
            // not at every tap: the same values (u8 → f32 is exact), the same sums in the same
            // order
            self.tmp[r0 * ACT_W * 3..r1 * ACT_W * 3].par_chunks_mut(ACT_W * 3).enumerate().for_each_init(Vec::new, |sf: &mut Vec<f32>, (j, row)| {
                let Src::Rgb24(b) = src else { return };
                let s = &b[(r0 + j) * sw * 3..(r0 + j + 1) * sw * 3];
                sf.clear();
                sf.extend(s.iter().map(|&v| v as f32));
                let s = &sf[..];
                for (x, t) in cols.iter().enumerate() {
                    let (mut r, mut g, mut b) = (0.0f32, 0.0f32, 0.0f32);
                    for (k, &w) in t.w.iter().enumerate() {
                        let q = (t.first + k) * 3;
                        r += w * s[q];
                        g += w * s[q + 1];
                        b += w * s[q + 2];
                    }
                    row[x * 3] = r;
                    row[x * 3 + 1] = g;
                    row[x * 3 + 2] = b;
                }
            });
        }
        self.h_gen = gen;
        // vertical pass into the active area
        let tmp = &self.tmp;
        let rows = &self.rows;
        out.rgb.par_chunks_mut(out_w * 3).enumerate().for_each(|(y, orow)| {
            if !want(y) {
                return;
            }
            let t = &rows[y];
            let o = &mut orow[ACT_X0 * 3..(ACT_X0 + ACT_W) * 3];
            for (k, &w) in t.w.iter().enumerate() {
                let srow = &tmp[(t.first + k) * ACT_W * 3..(t.first + k + 1) * ACT_W * 3];
                for (d, s) in o.iter_mut().zip(srow) {
                    *d += w * s;
                }
            }
            for v in o.iter_mut() {
                *v = (*v * (1.0 / 255.0)).clamp(0.0, 1.0);
            }
        });
    }

    /// The YUV 4:2:0 path, per output row (rows in parallel, each on its
    /// own): the vertical kernel first over whole source rows (contiguous:
    /// vectorises; luma at full resolution, chroma at its half), then the
    /// horizontal kernel over that one row — so only the rows drawn cost
    /// anything (one field: half). Offsets (16 / 128) are taken out first
    /// (taps off the picture fade to black / no colour); RGB at the output
    /// (limited-range BT.601).
    fn render_yuv(&mut self, b: &[u8], sw: usize, sh: usize, out_w: usize, out: &mut FieldImage, want: &(dyn Fn(usize) -> bool + Sync)) {
        let (cw, ch) = (sw / 2, sh / 2);
        let (yp, up, vp) = (&b[..sw * sh], &b[sw * sh..sw * sh + cw * ch], &b[sw * sh + cw * ch..sw * sh + 2 * cw * ch]);
        if self.pk_y.w.is_empty() {
            self.pk_y = Packed::of(&self.cols, sw);
            self.pk_c = Packed::of(&self.cols_c, cw);
        }
        let (rows, rows_c, pk_y, pk_c) = (&self.rows, &self.rows_c, &self.pk_y, &self.pk_c);
        // vertical: plane rows through `t` into `acc` (minus off × weights)
        fn vpass(acc: &mut [f32], plane: &[u8], w: usize, t: &Taps, off: f32) {
            acc.iter_mut().for_each(|v| *v = 0.0);
            let mut ws = 0.0f32;
            for (k, &wt) in t.w.iter().enumerate() {
                let r = &plane[(t.first + k) * w..(t.first + k + 1) * w];
                for (a, &v) in acc.iter_mut().zip(r) {
                    *a += wt * v as f32;
                }
                ws += wt;
            }
            let o = off * ws;
            acc.iter_mut().for_each(|v| *v -= o);
        }
        // horizontal: the packed kernels over one row
        fn hrow(dst: &mut [f32], src: &[f32], pk: &Packed) {
            let nt = pk.nt;
            if nt == 0 || src.len() < nt {
                dst.iter_mut().for_each(|v| *v = 0.0);
                return;
            }
            for (x, o) in dst.iter_mut().enumerate() {
                let f = pk.first[x] as usize;
                let s = &src[f..f + nt];
                let wt = &pk.w[x * nt..x * nt + nt];
                let mut a = 0.0f32;
                for k in 0..nt {
                    a += wt[k] * s[k];
                }
                *o = a;
            }
        }
        out.rgb.par_chunks_mut(out_w * 3).enumerate().for_each_init(
            || (vec![0.0f32; sw], vec![0.0f32; cw], vec![0.0f32; cw], vec![0.0f32; ACT_W], vec![0.0f32; ACT_W], vec![0.0f32; ACT_W]),
            |(vy, vu, vv, yy, uu, vvh), (y, orow)| {
                let t = &rows[y];
                if t.w.is_empty() || !want(y) {
                    return;
                }
                vpass(vy, yp, sw, t, 16.0);
                hrow(yy, vy, pk_y);
                let tc = &rows_c[y];
                if tc.w.is_empty() {
                    uu.iter_mut().for_each(|v| *v = 0.0);
                    vvh.iter_mut().for_each(|v| *v = 0.0);
                } else {
                    vpass(vu, up, cw, tc, 128.0);
                    vpass(vv, vp, cw, tc, 128.0);
                    hrow(uu, vu, pk_c);
                    hrow(vvh, vv, pk_c);
                }
                let o = &mut orow[ACT_X0 * 3..(ACT_X0 + ACT_W) * 3];
                const K: f32 = 1.0 / 255.0;
                for x in 0..ACT_W {
                    let (l, u, v) = (1.164 * yy[x] * K, uu[x] * K, vvh[x] * K);
                    o[3 * x] = (l + 1.596 * v).clamp(0.0, 1.0);
                    o[3 * x + 1] = (l - 0.392 * u - 0.813 * v).clamp(0.0, 1.0);
                    o[3 * x + 2] = (l + 2.017 * u).clamp(0.0, 1.0);
                }
            },
        );
    }

    /// Geometry → per-column / per-row kernels. Units: picture height = 1.
    fn design(&mut self, sw: usize, sh: usize, dar: f64, p: &ParamSet, out_h: usize) {
        let a = 4.0 / 3.0; // raster display aspect
        let (dw, dh, px, py) = place(dar, p);
        // raster x (units) of output column i: (i+0.5)/ACT_W·a − a/2;
        // source pixel = (crop left + ((x − px)/dw + 0.5)·crop width)·sw
        let (cl, ct, fw, fh) = crop(p);
        let step_x = a / ACT_W as f64 / dw * fw * sw as f64;
        let c0x = (cl + ((-a / 2.0 - px) / dw + 0.5) * fw) * sw as f64;
        let step_y = 1.0 / out_h as f64 / dh * fh * sh as f64;
        let c0y = (ct + ((-0.5 - py) / dh + 0.5) * fh) * sh as f64;
        self.cols = kernels(ACT_W, sw, c0x, step_x);
        self.rows = kernels(out_h, sh, c0y, step_y);
        // 4:2:0 chroma (a YUV source): half the grid — sited with the left
        // luma column (x / 2), between two luma rows ((y − 0.5) / 2)
        self.cols_c = kernels(ACT_W, sw / 2, c0x * 0.5 + 0.25, step_x * 0.5);
        self.rows_c = kernels(out_h, sh / 2, c0y * 0.5, step_y * 0.5);
        // (packed again on the next YUV render)
        self.pk_y = Packed::default();
        self.pk_c = Packed::default();
        // ((v0.8.157) the horizontal pass made again: new column kernels)
        self.h_gen = None;
        // raster pixels covered by the picture
        let xs = |u: f64| ((u + a / 2.0) / a * ACT_W as f64).round().clamp(0.0, ACT_W as f64) as usize + ACT_X0;
        let ys = |u: f64| ((u + 0.5) * out_h as f64).round().clamp(0.0, out_h as f64) as usize;
        self.pic = [xs(px - dw / 2.0), ys(py - dh / 2.0), xs(px + dw / 2.0), ys(py + dh / 2.0)];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fit a 4:3 canvas into the raster: flat field stays flat, full width.
    #[test]
    fn fit_4_3_identity_level() {
        let (sw, sh) = (640, 480);
        let src = vec![128u8; sw * sh * 3];
        let mut f = Framer::default();
        let mut out = FieldImage::black(0, 0);
        f.render(&src, sw, sh, 4.0 / 3.0, &framing_params(), 720, 480, &mut out);
        let v = out.rgb[(240 * 720 + 360) * 3];
        assert!((v - 128.0 / 255.0).abs() < 1e-3, "{v}");
        assert!(out.rgb[(240 * 720 + 9) * 3] > 0.4); // left edge of active area
        assert_eq!(out.rgb[(240 * 720 + 2) * 3], 0.0); // outside 704
    }

    /// 16:9 in Fit mode: bars top and bottom (letterbox), picture in middle.
    #[test]
    fn fit_16_9_letterbox() {
        let (sw, sh) = (1280, 720);
        let src = vec![200u8; sw * sh * 3];
        let mut f = Framer::default();
        let mut out = FieldImage::black(0, 0);
        f.render(&src, sw, sh, 16.0 / 9.0, &framing_params(), 720, 480, &mut out);
        // picture height = 480·(4/3)/(16/9) = 360 rows, bars of 60
        assert!(out.rgb[(30 * 720 + 360) * 3] < 0.01);
        assert!(out.rgb[(240 * 720 + 360) * 3] > 0.7);
        // Fill: no bars
        let mut p = framing_params();
        p.set("mode", 1.0);
        f.render(&src, sw, sh, 16.0 / 9.0, &p, 720, 480, &mut out);
        assert!(out.rgb[(30 * 720 + 360) * 3] > 0.7);
    }

    /// A YUV 4:2:0 source renders like the same picture in RGB24 (a luma
    /// ramp in one colour, inside the RGB gamut: out-of-gamut colours clip
    /// before filtering in RGB24, after it in YUV), letterbox included.
    #[test]
    fn yuv_source_matches_rgb() {
        let (sw, sh) = (1024, 576);
        let mut yuv = vec![0u8; sw * sh * 3 / 2];
        for y in 0..sh {
            for x in 0..sw {
                yuv[y * sw + x] = (40 + (x * 150 / sw)) as u8;
            }
        }
        for v in yuv[sw * sh..sw * sh + sw * sh / 4].iter_mut() {
            *v = 115;
        }
        for v in yuv[sw * sh + sw * sh / 4..].iter_mut() {
            *v = 145;
        }
        let mut rgb = vec![0u8; sw * sh * 3];
        for y in 0..sh {
            crate::media::yuv_row_rgb(&yuv, sw, sh, y, &mut rgb[y * sw * 3..(y + 1) * sw * 3]);
        }
        let p = framing_params();
        let (mut a, mut b) = (FieldImage::black(0, 0), FieldImage::black(0, 0));
        let mut f = Framer::default();
        f.render(&rgb, sw, sh, 16.0 / 9.0, &p, 720, 486, &mut a);
        let mut g = Framer::default();
        g.render_src(Src::Yuv420(&yuv), sw, sh, 16.0 / 9.0, &p, 720, 486, &mut b);
        let mut worst = 0.0f32;
        for y in [0usize, 60, 100, 243, 380, 485] {
            for x in (20..700).step_by(37) {
                for c in 0..3 {
                    let i = (y * 720 + x) * 3 + c;
                    worst = worst.max((a.rgb[i] - b.rgb[i]).abs());
                }
            }
        }
        assert!(worst < 0.02, "worst difference {worst}");
    }

    /// One field's rows drawn alone equal the same rows of a full render
    /// (both formats), and leave the other rows untouched.
    #[test]
    fn field_rows_match_full_render() {
        let (sw, sh) = (1024, 576);
        let yuv: Vec<u8> = (0..sw * sh * 3 / 2).map(|i| (i * 13 % 223 + 16) as u8).collect();
        let rgb: Vec<u8> = (0..sw * sh * 3).map(|i| (i * 7 % 251) as u8).collect();
        let p = framing_params();
        for src in [Src::Yuv420(&yuv), Src::Rgb24(&rgb)] {
            let mut full = FieldImage::black(0, 0);
            Framer::default().render_src(src, sw, sh, 16.0 / 9.0, &p, 720, 486, &mut full);
            let mut part = FieldImage::black(720, 486);
            part.rgb.iter_mut().for_each(|v| *v = 9.0);
            Framer::default().render_rows(src, sw, sh, 16.0 / 9.0, &p, 720, 486, &mut part, Some((true, 1)), None);
            for y in 0..486 {
                let r = y * 720 * 3..(y + 1) * 720 * 3;
                if crate::encoder::row_field(true, y) == 1 {
                    assert_eq!(&part.rgb[r.clone()], &full.rgb[r], "row {y}");
                } else {
                    assert!(part.rgb[r].iter().all(|&v| v == 9.0), "row {y} touched");
                }
            }
        }
    }

    /// The RAM form: a 4:3 file in Fit fills the active picture (no crop,
    /// no bars), a 16:9 one is letterboxed (rows above / below), on NTSC's
    /// sample grid.
    #[test]
    fn raster_form_places_the_picture() {
        let std = crate::standard::Standard::new(crate::standard::System::NtscM);
        let r = crate::patch::Raster::new(&std);
        let (px0, b) = (r.px_of_k[0], r.px_of_k[1] - r.px_of_k[0]);
        let p = framing_params();
        let f = raster_fmt(px0, b, r.spl, r.height, 4.0 / 3.0, &p);
        assert!(f.w % 2 == 0 && (f.w as f64 * b - 704.0).abs() < 2.0 * b, "{f:?}");
        assert!(f.vf.contains(&format!("pad={}:{}:0:0", f.w, f.h)), "{}", f.vf);
        let g = raster_fmt(px0, b, r.spl, r.height, 16.0 / 9.0, &p);
        // 16:9 in 4:3: 3/4 of the height, the bars 1/8 each
        let bar = (r.height as f64 / 8.0).round() as i64;
        assert!(g.vf.contains(&format!(":0:{bar}:black")), "{}", g.vf);
    }
}
