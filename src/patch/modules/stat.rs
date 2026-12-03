//! Statistics / sort: rank-order and statistical filters, and pixel sorting.
//!
//! * **Pixel sort** (rows or columns, the "glitch" effect of Kim Asendorf's
//!   ASDFPixelSort): along each row (column) the runs of pixels whose sort
//!   key lies inside (or outside) the Low…High thresholds — or the whole
//!   line — are sorted by the key (luma, R, G, B, hue, saturation),
//!   ascending or descending; a run is cut into pieces of at most *Max span*
//!   pixels. Whole pixels move (their colours stay together).
//! * **Window statistics** over a (2·Radius X + 1) × (2·Radius Y + 1)
//!   window, each colour on its own: median, minimum (erode), maximum
//!   (dilate), mean, standard deviation (local contrast), range (max − min)
//!   and any percentile. Median / percentile use a sliding 256-bin histogram
//!   per row (Huang's algorithm: per pixel, one window column out and one in);
//!   minimum / maximum / mean are separable (rows, then columns).
//!
//! On the picture (720 px, both fields woven) once per frame, like the other
//! digital effects.

use super::digital::{picfx_with, Effect, FxCtx, Img};
use crate::patch::{port, Category, Module, Port};
use crate::stage::Param;
use rayon::prelude::*;

const IN3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];
const OUT3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];

/// The modes (order of the "mode" choice).
const MODES: &[&str] = &[
    "Pixel sort: rows",
    "Pixel sort: columns",
    "Median",
    "Minimum (erode)",
    "Maximum (dilate)",
    "Mean",
    "Standard deviation",
    "Range (max − min)",
    "Percentile",
];
const KEYS: &[&str] = &["Luma", "Red", "Green", "Blue", "Hue", "Saturation"];
const SPANS: &[&str] = &["Key inside Low…High", "Key outside Low…High", "Whole line"];

/// Parameter indices.
const P_MODE: usize = 0;
const P_KEY: usize = 1;
const P_LO: usize = 2;
const P_HI: usize = 3;
const P_SPANS: usize = 4;
const P_DIR: usize = 5;
const P_SPAN: usize = 6;
const P_RX: usize = 7;
const P_RY: usize = 8;
const P_PCT: usize = 9;
const P_GAIN: usize = 10;
const P_MIX: usize = 11;

/// Sort key of a pixel.
#[inline(always)]
fn key_of(k: usize, r: f32, g: f32, b: f32) -> f32 {
    match k {
        0 => 0.299 * r + 0.587 * g + 0.114 * b,
        1 => r,
        2 => g,
        3 => b,
        4 | 5 => {
            let mx = r.max(g).max(b);
            let mn = r.min(g).min(b);
            let d = mx - mn;
            if k == 5 {
                return if mx > 1e-6 { d / mx } else { 0.0 };
            }
            if d <= 1e-6 {
                return 0.0;
            }
            let h = if mx == r {
                ((g - b) / d).rem_euclid(6.0)
            } else if mx == g {
                (b - r) / d + 2.0
            } else {
                (r - g) / d + 4.0
            };
            h / 6.0
        }
        _ => 0.0,
    }
}

struct Sort {
    /// Scratch: the effect's result planes (mixed into the picture after).
    out: [Vec<f32>; 3],
    tmp: [Vec<f32>; 3],
    /// (v0.8.159) Column sort: each column's sorted R, G, B (column-major, kept between
    /// frames; was a new buffer per column per frame).
    cols: Vec<f32>,
}

impl Sort {
    /// Sort the runs of one line of pixels given as index list `ix` (row or
    /// column positions in the planes `c`) into `o`.
    #[allow(clippy::too_many_arguments)]
    fn sort_line(c: &[Vec<f32>; 3], ix: &[usize], p: &[f32], keys: &mut Vec<f32>, ord: &mut Vec<usize>, o: &mut [&mut [f32]]) {
        let n = ix.len();
        let (kk, lo, hi) = (p[P_KEY].round().max(0.0) as usize, p[P_LO], p[P_HI]);
        let spans = p[P_SPANS].round().max(0.0) as usize;
        let desc = p[P_DIR] >= 0.5;
        let maxs = p[P_SPAN].round().max(2.0) as usize;
        keys.clear();
        keys.extend(ix.iter().map(|&i| key_of(kk, c[0][i], c[1][i], c[2][i])));
        let inside = |v: f32| match spans {
            0 => v >= lo && v <= hi,
            1 => v < lo || v > hi,
            _ => true,
        };
        // the line as it is, then each run sorted in place
        for (ch, oc) in o.iter_mut().enumerate() {
            for (j, &i) in ix.iter().enumerate() {
                oc[j] = c[ch][i];
            }
        }
        let mut s = 0;
        while s < n {
            if !inside(keys[s]) {
                s += 1;
                continue;
            }
            let mut e = s;
            while e < n && inside(keys[e]) && e - s < maxs {
                e += 1;
            }
            if e - s >= 2 {
                ord.clear();
                ord.extend(s..e);
                let kv = &keys;
                if desc {
                    ord.sort_by(|a, b| kv[*b].total_cmp(&kv[*a]));
                } else {
                    ord.sort_by(|a, b| kv[*a].total_cmp(&kv[*b]));
                }
                for (ch, oc) in o.iter_mut().enumerate() {
                    for (j, &src) in ord.iter().enumerate() {
                        oc[s + j] = c[ch][ix[src]];
                    }
                }
            }
            s = e;
        }
    }
}

/// Minimum / maximum / sum over a 1-D window of radius `r` along rows
/// (`row` = true) or columns of a w × h plane.
fn window_1d(src: &[f32], dst: &mut [f32], w: usize, h: usize, r: usize, row: bool, op: u8) {
    // (v0.8.159) the window's values folded as a concrete iterator (a generic, inlined), not
    // through `&mut dyn Iterator` (a call through a pointer per value): the same values in the
    // same order, the same folds (min / max from ±∞, `Sum`'s sum)
    #[inline(always)]
    fn fold<I: Iterator<Item = f32>>(op: u8, vals: I) -> f32 {
        match op {
            0 => vals.fold(f32::INFINITY, f32::min),
            1 => vals.fold(f32::NEG_INFINITY, f32::max),
            _ => vals.sum(),
        }
    }
    if row {
        dst.par_chunks_mut(w).enumerate().for_each(|(y, d)| {
            let s = &src[y * w..(y + 1) * w];
            for x in 0..w {
                let (a, b) = (x.saturating_sub(r), (x + r).min(w - 1));
                // (clamped edges: the edge pixel stands in for the missing ones)
                let (el, er) = if op == 2 { (r - (x - a), r - (b - x)) } else { (0, 0) };
                let it = s[a..=b].iter().copied().chain(std::iter::repeat_n(s[0], el)).chain(std::iter::repeat_n(s[w - 1], er));
                d[x] = fold(op, it);
            }
        });
    } else {
        dst.par_chunks_mut(w).enumerate().for_each(|(y, d)| {
            let (a, b) = (y.saturating_sub(r), (y + r).min(h - 1));
            let extra_top = r - (y - a);
            let extra_bot = r - (b - y);
            for x in 0..w {
                let it = (a..=b)
                    .map(|yy| src[yy * w + x])
                    .chain(std::iter::repeat_n(src[x], if op == 2 { extra_top } else { 0 }))
                    .chain(std::iter::repeat_n(src[(h - 1) * w + x], if op == 2 { extra_bot } else { 0 }));
                d[x] = fold(op, it);
            }
        });
    }
}

/// Rank `q` (0…1) of the (2rx+1) × (2ry+1) window around every pixel,
/// values in 0…1 as 256 bins (sliding histogram per row; edges clamped).
fn rank_filter(src: &[f32], dst: &mut [f32], w: usize, h: usize, rx: usize, ry: usize, q: f32) {
    let bin = |v: f32| -> usize { (v.clamp(0.0, 1.0) * 255.0 + 0.5) as usize };
    let bins: Vec<u8> = src.par_iter().map(|&v| bin(v) as u8).collect();
    let count = ((2 * rx + 1) * (2 * ry + 1)) as u32;
    let target = (q.clamp(0.0, 1.0) * (count - 1) as f32).round() as u32;
    let at = |x: isize, y: isize| -> u8 { bins[(y.clamp(0, h as isize - 1) as usize) * w + x.clamp(0, w as isize - 1) as usize] };
    dst.par_chunks_mut(w).enumerate().for_each(|(y, d)| {
        let y = y as isize;
        let mut hist = [0u32; 256];
        for dy in -(ry as isize)..=ry as isize {
            for dx in -(rx as isize)..=rx as isize {
                hist[at(dx, y + dy) as usize] += 1;
            }
        }
        // (v0.8.159) the rank's bin followed from pixel to pixel instead of a scan from bin 0
        // per pixel: `b` and `below` (the window's values in the bins under b) kept as the
        // histogram changes, then b moved down while `below` exceeds the target and up while
        // the count through b does not — b is then the first bin whose running count exceeds
        // the target, the bin the scan found (the window always holds count > target values,
        // so the scan's 255 fallback was never taken)
        let (mut b, mut below) = (0usize, 0u32);
        for x in 0..w as isize {
            if x > 0 {
                // the column leaving on the left, the one arriving on the right
                for dy in -(ry as isize)..=ry as isize {
                    let o = at(x - 1 - rx as isize, y + dy) as usize;
                    hist[o] -= 1;
                    if o < b {
                        below -= 1;
                    }
                    let i = at(x + rx as isize, y + dy) as usize;
                    hist[i] += 1;
                    if i < b {
                        below += 1;
                    }
                }
            }
            while below > target {
                b -= 1;
                below -= hist[b];
            }
            while below + hist[b] <= target {
                below += hist[b];
                b += 1;
            }
            d[x as usize] = b as f32 / 255.0;
        }
    });
}

impl Effect for Sort {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        if w == 0 || h == 0 {
            return;
        }
        let mode = p[P_MODE].round().max(0.0) as usize;
        let mix = p[P_MIX].clamp(0.0, 1.0);
        if mix <= 0.0 {
            return;
        }
        for v in self.out.iter_mut().chain(self.tmp.iter_mut()) {
            v.resize(w * h, 0.0);
        }
        let c = &img.c;
        match mode {
            0 | 1 => {
                // pixel sort: lines in parallel, each with its own scratch
                // (v0.8.159) rows sorted straight into their rows of `out`; columns into a
                // column-major buffer kept between frames, then copied into `out` row by row in
                // parallel — before, a new buffer per line and a sequential copy of the frame.
                // `sort_line` writes every value of its line: the same values
                type Scratch = (Vec<f32>, Vec<usize>, Vec<usize>);
                let init = || (Vec::new(), Vec::new(), Vec::new());
                if mode == 0 {
                    let [o0, o1, o2] = &mut self.out;
                    o0.par_chunks_mut(w).zip(o1.par_chunks_mut(w)).zip(o2.par_chunks_mut(w)).enumerate().for_each_init(init, |(keys, ord, ix): &mut Scratch, (l, ((a, b), cc))| {
                        ix.clear();
                        ix.extend((0..w).map(|x| l * w + x));
                        Sort::sort_line(c, ix, p, keys, ord, &mut [a, b, cc]);
                    });
                } else {
                    self.cols.resize(3 * w * h, 0.0);
                    self.cols.par_chunks_mut(3 * h).enumerate().for_each_init(init, |(keys, ord, ix): &mut Scratch, (l, col)| {
                        ix.clear();
                        ix.extend((0..h).map(|y| y * w + l));
                        let (a, rest) = col.split_at_mut(h);
                        let (b, cc) = rest.split_at_mut(h);
                        Sort::sort_line(c, ix, p, keys, ord, &mut [a, b, cc]);
                    });
                    let cols = &self.cols;
                    for (ch, o) in self.out.iter_mut().enumerate() {
                        o.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
                            for (l, v) in row.iter_mut().enumerate() {
                                *v = cols[l * 3 * h + ch * h + y];
                            }
                        });
                    }
                }
            }
            _ => {
                let rx = p[P_RX].round().clamp(0.0, 15.0) as usize;
                let ry = p[P_RY].round().clamp(0.0, 15.0) as usize;
                let gain = p[P_GAIN];
                for ch in 0..3 {
                    let (o, t) = (&mut self.out[ch], &mut self.tmp[ch]);
                    match mode {
                        2 => rank_filter(&c[ch], o, w, h, rx, ry, 0.5),
                        8 => rank_filter(&c[ch], o, w, h, rx, ry, p[P_PCT]),
                        3 | 4 => {
                            let op = if mode == 3 { 0 } else { 1 };
                            window_1d(&c[ch], t, w, h, rx, true, op);
                            window_1d(t, o, w, h, ry, false, op);
                        }
                        5 | 6 => {
                            // mean (and the mean of squares for the deviation)
                            let area = ((2 * rx + 1) * (2 * ry + 1)) as f32;
                            window_1d(&c[ch], t, w, h, rx, true, 2);
                            window_1d(t, o, w, h, ry, false, 2);
                            o.par_iter_mut().for_each(|v| *v /= area);
                            if mode == 6 {
                                let sq: Vec<f32> = c[ch].par_iter().map(|v| v * v).collect();
                                let mut m2 = vec![0.0; w * h];
                                window_1d(&sq, t, w, h, rx, true, 2);
                                window_1d(t, &mut m2, w, h, ry, false, 2);
                                o.par_iter_mut().zip(&m2).for_each(|(m, &s)| *m = (s / area - *m * *m).max(0.0).sqrt() * gain);
                            }
                        }
                        _ => {
                            // range: max − min
                            let mut mn = vec![0.0; w * h];
                            window_1d(&c[ch], t, w, h, rx, true, 0);
                            window_1d(t, &mut mn, w, h, ry, false, 0);
                            window_1d(&c[ch], t, w, h, rx, true, 1);
                            window_1d(t, o, w, h, ry, false, 1);
                            o.par_iter_mut().zip(&mn).for_each(|(m, &l)| *m = (*m - l) * gain);
                        }
                    }
                }
            }
        }
        for ch in 0..3 {
            if mix >= 1.0 {
                img.c[ch].copy_from_slice(&self.out[ch]);
            } else {
                img.c[ch].par_iter_mut().zip(&self.out[ch]).for_each(|(v, &o)| *v += mix * (o - *v));
            }
        }
    }
}

pub fn sort() -> Box<dyn Module> {
    picfx_with(
        "sort",
        Category::Digital,
        "Statistics / sort. Pixel sort (rows / columns): the runs of pixels whose Key (luma, R, G, B, hue, saturation) is inside — or outside — Low…High (or whole lines) are sorted by it, ascending or descending, at most Max span pixels each (the glitch-art effect). Window statistics over (2·Radius X + 1) × (2·Radius Y + 1) pixels, each colour on its own: median, minimum (erode), maximum (dilate), mean, standard deviation (local contrast, × Gain), range (max − min, × Gain), percentile. Mix: dry / wet.",
        &IN3,
        &OUT3,
        vec![
            Param::choice("mode", "Mode", MODES, 0),
            Param::choice("key", "Sort key", KEYS, 0),
            Param::float("lo", "Low threshold", 0.0, 1.0, 0.25, ""),
            Param::float("hi", "High threshold", 0.0, 1.0, 0.8, ""),
            Param::choice("spans", "Sorted runs", SPANS, 0),
            Param::choice("dir", "Direction", &["Ascending", "Descending"], 0),
            Param::int("span", "Max span", 2, 720, 720),
            Param::int("rx", "Radius X", 0, 15, 2),
            Param::int("ry", "Radius Y", 0, 15, 2),
            Param::float("pct", "Percentile", 0.0, 1.0, 0.5, ""),
            Param::float("gain", "Gain (deviation / range)", 0.0, 8.0, 2.0, "×"),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
        ],
        Box::new(Sort { out: Default::default(), tmp: Default::default(), cols: Vec::new() }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn img(w: usize, h: usize, f: impl Fn(usize, usize) -> [f32; 3]) -> Img {
        let mut i = Img { w, h, ..Default::default() };
        for c in 0..3 {
            i.c[c] = (0..w * h).map(|k| f(k % w, k / w)[c]).collect();
        }
        i
    }

    fn params(mode: usize) -> Vec<f32> {
        // mode, key, lo, hi, spans, dir, span, rx, ry, pct, gain, mix
        vec![mode as f32, 0.0, 0.0, 1.0, 2.0, 0.0, 720.0, 1.0, 1.0, 0.5, 1.0, 1.0]
    }

    /// Whole-line ascending sort: every row comes out in order, the same
    /// values (whole pixels moved).
    #[test]
    fn pixel_sort_orders_rows() {
        let mut im = img(37, 5, |x, y| {
            let v = ((x * 7 + y * 3) % 11) as f32 / 10.0;
            [v, 1.0 - v, 0.5]
        });
        let before = im.c.clone();
        let mut s = Sort { out: Default::default(), tmp: Default::default(), cols: Vec::new() };
        // sorted by R (by luma it would be descending in R here: G = 1 − R weighs more)
        let mut p = params(0);
        p[P_KEY] = 1.0;
        s.run(&mut im, &p, &FxCtx::plain(0, false));
        for y in 0..5 {
            let row = &im.c[0][y * 37..(y + 1) * 37];
            assert!(row.windows(2).all(|p| p[0] <= p[1]));
            let mut a: Vec<f32> = before[0][y * 37..(y + 1) * 37].to_vec();
            a.sort_by(f32::total_cmp);
            assert_eq!(a, row);
            // G followed its pixel: G = 1 − R
            for x in 0..37 {
                assert!((im.c[1][y * 37 + x] - (1.0 - row[x])).abs() < 1e-6);
            }
        }
    }

    /// Median 3×3 removes a single bright pixel; min / max / mean / range of
    /// a constant picture are that constant (range 0).
    #[test]
    fn window_statistics() {
        let mk = || img(20, 12, |x, y| if x == 9 && y == 6 { [1.0; 3] } else { [0.2; 3] });
        let cx = FxCtx::plain(0, false);
        let mut s = Sort { out: Default::default(), tmp: Default::default(), cols: Vec::new() };
        let mut im = mk();
        s.run(&mut im, &params(2), &cx);
        assert!((im.c[0][6 * 20 + 9] - 0.2).abs() < 1.0 / 255.0 + 1e-6);
        let mut im = mk();
        s.run(&mut im, &params(4), &cx);
        assert_eq!(im.c[0][5 * 20 + 8], 1.0);
        let mut im = img(20, 12, |_, _| [0.4; 3]);
        s.run(&mut im, &params(5), &cx);
        assert!(im.c[0].iter().all(|v| (v - 0.4).abs() < 1e-5));
        let mut im = img(20, 12, |_, _| [0.4; 3]);
        s.run(&mut im, &params(7), &cx);
        assert!(im.c[0].iter().all(|v| v.abs() < 1e-6));
    }
}
