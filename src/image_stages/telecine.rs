//! Film telecine: the look of a film print (stock, projection gate, dirt,
//! ageing) and the telecine machine that scans it to video.
//!
//! ## Timing
//! Everything that belongs to the *film* is computed once per **film frame**:
//! the module steps to a new film frame on the 3:2 (525-line) / 2:2 (625-line)
//! pulldown cadence of the field count and re-emits the identical cached
//! picture for the fields that repeat it (re-rendered with the same random
//! draws when `ImageCtx::new_picture` or a parameter changes), exactly like a
//! real telecine where the same film frame is scanned for 2 or 3 fields. Only the scanner's electronic
//! noise (`scan_noise`, default 0) is new on every field.
//!
//! ## Film (per film frame)
//! * **Grain** — silver/dye clouds in the emulsion: a precomputed Gaussian-
//!   filtered noise tile (clump size from the stock: slow 35 mm ≈ sub-pixel at
//!   SD, Super 8 ≈ 1.5 px), sampled at a new random offset each frame. Colour
//!   film has three independent dye layers (`grain_chroma` mixes independent
//!   per-layer grain with a shared component). Visibility depends on level
//!   (amp ∝ √V·(1−V): strongest in the mid-tones, little in clear highlights).
//! * **Gate weave** — the film is not perfectly registered in the gate:
//!   smooth random 2-D sub-pixel displacement per frame (second-order low-pass
//!   random process, rms `weave` px horizontally, 0.7× vertically).
//! * **Flicker** — frame-to-frame exposure/printing-light variation (gain on
//!   linear light, rms `flicker`).
//! * **Fading** — aged Eastmancolor: the cyan and yellow dyes fade faster than
//!   magenta. Density per layer scales by (1 − k·fade); since transmittance
//!   T = 10^−D, the channel becomes T^(1−k·fade) → magenta/red cast and lifted,
//!   low-contrast shadows. The base also yellows slightly.
//! * **Dust / dirt** — random specks and hairs per frame. On a print, dirt
//!   blocks light (dark specks); on the negative, dirt prints as white specks.
//! * **Scratches** — persistent vertical lines (the film is dragged past a
//!   particle) that wander slowly and flicker; they live for many frames. On a
//!   print an emulsion scratch removes dye (light line); on the negative it
//!   prints dark.
//! * **Splices** — a cement/tape splice passing the gate makes the picture jump
//!   vertically (frame line visible) for a frame or two with a density flash.
//! * **Halation** — light scattered back from the film base into the
//!   red-sensitive bottom layer: an orange-red glow around highlights.
//!
//! ## Telecine machine
//! * Flying-spot CRT scanner (Rank Cintel): the CRT phosphor's afterglow keeps
//!   lighting previously scanned points, so each pixel also contains a decaying
//!   tail of the pixels to its left (horizontal smear, residual after the
//!   afterglow-correction circuit = `afterglow`, decay `afterglow_us`);
//!   photomultiplier shot noise ∝ √signal; CRT/optics shading.
//! * CCD line-array scanner (Bosch FDL 60): no afterglow, per-column
//!   sensitivity differences (vertical stripes), white noise, lens shading.
//! * None: just the film/gate. For a film chain (projector + camera), enable the
//!   Camera module after this one.

use super::camera::{field_row_offset, hash64, inv_oetf, noise_table, oetf, Lut, NOISE_N};
use crate::dsp::Rng;
use crate::stage::{FieldImage, ImageCtx, ImageStage, Param, ParamSet};
use crate::standard::{Scan, Standard};
use rayon::prelude::*;

const STOCKS: &[&str] = &[
    "35mm slow (50 ASA, fine grain)",
    "35mm medium (250 ASA)",
    "35mm fast (500 ASA)",
    "16mm (250 ASA)",
    "Super 8",
    "Super 8 reversal (saturated, contrasty)",
    "16mm reversal (cool, contrasty)",
    "35mm black & white",
    "16mm black & white newsreel",
];
/// (grain clump sigma in SD pixels, relative grain amplitude)
const STOCK_K: [(f32, f32); 9] =
    [(0.45, 0.55), (0.6, 1.0), (0.75, 1.6), (1.0, 1.9), (1.5, 2.6), (1.3, 2.0), (0.9, 1.6), (0.6, 1.2), (1.0, 2.4)];

/// The look of a stock as transferred: picture sharpness of the small
/// gauges (lens + emulsion MTF: Gaussian blur σ in SD pixels), the
/// characteristic curve's mid-tone contrast (S-curve about mid-grey, ends
/// fixed), dye saturation, colour balance (RGB gains) and base-fog black
/// lift. Black & white stocks render a single (panchromatic) layer.
#[derive(Clone, Copy)]
struct Look {
    blur: f32,
    contrast: f32,
    sat: f32,
    rgb: [f32; 3],
    lift: f32,
    mono: bool,
}

const fn look(blur: f32, contrast: f32, sat: f32, rgb: [f32; 3], lift: f32, mono: bool) -> Look {
    Look { blur, contrast, sat, rgb, lift, mono }
}

const LOOKS: [Look; 9] = [
    look(0.0, 1.0, 1.0, [1.0, 1.0, 1.0], 0.0, false),
    look(0.15, 1.0, 1.0, [1.0, 1.0, 1.0], 0.0, false),
    look(0.3, 0.9, 0.92, [1.01, 1.0, 0.98], 0.03, false),
    look(0.65, 1.08, 0.95, [1.03, 1.0, 0.95], 0.02, false),
    look(1.1, 1.15, 1.12, [1.06, 1.0, 0.9], 0.04, false),
    look(1.0, 1.35, 1.38, [1.04, 0.97, 0.97], 0.0, false),
    look(0.7, 1.25, 1.1, [0.94, 1.0, 1.07], 0.0, false),
    look(0.2, 1.1, 0.0, [1.0, 1.0, 1.0], 0.0, true),
    look(0.8, 1.3, 0.0, [1.0, 1.0, 1.0], 0.05, true),
];
const MACHINES: &[&str] = &["Flying-spot CRT (Rank Cintel)", "CCD line array (Bosch FDL 60)", "None (gate only)"];
const DIRT: &[&str] = &["Print (dark dirt, light scratches)", "Negative (white dirt, dark scratches)"];

const TILE: usize = 512;
const TM: usize = TILE - 1;
/// Grain amplitude at amount 1 for the reference stock (gamma-domain rms peak).
const GRAIN_BASE: f32 = 0.022;

#[derive(Clone, Copy)]
struct Speck {
    x: f32,
    y: f32,
    r: f32,
    a: f32,
}

#[derive(Clone, Copy)]
struct Scratch {
    x: f32,
    v: f32,
    width: f32,
    strength: f32,
    life: i32,
    phase: f32,
    /// Visibility this frame (scratches flicker / drop out).
    vis: f32,
}

pub struct Telecine {
    /// Noise salt (`ImageStage::set_salt`).
    salt: u64,
    p: ParamSet,
    s525: bool,
    pix_rate: f64,
    w: usize,
    h: usize,
    cache: Vec<f32>,
    /// Blurred source (small-gauge picture MTF).
    soft: Vec<f32>,
    have_cache: bool,
    last_vals: Vec<f32>,
    /// Film frame the cached picture belongs to (own pulldown cadence).
    film_fi: Option<u64>,
    film_n: u64,
    grain: Vec<f32>,
    grain_stock: usize,
    /// Interleaved RGB grain tile (TILE×TILE×3): per-layer grain mixed with
    /// the shared component for the current `grain_chroma`.
    grain3: Vec<f32>,
    grain3_key: (usize, f32),
    noise: Vec<f32>,
    col_fpn: Vec<f32>,
    // per-frame state
    weave: [[f32; 2]; 2],
    flick: f32,
    splice_left: u32,
    splice_dy: f32,
    dx: f32,
    dy: f32,
    gain: f32,
    g_off: [(usize, usize); 4],
    specks: Vec<Speck>,
    scratches: Vec<Scratch>,
    hal: Vec<f32>,
    dec: Lut,
}

impl Telecine {
    pub fn new(std: &Standard) -> Self {
        let g = |p: Param, grp: &'static str| p.in_group(grp);
        let p = ParamSet::new(vec![
            g(Param::choice("stock", "Film stock", STOCKS, 1), "Film stock"),
            g(Param::float("grain", "Grain amount", 0.0, 3.0, 1.0, "x"), "Film stock"),
            g(Param::float("grain_chroma", "Grain colour (layer independence)", 0.0, 1.0, 0.5, ""), "Film stock"),
            g(Param::float("fade", "Colour fading (aged Eastmancolor)", 0.0, 1.0, 0.0, ""), "Film stock"),
            g(Param::float("halation", "Halation", 0.0, 1.0, 0.0, ""), "Film stock"),
            g(Param::float("weave", "Gate weave", 0.0, 3.0, 0.3, "px rms"), "Projection / gate"),
            g(Param::float("flicker", "Exposure flicker", 0.0, 0.2, 0.01, "rms"), "Projection / gate"),
            g(Param::float("splice", "Splice bumps", 0.0, 30.0, 0.0, "/min"), "Projection / gate"),
            g(Param::choice("dirt_on", "Dirt is on the", DIRT, 0), "Dirt"),
            g(Param::float("dust", "Dust and dirt", 0.0, 1.0, 0.15, ""), "Dirt"),
            g(Param::int("scratches", "Scratches", 0, 6, 0), "Dirt"),
            g(Param::float("scratch_str", "Scratch strength", 0.0, 1.0, 0.4, ""), "Dirt"),
            g(Param::choice("machine", "Telecine machine", MACHINES, 0), "Scanner"),
            g(Param::float("afterglow", "Afterglow residual (flying spot)", 0.0, 0.5, 0.06, ""), "Scanner"),
            g(Param::log("afterglow_us", "Afterglow decay", 0.05, 3.0, 0.4, "µs"), "Scanner"),
            g(Param::float("scan_shading", "Scanner shading", 0.0, 0.4, 0.03, ""), "Scanner"),
            g(Param::float("ccd_fpn", "Column fixed pattern (CCD)", 0.0, 0.05, 0.004, ""), "Scanner"),
            g(Param::float("scan_noise", "Scanner noise (per field)", 0.0, 0.05, 0.0, "rms"), "Scanner"),
        ]);
        let mut s = Telecine {
            salt: 0,
            p,
            s525: true,
            pix_rate: 13.5e6,
            w: 0,
            h: 0,
            cache: Vec::new(),
            soft: Vec::new(),
            have_cache: false,
            last_vals: Vec::new(),
            film_fi: None,
            film_n: 0,
            grain: Vec::new(),
            grain_stock: usize::MAX,
            grain3: Vec::new(),
            grain3_key: (usize::MAX, -1.0),
            noise: Vec::new(),
            col_fpn: Vec::new(),
            weave: [[0.0; 2]; 2],
            flick: 0.0,
            splice_left: 0,
            splice_dy: 0.0,
            dx: 0.0,
            dy: 0.0,
            gain: 1.0,
            g_off: [(0, 0); 4],
            specks: Vec::with_capacity(512),
            scratches: Vec::with_capacity(8),
            hal: Vec::new(),
            dec: Lut::new(-0.1, 1.2, 2048, |v| if v < 0.0 { v / 4.5 } else { inv_oetf(v) }),
        };
        s.reset(std);
        s
    }

    fn alloc(&mut self, w: usize, h: usize) {
        if w == self.w && h == self.h && !self.cache.is_empty() {
            return;
        }
        self.w = w;
        self.h = h;
        self.cache = vec![0.0; w * h * 3];
        self.have_cache = false;
        let salt = self.salt;
        self.col_fpn = (0..w * 3).map(|i| gauss01(hash64(i as u64 ^ 0xF00D ^ salt))).collect();
        if self.noise.len() < NOISE_N + w * 3 + 8 {
            self.noise = noise_table(crate::dsp::salted(NOISE_SEED, salt), w * 3 + 8);
        }
    }

    /// Grain tile for the current stock: Gaussian-filtered white noise
    /// (wrap-around), normalised to unit rms.
    fn ensure_grain(&mut self, stock: usize) {
        if self.grain_stock == stock && !self.grain.is_empty() {
            return;
        }
        self.grain_stock = stock;
        let sigma = STOCK_K[stock].0;
        let mut r = Rng(crate::dsp::salted(0x0006_EA14_u64 * 7919 + stock as u64, self.salt));
        let mut t: Vec<f32> = (0..TILE * TILE).map(|_| r.gauss()).collect();
        let rad = (3.0 * sigma).ceil() as isize;
        let k: Vec<f32> = (-rad..=rad).map(|i| (-(i * i) as f32 / (2.0 * sigma * sigma)).exp()).collect();
        let mut tmp = vec![0.0f32; TILE * TILE];
        for y in 0..TILE {
            for x in 0..TILE {
                let mut s = 0.0;
                for (j, kk) in k.iter().enumerate() {
                    s += kk * t[y * TILE + ((x as isize + j as isize - rad) as usize & TM)];
                }
                tmp[y * TILE + x] = s;
            }
        }
        for y in 0..TILE {
            for x in 0..TILE {
                let mut s = 0.0;
                for (j, kk) in k.iter().enumerate() {
                    s += kk * tmp[((y as isize + j as isize - rad) as usize & TM) * TILE + x];
                }
                t[y * TILE + x] = s;
            }
        }
        let rms = (t.iter().map(|v| v * v).sum::<f32>() / t.len() as f32).sqrt().max(1e-6);
        t.iter_mut().for_each(|v| *v /= rms);
        self.grain = t;
    }

    /// Build the interleaved RGB grain tile: g_c = √(1−k)·shared + √k·layer_c,
    /// where the shared and layer fields are de-correlated offsets of the tile.
    fn ensure_grain3(&mut self, stock: usize, chroma: f32) {
        if self.grain3_key == (stock, chroma) && !self.grain3.is_empty() {
            return;
        }
        self.grain3_key = (stock, chroma);
        let (wm, wc) = ((1.0 - chroma).sqrt(), chroma.sqrt());
        let g = &self.grain;
        let offs = [(0usize, 0usize), (171, 89), (311, 263), (97, 401)];
        let at = |k: usize, x: usize, y: usize| g[((y + offs[k].1) & TM) * TILE + ((x + offs[k].0) & TM)];
        let mut t3 = vec![0.0f32; TILE * TILE * 3];
        for y in 0..TILE {
            for x in 0..TILE {
                let m = wm * at(0, x, y);
                for c in 0..3 {
                    t3[(y * TILE + x) * 3 + c] = m + wc * at(c + 1, x, y);
                }
            }
        }
        self.grain3 = t3;
    }

    /// Advance the per-film-frame random processes (weave, flicker, splices,
    /// dirt, scratches, grain offsets).
    fn advance(&mut self) {
        self.film_n += 1;
        let mut rng = Rng(hash64(self.film_n ^ 0xF11A_0000 ^ self.salt) | 1);
        let (w, h) = (self.w as f32, self.h as f32);
        // gate weave: double-pole low-pass of white noise, normalised to unit rms
        let a = 0.6f32;
        let b = (1.0 - a) * (1.0 - a);
        let norm = ((1.0 - a * a).powi(3) / (b * b * (1.0 + a * a))).sqrt();
        let weave = self.p.get("weave");
        for st in self.weave.iter_mut() {
            let e = rng.gauss() * norm;
            let y = 2.0 * a * st[0] - a * a * st[1] + b * e;
            st[1] = st[0];
            st[0] = y;
        }
        let mut dx = weave * self.weave[0][0];
        let mut dy = 0.7 * weave * self.weave[1][0];
        // flicker: AR(1), normalised
        let fa = 0.3f32;
        self.flick = fa * self.flick + (1.0 - fa) * rng.gauss() * ((1.0 + fa) / (1.0 - fa)).sqrt();
        let mut gain = 1.0 + self.p.get("flicker") * self.flick;
        // splices
        let rate = self.p.get("splice") / 60.0 / 24.0;
        let mut burst = 0usize;
        if self.splice_left == 0 && rate > 0.0 && rng.uniform() < rate {
            self.splice_left = 2;
            let s = if rng.uniform() < 0.5 { -1.0 } else { 1.0 };
            self.splice_dy = s * (8.0 + 30.0 * rng.uniform());
            burst = 6;
        }
        if self.splice_left > 0 {
            if self.splice_left == 2 {
                dy += self.splice_dy;
                gain *= 1.25;
                dx += 2.0 * rng.gauss();
            } else {
                dy += 0.3 * self.splice_dy;
                gain *= 1.08;
            }
            self.splice_left -= 1;
        }
        self.dx = dx;
        self.dy = dy;
        self.gain = gain.max(0.0);
        // grain tile offset: only g_off[0] is read (the dye layers are
        // already mixed into `grain3`); four draws keep the random sequence
        for o in self.g_off.iter_mut() {
            let r = rng.next_u64();
            *o = ((r as usize) & TM, ((r >> 32) as usize) & TM);
        }
        // dust specks and hairs (positions in film coordinates)
        self.specks.clear();
        let mean = self.p.get("dust") * 25.0 + burst as f32;
        let n = poisson(&mut rng, mean);
        for _ in 0..n {
            let x = rng.uniform() * w;
            let y = rng.uniform() * h;
            let op = 0.55 + 0.45 * rng.uniform();
            if rng.uniform() < 0.12 {
                // hair / fibre: a curved thin line drawn as dots
                let len = 10.0 + 50.0 * rng.uniform();
                let mut ang = rng.uniform() * std::f32::consts::TAU;
                let curl = (rng.uniform() - 0.5) * 0.15;
                let (mut px, mut py) = (x, y);
                let steps = (len / 0.7) as usize;
                for _ in 0..steps {
                    if self.specks.len() >= self.specks.capacity() {
                        break;
                    }
                    self.specks.push(Speck { x: px, y: py, r: 0.45, a: op * 0.9 });
                    ang += curl;
                    px += 0.7 * ang.cos();
                    py += 0.7 * ang.sin();
                }
            } else if self.specks.len() < self.specks.capacity() {
                // size distribution: many small, few large
                let u = rng.uniform();
                let r = 0.5 + 3.0 * u * u * u;
                self.specks.push(Speck { x, y, r, a: op });
            }
        }
        // scratches: persistent, wander slowly, flicker
        let want = self.p.idx("scratches");
        let ss = self.p.get("scratch_str");
        self.scratches.truncate(want);
        while self.scratches.len() < want {
            self.scratches.push(Scratch { x: 0.0, v: 0.0, width: 1.0, strength: 0.0, life: 0, phase: 0.0, vis: 0.0 });
        }
        for s in self.scratches.iter_mut() {
            if s.life <= 0 {
                // a new scratch starts (or a pause between scratches)
                s.x = 0.05 * w + 0.9 * w * rng.uniform();
                s.v = 0.0;
                s.width = 0.6 + 1.2 * rng.uniform();
                s.strength = 0.5 + 0.5 * rng.uniform();
                s.life = 40 + (rng.uniform() * 400.0) as i32;
                s.phase = rng.uniform() * 100.0;
            }
            s.life -= 1;
            s.v = 0.92 * s.v + 0.08 * rng.gauss() * 0.8;
            s.x = (s.x + s.v).clamp(2.0, w - 3.0);
            s.vis = if rng.uniform() < 0.1 { 0.0 } else { ss * s.strength * (0.7 + 0.3 * rng.uniform()) };
        }
    }

    /// Render the current film frame from the source picture into `cache`.
    /// `pic`: raster rectangle holding the film picture; film effects
    /// (stock, gate, grain, dirt, halation) stay inside it — letterbox /
    /// pillarbox bars are added by the transfer, after the film. The
    /// scanner's own effects (shading, afterglow, column pattern) cover the
    /// whole raster.
    fn render(&mut self, src_in: &[f32], pic: [usize; 4]) {
        let (w, h) = (self.w, self.h);
        let w3 = w * 3;
        let stock = self.p.idx("stock").min(STOCKS.len() - 1);
        let lk = LOOKS[stock];
        // picture MTF of the gauge: separable Gaussian on the source
        let mut sb = std::mem::take(&mut self.soft);
        let src: &[f32] = if lk.blur > 0.05 && src_in.len() == w3 * h {
            gauss_blur(src_in, w, h, lk.blur, &mut sb);
            &sb
        } else {
            src_in
        };
        let p = &self.p;
        let grain_amt = p.get("grain") * STOCK_K[stock].1 * GRAIN_BASE;
        let fade = p.get("fade");
        let halation = p.get("halation");
        let negative = p.idx("dirt_on") == 1;
        let machine = p.idx("machine").min(2);
        let ag = if machine == 0 { p.get("afterglow") } else { 0.0 };
        let ag_a = (-(1.0 / self.pix_rate) / (p.get("afterglow_us") as f64 * 1e-6)).exp() as f32;
        let shading = if machine < 2 { p.get("scan_shading") } else { 0.0 };
        let cfpn = if machine == 1 { p.get("ccd_fpn") } else { 0.0 };

        // per-channel tone LUTs: exposure (linear), clear-base limit, dye fading
        let gain = self.gain;
        let pw = [1.0 - 0.65 * fade, 1.0 - 0.12 * fade, 1.0 - 0.45 * fade];
        let stain = [1.0, 1.0 - 0.03 * fade, 1.0 - 0.10 * fade];
        let ident = gain == 1.0 && fade == 0.0;
        let luts: [Lut; 3] = std::array::from_fn(|c| {
                let (e, st) = (pw[c], stain[c]);
                Lut::new(-0.1, 1.2, 1024, move |v| {
                    let l = (inv_oetf(v.max(0.0)) * gain).min(1.0);
                    oetf(l, 0.45).max(0.0).powf(e) * st
                })
        });

        // halation: quarter-resolution map of highlight excess, blurred
        let (hw, hh) = (w.div_ceil(4), h.div_ceil(4));
        if halation > 0.0 {
            self.hal.resize(hw * hh, 0.0);
            let dec = &self.dec;
            self.hal.par_chunks_mut(hw).enumerate().for_each(|(by, row)| {
                for (bx, o) in row.iter_mut().enumerate() {
                    let mut s = 0.0;
                    for y in by * 4..(by * 4 + 4).min(h) {
                        for x in bx * 4..(bx * 4 + 4).min(w) {
                            let i = (y * w + x) * 3;
                            let l = dec.at(0.299 * src[i] + 0.587 * src[i + 1] + 0.114 * src[i + 2]);
                            s += (l - 0.55).max(0.0);
                        }
                    }
                    *o = s * (1.0 / 16.0);
                }
            });
            let a = (-1.0f32 / 2.5).exp();
            self.hal.par_chunks_mut(hw).for_each(|r| super::camera::smooth_row(r, 1, a));
            super::camera::smooth_row(&mut self.hal, hw, a);
        }

        let (dx, dy) = (self.dx, self.dy);
        let big_jump = dy.abs() >= 1.5;
        let ix = (-dx).floor();
        let fx = -dx - ix;
        let ix = ix as isize;
        let grain3 = &self.grain3;
        let g_off = self.g_off;
        let specks = &self.specks;
        let scratches = &self.scratches;
        let hal = &self.hal;
        let col_fpn = &self.col_fpn;
        let colsh: Vec<f32> = (0..w3).map(|i| {
            let xn = ((i / 3) as f32 - (w as f32 - 1.0) * 0.5) / ((w as f32 - 1.0) * 0.5);
            0.5 * xn * xn
        }).collect();
        let colsh = &colsh;
        let cy = (h as f32 - 1.0) * 0.5;
        let film_n = self.film_n;
        self.cache.par_chunks_mut(w3).enumerate().for_each(|(y, out)| {
            // ---- gate: weave / splice displacement (bilinear, constant weights) ----
            let sy = y as f32 - dy;
            if big_jump && (sy < -0.5 || sy > h as f32 - 0.5) {
                // frame line between pictures: opaque on a print, clear on a negative
                let v = if negative { 0.9 } else { 0.0 };
                out.iter_mut().for_each(|o| *o = v);
                return;
            }
            let sy = sy.clamp(0.0, (h - 1) as f32);
            let y0 = sy.floor() as usize;
            let fy = sy - y0 as f32;
            let y1 = (y0 + 1).min(h - 1);
            let r0 = &src[y0 * w3..(y0 + 1) * w3];
            let r1 = &src[y1 * w3..(y1 + 1) * w3];
            if fx == 0.0 && fy == 0.0 && ix == 0 {
                out.copy_from_slice(r0);
            } else {
                let (w00, w01, w10, w11) = ((1.0 - fx) * (1.0 - fy), fx * (1.0 - fy), (1.0 - fx) * fy, fx * fy);
                // interior: contiguous, vectorisable
                let lo = (-ix).max(0) as usize;
                let hi = ((w as isize - 1 - ix).min(w as isize)).max(lo as isize) as usize;
                if hi > lo {
                    let s0 = (lo as isize + ix) as usize * 3;
                    let n = (hi - lo) * 3;
                    let (a0, a1) = (&r0[s0..s0 + n], &r0[s0 + 3..s0 + 3 + n]);
                    let (b0, b1) = (&r1[s0..s0 + n], &r1[s0 + 3..s0 + 3 + n]);
                    let o = &mut out[lo * 3..hi * 3];
                    for i in 0..n {
                        o[i] = w00 * a0[i] + w01 * a1[i] + w10 * b0[i] + w11 * b1[i];
                    }
                }
                // edges: clamped
                for x in (0..lo).chain(hi..w) {
                    let xa = (x as isize + ix).clamp(0, w as isize - 1) as usize;
                    let xb = (x as isize + ix + 1).clamp(0, w as isize - 1) as usize;
                    for c in 0..3 {
                        out[3 * x + c] = w00 * r0[3 * xa + c] + w01 * r0[3 * xb + c] + w10 * r1[3 * xa + c] + w11 * r1[3 * xb + c];
                    }
                }
            }
            // ---- the stock's look: curve, saturation, balance, fog ----
            if lk.mono || lk.contrast != 1.0 || lk.sat != 1.0 || lk.rgb != [1.0; 3] || lk.lift != 0.0 {
                let k = 4.0 * (lk.contrast - 1.0);
                for px in out.chunks_exact_mut(3) {
                    let y = 0.299 * px[0] + 0.587 * px[1] + 0.114 * px[2];
                    for c in 0..3 {
                        let mut v = if lk.mono { y } else { y + lk.sat * (px[c] - y) };
                        v = (v * lk.rgb[c]).clamp(0.0, 1.0);
                        v += k * (v - 0.5) * v * (1.0 - v);
                        px[c] = lk.lift + (1.0 - lk.lift) * v;
                    }
                }
            }
            // ---- film tone: exposure flicker, dye fading ----
            if !ident {
                if fade == 0.0 {
                    // same curve for all channels (flicker only)
                    luts[0].map_in_place(out);
                } else {
                    let [l0, l1, l2] = &luts;
                    for px in out.chunks_exact_mut(3) {
                        px[0] = l0.at(px[0]);
                        px[1] = l1.at(px[1]);
                        px[2] = l2.at(px[2]);
                    }
                }
            }
            // ---- grain: amplitude ∝ √V·(1−V) ----
            if grain_amt > 0.0 {
                // one random tile offset per frame; the row wraps around the tile
                let trow = &grain3[((y + g_off[0].1) & TM) * TILE * 3..][..TILE * 3];
                let gk = grain_amt * 2.6;
                let mut x0 = 0usize;
                let mut tx = g_off[0].0;
                while x0 < w {
                    let n = (TILE - tx).min(w - x0);
                    let o = &mut out[x0 * 3..(x0 + n) * 3];
                    let g = &trow[tx * 3..(tx + n) * 3];
                    for (v, g) in o.iter_mut().zip(g) {
                        *v += gk * v.max(0.0).sqrt() * (1.0 - *v).max(0.0) * g;
                    }
                    x0 += n;
                    tx = 0;
                }
            }
            // ---- halation: red-orange glow from the blurred highlight map ----
            if halation > 0.0 {
                // the glow is in the film: displaced with the picture (weave,
                // splice), so read the map where this pixel's film point is
                let hy = ((y as f32 - dy) / 4.0 - 0.375).clamp(0.0, (hh - 1) as f32);
                let hy0 = hy as usize;
                let hfy = hy - hy0 as f32;
                let hy1 = (hy0 + 1).min(hh - 1);
                for x in 0..w {
                    let hx = ((x as f32 - dx) / 4.0 - 0.375).clamp(0.0, (hw - 1) as f32);
                    let hx0 = hx as usize;
                    let hfx = hx - hx0 as f32;
                    let hx1 = (hx0 + 1).min(hw - 1);
                    let a = hal[hy0 * hw + hx0] + (hal[hy0 * hw + hx1] - hal[hy0 * hw + hx0]) * hfx;
                    let b = hal[hy1 * hw + hx0] + (hal[hy1 * hw + hx1] - hal[hy1 * hw + hx0]) * hfx;
                    let hv = 2.0 * halation * (a + (b - a) * hfy);
                    out[3 * x] += hv;
                    out[3 * x + 1] += 0.4 * hv;
                    out[3 * x + 2] += 0.1 * hv;
                }
            }
            // ---- dirt on the film (moves with the film: weave offset) ----
            let yf = y as f32;
            for s in specks {
                let sy = s.y + dy;
                if (yf - sy).abs() > s.r + 1.0 {
                    continue;
                }
                let sx = s.x + dx;
                let xa = ((sx - s.r - 1.0).floor().max(0.0)) as usize;
                let xb = ((sx + s.r + 1.0).ceil().min(w as f32 - 1.0)).max(0.0) as usize;
                for x in xa..=xb {
                    let d = ((x as f32 - sx).powi(2) + (yf - sy).powi(2)).sqrt();
                    let cov = (s.r + 0.5 - d).clamp(0.0, 1.0) * s.a;
                    if cov > 0.0 {
                        for c in 0..3 {
                            let o = &mut out[3 * x + c];
                            *o = if negative { *o + cov * (1.0 - *o) } else { *o * (1.0 - cov) };
                        }
                    }
                }
            }
            for s in scratches {
                if s.vis <= 0.0 {
                    continue;
                }
                // slight waviness along the frame
                let sx = s.x + dx + 0.6 * ((yf * 0.021 + s.phase + film_n as f32 * 0.05).sin());
                let xa = (sx - s.width - 1.0).floor().max(0.0) as usize;
                let xb = ((sx + s.width + 1.0).ceil().min(w as f32 - 1.0)).max(0.0) as usize;
                for x in xa..=xb {
                    let cov = (1.0 - (x as f32 - sx).abs() / s.width).max(0.0) * s.vis;
                    if cov > 0.0 {
                        for c in 0..3 {
                            let o = &mut out[3 * x + c];
                            *o = if negative { *o * (1.0 - cov) } else { *o + cov * (1.0 - *o) };
                        }
                    }
                }
            }
            // ---- outside the film picture: the transfer's black bars ----
            let [px0, py0, px1, py1] = pic;
            let orig = &src_in[y * w3..(y + 1) * w3];
            if y < py0 || y >= py1 {
                out.copy_from_slice(orig);
            } else {
                let (a, b) = ((px0 * 3).min(w3), (px1 * 3).min(w3));
                out[..a].copy_from_slice(&orig[..a]);
                out[b..].copy_from_slice(&orig[b..]);
            }
            // ---- telecine machine ----
            if shading > 0.0 || cfpn > 0.0 {
                let yn = (y as f32 - cy) / cy;
                let rs = 1.0 - 0.5 * shading * yn * yn;
                if cfpn > 0.0 {
                    for ((o, s), f) in out.iter_mut().zip(colsh.iter()).zip(col_fpn.iter()) {
                        *o *= (rs - shading * s) * (1.0 + cfpn * f);
                    }
                } else {
                    for (o, s) in out.iter_mut().zip(colsh.iter()) {
                        *o *= rs - shading * s;
                    }
                }
            }
            if ag > 0.0 {
                // phosphor afterglow: the PMT still sees the decaying glow of
                // the points scanned just before (unit-gain one-pole tail)
                let mut s = [out[0], out[1], out[2]];
                for x in 0..w {
                    for c in 0..3 {
                        let v = out[3 * x + c];
                        s[c] = ag_a * s[c] + (1.0 - ag_a) * v;
                        out[3 * x + c] = (1.0 - ag) * v + ag * s[c];
                    }
                }
            }
        });
        self.soft = sb;
    }
}

/// Separable Gaussian blur (σ in pixels) of an interleaved RGB f32 image.
fn gauss_blur(src: &[f32], w: usize, h: usize, sigma: f32, out: &mut Vec<f32>) {
    let r = (3.0 * sigma).ceil().max(1.0) as isize;
    let k: Vec<f32> = (-r..=r).map(|i| (-(i * i) as f32 / (2.0 * sigma * sigma)).exp()).collect();
    let ks: f32 = k.iter().sum();
    let k: Vec<f32> = k.iter().map(|v| v / ks).collect();
    let w3 = w * 3;
    let mut tmp = vec![0f32; w3 * h];
    tmp.par_chunks_mut(w3).enumerate().for_each(|(y, o)| {
        let row = &src[y * w3..(y + 1) * w3];
        for x in 0..w {
            let mut acc = [0f32; 3];
            for (j, &kv) in k.iter().enumerate() {
                let xx = (x as isize + j as isize - r).clamp(0, w as isize - 1) as usize;
                for c in 0..3 {
                    acc[c] += kv * row[xx * 3 + c];
                }
            }
            o[x * 3..x * 3 + 3].copy_from_slice(&acc);
        }
    });
    out.resize(w3 * h, 0.0);
    let tmp = &tmp;
    out.par_chunks_mut(w3).enumerate().for_each(|(y, o)| {
        o.fill(0.0);
        for (j, &kv) in k.iter().enumerate() {
            let yy = (y as isize + j as isize - r).clamp(0, h as isize - 1) as usize;
            for (ov, &v) in o.iter_mut().zip(&tmp[yy * w3..(yy + 1) * w3]) {
                *ov += kv * v;
            }
        }
    });
}

/// Seed of the scanner noise table.
const NOISE_SEED: u64 = 0x7E1E_C17E;

fn gauss01(h: u64) -> f32 {
    let s: u32 = (0..4).map(|k| ((h >> (16 * k)) & 0xFFFF) as u32).sum();
    (s as f32 / 65535.0 - 2.0) * 1.732_050_8
}

/// Poisson-distributed count (Knuth for small means, normal approx for large).
fn poisson(r: &mut Rng, mean: f32) -> usize {
    if mean <= 0.0 {
        return 0;
    }
    if mean > 30.0 {
        return (mean + mean.sqrt() * r.gauss()).max(0.0).round() as usize;
    }
    let l = (-mean).exp();
    let mut k = 0;
    let mut p = 1.0;
    loop {
        p *= r.uniform();
        if p <= l {
            return k;
        }
        k += 1;
    }
}

impl ImageStage for Telecine {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        // noise table, fixed pattern and grain made again with it
        self.noise.clear();
        self.grain.clear();
        let (w, h) = (self.w, self.h);
        if w > 0 {
            self.w = 0;
            self.alloc(w, h);
        }
    }
    fn reset(&mut self, std: &Standard) {
        self.s525 = std.scan == Scan::L525;
        self.pix_rate = std.pix_rate;
        self.w = 0;
        self.cache.clear();
        self.alloc(std.width, std.height);
        self.have_cache = false;
        self.film_fi = None;
        self.film_n = 0;
        self.weave = [[0.0; 2]; 2];
        self.flick = 0.0;
        self.splice_left = 0;
        self.scratches.clear();
    }

    fn process(&mut self, ctx: &ImageCtx, img: &mut FieldImage) {
        let (w, h) = (img.w, img.h);
        if w < 8 || h < 8 || img.rgb.len() != w * h * 3 {
            return;
        }
        self.alloc(w, h);
        let stock = self.p.idx("stock").min(STOCKS.len() - 1);
        self.ensure_grain(stock);
        // black & white film has one silver layer: monochrome grain
        let gc = if LOOKS[stock].mono { 0.0 } else { self.p.get("grain_chroma").clamp(0.0, 1.0) };
        self.ensure_grain3(stock, gc);
        let vals: Vec<f32> = self.p.0.iter().map(|q| q.value).collect();
        let changed = vals != self.last_vals;
        // The film runs at film speed whatever feeds it: a new film frame
        // (new grain, weave, dirt, flicker…) on the pulldown cadence of the
        // field count — 3:2 for 525 lines (film frame ⌊2k/5⌋ in field k), 2:2
        // for 625 (⌊k/2⌋). `new_picture` = a new input picture (the patch's
        // Picture wrapper: every frame) is rendered with the same film frame.
        let fi = if self.s525 { 2 * ctx.field / 5 } else { ctx.field / 2 };
        if self.film_fi != Some(fi) || !self.have_cache {
            self.film_fi = Some(fi);
            self.advance();
            self.render(&img.rgb, img.pic);
        } else if changed || ctx.new_picture {
            // new picture, or parameters moved while the film frame repeats:
            // re-render the same film frame (same random draws).
            self.render(&img.rgb, img.pic);
        }
        self.last_vals = vals;
        self.have_cache = true;
        img.rgb.copy_from_slice(&self.cache);

        // scanner electronic noise: new on every field (this field's rows only)
        let sn = self.p.get("scan_noise");
        let machine = self.p.idx("machine").min(2);
        if sn > 0.0 && machine < 2 {
            let w3 = w * 3;
            let off = field_row_offset(self.s525, ctx.parity);
            let noise = &self.noise;
            let field = ctx.field;
            let salt = self.salt;
            img.rgb.par_chunks_mut(w3).enumerate().filter(|(y, _)| *y >= off && (*y - off).is_multiple_of(2)).for_each(|(y, row)| {
                let o = (hash64(field.wrapping_mul(0x1_0000) ^ y as u64 ^ 0xABCD ^ salt) as usize) & (NOISE_N - 1);
                let n = &noise[o..o + w3];
                if machine == 0 {
                    // photomultiplier shot noise ∝ √light
                    row.iter_mut().zip(n).for_each(|(v, n)| *v += sn * (v.max(0.0).sqrt() + 0.15) * n);
                } else {
                    row.iter_mut().zip(n).for_each(|(v, n)| *v += sn * n);
                }
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feeder::{Feeder, Timing};
    use crate::standard::System;

    /// Fields repeated by 3:2 / 2:2 pulldown must be bit-identical (same film
    /// frame), new film frames must differ (new grain / weave / dirt).
    #[test]
    fn pulldown_repeats_identical() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let mut t = Telecine::new(&std);
            t.params_mut().set("grain", 2.0);
            t.params_mut().set("dust", 1.0);
            t.params_mut().set("weave", 1.0);
            t.params_mut().set("scratches", 2.0);
            let mut feeder = Feeder::new(&std);
            feeder.open(&std, None, Timing::Film, true);
            let mut prev: Option<Vec<f32>> = None;
            let (mut reps, mut news) = (0, 0);
            for f in 0..10u64 {
                let mut pics = feeder.next_frame(false);
                for i in 0..2 {
                    let ctx = ImageCtx { std: &std, field: f * 2 + i as u64, parity: i, new_picture: pics.new_picture[i] };
                    t.process(&ctx, &mut pics.fields[i]);
                    let out = pics.fields[i].rgb.clone();
                    if let Some(p) = &prev {
                        if ctx.new_picture {
                            assert!(p != &out, "{sys:?}: new film frame identical to previous");
                            news += 1;
                        } else {
                            assert!(p == &out, "{sys:?}: repeated field {} differs", ctx.field);
                            reps += 1;
                        }
                    }
                    prev = Some(out);
                }
            }
            assert!(reps > 3 && news > 3, "{sys:?}: reps {reps} news {news}");
        }
    }

    /// Neutral settings are (numerically) transparent.
    #[test]
    fn neutral_is_identity() {
        let std = Standard::new(System::NtscM);
        let mut t = Telecine::new(&std);
        for k in ["grain", "weave", "flicker", "dust", "afterglow", "scan_shading", "ccd_fpn"] {
            t.params_mut().set(k, 0.0);
        }
        let mut cam = super::super::camera::CameraTube::new(&std);
        for k in [
            "lag", "bloom", "smear", "fpn", "shading", "r_dx", "b_dx", "b_dy", "noise", "noise_hf", "noise_lf", "shot",
            "aperture", "aperture_v",
        ] {
            cam.params_mut().set(k, 0.0);
        }
        let mut feeder = Feeder::new(&std);
        feeder.open(&std, None, Timing::Field, true);
        // EBU bars: all in gamut (the SMPTE bars' −I / +Q / PLUGE go below
        // black, which film clips)
        feeder.set_pattern(1);
        for f in 0..4u64 {
            let mut pics = feeder.next_frame(false);
            for i in 0..2 {
                let src = pics.fields[i].rgb.clone();
                let ctx = ImageCtx { std: &std, field: f * 2 + i as u64, parity: i, new_picture: pics.new_picture[i] };
                t.process(&ctx, &mut pics.fields[i]);
                cam.process(&ctx, &mut pics.fields[i]);
                let off = field_row_offset(std.scan == Scan::L525, i);
                let w3 = std.width * 3;
                let mut maxe = 0.0f32;
                for y in (off..std.height).step_by(2) {
                    for k in y * w3..(y + 1) * w3 {
                        maxe = maxe.max((pics.fields[i].rgb[k] - src[k]).abs());
                    }
                }
                assert!(maxe < 2e-3, "neutral error {maxe}");
            }
        }
    }
}
