//! (v0.8.160) The reverb, rebuilt (owner, after testing v0.8.159 with audio: "You need to do a
//! complete overhaul of the reverb module, I tested it with audio and turns out what you did
//! isn't even reverb ... redo that module and MAKE SURE it's reverb. plate, spring, convolution
//! etc ... and REVERB."). What was wrong (DECISIONS 432): the module took its wires' samples as
//! 44.1 kHz audio by default ("As audio (databend)"); an audio wire runs at the video rate
//! (14.3 MHz), so every delay came out ~325 times too short — the plate's tank a ~1 ms loop (a
//! can) swept by its 1 Hz modulation at ~325 Hz (a flanger).
//!
//! Now every wire runs in real time by default (the picture can still be databent: Time base),
//! the reverbs run at the audio rate (48 kHz: a wire is taken down to it and brought back up),
//! the sound in stereo, and there are eight reverbs (researched before modelling):
//! - Hall, Room, Chamber, Cathedral: early reflections from a shoebox room's image sources at
//!   two listening points (left, right), then a late reverb from a 16-line feedback delay
//!   network (J.-M. Jot, A. Chaigne, "Digital delay networks for designing artificial
//!   reverberators", AES 90th convention, 1991): an orthogonal (Hadamard) feedback matrix,
//!   each line's loss set from the decay time — at high frequencies shorter by Damping (a high
//!   shelf in each line) —, four input all-pass diffusers per side, four lines slowly
//!   modulated (Excursion, Mod rate: a slight drift, so the tail does not ring).
//! - Plate (EMT 140 class): J. Dattorro's plate ("Effect Design Part 1: Reverberator and Other
//!   Filters", JAES 45(9), 1997, modelled on the Lexicon 224's plate program): four input
//!   diffusers, a figure-eight tank of two modulated and two fixed all-passes with delays,
//!   damping; the output taps of its Table 2. Its decay coefficient comes from the decay time.
//! - Spring (3 springs, 2 springs): each spring a two-way waveguide (input transducer → output
//!   transducer and back) whose dispersion — low notes travel slower, so each echo is a falling
//!   chirp, the "boing" and drip — comes from a cascade of "stretched" first-order all-passes
//!   (z⁻¹ → z⁻ᴷ: V. Välimäki, J. Parker, J. S. Abel, "Parametric spring reverberation effect",
//!   JAES 58(7/8), 2010), up to the transition frequency (≈ 4.4 kHz); transit times 33, 37 and
//!   41 ms (Accutronics type 9 tanks, three springs; type 4: 33 and 41 ms), the delay lines
//!   slightly jittered, the transducers band-limiting to about 100 Hz – 4.5 kHz.
//! - Convolution: an impulse response convolved without latency (a direct-form head, then two
//!   uniformly partitioned FFT stages: W. G. Gardner, "Efficient convolution without
//!   input-output delay", JAES 43(3), 1995): five rooms built from a room model (image sources
//!   for the early reflections, then a diffuse tail whose energy decays per frequency with the
//!   room's reverberation time, Eyring), or a WAV file of your own (Open impulse response… in
//!   the inspector; other formats through ffmpeg).
//!
//! Knobs: Decay (s, RT60), Size, Pre-delay, Damping, Bandwidth (the input's top end), the
//! diffusion knobs and the modulation (Hall … Plate), Mix (dry / wet), Width (stereo of the
//! wet), Early reflections (Hall … Cathedral), Low cut (of the wet). Convolution takes its decay
//! from its impulse response.

use crate::patch::{Category, Desc, Io, Module, PV};
use crate::stage::{Param, ParamSet, AUDIO_RATE};
use crate::standard::Standard;
use rayon::prelude::*;
use rustfft::num_complex::Complex32 as C;
use rustfft::{Fft, FftPlanner};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::{Arc, Mutex, OnceLock};

/// The reverbs (`type`).
pub const TYPES: [&str; 8] = ["Hall", "Room", "Chamber", "Cathedral", "Plate (EMT 140)", "Spring (3 springs)", "Spring (2 springs)", "Convolution"];
const T_HALL: usize = 0;
const T_ROOM: usize = 1;
const T_CHAMBER: usize = 2;
const T_CATHEDRAL: usize = 3;
const T_PLATE: usize = 4;
const T_SPRING3: usize = 5;
const T_SPRING2: usize = 6;
const T_CONV: usize = 7;

/// The built-in impulse responses (`ir`), made from the room model (`ROOMS`).
pub const IRS: [&str; 5] = ["Concert hall", "Church", "Studio live room", "Small room", "Echo chamber"];

/// Knob indices (the first fourteen are v0.8.140's keys, in their order).
const K_PRE: usize = 0;
const K_SIZE: usize = 1;
const K_DECAY: usize = 2;
const K_DAMP: usize = 3;
const K_BW: usize = 4;
const K_ID1: usize = 5;
const K_ID2: usize = 6;
const K_DD1: usize = 7;
const K_EXC: usize = 8;
const K_RATE: usize = 9;
const K_MIX: usize = 10;
const K_TB: usize = 11;
const K_ARATE: usize = 12;
const K_SOUND: usize = 13;
const K_TYPE: usize = 14;
const K_IR: usize = 15;
const K_WIDTH: usize = 16;
const K_EARLY: usize = 17;
const K_LOWCUT: usize = 18;
const NK: usize = 19;

// ---------------------------------------------------------------------------
// Building blocks
// ---------------------------------------------------------------------------

/// A delay line: the last `len` samples pushed, read back by age (0 = the newest).
#[derive(Clone)]
struct Line {
    b: Vec<f32>,
    w: usize,
}

impl Line {
    fn new(len: usize) -> Self {
        Line { b: vec![0.0; len.max(4)], w: 0 }
    }
    #[inline(always)]
    fn push(&mut self, x: f32) {
        self.b[self.w] = x;
        self.w += 1;
        if self.w == self.b.len() {
            self.w = 0;
        }
    }
    /// The sample pushed `a` pushes before the newest (a < len).
    #[inline(always)]
    fn at(&self, a: usize) -> f32 {
        let l = self.b.len();
        let a = a.min(l - 1);
        let i = self.w + l - 1 - a;
        self.b[if i >= l { i - l } else { i }]
    }
    /// A fractional age (0 ≤ a ≤ len − 3): 4-point cubic (Catmull-Rom).
    #[inline(always)]
    fn frac(&self, a: f32) -> f32 {
        let l = self.b.len();
        let a = a.clamp(1.0, (l - 3) as f32);
        let i = a as usize;
        let t = a - i as f32;
        let (p0, p1, p2, p3) = (self.at(i - 1), self.at(i), self.at(i + 1), self.at(i + 2));
        p1 + 0.5 * t * (p2 - p0 + t * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + t * (3.0 * (p1 - p2) + p3 - p0)))
    }
}

/// A lattice all-pass with delay `d` (Dattorro's form): v = x − g·v[n−d]; y = v[n−d] + g·v.
#[derive(Clone)]
struct Ap {
    l: Line,
    d: usize,
}

impl Ap {
    fn new(d: usize) -> Self {
        Ap { l: Line::new(d + 2), d: d.max(1) }
    }
    #[inline(always)]
    fn run(&mut self, x: f32, g: f32) -> f32 {
        let z = self.l.at(self.d - 1);
        let v = x - g * z;
        self.l.push(v);
        z + g * v
    }
}

/// A biquad (transposed direct form II).
#[derive(Clone, Copy, Default)]
struct Bq {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    s1: f32,
    s2: f32,
}

impl Bq {
    /// RBJ cookbook low-pass / high-pass at `fc` Hz, quality `q`.
    fn pass(fc: f64, q: f64, sr: f64, high: bool) -> Self {
        let w = 2.0 * PI * (fc / sr).min(0.49);
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q);
        let a0 = 1.0 + al;
        let (b0, b1) = if high { ((1.0 + c) / 2.0, -(1.0 + c)) } else { ((1.0 - c) / 2.0, 1.0 - c) };
        Bq { b0: (b0 / a0) as f32, b1: (b1 / a0) as f32, b2: (b0 / a0) as f32, a1: (-2.0 * c / a0) as f32, a2: ((1.0 - al) / a0) as f32, s1: 0.0, s2: 0.0 }
    }
    /// The same filter at another corner, the state kept.
    fn retune(&mut self, fc: f64, q: f64, sr: f64, high: bool) {
        let n = Bq::pass(fc, q, sr, high);
        *self = Bq { s1: self.s1, s2: self.s2, ..n };
    }
    #[inline(always)]
    fn run(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.s1;
        self.s1 = self.b1 * x - self.a1 * y + self.s2;
        self.s2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Butterworth sections' Q of an order-4 filter.
const BW4_Q: [f64; 2] = [0.541_196_1, 1.306_563];

/// xorshift64* noise, −1 … 1 (uniform) and Gaussian.
#[derive(Clone)]
struct Rng(u64);

impl Rng {
    #[inline(always)]
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    #[inline(always)]
    fn uni(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }
    fn gauss(&mut self) -> f64 {
        // Box-Muller
        let u = ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        let v = (self.next() >> 11) as f64 / (1u64 << 53) as f64;
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()
    }
}

/// The next prime at or above `n` (delay lengths with no common factor: their echoes never
/// line up).
fn prime_at_least(n: usize) -> usize {
    let is_p = |k: usize| k >= 2 && (2..).take_while(|d| d * d <= k).all(|d| !k.is_multiple_of(d));
    (n.max(2)..).find(|&k| is_p(k)).unwrap()
}

// ---------------------------------------------------------------------------
// Knobs
// ---------------------------------------------------------------------------

/// The knob values one block of samples runs with.
#[derive(Clone, Copy, Debug)]
struct Knobs {
    pre_ms: f32,
    rt: f32,
    damp: f32,
    bw: f32,
    id1: f32,
    id2: f32,
    dd1: f32,
    /// Modulation depth (samples at 29 761 Hz, the plate's own unit).
    exc: f32,
    rate: f32,
    width: f32,
    early: f32,
    lowcut: f32,
}

fn knobs(pv: &[PV; NK], j: usize) -> Knobs {
    Knobs {
        pre_ms: pv[K_PRE].at(j).clamp(0.0, 200.0),
        rt: pv[K_DECAY].at(j).clamp(0.1, 30.0),
        damp: pv[K_DAMP].at(j).clamp(0.0, 0.95),
        bw: pv[K_BW].at(j).clamp(0.05, 1.0),
        id1: pv[K_ID1].at(j).clamp(0.0, 0.95),
        id2: pv[K_ID2].at(j).clamp(0.0, 0.95),
        dd1: pv[K_DD1].at(j).clamp(0.0, 0.95),
        exc: pv[K_EXC].at(j).clamp(0.0, 32.0),
        rate: pv[K_RATE].at(j).clamp(0.01, 10.0),
        width: pv[K_WIDTH].at(j).clamp(0.0, 1.0),
        early: pv[K_EARLY].at(j).clamp(0.0, 1.0),
        lowcut: pv[K_LOWCUT].at(j).clamp(10.0, 2000.0),
    }
}

/// Bandwidth knob (0.05 … 1) → the input's corner (Hz): 200 Hz · 100^b (1 → 20 kHz).
fn bw_hz(b: f32) -> f64 {
    200.0 * 100f64.powf(b as f64)
}

// ---------------------------------------------------------------------------
// Hall, Room, Chamber, Cathedral: early reflections + a 16-line FDN
// ---------------------------------------------------------------------------

const NL: usize = 16;

/// A type's room: its late lines' shortest and longest delay (ms at Size 1), the shoebox
/// (m) its early reflections come from, the longest early reflection kept (ms), the corner of
/// the lines' high shelf (Hz: above it Damping shortens the decay).
struct RoomType {
    d_min: f64,
    d_max: f64,
    dims: [f64; 3],
    er_max: f64,
    shelf: f64,
}

const FDN_TYPES: [RoomType; 4] = [
    RoomType { d_min: 26.0, d_max: 83.0, dims: [36.0, 24.0, 15.0], er_max: 95.0, shelf: 4500.0 },
    RoomType { d_min: 9.0, d_max: 31.0, dims: [7.0, 5.2, 3.1], er_max: 40.0, shelf: 6000.0 },
    RoomType { d_min: 13.0, d_max: 43.0, dims: [9.5, 6.3, 4.4], er_max: 55.0, shelf: 7000.0 },
    RoomType { d_min: 43.0, d_max: 137.0, dims: [62.0, 26.0, 28.0], er_max: 140.0, shelf: 3500.0 },
];

/// Hadamard row `r`'s sign at `i`: (−1)^popcount(r & i).
#[inline(always)]
fn had(r: usize, i: usize) -> f32 {
    if (r & i).count_ones().is_multiple_of(2) {
        1.0
    } else {
        -1.0
    }
}

/// In place, the 16-point fast Walsh–Hadamard transform scaled to be orthonormal (½·½).
#[inline(always)]
fn fwht16(v: &mut [f32; NL]) {
    let mut h = 1;
    while h < NL {
        let mut i = 0;
        while i < NL {
            for j in i..i + h {
                let (a, b) = (v[j], v[j + h]);
                v[j] = a + b;
                v[j + h] = a - b;
            }
            i += 2 * h;
        }
        h *= 2;
    }
    for x in v.iter_mut() {
        *x *= 0.25;
    }
}

/// The early reflections of a shoebox room (`dims`, m) for a source and two listening points:
/// per side the (delay in samples, gain) of each image source up to `max_ms` (the direct sound
/// left out: this is the wet sound), gains 1/distance times 0.85 per reflection, the first 40
/// kept, their energy normalised to 1.
fn early_taps(dims: [f64; 3], size: f64, max_ms: f64, sr: f64) -> [Vec<(usize, f32)>; 2] {
    let c = 343.0;
    let d = [dims[0] * size, dims[1] * size, dims[2] * size];
    // a source a third of the way in, the listeners further back (1 m apart, side by side)
    let src = [d[0] * 0.5 + 0.7, d[1] * 0.27, d[2] * 0.42];
    let rx = [[d[0] * 0.5 - 0.5, d[1] * 0.62, d[2] * 0.36], [d[0] * 0.5 + 0.5, d[1] * 0.62, d[2] * 0.36]];
    let rmax = max_ms * 1e-3 * c;
    let mut out: [Vec<(usize, f32)>; 2] = [Vec::new(), Vec::new()];
    for (side, r) in rx.iter().enumerate() {
        let mut v: Vec<(f64, f64)> = Vec::new();
        let nmax: Vec<i64> = (0..3).map(|a| (rmax / (2.0 * d[a])).ceil() as i64 + 1).collect();
        for nx in -nmax[0]..=nmax[0] {
            for ux in 0..2 {
                let (px, kx) = if ux == 0 { (2.0 * nx as f64 * d[0] + src[0], (2 * nx).unsigned_abs()) } else { (2.0 * nx as f64 * d[0] - src[0], (2 * nx - 1).unsigned_abs()) };
                for ny in -nmax[1]..=nmax[1] {
                    for uy in 0..2 {
                        let (py, ky) = if uy == 0 { (2.0 * ny as f64 * d[1] + src[1], (2 * ny).unsigned_abs()) } else { (2.0 * ny as f64 * d[1] - src[1], (2 * ny - 1).unsigned_abs()) };
                        for nz in -nmax[2]..=nmax[2] {
                            for uz in 0..2 {
                                let (pz, kz) = if uz == 0 { (2.0 * nz as f64 * d[2] + src[2], (2 * nz).unsigned_abs()) } else { (2.0 * nz as f64 * d[2] - src[2], (2 * nz - 1).unsigned_abs()) };
                                let k = kx + ky + kz;
                                if k == 0 {
                                    continue;
                                }
                                let dist = ((px - r[0]).powi(2) + (py - r[1]).powi(2) + (pz - r[2]).powi(2)).sqrt();
                                if dist > rmax {
                                    continue;
                                }
                                v.push((dist, 0.85f64.powi(k as i32) / dist));
                            }
                        }
                    }
                }
            }
        }
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        // (at most 40 per side: the late network takes over the density; their energy 1)
        v.truncate(40);
        let e: f64 = v.iter().map(|t| t.1 * t.1).sum();
        let g0 = e.sqrt().max(1e-9);
        out[side] = v.iter().map(|&(dist, g)| (((dist / c) * sr).round() as usize, (g / g0) as f32)).collect();
    }
    out
}

/// The high shelf of a line: gain `g_lo` below `fc`, `g_hi` above (first order, bilinear).
#[derive(Clone, Copy, Default)]
struct Shelf {
    b0: f32,
    b1: f32,
    a1: f32,
    x1: f32,
    y1: f32,
}

impl Shelf {
    fn set(&mut self, g_lo: f64, g_hi: f64, fc: f64, sr: f64) {
        let r = g_hi / g_lo;
        let o = (PI * (fc / sr).min(0.45)).tan();
        self.b0 = (g_lo * (r + o) / (1.0 + o)) as f32;
        self.b1 = (g_lo * (o - r) / (1.0 + o)) as f32;
        self.a1 = ((o - 1.0) / (1.0 + o)) as f32;
    }
    #[inline(always)]
    fn run(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.b1 * self.x1 - self.a1 * self.y1;
        self.x1 = x;
        self.y1 = y;
        y
    }
}

/// The late network's level (see `Fdn::run`).
const LATE_G: f64 = 0.42;

/// Lines with a slow modulation, and their LFO rates (× Mod rate).
const MOD_LINES: [usize; 4] = [1, 6, 11, 14];
const MOD_RATES: [f64; 4] = [0.83, 0.97, 1.07, 1.21];

struct Fdn {
    sr: f64,
    ty: usize,
    lines: Vec<Line>,
    m: [usize; NL],
    shelf: [Shelf; NL],
    /// (decay, damping) the shelves are set for.
    set_for: (f32, f32),
    diff: [[Ap; 4]; 2],
    er_in: Line,
    er: [Vec<(usize, f32)>; 2],
    er_lp: [f32; 2],
    er_a: f32,
    ph: [f64; 4],
    /// The lines' outputs of the last sample, after their shelves (they feed back).
    z: [f32; NL],
}

impl Fdn {
    fn new(ty: usize, size: f64, sr: f64) -> Self {
        let rt = &FDN_TYPES[ty];
        let mut m = [0usize; NL];
        let mut used = Vec::new();
        for (i, mi) in m.iter_mut().enumerate() {
            let ms = rt.d_min * (rt.d_max / rt.d_min).powf(i as f64 / (NL - 1) as f64) * size;
            let mut p = prime_at_least((ms * 1e-3 * sr) as usize);
            while used.contains(&p) {
                p = prime_at_least(p + 1);
            }
            used.push(p);
            *mi = p;
        }
        // (room for the modulation: up to 2 × 0.6 × 32 samples at 29 761 Hz)
        let room = (2.5 * 32.0 / 29761.0 * sr) as usize + 8;
        let lines = m.iter().map(|&mi| Line::new(mi + room)).collect();
        // input diffusers: Dattorro's lengths (4.8, 3.6, 12.7, 9.3 ms), the right side a little
        // longer (the two sides not alike)
        let dl = |ms: f64, k: f64| Ap::new(((ms * k * size.sqrt()) * 1e-3 * sr) as usize);
        let diff = [
            [dl(4.771, 1.0), dl(3.595, 1.0), dl(12.735, 1.0), dl(9.307, 1.0)],
            [dl(4.771, 1.093), dl(3.595, 1.131), dl(12.735, 1.071), dl(9.307, 1.117)],
        ];
        let er = early_taps(rt.dims, size, rt.er_max, sr);
        let er_len = er.iter().flatten().map(|t| t.0).max().unwrap_or(0) + 2;
        Fdn {
            sr,
            ty,
            lines,
            m,
            shelf: [Shelf::default(); NL],
            set_for: (f32::NAN, f32::NAN),
            diff,
            er_in: Line::new(er_len),
            er,
            er_lp: [0.0; 2],
            er_a: (1.0 - (-2.0 * PI * 6500.0 / sr).exp()) as f32,
            ph: [0.0, 0.25, 0.5, 0.75],
            z: [0.0; NL],
        }
    }

    fn set_decay(&mut self, rt: f32, damp: f32) {
        if self.set_for == (rt, damp) {
            return;
        }
        self.set_for = (rt, damp);
        let rt_hi = rt as f64 * (1.0 - damp as f64).max(0.05);
        let fc = FDN_TYPES[self.ty].shelf;
        for i in 0..NL {
            let t = self.m[i] as f64 / self.sr;
            let g_lo = 10f64.powf(-3.0 * t / rt as f64);
            let g_hi = 10f64.powf(-3.0 * t / rt_hi);
            self.shelf[i].set(g_lo, g_hi, fc, self.sr);
        }
    }

    fn run(&mut self, xl: &[f32], xr: &[f32], yl: &mut [f32], yr: &mut [f32], k: &Knobs) {
        self.set_decay(k.rt, k.damp);
        let depth = k.exc as f64 / 29761.0 * self.sr * 0.6;
        let dph: [f64; 4] = std::array::from_fn(|q| MOD_RATES[q] * k.rate as f64 / self.sr);
        // (the late network's level: a line's energy for a decay time grows as the line is
        // shorter (more passes a second): scaled by √(mean length / 50 ms), so every room gives a
        // 2 s tail the same level — `levels_are_alike`)
        let mean = self.m.iter().sum::<usize>() as f64 / NL as f64 / self.sr;
        let late_g = (LATE_G * (mean / 0.05).sqrt()) as f32;
        let er_g = k.early * 0.55;
        for i in 0..xl.len() {
            // the input through the diffusers, per side
            let mut u = [xl[i], xr[i]];
            for (s, us) in u.iter_mut().enumerate() {
                let gs = [k.id1, k.id1, k.id2, k.id2];
                for (ap, &g) in self.diff[s].iter_mut().zip(&gs) {
                    *us = ap.run(*us, g);
                }
            }
            // the lines' outputs (four drifting), through their shelves
            let mut y = [0.0f32; NL];
            for q in 0..NL {
                y[q] = self.lines[q].at(self.m[q] - 1);
            }
            for (q, &li) in MOD_LINES.iter().enumerate() {
                let s = (2.0 * PI * self.ph[q]).sin();
                y[li] = self.lines[li].frac((self.m[li] as f64 - 1.0 + depth * (1.0 + s)) as f32);
                self.ph[q] += dph[q];
                if self.ph[q] >= 1.0 {
                    self.ph[q] -= 1.0;
                }
            }
            for q in 0..NL {
                self.z[q] = self.shelf[q].run(y[q]);
            }
            // the outputs: two orthogonal sums of the lines (left, right not alike)
            let (mut ol, mut or) = (0.0f32, 0.0f32);
            for q in 0..NL {
                ol += had(1, q) * self.z[q];
                or += had(2, q) * self.z[q];
            }
            // the feedback through the orthogonal matrix, the input added (left into the even
            // lines, right into the odd, signs alternating)
            let mut f = self.z;
            fwht16(&mut f);
            for q in 0..NL {
                let inj = if q % 2 == 0 { u[0] } else { u[1] };
                self.lines[q].push(f[q] + had(5, q) * inj);
            }
            // early reflections of the mid input
            self.er_in.push(0.5 * (xl[i] + xr[i]));
            let mut e = [0.0f32; 2];
            for s in 0..2 {
                let mut a = 0.0;
                for &(d, g) in &self.er[s] {
                    a += g * self.er_in.at(d);
                }
                self.er_lp[s] += self.er_a * (a - self.er_lp[s]);
                e[s] = self.er_lp[s];
            }
            yl[i] = late_g * ol * 0.25 + er_g * e[0];
            yr[i] = late_g * or * 0.25 + er_g * e[1];
        }
    }
}

// ---------------------------------------------------------------------------
// Plate: Dattorro
// ---------------------------------------------------------------------------

const DAT_FS: f64 = 29761.0;
const DAT_IN: [f64; 4] = [142.0, 107.0, 379.0, 277.0];
/// Tank halves: modulated all-pass, delay, all-pass, delay (samples at 29 761 Hz).
const DAT_TANK: [[f64; 4]; 2] = [[672.0, 4453.0, 1800.0, 3720.0], [908.0, 4217.0, 2656.0, 3163.0]];
/// The whole figure-eight's length (samples at 29 761 Hz): the decay is applied four times
/// around it (twice in each half).
const DAT_LOOP: f64 = 672.0 + 4453.0 + 1800.0 + 3720.0 + 908.0 + 4217.0 + 2656.0 + 3163.0;
/// Output taps (Table 2): (half, element — 1 = first delay, 2 = all-pass 2's line, 3 = second
/// delay —, age at 29 761 Hz, sign).
const TAPS: [[(usize, usize, f64, f32); 7]; 2] = [
    [(1, 1, 266.0, 1.0), (1, 1, 2974.0, 1.0), (1, 2, 1913.0, -1.0), (1, 3, 1996.0, 1.0), (0, 1, 1990.0, -1.0), (0, 2, 187.0, -1.0), (0, 3, 1066.0, -1.0)],
    [(0, 1, 353.0, 1.0), (0, 1, 3627.0, 1.0), (0, 2, 1228.0, -1.0), (0, 3, 2673.0, 1.0), (1, 1, 2111.0, -1.0), (1, 2, 335.0, -1.0), (1, 3, 121.0, -1.0)],
];

#[derive(Clone)]
struct Half {
    m: Line,
    md: f64,
    ip: f32,
    d1: Line,
    l1: usize,
    damp: f32,
    a2: Ap,
    d2: Line,
    l2: usize,
}

struct Plate {
    sr: f64,
    size: f64,
    bwst: f32,
    inp: [Ap; 4],
    h: [Half; 2],
    last: [f32; 2],
    taps: [[(usize, usize, f32); 7]; 2],
    ph: f64,
}

impl Plate {
    fn new(sr: f64, size: f64) -> Self {
        let k = sr / DAT_FS * size;
        let s = |x: f64| ((x * k).round() as usize).max(1);
        let exc_max = 32.0 * sr / DAT_FS;
        let half = |t: [f64; 4]| Half {
            m: Line::new((t[0] * k + exc_max) as usize + 8),
            md: t[0] * k,
            ip: 0.0,
            d1: Line::new(s(t[1]) + 2),
            l1: s(t[1]),
            damp: 0.0,
            a2: Ap::new(s(t[2])),
            d2: Line::new(s(t[3]) + 2),
            l2: s(t[3]),
        };
        let mut taps = [[(0usize, 0usize, 0.0f32); 7]; 2];
        for (o, row) in TAPS.iter().enumerate() {
            for (j, &(hf, el, age, sg)) in row.iter().enumerate() {
                taps[o][j] = (hf * 3 + el - 1, s(age), sg);
            }
        }
        Plate {
            sr,
            size,
            bwst: 0.0,
            inp: [Ap::new(s(DAT_IN[0])), Ap::new(s(DAT_IN[1])), Ap::new(s(DAT_IN[2])), Ap::new(s(DAT_IN[3]))],
            h: [half(DAT_TANK[0]), half(DAT_TANK[1])],
            last: [0.0; 2],
            taps,
            ph: 0.0,
        }
    }

    fn run(&mut self, xl: &[f32], xr: &[f32], yl: &mut [f32], yr: &mut [f32], k: &Knobs) {
        // the decay coefficient for the decay time: four times around the figure eight
        let t_loop = DAT_LOOP / DAT_FS * self.size;
        let decay = (-6.907_755 * t_loop / (4.0 * k.rt as f64)).exp().min(0.9995) as f32;
        // (Dattorro: decay diffusion 2 follows the decay)
        let dd2 = (decay + 0.15).clamp(0.25, 0.5);
        // damping: the paper's one-pole in each half, its corner kept at any rate (the knob's
        // 0 … 0.95 is the paper's 0 … 0.57)
        let d29 = (0.6 * k.damp as f64).clamp(0.0, 0.999);
        let damp = d29.powf(DAT_FS / self.sr) as f32;
        let bw = (1.0 - (-2.0 * PI * bw_hz(k.bw) / self.sr).exp()) as f32;
        let exc = k.exc as f64 * self.sr / DAT_FS;
        let dph = k.rate as f64 / self.sr;
        for i in 0..xl.len() {
            let x = 0.5 * (xl[i] + xr[i]);
            self.bwst += bw * (x - self.bwst);
            let mut v = self.bwst;
            v = self.inp[0].run(v, k.id1);
            v = self.inp[1].run(v, k.id1);
            v = self.inp[2].run(v, k.id2);
            v = self.inp[3].run(v, k.id2);
            let (s, c) = (2.0 * PI * self.ph).sin_cos();
            self.ph += dph;
            if self.ph >= 1.0 {
                self.ph -= 1.0;
            }
            let m = [(s * exc) as f32, (c * exc) as f32];
            let last = self.last;
            for (hi, h) in self.h.iter_mut().enumerate() {
                let x = v + decay * last[1 - hi];
                // the modulated all-pass (decay diffusion 1, negative), its delay read with
                // all-pass interpolation (Dattorro: no time-varying low-pass)
                let g = -k.dd1;
                let dly = (h.md + m[hi] as f64).max(1.0);
                let di = dly.floor();
                let fr = (dly - di) as f32;
                let di = di as usize;
                let eta = (1.0 - fr) / (1.0 + fr);
                let a = h.m.at(di - 1);
                let b = h.m.at(di);
                let z = eta * (a - h.ip) + b;
                h.ip = z;
                let vv = x - g * z;
                h.m.push(vv);
                let y = z + g * vv;
                h.d1.push(y);
                let t = h.d1.at(h.l1 - 1);
                h.damp += (1.0 - damp) * (t - h.damp);
                let u = h.a2.run(decay * h.damp, dd2);
                h.d2.push(u);
                self.last[hi] = h.d2.at(h.l2 - 1);
            }
            let rings: [&Line; 6] = [&self.h[0].d1, &self.h[0].a2.l, &self.h[0].d2, &self.h[1].d1, &self.h[1].a2.l, &self.h[1].d2];
            let mut o = [0.0f32; 2];
            for (c, oc) in o.iter_mut().enumerate() {
                let mut acc = 0.0;
                for &(ri, age, sg) in &self.taps[c] {
                    acc += sg * rings[ri].at(age);
                }
                *oc = 0.6 * acc;
            }
            // (level: as the hall's — `levels_are_alike`)
            yl[i] = 0.62 * o[0];
            yr[i] = 0.62 * o[1];
        }
    }
}

// ---------------------------------------------------------------------------
// Spring
// ---------------------------------------------------------------------------

/// Spring transit times (s): Accutronics type 9 (three springs), type 4 (two).
const SPRINGS3: [f64; 3] = [0.033, 0.037, 0.041];
const SPRINGS2: [f64; 2] = [0.033, 0.041];
/// The transition frequency (Hz): below it the spring's waves disperse (low notes slower).
const SPRING_FC: f64 = 4400.0;
/// Stretched all-pass sections per way and their coefficient (negative: the delay is longest
/// at low frequencies).
const SPRING_M: usize = 40;
const SPRING_A: f32 = -0.6;

/// One way along a spring: a bulk delay (jittered), the dispersion (`SPRING_M` stretched
/// all-passes, z⁻ᴷ each), the loss (a gain and a one-pole low-pass).
struct Way {
    line: Line,
    bulk: f64,
    k: usize,
    st: Vec<f32>,
    idx: usize,
    lp: f32,
    jit: f32,
    rng: Rng,
}

impl Way {
    fn new(transit: f64, size: f64, sr: f64, seed: u64) -> Self {
        let k = ((sr / (2.0 * SPRING_FC)).round() as usize).max(1);
        // the cascade's group delay at 1 kHz: the transit time is the 1 kHz one
        let a = SPRING_A as f64;
        let w = 2.0 * PI * 1000.0 / sr;
        let tau = k as f64 * (1.0 - a * a) / (1.0 + 2.0 * a * (k as f64 * w).cos() + a * a) * SPRING_M as f64;
        let bulk = (transit * size * sr - tau).max(4.0);
        Way { line: Line::new(bulk as usize + 16), bulk, k, st: vec![0.0; SPRING_M * k], idx: 0, lp: 0.0, jit: 0.0, rng: Rng(seed) }
    }
    /// This sample's output (from what went in before), the dispersion and loss applied.
    #[inline(always)]
    fn out(&mut self, g: f32, lp_a: f32, jit_amp: f32) -> f32 {
        // the jitter: low-passed noise (a few Hz) moving the delay by about a sample
        self.jit += 0.0005 * (self.rng.uni() as f32 - self.jit);
        let mut x = self.line.frac((self.bulk + (jit_amp * self.jit * 40.0) as f64) as f32);
        self.idx += 1;
        if self.idx == self.k {
            self.idx = 0;
        }
        let a = SPRING_A;
        let mut p = self.idx;
        for _ in 0..SPRING_M {
            let z = self.st[p];
            let v = x - a * z;
            self.st[p] = v;
            x = z + a * v;
            p += self.k;
        }
        self.lp += lp_a * (x - self.lp);
        g * self.lp
    }
}

struct SpringTank {
    sr: f64,
    ways: Vec<(Way, Way)>,
    transit: Vec<f64>,
    size: f64,
    hp_in: Bq,
    out_f: Vec<[Bq; 3]>,
}

impl SpringTank {
    fn new(three: bool, size: f64, sr: f64) -> Self {
        let tr: Vec<f64> = if three { SPRINGS3.to_vec() } else { SPRINGS2.to_vec() };
        let ways = tr.iter().enumerate().map(|(i, &t)| (Way::new(t, size, sr, 0x5EED_0001 + 77 * i as u64), Way::new(t, size, sr, 0x5EED_9001 + 131 * i as u64))).collect();
        let out_f = tr.iter().map(|_| [Bq::pass(SPRING_FC * 0.95, BW4_Q[0], sr, false), Bq::pass(SPRING_FC * 0.95, BW4_Q[1], sr, false), Bq::pass(100.0, std::f64::consts::FRAC_1_SQRT_2, sr, true)]).collect();
        SpringTank { sr, ways, transit: tr, size, hp_in: Bq::pass(150.0, std::f64::consts::FRAC_1_SQRT_2, sr, true), out_f }
    }

    fn run(&mut self, xl: &[f32], xr: &[f32], yl: &mut [f32], yr: &mut [f32], k: &Knobs) {
        // each way's loss for the decay time (a way is one transit), its low-pass for Damping
        let gs: Vec<f32> = self.transit.iter().map(|&t| 10f64.powf(-3.0 * t * self.size / k.rt as f64) as f32).collect();
        let fc = 600.0 + 9000.0 * (1.0 - k.damp as f64).powi(2);
        let lp_a = (1.0 - (-2.0 * PI * fc / self.sr).exp()) as f32;
        let jit = (self.sr / 48000.0) as f32;
        let ns = self.ways.len();
        for i in 0..xl.len() {
            let x = self.hp_in.run(0.5 * (xl[i] + xr[i]));
            let mut s = [0.0f32; 3];
            for q in 0..ns {
                let (f, b) = &mut self.ways[q];
                // the forward wave arriving at the output transducer, the backward wave at the
                // input end (both from earlier samples); each reflects into the other way
                let fo = f.out(gs[q], lp_a, jit);
                let bo = b.out(gs[q], lp_a, jit);
                f.line.push(x + bo);
                b.line.push(fo);
                let [l1, l2, h] = &mut self.out_f[q];
                s[q] = h.run(l2.run(l1.run(fo)));
            }
            // (level: as the hall's — `levels_are_alike`)
            let g = 0.95f32;
            if ns == 3 {
                yl[i] = g * (s[0] + 0.6 * s[2]);
                yr[i] = g * (s[1] + 0.6 * s[2]);
            } else {
                yl[i] = g * 1.15 * s[0];
                yr[i] = g * 1.15 * s[1];
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Convolution
// ---------------------------------------------------------------------------

/// Partition sizes: a direct head of `B1` taps, `B1`-sample blocks up to `T1`, then `B2`-sample
/// blocks (T1 ≥ B2: each stage's block is in before its first tap is due — no latency).
const B1: usize = 256;
const T1: usize = 8192;
const B2: usize = 4096;
const ACC: usize = 4 * B2;

/// An impulse response ready to convolve: left in the real part, right in the imaginary (one
/// complex convolution of the mono input gives both sides).
pub(crate) struct IrSpec {
    /// The head, reversed (oldest input first).
    head_l: Vec<f32>,
    head_r: Vec<f32>,
    /// Stage 1: spectra (2·B1 points) of the taps B1 … T1 in blocks of B1, scaled 1/(2·B1).
    g1: Vec<Vec<C>>,
    /// Stage 2: spectra (2·B2) of the taps T1 … in blocks of B2, scaled 1/(2·B2).
    g2: Vec<Vec<C>>,
}

fn plans() -> &'static (Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>) {
    static P: OnceLock<(Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>)> = OnceLock::new();
    P.get_or_init(|| {
        let mut pl = FftPlanner::new();
        (pl.plan_fft_forward(2 * B1), pl.plan_fft_inverse(2 * B1), pl.plan_fft_forward(2 * B2), pl.plan_fft_inverse(2 * B2))
    })
}

impl IrSpec {
    pub(crate) fn new(l: &[f32], r: &[f32]) -> Self {
        let len = l.len().max(r.len());
        let at = |v: &[f32], i: usize| v.get(i).copied().unwrap_or(0.0);
        let head_l = (0..B1).rev().map(|i| at(l, i)).collect();
        let head_r = (0..B1).rev().map(|i| at(r, i)).collect();
        let (f1, _, f2, _) = plans();
        let part = |b: usize, start: usize, end: usize, f: &Arc<dyn Fft<f32>>| -> Vec<Vec<C>> {
            let mut v = Vec::new();
            let mut s = start;
            while s < end.min(len.max(start)) {
                let mut buf = vec![C::new(0.0, 0.0); 2 * b];
                for j in 0..b {
                    buf[j] = C::new(at(l, s + j), at(r, s + j));
                }
                f.process(&mut buf);
                let sc = 1.0 / (2 * b) as f32;
                for x in &mut buf {
                    *x *= sc;
                }
                v.push(buf);
                s += b;
            }
            v
        };
        let g1 = part(B1, B1, T1.min(len), f1);
        let g2 = if len > T1 { part(B2, T1, len, f2) } else { Vec::new() };
        IrSpec { head_l, head_r, g1, g2 }
    }
}

struct Conv {
    ir: Option<Arc<IrSpec>>,
    /// The last B1 inputs twice over (a window of B1 always in one piece).
    hist: Vec<f32>,
    hw: usize,
    /// Stage inputs: the last two blocks (the window an overlap-save block needs).
    in1: Vec<f32>,
    in2: Vec<f32>,
    fdl1: Vec<Vec<C>>,
    fdl2: Vec<Vec<C>>,
    p1: usize,
    p2: usize,
    acc: Vec<C>,
    t: usize,
    buf1: Vec<C>,
    buf2: Vec<C>,
    y1: Vec<C>,
    y2: Vec<C>,
}

impl Conv {
    fn new() -> Self {
        Conv {
            ir: None,
            hist: vec![0.0; 2 * B1],
            hw: 0,
            in1: vec![0.0; 2 * B1],
            in2: vec![0.0; 2 * B2],
            fdl1: Vec::new(),
            fdl2: Vec::new(),
            p1: 0,
            p2: 0,
            acc: vec![C::new(0.0, 0.0); ACC],
            t: 0,
            buf1: vec![C::new(0.0, 0.0); 2 * B1],
            buf2: vec![C::new(0.0, 0.0); 2 * B2],
            y1: vec![C::new(0.0, 0.0); 2 * B1],
            y2: vec![C::new(0.0, 0.0); 2 * B2],
        }
    }

    fn take_ir(&mut self, ir: Arc<IrSpec>) {
        self.fdl1 = vec![vec![C::new(0.0, 0.0); 2 * B1]; ir.g1.len().max(1)];
        self.fdl2 = vec![vec![C::new(0.0, 0.0); 2 * B2]; ir.g2.len().max(1)];
        self.ir = Some(ir);
    }

    /// One overlap-save block of a stage: `inp` (2b samples, the last two blocks), into the
    /// accumulator from absolute time `at`.
    #[allow(clippy::too_many_arguments)]
    fn stage(inp: &[f32], fdl: &mut [Vec<C>], p: &mut usize, g: &[Vec<C>], fwd: &Arc<dyn Fft<f32>>, inv: &Arc<dyn Fft<f32>>, buf: &mut [C], y: &mut [C], acc: &mut [C], at: usize) {
        if g.is_empty() {
            return;
        }
        let n = inp.len();
        let b = n / 2;
        for (o, &x) in buf.iter_mut().zip(inp) {
            *o = C::new(x, 0.0);
        }
        fwd.process(buf);
        // the frequency-domain delay line: the newest spectrum at `p`
        *p = if *p == 0 { fdl.len() - 1 } else { *p - 1 };
        fdl[*p].copy_from_slice(buf);
        for v in y.iter_mut() {
            *v = C::new(0.0, 0.0);
        }
        let np = fdl.len();
        for (k, gk) in g.iter().enumerate() {
            let x = &fdl[(*p + k) % np];
            for ((yo, &gv), &xv) in y.iter_mut().zip(gk.iter()).zip(x.iter()) {
                *yo += gv * xv;
            }
        }
        inv.process(y);
        let la = acc.len();
        for j in 0..b {
            let i = (at + j) % la;
            acc[i] += y[b + j];
        }
    }

    fn run(&mut self, xl: &[f32], xr: &[f32], yl: &mut [f32], yr: &mut [f32]) {
        let Some(ir) = self.ir.clone() else {
            yl.fill(0.0);
            yr.fill(0.0);
            return;
        };
        let (f1, i1, f2, i2) = plans();
        for i in 0..xl.len() {
            let x = 0.5 * (xl[i] + xr[i]);
            // the head, direct
            self.hist[self.hw] = x;
            self.hist[self.hw + B1] = x;
            self.hw += 1;
            if self.hw == B1 {
                self.hw = 0;
            }
            let win = &self.hist[self.hw..self.hw + B1];
            let (mut a, mut b) = (0.0f32, 0.0f32);
            for ((&w, &hl), &hr) in win.iter().zip(&ir.head_l).zip(&ir.head_r) {
                a += w * hl;
                b += w * hr;
            }
            let ai = self.t % ACC;
            let o = self.acc[ai];
            self.acc[ai] = C::new(0.0, 0.0);
            yl[i] = a + o.re;
            yr[i] = b + o.im;
            // the stages' inputs; a full block runs its stage
            let j1 = self.t % B1;
            self.in1[B1 + j1] = x;
            let j2 = self.t % B2;
            self.in2[B2 + j2] = x;
            self.t += 1;
            if j1 == B1 - 1 {
                // block [t − B1, t): its taps from B1 on are due from t on
                Conv::stage(&self.in1, &mut self.fdl1, &mut self.p1, &ir.g1, f1, i1, &mut self.buf1, &mut self.y1, &mut self.acc, self.t);
                self.in1.copy_within(B1.., 0);
            }
            if j2 == B2 - 1 {
                // block [t − B2, t): its taps from T1 on are due from t − B2 + T1 on
                Conv::stage(&self.in2, &mut self.fdl2, &mut self.p2, &ir.g2, f2, i2, &mut self.buf2, &mut self.y2, &mut self.acc, self.t - B2 + T1);
                self.in2.copy_within(B2.., 0);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Impulse responses: the room model, files, the cache
// ---------------------------------------------------------------------------

/// A room of the model: size (m), the source and the two listening points (m), the
/// reverberation time in the octave bands 125 Hz … 8 kHz (s).
struct Room {
    dims: [f64; 3],
    src: [f64; 3],
    rx: [[f64; 3]; 2],
    rt: [f64; 7],
}

const ROOMS: [Room; 5] = [
    // a shoebox concert hall (Vienna-like proportions)
    Room { dims: [42.0, 26.0, 17.0], src: [21.5, 6.0, 1.6], rx: [[20.6, 21.0, 1.3], [21.4, 21.0, 1.3]], rt: [2.5, 2.35, 2.15, 2.0, 1.85, 1.55, 1.1] },
    // a stone church
    Room { dims: [55.0, 22.0, 20.0], src: [27.5, 4.0, 1.6], rx: [[26.9, 31.0, 1.6], [28.1, 31.0, 1.6]], rt: [4.8, 4.9, 4.7, 4.4, 3.8, 3.0, 2.0] },
    // a studio's live room
    Room { dims: [11.0, 8.0, 4.5], src: [4.0, 3.0, 1.2], rx: [[6.8, 5.2, 1.6], [7.4, 5.2, 1.6]], rt: [0.9, 0.85, 0.8, 0.8, 0.75, 0.7, 0.55] },
    // a small furnished room (the listening points a head's width apart)
    Room { dims: [5.2, 4.1, 2.7], src: [1.5, 1.2, 1.2], rx: [[3.41, 2.6, 1.3], [3.59, 2.6, 1.3]], rt: [0.55, 0.5, 0.45, 0.42, 0.4, 0.38, 0.32] },
    // a concrete echo chamber
    Room { dims: [9.0, 6.0, 4.0], src: [2.0, 1.5, 1.0], rx: [[6.1, 4.5, 2.5], [6.9, 4.5, 2.5]], rt: [2.2, 2.4, 2.5, 2.4, 2.2, 1.9, 1.4] },
];

/// Air absorption (intensity, per metre) in the octave bands 125 Hz … 8 kHz (20 °C, 50 %).
const AIR_M: [f64; 7] = [0.0001, 0.0002, 0.0005, 0.0010, 0.0020, 0.0055, 0.0190];

/// A band value at frequency `f` (Hz): interpolated over log frequency between the octave
/// bands' centres (125 · 2^b), held beyond them.
fn band_at(v: &[f64; 7], f: f64) -> f64 {
    let x = (f.max(1.0) / 125.0).log2();
    if x <= 0.0 {
        return v[0];
    }
    if x >= 6.0 {
        return v[6];
    }
    let i = x.floor() as usize;
    let t = x - i as f64;
    v[i] * (1.0 - t) + v[i + 1] * t
}

/// The impulse response (left, right) of a room of the model at rate `sr`: the early part from
/// its image sources (each reflection's spectrum: the walls' reflection factor per frequency to
/// the power of its reflections, the air's loss over its path, 1/distance), then from the
/// mixing time a diffuse tail — noise whose energy decays at each frequency with the room's
/// reverberation time, at the level the statistical theory gives for the room (energy density
/// 4πc/V at the start of the decay) — so the two parts meet. The direct sound is left out.
pub(crate) fn room_ir(room_i: usize, sr: f64) -> (Vec<f32>, Vec<f32>, f64) {
    let room = &ROOMS[room_i];
    let c = 343.0;
    let [lx, ly, lz] = room.dims;
    let v = lx * ly * lz;
    let s_area = 2.0 * (lx * ly + lx * lz + ly * lz);
    // the walls' reflection factor (amplitude) per band, from Eyring's formula inverted for the
    // band's reverberation time (the air's own absorption taken out)
    let mut beta = [0.0f64; 7];
    for b in 0..7 {
        let a = 1.0 - (-(0.161 * v / room.rt[b] - 4.0 * AIR_M[b] * v) / s_area).exp();
        beta[b] = (1.0 - a.clamp(0.005, 0.99)).sqrt();
    }
    let rt_max = room.rt.iter().cloned().fold(0.0, f64::max);
    let rt_mid = 0.5 * (room.rt[2] + room.rt[3]);
    let len = ((1.4 * rt_max).min(8.0) * sr) as usize;
    let t_mix = (v.sqrt() * 1e-3).clamp(0.02, 0.12);
    let fade = 0.02;
    let t_img = t_mix + fade;
    // ---- early part, built in the frequency domain (exact delays, smooth spectra)
    let ne = ((t_img + 0.05) * sr) as usize;
    let nfe = ne.next_power_of_two() * 2;
    let mut early = [vec![C::new(0.0, 0.0); nfe], vec![C::new(0.0, 0.0); nfe]];
    let nbin = nfe / 2 + 1;
    // per bin: ln β(f), the air's coefficient
    let lnb: Vec<f64> = (0..nbin).map(|k| band_at(&beta, k as f64 * sr / nfe as f64).ln()).collect();
    let air: Vec<f64> = (0..nbin).map(|k| band_at(&AIR_M, k as f64 * sr / nfe as f64)).collect();
    let rmax = t_img * c;
    for (side, r) in room.rx.iter().enumerate() {
        let nmax: Vec<i64> = (0..3).map(|a| (rmax / (2.0 * room.dims[a])).ceil() as i64 + 1).collect();
        let axis = |n: i64, u: i64, a: usize| -> (f64, u64) {
            let l = room.dims[a];
            if u == 0 {
                (2.0 * n as f64 * l + room.src[a], (2 * n).unsigned_abs())
            } else {
                (2.0 * n as f64 * l - room.src[a], (2 * n - 1).unsigned_abs())
            }
        };
        let spec = &mut early[side];
        for nx in -nmax[0]..=nmax[0] {
            for ux in 0..2 {
                let (px, kx) = axis(nx, ux, 0);
                for ny in -nmax[1]..=nmax[1] {
                    for uy in 0..2 {
                        let (py, ky) = axis(ny, uy, 1);
                        for nz in -nmax[2]..=nmax[2] {
                            for uz in 0..2 {
                                let (pz, kz) = axis(nz, uz, 2);
                                let k = kx + ky + kz;
                                if k == 0 {
                                    continue;
                                }
                                let d = ((px - r[0]).powi(2) + (py - r[1]).powi(2) + (pz - r[2]).powi(2)).sqrt();
                                if d > rmax {
                                    continue;
                                }
                                let t = d / c;
                                // a reflection: amplitude per bin, delay as a phase ramp
                                let w0 = -2.0 * PI * t * sr / nfe as f64;
                                for (bin, sv) in spec.iter_mut().take(nbin).enumerate() {
                                    let a = (k as f64 * lnb[bin] - 0.5 * air[bin] * d).exp() / d;
                                    let (sn, cs) = (w0 * bin as f64).sin_cos();
                                    *sv += C::new((a * cs) as f32, (a * sn) as f32);
                                }
                            }
                        }
                    }
                }
            }
        }
        // the other half of the spectrum: the conjugate (a real response)
        for bin in 1..nfe / 2 {
            spec[nfe - bin] = spec[bin].conj();
        }
    }
    let mut pl = FftPlanner::<f32>::new();
    let inv_e = pl.plan_fft_inverse(nfe);
    let mut out = [vec![0.0f32; len], vec![0.0f32; len]];
    let i_mix = (t_mix * sr) as usize;
    let i_end = (t_img * sr) as usize;
    for side in 0..2 {
        inv_e.process(&mut early[side]);
        for i in 0..i_end.min(len) {
            // (unscaled inverse FFT: ÷ N; the image sources' amplitudes are pressures at 1 m = 1)
            let mut v = early[side][i].re / nfe as f32;
            if i >= i_mix {
                v *= 1.0 - (i - i_mix) as f32 / (i_end - i_mix).max(1) as f32;
            }
            out[side][i] = v;
        }
    }
    // ---- the diffuse tail: shaped noise, frame by frame (Hann windows, a quarter overlap)
    let nf = 1024usize;
    let hop = nf / 4;
    let fwd = pl.plan_fft_forward(nf);
    let inv = pl.plan_fft_inverse(nf);
    let win: Vec<f32> = (0..nf).map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / nf as f64).cos()) as f32).collect();
    // energy per second at the start of the decay (statistical theory), per sample ÷ sr; white
    // noise windowed twice (analysis, synthesis Hann) and overlapped four times has
    // 4 · mean(hann⁴) = 4 · 35/128 of its variance: ÷ that
    let e0 = 4.0 * PI * c / v / sr;
    let ola = 35.0 / 128.0 * 4.0;
    let mut rng = Rng(0xC0FF_EE00 + room_i as u64 * 7919);
    let nbin_t = nf / 2 + 1;
    let rt_bin: Vec<f64> = (0..nbin_t).map(|k| band_at(&room.rt, k as f64 * sr / nf as f64)).collect();
    for side in 0..2 {
        let mut frame = vec![C::new(0.0, 0.0); nf];
        let mut pos = i_mix.saturating_sub(nf / 2);
        while pos < len {
            for (i, v) in frame.iter_mut().enumerate() {
                *v = C::new(rng.gauss() as f32 * win[i], 0.0);
            }
            fwd.process(&mut frame);
            let tc = (pos + nf / 2) as f64 / sr;
            for (k, rtk) in rt_bin.iter().enumerate() {
                // energy decay 10^(−6 t / T): amplitude 10^(−3 t / T)
                let a = (e0 / ola).sqrt() * 10f64.powf(-3.0 * tc / rtk) / nf as f64;
                frame[k] *= a as f32;
                if k > 0 && k < nf / 2 {
                    frame[nf - k] *= a as f32;
                }
            }
            inv.process(&mut frame);
            for i in 0..nf {
                let j = pos + i;
                if j >= len {
                    break;
                }
                let mut v = frame[i].re * win[i];
                // (fading in over the early part's fade-out)
                if j < i_mix {
                    v = 0.0;
                } else if j < i_end {
                    v *= (j - i_mix) as f32 / (i_end - i_mix).max(1) as f32;
                }
                out[side][j] += v;
            }
            pos += hop;
        }
    }
    let [l, r] = out;
    (l, r, rt_mid)
}

/// Energy normalisation of an impulse response: 0.33 × decay time / 2 s (after the module's
/// low cut and bandwidth about 0.22 for a 2 s room, as the other types: a steady noise's wet
/// level about half the dry level, longer rooms louder, as rooms are).
fn normalise(l: &mut [f32], r: &mut [f32], rt: f64) {
    let e: f64 = l.iter().chain(r.iter()).map(|&v| (v as f64) * (v as f64)).sum::<f64>() / 2.0;
    if e > 0.0 {
        let g = (0.33 * rt.max(0.2) / 2.0 / e).sqrt() as f32;
        for v in l.iter_mut().chain(r.iter_mut()) {
            *v *= g;
        }
    }
}

/// A WAV file's samples per channel and its rate (PCM 8/16/24/32-bit, float 32/64-bit,
/// WAVE_FORMAT_EXTENSIBLE).
pub(crate) fn read_wav(b: &[u8]) -> Result<(u32, Vec<Vec<f32>>), String> {
    if b.len() < 12 || &b[0..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return Err("not a WAV file".into());
    }
    let u16_at = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
    let u32_at = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
    let mut i = 12;
    let mut fmt: Option<(u16, u16, u32, u16)> = None;
    while i + 8 <= b.len() {
        let id = &b[i..i + 4];
        let sz = u32_at(i + 4) as usize;
        let body = i + 8;
        let end = (body + sz).min(b.len());
        if id == b"fmt " && sz >= 16 {
            let mut tag = u16_at(body);
            let ch = u16_at(body + 2);
            let sr = u32_at(body + 4);
            let bits = u16_at(body + 14);
            if tag == 0xFFFE && sz >= 26 {
                tag = u16_at(body + 24);
            }
            fmt = Some((tag, ch, sr, bits));
        } else if id == b"data" {
            let (tag, ch, sr, bits) = fmt.ok_or("WAV: data before fmt")?;
            let ch = ch.max(1) as usize;
            let bps = (bits as usize).div_ceil(8);
            let d = &b[body..end];
            let frames = d.len() / (bps * ch);
            let mut out = vec![Vec::with_capacity(frames); ch];
            for f in 0..frames {
                for (c, oc) in out.iter_mut().enumerate() {
                    let o = (f * ch + c) * bps;
                    let s = &d[o..o + bps];
                    let v = match (tag, bits) {
                        (1, 8) => (s[0] as f32 - 128.0) / 128.0,
                        (1, 16) => i16::from_le_bytes([s[0], s[1]]) as f32 / 32768.0,
                        (1, 24) => (i32::from_le_bytes([0, s[0], s[1], s[2]]) >> 8) as f32 / 8_388_608.0,
                        (1, 32) => i32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f32 / 2_147_483_648.0,
                        (3, 32) => f32::from_le_bytes([s[0], s[1], s[2], s[3]]),
                        (3, 64) => f64::from_le_bytes([s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]]) as f32,
                        _ => return Err(format!("WAV: format {tag} with {bits} bits is not supported")),
                    };
                    oc.push(if v.is_finite() { v } else { 0.0 });
                }
            }
            return Ok((sr, out));
        }
        i = body + sz + (sz & 1);
    }
    Err("WAV: no data".into())
}

/// `x` at rate `from` resampled to `to` (windowed sinc, 64 taps, Blackman window, the corner
/// just under the lower Nyquist).
fn resample(x: &[f32], from: f64, to: f64) -> Vec<f32> {
    if (from - to).abs() < 0.5 {
        return x.to_vec();
    }
    let ratio = to / from;
    let n = (x.len() as f64 * ratio).ceil() as usize;
    let fc = 0.97 * ratio.min(1.0);
    let half = 32i64;
    (0..n)
        .map(|k| {
            let p = k as f64 / ratio;
            let i0 = p.floor() as i64;
            let mut acc = 0.0f64;
            for j in i0 - half + 1..=i0 + half {
                if j < 0 || j >= x.len() as i64 {
                    continue;
                }
                let t = p - j as f64;
                if t.abs() >= half as f64 {
                    continue;
                }
                let s = if t.abs() < 1e-12 { 1.0 } else { (PI * fc * t).sin() / (PI * fc * t) };
                let u = PI * t / half as f64;
                let wv = 0.42 + 0.5 * u.cos() + 0.08 * (2.0 * u).cos();
                acc += x[j as usize] as f64 * fc * s * wv;
            }
            acc as f32
        })
        .collect()
}

/// An impulse response file: WAV read here, anything else through ffmpeg; at rate `sr`, its
/// silence before the onset cut (−40 dB of its peak), 10 s at most; its decay time (Schroeder's
/// backward integration).
pub(crate) fn load_ir_file(path: &str, sr: f64) -> Result<(Vec<f32>, Vec<f32>, f64), String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let (rate, chans) = match read_wav(&bytes) {
        Ok(v) => v,
        Err(_) => {
            let ff = crate::source::ffmpeg_path();
            let mut cmd = std::process::Command::new(&ff);
            cmd.args(["-hide_banner", "-loglevel", "error", "-nostdin", "-i"]).arg(path).args(["-ac", "2", "-ar", "48000", "-f", "f32le", "pipe:1"]);
            #[cfg(windows)]
            {
                use std::os::windows::process::CommandExt;
                cmd.creation_flags(0x0800_0000);
            }
            let o = cmd.output().map_err(|e| format!("ffmpeg: {e}"))?;
            if !o.status.success() || o.stdout.len() < 8 {
                return Err(format!("{path}: not a sound file ffmpeg can read"));
            }
            let v: Vec<f32> = o.stdout.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
            (48000, vec![v.iter().step_by(2).copied().collect(), v.iter().skip(1).step_by(2).copied().collect()])
        }
    };
    if chans.is_empty() || chans[0].is_empty() {
        return Err(format!("{path}: empty"));
    }
    let l0 = &chans[0];
    let r0 = chans.get(1).unwrap_or(&chans[0]);
    let mut l = resample(l0, rate as f64, sr);
    let mut r = resample(r0, rate as f64, sr);
    let peak = l.iter().chain(r.iter()).fold(0.0f32, |a, &v| a.max(v.abs()));
    if peak <= 0.0 {
        return Err(format!("{path}: silent"));
    }
    let onset = l.iter().zip(&r).position(|(a, b)| a.abs().max(b.abs()) > peak * 0.01).unwrap_or(0);
    let maxlen = (10.0 * sr) as usize;
    l = l[onset..].iter().take(maxlen).copied().collect();
    r = r[onset..].iter().take(maxlen).copied().collect();
    let rt = decay_time(&l, &r, sr).unwrap_or(1.0);
    Ok((l, r, rt))
}

/// The decay time (s) of an impulse response: Schroeder's backward integral, the slope
/// between −5 and −25 dB (T20) extrapolated to −60.
pub(crate) fn decay_time(l: &[f32], r: &[f32], sr: f64) -> Option<f64> {
    let n = l.len().min(r.len());
    let mut sch = vec![0.0f64; n + 1];
    for i in (0..n).rev() {
        sch[i] = sch[i + 1] + (l[i] as f64).powi(2) + (r[i] as f64).powi(2);
    }
    let e0 = sch[0];
    if e0 <= 0.0 {
        return None;
    }
    let db = |i: usize| 10.0 * (sch[i] / e0).log10();
    let a = (0..n).find(|&i| db(i) <= -5.0)?;
    let b = (0..n).find(|&i| db(i) <= -25.0)?;
    Some((b - a) as f64 / sr * 3.0)
}

enum Slot {
    Building,
    Ready(Arc<IrSpec>),
    Failed,
}

fn cache() -> &'static Mutex<HashMap<String, Slot>> {
    static C: OnceLock<Mutex<HashMap<String, Slot>>> = OnceLock::new();
    C.get_or_init(|| Mutex::new(HashMap::new()))
}

/// The cache key of an impulse response at a rate: a built-in one's index or a file's path.
fn ir_key(file: &str, ir: usize, sr: f64) -> String {
    if file.is_empty() {
        format!("room{ir}@{}", sr.round())
    } else {
        format!("file:{file}@{}", sr.round())
    }
}

/// Build an impulse response's spectra (a room of the model, or a file).
fn build_ir(file: &str, ir: usize, sr: f64) -> Result<IrSpec, String> {
    let (mut l, mut r, rt) = if file.is_empty() { room_ir(ir.min(ROOMS.len() - 1), sr) } else { load_ir_file(file, sr)? };
    normalise(&mut l, &mut r, rt);
    Ok(IrSpec::new(&l, &r))
}

/// The impulse response for `key`: ready, or None while it is built on its own thread (the
/// first call starts it; the wet sound is silent until it is there). A file that cannot be
/// read leaves the convolution silent (the inspector says why: `ir_error`).
fn ir_get(file: &str, ir: usize, sr: f64) -> Option<Arc<IrSpec>> {
    let key = ir_key(file, ir, sr);
    let mut c = cache().lock().unwrap();
    match c.get(&key) {
        Some(Slot::Ready(s)) => return Some(s.clone()),
        Some(Slot::Building) | Some(Slot::Failed) => return None,
        None => {}
    }
    c.insert(key.clone(), Slot::Building);
    drop(c);
    let file = file.to_string();
    let k2 = key.clone();
    let spawn = std::thread::Builder::new().name("reverb-ir".into()).spawn(move || {
        let s = match build_ir(&file, ir, sr) {
            Ok(s) => Slot::Ready(Arc::new(s)),
            Err(e) => {
                IR_ERR.lock().unwrap().get_or_insert_with(HashMap::new).insert(file.clone(), e);
                Slot::Failed
            }
        };
        cache().lock().unwrap().insert(k2, s);
    });
    if spawn.is_err() {
        cache().lock().unwrap().remove(&key);
    }
    None
}

static IR_ERR: Mutex<Option<HashMap<String, String>>> = Mutex::new(None);

/// Why an impulse response file could not be used (None: it could, or was not tried yet).
pub fn ir_error(file: &str) -> Option<String> {
    IR_ERR.lock().unwrap().as_ref().and_then(|m| m.get(file).cloned())
}

/// (tests, renders) Build an impulse response now and keep it in the cache.
#[cfg(test)]
fn ir_now(file: &str, ir: usize, sr: f64) -> Arc<IrSpec> {
    let s = Arc::new(build_ir(file, ir, sr).unwrap());
    cache().lock().unwrap().insert(ir_key(file, ir, sr), Slot::Ready(s.clone()));
    s
}

// ---------------------------------------------------------------------------
// One reverb: the input stage, an engine, the output stage
// ---------------------------------------------------------------------------

enum Engine {
    Fdn(Box<Fdn>),
    Plate(Box<Plate>),
    Spring(Box<SpringTank>),
    Conv(Box<Conv>),
}

impl Engine {
    fn new(ty: usize, size: f64, sr: f64) -> Engine {
        match ty {
            T_HALL | T_ROOM | T_CHAMBER | T_CATHEDRAL => Engine::Fdn(Box::new(Fdn::new(ty, size, sr))),
            T_PLATE => Engine::Plate(Box::new(Plate::new(sr, size))),
            T_SPRING3 | T_SPRING2 => Engine::Spring(Box::new(SpringTank::new(ty == T_SPRING3, size, sr))),
            _ => Engine::Conv(Box::new(Conv::new())),
        }
    }
    fn run(&mut self, xl: &[f32], xr: &[f32], yl: &mut [f32], yr: &mut [f32], k: &Knobs) {
        match self {
            Engine::Fdn(e) => e.run(xl, xr, yl, yr, k),
            Engine::Plate(e) => e.run(xl, xr, yl, yr, k),
            Engine::Spring(e) => e.run(xl, xr, yl, yr, k),
            Engine::Conv(e) => e.run(xl, xr, yl, yr),
        }
    }
}

/// What a reverb is built for: type, rate, size (to 1 %), impulse response.
#[derive(Clone, PartialEq, Debug)]
struct Build {
    ty: usize,
    sr: u32,
    size: i32,
    ir: String,
}

/// Samples per block (the knobs are read once a block).
const BLK: usize = 32;

struct Verb {
    build: Build,
    sr: f64,
    eng: Engine,
    /// The engine being replaced (a change of type, size or impulse response) and the samples
    /// left of its fade out.
    old: Option<(Engine, usize)>,
    pre: [Line; 2],
    lp: [f32; 2],
    hp: [[Bq; 2]; 2],
    hp_at: f32,
    xb: [Vec<f32>; 2],
    wb: [Vec<f32>; 2],
    ob: [Vec<f32>; 2],
}

/// The fade between an old engine and its replacement (s).
const XFADE: f64 = 0.05;

impl Verb {
    fn new(b: Build, size: f64, _ir: &str, file: &str, irn: usize) -> Verb {
        let sr = b.sr as f64;
        let mut eng = Engine::new(b.ty, size, sr);
        if let Engine::Conv(c) = &mut eng {
            if let Some(s) = ir_get(file, irn, sr) {
                c.take_ir(s);
            }
        }
        let hp = [[Bq::pass(60.0, BW4_Q[0], sr, true), Bq::pass(60.0, BW4_Q[1], sr, true)]; 2];
        Verb {
            build: b,
            sr,
            eng,
            old: None,
            pre: [Line::new((0.21 * sr) as usize + 8), Line::new((0.21 * sr) as usize + 8)],
            lp: [0.0; 2],
            hp,
            hp_at: 60.0,
            xb: [vec![0.0; BLK], vec![0.0; BLK]],
            wb: [vec![0.0; BLK], vec![0.0; BLK]],
            ob: [vec![0.0; BLK], vec![0.0; BLK]],
        }
    }

    /// Rebuild for `b` when it differs (the old engine fading out under the new one).
    fn rebuild(&mut self, b: Build, size: f64, file: &str, irn: usize) {
        if b == self.build {
            // a convolution still waiting for its impulse response
            if let Engine::Conv(c) = &mut self.eng {
                if c.ir.is_none() {
                    if let Some(s) = ir_get(file, irn, self.sr) {
                        c.take_ir(s);
                    }
                }
            }
            return;
        }
        let mut n = Verb::new(b.clone(), size, &b.ir, file, irn);
        if (n.sr - self.sr).abs() < 0.5 {
            n.pre = std::mem::replace(&mut self.pre, [Line::new(4), Line::new(4)]);
            n.lp = self.lp;
            n.hp = self.hp;
            n.hp_at = self.hp_at;
            let old = std::mem::replace(&mut self.eng, Engine::Conv(Box::new(Conv::new())));
            n.old = Some((old, (XFADE * self.sr) as usize));
        }
        *self = n;
    }

    /// The wet sound of `inl`, `inr` into `outl`, `outr` (knobs per block from `kf`).
    fn run(&mut self, inl: &[f32], inr: &[f32], outl: &mut [f32], outr: &mut [f32], kf: impl Fn(usize) -> Knobs) {
        let n = inl.len();
        let mut s = 0;
        while s < n {
            let e = (s + BLK).min(n);
            let m = e - s;
            let k = kf(s);
            // pre-delay, then the input's top end (Bandwidth)
            let pd = (k.pre_ms as f64 * 1e-3 * self.sr) as f32;
            let a = (1.0 - (-2.0 * PI * bw_hz(k.bw) / self.sr).exp()) as f32;
            for c in 0..2 {
                let x = if c == 0 { &inl[s..e] } else { &inr[s..e] };
                for (i, &v) in x.iter().enumerate() {
                    self.pre[c].push(v);
                    let d = if pd < 1.0 { v } else { self.pre[c].frac(pd) };
                    self.lp[c] += a * (d - self.lp[c]);
                    self.xb[c][i] = self.lp[c];
                }
            }
            let [x0, x1] = &self.xb;
            let [w0, w1] = &mut self.wb;
            self.eng.run(&x0[..m], &x1[..m], &mut w0[..m], &mut w1[..m], &k);
            if let Some((old, left)) = &mut self.old {
                let [o0, o1] = &mut self.ob;
                old.run(&x0[..m], &x1[..m], &mut o0[..m], &mut o1[..m], &k);
                let tot = (XFADE * self.sr) as usize;
                for i in 0..m {
                    let t = (*left).saturating_sub(i) as f32 / tot.max(1) as f32;
                    w0[i] = w0[i] * (1.0 - t) + o0[i] * t;
                    w1[i] = w1[i] * (1.0 - t) + o1[i] * t;
                }
                *left = left.saturating_sub(m);
                if *left == 0 {
                    self.old = None;
                }
            }
            // low cut, then the width (mid / side)
            if (k.lowcut - self.hp_at).abs() > 0.01 {
                self.hp_at = k.lowcut;
                for c in 0..2 {
                    for (q, f) in self.hp[c].iter_mut().enumerate() {
                        f.retune(k.lowcut as f64, BW4_Q[q], self.sr, true);
                    }
                }
            }
            for i in 0..m {
                let a = self.hp[0][0].run(w0[i]);
                let l = self.hp[0][1].run(a);
                let b = self.hp[1][0].run(w1[i]);
                let r = self.hp[1][1].run(b);
                let mid = 0.5 * (l + r);
                let side = 0.5 * (l - r) * k.width;
                outl[s + i] = mid + side;
                outr[s + i] = mid - side;
            }
            s = e;
        }
    }
}

// ---------------------------------------------------------------------------
// The module
// ---------------------------------------------------------------------------

/// A wire's reverb and its last wet sample (the interpolation back to the wire's rate runs on
/// from it).
#[derive(Default)]
struct WireSt {
    verb: Option<Verb>,
    last: f32,
}

pub struct Reverb {
    d: Desc,
    p: ParamSet,
    wires: [WireSt; 3],
    snd: Option<Verb>,
    /// The impulse response file (the node's data; empty: the built-in ones).
    file: String,
    /// Audio samples owed to the wires this frame (when no sound rides with them).
    acc: f64,
}

pub fn reverb() -> Box<dyn Module> {
    let d = super::fx::fx_desc(
        "fx_reverb",
        Category::Time,
        "Reverb (v0.8.160): Hall, Room, Chamber and Cathedral (early reflections of a room, then a 16-line feedback delay network), Plate (Dattorro's EMT 140-class plate), Spring (3 or 2 dispersive springs: the chirps and the drip of an Accutronics tank) and Convolution (impulse responses of five modelled rooms, or your own WAV: Open impulse response… in the inspector). Decay: the decay time (RT60, s); Damping shortens the highs' decay; Size; Pre-delay; Bandwidth: the input's top end; In diff / Decay diff / Excursion / Mod rate: Hall … Plate; Early reflections: Hall … Cathedral; Low cut and Width act on the wet sound; Mix: dry / wet. Every wire runs in real time (Time base: As audio (databend) takes a picture wire's samples as audio at the Audio rate instead); the sound in stereo.",
    );
    let v = vec![
        Param::float("predelay", "Pre-delay", 0.0, 200.0, 0.0, "ms"),
        Param::float("size", "Size", 0.5, 2.0, 1.0, "×"),
        Param::log("decay", "Decay", 0.2, 20.0, 2.0, "s"),
        Param::float("damping", "Damping", 0.0, 0.95, 0.35, ""),
        Param::float("bandwidth", "Bandwidth", 0.05, 1.0, 0.85, ""),
        Param::float("in_diff1", "In diff 1", 0.0, 0.95, 0.75, ""),
        Param::float("in_diff2", "In diff 2", 0.0, 0.95, 0.625, ""),
        Param::float("dec_diff1", "Decay diff", 0.0, 0.95, 0.7, ""),
        Param::float("excursion", "Excursion", 0.0, 32.0, 16.0, "smp"),
        Param::log("mod_rate", "Mod rate", 0.05, 10.0, 1.0, "Hz"),
        Param::float("mix", "Mix", 0.0, 1.0, 0.3, ""),
        Param::choice("timebase", "Time base", &super::fx::TIMEBASES, 1),
        Param::log("arate", "Audio rate", 8000.0, 96000.0, 44100.0, "Hz"),
        Param::toggle("sound", "On sound", true),
        Param::choice("type", "Type", &TYPES, T_HALL),
        Param::choice("ir", "Impulse response", &IRS, 0),
        Param::float("width", "Width", 0.0, 1.0, 1.0, ""),
        Param::float("early", "Early refl.", 0.0, 1.0, 0.6, ""),
        Param::log("lowcut", "Low cut", 20.0, 1000.0, 60.0, "Hz"),
    ];
    debug_assert_eq!(v.len(), NK);
    Box::new(Reverb { d, p: ParamSet::new(v), wires: Default::default(), snd: None, file: String::new(), acc: 0.0 })
}

impl Reverb {
    fn build(&self, sr: f64) -> (Build, f64, usize) {
        let ty = self.p.0[K_TYPE].value.round().clamp(0.0, (TYPES.len() - 1) as f32) as usize;
        let size = self.p.0[K_SIZE].value.clamp(0.5, 2.0) as f64;
        let irn = self.p.0[K_IR].value.round().clamp(0.0, (IRS.len() - 1) as f32) as usize;
        let ir = if ty == T_CONV { ir_key(&self.file, irn, sr) } else { String::new() };
        // (size: the convolution has none)
        let sz = if ty == T_CONV { 100 } else { (size * 100.0).round() as i32 };
        (Build { ty, sr: sr.round() as u32, size: sz, ir }, size, irn)
    }
}

impl Module for Reverb {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, _std: &Standard) {
        self.wires = Default::default();
        self.snd = None;
        self.acc = 0.0;
    }
    fn set_data(&mut self, data: &str) {
        self.file = data.trim().to_string();
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        let pv: [PV; NK] = std::array::from_fn(|i| io.pv(&self.p, i));
        let databend = self.p.0[K_TB].value.round() as usize == 0;
        let sound = self.p.0[K_SOUND].value >= 0.5;
        let na_snd = io.audio.0.len();
        // the audio samples this frame stands for: the sound's, else the frame's length at 48 kHz
        let na = if na_snd > 0 && na_snd == io.audio.1.len() {
            na_snd
        } else {
            self.acc += n as f64 * AUDIO_RATE / io.std.fs;
            let k = self.acc.floor();
            self.acc -= k;
            k as usize
        };
        let wsr = if databend { (pv[K_ARATE].at(0) as f64).clamp(8000.0, 96000.0) } else { AUDIO_RATE };
        let (bw, size, irn) = self.build(wsr);
        let (bs, _, _) = self.build(AUDIO_RATE);
        let file = self.file.clone();
        let jobs = super::fx::wires(io);
        let pvr = &pv;
        // each wire: its own reverb (In 1 takes the left side, In 2 the right, In 3 the left)
        let mut work: Vec<(usize, &[f32], &mut [f32], &mut WireSt)> = Vec::new();
        let mut st: Vec<Option<&mut WireSt>> = self.wires.iter_mut().map(Some).collect();
        for (c, x, o) in jobs {
            if let Some(w) = st[c].take() {
                work.push((c, x, o, w));
            }
        }
        let run_wire = |(c, x, o, w): (usize, &[f32], &mut [f32], &mut WireSt)| {
            match &mut w.verb {
                Some(v) => v.rebuild(bw.clone(), size, &file, irn),
                None => w.verb = Some(Verb::new(bw.clone(), size, &bw.ir, &file, irn)),
            }
            let v = w.verb.as_mut().unwrap();
            let side = if c == 1 { 1 } else { 0 };
            if databend {
                // the wire's samples as audio at the set rate
                let mut wl = vec![0.0f32; n];
                let mut wr = vec![0.0f32; n];
                v.run(x, x, &mut wl, &mut wr, |i| knobs(pvr, i));
                let wet = if side == 0 { &wl } else { &wr };
                for j in 0..n {
                    let mix = pvr[K_MIX].at(j).clamp(0.0, 1.0);
                    o[j] = x[j] + mix * (wet[j] - x[j]);
                }
                return;
            }
            if na == 0 {
                o.copy_from_slice(x);
                return;
            }
            // real time: the wire down to the audio rate (each audio sample the mean of the
            // wire over its span), the reverb, back up (linear, one audio sample late)
            let mut a = vec![0.0f32; na];
            for (k, ak) in a.iter_mut().enumerate() {
                let (j0, j1) = (super::fx::jx(k, n, na), super::fx::jx(k + 1, n, na).max(super::fx::jx(k, n, na) + 1).min(n));
                let s: f64 = x[j0..j1].iter().map(|&v| v as f64).sum();
                *ak = (s / (j1 - j0).max(1) as f64) as f32;
            }
            let mut wl = vec![0.0f32; na];
            let mut wr = vec![0.0f32; na];
            v.run(&a, &a, &mut wl, &mut wr, |k| knobs(pvr, super::fx::jx(k, n, na)));
            let wet = if side == 0 { &wl } else { &wr };
            let r = na as f64 / n as f64;
            for j in 0..n {
                let p = j as f64 * r - 1.0;
                let k0 = p.floor();
                let t = (p - k0) as f32;
                let k0 = k0 as i64;
                let a0 = if k0 < 0 { w.last } else { wet[k0 as usize] };
                let a1 = wet[((k0 + 1).max(0) as usize).min(na - 1)];
                let y = a0 + t * (a1 - a0);
                let mix = pvr[K_MIX].at(j).clamp(0.0, 1.0);
                o[j] = x[j] + mix * (y - x[j]);
            }
            w.last = wet[na - 1];
        };
        work.into_par_iter().for_each(run_wire);
        // the sound: stereo through its own reverb at 48 kHz
        if sound && na_snd > 0 && na_snd == io.audio.1.len() {
            match &mut self.snd {
                Some(v) => v.rebuild(bs.clone(), size, &file, irn),
                None => self.snd = Some(Verb::new(bs.clone(), size, &bs.ir, &file, irn)),
            }
            let v = self.snd.as_mut().unwrap();
            let au = &mut *io.audio;
            let mut wl = vec![0.0f32; na_snd];
            let mut wr = vec![0.0f32; na_snd];
            v.run(&au.0, &au.1, &mut wl, &mut wr, |k| knobs(pvr, super::fx::jx(k, n, na_snd)));
            for k in 0..na_snd {
                let mix = pvr[K_MIX].at(super::fx::jx(k, n, na_snd)).clamp(0.0, 1.0);
                au.0[k] += mix * (wl[k] - au.0[k]);
                au.1[k] += mix * (wr[k] - au.1[k]);
            }
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// (v0.8.160) A reverb saved before v0.8.160 (no "type"): the plate it was, in real time (the
/// databend default was the fault), its decay coefficient, damping and bandwidth turned into
/// the new knobs' values for the same plate.
pub fn migrate_old(o: &mut serde_json::Map<String, serde_json::Value>) {
    if o.contains_key("type") {
        return;
    }
    let num = |o: &serde_json::Map<String, serde_json::Value>, k: &str, d: f64| o.get(k).and_then(|v| v.as_f64()).unwrap_or(d);
    let size = num(o, "size", 1.0).clamp(0.5, 2.0);
    let dec = num(o, "decay", 0.5).clamp(0.01, 0.99);
    let rt = -6.907_755 * DAT_LOOP / DAT_FS * size / (4.0 * dec.ln());
    let damp = (num(o, "damping", 0.0005) / 0.3).clamp(0.0, 0.95);
    let bw = num(o, "bandwidth", 0.9995).clamp(0.0, 0.999_999);
    let fc = -(1.0 - bw).ln() * DAT_FS / (2.0 * PI);
    let b = ((fc / 200.0).ln() / 100f64.ln()).clamp(0.05, 1.0);
    o.insert("type".into(), (T_PLATE as f64).into());
    o.insert("timebase".into(), 1.0.into());
    o.insert("decay".into(), rt.clamp(0.2, 20.0).into());
    o.insert("damping".into(), damp.into());
    o.insert("bandwidth".into(), b.into());
}

#[cfg(test)]
mod tests;
