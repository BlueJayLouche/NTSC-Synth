//! (v0.8.121) The deck's video interfaces besides composite (DECISIONS 329, 331).
//!
//! S-Video (Y/C) is the deck's own form: it records luma and chroma apart (no Y/C split at the
//! input, no cross-colour) and plays them apart (no sum: the TV needs no comb). Component
//! (Y'PbPr, EBU N10 / SMPTE levels: white 0.7 V, sync −0.3 V on Y, Pb / Pr ±0.35 V) and RGB
//! (0.7 V, sync on G) go through the deck's transcoder, as on the professional decks that had
//! these jacks: in, the colour differences modulated onto a subcarrier with its burst (NTSC /
//! PAL quadrature, SECAM FM with its pre-emphasis and bell) and the luma brought to composite
//! levels (setup in the picture); out, the played-back chroma decoded against its own burst
//! (NTSC; PAL with its delay line; SECAM by FM discriminator, de-emphasis and the 1 H store
//! that gives each line the colour difference it does not carry), the luma brought to
//! component levels. Whole frames on the standard's raster (the block's first sample is the
//! frame's): the frame boundary is in vertical blanking, so the filters run zero-phase on the
//! frame without state.
//!
//! (v0.8.122, DECISIONS 331) Each line is placed by its own H sync edge (sub-sample: a deck's
//! output comes back a few samples late every generation and wanders with its time base), so
//! the burst gate and the picture gate follow the signal as a decoder's sync-keyed gates do;
//! sync and picture are told apart by that gate, not by the sign (a picture value below black
//! stays picture). The output decoder has loops, as a real one: the ACC over ~20 lines, the
//! burst phase over ~4, a counting colour killer with hysteresis, PAL's V-switch flip-flop
//! checked against the burst's swing, SECAM's identification (rest carrier matching the line
//! flip-flop over many lines) before any colour. Lines are processed in parallel; the loops
//! run once per line on the burst measurements.

use crate::filt::lp_taps;
use ntsc_base::dsp::{rc_step, Biquad};
use ntsc_base::standard::{ColorSystem, Gate, LineInfo, Standard};
use rayon::prelude::*;
use std::f64::consts::PI;

/// Component levels: white and sync tip (volts).
pub const C_WHITE: f32 = 0.7;
pub const C_SYNC: f32 = -0.3;
/// The colour differences' bandwidth through the transcoder (Hz).
const CD_BW: f64 = 1.3e6;
/// Edge of the picture gate (10–90 %, s).
const GATE_RISE: f64 = 150e-9;
/// The decoder's loops, per line: ACC (amplitude), APC (burst phase).
const ACC_K: f64 = 0.05;
const APC_K: f64 = 0.25;
/// Its killer: a count up for each weak burst (under 0.2 of nominal), down two for a good
/// one; off over `KILL_N` (as the deck's own killer).
const KILL_N: i32 = 30;
/// SECAM identification: a line's rest carrier within this of the flip-flop's (Hz); colour
/// on above `SID_ON` lines of credit, off under `SID_OFF` (+1 a matching line, −4 another:
/// about two fields to come on, as the decoder ICs' few frames; quick to go off).
const SID_TOL: f64 = 60e3;
const SID_ON: i32 = 600;
const SID_OFF: i32 = 300;
const SID_MAX: i32 = 1200;

/// Where a frame buffer's lines are on the standard's raster: the whole lines it lags
/// (`off`, from its vertical sync) and each line's H edge against the nominal 0H (samples,
/// + late).
pub struct Raster {
    pub off: usize,
    pub dt: Vec<f32>,
    /// A vertical sync was found (else `off` is 0: the picture cannot be placed).
    pub vsync: bool,
}

/// The raster of a buffer whose sync tip is `sync` volts (blanking at 0 V).
pub fn raster(std: &Standard, y: &[f32], sync: f32) -> Raster {
    let (off, vsync) = match line_offset(std, y, sync) {
        Some(o) => (o, true),
        None => (0, false),
    };
    Raster { off, dt: h_edges(std, y, sync), vsync }
}

/// How many whole lines a frame buffer lags the standard's raster (0 … lines − 1): from its
/// first broad pulse (vertical sync), whose half-line tells the field and the lag. `sync`: the
/// signal's sync tip (volts). None when there is none (no vertical sync: no picture to place).
pub fn line_offset(std: &Standard, y: &[f32], sync: f32) -> Option<usize> {
    let thr = 0.5 * sync;
    let min_run = (0.6 * std.broad_w * std.fs) as usize;
    let half = std.spl / 2;
    let mut run = 0usize;
    for (k, &v) in y.iter().enumerate() {
        if v < thr {
            run += 1;
            if run == min_run {
                let s = k + 1 - run;
                let h = ((s as f64 - std.lead as f64) / half as f64).round() as i64;
                let lines2 = 2 * std.lines as i64;
                for f in 0..2 {
                    let d = (h - std.broad_h[f] as i64).rem_euclid(lines2);
                    if d % 2 == 0 {
                        return Some((d / 2) as usize % std.lines);
                    }
                }
                return Some(0);
            }
        } else {
            run = 0;
        }
    }
    None
}

/// Each line's H sync edge (the 50 % point of its leading edge, sub-sample) against the
/// nominal 0H, searched ±3 µs about it; a line without one keeps the last line's.
fn h_edges(std: &Standard, y: &[f32], sync: f32) -> Vec<f32> {
    let spl = std.spl;
    let lines = y.len() / spl;
    let thr = 0.5 * sync;
    let s = (3e-6 * std.fs) as usize;
    // (a sync pulse, not a noise spike: under the threshold for 1 µs)
    let hold = (1e-6 * std.fs) as usize;
    let raw: Vec<Option<f32>> = (0..lines)
        .into_par_iter()
        .map(|i| {
            let nom = i * spl + std.lead;
            let lo = nom.saturating_sub(s).max(1);
            let hi = (nom + s).min(y.len().saturating_sub(hold + 1));
            for k in lo..hi {
                if y[k - 1] >= thr && y[k] < thr && y[k..k + hold].iter().all(|&v| v < thr) {
                    let f = (y[k - 1] - thr) / (y[k - 1] - y[k]);
                    return Some((k - 1) as f32 + f - nom as f32);
                }
            }
            None
        })
        .collect();
    let mut last = 0.0f32;
    raw.into_iter()
        .map(|d| {
            if let Some(d) = d {
                last = d;
            }
            last
        })
        .collect()
}

/// The standard's line held by buffer line `i` (lag `off`) and the frame it belongs to (the
/// lines before the lag's end are the frame before's).
fn std_line(std: &Standard, frame: u64, i: usize, off: usize) -> (u64, usize) {
    let l = std.lines;
    let si = (i % l + l - off % l) % l;
    (if i % l < off % l { frame.wrapping_sub(1) } else { frame }, si)
}

/// The line tables of this frame and the one before (their parities differ).
struct Tables {
    cur: Vec<LineInfo>,
    prev: Vec<LineInfo>,
}

impl Tables {
    fn new(std: &Standard, frame: u64) -> Self {
        Tables { cur: std.line_table(frame & 1), prev: std.line_table(frame.wrapping_sub(1) & 1) }
    }
    fn at(&self, std: &Standard, frame: u64, i: usize, off: usize) -> (u64, usize, &LineInfo) {
        let (f, si) = std_line(std, frame, i, off);
        (f, si, if f == frame { &self.cur[si] } else { &self.prev[si] })
    }
}

/// The picture gate of a line (0 … 1 per sample), its edges `dt` samples late: where the setup
/// goes and the colour is decoded.
fn gate_line(std: &Standard, li: &LineInfo, dt: f32, out: &mut [f32]) {
    out.fill(0.0);
    let Some((_, g)) = li.video else { return };
    let half = 0.5 / std.fh;
    let (a, b) = match g {
        Gate::Full => (std.active_start, std.active_end),
        Gate::FirstHalf => (std.active_start, half - 1.5e-6),
        Gate::SecondHalf => (half + 6.6e-6, std.active_end),
    };
    let fs = std.fs;
    let ka = std.lead as f64 + a * fs + dt as f64;
    let kb = std.lead as f64 + b * fs + dt as f64;
    // (rc_step's full transition is rise / 0.59)
    let w = 0.5 * GATE_RISE / 0.59 * fs;
    let n = out.len();
    let lo = ((ka - w).floor().max(0.0) as usize).min(n);
    let hi = ((kb + w).ceil().max(0.0) as usize + 1).min(n);
    for (k, o) in out.iter_mut().enumerate().take(hi).skip(lo) {
        let t = k as f64;
        *o = if t >= ka + w && t <= kb - w { 1.0 } else { (rc_step((t - ka) / fs, GATE_RISE) * rc_step((kb - t) / fs, GATE_RISE)) as f32 };
    }
}

/// The subcarrier's rotation over a line: (cos kΔ, sin kΔ), Δ the phase step of a sample.
fn sc_table(std: &Standard, f: f64) -> Vec<(f32, f32)> {
    let d = 2.0 * PI * f / std.fs;
    (0..std.spl).map(|k| ((d * k as f64).cos() as f32, (d * k as f64).sin() as f32)).collect()
}

/// The subcarrier's (cos, sin) at a line's first sample `j0` (+ `th` radians).
fn sc_at(std: &Standard, abs0: u64, j0: usize, th: f64) -> (f32, f32) {
    let p = 2.0 * PI * std.sc_phase(abs0 + j0 as u64) + th;
    (p.cos() as f32, p.sin() as f32)
}

/// Zero-phase FIR over a whole buffer (symmetric taps; ends clamped), in parallel.
fn zero_phase(x: &[f32], h: &[f32]) -> Vec<f32> {
    let n = x.len();
    let m = h.len();
    let d = m / 2;
    let mut y = vec![0.0f32; n];
    y.par_chunks_mut(4096).enumerate().for_each(|(ci, ch)| {
        let base = ci * 4096;
        for (o, out) in ch.iter_mut().enumerate() {
            let k = base + o;
            if k >= d && k - d + m <= n {
                let xs = &x[k - d..k - d + m];
                // (four sums: the compiler keeps them in vector registers)
                let mut acc = [0.0f32; 4];
                let (xc, hc) = (xs.chunks_exact(4), h.chunks_exact(4));
                let (xr, hr) = (xc.remainder(), hc.remainder());
                for (a, b) in xc.zip(hc) {
                    for q in 0..4 {
                        acc[q] += a[q] * b[q];
                    }
                }
                let mut s = acc[0] + acc[1] + acc[2] + acc[3];
                for (a, b) in xr.iter().zip(hr) {
                    s += a * b;
                }
                *out = s;
            } else {
                let mut s = 0.0f32;
                for (j, &c) in h.iter().enumerate() {
                    let i = (k as isize + j as isize - d as isize).clamp(0, n as isize - 1);
                    s += c * x[i as usize];
                }
                *out = s;
            }
        }
    });
    y
}

/// Delay `buf` by `d` samples (history in `hist`, starts at 0 V; as the device module pads its
/// video to whole lines).
pub fn delay_by(buf: &mut [f32], hist: &mut Vec<f32>, d: usize) {
    let n = buf.len();
    if d == 0 || n < d {
        hist.clear();
        return;
    }
    if hist.len() != d {
        hist.clear();
        hist.resize(d, 0.0);
    }
    hist.extend_from_slice(&buf[n - d..]);
    buf.copy_within(0..n - d, d);
    buf[..d].copy_from_slice(&hist[..d]);
    hist.drain(..d);
}

/// Runs `f(line, gate, out lines…)` over the buffer's lines in parallel, with each line's
/// picture gate.
fn per_line<F>(std: &Standard, frame: u64, ras: &Raster, outs: &mut [&mut [f32]], f: F)
where
    F: Fn(usize, &LineInfo, u64, usize, &[f32], &mut [&mut [f32]]) + Sync,
{
    let spl = std.spl;
    let t = Tables::new(std, frame);
    let lines = outs.iter().map(|o| o.len()).min().unwrap_or(0) / spl;
    // the outputs' lines, zipped
    let mut rows: Vec<Vec<&mut [f32]>> = (0..lines).map(|_| Vec::with_capacity(outs.len())).collect();
    for o in outs.iter_mut() {
        for (i, l) in o.chunks_mut(spl).take(lines).enumerate() {
            rows[i].push(l);
        }
    }
    rows.par_iter_mut().enumerate().for_each_init(
        || vec![0.0f32; spl],
        |g, (i, row)| {
            let (lf, si, li) = t.at(std, frame, i, ras.off);
            gate_line(std, li, ras.dt.get(i).copied().unwrap_or(0.0), g);
            f(i, li, lf, si, g, row);
        },
    );
}

/// RGB (0.7 V, sync on G) → component (Y with the sync, Pb, Pr): in the picture the matrix,
/// outside it G's sync and blanking.
pub fn rgb_to_comp(std: &Standard, frame: u64, ras: &Raster, r: &[f32], g: &[f32], b: &[f32]) -> [Vec<f32>; 3] {
    let n = g.len().min(r.len()).min(b.len());
    let (mut y, mut pb, mut pr) = (vec![0.0f32; n], vec![0.0f32; n], vec![0.0f32; n]);
    let spl = std.spl;
    per_line(std, frame, ras, &mut [&mut y, &mut pb, &mut pr], |i, _, _, _, gt, o| {
        for k in 0..spl {
            let j = i * spl + k;
            let yy = 0.299 * r[j] + 0.587 * g[j] + 0.114 * b[j];
            let gv = gt[k];
            o[0][k] = gv * yy + (1.0 - gv) * g[j];
            o[1][k] = gv * (b[j] - yy) / 1.772;
            o[2][k] = gv * (r[j] - yy) / 1.402;
        }
    });
    [y, pb, pr]
}

/// Component → RGB (sync on G): in the picture the matrix, outside it Y's sync on G.
pub fn comp_to_rgb(std: &Standard, frame: u64, ras: &Raster, y: &[f32], pb: &[f32], pr: &[f32]) -> [Vec<f32>; 3] {
    let n = y.len().min(pb.len()).min(pr.len());
    let (mut r, mut g, mut b) = (vec![0.0f32; n], vec![0.0f32; n], vec![0.0f32; n]);
    let spl = std.spl;
    per_line(std, frame, ras, &mut [&mut r, &mut g, &mut b], |i, _, _, _, gt, o| {
        for k in 0..spl {
            let j = i * spl + k;
            let rr = y[j] + 1.402 * pr[j];
            let bb = y[j] + 1.772 * pb[j];
            let gg = (y[j] - 0.299 * rr - 0.114 * bb) / 0.587;
            let gv = gt[k];
            o[0][k] = gv * rr;
            o[1][k] = gv * gg + (1.0 - gv) * y[j];
            o[2][k] = gv * bb;
        }
    });
    [r, g, b]
}

/// Component (Y with sync, Pb, Pr) → the deck's Y/C: the luma at composite levels (the
/// standard's setup inside the picture, the sync scaled), the colour differences modulated
/// with the burst, on the input's own line timing. `frame`: the frame's number (PAL / SECAM
/// line sequences), `abs0`: its first sample in the stream (the subcarrier's phase).
pub fn comp_to_yc(std: &Standard, frame: u64, abs0: u64, ras: &Raster, yc: &[f32], pb: &[f32], pr: &[f32]) -> (Vec<f32>, Vec<f32>) {
    let spl = std.spl;
    let n = yc.len().min(pb.len()).min(pr.len());
    let span = std.v_white - std.v_black;
    let (ks, kp) = (std.v_sync / C_SYNC, span / C_WHITE);
    // the colour differences as the luma's units (B − Y, R − Y on 0 … 1), band-limited
    let h = lp_taps(CD_BW, std.fs, (2.0e-6 * std.fs) as usize | 1);
    let (by, ry) = rayon::join(
        || zero_phase(&pb[..n].iter().map(|&v| v * 1.772 / C_WHITE).collect::<Vec<f32>>(), &h),
        || zero_phase(&pr[..n].iter().map(|&v| v * 1.402 / C_WHITE).collect::<Vec<f32>>(), &h),
    );
    let mut y = vec![0.0f32; n];
    let mut c = vec![0.0f32; n];
    let tab = sc_table(std, std.fsc);
    let pal = std.color == ColorSystem::Pal;
    let secam = std.color == ColorSystem::Secam;
    let (b0, b1) = burst_window(std);
    let m0 = 0.115 * span;
    per_line(std, frame, ras, &mut [&mut y, &mut c], |i, li, lf, si, gt, o| {
        let j0 = i * spl;
        let dt = ras.dt.get(i).copied().unwrap_or(0.0) as f64;
        for k in 0..spl {
            let v = yc[j0 + k];
            let g = gt[k];
            o[0][k] = g * (v * kp + std.v_black) + (1.0 - g) * v * ks;
        }
        if secam {
            secam_line(std, lf, si, li, dt, &by[j0..j0 + spl], &ry[j0..j0 + spl], gt, m0, o[1]);
            return;
        }
        let alt = if pal { std.pal_vswitch(lf, si) } else { 1.0 };
        let (c0, s0) = sc_at(std, abs0, j0, 0.0);
        let rise = std.burst_rise;
        let (tb0, tb1) = (std.t_of(b0 as f64 + dt), std.t_of(b1 as f64 + dt));
        let a = std.burst_amp;
        for k in 0..spl {
            let (tc, ts) = tab[k];
            let (co, s) = (c0 * tc - s0 * ts, s0 * tc + c0 * ts);
            let g = gt[k];
            let mut v = 0.0f32;
            if g > 0.0 {
                let (u, w) = (0.492_111 * by[j0 + k], 0.877_283 * ry[j0 + k]);
                v += g * span * (u * s + alt * w * co);
            }
            if li.burst && (k as f64 + 8.0 >= b0 as f64 + dt) && (k as f64) < b1 as f64 + dt + 8.0 {
                let t = std.t_of(k as f64);
                let env = (rc_step(t - tb0, rise) * rc_step(tb1 - t, rise)) as f32;
                v += env * if pal { a * std::f32::consts::FRAC_1_SQRT_2 * (-s + alt * co) } else { -a * s };
            }
            o[1][k] = v;
        }
    });
    (y, c)
}

/// The burst window of a line (samples of the line): start, end (NTSC / PAL: the burst's
/// cycles; SECAM: the back porch's rest carrier, burst start to the picture).
fn burst_window(std: &Standard) -> (usize, usize) {
    let k = |t: f64| (std.lead as f64 + t * std.fs).round().max(0.0) as usize;
    let b0 = std.burst_start;
    let b1 = if std.color == ColorSystem::Secam { std.active_start } else { b0 + std.burst_cycles / std.fsc };
    (k(b0), k(b1).min(std.spl))
}

/// One SECAM line's FM chroma (as the encoder makes it, `encoder::secam_chroma_jobs`): Db
/// (B − Y) or Dr (R − Y) by the line's place in the sequence, LF pre-emphasis, the rest
/// carrier on the back porch, the 0 / 0 / 180° phase sequence (reversed every second field),
/// the anti-bell amplitude.
#[allow(clippy::too_many_arguments)]
fn secam_line(std: &Standard, frame: u64, si: usize, li: &LineInfo, dt: f64, by: &[f32], ry: &[f32], gt: &[f32], m0: f32, c: &mut [f32]) {
    c.fill(0.0);
    if !li.burst {
        return;
    }
    let fs = std.fs;
    let spl = std.spl;
    let (b0, _) = burst_window(std);
    let db = std.pal_vswitch(frame, si) > 0.0;
    let (f0, df) = if db { (std.secam_fob, std.secam_dfob) } else { (std.secam_for, std.secam_dfor) };
    let field_inv = std.field_of(si + 1) as u64;
    let abs_line = frame * std.lines as u64 + si as u64;
    let mut ph = if ((abs_line % 3 == 2) as u64 ^ field_inv) == 1 { 0.5 } else { 0.0 };
    let mut pre = Biquad::lead_lag(85e3, 255e3, fs);
    let mut bell = Biquad::secam_antibell(4.286e6, fs);
    let end = ((std.lead as f64 + std.active_end * fs + dt).round().max(0.0) as usize).min(spl);
    let start = ((b0 as f64 + dt).round().max(4.0) as usize - 4).min(spl);
    let tb0 = std.t_of(b0 as f64 + dt);
    for k in start..end {
        let d = gt[k] * if db { 1.505 * by[k] } else { -1.902 * ry[k] };
        let y = pre.tick(d);
        let f = (f0 + df * y as f64).clamp(3.9e6, 4.756e6);
        ph += f / fs;
        let env = rc_step(std.t_of(k as f64) - tb0, 0.4e-6) as f32;
        c[k] = env * bell.tick(m0 * (2.0 * PI * ph).cos() as f32);
    }
}

/// The deck's output decoder's loops (kept from frame to frame; see the module's notes).
#[derive(Clone, Debug)]
pub struct DecState {
    /// Started (the first burst seen).
    init: bool,
    /// APC: the burst's phase error (radians), PAL's two-line reference.
    theta: f64,
    last_z: Option<(f64, f64)>,
    /// ACC: the burst amplitude held (volts).
    amp: f64,
    /// Killer: its count and the colour's gain (0 … 1, eased).
    kc: i32,
    kg: f64,
    /// PAL: the V-switch flip-flop and its disagreement count.
    ff: f64,
    ffc: i32,
    /// SECAM: the line flip-flop (true: this line Db), its disagreement count, the
    /// identification's credit.
    sff: bool,
    sffc: i32,
    sid: i32,
}

impl Default for DecState {
    fn default() -> Self {
        // (as a deck already playing a coloured picture: identified, killer open)
        DecState { init: false, theta: 0.0, last_z: None, amp: 0.0, kc: 0, kg: 1.0, ff: 1.0, ffc: 0, sff: true, sffc: 0, sid: SID_MAX }
    }
}

impl DecState {
    /// The killer's count, the colour's gain eased toward it.
    fn kill(&mut self, weak: bool) -> f64 {
        self.kc = if weak { (self.kc + 1).min(2 * KILL_N) } else { (self.kc - 2).max(0) };
        let tk = if self.kc > KILL_N { 0.0 } else { 1.0 };
        self.kg += 0.1 * (tk - self.kg);
        if self.kg < 1e-9 {
            self.kg = 0.0;
        }
        self.kg
    }
}

/// The deck's Y/C → component: the luma at component levels (setup out of the picture, the
/// sync scaled), the chroma decoded against its own burst (the loops in `st`).
pub fn yc_to_comp(std: &Standard, st: &mut DecState, frame: u64, abs0: u64, ras: &Raster, y: &[f32], c: &[f32]) -> [Vec<f32>; 3] {
    let spl = std.spl;
    let n = y.len().min(c.len());
    let span = std.v_white - std.v_black;
    let (ks, kp) = (C_SYNC / std.v_sync, C_WHITE / span);
    let mut yc = vec![0.0f32; n];
    let (by, ry) = rayon::join(
        || {
            per_line(std, frame, ras, &mut [&mut yc], |i, _, _, _, gt, o| {
                for k in 0..spl {
                    let v = y[i * spl + k];
                    let g = gt[k];
                    o[0][k] = g * (v - std.v_black) * kp + (1.0 - g) * v * ks;
                }
            })
        },
        || match std.color {
            ColorSystem::Ntsc | ColorSystem::Pal => qam_demod(std, st, frame, abs0, ras, &c[..n]),
            ColorSystem::Secam => secam_demod(std, st, frame, ras, &c[..n]),
        },
    )
    .1;
    let pb = by.iter().map(|v| v * C_WHITE / 1.772).collect();
    let pr = ry.iter().map(|v| v * C_WHITE / 1.402).collect();
    [yc, pb, pr]
}

/// The phase wrapped to −π … π.
fn wrap(x: f64) -> f64 {
    (x + PI).rem_euclid(2.0 * PI) - PI
}

/// NTSC / PAL: the bursts measured (in parallel), the loops run line by line (APC, ACC,
/// killer, PAL's flip-flop), the lines demodulated (in parallel); PAL's delay line (the line's
/// U, V averaged with the line before: hue errors cancel). Returns B − Y, R − Y (0 … 1 units).
fn qam_demod(std: &Standard, st: &mut DecState, frame: u64, abs0: u64, ras: &Raster, c: &[f32]) -> (Vec<f32>, Vec<f32>) {
    let spl = std.spl;
    let n = c.len();
    let lines = n / spl;
    let span = std.v_white - std.v_black;
    let pal = std.color == ColorSystem::Pal;
    let (b0, b1) = burst_window(std);
    // the burst's middle (its rise and fall left out)
    let m = ((b1 - b0) / 4).max(1);
    let (w0, w1) = (b0 + m, b1.saturating_sub(m).max(b0 + m + 1));
    let tab = sc_table(std, std.fsc);
    let tables = Tables::new(std, frame);
    // 1. each line's burst phasor (pc, ps): A·cos(φ + β) read against the reference
    let bursts: Vec<Option<(f64, f64)>> = (0..lines)
        .into_par_iter()
        .map(|i| {
            let (_, _, li) = tables.at(std, frame, i, ras.off);
            if !li.burst {
                return None;
            }
            let dt = ras.dt.get(i).copied().unwrap_or(0.0).round() as isize;
            let (lo, hi) = ((w0 as isize + dt).max(0) as usize, ((w1 as isize + dt).max(0) as usize).min(spl));
            if hi <= lo {
                return None;
            }
            let (c0, s0) = sc_at(std, abs0, i * spl, 0.0);
            let (mut pc, mut ps) = (0.0f64, 0.0f64);
            for k in lo..hi {
                let (tc, ts) = tab[k];
                let (co, s) = (c0 * tc - s0 * ts, s0 * tc + c0 * ts);
                let x = c[i * spl + k] as f64;
                pc += x * co as f64;
                ps += x * s as f64;
            }
            let cnt = (hi - lo) as f64;
            Some((2.0 * pc / cnt, 2.0 * ps / cnt))
        })
        .collect();
    // 2. the loops, line by line: (θ, gain, V switch) of each line
    let nominal = std.burst_amp as f64;
    let mut params = Vec::with_capacity(lines);
    for (i, b) in bursts.iter().enumerate() {
        let (lf, si, _) = tables.at(std, frame, i, ras.off);
        if pal {
            st.ff = -st.ff;
        }
        match *b {
            Some((pc, ps)) => {
                // the burst as A·cos(φ + β): NTSC β = 90° (+ the error), PAL 90° ∓ 45°
                let beta = (-ps).atan2(pc);
                let a = (pc * pc + ps * ps).sqrt();
                let meas = if pal {
                    // the reference is where two lines' bursts meet (their phasors summed);
                    // a field's first burst: the standard's sequence says which way it swings
                    let z = (pc, -ps);
                    let mean = match st.last_z {
                        Some(p) => (z.1 + p.1).atan2(z.0 + p.0),
                        None => beta + std.pal_vswitch(lf, si) as f64 * 0.25 * PI,
                    };
                    st.last_z = Some(z);
                    // the swing's sign against the flip-flop: it follows the bursts when they
                    // disagree for 6 lines (a V switch in the wrong phase)
                    let raw = if wrap(beta - mean) < 0.0 { 1.0 } else { -1.0 };
                    if raw == st.ff {
                        st.ffc = (st.ffc - 1).max(0);
                    } else {
                        st.ffc += 1;
                        if st.ffc > 6 {
                            st.ff = -st.ff;
                            st.ffc = 0;
                        }
                    }
                    wrap(mean - 0.5 * PI)
                } else {
                    wrap(beta - 0.5 * PI)
                };
                if !st.init {
                    st.init = true;
                    st.theta = meas;
                    st.amp = a;
                } else {
                    st.theta = wrap(st.theta + APC_K * wrap(meas - st.theta));
                    st.amp += ACC_K * (a - st.amp);
                }
                st.kill(st.amp < 0.2 * nominal);
            }
            None => {
                if pal {
                    st.last_z = None;
                }
            }
        }
        let gain = if st.init && st.amp > 1e-6 { st.kg * (nominal / st.amp).clamp(0.25, 4.0) / span as f64 } else { 0.0 };
        params.push((st.theta, gain as f32, if pal { st.ff as f32 } else { 1.0 }));
    }
    // 3. demodulation, line by line in parallel
    let mut u = vec![0.0f32; n];
    let mut v = vec![0.0f32; n];
    u.par_chunks_mut(spl).zip(v.par_chunks_mut(spl)).enumerate().for_each(|(i, (ul, vl))| {
        let Some(&(th, gain, alt)) = params.get(i) else { return };
        if gain == 0.0 {
            return;
        }
        let (c0, s0) = sc_at(std, abs0, i * spl, th);
        let line = &c[i * spl..(i + 1) * spl];
        for k in 0..spl {
            let (tc, ts) = tab[k];
            let (co, s) = (c0 * tc - s0 * ts, s0 * tc + c0 * ts);
            let x = 2.0 * line[k] * gain;
            ul[k] = x * s;
            vl[k] = alt * x * co;
        }
    });
    let h = lp_taps(CD_BW, std.fs, (2.0e-6 * std.fs) as usize | 1);
    let (u, v) = rayon::join(|| zero_phase(&u, &h), || zero_phase(&v, &h));
    // 4. PAL's delay line, gated to the picture, U → B − Y, V → R − Y
    let mut by = vec![0.0f32; n];
    let mut ry = vec![0.0f32; n];
    per_line(std, frame, ras, &mut [&mut by, &mut ry], |i, _, _, _, gt, o| {
        // (the line before averaged in when it had a picture; a field's first keeps its own)
        let had = pal && i > 0 && tables.at(std, frame, i - 1, ras.off).2.video.is_some();
        for k in 0..spl {
            let j = i * spl + k;
            let (uu, vv) = if had { (0.5 * (u[j] + u[j - spl]), 0.5 * (v[j] + v[j - spl])) } else { (u[j], v[j]) };
            o[0][k] = gt[k] * uu / 0.492_111;
            o[1][k] = gt[k] * vv / 0.877_283;
        }
    });
    (by, ry)
}

/// SECAM: the chroma mixed down around 4.33 MHz, its frequency read sample by sample (the
/// limiter: amplitude ignored); the line flip-flop checked against each line's rest carrier
/// on the back porch (Db 4.25 MHz, Dr 4.406), colour only once identified; de-emphasised,
/// band-limited; each line takes the other colour difference from the line before (the 1 H
/// store). Returns B − Y, R − Y.
fn secam_demod(std: &Standard, st: &mut DecState, frame: u64, ras: &Raster, c: &[f32]) -> (Vec<f32>, Vec<f32>) {
    let spl = std.spl;
    let n = c.len();
    let lines = n / spl;
    let fs = std.fs;
    let fm = 0.5 * (std.secam_fob + std.secam_for);
    // quadrature mix (the line's phase from its first sample) and low-pass (±1.2 MHz)
    let tab = sc_table(std, fm);
    let w = 2.0 * PI * fm / fs;
    let mut i_ = vec![0.0f32; n];
    let mut q_ = vec![0.0f32; n];
    i_.par_chunks_mut(spl).zip(q_.par_chunks_mut(spl)).enumerate().for_each(|(i, (il, ql))| {
        let p0 = (w * (i * spl) as f64).rem_euclid(2.0 * PI);
        let (c0, s0) = (p0.cos() as f32, p0.sin() as f32);
        for k in 0..il.len() {
            let (tc, ts) = tab[k];
            let x = c[i * spl + k];
            il[k] = x * (c0 * tc - s0 * ts);
            ql[k] = -x * (s0 * tc + c0 * ts);
        }
    });
    let h = lp_taps(1.2e6, fs, (1.6e-6 * fs) as usize | 1);
    let (i_, q_) = rayon::join(|| zero_phase(&i_, &h), || zero_phase(&q_, &h));
    let freq = |j: usize| -> f64 {
        if j == 0 {
            return fm;
        }
        let (a, b) = ((i_[j] as f64, q_[j] as f64), (i_[j - 1] as f64, q_[j - 1] as f64));
        // arg(z_j · conj(z_{j-1}))
        let re = a.0 * b.0 + a.1 * b.1;
        let im = a.1 * b.0 - a.0 * b.1;
        fm + im.atan2(re) * fs / (2.0 * PI)
    };
    let (b0, b1) = burst_window(std);
    let tables = Tables::new(std, frame);
    // 1. each line's rest carrier (the back porch's middle)
    let rests: Vec<Option<f64>> = (0..lines)
        .into_par_iter()
        .map(|i| {
            let (_, _, li) = tables.at(std, frame, i, ras.off);
            if !li.burst {
                return None;
            }
            let dt = ras.dt.get(i).copied().unwrap_or(0.0).round() as isize;
            let (r0, r1) = (b0 + (b1 - b0) / 4, b1 - (b1 - b0) / 4);
            let (lo, hi) = ((r0 as isize + dt).max(1) as usize, ((r1 as isize + dt).max(1) as usize).min(spl));
            (hi > lo).then(|| (lo..hi).map(|k| freq(i * spl + k)).sum::<f64>() / (hi - lo) as f64)
        })
        .collect();
    // 2. the flip-flop and the identification, line by line
    let mut params: Vec<(bool, f32, bool)> = Vec::with_capacity(lines);
    for r in &rests {
        st.sff = !st.sff;
        let Some(rest) = *r else {
            params.push((st.sff, st.kg as f32, false));
            continue;
        };
        let (fe, fo) = if st.sff { (std.secam_fob, std.secam_for) } else { (std.secam_for, std.secam_fob) };
        if (rest - fe).abs() < SID_TOL {
            st.sid = (st.sid + 1).min(SID_MAX);
            st.sffc = (st.sffc - 1).max(0);
        } else if (rest - fo).abs() < SID_TOL {
            // SECAM, the flip-flop in the wrong phase: turned after 4 such lines
            st.sid = (st.sid + 1).min(SID_MAX);
            st.sffc += 1;
            if st.sffc > 4 {
                st.sff = !st.sff;
                st.sffc = 0;
            }
        } else {
            st.sid = (st.sid - 4).max(0);
        }
        // colour on once identified, off again under the lower mark
        let on = if st.sid >= SID_ON { true } else if st.sid < SID_OFF { false } else { st.kc <= KILL_N };
        st.kill(!on);
        params.push((st.sff, st.kg as f32, true));
    }
    // 3. the discriminator and de-emphasis, line by line in parallel
    let mut d = vec![0.0f32; n];
    d.par_chunks_mut(spl).enumerate().for_each(|(i, dl)| {
        let Some(&(db, _, has)) = params.get(i) else { return };
        if !has {
            return;
        }
        let (f0, df) = if db { (std.secam_fob, std.secam_dfob) } else { (std.secam_for, std.secam_dfor) };
        let mut de = Biquad::lead_lag(255e3, 85e3, fs);
        let dt = ras.dt.get(i).copied().unwrap_or(0.0).round() as isize;
        let k0 = ((b0 as isize + dt).max(0) as usize).min(spl);
        for k in k0..spl {
            dl[k] = de.tick(((freq(i * spl + k) - f0) / df) as f32);
        }
    });
    let h2 = lp_taps(CD_BW, fs, (2.0e-6 * fs) as usize | 1);
    let d = zero_phase(&d, &h2);
    // 4. this line's colour difference, the other from the line before (when it has one)
    let mut by = vec![0.0f32; n];
    let mut ry = vec![0.0f32; n];
    per_line(std, frame, ras, &mut [&mut by, &mut ry], |i, li, _, _, gt, o| {
        let Some(&(db, kg, has)) = params.get(i) else { return };
        if li.video.is_none() || !has || kg == 0.0 {
            return;
        }
        let prev = (i > 0 && params[i - 1].2 && params[i - 1].0 != db).then(|| i - 1);
        for k in 0..spl {
            let j = i * spl + k;
            let own = d[j];
            let other = prev.map_or(0.0, |p| d[p * spl + k]);
            let (dbv, drv) = if db { (own, other) } else { (other, own) };
            o[0][k] = kg * gt[k] * dbv / 1.505;
            o[1][k] = kg * gt[k] * drv / -1.902;
        }
    });
    (by, ry)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    /// A component frame of one colour (R, G, B) in the picture, sync on Y, lines `late`
    /// samples late (as a deck's output comes back).
    fn comp_frame(std: &Standard, rgb: (f32, f32, f32), late: usize) -> (Vec<f32>, Vec<f32>, Vec<f32>, f32, f32, f32) {
        let n = std.samples_per_frame();
        let spl = std.spl;
        let table = std.line_table(0);
        let (r, g, b) = rgb;
        let yy = 0.299 * r + 0.587 * g + 0.114 * b;
        let (pb0, pr0) = ((b - yy) / 1.772 * C_WHITE, (r - yy) / 1.402 * C_WHITE);
        let mut y = vec![0.0f32; n];
        let mut pb = vec![0.0f32; n];
        let mut pr = vec![0.0f32; n];
        let mut gl = vec![0.0f32; spl];
        let sw = (std.hsync_w * std.fs) as usize;
        for (i, li) in table.iter().enumerate() {
            gate_line(std, li, late as f32, &mut gl);
            for k in 0..spl {
                let j = i * spl + k;
                if k >= std.lead + late && k < std.lead + late + sw {
                    y[j] = C_SYNC;
                }
                y[j] += gl[k] * C_WHITE * yy;
                pb[j] = gl[k] * pb0;
                pr[j] = gl[k] * pr0;
            }
        }
        (y, pb, pr, C_WHITE * yy, pb0, pr0)
    }

    /// The picture's middle (lines 100–200, 100 samples about the centre): mean of each buffer.
    fn mid_mean(std: &Standard, bufs: &[&[f32]]) -> Vec<f32> {
        let spl = std.spl;
        let table = std.line_table(0);
        let (a, e) = ((std.lead as f64 + std.active_start * std.fs) as usize, (std.lead as f64 + std.active_end * std.fs) as usize);
        let mid = (a + e) / 2;
        let mut s = vec![0.0f32; bufs.len()];
        let mut cnt = 0.0f32;
        for (i, li) in table.iter().enumerate().take(200).skip(100) {
            if li.video.is_none() {
                continue;
            }
            for k in mid - 50..mid + 50 {
                for (q, b) in bufs.iter().enumerate() {
                    s[q] += b[i * spl + k];
                }
                cnt += 1.0;
            }
        }
        s.iter().map(|v| v / cnt).collect()
    }

    /// Component in → the deck's Y/C → component out, no tape between: colour bars come back
    /// within 3 % of their colour differences (NTSC, PAL, SECAM), the luma within 1 %; also
    /// with the lines 3 samples late (the gates follow the H edges).
    #[test]
    fn component_round_trip() {
        for sys in [System::NtscM, System::PalBG, System::SecamL] {
            for late in [0usize, 3] {
                let std = Standard::new(sys);
                let n = std.samples_per_frame();
                let (y, pb, pr, y0, pb0, pr0) = comp_frame(&std, (0.6, 0.2, 0.4), late);
                let mut st = DecState::default();
                for frame in 0..3u64 {
                    let abs0 = frame * n as u64;
                    let ras = raster(&std, &y, C_SYNC);
                    // (the test frame has H sync only: no vertical sync to place it by, `off` 0)
                    assert_eq!(ras.off, 0, "{sys:?}: raster");
                    assert!(ras.dt.iter().skip(30).take(200).all(|d| (d - late as f32).abs() < 0.6), "{sys:?}: H edges");
                    let (ys, cs) = comp_to_yc(&std, frame, abs0, &ras, &y, &pb, &pr);
                    let ras2 = raster(&std, &ys, std.v_sync);
                    let [y2, pb2, pr2] = yc_to_comp(&std, &mut st, frame, abs0, &ras2, &ys, &cs);
                    let m = mid_mean(&std, &[&y2, &pb2, &pr2]);
                    eprintln!("{sys:?} late {late} frame {frame}: Y {:.4} ({y0:.4}), Pb {:.4} ({pb0:.4}), Pr {:.4} ({pr0:.4})", m[0], m[1], m[2]);
                    assert!((m[0] - y0).abs() < 0.01 * C_WHITE, "{sys:?}: Y {}", m[0]);
                    assert!((m[1] - pb0).abs() < 0.03 * C_WHITE * 0.5 && (m[2] - pr0).abs() < 0.03 * C_WHITE * 0.5, "{sys:?}: Pb {} / {pb0}, Pr {} / {pr0}", m[1], m[2]);
                }
            }
        }
    }

    /// Chroma of noise alone (no burst, no SECAM carrier): the killer / the identification
    /// leaves no colour by the second frame (NTSC, PAL, SECAM).
    #[test]
    fn no_colour_from_noise() {
        for sys in [System::NtscM, System::PalBG, System::SecamL] {
            let std = Standard::new(sys);
            let n = std.samples_per_frame();
            let (y, pb, pr, ..) = comp_frame(&std, (0.5, 0.5, 0.5), 0);
            let (ys, _) = comp_to_yc(&std, 0, 0, &raster(&std, &y, C_SYNC), &y, &pb, &pr);
            let mut rng = ntsc_base::dsp::Rng(0x9E37_79B9_7F4A_7C15);
            let mut st = DecState::default();
            let mut last = 0.0f32;
            for frame in 0..3u64 {
                let c: Vec<f32> = (0..n).map(|_| 0.05 * rng.gauss()).collect();
                let ras = raster(&std, &ys, std.v_sync);
                let [_, pb2, pr2] = yc_to_comp(&std, &mut st, frame, frame * n as u64, &ras, &ys, &c);
                last = (pb2.iter().chain(&pr2).map(|v| v * v).sum::<f32>() / (2 * n) as f32).sqrt();
                eprintln!("{sys:?} frame {frame}: colour rms {last:.5}");
            }
            assert!(last < 1e-3, "{sys:?}: colour from noise, rms {last}");
        }
    }

    /// Sync and picture by the gate: a picture just below black stays picture (no 7.5 IRE jump
    /// at 0 V), the sync outside the picture is scaled to the other side's.
    #[test]
    fn sync_by_position() {
        let std = Standard::new(System::NtscM);
        let spl = std.spl;
        let (mut y, pb, pr, ..) = comp_frame(&std, (0.0, 0.0, 0.0), 0);
        // a line's picture at −2 mV and +2 mV
        let mid = (std.lead as f64 + 0.5 * (std.active_start + std.active_end) * std.fs) as usize;
        for k in mid - 100..mid {
            y[150 * spl + k] = -0.002;
        }
        for k in mid..mid + 100 {
            y[150 * spl + k] = 0.002;
        }
        let ras = raster(&std, &y, C_SYNC);
        let (ys, _) = comp_to_yc(&std, 0, 0, &ras, &y, &pb, &pr);
        let (lo, hi) = (ys[150 * spl + mid - 50], ys[150 * spl + mid + 50]);
        let step = (hi - lo) / (std.v_white - std.v_black) * 100.0;
        assert!((step - 0.4 / 0.7 * 100.0 * 0.01).abs() < 0.2, "the 4 mV step reads {step} IRE");
        // the sync tip
        let tip = ys[150 * spl + std.lead + 20];
        assert!((tip - std.v_sync).abs() < 0.01, "sync tip {tip}");
    }
}
