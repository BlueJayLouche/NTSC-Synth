//! Studio timing / level correction: digital **time-base corrector** (TBC,
//! with frame store) and **processing amplifier** (proc amp).
//!
//! # Time-base corrector (`Tbc`, id `"tbc"`)
//! A helical-scan VTR (or a Laserdisc, a satellite feed…) delivers video
//! whose time base wanders: line-rate jitter, drum/capstan wow, a skew jump
//! at every head switch, "flagging" at the top of the field. A TV set's H
//! oscillator can follow some of that, a broadcast chain cannot. A digital
//! TBC digitises the input against its own sync, writes it into memory and
//! reads it out with a crystal-stable reference timing. This module models
//! such a frame-store TBC on the sampled waveform:
//!
//! 1. **Input sync separator** — its own slicer (4-sample boxcar ≈ 0.25 µs,
//!    nulls the subcarrier at 4·fsc) at 50 % between the measured sync tip and
//!    blanking level (sync AGC with re-seeding), hysteresis, sub-sample edge
//!    timing by linear interpolation, pulse classification (equalising / H /
//!    broad), vertical detection (first broad pulse of a field).
//! 2. **Line tracker** — an H flywheel predicts every line start; the nearest
//!    measured leading edge within the *correction window* becomes the line's
//!    0H. The line number comes from counting lines, re-synchronised at every
//!    vertical interval (field parity = whether the first broad pulse falls on
//!    a line start or at mid-line). Lines without a usable edge are flagged.
//! 3. **Write side (resampler)** — each input line is resampled from its
//!    measured 0H to the next one (linear stretch = luma velocity
//!    compensation) onto the standard sample grid with an 8-tap windowed-sinc
//!    (Lanczos-4, 256 phases) interpolator, in 32-sample runs of constant
//!    phase (vectorised; ≤ 2 ns timing error), rayon over lines. The line is
//!    DC-restored (back-porch clamp), its burst is measured (phasor against a
//!    canonical subcarrier), and dropouts are detected (luma excursions far
//!    outside the legal range, e.g. FM-demodulator spikes of a tape dropout).
//! 4. **Frame store** — 4 frames of memory. Output frames are read with a
//!    constant delay (1 frame, or 2 when the input frame boundary is close to
//!    the block boundary; a frame is repeated/skipped only if the input frame
//!    rate differs — frame-synchroniser behaviour). *Freeze* stops writing.
//! 5. **Read side** — the output is perfectly stable and frame-aligned to the
//!    block (line L at (L−1)·spl, 0H at `lead`) with **regenerated** sync,
//!    blanking and burst from the TBC's own reference. The picture area (and,
//!    optionally, VBI data lines) comes from memory.
//! 6. **Colour TBC** — after the luma correction the chroma still carries the
//!    residual phase error 2π·fsc·Δt of each line (and the colour framing of
//!    the input does not match the output's subcarrier sequence). The stored
//!    burst phasor gives the error ε per line; the chroma of the line (complex
//!    band-pass = analytic signal) is rotated so that it is locked to the
//!    regenerated burst, interpolating ε from this burst to the next line's
//!    burst (chroma velocity compensation). PAL: the V-switch state of every
//!    input line is identified from the ±45° burst swing; when it differs from
//!    the output line's V-switch the chroma is demodulated, conjugated (V
//!    flipped) and remodulated. SECAM: FM chroma passes through with timing
//!    correction only (no burst, receiver idents from the rest carrier).
//! 7. **Dropout compensation** — unusable lines (no sync / outside window) are
//!    replaced from the previous frame (or previous line); dropout segments
//!    inside a line are replaced segment-wise from the donor line, which is
//!    re-phased for its own chroma so colour stays correct.
//!
//! Parameters: `window` correction window (max. jump of a line's sync edge vs
//! the flywheel; beyond it the line is unusable), `doc` dropout compensation
//! (off / previous line / previous frame), `do_level` dropout detector
//! threshold, `chroma` colour correction (off = "dub" mode: the input burst is
//! passed with the chroma), `vbi` pass VBI data lines (CC, VITS, teletext…),
//! `freeze` frame freeze, `delay` extra output delay (frames).
//!
//! # Processing amplifier (`ProcAmp`, id `"procamp"`)
//! Works on the composite waveform like a studio proc amp: separates sync
//! (same slicer), measures every line's back-porch (blanking) level as its
//! reference, measures the burst
//! per line (and the PAL V-switch from the burst swing), then: video gain
//! (around blanking), black level / pedestal, chroma gain and hue (rotation of
//! the band-pass chroma relative to the burst; PAL rotates ±hue by V-switch so
//! the result is a true U/V rotation), sync amplitude, burst amplitude, white
//! and black clips, optional regeneration of sync (clean edges at the measured
//! times, nominal shape) and burst (clean burst at the measured phase).
//! It runs with a one-frame delay (the frame is processed when the next one
//! has arrived, so every line has its look-ahead) which keeps the output
//! frame-aligned. All controls neutral = transparent.

use ntsc_base::dsp::{bandpass, carrier_tables, fir, fir_sym, rc_step, wrap_pi};
use ntsc_base::stage::{wire, Block, Ctx, Param, ParamSet, Stage};
use ntsc_base::standard::{ColorSystem, LineInfo, Pulse as LPulse, Scan, Standard};
use rayon::prelude::*;
use std::collections::VecDeque;
use std::f64::consts::PI;

// ===========================================================================
// Shared helpers: sync slicer, tables
// ===========================================================================

/// Boxcar length of the slicer pre-filter (samples): (v0.8.131) 8 ≈ 0.5 µs — a sync separator's
/// low-pass, a noisy tape's syncs still found (4, 0.25 µs, lost them at a VCR's noise 20) —,
/// nulls the subcarrier (two cycles: fs = 4 fsc for NTSC, ≈ 4 fsc for PAL).
const NBOX: usize = 8;
// (the boxcar's sum is written out for 8: `Slicer::run`)
const _: () = assert!(NBOX == 8);

/// (v0.8.131) The first index from `i` where `y` is below `lim` (`below`) or above it: 16 samples
/// tested at a time (the test vectorises; a running compare stops at every sample), the one
/// found inside them after. Same result as `position`.
#[inline]
fn find_cross(y: &[f32], i: usize, below: bool, lim: f32) -> Option<usize> {
    const C: usize = 16;
    let mut k = i;
    while k + C <= y.len() {
        let c: &[f32; C] = y[k..k + C].try_into().unwrap();
        let hit = if below { c.iter().fold(false, |a, &v| a | (v < lim)) } else { c.iter().fold(false, |a, &v| a | (v > lim)) };
        if hit {
            break;
        }
        k += C;
    }
    y[k..].iter().position(|&v| if below { v < lim } else { v > lim }).map(|o| k + o)
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum PKind {
    Eq,
    H,
    Broad,
}

#[derive(Clone, Copy, Debug)]
struct SyncPulse {
    /// Leading (falling) edge, 50 % point, absolute sample index (fractional).
    t: f64,
    /// Width (samples).
    w: f64,
    kind: PKind,
}

/// Streaming sync separator: 50 % slicer with sync AGC (tip / blanking
/// levels measured on every H pulse), hysteresis, sub-sample edges.
struct Slicer {
    scan: u64,
    below: bool,
    fall_t: f64,
    tip: f32,
    blank: f32,
    last_broad: bool,
    pulses: VecDeque<SyncPulse>,
    /// Times of the first broad pulse of each vertical interval.
    vev: VecDeque<f64>,
    y: Vec<f32>,
}

impl Slicer {
    fn new(std: &Standard) -> Self {
        Slicer {
            scan: 0,
            below: false,
            fall_t: 0.0,
            tip: std.v_sync,
            blank: 0.0,
            last_broad: false,
            pulses: VecDeque::new(),
            vev: VecDeque::new(),
            y: Vec::new(),
        }
    }

    /// Mean of `buf` over absolute sample range [a, b) (clipped to the buffer).
    fn mean(buf: &[f32], b0: u64, a: f64, b: f64) -> Option<f32> {
        let a = (a.max(b0 as f64) as u64).saturating_sub(b0) as usize;
        let b = ((b.max(0.0) as u64).saturating_sub(b0) as usize).min(buf.len());
        if b <= a + 2 {
            return None;
        }
        Some(buf[a..b].iter().sum::<f32>() / (b - a) as f32)
    }

    /// Scan the stream up to the end of `buf` (`buf[0]` is absolute sample `b0`).
    fn run(&mut self, std: &Standard, buf: &[f32], b0: u64) {
        let end = b0 + buf.len() as u64;
        let start = self.scan.max(b0 + 16);
        if start >= end {
            return;
        }
        let fs = std.fs;
        // boxcar into scratch: y[i] = mean(x[n-NBOX+1..=n]), n = y0 + i — (v0.8.131) each
        // sample's eight summed whole (a running sum is a chain of dependent adds through every
        // sample, four times slower; this vectorises, and drifts by nothing)
        let y0 = start - 8;
        let n_y = (end - y0) as usize;
        self.y.resize(n_y, 0.0);
        {
            // (in chunks over the threads: each sample's sum stands alone)
            const CH: usize = 1 << 15;
            let x = &buf[(y0 - b0) as usize - (NBOX - 1)..];
            self.y[..n_y].par_chunks_mut(CH).enumerate().for_each(|(c, y)| {
                let x = &x[c * CH..];
                let m = y.len();
                let (x0, x1, x2, x3) = (&x[..m], &x[1..m + 1], &x[2..m + 2], &x[3..m + 3]);
                let (x4, x5, x6, x7) = (&x[4..m + 4], &x[5..m + 5], &x[6..m + 6], &x[7..m + 7]);
                for i in 0..m {
                    y[i] = (((x0[i] + x1[i]) + (x2[i] + x3[i])) + ((x4[i] + x5[i]) + (x6[i] + x7[i]))) * (1.0 / NBOX as f32);
                }
            });
        }
        let delay = (NBOX as f64 - 1.0) * 0.5;
        let min_w = 0.8e-6 * fs;
        let eq_max = 3.5e-6 * fs;
        let h_max = 12e-6 * fs;
        let mut thr = 0.5 * (self.tip + self.blank);
        let mut hyst = 0.15 * (self.blank - self.tip).abs().max(0.02);
        let mut nh = 0usize;
        let y = std::mem::take(&mut self.y);
        let cross = |n: usize, thr: f32, falling: bool| -> f64 {
            // walk back to the sample pair straddling thr
            let mut k = n;
            let lim = n.saturating_sub(8).max(1);
            while k > lim && ((y[k - 1] < thr) == falling) {
                k -= 1;
            }
            let (a, b) = (y[k - 1], y[k]);
            let f = if a != b { ((thr - a) / (b - a)) as f64 } else { 0.0 };
            (y0 + k as u64 - 1) as f64 + f.clamp(0.0, 1.0) - delay
        };
        let mut i = 8;
        while i < n_y {
            // jump to the next threshold crossing (simple compare loop)
            if !self.below {
                match find_cross(&y, i, true, thr - hyst) {
                    Some(o) => i = o,
                    None => break,
                }
                self.fall_t = cross(i, thr, true);
                self.below = true;
            } else {
                match find_cross(&y, i, false, thr + hyst) {
                    Some(o) => i = o,
                    None => break,
                }
                let rise = cross(i, thr, false);
                let w = rise - self.fall_t;
                self.below = false;
                if w >= min_w {
                    let kind = if w < eq_max {
                        PKind::Eq
                    } else if w < h_max {
                        PKind::H
                    } else {
                        PKind::Broad
                    };
                    let t = self.fall_t;
                    if kind == PKind::H {
                        nh += 1;
                        let tip = Self::mean(buf, b0, t + 1.0e-6 * fs, t + 3.5e-6 * fs);
                        let bl = Self::mean(buf, b0, t - 1.3e-6 * fs, t - 0.3e-6 * fs);
                        if let (Some(tp), Some(b)) = (tip, bl) {
                            self.tip += 0.05 * (tp - self.tip);
                            self.blank += 0.05 * (b - self.blank);
                            thr = 0.5 * (self.tip + self.blank);
                            hyst = 0.15 * (self.blank - self.tip).abs().max(0.02);
                        }
                    }
                    if kind == PKind::Broad && !self.last_broad {
                        self.vev.push_back(t);
                    }
                    self.last_broad = kind == PKind::Broad;
                    self.pulses.push_back(SyncPulse { t, w, kind });
                }
            }
            i += 1;
        }
        self.y = y;
        self.scan = end;
        // Re-seed the sync AGC if (almost) no H pulses were found over a long
        // stretch (weak / offset / crushed sync), like a sync-tip peak detector.
        let cnt = n_y - 8;
        let lines = cnt / std.spl;
        if lines >= 50 && nh < lines / 4 {
            // ((v0.8.131) from the signal's levels, not its extremes: the tip the 2 % point —
            // syncs fill ~7 % of a line —, blanking the 20 % point; the minimum was a noise or
            // dropout spike's, under which no sync crossed again: a VCR's search or a noisy
            // tape never locked)
            let mut lv: Vec<f32> = self.y[8..n_y].iter().step_by(4).copied().collect();
            lv.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let at = |q: f64| lv[((lv.len() - 1) as f64 * q) as usize];
            let (tip, bl) = (at(0.02), at(0.20));
            self.tip = tip;
            self.blank = if bl - tip > 0.05 { bl } else { tip + (self.blank - self.tip).abs().max(0.1) };
        }
    }

    fn trim(&mut self, before: f64) {
        while self.pulses.front().is_some_and(|p| p.t < before) {
            self.pulses.pop_front();
        }
        while self.vev.front().is_some_and(|&t| t < before) {
            self.vev.pop_front();
        }
    }
}

/// Fraction of a subcarrier cycle after `n` samples (exact rational, any sign).
#[inline]
fn sc_frac(std: &Standard, n: i128) -> f64 {
    let d = std.sc_den as i128;
    ((n * std.sc_num as i128).rem_euclid(d)) as f64 / d as f64
}

/// PAL V-switch of canonical/global line index g (same rule as `pal_vswitch`).
#[inline]
fn alt_of(g: i64) -> i8 {
    if g.rem_euclid(2) == 0 { 1 } else { -1 }
}

/// Smooth gate (raised-cosine edges) between t0 and t1 (s, rel. 0H) over a line.
fn mk_gate(std: &Standard, t0: f64, t1: f64, rise: f64) -> (Vec<f32>, usize, usize) {
    let g: Vec<f32> = (0..std.spl)
        .map(|k| {
            let t = std.t_of(k as f64);
            (rc_step(t - t0, rise) - rc_step(t - t1, rise)) as f32
        })
        .collect();
    let a = g.iter().position(|&v| v != 0.0).unwrap_or(0);
    let b = g.iter().rposition(|&v| v != 0.0).map_or(0, |p| p + 1);
    (g, a, b)
}

/// Hann weights over sample range [a, b) and their sum.
fn hann(a: usize, b: usize) -> (usize, Vec<f32>, f32) {
    let n = b.saturating_sub(a).max(1);
    let w: Vec<f32> = (0..n).map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32).collect();
    let s = w.iter().sum::<f32>();
    (a, w, s)
}

/// Hilbert transformer half-taps for lags 1, 3, 5 (type III, odd taps
/// only), least-squares flat (±0.3 %) over 0.14…0.36·fs — the chroma band of
/// every standard here (fs ≈ 4·fsc). zi[n] = Σ a_k (c[n-m_k] − c[n+m_k]).
const HILB: [f32; 3] = [0.598_296, 0.118_213, 0.020_352];
const HM: usize = 5;

/// Chroma band-pass coefficients (real, symmetric, unity gain at fsc).
fn chroma_bp(std: &Standard) -> Vec<f32> {
    let taps = if std.scan == Scan::L625 { 51 } else { 41 };
    bandpass(std.fsc, 1.8e6, std.fs, taps)
}

/// Analytic chroma: zr = BPF(x) (real chroma), zi = Hilbert(zr), for n
/// output samples; `src` must hold n + 2·(taps/2 + HM) samples (the output
/// sample i is centred on src[i + taps/2 + HM]). Symmetric taps are paired
/// (half the multiplies); (v0.8.131) the band-pass's outputs kept in registers over its taps
/// and its zero taps left out (`dsp::fir_sym`: at fs = 4·fsc every other one), the Hilbert
/// transformer's three pairs summed in one pass (the same sums, in the same order).
fn analytic_chroma(src: &[f32], h: &[f32], n: usize, c: &mut Vec<f32>, zr: &mut Vec<f32>, zi: &mut Vec<f32>) {
    let m = h.len() / 2;
    let nc = n + 2 * HM;
    c.resize(nc, 0.0);
    fir_sym(&src[..nc + 2 * m], h, &mut c[..nc]);
    zr.resize(n, 0.0);
    zi.resize(n, 0.0);
    zr[..n].copy_from_slice(&c[HM..HM + n]);
    // zi[i] = Σ_k a_k (c[HM + i − l_k] − c[HM + i + l_k]), l = 1, 3, 5 (HM = 5)
    const _: () = assert!(HM == 5 && HILB.len() == 3);
    let (a0, a1, a2) = (HILB[0], HILB[1], HILB[2]);
    let (c4, c6, c2, c8, c0, c10) = (&c[4..4 + n], &c[6..6 + n], &c[2..2 + n], &c[8..8 + n], &c[..n], &c[10..10 + n]);
    let zi = &mut zi[..n];
    for i in 0..n {
        zi[i] = a0 * (c4[i] - c6[i]) + a1 * (c2[i] - c8[i]) + a2 * (c0[i] - c10[i]);
    }
}

/// (v0.8.131) g·cos θ_j and g·sin θ_j for θ_j = θ0 + w·j, j in 0..n: a table over one block of
/// `RB` samples and each block's start stepped on (f64) — no chain of dependent multiplies
/// through every sample (the loops that use it vectorise; the recurrence before cost ≈ 8
/// cycles a sample), and fewer steps to round.
fn rotor(th0: f64, w: f64, g: f64, n: usize, c: &mut Vec<f32>, s: &mut Vec<f32>) {
    const RB: usize = 32;
    let (mut tc, mut ts) = ([0.0f64; RB + 1], [0.0f64; RB + 1]);
    let (sr, si) = (w.cos(), w.sin());
    let (mut a, mut b) = (1.0f64, 0.0f64);
    for i in 0..=RB {
        tc[i] = a;
        ts[i] = b;
        let t = a * sr - b * si;
        b = a * si + b * sr;
        a = t;
    }
    let (br, bi) = (tc[RB], ts[RB]);
    let (mut qr, mut qi) = (g * th0.cos(), g * th0.sin());
    c.resize(n, 0.0);
    s.resize(n, 0.0);
    for (cb, sb) in c[..n].chunks_mut(RB).zip(s[..n].chunks_mut(RB)) {
        for (i, (cv, sv)) in cb.iter_mut().zip(sb.iter_mut()).enumerate() {
            *cv = (qr * tc[i] - qi * ts[i]) as f32;
            *sv = (qr * ts[i] + qi * tc[i]) as f32;
        }
        let t = qr * br - qi * bi;
        qi = qr * bi + qi * br;
        qr = t;
    }
}

// ===========================================================================
// TBC
// ===========================================================================

/// Frames of memory. (v0.8.131: 4 → 5: a reference frame now starts anywhere in a block — the
/// genlock — and reads its last lines in the next block while the writer goes on.)
const NSLOT: usize = 5;
const NPH: usize = 256;
const KT: usize = 8;
const SEG: usize = 32;
/// (v0.8.131) An input frame can be shown from a reference frame starting at least this many
/// lines after the input frame's own start: the write side places a line once the next line,
/// the correction window and the interpolator's taps have come in (≈ 1.5 lines).
const PICK_MARGIN: f64 = 2.0;
/// (v0.8.131) …and a frame newer than the one shown is taken (a frame skipped) once it began
/// this many lines more before the reference frame.
const PICK_HYST: f64 = 8.0;
/// (v0.8.131) The recursive noise reducer at 100 %: where nothing moves, the output keeps
/// 15/16 of the previous frame (random noise −15 dB, as the strongest setting of the studio
/// units).
const NR_KMAX: f32 = 15.0 / 16.0;
/// (v0.8.131) The ACC follows the burst over this many lines (its loop's time constant): it
/// settles within the vertical interval after a VCR's head switch, and a line's burst noise
/// does not make the next line's colour flicker.
const ACC_LINES: f32 = 12.0;
/// (v0.8.131) The post-delay's interpolator needs this many samples of its input after the
/// output sample (the genlock's sub-line delay is never shorter).
const POST_MIN: f64 = 4.0;

/// (v0.8.131) Live values (`Stage::readout`) for the inspector's Module tab.
pub mod live {
    /// The output's reference: 0 internal, 1 the Ref input, 2 Ref wanted but no sync on it
    /// (internal).
    pub const GENLOCK: usize = 0;
    /// The input's delay through the store (lines; NaN before the first frame).
    pub const DELAY: usize = 1;
    /// The input taken: 0 composite, 1 S-Video, 2 component.
    pub const INPUT: usize = 2;
    /// The reference against the house raster: whole lines, H (µs), SC (°); NaN without one.
    pub const REF_V: usize = 3;
    pub const REF_H: usize = 4;
    pub const REF_SC: usize = 5;
    /// Picture lines the dropout compensator patched (wholly or in part) in the last frame.
    pub const DOC_LINES: usize = 6;
    /// Frames the synchroniser repeated or dropped since the stream started.
    pub const SLIPS: usize = 7;
    /// The colour path: 0 no colour found (black and white), 1 passed as it came (colour
    /// correction off, SECAM), 2 decoded against the burst and put on the output's subcarrier.
    pub const COLOUR: usize = 8;
    pub const LEN: usize = 9;
}

pub const INPUTS: &[&str] = &["Auto", "Composite", "S-Video", "Component"];
pub const GENLOCK: &[&str] = &["Auto", "Ref in", "Internal"];
pub const ADC_CLK: &[&str] = &["4× subcarrier", "3× subcarrier", "13.5 MHz (4:2:2)"];
pub const ADC_BITS: &[&str] = &["8 bit", "10 bit"];
/// (DPS-290's vertical Y/C delay: the chroma one line late to two early)
pub const YC_V: &[&str] = &["+1 line", "0", "−1 line", "−2 lines"];
pub const DOC_MODES: &[&str] = &["Off", "Previous line", "Previous frame"];
pub const DO_SRC: &[&str] = &["Detector", "RF dropout in", "Both"];
pub const DO_DELAY: &[&str] = &["0 H", "1 H (late pulse)"];
pub const FREEZE: &[&str] = &["Off", "Frame", "Field 1", "Field 2", "Strobe", "Film (3:2)"];
/// (DPS-290: 32 lines advanced, or 0 — the VCR on house timing)
pub const ADV: &[&str] = &["32 lines early", "0 lines (house)"];

#[derive(Clone)]
struct LineRec {
    /// Input frame index this record belongs to (-1 = empty).
    frame: i64,
    /// Canonical global line index (frame * lines + L - 1): defines the
    /// reference subcarrier phase the burst was measured against.
    g: i64,
    /// Whole line unusable (no sync / outside window / mostly dropout).
    bad: bool,
    /// Dropout segments (sample ranges in output geometry).
    drops: Vec<(u16, u16)>,
    burst_ok: bool,
    /// Burst phase error vs the canonical reference (rad, V-switch removed).
    eps: f32,
    /// V-switch of the input line (PAL), +1/-1 in canonical sign convention.
    alt: i8,
    /// Chroma gain restoring the chroma/burst ratio against the regenerated
    /// (nominal) burst: nominal / measured burst amplitude — this line's, and (v0.8.131) the
    /// ACC's, which follows it over `ACC_LINES`.
    cgain: f32,
    acc: f32,
    /// (v0.8.131) Held as luma and chroma apart (`Tbc::cstore`): S-Video / component in, or
    /// split by the 4:2:2 converter.
    yc: bool,
}

impl LineRec {
    fn empty() -> Self {
        LineRec { frame: -1, g: 0, bad: true, drops: Vec::new(), burst_ok: false, eps: 0.0, alt: 1, cgain: 1.0, acc: 1.0, yc: false }
    }
}

struct Job {
    rec: usize,
    t0: f64,
    r: f64,
    g: i64,
    frame: i64,
    sync_ok: bool,
    burst_line: bool,
    video_line: bool,
    /// Picture only in the first half of the line (625: line 623).
    first_half: bool,
}

struct JobRes {
    rec: usize,
    frame: i64,
    g: i64,
    sync_ok: bool,
    burst_line: bool,
    video_line: bool,
    drops: Vec<(u16, u16)>,
    bad: bool,
    b: (f32, f32),
    yc: bool,
}

/// (v0.8.131) The input converter (and the output's, which codes the same): its anti-alias
/// filter, its clock — the store's grid (4·fsc), or another one sampled and put back on it
/// (3·fsc burst-locked, 13.5 MHz line-locked) — and its codes. Composite coding as the
/// composite digital standards (SMPTE 244M: blanking 60, white 200 of 255; EBU: 64, 211),
/// 4:2:2 as Rec. 601 (black 16, white 235; colour differences around 128); 10 bit four times
/// as fine; the codes at each end are reserved (1 … 254, 4 … 1019), what lies beyond clips.
struct Adc {
    /// The input's coding (composite, or 4:2:2's luma): volts per code (and its inverse), the
    /// code of 0 V, the codes allowed.
    step: f32,
    inv: f32,
    zero: f32,
    lo: f32,
    hi: f32,
    /// The composite codes (the output's encoder and converters; a composite input's own in the
    /// composite modes): volts per code, its inverse, the code of 0 V; the chroma plane is coded
    /// with the same step around the mid code `czero`.
    ostep: f32,
    oinv: f32,
    ozero: f32,
    czero: f32,
    /// 4:2:2: volts per code of U and V (Cb / Cr on 225 codes about the mid code).
    ustep: f32,
    vstep: f32,
    /// Anti-alias low-pass (odd, symmetric) at the store's rate.
    aa: Vec<f32>,
    /// ADC samples per store sample when the clock is not the store's grid.
    ratio: Option<f64>,
    /// 3·fsc: the samples at fixed phases of the burst (else at fixed places after 0H).
    burst_locked: bool,
    /// 4:2:2: luma and chroma apart (a composite input split at the converter).
    split: bool,
}

impl Adc {
    fn new(std: &Standard, clk: usize, bits: usize) -> Self {
        let m = if bits == 1 { 4.0 } else { 1.0 };
        let vw = std.v_white;
        let span = std.v_white - std.v_black;
        let (ostep, ozero) = if std.scan == Scan::L525 { (vw / (140.0 * m), 60.0 * m) } else { (vw / (147.0 * m), 64.0 * m) };
        let (step, zero) = if clk == 2 {
            let s = span / (219.0 * m);
            (s, 16.0 * m - std.v_black / s)
        } else {
            (ostep, ozero)
        };
        // (U = 0.492 (B − Y), Cb = 0.564 (B − Y) on 224 codes for ±0.5; V = 0.877 (R − Y), Cr =
        // 0.713 (R − Y))
        let (ustep, vstep) = (0.8723 * span / (224.0 * m), 1.2300 * span / (224.0 * m));
        // SECAM has no subcarrier to lock to: its converters ran line-locked at PAL's clock
        let f_clk = if std.color == ColorSystem::Secam { 4_433_618.75 } else { std.fsc };
        let r = match clk {
            1 => 3.0 * f_clk,
            2 => 13.5e6,
            _ => 4.0 * f_clk,
        };
        // the filters: −6 dB at 0.40 of the clock, flat (±0.05 dB) to 0.35 (4·fsc NTSC: 5.0 MHz,
        // −2 dB at 5.5, −55 dB by 7 MHz); 13.5 MHz: at 0.44 (Rec. 601's luma filter, flat to
        // 5.75 MHz)
        let fc = (if clk == 2 { 0.44 } else { 0.40 } * r).min(0.46 * std.fs);
        let aa = crate::filt::lp_taps(fc, std.fs, 31);
        // a clock within 1 % of the store's grid (NTSC's 4·fsc is it; PAL's is 0.09 % off) is
        // taken as the grid itself; a faster one (NTSC-4.43's 4·fsc) samples more finely than
        // the store holds
        let ratio = (r < 0.99 * std.fs).then_some(r / std.fs);
        Adc {
            step,
            inv: 1.0 / step,
            zero,
            lo: m,
            hi: 256.0 * m - 1.0 - m,
            ostep,
            oinv: 1.0 / ostep,
            ozero,
            czero: 128.0 * m,
            ustep,
            vstep,
            aa,
            ratio,
            burst_locked: clk == 1 && std.color != ColorSystem::Secam,
            split: clk == 2,
        }
    }
    /// The luma / composite codes.
    fn luma(&self) -> Coder {
        Coder { inv: self.inv, zero: self.zero, lo: self.lo, hi: self.hi, step: self.step }
    }
    /// The composite codes (the output's converters).
    fn comp(&self) -> Coder {
        Coder { inv: self.oinv, zero: self.ozero, lo: self.lo, hi: self.hi, step: self.ostep }
    }
    /// The chroma plane's codes (the composite step about the mid code).
    fn chroma(&self) -> Coder {
        Coder { inv: self.oinv, zero: self.czero, lo: self.lo, hi: self.hi, step: self.ostep }
    }
    /// 4:2:2's colour differences through their codes.
    #[inline]
    fn qu(&self, u: f32) -> f32 {
        (rnd((u / self.ustep + self.czero).clamp(self.lo, self.hi)) - self.czero) * self.ustep
    }
    #[inline]
    fn qv(&self, v: f32) -> f32 {
        (rnd((v / self.vstep + self.czero).clamp(self.lo, self.hi)) - self.czero) * self.vstep
    }
    /// The input coding's range in volts (the converter clips there).
    fn range(&self) -> (f32, f32) {
        ((self.lo - self.zero) * self.step, (self.hi - self.zero) * self.step)
    }
}

/// (v0.8.131) What the inspector shows of the converter for these settings (`Adc` itself is
/// the stage's): its clock (Hz) and whether it is the store's grid, the samples it takes a line,
/// one code (volts), the codes' range (volts), the anti-alias filter's cut-off (Hz), and whether
/// the coding is 4:2:2's (else composite).
pub struct AdcFigures {
    pub clock_hz: f64,
    pub on_grid: bool,
    pub per_line: f64,
    pub lsb: f32,
    pub range: (f32, f32),
    pub aa_hz: f64,
    pub c422: bool,
}

pub fn adc_figures(std: &Standard, p: &ParamSet) -> AdcFigures {
    let (clk, bits) = (p.idx("adc_clk"), p.idx("adc_bits"));
    let a = Adc::new(std, clk, bits);
    let f_clk = if std.color == ColorSystem::Secam { 4_433_618.75 } else { std.fsc };
    let r = match clk {
        1 => 3.0 * f_clk,
        2 => 13.5e6,
        _ => 4.0 * f_clk,
    };
    AdcFigures { clock_hz: r, on_grid: a.ratio.is_none(), per_line: r / std.fh, lsb: a.step, range: a.range(), aa_hz: (if clk == 2 { 0.44 } else { 0.40 } * r).min(0.46 * std.fs), c422: a.split }
}

/// (v0.8.131) One coding — the inverse of a code's volts, the code of 0 V, the codes allowed, a
/// code's volts —, taken by value: a loop that codes keeps it in registers and vectorises
/// (read through a reference, its fields were fetched again after every store).
#[derive(Clone, Copy)]
struct Coder {
    inv: f32,
    zero: f32,
    lo: f32,
    hi: f32,
    step: f32,
}

impl Coder {
    /// A sample through the codes.
    #[inline]
    fn code(self, v: f32) -> f32 {
        (rnd((v * self.inv + self.zero).clamp(self.lo, self.hi)) - self.zero) * self.step
    }
}

/// Round to the nearest whole number (ties to even) for |x| < 2²²: the float's own rounding when
/// 1.5·2²³ is added (no libm call; vectorises).
#[inline]
fn rnd(x: f32) -> f32 {
    (x + 12_582_912.0) - 12_582_912.0
}

/// Which plane `adc_line` codes.
#[derive(Clone, Copy, PartialEq)]
enum Plane {
    Main,
    Chroma,
}

/// Per-thread scratch of the write side.
#[derive(Default)]
struct WScratch {
    t: Vec<f32>,
    q: Vec<f32>,
    c: Vec<f32>,
}

/// (v0.8.131) What the write side does to every line besides the time base.
struct WCfg<'a> {
    do_lvl: f32,
    /// The level detector on; the RF pulse taken (its delay, samples).
    det: bool,
    pulse: Option<usize>,
    /// The input comes as Y / C (S-Video, component); a composite input is split (4:2:2).
    yc_in: bool,
    adc: &'a Adc,
    /// PAL: the V-switch's sense against the canonical (the identification so far), for the
    /// burst-locked clock's grid.
    pal_sign: f32,
}

/// The input streams (`buf0` = absolute index of their first sample): luma (or composite),
/// chroma (Y / C inputs), the RF dropout pulse — the last two empty when not there.
struct Ins<'a> {
    y: &'a [f32],
    c: &'a [f32],
    d: &'a [f32],
    buf0: u64,
}

/// Per-thread scratch of the read side.
#[derive(Default)]
struct Scratch {
    c: Vec<f32>,
    g: Vec<f32>,
    zr: Vec<f32>,
    zi: Vec<f32>,
    sh: Vec<f32>,
    shc: Vec<f32>,
    /// (v0.8.131) The carrier's cos and sin over the analytic range (`rotor`).
    pc: Vec<f32>,
    ps: Vec<f32>,
}

/// A line decoded for the output (spl long): luma, colour differences (volts on the
/// composite's U / V axes) or the chroma as it came (`raw`: no colour correction).
#[derive(Default, Clone)]
struct Dec {
    y: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
    raw: Vec<f32>,
}

impl Dec {
    fn sized(spl: usize) -> Self {
        Dec { y: vec![0.0; spl], u: vec![0.0; spl], v: vec![0.0; spl], raw: vec![0.0; spl] }
    }
    fn copy_from(&mut self, o: &Dec, a: usize, b: usize) {
        self.y[a..b].copy_from_slice(&o.y[a..b]);
        self.u[a..b].copy_from_slice(&o.u[a..b]);
        self.v[a..b].copy_from_slice(&o.v[a..b]);
        self.raw[a..b].copy_from_slice(&o.raw[a..b]);
    }
    fn mix_from(&mut self, o: &Dec, a: usize, b: usize) {
        for k in a..b {
            self.y[k] = 0.5 * (self.y[k] + o.y[k]);
            self.u[k] = 0.5 * (self.u[k] + o.u[k]);
            self.v[k] = 0.5 * (self.v[k] + o.v[k]);
            self.raw[k] = 0.5 * (self.raw[k] + o.raw[k]);
        }
    }
}

/// How a line's chroma is handled on the way out.
#[derive(Clone, Copy, PartialEq)]
enum Path {
    /// Decoded against its burst, put back on the output's subcarrier (colour TBC).
    Colour,
    /// Passed as it came, with its own burst (colour correction off, SECAM).
    Raw,
    /// No colour: the luma at full band.
    Mono,
}

/// The lines a read takes from: the frame store, or the hold (freeze, strobe).
#[derive(Clone, Copy)]
struct Src<'a> {
    y: &'a [f32],
    c: &'a [f32],
    recs: &'a [LineRec],
}

/// (v0.8.131) A frame held for freeze / strobe / film (the store keeps being written).
struct Hold {
    y: Vec<f32>,
    c: Vec<f32>,
    recs: Vec<LineRec>,
    /// The input frame it was.
    frame: i64,
    /// The field the picture is made of, the other made from it (field freeze, film); None: both.
    field: Option<u8>,
    /// Its picture number (film: of the 3:2 / 2:2 cadence; else 0).
    pic: i64,
}

/// (v0.8.131) What the read side's first pass found for a raster line (see `process`).
#[derive(Clone, Copy, Default)]
struct LineMeta {
    /// Content to show (a gate and a usable source); its gate (index into `Tables::gates`),
    /// range, the picture gate's start; its line path.
    on: bool,
    gi: usize,
    ka: usize,
    kb: usize,
    ka_pic: usize,
    raw: bool,
    /// The comb may take it (one stored composite line on the colour path, no patches), its
    /// source frame and field (neighbours must share them), and the stored chroma's carrier:
    /// phase at `a`, step a sample, the ACC gain, the line's V-switch, the analytic range.
    comb: bool,
    frame: i64,
    field: u8,
    ph: f64,
    w: f64,
    cg: f32,
    alt: f32,
    a: usize,
    b: usize,
}

/// (v0.8.131) The genlock reference as measured on the Ref input: the whole lines and the H
/// edge (samples) it lags the house raster by, its subcarrier against the canonical one
/// (rad), PAL's V-switch against the canonical (±1).
#[derive(Clone, Copy)]
struct RefMeas {
    v: usize,
    h: f64,
    /// (none on a sync-only or black-and-white reference: the subcarrier runs on as it was)
    sc: Option<f64>,
    alt: Option<i8>,
}

struct Tables {
    spl: usize,
    lines: usize,
    lead: usize,
    /// Interpolator kernel per phase (taps at offsets -3..=4).
    ker: Vec<[f32; KT]>,
    /// Half-line sync templates [None, HSync, Eq, Broad] (as the generator).
    half: [Vec<f32>; 4],
    ltab: [Vec<LineInfo>; 2],
    /// Content gates: [Full, FirstHalf, SecondHalf] x [picture start, early start (burst area)].
    gates: Vec<(Vec<f32>, usize, usize)>,
    burst_env: Vec<f32>,
    brange: (usize, usize),
    s1: Vec<f32>,
    c1: Vec<f32>,
    bmeas: (usize, Vec<f32>, f32),
    clamp_w: (usize, Vec<f32>, f32),
    /// Picture area for dropout detection.
    act: (usize, usize),
    /// Chroma band-pass and its total half-length (band-pass + Hilbert).
    bp: Vec<f32>,
    hl: usize,
    /// Burst-centre sample (velocity compensation reference).
    kc: f64,
    /// (v0.8.131) Picture row → line index (0-based), and each line's field.
    row_line: Vec<usize>,
    field: Vec<u8>,
}

impl Tables {
    fn new(std: &Standard) -> Self {
        let spl = std.spl;
        let half = spl / 2;
        // Lanczos-4 windowed sinc, normalised per phase
        let ker: Vec<[f32; KT]> = (0..=NPH)
            .map(|p| {
                let f = p as f64 / NPH as f64;
                let mut k = [0.0f64; KT];
                for (j, v) in k.iter_mut().enumerate() {
                    let x = (j as f64 - 3.0) - f;
                    let s = |x: f64| if x.abs() < 1e-9 { 1.0 } else { (PI * x).sin() / (PI * x) };
                    *v = if x.abs() < 4.0 { s(x) * s(x / 4.0) } else { 0.0 };
                }
                let sum: f64 = k.iter().sum();
                let mut o = [0.0f32; KT];
                for j in 0..KT {
                    o[j] = (k[j] / sum) as f32;
                }
                o
            })
            .collect();
        let mk_pulse = |w: f64| -> Vec<f32> {
            (0..half)
                .map(|j| {
                    let t = std.t_of(j as f64);
                    (std.v_sync as f64 * (rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise))) as f32
                })
                .collect()
        };
        let hh = 1.0 / std.fh;
        let secam = std.color == ColorSystem::Secam;
        let early = if secam { std.burst_start - 0.05e-6 } else { std.burst_start - 0.4e-6 };
        let r = std.blank_rise;
        let gates = vec![
            mk_gate(std, std.active_start, std.active_end, r),
            mk_gate(std, std.active_start, hh * 0.5, r),
            mk_gate(std, hh * 0.5 + 6.6e-6, std.active_end, r),
            mk_gate(std, early, std.active_end, r),
            mk_gate(std, early, hh * 0.5, r),
            mk_gate(std, hh * 0.5 + 6.6e-6, std.active_end, r),
        ];
        let b0 = std.burst_start;
        let b1 = b0 + std.burst_cycles / std.fsc;
        let burst_env: Vec<f32> =
            (0..spl).map(|k| (rc_step(std.t_of(k as f64) - b0, std.burst_rise) - rc_step(std.t_of(k as f64) - b1, std.burst_rise)) as f32).collect();
        let br0 = burst_env.iter().position(|&v| v != 0.0).unwrap_or(0);
        let br1 = burst_env.iter().rposition(|&v| v != 0.0).map_or(0, |p| p + 1);
        let (s1, c1) = carrier_tables(std.sc_num, std.sc_den, spl);
        let ks = |t: f64| (t * std.fs + std.lead as f64).round().max(0.0) as usize;
        let bmeas = hann(ks(b0 + 0.35e-6), ks(b1 - 0.35e-6));
        let clamp_w = if secam {
            hann(ks(std.hsync_w + 0.3e-6), ks(std.burst_start - 0.1e-6))
        } else {
            hann(ks(b1 + 0.4e-6), ks(std.active_start - 0.3e-6))
        };
        let bp = chroma_bp(std);
        let hl = bp.len() / 2 + HM;
        let ltab = [std.line_table(0), std.line_table(1)];
        let rows = ltab[0].iter().filter_map(|l| l.video.map(|v| v.0)).max().map_or(0, |m| m + 1);
        let mut row_line = vec![usize::MAX; rows];
        for (i, l) in ltab[0].iter().enumerate() {
            if let Some((r, _)) = l.video {
                row_line[r] = i;
            }
        }
        let field = (1..=std.lines).map(|l| std.field_of(l) as u8).collect();
        Tables {
            spl,
            lines: std.lines,
            lead: std.lead,
            ker,
            half: [vec![0.0; half], mk_pulse(std.hsync_w), mk_pulse(std.eq_w), mk_pulse(std.broad_w)],
            ltab,
            gates,
            burst_env,
            brange: (br0, br1),
            s1,
            c1,
            bmeas,
            clamp_w,
            act: (ks(std.active_start + 0.3e-6), ks(std.active_end - 0.3e-6)),
            bp,
            hl,
            kc: (b0 + b1) * 0.5 * std.fs + std.lead as f64,
            row_line,
            field,
        }
    }
}

/// Fill `o[k]` = `x` at store position `k − sh` (Lanczos-4), k over `o`'s range starting at
/// `k0`; outside the line: 0.
fn shifted(tb: &Tables, x: &[f32], sh: f64, k0: usize, o: &mut [f32]) {
    let p = k0 as f64 - sh;
    let mut i = p.floor();
    let mut ph = ((p - i) * NPH as f64).round() as usize;
    if ph >= NPH {
        ph -= NPH;
        i += 1.0;
    }
    let h = &tb.ker[ph];
    let base = i as isize - 3; // x index of tap 0 for o[0]
    let n = o.len();
    o.fill(0.0);
    for (j, &hj) in h.iter().enumerate() {
        let s = base + j as isize;
        // o[m] += hj * x[s + m] for 0 <= s + m < x.len()
        let m0 = (-s).max(0) as usize;
        let m1 = ((x.len() as isize - s).max(0) as usize).min(n);
        if m1 > m0 {
            let xs = &x[(s + m0 as isize) as usize..(s + m1 as isize) as usize];
            for (y, &v) in o[m0..m1].iter_mut().zip(xs) {
                *y += hj * v;
            }
        }
    }
}

/// (v0.8.131) A block's output delayed by `d` samples (≥ `POST_MIN`, < a line + `POST_MIN`): whole
/// samples from the history, the fraction by the Lanczos-4 interpolator. `hist` keeps the
/// block's tail.
fn post_delay(ker: &[[f32; KT]], x: &mut [f32], hist: &mut Vec<f32>, d: f64) {
    let n = x.len();
    let di = d.floor() as usize;
    let f = d - di as f64;
    let hn = di + KT;
    if hist.len() != hn {
        // (a new delay: the history re-made from what there is; the step is the re-timing's)
        let mut h = vec![0.0f32; hn];
        let k = hist.len().min(hn);
        h[hn - k..].copy_from_slice(&hist[hist.len() - k..]);
        *hist = h;
    }
    let mut ext = Vec::with_capacity(hn + n);
    ext.extend_from_slice(hist);
    ext.extend_from_slice(x);
    if f < 1e-6 {
        // y[m] = ext[hn + m − di]
        x.copy_from_slice(&ext[hn - di..hn - di + n]);
    } else {
        // position m − d = (m − di − 1) + (1 − f): taps at (m − di − 1) − 3 … + 4
        let mut ph = ((1.0 - f) * NPH as f64).round() as usize;
        let mut off = hn as isize - di as isize - 1 - 3;
        if ph >= NPH {
            ph -= NPH;
            off += 1;
        }
        // (x[m] = Σ_j h[j]·ext[off + j + m]: `dsp::fir`, the same tap-order sums, in chunks over
        // the threads)
        let h = ker[ph];
        const CH: usize = 1 << 14;
        let off = off as usize;
        x.par_chunks_mut(CH).enumerate().for_each(|(c, xs)| {
            let o = off + c * CH;
            fir(&ext[o..o + xs.len() + KT - 1], &h, xs);
        });
    }
    let tail = ext.len() - hn;
    hist.copy_from_slice(&ext[tail..]);
}

/// (v0.8.131) The reference on the Ref input: vertical (first broad pulse), H (the sync edges'
/// median), subcarrier (the bursts against the canonical carrier; PAL: their swing gives the
/// V-switch). None: no vertical sync found.
fn measure_ref(std: &Standard, tb: &Tables, x: &[f32], abs0: u64) -> Option<RefMeas> {
    let spl = std.spl;
    let lines = x.len() / spl;
    if lines < std.lines {
        return None;
    }
    // (sliced at half its own sync tip — the lines' lowest, their median — so a 4 V sync as a
    // 0.3 V one; nothing near the standard's tip: no sync)
    let mut tips: Vec<f32> = x.chunks_exact(spl).map(|l| l.iter().cloned().fold(f32::MAX, f32::min)).collect();
    tips.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let tip = tips[tips.len() / 2];
    if tip > 0.5 * std.v_sync {
        return None;
    }
    let thr = 0.5 * tip;
    let hold = (1e-6 * std.fs) as usize;
    // H: each line's first falling edge held under the threshold 1 µs, against 0H
    let mut hs: Vec<f64> = (0..lines)
        .filter_map(|i| {
            let l = &x[i * spl..(i + 1) * spl];
            (1..spl - hold).find(|&k| l[k - 1] >= thr && l[k] < thr && l[k..k + hold].iter().all(|&v| v < thr)).map(|k| {
                let f = ((l[k - 1] - thr) / (l[k - 1] - l[k])) as f64;
                let e = (k - 1) as f64 + f - std.lead as f64;
                // (an edge late in its buffer line: the next line's, early)
                if e > 0.5 * spl as f64 { e - spl as f64 } else { e }
            })
        })
        .collect();
    if hs.len() < lines / 2 {
        return None;
    }
    hs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let h = hs[hs.len() / 2];
    // V: the first broad pulse's half-line (H removed), the field it starts
    let min_run = (0.6 * std.broad_w * std.fs) as usize;
    let half = spl as f64 / 2.0;
    let mut run = 0usize;
    let mut v = None;
    for (k, &s) in x.iter().enumerate() {
        if s < thr {
            run += 1;
            if run == min_run {
                let st = (k + 1 - run) as f64;
                let hh = ((st - std.lead as f64 - h) / half).round() as i64;
                let lines2 = 2 * std.lines as i64;
                for f in 0..2 {
                    let d = (hh - std.broad_h[f] as i64).rem_euclid(lines2);
                    if d % 2 == 0 {
                        v = Some((d / 2) as usize % std.lines);
                        break;
                    }
                }
                break;
            }
        } else {
            run = 0;
        }
    }
    let v = v?;
    // SC: the bursts of the reference's picture lines (its line 30 … 230 of each field), those
    // at least 0.3 of the nominal burst (a sync-only reference's noise there is no burst)
    let (mut sc, mut alt) = (None, None);
    if std.color != ColorSystem::Secam {
        let (ba, ref bw, _) = tb.bmeas;
        let hi = h.round() as isize;
        let mut acc = (0.0f64, 0.0f64);
        let mut raws: Vec<(i64, f64)> = Vec::new();
        for i in 0..lines {
            let lr = (i + std.lines - v) % std.lines;
            let fl = lr % (std.lines / 2);
            if !(30..230).contains(&fl) {
                continue;
            }
            let st = i as isize * spl as isize + ba as isize + hi;
            if st < 0 || st as usize + bw.len() > x.len() {
                continue;
            }
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (j, &w) in bw.iter().enumerate() {
                let n = st as usize + j;
                let th = 2.0 * PI * std.sc_phase(abs0 + n as u64);
                let s = (x[n] * w) as f64;
                re += s * th.cos();
                im -= s * th.sin();
            }
            // −j b: the NTSC burst on the real axis
            let (pr, pi) = (im, -re);
            let m = (pr * pr + pi * pi).sqrt();
            // (the window's sum of a nominal burst: amplitude × Σ w / 2)
            let wsum: f64 = bw.iter().map(|&w| w as f64).sum();
            if m < 0.3 * std.burst_amp as f64 * wsum * 0.5 {
                continue;
            }
            raws.push(((abs0 / spl as u64) as i64 + i as i64, pi.atan2(pr)));
            acc.0 += pr / m;
            acc.1 += pi / m;
        }
        if raws.len() >= 8 {
            // PAL: the lines alternate ±45° about the mean; NTSC: the mean
            let m = acc.1.atan2(acc.0);
            sc = Some(m);
            if std.color == ColorSystem::Pal {
                // raw = eps − alt·45°: a line's swing below the mean = alt +1
                let vote: i64 = raws.iter().map(|&(g, r)| if wrap_pi(r - m) < 0.0 { alt_of(g) as i64 } else { -alt_of(g) as i64 }).sum();
                alt = Some(if vote >= 0 { 1 } else { -1 });
            }
        }
    }
    Some(RefMeas { v, h, sc, alt })
}

pub struct Tbc {
    p: ParamSet,
    std: Standard,
    tb: Tables,
    adc: Adc,
    adc_key: (usize, usize),
    // ---- input stream
    buf: Vec<f32>,
    cbuf: Vec<f32>,
    dbuf: Vec<f32>,
    buf0: u64,
    sl: Slicer,
    // ---- line tracker
    started: bool,
    t_pred: f64,
    period: f64,
    line: usize,
    fi: i64,
    vlock: bool,
    miss: u32,
    last_meas: Option<f64>,
    /// (v0.8.131) Where each input frame's line 1 began (absolute sample); the frame being
    /// written was from its line 1 (a whole frame when it ends).
    fstart: VecDeque<(i64, f64)>,
    whole: bool,
    // ---- frame store
    store: Vec<f32>,
    cstore: Vec<f32>,
    recs: Vec<LineRec>,
    /// The newest input frame written whole; each recent frame's unusable and picture lines.
    complete: Option<i64>,
    frame_bad: VecDeque<(i64, u32, u32)>,
    // ---- output side
    d_off: Option<i64>,
    /// (v0.8.131) The input frame each recent reference frame shows.
    picks: VecDeque<(i64, i64)>,
    last_extra: i64,
    holds: Vec<Hold>,
    hold_mode: usize,
    strobe_n: u32,
    slips: u32,
    /// The read side's passes: each raster line decoded, combed, and what was found.
    cache: Vec<Dec>,
    cache2: Vec<Dec>,
    metas: Vec<LineMeta>,
    /// (v0.8.131) The lines the comb wrote to `cache2`.
    combed: Vec<bool>,
    // ---- colour
    pal_vote: f32,
    eps_hold: f32,
    cgain_hold: f32,
    acc_s: f32,
    prev_b: Option<(i64, f32, f32)>,
    colour: f32,
    // ---- (v0.8.131) genlock, post-delay, noise reducer, outputs
    /// The reference's timing (held when it goes: the output runs on from it), whether it is
    /// there now, frames without it.
    rl: Option<RefMeas>,
    rl_live: bool,
    rl_miss: u32,
    post: [Vec<f32>; 4],
    nr: Vec<f32>,
    nr_ok: bool,
    dec_st: crate::vcr::ycconv::DecState,
    out_used: [bool; 3],
    live: Option<Vec<f32>>,
}

impl Tbc {
    pub fn new(std: &Standard) -> Self {
        let mut t = Tbc {
            p: ParamSet::new(vec![
                Param::choice("input", "Input", INPUTS, 0),
                Param::choice("genlock", "Genlock reference", GENLOCK, 0),
                Param::float("h_timing", "System H timing (vs the reference)", -4.0, 4.0, 0.0, "µs"),
                Param::float("sc_phase", "SC phase (vs the reference)", -180.0, 180.0, 0.0, "°"),
                Param::float("h_pos", "Picture H position (vs sync)", -1.0, 1.0, 0.0, "µs"),
                Param::float("window", "Correction window (± sync jump)", 0.5, 25.0, 12.0, "µs"),
                Param::choice("adc_clk", "Sampling clock", ADC_CLK, 0),
                Param::choice("adc_bits", "Word length", ADC_BITS, 0),
                Param::float("v_level", "Video level", -3.0, 3.0, 0.0, "dB"),
                Param::float("black", "Black level", -20.0, 20.0, 0.0, "IRE"),
                Param::float("c_level", "Chroma level", -3.0, 3.0, 0.0, "dB"),
                Param::float("hue", "Hue", -30.0, 30.0, 0.0, "°"),
                Param::float("bal_r", "Colour balance: R−Y gain", -10.0, 10.0, 0.0, "%"),
                Param::float("bal_b", "Colour balance: B−Y gain", -10.0, 10.0, 0.0, "%"),
                Param::toggle("acc", "ACC (chroma level from the burst)", true),
                Param::toggle("chroma", "Colour correction (burst-locked)", true),
                Param::choice("yc_v", "Chroma vertical delay (vs luma)", YC_V, 1),
                Param::float("yc_h", "Chroma horizontal delay (vs luma)", -420.0, 620.0, 0.0, "ns"),
                Param::float("nr_y", "Noise reduction: luma", 0.0, 100.0, 0.0, "%"),
                Param::float("nr_c", "Noise reduction: chroma", 0.0, 100.0, 0.0, "%"),
                Param::float("nr_thr", "Noise reduction: motion threshold", 1.0, 20.0, 10.0, "IRE"),
                Param::choice("doc", "Dropout compensation", DOC_MODES, 2),
                Param::choice("do_src", "Dropout detection", DO_SRC, 2),
                Param::float("do_level", "Dropout detector threshold", 0.1, 1.0, 0.3, "× sync"),
                Param::choice("do_delay", "RF dropout pulse delay", DO_DELAY, 0),
                Param::toggle("vbi", "Pass VBI data lines", true),
                Param::choice("freeze", "Freeze", FREEZE, 0),
                Param::int("strobe", "Strobe: frames per picture", 2, 127, 4),
                Param::int("delay", "Extra output delay", 0, 2, 0),
                Param::choice("adv", "Advanced sync (4 V composite sync)", ADV, 0),
            ]),
            std: std.clone(),
            tb: Tables::new(std),
            adc: Adc::new(std, 0, 0),
            adc_key: (0, 0),
            buf: Vec::new(),
            cbuf: Vec::new(),
            dbuf: Vec::new(),
            buf0: 0,
            sl: Slicer::new(std),
            started: false,
            t_pred: 0.0,
            period: std.spl as f64,
            line: 1,
            fi: 0,
            vlock: false,
            miss: 0,
            last_meas: None,
            fstart: VecDeque::new(),
            whole: false,
            store: Vec::new(),
            cstore: Vec::new(),
            recs: Vec::new(),
            d_off: None,
            complete: None,
            frame_bad: VecDeque::new(),
            picks: VecDeque::new(),
            last_extra: 0,
            holds: Vec::new(),
            cache: Vec::new(),
            cache2: Vec::new(),
            metas: Vec::new(),
            combed: Vec::new(),
            hold_mode: 0,
            strobe_n: 0,
            slips: 0,
            pal_vote: 1.0,
            eps_hold: 0.0,
            cgain_hold: 1.0,
            acc_s: 1.0,
            prev_b: None,
            colour: 0.0,
            rl: None,
            rl_live: false,
            rl_miss: 0,
            post: Default::default(),
            nr: Vec::new(),
            nr_ok: false,
            dec_st: Default::default(),
            out_used: [false; 3],
            live: None,
        };
        t.reset(std);
        t
    }

    // ------------------------------------------------------------------
    // input side
    // ------------------------------------------------------------------

    /// Nearest pulse leading edge to `t` within ±`r` samples.
    fn nearest(&self, t: f64, r: f64) -> Option<SyncPulse> {
        let mut best: Option<SyncPulse> = None;
        // pulses are pushed in time order: skip those before t - r by bisection
        let i0 = self.sl.pulses.partition_point(|p| p.t < t - r);
        for p in self.sl.pulses.range(i0..) {
            if p.t > t + r {
                break;
            }
            if best.is_none_or(|b| (p.t - t).abs() < (b.t - t).abs()) {
                best = Some(*p);
            }
        }
        best
    }

    /// Run the H flywheel / line counter over all lines that are complete in
    /// the input buffer; returns the write jobs and frame-complete events.
    fn track(&mut self, jobs: &mut Vec<Job>, done: &mut Vec<i64>) {
        let spl = self.std.spl as f64;
        let fs = self.std.fs;
        let end = (self.buf0 + self.buf.len() as u64) as f64;
        let win = (self.p.get("window") as f64 * 1e-6 * fs).min(0.4 * spl);
        let search = (win + 2.0).min(0.45 * spl);
        if !self.started {
            match self.sl.pulses.iter().find(|p| p.kind == PKind::H) {
                Some(p) => {
                    self.t_pred = p.t;
                    self.period = spl;
                    self.started = true;
                    self.vlock = false;
                }
                None => return,
            }
        }
        let lines = self.std.lines;
        let stretch_tol = 0.12e-6 * fs;
        while self.t_pred + 2.0 * spl + search + 32.0 < end {
            let tp = self.t_pred;
            let found = self.nearest(tp, search).filter(|p| (p.t - tp).abs() <= win);
            if found.is_some() {
                self.miss = 0;
            } else {
                self.miss += 1;
            }
            // re-acquisition: lost the line grid (input switched, edit, ...)
            // ((v0.8.131) the line count goes on: the lines lost were counted by the flywheel,
            // the next vertical sync corrects it — a noise bar in a VCR's search no longer
            // costs the vertical lock and a field)
            if self.miss >= 10 {
                if let Some(p) = self.sl.pulses.iter().find(|p| p.kind == PKind::H && p.t > tp - 0.5 * spl).copied() {
                    if p.t + 2.0 * spl + search + 32.0 < end {
                        self.t_pred = p.t;
                        self.period = spl;
                        self.miss = 0;
                        self.last_meas = None;
                        continue;
                    }
                }
            }
            let t0 = found.map_or(tp, |p| p.t);
            // vertical: first broad pulse on this line start (field 0) or mid-line (field 1)
            while self.sl.vev.front().is_some_and(|&t| t < t0 - 0.25 * spl) {
                self.sl.vev.pop_front();
            }
            if let Some(&tb) = self.sl.vev.front() {
                if tb < t0 + 0.75 * spl {
                    self.sl.vev.pop_front();
                    let f0 = (tb - t0) < 0.25 * spl;
                    let bh = self.std.broad_h[if f0 { 0 } else { 1 }];
                    let l_exp = bh / 2 + 1;
                    if self.line != l_exp {
                        if self.vlock && f0 && self.line > lines / 2 {
                            if self.whole {
                                done.push(self.fi);
                            }
                            self.whole = false;
                            self.fi += 1;
                        }
                        self.line = l_exp;
                    }
                    self.vlock = true;
                }
            }
            // line period: to the next line's edge if it continues smoothly
            let next = self.nearest(t0 + self.period, stretch_tol).filter(|_| found.is_some());
            let r = match next {
                Some(n) => (n.t - t0) / spl,
                None => self.period / spl,
            };
            if self.vlock {
                let l = self.line;
                let slot = self.fi.rem_euclid(NSLOT as i64) as usize;
                let tab = &self.tb.ltab[(self.fi.rem_euclid(2)) as usize][l - 1];
                // (v0.8.131) the frame's start: what the synchroniser goes by (a frame picked up
                // part way — the vertical lock found in it — from where its line 1 would have been)
                if l == 1 {
                    self.whole = true;
                }
                if l == 1 || !self.fstart.iter().any(|e| e.0 == self.fi) {
                    self.fstart.push_back((self.fi, t0 - (l - 1) as f64 * self.period));
                    while self.fstart.len() > 2 * NSLOT {
                        self.fstart.pop_front();
                    }
                }
                jobs.push(Job {
                    rec: slot * lines + l - 1,
                    t0,
                    r,
                    g: self.fi * lines as i64 + l as i64 - 1,
                    frame: self.fi,
                    sync_ok: found.is_some(),
                    burst_line: tab.burst,
                    video_line: tab.video.is_some() || (tab.first == LPulse::HSync && tab.second == LPulse::None),
                    first_half: tab.second != LPulse::None,
                });
            }
            // flywheel
            if let (Some(p), Some(lm)) = (found, self.last_meas) {
                let d = p.t - lm;
                if (d - self.period).abs() < stretch_tol {
                    self.period += 0.05 * (d - self.period);
                    self.period = self.period.clamp(spl * 0.98, spl * 1.02);
                }
            }
            self.last_meas = found.map(|p| p.t);
            self.t_pred = t0 + self.period;
            self.line += 1;
            if self.line > lines {
                self.line = 1;
                // (a frame written from its line 1 to its last: whole — what a freeze holds)
                if self.vlock && self.whole {
                    done.push(self.fi);
                }
                self.whole = false;
                self.fi += 1;
            }
        }
    }

    /// Resample, clamp, measure burst, (v0.8.131) split / convert, and detect dropouts for one
    /// line; `cline`: its chroma plane, when the record holds Y / C.
    fn write_line(tb: &Tables, std: &Standard, w: &WCfg, ins: &Ins, job: &Job, line: &mut [f32], mut cline: Option<&mut [f32]>, ws: &mut WScratch) -> JobRes {
        let spl = tb.spl;
        let lead = tb.lead as f64;
        // 1. resample [k_lo, spl) — sync/front of the line is regenerated anyway
        let k_lo = (std.hsync_w * 0.5 * std.fs) as usize;
        let resample = |src: &[f32], line: &mut [f32]| -> bool {
            line[..k_lo].fill(0.0);
            let mut k = k_lo;
            let mut ok = true;
            while k < spl {
                let e = (k + SEG).min(spl);
                let km = (k + e) / 2;
                let p = job.t0 - ins.buf0 as f64 + (km as f64 - lead) * job.r;
                let mut i = p.floor();
                let mut ph = ((p - i) * NPH as f64).round() as usize;
                if ph >= NPH {
                    ph -= NPH;
                    i += 1.0;
                }
                let base = i as isize - 3 - km as isize; // src index of tap 0 for out k: base + k
                let lo = base + k as isize;
                let hi = base + e as isize + KT as isize;
                if lo < 0 || hi > src.len() as isize {
                    ok = false;
                    line[k..e].fill(0.0);
                    k = e;
                    continue;
                }
                let n = e - k;
                // (the taps' sums in their order, a block of outputs in registers: `dsp::fir`)
                fir(&src[lo as usize..lo as usize + n + KT - 1], &tb.ker[ph], &mut line[k..e]);
                k = e;
            }
            ok
        };
        let mut ok = resample(ins.y, line);
        let yc_in = w.yc_in && cline.is_some() && !ins.c.is_empty();
        if yc_in {
            if let Some(cl) = cline.as_deref_mut() {
                ok &= resample(ins.c, cl);
            }
        }
        // 2. back-porch clamp
        let (ca, ref cw, csum) = tb.clamp_w;
        let lvl = cw.iter().zip(&line[ca..ca + cw.len()]).map(|(w, x)| w * x).sum::<f32>() / csum;
        for v in line[k_lo..].iter_mut() {
            *v -= lvl;
        }
        // 3. burst phasor vs the canonical carrier of this line (on the chroma plane when
        //    there is one)
        let mut b = (0.0f32, 0.0f32);
        let p0 = sc_frac(std, job.g as i128 * spl as i128) * 2.0 * PI;
        if job.burst_line && std.color != ColorSystem::Secam {
            let bl: &[f32] = if yc_in { cline.as_deref().unwrap_or(&line[..]) } else { &line[..] };
            let (ba, ref bw, bsum) = tb.bmeas;
            let (mut sr, mut si) = (0.0f32, 0.0f32);
            for (j, &w) in bw.iter().enumerate() {
                let kk = ba + j;
                let x = bl[kk] * w;
                // x * e^{-j k w}: cos - j sin
                sr += x * tb.c1[kk];
                si -= x * tb.s1[kk];
            }
            let (s0, c0) = (p0.sin() as f32, p0.cos() as f32);
            // multiply by e^{-j p0}
            let g = 2.0 / bsum;
            b = ((sr * c0 + si * s0) * g, (si * c0 - sr * s0) * g);
        }
        // 4. dropout detection in the picture area: luma (4-sample boxcar, no
        //    subcarrier) far outside the legal range = FM-demodulator spikes; (v0.8.131) or the
        //    VCR's RF dropout pulse over the line (as the input's time base placed it)
        let mut drops: Vec<(u16, u16)> = Vec::new();
        let mut bad = !job.sync_ok || !ok;
        if job.video_line && !bad {
            let span = std.v_white;
            let lo_t = std.v_sync * w.do_lvl; // below blanking by do_level x sync height
            let hi_t = span * (1.0 + 0.6 * w.do_lvl);
            let (a, mut e) = tb.act;
            if job.first_half {
                e = e.min(spl / 2 - (0.6e-6 * std.fs) as usize);
            }
            let ext = (1.5e-6 * std.fs) as usize;
            let pulse = w.pulse.filter(|_| !ins.d.is_empty());
            // (a deck's pulse `dl` late: read that much further on)
            let p_at = |k: usize, dl: usize| -> bool {
                let p = job.t0 - ins.buf0 as f64 + (k as f64 - lead) * job.r + dl as f64;
                p >= 0.0 && (p.round() as usize) < ins.d.len() && ins.d[p.round() as usize] > 0.5
            };
            let mut run: Option<usize> = None;
            let mut kk = a;
            let mut flagged = 0usize;
            // (most lines have nothing out of range and no pulse: a test of the whole line first,
            // which vectorises, before the run-by-run walk)
            let out_of_range = w.det && e >= a + 4 && {
                let n4 = e - a - 3;
                let l = &line[a..e];
                let (l0, l1, l2, l3) = (&l[..n4], &l[1..n4 + 1], &l[2..n4 + 2], &l[3..n4 + 3]);
                (0..n4).fold(false, |f, i| {
                    let y = (l0[i] + l1[i] + l2[i] + l3[i]) * 0.25;
                    f | (y < lo_t) | (y > hi_t)
                })
            };
            if pulse.is_none() && !out_of_range {
                kk = e;
            }
            while kk + 3 < e {
                let mut f = false;
                if w.det {
                    let y = (line[kk] + line[kk + 1] + line[kk + 2] + line[kk + 3]) * 0.25;
                    f = y < lo_t || y > hi_t;
                }
                if let Some(dl) = pulse {
                    f |= p_at(kk, dl);
                }
                match (f, run) {
                    (true, None) => run = Some(kk),
                    (false, Some(s)) => {
                        push_seg(&mut drops, s.saturating_sub(ext).max(a), (kk + 4 + ext).min(e));
                        run = None;
                    }
                    _ => {}
                }
                if f {
                    flagged += 1;
                }
                kk += 1;
            }
            if let Some(s) = run {
                push_seg(&mut drops, s.saturating_sub(ext).max(a), e);
            }
            if flagged * 2 > e - a {
                bad = true;
            }
        }
        // 5. (v0.8.131) the converter: 4:2:2 splits a composite line into luma and chroma (the
        //    decoder's band-pass), then each plane is filtered, sampled at its clock and coded
        let yc = cline.is_some() && (yc_in || w.adc.split);
        if let Some(cl) = cline.as_deref_mut() {
            if !yc_in && w.adc.split {
                let hl = tb.bp.len() / 2;
                let n = spl - 2 * hl;
                ws.c.resize(n, 0.0);
                fir_sym(&line[..n + tb.bp.len() - 1], &tb.bp, &mut ws.c);
                cl.fill(0.0);
                cl[hl..hl + n].copy_from_slice(&ws.c);
                for k in hl..hl + n {
                    line[k] -= cl[k];
                }
            }
        }
        // the clock's first sample: line-locked at 0H; burst-locked where the line's burst
        // (its measured phase) is at 0° of a third of a cycle
        let x0 = if w.adc.burst_locked && w.adc.ratio.is_some() {
            // (PAL: the line's ±45° swing taken off — the clock locks to the burst's mean phase)
            let swing = if std.color == ColorSystem::Pal { w.pal_sign as f64 * alt_of(job.g) as f64 * PI / 4.0 } else { 0.0 };
            let eps = if b.0 != 0.0 || b.1 != 0.0 { (-(b.0 as f64)).atan2(b.1 as f64) + swing } else { 0.0 };
            let cyc = std.fsc / std.fs;
            let ph = p0 / (2.0 * PI) + eps / (2.0 * PI);
            (-ph).rem_euclid(1.0 / 3.0) / cyc
        } else {
            lead
        };
        adc_line(tb, w.adc, line, k_lo, x0, Plane::Main, ws);
        // (4:2:2: the colour differences — 2.75 MHz wide at 6.75 MHz, the chroma's 1.3 MHz whole —
        // are coded where they are decoded, `decode`: only their word length acts)
        if yc && !w.adc.split {
            if let Some(cl) = cline {
                adc_line(tb, w.adc, cl, k_lo, x0, Plane::Chroma, ws);
            }
        }
        JobRes { rec: job.rec, frame: job.frame, g: job.g, sync_ok: job.sync_ok, burst_line: job.burst_line, video_line: job.video_line, drops, bad, b, yc }
    }

    // ------------------------------------------------------------------
    // read side
    // ------------------------------------------------------------------

    /// Decode record `ri` of `src` for an output line into `o` over [ka, kb): luma and either
    /// the colour differences (U, V on the composite's axes, ACC applied; 4:2:2: through their
    /// codes) or the chroma as it came; the picture moved `sh` samples (H position). The colour
    /// path returns the stored chroma's carrier for the comb (`LineMeta`): its phase at `a`, its
    /// step, the ACC gain, the line's V-switch and the analytic range [a, b).
    #[allow(clippy::too_many_arguments)]
    fn decode(&self, src: Src, ri: usize, path: Path, acc: bool, sh: f64, ka: usize, kb: usize, sc: &mut Scratch, o: &mut Dec) -> Option<(f64, f64, f32, f32, usize, usize)> {
        let tb = &self.tb;
        let spl = tb.spl;
        let rec = &src.recs[ri];
        let data = &src.y[ri * spl..(ri + 1) * spl];
        let cdata = if rec.yc && !src.c.is_empty() { Some(&src.c[ri * spl..(ri + 1) * spl]) } else { None };
        let hl = tb.hl;
        // the luma (or composite) and chroma sources over [ka − hl, kb + hl): the stored line
        // itself, or (H position) moved by sh
        let (s0, s1) = (ka.saturating_sub(hl), (kb + hl).min(spl));
        let Scratch { c: cb, zr, zi, sh: shb, shc, pc, ps, .. } = sc;
        let ysrc: &[f32] = if sh == 0.0 {
            &data[s0..s1]
        } else {
            shb.resize(s1 - s0, 0.0);
            shifted(tb, data, sh, s0, shb);
            &shb[..]
        };
        let csrc: Option<&[f32]> = match cdata {
            None => None,
            Some(c) if sh == 0.0 => Some(&c[s0..s1]),
            Some(c) => {
                shc.resize(s1 - s0, 0.0);
                shifted(tb, c, sh, s0, shc);
                Some(&shc[..])
            }
        };
        // (the chroma's analytic signal needs hl samples each side)
        let a = ka.max(hl);
        let b = kb.min(spl - hl);
        o.y[ka..kb].copy_from_slice(&ysrc[ka - s0..kb - s0]);
        // ((v0.8.131) each plane cleared only where nothing writes it and something reads it:
        // the colour differences outside the analytic range — on the raw path, all of them —, the
        // chroma as it came on the raw path)
        if path == Path::Mono || b <= a {
            o.u[ka..kb].fill(0.0);
            o.v[ka..kb].fill(0.0);
            if path == Path::Raw {
                o.raw[ka..kb].fill(0.0);
            }
            return None;
        }
        let n = b - a;
        analytic_chroma(&csrc.unwrap_or(ysrc)[a - hl - s0..b + hl - s0], &tb.bp, n, cb, zr, zi);
        if cdata.is_none() {
            // the composite: the luma is what the chroma band-pass leaves
            for (y, &c) in o.y[a..b].iter_mut().zip(zr.iter()) {
                *y -= c;
            }
        }
        match path {
            Path::Mono => None,
            Path::Raw => {
                o.u[ka..kb].fill(0.0);
                o.v[ka..kb].fill(0.0);
                o.raw[ka..a].fill(0.0);
                o.raw[a..b].copy_from_slice(&zr[..n]);
                o.raw[b..kb].fill(0.0);
                None
            }
            Path::Colour => {
                // b = z·e^{−jθ_store(k − sh)}: the stored chroma's phase is the canonical
                // carrier of its line plus its burst error, ramped to the next line's burst
                // (chroma velocity compensation: a velocity compensator's linear phase ramp
                // between successive bursts, whatever its size up to ±½ cycle — before v0.8.93
                // steps over 1.2 rad were refused and ~4 % of a VHS deck's lines kept up to ±80°
                // of hue error at their right end). No usable next burst: the previous line's
                // velocity is carried on.
                let li = ri % tb.lines;
                let okr = |q: &LineRec| q.frame == rec.frame && q.burst_ok && !q.bad;
                let mut de = 0.0f64;
                if rec.burst_ok {
                    if li + 1 < tb.lines && okr(&src.recs[ri + 1]) {
                        de = wrap_pi(src.recs[ri + 1].eps as f64 - rec.eps as f64) / spl as f64;
                    } else if li > 0 && okr(&src.recs[ri - 1]) {
                        de = wrap_pi(rec.eps as f64 - src.recs[ri - 1].eps as f64) / spl as f64;
                    }
                }
                let w = 2.0 * PI * self.std.sc_num as f64 / self.std.sc_den as f64 + de;
                let p0 = 2.0 * PI * sc_frac(&self.std, rec.g as i128 * spl as i128);
                let eps0 = rec.eps as f64 - de * tb.kc;
                let ph = p0 + eps0 + w * (a as f64 - sh);
                let cg = if acc { rec.acc } else { 1.0 } as f64;
                // cg·e^{−j(ph + w·j)}
                rotor(ph, w, cg, n, pc, ps);
                let alt = rec.alt as f32;
                o.u[ka..a].fill(0.0);
                o.v[ka..a].fill(0.0);
                o.u[b..kb].fill(0.0);
                o.v[b..kb].fill(0.0);
                let (u, v) = (&mut o.u[a..b], &mut o.v[a..b]);
                let (zr, zi, pc, ps) = (&zr[..n], &zi[..n], &pc[..n], &ps[..n]);
                for j in 0..n {
                    let (r, i) = (zr[j], zi[j]);
                    let (c, s) = (pc[j], -ps[j]);
                    // b = (r + j i)(c + j s): Re = alt·V, Im = −U
                    let br = r * c - i * s;
                    let bi = r * s + i * c;
                    u[j] = -bi;
                    v[j] = alt * br;
                }
                if self.adc.split {
                    for (u, v) in u.iter_mut().zip(v.iter_mut()) {
                        *u = self.adc.qu(*u);
                        *v = self.adc.qv(*v);
                    }
                }
                Some((ph, w, cg as f32, alt, a, b))
            }
        }
    }

    /// Record index usable for output frame `fo`, line index `li`, with donors.
    fn pick(&self, fo: i64, li: usize, mode: usize) -> (Option<usize>, Option<usize>) {
        let lines = self.tb.lines;
        let idx = |f: i64, l: usize| f.rem_euclid(NSLOT as i64) as usize * lines + l;
        let own = idx(fo, li);
        let r = &self.recs[own];
        let have = r.frame == fo;
        let donor = |s: &Self| -> Option<usize> {
            match mode {
                1 => {
                    for d in 1..=2usize {
                        if li >= d {
                            let k = idx(fo, li - d);
                            let q = &s.recs[k];
                            if q.frame == fo && !q.bad {
                                return Some(k);
                            }
                        }
                    }
                    None
                }
                2 => {
                    for d in 1..=2i64 {
                        let k = idx(fo - d, li);
                        let q = &s.recs[k];
                        if q.frame == fo - d && !q.bad {
                            return Some(k);
                        }
                    }
                    None
                }
                _ => None,
            }
        };
        if !have {
            return (donor(self), None);
        }
        if r.bad {
            return match donor(self) {
                Some(d) => (Some(d), None),
                None => (Some(own), None),
            };
        }
        if !r.drops.is_empty() {
            return (Some(own), donor(self));
        }
        (Some(own), None)
    }

    /// (v0.8.131) The same for the held frame: its own lines only (the line above for a frame
    /// donor: the frames around it are gone).
    fn pick_hold(h: &Hold, li: usize, mode: usize) -> (Option<usize>, Option<usize>) {
        let r = &h.recs[li];
        let donor = || -> Option<usize> {
            if mode == 0 {
                return None;
            }
            (1..=2usize).filter(|&d| li >= d).map(|d| li - d).find(|&k| h.recs[k].frame == h.frame && !h.recs[k].bad)
        };
        if r.frame != h.frame || r.bad {
            return (donor().or(Some(li)), None);
        }
        if !r.drops.is_empty() {
            return (Some(li), donor());
        }
        (Some(li), None)
    }

    /// (v0.8.131) The input frame reference frame `kr` (its line 1 at raster sample `tr`) shows:
    /// the one shown so far (constant delay) while it began at least `PICK_MARGIN` lines before
    /// and is not a frame behind the newest that did; else the newest that did (a frame
    /// repeated or dropped). Minus the extra delay.
    fn choose(&mut self, kr: i64, tr: f64, extra: i64) -> Option<i64> {
        let m = PICK_MARGIN * self.std.spl as f64;
        let oldest = self.fi - NSLOT as i64 + 2 + extra;
        let start = |f: i64| self.fstart.iter().find(|e| e.0 == f).map(|e| e.1);
        let ok = |f: i64| f >= oldest && start(f).is_some_and(|t| t <= tr - m);
        let best = (oldest..=self.fi).rev().find(|&f| ok(f))?;
        // (a newer frame is taken once it began well before — `PICK_HYST` lines past the margin:
        // an input that came early to stay, as a deck locked to the advanced sync; one hovering
        // at the margin keeps its frame instead of skipping and repeating by turns)
        let roomy = start(best).is_some_and(|t| t <= tr - m - PICK_HYST * self.std.spl as f64);
        let keep = self.d_off.map(|d| kr - d).filter(|&f| ok(f) && (f >= best || (f + 1 >= best && !roomy)));
        let fo = match keep {
            Some(f) => f,
            None => {
                if self.d_off.is_some() {
                    self.slips += 1;
                }
                self.d_off = Some(kr - best);
                best
            }
        };
        Some(fo - extra)
    }

    /// (v0.8.131) Copy input frame `f` from the store into a hold (its picture made of `field`,
    /// picture number `pic`).
    fn capture(&self, f: i64, field: Option<u8>, pic: i64) -> Hold {
        let (spl, lines) = (self.tb.spl, self.tb.lines);
        let s = f.rem_euclid(NSLOT as i64) as usize * lines;
        let r = s * spl..(s + lines) * spl;
        Hold {
            y: self.store[r.clone()].to_vec(),
            c: if self.cstore.is_empty() { Vec::new() } else { self.cstore[r].to_vec() },
            recs: self.recs[s..s + lines].to_vec(),
            frame: f,
            field,
            pic,
        }
    }
}

/// (v0.8.131) The converter on one stored line from `k0`: the anti-alias filter, the samples at
/// its clock (`x0`: the store position of one of them) coded, and back on the store's grid by
/// the reconstruction (Lanczos-4 at the clock's rate); on the store's own grid, the codes alone.
fn adc_line(tb: &Tables, adc: &Adc, line: &mut [f32], k0: usize, x0: f64, plane: Plane, ws: &mut WScratch) {
    let spl = line.len();
    let m = adc.aa.len() / 2;
    // t[k] = Σ aa[i]·line[k − m + i] over k in [k0, spl), the line 0 outside: on a copy padded
    // with m zeros each side, the symmetric taps paired (half the multiplies), in axpy form
    let pad = &mut ws.c;
    pad.clear();
    pad.resize(spl + 2 * m, 0.0);
    pad[m + k0..m + spl].copy_from_slice(&line[k0..]);
    let t = &mut ws.t;
    t.clear();
    t.resize(spl, 0.0);
    let n = spl - k0;
    fir_sym(&pad[k0..k0 + n + 2 * m], &adc.aa, &mut t[k0..]);
    let coder = if plane == Plane::Main { adc.luma() } else { adc.chroma() };
    let q = |v: f32| coder.code(v);
    match adc.ratio {
        None => {
            for (o, &v) in line[k0..].iter_mut().zip(&t[k0..]) {
                *o = q(v);
            }
        }
        Some(ratio) => {
            // the clock's samples j at x0 + j / ratio covering [k0 − 4 / ratio, spl + 4 / ratio)
            let step = 1.0 / ratio;
            let j_lo = ((k0 as f64 - 5.0 * step - x0) * ratio).floor() as i64;
            let j_hi = ((spl as f64 + 5.0 * step - x0) * ratio).ceil() as i64;
            let qs = &mut ws.q;
            qs.clear();
            qs.resize((j_hi - j_lo + 1) as usize, 0.0);
            interp_many(&tb.ker, &t[..spl], |j| x0 + (j_lo + j as i64) as f64 * step, qs, q);
            interp_many(&tb.ker, qs, |i| ((k0 + i) as f64 - x0) * ratio - j_lo as f64, &mut line[k0..], |v| v);
        }
    }
}

/// (v0.8.131) out[j] = `post` of the interpolator (Lanczos-4) at position `pos(j)` of `x`, the
/// taps outside `x` left out: four outputs at a time — each one's taps summed in tap order, as
/// one at a time, but four chains of adds in flight instead of one (a chain's adds wait on each
/// other: the converter's resampling cost 4× more).
#[inline(always)]
fn interp_many(ker: &[[f32; KT]], x: &[f32], pos: impl Fn(usize) -> f64, out: &mut [f32], post: impl Fn(f32) -> f32) {
    let at = |j: usize| -> (usize, i64) {
        let p = pos(j);
        let i = p.floor();
        ((((p - i) * NPH as f64).round() as usize).min(NPH), i as i64 - 3)
    };
    let inside = |n0: i64| n0 >= 0 && n0 as usize + KT <= x.len();
    let n = out.len();
    let mut j = 0;
    while j + 4 <= n {
        let q = [at(j), at(j + 1), at(j + 2), at(j + 3)];
        if q.iter().all(|&(_, n0)| inside(n0)) {
            let hs = q.map(|(ph, _)| &ker[ph]);
            let xs: [&[f32; KT]; 4] = q.map(|(_, n0)| x[n0 as usize..n0 as usize + KT].try_into().unwrap());
            let mut acc = [0.0f32; 4];
            for tap in 0..KT {
                for r in 0..4 {
                    acc[r] += hs[r][tap] * xs[r][tap];
                }
            }
            for r in 0..4 {
                out[j + r] = post(acc[r]);
            }
        } else {
            for r in 0..4 {
                out[j + r] = post(taps_at(&ker[q[r].0], x, q[r].1));
            }
        }
        j += 4;
    }
    while j < n {
        let (ph, n0) = at(j);
        out[j] = post(taps_at(&ker[ph], x, n0));
        j += 1;
    }
}

/// (v0.8.131) Σ h[tap]·x[n0 + tap] over the interpolator's taps, those outside `x` left out —
/// summed in tap order; inside the line (nearly every sample) without a check a tap.
#[inline(always)]
fn taps_at(h: &[f32; KT], x: &[f32], n0: i64) -> f32 {
    let mut s = 0.0f32;
    if n0 >= 0 && n0 as usize + KT <= x.len() {
        let xs: &[f32; KT] = x[n0 as usize..n0 as usize + KT].try_into().unwrap();
        for tap in 0..KT {
            s += h[tap] * xs[tap];
        }
    } else {
        for (tap, &hk) in h.iter().enumerate() {
            let n = n0 + tap as i64;
            if n >= 0 && (n as usize) < x.len() {
                s += hk * x[n as usize];
            }
        }
    }
    s
}

fn push_seg(v: &mut Vec<(u16, u16)>, a: usize, b: usize) {
    if let Some(l) = v.last_mut() {
        if a as u16 <= l.1 {
            l.1 = l.1.max(b as u16);
            return;
        }
    }
    v.push((a as u16, b as u16));
}

impl Stage for Tbc {
    fn inputs(&self) -> &'static [&'static str] {
        &[wire::VIDEO, wire::Y, wire::C, wire::Y_COMP, wire::PB, wire::PR, wire::REF, wire::DROPOUT]
    }
    fn outputs(&self) -> &'static [&'static str] {
        &[wire::VIDEO, wire::Y, wire::C, wire::Y_COMP, wire::PB, wire::PR, wire::ADV_SYNC]
    }
    fn set_outputs_used(&mut self, used: &[bool]) {
        let u = |i: usize| used.get(i).copied().unwrap_or(false);
        self.out_used = [u(1) || u(2), u(3) || u(4) || u(5), u(6)];
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn readout(&mut self) -> Option<Vec<f32>> {
        self.live.take()
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.tb = Tables::new(std);
        self.adc_key = (usize::MAX, usize::MAX);
        self.buf.clear();
        self.cbuf.clear();
        self.dbuf.clear();
        self.buf0 = 0;
        self.sl = Slicer::new(std);
        self.started = false;
        self.period = std.spl as f64;
        self.line = 1;
        self.fi = 0;
        self.vlock = false;
        self.miss = 0;
        self.last_meas = None;
        self.fstart.clear();
        self.whole = false;
        self.store = vec![0.0; NSLOT * std.lines * std.spl];
        self.cstore = Vec::new();
        self.recs = vec![LineRec::empty(); NSLOT * std.lines];
        self.complete = None;
        self.frame_bad.clear();
        self.d_off = None;
        self.picks.clear();
        self.holds.clear();
        self.hold_mode = 0;
        self.strobe_n = 0;
        self.slips = 0;
        self.pal_vote = 1.0;
        self.eps_hold = 0.0;
        self.cgain_hold = 1.0;
        self.acc_s = 1.0;
        self.prev_b = None;
        self.colour = 0.0;
        self.rl = None;
        self.rl_live = false;
        self.rl_miss = 0;
        self.post = Default::default();
        self.nr = Vec::new();
        self.nr_ok = false;
        self.dec_st = Default::default();
    }

    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        if ctx.std.name != self.std.name || self.store.is_empty() {
            self.reset(ctx.std);
        }
        let spl = self.std.spl;
        let lines = self.std.lines;
        let n_all = b.video.len();
        let key = (self.p.idx("adc_clk"), self.p.idx("adc_bits"));
        if key != self.adc_key {
            self.adc = Adc::new(&self.std, key.0, key.1);
            self.adc_key = key;
        }
        // ---- 0. (v0.8.131) the input: Auto takes the jack carrying the sync as a deck's S jack
        //      takes over from VIDEO once a plug is in (S-Video, then component, else composite)
        let has = |b: &Block, w: &str| b.wire(w).is_some_and(|v| v.len() == n_all);
        let inp = match self.p.idx("input") {
            1 => 0,
            2 => 1,
            3 => 2,
            _ if has(b, wire::Y) => 1,
            _ if has(b, wire::Y_COMP) => 2,
            _ => 0,
        };
        let zeros = || vec![0.0f32; n_all];
        let wire_of = |b: &Block, w: &str| b.wire(w).filter(|v| v.len() == n_all).map(|v| v.to_vec());
        let (main, chroma): (Vec<f32>, Option<Vec<f32>>) = match inp {
            1 => (wire_of(b, wire::Y).unwrap_or_else(zeros), Some(wire_of(b, wire::C).unwrap_or_else(zeros))),
            2 => {
                use crate::vcr::ycconv;
                let yy = wire_of(b, wire::Y_COMP).unwrap_or_else(zeros);
                let ras = ycconv::raster(&self.std, &yy, ycconv::C_SYNC);
                let (pb, pr) = (wire_of(b, wire::PB).unwrap_or_else(zeros), wire_of(b, wire::PR).unwrap_or_else(zeros));
                let (y, c) = ycconv::comp_to_yc(&self.std, ctx.frame, ctx.abs_start, &ras, &yy, &pb, &pr);
                (y, Some(c))
            }
            _ => (std::mem::take(&mut b.video), None),
        };
        let pulse = wire_of(b, wire::DROPOUT);
        let ref_in = if self.p.idx("genlock") == 2 { None } else { wire_of(b, wire::REF) };
        let mut pm = ntsc_base::prof::start();
        b.drop_interface_wires();
        b.wires.retain(|w| w.0 != wire::REF && w.0 != wire::DROPOUT);

        // ---- 1. input stream
        if self.buf.is_empty() {
            self.buf0 = ctx.abs_start;
        } else if self.buf0 + self.buf.len() as u64 != ctx.abs_start {
            // discontinuity (should not happen): restart the input side
            let std = self.std.clone();
            self.buf.clear();
            self.cbuf.clear();
            self.dbuf.clear();
            self.buf0 = ctx.abs_start;
            self.sl = Slicer::new(&std);
            self.started = false;
            // the line tracker's state belongs to the old input time base
            self.vlock = false;
            self.last_meas = None;
            self.miss = 0;
        }
        let prev_len = self.buf.len();
        self.buf.extend_from_slice(&main);
        // ((v0.8.131) the output goes into the input's buffer — pass 3 writes every raster line
        // whole, its sync and blanking first —: no new frame to allocate and clear)
        b.video = main;
        // the other streams kept sample-aligned with it (zeros where they were missing)
        let follow = |v: &mut Vec<f32>, x: Option<Vec<f32>>| match x {
            Some(x) => {
                v.resize(prev_len, 0.0);
                v.extend_from_slice(&x);
            }
            None => v.clear(),
        };
        follow(&mut self.cbuf, chroma);
        follow(&mut self.dbuf, pulse);
        self.sl.run(&self.std, &self.buf, self.buf0);

        pm.lap(57, "tbc input + slicer");
        // ---- 2. line tracking -> write jobs
        let mut jobs = Vec::new();
        let mut done = Vec::new();
        self.track(&mut jobs, &mut done);
        let yc_in = !self.cbuf.is_empty();
        if (yc_in || self.adc.split) && self.cstore.is_empty() {
            self.cstore = vec![0.0; self.store.len()];
        }
        if !jobs.is_empty() {
            let do_src = self.p.idx("do_src");
            let w = WCfg {
                do_lvl: self.p.get("do_level"),
                det: do_src != 1,
                pulse: (do_src != 0).then(|| self.p.idx("do_delay") * spl),
                yc_in,
                adc: &self.adc,
                pal_sign: if self.pal_vote >= 0.0 { 1.0 } else { -1.0 },
            };
            let mut slots: Vec<Option<&mut [f32]>> = self.store.chunks_mut(spl).map(Some).collect();
            let mut cslots: Vec<Option<&mut [f32]>> = self.cstore.chunks_mut(spl).map(Some).collect();
            let want_c = yc_in || self.adc.split;
            let work: Vec<(&Job, &mut [f32], Option<&mut [f32]>)> = jobs
                .iter()
                .filter_map(|j| slots[j.rec].take().map(|s| (j, s, if want_c { cslots.get_mut(j.rec).and_then(|c| c.take()) } else { None })))
                .collect();
            let (tb, std) = (&self.tb, &self.std);
            let ins = Ins { y: &self.buf, c: &self.cbuf, d: &self.dbuf, buf0: self.buf0 };
            let res: Vec<JobRes> = work
                .into_par_iter()
                .map_init(WScratch::default, |ws, (j, line, cl)| Tbc::write_line(tb, std, &w, &ins, j, line, cl, ws))
                .collect();
            // sequential post-pass: burst -> eps, PAL ident, colour presence, ACC
            let a = self.std.burst_amp;
            let pal = self.std.color == ColorSystem::Pal;
            for r in res {
                // (each frame's picture lines without a usable sync: a frame mostly without is not
                // shown; lines spoilt by dropouts are the compensator's)
                if r.video_line {
                    match self.frame_bad.iter_mut().find(|e| e.0 == r.frame) {
                        Some(e) => {
                            e.1 += !r.sync_ok as u32;
                            e.2 += 1;
                        }
                        None => {
                            self.frame_bad.push_back((r.frame, !r.sync_ok as u32, 1));
                            while self.frame_bad.len() > 2 * NSLOT {
                                self.frame_bad.pop_front();
                            }
                        }
                    }
                }
                let rec = &mut self.recs[r.rec];
                rec.frame = r.frame;
                rec.g = r.g;
                rec.bad = r.bad;
                rec.drops = r.drops;
                rec.yc = r.yc;
                rec.burst_ok = false;
                if r.burst_line && self.std.color != ColorSystem::Secam {
                    let amp = (r.b.0 * r.b.0 + r.b.1 * r.b.1).sqrt();
                    let present = amp > 0.3 * a && r.sync_ok && !r.bad;
                    self.colour += 0.02 * ((amp > 0.3 * a) as i32 as f32 - self.colour);
                    if present {
                        // -j b: NTSC burst (j a) -> real axis
                        let (pr, pi) = (r.b.1 / amp, -r.b.0 / amp);
                        let mut alt = 1i8;
                        if pal {
                            if let Some((pg, qr, qi)) = self.prev_b {
                                if pg == r.g - 1 {
                                    let (sr, si) = (pr + qr, pi + qi);
                                    // swing of this line vs the two-line average: -alt * 45°
                                    let d = pi * sr - pr * si;
                                    let vote = if d > 0.0 { -1.0 } else { 1.0 } * alt_of(r.g) as f32;
                                    self.pal_vote = (0.9 * self.pal_vote + vote).clamp(-4.0, 4.0);
                                }
                            }
                            self.prev_b = Some((r.g, pr, pi));
                            alt = if self.pal_vote >= 0.0 { alt_of(r.g) } else { -alt_of(r.g) };
                        }
                        // eps = arg(-j b) (NTSC); PAL adds alt·45° (removes the V-switch swing)
                        let e = if pal {
                            // (pr + j pi) * (1 + j alt)/sqrt2 -> phase + alt*45°
                            (pi as f64).atan2(pr as f64) + alt as f64 * PI / 4.0
                        } else {
                            (pi as f64).atan2(pr as f64)
                        };
                        rec.eps = wrap_pi(e) as f32;
                        rec.alt = alt;
                        rec.burst_ok = true;
                        rec.cgain = (a / amp).clamp(0.25, 4.0);
                        // (v0.8.131) the ACC: the burst's gain followed over ACC_LINES
                        self.acc_s += (rec.cgain - self.acc_s) / ACC_LINES;
                        self.eps_hold = rec.eps;
                        self.cgain_hold = rec.cgain;
                    } else {
                        rec.eps = self.eps_hold;
                        rec.cgain = self.cgain_hold;
                        rec.alt = if pal {
                            if self.pal_vote >= 0.0 { alt_of(r.g) } else { -alt_of(r.g) }
                        } else {
                            1
                        };
                        rec.burst_ok = false;
                        if pal {
                            self.prev_b = None;
                        }
                    }
                } else {
                    rec.eps = self.eps_hold;
                    rec.cgain = self.cgain_hold;
                    rec.alt = if self.pal_vote >= 0.0 { alt_of(r.g) } else { -alt_of(r.g) };
                }
                rec.acc = self.acc_s;
            }
        }
        pm.lap(58, "tbc write side");
        // the frames' ends: the newest written whole (what a freeze may hold)
        for f in done {
            self.complete = Some(self.complete.map_or(f, |c| c.max(f)));
        }

        // ---- 3. (v0.8.131) the output's timing: the reference (the Ref input; held when it goes —
        //      the output runs on from its last timing, as a sync generator's counters do — else
        //      the house raster) plus system H timing; whole lines on the read side, the rest a
        //      post-delay
        let fs = self.std.fs;
        let frame_len = (spl * lines) as f64;
        let gl = self.p.idx("genlock");
        if gl == 2 {
            self.rl = None;
            self.rl_live = false;
        } else if let Some(x) = ref_in.as_deref() {
            match measure_ref(&self.std, &self.tb, x, ctx.abs_start) {
                Some(m) => {
                    let prev = self.rl;
                    // (a steady reference's H and SC smoothed over a few frames, a jump taken at
                    // once; one without burst keeps the subcarrier as it ran)
                    let mut n = RefMeas { sc: m.sc.or(prev.and_then(|o| o.sc)), alt: m.alt.or(prev.and_then(|o| o.alt)), ..m };
                    if let Some(o) = prev.filter(|o| o.v == m.v && (o.h - m.h).abs() < 1.0) {
                        n.h = o.h + 0.3 * (m.h - o.h);
                        if let (Some(a), Some(b)) = (o.sc, m.sc) {
                            if wrap_pi(a - b).abs() < 0.3 {
                                n.sc = Some(wrap_pi(a + 0.3 * wrap_pi(b - a)));
                            }
                        }
                    }
                    self.rl = Some(n);
                    self.rl_live = true;
                    self.rl_miss = 0;
                }
                None => {
                    self.rl_miss += 1;
                    if self.rl_miss > 2 {
                        self.rl_live = false;
                    }
                }
            }
        } else {
            self.rl_live = false;
        }
        // (live: 0 internal, 1 locked to the Ref input, 2 its timing held — the reference lost —
        // or Ref chosen with nothing on it)
        let genlock = if self.rl_live {
            1.0
        } else if self.rl.is_some() || gl == 1 {
            2.0
        } else {
            0.0
        };
        let r = self.rl.unwrap_or(RefMeas { v: 0, h: 0.0, sc: None, alt: None });
        let (r_sc, r_alt) = (r.sc.unwrap_or(0.0), r.alt.unwrap_or(1));
        let ht = self.p.get("h_timing") as f64 * 1e-6 * fs;
        let d_tot = (r.v as f64 * spl as f64 + r.h + ht).rem_euclid(frame_len);
        // whole lines `dl` and a post-delay `ds` (never under POST_MIN: the interpolator's taps);
        // a delay under that is taken a frame longer, `m`: the reference's frames are then
        // numbered one on from the house raster's (its V-switch, its 4-field sequence)
        let (dl, ds, m) = if d_tot < 1e-3 || frame_len - d_tot < 1e-3 {
            (0usize, 0.0f64, 0i64)
        } else {
            let (d, m) = if d_tot < POST_MIN { (d_tot - POST_MIN + frame_len, 1) } else { (d_tot - POST_MIN, 0) };
            let dl = ((d / spl as f64).floor() as usize).min(lines - 1);
            (dl, d - (dl * spl) as f64 + POST_MIN, m)
        };
        // the subcarrier: the reference's, moved with the H timing (a pure delay, as the units'
        // timing controls: SC-H kept), plus the SC phase; the post-delay's own turn made up
        let w_sc = 2.0 * PI * self.std.fsc / fs;
        let dphi = r_sc - w_sc * ht + (self.p.get("sc_phase") as f64).to_radians() + w_sc * ds;

        // ---- 4. the frames shown: reference frame kt starts at raster line dl of this block;
        //      the synchroniser's pick, or the holds (freeze, strobe, film)
        let k = ctx.frame as i64;
        let kt = k + m;
        let extra = self.p.idx("delay") as i64;
        if extra != self.last_extra {
            self.d_off = None;
            self.last_extra = extra;
        }
        let tr = ctx.abs_start as f64 + (dl * spl) as f64;
        let fo_new = self.choose(kt, tr, extra);
        if let Some(f) = fo_new {
            self.picks.retain(|e| e.0 != kt);
            self.picks.push_back((kt, f));
            while self.picks.len() > 4 {
                self.picks.pop_front();
            }
        }
        let fo_old = self.picks.iter().find(|e| e.0 == kt - 1).map(|e| e.1).or(fo_new.map(|f| f - 1));
        // (a frame most of whose picture lines were unusable — the input lost, a deck locking up:
        // its own syncs inside the picture — is not shown, as a synchroniser mutes an input it
        // cannot follow)
        let stable = |f: i64| self.frame_bad.iter().find(|e| e.0 == f).is_none_or(|e| e.1 * 10 <= e.2 * 3);
        let (fo_k, fo_prev) = (fo_new.filter(|&f| stable(f)), fo_old.filter(|&f| stable(f)));
        let fz = self.p.idx("freeze");
        let film_525 = self.std.scan == Scan::L525;
        // film (the DPS-290's film mode, a 24 / 25 frame look): the output field's picture in the
        // 3:2 (525) or 2:2 (625) cadence, and its first field
        let pic_of = |f: i64| -> i64 {
            if film_525 {
                2 * f.div_euclid(5) + (f.rem_euclid(5) >= 3) as i64
            } else {
                f.div_euclid(2)
            }
        };
        let first_field = |p: i64| -> i64 {
            if film_525 {
                5 * p.div_euclid(2) + 3 * p.rem_euclid(2)
            } else {
                2 * p
            }
        };
        // (what a hold takes: the newest frame written whole, not newer than the one shown)
        let src_frame = self.complete.map(|c| fo_k.map_or(c, |f| f.min(c)));
        if fz == 0 {
            self.holds.clear();
            self.hold_mode = 0;
        } else if let Some(f) = src_frame {
            if self.hold_mode != fz {
                self.holds.clear();
                self.strobe_n = 0;
            }
            self.hold_mode = fz;
            if fz == 5 {
                // the pictures of the fields this block shows (reference frames kt − 1 and kt),
                // each of one field (both instants the same)
                let need: Vec<i64> = (2 * (kt - 1)..2 * kt + 2).map(pic_of).collect();
                self.holds.retain(|h| need.contains(&h.pic));
                for p in need {
                    if !self.holds.iter().any(|h| h.pic == p) {
                        let h = self.capture(f, Some(first_field(p).rem_euclid(2) as u8), p);
                        self.holds.push(h);
                    }
                }
            } else {
                self.strobe_n += 1;
                let due = fz == 4 && self.strobe_n >= self.p.get("strobe").max(2.0) as u32;
                if self.holds.is_empty() || due {
                    let field = match fz {
                        2 => Some(0),
                        3 => Some(1),
                        _ => None,
                    };
                    let h = self.capture(f, field, 0);
                    self.holds = vec![h];
                    self.strobe_n = 0;
                }
            }
        }

        // ---- 5. read side, pass 1: each raster line's content decoded — from the frame shown or
        //      a hold, with its dropout donors; a held field's other field made from it — into
        //      `cache`, what was found into `metas`
        let chroma_on = self.p.on("chroma");
        let secam = self.std.color == ColorSystem::Secam;
        let pal = self.std.color == ColorSystem::Pal;
        let colour_present = self.colour > 0.3;
        // (SECAM: the FM chroma passes as it came, no burst to lock to)
        let path = if secam {
            Path::Raw
        } else if !colour_present {
            Path::Mono
        } else if chroma_on {
            Path::Colour
        } else {
            Path::Raw
        };
        let regen_burst = path == Path::Colour;
        let vbi = self.p.on("vbi");
        let mode = self.p.idx("doc");
        let acc = self.p.on("acc");
        let sh = self.p.get("h_pos") as f64 * 1e-6 * fs;
        let fl = spl * lines;
        let lines_n = (n_all / spl).min(lines);
        if self.cache.len() != lines || self.cache.first().is_some_and(|d| d.y.len() != spl) {
            self.cache = vec![Dec::sized(spl); lines];
            self.cache2 = vec![Dec::sized(spl); lines];
            self.metas = vec![LineMeta::default(); lines];
        }
        let mut cache = std::mem::take(&mut self.cache);
        let mut cache2 = std::mem::take(&mut self.cache2);
        let mut metas = std::mem::take(&mut self.metas);
        let doc_lines = std::sync::atomic::AtomicU32::new(0);
        {
            let me = &*self;
            let tb = &me.tb;
            let store = Src { y: &me.store, c: &me.cstore, recs: &me.recs };
            let holds = &me.holds;
            cache.par_iter_mut().zip(metas.par_iter_mut()).enumerate().for_each_init(
                || (Dec::sized(spl), Scratch::default()),
                |(d2, sc), (idx, (d, mt))| {
                    *mt = LineMeta::default();
                    if idx >= lines_n {
                        return;
                    }
                    let lr = (idx + lines - dl) % lines;
                    let krt = if idx >= dl { kt } else { kt - 1 };
                    let li = tb.ltab[krt.rem_euclid(2) as usize][lr];
                    let pass_vbi = li.video.is_none() && li.first == LPulse::HSync && li.second == LPulse::None && vbi;
                    let gate_ty = match li.video {
                        Some((_, gt)) => {
                            let gi = gt as usize;
                            if vbi && gi == 2 { 0 } else { gi }
                        }
                        None if pass_vbi => 0,
                        None => return,
                    };
                    // (the VBI's data lines pass as they came: teletext, VITS, no colour decoding)
                    let lpath = if li.video.is_none() && path == Path::Colour { Path::Raw } else { path };
                    let early = li.burst && path != Path::Colour;
                    let gi = gate_ty + if early { 3 } else { 0 };
                    let (_, ka, kb) = tb.gates[gi];
                    let ka_pic = tb.gates[gate_ty].1;
                    let field = tb.field[lr];
                    let fidx = 2 * krt + field as i64;
                    let hold = if fz == 5 { holds.iter().find(|h| h.pic == pic_of(fidx)) } else { holds.first() };
                    let (src, own, donor, fofs, sframe, hfield) = match hold {
                        Some(h) => {
                            let (o, dn) = Tbc::pick_hold(h, lr, mode);
                            (Src { y: &h.y, c: &h.c, recs: &h.recs }, o, dn, 0usize, h.frame, h.field)
                        }
                        None => {
                            let Some(f) = (if idx >= dl { fo_k } else { fo_prev }) else { return };
                            let (o, dn) = me.pick(f, lr, mode);
                            (store, o, dn, f.rem_euclid(NSLOT as i64) as usize * lines, f, None)
                        }
                    };
                    let Some(ri) = own else { return };
                    // a field made from the held one: each picture line the mean of the two around
                    // it (the colour path; a passed chroma's lines would cancel: the line above
                    // whole)
                    let pair = hfield.filter(|&hf| hf != field).and(li.video).map(|(row, _)| {
                        let at = |r: Option<usize>| r.and_then(|r| tb.row_line.get(r).copied()).filter(|&l| l != usize::MAX);
                        let (up, dn) = (at(row.checked_sub(1)), at(Some(row + 1)));
                        (up.or(dn).unwrap_or(lr), dn.or(up).unwrap_or(lr))
                    });
                    let mut carrier = None;
                    match pair {
                        Some((la, lb)) => {
                            me.decode(src, fofs + la, lpath, acc, sh, ka, kb, sc, d);
                            if lpath == Path::Colour {
                                me.decode(src, fofs + lb, lpath, acc, sh, ka, kb, sc, d2);
                                d.mix_from(d2, ka, kb);
                            }
                        }
                        None => {
                            carrier = me.decode(src, ri, lpath, acc, sh, ka, kb, sc, d);
                            if let Some(di) = donor {
                                me.decode(src, di, lpath, acc, sh, ka, kb, sc, d2);
                                let shi = sh.round() as isize;
                                for &(s, e) in &src.recs[ri].drops {
                                    let s = ((s as isize + shi).max(0) as usize).max(ka);
                                    let e = ((e as isize + shi).max(0) as usize).min(kb);
                                    if e > s {
                                        d.copy_from(d2, s, e);
                                    }
                                }
                                carrier = None;
                            }
                            if donor.is_some() || ri != fofs + lr {
                                doc_lines.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            }
                        }
                    }
                    *mt = LineMeta { on: true, gi, ka, kb, ka_pic, raw: lpath == Path::Raw, frame: sframe, field, ..LineMeta::default() };
                    if let Some((ph, w, cg, alt, a, b)) = carrier.filter(|_| li.video.is_some() && !src.recs[ri].yc) {
                        *mt = LineMeta { comb: true, ph, w, cg, alt, a, b, ..*mt };
                    }
                },
            );
        }

        pm.lap(59, "tbc pass 1 decode");
        // ---- 6. pass 2: the composite's chroma combed (colour path, stored composite lines). In
        //      the colour differences, the lines `comb_d` apart in the field — NTSC's next line,
        //      PAL's second, where the subcarrier has turned half a cycle — carry the same chroma
        //      but the luma's detail at the subcarrier turned over: their mean keeps the chroma and
        //      cancels that detail, which goes back to the luma (a 3-line adaptive comb, as the
        //      DPS-290's: where the outer lines' colour differs, the 2-line comb on the side that
        //      matches, else the band-pass alone)
        let cyc = |l: usize| ((l * spl) as f64 * self.std.sc_num as f64 / self.std.sc_den as f64).fract();
        let comb_d = if secam {
            0
        } else if (cyc(1) - 0.5).abs() < 0.02 {
            1
        } else if (cyc(2) - 0.5).abs() < 0.02 {
            2
        } else {
            0
        };
        let vw = self.std.v_white;
        let vb = self.std.v_black;
        let cthr = 0.05 * (vw - vb);
        // ((v0.8.131) only the lines combed are written to `cache2` — their luma and colour
        // differences; `combed` says which: the others, and every line's chroma as it came, are
        // read from `cache`)
        let mut combed = std::mem::take(&mut self.combed);
        combed.clear();
        combed.resize(lines, false);
        {
            let (cache, metas) = (&cache, &metas);
            cache2.par_iter_mut().zip(combed.par_iter_mut()).enumerate().for_each_init(
                || (Vec::new(), Vec::new()),
                |(pc, ps), (idx, (o, done))| {
                    let mt = metas[idx];
                    if !mt.on || !mt.comb || comb_d == 0 {
                        return;
                    }
                    let nb = |j: isize| -> Option<&Dec> {
                        let i = idx as isize + j;
                        if i < 0 || i as usize >= metas.len() {
                            return None;
                        }
                        let q = metas[i as usize];
                        (q.comb && q.frame == mt.frame && q.field == mt.field).then(|| &cache[i as usize])
                    };
                    let (up, dn) = (nb(-(comb_d as isize)), nb(comb_d as isize));
                    let (ka, kb) = (mt.ka, mt.kb);
                    let (a, b) = (mt.a.max(ka), mt.b.min(kb));
                    if (up.is_none() && dn.is_none()) || b <= a {
                        return;
                    }
                    *done = true;
                    let c = &cache[idx];
                    for (dst, src) in [(&mut o.y, &c.y), (&mut o.u, &c.u), (&mut o.v, &c.v)] {
                        dst[ka..a].copy_from_slice(&src[ka..a]);
                        dst[b..kb].copy_from_slice(&src[b..kb]);
                    }
                    // the stored line's carrier: what the comb takes off the chroma goes back to the
                    // luma
                    let n = b - a;
                    rotor(mt.ph + mt.w * (a as f64 - mt.a as f64), mt.w, 1.0, n, pc, ps);
                    let (pc, ps) = (&pc[..n], &ps[..n]);
                    let icg = 1.0 / mt.cg;
                    let alt = mt.alt;
                    let (y0s, u0s, v0s) = (&c.y[a..b], &c.u[a..b], &c.v[a..b]);
                    let (oy, ou, ov) = (&mut o.y[a..b], &mut o.u[a..b], &mut o.v[a..b]);
                    // (each sample's choice made by selects, not branches: the loops vectorise)
                    match (up, dn) {
                        (Some(p), Some(q)) => {
                            let (pu, pv, qu, qv) = (&p.u[a..b], &p.v[a..b], &q.u[a..b], &q.v[a..b]);
                            for j in 0..n {
                                let (u0, v0) = (u0s[j], v0s[j]);
                                let (pu, pv, qu, qv) = (pu[j], pv[j], qu[j], qv[j]);
                                // the outer lines agree: the 3-line comb; else the 2-line comb on the
                                // side nearer this line, if near enough; else the band-pass alone
                                let three = (pu - qu).abs() + (pv - qv).abs() < cthr;
                                let np = (pu - u0).abs() + (pv - v0).abs();
                                let nq = (qu - u0).abs() + (qv - v0).abs();
                                let (su, sv, ns) = if np <= nq { (pu, pv, np) } else { (qu, qv, nq) };
                                let two = ns < 2.0 * cthr;
                                let uc = if three {
                                    0.25 * (pu + 2.0 * u0 + qu)
                                } else if two {
                                    0.5 * (u0 + su)
                                } else {
                                    u0
                                };
                                let vc = if three {
                                    0.25 * (pv + 2.0 * v0 + qv)
                                } else if two {
                                    0.5 * (v0 + sv)
                                } else {
                                    v0
                                };
                                ou[j] = uc;
                                ov[j] = vc;
                                oy[j] = y0s[j] + ((u0 - uc) * ps[j] + alt * (v0 - vc) * pc[j]) * icg;
                            }
                        }
                        (Some(s), None) | (None, Some(s)) => {
                            let (su, sv) = (&s.u[a..b], &s.v[a..b]);
                            for j in 0..n {
                                let (u0, v0) = (u0s[j], v0s[j]);
                                let (su, sv) = (su[j], sv[j]);
                                let two = (su - u0).abs() + (sv - v0).abs() < 2.0 * cthr;
                                let uc = if two { 0.5 * (u0 + su) } else { u0 };
                                let vc = if two { 0.5 * (v0 + sv) } else { v0 };
                                ou[j] = uc;
                                ov[j] = vc;
                                oy[j] = y0s[j] + ((u0 - uc) * ps[j] + alt * (v0 - vc) * pc[j]) * icg;
                            }
                        }
                        (None, None) => {}
                    }
                },
            );
        }

        pm.lap(60, "tbc pass 2 comb");
        // ---- 7. pass 3: the chroma's delays against the luma (vertical: the colour of the line
        //      `yc_v` before in the field; horizontal: moved in time), noise reduction, the proc
        //      amp, the colour back on the output's subcarrier, the converters; the regenerated
        //      burst; the advanced sync
        let yc_v: isize = match self.p.idx("yc_v") {
            0 => 1,
            2 => -1,
            3 => -2,
            _ => 0,
        };
        let yc_h = (self.p.get("yc_h") as f64 * 1e-9 * fs).round() as isize;
        let gv = 10f32.powf(self.p.get("v_level") / 20.0);
        let blk = self.p.get("black") * vw / 100.0;
        let gc = 10f32.powf(self.p.get("c_level") / 20.0) * gv;
        let (hs, hc) = (self.p.get("hue").to_radians().sin(), self.p.get("hue").to_radians().cos());
        let (bu, bv) = (1.0 + self.p.get("bal_b") / 100.0, 1.0 + self.p.get("bal_r") / 100.0);
        let ky = NR_KMAX * self.p.get("nr_y") / 100.0;
        let kcn = if path == Path::Colour { NR_KMAX * self.p.get("nr_c") / 100.0 } else { 0.0 };
        let nr_on = ky > 0.0 || kcn > 0.0;
        let nthr = (self.p.get("nr_thr") * vw / 100.0).max(1e-4);
        if !nr_on {
            self.nr_ok = false;
        }
        let mut nr = std::mem::take(&mut self.nr);
        if nr_on && nr.len() != 3 * fl {
            nr = vec![0.0; 3 * fl];
            self.nr_ok = false;
        }
        let nr_ok = self.nr_ok;
        let adv = if self.p.idx("adv") == 0 { 32i64 } else { 0 };
        let adv_k = 4.0 / self.std.v_sync.abs();
        let [want_yc, want_comp, want_adv] = self.out_used;
        let want_y = want_yc || want_comp;
        let mut yo_all = if want_y { vec![0.0f32; n_all] } else { Vec::new() };
        let mut co_all = if want_y { vec![0.0f32; n_all] } else { Vec::new() };
        let mut ao_all = if want_adv { vec![0.0f32; n_all] } else { Vec::new() };
        let me = &*self;
        let tb = &me.tb;
        let std = &me.std;
        let g_base = (ctx.abs_start / spl as u64) as i64;
        let half = spl / 2;
        let frame_abs = ctx.abs_start;
        b.video[lines_n * spl..].fill(0.0);
        let mut out_l: Vec<Option<&mut [f32]>> = b.video.chunks_mut(spl).map(Some).collect();
        let mut yo_l: Vec<Option<&mut [f32]>> = yo_all.chunks_mut(spl).map(Some).collect();
        let mut co_l: Vec<Option<&mut [f32]>> = co_all.chunks_mut(spl).map(Some).collect();
        let mut ao_l: Vec<Option<&mut [f32]>> = ao_all.chunks_mut(spl).map(Some).collect();
        let nl = nr.len();
        let (nry, nrr) = nr.split_at_mut(fl.min(nl));
        let nl = nrr.len();
        let (nru, nrv) = nrr.split_at_mut(fl.min(nl));
        let mut ny: Vec<Option<&mut [f32]>> = nry.chunks_mut(spl).map(Some).collect();
        let mut nu: Vec<Option<&mut [f32]>> = nru.chunks_mut(spl).map(Some).collect();
        let mut nv: Vec<Option<&mut [f32]>> = nrv.chunks_mut(spl).map(Some).collect();
        type Nr<'a> = Option<(&'a mut [f32], &'a mut [f32], &'a mut [f32])>;
        type Work<'a> = (usize, &'a mut [f32], Option<&'a mut [f32]>, Option<&'a mut [f32]>, Option<&'a mut [f32]>, Nr<'a>);
        let mut work: Vec<Work> = Vec::with_capacity(lines_n);
        for idx in 0..lines_n {
            let lr = (idx + lines - dl) % lines;
            let n3 = if nr_on { Some((ny[lr].take().unwrap(), nu[lr].take().unwrap(), nv[lr].take().unwrap())) } else { None };
            let yo = yo_l.get_mut(idx).and_then(|x| x.take());
            let co = co_l.get_mut(idx).and_then(|x| x.take());
            let ao = ao_l.get_mut(idx).and_then(|x| x.take());
            work.push((idx, out_l[idx].take().unwrap(), yo, co, ao, n3));
        }
        let (cacher, cache2r, metasr, combedr) = (&cache, &cache2, &metas, &combed);
        // (a line's luma and colour differences: the comb's, else as decoded)
        let srcd = |j: usize| -> &Dec { if combedr[j] { &cache2r[j] } else { &cacher[j] } };
        work.into_par_iter().for_each_init(
            || (Dec::sized(spl), (Vec::<f32>::new(), Vec::<f32>::new(), Vec::<f32>::new(), Vec::<f32>::new())),
            |(d, (t0, t1, t2, t3)), (idx, out, mut yo, mut co, ao, nrs)| {
                let lr = (idx + lines - dl) % lines;
                let krt = if idx >= dl { kt } else { kt - 1 };
                let li = tb.ltab[krt.rem_euclid(2) as usize][lr];
                out[..half].copy_from_slice(&tb.half[li.first as usize]);
                out[half..].copy_from_slice(&tb.half[li.second as usize]);
                if let Some(y) = yo.as_deref_mut() {
                    y.copy_from_slice(out);
                }
                let g_out = g_base + idx as i64;
                // (PAL: the reference's V-switch on the reference's own line numbering)
                let alt_out = if pal { r_alt as f32 * alt_of(g_out - dl as i64 + r.v as i64 + m * lines as i64) as f32 } else { 1.0 };
                // the output carrier at this line's start
                let ph0 = 2.0 * PI * std.sc_phase(frame_abs + (idx * spl) as u64) + dphi;
                let (s0, c0) = (ph0.sin() as f32, ph0.cos() as f32);
                let mt = metasr[idx];
                if mt.on {
                    let (ka, kb) = (mt.ka, mt.kb);
                    // ((v0.8.131) the planes are read where they are; one a step below changes is
                    // copied into `d` first — `y_own`, `uv_own` —: most lines need no copy)
                    let cur = srcd(idx);
                    let mut uv_line = idx;
                    let (mut y_own, mut uv_own) = (false, false);
                    if !mt.raw {
                        // the chroma's vertical delay: the colour of the line `yc_v` before (none
                        // there in the field: as it is)
                        if yc_v != 0 {
                            let j = idx as isize - yc_v;
                            if j >= 0 && (j as usize) < metasr.len() {
                                let q = metasr[j as usize];
                                if q.on && !q.raw && q.frame == mt.frame && q.field == mt.field {
                                    uv_line = j as usize;
                                }
                            }
                        }
                        // its horizontal delay (+ late)
                        if yc_h != 0 {
                            let s = srcd(uv_line);
                            for (src, dst) in [(&s.u, &mut d.u), (&s.v, &mut d.v)] {
                                for k in ka..kb {
                                    let j = k as isize - yc_h;
                                    dst[k] = if j >= ka as isize && j < kb as isize { src[j as usize] } else { 0.0 };
                                }
                            }
                            uv_own = true;
                        }
                    }
                    // recursive noise reduction against the last frame's output of this line: the
                    // motion detector takes the frame difference low-passed (5 samples, ≈ 0.3 µs)
                    // so the noise itself does not read as motion; full recursion under half the
                    // threshold, none from the threshold up (the units' recursion curve: a flat
                    // floor for the noise, then falling with the difference)
                    if let Some((py, pu, pv)) = nrs {
                        if nr_ok {
                            let lp5 = |x: &[f32], o: &mut Vec<f32>| {
                                let n = x.len();
                                o.clear();
                                o.resize(n, 0.0);
                                let mut acc = 0.0f32;
                                for v in &x[..n.min(2)] {
                                    acc += v;
                                }
                                for j in 0..n {
                                    if j + 2 < n {
                                        acc += x[j + 2];
                                    }
                                    if j >= 3 {
                                        acc -= x[j - 3];
                                    }
                                    let cnt = (j + 3).min(n) - j.saturating_sub(2);
                                    o[j] = acc / cnt as f32;
                                }
                            };
                            let rec = |k_max: f32, m: f32| k_max * (2.0 - 2.0 * m / nthr).clamp(0.0, 1.0);
                            d.y[ka..kb].copy_from_slice(&cur.y[ka..kb]);
                            y_own = true;
                            t0.clear();
                            t0.extend((ka..kb).map(|k| d.y[k] - py[k]));
                            lp5(t0, t1);
                            for (j, k) in (ka..kb).enumerate() {
                                d.y[k] -= rec(ky, t1[j].abs()) * t0[j];
                            }
                            if kcn > 0.0 && !mt.raw {
                                if !uv_own {
                                    let s = srcd(uv_line);
                                    d.u[ka..kb].copy_from_slice(&s.u[ka..kb]);
                                    d.v[ka..kb].copy_from_slice(&s.v[ka..kb]);
                                    uv_own = true;
                                }
                                t0.clear();
                                t0.extend((ka..kb).map(|k| d.u[k] - pu[k]));
                                lp5(t0, t1);
                                t2.clear();
                                t2.extend((ka..kb).map(|k| d.v[k] - pv[k]));
                                lp5(t2, t3);
                                for (j, k) in (ka..kb).enumerate() {
                                    let kk = rec(kcn, t1[j].abs() + t3[j].abs());
                                    d.u[k] -= kk * t0[j];
                                    d.v[k] -= kk * t2[j];
                                }
                            }
                        }
                        // (the line as it leaves the reducer: the next frame's reference)
                        let ys: &[f32] = if y_own { &d.y } else { &cur.y };
                        py[ka..kb].copy_from_slice(&ys[ka..kb]);
                        let s = srcd(uv_line);
                        let (us, vs): (&[f32], &[f32]) = if uv_own { (&d.u, &d.v) } else { (&s.u, &s.v) };
                        pu[ka..kb].copy_from_slice(&us[ka..kb]);
                        pv[ka..kb].copy_from_slice(&vs[ka..kb]);
                    }
                    // proc amp (levels on the picture only: blanking stays the reference), the
                    // colour back on the output's subcarrier, the converters — into `t2` (luma)
                    // and `t3` (chroma), [ka, kb)
                    let s = srcd(uv_line);
                    let ys: &[f32] = if y_own { &d.y[ka..kb] } else { &cur.y[ka..kb] };
                    let (us, vs): (&[f32], &[f32]) = if uv_own { (&d.u[ka..kb], &d.v[ka..kb]) } else { (&s.u[ka..kb], &s.v[ka..kb]) };
                    let raws = &cacher[idx].raw[ka..kb];
                    let n = kb - ka;
                    let np = mt.ka_pic.clamp(ka, kb) - ka;
                    t2.clear();
                    t2.resize(n, 0.0);
                    t3.clear();
                    t3.resize(n, 0.0);
                    let (ty, tc) = (&mut t2[..n], &mut t3[..n]);
                    // (the settings as locals: read through the closure's captures, they were
                    // fetched again after every store and the loops did not vectorise)
                    let (vb, gv, blk, gc, bu, bv, hc, hs) = (vb, gv, blk, gc, bu, bv, hc, hs);
                    let (cq, lq, chq) = (me.adc.comp(), me.adc.luma(), me.adc.chroma());
                    ty[..np].copy_from_slice(&ys[..np]);
                    for (o, &y) in ty[np..].iter_mut().zip(&ys[np..]) {
                        *o = vb + gv * (y - vb) + blk;
                    }
                    if mt.raw {
                        tc[..np].copy_from_slice(&raws[..np]);
                        for (o, &x) in tc[np..].iter_mut().zip(&raws[np..]) {
                            *o = x * gc;
                        }
                    } else {
                        let (c1, s1) = (&tb.c1[ka..kb], &tb.s1[ka..kb]);
                        for j in 0..n {
                            let (u, v) = (us[j], vs[j]);
                            let u2 = gc * bu * (u * hc - v * hs);
                            let v2 = gc * bv * (u * hs + v * hc);
                            let sn = s0 * c1[j] + c0 * s1[j];
                            let cs = c0 * c1[j] - s0 * s1[j];
                            tc[j] = u2 * sn + alt_out * v2 * cs;
                        }
                    }
                    let gate = &tb.gates[mt.gi].0[ka..kb];
                    for (j, o) in out[ka..kb].iter_mut().enumerate() {
                        *o += gate[j] * cq.code(ty[j] + tc[j]);
                    }
                    if let Some(yv) = yo.as_deref_mut() {
                        for (j, o) in yv[ka..kb].iter_mut().enumerate() {
                            *o += gate[j] * lq.code(ty[j]);
                        }
                    }
                    if let Some(cv) = co.as_deref_mut() {
                        for (j, o) in cv[ka..kb].iter_mut().enumerate() {
                            *o = gate[j] * chq.code(tc[j]);
                        }
                    }
                }
                // regenerated burst (locked to the output reference)
                let burst = |o: &mut [f32]| {
                    let a = std.burst_amp;
                    for kk in tb.brange.0..tb.brange.1 {
                        let sn = s0 * tb.c1[kk] + c0 * tb.s1[kk];
                        let cs = c0 * tb.c1[kk] - s0 * tb.s1[kk];
                        let v = match std.color {
                            ColorSystem::Ntsc => -a * sn,
                            _ => a * std::f32::consts::FRAC_1_SQRT_2 * (-sn + alt_out * cs),
                        };
                        o[kk] += tb.burst_env[kk] * v;
                    }
                };
                if li.burst && regen_burst {
                    burst(out);
                    if let Some(cv) = co.as_deref_mut() {
                        burst(cv);
                    }
                }
                // advanced sync: 4 V composite sync, `adv` lines ahead of this output
                if let Some(ao) = ao {
                    let ga = g_out - dl as i64 + m * lines as i64 + adv;
                    let lia = tb.ltab[ga.div_euclid(lines as i64).rem_euclid(2) as usize][ga.rem_euclid(lines as i64) as usize];
                    for (o, &v) in ao[..half].iter_mut().zip(&tb.half[lia.first as usize]) {
                        *o = adv_k * v;
                    }
                    for (o, &v) in ao[half..].iter_mut().zip(&tb.half[lia.second as usize]) {
                        *o = adv_k * v;
                    }
                }
            },
        );
        self.nr = nr;
        if nr_on {
            self.nr_ok = true;
        }
        self.cache = cache;
        self.cache2 = cache2;
        self.metas = metas;
        self.combed = combed;

        pm.lap(61, "tbc pass 3 output");
        // ---- 8. the sub-line part of the timing, the interface outputs
        let ker = &self.tb.ker;
        if ds > 0.0 {
            post_delay(ker, &mut b.video, &mut self.post[0], ds);
            if want_y {
                post_delay(ker, &mut yo_all, &mut self.post[1], ds);
                post_delay(ker, &mut co_all, &mut self.post[2], ds);
            }
            if want_adv {
                post_delay(ker, &mut ao_all, &mut self.post[3], ds);
            }
        } else {
            self.post = Default::default();
        }
        if want_comp {
            use crate::vcr::ycconv;
            let ras = ycconv::raster(&self.std, &yo_all, self.std.v_sync);
            let [yy, pb, pr] = ycconv::yc_to_comp(&self.std, &mut self.dec_st, ctx.frame, ctx.abs_start, &ras, &yo_all, &co_all);
            b.set_wire(wire::Y_COMP, yy);
            b.set_wire(wire::PB, pb);
            b.set_wire(wire::PR, pr);
        }
        if want_yc {
            b.set_wire(wire::Y, yo_all);
            b.set_wire(wire::C, co_all);
        }
        if want_adv {
            b.set_wire(wire::ADV_SYNC, ao_all);
        }

        pm.lap(62, "tbc post-delay, outputs");
        // ---- 9. trim the input buffer (keep a few lines before the next line)
        let keep_from = (self.t_pred - 4.0 * spl as f64).max(0.0) as u64;
        // (saturating: the buffer can hold fewer than 8 lines at the very start)
        let keep_from = keep_from.min((self.buf0 + self.buf.len() as u64).saturating_sub((lines.min(8) * spl) as u64));
        let drain = |me: &mut Self, d: usize| {
            me.buf.drain(..d);
            if !me.cbuf.is_empty() {
                me.cbuf.drain(..d.min(me.cbuf.len()));
            }
            if !me.dbuf.is_empty() {
                me.dbuf.drain(..d.min(me.dbuf.len()));
            }
            me.buf0 += d as u64;
        };
        if self.started && keep_from > self.buf0 {
            let d = ((keep_from - self.buf0) as usize).min(self.buf.len());
            drain(self, d);
        } else if !self.started {
            let n = self.buf.len();
            let keep = 4 * spl;
            if n > keep {
                drain(self, n - keep);
            }
        }
        self.sl.trim(self.buf0 as f64 - 2.0 * spl as f64);

        // ---- 10. live values
        let mut v = vec![f32::NAN; live::LEN];
        v[live::GENLOCK] = genlock;
        v[live::INPUT] = inp as f32;
        if let Some(t) = fo_k.and_then(|f| self.fstart.iter().find(|e| e.0 == f + extra).map(|e| e.1 - (extra * (spl * lines) as i64) as f64)) {
            v[live::DELAY] = ((tr + ds - t) / spl as f64) as f32;
        }
        if let Some(m) = self.rl {
            v[live::REF_V] = m.v as f32;
            v[live::REF_H] = (m.h / fs * 1e6) as f32;
            if let Some(sc) = m.sc {
                v[live::REF_SC] = sc.to_degrees() as f32;
            }
        }
        v[live::DOC_LINES] = doc_lines.into_inner() as f32;
        v[live::SLIPS] = self.slips as f32;
        v[live::COLOUR] = match path {
            Path::Mono => 0.0,
            Path::Raw => 1.0,
            Path::Colour => 2.0,
        };
        self.live = Some(v);
    }
}

// ===========================================================================
// Proc amp
// ===========================================================================

pub struct ProcAmp {
    p: ParamSet,
    std: Standard,
    buf: Vec<f32>,
    buf0: u64,
    sl: Slicer,
    pal_vote: f32,
    last_b: Option<(f64, f32, f32)>,
    last_h: Option<(f64, i64)>,
    /// Edge shape tables (16x oversampled rc_step) for sync, blanking and burst.
    sync_edge: Vec<f32>,
    blank_edge: Vec<f32>,
    burst_edge: Vec<f32>,
    s1: Vec<f32>,
    c1: Vec<f32>,
    bp: Vec<f32>,
}

const EOS: f64 = 16.0;

fn edge_table(rise: f64, fs: f64) -> Vec<f32> {
    // rc_step over [-w, w] samples, 16x oversampled; index 0 = -w
    let w = (rise / 0.59) * fs * 0.5 + 1.0;
    let n = (2.0 * w * EOS).ceil() as usize + 2;
    (0..n).map(|i| rc_step((i as f64 / EOS - w) / fs, rise) as f32).collect()
}

#[inline]
fn edge_at(t: &[f32], x: f64) -> f32 {
    // x in samples relative to the edge centre
    let w = (t.len() as f64 - 2.0) / (2.0 * EOS);
    let p = (x + w) * EOS;
    if p <= 0.0 {
        0.0
    } else if p >= (t.len() - 1) as f64 {
        1.0
    } else {
        let i = p as usize;
        let f = (p - i as f64) as f32;
        t[i] + (t[i + 1] - t[i]) * f
    }
}

struct PaLine {
    /// Sample range of this segment (absolute) and the sync pulse heading it.
    s0: u64,
    s1: u64,
    fall: f64,
    rise: f64,
    h: bool,
    blank: f32,
    b: (f32, f32),
    burst_ok: bool,
    alt: f32,
}

impl ProcAmp {
    pub fn new(std: &Standard) -> Self {
        let mut s = ProcAmp {
            p: ParamSet::new(vec![
                Param::float("gain", "Video gain", 0.0, 2.0, 1.0, "x"),
                Param::float("black", "Black level / pedestal", -20.0, 20.0, 0.0, "IRE"),
                Param::float("chroma", "Chroma gain", 0.0, 3.0, 1.0, "x"),
                Param::float("hue", "Hue (vs burst)", -180.0, 180.0, 0.0, "°"),
                Param::float("sync", "Sync amplitude", 0.0, 2.0, 1.0, "x"),
                Param::float("burst", "Burst amplitude", 0.0, 3.0, 1.0, "x"),
                Param::float("white_clip", "White clip (150 = off)", 70.0, 150.0, 150.0, "IRE"),
                Param::float("black_clip", "Black clip (-50 = off)", -50.0, 20.0, -50.0, "IRE"),
                Param::choice("regen", "Regenerate", &["Off", "Sync", "Sync + burst"], 0),
            ]),
            std: std.clone(),
            buf: Vec::new(),
            buf0: 0,
            sl: Slicer::new(std),
            pal_vote: 1.0,
            last_b: None,
            last_h: None,
            sync_edge: Vec::new(),
            blank_edge: Vec::new(),
            burst_edge: Vec::new(),
            s1: Vec::new(),
            c1: Vec::new(),
            bp: Vec::new(),
        };
        s.reset(std);
        s
    }

    fn neutral(&self) -> bool {
        let p = &self.p;
        p.get("gain") == 1.0
            && p.get("black") == 0.0
            && p.get("chroma") == 1.0
            && p.get("hue") == 0.0
            && p.get("sync") == 1.0
            && p.get("burst") == 1.0
            && p.get("white_clip") >= 149.9
            && p.get("black_clip") <= -49.9
            && p.idx("regen") == 0
    }

    /// Carrier e^{j 2π sc_phase(n0 + k)} (k < 2·spl), from (s0, c0) =
    /// (sin, cos) of 2π sc_phase(n0).
    #[inline]
    fn carrier(&self, k: usize, s0: f32, c0: f32) -> (f32, f32) {
        (c0 * self.c1[k] - s0 * self.s1[k], s0 * self.c1[k] + c0 * self.s1[k])
    }
}

impl Stage for ProcAmp {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.buf.clear();
        self.buf0 = 0;
        self.sl = Slicer::new(std);
        self.pal_vote = 1.0;
        self.last_b = None;
        self.last_h = None;
        self.sync_edge = edge_table(std.sync_rise, std.fs);
        self.blank_edge = edge_table(std.blank_rise, std.fs);
        self.burst_edge = edge_table(std.burst_rise, std.fs);
        let (s, c) = carrier_tables(std.sc_num, std.sc_den, 2 * std.spl);
        self.s1 = s;
        self.c1 = c;
        self.bp = chroma_bp(std);
    }

    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        if ctx.std.name != self.std.name {
            self.reset(ctx.std);
        }
        let std = self.std.clone();
        let spl = std.spl;
        let n = b.video.len();
        let fs = std.fs;
        if self.buf.is_empty() || self.buf0 + self.buf.len() as u64 != ctx.abs_start {
            // (re)start: keep this block, output it unprocessed (no gap in sync)
            self.buf.clear();
            self.buf0 = ctx.abs_start;
            self.sl = Slicer::new(&std);
            self.buf.extend_from_slice(&b.video);
            self.sl.run(&std, &self.buf, self.buf0);
            return;
        }
        self.buf.extend_from_slice(&b.video);
        self.sl.run(&std, &self.buf, self.buf0);
        // output = previous block (one-frame delay), processed with look-ahead
        let o0 = ctx.abs_start - n as u64;
        let o1 = ctx.abs_start;
        let ob = (o0 - self.buf0) as usize;
        b.video.copy_from_slice(&self.buf[ob..ob + n]);
        if !self.neutral() {
            let p = &self.p;
            let gain = p.get("gain");
            let span = std.v_white; // blanking -> nominal white
            let ire = span / 100.0;
            let ped = p.get("black") * ire;
            let cg = p.get("chroma");
            let hue = p.get("hue") as f64 * PI / 180.0;
            let sgain = p.get("sync");
            let bg = p.get("burst");
            let wc = p.get("white_clip");
            let bc = p.get("black_clip");
            let regen = p.idx("regen");
            let secam = std.color == ColorSystem::Secam;
            let pal = std.color == ColorSystem::Pal;
            // ---- per-line pre-pass (sequential): segments, clamp, burst, PAL ident
            let pre = 0.6e-6 * fs;
            let pulses: Vec<SyncPulse> =
                self.sl.pulses.iter().filter(|q| q.t > o0 as f64 - spl as f64 && q.t < o1 as f64 + 2.0 * pre).copied().collect();
            let mut segs: Vec<PaLine> = Vec::with_capacity(pulses.len());
            let (b0t, b1t) = (std.burst_start, std.burst_start + std.burst_cycles / std.fsc);
            let bm = hann(((b0t + 0.35e-6) * fs) as usize, ((b1t - 0.35e-6) * fs) as usize);
            let porch = if secam {
                (std.hsync_w + 0.3e-6, std.burst_start - 0.1e-6)
            } else {
                (b1t + 0.4e-6, std.active_start - 0.3e-6)
            };
            let buf = &self.buf;
            let bufo = self.buf0;
            let at = |n: u64| buf[(n - bufo) as usize];
            let mut last_blank = 0.0f32;
            for (i, q) in pulses.iter().enumerate() {
                let s0 = (q.t - pre).ceil().max(o0 as f64) as u64;
                let s1 = match pulses.get(i + 1) {
                    Some(nq) => (nq.t - pre).ceil() as u64,
                    None => o1,
                }
                .min(o1)
                .min((q.t + spl as f64 - pre).ceil() as u64);
                let h = q.kind == PKind::H;
                let mut blank = last_blank;
                let mut bph = (0.0f32, 0.0f32);
                let mut burst_ok = false;
                let mut alt = 1.0f32;
                if h {
                    let a = (q.t + porch.0 * fs).round() as u64;
                    let e = (q.t + porch.1 * fs).round() as u64;
                    if a >= bufo && e < bufo + buf.len() as u64 && e > a {
                        blank = (a..e).map(at).sum::<f32>() / (e - a) as f32;
                        last_blank = blank;
                    }
                    if !secam {
                        let n0 = q.t.round() as u64;
                        let (ba, ref bw, bsum) = bm;
                        if n0 + ba as u64 >= bufo && n0 + (ba + bw.len()) as u64 + 2 < bufo + buf.len() as u64 {
                            let ph0 = 2.0 * PI * std.sc_phase(n0);
                            let (s0, c0) = (ph0.sin() as f32, ph0.cos() as f32);
                            let (mut sr, mut si) = (0.0f32, 0.0f32);
                            for (j, &w) in bw.iter().enumerate() {
                                let k = ba + j;
                                let x = (at(n0 + k as u64) - blank) * w;
                                let (cr, ci) = self.carrier(k, s0, c0);
                                sr += x * cr;
                                si -= x * ci;
                            }
                            let g = 2.0 / bsum;
                            bph = (sr * g, si * g);
                            let amp = (bph.0 * bph.0 + bph.1 * bph.1).sqrt();
                            burst_ok = amp > 0.25 * std.burst_amp;
                            if pal && burst_ok {
                                let (pr, pi) = (bph.1 / amp, -bph.0 / amp);
                                // running line counter (parity reference for the V-switch vote)
                                let lc = match self.last_h {
                                    Some((lt, lc)) => lc + ((q.t - lt) / spl as f64).round() as i64,
                                    None => 0,
                                };
                                let fresh = self.last_h.is_none_or(|(lt, _)| q.t > lt + 0.5 * spl as f64);
                                let par = alt_of(lc) as f32;
                                if fresh {
                                    if let Some((lt, qr, qi)) = self.last_b {
                                        if (q.t - lt - spl as f64).abs() < 0.1 * spl as f64 {
                                            // this line's burst vs the previous line's: -alt * 90°
                                            let d = qr * pi - qi * pr; // Im(p * conj(q))
                                            let v = if d > 0.0 { -1.0 } else { 1.0 };
                                            self.pal_vote = (0.9 * self.pal_vote + v * par).clamp(-4.0, 4.0);
                                        }
                                    }
                                    self.last_b = Some((q.t, pr, pi));
                                    self.last_h = Some((q.t, lc));
                                }
                                alt = if self.pal_vote >= 0.0 { par } else { -par };
                            }
                        }
                    }
                }
                if s1 > s0 {
                    segs.push(PaLine { s0, s1, fall: q.t, rise: q.t + q.w, h, blank, b: bph, burst_ok, alt });
                }
            }
            // ---- apply (parallel over segments)
            let mut rest: &mut [f32] = &mut b.video;
            let mut pos = o0;
            let mut parts: Vec<(&PaLine, &mut [f32])> = Vec::with_capacity(segs.len());
            for sgm in &segs {
                if sgm.s0 < pos {
                    continue;
                }
                let (_, r) = std::mem::take(&mut rest).split_at_mut((sgm.s0 - pos) as usize);
                let (mine, r2) = r.split_at_mut((sgm.s1 - sgm.s0) as usize);
                rest = r2;
                pos = sgm.s1;
                parts.push((sgm, mine));
            }
            let me = &*self;
            let do_chroma = cg != 1.0 || hue != 0.0;
            let burst_proc = bg != 1.0 || regen == 2;
            let vs = std.v_sync;
            parts.into_par_iter().for_each_init(
                Scratch::default,
                |sc, (sg, x)| {
                    let bl = sg.blank;
                    let s0 = sg.s0;
                    let tpos = |k: usize| (s0 + k as u64) as f64;
                    // --- sync
                    let (sa, se) = (sg.fall - pre, sg.rise + pre);
                    if regen >= 1 || sgain != 1.0 {
                        for (k, v) in x.iter_mut().enumerate() {
                            let t = tpos(k);
                            if t < sa || t >= se {
                                continue;
                            }
                            if regen >= 1 {
                                let e = edge_at(&me.sync_edge, t - sg.fall) - edge_at(&me.sync_edge, t - sg.rise);
                                *v = bl + vs * sgain * e;
                            } else {
                                let d = *v - bl;
                                if d < 0.0 {
                                    *v = bl + d * sgain;
                                }
                            }
                        }
                    }
                    if !sg.h {
                        return;
                    }
                    let fall = sg.fall;
                    let kf = |t: f64| (fall + t * fs - s0 as f64).max(0.0);
                    // --- burst
                    if !secam && sg.burst_ok && burst_proc {
                        let ka = kf(b0t - 0.5e-6) as usize;
                        let kb = (kf(b1t + 0.5e-6) as usize).min(x.len());
                        if regen == 2 {
                            let amp = (sg.b.0 * sg.b.0 + sg.b.1 * sg.b.1).sqrt().max(1e-6);
                            let (nr, ni) = (sg.b.0 / amp * std.burst_amp * bg, sg.b.1 / amp * std.burst_amp * bg);
                            let n0 = sg.fall.round() as u64;
                            let ph0 = 2.0 * PI * std.sc_phase(n0);
                            let (ps, pc) = (ph0.sin() as f32, ph0.cos() as f32);
                            for k in ka..kb {
                                let t = tpos(k);
                                let env = edge_at(&me.burst_edge, t - (fall + b0t * fs)) - edge_at(&me.burst_edge, t - (fall + b1t * fs));
                                let kk = (s0 + k as u64 - n0) as usize;
                                let (cr, ci) = me.carrier(kk.min(2 * spl - 1), ps, pc);
                                x[k] = bl + env * (nr * cr - ni * ci);
                            }
                        } else {
                            band_apply(me, s0, x, ka, kb, sc, |_k, r, _i| r * (bg - 1.0));
                        }
                    } else if secam && bg != 1.0 {
                        let ka = kf(std.burst_start) as usize;
                        let kb = (kf(std.active_start) as usize).min(x.len());
                        band_apply(me, s0, x, ka, kb, sc, |_k, r, _i| r * (bg - 1.0));
                    }
                    // --- active video: gain, pedestal, chroma, clips
                    let ka = kf(std.active_start - 0.5e-6) as usize;
                    let kb = (kf(std.active_end + 0.5e-6) as usize).min(x.len());
                    if kb <= ka {
                        return;
                    }
                    let ta = fall + std.active_start * fs;
                    let te = fall + std.active_end * fs;
                    // active gate (raised-cosine edges, only the ramps are evaluated)
                    let gg = &mut sc.g;
                    gg.clear();
                    gg.resize(kb - ka, 1.0);
                    let ew = (me.blank_edge.len() as f64) / (2.0 * EOS) + 1.0;
                    let n_g = gg.len();
                    let base = (s0 + ka as u64) as f64;
                    let idx = |t: f64| ((t - base).max(0.0) as usize).min(n_g);
                    for (r0, r1) in [(idx(ta - ew), idx(ta + ew + 1.0)), (idx(te - ew), idx(te + ew + 1.0))] {
                        for (j, g) in gg[r0..r1].iter_mut().enumerate() {
                            let t = base + (r0 + j) as f64;
                            *g = edge_at(&me.blank_edge, t - ta) - edge_at(&me.blank_edge, t - te);
                        }
                    }
                    let a0 = idx(ta - ew);
                    gg[..a0].fill(0.0);
                    let e1 = idx(te + ew + 1.0);
                    gg[e1..].fill(0.0);
                    let gg = std::mem::take(&mut sc.g);
                    if do_chroma {
                        let rot = if secam { 0.0 } else { sg.alt as f64 * hue };
                        let (rc, rs) = ((rot.cos() as f32) * cg, (rot.sin() as f32) * cg);
                        // chroma term (rotated, scaled) replaces the band-pass chroma
                        band_apply(me, s0, x, ka, kb, sc, |k, r, i| gg[k - ka] * ((r * rc - i * rs) - r));
                    }
                    if gain != 1.0 || ped != 0.0 {
                        for (v, &g) in x[ka..kb].iter_mut().zip(&gg) {
                            *v += g * ((*v - bl) * (gain - 1.0) + ped);
                        }
                    }
                    if wc < 149.9 || bc > -49.9 {
                        let hi = bl + wc * ire;
                        let lo = bl + bc * ire;
                        for (v, &g) in x[ka..kb].iter_mut().zip(&gg) {
                            if g > 0.5 {
                                *v = v.clamp(lo, hi);
                            }
                        }
                    }
                    sc.g = gg;
                },
            );
        }
        // trim: keep the current block + 2 lines before it
        let keep_from = ctx.abs_start.saturating_sub(2 * spl as u64);
        if keep_from > self.buf0 {
            let d = (keep_from - self.buf0) as usize;
            self.buf.drain(..d);
            self.buf0 = keep_from;
        }
        self.sl.trim(self.buf0 as f64 - spl as f64);
    }
}

/// Add `f(k, re, im)` of the analytic chroma (complex band-pass of the
/// *input* stream, ×2) to x[k] for k in [ka, kb) of a segment starting at
/// absolute sample `s0`.
#[allow(clippy::too_many_arguments)]
fn band_apply(
    me: &ProcAmp,
    s0: u64,
    x: &mut [f32],
    ka: usize,
    kb: usize,
    sc: &mut Scratch,
    f: impl Fn(usize, f32, f32) -> f32,
) {
    let kb = kb.min(x.len());
    if kb <= ka {
        return;
    }
    let hl = me.bp.len() / 2 + HM;
    let n = kb - ka;
    let a = (s0 + ka as u64) as i64 - hl as i64 - me.buf0 as i64;
    if a < 0 || a as usize + n + 2 * hl > me.buf.len() {
        return;
    }
    let src = &me.buf[a as usize..a as usize + n + 2 * hl];
    let Scratch { c, zr, zi, .. } = sc;
    analytic_chroma(src, &me.bp, n, c, zr, zi);
    for j in 0..n {
        x[ka + j] += f(ka + j, zr[j], zi[j]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    /// Velocity compensation follows a large burst step between two lines
    /// (a colour-under deck whose line rate is off: ≈ 40°/line plus noise):
    /// the picture chroma of the line stays locked to the reference over
    /// the whole line. Before v0.8.93 steps over 1.2 rad were refused and
    /// the right end of such a line kept the full step as hue error.
    /// ((v0.8.131) the line decoded to U / V: their angle stays put along the line)
    #[test]
    fn velocity_compensation_takes_large_steps() {
        let std = Standard::new(System::NtscM);
        let mut t = Tbc::new(&std);
        let spl = std.spl;
        let (ri, g) = (100usize, 100i64);
        let num = std.sc_num as f64 / std.sc_den as f64;
        let p0 = 2.0 * PI * sc_frac(&std, g as i128 * spl as i128);
        let (e0, step) = (0.3f64, 1.5f64);
        let kc = t.tb.kc;
        for (j, &e) in [e0, e0 + step].iter().enumerate() {
            let r = &mut t.recs[ri + j];
            *r = LineRec { frame: 0, g: g + j as i64, bad: false, drops: Vec::new(), burst_ok: true, eps: e as f32, alt: 1, cgain: 1.0, acc: 1.0, yc: false };
        }
        let th = |k: usize| p0 + 2.0 * PI * num * k as f64;
        for k in 0..spl {
            let eps = e0 + step * (k as f64 - kc) / spl as f64;
            t.store[ri * spl + k] = 0.2 * (th(k) + eps).cos() as f32;
        }
        let mut sc = Scratch::default();
        let mut d = Dec::sized(spl);
        let src = Src { y: &t.store, c: &t.cstore, recs: &t.recs };
        t.decode(src, ri, Path::Colour, false, 0.0, 0, spl, &mut sc, &mut d);
        // the chroma (0.2 on +V) decoded at both ends of the line: no residual phase
        for (a, b) in [(300usize, 400usize), (700, 800)] {
            let (u, v) = ((a..b).map(|k| d.u[k] as f64).sum::<f64>(), (a..b).map(|k| d.v[k] as f64).sum::<f64>());
            let err = u.atan2(v).to_degrees();
            assert!(err.abs() < 3.0, "samples {a}..{b}: {err:.1}°");
            assert!((v / (b - a) as f64 - 0.2).abs() < 0.01, "level {}", v / (b - a) as f64);
        }
    }

    // ---- (v0.8.131) the corrector's settings, on a test signal

    /// A picture: (line index, place 0 … 1 across the active line) → (luma volts, U, V volts).
    type Pic<'a> = &'a dyn Fn(usize, f64) -> (f64, f64, f64);

    /// `len` samples of a test signal from absolute sample `n0`, the whole of it `d` samples
    /// late (any size: a reference some lines and a fraction off the house raster): the line
    /// table's syncs, the burst (`bamp` × nominal), the picture; composite, and Y (with the
    /// syncs) / C (with the burst) apart.
    fn signal(std: &Standard, n0: u64, len: usize, d: f64, bamp: f64, pic: Pic) -> (Vec<f32>, Vec<f32>, Vec<f32>) {
        let spl = std.spl;
        let fl = (spl * std.lines) as f64;
        let tabs = [std.line_table(0), std.line_table(1)];
        let pal = std.color == ColorSystem::Pal;
        let secam = std.color == ColorSystem::Secam;
        let num = std.sc_num as f64 / std.sc_den as f64;
        let (mut c, mut y, mut ch) = (vec![0.0f32; len], vec![0.0f32; len], vec![0.0f32; len]);
        let pw = |p: LPulse| match p {
            LPulse::HSync => std.hsync_w,
            LPulse::Eq => std.eq_w,
            LPulse::Broad => std.broad_w,
            LPulse::None => 0.0,
        };
        let pulse = |t: f64, w: f64| if w > 0.0 { rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise) } else { 0.0 };
        for j in 0..len {
            let m = (n0 + j as u64) as f64 - d;
            let fm = (m / fl).floor();
            let q = m - fm * fl;
            let i = ((q / spl as f64).floor() as usize).min(std.lines - 1);
            let k = q - (i * spl) as f64;
            let li = tabs[(fm as u64 % 2) as usize][i];
            let t = std.t_of(k);
            let hh = 0.5 / std.fh;
            let sync = std.v_sync as f64 * (pulse(t, pw(li.first)) + pulse(t - hh, pw(li.second)));
            let mf = m.floor();
            let th = 2.0 * PI * (std.sc_phase(mf as u64) + (m - mf) * num);
            let alt = if pal { std.pal_vswitch(fm as u64, i) as f64 } else { 1.0 };
            let mut cc = 0.0;
            if li.burst && !secam {
                let b0 = std.burst_start;
                let b1 = b0 + std.burst_cycles / std.fsc;
                let env = rc_step(t - b0, std.burst_rise) - rc_step(t - b1, std.burst_rise);
                let a = std.burst_amp as f64 * bamp;
                cc += env * if pal { a * std::f64::consts::FRAC_1_SQRT_2 * (-th.sin() + alt * th.cos()) } else { -a * th.sin() };
            }
            let mut yy = sync;
            if li.video.is_some() {
                let g = rc_step(t - std.active_start, std.blank_rise) - rc_step(t - std.active_end, std.blank_rise);
                let x = ((t - std.active_start) / (std.active_end - std.active_start)).clamp(0.0, 1.0);
                let (lv, u, v) = pic(i, x);
                yy += g * lv;
                if !secam {
                    cc += g * (u * th.sin() + alt * v * th.cos());
                }
            }
            y[j] = yy as f32;
            ch[j] = cc as f32;
            c[j] = (yy + cc) as f32;
        }
        (c, y, ch)
    }

    /// The colour differences (U, V volts) of `x` (absolute sample of x[0]: `n0`) over [a, b),
    /// against the canonical subcarrier turned by `ph` (rad); PAL's V by the line's switch.
    fn uv(std: &Standard, x: &[f32], n0: u64, a: usize, b: usize, ph: f64, alt: f64) -> (f64, f64) {
        let (mut u, mut v) = (0.0, 0.0);
        for k in a..b {
            let th = 2.0 * PI * std.sc_phase(n0 + k as u64) + ph;
            u += x[k] as f64 * th.sin();
            v += x[k] as f64 * th.cos();
        }
        let n = (b - a) as f64;
        (2.0 * u / n, 2.0 * alt * v / n)
    }

    fn mean(x: &[f32], a: usize, b: usize) -> f64 {
        x[a..b].iter().map(|&v| v as f64).sum::<f64>() / (b - a) as f64
    }

    /// Runs `frames` frames of `input(frame)` (block, wires) through `t`; returns the last
    /// output block.
    fn run(t: &mut Tbc, std: &Standard, f0: u64, frames: u64, input: &dyn Fn(u64) -> Block) -> Block {
        let n = (std.spl * std.lines) as u64;
        let mut last = Block::new();
        for f in f0..f0 + frames {
            let mut b = input(f);
            let ctx = Ctx { std, frame: f, abs_start: f * n };
            t.process(&ctx, &mut b);
            last = b;
        }
        last
    }

    /// The picture area of a line (samples), well inside the gate.
    fn area(std: &Standard) -> (usize, usize) {
        (((std.active_start + 2e-6) * std.fs) as usize + std.lead, ((std.active_end - 2e-6) * std.fs) as usize + std.lead)
    }

    /// Genlock: the output's vertical, H edge and subcarrier come where the reference's are (a
    /// reference 37 lines and 23.4 samples late), H timing and SC phase add to them, the
    /// picture's colour stays locked to the output's burst; PAL's V-switch follows the
    /// reference's.
    #[test]
    fn genlock_follows_the_reference() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let n = std.spl * std.lines;
            let pic = |_: usize, _: f64| (std.v_black as f64 + 0.3, 0.08, 0.05);
            let black = |_: usize, _: f64| (std.v_black as f64, 0.0, 0.0);
            let dref = 37.0 * std.spl as f64 + 23.4;
            for (ht, scp) in [(0.0f32, 0.0f32), (1.0, 40.0)] {
                let mut t = Tbc::new(&std);
                t.p.set("h_timing", ht);
                t.p.set("sc_phase", scp);
                let out = run(&mut t, &std, 10, 7, &|f| {
                    let n0 = f * n as u64;
                    let mut b = Block { video: signal(&std, n0, n, 0.0, 1.0, &pic).0, ..Block::new() };
                    b.set_wire(wire::REF, signal(&std, n0, n, dref, 1.0, &black).0);
                    b
                });
                let n0 = 16 * n as u64;
                let refm = measure_ref(&std, &t.tb, &signal(&std, n0, n, dref, 1.0, &black).0, n0).unwrap();
                let o = measure_ref(&std, &t.tb, &out.video, n0).expect("output has sync");
                let want_h = refm.h + ht as f64 * 1e-6 * std.fs;
                assert_eq!(o.v, refm.v, "{sys:?} {ht}: V");
                assert!((o.h - want_h).abs() < 0.15, "{sys:?} {ht}: H {:.2} vs {:.2}", o.h, want_h);
                // (H timing a pure delay: the subcarrier moves with it; the SC phase on top)
                let w = 2.0 * PI * std.fsc / std.fs;
                let dsc = wrap_pi(o.sc.unwrap() - refm.sc.unwrap() + w * ht as f64 * 1e-6 * std.fs - (scp as f64).to_radians()).to_degrees();
                assert!(dsc.abs() < 2.0, "{sys:?} {ht}: SC {dsc:.1}°");
                assert_eq!(o.alt, refm.alt, "{sys:?}: V-switch");
                // the picture's colour against the output's own subcarrier: as it went in
                let lr = 100usize;
                let i = (lr + o.v) % std.lines;
                let (a, b) = area(&std);
                let sh = (o.h).round() as isize;
                let line = &out.video[i * std.spl..(i + 1) * std.spl];
                let (a2, b2) = ((a as isize + sh) as usize, (b as isize + sh) as usize);
                // (the V-switch measured against the raster's canonical one, line by line)
                let alt = if sys == System::PalBG { (o.alt.unwrap() as f64) * alt_of((16 * std.lines + i) as i64) as f64 } else { 1.0 };
                let (u, v) = uv(&std, line, n0 + (i * std.spl) as u64, a2, b2, o.sc.unwrap(), alt);
                assert!((u - 0.08).abs() < 0.006 && (v - 0.05).abs() < 0.006, "{sys:?} {ht}: U {u:.3} V {v:.3}");
            }
        }
    }

    /// The advanced sync is 4 V composite sync 32 lines ahead of the output: the same H, its
    /// vertical sync that many lines earlier; 0 lines: the output's own timing.
    #[test]
    fn advanced_sync_leads_the_output() {
        let std = Standard::new(System::NtscM);
        let n = std.spl * std.lines;
        let pic = |_: usize, _: f64| (std.v_black as f64 + 0.2, 0.0, 0.0);
        let mut t = Tbc::new(&std);
        t.set_outputs_used(&[true, false, false, false, false, false, true]);
        t.p.set("h_timing", 0.7);
        let out = run(&mut t, &std, 10, 5, &|f| Block { video: signal(&std, f * n as u64, n, 0.0, 1.0, &pic).0, ..Block::new() });
        let n0 = 14 * n as u64;
        let o = measure_ref(&std, &t.tb, &out.video, n0).unwrap();
        let a = measure_ref(&std, &t.tb, out.wire(wire::ADV_SYNC).unwrap(), n0).unwrap();
        assert_eq!((o.v + std.lines - 32) % std.lines, a.v, "lines ahead");
        assert!((o.h - a.h).abs() < 0.1, "H {} {}", o.h, a.h);
        let tip = out.wire(wire::ADV_SYNC).unwrap().iter().cloned().fold(f32::MAX, f32::min);
        assert!((tip + 4.0).abs() < 0.05, "sync tip {tip} V");
    }

    /// The proc amp: video level about black, black level, chroma level, hue (PAL: a true U/V
    /// turn on both line types), the colour balance's R − Y and B − Y gains.
    #[test]
    fn proc_amp_controls() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let n = std.spl * std.lines;
            let (u0, v0) = (0.08f64, 0.05f64);
            let y0 = std.v_black as f64 + 0.35;
            let pic = |_: usize, _: f64| (y0, u0, v0);
            let ire = std.v_white as f64 / 100.0;
            let vb = std.v_black as f64;
            let cases: [(&str, f32, f64, f64, f64); 6] = [
                ("v_level", 3.0, vb + (y0 - vb) * 1.4125, u0 * 1.4125, v0 * 1.4125),
                ("black", 10.0, y0 + 10.0 * ire, u0, v0),
                ("c_level", -3.0, y0, u0 * 0.7079, v0 * 0.7079),
                ("hue", 30.0, y0, u0 * 0.8660 - v0 * 0.5, u0 * 0.5 + v0 * 0.8660),
                ("bal_r", 10.0, y0, u0, v0 * 1.1),
                ("bal_b", -10.0, y0, u0 * 0.9, v0),
            ];
            for (key, val, wy, wu, wv) in cases {
                let mut t = Tbc::new(&std);
                t.p.set("adc_bits", 1.0);
                t.p.set(key, val);
                let out = run(&mut t, &std, 10, 4, &|f| Block { video: signal(&std, f * n as u64, n, 0.0, 1.0, &pic).0, ..Block::new() });
                let (a, b) = area(&std);
                for i in [100usize, 101] {
                    let line = &out.video[i * std.spl..(i + 1) * std.spl];
                    let alt = std.pal_vswitch(13, i) as f64;
                    let (u, v) = uv(&std, line, 13 * n as u64 + (i * std.spl) as u64, a, b, 0.0, if sys == System::PalBG { alt } else { 1.0 });
                    let y = mean(line, a, b);
                    assert!((y - wy).abs() < 0.004, "{sys:?} {key}: luma {y:.4} vs {wy:.4}");
                    assert!((u - wu).abs() < 0.004 && (v - wv).abs() < 0.004, "{sys:?} {key} line {i}: U {u:.4} V {v:.4} vs {wu:.4} {wv:.4}");
                }
            }
        }
    }

    /// ACC: a source whose burst and chroma are both at half level comes out at the nominal
    /// chroma (the ratio to the burst kept); without the ACC its chroma stays at half against
    /// the regenerated full burst.
    #[test]
    fn acc_restores_the_chroma_level() {
        let std = Standard::new(System::NtscM);
        let n = std.spl * std.lines;
        let pic = |_: usize, _: f64| (std.v_black as f64 + 0.3, 0.04, 0.025);
        for (acc, want) in [(true, 0.08), (false, 0.04)] {
            let mut t = Tbc::new(&std);
            t.p.set("acc", if acc { 1.0 } else { 0.0 });
            let out = run(&mut t, &std, 10, 4, &|f| Block { video: signal(&std, f * n as u64, n, 0.0, 0.5, &pic).0, ..Block::new() });
            let (a, b) = area(&std);
            let (u, _) = uv(&std, &out.video[100 * std.spl..101 * std.spl], 13 * n as u64 + (100 * std.spl) as u64, a, b, 0.0, 1.0);
            assert!((u - want).abs() < 0.004, "ACC {acc}: U {u:.4} vs {want}");
        }
    }

    /// The converter's codes: a level comes out on the code grid (8 bit: 1/140 of white per
    /// code for NTSC; 10 bit: a quarter of that); over the top code it clips.
    #[test]
    fn converter_codes_and_clips() {
        let std = Standard::new(System::NtscM);
        let n = std.spl * std.lines;
        let vw = std.v_white as f64;
        for (bits, step) in [(0.0f32, vw / 140.0), (1.0, vw / 560.0)] {
            for lvl in [0.3337f64, 1.6 * vw] {
                let pic = |_: usize, _: f64| (lvl, 0.0, 0.0);
                let mut t = Tbc::new(&std);
                t.p.set("adc_bits", bits);
                let out = run(&mut t, &std, 10, 4, &|f| Block { video: signal(&std, f * n as u64, n, 0.0, 1.0, &pic).0, ..Block::new() });
                let (a, b) = area(&std);
                let y = mean(&out.video[100 * std.spl..101 * std.spl], a, b);
                let codes = y / step;
                assert!((codes - codes.round()).abs() < 0.02, "{bits}: {y:.5} V is {codes:.3} codes");
                if lvl > vw {
                    let top = if bits == 0.0 { (254.0 - 60.0) * step } else { (1019.0 - 240.0) * step };
                    assert!((y - top).abs() < 0.5 * step, "{bits}: clip at {y:.4} (top code {top:.4})");
                }
            }
        }
    }

    /// The recursive noise reducer: on a still picture the frame-to-frame noise falls; a moving
    /// edge is taken as motion and passes.
    #[test]
    fn noise_reduction_on_still_and_motion() {
        let std = Standard::new(System::NtscM);
        let n = std.spl * std.lines;
        let ire = std.v_white as f64 / 100.0;
        let noisy = |f: u64| {
            let mut x = signal(&std, f * n as u64, n, 0.0, 1.0, &|_, _| (std.v_black as f64 + 0.3, 0.05, 0.0)).0;
            let mut s = f.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
            for v in x.iter_mut() {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                *v += ((s >> 11) as f64 / (1u64 << 53) as f64 - 0.5) as f32 * (3.5 * ire) as f32;
            }
            Block { video: x, ..Block::new() }
        };
        // the noise from frame to frame (16-sample means: under ~0.9 MHz, the subcarrier nulled;
        // a still picture's own detail cancels)
        let sd = |nr: f32| {
            let mut t = Tbc::new(&std);
            t.p.set("nr_y", nr);
            t.p.set("nr_c", nr);
            t.p.set("adc_bits", 1.0);
            let o1 = run(&mut t, &std, 10, 12, &noisy);
            let o2 = run(&mut t, &std, 22, 1, &noisy);
            let (a, b) = area(&std);
            let (l1, l2) = (&o1.video[100 * std.spl..101 * std.spl], &o2.video[100 * std.spl..101 * std.spl]);
            // (NTSC's chroma turns over from frame to frame: the means null it)
            let d: Vec<f64> = (a..b - 16).map(|k| l1[k..k + 16].iter().zip(&l2[k..k + 16]).map(|(x, y)| (x - y) as f64).sum::<f64>() / 16.0).collect();
            (d.iter().map(|v| v * v).sum::<f64>() / d.len() as f64).sqrt()
        };
        let (off, on) = (sd(0.0), sd(100.0));
        // ((v0.8.133) the check itself, lost from v0.8.131's test)
        assert!(on < 0.3 * off, "frame-to-frame noise: {on:.5} with NR vs {off:.5} without");
        // a bar moving 40 samples a frame keeps its level at its new place
        let moving = |f: u64| {
            let pos = 0.3 + 0.03 * (f % 10) as f64;
            Block { video: signal(&std, f * n as u64, n, 0.0, 1.0, &|_, x| (std.v_black as f64 + if (x - pos).abs() < 0.05 { 0.5 } else { 0.1 }, 0.0, 0.0)).0, ..Block::new() }
        };
        let mut t = Tbc::new(&std);
        t.p.set("nr_y", 100.0);
        let out = run(&mut t, &std, 10, 8, &moving);
        // the output is a frame late: frame 16 shows input 16's bar? (delay 1 frame: 16)
        let pos = 0.3 + 0.03 * (16 % 10) as f64;
        let k = ((std.active_start + pos * (std.active_end - std.active_start)) * std.fs) as usize + std.lead;
        let lvl = mean(&out.video[100 * std.spl..101 * std.spl], k - 4, k + 4);
        assert!(lvl > std.v_black as f64 + 0.4, "moving bar at {lvl:.3} V");
    }

    /// Freeze: the field freeze makes the second field from the first (each of its lines the
    /// mean of the two around it); the strobe updates every `strobe` frames.
    #[test]
    fn freeze_field_and_strobe() {
        let std = Standard::new(System::NtscM);
        let n = std.spl * std.lines;
        // rows numbered in the luma: row r at 0.1 + 0.001 r (V)
        let tab = std.line_table(0);
        let rowpic = |i: usize, _: f64| (std.v_black as f64 + 0.1 + 0.001 * tab[i].video.map_or(0, |v| v.0) as f64, 0.0, 0.0);
        let mut t = Tbc::new(&std);
        t.p.set("adc_bits", 1.0);
        t.p.set("freeze", 2.0);
        let out = run(&mut t, &std, 10, 4, &|f| Block { video: signal(&std, f * n as u64, n, 0.0, 1.0, &rowpic).0, ..Block::new() });
        let (a, b) = area(&std);
        for (i, li) in tab.iter().enumerate().filter(|(i, l)| l.video.is_some() && t.tb.field[*i] == 1 && (60..200).contains(&l.video.unwrap().0) && *i < 520) {
            let row = li.video.unwrap().0 as f64;
            let y = mean(&out.video[i * std.spl..(i + 1) * std.spl], a, b);
            let want = std.v_black as f64 + 0.1 + 0.001 * row;
            assert!((y - want).abs() < 0.002, "line {i} (row {row}): {y:.4} vs {want:.4}");
        }
        // strobe: a level stepping every frame comes out held for 4 frames at a time
        let mut t = Tbc::new(&std);
        t.p.set("freeze", 4.0);
        t.p.set("strobe", 4.0);
        let mut seen = Vec::new();
        for f in 10..30u64 {
            let lvl = std.v_black as f64 + 0.02 * (f % 20) as f64;
            let mut blk = Block { video: signal(&std, f * n as u64, n, 0.0, 1.0, &|_, _| (lvl, 0.0, 0.0)).0, ..Block::new() };
            t.process(&Ctx { std: &std, frame: f, abs_start: f * n as u64 }, &mut blk);
            seen.push((mean(&blk.video[100 * std.spl..101 * std.spl], a, b) * 1000.0).round() as i64);
        }
        let changes: Vec<usize> = (1..seen.len()).filter(|&i| seen[i] != seen[i - 1]).collect();
        assert!(changes.len() >= 3 && changes.windows(2).all(|w| w[1] - w[0] == 4), "{seen:?}");
    }

    /// The RF dropout pulse: a dropout the level detector cannot see (the line goes mid-grey)
    /// is patched from the line in the frame before when the pulse marks it, kept without.
    #[test]
    fn rf_dropout_pulse_is_compensated() {
        let std = Standard::new(System::NtscM);
        let n = std.spl * std.lines;
        let pic = |_: usize, x: f64| (std.v_black as f64 + 0.1 + 0.4 * x, 0.0, 0.0);
        let (a, _) = area(&std);
        let (s0, s1) = (a + 200, a + 300);
        let input = |f: u64| {
            let mut x = signal(&std, f * n as u64, n, 0.0, 1.0, &pic).0;
            let mut d = vec![0.0f32; n];
            if f % 2 == 1 {
                for k in s0..s1 {
                    x[100 * std.spl + k] = std.v_black;
                    d[100 * std.spl + k] = 1.0;
                }
            }
            let mut blk = Block { video: x, ..Block::new() };
            blk.set_wire(wire::DROPOUT, d);
            blk
        };
        let clean = signal(&std, 0, std.spl * 101, 0.0, 1.0, &pic).0;
        for (src, patched) in [(1.0f32, true), (0.0, false)] {
            let mut t = Tbc::new(&std);
            t.p.set("do_src", src);
            // frame 15 shows input 14 (spoilt only on odd frames): run to 16, showing 15
            let out = run(&mut t, &std, 10, 7, &input);
            let l = &out.video[100 * std.spl..101 * std.spl];
            let err = (s0 + 20..s1 - 20).map(|k| (l[k] - clean[100 * std.spl + k]).abs()).fold(0.0f32, f32::max);
            assert_eq!(err < 0.02, patched, "do_src {src}: error {err:.3}");
        }
    }

    /// S-Video in: the luma's detail at the subcarrier stays in the luma (no Y/C split); from
    /// composite, the corrector's split takes it out of the Y output.
    #[test]
    fn svideo_keeps_the_luma_at_fsc() {
        let std = Standard::new(System::NtscM);
        let n = std.spl * std.lines;
        // 10 IRE of luma at fsc (fine detail), no colour; the burst on C
        let ire = std.v_white as f64 / 100.0;
        let fine = |f: u64| {
            let (_, y, c) = signal(&std, f * n as u64, n, 0.0, 1.0, &|_, _| (std.v_black as f64 + 0.3, 0.0, 0.0));
            let mut y2 = y.clone();
            let tab = std.line_table(f % 2);
            for (i, li) in tab.iter().enumerate() {
                if li.video.is_some() {
                    let (a, b) = area(&std);
                    for k in a..b {
                        let th = 2.0 * PI * (std.sc_phase(f * n as u64 + (i * std.spl + k) as u64) + 0.25);
                        y2[i * std.spl + k] += (10.0 * ire * th.sin()) as f32;
                    }
                }
            }
            (y2, c)
        };
        for svideo in [true, false] {
            let mut t = Tbc::new(&std);
            t.set_outputs_used(&[true, true, true, false, false, false, false]);
            let out = run(&mut t, &std, 10, 4, &|f| {
                let (y, c) = fine(f);
                if svideo {
                    let mut blk = Block { video: vec![0.0; n], ..Block::new() };
                    blk.set_wire(wire::Y, y);
                    blk.set_wire(wire::C, c);
                    blk
                } else {
                    Block { video: y.iter().zip(&c).map(|(a, b)| a + b).collect(), ..Block::new() }
                }
            });
            let yo = out.wire(wire::Y).unwrap();
            let (a, b) = area(&std);
            let i = 100;
            let (u, v) = uv(&std, &yo[i * std.spl..(i + 1) * std.spl], 13 * n as u64 + (i * std.spl) as u64, a, b, 0.0, 1.0);
            let amp = u.hypot(v) / ire;
            assert_eq!(amp > 8.0, svideo, "S-Video {svideo}: {amp:.1} IRE at fsc in Y out");
        }
    }
}
