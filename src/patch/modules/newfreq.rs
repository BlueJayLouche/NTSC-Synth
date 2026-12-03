//! (v0.8.139) New frequency processors: frequency shifter (Bode, single
//! sideband; Processors) and phase-locked loop (CD4046-type; Generators).
//! (v0.8.140: placed by the owner; they were in "New, unclassified".)

use super::{desc, Blk, Kernel, Simple};
use crate::dsp::Biquad;
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use std::f64::consts::PI;

// ---------------------------------------------------------------------------
// Frequency shifter
// ---------------------------------------------------------------------------

/// The 90° network: two chains of first-order all-pass sections whose phase
/// responses differ by 90° (± 0.77°: sidebands 43.5 dB apart) over 10⁵ : 1 —
/// pole frequencies in units of the band's low edge, found by minimising the
/// worst error (the dome-filter pair of Bode's shifter, more sections for a
/// video-wide band). The band is laid in the bilinear transform's warped
/// frequency up to 0.45 of the sample rate: its low edge falls near 290 Hz
/// (525 lines) / 360 Hz (625).
const DOME_A: [f64; NS] = [0.0776713, 0.470819, 2.79246, 15.6521, 88.3114, 498.597, 2807.53, 15767.3, 86689.1, 530010.0];
const DOME_B: [f64; NS] = [0.212805, 1.16204, 6.60812, 37.166, 209.858, 1183.76, 6657.24, 37061.9, 216478.0, 1.45113e6];
/// Sections per chain.
const NS: usize = 10;
/// The states are zeroed below this every 4096 samples (no subnormal floats
/// after a long silence, without a test per section per sample).
const FS_TINY: f64 = 1e-200;
/// Below this many samples a block runs sample after sample (the pipelined
/// loop's start and end cost more than they save).
const FS_PIPE_MIN: usize = 32;
/// Parameter order.
const FS_SHIFT: usize = 0;
const FS_FINE: usize = 1;

/// Frequency shifter (Bode / Moog: the single-sideband modulator): the
/// input, AC-coupled (5 Hz), through the 90° network (I, Q), multiplied by a
/// quadrature oscillator at the shift: Up = I·cos − Q·sin moves every
/// frequency up by the shift, Down = I·cos + Q·sin down (below the shift
/// reflected through 0 Hz, as an analog one does); a negative shift (Shift +
/// Fine below 0, through zero as Bode's linear mode) swaps them. What the
/// upward output would push past half the sample rate a 4th-order low-pass
/// on its I and Q attenuates first (at 0.45 of the rate less the shift, at
/// least 0.02 of the rate) — it would fold back otherwise. The network's
/// sections are f64 (an f32 coefficient for the lowest poles is off by %).
#[derive(Clone)]
struct FreqShift {
    fs: f64,
    /// All-pass coefficients and states: chain 0 (A: Q), chain 1 (B: I).
    c: [[f64; NS]; 2],
    x1: [[f64; NS]; 2],
    y1: [[f64; NS]; 2],
    /// Input coupling (one-pole high-pass): coefficient, last input, output.
    hp_a: f64,
    hp_x: f64,
    hp_y: f64,
    /// Samples through the network (for the 4096-sample flush).
    nabs: u64,
    /// Oscillator: phasor (cos, sin), its step, the (shift, fine) it is for.
    pc: f64,
    ps: f64,
    sc: f64,
    ss: f64,
    fkey: (u32, u32),
    f: f64,
    /// The band limits: Up's I, Q (0–3), Down's I, Q (4–7), and the cutoffs
    /// they were made for (quantised to 0.5 %).
    lim: [Biquad; 8],
    lkey: [i64; 2],
    /// Up, Down patched (`outputs_used`; both when not told).
    used: [bool; 2],
    /// A non-finite output came out (the next `begin` starts again).
    bad: bool,
}

impl FreqShift {
    fn new(fs: f64) -> Self {
        // the band's top at 0.45 fs in the bilinear transform's analog frequency
        let f_hi = fs / PI * (PI * 0.45).tan();
        let f_lo = f_hi / 1e5;
        let k = 2.0 * fs;
        let coef = |p: f64| {
            let w = 2.0 * PI * p * f_lo;
            (k - w) / (k + w)
        };
        let mut c = [[0.0; NS]; 2];
        for i in 0..NS {
            c[0][i] = coef(DOME_A[i]);
            c[1][i] = coef(DOME_B[i]);
        }
        let bq = Biquad::lowpass(0.45 * fs, 0.707, fs);
        FreqShift {
            fs,
            c,
            x1: [[0.0; NS]; 2],
            y1: [[0.0; NS]; 2],
            hp_a: 1.0 / (1.0 + 2.0 * PI * 5.0 / fs),
            hp_x: 0.0,
            hp_y: 0.0,
            nabs: 0,
            pc: 1.0,
            ps: 0.0,
            sc: 1.0,
            ss: 0.0,
            fkey: (u32::MAX, u32::MAX),
            f: 0.0,
            lim: std::array::from_fn(|_| bq.clone()),
            lkey: [i64::MIN; 2],
            used: [true; 2],
            bad: false,
        }
    }
    /// The oscillator and band limits for the knobs (shift + fine, clamped
    /// to ±0.45 of the rate); a band limit is remade when its cutoff moves
    /// by 0.5 % (its state kept).
    #[inline(always)]
    fn set_shift(&mut self, shift: f32, fine: f32) {
        let key = (shift.to_bits(), fine.to_bits());
        if key == self.fkey {
            return;
        }
        self.fkey = key;
        let fs = self.fs;
        let f = (shift as f64 + fine as f64).clamp(-0.45 * fs, 0.45 * fs);
        self.f = f;
        (self.ss, self.sc) = (2.0 * PI * f / fs).sin_cos();
        for (side, up) in [(0usize, f.max(0.0)), (1, (-f).max(0.0))] {
            let cut = (0.45 * fs - up).max(0.02 * fs);
            let q = (cut.ln() * 200.0).round() as i64;
            if q == self.lkey[side] {
                continue;
            }
            self.lkey[side] = q;
            for (k, qf) in [0.541f64, 1.307].into_iter().enumerate() {
                let n = Biquad::lowpass(cut, qf, fs);
                for j in [4 * side + k, 4 * side + 2 + k] {
                    let b = &mut self.lim[j];
                    (b.b0, b.b1, b.b2, b.a1, b.a2) = (n.b0, n.b1, n.b2, n.a1, n.a2);
                }
            }
        }
    }
    /// The input through the coupling capacitor.
    #[inline(always)]
    fn couple(&mut self, x: f32) -> f64 {
        let x = x as f64;
        self.hp_y = self.hp_a * (self.hp_y + x - self.hp_x);
        self.hp_x = x;
        self.hp_y
    }
    /// Section `k` of chain `ch` on input `v` (sample number `s`, for the
    /// flush) → its output, as stored.
    #[inline(always)]
    fn section(&mut self, ch: usize, k: usize, v: f64, flush: bool) -> f64 {
        let c = self.c[ch][k];
        let y = c * v - self.x1[ch][k] + c * self.y1[ch][k];
        if flush {
            self.x1[ch][k] = if v.abs() < FS_TINY { 0.0 } else { v };
            self.y1[ch][k] = if y.abs() < FS_TINY { 0.0 } else { y };
        } else {
            self.x1[ch][k] = v;
            self.y1[ch][k] = y;
        }
        self.y1[ch][k]
    }
    #[inline(always)]
    fn flush_at(s: u64) -> bool {
        s & 4095 == 4095
    }
    /// One sample through the whole network (in order) → (I, Q).
    #[inline(always)]
    fn network(&mut self, x: f64) -> (f64, f64) {
        let flush = Self::flush_at(self.nabs);
        self.nabs += 1;
        let (mut a, mut b) = (x, x);
        for k in 0..NS {
            a = self.section(0, k, a, flush);
            b = self.section(1, k, b, flush);
        }
        (b, a)
    }
    /// (I, Q) of a sample → (Up, Down); the oscillator turns on.
    #[inline(always)]
    fn mix(&mut self, i: f64, q: f64, count: u64) -> [f32; 2] {
        let (c, s) = (self.pc as f32, self.ps as f32);
        let (pc, ps) = (self.pc * self.sc - self.ps * self.ss, self.ps * self.sc + self.pc * self.ss);
        (self.pc, self.ps) = (pc, ps);
        if count & 4095 == 4095 {
            // (keep the phasor on the unit circle)
            let m = (self.pc * self.pc + self.ps * self.ps).sqrt();
            self.pc /= m;
            self.ps /= m;
        }
        let (i, q) = (i as f32, q as f32);
        let mut o = [0.0f32; 2];
        for side in 0..2 {
            if !self.used[side] {
                continue;
            }
            let (mut il, mut ql) = (i, q);
            for k in 0..2 {
                il = self.lim[4 * side + k].tick(il);
                ql = self.lim[4 * side + 2 + k].tick(ql);
            }
            o[side] = if side == 0 { il * c - ql * s } else { il * c + ql * s };
        }
        self.bad |= !(o[0].is_finite() & o[1].is_finite());
        o
    }
}

impl Kernel for FreqShift {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        if self.fs != std.fs {
            *self = FreqShift::new(std.fs);
        }
        // a non-finite input sample went through: start again
        if self.bad || !self.hp_y.is_finite() {
            *self = FreqShift::new(std.fs);
        }
        // (the 1-sample loop path does not report its patched outputs)
        self.used = [true; 2];
    }
    fn reset(&mut self, std: &Standard) {
        *self = FreqShift::new(std.fs);
    }
    fn outputs_used(&mut self, used: &[bool]) {
        self.used = [used.first().copied().unwrap_or(true), used.get(1).copied().unwrap_or(true)];
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        self.set_shift(t.p[FS_SHIFT], t.p[FS_FINE]);
        let x = self.couple(t.ins[0]);
        let n = self.nabs;
        let (i, q) = self.network(x);
        let o = self.mix(i, q, n);
        t.outs[..2].copy_from_slice(&o);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    /// The same arithmetic as `sample`, pipelined: at step m section k works
    /// on sample m − k, so a step's twenty sections are independent of each
    /// other (the serial chain of a sample waited on each section in turn);
    /// each section still meets its samples in order, in the same
    /// operations, so the values are `sample`'s.
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        self.set_shift(p[FS_SHIFT], p[FS_FINE]);
        let n = i[0].len();
        let x = &i[0][..n];
        let [o0, o1, ..] = o else { return };
        let (o0, o1) = (&mut o0[..n], &mut o1[..n]);
        if n < FS_PIPE_MIN {
            for j in 0..n {
                let v = self.couple(x[j]);
                let c = self.nabs;
                let (ii, q) = self.network(v);
                let r = self.mix(ii, q, c);
                (o0[j], o1[j]) = (r[0], r[1]);
            }
            return;
        }
        let base = self.nabs;
        for m in 0..n + NS - 1 {
            // sections with a sample at this step: 0 ≤ m − k < n
            let lo = (m + 1).saturating_sub(n);
            let hi = m.min(NS - 1);
            // (a step whose sections are all off the flush samples: no test each)
            let near = ((base + m as u64) & 4095) >= 4095 || ((base + m as u64) & 4095) < NS as u64;
            // (from the last section down: each reads the output its
            // neighbour stored at the step before)
            for k in (lo..=hi).rev() {
                let s = m - k;
                let flush = near && Self::flush_at(base + s as u64);
                let (va, vb) = if k == 0 {
                    let v = self.couple(x[s]);
                    (v, v)
                } else {
                    (self.y1[0][k - 1], self.y1[1][k - 1])
                };
                self.section(0, k, va, flush);
                self.section(1, k, vb, flush);
            }
            if hi == NS - 1 {
                let s = m - (NS - 1);
                let (ii, q) = (self.y1[1][NS - 1], self.y1[0][NS - 1]);
                let r = self.mix(ii, q, base + s as u64);
                (o0[s], o1[s]) = (r[0], r[1]);
            }
        }
        self.nabs = base + n as u64;
    }
}

pub fn fshift() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "fshift",
            Category::Process,
            "Frequency shifter (Bode / Moog single-sideband modulator): the input, AC-coupled (5 Hz), through a 90° network of all-pass filters (I, Q: 90° ± 0.8° from about 300 Hz to 0.45 of the sample rate — the other sideband 43 dB down; below 300 Hz the network is less than 90° apart and the slowest changes, the field rate's, leak into the other sideband), multiplied by a quadrature oscillator at Shift + Fine. Up moves every frequency up by the shift, Down moves it down (reflected through 0 Hz below the shift); Fine (linear, ±5 kHz) takes the shift through zero (a negative total swaps Up and Down), as Bode's linear mode. Not a pitch shift: harmonics stop being harmonic. The network delays each frequency differently (milliseconds at the field rate, microseconds at the line rate): the waveform comes out smeared at any shift, sync pulses with it — restore sync downstream. A few Hz turn the whole signal through its quadrature (upright, then inverted a quarter turn later); a TV's colour loop follows the burst a few hundred Hz away (the burst moves with the chroma), beyond that its killer takes the colour off; MHz move the chroma into the luma and the luma into colour. What the upward output would push past half the rate a 4th-order low-pass attenuates first (from 0.45 of the rate less the shift); the shift stops at 0.45 of the rate (6.4 MHz in 525 lines, 8 MHz in 625).",
            &[port("in", "In")],
            &[port("up", "Up"), port("down", "Down")],
            Some(0),
        ),
        ParamSet::new(vec![Param::log("shift", "Shift", 0.1, 8e6, 1e3, "Hz"), Param::float("fine", "Fine", -5e3, 5e3, 0.0, "Hz")]),
        FreqShift::new(13.5e6),
    ))
}

// ---------------------------------------------------------------------------
// Phase-locked loop
// ---------------------------------------------------------------------------

/// PLL parameter order.
const PF0: usize = 0;
const PRANGE: usize = 1;
const PN: usize = 2;
const PPD: usize = 3;
const PBW: usize = 4;
const PDAMP: usize = 5;
const PTHR: usize = 6;
const PEDGE: usize = 7;

/// Measure of [a, b) in {y : y mod 1 < ½} (b ≥ a).
#[inline(always)]
fn low_half(a: f64, b: f64) -> f64 {
    let f = |y: f64| y.floor() * 0.5 + y.fract().min(0.5);
    f(b) - f(a)
}
/// ∫ (y mod 1) dy over [a, b).
#[inline(always)]
fn saw_int(a: f64, b: f64) -> f64 {
    let g = |y: f64| y.floor() * 0.5 + 0.5 * y.fract() * y.fract();
    g(b) - g(a)
}

/// Phase-locked loop (CD4046-type): a VCO, its output divided by N, compared
/// with the input by a phase detector — PC1, an XOR, or PC2, the
/// edge-triggered phase-frequency detector with its tri-state output —
/// through the chip's loop network (R1, R2, C: a lag-lead) back to the VCO.
/// PC1 drives the network all the time (DC gain 1: a type-1 loop — locked at
/// 90° only at the centre, the phase moving toward 0° / 180° at the ends of
/// its range; no input leaves the VCO at the centre); PC2 drives it only
/// during its pulses and leaves the capacitor floating between them (a
/// type-2 loop: locked at 0° anywhere in range; no input runs the VCO down
/// to its lowest frequency). The input's crossings and the VCO's edges are
/// found between samples (the input interpolated, the VCO's phase known
/// exactly), the detector's output weighted by the time it spends in each
/// state, and the outputs are what each sample interval holds on average —
/// the loop sees no sample grid, bars land where they should to a fraction
/// of a sample.
#[derive(Clone)]
struct Pll {
    fs: f64,
    /// VCO phase (cycles), cycles counted for the divider, the step per
    /// sample (from the control voltage of the sample before).
    ph: f64,
    cnt: u32,
    inc: f64,
    /// The loop network: the capacitor's voltage, the VCO's control
    /// (both −1…1).
    vc: f64,
    v: f64,
    /// PC2 state (+1 up, −1 down, 0 off); the input's last sample and level.
    pfd: i8,
    xp: f32,
    inp: bool,
    /// Lock detector: the divided VCO's phase at the input's edges averaged
    /// as a unit vector (near 1 long: a steady phase), samples since the last
    /// input edge.
    lx: f64,
    ly: f64,
    since: f64,
    /// Coefficients for `key` (centre, range, N, detector, bandwidth,
    /// damping): N, VCO centre and swing (Hz), the network's decay per
    /// sample and R2 / (R1 + R2), lock-average weight per edge.
    key: [u32; 6],
    n: u32,
    f0: f64,
    fspan: f64,
    ad: f64,
    r2: f64,
    la: f64,
    /// Outputs patched (`outputs_used`; all when not told).
    used: [bool; 5],
    inv_fs: f64,
}

impl Pll {
    fn new() -> Self {
        Pll { inv_fs: 1.0 / 13.5e6, fs: 13.5e6, ph: 0.0, cnt: 0, inc: 0.0, vc: 0.0, v: 0.0, pfd: 0, xp: 0.0, inp: false, lx: 0.0, ly: 0.0, since: 0.0, key: [u32::MAX; 6], n: 1, f0: 0.0, fspan: 0.0, ad: 1.0, r2: 0.0, la: 0.0, used: [true; 5] }
    }
    /// The loop network for natural frequency ωn and damping ζ, loop gain
    /// K = Kd·Kv / N (Kd: PC1 2/π, PC2 1/2π per radian; Kv: the VCO's
    /// rad/s per unit of control): τ1 + τ2 = K / ωn²; τ2 = 2ζ/ωn (PC2) or
    /// 2ζ/ωn − 1/K (PC1) — R1 at 0 is the most it can do (a loop asked for
    /// more than K / 2ζ gets less damping).
    fn coeffs(&mut self, p: &[f32]) {
        let key = [p[PF0].to_bits(), p[PRANGE].to_bits(), p[PN].to_bits(), (p[PPD] >= 0.5) as u32, p[PBW].to_bits(), p[PDAMP].to_bits()];
        if key == self.key {
            return;
        }
        self.key = key;
        let pc2 = p[PPD] >= 0.5;
        self.n = p[PN].round().clamp(1.0, 65536.0) as u32;
        self.cnt %= self.n;
        self.f0 = (p[PF0] as f64).clamp(1.0, 0.45 * self.fs);
        let range = (p[PRANGE] as f64 * 0.01).clamp(0.001, 0.99);
        self.fspan = self.f0 * range;
        let kd = if pc2 { 0.5 / PI } else { 2.0 / PI };
        let k = kd * 2.0 * PI * self.fspan / self.n as f64;
        let wn = 2.0 * PI * (p[PBW] as f64).max(0.01);
        let zeta = (p[PDAMP] as f64).max(0.05);
        let tsum = k / (wn * wn);
        let t2 = if pc2 { 2.0 * zeta / wn } else { 2.0 * zeta / wn - 1.0 / k };
        self.r2 = (t2 / tsum).clamp(0.0, 1.0);
        self.ad = (-1.0 / (self.fs * tsum)).exp();
        let f_in = self.f0 / self.n as f64;
        self.la = (p[PBW] as f64 / f_in).clamp(1.0 / 4096.0, 1.0 / 8.0);
        self.set_inc();
    }
    #[inline(always)]
    fn set_inc(&mut self) {
        self.inc = (self.f0 + self.fspan * self.v).clamp(0.0, 0.49 * self.fs) * self.inv_fs;
    }
    /// One sample (the interval since the last) → (VCO, VCO ÷ N, ramp,
    /// control, lock).
    #[inline(always)]
    fn step(&mut self, x: f32, pc2: bool, falling: bool, thr: f32) -> [f32; 5] {
        let n = self.n as f64;
        // the input over the interval: its level at both ends, the crossing
        let lvl = |x: f32| if falling { x < thr } else { x > thr };
        let (h0, h1) = (self.inp, lvl(x));
        let u_in = if h0 != h1 { (((thr - self.xp) / (x - self.xp)) as f64).clamp(0.0, 1.0) } else { 2.0 };
        // the divided VCO over the interval: its phase dp0 → dp0 + ddp, the
        // one edge it can have (it moves less than half a cycle)
        let (ph0, inc) = (self.ph, self.inc);
        let dp0 = (self.cnt as f64 + ph0) / n;
        let ddp = inc / n;
        let d0 = dp0 < 0.5;
        let edge_at = if d0 { 0.5 } else { 1.0 };
        let u_div = if ddp > 0.0 && dp0 + ddp >= edge_at { (edge_at - dp0) / ddp } else { 2.0 };
        // the detector: the time it spends driving up / down
        let (mut wu, mut wd) = (0.0, 0.0);
        let first_in = u_in <= u_div;
        let (ua, ub) = if first_in { (u_in, u_div) } else { (u_div, u_in) };
        if pc2 {
            let mut s = self.pfd;
            let mut t = 0.0;
            for (u, is_in) in [(ua, first_in), (ub, !first_in)] {
                if u > 1.0 {
                    break;
                }
                match s {
                    1 => wu += u - t,
                    -1 => wd += u - t,
                    _ => {}
                }
                t = u;
                if is_in {
                    if !h0 && h1 {
                        s = if s < 0 { 0 } else { 1 };
                    }
                } else if !d0 {
                    // the divided VCO's rising edge
                    s = if s > 0 { 0 } else { -1 };
                }
            }
            match s {
                1 => wu += 1.0 - t,
                -1 => wd += 1.0 - t,
                _ => {}
            }
            self.pfd = s;
        } else {
            // XOR: high (up) while the input and the divided VCO differ
            let (mut a, mut b, mut t) = (h0, d0, 0.0);
            for (u, is_in) in [(ua, first_in), (ub, !first_in)] {
                if u > 1.0 {
                    break;
                }
                if a != b {
                    wu += u - t;
                }
                t = u;
                if is_in {
                    a = h1;
                } else {
                    b = !d0;
                }
            }
            if a != b {
                wu += 1.0 - t;
            }
            wd = 1.0 - wu;
        }
        // the network: the capacitor charged toward ±1 while driven (R1 + R2),
        // the control R2's share of the drive above it
        let vc0 = self.vc;
        let drive = wu * (1.0 - vc0) + wd * (-1.0 - vc0);
        self.vc = vc0 + drive * (1.0 - self.ad);
        self.v = (vc0 + self.r2 * drive).clamp(-1.0, 1.0);
        // lock: the divided VCO's phase where the input rises
        if !h0 && h1 {
            if self.used[4] {
                let (s, c) = (2.0 * PI * (dp0 + ddp * u_in)).sin_cos();
                self.lx += self.la * (c - self.lx);
                self.ly += self.la * (s - self.ly);
            }
            self.since = 0.0;
        } else {
            self.since += 1.0;
            if inc > 0.0 && self.since > 2.0 * n / inc {
                // no input edge for two periods: no lock
                (self.lx, self.ly) = (0.0, 0.0);
            }
        }
        // the outputs: each one's average over the interval
        let vco = if inc > 0.0 { low_half(ph0, ph0 + inc) / inc } else { (ph0 < 0.5) as u8 as f64 };
        let div = if !self.used[1] {
            0.0
        } else if ddp > 0.0 {
            low_half(dp0, dp0 + ddp) / ddp
        } else {
            d0 as u8 as f64
        };
        let ramp = if self.used[2] { if ddp > 0.0 { saw_int(dp0, dp0 + ddp) / ddp } else { dp0 } } else { 0.0 };
        let locked = self.lx * self.lx + self.ly * self.ly > 0.64 && self.vc.abs() < 0.98;
        // the VCO moves on
        self.ph += inc;
        if self.ph >= 1.0 {
            self.ph -= 1.0;
            self.cnt += 1;
            if self.cnt >= self.n {
                self.cnt = 0;
            }
        }
        self.set_inc();
        (self.xp, self.inp) = (x, h1);
        [vco as f32, div as f32, ramp as f32, self.v as f32, locked as u8 as f32]
    }
}

impl Kernel for Pll {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        if self.fs != std.fs {
            self.fs = std.fs;
            self.inv_fs = 1.0 / std.fs;
            self.key = [u32::MAX; 6];
        }
        // (the 1-sample loop path does not report its patched outputs)
        self.used = [true; 5];
    }
    fn reset(&mut self, std: &Standard) {
        *self = Pll::new();
        self.fs = std.fs;
        self.inv_fs = 1.0 / std.fs;
    }
    fn outputs_used(&mut self, used: &[bool]) {
        for k in 0..5 {
            let u = used.get(k).copied().unwrap_or(true);
            if k == 4 && u && !self.used[4] {
                // (the lock average starts again when Lock is patched)
                (self.lx, self.ly) = (0.0, 0.0);
            }
            self.used[k] = u;
        }
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        self.coeffs(&t.p);
        let o = self.step(t.ins[0], t.p[PPD] >= 0.5, t.p[PEDGE] >= 0.5, t.p[PTHR]);
        t.outs[..5].copy_from_slice(&o);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        self.coeffs(p);
        let (pc2, falling, thr) = (p[PPD] >= 0.5, p[PEDGE] >= 0.5, p[PTHR]);
        let n = i[0].len();
        let x = &i[0][..n];
        let [o0, o1, o2, o3, o4, ..] = o else { return };
        let (o0, o1, o2, o3, o4) = (&mut o0[..n], &mut o1[..n], &mut o2[..n], &mut o3[..n], &mut o4[..n]);
        for j in 0..n {
            let v = self.step(x[j], pc2, falling, thr);
            (o0[j], o1[j], o2[j], o3[j], o4[j]) = (v[0], v[1], v[2], v[3], v[4]);
        }
    }
}

pub fn pll() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "pll",
            Category::Generator,
            "Phase-locked loop (CD4046-type). The VCO (VCO centre ± its range), divided by N, is compared with the input by the phase detector, whose output steers the VCO through the chip's loop network. PC1, an XOR: wants a square input, can lock to harmonics, locks at 90° at the centre and nearer 0° / 180° toward the ends of its range; without input the VCO rests at the centre. PC2, the edge-triggered phase-frequency detector: locks at 0° to rising edges anywhere in the range, never to a harmonic; without input the VCO runs down to its lowest frequency. Set the centre near N × the input's frequency. Locked, the VCO runs at N × the input, tied to its edges: from H sync, N bars per line that hold still when the source wobbles, as far as the loop follows. Edges are found between samples: the bars land to a fraction of a pixel. VCO ÷ N: the divided square compared with the input; Ramp: its phase (0 to 1 V), a ramp locked to the input's period; Control: the VCO's steering voltage (−1 to 1 V); Lock: 1 while the input's edges find the divided VCO at a steady phase, the VCO inside its range. Loop BW: the loop's natural frequency (its −3 dB bandwidth about twice that at damping 0.7); a narrow loop acquires slowly and lets the source's wobble through, little damping hunts; past range × the input's frequency ÷ (4π × damping) the network runs out of damping. For the Sync splitter's sync pulses (below black): Threshold about −0.15 V, Input edge Falling.",
            &[port("in", "In")],
            &[port("vco", "VCO"), port("div", "VCO ÷ N"), port("ramp", "Ramp"), port("ctl", "Control"), port("lock", "Lock")],
            None,
        ),
        ParamSet::new(vec![
            Param::log("f0", "VCO centre", 1.0, 7e6, 15734.0, "Hz"),
            Param::float("range", "VCO range", 1.0, 90.0, 20.0, "%"),
            Param::int("n", "÷ N", 1, 1024, 1),
            Param::choice("pd", "Phase detector", &["PC1 (XOR)", "PC2 (phase-frequency)"], 1),
            Param::log("bw", "Loop BW", 1.0, 1e5, 300.0, "Hz"),
            Param::float("damp", "Damping", 0.1, 2.0, 0.7, ""),
            Param::float("thr", "Threshold", -1.0, 2.0, 0.5, "V"),
            Param::choice("edge", "Input edge", &["Rising", "Falling"], 0),
        ]),
        Pll::new(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::standard::System;

    /// Power of `x` at frequency `f` (single-bin DFT, Hann window).
    fn pw(x: &[f32], f: f64, fs: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (k, &v) in x.iter().enumerate() {
            let w = 0.5 - 0.5 * (2.0 * PI * k as f64 / x.len() as f64).cos();
            let a = 2.0 * PI * f * k as f64 / fs;
            re += w * v as f64 * a.cos();
            im -= w * v as f64 * a.sin();
        }
        re * re + im * im
    }

    /// At both rates: a 1 MHz sine shifted by 100 kHz and by 2 MHz comes out shifted, the other
    /// sideband ≥ 43 dB down, Up and Down; a negative total (Fine) swaps them; DC in gives no
    /// carrier out (the input's coupling); the shift at its 8 MHz top and modulated per sample
    /// stays finite; the pipelined block path gives the sample path's values.
    #[test]
    fn shifter() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let fs = std.fs;
            for (shift, fine) in [(1e5f32, 0.0f32), (2e6, 0.0), (0.1, -4e3)] {
                let mut s = FreqShift::new(fs);
                s.set_shift(shift, fine);
                let f = shift as f64 + fine as f64;
                let f_in = 1e6;
                let n = 1 << 15;
                let x: Vec<f32> = (0..n + 8192).map(|k| (2.0 * PI * f_in * k as f64 / fs).sin() as f32).collect();
                let (mut up, mut dn) = (vec![0.0f32; n + 8192], vec![0.0f32; n + 8192]);
                let r = Raster::new(&std);
                let b = Blk::new(&r, 0, 0);
                s.block(&b, &[true], &[&x], &[shift, fine], &mut [&mut up, &mut dn]);
                let (up, dn) = (&up[8192..], &dn[8192..]);
                let (u_hi, u_lo) = (pw(up, f_in + f, fs), pw(up, (f_in - f).abs(), fs));
                let (d_hi, d_lo) = (pw(dn, f_in + f, fs), pw(dn, (f_in - f).abs(), fs));
                assert!(10.0 * (u_hi / u_lo).log10() > 43.0, "{sys:?} shift {f}: Up {u_hi:e} / {u_lo:e}");
                assert!(10.0 * (d_lo / d_hi).log10() > 43.0, "{sys:?} shift {f}: Down {d_lo:e} / {d_hi:e}");
            }
            // DC: no carrier once the coupling settles
            let mut s = FreqShift::new(fs);
            s.set_shift(1e3, 0.0);
            let mut last = [0.0f32; 2];
            for _ in 0..(1.0 * fs) as usize {
                let v = s.couple(0.25);
                let c = s.nabs;
                let (i, q) = s.network(v);
                last = s.mix(i, q, c);
            }
            assert!(last[0].abs() < 1e-3 && last[1].abs() < 1e-3, "{sys:?}: DC came out as {last:?}");
            // the top and a sweep through it, per sample
            let mut s = FreqShift::new(fs);
            let mut peak = 0.0f32;
            for k in 0..200_000 {
                let sh = 4e6 + 4.5e6 * (k as f32 * 1e-4).sin();
                s.set_shift(sh, 0.0);
                let v = s.couple((k as f32 * 0.7).sin() * 0.5);
                let c = s.nabs;
                let (i, q) = s.network(v);
                let o = s.mix(i, q, c);
                assert!(o[0].is_finite() && o[1].is_finite(), "{sys:?}: not finite at {k}");
                peak = peak.max(o[0].abs()).max(o[1].abs());
            }
            assert!(peak < 1.5, "{sys:?}: swept peak {peak}");
        }
        // the paths agree (blocks long enough for the pipeline, and short ones)
        let std = Standard::new(System::PalBG);
        let r = Raster::new(&std);
        let x: Vec<f32> = (0..20_000).map(|k| ((k as f32 * 0.31).sin() + (k as f32 * 0.0017).sin()) * 0.4).collect();
        let (mut a, mut s) = (FreqShift::new(std.fs), FreqShift::new(std.fs));
        let mut j = 0;
        let mut len = 1;
        while j < x.len() {
            let e = (j + len).min(x.len());
            let p = [3e5f32 + j as f32, -100.0];
            let (mut u, mut d) = (vec![0.0f32; e - j], vec![0.0f32; e - j]);
            let b = Blk::new(&r, 0, 0);
            a.block(&b, &[true], &[&x[j..e]], &p, &mut [&mut u, &mut d]);
            for k in j..e {
                let mut t = Tick::default();
                t.ins[0] = x[k];
                t.p[..2].copy_from_slice(&p);
                s.sample(&mut t, &r);
                assert_eq!((t.outs[0].to_bits(), t.outs[1].to_bits()), (u[k - j].to_bits(), d[k - j].to_bits()), "sample {k} (block of {len})");
            }
            j = e;
            len = if len < 4000 { len * 3 } else { 1 };
        }
    }

    /// Runs a PLL over `x` (knobs `p`) → the outputs per sample.
    fn run(p: &[f32; 8], x: &[f32], fs: f64) -> Vec<[f32; 5]> {
        let mut l = Pll::new();
        (l.fs, l.inv_fs) = (fs, 1.0 / fs);
        l.coeffs(p);
        x.iter().map(|&v| l.step(v, p[PPD] >= 0.5, p[PEDGE] >= 0.5, p[PTHR])).collect()
    }

    /// H sync (0 / 1 V, 4.7 µs: a 7 % duty) at the NTSC rate.
    fn hsync(std: &Standard, lines: usize) -> Vec<f32> {
        let w = (4.7e-6 * std.fs) as usize;
        (0..lines * std.spl).map(|k| if k % std.spl < w { 1.0 } else { 0.0 }).collect()
    }

    /// PC2 on H sync, N = 8, the centre 5 % off: locked within 25 ms, then exactly 8 VCO
    /// cycles a line, the divided VCO's rising edge on the input's to a tenth of a sample,
    /// Lock 1 throughout; no input: PC2 runs the VCO down to its lowest frequency, PC1 rests at
    /// the centre, Lock 0; an input past the VCO's range: Lock 0; PC1 on a square 10 % above
    /// the centre locks.
    #[test]
    fn pll() {
        let std = Standard::new(System::NtscM);
        let fs = std.fs;
        let fh = fs / std.spl as f64;
        let x = hsync(&std, 600);
        let p = [(8.0 * fh * 1.05) as f32, 20.0, 8.0, 1.0, 300.0, 0.7, 0.5, 0.0];
        let o = run(&p, &x, fs);
        let l0 = 500 * std.spl;
        // VCO rising half-way crossings and divided-VCO ones, interpolated
        let rises = |k: usize, from: usize| -> Vec<f64> {
            (from + 1..o.len()).filter(|&j| o[j - 1][k] < 0.5 && o[j][k] >= 0.5).map(|j| j as f64 - 1.0 + ((0.5 - o[j - 1][k]) / (o[j][k] - o[j - 1][k])) as f64).collect()
        };
        let vco = rises(0, l0);
        // (windows from a sixteenth of a line in: the edges sit at the lines' starts)
        let q = std.spl as f64 / 16.0;
        for l in 0..90 {
            let (a, b) = ((l0 + l * std.spl) as f64 + q, (l0 + (l + 1) * std.spl) as f64 + q);
            assert_eq!(vco.iter().filter(|&&t| t >= a && t < b).count(), 8, "line {l}: VCO cycles");
        }
        // the divided VCO's edge against the input's: the input crosses half way at −0.5 of a
        // sample, the outputs (each sample interval's average) half a sample later: at 0
        let offs: Vec<f64> = rises(1, l0)
            .iter()
            .take(80)
            .map(|t| {
                let ph = t.rem_euclid(std.spl as f64);
                if ph > std.spl as f64 / 2.0 {
                    ph - std.spl as f64
                } else {
                    ph
                }
            })
            .collect();
        let (lo, hi) = offs.iter().fold((f64::MAX, f64::MIN), |(a, b), &v| (a.min(v), b.max(v)));
        assert!(lo > -0.5 && hi < 0.5 && hi - lo < 0.05, "divided edge off the input's by {lo:.3}…{hi:.3} samples");
        let lock_from = (0..o.len()).find(|&j| (j..o.len()).all(|k| o[k][4] > 0.5)).expect("stays locked");
        assert!((lock_from as f64 / fs) < 0.025, "locked from {} ms", lock_from as f64 / fs * 1e3);
        // no input
        let z = vec![0.0f32; (0.2 * fs) as usize];
        let o2 = run(&p, &z, fs);
        assert!(o2.last().unwrap()[3] < -0.95 && o2.last().unwrap()[4] == 0.0, "PC2 without input: {:?}", o2.last());
        let mut p1 = p;
        p1[PPD] = 0.0;
        let o1 = run(&p1, &z, fs);
        let mean = o1[o1.len() - 10_000..].iter().map(|v| v[3] as f64).sum::<f64>() / 10_000.0;
        assert!(mean.abs() < 0.1 && o1.last().unwrap()[4] == 0.0, "PC1 without input: control {mean}, {:?}", o1.last());
        // past the range (the centre 1.5 × too low for 20 %)
        let mut pl = p;
        pl[PF0] = (8.0 * fh / 1.5) as f32;
        let ol = run(&pl, &x, fs);
        assert!(ol[l0..].iter().all(|v| v[4] == 0.0), "Lock out of range");
        // PC1: a square 10 % above the centre (N = 1)
        let per = fs / (fh * 1.1);
        let sq: Vec<f32> = (0..(0.1 * fs) as usize).map(|k| if (k as f64 / per).fract() < 0.5 { 1.0 } else { 0.0 }).collect();
        let pq = [fh as f32, 30.0, 1.0, 0.0, 300.0, 0.7, 0.5, 0.0];
        let oq = run(&pq, &sq, fs);
        assert!(oq[oq.len() - 20_000..].iter().all(|v| v[4] > 0.5), "PC1 locks 10 % above the centre");
    }
}
