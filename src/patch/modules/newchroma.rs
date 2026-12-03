//! (v0.8.139) Chroma demodulator (I/O since v0.8.140): composite in, colour
//! difference signals out — the burst-locked synchronous demodulator of a
//! colour receiver (NTSC / PAL: crystal oscillator in a phase-locked loop on
//! the burst, ACC, colour killer, PAL switch and ident, PAL delay line;
//! SECAM: bell filter, FM discriminator, line identification, delay line).

use super::syncsep::{SyncSep, TipClamp};
use super::{desc, Blk, Kernel, Simple};
use crate::dsp::Biquad;
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::{ColorSystem, Standard};
use std::f64::consts::{FRAC_1_SQRT_2, PI, SQRT_2};

/// Parameter order.
const HUE: usize = 0;
const SAT: usize = 1;
const ACC: usize = 2;
const KILL: usize = 3;
const LBW: usize = 4;
const XTAL: usize = 5;
const PULL: usize = 6;
const CBW: usize = 7;
const OBW: usize = 8;
const PALD: usize = 9;
const YTRAP: usize = 10;

/// U = 0.492 (B − Y), V = 0.877 (R − Y); SECAM Db = 1.505 (B − Y),
/// Dr = −1.902 (R − Y).
const KU: f32 = 0.492_111;
const KV: f32 = 0.877_283;
const KDB: f32 = 1.505;
const KDR: f32 = -1.902;
/// SECAM: the receiver's bell (4.286 MHz, Q 16), the discriminator's band
/// (the FM signal's: ±1.8 MHz around the carriers' middle) and its limits
/// (the Encoder's: 3.9–4.756 MHz).
const BELL_F: f64 = 4.286e6;
const BELL_Q: f64 = 16.0;
const SECAM_LP: f64 = 1.8e6;
const F_MIN: f64 = 3.9e6;
const F_MAX: f64 = 4.756e6;
/// The phase loop's damping (a crystal loop's usual, near critical).
const ZETA: f64 = 0.7;
/// The luma delay line's length (samples; the longest match ~100).
const YDL: usize = 256;

/// Where a pulse peaks (samples, interpolated by a parabola).
fn peak(v: &[f32]) -> f64 {
    let k = (1..v.len() - 1).max_by(|&a, &b| v[a].total_cmp(&v[b])).unwrap_or(1);
    let (a, b, c) = (v[k - 1] as f64, v[k] as f64, v[k + 1] as f64);
    let d = a - 2.0 * b + c;
    k as f64 + if d != 0.0 { 0.5 * (a - c) / d } else { 0.0 }
}

#[derive(Clone, Copy, PartialEq)]
enum Sys {
    Ntsc,
    Pal,
    Secam,
}

#[derive(Clone)]
struct Demod {
    /// The standard it was made for (rate bits, line length, system).
    key: Option<(u64, usize, u8)>,
    sys: Sys,
    fs: f64,
    spl: usize,
    /// Subcarrier (NTSC / PAL), the standard's burst amplitude (V peak) and
    /// black-to-white span (V); SECAM: rest frequency and deviation of the
    /// Db and Dr lines, the carriers' middle.
    fsc: f64,
    burst: f64,
    span: f32,
    fdb: (f64, f64),
    fdr: (f64, f64),
    fmid: f64,
    /// The burst gate: from the input's own sync (sync-tip clamp, LM1881
    /// separator) or the gate input; the measuring window inside it
    /// (samples after it opens).
    clamp: TipClamp,
    sep: SyncSep,
    hprev: bool,
    gprev: bool,
    gk: u32,
    k0: u32,
    k1: u32,
    done: bool,
    /// Filters: chroma band-pass (NTSC / PAL); SECAM's bell, baseband
    /// low-passes (I, Q: two sections each) and de-emphasis; the outputs'
    /// low-passes (U, V: two sections each; SECAM: the discriminator's
    /// output, the first two); the luma trap (a 4th-order LC band-stop at
    /// the subcarrier / the bell's centre). `fkey`: the (chroma, output,
    /// trap) widths they were made for.
    bp: Biquad,
    bell: Biquad,
    lo: [Biquad; 4],
    deem: Biquad,
    out: [Biquad; 4],
    trap: [Biquad; 2],
    fkey: [f32; 3],
    /// The luma delay line (matching the chroma path's delay: colour and
    /// luma leave together, as a receiver's luminance delay line does), its
    /// position and delay (samples).
    ydl: Vec<f32>,
    ypos: usize,
    ydel: usize,
    /// The reference oscillator: phasor (cos, sin) of θ, its step per
    /// sample, the loop's frequency correction (rad / s).
    pc: f64,
    ps: f64,
    cd: f64,
    sd: f64,
    dw: f64,
    /// The burst measured in the window: on the U and V axes (NTSC / PAL),
    /// frequency sum (SECAM), samples.
    bi: f64,
    bq: f64,
    fsum: f64,
    bn: u32,
    /// PAL: the last line's V-axis burst (the loop takes two lines' mean).
    vq1: f64,
    /// SECAM: the carrier's baseband amplitude summed over the window, and
    /// its nominal (the Encoder's rest carrier, 0.115 × the span, halved).
    zsum: f64,
    zn: f64,
    /// Samples since the last line's update (no gate for 1.5 lines: a line
    /// without burst is counted all the same).
    since: u32,
    /// ACC's burst amplitude, the killer's in-phase burst, colour on.
    a_lp: f64,
    k_lp: f64,
    on: bool,
    /// The line switch (PAL: +1 on +V lines; SECAM: +1 on Db lines),
    /// toggled at every line, and the ident's agreement with it (−1…1).
    ff: f32,
    id: f64,
    /// SECAM discriminator: the previous baseband sample.
    zi1: f32,
    zq1: f32,
    /// ACC's gain (from the burst measured, each line).
    acc: f32,
    /// SECAM discriminator per line kind (Db, Dr): radians per sample → colour
    /// difference, the carriers' middle as colour difference, the limits
    /// (3.9, 4.756 MHz).
    sk: [[f32; 4]; 2],
    /// Outputs patched (`outputs_used`; all when not told).
    used: [bool; 6],
    /// Hue (sin, cos) for `hkey`.
    hkey: f32,
    hs: f32,
    hc: f32,
    /// One line of delay (PAL: U, V interleaved; SECAM: the colour
    /// difference), its position.
    dl: Vec<f32>,
    pos: usize,
}

fn set_coefs(b: &mut Biquad, n: &Biquad) {
    (b.b0, b.b1, b.b2, b.a1, b.a2) = (n.b0, n.b1, n.b2, n.a1, n.a2);
}

impl Demod {
    fn new(std: &Standard) -> Self {
        let sys = match std.color {
            ColorSystem::Ntsc => Sys::Ntsc,
            ColorSystem::Pal => Sys::Pal,
            ColorSystem::Secam => Sys::Secam,
        };
        let fs = std.fs;
        let b = Biquad::lowpass(1e6, 0.707, fs);
        // the window: from 0.3 µs after the gate opens (the separator's
        // input filter and slicing put the gate ~0.4 µs late) to 0.3 µs
        // before the burst ends; NTSC / PAL a whole number of cycles (the
        // burst is read on the input itself: whole cycles cancel its black
        // level, and the band-pass's build-up does not shorten it)
        // SECAM: the rest carrier read from 1.5 µs after the gate opens (the
        // bell takes 1.2 µs to build it up), for 1 µs or to the gate's end
        let bw = if std.fsc > 0.0 && std.burst_cycles > 0.0 { std.burst_cycles / std.fsc } else { 2.5e-6 };
        let (k0, k1) = if sys == Sys::Secam {
            let k0 = (1.5e-6 * fs).round() as u32;
            (k0, ((2.5e-6f64).min(bw - 0.05e-6) * fs).round().max(k0 as f64 + 1.0) as u32)
        } else {
            let len = (((bw - 1.0e-6).max(0.5e-6) * std.fsc).floor().max(1.0)) / std.fsc;
            let k0 = (0.3e-6 * fs).round() as u32;
            (k0, k0 + (len * fs).round().max(1.0) as u32)
        };
        let fmid = 0.5 * (std.secam_fob + std.secam_for);
        let mut d = Demod {
            key: Some((fs.to_bits(), std.spl, sys as u8)),
            sys,
            fs,
            spl: std.spl,
            fsc: std.fsc,
            burst: std.burst_amp as f64,
            span: std.v_white - std.v_black,
            fdb: (std.secam_fob, std.secam_dfob),
            fdr: (std.secam_for, std.secam_dfor),
            fmid,
            clamp: TipClamp::new(fs, true),
            sep: SyncSep::new(std),
            hprev: false,
            gprev: false,
            gk: 0,
            k0,
            k1,
            done: true,
            bp: b.clone(),
            bell: Biquad::secam_bell(BELL_F, BELL_Q, fs),
            lo: [b.clone(), b.clone(), b.clone(), b.clone()],
            deem: Biquad::lead_lag(255e3, 85e3, fs),
            out: [b.clone(), b.clone(), b.clone(), b.clone()],
            trap: [b.clone(), b],
            fkey: [f32::NAN; 3],
            ydl: vec![0.0; YDL],
            ypos: 0,
            ydel: 0,
            pc: 1.0,
            ps: 0.0,
            cd: 1.0,
            sd: 0.0,
            dw: 0.0,
            bi: 0.0,
            bq: 0.0,
            fsum: 0.0,
            bn: 0,
            vq1: 0.0,
            zsum: 0.0,
            zn: 0.5 * 0.115 * (std.v_white - std.v_black) as f64,
            since: 0,
            a_lp: std.burst_amp as f64,
            k_lp: 0.0,
            on: false,
            ff: 1.0,
            id: 0.0,
            zi1: 0.0,
            zq1: 0.0,
            acc: 1.0,
            sk: [[0.0; 4]; 2],
            used: [true; 6],
            hkey: f32::NAN,
            hs: 0.0,
            hc: 1.0,
            dl: vec![0.0; 2 * std.spl],
            pos: 0,
        };
        for (k, q) in [0.541f64, 1.307, 0.541, 1.307].into_iter().enumerate() {
            set_coefs(&mut d.lo[k], &Biquad::lowpass(SECAM_LP, q, fs));
        }
        for (i, (f0, df)) in [d.fdb, d.fdr].into_iter().enumerate() {
            d.sk[i] = [(fs / (2.0 * PI * df)) as f32, ((fmid - f0) / df) as f32, ((F_MIN - f0) / df) as f32, ((F_MAX - f0) / df) as f32];
        }
        // the oscillator free-running at the subcarrier (SECAM: the carriers' middle)
        d.osc_step(0.0);
        d
    }

    /// The oscillator's step for a crystal offset `xtal` (Hz) and the loop's
    /// correction.
    fn osc_step(&mut self, xtal: f64) {
        let f = if self.sys == Sys::Secam { self.fmid } else { self.fsc + xtal };
        let w = (2.0 * PI * f + self.dw) / self.fs;
        (self.sd, self.cd) = w.sin_cos();
    }

    /// The band-pass, output low-passes and luma trap for the knobs (their
    /// state kept), and the luma delay matching the chroma path: the
    /// colour's delay (NTSC / PAL: the band-pass's at the subcarrier, the
    /// low-pass's; SECAM: the bell's with the Encoder's anti-bell — its lead
    /// is in every SECAM signal —, the baseband low-pass's, the
    /// discriminator's half sample, the low-pass's; the de-emphasis undoes
    /// the Encoder's pre-emphasis, delay and all) less the trap's.
    fn filters(&mut self, p: &[f32]) {
        let key = [p[CBW], p[OBW], p[YTRAP]];
        if key == self.fkey {
            return;
        }
        self.fkey = key;
        let fs = self.fs;
        let fc = if self.sys == Sys::Secam { BELL_F } else { self.fsc };
        let cbw = (p[CBW] as f64).max(1e4);
        // (Q corrected for the bilinear transform's narrowing: the band is
        // Chroma bandwidth wide at −3 dB)
        set_coefs(&mut self.bp, &Biquad::bandpass(fc, fc / cbw / Biquad::bell_warp(fc, fs), fs));
        let obw = (p[OBW] as f64).clamp(1e4, 0.45 * fs);
        for (k, q) in [0.541f64, 1.307, 0.541, 1.307].into_iter().enumerate() {
            set_coefs(&mut self.out[k], &Biquad::lowpass(obw, q, fs));
        }
        let w = (p[YTRAP] as f64).clamp(1e4, 0.9 * fc);
        let t = Biquad::bandstop4(fc - w, (fc + w).min(0.49 * fs), fs);
        for k in 0..2 {
            set_coefs(&mut self.trap[k], &t[k]);
        }
        // the luma delay: a 12.5T pulse (sin², 1.56 µs at half amplitude — the
        // chroma / luma delay test signal) as colour and as luma: the colour's
        // demodulated peak (NTSC / PAL: the carrier through the band-pass, the
        // demodulator, the low-pass; SECAM: as a frequency through the bell
        // with the Encoder's anti-bell — Q 1.26 —, the baseband low-pass, the
        // discriminator's half sample, the low-pass) less the luma's through
        // the trap
        let had = 1.5625e-6;
        let np = (2.0 * had * fs).ceil() as usize;
        let env = |k: usize| if k < np { (PI * k as f64 / (2.0 * had * fs)).sin().powi(2) } else { 0.0 };
        let total = np + 3 * YDL;
        let mut cpath: Vec<Biquad> = if self.sys == Sys::Secam { vec![self.lo[0].clone(), self.lo[1].clone()] } else { vec![] };
        cpath.extend([self.out[0].clone(), self.out[1].clone()]);
        let mut bp = self.bp.clone();
        for b in cpath.iter_mut().chain(std::iter::once(&mut bp)) {
            b.clear();
        }
        let lag = 1.0 - (-2.0 * PI * fc / (2.0 * 1.26) / fs).exp();
        let mut e1 = 0.0f64;
        let col: Vec<f32> = (0..total)
            .map(|k| {
                let mut v = if self.sys == Sys::Secam {
                    e1 += lag * (env(k) - e1);
                    e1 as f32
                } else {
                    let s = (2.0 * PI * fc * k as f64 / fs).sin();
                    2.0 * bp.tick((env(k) * s) as f32) * s as f32
                };
                for b in cpath.iter_mut() {
                    v = b.tick(v);
                }
                v
            })
            .collect();
        let mut tr = self.trap.to_vec();
        for b in tr.iter_mut() {
            b.clear();
        }
        let lum: Vec<f32> = (0..total)
            .map(|k| {
                let mut v = env(k) as f32;
                for b in tr.iter_mut() {
                    v = b.tick(v);
                }
                v
            })
            .collect();
        let tc = peak(&col) + if self.sys == Sys::Secam { 0.5 } else { 0.0 };
        let ty = peak(&lum);
        self.ydel = (tc - ty).round().clamp(0.0, (YDL - 1) as f64) as usize;
    }

    /// The luma: trapped while the colour is on (a receiver switches its
    /// trap out with the killer: full luma bandwidth for black and white),
    /// through the delay line.
    #[inline(always)]
    fn luma(&mut self, x: f32) -> f32 {
        let mut y = x;
        for k in 0..2 {
            y = self.trap[k].tick(y);
        }
        let v = if self.on { y } else { x };
        self.ydl[self.ypos] = v;
        let r = (self.ypos + YDL - self.ydel) % YDL;
        self.ypos = (self.ypos + 1) % YDL;
        self.ydl[r]
    }

    /// At the end of each line's burst window: ACC, killer, PAL ident and the
    /// phase loop (NTSC / PAL); SECAM's line identification.
    fn line_update(&mut self, p: &[f32]) {
        self.done = true;
        self.since = 0;
        let n = self.bn.max(1) as f64;
        let nom = self.burst;
        let thr = p[KILL] as f64;
        if self.sys == Sys::Secam {
            // the carrier at rest on the back porch: 4.250 MHz Db, 4.406 Dr —
            // read where it is there (a quarter of its level at least; the
            // lines without it count as no reading), over about 2 ms
            let s = if self.bn > 0 && self.zsum / n > 0.25 * self.zn {
                let db = self.fsum / n < self.fmid;
                if db == (self.ff > 0.0) {
                    1.0
                } else {
                    -1.0
                }
            } else {
                0.0
            };
            self.id += (s - self.id) / 32.0;
            if self.id < -0.2 {
                self.ff = -self.ff;
                self.id = -self.id;
            }
            // the killer: the rest frequencies alternating as the switch expects
            self.on = thr <= 0.0 || if self.on { self.id > 0.3 } else { self.id > 0.6 };
            return;
        }
        let pal = self.sys == Sys::Pal;
        // the burst on the U and V axes (V peak)
        let (ui, vq) = (2.0 * self.bi / n, 2.0 * self.bq / n);
        let amp = (ui * ui + vq * vq).sqrt();
        // ACC: averaged over the lines that have a burst
        if amp > 0.05 * nom {
            self.a_lp += (amp - self.a_lp) / 64.0;
        }
        self.acc = (self.burst / self.a_lp.max(1e-6)).clamp(0.25, 4.0) as f32;
        // killer: the burst in phase with the oscillator (−U; PAL's ±45°: × √2),
        // over about 8 ms
        let inph = -ui * if pal { SQRT_2 } else { 1.0 };
        self.k_lp += (inph - self.k_lp) / 128.0;
        let t = thr * nom;
        self.on = thr <= 0.0 || if self.on { self.k_lp > 0.7 * t } else { self.k_lp > t };
        // PAL ident: the burst's V swing (+ on +V lines) against the switch
        if pal && vq.abs() > 0.25 * self.a_lp {
            let s = if (vq > 0.0) == (self.ff > 0.0) { 1.0 } else { -1.0 };
            self.id += (s - self.id) / 8.0;
            if self.id < -0.2 {
                self.ff = -self.ff;
                self.id = -self.id;
            }
        }
        // phase detector: the burst's V-axis part, sin of the phase error
        // (PAL: two lines' mean, the ±45° swing cancelled; scaled by the
        // burst ACC measured, as the detector sees the ACC'd chroma)
        // (a line without burst: no reading — PAL keeps the last line's)
        let e = if amp > 0.05 * nom {
            let (vp, a) = if pal { (0.5 * (vq + self.vq1), self.a_lp * FRAC_1_SQRT_2) } else { (vq, self.a_lp) };
            self.vq1 = vq;
            (-vp / a.max(0.05 * nom)).clamp(-1.0, 1.0)
        } else {
            0.0
        };
        // type-2 loop sampled once a line: phase and frequency corrections,
        // the crystal pulled no further than Pull range by both together
        let tl = self.spl as f64 / self.fs;
        let wn = 2.0 * PI * (p[LBW] as f64).max(0.1);
        let (kp, ki) = (2.0 * ZETA * wn * tl, wn * wn * tl);
        let pull = 2.0 * PI * (p[PULL] as f64).max(0.0);
        self.dw = (self.dw + ki * e).clamp(-pull, pull);
        let kick = (kp * e).clamp((-pull - self.dw) * tl, (pull - self.dw) * tl);
        let (s, c) = kick.sin_cos();
        let (pc, ps) = (self.pc * c - self.ps * s, self.ps * c + self.pc * s);
        let m = (pc * pc + ps * ps).sqrt();
        (self.pc, self.ps) = (pc / m, ps / m);
        self.osc_step(p[XTAL] as f64);
    }

    /// The knobs' filters and hue (once per block; per sample when modulated).
    #[inline(always)]
    fn prep(&mut self, p: &[f32]) {
        self.filters(p);
        if p[HUE] != self.hkey {
            self.hkey = p[HUE];
            // (the demodulators' axes turned back by Hue: the colours turn by +Hue,
            // as the TV's hue control and the Colour generator's Phase)
            let (s, c) = (-p[HUE] as f64 * PI / 180.0).sin_cos();
            (self.hs, self.hc) = (s as f32, c as f32);
        }
    }

    /// One sample (`g`: the gate input, when patched) → [B − Y, R − Y, luma,
    /// subcarrier, colour on, ident] (`prep` first).
    #[inline(always)]
    fn step(&mut self, x: f32, g: Option<f32>, p: &[f32]) -> [f32; 6] {
        // (a non-finite sample would stay in every filter)
        let x = if x.is_finite() { x } else { 0.0 };
        // the burst gate and each line's start
        let (gate, line) = match g {
            Some(g) => {
                let g = g > 0.5;
                (g, g && !self.gprev)
            }
            None => {
                let (lp, c) = self.clamp.step(x);
                // the LM1881's slicing: 70 mV above the clamped sync tips
                let o = self.sep.step(lp + c < 0.07);
                let h = o[0] > 0.5;
                let e = h && !self.hprev;
                self.hprev = h;
                (o[3] > 0.5, e)
            }
        };
        if line {
            self.ff = -self.ff;
        }
        if gate && !self.gprev {
            (self.gk, self.bi, self.bq, self.fsum, self.zsum, self.bn, self.done) = (0, 0.0, 0.0, 0.0, 0.0, 0, false);
        }
        let closed = !gate && self.gprev;
        self.gprev = gate;
        let win = gate && !self.done && self.gk >= self.k0;
        if gate && !self.done {
            self.gk += 1;
        }
        let (pc, ps) = (self.pc as f32, self.ps as f32);
        let o = if self.sys == Sys::Secam { self.secam(x, pc, ps, win, p) } else { self.quad(x, pc, ps, win, p) };
        self.since += 1;
        if (gate && !self.done && self.gk >= self.k1) || (closed && !self.done && self.bn > 0) {
            self.line_update(p);
        } else if self.since as usize > self.spl + self.spl / 2 {
            // no gate for a line and a half: a line without burst
            (self.bi, self.bq, self.fsum, self.zsum, self.bn) = (0.0, 0.0, 0.0, 0.0, 0);
            self.line_update(p);
        }
        // the oscillator turns on
        let (cd, sd) = (self.cd, self.sd);
        (self.pc, self.ps) = (self.pc * cd - self.ps * sd, self.ps * cd + self.pc * sd);
        self.pos += 1;
        if self.pos >= self.spl {
            self.pos = 0;
        }
        o
    }

    /// NTSC / PAL: band-pass, synchronous demodulators on the axes turned by
    /// the hue, low-passes, PAL switch and delay line.
    #[inline(always)]
    fn quad(&mut self, x: f32, pc: f32, ps: f32, win: bool, p: &[f32]) -> [f32; 6] {
        let c = self.bp.tick(x);
        if win {
            self.bi += (x * ps) as f64;
            self.bq += (x * pc) as f64;
            self.bn += 1;
        }
        let (hs, hc) = (self.hs, self.hc);
        let mut u = 2.0 * c * (ps * hc + pc * hs);
        let mut v = 2.0 * c * (pc * hc - ps * hs);
        for k in 0..2 {
            u = self.out[k].tick(u);
            v = self.out[2 + k].tick(v);
        }
        let pal = self.sys == Sys::Pal;
        if pal {
            v *= self.ff;
            // the delay line: this line and the last averaged (PAL-D)
            let j = 2 * self.pos;
            let (u1, v1) = (self.dl[j], self.dl[j + 1]);
            (self.dl[j], self.dl[j + 1]) = (u, v);
            if p[PALD] >= 0.5 {
                u = 0.5 * (u + u1);
                v = 0.5 * (v + v1);
            }
        }
        let acc = if p[ACC] >= 0.5 { self.acc } else { 1.0 };
        let gain = if self.on { p[SAT] * acc } else { 0.0 };
        let luma = if self.used[2] { self.luma(x) } else { 0.0 };
        let ident = if pal { (self.ff > 0.0) as u8 as f32 } else { 0.0 };
        [gain * u / KU, gain * v / KV, luma, ps, self.on as u8 as f32, ident]
    }

    /// SECAM: bell, FM discriminator (the carrier brought to baseband at the
    /// carriers' middle; frequency = the phase's step), de-emphasis, low-pass,
    /// the delay line giving each line the other component.
    #[inline(always)]
    fn secam(&mut self, x: f32, pc: f32, ps: f32, win: bool, p: &[f32]) -> [f32; 6] {
        let c = self.bell.tick(x);
        let (mut zi, mut zq) = (c * pc, -c * ps);
        for k in 0..2 {
            zi = self.lo[k].tick(zi);
            zq = self.lo[2 + k].tick(zq);
        }
        let cr = zq * self.zi1 - zi * self.zq1;
        let dt = zi * self.zi1 + zq * self.zq1;
        (self.zi1, self.zq1) = (zi, zq);
        // the phase's step: atan(cr / dt) by its series (|step| ≤ 0.152 rad
        // inside 3.9–4.756 MHz: within 3·10⁻⁷ rad, 0.8 Hz; monotone beyond,
        // the limits clamp it); over 90°: a limit
        let phi = if dt > 0.0 {
            let r = cr / dt;
            let r2 = r * r;
            r * (1.0 - r2 * (1.0 / 3.0) + r2 * r2 * 0.2)
        } else if cr != 0.0 {
            4.0f32.copysign(cr)
        } else {
            0.0
        };
        if win {
            self.fsum += (self.fmid + phi as f64 * self.fs / (2.0 * PI)).clamp(F_MIN, F_MAX);
            self.zsum += ((zi * zi + zq * zq) as f64).sqrt();
            self.bn += 1;
        }
        let db = self.ff > 0.0;
        let [kd, off, lo, hi] = self.sk[(!db) as usize];
        let mut d = self.deem.tick((off + phi * kd).clamp(lo, hi));
        for k in 0..2 {
            d = self.out[k].tick(d);
        }
        let d1 = self.dl[self.pos];
        self.dl[self.pos] = d;
        let (vb, vr) = if db { (d, d1) } else { (d1, d) };
        let gain = if self.on { p[SAT] * self.span } else { 0.0 };
        let luma = if self.used[2] { self.luma(x) } else { 0.0 };
        // the limited carrier (unit amplitude)
        let lim = if self.used[3] {
            let a = 2.0 * (zi * zi + zq * zq).sqrt();
            if a > 1e-9 {
                (c / a).clamp(-1.0, 1.0)
            } else {
                0.0
            }
        } else {
            0.0
        };
        [gain * vb / KDB, gain * vr / KDR, luma, lim, self.on as u8 as f32, db as u8 as f32]
    }
}

impl Kernel for Demod {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        let sys = match std.color {
            ColorSystem::Ntsc => 0u8,
            ColorSystem::Pal => 1,
            ColorSystem::Secam => 2,
        };
        if self.key != Some((std.fs.to_bits(), std.spl, sys)) {
            *self = Demod::new(std);
        }
        // (the 1-sample loop path does not report its patched outputs)
        self.used = [true; 6];
    }
    fn outputs_used(&mut self, used: &[bool]) {
        for (k, u) in self.used.iter_mut().enumerate() {
            *u = used.get(k).copied().unwrap_or(true);
        }
    }
    fn reset(&mut self, std: &Standard) {
        *self = Demod::new(std);
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        self.prep(&t.p);
        let g = t.has_in[1].then(|| t.ins[1]);
        let o = self.step(t.ins[0], g, &t.p);
        t.outs[..6].copy_from_slice(&o);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        self.prep(p);
        let gi = h.get(1).copied().unwrap_or(false);
        let n = i[0].len();
        let (x, gx) = (&i[0][..n], &i[1][..n]);
        let [o0, o1, o2, o3, o4, o5, ..] = o else { return };
        let (o0, o1, o2, o3, o4, o5) = (&mut o0[..n], &mut o1[..n], &mut o2[..n], &mut o3[..n], &mut o4[..n], &mut o5[..n]);
        for j in 0..n {
            let v = self.step(x[j], gi.then(|| gx[j]), p);
            (o0[j], o1[j], o2[j], o3[j], o4[j], o5[j]) = (v[0], v[1], v[2], v[3], v[4], v[5]);
        }
    }
}

pub fn chromademod() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "chromademod",
            Category::Io,
            "Chroma demodulator: composite in, colour difference signals out, as a colour receiver's decoder makes them (B − Y and R − Y in volts, on the luma's scale: luma + R − Y is red). The burst gate comes from the input's own sync (sync-tip clamp and separator, LM1881-type) — or from the Gate input when it is patched; no gate for a line and a half counts as a line without burst. NTSC / PAL: the chroma band-pass (Chroma BW, −3 dB width), a crystal oscillator (Crystal: its own error) kept on the burst's phase by a phase-locked loop (Loop BW: its natural frequency — the −3 dB bandwidth is about twice it; Pull range: how far the loop can pull the crystal — beyond it the colour runs in rainbow bars and, the burst no longer in phase, the killer takes it off), synchronous demodulators on the U and V axes (Hue turns the colours, as a TV's hue control), low-passes (Output BW); ACC holds the colour's level to the burst's; the killer turns the colour off when the burst in phase with the oscillator, averaged over about 8 ms, falls below Killer (× the standard's burst; 0: never off). PAL: the V switch every line, set right by the burst's ±45° swing (the ident), and the delay line (PAL-D: each line averaged with the last — a phase error turns into a loss of saturation; off: PAL-S, Hanover bars). SECAM: bell filter, FM discriminator, de-emphasis, the lines identified by the carrier's rest frequency on the back porch (Db 4.250 MHz, Dr 4.406; lines without the carrier do not count), the delay line giving every line both components (Hue, ACC and the loop do nothing; the killer follows the identification). Luma: the input through the luma trap (a 4th-order band-stop at the subcarrier — SECAM: the bell's centre — ± Luma trap; switched out while the killer has the colour off, as receivers do) and a delay line matched to the colour's path, so that colour and luma edges leave together. Subcarrier: the oscillator (SECAM: the limited carrier); Colour: 1 when on; Ident: 1 on PAL's +V lines / SECAM's Db lines.",
            &[port("in", "In"), port("gate", "Gate")],
            &[port("by", "B − Y"), port("ry", "R − Y"), port("luma", "Luma"), port("sc", "Subcarrier"), port("color", "Colour"), port("ident", "Ident")],
            None,
        ),
        ParamSet::new(vec![
            Param::float("hue", "Hue", -180.0, 180.0, 0.0, "°"),
            Param::float("sat", "Saturation", 0.0, 2.0, 1.0, ""),
            Param::toggle("acc", "ACC", true),
            Param::float("kill", "Killer", 0.0, 0.5, 0.1, ""),
            Param::log("lbw", "Loop BW", 1.0, 1000.0, 100.0, "Hz"),
            Param::float("xtal", "Crystal", -3000.0, 3000.0, 0.0, "Hz"),
            Param::log("pull", "Pull range", 10.0, 5000.0, 500.0, "Hz"),
            Param::log("cbw", "Chroma BW", 3e5, 3e6, 1.2e6, "Hz"),
            Param::log("obw", "Output BW", 1e5, 3e6, 1e6, "Hz"),
            Param::choice("pald", "PAL delay line", &["Off (PAL-S)", "On (PAL-D)"], 1),
            Param::float("ytrap", "Luma trap ±", 3e5, 1.5e6, 1e6, "Hz"),
        ]),
        Demod::new(&Standard::new(crate::standard::System::NtscM)),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::standard::System;

    /// Default knobs.
    fn knobs() -> Vec<f32> {
        vec![0.0, 1.0, 1.0, 0.1, 100.0, 0.0, 500.0, 1.2e6, 1e6, 1.0, 1e6]
    }

    /// `lines` lines of composite in the Encoder's conventions: sync, burst (NTSC −U;
    /// PAL ±135°, V switched every line), and from 10 µs to 50 µs a colour (U, V) as
    /// chroma = span · (U sin + V cos) of the house subcarrier, black elsewhere.
    fn composite(std: &Standard, lines: usize, u: f32, v: f32) -> Vec<f32> {
        let span = std.v_white - std.v_black;
        let mut x = vec![0.0f32; lines * std.spl];
        for (k, o) in x.iter_mut().enumerate() {
            let (l, s) = (k / std.spl, k % std.spl);
            let t = s as f64 / std.fs;
            let th = 2.0 * PI * std.fsc * k as f64 / std.fs;
            let (sn, cs) = (th.sin() as f32, th.cos() as f32);
            let alt = if std.color == ColorSystem::Pal && l % 2 == 1 { -1.0 } else { 1.0 };
            *o = if t < std.hsync_w {
                std.v_sync
            } else if t >= std.burst_start && t < std.burst_start + std.burst_cycles / std.fsc {
                let a = std.burst_amp;
                std.v_black + if std.color == ColorSystem::Ntsc { -a * sn } else { a * FRAC_1_SQRT_2 as f32 * (-sn + alt * cs) }
            } else if t >= 10e-6 && t < 50e-6 {
                std.v_black + span * (u * sn + alt * v * cs)
            } else {
                std.v_black
            };
        }
        x
    }

    /// Mean of an output over 20–40 µs of the last line.
    fn mid(o: &[[f32; 6]], std: &Standard, k: usize) -> f32 {
        let l0 = o.len() - std.spl;
        let (a, b) = ((20e-6 * std.fs) as usize, (40e-6 * std.fs) as usize);
        o[l0 + a..l0 + b].iter().map(|v| v[k]).sum::<f32>() / (b - a) as f32
    }

    /// NTSC and PAL: the loop locks on the burst (from 0° and 0 Hz), the colour comes out as
    /// B − Y = U / 0.492, R − Y = V / 0.877 (× the span) within 3 %; PAL's switch found from
    /// either starting state.
    #[test]
    fn ntsc_and_pal_demodulate() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let span = std.v_white - std.v_black;
            let (u, v) = (0.2f32, -0.15f32);
            let x = composite(&std, 400, u, v);
            for flip in [false, true] {
                let mut d = Demod::new(&std);
                if flip {
                    d.ff = -d.ff;
                }
                let p = knobs();
                d.prep(&p);
                let o: Vec<[f32; 6]> = x.iter().map(|&s| d.step(s, None, &p)).collect();
                let (by, ry) = (mid(&o, &std, 0), mid(&o, &std, 1));
                let (wb, wr) = (span * u / KU, span * v / KV);
                assert!((by - wb).abs() < 0.03 * wb.abs(), "{sys:?} flip {flip}: B − Y {by}, wanted {wb}");
                assert!((ry - wr).abs() < 0.03 * wr.abs(), "{sys:?} flip {flip}: R − Y {ry}, wanted {wr}");
                assert_eq!(o.last().unwrap()[4], 1.0, "{sys:?}: colour on");
            }
        }
    }

    /// PAL-D turns a chroma phase error into desaturation, not a hue error: the colour's
    /// subcarrier 20° late (burst untouched) comes out at its own hue, × cos 20°.
    #[test]
    fn pal_delay_line_cancels_phase_errors() {
        let std = Standard::new(System::PalBG);
        let span = std.v_white - std.v_black;
        let (u, v) = (0.2f32, -0.15f32);
        let c = 20f32.to_radians().cos();
        // a 20° phase lag of (U sin + alt V cos): U' = U cos − alt V sin, alt V' = alt V cos + U sin
        let mut x = composite(&std, 400, 0.0, 0.0);
        for (k, o) in x.iter_mut().enumerate() {
            let (l, t) = (k / std.spl, (k % std.spl) as f64 / std.fs);
            if (10e-6..50e-6).contains(&t) {
                let th = 2.0 * PI * std.fsc * k as f64 / std.fs - 20f64.to_radians();
                let alt = if l % 2 == 1 { -1.0 } else { 1.0 };
                *o = std.v_black + span * (u * th.sin() as f32 + alt * v * th.cos() as f32);
            }
        }
        let mut d = Demod::new(&std);
        let p = knobs();
        d.prep(&p);
        let o: Vec<[f32; 6]> = x.iter().map(|&q| d.step(q, None, &p)).collect();
        let (by, ry) = (mid(&o, &std, 0), mid(&o, &std, 1));
        let (wb, wr) = (span * u / KU * c, span * v / KV * c);
        assert!((by - wb).abs() < 0.03 * wb.abs(), "B − Y {by}, wanted {wb}");
        assert!((ry - wr).abs() < 0.03 * wr.abs(), "R − Y {ry}, wanted {wr}");
    }

    /// The luma delay line lines luma up with the colour: a 12.5T pulse sent as luma and as
    /// colour together leaves together (peaks within half a sample), NTSC and PAL; on a flat
    /// colour the luma output is the luma (the chroma trapped: within 2 mV).
    #[test]
    fn luma_and_colour_leave_together() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let span = std.v_white - std.v_black;
            let mut x = composite(&std, 300, 0.0, 0.0);
            let (t0, had) = (30e-6, 1.5625e-6);
            for (k, o) in x.iter_mut().enumerate() {
                let (l, t) = (k / std.spl, (k % std.spl) as f64 / std.fs);
                let th = 2.0 * PI * std.fsc * k as f64 / std.fs;
                let alt = if std.color == ColorSystem::Pal && l % 2 == 1 { -1.0 } else { 1.0 };
                let e = if (t0..t0 + 2.0 * had).contains(&t) { (PI * (t - t0) / (2.0 * had)).sin().powi(2) as f32 } else { 0.0 };
                if (t0..t0 + 2.0 * had).contains(&t) {
                    *o = std.v_black + 0.5 * span * e + span * e * (0.25 * th.sin() as f32 + alt * 0.1 * th.cos() as f32);
                } else if (40e-6..50e-6).contains(&t) {
                    *o = std.v_black + 0.5 * span + span * (0.25 * th.sin() as f32 + alt * 0.1 * th.cos() as f32);
                }
            }
            let mut d = Demod::new(&std);
            let p = knobs();
            d.prep(&p);
        let o: Vec<[f32; 6]> = x.iter().map(|&q| d.step(q, None, &p)).collect();
            let l0 = o.len() - std.spl;
            let (a, b) = (l0 + (25e-6 * std.fs) as usize, l0 + (39e-6 * std.fs) as usize);
            let ty = peak(&o[a..b].iter().map(|v| v[2]).collect::<Vec<_>>());
            let tb = peak(&o[a..b].iter().map(|v| v[0]).collect::<Vec<_>>());
            assert!((ty - tb).abs() < 0.5, "{sys:?}: luma peak at {ty:.2}, B − Y at {tb:.2} samples");
            let (a, b) = ((44e-6 * std.fs) as usize, (49e-6 * std.fs) as usize);
            let w = std.v_black + 0.5 * span;
            let dev = o[l0 + a..l0 + b].iter().map(|v| (v[2] - w).abs()).fold(0.0f32, f32::max);
            assert!(dev < 2e-3, "{sys:?}: luma off by {dev} V on the colour");
        }
    }

    /// The killer: without burst the colour goes off (and stays off); a crystal 300 Hz off
    /// is pulled in (colour on, within 2 % of the colour), 900 Hz off with a 500 Hz pull
    /// range is not (colour off); the Gate input decodes as the input's own sync does; a
    /// NaN in the input does not stay.
    #[test]
    fn killer_crystal_gate() {
        let std = Standard::new(System::NtscM);
        let span = std.v_white - std.v_black;
        let (u, v) = (0.2f32, -0.15f32);
        let x = composite(&std, 600, u, v);
        let run = |x: &[f32], p: &[f32], gate: Option<&[f32]>| -> Vec<[f32; 6]> {
            let mut d = Demod::new(&std);
            d.prep(p);
            x.iter().enumerate().map(|(k, &s)| d.step(s, gate.map(|g| g[k]), p)).collect()
        };
        // no burst: the burst samples set to black
        let mut nb = x.clone();
        for (k, o) in nb.iter_mut().enumerate() {
            let t = (k % std.spl) as f64 / std.fs;
            if t >= std.burst_start && t < std.burst_start + std.burst_cycles / std.fsc {
                *o = std.v_black;
            }
        }
        let o = run(&nb, &knobs(), None);
        assert!(o[o.len() - 50 * std.spl..].iter().all(|v| v[4] == 0.0 && v[0] == 0.0), "no burst: colour off");
        let mut p = knobs();
        p[XTAL] = 300.0;
        let o = run(&x, &p, None);
        let (by, ry) = (mid(&o, &std, 0), mid(&o, &std, 1));
        assert!(o.last().unwrap()[4] == 1.0 && (by - span * u / KU).abs() < 0.02 * span * u.abs() / KU && (ry - span * v / KV).abs() < 0.02 * span * v.abs() / KV, "300 Hz off: {by} {ry}");
        p[XTAL] = 900.0;
        let o = run(&x, &p, None);
        assert!(o[o.len() - 20 * std.spl..].iter().all(|v| v[4] == 0.0), "900 Hz off: colour off");
        // the gate input: the burst's own place
        let g: Vec<f32> = (0..x.len())
            .map(|k| {
                let t = (k % std.spl) as f64 / std.fs;
                (t >= std.burst_start + 0.4e-6 && t < std.burst_start + std.burst_cycles / std.fsc + 0.4e-6) as u8 as f32
            })
            .collect();
        let o = run(&x, &knobs(), Some(&g));
        let (by, ry) = (mid(&o, &std, 0), mid(&o, &std, 1));
        assert!((by - span * u / KU).abs() < 0.03 * span * u.abs() / KU && (ry - span * v / KV).abs() < 0.03 * span * v.abs() / KV, "gate input: {by} {ry}");
        let mut xn = x.clone();
        xn[10 * std.spl + 300] = f32::NAN;
        let o = run(&xn, &knobs(), None);
        assert!(o[o.len() - std.spl..].iter().all(|v| v.iter().all(|w| w.is_finite())), "NaN stayed");
    }

    /// SECAM: Db lines at 4.250 MHz, Dr at 4.406 MHz, each moved by its colour difference
    /// (constant: the pre-emphasis passes it unchanged); both outputs on every line.
    #[test]
    fn secam_demodulates() {
        let std = Standard::new(System::SecamL);
        let span = std.v_white - std.v_black;
        let (db, dr) = (0.3f64, -0.25f64);
        let lines = 300;
        let mut x = vec![0.0f32; lines * std.spl];
        let mut ph = 0.0f64;
        for (k, o) in x.iter_mut().enumerate() {
            let (l, t) = (k / std.spl, (k % std.spl) as f64 / std.fs);
            let is_db = l % 2 == 0;
            let (f0, df, dv) = if is_db { (std.secam_fob, std.secam_dfob, db) } else { (std.secam_for, std.secam_dfor, dr) };
            let f = if (10e-6..50e-6).contains(&t) { f0 + df * dv } else { f0 };
            ph += f / std.fs;
            *o = if t < std.hsync_w {
                std.v_sync
            } else if t >= std.burst_start {
                std.v_black + 0.1 * (2.0 * PI * ph).cos() as f32
            } else {
                std.v_black
            };
        }
        let mut d = Demod::new(&std);
        let p = knobs();
        d.prep(&p);
        let o: Vec<[f32; 6]> = x.iter().map(|&q| d.step(q, None, &p)).collect();
        let (by, ry) = (mid(&o, &std, 0), mid(&o, &std, 1));
        let (wb, wr) = (span * db as f32 / KDB, span * dr as f32 / KDR);
        assert!((by - wb).abs() < 0.05 * wb.abs(), "B − Y {by}, wanted {wb}");
        assert!((ry - wr).abs() < 0.05 * wr.abs(), "R − Y {ry}, wanted {wr}");
        assert_eq!(o.last().unwrap()[4], 1.0, "colour on");
    }
}
