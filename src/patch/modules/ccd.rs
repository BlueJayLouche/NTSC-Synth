//! (v0.8.139) CCD / bucket-brigade delay line (Time since v0.8.140): a clocked
//! analog delay — the charge packets of a BBD (MN3007: 1024 stages, MN3005:
//! 4096) or of a CCD line (the Sony CXL5505: 1130 bits clocked at 4 × the
//! subcarrier, one TV line), moved one stage per clock phase.

use super::{desc, Blk, Kernel, Simple};
use crate::dsp::Rng;
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use std::f64::consts::PI;

/// Stage counts offered.
const STAGES: [usize; 5] = [256, 512, 1024, 2048, 4096];
/// Packets the line can hold (the most stages ÷ 2): one buffer, its read tap
/// moved when the stages change (as a tapped BBD, the MN3011).
const MAXP: usize = 2048;
/// States below this are zeroed at each clock (no subnormal floats after a
/// silence).
const TINY: f64 = 1e-200;
/// The input stage: an even-order term (0.5 % THD at 0.78 V rms, the
/// MN3007's) and the swing it clips at (V).
const K2: f64 = 0.009;
const SWING: f64 = 3.0;
/// Parameter order.
const ST: usize = 0;
const CLK: usize = 1;
const CTI: usize = 2;
const FEED: usize = 3;
const NOISE: usize = 4;
const FB: usize = 5;
const MIX: usize = 6;

/// A 2nd-order section in f64 (the filters follow the clock knob down to
/// 1 kHz: f32 coefficients fail there, a pole rounding onto z = 1).
#[derive(Clone, Copy, Default)]
struct Bq {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Bq {
    /// RBJ low-pass, the state kept.
    fn design(&mut self, f: f64, q: f64, fs: f64) {
        let w = 2.0 * PI * f / fs;
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q);
        let a0 = 1.0 + al;
        (self.b0, self.b1, self.b2) = ((1.0 - c) / 2.0 / a0, (1.0 - c) / a0, (1.0 - c) / 2.0 / a0);
        (self.a1, self.a2) = (-2.0 * c / a0, (1.0 - al) / a0);
    }
    #[inline(always)]
    fn tick(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
    fn flush(&mut self) {
        if self.z1.abs() < TINY {
            self.z1 = 0.0;
        }
        if self.z2.abs() < TINY {
            self.z2 = 0.0;
        }
    }
}

/// sin(2π·u) for u in [0, 1) by its odd series on ±π/2 (within 2·10⁻⁴: the
/// feedthrough is a small tone, a libm sine per sample cost a third of the
/// module).
#[inline(always)]
fn sin_cycles(u: f64) -> f64 {
    // sin(2πu) = −sin(2π(u − ½)); fold 2π(u − ½) ∈ [−π, π) onto [−π/2, π/2]
    let x = 2.0 * PI * (u - 0.5);
    let x = if x > 0.5 * PI { PI - x } else if x < -0.5 * PI { -PI - x } else { x };
    let x2 = x * x;
    -(x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0))))
}

/// The knobs worked out (once per block; per sample when modulated).
#[derive(Clone, Copy)]
struct Kn {
    len: usize,
    inc: f64,
    feed: f64,
    noise: f64,
    fb: f64,
    mix: f64,
    /// Charge-transfer loss: one-poles in series and each one's weight.
    m: usize,
    alpha: f64,
}

/// The delay line: N stages under a two-phase clock hold N / 2 packets, so
/// the delay is N / (2 · clock). The input is band-limited (the anti-alias
/// filter: fixed, at 0.35 of the clock the knob sets — modulating the clock
/// moves the delay, not the filters: lowered, it aliases, as a real line)
/// and sampled at each clock edge — between samples, the input interpolated
/// there; at each transfer every packet leaves a fraction ε of its charge
/// behind (charge-transfer inefficiency: N transfers make
/// exp(−Nε(1 − z⁻¹)), here M one-poles in series of mean Nε / M, a compact
/// smear rather than a long tail); noise joins each packet (growing with the
/// stages: √((2200 + N) / 3200), from the V3207 / V3205 datasheets); the
/// output is held between clocks — the step at the edge averaged into its
/// sample — with the clock's feedthrough (its fundamental, below half the
/// rate), then reconstructed (the same low-pass). Feedback makes echoes.
#[derive(Clone)]
struct Bbd {
    fs: f64,
    buf: Vec<f64>,
    w: usize,
    /// Clock phase (cycles), its step for the clock `ckey`.
    ph: f64,
    inc: f64,
    ckey: u32,
    /// The anti-aliased input's last sample, the held output, the charge
    /// losses' one-poles, the reconstructed output (feedback).
    prev: f64,
    held: f64,
    smear: [f64; 16],
    wet: f64,
    /// Anti-alias / reconstruction filters and the clock knob they are for.
    aa: [Bq; 2],
    rc: [Bq; 2],
    fkey: u32,
    rng: Rng,
}

impl Bbd {
    fn new(fs: f64) -> Self {
        Bbd { fs, buf: vec![0.0; MAXP], w: 0, ph: 0.0, inc: 0.0, ckey: u32::MAX, prev: 0.0, held: 0.0, smear: [0.0; 16], wet: 0.0, aa: [Bq::default(); 2], rc: [Bq::default(); 2], fkey: u32::MAX, rng: Rng(0x9E37_79B9_7F4A_7C15) }
    }
    /// A new line at rate `fs`, keeping this one's noise generator.
    fn renew(&mut self, fs: f64) {
        let rng = Rng(self.rng.0);
        *self = Bbd::new(fs);
        self.rng = rng;
    }
    /// The filters for the clock knob (unmodulated), 4th-order Butterworth
    /// at 0.35 of it.
    fn set_filters(&mut self, clock: f32) {
        if clock.to_bits() == self.fkey {
            return;
        }
        self.fkey = clock.to_bits();
        let f = (0.35 * (clock as f64).clamp(1e3, 0.99 * self.fs)).min(0.45 * self.fs);
        for (k, q) in [0.541f64, 1.307].into_iter().enumerate() {
            self.aa[k].design(f, q, self.fs);
            self.rc[k].design(f, q, self.fs);
        }
    }
    #[inline(always)]
    fn knobs(&mut self, p: &[f32]) -> Kn {
        if p[CLK].to_bits() != self.ckey {
            self.ckey = p[CLK].to_bits();
            self.inc = (p[CLK] as f64).clamp(1e3, 0.99 * self.fs) / self.fs;
        }
        let n = STAGES[(p[ST].round().max(0.0) as usize).min(STAGES.len() - 1)];
        let ne = n as f64 * (p[CTI] as f64).max(0.0);
        let m = ((4.0 * ne).ceil() as usize).clamp(1, 16);
        let clock = self.inc * self.fs;
        Kn {
            len: n / 2,
            inc: self.inc,
            feed: if clock < 0.45 * self.fs { p[FEED] as f64 } else { 0.0 },
            noise: p[NOISE] as f64 * ((2200.0 + n as f64) / 3200.0).sqrt(),
            fb: p[FB] as f64,
            mix: p[MIX] as f64,
            m,
            alpha: 1.0 / (1.0 + ne / m as f64),
        }
    }
    /// One system sample.
    #[inline(always)]
    fn step(&mut self, x: f32, k: &Kn) -> f32 {
        let x = x as f64;
        let mut a = x + k.fb * self.wet;
        for b in &mut self.aa {
            a = b.tick(a);
        }
        self.ph += k.inc;
        let y_box = if self.ph >= 1.0 {
            // a clock edge, d samples ago (inc < 1: one at most)
            self.ph -= 1.0;
            let d = self.ph / k.inc;
            let edge = a - d * (a - self.prev);
            let out = self.buf[(self.w + MAXP - k.len) & (MAXP - 1)];
            let g = if k.noise != 0.0 {
                self.rng.gauss() as f64
            } else {
                // (the generator moves on all the same: the noise after it unchanged)
                for _ in 0..4 {
                    self.rng.next_u64();
                }
                0.0
            };
            self.buf[self.w] = (edge + K2 * edge * edge).clamp(-SWING, SWING) + k.noise * g;
            self.w = (self.w + 1) & (MAXP - 1);
            let mut v = out;
            for s in &mut self.smear[..k.m] {
                *s += k.alpha * (v - *s);
                if s.abs() < TINY {
                    *s = 0.0;
                }
                v = *s;
            }
            // the sample interval: the old value until the edge, the new after
            let y = self.held * (1.0 - d) + v * d;
            self.held = v;
            for b in self.aa.iter_mut().chain(self.rc.iter_mut()) {
                b.flush();
            }
            if self.wet.abs() < TINY {
                self.wet = 0.0;
            }
            y
        } else {
            self.held
        };
        self.prev = a;
        let mut y = if k.feed != 0.0 { y_box + k.feed * sin_cycles(self.ph) } else { y_box };
        for b in &mut self.rc {
            y = b.tick(y);
        }
        self.wet = y;
        (x + k.mix * (y - x)) as f32
    }
}

impl Kernel for Bbd {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, p: &ParamSet) {
        // a new rate, or a non-finite input sample went through: start again
        if self.fs != std.fs || !(self.wet.is_finite() && self.held.is_finite() && self.prev.is_finite()) {
            self.renew(std.fs);
        }
        self.set_filters(p.0[CLK].value);
    }
    fn reset(&mut self, std: &Standard) {
        self.renew(std.fs);
    }
    fn set_salt(&mut self, salt: u64) {
        self.rng = Rng(crate::dsp::salted(0x9E37_79B9_7F4A_7C15, salt));
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let k = self.knobs(&t.p);
        t.outs[0] = self.step(t.ins[0], &k);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let k = self.knobs(p);
        let n = i[0].len();
        let x = &i[0][..n];
        let o0 = &mut o[0][..n];
        for j in 0..n {
            o0[j] = self.step(x[j], &k);
        }
    }
}

pub fn ccd() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "ccd",
            Category::Time,
            "CCD / bucket-brigade delay line: a clocked analog delay. N stages under a two-phase clock hold N / 2 charge packets: the delay is N ÷ (2 × Clock) — 512 stages at 4 MHz: 64 µs, one 625-line TV line (a 1H line, as the Sony CXL5505 CCD's); 1024 stages (the MN3007, clocked at 10–100 kHz): 5–51 ms; 4096 (the MN3005): 20–205 ms. The input is band-limited to 0.35 of the clock knob's frequency (the anti-alias filter, fixed: a clock modulated lower aliases, as a real line) and sampled at each clock edge; every transfer leaves a little charge behind (CTI: the N transfers smear the signal); noise joins the packets (more with more stages); the input stage distorts a little (even order) and clips at ±3 V; the output carries the clock's feedthrough and is reconstructed by the same low-pass. A modulated clock moves the delay (wobble, chorus, flanging); Feedback makes echoes; Mix: dry to delayed.",
            &[port("in", "In")],
            &[port("out", "Out")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::choice("stages", "Stages", &["256", "512", "1024 (MN3007)", "2048", "4096 (MN3005)"], 1),
            Param::log("clock", "Clock", 1e3, 17.7e6, 4e6, "Hz"),
            Param::log("cti", "CTI", 1e-6, 1e-2, 1e-4, ""),
            Param::float("feed", "Feedthrough", 0.0, 0.2, 0.01, "V"),
            Param::float("noise", "Noise", 0.0, 0.1, 0.002, "V"),
            Param::float("fb", "Feedback", -0.95, 0.95, 0.0, ""),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
        ]),
        Bbd::new(13.5e6),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::standard::System;

    /// A line at the standard's rate with these stages / clock / CTI (no feedthrough, noise,
    /// feedback; all wet).
    fn line(std: &Standard, clock: f32, st: f32, cti: f32) -> (Bbd, [f32; 7]) {
        let mut b = Bbd::new(std.fs);
        b.set_filters(clock);
        (b, [st, clock, cti, 0.0, 0.0, 0.0, 1.0])
    }

    /// The feedthrough's sine within 2·10⁻⁴ of libm's.
    #[test]
    fn fast_sine() {
        for k in 0..10_000 {
            let u = k as f64 / 10_000.0;
            assert!((sin_cycles(u) - (2.0 * PI * u).sin()).abs() < 2e-4, "u {u}");
        }
    }

    /// The half-way time (samples, interpolated) of a 0 → 1 V step through the line.
    fn half(std: &Standard, clock: f32, st: f32) -> f64 {
        let (mut b, p) = line(std, clock, st, 1e-6);
        let mut prev = 0.0f32;
        for j in 0..(3e-3 * std.fs) as usize {
            let k = b.knobs(&p);
            let y = b.step(1.0, &k);
            if y >= 0.5 {
                return j as f64 - 1.0 + ((0.5 - prev) / (y - prev)) as f64;
            }
            prev = y;
        }
        panic!("the step never came out");
    }

    /// 2048 stages are 512 clocks later than 1024 (1 MHz: 512 µs) to within a sample, at both
    /// rates; a 1 kHz clock passes DC (0.3 V, the input stage's even-order term added); the
    /// block path gives the sample path's values with the clock modulated, noise and feedback
    /// on; after a silence the line's states are zeros, not subnormal floats.
    #[test]
    fn delay_and_paths() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let d = half(&std, 1e6, 3.0) - half(&std, 1e6, 2.0);
            let want = 512e-6 * std.fs;
            assert!((d - want).abs() < 1.0, "{sys:?}: 1024 more stages {d:.2} samples, wanted {want:.2}");
            let (mut b, p) = line(&std, 1e3, 0.0, 1e-4);
            let mut y = 0.0;
            for _ in 0..(0.4 * std.fs) as usize {
                let k = b.knobs(&p);
                y = b.step(0.3, &k);
            }
            let want = 0.3 + K2 * 0.09;
            assert!((y as f64 - want).abs() < 2e-3, "{sys:?}: DC at 1 kHz came out {y}, wanted {want}");
        }
        let std = Standard::new(System::PalBG);
        let r = Raster::new(&std);
        let n = 50_000;
        let x: Vec<f32> = (0..n).map(|k| (k as f32 * 0.0123).sin() * 0.5).collect();
        let base = [1.0f32, 2e6, 1e-4, 0.01, 0.01, 0.3, 0.8];
        let (mut a, mut s) = (Bbd::new(std.fs), Bbd::new(std.fs));
        a.set_filters(2e6);
        s.set_filters(2e6);
        let mut yb = vec![0.0f32; 100];
        for blk in 0..n / 100 {
            // the clock stepped per block (held modulation)
            let mut p = base;
            p[CLK] = 2e6 * (1.0 + 0.3 * (blk as f32 * 0.1).sin());
            let b = Blk::new(&r, 0, 0);
            a.block(&b, &[true], &[&x[blk * 100..blk * 100 + 100]], &p, &mut [&mut yb]);
            for j in 0..100 {
                let mut t = Tick::default();
                t.ins[0] = x[blk * 100 + j];
                t.p[..7].copy_from_slice(&p);
                s.sample(&mut t, &r);
                assert_eq!(t.outs[0].to_bits(), yb[j].to_bits(), "sample {}", blk * 100 + j);
            }
        }
        // a silence: the states end at zero
        let mut q = base;
        q[NOISE] = 0.0;
        let k = a.knobs(&q);
        for _ in 0..(3.0 * std.fs) as usize {
            a.step(0.0, &k);
        }
        let st: Vec<f64> = a.aa.iter().chain(&a.rc).flat_map(|b| [b.z1, b.z2]).chain(a.smear).chain([a.held, a.wet]).collect();
        for v in st {
            assert!(v == 0.0 || v.abs() > 1e-300, "a subnormal state: {v:e}");
        }
    }
}
