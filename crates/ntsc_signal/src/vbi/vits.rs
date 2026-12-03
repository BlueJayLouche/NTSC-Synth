//! VITS / ITS test lines.
//!
//! 525-line: NTC-7 composite (lines 17, 280) and NTC-7 combination
//! (18, 281). 625-line: ITU-R BT.473 insertion test signals on lines 17, 18,
//! 330, 331 (chroma-bearing items omitted for SECAM).
//!
//! Every element is band-limited: bars/steps use raised-cosine edges with
//! T or 2T rise times, pulses are sin² (2T / 12.5T / 20T), subcarrier
//! packets have ~400 ns raised-cosine envelopes. Chroma is described as an
//! envelope on the U (sin) and V (cos) axes and modulated at render time
//! with the line's exact subcarrier phase.

use super::{nz_range, sample_times};
use ntsc_base::dsp::rc_step;
use ntsc_base::standard::{ColorSystem, Scan, Standard};
use std::f64::consts::PI;

const US: f64 = 1e-6;

pub struct VitsLine {
    pub line_no: usize,
    y: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
    yr: (usize, usize),
    cr: (usize, usize),
}

impl VitsLine {
    /// Add the test line to `line`; with `chroma` the chroma part goes there
    /// instead (S-Video: Y and C wires). `alt` = PAL V-switch (+1/-1), 1
    /// otherwise. Returns the chroma range.
    pub fn apply(&self, line: &mut [f32], chroma: Option<&mut [f32]>, ph0: f64, step: f64, alt: f32) -> (usize, usize) {
        let (a, b) = self.yr;
        for (d, s) in line[a..b].iter_mut().zip(&self.y[a..b]) {
            *d += *s;
        }
        let (a, b) = self.cr;
        if b <= a {
            return (a, a);
        }
        let line = match chroma {
            Some(c) => c,
            None => line,
        };
        // phasor recurrence for sin/cos(2π(ph0 + k·step))
        let p = 2.0 * PI * (ph0 + a as f64 * step);
        let (mut s, mut c) = p.sin_cos();
        let (rs, rc) = (2.0 * PI * step).sin_cos();
        for k in a..b {
            line[k] += self.u[k] * s as f32 + alt * self.v[k] * c as f32;
            let s2 = s * rc + c * rs;
            c = c * rc - s * rs;
            s = s2;
        }
        (a, b)
    }
}

struct Builder {
    t: Vec<f64>,
    y: Vec<f64>,
    u: Vec<f64>,
    v: Vec<f64>,
}

impl Builder {
    fn new(std: &Standard) -> Self {
        let n = std.spl;
        Builder { t: sample_times(std), y: vec![0.0; n], u: vec![0.0; n], v: vec![0.0; n] }
    }
    fn gate(t: f64, t0: f64, t1: f64, rise: f64) -> f64 {
        rc_step(t - t0, rise) - rc_step(t - t1, rise)
    }
    /// Luminance level `a` between t0 and t1 (50% points).
    fn level(&mut self, t0: f64, t1: f64, a: f64, rise: f64) {
        for (y, &t) in self.y.iter_mut().zip(&self.t) {
            *y += a * Self::gate(t, t0, t1, rise);
        }
    }
    fn sin2_env(t: f64, tc: f64, had: f64) -> f64 {
        let x = (t - tc) / had;
        if x.abs() < 1.0 {
            let c = (0.5 * PI * x).cos();
            c * c
        } else {
            0.0
        }
    }
    /// sin² pulse, half-amplitude duration `had`, peak `a`.
    fn sin2(&mut self, tc: f64, had: f64, a: f64) {
        for (y, &t) in self.y.iter_mut().zip(&self.t) {
            *y += a * Self::sin2_env(t, tc, had);
        }
    }
    /// Modulated (composite) sin² pulse: luma a/2·env + chroma a/2·env at `deg`.
    fn mod_pulse(&mut self, tc: f64, had: f64, a: f64, deg: f64) {
        let (sn, cs) = deg.to_radians().sin_cos();
        for k in 0..self.t.len() {
            let e = 0.5 * a * Self::sin2_env(self.t[k], tc, had);
            self.y[k] += e;
            self.u[k] += e * cs;
            self.v[k] += e * sn;
        }
    }
    /// Subcarrier of `pp` peak-to-peak at angle `deg` from +U.
    fn chroma(&mut self, t0: f64, t1: f64, pp: f64, deg: f64, rise: f64) {
        let (sn, cs) = deg.to_radians().sin_cos();
        for k in 0..self.t.len() {
            let e = 0.5 * pp * Self::gate(self.t[k], t0, t1, rise);
            self.u[k] += e * cs;
            self.v[k] += e * sn;
        }
    }
    /// Multiburst packet: sine of frequency f starting at zero phase at t0.
    fn packet(&mut self, t0: f64, t1: f64, f: f64, pp: f64, rise: f64) {
        for (y, &t) in self.y.iter_mut().zip(&self.t) {
            let g = Self::gate(t, t0, t1, rise);
            if g != 0.0 {
                *y += 0.5 * pp * g * (2.0 * PI * f * (t - t0)).sin();
            }
        }
    }
    fn finish(self, line_no: usize) -> VitsLine {
        let y: Vec<f32> = self.y.iter().map(|&x| x as f32).collect();
        let u: Vec<f32> = self.u.iter().map(|&x| x as f32).collect();
        let v: Vec<f32> = self.v.iter().map(|&x| x as f32).collect();
        let yr = nz_range(&y);
        let (mut a, mut e) = (usize::MAX, 0);
        for (x0, x1) in [nz_range(&u), nz_range(&v)] {
            if x1 > x0 {
                a = a.min(x0);
                e = e.max(x1);
            }
        }
        let cr = if e > 0 { (a, e) } else { (0, 0) };
        VitsLine { line_no, y, u, v, yr, cr }
    }
}

pub fn build(std: &Standard) -> Vec<VitsLine> {
    match std.scan {
        Scan::L525 => {
            let mut out = Vec::new();
            for &(l, comp) in &[(17usize, true), (280, true), (18, false), (281, false)] {
                let mut b = Builder::new(std);
                if comp {
                    ntc7_composite(&mut b, std);
                } else {
                    ntc7_combination(&mut b, std);
                }
                out.push(b.finish(l));
            }
            out
        }
        Scan::L625 => {
            let chroma = std.color != ColorSystem::Secam;
            let mut out = Vec::new();
            for &l in &[17usize, 18, 330, 331] {
                let mut b = Builder::new(std);
                match l {
                    17 => its17(&mut b, std, chroma),
                    18 => its18(&mut b, std),
                    330 => its330(&mut b, std, chroma),
                    _ => {
                        if !chroma {
                            continue;
                        }
                        its331(&mut b, std)
                    }
                }
                out.push(b.finish(l));
            }
            out
        }
    }
}

/// VIR, vertical interval reference (NTSC lines 19 and 282; FCC 73.699
/// fig. 16 / SMPTE): chrominance reference 12–36 µs (40 IRE p-p subcarrier
/// at burst phase on a 70 IRE pedestal), luminance reference 50 IRE
/// 36–48 µs, black reference 7.5 IRE 48–60 µs. Receivers with VIR control
/// (GE, 1977) steer hue and colour so the chroma reference decodes as the
/// burst. None outside NTSC.
pub fn build_vir(std: &Standard) -> Vec<VitsLine> {
    if std.scan != Scan::L525 || std.color != ColorSystem::Ntsc {
        return Vec::new();
    }
    let ire = std.v_white as f64 / 100.0;
    let t = 125e-9;
    [19usize, 282]
        .iter()
        .map(|&l| {
            let mut b = Builder::new(std);
            b.level(12.0 * US, 36.0 * US, 70.0 * ire, 2.0 * t);
            b.chroma(12.0 * US, 36.0 * US, 40.0 * ire, 180.0, 400e-9);
            b.level(36.0 * US, 48.0 * US, 50.0 * ire, 2.0 * t);
            b.level(48.0 * US, 60.0 * US, 7.5 * ire, 2.0 * t);
            b.finish(l)
        })
        .collect()
}

/// NTC-7 composite: 100 IRE bar (12–30 µs), 2T pulse (34 µs), 12.5T
/// modulated pulse (37 µs), 5-riser staircase 0–90 IRE (42–60 µs) carrying
/// 40 IRE p-p subcarrier at burst phase (180°).
fn ntc7_composite(b: &mut Builder, std: &Standard) {
    let ire = std.v_white as f64 / 100.0;
    let t = 125e-9; // T for a 4 MHz system
    b.level(12.0 * US, 30.0 * US, 100.0 * ire, t);
    b.sin2(34.0 * US, 2.0 * t, 100.0 * ire);
    b.mod_pulse(37.0 * US, 12.5 * t, 100.0 * ire, 180.0);
    for i in 1..=5 {
        b.level((42.0 + 3.0 * i as f64) * US, 60.0 * US, 18.0 * ire, 2.0 * t);
    }
    b.chroma(42.0 * US, 60.0 * US, 40.0 * ire, 180.0, 400e-9);
}

/// NTC-7 combination: white flag (12–16 µs), multiburst 0.5–4.2 MHz 50 IRE
/// p-p on a 50 IRE pedestal, 3-level modulated pedestal (20/40/80 IRE p-p
/// at 90°) on 50 IRE.
fn ntc7_combination(b: &mut Builder, std: &Standard) {
    let ire = std.v_white as f64 / 100.0;
    let t = 125e-9;
    b.level(12.0 * US, 16.0 * US, 100.0 * ire, t);
    b.level(17.5 * US, 42.0 * US, 50.0 * ire, 2.0 * t);
    let packets = [(0.5e6, 4.0), (1.0e6, 3.0), (2.0e6, 3.0), (3.0e6, 3.0), (3.579545e6, 3.0), (4.2e6, 3.0)];
    let mut t0 = 18.5;
    for &(f, len) in &packets {
        b.packet(t0 * US, (t0 + len) * US, f, 50.0 * ire, 150e-9);
        t0 += len + 0.75;
    }
    b.level(44.0 * US, 60.0 * US, 50.0 * ire, 2.0 * t);
    b.chroma(46.0 * US, 50.0 * US, 20.0 * ire, 90.0, 400e-9);
    b.chroma(50.0 * US, 54.0 * US, 40.0 * ire, 90.0, 400e-9);
    b.chroma(54.0 * US, 58.0 * US, 80.0 * ire, 90.0, 400e-9);
}

const MV: f64 = 1e-3;

/// 625-line luminance staircase: 5 risers of 140 mV (40..56 µs), back to
/// blanking at 62 µs.
fn staircase_625(b: &mut Builder, std: &Standard) {
    let s = std.v_white as f64 / 5.0;
    for i in 0..5 {
        b.level((40.0 + 4.0 * i as f64) * US, 62.0 * US, s, 200e-9);
    }
}

/// BT.473 line 17: B2 white bar, B1 2T pulse, F 20T composite pulse, D1
/// 5-step staircase.
fn its17(b: &mut Builder, std: &Standard, chroma: bool) {
    let w = std.v_white as f64;
    let t = 100e-9; // T for a 5 MHz system
    b.level(12.0 * US, 22.0 * US, w, 2.0 * t);
    b.sin2(26.0 * US, 2.0 * t, w);
    if chroma {
        b.mod_pulse(30.0 * US, 20.0 * t, w, 0.0);
    }
    staircase_625(b, std);
}

/// BT.473 line 18: C2 reference levels (80 % / 20 %) and C1 multiburst
/// 0.5/1/2/4/4.8/5.8 MHz, 420 mV p-p around 350 mV.
fn its18(b: &mut Builder, std: &Standard) {
    let w = std.v_white as f64;
    b.level(12.0 * US, 14.0 * US, 0.8 * w, 200e-9);
    b.level(14.0 * US, 16.0 * US, 0.2 * w, 200e-9);
    b.level(17.0 * US, 61.0 * US, 0.5 * w, 200e-9);
    let f = [0.5e6, 1.0e6, 2.0e6, 4.0e6, 4.8e6, 5.8e6];
    for (i, &fr) in f.iter().enumerate() {
        let t0 = 18.0 + 7.2 * i as f64;
        b.packet(t0 * US, (t0 + 6.0) * US, fr, 0.6 * w, 120e-9);
    }
}

/// BT.473 line 330: B2 bar, B1 2T pulse, D2 staircase with 280 mV p-p
/// subcarrier at 60° (omitted for SECAM).
fn its330(b: &mut Builder, std: &Standard, chroma: bool) {
    let w = std.v_white as f64;
    b.level(12.0 * US, 22.0 * US, w, 200e-9);
    b.sin2(26.0 * US, 200e-9, w);
    staircase_625(b, std);
    if chroma {
        b.chroma(34.0 * US, 62.0 * US, 280.0 * MV * w / 0.7, 60.0, 400e-9);
    }
}

/// BT.473 line 331: G2 three-level chrominance bar (140/420/700 mV p-p) and
/// E chrominance reference (420 mV p-p), all at 60° on a 350 mV pedestal.
fn its331(b: &mut Builder, std: &Standard) {
    let w = std.v_white as f64;
    let k = w / 0.7;
    b.level(12.0 * US, 60.0 * US, 0.5 * w, 200e-9);
    b.chroma(14.0 * US, 22.0 * US, 140.0 * MV * k, 60.0, 400e-9);
    b.chroma(22.0 * US, 30.0 * US, 420.0 * MV * k, 60.0, 400e-9);
    b.chroma(30.0 * US, 38.0 * US, 700.0 * MV * k, 60.0, 400e-9);
    b.chroma(42.0 * US, 58.0 * US, 420.0 * MV * k, 60.0, 400e-9);
}
