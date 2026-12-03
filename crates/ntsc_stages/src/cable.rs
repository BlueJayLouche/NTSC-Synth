//! Baseband composite distribution impairments: everything that happens to
//! the 1 Vpp composite signal between a video output and a video input.
//!
//! * `AcCoupling`  — series coupling capacitor (first-order high-pass) and an
//!   optional slow back-porch servo clamp (second-order loop -> bounce).
//! * `Coax`        — a coax run (v0.8.135): its manufacturer's attenuation table through the
//!   transmission-line equations, minimum-phase response, travel time to a fraction of a
//!   sample, the ends' match (source back-matched — studio or consumer return loss — or
//!   low-impedance; load terminated, open or doubled: level and echoes), a cable equaliser set
//!   in metres, ground-loop hum through the shield; sample by sample in a feedback loop.
//! * `Hum`         — mains hum / ground loop: additive hum plus hum
//!   modulating the gain of an amplifier, phase from absolute time.
//! * `GroupDelay`  — chroma/luma delay inequality and group-delay distortion
//!   of an all-pass (bridged-T) section cascade.
//! * `Nonlinear`   — amplifier transfer non-linearity: differential gain,
//!   differential phase, white clip, sync crush, black crush.

use ntsc_base::dsp;
use ntsc_base::stage::{Block, Ctx, Param, ParamSet, Stage};
use ntsc_base::standard::{ColorSystem, Pulse, Scan, Standard};
use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

type C64 = Complex<f64>;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Decimation factor for slow side-chains: must divide the frame length so
/// decimated blocks stay aligned across frames.
fn decim_for(len: usize) -> usize {
    for d in [10, 8, 5, 4, 2] {
        if len.is_multiple_of(d) {
            return d;
        }
    }
    1
}

/// (v0.8.135) How late the frame's H syncs are against the line grid (samples; 0 when too few
/// are found): the median over every 4th normal line of its leading edge's half-amplitude
/// crossing (between the front porch just before it and the sync tip), less `lead`. A clamp
/// or a gate keyed from a sync separator follows the signal as it comes (a long cable's
/// travel puts it microseconds late: v0.8.135's coax delays the picture by its travel time).
fn sync_shift(std: &Standard, x: &[f32]) -> isize {
    let spl = std.spl;
    let sw = ((std.hsync_w * std.fs).round() as usize).max(4);
    let win = (std.lead + HMAX + sw + 8).min(spl);
    let mut v: Vec<isize> = Vec::new();
    for (l, li) in std.line_table(0).iter().enumerate().step_by(4) {
        if li.first != Pulse::HSync || li.second != Pulse::None {
            continue;
        }
        let Some(seg) = x.get(l * spl..l * spl + win) else { break };
        let (im, mn) = seg.iter().enumerate().fold((0, f32::MAX), |(bi, bv), (i, &s)| if s < bv { (i, s) } else { (bi, bv) });
        // the tip's start, the front porch before the edge
        let mut p1 = im;
        while p1 > 0 && seg[p1 - 1] < mn + 0.02 {
            p1 -= 1;
        }
        if p1 < 20 {
            continue;
        }
        let mut pre = seg[p1 - 20..p1 - 8].to_vec();
        let k = pre.len() / 2;
        let pre = *pre.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1;
        if pre - mn < 0.05 {
            continue;
        }
        let thr = 0.5 * (pre + mn);
        if let Some(i) = (p1 - 12..p1).rev().find(|&i| seg[i] >= thr && seg[i + 1] < thr) {
            let pos = i as f32 + (seg[i] - thr) / (seg[i] - seg[i + 1]);
            v.push((pos - std.lead as f32).round() as isize);
        }
    }
    if v.len() < 8 {
        return 0;
    }
    let k = v.len() / 2;
    *v.select_nth_unstable(k).1
}

/// Register-blocked FIR, same contract as `dsp::fir`
/// (out[i] = Σ h[j]·x[i+j]): accumulators stay in registers over all taps,
/// so each tap costs one load + one FMA per output lane (no store traffic).
fn bfir(x: &[f32], h: &[f32], out: &mut [f32]) {
    const TB: usize = 32;
    let n = out.len();
    debug_assert!(x.len() + 1 >= n + h.len());
    let mut i = 0;
    while i + TB <= n {
        let mut acc = [0.0f32; TB];
        for (j, &hj) in h.iter().enumerate() {
            let xs: &[f32; TB] = x[i + j..i + j + TB].try_into().unwrap();
            for k in 0..TB {
                acc[k] += hj * xs[k];
            }
        }
        out[i..i + TB].copy_from_slice(&acc);
        i += TB;
    }
    for (ii, o) in out.iter_mut().enumerate().skip(i) {
        *o = h.iter().zip(&x[ii..]).map(|(a, b)| a * b).sum();
    }
}

/// Parallel `bfir`.
fn par_bfir(x: &[f32], h: &[f32], out: &mut [f32]) {
    use rayon::prelude::*;
    const C: usize = 32 * 1024;
    if out.len() < 2 * C {
        return bfir(x, h, out);
    }
    let t = h.len() - 1;
    out.par_chunks_mut(C).enumerate().for_each(|(c, o)| {
        let a = c * C;
        bfir(&x[a..a + o.len() + t], h, o);
    });
}

/// Maximum FIR length supported by `HistFir`.
const HMAX: usize = 256;

/// Causal streaming FIR (y[n] = Σ h[j] x[n-j]) with a fixed-size input
/// history, so the kernel may change length between blocks without
/// breaking stream continuity.
struct HistFir {
    h_rev: Vec<f32>,
    hist: Vec<f32>,
    ext: Vec<f32>,
}

impl HistFir {
    fn new() -> Self {
        HistFir { h_rev: vec![1.0], hist: vec![0.0; HMAX], ext: Vec::new() }
    }
    fn set(&mut self, h: &[f32]) {
        assert!(!h.is_empty() && h.len() <= HMAX + 1);
        self.h_rev = h.iter().rev().copied().collect();
    }
    fn clear(&mut self) {
        self.hist.fill(0.0);
    }
    /// Load the block into the extended buffer [history | x].
    fn load(&mut self, x: &[f32]) {
        self.ext.clear();
        self.ext.extend_from_slice(&self.hist);
        self.ext.extend_from_slice(x);
    }
    fn save(&mut self) {
        let n = self.ext.len();
        self.hist.copy_from_slice(&self.ext[n - HMAX..]);
    }
    /// Filter `x` in place.
    fn process(&mut self, x: &mut [f32]) {
        self.load(x);
        let t = self.h_rev.len();
        if t == 1 {
            let g = self.h_rev[0];
            x.iter_mut().for_each(|v| *v *= g);
        } else {
            par_bfir(&self.ext[HMAX + 1 - t..], &self.h_rev, x);
        }
        self.save();
    }
    /// Pure integer delay of `d` samples (d <= HMAX), in place.
    fn delay(&mut self, x: &mut [f32], d: usize) {
        self.load(x);
        x.copy_from_slice(&self.ext[HMAX - d..HMAX - d + x.len()]);
        self.save();
    }
}

/// Topology-preserving state-variable low-pass (f64, robust at very low
/// f/fs). Returns the low-pass output.
#[derive(Clone, Copy, Default)]
struct Svf {
    g: f64,
    k: f64,
    s1: f64,
    s2: f64,
}

impl Svf {
    fn set(&mut self, f: f64, q: f64, fs: f64) {
        self.g = (PI * f / fs).tan();
        self.k = 1.0 / q;
    }
    #[inline]
    fn lp(&mut self, x: f64) -> f64 {
        let (g, k) = (self.g, self.k);
        let hp = (x - (k + g) * self.s1 - self.s2) / (1.0 + g * (k + g));
        let bp = g * hp + self.s1;
        let lp = g * bp + self.s2;
        self.s1 = g * hp + bp;
        self.s2 = g * bp + lp;
        lp
    }
}

// ---------------------------------------------------------------------------
// 1. AC coupling
// ---------------------------------------------------------------------------

/// Series coupling capacitor into the 75 Ω termination: a first-order RC
/// high-pass. The capacitor voltage is the low-passed input, so the output
/// is `x - LP(x)`. Low cut-offs give field-rate tilt and an APL-dependent
/// DC shift (the long-term mean of the composite is forced to 0 V, so a
/// bright picture pushes blanking and sync down); higher cut-offs give
/// line-rate tilt (streaking after bright objects).
///
/// Optional "bounce": a slow back-porch servo clamp downstream (as in a
/// distribution amp / monitor) that pulls blanking back to 0 V through a
/// second-order, under-damped loop, so a scene change makes the picture
/// level overshoot and ring at a few Hz.
///
/// The capacitor charge is slow (cut-off ≤ 2 kHz), so it is computed on
/// D-sample block means in f64 and linearly interpolated back; the servo
/// runs once per line (interpolated across the line).
pub struct AcCoupling {
    p: ParamSet,
    /// (v0.8.135) its standard (the servo finds the signal's syncs)
    std: Standard,
    fs: f64,
    fh: f64,
    spl: usize,
    /// Capacitor (low-pass) state in volts, f64 for tiny fc/fs.
    s: f64,
    lp_prev: f32,
    init: bool,
    means: Vec<f32>,
    /// Lines whose back porch is a valid clamp reference (normal H sync).
    gate: Vec<bool>,
    bp_a: usize,
    bp_b: usize,
    servo: Svf,
    servo_init: bool,
    d_hold: f64,
    c_prev: f32,
}

impl AcCoupling {
    pub fn new(std: &Standard) -> Self {
        let mut s = AcCoupling {
            p: ParamSet::new(vec![
                Param::log("cutoff", "Coupling cut-off (RC)", 0.1, 2000.0, 4.8, "Hz"),
                Param::toggle("bounce", "Slow servo clamp (bounce)", false).in_group("Servo clamp"),
                Param::log("bounce_hz", "Servo loop natural freq.", 0.3, 20.0, 2.0, "Hz").in_group("Servo clamp"),
                Param::float("bounce_damp", "Servo damping ζ", 0.05, 1.0, 0.2, "").in_group("Servo clamp"),
            ]),
            std: std.clone(),
            fs: std.fs,
            fh: std.fh,
            spl: std.spl,
            s: 0.0,
            lp_prev: 0.0,
            init: false,
            means: Vec::new(),
            gate: Vec::new(),
            bp_a: 0,
            bp_b: 0,
            servo: Svf::default(),
            servo_init: false,
            d_hold: 0.0,
            c_prev: 0.0,
        };
        s.reset(std);
        s
    }
}

impl Stage for AcCoupling {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.fs = std.fs;
        self.fh = std.fh;
        self.spl = std.spl;
        self.init = false;
        self.servo_init = false;
        self.c_prev = 0.0;
        self.gate = std.line_table(0).iter().map(|li| li.first == Pulse::HSync && li.second == Pulse::None).collect();
        // Back-porch window: after the burst (or SECAM rest-carrier start) to
        // just before active video.
        let burst_end = std.burst_start + std.burst_cycles / std.fsc.max(1.0);
        let ta = if std.color == ColorSystem::Secam { std.hsync_w + 0.6e-6 } else { burst_end + 0.4e-6 };
        let tb = std.active_start - 0.3e-6;
        self.bp_a = std.lead + (ta * std.fs).round() as usize;
        self.bp_b = (std.lead + (tb * std.fs).round() as usize).max(self.bp_a + 4);
    }
    fn process(&mut self, _ctx: &Ctx, b: &mut Block) {
        let x = &mut b.video;
        let len = x.len();
        // (v0.8.135) where the signal's syncs are (the servo's window follows them)
        let sh = if self.p.on("bounce") { sync_shift(&self.std, x) } else { 0 };
        let d = decim_for(len);
        let nb = len / d;
        let inv_d = 1.0 / d as f32;
        self.means.clear();
        self.means.extend(x.chunks_exact(d).map(|c| c.iter().sum::<f32>() * inv_d));
        if !self.init {
            // Capacitor charged to the long-term mean (stream has been running).
            self.s = self.means.iter().map(|&v| v as f64).sum::<f64>() / nb as f64;
            self.lp_prev = self.s as f32;
            self.init = true;
        }
        let fc = self.p.get("cutoff") as f64;
        let a = 1.0 - (-2.0 * PI * fc * d as f64 / self.fs).exp();
        let mut s = self.s;
        for m in self.means.iter_mut() {
            s += a * (*m as f64 - s);
            *m = s as f32;
        }
        self.s = s;
        let mut prev = self.lp_prev;
        for (c, &cur) in x.chunks_exact_mut(d).zip(&self.means) {
            let step = (cur - prev) * inv_d;
            let base = prev + 0.5 * step;
            for (i, v) in c.iter_mut().enumerate() {
                *v -= base + step * i as f32;
            }
            prev = cur;
        }
        self.lp_prev = prev;

        // Slow servo clamp: measures the back porch per line, closed loop
        // modelled as c = LP2(d) (natural freq ωn, damping ζ).
        if self.p.on("bounce") {
            let fnat = self.p.get("bounce_hz") as f64;
            let zeta = self.p.get("bounce_damp").max(0.01) as f64;
            self.servo.set(fnat, 1.0 / (2.0 * zeta), self.fh);
            let spl = self.spl;
            let (a0, a1) = (self.bp_a, self.bp_b.min(spl));
            let inv = 1.0 / (a1 - a0) as f32;
            // (v0.8.135) its back-porch window keyed from the signal's own syncs (a late
            // signal — a long cable's — moves it), read before the line is corrected
            let sh = sh.clamp(-(a0 as isize), (len - a1.min(len)) as isize);
            for l in 0..len / spl {
                if self.gate.get(l).copied().unwrap_or(false) {
                    let s0 = ((l * spl + a0) as isize + sh) as usize;
                    let m = x[s0..s0 + (a1 - a0)].iter().sum::<f32>() * inv;
                    self.d_hold = m as f64;
                    if !self.servo_init {
                        self.servo.s1 = 0.0;
                        self.servo.s2 = self.d_hold;
                        self.c_prev = self.d_hold as f32;
                        self.servo_init = true;
                    }
                }
                if !self.servo_init {
                    continue;
                }
                let c = self.servo.lp(self.d_hold) as f32;
                let step = (c - self.c_prev) / spl as f32;
                let c0 = self.c_prev;
                for (i, v) in x[l * spl..(l + 1) * spl].iter_mut().enumerate() {
                    *v -= c0 + step * i as f32;
                }
                self.c_prev = c;
            }
        } else {
            self.servo_init = false;
        }
    }
}

// ---------------------------------------------------------------------------
// 2. Coax cable
// ---------------------------------------------------------------------------

/// The speed of light (m/s): a cable carries its signals at its velocity factor of it.
pub const C_LIGHT: f64 = 299_792_458.0;
/// dB a neper (20 / ln 10).
const DB_NP: f64 = 8.685_889_638_065_037;

/// (v0.8.135) A coax type, from its manufacturer's sheet: the nominal attenuation table, the
/// conductors' DC resistance, the impedance and the velocity factor.
pub struct CableType {
    /// Attenuation points: (MHz, dB / 100 m), rising in frequency.
    pts: &'static [(f64, f64)],
    /// Loop DC resistance (centre + shield) and the shield's alone, Ω / 100 m.
    r_loop: f64,
    r_shield: f64,
    /// Characteristic impedance (Ω: its value at video frequencies and up).
    pub z0: f64,
    /// Velocity factor.
    pub vf: f64,
}

/// (v0.8.135) The cable types, in the settings' order (the physical patch cable's too): the
/// first four as before — their data now their sheets' —, two added.
pub const COAX_TYPES: &[&str] = &[
    "RG-59 precision video (copper, foam)",
    "RG-6 CATV (copper-clad steel, foam)",
    "RG-58 (50 Ω)",
    "RG-179 thin (copper-clad steel, PTFE)",
    "RG-59 CCTV (copper-clad steel, semi-foam)",
    "RG-6 precision video (copper, foam)",
];
/// (v0.8.135) Their names on the module's face (the same order).
pub const COAX_SHORT: &[&str] = &["RG-59 precision", "RG-6 CATV (steel core)", "RG-58 (50 Ω)", "RG-179 thin (steel core)", "RG-59 CCTV (steel core)", "RG-6 precision"];

/// The types' data (Belden's sheets: dB / 100 ft and Ω / 1000 ft converted).
pub const CABLES: [CableType; 6] = [
    // 1505A: 20 AWG solid bare copper, gas-injected foam PE (before v0.8.135 "RG-59": its loss
    // and resistance were these, its velocity a solid-PE cable's 0.66)
    CableType { pts: &[(1.0, 0.984), (5.0, 2.067), (10.0, 2.953)], r_loop: 4.53, r_shield: 1.25, z0: 75.0, vf: 0.82 },
    // 1189A(P): 18 AWG copper-covered steel, foam, quad shield — its sheet's nominal loss from
    // 1 MHz, 1.7 times a copper RG-6's there (the current still partly in the steel). (Before
    // v0.8.135's critics: 9116, whose sheet gives a maximum, and only from 5 MHz.)
    CableType { pts: &[(1.0, 1.312), (10.0, 2.297), (50.0, 5.249)], r_loop: 10.76, r_shield: 1.575, z0: 75.0, vf: 0.83 },
    // 8240 (RG-58/U): 20 AWG solid bare copper, solid PE
    CableType { pts: &[(1.0, 0.98), (10.0, 3.61)], r_loop: 4.43, r_shield: 1.35, z0: 50.0, vf: 0.66 },
    // 83264 (RG-179): 7 × 38 AWG silvered copper-clad steel, PTFE (before v0.8.135 "Cheap thin":
    // a third of this loss)
    CableType { pts: &[(1.0, 9.84), (10.0, 17.39)], r_loop: 78.9, r_shield: 2.79, z0: 75.0, vf: 0.70 },
    // 8241 (RG-59/U): 23 AWG copper-clad steel, semi-foam PE — its thin steel core's loss at
    // 1 MHz twice a copper centre's
    CableType { pts: &[(1.0, 1.97), (5.0, 2.95), (10.0, 3.61)], r_loop: 16.93, r_shield: 0.85, z0: 75.0, vf: 0.66 },
    // 1694A: 18 AWG solid bare copper, gas-injected foam HDPE
    CableType { pts: &[(1.0, 0.79), (3.58, 1.44), (5.0, 1.71), (10.0, 2.33)], r_loop: 3.02, r_shield: 0.92, z0: 75.0, vf: 0.82 },
];

impl CableType {
    /// The line's inductance and capacitance a metre (H, F): Z0 = √(L/C), v = 1/√(LC).
    fn lc(&self) -> (f64, f64) {
        let v = self.vf * C_LIGHT;
        (self.z0 / v, 1.0 / (self.z0 * v))
    }
    /// The loop's DC resistance a metre (Ω).
    fn r_dc(&self) -> f64 {
        self.r_loop / 100.0
    }
    /// The sheet's attenuation (dB / 100 m) from its first frequency up: log-log between its
    /// points, the last segment's slope beyond them.
    fn sheet_db(&self, f: f64) -> f64 {
        let fm = f / 1e6;
        let p = self.pts;
        if p.len() == 1 {
            return p[0].1 * (fm / p[0].0).sqrt();
        }
        let i = p.iter().position(|&(fp, _)| fp >= fm).unwrap_or(p.len() - 1).max(1);
        let ((fa, aa), (fb, ab)) = (p[i - 1], p[i]);
        aa * (fm / fa).powf((ab / aa).ln() / (fb / fa).ln())
    }
    /// The series resistance a metre (Ω, both conductors) at f: from the sheet's first
    /// frequency up, the one that makes the line's loss Re √((R + jωL)·jωC) the sheet's
    /// (exactly: R = 2αβ / ωC, β = √(α² + ω²LC)); under it the skin effect's √f joined in
    /// quadrature to the DC resistance (a copper-clad steel centre's raised loss at 1 MHz is
    /// in its sheet's point there).
    pub fn r_at(&self, f: f64) -> f64 {
        let (l, c) = self.lc();
        let from_sheet = |f: f64| {
            let a = self.sheet_db(f) / (100.0 * DB_NP);
            let w = 2.0 * PI * f;
            2.0 * a * (a * a + w * w * l * c).sqrt() / (w * c)
        };
        let f1 = self.pts[0].0 * 1e6;
        if f >= f1 {
            return from_sheet(f);
        }
        let (r1, rdc) = (from_sheet(f1), self.r_dc());
        rdc.hypot((r1 * r1 - rdc * rdc).max(0.0).sqrt() * (f / f1).sqrt())
    }
    /// The propagation constant γ (a metre) and the line's own impedance Zc at f > 0.
    fn gamma_zc(&self, f: f64) -> (C64, C64) {
        let (l, c) = self.lc();
        let w = 2.0 * PI * f;
        let (z, y) = (C64::new(self.r_at(f), w * l), C64::new(0.0, w * c));
        ((z * y).sqrt(), (z / y).sqrt())
    }
    /// The attenuation (dB / 100 m) at f: Re γ — the sheet's at its frequencies.
    pub fn alpha(&self, f: f64) -> f64 {
        if f <= 0.0 {
            return 0.0;
        }
        self.gamma_zc(f).0.re * 100.0 * DB_NP
    }
}

/// (v0.8.135) A run at one frequency by the transmission-line equations: ln |V_load / E| and
/// its phase (unwrapped: the travel's −βℓ in it), and the round trip's propagation
/// e^(−2γℓ) (its ln magnitude and phase).
#[derive(Clone, Copy)]
struct LineAt {
    ln: f64,
    ph: f64,
    rt_ph: f64,
}

/// V_load / E = Zc/(Zs + Zc) · (1 + Γl) · e^(−γℓ) / (1 − Γs·Γl·e^(−2γℓ)), the reflections
/// against the line's own Zc — far from its 75 Ω at low frequencies, where the run is an RC
/// line (before v0.8.135 the loss was a quadrature of the DC divider's and the sheet's); at DC
/// the divider Zl / (Zs + R·ℓ + Zl).
fn line_at(ct: &CableType, len: f64, zs: f64, zl: f64, f: f64) -> LineAt {
    if f <= 0.0 {
        return LineAt { ln: (zl / (zs + ct.r_dc() * len + zl)).ln(), ph: 0.0, rt_ph: 0.0 };
    }
    let (g, zc) = ct.gamma_zc(f);
    let gl = g * len;
    let (zs, zl) = (C64::new(zs, 0.0), C64::new(zl, 0.0));
    let a = zc / (zs + zc);
    let tl = zl * 2.0 / (zl + zc);
    let rt = (gl * -2.0).exp();
    let den = C64::new(1.0, 0.0) - (zs - zc) / (zs + zc) * ((zl - zc) / (zl + zc)) * rt;
    LineAt { ln: a.norm().ln() + tl.norm().ln() - gl.re - den.norm().ln(), ph: a.arg() + tl.arg() - gl.im - den.arg(), rt_ph: -2.0 * gl.im }
}

/// (v0.8.135) The loss (dB) of `len_m` of `ct` between a source of `zs` and a load of `zl` at
/// f, against the ends joined without it (the line equations: 100 m between 75 Ω ends at
/// video frequencies the sheet's figure).
pub fn run_loss(ct: &CableType, len_m: f64, zs: f64, zl: f64, f: f64) -> f64 {
    -(line_at(ct, len_m, zs, zl, f).ln - (zl / (zs + zl)).ln()) * DB_NP
}

/// (v0.8.135) The far end: terminated, left open (a monitor's loop-through without its 75 Ω
/// plug: ≈ 10 kΩ), or terminated twice (two monitors' 75 Ω).
pub const TERMS: &[&str] = &["75 Ω (terminated)", "Open (unterminated loop-through)", "Double (two 75 Ω loads)"];
/// (v0.8.135) The source's output: back-matched (75 Ω in series) — a studio one (its return loss
/// 35 dB: Grass Valley's distribution amplifiers' > 35 dB to 5.75 MHz) or a consumer one
/// (≈ 20 dB) —, or a low-impedance driver without one (≈ 10 Ω: 1 V at its pins).
pub const SOURCES: &[&str] = &["75 Ω studio (return loss 35 dB)", "75 Ω consumer (return loss 20 dB)", "10 Ω, not back-matched (a low-impedance driver)"];
/// The low-impedance driver's output (Ω).
pub const ZS_LOW: f64 = 10.0;
const Z_OPEN: f64 = 10_000.0;
/// The back-matched outputs' return loss (dB): studio, consumer.
const SRC_RL: [f64; 2] = [35.0, 20.0];

/// (v0.8.135) A run's ends with these settings and `split` cables on its source's output (a
/// physical patch cable's T-piece; 1 alone): (the source's impedance, its EMF for a signal of
/// 1 V into 75 Ω, the load's impedance).
/// * A back-matched output sits a little above 75 Ω (its return loss's Γ: the series resistor
///   with the driver's own output impedance), its EMF set for 1 V into 75 Ω (as it is
///   calibrated); a low-impedance driver gives 1 V at its pins.
/// * A T-piece leaves each cable the source in parallel with the others' 75 Ω: two cables get
///   two thirds of the level each.
pub fn coax_ends(p: &ParamSet, split: usize) -> (f64, f64, f64) {
    let (mut zs, mut e) = match p.idx("source") {
        2 => (ZS_LOW, 1.0),
        i => {
            let g = 10f64.powf(-SRC_RL[i.min(1)] / 20.0);
            let zs = 75.0 * (1.0 + g) / (1.0 - g);
            (zs, (zs + 75.0) / 75.0)
        }
    };
    if split > 1 {
        let zo = 75.0 / (split - 1) as f64;
        e *= zo / (zs + zo);
        zs = zs * zo / (zs + zo);
    }
    let zl = match p.idx("term") {
        1 => Z_OPEN,
        2 => 37.5,
        _ => 75.0,
    };
    (zs, zl, e)
}

/// (v0.8.135) The level each of `n` cables gets at DC from one studio output through a T-piece,
/// into 75 Ω (the cables' own loss aside): 1 alone, two thirds for two.
pub fn tee_level(n: usize) -> f64 {
    let g = 10f64.powf(-SRC_RL[0] / 20.0);
    let zs = 75.0 * (1.0 + g) / (1.0 - g);
    let e = (zs + 75.0) / 75.0;
    if n <= 1 {
        return e * 75.0 / (zs + 75.0);
    }
    let zo = 75.0 / (n - 1) as f64;
    let (e, zs) = (e * zo / (zs + zo), zs * zo / (zs + zo));
    e * 75.0 / (zs + 75.0)
}

/// (v0.8.135) Live values (`Stage::readout`): the run's response and figures.
pub mod coax_live {
    /// The response at the load (dB against 1 V as sent; the equaliser's and the echoes' in it)
    /// at DC, 1 MHz, the colour subcarrier, 5 MHz.
    pub const DC: usize = 0;
    pub const F1: usize = 1;
    pub const FSC: usize = 2;
    pub const F5: usize = 3;
    /// The run's own loss at 5 MHz between 75 Ω ends (dB) and the equaliser's boost there (dB).
    pub const LOSS5: usize = 4;
    pub const EQ5: usize = 5;
    /// The round trip's reflection (Γs·Γl against the cable's impedance; 0: none) and the
    /// round trip's time (µs).
    pub const RHO: usize = 6;
    pub const ECHO_US: usize = 7;
    /// The travel time (µs).
    pub const DELAY_US: usize = 8;
    /// The ground loop's hum at the load (mV peak to peak, the equaliser's gain in it; 0: none)
    /// and the mains frequency (Hz).
    pub const HUM_MV: usize = 9;
    pub const MAINS: usize = 10;
    /// The echo's size at 1 MHz (ρ times the round trip's loss there).
    pub const ECHO1: usize = 11;
    /// The lowest frequency (MHz) where the equaliser is at its 40 dB limit (0: nowhere under
    /// half the sample rate).
    pub const EQ_LIMIT: usize = 12;
    /// The frame's largest |level| at the output (V, before the equaliser's amplifier limits
    /// it: past 1.5 V it clips).
    pub const PEAK: usize = 13;
    /// The cables on the source's output (a physical patch cable's T-piece; 1 alone).
    pub const SPLIT: usize = 14;
    pub const LEN: usize = 15;
}

/// The full-rate head's longest (taps: a multiple of every decimation factor and of 8, the dot
/// product's lanes; a folded echo's ringing within it).
const COAX_NMAX: usize = 80;
const HEAD_MAX: usize = 80;
/// The fine tail's span (D-blocks from the response's start) and the coarse tail's (D2-blocks
/// after it): at D = 10 and D2 = 50 the response to 0.21 ms and 0.74 ms in NTSC.
const FINE_BLOCKS: usize = 300;
const COARSE_BLOCKS: usize = 152;
/// The block means' histories: a tail's taps (rounded up to 8), its lag, and the block before
/// (where the first block's line starts).
const FH: usize = FINE_BLOCKS + 16;
const CH: usize = COARSE_BLOCKS + FINE_BLOCKS + 2;
/// The design grid (points).
const DESIGN_N: usize = 16384;
/// The equaliser's boost limit (dB).
const EQ_MAX_DB: f64 = 40.0;
/// The equaliser off at or under this setting (m), the ground loop at or under this (mA).
pub const EQ_OFF_M: f32 = 0.1;
pub const HUM_OFF_MA: f32 = 1.0;
/// The equaliser's amplifier: linear to ±1.5 V at the load, then soft to its ±2 V rails.
const CLIP_A: f32 = 1.5;
const CLIP_L: f32 = 2.0;
/// The output history the echoes read (≥ the longest round trip).
const ECHO_HIST: usize = 512;

/// Σ a[i]·b[i] in 8 lanes, then the lanes in a fixed order (a's length a multiple of 8): the
/// same sum in every path (`process` and `tick`).
#[inline]
fn dot8(a: &[f32], b: &[f32]) -> f32 {
    let mut acc = [0.0f32; 8];
    for (ca, cb) in a.chunks_exact(8).zip(b.chunks_exact(8)) {
        for l in 0..8 {
            acc[l] += ca[l] * cb[l];
        }
    }
    ((acc[0] + acc[1]) + (acc[2] + acc[3])) + ((acc[4] + acc[5]) + (acc[6] + acc[7]))
}

/// Four `dot8`s at once, of `b` from `s`, `s + 1`, `s + 2`, `s + 3` (each sum exactly as `dot8`'s:
/// the tails' values block after block, their taps loaded once for the four).
#[inline]
fn dot8x4(a: &[f32], b: &[f32], s: usize) -> [f32; 4] {
    let n = a.len();
    let mut acc = [[0.0f32; 8]; 4];
    let mut c = 0;
    while c < n {
        let ta: &[f32; 8] = a[c..c + 8].try_into().unwrap();
        for (o, ac) in acc.iter_mut().enumerate() {
            let tb: &[f32; 8] = b[s + o + c..s + o + c + 8].try_into().unwrap();
            for l in 0..8 {
                ac[l] += ta[l] * tb[l];
            }
        }
        c += 8;
    }
    acc.map(|q| ((q[0] + q[1]) + (q[2] + q[3])) + ((q[4] + q[5]) + (q[6] + q[7])))
}

/// A sum in order (the same in every path).
#[inline]
fn bsum(x: &[f32]) -> f32 {
    let mut s = 0.0f32;
    for &v in x {
        s += v;
    }
    s
}

/// The first-order all-pass (c + z⁻¹)/(1 + c·z⁻¹): y = c·x + x₋₁ − c·y₋₁ (state: x₋₁, y₋₁).
#[inline]
fn ap_step(c: f32, s: &mut (f32, f32), x: f32) -> f32 {
    let y = c * x + s.0 - c * s.1;
    *s = (x, y);
    y
}

/// (v0.8.135) A delay of x samples as whole samples and a first-order all-pass whose phase
/// delay at the subcarrier (w rad a sample) is the rest — between ½ and 1½ samples (its pole
/// within ±0.41: it does not ring), under ½ when the whole delay is; none under 1 % of a sample.
/// The subcarrier's phase through a run is then exact at every length (before v0.8.135 whole
/// samples: 90° steps of the NTSC subcarrier).
fn frac_split(x: f64, w: f64) -> (usize, Option<f32>) {
    if x < 0.01 {
        return (0, None);
    }
    let (n, f) = if x < 0.5 {
        (0, x)
    } else {
        let n = (x - 0.5).floor();
        (n as usize, x - n)
    };
    // its phase delay 1 − (2/w)·atan(c·sin w / (1 + c·cos w)) falls with c
    let pd = |c: f64| 1.0 - 2.0 / w * (c * w.sin()).atan2(1.0 + c * w.cos());
    let (mut lo, mut hi) = (-0.999f64, 0.999f64);
    for _ in 0..60 {
        let m = 0.5 * (lo + hi);
        if pd(m) > f {
            lo = m;
        } else {
            hi = m;
        }
    }
    (n, Some((0.5 * (lo + hi)) as f32))
}

/// (v0.8.135) The design grid's FFT plans (made once a cable).
struct Plans {
    fwd: Arc<dyn Fft<f64>>,
    inv: Arc<dyn Fft<f64>>,
}

impl Plans {
    fn new() -> Plans {
        let mut p = FftPlanner::new();
        Plans { fwd: p.plan_fft_forward(DESIGN_N), inv: p.plan_fft_inverse(DESIGN_N) }
    }
}

/// (v0.8.135) A function of frequency at the design grid's bins (0 … N/2): exact at the first
/// 64, linear in log f between 512 log-spaced points above (the responses are smooth there;
/// before v0.8.135 all 8192 points, every one twice).
fn on_grid(fs: f64, f: impl Fn(f64) -> f64) -> Vec<f64> {
    const LIN: usize = 64;
    const LOGP: usize = 512;
    let half = DESIGN_N / 2;
    let df = fs / DESIGN_N as f64;
    let mut out: Vec<f64> = (0..=LIN).map(|k| f(k as f64 * df)).collect();
    let (a, b) = ((LIN as f64).ln(), (half as f64).ln());
    let pts: Vec<f64> = (0..LOGP).map(|i| f((a + (b - a) * i as f64 / (LOGP - 1) as f64).exp() * df)).collect();
    for k in LIN + 1..=half {
        let u = ((k as f64).ln() - a) / (b - a) * (LOGP - 1) as f64;
        let i = (u.floor() as usize).min(LOGP - 2);
        let fr = u - i as f64;
        out.push(pts[i] * (1.0 - fr) + pts[i + 1] * fr);
    }
    out
}

/// (v0.8.135) The minimum-phase response of a log-magnitude at the design grid's bins, by the
/// folded cepstrum: its impulse response (N taps), its phase lag (rad, unwrapped: the
/// cepstrum's) at f0, and its ln spectrum at the bins 0 … N/2 (magnitude and unwrapped phase).
fn min_phase(pl: &Plans, lnm: &[f64], fs: f64, f0: f64) -> (Vec<f64>, f64, Vec<C64>) {
    let n = DESIGN_N;
    let mut c: Vec<C64> = (0..n).map(|k| C64::new(lnm[if k <= n / 2 { k } else { n - k }], 0.0)).collect();
    pl.inv.process(&mut c);
    let s = 1.0 / n as f64;
    for (k, v) in c.iter_mut().enumerate() {
        *v *= s * if k == 0 || k == n / 2 {
            1.0
        } else if k < n / 2 {
            2.0
        } else {
            0.0
        };
    }
    pl.fwd.process(&mut c);
    let kf = f0 / fs * n as f64;
    let k0 = (kf.floor() as usize).min(n / 2 - 1);
    let fr = kf - k0 as f64;
    let lag = -(c[k0].im * (1.0 - fr) + c[k0 + 1].im * fr);
    let spec = c[..=n / 2].to_vec();
    for v in c.iter_mut() {
        *v = v.exp();
    }
    pl.inv.process(&mut c);
    (c.iter().map(|v| v.re * s).collect(), lag, spec)
}

/// (v0.8.135) The phase (rad) at f0 of the minimum-phase response whose ln magnitude is `lnm` at
/// every frequency (an analog one: nothing folded at half the sample rate) — Bode's
/// φ(f0) = (1/π) ∫ (lnm(f0·eᵘ) − lnm(f0)) / sinh u du, from f0/1.6·10⁵ to f0·1.6·10⁵.
fn analog_phase(lnm: impl Fn(f64) -> f64, f0: f64) -> f64 {
    let l0 = lnm(f0);
    let (du, k) = (0.01, 1200usize);
    let mut s = 0.0;
    for i in 0..2 * k {
        let u = (i as f64 - k as f64 + 0.5) * du;
        s += (lnm(f0 * u.exp()) - l0) / u.sinh();
    }
    s * du / PI
}

/// (v0.8.135) A cable equaliser set for `len` metres of a type: it makes up what that length
/// loses between 75 Ω ends — its flat loss and its highs — to its 40 dB limit, rolled off by a
/// 2nd-order low-pass whose corner falls from 30 MHz with a light boost (a studio equalising
/// amplifier: Grass Valley's VEA-1002 for 300 m of Belden 8281, ±0.1 dB to 10 MHz, −3 dB at
/// 30 MHz) to 5 MHz at the limit (a long-run equaliser's −3 dB at 5 MHz).
struct EqSet {
    len: f64,
    fc: f64,
}

impl EqSet {
    fn new(ct: &CableType, len: f64) -> EqSet {
        let b5 = (0.5f64.ln() - line_at(ct, len, 75.0, 75.0, 5e6).ln) * DB_NP;
        let k = ((b5.min(EQ_MAX_DB) - 8.0) / 32.0).clamp(0.0, 1.0);
        EqSet { len, fc: 30e6 * (5.0f64 / 30.0).powf(k) }
    }
    /// The boost alone (ln, before its limit).
    fn boost(&self, ct: &CableType, f: f64) -> f64 {
        0.5f64.ln() - line_at(ct, self.len, 75.0, 75.0, f).ln
    }
    /// Its gain's ln at f.
    fn ln_at(&self, ct: &CableType, f: f64) -> f64 {
        self.boost(ct, f).min(EQ_MAX_DB / DB_NP) - 0.5 * (1.0 + (f / self.fc).powi(4)).ln()
    }
}

/// (v0.8.135) The ground loop's current waveform: the mains' charge and discharge through the
/// line-to-chassis capacitances (Jensen AN-004), so each harmonic of the mains voltage (≈ 5 %
/// THD, flat-topped: 3rd 2 %, 5th 4 %, 7th 1.5 %) n times stronger in it — the "buzz" (before
/// v0.8.135 the `Hum` module's supply waveform, its 2nd a rectifier's).
fn loop_wave(th: f64) -> f64 {
    th.cos() + 0.06 * (3.0 * th).cos() - 0.20 * (5.0 * th).cos() + 0.105 * (7.0 * th).cos()
}

/// The waveform's RMS and its peak-to-peak.
fn loop_wave_rms_pp() -> (f64, f64) {
    let rms = ((1.0 + 0.06f64.powi(2) + 0.2f64.powi(2) + 0.105f64.powi(2)) / 2.0).sqrt();
    let (mn, mx) = (0..3600).map(|i| loop_wave(2.0 * PI * i as f64 / 3600.0)).fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)));
    (rms, mx - mn)
}

/// The equaliser's amplifier near its rails (C1: linear to ±1.5 V, then towards ±2 V).
#[inline]
fn soft_clip(v: f32) -> f32 {
    let a = v.abs();
    if a <= CLIP_A {
        v
    } else {
        (CLIP_A + (CLIP_L - CLIP_A) * ((a - CLIP_A) / (CLIP_L - CLIP_A)).tanh()).copysign(v)
    }
}

/// (v0.8.135) A long causal response split for streaming: its head at full rate, the rest on
/// block means — a fine tail on D-sample blocks, a coarse one on D2-sample blocks (before
/// v0.8.135 the fine alone, to 640 samples) —, each tail's output a straight line across its
/// blocks between its values at their ends.
#[derive(Clone, Default)]
struct Split {
    /// The head, reversed (the response's first tap last); and padded with zeros first to a
    /// multiple of 8 (the echoes' 8-lane sums).
    head: Vec<f32>,
    head8: Vec<f32>,
    /// The tails' taps (block sums of the response), reversed, zeros first to a multiple of 8;
    /// their first taps' lags in their blocks.
    fine: Vec<f32>,
    flag: usize,
    coarse: Vec<f32>,
    clag: usize,
}

impl Split {
    /// Splits the impulse response h, its sum kept exactly `dc`: the head as short as lets the
    /// rest be smooth over D-blocks (≤ 80 taps); the fine tail as short as lets the D2-blocks
    /// follow the rest (60 to FINE_BLOCKS blocks), the coarse COARSE_BLOCKS·D2 after it;
    /// without their last taps that do nothing (together < 10⁻⁵);
    /// what lies beyond (and the rounding) added to the last tap kept — a correction, not a
    /// scale (v0.8.135: a scale could blow the tail up or turn it over). Tails too small to
    /// matter (< 0.2 % of 1 V) go into the head's last tap.
    fn new(h: &[f64], dc: f64, d: usize, d2: usize) -> Split {
        let fmax = FINE_BLOCKS * d;
        let hv = |k: usize| h.get(k).copied().unwrap_or(0.0);
        let pk = (0..COAX_NMAX).map(|k| hv(k).abs()).fold(0.0, f64::max);
        // the response's curvature from each sample on (its second difference's largest after)
        let mut curv = vec![0.0f64; fmax + 1];
        for k in (0..fmax).rev() {
            curv[k] = curv[k + 1].max((hv(k + 2) - 2.0 * hv(k + 1) + hv(k)).abs());
        }
        let mut nh = COAX_NMAX;
        let mut cand = d;
        while cand < COAX_NMAX {
            if curv[cand] < 3e-4 * pk {
                nh = cand;
                break;
            }
            cand += d;
        }
        // the fine tail as long as the coarse blocks could not follow the response: past its
        // end the response's total variation times a coarse block under 2·10⁻³ (the coarse
        // blocks' straight lines then within ≈ −54 dB of 1 V at every frequency)
        let mut tv = vec![0.0f64; h.len().max(fmax + 1) + 1];
        for k in (0..h.len().saturating_sub(1)).rev() {
            tv[k] = tv[k + 1] + (h[k + 1] - h[k]).abs();
        }
        let lo = (60 * d).max(nh + d2).div_ceil(d2) * d2;
        let fe = (lo..fmax).step_by(d2).find(|&a| d2 as f64 * tv[a] < 2e-3).unwrap_or(fmax);
        let mut head: Vec<f64> = (0..nh).map(hv).collect();
        let mut fine: Vec<f64> = (0..(fe - nh) / d).map(|j| (0..d).map(|k| hv(nh + j * d + k)).sum()).collect();
        let mut coarse: Vec<f64> = (0..COARSE_BLOCKS).map(|j| (0..d2).map(|k| hv(fe + j * d2 + k)).sum()).collect();
        if fine.iter().chain(&coarse).map(|v| v.abs()).sum::<f64>() < 2e-3 {
            fine.clear();
            coarse.clear();
        }
        // (the tails' last taps that do nothing — together under 10⁻⁵, −100 dB of 1 V — dropped)
        let mut drop = 0.0;
        while coarse.last().is_some_and(|v| drop + v.abs() < 1e-5) {
            drop += coarse.pop().unwrap().abs();
        }
        if coarse.is_empty() {
            while fine.last().is_some_and(|v| drop + v.abs() < 1e-5) {
                drop += fine.pop().unwrap().abs();
            }
        }
        let s: f64 = head.iter().chain(&fine).chain(&coarse).sum();
        *coarse.last_mut().or(fine.last_mut()).unwrap_or_else(|| head.last_mut().unwrap()) += dc - s;
        let rev8 = |v: &[f64]| -> Vec<f32> {
            let mut o = vec![0.0f32; v.len().div_ceil(8) * 8 - v.len()];
            o.extend(v.iter().rev().map(|&x| x as f32));
            o
        };
        Split { head: head.iter().rev().map(|&x| x as f32).collect(), head8: rev8(&head), fine: rev8(&fine), flag: nh / d, coarse: rev8(&coarse), clag: fe / d2 }
    }
    /// The fine tail's value at the end of block b (b ≥ −1): the means of blocks b − lag back.
    fn fine_at(&self, fm: &[f32], b: isize) -> f32 {
        let l = self.fine.len();
        let s = (FH as isize + b - self.flag as isize) as usize + 1 - l;
        dot8(&self.fine, &fm[s..s + l])
    }
    fn coarse_at(&self, cm: &[f32], b: isize) -> f32 {
        let l = self.coarse.len();
        let s = (CH as isize + b - self.clag as isize) as usize + 1 - l;
        dot8(&self.coarse, &cm[s..s + l])
    }
    /// The tails' lines at the stream's current sample (added to y: fine, then coarse).
    #[inline]
    fn tails(&self, si: &SplitIn, b: &Blocks, mut y: f32) -> f32 {
        if !si.yf.is_empty() {
            let (p, c) = (si.yf[si.kf], si.yf[si.kf + 1]);
            y += p + (c - p) * b.id * (si.fi + 1) as f32;
        }
        if !si.yc.is_empty() {
            let (p, c) = (si.yc[si.kc], si.yc[si.kc + 1]);
            y += p + (c - p) * b.id2 * (si.ci + 1) as f32;
        }
        y
    }
    /// The response's output at the stream's current sample t: the head's sum in order (as the
    /// block path's), the tails' lines.
    #[inline]
    fn out_seq(&self, si: &SplitIn, t: usize, b: &Blocks) -> f32 {
        let l = self.head.len();
        let x = &si.x[HEAD_MAX + t + 1 - l..HEAD_MAX + t + 1];
        let mut acc = 0.0f32;
        for (h, v) in self.head.iter().zip(x) {
            acc += h * v;
        }
        self.tails(si, b, acc)
    }
    /// The same with the head's sum in 8 lanes (the echoes: sample by sample in both paths).
    #[inline]
    fn out8(&self, si: &SplitIn, t: usize, b: &Blocks) -> f32 {
        let l = self.head8.len();
        self.tails(si, b, dot8(&self.head8, &si.x[HEAD_MAX + t + 1 - l..HEAD_MAX + t + 1]))
    }
}

/// The tails' block sizes (D, D2) and their inverses.
#[derive(Clone, Copy)]
struct Blocks {
    d: usize,
    d2: usize,
    id: f32,
    id2: f32,
}

/// (v0.8.135) One stream through a `Split`: [history | this frame] of its input and of its D-
/// and D2-block means, the tails' values at their blocks' ends ([block −1, 0, 1 …]); sample by
/// sample, the current blocks (indices, positions in them) and running sums — a D2-block's
/// the sum of its D-blocks' (both paths alike).
#[derive(Default)]
struct SplitIn {
    x: Vec<f32>,
    fm: Vec<f32>,
    cm: Vec<f32>,
    yf: Vec<f32>,
    yc: Vec<f32>,
    sums: Vec<f32>,
    sf: f32,
    sc: f32,
    kf: usize,
    fi: usize,
    kc: usize,
    ci: usize,
}

impl SplitIn {
    /// Room for a frame of n (the histories zero at first).
    fn begin(&mut self, n: usize, b: &Blocks) {
        for (v, h, m) in [(&mut self.x, HEAD_MAX, n), (&mut self.fm, FH, n / b.d), (&mut self.cm, CH, n / b.d2)] {
            if v.len() < h {
                v.clear();
                v.resize(h, 0.0);
            }
            v.resize(h + m, 0.0);
        }
        self.yf.clear();
        self.yc.clear();
        (self.sf, self.sc, self.kf, self.fi, self.kc, self.ci) = (0.0, 0.0, 0, 0, 0, 0);
    }
    /// The tails' values at the end of the block before the frame's first.
    fn start_tails(&mut self, sp: &Split) {
        self.yf.clear();
        self.yc.clear();
        if !sp.fine.is_empty() {
            self.yf.push(sp.fine_at(&self.fm, -1));
        }
        if !sp.coarse.is_empty() {
            self.yc.push(sp.coarse_at(&self.cm, -1));
        }
    }
    /// The histories from the frame's last samples and blocks.
    fn end(&mut self, n: usize, b: &Blocks) {
        self.x.copy_within(n..n + HEAD_MAX, 0);
        let (nb, nc) = (n / b.d, n / b.d2);
        self.fm.copy_within(nb..nb + FH, 0);
        self.cm.copy_within(nc..nc + CH, 0);
    }
    /// A sample in (the tick path, the echoes): stored; the tails' values for blocks that
    /// start with it.
    #[inline]
    fn push(&mut self, sp: &Split, t: usize, a: f32) {
        self.x[HEAD_MAX + t] = a;
        if self.fi == 0 && !sp.fine.is_empty() {
            let v = sp.fine_at(&self.fm, self.kf as isize);
            self.yf.push(v);
        }
        if self.ci == 0 && !sp.coarse.is_empty() {
            let v = sp.coarse_at(&self.cm, self.kc as isize);
            self.yc.push(v);
        }
    }
    /// After its output: the running sums, the blocks' means at their ends, the next sample's
    /// place.
    #[inline]
    fn advance(&mut self, a: f32, b: &Blocks) {
        self.sf += a;
        self.fi += 1;
        if self.fi == b.d {
            self.fm[FH + self.kf] = self.sf * b.id;
            self.sc += self.sf;
            self.sf = 0.0;
            self.fi = 0;
            self.kf += 1;
        }
        self.ci += 1;
        if self.ci == b.d2 {
            self.cm[CH + self.kc] = self.sc * b.id2;
            self.sc = 0.0;
            self.ci = 0;
            self.kc += 1;
        }
    }
    /// The frame's block sums and means (the block path), as `advance` makes them.
    fn means(&mut self, a: &[f32], b: &Blocks) {
        use rayon::prelude::*;
        let (nb, k2) = (a.len() / b.d, b.d2 / b.d);
        self.sums.resize(nb, 0.0);
        self.sums.par_iter_mut().zip(a.par_chunks_exact(b.d)).for_each(|(s, c)| *s = bsum(c));
        self.fm[FH..FH + nb].par_iter_mut().zip(&self.sums).for_each(|(m, &s)| *m = s * b.id);
        let id2 = b.id2;
        self.cm[CH..].par_iter_mut().zip(self.sums.par_chunks_exact(k2)).for_each(|(m, c)| *m = bsum(c) * id2);
    }
    /// The block path: the response to the frame `a`, in place (the head's sum in order — in
    /// registers, 32 outputs at a time —, the tails' lines added block by block).
    fn run(&mut self, sp: &Split, a: &mut [f32], b: &Blocks) {
        use rayon::prelude::*;
        let n = a.len();
        self.begin(n, b);
        self.x[HEAD_MAX..].copy_from_slice(a);
        self.means(a, b);
        // the tails' values at their blocks' ends (block −1 first), four at a time
        let vals = |taps: &[f32], m: &[f32], h: usize, lag: usize, nb: usize, out: &mut Vec<f32>| {
            if taps.is_empty() {
                out.clear();
                return;
            }
            out.resize(nb + 1, 0.0);
            let l = taps.len();
            // (block k − 1's sum starts at h + k − 1 − lag + 1 − l)
            let s0 = h - lag - l;
            out.par_chunks_mut(256).enumerate().for_each(|(ci, o)| {
                let k0 = ci * 256;
                let mut j = 0;
                while j + 4 <= o.len() {
                    o[j..j + 4].copy_from_slice(&dot8x4(taps, m, s0 + k0 + j));
                    j += 4;
                }
                for (jj, v) in o.iter_mut().enumerate().skip(j) {
                    let s = s0 + k0 + jj;
                    *v = dot8(taps, &m[s..s + l]);
                }
            });
        };
        vals(&sp.fine, &self.fm, FH, sp.flag, n / b.d, &mut self.yf);
        vals(&sp.coarse, &self.cm, CH, sp.clag, n / b.d2, &mut self.yc);
        let l = sp.head.len();
        par_seq_fir(&self.x[HEAD_MAX + 1 - l..], &sp.head, a);
        let (yf, yc) = (&self.yf, &self.yc);
        if !yf.is_empty() || !yc.is_empty() {
            // (each block's line from its two ends, as `Split::tails`)
            let k2 = b.d2 / b.d;
            let (hf, hc) = (!yf.is_empty(), !yc.is_empty());
            a.par_chunks_mut(b.d2).enumerate().for_each(|(kc, o)| {
                let (pc, sc) = if hc { (yc[kc], (yc[kc + 1] - yc[kc]) * b.id2) } else { (0.0, 0.0) };
                for (j, of) in o.chunks_mut(b.d).enumerate() {
                    let kf = kc * k2 + j;
                    let (pf, sf) = if hf { (yf[kf], (yf[kf + 1] - yf[kf]) * b.id) } else { (0.0, 0.0) };
                    let jd = j * b.d;
                    match (hf, hc) {
                        (true, true) => of.iter_mut().enumerate().for_each(|(i, v)| *v = (*v + (pf + sf * (i + 1) as f32)) + (pc + sc * (jd + i + 1) as f32)),
                        (true, false) => of.iter_mut().enumerate().for_each(|(i, v)| *v += pf + sf * (i + 1) as f32),
                        _ => of.iter_mut().enumerate().for_each(|(i, v)| *v += pc + sc * (jd + i + 1) as f32),
                    }
                }
            });
        }
        self.end(n, b);
    }
    /// The block path with no response to run (a gain alone): the histories from the frame
    /// `a`'s last samples and blocks only, as `run` would leave them (v0.8.135: before, three
    /// copies of the whole frame and every block's mean).
    fn idle(&mut self, a: &[f32], b: &Blocks) {
        let n = a.len();
        self.begin(0, b);
        if n >= HEAD_MAX {
            self.x[..HEAD_MAX].copy_from_slice(&a[n - HEAD_MAX..]);
        } else {
            self.x.copy_within(n..HEAD_MAX, 0);
            self.x[HEAD_MAX - n..HEAD_MAX].copy_from_slice(a);
        }
        let k2 = b.d2 / b.d;
        let (nb, nc) = (n / b.d, n / b.d2);
        let take = nb.min(FH);
        self.fm.copy_within(take..FH, 0);
        for (j, c) in a[(nb - take) * b.d..nb * b.d].chunks_exact(b.d).enumerate() {
            self.fm[FH - take + j] = bsum(c) * b.id;
        }
        let take = nc.min(CH);
        self.cm.copy_within(take..CH, 0);
        for (j, c) in a[(nc - take) * b.d2..nc * b.d2].chunks_exact(b.d2).enumerate() {
            let s: Vec<f32> = c.chunks_exact(b.d).map(bsum).collect();
            debug_assert_eq!(s.len(), k2);
            self.cm[CH - take + j] = bsum(&s) * b.id2;
        }
    }
}

/// out[i] = Σ h[j]·x[i + j], each output's sum in order (as `Split::out_seq`): 32 outputs at a
/// time in registers, on every core.
fn par_seq_fir(x: &[f32], h: &[f32], out: &mut [f32]) {
    use rayon::prelude::*;
    const C: usize = 16 * 1024;
    let t = h.len().saturating_sub(1);
    out.par_chunks_mut(C).enumerate().for_each(|(c, o)| {
        let a = c * C;
        let x = &x[a..a + o.len() + t];
        const TB: usize = 32;
        let n = o.len();
        let mut i = 0;
        while i + TB <= n {
            let mut acc = [0.0f32; TB];
            for (j, &hj) in h.iter().enumerate() {
                let xs: &[f32; TB] = x[i + j..i + j + TB].try_into().unwrap();
                for k in 0..TB {
                    acc[k] += hj * xs[k];
                }
            }
            o[i..i + TB].copy_from_slice(&acc);
            i += TB;
        }
        for (ii, v) in o.iter_mut().enumerate().skip(i) {
            let mut acc = 0.0f32;
            for (j, &hj) in h.iter().enumerate() {
                acc += hj * x[ii + j];
            }
            *v = acc;
        }
    });
}

/// Coax cable run (v0.8.135 remaster: the sheets' loss through the line equations, the ends'
/// match and echoes, the travel time to a fraction of a sample, the equaliser in metres, the
/// ground loop; sample by sample in a feedback loop).
/// * The loss: each type's manufacturer's attenuation table gives its series resistance at
///   each frequency (the DC loop resistance at the bottom, the skin effect's √f between); the
///   transmission-line equations with the line's own impedance give the run between its ends —
///   at low frequencies an RC line (a thin cable's slow settling), a long run's level the
///   divider of its resistance.
/// * The response is realised minimum-phase (causal, as a real cable less its travel): the
///   first 10–80 taps at full rate, the rest on block means (to 0.21 ms on 10-sample blocks,
///   to 0.74 ms on 50-sample ones), its DC exact.
/// * The travel time: length / (velocity factor · c), the subcarrier's phase through the run
///   exact at every length (whole samples and an all-pass for the fraction).
/// * The ends: the source back-matched (studio or consumer return loss) or a 10 Ω driver, the
///   far end terminated, open or terminated twice; the line equations set the level (open:
///   +6 dB, double: −3.5 dB) and the echoes: `y = d + ρ·(G ∗ y)(t − 2T)` with ρ = Γs·Γl and G
///   the round trip's loss (its low frequencies, where the line is no longer a wave, folded
///   into the response): a 50 Ω cable between 75 Ω ends a 4 % ghost, an open loop-through on a
///   consumer output 10 %, a low-impedance driver into an open cable rings (an echo within
///   3 samples is folded into the response).
/// * The equaliser: set for a length of the same cable (a cable-equalising amplifier's dial),
///   it makes up what that length loses between 75 Ω ends — its flat loss and its highs (to
///   40 dB) —, rolled off above as real ones are; its amplifier clips at its rails.
/// * The ground loop: its current through the shield's resistance puts the mains' buzz in
///   series with the picture, divided as the signal is, through the equaliser's gain.
pub struct Coax {
    p: ParamSet,
    fs: f64,
    scan: Scan,
    fsc: f64,
    spl: usize,
    key: [u32; 9],
    plans: Option<Plans>,
    /// A physical patch cable's link: the cables on its source's output, the samples its
    /// feedback path already delays.
    split: usize,
    lead: usize,
    blk: Blocks,
    /// The travel: whole samples, the all-pass for the fraction (its state), the input's
    /// history ([history | frame] in the tick path).
    delay: usize,
    ap1: Option<f32>,
    ap1_s: (f32, f32),
    dhist: Vec<f32>,
    dkeep: Vec<f32>,
    tb: Vec<f32>,
    /// The response: a gain alone, or split.
    flat: bool,
    gain: f32,
    main: Split,
    mi: SplitIn,
    /// The echoes: ρ, the round trip's whole samples and fraction, its loss split, the
    /// outputs' history ([history | frame]).
    rho: f32,
    echo_m: usize,
    ap2: Option<f32>,
    ap2_s: (f32, f32),
    g: Split,
    gi: SplitIn,
    yb: Vec<f32>,
    /// The ground loop's hum at the load (V a unit of `loop_wave`), the mains (Hz), the
    /// frame's line values.
    hum_v: f64,
    mains_hz: f64,
    lv: Vec<f32>,
    /// The equaliser's amplifier (clips); the frame's peak.
    clip: bool,
    peak: f32,
    live: Vec<f32>,
    fresh: bool,
    /// The tick path's frame length.
    tlen: usize,
}

impl Coax {
    pub fn new(std: &Standard) -> Self {
        let mut s = Coax {
            p: ParamSet::new(vec![
                Param::choice("type", "Cable type", COAX_TYPES, 0),
                // (v0.8.135 a log knob: a patch lead's metre and a building's run on one turn)
                Param::log("length", "Length", 0.1, 1000.0, 30.0, "m"),
                // (v0.8.135: was "Equaliser compensation" in % of the loss — a patch saved
                // before is set for that share of its length, `preset`; a log knob as the
                // length's, so the same angle is the same length; 0.1 m: off)
                Param::log("eq_m", "Equaliser set for (length of this cable)", 0.1, 1000.0, 0.1, "m"),
                Param::choice("source", "Source output", SOURCES, 0),
                Param::choice("term", "Far end (load)", TERMS, 0),
                // (1 mA: off; a log knob: tens of mA to amperes are what show)
                Param::log("hum_ma", "Ground-loop current (through the cable's shield, RMS)", 1.0, 1000.0, 1.0, "mA"),
                Param::choice("mains", "Mains frequency", &["Auto (60 Hz for 525, 50 Hz for 625)", "60 Hz", "50 Hz"], 0),
            ]),
            fs: std.fs,
            scan: std.scan,
            fsc: std.fsc,
            spl: std.spl,
            key: [u32::MAX; 9],
            plans: None,
            split: 1,
            lead: 0,
            blk: Blocks { d: 1, d2: 1, id: 1.0, id2: 1.0 },
            delay: 0,
            ap1: None,
            ap1_s: (0.0, 0.0),
            dhist: vec![0.0; HMAX],
            dkeep: Vec::new(),
            tb: Vec::new(),
            flat: true,
            gain: 1.0,
            main: Split::default(),
            mi: SplitIn::default(),
            rho: 0.0,
            echo_m: 1,
            ap2: None,
            ap2_s: (0.0, 0.0),
            g: Split::default(),
            gi: SplitIn::default(),
            yb: vec![0.0; ECHO_HIST],
            hum_v: 0.0,
            mains_hz: 60.0,
            lv: Vec::new(),
            clip: false,
            peak: 0.0,
            live: vec![f32::NAN; coax_live::LEN],
            fresh: false,
            tlen: 0,
        };
        s.reset(std);
        s
    }

    /// (v0.8.135) A physical patch cable's link: the cables on its source's output (a T-piece;
    /// 1 alone) and the samples of delay its feedback path already has (a loop's back edge in
    /// 1-sample steps: 1 — the travel time keeps its whole length when it is longer, the
    /// loop's sample when it is shorter).
    pub fn set_link(&mut self, split: usize, lead: usize) {
        self.split = split.max(1);
        self.lead = lead;
    }

    /// The frame's blocks; the design when a setting changed.
    fn prepare(&mut self, len: usize) {
        let d = decim_for(len);
        let k2 = [5, 4, 2].into_iter().find(|&k| (len / d).is_multiple_of(k)).unwrap_or(1);
        if d != self.blk.d || d * k2 != self.blk.d2 {
            self.blk = Blocks { d, d2: d * k2, id: 1.0 / d as f32, id2: 1.0 / (d * k2) as f32 };
            self.mi = SplitIn::default();
            self.gi = SplitIn::default();
            self.key = [u32::MAX; 9];
        }
        let key = [
            self.p.get("type"),
            self.p.get("length"),
            self.p.get("eq_m"),
            self.p.get("source"),
            self.p.get("term"),
            self.p.get("hum_ma"),
            self.p.get("mains"),
            self.split as f32,
            self.lead as f32,
        ]
        .map(f32::to_bits);
        if key != self.key {
            self.key = key;
            self.design();
        }
    }

    fn design(&mut self) {
        let ct = &CABLES[self.p.idx("type").min(CABLES.len() - 1)];
        let len = (self.p.get("length") as f64).max(0.1);
        let eq_m = self.p.get("eq_m");
        let eqs = (eq_m > EQ_OFF_M).then(|| EqSet::new(ct, eq_m as f64));
        let (zs, zl, e) = coax_ends(&self.p, self.split);
        let (fs, fsc, b) = (self.fs, self.fsc, self.blk);
        let wsc = 2.0 * PI * fsc / fs;
        let (z0, rdc) = (ct.z0, ct.r_dc());
        let rho = (zs - z0) / (zs + z0) * (zl - z0) / (zl + z0);
        let reflects = rho.abs() > 1e-4;
        let tau = len / (ct.vf * C_LIGHT);
        let pl = self.plans.take().unwrap_or_else(Plans::new);
        let eq_ln = |f: f64| eqs.as_ref().map_or(0.0, |q| q.ln_at(ct, f));
        // the echoes' round trip: the line's own propagation, e^(−2γℓ) (minimum phase less its
        // travel: its slow low frequencies in the split's tails)
        let g_ln = |f: f64| if f <= 0.0 { 0.0 } else { -2.0 * len * ct.gamma_zc(f).0.re };
        let at_sc = line_at(ct, len, zs, zl, fsc);
        // the echoes run apart when their round trip is 3 samples or more (under it their
        // ringing — over 2.4 MHz — is folded into the response's head: a fraction of a
        // sample's all-pass would put it off the line's frequency)
        let mut explicit = false;
        let mut gsplit = Split::default();
        let mut gspec: Vec<C64> = Vec::new();
        let (mut m2, mut c2) = (1usize, None);
        if reflects {
            let (gh, glag, sp) = min_phase(&pl, &on_grid(fs, g_ln), fs, fsc);
            let x2 = (-at_sc.rt_ph - glag) / wsc;
            if x2 >= 3.0 {
                explicit = true;
                gsplit = Split::new(&gh, 1.0, b.d, b.d2);
                gspec = sp;
                (m2, c2) = frac_split(x2, wsc);
            }
        }
        // the echoes as they run (their round trip's design, its whole samples, its all-pass)
        let g_run = |f: f64| -> C64 {
            let kf = (f / fs * DESIGN_N as f64).min((DESIGN_N / 2) as f64 - 1e-9);
            let (k0, fr) = (kf.floor() as usize, kf.fract());
            let ls = gspec[k0] * (1.0 - fr) + gspec[k0 + 1] * fr;
            let w = 2.0 * PI * f / fs;
            let z = C64::from_polar(1.0, -w);
            let ap = c2.map_or(C64::new(1.0, 0.0), |c: f32| (z + c as f64) / (z * c as f64 + 1.0));
            ls.exp() * ap * C64::from_polar(1.0, -w * m2 as f64)
        };
        // the response less the echoes run apart: the run's (its every echo in it) times
        // (1 − ρ·Ĝ) — so that with them it is the run's exactly (at high frequencies Ĝ is the
        // line's own round trip: the two combs cancel)
        let comb = |f: f64, _la: &LineAt| -> C64 { C64::new(1.0, 0.0) - if explicit { g_run(f) * rho } else { C64::new(0.0, 0.0) } };
        let lnm = on_grid(fs, |f| {
            let la = line_at(ct, len, zs, zl, f);
            e.ln() + la.ln + comb(f, &la).norm().ln() + eq_ln(f)
        });
        let m0 = lnm[0];
        self.flat = lnm.iter().map(|v| (v - m0).abs()).fold(0.0, f64::max) * DB_NP < 0.01;
        let mut dlag = 0.0;
        if self.flat {
            let g = m0.exp();
            self.gain = if (g - 1.0).abs() < 1e-4 { 1.0 } else { g as f32 };
            self.main = Split::default();
        } else {
            let (h, lag, _) = min_phase(&pl, &lnm, fs, fsc);
            self.main = Split::new(&h, m0.exp(), b.d, b.d2);
            dlag = lag;
        }
        // the travel: the subcarrier's phase through the run the line's (the echoes' and the
        // equaliser's with it), less the response's own and the sample a loop already has
        let eq_ph = eqs.as_ref().map_or(0.0, |q| analog_phase(|f| q.ln_at(ct, f), fsc));
        let lag = -(at_sc.ph + comb(fsc, &at_sc).arg() + eq_ph);
        let (n1, c1) = frac_split(((lag - dlag) / wsc - self.lead as f64).max(0.0), wsc);
        self.delay = n1.min(HMAX);
        self.ap1 = c1;
        if explicit {
            if self.rho == 0.0 {
                // (the echoes come on: their round trip's history from nothing)
                self.gi = SplitIn::default();
                self.ap2_s = (0.0, 0.0);
            }
            self.echo_m = m2.clamp(1, ECHO_HIST - 1);
            self.ap2 = c2;
            self.rho = rho as f32;
            self.g = gsplit;
        } else {
            self.rho = 0.0;
            self.g = Split::default();
        }
        // the ground loop
        self.mains_hz = match self.p.idx("mains") {
            1 => 60.0,
            2 => 50.0,
            _ => match self.scan {
                Scan::L525 => 60.0,
                Scan::L625 => 50.0,
            },
        };
        let hum_ma = self.p.get("hum_ma");
        let (rms, pp) = loop_wave_rms_pp();
        self.hum_v = if hum_ma > HUM_OFF_MA { hum_ma as f64 * 1e-3 / rms * ct.r_shield / 100.0 * len * zl / (zs + rdc * len + zl) * eq_ln(0.0).exp() } else { 0.0 };
        self.clip = eqs.is_some();
        // the figures
        let tot = |f: f64| ((e.ln() + line_at(ct, len, zs, zl, f).ln + eq_ln(f)) * DB_NP) as f32;
        let eq_limit = eqs.as_ref().map_or(0.0, |q| {
            let lim = EQ_MAX_DB / DB_NP;
            if q.boost(ct, fs / 2.0) < lim {
                return 0.0;
            }
            let (mut lo, mut hi) = (0.0, fs / 2.0);
            for _ in 0..40 {
                let m = 0.5 * (lo + hi);
                if q.boost(ct, m) < lim {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            hi / 1e6
        });
        self.live = vec![
            tot(0.0),
            tot(1e6),
            tot(fsc),
            tot(5e6),
            run_loss(ct, len, 75.0, 75.0, 5e6) as f32,
            (eq_ln(5e6) * DB_NP) as f32,
            if reflects { rho as f32 } else { 0.0 },
            (2.0 * tau * 1e6) as f32,
            (tau * 1e6) as f32,
            (self.hum_v * pp * 1e3) as f32,
            if self.hum_v != 0.0 { self.mains_hz as f32 } else { 0.0 },
            if reflects { (rho * g_ln(1e6).exp()) as f32 } else { 0.0 },
            eq_limit as f32,
            self.peak,
            self.split as f32,
        ];
        self.plans = Some(pl);
    }

    /// The frame's hum, line by line (the mains' ≤ 420 Hz straight across a line), its phase
    /// from absolute time (60 Hz against NTSC's 59.94 Hz fields: the bars roll).
    fn hum_lines(&mut self, ctx: &Ctx, len: usize) {
        if self.hum_v == 0.0 {
            return;
        }
        let spl = self.spl.max(1);
        self.lv.clear();
        for l in 0..=len.div_ceil(spl) {
            let t = (ctx.abs_start + (l * spl) as u64) as f64 / self.fs;
            self.lv.push((self.hum_v * loop_wave(2.0 * PI * (self.mains_hz * t).fract())) as f32);
        }
    }

    /// (v0.8.135) The travel (the block path): the input `delay` samples late, in place (its
    /// last samples kept for the next frame), then the fraction's all-pass.
    fn transit_block(&mut self, x: &mut [f32]) {
        let n = x.len();
        let dl = self.delay;
        self.dkeep.clear();
        if n >= HMAX {
            self.dkeep.extend_from_slice(&x[n - HMAX..]);
        } else {
            self.dkeep.extend_from_slice(&self.dhist[n..]);
            self.dkeep.extend_from_slice(x);
        }
        if dl > 0 {
            if n >= dl {
                x.copy_within(0..n - dl, dl);
                x[..dl].copy_from_slice(&self.dhist[HMAX - dl..]);
            } else {
                let ext: Vec<f32> = self.dhist.iter().chain(x.iter()).copied().collect();
                x.copy_from_slice(&ext[HMAX - dl..HMAX - dl + n]);
            }
        }
        std::mem::swap(&mut self.dhist, &mut self.dkeep);
        match self.ap1 {
            Some(c) => {
                let mut s = self.ap1_s;
                for v in x.iter_mut() {
                    *v = ap_step(c, &mut s, *v);
                }
                self.ap1_s = s;
            }
            None => {
                if let Some(&v) = x.last() {
                    self.ap1_s = (v, v);
                }
            }
        }
    }

    /// (v0.8.135) One sample of the echoes: y = d + ρ·(G ∗ u)(t), u the output a round trip
    /// before (its whole samples, the fraction's all-pass).
    #[inline]
    fn echo_at(&mut self, t: usize, d: f32) -> f32 {
        let v = self.yb[ECHO_HIST + t - self.echo_m];
        let u = match self.ap2 {
            Some(c) => ap_step(c, &mut self.ap2_s, v),
            None => v,
        };
        let b = self.blk;
        self.gi.push(&self.g, t, u);
        let y = d + self.rho * self.g.out8(&self.gi, t, &b);
        self.gi.advance(u, &b);
        self.yb[ECHO_HIST + t] = y;
        y
    }

    /// (v0.8.135) The echoes over a frame (the block path): in runs of a round trip's samples —
    /// all their inputs, the outputs a round trip before, known —: the round trip's input for
    /// the run first (its all-pass, its blocks' sums, its tails' values as `echo_at` makes
    /// them), then its outputs four at a time (each as `echo_at`'s, bit for bit).
    fn echo_block(&mut self, x: &mut [f32]) {
        let n = x.len();
        let (m, b, rho) = (self.echo_m, self.blk, self.rho);
        let l = self.g.head8.len();
        let mut k = 0;
        while k < n {
            let e = (k + m).min(n);
            let (kf, fi, kc, ci) = (self.gi.kf, self.gi.fi, self.gi.kc, self.gi.ci);
            for t in k..e {
                let v = self.yb[ECHO_HIST + t - m];
                let u = match self.ap2 {
                    Some(c) => ap_step(c, &mut self.ap2_s, v),
                    None => v,
                };
                self.gi.push(&self.g, t, u);
                self.gi.advance(u, &b);
            }
            // the outputs: each with its own blocks' place
            let (mut kf, mut fi, mut kc, mut ci) = (kf, fi, kc, ci);
            let mut t = k;
            while t < e {
                let q = (e - t).min(4);
                let s = HEAD_MAX + t + 1 - l;
                let h4 = if q == 4 { dot8x4(&self.g.head8, &self.gi.x, s) } else { [0.0; 4] };
                for j in 0..q {
                    let hs = if q == 4 { h4[j] } else { dot8(&self.g.head8, &self.gi.x[s + j..s + j + l]) };
                    let mut y = hs;
                    if !self.gi.yf.is_empty() {
                        let (p, c) = (self.gi.yf[kf], self.gi.yf[kf + 1]);
                        y += p + (c - p) * b.id * (fi + 1) as f32;
                    }
                    if !self.gi.yc.is_empty() {
                        let (p, c) = (self.gi.yc[kc], self.gi.yc[kc + 1]);
                        y += p + (c - p) * b.id2 * (ci + 1) as f32;
                    }
                    let out = x[t + j] + rho * y;
                    x[t + j] = out;
                    self.yb[ECHO_HIST + t + j] = out;
                    fi += 1;
                    if fi == b.d {
                        fi = 0;
                        kf += 1;
                    }
                    ci += 1;
                    if ci == b.d2 {
                        ci = 0;
                        kc += 1;
                    }
                }
                t += q;
            }
            k = e;
        }
    }

    /// The hum's value at sample t of the frame (its line's straight line).
    #[inline]
    fn hum_at(&self, t: usize) -> f32 {
        let spl = self.spl.max(1);
        let (l, i) = (t / spl, t % spl);
        let h0 = self.lv[l];
        h0 + (self.lv[l + 1] - h0) * (1.0 / spl as f32) * i as f32
    }
}

impl Stage for Coax {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.fs = std.fs;
        self.scan = std.scan;
        self.fsc = std.fsc;
        self.spl = std.spl;
        self.key = [u32::MAX; 9];
        self.blk = Blocks { d: 1, d2: 1, id: 1.0, id2: 1.0 };
        self.dhist = vec![0.0; HMAX];
        self.ap1_s = (0.0, 0.0);
        self.ap2_s = (0.0, 0.0);
        self.mi = SplitIn::default();
        self.gi = SplitIn::default();
        self.yb = vec![0.0; ECHO_HIST];
    }
    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        let x = &mut b.video;
        let len = x.len();
        if len == 0 {
            return;
        }
        self.prepare(len);
        self.hum_lines(ctx, len);
        self.fresh = true;
        self.transit_block(x);
        let bk = self.blk;
        if self.flat {
            // a gain alone; the response's histories kept flowing (a loss later starts from
            // the recent signal)
            self.mi.idle(x, &bk);
            if self.gain != 1.0 {
                let g = self.gain;
                x.iter_mut().for_each(|v| *v *= g);
            }
        } else {
            self.mi.run(&self.main, x, &bk);
        }
        if self.rho != 0.0 {
            // (sample by sample: each reads the outputs a round trip before it)
            self.yb.resize(ECHO_HIST + len, 0.0);
            self.gi.begin(len, &bk);
            self.gi.start_tails(&self.g);
            self.echo_block(x);
            self.gi.end(len, &bk);
            self.yb.copy_within(len..len + ECHO_HIST, 0);
            self.yb.truncate(ECHO_HIST);
        } else if len >= ECHO_HIST {
            self.yb[..ECHO_HIST].copy_from_slice(&x[len - ECHO_HIST..]);
            self.yb.truncate(ECHO_HIST);
        } else {
            self.yb.truncate(ECHO_HIST);
            self.yb.copy_within(len.., 0);
            self.yb[ECHO_HIST - len..].copy_from_slice(x);
        }
        // the hum; the equaliser's amplifier (its peak before its rails, then the rails)
        // (v0.8.158) one parallel pass a line — hum added, the line's peak, the rails — instead
        // of three sequential whole-frame passes: each sample's arithmetic is the same and
        // the peak is measured on the same values (after the hum, before the rails); the
        // frame's peak is the max of the lines' (max over |v| ≥ +0 — never −0 or NaN, `max`
        // drops a NaN in any order — selects the same value whatever the grouping).
        let (hum, clip) = (self.hum_v != 0.0, self.clip);
        self.peak = 0.0;
        if hum || clip {
            use rayon::prelude::*;
            let spl = self.spl.max(1);
            let inv = 1.0 / spl as f32;
            let lv = &self.lv;
            let pk = x
                .par_chunks_mut(spl)
                .enumerate()
                .map(|(l, line)| {
                    if hum {
                        let h0 = lv[l];
                        let dh = (lv[l + 1] - h0) * inv;
                        for (i, v) in line.iter_mut().enumerate() {
                            *v += h0 + dh * i as f32;
                        }
                    }
                    if !clip {
                        return 0.0;
                    }
                    let p = line.iter().fold(0.0f32, |m, v| m.max(v.abs()));
                    line.iter_mut().for_each(|v| *v = soft_clip(*v));
                    p
                })
                .reduce(|| 0.0f32, f32::max);
            if clip {
                self.peak = pk;
            }
        }
        self.live[coax_live::PEAK] = self.peak;
    }
    fn readout(&mut self) -> Option<Vec<f32>> {
        std::mem::take(&mut self.fresh).then(|| self.live.clone())
    }
    fn tick_begin(&mut self, ctx: &Ctx, len: usize) -> bool {
        self.prepare(len);
        self.hum_lines(ctx, len);
        self.fresh = true;
        let b = self.blk;
        self.tb.clear();
        self.tb.extend_from_slice(&self.dhist);
        self.tb.resize(HMAX + len, 0.0);
        self.mi.begin(len, &b);
        if !self.flat {
            self.mi.start_tails(&self.main);
        }
        if self.rho != 0.0 {
            self.gi.begin(len, &b);
            self.gi.start_tails(&self.g);
        }
        self.yb.resize(ECHO_HIST + len, 0.0);
        self.tlen = len;
        self.peak = 0.0;
        true
    }
    fn tick(&mut self, t: usize, x: f32) -> f32 {
        let b = self.blk;
        // the travel
        self.tb[HMAX + t] = x;
        let mut a = self.tb[HMAX + t - self.delay];
        match self.ap1 {
            Some(c) => a = ap_step(c, &mut self.ap1_s, a),
            None => self.ap1_s = (a, a),
        }
        // the response
        self.mi.push(&self.main, t, a);
        let mut y = if self.flat { if self.gain != 1.0 { a * self.gain } else { a } } else { self.main.out_seq(&self.mi, t, &b) };
        self.mi.advance(a, &b);
        // the echoes
        if self.rho != 0.0 {
            y = self.echo_at(t, y);
        } else {
            self.yb[ECHO_HIST + t] = y;
        }
        if self.hum_v != 0.0 {
            y += self.hum_at(t);
        }
        if self.clip {
            self.peak = self.peak.max(y.abs());
            y = soft_clip(y);
        }
        y
    }
    fn tick_end(&mut self) {
        let (n, b) = (self.tlen, self.blk);
        self.dhist.copy_from_slice(&self.tb[n..n + HMAX]);
        self.mi.end(n, &b);
        if self.rho != 0.0 {
            self.gi.end(n, &b);
        }
        self.yb.copy_within(n..n + ECHO_HIST, 0);
        self.yb.truncate(ECHO_HIST);
        self.live[coax_live::PEAK] = self.peak;
    }
}

// ---------------------------------------------------------------------------
// 3. Mains hum / ground loop
// ---------------------------------------------------------------------------

/// Mains hum: a ground loop puts the mains-frequency voltage drop of the
/// screen in series with the signal (additive hum), and the same current
/// through an amplifier's bias/supply modulates its gain. The waveform has
/// rectifier (2nd) and magnetising (3rd) harmonics. The phase follows
/// absolute stream time, so 60 Hz mains against the 59.94 Hz NTSC field
/// rate makes the hum bars roll slowly upward (one cycle every ~16.7 s);
/// with 50 Hz on 625/50 they stand still unless the mains drifts.
///
/// Note: a back-porch clamping receiver removes most additive hum line by
/// line; gain modulation (and a non-clamping receiver) shows the bars.
pub struct Hum {
    p: ParamSet,
    fs: f64,
    scan: Scan,
    spl: usize,
    lvals: Vec<f32>,
}

impl Hum {
    pub fn new(std: &Standard) -> Self {
        let mut s = Hum {
            p: ParamSet::new(vec![
                Param::choice("mains", "Mains frequency", &["Auto (60 for 525, 50 for 625)", "60 Hz", "50 Hz"], 0),
                Param::float("drift", "Mains frequency offset", -1.0, 1.0, 0.0, "Hz"),
                Param::float("level", "Hum level (fundamental)", 0.0, 300.0, 20.0, "mV"),
                Param::float("harmonics", "Harmonic content (2nd/3rd)", 0.0, 100.0, 20.0, "%"),
                Param::float("gain_mod", "Gain modulation (ground loop)", 0.0, 30.0, 0.5, "%"),
            ]),
            fs: std.fs,
            scan: std.scan,
            spl: std.spl,
            lvals: Vec::new(),
        };
        s.reset(std);
        s
    }
}

impl Stage for Hum {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.fs = std.fs;
        self.scan = std.scan;
        self.spl = std.spl;
    }
    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        let lvl = self.p.get("level") as f64 * 1e-3;
        let gm = self.p.get("gain_mod") as f64 * 0.01;
        if lvl == 0.0 && gm == 0.0 {
            return;
        }
        let f = match self.p.idx("mains") {
            1 => 60.0,
            2 => 50.0,
            _ => match self.scan {
                Scan::L525 => 60.0,
                Scan::L625 => 50.0,
            },
        } + self.p.get("drift") as f64;
        let hm = self.p.get("harmonics") as f64 * 0.01;
        let x = &mut b.video;
        let spl = self.spl;
        let nl = x.len() / spl;
        // Hum waveform (unit fundamental) at every line boundary; it is
        // ≤ 180 Hz so linear interpolation over a 64 µs line is exact to ~1e-4.
        self.lvals.clear();
        for l in 0..=nl {
            let n = ctx.abs_start + (l * spl) as u64;
            // (absolute time in f64: the phase stays precise over long runs)
            let t = n as f64 / self.fs;
            let th = 2.0 * PI * (f * t).fract();
            let h = th.sin() + hm * (0.7 * (2.0 * th + 0.9).sin() + 0.5 * (3.0 * th + 2.1).sin());
            self.lvals.push(h as f32);
        }
        let (lv, g) = (lvl as f32, gm as f32);
        let inv = 1.0 / spl as f32;
        for (l, line) in x.chunks_exact_mut(spl).enumerate() {
            let h0 = self.lvals[l];
            let dh = (self.lvals[l + 1] - h0) * inv;
            for (i, v) in line.iter_mut().enumerate() {
                let h = h0 + dh * i as f32;
                *v = *v * (1.0 + g * h) + lv * h;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 4. Group delay / chroma-luma delay
// ---------------------------------------------------------------------------

/// Q of each all-pass section and number of sections at 100 % amount.
const AP_Q: f64 = 1.5;
const AP_SECTIONS: usize = 2;
const GD_MAX_TAPS: usize = 200;

/// Linear frequency-domain model of a channel's group-delay errors:
/// (a) chroma/luma delay inequality — the chroma band (raised-cosine band
///     around fsc; SECAM ≈ 4.33 MHz) is delayed relative to the luma band by
///     τ. The split is complementary (H = 1 + (e^{-jωτ} - 1)·B), so τ = 0 is
///     exactly transparent;
/// (b) group-delay distortion of a cascade of second-order all-pass
///     (bridged-T) sections centred at f0: its phase, scaled by "amount" and
///     with the bulk (DC) delay removed, gives a delay bump around f0 —
///     ringing / smear of edges and chroma.
/// Both are realised as one real FIR designed by IFFT, latency fixed at
/// ~1.5 µs (the receiver re-synchronises).
pub struct GroupDelay {
    p: ParamSet,
    std: Standard,
    key: [f32; 3],
    fir: HistFir,
    neutral: bool,
    kpre: usize,
}

impl GroupDelay {
    pub fn new(std: &Standard) -> Self {
        let mut s = GroupDelay {
            p: ParamSet::new(vec![
                Param::float("chroma_ns", "Chroma delay vs luma", -500.0, 500.0, 20.0, "ns").in_group("Chroma/luma"),
                Param::float("ap_mhz", "All-pass centre", 1.0, 5.0, 3.0, "MHz").in_group("Group-delay distortion"),
                Param::float("ap_amount", "All-pass amount", 0.0, 100.0, 5.0, "%").in_group("Group-delay distortion"),
            ]),
            std: std.clone(),
            key: [f32::NAN; 3],
            fir: HistFir::new(),
            neutral: true,
            kpre: 0,
        };
        s.reset(std);
        s
    }

    fn design(&mut self) {
        use rustfft::{num_complex::Complex, FftPlanner};
        let std = &self.std;
        let fs = std.fs;
        let tau = self.p.get("chroma_ns") as f64 * 1e-9;
        let f0 = self.p.get("ap_mhz") as f64 * 1e6;
        let alpha = (self.p.get("ap_amount") as f64 / 100.0).clamp(0.0, 1.0);
        self.neutral = tau == 0.0 && alpha == 0.0;
        if self.neutral {
            return;
        }
        let (fc, w) = match std.color {
            ColorSystem::Secam => (0.5 * (std.secam_fob + std.secam_for), 1.0e6),
            _ => (std.fsc, std.chroma_bw_wide),
        };
        // chroma band shape: flat ±0.5w, raised-cosine to 0 at ±1.2w
        let band = |f: f64| {
            let d = (f - fc).abs();
            if d <= 0.5 * w {
                1.0
            } else if d >= 1.2 * w {
                0.0
            } else {
                let u = (d - 0.5 * w) / (0.7 * w);
                0.5 + 0.5 * (PI * u).cos()
            }
        };
        // all-pass section (RBJ, digital): phase = -2ω - 2·arg D(e^{jω})
        let wa = 2.0 * PI * f0 / fs;
        let al = wa.sin() / (2.0 * AP_Q);
        let a1 = -2.0 * wa.cos() / (1.0 + al);
        let a2 = (1.0 - al) / (1.0 + al);
        let ap_phase = |om: f64| {
            let re = 1.0 + a1 * om.cos() + a2 * (2.0 * om).cos();
            let im = -a1 * om.sin() - a2 * (2.0 * om).sin();
            AP_SECTIONS as f64 * (-2.0 * om - 2.0 * im.atan2(re))
        };
        // DC group delay (samples) of the cascade, removed as pure delay.
        // The removed delay is nudged (< 0.5 sample) so the scaled phase is
        // a multiple of π at Nyquist (phase(π) = -2π·S exactly): keeps the
        // response continuous there and the kernel compact.
        let eps = 1e-4;
        let tau0 = -(ap_phase(eps) - ap_phase(0.0)) / eps;
        let s2 = 2.0 * AP_SECTIONS as f64;
        let v = alpha * (tau0 - s2);
        let t_rem = alpha * tau0 + (v.round() - v);
        let nf = 4096usize;
        let mut buf = vec![Complex::new(0.0f64, 0.0); nf];
        for k in 0..=nf / 2 {
            let f = k as f64 * fs / nf as f64;
            let om = 2.0 * PI * k as f64 / nf as f64;
            let bb = band(f);
            let wt = 2.0 * PI * f * tau;
            let c = Complex::new(1.0 + (wt.cos() - 1.0) * bb, -wt.sin() * bb);
            let ph = alpha * ap_phase(om) + om * t_rem;
            let mut hk = c * Complex::new(ph.cos(), ph.sin());
            if k == nf / 2 {
                hk.im = 0.0;
            }
            buf[k] = hk;
            if k > 0 && k < nf / 2 {
                buf[nf - k] = hk.conj();
            }
        }
        FftPlanner::new().plan_fft_inverse(nf).process(&mut buf);
        let kpre = self.kpre;
        let h: Vec<f64> = (0..GD_MAX_TAPS)
            .map(|i| buf[(i as isize - kpre as isize).rem_euclid(nf as isize) as usize].re / nf as f64)
            .collect();
        let peak = h.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let mut last = kpre;
        for (i, v) in h.iter().enumerate() {
            if v.abs() > 1e-3 * peak {
                last = last.max(i);
            }
        }
        let mut taps: Vec<f32> = h[..=last].iter().map(|&v| v as f32).collect();
        // short raised-cosine fade over the last few taps
        let n = taps.len();
        let fade = 6.min(n.saturating_sub(kpre + 1));
        for j in 0..fade {
            let wgt = 0.5 + 0.5 * (PI * (j + 1) as f64 / (fade + 1) as f64).cos();
            taps[n - fade + j] *= wgt as f32;
        }
        self.fir.set(&taps);
    }
}

impl Stage for GroupDelay {
    /// Fixed pre-cursor allowance of the group-delay kernel.
    fn latency(&self) -> usize {
        self.kpre
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.key = [f32::NAN; 3];
        self.fir.clear();
        // fixed latency: 500 ns of chroma advance + band-split spread
        self.kpre = (1.5e-6 * std.fs).ceil() as usize;
    }
    fn process(&mut self, _ctx: &Ctx, b: &mut Block) {
        let key = [self.p.get("chroma_ns"), self.p.get("ap_mhz"), self.p.get("ap_amount")];
        if key != self.key {
            self.key = key;
            self.design();
        }
        if self.neutral {
            let k = self.kpre;
            self.fir.delay(&mut b.video, k);
        } else {
            self.fir.process(&mut b.video);
        }
    }
}

// ---------------------------------------------------------------------------
// 5. Amplifier non-linearity
// ---------------------------------------------------------------------------

/// Latency of the DP section (half of the 25-tap level low-pass).
const NL_LAT: usize = 12;
const NL_DM: usize = 6;

/// Fused DP kernel: y = x(n) - τ·x'(n) + τ²/2·x''(n) with the folded
/// (anti)symmetric differentiators `d1`/`d2` (2·NL_DM+1 taps, centred) and
/// τ = kv·level; `lvl` is the level at every 4th sample (one extra value
/// at the end). `ext` = [2·NL_LAT history | block]; output n is centred on
/// ext[n + NL_LAT].
fn dp_kernel(ext: &[f32], lvl: &[f32], d1: &[f32], d2: &[f32], kv: f32, out: &mut [f32]) {
    use rayon::prelude::*;
    const TB: usize = 32;
    const C: usize = 32 * 1024;
    let m = NL_DM;
    let c1: Vec<f32> = (1..=m).map(|k| d1[m + k]).collect();
    let c2: Vec<f32> = (1..=m).map(|k| d2[m + k]).collect();
    let c20 = d2[m];
    out.par_chunks_mut(C).enumerate().for_each(|(ci, o)| {
        let a0 = ci * C;
        let n = o.len();
        let mut i = 0;
        while i < n {
            let cnt = TB.min(n - i);
            let c = a0 + i + NL_LAT;
            let mut acc1 = [0.0f32; TB];
            let mut acc2 = [0.0f32; TB];
            if cnt == TB {
                let x0: &[f32; TB] = ext[c..c + TB].try_into().unwrap();
                for j in 0..TB {
                    acc2[j] = c20 * x0[j];
                }
                for k in 1..=m {
                    let p: &[f32; TB] = ext[c + k..c + k + TB].try_into().unwrap();
                    let q: &[f32; TB] = ext[c - k..c - k + TB].try_into().unwrap();
                    let (g1, g2) = (c1[k - 1], c2[k - 1]);
                    for j in 0..TB {
                        acc1[j] += g1 * (p[j] - q[j]);
                        acc2[j] += g2 * (p[j] + q[j]);
                    }
                }
                // level, linearly interpolated from the 4x-decimated values
                let md = (a0 + i) / 4;
                let mut l = [0.0f32; TB];
                for q in 0..TB / 4 {
                    let (u, v) = (lvl[md + q], lvl[md + q + 1]);
                    let st = (v - u) * 0.25;
                    for r in 0..4 {
                        l[4 * q + r] = u + st * r as f32;
                    }
                }
                let y: &mut [f32; TB] = (&mut o[i..i + TB]).try_into().unwrap();
                for j in 0..TB {
                    let t = kv * l[j];
                    y[j] = x0[j] - t * acc1[j] + 0.5 * t * t * acc2[j];
                }
            } else {
                for j in 0..cnt {
                    let cc = c + j;
                    let mut s1 = 0.0;
                    let mut s2 = c20 * ext[cc];
                    for k in 1..=m {
                        s1 += c1[k - 1] * (ext[cc + k] - ext[cc - k]);
                        s2 += c2[k - 1] * (ext[cc + k] + ext[cc - k]);
                    }
                    let nn = a0 + i + j;
                    let (u, v) = (lvl[nn / 4], lvl[(nn / 4 + 1).min(lvl.len() - 1)]);
                    let t = kv * (u + (v - u) * 0.25 * (nn % 4) as f32);
                    o[i + j] = ext[cc] - t * s1 + 0.5 * t * t * s2;
                }
            }
            i += cnt;
        }
    });
}

/// Amplifier non-linearity (memoryless transfer curve + level-dependent
/// delay):
/// * differential gain: y = v - k·v²/(2·Vw); small-signal gain 1 - k·v/Vw,
///   so chroma riding on white (Vw) is k smaller than at blanking (luma
///   whites compress by k/2 too, as in real stages);
/// * differential phase: a junction/varactor capacitance that varies with
///   bias gives a delay τ(v) = DP/(360·fsc)·v̄/Vw driven by the low-passed
///   level v̄; applied as a 2nd-order Taylor fractional delay with
///   subcarrier-exact differentiators (exactly transparent at DP = 0);
/// * white clip with a quadratic soft knee;
/// * sync crush: the negative excursion is limited (soft knee) so the sync
///   tip ends up `crush` % smaller (burst bottoms bend first);
/// * black crush: a gated black-stretch/clip in the active picture — levels
///   within `crush` % of black are pulled down onto black (C1 cubic).
///
/// All levels are absolute volts (blanking = 0 V): placed after an
/// un-clamped `ac_coupling` (whose output sits ~0.2 V low on bright
/// pictures) the clip/crush points act on the shifted signal, as a real
/// amplifier without DC restoration would.
pub struct Nonlinear {
    p: ParamSet,
    std: Standard,
    hist: Vec<f32>,
    ext: Vec<f32>,
    lp: Vec<f32>,
    d1: Vec<f32>,
    d2: Vec<f32>,
    lp_ph: [Vec<f32>; 4],
    lvl_d: Vec<f32>,
    phase: Vec<f32>,
    tmp: Vec<f32>,
    /// Active-video sample range per line (empty = no picture).
    gate: Vec<(usize, usize)>,
}

impl Nonlinear {
    pub fn new(std: &Standard) -> Self {
        let mut s = Nonlinear {
            p: ParamSet::new(vec![
                Param::float("dg", "Differential gain", 0.0, 40.0, 0.0, "%"),
                Param::float("dp", "Differential phase", -30.0, 30.0, 0.0, "°"),
                Param::float("white_clip", "White clip level", 0.6, 1.5, 1.5, "V").in_group("Clipping"),
                Param::float("knee", "Clip knee width", 0.005, 0.2, 0.04, "V").in_group("Clipping"),
                Param::float("sync_crush", "Sync crush", 0.0, 50.0, 0.0, "%").in_group("Clipping"),
                Param::float("black_crush", "Black crush", 0.0, 30.0, 0.0, "%").in_group("Clipping"),
            ]),
            std: std.clone(),
            hist: Vec::new(),
            ext: Vec::new(),
            lp: Vec::new(),
            d1: Vec::new(),
            d2: Vec::new(),
            lp_ph: Default::default(),
            lvl_d: Vec::new(),
            phase: Vec::new(),
            tmp: Vec::new(),
            gate: Vec::new(),
        };
        s.reset(std);
        s
    }
}

impl Stage for Nonlinear {
    /// Look-ahead of the differential-phase section.
    fn latency(&self) -> usize {
        NL_LAT
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.hist = vec![0.0; 2 * NL_LAT];
        let fs = std.fs;
        self.lp = dsp::lowpass(1.0e6, fs, 2 * NL_LAT + 1);
        for ph in 0..4 {
            self.lp_ph[ph] = self.lp.iter().skip(ph).step_by(4).copied().collect();
        }
        // windowed ideal differentiators (correlation form, centred), scaled
        // to be exact at the subcarrier.
        let m = NL_DM as isize;
        let win = |k: isize| {
            let x = PI * k as f64 / (m + 1) as f64;
            0.42 + 0.5 * x.cos() + 0.08 * (2.0 * x).cos()
        };
        let w_sc = 2.0 * PI * std.fsc / fs;
        let mut c1: Vec<f64> = (-m..=m)
            .map(|k| if k == 0 { 0.0 } else { win(k) * if k % 2 == 0 { -1.0 } else { 1.0 } / k as f64 })
            .collect();
        let r1: f64 = (1..=m).map(|k| 2.0 * c1[(k + m) as usize] * (w_sc * k as f64).sin()).sum();
        c1.iter_mut().for_each(|v| *v *= w_sc / r1);
        let mut c2: Vec<f64> = (-m..=m)
            .map(|k| if k == 0 { 0.0 } else { win(k) * 2.0 * if k % 2 == 0 { -1.0 } else { 1.0 } / (k * k) as f64 })
            .collect();
        let s2: f64 = c2.iter().sum();
        c2[m as usize] = -s2; // zero DC response
        let r2: f64 = c2[m as usize] + (1..=m).map(|k| 2.0 * c2[(k + m) as usize] * (w_sc * k as f64).cos()).sum::<f64>();
        c2.iter_mut().for_each(|v| *v *= -w_sc * w_sc / r2);
        self.d1 = c1.iter().map(|&v| v as f32).collect();
        self.d2 = c2.iter().map(|&v| v as f32).collect();
        self.gate = (1..=std.lines)
            .map(|l| {
                if std.row_of(l).is_some() {
                    let a = std.lead + (std.active_start * fs).round() as usize;
                    let b = (std.lead + (std.active_end * fs).round() as usize).min(std.spl);
                    (a, b)
                } else {
                    (0, 0)
                }
            })
            .collect();
    }
    fn process(&mut self, _ctx: &Ctx, b: &mut Block) {
        let x = &mut b.video;
        let len = x.len();
        let std = &self.std;
        let vw = std.v_white;

        // ---- differential phase (level-dependent delay), fixed latency ----
        self.ext.clear();
        self.ext.extend_from_slice(&self.hist);
        self.ext.extend_from_slice(x);
        let el = self.ext.len();
        self.hist.copy_from_slice(&self.ext[el - 2 * NL_LAT..]);
        let dp = self.p.get("dp") as f64;
        if dp != 0.0 {
            // τ in samples per volt of low-passed level
            let tau_full = dp / 360.0 / std.fsc * std.fs;
            let kv = (tau_full / vw as f64) as f32;
            // Level low-pass (≤ 1 MHz) evaluated every 4th sample, polyphase:
            // lvl_d[m] = Σ_p Σ_q lp[4q+p]·ext[4(m+q)+p]; the kernel
            // interpolates it linearly back to full rate.
            let nd = (len - 1) / 4 + 1;
            let np = el.div_ceil(4);
            self.phase.clear();
            self.phase.resize(4 * np, 0.0);
            {
                let (p0, r) = self.phase.split_at_mut(np);
                let (p1, r) = r.split_at_mut(np);
                let (p2, p3) = r.split_at_mut(np);
                let ch = self.ext.chunks_exact(4);
                let rem = ch.remainder();
                let mut last = 0;
                for (m, c) in ch.enumerate() {
                    p0[m] = c[0];
                    p1[m] = c[1];
                    p2[m] = c[2];
                    p3[m] = c[3];
                    last = m + 1;
                }
                for (j, &v) in rem.iter().enumerate() {
                    match j {
                        0 => p0[last] = v,
                        1 => p1[last] = v,
                        _ => p2[last] = v,
                    }
                }
            }
            self.lvl_d.clear();
            self.lvl_d.resize(nd, 0.0);
            self.tmp.resize(nd, 0.0);
            for ph in 0..4 {
                let taps = &self.lp_ph[ph];
                let src = &self.phase[ph * np..ph * np + nd + taps.len() - 1];
                if ph == 0 {
                    par_bfir(src, taps, &mut self.lvl_d);
                } else {
                    par_bfir(src, taps, &mut self.tmp);
                    self.lvl_d.iter_mut().zip(&self.tmp).for_each(|(o, v)| *o += v);
                }
            }
            let lastv = self.lvl_d[nd - 1];
            self.lvl_d.push(lastv);
            dp_kernel(&self.ext, &self.lvl_d, &self.d1, &self.d2, kv, x);
        } else {
            x.copy_from_slice(&self.ext[NL_LAT..NL_LAT + len]);
        }

        // ---- memoryless transfer curve ----
        let dg = self.p.get("dg") * 0.01;
        let wc = self.p.get("white_clip");
        let knee = self.p.get("knee").max(1e-3);
        let sc = (self.p.get("sync_crush") * 0.01).clamp(0.0, 0.5);
        let vs = std.v_sync.abs();
        let clip_on = wc < 1.5;
        if dg != 0.0 || clip_on || sc > 0.0 {
            let kq = dg / (2.0 * vw);
            // white soft clip: knee from (wc - k) to (wc + k), flat at wc
            let wa = wc - knee;
            let w2 = 2.0 * knee;
            let wq = 1.0 / (4.0 * knee);
            // sync crush: tip -vs maps to -vs(1-sc)
            let sk = (sc * vs).max(1e-6);
            let sa = vs * (1.0 - 2.0 * sc);
            let s2 = 2.0 * sk;
            let sq = 1.0 / (4.0 * sk);
            for v in x.iter_mut() {
                let mut y = *v - kq * *v * *v;
                if clip_on {
                    let d = (y - wa).clamp(0.0, w2);
                    y = y - d * d * wq - (y - wa - w2).max(0.0);
                }
                if sc > 0.0 {
                    let u = -y;
                    let d = (u - sa).clamp(0.0, s2);
                    y = -(u - d * d * sq - (u - sa - s2).max(0.0));
                }
                *v = y;
            }
        }

        // ---- black crush (gated to active picture) ----
        let bc = self.p.get("black_crush") * 0.01;
        if bc > 0.0 {
            let vb = std.v_black;
            let r = bc * (vw - vb);
            let inv = 1.0 / r;
            let spl = std.spl;
            // (v0.8.135) its window keyed from the signal's own syncs where it is crushed (a
            // late signal — a long cable's — moves it; so does this stage's own NL_LAT, which
            // before v0.8.135 put the window 12 samples early: NTSC's back porch lifted to
            // black there)
            let sh = sync_shift(std, x);
            for (l, &(a, e)) in self.gate.iter().enumerate().take(len / spl) {
                if e <= a {
                    continue;
                }
                let s0 = ((l * spl + a) as isize + sh).clamp(0, len as isize) as usize;
                let s1 = ((l * spl + e) as isize + sh).clamp(0, len as isize) as usize;
                for v in &mut x[s0..s1] {
                    let u = ((*v - vb) * inv).max(0.0);
                    if u < 1.0 {
                        *v = vb + r * u * u * (2.0 - u);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    fn run(st: &mut dyn Stage, std: &Standard, frames: &[Vec<f32>]) -> Vec<Vec<f32>> {
        let n = std.samples_per_frame() as u64;
        frames
            .iter()
            .enumerate()
            .map(|(f, v)| {
                let ctx = Ctx { std, frame: f as u64, abs_start: f as u64 * n };
                let mut b = Block { video: v.clone(), ..Block::new() };
                st.process(&ctx, &mut b);
                b.video
            })
            .collect()
    }

    /// Synthetic frame: H sync on every line, flat picture at `apl` volts.
    fn flat_frame(std: &Standard, apl: f32) -> Vec<f32> {
        let mut v = vec![0.0f32; std.samples_per_frame()];
        let sw = (std.hsync_w * std.fs) as usize;
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        for line in v.chunks_exact_mut(std.spl) {
            // (its leading edge's half-amplitude point at `lead`, as the standard's)
            line[std.lead] = 0.5 * std.v_sync;
            line[std.lead + 1..std.lead + sw].fill(std.v_sync);
            line[std.lead + a..std.lead + e].fill(apl);
        }
        v
    }

    fn sine(std: &Standard, f: f64, amp: f32, dc: f32, frames: usize) -> Vec<Vec<f32>> {
        let n = std.samples_per_frame();
        (0..frames)
            .map(|k| (0..n).map(|i| dc + amp * (2.0 * PI * f * (k * n + i) as f64 / std.fs).sin() as f32).collect())
            .collect()
    }

    /// Phase lag (rad) of y relative to sin(2πf n/fs) over a mid-frame
    /// window, and y's amplitude at f.
    fn phase_of(std: &Standard, y: &[f32], frame: usize, f: f64) -> (f64, f64) {
        let n = std.samples_per_frame();
        let (mut s, mut c) = (0.0, 0.0);
        for i in 1000..21000 {
            let t = 2.0 * PI * f * (frame * n + i) as f64 / std.fs;
            s += y[i] as f64 * t.sin();
            c += y[i] as f64 * t.cos();
        }
        (-(c.atan2(s)), 2.0 * (s * s + c * c).sqrt() / 20000.0)
    }

    #[test]
    fn ac_bounce_overshoots_and_settles() {
        let std = Standard::new(System::NtscM);
        let mut st = AcCoupling::new(&std);
        st.p.set("cutoff", 0.5);
        st.p.set("bounce", 1.0);
        let mut frames: Vec<Vec<f32>> = (0..5).map(|_| flat_frame(&std, 0.1)).collect();
        frames.extend((0..85).map(|_| flat_frame(&std, 0.6)));
        let out = run(&mut st, &std, &frames);
        let bp = |f: &Vec<f32>| {
            let l = &f[100 * std.spl..101 * std.spl];
            l[st.bp_a..st.bp_b].iter().sum::<f32>() / (st.bp_b - st.bp_a) as f32
        };
        let lv: Vec<f32> = out.iter().map(bp).collect();
        assert!(lv[4].abs() < 0.01, "settled before step {}", lv[4]);
        let mn = lv[5..20].iter().cloned().fold(1.0, f32::min);
        let mx = lv[8..60].iter().cloned().fold(-1.0, f32::max);
        assert!(mn < -0.05, "APL step pulls blanking down: {mn}");
        assert!(mx > 0.01, "servo overshoot (bounce): {mx}");
        assert!(lv[89].abs() < 0.01, "settles: {}", lv[89]);
    }

    #[test]
    fn neutral_stages_are_pure_delays() {
        let std = Standard::new(System::PalBG);
        let frames = sine(&std, 1.234e6, 0.3, 0.1, 2);
        let mut g = GroupDelay::new(&std);
        g.p.set("chroma_ns", 0.0);
        g.p.set("ap_amount", 0.0);
        let k = g.kpre;
        let o = run(&mut g, &std, &frames);
        for i in 0..1000 {
            assert_eq!(o[1][i + k], frames[1][i]);
        }
        let mut nl = Nonlinear::new(&std);
        let o = run(&mut nl, &std, &frames);
        for i in 0..1000 {
            assert_eq!(o[1][i + NL_LAT], frames[1][i]);
        }
        let mut c = Coax::new(&std);
        c.p.set("length", 0.1);
        let o = run(&mut c, &std, &frames);
        assert_eq!(o[1], frames[1]);
    }

    /// A frequency with a whole number of cycles in `phase_of`'s window (near `f`).
    fn on_window(std: &Standard, f: f64) -> f64 {
        (f * 20000.0 / std.fs).round().max(1.0) * std.fs / 20000.0
    }

    /// A stage's gain (dB) and phase lag (rad) at f, measured in its third frame.
    fn response(st: &mut dyn Stage, std: &Standard, f: f64) -> (f64, f64) {
        let o = run(st, std, &sine(std, f, 0.2, 0.0, 3));
        let (ph, a) = phase_of(std, &o[2], 2, f);
        (20.0 * (a / 0.2).log10(), ph)
    }

    /// The model's own figure at f (dB): the run by the line equations, its ends, its
    /// equaliser.
    fn model_db(c: &Coax, f: f64) -> f64 {
        let ct = &CABLES[c.p.idx("type")];
        let len = c.p.get("length") as f64;
        let (zs, zl, e) = coax_ends(&c.p, c.split);
        let eq = (c.p.get("eq_m") > EQ_OFF_M).then(|| EqSet::new(ct, c.p.get("eq_m") as f64));
        (e.ln() + line_at(ct, len, zs, zl, f).ln + eq.map_or(0.0, |q| q.ln_at(ct, f))) * DB_NP
    }

    fn coax(std: &Standard, kv: &[(&str, f32)]) -> Coax {
        let mut c = Coax::new(std);
        for &(k, v) in kv {
            c.p.set(k, v);
        }
        c
    }

    /// (v0.8.135) The level at DC exact (the divider of the loop resistance between the ends);
    /// the subcarrier's as the line equations give it — and as the readout says.
    #[test]
    fn coax_dc_gain_and_hf_loss() {
        let std = Standard::new(System::NtscM);
        let mut c = coax(&std, &[("length", 300.0)]);
        let o = run(&mut c, &std, &vec![vec![0.5f32; std.samples_per_frame()]; 3]);
        let (zs, _, e) = coax_ends(&c.p, 1);
        let want = 0.5 * e * 75.0 / (zs + 4.53 * 3.0 + 75.0);
        assert!((o[2][5000] as f64 - want).abs() < 1e-4 * want, "{} vs {}", o[2][5000], want);
        let f = std.fsc;
        let (g, _) = response(&mut c, &std, f);
        assert!((g - model_db(&c, f)).abs() < 0.05, "{g} vs {}", model_db(&c, f));
        assert!((g - c.live[coax_live::FSC] as f64).abs() < 0.05, "{g} vs the readout {}", c.live[coax_live::FSC]);
    }

    /// (v0.8.135) Each type's attenuation is its sheet's at the sheet's frequencies (the
    /// series resistance made to give it through the line equations), 100 m between 75 Ω ends
    /// loses that at video frequencies; a copper-clad steel centre loses more at 1 MHz.
    #[test]
    fn coax_types_follow_their_sheets() {
        for ct in CABLES.iter() {
            for &(f, a) in ct.pts {
                let l = ct.alpha(f * 1e6);
                assert!((l - a).abs() < 1e-9 * a, "{l} vs {a} at {f} MHz");
            }
        }
        let l5 = run_loss(&CABLES[0], 100.0, 75.0, 75.0, 5e6);
        assert!((l5 - 2.067).abs() < 0.05, "{l5}");
        let at1 = |i: usize| CABLES[i].alpha(1e6);
        assert!(at1(4) > 1.9 * at1(0), "RG-59: {} vs {}", at1(4), at1(0));
        assert!(at1(1) > 1.6 * at1(5), "RG-6: {} vs {}", at1(1), at1(5));
        assert_eq!(COAX_TYPES.len(), CABLES.len());
        assert_eq!(COAX_SHORT.len(), CABLES.len());
    }

    /// (v0.8.135) The ends set the level: an open far end doubles it, a double termination
    /// makes it two thirds, a 10 Ω driver into 75 Ω 75/85, a consumer output 1 V as
    /// calibrated. The subcarrier's phase through a run is the line's at every length (the
    /// travel a fraction of a sample: no 90° steps); a step arrives its travel time late.
    #[test]
    fn coax_ends_set_the_level_and_the_travel_time() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        let studio = coax(&std, &[]);
        let (zs, _, e) = coax_ends(&studio.p, 1);
        for (term, src, want) in [(1.0f32, 0.0f32, e * 10000.0 / (zs + 10000.0)), (2.0, 0.0, e * 37.5 / (zs + 37.5)), (0.0, 2.0, 75.0 / 85.0), (0.0, 1.0, 1.0)] {
            let mut c = coax(&std, &[("length", 0.1), ("term", term), ("source", src)]);
            let o = run(&mut c, &std, &vec![vec![0.5f32; n]; 2]);
            assert!((o[1][1000] as f64 - 0.5 * want).abs() < 2e-4, "term {term} source {src}: {}", o[1][1000]);
        }
        for len in [5.0f32, 10.0, 13.0, 20.0, 40.0, 150.0] {
            let mut c = coax(&std, &[("length", len)]);
            let (_, ph) = response(&mut c, &std, std.fsc);
            let want = -line_at(&CABLES[0], len as f64, zs, 75.0, std.fsc).ph;
            let err = dsp::wrap_pi(ph - want).to_degrees();
            assert!(err.abs() < 1.0, "{len} m: {:.1}° off", err);
        }
        let mut c = coax(&std, &[("length", 200.0)]);
        let mut x = vec![0.0f32; n];
        x[n / 2..].fill(0.5);
        let o = run(&mut c, &std, &[vec![0.0; n], x]);
        let half = o[1][n / 2 + 4000] * 0.5;
        let at = o[1].iter().position(|&v| v > half).unwrap() as f64;
        let want = n as f64 / 2.0 + 200.0 / (0.82 * C_LIGHT) * std.fs;
        assert!((at - want).abs() < 4.0, "{at} vs {want}");
    }

    /// (v0.8.135) A 50 Ω cable between 75 Ω ends: its echoes' comb as the line equations give
    /// it, the ghost a round trip after the picture; a 10 Ω driver into an open cable rings at
    /// its quarter wave, vf·c / 4ℓ — on both sides of the echoes' fold (before v0.8.135 at
    /// fs / 2m: whole samples, 13–20 m all on the subcarrier).
    #[test]
    fn coax_mismatch_echoes_and_rings() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        let mut c = coax(&std, &[("type", 2.0), ("length", 150.0)]);
        for f in [0.3e6, 1.0e6, 1.7e6, 2.5e6] {
            let f = on_window(&std, f);
            let (g, _) = response(&mut c, &std, f);
            assert!((g - model_db(&c, f)).abs() < 0.1, "RG-58 at {f}: {g} vs {}", model_db(&c, f));
        }
        assert!(c.rho > 0.04 && c.echo_m > 1);
        let mut x = vec![0.0f32; n];
        x[n / 2..n / 2 + 3].fill(0.5);
        let o = run(&mut c, &std, &[vec![0.0; n], x]);
        let rt = 2.0 * 150.0 / (0.66 * C_LIGHT) * std.fs;
        let peak = |a: usize, b: usize| (a..b).max_by(|&i, &j| o[1][i].total_cmp(&o[1][j])).unwrap();
        let p1 = peak(n / 2, n / 2 + 200);
        let p2 = peak(p1 + 20, p1 + 400);
        assert!(((p2 - p1) as f64 - rt).abs() < 2.0, "the ghost {} samples later, the round trip {rt}", p2 - p1);
        for len in [12.0f32, 13.0, 20.0, 30.0] {
            let mut c = coax(&std, &[("length", len), ("source", 2.0), ("term", 1.0)]);
            let fq = 0.82 * C_LIGHT / (4.0 * len as f64);
            let g: Vec<f64> = [0.85, 1.0, 1.15].iter().map(|k| response(&mut c, &std, on_window(&std, fq * k)).0).collect();
            assert!(g[1] > g[0] + 3.0 && g[1] > g[2] + 3.0, "{len} m: {g:?} around {fq}");
            let want = model_db(&c, on_window(&std, fq));
            assert!((g[1] - want).abs() < 0.5, "{len} m at {fq}: {} vs {want}", g[1]);
        }
    }

    /// (v0.8.135) A long thin run settles as an RC line (the line equations; before v0.8.135
    /// a quadrature model lost 2–3 dB too much there), its far tail kept exact (42 % of RG-179
    /// 1 km's DC lies past 45 µs); the echoes' low frequencies right (a 10 Ω driver into
    /// 300 m open: before v0.8.135 its 16-tap round trip made the resonance 4 dB too strong).
    #[test]
    fn coax_long_runs_settle_as_lines() {
        let std = Standard::new(System::NtscM);
        // (1 km into an open end from a 10 Ω driver: the echoes' round trip is its design's
        // minimum phase, exact at the subcarrier — its comb within ±0.6 dB between)
        for (kv, tol) in [(&[("type", 3.0f32), ("length", 300.0)][..], 0.3), (&[("type", 3.0), ("length", 1000.0), ("term", 1.0)], 0.3), (&[("type", 4.0), ("length", 1000.0)], 0.3), (&[("length", 300.0), ("source", 2.0), ("term", 1.0)], 0.3), (&[("length", 1000.0), ("source", 2.0), ("term", 1.0)], 0.6)] {
            let mut c = coax(&std, kv);
            for f in [15.7e3, 50e3, 100e3, 205e3, 400e3, 1e6, 3e6, 5e6] {
                let f = on_window(&std, f);
                let (g, _) = response(&mut c, &std, f);
                let want = model_db(&c, f);
                // (where the model is under −30 dB the split's block means leak; under −40 dB)
                if want > -30.0 {
                    assert!((g - want).abs() < tol, "{kv:?} at {f}: {g} vs {want}");
                } else {
                    assert!(g < -30.0, "{kv:?} at {f}: {g} vs {want}");
                }
            }
            let o = run(&mut c, &std, &vec![vec![0.3f32; std.samples_per_frame()]; 3]);
            let want = 0.3 * 10f64.powf(model_db(&c, 0.0) / 20.0);
            assert!((o[2][9000] as f64 - want).abs() < 1e-3 * want, "{kv:?}: DC {} vs {want}", o[2][9000]);
        }
    }

    /// (v0.8.135) The equaliser set for the run brings the subcarrier back (a studio one flat
    /// to 5 MHz); set for twice the length it peaks it; a long-run one at its limit is down at
    /// 5 MHz (its roll-off); an equaliser set far too long on a thin cable clips at its rails.
    #[test]
    fn coax_equaliser_in_metres() {
        let std = Standard::new(System::NtscM);
        let f = std.fsc;
        for (eq, lo, hi) in [(300.0f32, -0.3, 0.3), (600.0, 2.0, 30.0)] {
            let mut c = coax(&std, &[("length", 300.0), ("eq_m", eq)]);
            let (g, _) = response(&mut c, &std, f);
            assert!(g > lo && g < hi, "eq {eq} m: {g} dB");
        }
        let mut c = coax(&std, &[("length", 100.0), ("eq_m", 100.0)]);
        let (g5, _) = response(&mut c, &std, on_window(&std, 5e6));
        assert!(g5.abs() < 0.1, "a studio equaliser at 5 MHz: {g5}");
        let mut c = coax(&std, &[("type", 3.0), ("length", 300.0), ("eq_m", 300.0)]);
        let (g1, _) = response(&mut c, &std, on_window(&std, 1e6));
        let (g5, _) = response(&mut c, &std, on_window(&std, 5e6));
        assert!(g1.abs() < 1.0 && g5 < g1 - 2.0, "the long run's equaliser: {g1} at 1 MHz, {g5} at 5 MHz");
        assert!(c.live[coax_live::EQ_LIMIT] > 0.0);
        let mut c = coax(&std, &[("type", 3.0), ("length", 30.0), ("eq_m", 300.0)]);
        let fr: Vec<f32> = (0..std.samples_per_frame()).map(|i| if (i / 7) % 2 == 0 { 0.7 } else { -0.3 }).collect();
        let o = run(&mut c, &std, &[fr.clone(), fr]);
        let pk = o[1].iter().fold(0.0f32, |m, v| m.max(v.abs()));
        assert!(pk <= CLIP_L && c.live[coax_live::PEAK] > CLIP_A, "{pk}, peak before the rails {}", c.live[coax_live::PEAK]);
    }

    /// (v0.8.135) A ground loop's 100 mA (RMS) through 100 m of RG-59's shield, divided as the
    /// signal is; the readout's peak-to-peak; the equaliser's low-frequency gain on it; the
    /// waveform's odd harmonics (the mains' through capacitances: no even ones).
    #[test]
    fn coax_ground_loop_hum() {
        let std = Standard::new(System::PalBG);
        let n = std.samples_per_frame();
        let pp = |c: &mut Coax| {
            let o = run(c, &std, &vec![vec![0.0f32; n]; 3]);
            let (mn, mx) = o[2].iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
            (mx - mn) as f64 * 1e3
        };
        let mut c = coax(&std, &[("length", 100.0), ("hum_ma", 100.0)]);
        let got = pp(&mut c);
        let (zs, _, _) = coax_ends(&c.p, 1);
        let (rms, wpp) = loop_wave_rms_pp();
        let want = 0.1 / rms * wpp * 1.25 * 75.0 / (zs + 4.53 + 75.0) * 1e3;
        assert!((got / want - 1.0).abs() < 0.03, "{got} mV p-p vs {want}");
        assert!((c.live[coax_live::HUM_MV] as f64 / want - 1.0).abs() < 1e-3);
        assert_eq!(c.live[coax_live::MAINS], 50.0);
        let mut a = coax(&std, &[("type", 4.0), ("length", 1000.0), ("hum_ma", 30.0)]);
        let mut b = coax(&std, &[("type", 4.0), ("length", 1000.0), ("hum_ma", 30.0), ("eq_m", 1000.0)]);
        let (ha, hb) = (pp(&mut a), pp(&mut b));
        let want = (150.0 + 169.3) / 150.0;
        assert!((hb / ha / want - 1.0).abs() < 0.03, "the equaliser's gain on the hum: {} vs {want}", hb / ha);
        let h = |k: f64| {
            let (s, c) = (0..3600).fold((0.0, 0.0), |(s, c), i| {
                let th = 2.0 * PI * i as f64 / 3600.0;
                (s + loop_wave(th) * (k * th).sin(), c + loop_wave(th) * (k * th).cos())
            });
            (s * s + c * c).sqrt() / 1800.0
        };
        assert!(h(2.0) < 1e-9 && h(4.0) < 1e-9 && (h(5.0) - 0.2).abs() < 1e-9 && (h(3.0) - 0.06).abs() < 1e-9);
    }

    /// (v0.8.135) The cable sample by sample (a feedback loop's) is the cable a frame at a
    /// time, bit for bit — through a setting's change too.
    #[test]
    fn coax_tick_matches_process() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let n = std.samples_per_frame();
            let src: Vec<Vec<f32>> = (0..3).map(|f| (0..n).map(|i| (0.35 + 0.3 * ((i * 7 + f * 13) as f32 * 0.01).sin() + if i % 455 < 30 { -0.6 } else { 0.0 }) * (1.0 + 0.2 * ((i / 1000) % 3) as f32)).collect()).collect();
            let cases: &[&[(&str, f32)]] = &[
                &[("length", 0.1)],
                &[("length", 2.0)],
                &[("length", 300.0)],
                &[("type", 3.0), ("length", 1000.0), ("term", 1.0)],
                &[("type", 2.0), ("length", 150.0)],
                &[("length", 12.0), ("source", 2.0), ("term", 1.0)],
                &[("length", 30.0), ("source", 1.0), ("term", 1.0), ("hum_ma", 200.0)],
                &[("type", 3.0), ("length", 30.0), ("eq_m", 300.0)],
            ];
            for kv in cases {
                let (mut a, mut b) = (coax(&std, kv), coax(&std, kv));
                for (f, x) in src.iter().enumerate() {
                    if f == 2 {
                        let l = a.p.get("length") * 1.1;
                        a.p.set("length", l);
                        b.p.set("length", l);
                    }
                    let ctx = Ctx { std: &std, frame: f as u64, abs_start: (f * n) as u64 };
                    let mut blk = Block { video: x.clone(), ..Block::new() };
                    a.process(&ctx, &mut blk);
                    assert!(b.tick_begin(&ctx, n));
                    let y: Vec<f32> = x.iter().enumerate().map(|(t, &v)| b.tick(t, v)).collect();
                    b.tick_end();
                    let bad = blk.video.iter().zip(&y).position(|(p, q)| p.to_bits() != q.to_bits());
                    assert!(bad.is_none(), "{sys:?} {kv:?} frame {f}: sample {bad:?} {:?} vs {:?}", bad.map(|i| blk.video[i]), bad.map(|i| y[i]));
                }
            }
        }
    }

    /// (v0.8.135) A physical patch cable's link: two cables on one output (a T-piece) get two
    /// thirds of the level each; a feedback path's sample taken off the travel time.
    #[test]
    fn coax_link_split_and_lead() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        let mut c = coax(&std, &[("length", 0.1)]);
        c.set_link(2, 0);
        let o = run(&mut c, &std, &vec![vec![0.5f32; n]; 2]);
        let (zs, _, e) = coax_ends(&c.p, 1);
        let zo = 75.0;
        let want = 0.5 * e * zo / (zs + zo) * 75.0 / (zs * zo / (zs + zo) + 75.0);
        assert!((o[1][1000] as f64 - want).abs() < 2e-4 && (want / 0.5 - 2.0 / 3.0).abs() < 0.01, "{} vs {want}", o[1][1000]);
        let (mut a, mut b) = (coax(&std, &[("length", 100.0)]), coax(&std, &[("length", 100.0)]));
        b.set_link(1, 1);
        let (_, pa) = response(&mut a, &std, std.fsc);
        let (_, pb) = response(&mut b, &std, std.fsc);
        let d = dsp::wrap_pi(pa - pb - PI / 2.0).to_degrees();
        assert!(d.abs() < 0.5, "a sample of the travel off: {d}°");
    }

    /// (v0.8.135) Bode's phase of a minimum-phase magnitude: one pole −45° at its corner, a
    /// 2nd-order Butterworth −90°.
    #[test]
    fn analog_phase_of_poles() {
        let p1 = analog_phase(|f| -0.5 * (1.0 + (f / 1e6).powi(2)).ln(), 1e6).to_degrees();
        let p2 = analog_phase(|f| -0.5 * (1.0 + (f / 1e6).powi(4)).ln(), 1e6).to_degrees();
        assert!((p1 + 45.0).abs() < 0.1 && (p2 + 90.0).abs() < 0.1, "{p1} {p2}");
    }

    /// (v0.8.135) A late signal (a long cable's 60 samples): the servo clamp reads its back
    /// porch where it is, and the black crush's window stays on its picture (before, the
    /// crush lifted the back porch to black).
    #[test]
    fn clamps_and_gates_follow_a_late_sync() {
        let std = Standard::new(System::NtscM);
        let late = |v: &Vec<f32>, k: usize| -> Vec<f32> {
            let n = v.len();
            (0..n).map(|i| v[(i + n - k) % n]).collect()
        };
        let mut fr = flat_frame(&std, 0.5);
        for line in fr.chunks_exact_mut(std.spl) {
            line[std.spl - 60..std.spl - 10].fill(0.4);
        }
        assert_eq!(sync_shift(&std, &fr), 0);
        assert_eq!(sync_shift(&std, &late(&fr, 60)), 60);
        // the standard's own syncs (their edges' rise, the burst, a picture): on the grid
        for sys in [System::NtscM, System::PalBG, System::SecamL] {
            let sd = Standard::new(sys);
            let mut v = vec![0.0f32; sd.samples_per_frame()];
            for (i, li) in sd.line_table(0).iter().enumerate() {
                for k in 0..sd.spl {
                    let t = sd.t_of(k as f64);
                    let w = |p: Pulse| match p {
                        Pulse::HSync => sd.hsync_w,
                        Pulse::Eq => sd.eq_w,
                        Pulse::Broad => sd.broad_w,
                        Pulse::None => 0.0,
                    };
                    let pulse = |t: f64, pw: f64| dsp::rc_step(t, sd.sync_rise) - dsp::rc_step(t - pw, sd.sync_rise);
                    let mut y = sd.v_sync as f64 * (pulse(t, w(li.first)) + pulse(t - 0.5 / sd.fh, w(li.second)));
                    let b0 = sd.burst_start;
                    y += (dsp::rc_step(t - b0, sd.burst_rise) - dsp::rc_step(t - b0 - 9.0 / sd.fsc, sd.burst_rise)) * 0.143 * (2.0 * PI * sd.fsc * t).sin();
                    if li.video.is_some() {
                        y += (dsp::rc_step(t - sd.active_start, sd.blank_rise) - dsp::rc_step(t - sd.active_end, sd.blank_rise)) * 0.6;
                    }
                    v[i * sd.spl + k] = y as f32;
                }
            }
            assert_eq!(sync_shift(&sd, &v), 0, "{sys:?}");
            assert_eq!(sync_shift(&sd, &late(&v, 37)), 37, "{sys:?}");
        }
        let bp = |o: &Vec<f32>, k: usize, st: &AcCoupling| {
            let l = &o[100 * std.spl + k..101 * std.spl + k];
            l[st.bp_a..st.bp_b].iter().sum::<f32>() / (st.bp_b - st.bp_a) as f32
        };
        let mut out = Vec::new();
        for k in [0usize, 60] {
            let mut st = AcCoupling::new(&std);
            st.p.set("cutoff", 0.5);
            st.p.set("bounce", 1.0);
            let frames: Vec<Vec<f32>> = (0..40).map(|_| late(&fr, k)).collect();
            let o = run(&mut st, &std, &frames);
            out.push(bp(&o[39], k, &st));
        }
        assert!((out[0] - out[1]).abs() < 2e-3 && out[0].abs() < 0.01, "{out:?}");
        let mut nl = Nonlinear::new(&std);
        nl.p.set("black_crush", 30.0);
        let x = late(&fr, 60);
        let o = run(&mut nl, &std, &[x.clone(), x]);
        let a = 100 * std.spl + 60 + NL_LAT + std.lead + ((std.active_start - 1.0e-6) * std.fs) as usize;
        assert!(o[1][a].abs() < 1e-4, "the back porch {}", o[1][a]);
    }

    #[test]
    fn chroma_delay_and_dp() {
        let std = Standard::new(System::NtscM);
        let f = std.fsc;
        let s = sine(&std, f, 0.1, 0.0, 2);
        let mut g = GroupDelay::new(&std);
        g.p.set("chroma_ns", 200.0);
        g.p.set("ap_amount", 0.0);
        let o = run(&mut g, &std, &s);
        let (p0, _) = phase_of(&std, &s[1], 1, f);
        let (p1, a) = phase_of(&std, &o[1], 1, f);
        let want = 2.0 * PI * f * (200e-9 + g.kpre as f64 / std.fs);
        let d = dsp::wrap_pi(p1 - p0 - want);
        assert!(d.abs() < 0.02 && (a - 0.1).abs() < 0.002, "phase err {d} amp {a}");
        // DP: 10° lag on white, none at blanking
        for (dc, lag) in [(0.0f32, 0.0), (std.v_white, 10.0)] {
            let s = sine(&std, f, 0.05, dc, 2);
            let mut nl = Nonlinear::new(&std);
            nl.p.set("dp", 10.0);
            let o = run(&mut nl, &std, &s);
            let (p0, _) = phase_of(&std, &s[1], 1, f);
            let (p1, a) = phase_of(&std, &o[1], 1, f);
            let d = dsp::wrap_pi(p1 - p0 - 2.0 * PI * f * NL_LAT as f64 / std.fs).to_degrees();
            assert!((d - lag).abs() < 0.3 && (a - 0.05).abs() < 0.001, "dc {dc}: dp {d}° amp {a}");
        }
    }
}
