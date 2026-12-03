//! Phosphor afterglow (CRT persistence) and the Afterglow module.
//!
//! What a CRT phosphor does with the beam's energy, pixel by pixel:
//!
//! * **Two decay laws** (the classic phosphor literature sorts screens by
//!   them): activator transitions inside one ion (Mn²⁺ in willemite P1 /
//!   P39, the Mn fluorides P12 / P19 / P26, Eu³⁺ in the P22 red, Tb³⁺ in
//!   P43) decay **exponentially**; zinc-sulphide phosphors (ZnS:Ag, ZnS:Cu,
//!   (Zn,Cd)S:Cu — P2, P4, P7's yellow layer, P11, P20, P31, the P22 green
//!   and blue) emit by electron–hole recombination through traps and decay
//!   by an **inverse power law**: a bright flash, then a long faint tail.
//!   The power law is modelled as n-th order kinetics, dn/dt = −nᵏ/τ: stored
//!   charge n, light −dn/dt, which gives I(t) ∝ (1 + (k−1)·n₀ᵏ⁻¹·t/τ)^−m with
//!   m = k/(k−1) — the measured t^−m tail (m ≈ 1.1–2) and the real
//!   intensity dependence: a bright excitation fades faster at first than a
//!   dim one (more charge recombines faster).
//! * **Several components** per screen, each with its own law, time, weight
//!   and colour: the cascade screens (P7: a blue-white ZnS:Ag flash over a
//!   long yellow (Zn,Cd)S:Cu glow; P14; P2) change colour as they fade.
//! * **Saturation**: each excitation fills what is left of the traps /
//!   activators (x += g·(1 − s·x)), so a beam held on one place does not
//!   brighten without limit.
//! * **Scan timing**: each row is excited when the beam passes it (its line
//!   in the frame, interlaced fields half a frame apart), and what is shown
//!   for a frame is the light emitted during that frame (a camera filming the
//!   screen, as Scanimate's did; *Exposure* shortens its shutter: a fast
//!   phosphor then shows the band the beam just drew).
//! * **Gun gamma**: the drive is the gamma-encoded video; the beam current,
//!   the light and the decay are in linear light; the result is encoded back
//!   (so a trail at 5 % of the light still reads ~25 % on the signal, as a
//!   camera pointed at the tube sees it).
//! * **Halation**: part of the light scatters in the faceplate glass (a
//!   soft halo around bright trails).
//!
//! Decay figures (time to 10 %, colour, law) after the JEDEC / RCA phosphor
//! tables (e.g. P1 ≈ 20–24 ms exponential; P11 ≈ 0.01–2 ms; P26 > 1 s;
//! P7 dual blue-white short / yellow long, power law).
//!
//! `Phosphor` is the reusable model (state + one frame step); `Afterglow`
//! is the patch module around it.

use super::digital::{picfx_with, Blur, Effect, FxCtx, Img};
use crate::patch::{port, Category, Module};
use crate::stage::Param;
use crate::standard::Standard;
use rayon::prelude::*;

/// One emission component of a phosphor screen.
#[derive(Clone, Copy, Debug)]
pub struct Comp {
    /// Share of the energy (the weights of a screen add up to 1).
    pub w: f32,
    /// Time to 10 % of the light after a full excitation (ms).
    pub t10_ms: f32,
    /// Power-law exponent m of the tail (I ∝ t^−m); 0 = exponential.
    pub m: f32,
    /// Emission colour (linear RGB).
    pub col: [f32; 3],
}

const fn exp_c(w: f32, t10_ms: f32, col: [f32; 3]) -> Comp {
    Comp { w, t10_ms, m: 0.0, col }
}
const fn pow_c(w: f32, t10_ms: f32, m: f32, col: [f32; 3]) -> Comp {
    Comp { w, t10_ms, m, col }
}

// emission colours (linear RGB, roughly the dominant wavelengths)
const GREEN_525: [f32; 3] = [0.22, 1.0, 0.28];
const YGREEN_545: [f32; 3] = [0.55, 1.0, 0.22];
const YGREEN_555: [f32; 3] = [0.75, 1.0, 0.18];
const BLUEWHITE: [f32; 3] = [0.42, 0.55, 1.0];
const BLUE_450: [f32; 3] = [0.18, 0.36, 1.0];
const BLUEGREEN: [f32; 3] = [0.25, 1.0, 0.8];
const YELLOW_560: [f32; 3] = [1.0, 0.85, 0.15];
const YELLOW_W: [f32; 3] = [1.0, 0.9, 0.5];
const ORANGE_595: [f32; 3] = [1.0, 0.55, 0.08];
const RED: [f32; 3] = [1.0, 0.0, 0.0];
const GRN: [f32; 3] = [0.0, 1.0, 0.0];
const BLU: [f32; 3] = [0.0, 0.0, 1.0];

/// A screen type: its components (luma-excited, monochrome tube) and, for a
/// colour screen, one list per gun (R, G, B).
pub struct Screen {
    pub name: &'static str,
    pub mono: &'static [Comp],
    pub rgb: Option<[&'static [Comp]; 3]>,
}

const P22_R: [Comp; 1] = [exp_c(1.0, 1.5, RED)];
const P22_G: [Comp; 1] = [pow_c(1.0, 0.06, 1.6, GRN)];
const P22_B: [Comp; 1] = [pow_c(1.0, 0.03, 1.8, BLU)];

/// The screens (the module's *Phosphor* list; index = stored value; the
/// last entry, Custom, is built from the module's settings).
pub const SCREENS: &[Screen] = &[
    Screen { name: "P1 green, medium (willemite, oscilloscopes)", mono: &[exp_c(1.0, 24.0, GREEN_525)], rgb: None },
    Screen { name: "P2 blue-green / green, long (radar)", mono: &[pow_c(0.6, 0.05, 1.25, BLUEGREEN), pow_c(0.4, 60.0, 1.15, GREEN_525)], rgb: None },
    Screen { name: "P4 white, medium (B&W TV)", mono: &[pow_c(0.45, 0.06, 2.0, BLUE_450), pow_c(0.55, 0.5, 1.6, YELLOW_W)], rgb: None },
    Screen { name: "P7 blue-white flash, long yellow glow (radar)", mono: &[exp_c(0.5, 0.05, BLUEWHITE), pow_c(0.5, 120.0, 1.1, YELLOW_560)], rgb: None },
    Screen { name: "P11 blue, short (photographic scopes)", mono: &[pow_c(1.0, 0.03, 2.0, BLUE_450)], rgb: None },
    Screen { name: "P12 orange, medium-long", mono: &[exp_c(1.0, 200.0, ORANGE_595)], rgb: None },
    Screen { name: "P19 orange, very long (radar)", mono: &[exp_c(1.0, 700.0, ORANGE_595)], rgb: None },
    Screen { name: "P20 yellow-green, short", mono: &[pow_c(1.0, 1.0, 1.8, YGREEN_555)], rgb: None },
    Screen { name: "P22 colour TV (R Y2O2S:Eu, G ZnS:Cu, B ZnS:Ag)", mono: &[exp_c(1.0 / 3.0, 1.5, RED), pow_c(1.0 / 3.0, 0.06, 1.6, GRN), pow_c(1.0 / 3.0, 0.03, 1.8, BLU)], rgb: Some([&P22_R, &P22_G, &P22_B]) },
    Screen { name: "P26 orange, very long (> 1 s)", mono: &[exp_c(1.0, 1500.0, ORANGE_595)], rgb: None },
    Screen { name: "P31 green, short (oscilloscopes)", mono: &[pow_c(1.0, 0.04, 1.4, [0.4, 1.0, 0.25])], rgb: None },
    Screen { name: "P39 green, long (willemite + As, displays)", mono: &[exp_c(1.0, 150.0, GREEN_525)], rgb: None },
    Screen { name: "P43 yellow-green, medium (Gd2O2S:Tb)", mono: &[exp_c(1.0, 1.5, YGREEN_545)], rgb: None },
    Screen { name: "Custom (flash + glow below)", mono: &[], rgb: None },
];

const CUSTOM: usize = 13;
const COLOURS: &[&str] = &["Green (525 nm)", "Yellow-green (555 nm)", "Yellow (560 nm)", "Orange (595 nm)", "Blue (450 nm)", "Blue-white", "White"];
const COLOUR_RGB: [[f32; 3]; 7] = [GREEN_525, YGREEN_555, YELLOW_560, ORANGE_595, BLUE_450, BLUEWHITE, [1.0, 1.0, 1.0]];

/// log2(x) for x > 0 (relative error ≈ 1e-6; the series of atanh around
/// the mantissa: no libm call, vectorises).
#[inline(always)]
pub(crate) fn fast_log2(x: f32) -> f32 {
    let bits = x.to_bits();
    let e = ((bits >> 23) & 0xff) as i32 - 127;
    let m = f32::from_bits((bits & 0x007f_ffff) | 0x3f80_0000);
    // m in [1, 2): ln m = 2·atanh(t), t = (m − 1)/(m + 1) ≤ 1/3
    let t = (m - 1.0) / (m + 1.0);
    let t2 = t * t;
    let ln = 2.0 * t * (1.0 + t2 * (1.0 / 3.0 + t2 * (1.0 / 5.0 + t2 * (1.0 / 7.0 + t2 * (1.0 / 9.0)))));
    e as f32 + ln * std::f32::consts::LOG2_E
}

/// 2^x (relative error ≈ 1e-5; x clamped to the f32 range).
#[inline(always)]
pub(crate) fn fast_exp2(x: f32) -> f32 {
    let x = x.clamp(-126.0, 126.0);
    let i = x.floor();
    let f = (x - i) * std::f32::consts::LN_2;
    // e^f, f in [0, ln 2): Taylor to f⁷
    let p = 1.0 + f * (1.0 + f * (0.5 + f * (1.0 / 6.0 + f * (1.0 / 24.0 + f * (1.0 / 120.0 + f * (1.0 / 720.0 + f * (1.0 / 5040.0)))))));
    p * f32::from_bits(((i as i32 + 127) as u32) << 23)
}

/// x^y for x > 0 (fast; see `fast_log2`, `fast_exp2`).
#[inline(always)]
pub(crate) fn fast_pow(x: f32, y: f32) -> f32 {
    fast_exp2(y * fast_log2(x))
}

/// A gamma curve as a table: `dec` = v^γ for v in [0, 2] (linear
/// interpolation on 4096 steps), `enc` = l^(1/γ) indexed by √l for l in
/// [0, 4] (smooth there: no infinite slope at 0). (Faster than powers in
/// the per-pixel loops.)
pub(crate) struct GammaLut {
    gamma: f32,
    // (v0.8.158) fixed-size tables: `i + 1 ≤ N` is then provably in range, so `dec` / `enc`
    // carry no bounds checks (same entries, same arithmetic)
    dec: Box<[f32; Self::N + 1]>,
    enc: Box<[f32; Self::N + 1]>,
}

impl GammaLut {
    const N: usize = 4096;
    pub(crate) fn new(gamma: f32) -> Self {
        let n = Self::N;
        let mut dec = Box::new([0f32; Self::N + 1]);
        let mut enc = Box::new([0f32; Self::N + 1]);
        for i in 0..=n {
            dec[i] = (2.0 * i as f32 / n as f32).powf(gamma);
            // √l = s in [0, 2]: l^(1/γ) = s^(2/γ)
            enc[i] = (2.0 * i as f32 / n as f32).powf(2.0 / gamma);
        }
        GammaLut { gamma, dec, enc }
    }
    pub(crate) fn gamma(&self) -> f32 {
        self.gamma
    }
    /// v^γ (v clamped to [0, 2]).
    #[inline(always)]
    pub(crate) fn dec(&self, v: f32) -> f32 {
        let x = v.clamp(0.0, 2.0) * (Self::N as f32 * 0.5);
        let i = (x as usize).min(Self::N - 1);
        let f = x - i as f32;
        self.dec[i] + f * (self.dec[i + 1] - self.dec[i])
    }
    /// l^(1/γ) (l clamped to [0, 4]).
    #[inline(always)]
    pub(crate) fn enc(&self, l: f32) -> f32 {
        let x = l.clamp(0.0, 4.0).sqrt() * (Self::N as f32 * 0.5);
        let i = (x as usize).min(Self::N - 1);
        let f = x - i as f32;
        self.enc[i] + f * (self.enc[i + 1] - self.enc[i])
    }
}

/// A component ready to run: decay constants in seconds.
#[derive(Clone, Copy, Debug)]
struct Rt {
    w: f32,
    /// Exponential: time constant (s). Power law: τ of dn/dt = −nᵏ/τ.
    tau: f32,
    /// Power law: a = k − 1 = 1 / (m − 1); 0 = exponential.
    a: f32,
    col: [f32; 3],
}

impl Rt {
    /// From a table component and a persistence scale.
    fn of(c: &Comp, scale: f32) -> Self {
        let t10 = (c.t10_ms * 1e-3 * scale).max(1e-7);
        if c.m <= 1.0 {
            Rt { w: c.w, tau: t10 / std::f32::consts::LN_10, a: 0.0, col: c.col }
        } else {
            // n-th order kinetics from a full excitation (n = 1):
            // I(t) / I(0) = (1 + a·t/τ)^−m = 0.1 at t10
            let a = 1.0 / (c.m - 1.0);
            let tau = t10 * a / (10f32.powf(1.0 / c.m) - 1.0);
            Rt { w: c.w, tau, a, col: c.col }
        }
    }
}

/// The settings of one frame step.
#[derive(Clone, Copy, Debug)]
pub struct Drive {
    /// Frame period (s).
    pub period: f32,
    /// Camera shutter: the light of the last `exposure` × period of the
    /// frame is what the frame shows (1 = all of it).
    pub exposure: f32,
    /// Saturation: x += g·(1 − sat·x).
    pub sat: f32,
}

/// A phosphor screen's state: per component (and per gun on a colour
/// screen) a plane of stored energy / charge.
pub struct Phosphor {
    /// The components to run: (gun, component).
    comps: Vec<(usize, Rt)>,
    /// Guns: 1 (luma-excited monochrome screen) or 3 (R, G, B).
    nch: usize,
    /// Per component: the stored energy / charge of every pixel.
    st: Vec<Vec<f32>>,
    // (v0.8.158) (the full-frame `em` scratch plane is gone: a row's light goes into the
    // picture as soon as it is computed, `step`)
    npix: usize,
    /// Monochrome screen: the light of steady full excitation per channel
    /// (to scale the brightest channel of the emission colour to 1).
    norm: [f32; 3],
}

/// The charge of a power-law component below which it counts as empty
/// (its xᵃ would underflow).
const X_MIN: f32 = 1e-12;

impl Phosphor {
    /// A screen of components: `mono` (one gun, luma) or `rgb` (three guns,
    /// each its own list); persistence scaled by `scale`.
    pub fn new(mono: &[Comp], rgb: Option<[&[Comp]; 3]>, scale: f32) -> Self {
        let (comps, nch): (Vec<(usize, Rt)>, usize) = match rgb {
            Some(l) => ((0..3).flat_map(|g| l[g].iter().map(move |c| (g, Rt::of(c, scale)))).collect(), 3),
            None => (mono.iter().map(|c| (0, Rt::of(c, scale))).collect(), 1),
        };
        let mut norm = [1.0f32; 3];
        if nch == 1 {
            let mut s = [0.0f32; 3];
            for (_, c) in &comps {
                for (k, v) in s.iter_mut().enumerate() {
                    *v += c.w * c.col[k];
                }
            }
            let mx = s.iter().cloned().fold(0.0, f32::max).max(1e-6);
            norm = [1.0 / mx; 3];
        }
        Phosphor { comps, nch, st: Vec::new(), npix: 0, norm }
    }

    /// Change the persistence of a running screen (the state stays when the
    /// components are the same in number).
    pub fn rescale(&mut self, mono: &[Comp], rgb: Option<[&[Comp]; 3]>, scale: f32) {
        let st = std::mem::take(&mut self.st);
        let npix = self.npix;
        *self = Phosphor::new(mono, rgb, scale);
        if st.len() == self.comps.len() {
            self.st = st;
            self.npix = npix;
        }
    }

    /// Clear the stored light.
    pub fn clear(&mut self) {
        for p in self.st.iter_mut() {
            p.iter_mut().for_each(|v| *v = 0.0);
        }
    }

    /// Guns: 1 = luma-excited screen (`step` takes one excitation plane),
    /// 3 = R, G, B.
    pub fn guns(&self) -> usize {
        self.nch
    }

    /// One frame: `exc` = beam excitation per gun (linear, 1 = full) of a
    /// `w` × `h` picture, `row_t(y)` = when the beam scans row y (fraction
    /// of the period). Writes the light the frame shows (linear RGB, a
    /// steady full excitation = 1 on the brightest channel) into `out`.
    ///
    /// Per row the frame splits at the scan time te and at the shutter's
    /// opening w0 into: [0, te) decay, excitation at te, [te, 1) decay, each
    /// part counted when the shutter is open. Exponential parts multiply by
    /// a per-row factor; power-law parts use yᵃ-linearity: with y = x^(−a),
    /// dn/dt = −nᵏ/τ becomes y(t) = y₀ + a·t/τ, so a decay is one add and
    /// two powers. The inner loops are branch-free (vectorise).
    pub fn step(&mut self, exc: &[&[f32]], w: usize, h: usize, row_t: &(dyn Fn(usize) -> f32 + Sync), dr: Drive, out: &mut [Vec<f32>; 3]) {
        let npix = w * h;
        if self.npix != npix || self.st.len() != self.comps.len() || self.st.iter().any(|p| p.len() != npix) {
            self.st = vec![vec![0.0; npix]; self.comps.len()];
            self.npix = npix;
        }
        for o in out.iter_mut() {
            o.clear();
            o.resize(npix, 0.0);
        }
        let t = dr.period.max(1e-4);
        let expo = dr.exposure.clamp(0.01, 1.0);
        let w0 = 1.0 - expo;
        let gain = 1.0 / expo;
        let sat = dr.sat.max(0.0);
        // per row: the four pieces (s): [0, te) closed / open, [te, 1)
        // closed / open
        let pieces: Vec<[f32; 4]> = (0..h)
            .map(|y| {
                let te = row_t(y).clamp(0.0, 0.999_999);
                let seg = |a: f32, b: f32| (b - a).max(0.0) * t;
                let (pu, pc) = if te <= w0 { (seg(0.0, te), 0.0) } else { (seg(0.0, w0), seg(w0, te)) };
                let (qu, qc) = if te >= w0 { (0.0, seg(te, 1.0)) } else { (seg(te, w0), seg(w0, 1.0)) };
                [pu, pc, qu, qc]
            })
            .collect();
        for (k, (gun, c)) in self.comps.iter().enumerate() {
            let g_pl = exc[*gun];
            let c = *c;
            // (v0.8.158) this component's light goes into the picture row by row, right after
            // the row is computed (it was a full `em` plane, then one more full pass per
            // channel): per pixel the same `o += kk·e` in the same channel and component order
            // (components stay one after another); a channel with kc = 0 is skipped as before
            let (cw, nch, norm) = (c.w * gain, self.nch, self.norm);
            let kk: [Option<f32>; 3] = std::array::from_fn(|ch| {
                let kc = if nch == 1 { c.col[ch] * norm[ch] } else if ch == *gun { 1.0 } else { 0.0 };
                if kc == 0.0 { None } else { Some(cw * kc) }
            });
            let [o0, o1, o2] = &mut *out;
            self.st[k]
                .par_chunks_mut(w)
                .zip(o0.par_chunks_mut(w))
                .zip(o1.par_chunks_mut(w))
                .zip(o2.par_chunks_mut(w))
                .enumerate()
                .for_each_init(
                    || vec![0f32; w],
                    |em, (y, (((st, r0), r1), r2))| {
                        let pc = pieces[y];
                        // (v0.8.158) inputs and scratch resliced to the row's length (and the
                        // `closed` choice taken outside the loops): bounds-check free, branch-free
                        // loops that vectorise; the per-pixel expressions are unchanged
                        let em = &mut em[..st.len()];
                        let g_row = &g_pl[y * w..y * w + st.len()];
                        if c.a == 0.0 {
                            // exponential: energy E, light = what leaves it
                            let f = |d: f32| (-d / c.tau).exp();
                            let (f0, f1, f2, f3) = (f(pc[0]), f(pc[1]), f(pc[2]), f(pc[3]));
                            for ((s, &g), em) in st.iter_mut().zip(g_row).zip(em.iter_mut()) {
                                let v = *s * f0;
                                let v1 = v * f1;
                                let mut e = v - v1;
                                let v = v1 + g.max(0.0) * (1.0 - sat * v1).max(0.0);
                                let v = v * f2;
                                let v1 = v * f3;
                                e += v - v1;
                                *s = v1;
                                *em = e;
                            }
                        } else {
                            // power law: y = x^(−a) grows linearly in time
                            let (a, ia) = (c.a, -1.0 / c.a);
                            let k_t = c.a / c.tau;
                            let (d0, d1, d2, d3) = (pc[0] * k_t, pc[1] * k_t, pc[2] * k_t, pc[3] * k_t);
                            // x after d (in y units) from x
                            let dec = |x: f32, d: f32| -> f32 {
                                let y = fast_pow(x.max(X_MIN), -a) + d;
                                if x > X_MIN { fast_pow(y, ia) } else { 0.0 }
                            };
                            let closed = d0 > 0.0 || d2 > 0.0;
                            if closed {
                                for ((s, &g), em) in st.iter_mut().zip(g_row).zip(em.iter_mut()) {
                                    let v = dec(*s, d0);
                                    let v1 = dec(v, d1);
                                    let mut e = v - v1;
                                    let v = v1 + g.max(0.0) * (1.0 - sat * v1).max(0.0);
                                    let v = dec(v, d2);
                                    let v1 = dec(v, d3);
                                    e += v - v1;
                                    *s = v1;
                                    *em = e;
                                }
                            } else {
                                for ((s, &g), em) in st.iter_mut().zip(g_row).zip(em.iter_mut()) {
                                    let v = *s;
                                    let v1 = dec(v, d1);
                                    let mut e = v - v1;
                                    let v = v1 + g.max(0.0) * (1.0 - sat * v1).max(0.0);
                                    let v1 = dec(v, d3);
                                    e += v - v1;
                                    *s = v1;
                                    *em = e;
                                }
                            }
                        }
                        // this component's light into the picture
                        for (o, kk) in [r0, r1, r2].into_iter().zip(kk) {
                            if let Some(kk) = kk {
                                for (o, &e) in o.iter_mut().zip(em.iter()) {
                                    *o += kk * e;
                                }
                            }
                        }
                    },
                );
        }
    }
}

// ---------------------------------------------------------------------------
// The Afterglow module
// ---------------------------------------------------------------------------

struct Afterglow {
    ph: Option<Phosphor>,
    /// What `ph` was built from: (screen, guns, custom settings bits, scale bits).
    key: (usize, usize, Vec<u32>, u32),
    exc: [Vec<f32>; 3],
    light: [Vec<f32>; 3],
    /// (v0.8.158) per channel (was one plane reused for each)
    halo: [Vec<f32>; 3],
    /// (v0.8.158) halation's up-sampling: per column (ix, ix1, tx)
    hcols: Vec<(usize, usize, f32)>,
    blur: Blur,
    custom: Vec<Comp>,
    lut: Option<GammaLut>,
}

// parameter indices
const P_SCREEN: usize = 0;
const P_TUBE: usize = 1;
const P_PERSIST: usize = 2;
const P_BEAM: usize = 3;
const P_SAT: usize = 4;
const P_GAMMA: usize = 5;
const P_EXPO: usize = 6;
const P_HALO: usize = 7;
const P_HALO_R: usize = 8;
const P_CF_T: usize = 9;
const P_CF_COL: usize = 10;
const P_CG_T: usize = 11;
const P_CG_M: usize = 12;
const P_CG_W: usize = 13;
const P_CG_COL: usize = 14;

impl Effect for Afterglow {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let n = w * h;
        let si = (p[P_SCREEN].round().max(0.0) as usize).min(SCREENS.len() - 1);
        let scr = &SCREENS[si];
        // custom screen: a flash (exponential) and a glow (power law)
        let ci = |v: f32| (v.round().max(0.0) as usize).min(COLOURS.len() - 1);
        if si == CUSTOM {
            let gm = p[P_CG_M];
            self.custom = vec![
                exp_c(1.0 - p[P_CG_W].clamp(0.0, 1.0), p[P_CF_T], COLOUR_RGB[ci(p[P_CF_COL])]),
                Comp { w: p[P_CG_W].clamp(0.0, 1.0), t10_ms: p[P_CG_T], m: if gm < 1.02 { 0.0 } else { gm }, col: COLOUR_RGB[ci(p[P_CG_COL])] },
            ];
        }
        let mono: &[Comp] = if si == CUSTOM { &self.custom } else { scr.mono };
        // tube: auto = colour for a colour screen, else monochrome
        let tube = p[P_TUBE].round() as usize;
        let colour = match tube {
            1 => false,
            2 => true,
            _ => scr.rgb.is_some(),
        };
        let rgb: Option<[&[Comp]; 3]> = if colour { Some(scr.rgb.unwrap_or([mono, mono, mono])) } else { None };
        let scale = p[P_PERSIST].max(1e-3);
        let cbits: Vec<u32> = if si == CUSTOM { p[P_CF_T..=P_CG_COL].iter().map(|v| v.to_bits()).collect() } else { Vec::new() };
        let key = (si, if colour { 3 } else { 1 }, cbits, scale.to_bits());
        if self.ph.is_none() || self.key.0 != key.0 || self.key.1 != key.1 {
            // another screen / tube: start dark
            self.ph = Some(Phosphor::new(mono, rgb, scale));
        } else if self.key != key {
            // the same screen, other times: the glow goes on
            self.ph.as_mut().unwrap().rescale(mono, rgb, scale);
        }
        self.key = key;
        let ph = self.ph.as_mut().unwrap();
        if cx.trig {
            ph.clear();
        }
        let (beam, gamma) = (p[P_BEAM].max(0.0), p[P_GAMMA].clamp(1.0, 3.5));
        // drive -> beam excitation (linear light)
        for e in self.exc.iter_mut() {
            e.resize(n, 0.0);
        }
        if self.lut.as_ref().is_none_or(|l| l.gamma() != gamma) {
            self.lut = Some(GammaLut::new(gamma));
        }
        let lut = self.lut.as_ref().unwrap();
        let lin = |v: f32| lut.dec(v);
        // (v0.8.158) by rows, inputs zipped (no per-pixel index checks): the same expressions
        if ph.guns() == 1 {
            let [r, g, b] = &img.c;
            let e0 = &mut self.exc[0];
            e0.par_chunks_mut(w).zip(r.par_chunks(w)).zip(g.par_chunks(w)).zip(b.par_chunks(w)).for_each(|(((e, r), g), b)| {
                for (((e, &r), &g), &b) in e.iter_mut().zip(r).zip(g).zip(b) {
                    *e = beam * (0.299 * lin(r) + 0.587 * lin(g) + 0.114 * lin(b));
                }
            });
        } else {
            for c in 0..3 {
                let src = &img.c[c];
                self.exc[c].par_chunks_mut(w).zip(src.par_chunks(w)).for_each(|(e, s)| {
                    for (e, &v) in e.iter_mut().zip(s) {
                        *e = beam * lin(v);
                    }
                });
            }
        }
        let guns = ph.guns();
        let exc: Vec<&[f32]> = self.exc[..guns].iter().map(|v| &v[..]).collect();
        let rt = |y: usize| cx.row_time(y, h);
        let dr = Drive { period: (1.0 / cx.frame_rate.max(1.0)) as f32, exposure: p[P_EXPO], sat: p[P_SAT] };
        ph.step(&exc, w, h, &rt, dr, &mut self.light);
        // halation: part of the light spreads in the faceplate (a wide
        // blur: done at half resolution)
        let (ha, hr) = (p[P_HALO].clamp(0.0, 1.0), p[P_HALO_R].max(0.0));
        if ha > 0.0 && hr > 0.3 {
            let (hw, hh) = (w.div_ceil(2), h.div_ceil(2));
            // (v0.8.158) each channel's half-size plane is its own (`halo[c]`), so the three
            // are brought back up in one pass over the rows; the column part of the bilinear
            // lookup (ix, ix1, tx) is a table made once with the same expressions. Every value
            // is computed as before (the channels never mixed).
            for c in 0..3 {
                let l = &self.light[c];
                let halo = &mut self.halo[c];
                halo.resize(hw * hh, 0.0);
                halo.par_chunks_mut(hw).enumerate().for_each(|(y, row)| {
                    let (y0, y1) = (2 * y, (2 * y + 1).min(h - 1));
                    for (x, v) in row.iter_mut().enumerate() {
                        let (x0, x1) = (2 * x, (2 * x + 1).min(w - 1));
                        *v = 0.25 * (l[y0 * w + x0] + l[y0 * w + x1] + l[y1 * w + x0] + l[y1 * w + x1]);
                    }
                });
                self.blur.gauss(halo, hw, hh, hr * 0.5, hr * 0.5);
            }
            self.hcols.clear();
            self.hcols.extend((0..w).map(|x| {
                let fx = ((x as f32 - 0.5) * 0.5).clamp(0.0, (hw - 1) as f32);
                let (ix, tx) = (fx as usize, fx - (fx as usize) as f32);
                (ix, (ix + 1).min(hw - 1), tx)
            }));
            let cols = &self.hcols;
            let [h0, h1, h2] = &self.halo;
            let [l0, l1, l2] = &mut self.light;
            l0.par_chunks_mut(w).zip(l1.par_chunks_mut(w)).zip(l2.par_chunks_mut(w)).enumerate().for_each(|(y, ((r0, r1), r2))| {
                // bilinear from the half-size picture (pixel centres)
                let fy = ((y as f32 - 0.5) * 0.5).clamp(0.0, (hh - 1) as f32);
                let (iy, ty) = (fy as usize, fy - (fy as usize) as f32);
                let iy1 = (iy + 1).min(hh - 1);
                for (row, hl) in [(r0, h0), (r1, h1), (r2, h2)] {
                    let (ra, rb) = (&hl[iy * hw..(iy + 1) * hw], &hl[iy1 * hw..(iy1 + 1) * hw]);
                    for (v, &(ix, ix1, tx)) in row.iter_mut().zip(cols) {
                        let a = ra[ix] + tx * (ra[ix1] - ra[ix]);
                        let b = rb[ix] + tx * (rb[ix1] - rb[ix]);
                        *v += ha * (a + ty * (b - a) - *v);
                    }
                }
            });
        }
        // light -> signal (the gun's gamma undone); the 4th output: the
        // trails alone (light beyond what this frame's picture excites)
        img.aux.resize(n, 0.0);
        let enc = |v: f32| lut.enc(v).min(1.5);
        let want_aux = cx.aux_used;
        let ex0 = &self.exc[0];
        let mono_tube = guns == 1;
        let [l0, l1, l2] = &self.light;
        let [c0, c1, c2] = &mut img.c;
        // (v0.8.158) by rows with every plane resliced to the row (no per-pixel index checks)
        // and `want_aux` decided outside the loop: per pixel the same expressions
        c0.par_chunks_mut(w).zip(c1.par_chunks_mut(w)).zip(c2.par_chunks_mut(w)).zip(img.aux.par_chunks_mut(w)).enumerate().for_each(|(y, (((ra, rb), rc), rx))| {
            let (i0, m) = (y * w, ra.len());
            let (rb, rc, rx) = (&mut rb[..m], &mut rc[..m], &mut rx[..m]);
            let (q0, q1, q2, qe) = (&l0[i0..i0 + m], &l1[i0..i0 + m], &l2[i0..i0 + m], &ex0[i0..i0 + m]);
            if want_aux {
                for i in 0..m {
                    let now_y = if mono_tube { qe[i] } else { beam * (0.299 * lin(ra[i]) + 0.587 * lin(rb[i]) + 0.114 * lin(rc[i])) };
                    let ly = 0.299 * q0[i] + 0.587 * q1[i] + 0.114 * q2[i];
                    rx[i] = (enc(ly) - enc(now_y)).max(0.0);
                }
            }
            for i in 0..m {
                ra[i] = enc(q0[i]);
                rb[i] = enc(q1[i]);
                rc[i] = enc(q2[i]);
            }
        });

    }
    fn reset(&mut self) {
        self.ph = None;
    }
}

fn afterglow() -> Box<dyn Module> {
    let names: Vec<&'static str> = SCREENS.iter().map(|s| s.name).collect();
    let names: &'static [&'static str] = Box::leak(names.into_boxed_slice());
    picfx_with(
        "afterglow",
        Category::Motion,
        "Afterglow: the picture drawn on a CRT phosphor and filmed — what persists after the beam has passed. Each phosphor type decays by its own law: exponentially (Mn / Eu / Tb activators: P1, P12, P19, P26, P39, P43, the P22 red) or by a power law with a long faint tail (zinc sulphides: P2, P4, P7, P11, P20, P31; brighter = faster at first); cascade screens change colour as they fade (P7: blue-white flash, yellow glow for seconds). Tube: monochrome (the brightness excites the screen; the phosphor's colours) or colour (R, G, B each excite their own; P22 = a colour TV). Persistence scales every decay time. Beam current: drive. Saturation: the screen fills up (a held bright spot stops brightening). Gun gamma: the light is linear, the signal gamma-encoded. Exposure: the camera's shutter as a fraction of the frame (short + fast phosphor: only the band just drawn shows). Halation: light scattered in the faceplate (amount, radius). Custom: an exponential flash and a power-law glow with their own times, colours and share. Clear (rising edge): the screen goes dark. Out 4: the trails alone (light beyond what the current picture excites).",
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("trig", "Clear")],
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("trail", "Trails only")],
        vec![
            Param::choice("screen", "Phosphor", names, 3),
            Param::choice("tube", "Tube", &["Auto (P22 colour, others monochrome)", "Monochrome (luma, phosphor colour)", "Colour (R, G, B guns)"], 0),
            Param::log("persist", "Persistence", 0.01, 100.0, 1.0, "×"),
            Param::log("beam", "Beam current", 0.05, 8.0, 1.0, "×"),
            Param::float("sat", "Saturation", 0.0, 1.0, 0.15, ""),
            Param::float("gamma", "Gun gamma", 1.0, 3.5, 2.2, ""),
            Param::float("expo", "Exposure (of a frame)", 0.02, 1.0, 1.0, ""),
            Param::float("halo", "Halation", 0.0, 1.0, 0.08, ""),
            Param::log("halo_r", "Halation radius", 0.5, 60.0, 6.0, "px"),
            Param::log("cf_t", "Custom flash: to 10 %", 0.001, 5000.0, 0.05, "ms").in_group("Custom"),
            Param::choice("cf_col", "Custom flash colour", COLOURS, 5).in_group("Custom"),
            Param::log("cg_t", "Custom glow: to 10 %", 0.001, 5000.0, 150.0, "ms").in_group("Custom"),
            Param::float("cg_m", "Custom glow tail exponent (1 = exponential)", 1.0, 3.0, 1.15, "").in_group("Custom"),
            Param::float("cg_w", "Custom glow share", 0.0, 1.0, 0.5, "").in_group("Custom"),
            Param::choice("cg_col", "Custom glow colour", COLOURS, 2).in_group("Custom"),
        ],
        Box::new(Afterglow { ph: None, key: (usize::MAX, 0, Vec::new(), 0), exc: Default::default(), light: Default::default(), halo: Default::default(), hcols: Vec::new(), blur: Blur::new(), custom: Vec::new(), lut: None }),
    )
}

/// The modules of this file: (id, browser name). Category: Motion.
pub fn list() -> Vec<(&'static str, &'static str)> {
    vec![("afterglow", "Afterglow (phosphor persistence)")]
}

/// Make a module of this file by id (None: not one of them).
pub fn make(kind: &str, _std: &Standard) -> Option<Box<dyn Module>> {
    match kind {
        "afterglow" => Some(afterglow()),
        _ => None,
    }
}

/// The browser's RGB badges (see `modules::rgb_io`): (RGB in, RGB out),
/// None for ids not of this file.
pub fn rgb_io(id: &str) -> Option<(bool, bool)> {
    match id {
        "afterglow" => Some((true, true)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fast_math_is_close() {
        for &x in &[1e-6f32, 0.003, 0.2, 0.5, 0.999, 1.0, 1.7, 3.0, 123.0, 1e5] {
            for &y in &[-5.0f32, -1.0, -0.3, 0.45, 1.0, 2.2, 6.0] {
                let (a, b) = (fast_pow(x, y), x.powf(y));
                assert!(((a - b) / b).abs() < 5e-5, "{x}^{y}: {a} vs {b}");
            }
        }
    }

    fn run(ph: &mut Phosphor, exc: &[f32], w: usize, h: usize, expo: f32) -> [Vec<f32>; 3] {
        let mut out: [Vec<f32>; 3] = Default::default();
        let l = GammaLut::new(2.2);
        for i in 0..=200 {
            let v = i as f32 / 100.0;
            assert!((l.dec(v) - v.powf(2.2)).abs() < 2e-4 * (1.0 + v.powf(2.2)), "dec {v}");
            assert!((l.enc(v) - v.powf(1.0 / 2.2)).abs() < 2e-3, "enc {v}");
        }
        let rt = |y: usize| (y as f32 + 0.5) / h as f32;
        ph.step(&[exc], w, h, &rt, Drive { period: 1.0 / 29.97, exposure: expo, sat: 0.0 }, &mut out);
        out
    }

    /// A steady excitation settles to its own level on every screen (all
    /// the energy put in comes out: 1 on the brightest channel), and an
    /// exponential screen's step response follows its time to 10 %.
    #[test]
    fn steady_level_and_decay_times() {
        let (w, h) = (4, 4);
        for (k, s) in SCREENS.iter().enumerate().filter(|(k, _)| *k != CUSTOM) {
            let mut ph = Phosphor::new(s.mono, None, 1.0);
            // long screens need many more frames to settle
            let frames = if s.mono.iter().any(|c| c.t10_ms > 100.0) { 4000 } else { 300 };
            let mut last = [Vec::new(), Vec::new(), Vec::new()];
            for _ in 0..frames {
                last = run(&mut ph, &[1.0; 16], w, h, 1.0);
            }
            let mx = (0..3).map(|c| last[c][5]).fold(0.0, f32::max);
            // power-law tails keep a little charge for long: within 6 %
            assert!((mx - 1.0).abs() < 0.06, "{k} {}: steady {mx}", s.name);
        }
        // P1: exponential, 24 ms to 10 % — after a frame (33 ms) the light
        // of the next frame is the decay over that frame
        let mut ph = Phosphor::new(SCREENS[0].mono, None, 1.0);
        let one = run(&mut ph, &[1.0; 16], 4, 4, 1.0)[1][5];
        let next = run(&mut ph, &[0.0; 16], 4, 4, 1.0)[1][5];
        let tau = 0.024 / std::f32::consts::LN_10;
        let t = 1.0 / 29.97;
        // emitted from the row's scan time (row 1 of 4: 1.5 / 4 of the
        // frame) to the frame's end, then over a whole frame
        let ratio = next / one;
        let row = (1.5f32 / 4.0) * t;
        let expect = ((-(t - row) / tau).exp() - (-(2.0 * t - row) / tau).exp()) / (1.0 - (-(t - row) / tau).exp());
        assert!((ratio - expect).abs() < 1e-3, "P1 ratio {ratio} expected {expect}");
    }

    /// P7: the flash is blue-white, the glow yellow and long: one second
    /// after the beam stopped the trail is still there and yellow.
    #[test]
    fn p7_fades_to_yellow_and_lasts() {
        let s = &SCREENS[3];
        let mut ph = Phosphor::new(s.mono, None, 1.0);
        let lit = run(&mut ph, &[1.0; 16], 4, 4, 1.0);
        let mut o = lit.clone();
        for _ in 0..30 {
            o = run(&mut ph, &[0.0; 16], 4, 4, 1.0);
        }
        let (r, b) = (o[0][5], o[2][5]);
        assert!(r > 1e-3, "nothing left after 1 s: {r}");
        assert!(r > 3.0 * b, "trail not yellow: r {r} b {b}");
        assert!(lit[2][5] > 0.3 * lit[0][5], "flash not blue-white");
        // the power law: brighter fades faster at first (relative)
        let mut a = Phosphor::new(&[pow_c(1.0, 10.0, 1.5, [1.0; 3])], None, 1.0);
        let mut b2 = Phosphor::new(&[pow_c(1.0, 10.0, 1.5, [1.0; 3])], None, 1.0);
        let la = run(&mut a, &[1.0; 16], 4, 4, 1.0)[0][5];
        let lb = run(&mut b2, &[0.1; 16], 4, 4, 1.0)[0][5];
        let na = run(&mut a, &[0.0; 16], 4, 4, 1.0)[0][5] / la;
        let nb = run(&mut b2, &[0.0; 16], 4, 4, 1.0)[0][5] / lb;
        assert!(na < nb, "bright {na} should fade faster than dim {nb}");
    }

    /// A short exposure on a fast phosphor: only the rows the beam drew
    /// just before the shutter closed are lit (the band a camera catches).
    #[test]
    fn short_exposure_shows_the_band_just_drawn() {
        let (w, h) = (2, 100);
        let mut ph = Phosphor::new(SCREENS[4].mono, None, 1.0);
        let o = run(&mut ph, &vec![1.0; w * h], w, h, 0.1);
        let top = o[2][0];
        let bottom = o[2][(h - 2) * w];
        assert!(bottom > 5.0 * top.max(1e-6), "bottom {bottom} top {top}");
    }

    /// The module: a dot moving right leaves a trail on its left (P7).
    #[test]
    fn moving_dot_leaves_a_trail() {
        let mut fx = Afterglow { ph: None, key: (usize::MAX, 0, Vec::new(), 0), exc: Default::default(), light: Default::default(), halo: Default::default(), hcols: Vec::new(), blur: Blur::new(), custom: Vec::new(), lut: None };
        let (w, h) = (64, 8);
        let p: Vec<f32> = vec![3.0, 0.0, 1.0, 1.0, 0.0, 2.2, 1.0, 0.0, 6.0, 0.05, 5.0, 150.0, 1.15, 0.5, 2.0];
        let mut last = Img::new(w, h);
        for f in 0..20 {
            let mut img = Img::new(w, h);
            for c in 0..3 {
                for y in 0..h {
                    img.c[c][y * w + 10 + 2 * f] = 1.0;
                }
            }
            fx.run(&mut img, &p, &FxCtx::plain(f as u64, false));
            last = img;
        }
        let row = 4 * w;
        let head = last.c[0][row + 48];
        let behind = last.c[0][row + 40];
        let ahead = last.c[0][row + 56];
        assert!(head > 0.5, "head {head}");
        assert!(behind > 0.05, "no trail: {behind}");
        assert!(ahead < 1e-3, "light ahead of the dot: {ahead}");
        assert!(last.aux[row + 40] > 0.05 && last.aux[row + 48] < 0.5);
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    /// cargo test --release -- --ignored --nocapture bench_afterglow
    #[test]
    #[ignore]
    fn bench_afterglow() {
        let (w, h) = (720, 486);
        for (screen, halo) in [(0.0f32, 0.0f32), (3.0, 0.0), (0.0, 0.08), (3.0, 0.08)] {
            let mut fx = Afterglow { ph: None, key: (usize::MAX, 0, Vec::new(), 0), exc: Default::default(), light: Default::default(), halo: Default::default(), hcols: Vec::new(), blur: Blur::new(), custom: Vec::new(), lut: None };
            let p: Vec<f32> = vec![screen, 0.0, 1.0, 1.0, 0.15, 2.2, 1.0, halo, 6.0, 0.05, 5.0, 150.0, 1.15, 0.5, 2.0];
            let mut img = Img::new(w, h);
            let t0 = std::time::Instant::now();
            for f in 0..20 {
                for c in 0..3 {
                    for (i, v) in img.c[c].iter_mut().enumerate() {
                        *v = ((i + f * 7) % 97) as f32 / 97.0;
                    }
                }
                fx.run(&mut img, &p, &FxCtx::plain(f as u64, false));
            }
            eprintln!("screen {screen} halo {halo}: {:.2} ms/frame", t0.elapsed().as_secs_f64() * 1e3 / 20.0);
        }
    }
}
