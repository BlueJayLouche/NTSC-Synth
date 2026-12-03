//! RF physics core: 2D free-space Green's function, materials, TMz Fresnel / slab coefficients,
//! the UTD transition function and the Kouyoumjian–Pathak wedge with Luebbers' lossy heuristic.
//!
//! All f64. Units: metres, Hz, radians. Time convention e^{+jωt} (outgoing H0^(2), delay
//! e^{−j2πfτ}). Polarisation: vertical only (TMz, E ∥ z; owner decision I.6). Every coefficient
//! takes a `Pol` so TEz (H ∥ z: Γ_TE, hard wedge R = +1) slots in later without new call sites.

use super::C64;
use std::f64::consts::{FRAC_PI_4, PI, TAU};
use std::sync::OnceLock;

/// Speed of light in vacuum, m/s (air refractivity, +0.03 % delay, is not applied).
pub const C0: f64 = 299_792_458.0;
/// Vacuum permittivity, F/m.
pub const EPS0: f64 = 8.854_187_812_8e-12;
/// Euler–Mascheroni constant (Y0 series).
const EULER_GAMMA: f64 = 0.577_215_664_901_532_9;

/// Wave number k = 2πf/c, rad/m.
#[inline]
pub fn wavenumber(f: f64) -> f64 {
    TAU * f / C0
}

/// Polarisation of a field component in the top-down world. Only `V` (TMz) exists in this
/// version (owner decision I.6); `#[non_exhaustive]` keeps matches open for TEz.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Pol {
    /// Vertical: E along z, perpendicular to the map (TMz, "soft" at a PEC edge).
    #[default]
    V,
}

// ------------------------------------------------------------------------------------------------
// Bessel / Hankel of order 0

/// J0(x), Y0(x) for x > 0 from their power series (A&S 9.1.12–13). Used for x ≤ 12, where
/// the alternating series loses at most ~5 digits (I0(12) ≈ 2e4) — still < 1e-11 absolute.
fn j0y0_series(x: f64) -> (f64, f64) {
    let q = 0.25 * x * x;
    let mut t = 1.0; // (−q)^k / (k!)²
    let mut j = 1.0;
    let mut hk = 0.0; // harmonic number H_k
    let mut ys = 0.0; // Σ_{k≥1} (−1)^{k+1} H_k q^k/(k!)²  =  −Σ H_k t_k
    for k in 1..200 {
        let kf = k as f64;
        t *= -q / (kf * kf);
        hk += 1.0 / kf;
        j += t;
        ys -= hk * t;
        if t.abs() < 1e-18 * j.abs().max(1e-3) && kf > q.sqrt() {
            break;
        }
    }
    let y = (2.0 / PI) * (((0.5 * x).ln() + EULER_GAMMA) * j + ys);
    (j, y)
}

/// (P9) |term| of the Hankel expansions: each term is the previous one times a purely imaginary
/// ratio, starting from 1, so it is exactly real or exactly imaginary (the other part ±0) and
/// `norm()` = hypot(v, ±0) = |v| (C99 F.9.4.3) — this is that value without the hypot call (a
/// line source's field at every cell of the CPU heatmap, every TX record of the tracer).
#[inline]
fn term_abs(t: C64) -> f64 {
    t.re.abs() + t.im.abs()
}

/// H0^(2)(x) for x > 12 from the Hankel expansion (DLMF 10.17.6),
/// H0^(2)(x) ≈ √(2/(πx)) e^{−j(x−π/4)} Σ_k (−j)^k a_k(0)/x^k, summed until the terms stop
/// shrinking (smallest term at x = 12 ≈ 1e-11).
fn h02_asym(x: f64) -> C64 {
    let mut term = C64::new(1.0, 0.0);
    let mut sum = term;
    let mut last = 1.0;
    for k in 1..40 {
        let kf = k as f64;
        let m = (2.0 * kf - 1.0) * (2.0 * kf - 1.0);
        // a_k = a_{k−1}·(−(2k−1)²)/(8k); with (−j)^k: ratio = j(2k−1)²/(8kx)
        term *= C64::new(0.0, m / (8.0 * kf * x));
        let a = term_abs(term);
        if a > last {
            break;
        }
        sum += term;
        last = a;
        if a < 1e-17 {
            break;
        }
    }
    let amp = (2.0 / (PI * x)).sqrt();
    let ph = -(x - FRAC_PI_4);
    sum * C64::from_polar(amp, ph)
}

/// J1(x), Y1(x) for x > 0 from their power series (A&S 9.1.10–11 with n = 1:
/// Y1 = −2/(πx) + (2/π)(ln(x/2) + γ)J1 − (1/π)(x/2)Σ_k (H_k + H_{k+1})(−x²/4)^k/(k!(k+1)!)),
/// used for x ≤ 12 as `j0y0_series`.
fn j1y1_series(x: f64) -> (f64, f64) {
    let q = 0.25 * x * x;
    let mut t = 1.0; // (−q)^k / (k!(k+1)!)
    let mut js = 1.0;
    let mut hk = 0.0; // H_k
    let mut ys = 1.0; // Σ (H_k + H_{k+1}) t_k, k = 0: H_1 = 1
    for k in 1..200 {
        let kf = k as f64;
        t *= -q / (kf * (kf + 1.0));
        hk += 1.0 / kf;
        js += t;
        ys += (2.0 * hk + 1.0 / (kf + 1.0)) * t;
        if t.abs() < 1e-18 * js.abs().max(1e-3) && kf > q.sqrt() {
            break;
        }
    }
    let j = 0.5 * x * js;
    let y = -2.0 / (PI * x) + (2.0 / PI) * ((0.5 * x).ln() + EULER_GAMMA) * j - (0.5 * x / PI) * ys;
    (j, y)
}

/// H1^(2)(x) for x > 12 from the Hankel expansion (DLMF 10.17.6, ν = 1: a_k/a_{k−1} =
/// (4 − (2k−1)²)/(8k), phase x − 3π/4).
fn h12_asym(x: f64) -> C64 {
    let mut term = C64::new(1.0, 0.0);
    let mut sum = term;
    let mut last = 1.0;
    for k in 1..40 {
        let kf = k as f64;
        let m = 4.0 - (2.0 * kf - 1.0) * (2.0 * kf - 1.0);
        term *= C64::new(0.0, -m / (8.0 * kf * x));
        let a = term_abs(term);
        if a > last {
            break;
        }
        sum += term;
        last = a;
        if a < 1e-17 {
            break;
        }
    }
    sum * C64::from_polar((2.0 / (PI * x)).sqrt(), -(x - 3.0 * FRAC_PI_4))
}

/// (P5b) H1^(2)(x) = J1(x) − jY1(x), x > 0 (series ≤ 12, asymptotic above; < 1e-10, checked
/// against SciPy in the tests). The normal derivative of a line source's field:
/// ∂H0^(2)(kρ)/∂ρ = −k·H1^(2)(kρ) (physical optics' exact surface derivative, `po`).
pub fn hankel2_1(x: f64) -> C64 {
    if x <= 12.0 {
        let (j, y) = j1y1_series(x.max(1e-300));
        C64::new(j, -y)
    } else {
        h12_asym(x)
    }
}

/// (P5b) ½H0^(2)(kρ)·e^{jkρ} and −j·½H1^(2)(kρ)·e^{jkρ} (delay-free, ρ clamped as `free_space`):
/// a line source's field and its radial derivative over (−jk) — equal far away (H1 → jH0), the
/// difference is the near field physical optics needs for exact surface derivatives.
pub fn free_space_nodelay_d(k: f64, rho: f64) -> (C64, C64) {
    let r = rho_clamp(k, rho);
    let x = k * r;
    let ph = C64::from_polar(1.0, k * rho);
    (0.5 * hankel2_0(x) * ph, C64::new(0.0, -0.5) * hankel2_1(x) * ph)
}

/// Hankel function of the second kind, order 0, H0^(2)(x) = J0(x) − jY0(x), x > 0.
/// Accuracy < 1e-10 relative (series ≤ 12, asymptotic above; checked against SciPy in tests).
pub fn hankel2_0(x: f64) -> C64 {
    if x <= 12.0 {
        let (j, y) = j0y0_series(x.max(1e-300));
        C64::new(j, -y)
    } else {
        h02_asym(x)
    }
}

/// Distance clamp of the line-source log singularity: ρ ≥ 0.05 λ (real antennas are not
/// infinitely thin; the clamp only matters inside the antenna's own near field).
#[inline]
pub fn rho_clamp(k: f64, rho: f64) -> f64 {
    rho.max(0.05 * TAU / k)
}

/// Terminal-to-terminal free-space channel of two isotropic (D = 1) 2D antennas at distance ρ:
/// A = ½·H0^(2)(kρ). |A|² = λ/(4π²ρ) in the far field — the 2D Friis law P_r/P_t = G_t G_r λ/(4π²ρ)
/// (isotropic effective width λ/2π). E.g. 100 m: −28.5 dB at 54 MHz, −29.07 dB at 61.25 MHz.
#[inline]
pub fn free_space(k: f64, rho: f64) -> C64 {
    0.5 * hankel2_0(k * rho_clamp(k, rho))
}

/// ½H0^(2)(kρ)·e^{+jkρ}: the free-space factor without its delay phase (smooth in f; the
/// channel adds e^{−j2πfτ} per bin exactly).
#[inline]
pub fn free_space_nodelay(k: f64, rho: f64) -> C64 {
    let r = rho_clamp(k, rho);
    0.5 * hankel2_0(k * r) * C64::from_polar(1.0, k * rho)
}

/// Leading-order (far-field) form of `free_space_nodelay`: ½√(2/(πkρ))·e^{jπ/4}. The incident
/// field of a diffracted path uses it: UTD is built on the asymptotic incident wave, and with the
/// exact H0 the 1/(8kρ) correction sits on one side of the edge only — swapping TX and RX would
/// change H by ~1/(8k)(1/s' − 1/s) (≈ 1e-3 at 20 m, 56 MHz), breaking reciprocity.
#[inline]
pub fn free_space_far_nodelay(k: f64, rho: f64) -> C64 {
    let r = rho_clamp(k, rho);
    C64::from_polar(0.5 * (2.0 / (PI * k * r)).sqrt(), FRAC_PI_4)
}

// ------------------------------------------------------------------------------------------------
// Fresnel integrals and the UTD transition function

/// Fresnel integrals C(x) = ∫0^x cos(πt²/2)dt, S(x) = ∫0^x sin(πt²/2)dt, x ≥ 0 (series below 1.5,
/// Lentz continued fraction above; Numerical Recipes §6.9, run to f64 precision).
pub fn fresnel_cs(x: f64) -> (f64, f64) {
    let ax = x.abs();
    let eps = 1e-16;
    if ax < 1e-150 {
        return (ax, 0.0);
    }
    if ax <= 1.5 {
        let fact = 0.5 * PI * ax * ax;
        let (mut sum, mut sums, mut sumc) = (0.0f64, 0.0f64, ax);
        let mut sign = 1.0;
        let mut odd = true;
        let mut term = ax;
        let mut n = 3.0;
        for k in 1..200 {
            term *= fact / k as f64;
            sum += sign * term / n;
            let test = sum.abs() * eps;
            if odd {
                sign = -sign;
                sums = sum;
                sum = sumc;
            } else {
                sumc = sum;
                sum = sums;
            }
            if term < test {
                break;
            }
            odd = !odd;
            n += 2.0;
        }
        (sumc, sums)
    } else {
        let pix2 = PI * ax * ax;
        let mut b = C64::new(1.0, -pix2);
        let mut cc = C64::new(1e300, 0.0);
        let mut d = C64::new(1.0, 0.0) / b;
        let mut h = d;
        let mut n = -1.0;
        for _ in 2..300 {
            n += 2.0;
            let a = -n * (n + 1.0);
            b += C64::new(4.0, 0.0);
            d = C64::new(1.0, 0.0) / (a * d + b);
            cc = b + a / cc;
            let del = cc * d;
            h *= del;
            if (del - 1.0).norm() < eps {
                break;
            }
        }
        h *= C64::new(ax, -ax);
        let cs = C64::new(0.5, 0.5) * (C64::new(1.0, 0.0) - C64::from_polar(1.0, 0.5 * pix2) * h);
        (cs.re, cs.im)
    }
}

/// ∫_u^∞ e^{−jτ²} dτ for u ≥ 0 (= √(π/2)[(½ − C) − j(½ − S)] at √(2/π)·u).
pub fn fresnel_tail(u: f64) -> C64 {
    let z = u * (2.0 / PI).sqrt();
    let (c, s) = fresnel_cs(z);
    (PI / 2.0).sqrt() * C64::new(0.5 - c, -(0.5 - s))
}

/// UTD transition function F(X) = 2j√X·e^{jX}·∫_{√X}^∞ e^{−jτ²}dτ (KP 1974), X ≥ 0, exact f64.
pub fn utd_f_exact(x: f64) -> C64 {
    if x <= 0.0 {
        return C64::new(0.0, 0.0);
    }
    let u = x.sqrt();
    C64::new(0.0, 2.0 * u) * C64::from_polar(1.0, x) * fresnel_tail(u)
}

/// Table range of `utd_f` (log-spaced). Below: KP small-argument form; above: asymptotic form.
/// The design's 0.3 / 10 switch points leave 5e-3 / 2.4e-4 error in those forms; 0.01 / 20
/// keep every branch < 1.3e-5 (measured), so the GPU copy (same table) stays < 1e-4.
pub const UTD_F_LO: f64 = 0.01;
pub const UTD_F_HI: f64 = 20.0;
pub const UTD_F_N: usize = 256;

fn utd_f_table() -> &'static [C64] {
    static T: OnceLock<Vec<C64>> = OnceLock::new();
    T.get_or_init(|| {
        let (l0, l1) = (UTD_F_LO.ln(), UTD_F_HI.ln());
        (0..UTD_F_N)
            .map(|i| utd_f_exact((l0 + (l1 - l0) * i as f64 / (UTD_F_N - 1) as f64).exp()))
            .collect()
    })
}

/// The 256 table values of `utd_f` (log-spaced X from `UTD_F_LO` to `UTD_F_HI`), for the GPU
/// heatmap's copy of F(X) (P5).
pub fn utd_f_table_values() -> &'static [C64] {
    utd_f_table()
}

/// F(X) as the GPU evaluates it (shared definition, f64 here): small-argument form below
/// `UTD_F_LO`, 256-entry log table with complex linear interpolation, asymptotic form above
/// `UTD_F_HI`. |error| < 1.3e-5 everywhere (test `rf_utd_f_piecewise_matches_exact`).
pub fn utd_f(x: f64) -> C64 {
    if x <= 0.0 {
        return C64::new(0.0, 0.0);
    }
    if x < UTD_F_LO {
        // [√(πX) − 2X e^{jπ/4} − (2/3)X² e^{−jπ/4}]·e^{j(π/4+X)}
        let e = C64::from_polar(1.0, FRAC_PI_4);
        let v = C64::new((PI * x).sqrt(), 0.0) - 2.0 * x * e - (2.0 / 3.0) * x * x * e.conj();
        return v * C64::from_polar(1.0, FRAC_PI_4 + x);
    }
    if x > UTD_F_HI {
        let i = 1.0 / x;
        return C64::new(1.0 - 0.75 * i * i + 75.0 / 16.0 * i * i * i * i, 0.5 * i - 15.0 / 8.0 * i * i * i);
    }
    let t = utd_f_table();
    let (l0, l1) = (UTD_F_LO.ln(), UTD_F_HI.ln());
    let p = (x.ln() - l0) / (l1 - l0) * (UTD_F_N - 1) as f64;
    // (P9) `p as usize` = `p.floor() as usize` for every p (truncation equals floor at p ≥ 0,
    // both saturate to 0 below; NaN → 0): no libm call where floor is not an instruction
    let i = (p as usize).min(UTD_F_N - 2);
    let w = p - i as f64;
    t[i] * (1.0 - w) + t[i + 1] * w
}

// ------------------------------------------------------------------------------------------------
// Materials (ITU-R P.2040-3 Table 3) and surfaces

/// Building / ground materials. ε_r = a·f_GHz^b, σ = c·f_GHz^d S/m (ITU-R P.2040-3 Table 3).
/// Below 1 GHz most are extrapolated (the Recommendation says its ranges are not hard limits
/// except for the ground types; `extrapolated` reports it for the UI).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Material {
    Concrete,
    Brick,
    Plasterboard,
    Wood,
    Glass,
    CeilingBoard,
    Chipboard,
    Plywood,
    Marble,
    Floorboard,
    /// Perfect electric conductor (P.2040 metal: σ = 1e7 S/m; treated as PEC: Γ = −1, T = 0).
    Metal,
    /// ε_r 81, σ 0.01 S/m (ponds; design B3).
    WaterFresh,
    /// ε_r 81, σ 5 S/m (harbours; design B3).
    WaterSea,
    /// User material: relative permittivity and conductivity (S/m), frequency independent.
    Custom { eps_r: f64, sigma: f64 },
}

impl Material {
    /// Every named preset, in a stable order (strings are the persistent identity, not this order).
    pub const PRESETS: [Material; 13] = [
        Material::Concrete,
        Material::Brick,
        Material::Plasterboard,
        Material::Wood,
        Material::Glass,
        Material::CeilingBoard,
        Material::Chipboard,
        Material::Plywood,
        Material::Marble,
        Material::Floorboard,
        Material::Metal,
        Material::WaterFresh,
        Material::WaterSea,
    ];

    /// Persistent key (scene JSON stores strings, so presets survive reordering).
    pub fn key(&self) -> &'static str {
        match self {
            Material::Concrete => "concrete",
            Material::Brick => "brick",
            Material::Plasterboard => "plasterboard",
            Material::Wood => "wood",
            Material::Glass => "glass",
            Material::CeilingBoard => "ceiling_board",
            Material::Chipboard => "chipboard",
            Material::Plywood => "plywood",
            Material::Marble => "marble",
            Material::Floorboard => "floorboard",
            Material::Metal => "metal",
            Material::WaterFresh => "water_fresh",
            Material::WaterSea => "water_sea",
            Material::Custom { .. } => "custom",
        }
    }

    pub fn from_key(s: &str) -> Option<Material> {
        Material::PRESETS.iter().copied().find(|m| m.key() == s)
    }

    /// (a, b, c, d, f_lo GHz, f_hi GHz) of P.2040-3 Table 3, or None (water, custom, metal).
    pub fn itu(&self) -> Option<(f64, f64, f64, f64, f64, f64)> {
        Some(match self {
            Material::Concrete => (5.24, 0.0, 0.0462, 0.7822, 1.0, 100.0),
            Material::Brick => (3.91, 0.0, 0.0238, 0.16, 1.0, 10.0),
            Material::Plasterboard => (2.73, 0.0, 0.0085, 0.9395, 1.0, 100.0),
            Material::Wood => (1.99, 0.0, 0.0047, 1.0718, 0.001, 100.0),
            Material::Glass => (6.31, 0.0, 0.0036, 1.3394, 0.1, 100.0),
            Material::CeilingBoard => (1.48, 0.0, 0.0011, 1.0750, 1.0, 100.0),
            Material::Chipboard => (2.58, 0.0, 0.0217, 0.78, 1.0, 100.0),
            Material::Plywood => (2.71, 0.0, 0.33, 0.0, 1.0, 40.0),
            Material::Marble => (7.074, 0.0, 0.0055, 0.9262, 1.0, 60.0),
            Material::Floorboard => (3.66, 0.0, 0.0044, 1.3515, 50.0, 100.0),
            _ => return None,
        })
    }

    #[inline]
    pub fn is_pec(&self) -> bool {
        matches!(self, Material::Metal)
    }

    /// True when f lies outside the Recommendation's stated validity range.
    pub fn extrapolated(&self, f: f64) -> bool {
        match self.itu() {
            Some((.., lo, hi)) => {
                let g = f * 1e-9;
                g < lo || g > hi
            }
            None => false,
        }
    }

    /// (ε_r, σ S/m) at frequency f (Hz).
    pub fn eps_sigma(&self, f: f64) -> (f64, f64) {
        let g = (f * 1e-9).max(1e-6);
        match self {
            Material::WaterFresh => (81.0, 0.01),
            Material::WaterSea => (81.0, 5.0),
            Material::Metal => (1.0, 1e7),
            Material::Custom { eps_r, sigma } => (*eps_r, *sigma),
            m => {
                let (a, b, c, d, ..) = m.itu().unwrap();
                (a * g.powf(b), c * g.powf(d))
            }
        }
    }

    /// Complex relative permittivity ε_c = ε_r − jσ/(2πfε0) (e^{+jωt}: loss is −j).
    ///
    /// (P9) The P.2040 materials' two power laws are the costly part of a slab's coefficient and
    /// are asked for again and again at the same few frequencies (a pair's coefficient grid, the
    /// tracer's f_ref): a small per-thread cache keyed by (material, f) returns the value computed
    /// before — the same bits; the other materials are constants and skip it.
    pub fn eps_c(&self, f: f64) -> C64 {
        let Some(mi) = Material::PRESETS[..10].iter().position(|m| m == self) else {
            return self.eps_c_calc(f);
        };
        let fb = f.to_bits();
        // (direct-mapped: 256 slots by a mix of the frequency's bits and the material)
        let slot = ((fb ^ (fb >> 29) ^ (fb >> 47)).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 56) as usize ^ (mi * 37 & 0xff);
        EPS_CACHE.with(|c| {
            let (k, v) = c[slot].get();
            if k == (mi as u64 + 1, fb) {
                return v;
            }
            let v = self.eps_c_calc(f);
            c[slot].set(((mi as u64 + 1, fb), v));
            v
        })
    }

    /// `eps_c` computed (no cache).
    fn eps_c_calc(&self, f: f64) -> C64 {
        let (er, s) = self.eps_sigma(f);
        C64::new(er, -s / (TAU * f.max(1.0) * EPS0))
    }
}

thread_local! {
    /// (P9) `Material::eps_c`'s cache: ((material + 1, f bits), ε_c); key (0, _) = empty.
    static EPS_CACHE: [std::cell::Cell<((u64, u64), C64)>; 256] = const { [const { std::cell::Cell::new(((0, 0), C64::new(0.0, 0.0))) }; 256] };
}

/// √(ε − sin²θ) with Im ≤ 0 (decaying into the medium for e^{+jωt}).
#[inline]
fn s_root(eps: C64, cos_t: f64) -> C64 {
    let sin2 = (1.0 - cos_t * cos_t).max(0.0);
    let s = (eps - sin2).sqrt();
    if s.im > 0.0 {
        -s
    } else {
        s
    }
}

/// Fresnel reflection coefficient of a half-space for E tangential to the interface (TMz in this
/// top-down world, "s" in optics): Γ = (cosθ − s)/(cosθ + s), s = √(ε_c − sin²θ). θ from the normal.
pub fn gamma(pol: Pol, eps: C64, cos_t: f64) -> C64 {
    match pol {
        Pol::V => {
            let c = cos_t.abs().min(1.0);
            gamma_s(c, s_root(eps, c))
        }
    }
}

/// (P9) `gamma` from its root s = `s_root(ε, c)` (c = |cos θ| ≤ 1): the same arithmetic, so the
/// slab below takes its one complex square root once instead of twice.
#[inline]
fn gamma_s(c: f64, s: C64) -> C64 {
    (c - s) / (c + s)
}

/// Single-layer slab (ITU-R P.2040 §2, face-referenced): q = k0·t·s,
/// R = Γ(1 − e^{−j2q})/(1 − Γ²e^{−j2q}), T = (1 − Γ²)e^{−jq}/(1 − Γ²e^{−j2q}).
pub fn slab_rt_faces(pol: Pol, eps: C64, t: f64, k0: f64, cos_t: f64) -> (C64, C64) {
    let c = cos_t.abs().min(1.0);
    // (P9) one root for Γ and the phase thickness (`gamma` took its own: the same value)
    let s = s_root(eps, c);
    let g = match pol {
        Pol::V => gamma_s(c, s),
    };
    let q = k0 * t * s;
    let e1 = (C64::new(0.0, -1.0) * q).exp();
    let e2 = e1 * e1;
    let den = C64::new(1.0, 0.0) - g * g * e2;
    (g * (C64::new(1.0, 0.0) - e2) / den, (C64::new(1.0, 0.0) - g * g) * e1 / den)
}

/// The slab's coefficients re-referenced to its centre line (walls are drawn and traced as
/// zero-thickness centre lines; rays go straight through, no lateral shift):
/// R_eff = R·e^{+jk0 t cosθ} (the image path is t cosθ longer than off the front face),
/// T_eff = T·e^{+jk0 t cosθ} (the straight ray already carries the free-space phase across t).
pub fn slab_rt_eff(pol: Pol, eps: C64, t: f64, k0: f64, cos_t: f64) -> (C64, C64) {
    let c = cos_t.abs().min(1.0);
    let (r, tr) = slab_rt_faces(pol, eps, t, k0, c);
    let ph = C64::from_polar(1.0, k0 * t * c);
    (r * ph, tr * ph)
}

/// What a ray meets at a primitive: a thin wall (slab about its centre line) or the face of a
/// solid block (impenetrable half-space, design B3/B4: no refraction inside blocks).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Surface {
    Slab { mat: Material, t: f64 },
    HalfSpace { mat: Material },
}

impl Surface {
    /// Reflection coefficient (centre-line referenced for slabs) at frequency f, |cos θ| to the normal.
    pub fn refl(&self, pol: Pol, f: f64, cos_t: f64) -> C64 {
        let k0 = wavenumber(f);
        match *self {
            Surface::Slab { mat, t } => {
                if mat.is_pec() {
                    // PEC sheet: Γ = −1 at its front face, t/2 before the centre line.
                    match pol {
                        Pol::V => -C64::from_polar(1.0, k0 * t * cos_t.abs().min(1.0)),
                    }
                } else {
                    slab_rt_eff(pol, mat.eps_c(f), t, k0, cos_t).0
                }
            }
            Surface::HalfSpace { mat } => {
                if mat.is_pec() {
                    match pol {
                        Pol::V => C64::new(-1.0, 0.0),
                    }
                } else {
                    gamma(pol, mat.eps_c(f), cos_t)
                }
            }
        }
    }

    /// Transmission coefficient (centre-line referenced; 0 for half-spaces and PEC).
    pub fn trans(&self, pol: Pol, f: f64, cos_t: f64) -> C64 {
        match *self {
            Surface::Slab { mat, t } if !mat.is_pec() => slab_rt_eff(pol, mat.eps_c(f), t, wavenumber(f), cos_t).1,
            _ => C64::new(0.0, 0.0),
        }
    }

    /// (P9) (`refl`, `trans`) at once: a penetrable slab's two coefficients come from one
    /// evaluation of the slab (the same values as the two calls, half the work).
    pub fn refl_trans(&self, pol: Pol, f: f64, cos_t: f64) -> (C64, C64) {
        match *self {
            Surface::Slab { mat, t } if !mat.is_pec() => slab_rt_eff(pol, mat.eps_c(f), t, wavenumber(f), cos_t),
            _ => (self.refl(pol, f, cos_t), self.trans(pol, f, cos_t)),
        }
    }

    /// Rays cannot pass (blocks, metal walls).
    pub fn opaque(&self) -> bool {
        match *self {
            Surface::Slab { mat, .. } => mat.is_pec(),
            Surface::HalfSpace { .. } => true,
        }
    }

    pub fn material(&self) -> Material {
        match *self {
            Surface::Slab { mat, .. } | Surface::HalfSpace { mat } => mat,
        }
    }
}

/// Amplitude factor of a lossy region crossed over `len` metres at `db_per_m` (ITU-R P.833 order of
/// magnitude for vegetation at VHF: 0.02–0.1 dB/m). No reflection, no refraction.
#[inline]
pub fn lossy_amp(db_per_m: f64, len: f64) -> f64 {
    10f64.powf(-db_per_m * len / 20.0)
}

// ------------------------------------------------------------------------------------------------
// UTD wedge diffraction (Kouyoumjian–Pathak, Luebbers)

/// ε = π + σβ − σ2πnN^σ of one cot·F term: its distance (rad) from that term's shadow
/// boundary; ε > 0 on the side where the term's geometric-optics field (incident or reflected)
/// is present.
#[inline]
fn term_eps(n: f64, sigma: f64, beta: f64) -> f64 {
    let nn = round_ha((beta + sigma * PI) / (TAU * n));
    PI + sigma * beta - sigma * TAU * n * nn
}

/// (P9) `f64::round` (half away from zero, the sign of zero kept) without the libm call it is on
/// targets without SSE4.1 (the UTD terms round 4 times per coefficient): exact for |x| < 2^52
/// (trunc by conversion, the fraction x − t exact), `round` itself beyond (and for NaN).
#[inline]
pub(crate) fn round_ha(x: f64) -> f64 {
    if x.abs() < 4_503_599_627_370_496.0 {
        let t = ((x as i64) as f64).copysign(x);
        let fr = x - t;
        if fr >= 0.5 {
            t + 1.0
        } else if fr <= -0.5 {
            t - 1.0
        } else {
            t
        }
    } else {
        x.round()
    }
}

/// Below this |ε| (rad) a cot·F term takes KP's boundary limit, with the side given by the
/// caller when known (the geometric-optics path's existence decides, see `boundary_eps`).
pub const UTD_EPS_LIMIT: f64 = 1e-9;

/// The smallest |ε| of the incident (terms 1–2) and reflection (terms 3–4) shadow-boundary terms:
/// a path this close to a boundary must take the boundary's side from the geometric-optics
/// decision, not from rounding of the angles.
pub fn boundary_eps(n: f64, phi: f64, phi_p: f64) -> [f64; 2] {
    let (bm, bp) = (phi - phi_p, phi + phi_p);
    [term_eps(n, 1.0, bm).abs().min(term_eps(n, -1.0, bm).abs()), term_eps(n, -1.0, bp).abs().min(term_eps(n, 1.0, bp).abs())]
}

/// cot((π + σβ)/2n)·F(kL·a^σ(β)) for σ = ±1, with KP's limit at the shadow boundary
/// (ε → 0): n[√(2πkL)·sgn ε − 2kLε e^{jπ/4}]e^{jπ/4}. `side` (±1, 0 = from ε) fixes sgn ε there.
fn cot_f(n: f64, sigma: f64, beta: f64, kl: f64, side: i8) -> C64 {
    let nn = round_ha((beta + sigma * PI) / (TAU * n));
    let eps = PI + sigma * beta - sigma * TAU * n * nn;
    if eps.abs() < UTD_EPS_LIMIT {
        let e4 = C64::from_polar(1.0, FRAC_PI_4);
        let sg = if side != 0 {
            side as f64
        } else if eps < 0.0 {
            -1.0
        } else {
            1.0
        };
        return n * (C64::new((TAU * kl).sqrt() * sg, 0.0) - 2.0 * kl * eps * e4) * e4;
    }
    let psi = (PI + sigma * beta) / (2.0 * n);
    let c = (TAU * n * nn - beta) * 0.5;
    let a = 2.0 * c.cos() * c.cos();
    (psi.cos() / psi.sin()) * utd_f(kl * a)
}

/// 2D UTD wedge diffraction coefficient (KP 1974, β0 = π/2; Luebbers 1984 for lossy faces):
///
///   D = −e^{−jπ/4}/(2n√(2πk)) · [ t12·(cot((π+β⁻)/2n)F(kLa⁺(β⁻)) + cot((π−β⁻)/2n)F(kLa⁻(β⁻)))
///                                 + R0·cot((π−β⁺)/2n)F(kLa⁻(β⁺)) + Rn·cot((π+β⁺)/2n)F(kLa⁺(β⁺)) ]
///
/// β± = φ ± φ', φ' / φ measured from face 0 inside the wedge's exterior (0, nπ). `t12` scales the
/// incident shadow-boundary terms: 1 for impenetrable wedges, (1 − T) for penetrable thin walls
/// (Burnside–Burgener: the GO jump at the ISB is (1 − T)·E_i). PEC TMz: R0 = Rn = −1, t12 = 1 (KP D_s).
/// Diffracted field: E_d = E_i(edge)·D·e^{−jks}/√s with L = s s'/(s + s') (cylindrical incidence).
/// `side` = [incident, reflection] boundary side for |ε| < `UTD_EPS_LIMIT` (+1 lit, −1 shadow,
/// 0 from the angles).
pub fn utd_wedge(n: f64, phi: f64, phi_p: f64, k: f64, l: f64, r0: C64, rn: C64, t12: C64, side: [i8; 2]) -> C64 {
    utd_pre(n, k) * utd_sum(n, phi, phi_p, k, l, r0, rn, t12, side)
}

/// (P9) `utd_wedge`'s leading factor −e^{−jπ/4}/(2n√(2πk)): fixed per wedge and frequency, so a
/// caller evaluating many D of one wedge (the CPU heatmap: every cell of a fan) computes it once;
/// `utd_pre(n, k) * utd_sum(…)` is `utd_wedge` to the bit.
#[inline]
pub fn utd_pre(n: f64, k: f64) -> C64 {
    -C64::from_polar(1.0, -FRAC_PI_4) / (2.0 * n * (TAU * k).sqrt())
}

/// (P9) The bracket of `utd_wedge` (the four cot·F terms with their face coefficients).
#[allow(clippy::too_many_arguments)]
#[inline]
pub fn utd_sum(n: f64, phi: f64, phi_p: f64, k: f64, l: f64, r0: C64, rn: C64, t12: C64, side: [i8; 2]) -> C64 {
    let bm = phi - phi_p;
    let bp = phi + phi_p;
    let kl = k * l;
    t12 * (cot_f(n, 1.0, bm, kl, side[0]) + cot_f(n, -1.0, bm, kl, side[0]))
        + r0 * cot_f(n, -1.0, bp, kl, side[1])
        + rn * cot_f(n, 1.0, bp, kl, side[1])
}

/// Which face angles the lossy-wedge reflection coefficients use.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum LossyWedge {
    /// Luebbers 1984 as published: R0 at the incidence grazing angle φ', Rn at nπ − φ. Not
    /// reciprocal for lossy faces (swapping source and observer changes D).
    Luebbers,
    /// Luebbers with reciprocal angles (default): R0 at ψ0 = (φ' + π − φ)/2, Rn at
    /// ψn = (π + φ − φ')/2, T at (φ + φ' − π)/2. Γ(ψ) = Γ(π − ψ), so swapping φ ↔ φ' leaves each
    /// coefficient unchanged; at the reflection / incident shadow boundaries (where the coefficient
    /// sets the field's continuity) they equal Luebbers' angles exactly. A real channel is
    /// reciprocal; the heuristic should be too.
    #[default]
    Reciprocal,
}

/// Kind of diffracting vertex (sets n and how the faces' coefficients are formed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WedgeKind {
    /// Convex corner of a solid block (half-space faces, no transmission).
    Block,
    /// Free end of a thin wall (n = 2, both faces the same slab; ISB terms × (1 − T)).
    WallEnd,
    /// Two thin walls meeting (L-junction; exterior sector > π; ISB terms × (1 − T0·Tn)).
    Junction,
    /// (P5b, owner I.11) A free end (rim) of a smooth facet chain: n = 2 as a wall end, but only
    /// the incident-shadow-boundary terms (1–2, × (1 − T)). The chain's reflected field is its
    /// physical-optics integral, whose end-point contribution already carries the reflection-
    /// shadow-boundary half of the edge wave (RSB terms 3–4 would count it twice).
    Rim,
}

/// (P7) Angular step of the slope-diffraction derivatives (rad): ≪ the UTD transition widths
/// (~1/√(kL) ≥ 0.05 rad in the scenes' sizes), ≫ the f64 / f32 rounding of D.
pub const GRAZE_STEP: f64 = 1e-3;

/// (P7) The observation angle a slope stencil (`Wedge::d_slope`) is evaluated at: φ, or the edge
/// of the band ±4 steps round a shadow boundary of the incidence φ' (φ' ± π, π − φ', (2n − 1)π
/// − φ', mod 2π) it lies in (the heatmap's GPU fragment does the same).
pub fn slope_phi(n: f64, phi: f64, phi_p: f64) -> f64 {
    let w = 4.0 * GRAZE_STEP;
    let mut pe = phi;
    for b in [phi_p + PI, phi_p - PI, PI - phi_p, (2.0 * n - 1.0) * PI - phi_p] {
        let d = (pe - b + PI).rem_euclid(2.0 * PI) - PI;
        if d.abs() < w {
            pe = b + if d >= 0.0 { w } else { -w };
        }
    }
    pe
}

/// A diffracting wedge: exterior angle nπ, its two faces' surfaces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wedge {
    pub n: f64,
    pub face0: Surface,
    pub facen: Surface,
    pub kind: WedgeKind,
}

impl Wedge {
    /// Coefficient of a face at grazing angle ψ (from the face): cos θ = |sin ψ|.
    #[inline]
    fn face_r(s: &Surface, pol: Pol, f: f64, psi: f64) -> C64 {
        s.refl(pol, f, psi.sin().abs())
    }
    #[inline]
    fn face_t(s: &Surface, pol: Pol, f: f64, psi: f64) -> C64 {
        s.trans(pol, f, psi.sin().abs())
    }

    /// (v0.8.113) A junction of penetrable walls lit from between them (`trace_cpu::Incident::tb`,
    /// `scene::Vertex::tb_boundary`): the field passes the vertex into the exterior through face
    /// 0's wall below its shadow boundary φ_b = φ' + π and through face n's above, so the
    /// geometric-optics field there steps from T0·E to Tn·E across φ_b. The half-plane's
    /// incident-shadow-boundary terms (n = 2: Burnside–Burgener's form for a thin wall's end, as
    /// the wall ends use) × (T0 − Tn) put that step into the diffracted field, so the sum is
    /// continuous (before, a straight line from the source through every such corner; no
    /// reflection-boundary terms: the walls' inner reflections stay between them). T at the
    /// boundary's own angles; φ' may lie outside (0, nπ) (the source is between the walls).
    pub fn d_tb(&self, pol: Pol, f: f64, phi: f64, phi_p: f64, l: f64) -> C64 {
        let b = phi_p + PI;
        let t12 = Self::face_t(&self.face0, pol, f, b) - Self::face_t(&self.facen, pol, f, b - self.n * PI);
        utd_wedge(2.0, phi, phi_p, wavenumber(f), l, C64::new(0.0, 0.0), C64::new(0.0, 0.0), t12, [0, 0])
    }

    /// D at frequency f for incidence φ' and diffraction φ (both from face 0, in (0, nπ)), L metres.
    pub fn d(&self, pol: Pol, f: f64, phi: f64, phi_p: f64, l: f64, h: LossyWedge) -> C64 {
        self.d_side(pol, f, phi, phi_p, l, h, [0, 0])
    }

    /// (P7) The derivative of D into the exterior from a face (radians): with respect to φ
    /// (`wrt_phi`) or φ', at the given angles, one-sided (second order, step `GRAZE_STEP`), `dir`
    /// +1 from face 0 (increasing angle), −1 from face n — the slope-diffraction factor of a
    /// field that grazes the face (`Ev::D::slope`).
    pub fn d_du(&self, pol: Pol, f: f64, phi: f64, phi_p: f64, l: f64, h: LossyWedge, wrt_phi: bool, dir: f64) -> C64 {
        let e = GRAZE_STEP * dir;
        let at = |u: f64| if wrt_phi { self.d(pol, f, phi + u, phi_p, l, h) } else { self.d(pol, f, phi, phi_p + u, l, h) };
        (at(0.0) * -3.0 + at(e) * 4.0 - at(2.0 * e)) / (2.0 * GRAZE_STEP)
    }

    /// (P7) The slope-diffraction factor of an incidence grazing a face: ∂D/∂u' at incidence
    /// φ' (the face's angle), u' the incidence angle into the exterior (`dir` +1 from face 0, −1
    /// from face n), one-sided second-order difference over `GRAZE_STEP`, evaluated with the
    /// observation φ moved out of the bands (±4 steps) round the shadow boundaries the stencil's
    /// incidences have (D jumps there by the geometric-optics field it compensates; the slope
    /// field itself is continuous, so the value at the band's edge stands for the band).
    pub fn d_slope(&self, pol: Pol, f: f64, phi: f64, phi_p: f64, l: f64, h: LossyWedge, dir: f64) -> C64 {
        let pe = slope_phi(self.n, phi, phi_p);
        let e = GRAZE_STEP * dir;
        let at = |u: f64| self.d(pol, f, pe, phi_p + u, l, h);
        (at(0.0) * -3.0 + at(e) * 4.0 - at(2.0 * e)) / (2.0 * GRAZE_STEP)
    }

    /// `d` with the shadow-boundary sides fixed (see `utd_wedge`).
    pub fn d_side(&self, pol: Pol, f: f64, phi: f64, phi_p: f64, l: f64, h: LossyWedge, side: [i8; 2]) -> C64 {
        let k = wavenumber(f);
        let n = self.n;
        let (psi0, psin, psit) = match h {
            LossyWedge::Luebbers => (phi_p, n * PI - phi, phi_p),
            LossyWedge::Reciprocal => (0.5 * (phi_p + PI - phi), 0.5 * (PI + phi - phi_p), 0.5 * (phi + phi_p - PI)),
        };
        let (r0, rn) = if self.kind == WedgeKind::Rim {
            (C64::new(0.0, 0.0), C64::new(0.0, 0.0))
        } else {
            (Self::face_r(&self.face0, pol, f, psi0), Self::face_r(&self.facen, pol, f, psin))
        };
        let t12 = match self.kind {
            WedgeKind::Block => C64::new(1.0, 0.0),
            WedgeKind::WallEnd | WedgeKind::Rim => C64::new(1.0, 0.0) - Self::face_t(&self.face0, pol, f, psit),
            WedgeKind::Junction => {
                // the ISB ray crosses both walls: face 0 at grazing φ', face n at nπ − φ'
                // (reciprocal form: ((2n+1)π − φ − φ')/2)
                let psitn = match h {
                    LossyWedge::Luebbers => n * PI - phi_p,
                    LossyWedge::Reciprocal => 0.5 * ((2.0 * n + 1.0) * PI - phi - phi_p),
                };
                C64::new(1.0, 0.0) - Self::face_t(&self.face0, pol, f, psit) * Self::face_t(&self.facen, pol, f, psitn)
            }
        };
        utd_wedge(n, phi, phi_p, k, l, r0, rn, t12, side)
    }
}
