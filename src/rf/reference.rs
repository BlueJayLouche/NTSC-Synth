//! Exact references for the RF tests (f64, test builds only): Bessel functions of real order,
//! the line-source wedge eigenfunction series (Balanis ch. 11 form), Fresnel–Kirchhoff knife
//! edge, and a characteristic-matrix slab (independent of the P.2040 closed form).

use super::physics::fresnel_cs;
use super::C64;
use std::f64::consts::PI;

/// ln Γ(x), x > 0 (Lanczos g = 7, n = 9; ~1e-15 relative).
pub fn ln_gamma(x: f64) -> f64 {
    const G: [f64; 9] = [
        0.999_999_999_999_809_9,
        676.520_368_121_885_1,
        -1_259.139_216_722_402_8,
        771.323_428_777_653_1,
        -176.615_029_162_140_6,
        12.507_343_278_686_905,
        -0.138_571_095_265_720_12,
        9.984_369_578_019_572e-6,
        1.505_632_735_149_311_6e-7,
    ];
    if x < 0.5 {
        return (PI / (PI * x).sin()).ln() - ln_gamma(1.0 - x);
    }
    let x = x - 1.0;
    let mut a = G[0];
    let t = x + 7.5;
    for (i, g) in G.iter().enumerate().skip(1) {
        a += g / (x + i as f64);
    }
    0.5 * (2.0 * PI).ln() + (x + 0.5) * t.ln() - t + a.ln()
}

/// 16-point Gauss–Legendre nodes / weights on [−1, 1].
fn gl16() -> ([f64; 16], [f64; 16]) {
    let xs = [
        -0.989_400_934_991_649_9,
        -0.944_575_023_073_232_6,
        -0.865_631_202_387_831_7,
        -0.755_404_408_355_003,
        -0.617_876_244_402_643_7,
        -0.458_016_777_657_227_4,
        -0.281_603_550_779_258_9,
        -0.095_012_509_837_637_44,
        0.095_012_509_837_637_44,
        0.281_603_550_779_258_9,
        0.458_016_777_657_227_4,
        0.617_876_244_402_643_7,
        0.755_404_408_355_003,
        0.865_631_202_387_831_7,
        0.944_575_023_073_232_6,
        0.989_400_934_991_649_9,
    ];
    let ws = [
        0.027_152_459_411_754_09,
        0.062_253_523_938_647_89,
        0.095_158_511_682_492_78,
        0.124_628_971_255_533_9,
        0.149_595_988_816_576_7,
        0.169_156_519_395_002_5,
        0.182_603_415_044_923_6,
        0.189_450_610_455_068_5,
        0.189_450_610_455_068_5,
        0.182_603_415_044_923_6,
        0.169_156_519_395_002_5,
        0.149_595_988_816_576_7,
        0.124_628_971_255_533_9,
        0.095_158_511_682_492_78,
        0.062_253_523_938_647_89,
        0.027_152_459_411_754_09,
    ];
    (xs, ws)
}

/// Composite 16-point Gauss–Legendre of f over [a, b] with `panels` panels.
pub fn integrate(f: impl Fn(f64) -> f64, a: f64, b: f64, panels: usize) -> f64 {
    let (xs, ws) = gl16();
    let h = (b - a) / panels as f64;
    let mut s = 0.0;
    for p in 0..panels {
        let c = a + (p as f64 + 0.5) * h;
        for i in 0..16 {
            s += ws[i] * f(c + 0.5 * h * xs[i]);
        }
    }
    s * 0.5 * h
}

/// ∫0^∞ e^{g(t)} dt for g(t) = νt − x sinh t (+ an optional sign-flipped twin), on [0, T] where
/// the integrand has fallen e^{−60} below its peak.
fn sinh_integral(nu: f64, x: f64, f: impl Fn(f64) -> f64) -> f64 {
    let g = |t: f64| nu * t - x * t.sinh();
    let tp = if nu > x { (nu / x).acosh() } else { 0.0 };
    let gp = g(tp);
    let mut t_end = tp + 1.0;
    while g(t_end) > gp - 60.0 {
        t_end += 0.5;
    }
    integrate(f, 0.0, t_end, 128)
}

/// Bessel J_ν(x), real ν ≥ 0, x > 0. Power series where it is stable (x < 10 or ν > x), else
/// Schläfli's integral (DLMF 10.9.6).
pub fn bessel_j(nu: f64, x: f64) -> f64 {
    if x < 10.0 || nu > x {
        let q = 0.25 * x * x;
        let mut t = (nu * (0.5 * x).ln() - ln_gamma(nu + 1.0)).exp();
        let mut s = t;
        for k in 1..500 {
            let kf = k as f64;
            t *= -q / (kf * (kf + nu));
            s += t;
            if t.abs() < 1e-17 * s.abs() && kf * kf > q {
                break;
            }
        }
        s
    } else {
        let panels = ((x + nu) * 2.0).ceil().max(16.0) as usize;
        let a = integrate(|th| (x * th.sin() - nu * th).cos(), 0.0, PI, panels) / PI;
        let sn = (nu * PI).sin();
        let b = if sn.abs() > 1e-15 { sn / PI * sinh_integral(-nu, x, |t| (-x * t.sinh() - nu * t).exp()) } else { 0.0 };
        a - b
    }
}

/// Bessel Y_ν(x), real ν ≥ 0, x > 0 (Schläfli, DLMF 10.9.7; accurate for large ν, where Y is
/// dominated by the positive second integral).
pub fn bessel_y(nu: f64, x: f64) -> f64 {
    let panels = ((x + nu) * 2.0).ceil().max(16.0) as usize;
    let a = integrate(|th| (x * th.sin() - nu * th).sin(), 0.0, PI, panels) / PI;
    let cn = (nu * PI).cos();
    let b = sinh_integral(nu, x, |t| (nu * t - x * t.sinh()).exp() + cn * (-nu * t - x * t.sinh()).exp()) / PI;
    a - b
}

/// H_ν^(2)(x) = J_ν − jY_ν.
pub fn hankel2(nu: f64, x: f64) -> C64 {
    C64::new(bessel_j(nu, x), -bessel_y(nu, x))
}

/// Exact field of a line source (normalised as the channel: free space = ½H0^(2)(kd)) inside a PEC
/// wedge region 0 < φ < α (faces at 0 and α = nπ), TMz (Dirichlet):
///   E = (2π/α)·Σ_{m≥1} sin(ν_m φ') sin(ν_m φ) J_ν(kρ<) H_ν^(2)(kρ>),  ν_m = mπ/α.
/// Returns a closure over φ for fixed (ρ, ρ', φ') — the radial products are computed once.
pub fn wedge_series(n: f64, k: f64, rho_s: f64, phi_s: f64, rho: f64) -> impl Fn(f64) -> C64 {
    let alpha = n * PI;
    let (rl, rg) = if rho_s < rho { (rho_s, rho) } else { (rho, rho_s) };
    let mut terms: Vec<(f64, C64)> = Vec::new();
    let mut small = 0;
    for m in 1..2000 {
        let nu = m as f64 * PI / alpha;
        let c = bessel_j(nu, k * rl) * hankel2(nu, k * rg) * (nu * phi_s).sin();
        terms.push((nu, c));
        if nu > k * rg + 10.0 {
            if c.norm() < 1e-14 {
                small += 1;
                if small > 5 {
                    break;
                }
            } else {
                small = 0;
            }
        }
    }
    move |phi: f64| {
        let mut s = C64::new(0.0, 0.0);
        for (nu, c) in &terms {
            s += c * (nu * phi).sin();
        }
        s * (2.0 * PI / alpha)
    }
}

/// Fresnel–Kirchhoff knife edge, E/E0 = ((1+j)/2)·∫_ν^∞ e^{−jπt²/2}dt (e^{+jωt}).
pub fn knife_edge(nu: f64) -> C64 {
    let (c, s) = fresnel_cs(nu.abs());
    let (c, s) = if nu < 0.0 { (-c, -s) } else { (c, s) };
    C64::new(0.5, 0.5) * C64::new(0.5 - c, -(0.5 - s))
}

/// Slab by the characteristic matrix (E tangential, e^{+jωt}): face-referenced (r, t), the same
/// quantities as `slab_rt_faces` but derived independently.
pub fn slab_matrix(eps: C64, t: f64, k0: f64, cos_t: f64) -> (C64, C64) {
    let sin2 = 1.0 - cos_t * cos_t;
    let mut s = (eps - sin2).sqrt();
    if s.im > 0.0 {
        s = -s;
    }
    let d = k0 * t * s;
    let j = C64::new(0.0, 1.0);
    let (m11, m12, m21, m22) = (d.cos(), j * d.sin() / s, j * s * d.sin(), d.cos());
    let y0 = cos_t;
    let den = y0 * m11 + y0 * y0 * m12 + m21 + y0 * m22;
    ((y0 * m11 + y0 * y0 * m12 - m21 - y0 * m22) / den, 2.0 * y0 / den)
}
