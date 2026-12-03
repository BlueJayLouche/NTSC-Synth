//! Physical optics over one straight facet (P5b, owner I.11): the field a lit facet re-radiates,
//! from any (virtual) source to any (virtual) observation point. Facets of a chain are summed
//! coherently by the channel (one path per lit facet, all in H(f)) and by the heatmap (one beam
//! source per lit facet), so a chain focuses, squints, defocuses or does nothing exactly as its
//! geometry and the illumination make it. Nothing here knows any shape.
//!
//! 2D TMz (E along z, owner I.6), e^{+jωt}, the channel's units (a unit line source gives
//! ½H0^(2)(kρ) at ρ). Kirchhoff (tangent-plane) approximation with the reflected field on the
//! facet: E_r = Γ·E_i, ∂E_r/∂n from the local plane wave; Green's theorem with G = −(j/4)H0^(2)
//! over the facet gives
//!
//!   E_s(x_o) = k ∫ Γ(θ_F)·½σ·[c_i·D(ρ_i)A(ρ_s) + c_s·A(ρ_i)D(ρ_s)] ds,
//!   A(ρ) = ½H0^(2)(kρ),  D(ρ) = −j·½H1^(2)(kρ) (= −(1/k)·∂A/∂ρ),  c = û·n̂,  σ = sgn(c_i + c_s)
//!
//! (û_i, û_s: unit vectors from the facet point to the source and the observer, ρ_i, ρ_s their
//! distances). D is the exact normal derivative of the cylindrical waves (far away D → A and the
//! bracket → (c_i + c_s)·A_iA_s: Fresnel–Kirchhoff's obliquity ½(cos θ_i + cos θ_s), Born &
//! Wolf §8.3). For a PEC facet seen from the specular direction this is the PO integral of
//! J = 2n̂×H_i (Balanis, Advanced Engineering Electromagnetics 2nd ed. §7.10, §11.3 for the
//! line-source Green's function); over an infinite PEC plane it is exactly the image field
//! −½H0(k|x_o − x_i'|) (Green's theorem with the exact reflected field: E_r = −E_i and
//! ∂E_r/∂n = ∂E_i/∂n on the plane — so a long flat chain is the image-method wall).
//! * σ (the lit side) keeps the term reciprocal (i ↔ s) and continuous through the facet's own
//!   line (a thin two-sided facet); behind the facet the term is the small residue of the
//!   extinction theorem, zero at the forward stationary point. σ changes sign at two points of
//!   the facet's line (`splits`), where the facet is split.
//! * Γ at the local-specular angle θ_F, cos θ_F = |û_i + û_s|/2 (half the bistatic angle: the
//!   incidence angle of the mirror that would send û_i into û_s; Beckmann & Spizzichino 1963,
//!   Ogilvy 1991 — the Kirchhoff rough-surface form): equal to θ_i at the specular point,
//!   symmetric under swapping source and observer (reciprocity). Slab facets: the centre-line
//!   referenced R_eff (P1), metal −1 shifted by t/2.
//! * A(ρ) is the exact ½H0 on both legs (no far-field approximation): a feed a few λ from the
//!   facets and cells right in front of a dish get the near field right.
//!
//! The integral (`facet`): the facet is cut into m pieces; on each, the amplitude and the phase
//! are quadratic through the piece's ends and midpoint (exact values there), φ(u) = φ_a + Δu + ε·4u(1 − u); e^{−jε·4u(1−u)} is expanded to ε² and the
//! polynomial × e^{−jΔu} integrated exactly by moments (Filon-type closed form: exact for any
//! linear phase, so facets longer or shorter than λ alike, and with the end slopes right, so the
//! end-point terms of adjacent facets cancel at a smooth joint as they must). m is chosen so the
//! quadratic phase on a piece kΦ''h²/8 ≤ `PHASE_TOL` (Φ = ρ_i + ρ_s, Φ'' ≤ 1/ρ_i + 1/ρ_s with
//! ρ the point's distance from the facet), and h ≤ that distance (amplitude curvature). Error vs
//! 4096-point Gauss–Legendre of the exact integrand: see `rf_po_facet_integral_is_accurate`.

use super::physics::{free_space_nodelay_d, Pol, Surface};
use super::{C64, V2};

/// Quadratic phase (rad) left on one piece: its chord deviation kΦ''h²/8.
pub const PHASE_TOL: f64 = 0.1;
/// Most pieces per facet (a very long facet seen from close by; the GPU uses the same cap).
pub const MAX_PIECES: usize = 256;

/// A straight facet a→b with its unit normal (either side) and surface.
#[derive(Clone, Copy, Debug)]
pub struct Facet {
    pub a: V2,
    pub b: V2,
    pub nrm: V2,
    pub surf: Surface,
}

/// Moments I_m = ∫_0^1 u^m e^{−jΔu} du, m = 0..6: the power series below |Δ| = 4 (terms ≤ 4^k/k!:
/// no cancellation), the upward recursion I_m = (j/Δ)(e^{−jΔ} − m·I_{m−1}) above (it multiplies
/// errors by m/|Δ| ≤ 6/4 per step: ≤ 6!/4^6 ≈ 0.18 overall).
pub fn moments(d: f64) -> [C64; 7] {
    let mut out = [C64::new(0.0, 0.0); 7];
    if d.abs() < 4.0 {
        let mut t = C64::new(1.0, 0.0); // (−jΔ)^k/k!
        for k in 0..60 {
            for (m, o) in out.iter_mut().enumerate() {
                *o += t / (m + k + 1) as f64;
            }
            t *= C64::new(0.0, -d) / (k + 1) as f64;
            if t.norm() < 1e-18 {
                break;
            }
        }
        return out;
    }
    let em = C64::from_polar(1.0, -d);
    let jd = C64::new(0.0, 1.0 / d);
    out[0] = jd * (em - 1.0);
    for m in 1..7 {
        out[m] = jd * (em - m as f64 * out[m - 1]);
    }
    out
}

/// ∫_0^1 g(u)·e^{−j(Δu + ε·4u(1−u))} du, g quadratic through g_a, g_m, g_b (u = 0, ½, 1), with
/// e^{−jεw} to second order in ε (|ε| ≤ `PHASE_TOL`: the ε³ term < 2e-4).
#[inline]
pub fn piece_integral(ga: C64, gm: C64, gb: C64, d: f64, eps: f64) -> C64 {
    let im = moments(d);
    // 1 − jεw − ε²w²/2 with w = 4u − 4u²: coefficients of u^0..u^4
    let j = C64::new(0.0, 1.0);
    let q = [C64::new(1.0, 0.0), -4.0 * j * eps, 4.0 * j * eps - 8.0 * eps * eps, C64::new(16.0 * eps * eps, 0.0), C64::new(-8.0 * eps * eps, 0.0)];
    let p = [ga, -3.0 * ga + 4.0 * gm - gb, 2.0 * ga - 4.0 * gm + 2.0 * gb];
    let mut sum = C64::new(0.0, 0.0);
    for (m, i_m) in im.iter().enumerate() {
        let mut c = C64::new(0.0, 0.0);
        for (a, pa) in p.iter().enumerate() {
            if m >= a && m - a < 5 {
                c += pa * q[m - a];
            }
        }
        sum += c * i_m;
    }
    sum
}

/// σ = sgn((û_i + û_s)·n̂) at a facet point.
#[inline]
fn sigma(f: &Facet, xi: V2, xo: V2, p: V2) -> f64 {
    let c = (xi - p).norm().dot(f.nrm) + (xo - p).norm().dot(f.nrm);
    if c > 0.0 {
        1.0
    } else if c < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// The integrand's amplitude at a facet point p (delay of p's path not removed): Γ(θ_F)·½σ·
/// [c_i D_i A_s + c_s A_i D_s] with the delay-free waves, and ρ_i + ρ_s. σ is the caller's (one
/// per sub-range: at the split point itself its sign would be rounding, and the bracket is not
/// zero there in the near field).
#[inline]
fn amp_at(f: &Facet, k: f64, xi: V2, xo: V2, p: V2, sg: f64, gam: &dyn Fn(f64) -> C64) -> (C64, f64) {
    let (vi, vo) = (xi - p, xo - p);
    let (ri, ro) = (vi.len().max(1e-9), vo.len().max(1e-9));
    let (ui, uo) = (vi * (1.0 / ri), vo * (1.0 / ro));
    let (ci, co) = (ui.dot(f.nrm), uo.dot(f.nrm));
    let sg = 0.5 * sg;
    // cos θ_F: the incidence angle of the mirror that sends û_i into û_s
    let cf = (0.5 * (ui + uo).len()).min(1.0);
    let (ai, di) = free_space_nodelay_d(k, ri);
    let (ao, d_o) = free_space_nodelay_d(k, ro);
    (gam(cf) * sg * (ci * di * ao + co * ai * d_o), ri + ro)
}

/// Where σ changes sign on the facet (parameters in (0, 1), ascending), when xi and xo lie on
/// opposite sides of its line: c_i + c_s = h_i/ρ_i + h_s/ρ_s = 0 with h the signed distances
/// from the line, i.e. |h_i|·|s − s_s| = |h_s|·|s − s_i| (s_i, s_s the feet along the line) —
/// linear: the internal division point (where the line xi → xo crosses: the forward stationary
/// point) and the external one (behind a small or strongly curved facet it lies on the facet
/// too). The facet is split there: each part has one σ.
fn splits(f: &Facet, xi: V2, xo: V2) -> Vec<f64> {
    let d = f.b - f.a;
    let l2 = d.dot(d);
    let (hi, ho) = ((xi - f.a).dot(f.nrm), (xo - f.a).dot(f.nrm));
    if hi * ho >= 0.0 || l2 <= 0.0 {
        return Vec::new();
    }
    // feet as facet parameters (u = s / L)
    let (ui, uo) = ((xi - f.a).dot(d) / l2, (xo - f.a).dot(d) / l2);
    let (a, b) = (hi.abs(), ho.abs());
    let mut v = vec![(a * uo + b * ui) / (a + b)];
    if (a - b).abs() > 1e-12 * (a + b) {
        v.push((a * uo - b * ui) / (a - b));
    }
    v.retain(|&u| u > 1e-9 && u < 1.0 - 1e-9);
    v.sort_by(|x, y| x.partial_cmp(y).unwrap());
    v
}

/// Number of pieces for source xi and observer xo (both unfolded into the facet's frame).
pub fn pieces(f: &Facet, k: f64, xi: V2, xo: V2) -> usize {
    let d = f.b - f.a;
    let l = d.len();
    // the point's distance from the facet (the nearest the phase curvature and the amplitude's
    // 1/√ρ get), at least the near-field clamp
    let near = |x: V2| {
        let u = ((x - f.a).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
        (f.a + d * u - x).len().max(0.05 * std::f64::consts::TAU / k).max(1e-3)
    };
    let (ri, ro) = (near(xi), near(xo));
    let curv = 1.0 / ri + 1.0 / ro;
    let h_phase = (8.0 * PHASE_TOL / (k * curv)).sqrt();
    let h = h_phase.min(ri.min(ro));
    ((l / h).ceil() as usize).clamp(1, MAX_PIECES)
}

/// The facet's re-radiated field at xo for a unit line source at xi (both in the facet's
/// unfolded frame), without the delay of the centre path: the result × e^{−jk(|c − xi| + |c − xo|)}
/// is the field. `gam(cos θ_F)` is the facet's reflection coefficient at this frequency.
pub fn facet_with(f: &Facet, k: f64, xi: V2, xo: V2, gam: &dyn Fn(f64) -> C64) -> C64 {
    let m = pieces(f, k, xi, xo);
    facet_m(f, k, xi, xo, gam, m)
}

/// `facet_with` with a given piece count (tests): m pieces over the facet, split where σ changes
/// sign (`splits`; each part at least one piece).
pub fn facet_m(f: &Facet, k: f64, xi: V2, xo: V2, gam: &dyn Fn(f64) -> C64, m: usize) -> C64 {
    let c = (f.a + f.b) * 0.5;
    let phi_c = (c - xi).len() + (c - xo).len();
    let mut cuts = vec![0.0];
    cuts.extend(splits(f, xi, xo));
    cuts.push(1.0);
    let mut sum = C64::new(0.0, 0.0);
    for w in cuts.windows(2) {
        let mi = ((m as f64 * (w[1] - w[0])).ceil() as usize).max(1);
        sum += range(f, k, xi, xo, gam, phi_c, w[0], w[1], mi);
    }
    k * sum
}

/// ∫ over the facet's parameter range [u0, u1] in m pieces (delay-free re Φ_c, without the k).
#[allow(clippy::too_many_arguments)]
fn range(f: &Facet, k: f64, xi: V2, xo: V2, gam: &dyn Fn(f64) -> C64, phi_c: f64, u0: f64, u1: f64, m: usize) -> C64 {
    let d = f.b - f.a;
    let h = d.len() * (u1 - u0) / m as f64;
    let pt = |u: f64| f.a + d * u;
    let sg = sigma(f, xi, xo, pt(0.5 * (u0 + u1)));
    // amplitude g and relative phase φ = k(Φ − Φ_c) at a facet point
    let at = |p: V2| -> (C64, f64) {
        let (g, phi) = amp_at(f, k, xi, xo, p, sg, gam);
        (g, k * (phi - phi_c))
    };
    let mut sum = C64::new(0.0, 0.0);
    let (mut ga, mut pa) = at(pt(u0));
    for i in 0..m {
        let ub = u0 + (u1 - u0) * (i + 1) as f64 / m as f64;
        let (gb, pb) = at(pt(ub));
        let (gm, pm) = at(pt(u0 + (u1 - u0) * (i as f64 + 0.5) / m as f64));
        // the phase's deviation from its chord at the midpoint: the quadratic term
        let dev = pm - 0.5 * (pa + pb);
        sum += C64::from_polar(h, -pa) * piece_integral(ga, gm, gb, pb - pa, dev);
        ga = gb;
        pa = pb;
    }
    sum
}

/// `facet_with` with the facet's own reflection coefficient at frequency `freq` (Hz).
pub fn facet(f: &Facet, k: f64, freq: f64, xi: V2, xo: V2) -> C64 {
    let s = f.surf;
    facet_with(f, k, xi, xo, &move |c| s.refl(Pol::V, freq, c))
}

/// Reference: Gauss–Legendre with `n` points per piece over `pieces` pieces of the exact
/// integrand (tests).
#[cfg(test)]
pub fn facet_reference(f: &Facet, k: f64, xi: V2, xo: V2, gam: &dyn Fn(f64) -> C64, pieces: usize) -> C64 {
    // 8-point Gauss–Legendre nodes / weights on [−1, 1]
    const X: [f64; 4] = [0.183_434_642_495_649_8, 0.525_532_409_916_329, 0.796_666_477_413_626_7, 0.960_289_856_497_536_3];
    const W: [f64; 4] = [0.362_683_783_378_362, 0.313_706_645_877_887_3, 0.222_381_034_453_374_5, 0.101_228_536_290_376_3];
    let c = (f.a + f.b) * 0.5;
    let phi_c = (c - xi).len() + (c - xo).len();
    let d = f.b - f.a;
    // (split where σ changes sign, as `facet_m`)
    let mut cuts = vec![0.0];
    cuts.extend(splits(f, xi, xo));
    cuts.push(1.0);
    let mut sum = C64::new(0.0, 0.0);
    for w2 in cuts.windows(2) {
        let (u0, u1) = (w2[0], w2[1]);
        let h = d.len() * (u1 - u0) / pieces as f64;
        let sg = sigma(f, xi, xo, f.a + d * (0.5 * (u0 + u1)));
        for i in 0..pieces {
            let m = u0 + (u1 - u0) * (i as f64 + 0.5) / pieces as f64;
            for (x, w) in X.iter().flat_map(|&x| [-x, x]).zip(W.iter().flat_map(|&w| [w, w])) {
                let p = f.a + d * (m + 0.5 * x * (u1 - u0) / pieces as f64);
                let (g, phi) = amp_at(f, k, xi, xo, p, sg, gam);
                sum += g * C64::from_polar(0.5 * h * w, -k * (phi - phi_c));
            }
        }
    }
    k * sum
}

/// The observation point unfolded into a root's frame: a beam whose launch ray left the root
/// (at `root`) at world angle `launch`, now runs along `d` from its virtual source `xv` after
/// `nr` reflections; p seen in that beam is, in the root's own frame, at distance |p − xv| in
/// the departure direction (reflections are an orthogonal map: a rotation for even nr, a
/// mirror for odd).
#[inline]
pub fn unfold(root: V2, launch: f64, d: V2, xv: V2, nr: u8, p: V2) -> V2 {
    let v = p - xv;
    let rel = v.angle() - d.angle();
    let dep = if nr % 2 == 0 { launch + rel } else { launch - rel };
    root + V2::from_angle(dep) * v.len()
}
