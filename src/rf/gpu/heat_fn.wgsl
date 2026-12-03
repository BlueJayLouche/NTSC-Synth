// ---- the heatmap's UTD (P5, design C5; v0.8.113 split out of heat.wgsl): the uniforms, the
// words and the wedge coefficient shared by the raster (`heat.wgsl`) and the fans' tables
// (`fantab.wgsl`), which concatenate it after common.wgsl.

// the grid (origin-relative metres), k and 1/λ at the heatmap frequency, the near-field clamp,
// the TX drawn, the lossy-wedge heuristic (0 Luebbers, 1 reciprocal), this batch's tree table,
// its record count, the output scale (1), the UTD boundary limit
struct HU {
    x0: f32, y1: f32, cell: f32, w: f32,
    h: f32, k: f32, inv_lambda: f32, rho_min: f32,
    src: u32, heur: u32, ttab: u32, n_recs: u32,
    // (P7) p2: the first record of this draw (the draws are cut into parts of ≤ 2 ms)
    scale: f32, eps_lim: f32, p2: u32, p3: u32,
};
@group(0) @binding(3) var<uniform> hu: HU;
// words: F(X) table (256 complex), fans (12 words + 6 per incident field; word 9: (v0.8.113)
// the fan's table header per TX, 32 words), (P5b) facets (12 words + 6 per incident field),
// per-batch tree tables (4 words per tree: kind 0 TX / 1 fan / 2 not drawn / 3 facet, TX index
// or fan / facet offset, TX mask, -), (v0.8.113) the fans' tables (`fantab.wgsl`)
@group(0) @binding(4) var<storage, read> hx: array<u32>;

const PI_F: f32 = 3.14159265358979;
const TAU_F: f32 = 6.28318530717959;
const E4: vec2<f32> = vec2<f32>(0.70710678, 0.70710678);

fn hxf(i: u32) -> f32 { return bitcast<f32>(hx[i]); }
fn cis(x: f32) -> vec2<f32> { return vec2<f32>(cos(x), sin(x)); }
// e^{−j2π·t} for t in turns (any size: reduced to [−½, ½] first)
fn cis_turns_neg(t: f32) -> vec2<f32> { return cis(-TAU_F * (t - round(t))); }

// UTD transition function (`physics::utd_f`: small form < 0.01, the 256-entry log table, the
// asymptotic form > 20)
fn utd_f(x: f32) -> vec2<f32> {
    if (x <= 0.0) { return vec2<f32>(0.0, 0.0); }
    if (x < 0.01) {
        let v = vec2<f32>(sqrt(PI_F * x), 0.0) - 2.0 * x * E4 - (2.0 / 3.0) * x * x * vec2<f32>(E4.x, -E4.y);
        return cmul(v, cis(0.78539816 + x));
    }
    if (x > 20.0) {
        let i = 1.0 / x;
        return vec2<f32>(1.0 - 0.75 * i * i + 75.0 / 16.0 * i * i * i * i, 0.5 * i - 15.0 / 8.0 * i * i * i);
    }
    let l0 = log(0.01);
    let l1 = log(20.0);
    let p = (log(x) - l0) / (l1 - l0) * 255.0;
    let i = min(u32(floor(p)), 254u);
    let w = p - f32(i);
    return mix(vec2<f32>(hxf(2u * i), hxf(2u * i + 1u)), vec2<f32>(hxf(2u * i + 2u), hxf(2u * i + 3u)), w);
}

// cot((π + σβ)/2n)·F(kL·a^σ(β)), KP's limit near the term's shadow boundary (`physics::cot_f`)
fn cot_f(n: f32, sigma: f32, beta: f32, kl: f32) -> vec2<f32> {
    let nn = round((beta + sigma * PI_F) / (TAU_F * n));
    let eps = PI_F + sigma * beta - sigma * TAU_F * n * nn;
    if (abs(eps) < hu.eps_lim) {
        var sg = 1.0;
        if (eps < 0.0) { sg = -1.0; }
        return n * cmul(vec2<f32>(sqrt(TAU_F * kl) * sg, 0.0) - 2.0 * kl * eps * E4, E4);
    }
    let psi = (PI_F + sigma * beta) / (2.0 * n);
    let c = (TAU_F * n * nn - beta) * 0.5;
    let a = 2.0 * cos(c) * cos(c);
    return (cos(psi) / sin(psi)) * utd_f(kl * a);
}

// A vertex: position, face-0 angle, n, kind (0 block corner, 1 wall end, 2 junction), its faces'
// surface tables, its incident fields, (v0.8.113) its tables' headers (one word per TX)
struct Fan { p: vec2<f32>, th0: f32, n: f32, kind: u32, s0: u32, sn: u32, n_inc: u32, inc: u32, tabs: u32 };
fn fan_at(o: u32) -> Fan {
    return Fan(vec2<f32>(hxf(o), hxf(o + 1u)), hxf(o + 2u), hxf(o + 3u), hx[o + 4u], hx[o + 5u], hx[o + 6u], hx[o + 7u], hx[o + 8u], hx[o + 9u]);
}
// a face's coefficient at grazing angle ψ (cos θ = |sin ψ|)
fn face_r(s: u32, psi: f32) -> vec2<f32> { return surf_rt(s, abs(sin(psi))).xy; }
fn face_t(s: u32, psi: f32) -> vec2<f32> { return surf_rt(s, abs(sin(psi))).zw; }

// 2D UTD wedge coefficient (`Wedge::d`: KP + the Luebbers / reciprocal face coefficients)
fn wedge_d(f: Fan, phi: f32, phi_p: f32, l: f32) -> vec2<f32> {
    let n = f.n;
    var psi0 = 0.5 * (phi_p + PI_F - phi);
    var psin = 0.5 * (PI_F + phi - phi_p);
    var psit = 0.5 * (phi + phi_p - PI_F);
    var psitn = 0.5 * ((2.0 * n + 1.0) * PI_F - phi - phi_p);
    if (hu.heur == 0u) {
        psi0 = phi_p;
        psin = n * PI_F - phi;
        psit = phi_p;
        psitn = n * PI_F - phi_p;
    }
    var r0 = face_r(f.s0, psi0);
    var rn = face_r(f.sn, psin);
    var t12 = vec2<f32>(1.0, 0.0);
    // (P5b) kind 3, a chain's rim: incident-shadow-boundary terms only
    if (f.kind == 3u) {
        r0 = vec2<f32>(0.0, 0.0);
        rn = vec2<f32>(0.0, 0.0);
    }
    if (f.kind == 1u || f.kind == 3u) {
        t12 = vec2<f32>(1.0, 0.0) - face_t(f.s0, psit);
    } else if (f.kind == 2u) {
        t12 = vec2<f32>(1.0, 0.0) - cmul(face_t(f.s0, psit), face_t(f.sn, psitn));
    }
    let bm = phi - phi_p;
    let bp = phi + phi_p;
    let kl = hu.k * l;
    let s = cmul(t12, cot_f(n, 1.0, bm, kl) + cot_f(n, -1.0, bm, kl)) + cmul(r0, cot_f(n, -1.0, bp, kl)) + cmul(rn, cot_f(n, 1.0, bp, kl));
    return cmul(vec2<f32>(E4.x, -E4.y), s) * (-1.0 / (2.0 * n * sqrt(TAU_F * hu.k)));
}

// (v0.8.113) a junction of penetrable walls lit from between them (`Wedge::d_tb`): the
// half-plane's (n = 2) incident-shadow-boundary terms × (T0 − Tn) at the boundary φ' + π
fn wedge_d_tb(f: Fan, phi: f32, phi_p: f32, l: f32) -> vec2<f32> {
    let b = phi_p + PI_F;
    let t12 = face_t(f.s0, b) - face_t(f.sn, b - f.n * PI_F);
    let bm = phi - phi_p;
    let kl = hu.k * l;
    let s = cmul(t12, cot_f(2.0, 1.0, bm, kl) + cot_f(2.0, -1.0, bm, kl));
    return cmul(vec2<f32>(E4.x, -E4.y), s) * (-1.0 / (4.0 * sqrt(TAU_F * hu.k)));
}

// (P7) the slope term of a grazing incidence (`Wedge::d_slope`, `physics::slope_phi`): ∂D/∂u' at
// φ' by a one-sided difference over GRAZE_STEP into the exterior, the observation moved out of
// the ±4-step bands round the stencil's shadow boundaries
const GRAZE: f32 = 1e-3;
fn wedge_d_slope(f: Fan, phi: f32, phi_p: f32, l: f32, dir: f32) -> vec2<f32> {
    let w = 4.0 * GRAZE;
    var pe = phi;
    let bs = array<f32, 4>(phi_p + PI_F, phi_p - PI_F, PI_F - phi_p, (2.0 * f.n - 1.0) * PI_F - phi_p);
    for (var i = 0u; i < 4u; i++) {
        let b = bs[i];
        let x = pe - b + PI_F;
        let dd = x - TAU_F * floor(x / TAU_F) - PI_F;
        if (abs(dd) < w) {
            pe = b + select(-w, w, dd >= 0.0);
        }
    }
    let e = GRAZE * dir;
    return (wedge_d(f, pe, phi_p, l) * -3.0 + wedge_d(f, pe, phi_p + e, l) * 4.0 - wedge_d(f, pe, phi_p + 2.0 * e, l)) * (1.0 / (2.0 * GRAZE));
}

