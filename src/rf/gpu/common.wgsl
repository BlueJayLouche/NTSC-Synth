// ---- RF tracer, GPU side: shared declarations (P4). Concatenated in front of one cast variant
// (cast_rt.wgsl: ray query on the RT cores; cast_grid.wgsl: uniform grid / brute force) and one
// kernel file (trace.wgsl, legs.wgsl). naga has no preprocessor: the Rust side joins the strings.
//
// 2D world in a thin 3D layer (design C1): every primitive is a segment; rays lie in z = 0.
// Coordinates are f32 relative to the scene centre (`Ctx` subtracts it), so 2 km worlds keep
// ~0.1 mm resolution. Everything exact (image method, path coefficients, delays) stays f64 on
// the CPU; the GPU finds candidates (ray trees, unique reflection sequences) and leg crossings
// (with a tolerance band the CPU re-checks exactly).

const NONE: u32 = 0xffffffffu;
const EV_R: u32 = 1u;
const EV_T: u32 = 2u;

// (28 words; `engine::Cfg` on the Rust side)
struct Cfg {
    n_prims: u32, n_trees: u32, cap: u32, hmask: u32,
    // eps: self-intersection of casts (f32); eps_x: the CPU's leg-end epsilon; tol: f32 error
    // floor of the leg tests (m); k: wavenumber at f_ref
    eps: f32, range: f32, tol: f32, k: f32,
    n_regions: u32, o_prims: u32, o_tabs: u32, o_trees: u32,
    o_skips: u32, o_regions: u32, o_rverts: u32, o_goff: u32,
    o_gids: u32, gnx: u32, gny: u32, gcell: f32,
    gx0: f32, gy0: f32, brute: u32, o_tstats: u32,
    eps_x: f32, seq_cap: u32, pad0: u32, pad1: u32,
};

@group(0) @binding(0) var<uniform> cfg: Cfg;
// read-only scene words: primitives, R/T tables, trees, skip lists, lossy regions, grid (CSR)
@group(0) @binding(1) var<storage, read> geo: array<u32>;

fn gf(i: u32) -> f32 { return bitcast<f32>(geo[i]); }
fn gv(i: u32) -> vec2<f32> { return vec2<f32>(bitcast<f32>(geo[i]), bitcast<f32>(geo[i + 1u])); }

// A primitive (12 words): a, b, unit normal (walls: left; block faces: outward), length,
// flags (bit 0 opaque, bit 1 one-sided, bit 2 (P5b) a facet of a curved reflector chain: it
// reflects by physical optics only, no specular child; bits 3.. free), surface table index,
// chain id (NONE: not in a chain).
struct Prim { a: vec2<f32>, b: vec2<f32>, nrm: vec2<f32>, len: f32, flags: u32, surf: u32, chain: u32 };
fn prim(i: u32) -> Prim {
    let o = cfg.o_prims + i * 12u;
    return Prim(gv(o), gv(o + 2u), gv(o + 4u), gf(o + 6u), geo[o + 7u], geo[o + 8u], geo[o + 9u]);
}
fn opaque(p: Prim) -> bool { return (p.flags & 1u) != 0u; }
fn one_sided(p: Prim) -> bool { return (p.flags & 2u) != 0u; }
fn is_facet(p: Prim) -> bool { return (p.flags & 4u) != 0u; }

// A ray tree (12 words): root position, kind (0 TX, 1 vertex), root skip list, limits, the
// pruning cutoff (linear), boundary rays on / off, (P7) the interaction-loss floor (linear |Π R·T|
// · lossy; 0: off).
struct Tree { o: vec2<f32>, kind: u32, skip_off: u32, skip_n: u32, max_refl: u32, max_trans: u32, max_recs: u32, cutoff: f32, boundary: u32, att: f32 };
fn tree(i: u32) -> Tree {
    let o = cfg.o_trees + i * 12u;
    return Tree(gv(o), geo[o + 2u], geo[o + 3u], geo[o + 4u], geo[o + 5u], geo[o + 6u], geo[o + 7u], gf(o + 8u), geo[o + 9u], gf(o + 10u));
}

// Skip set of a cast: a list in the scene words (root primitives) or one primitive.
struct Skip { off: u32, n: u32, one: u32 };
fn skipped(s: Skip, p: u32) -> bool {
    if (p == s.one) { return true; }
    for (var i = 0u; i < s.n; i++) {
        if (geo[cfg.o_skips + s.off + i] == p) { return true; }
    }
    return false;
}

fn cross2(a: vec2<f32>, b: vec2<f32>) -> f32 { return a.x * b.y - a.y * b.x; }

// Ray o + t·d (d unit) against segment p: (t, u), u ∈ [0, 1] on the segment; den = 0 → miss.
fn seg_tu(o: vec2<f32>, d: vec2<f32>, p: Prim) -> vec3<f32> {
    let e = p.b - p.a;
    let den = cross2(d, e);
    if (den == 0.0) { return vec3<f32>(-1.0, -1.0, 0.0); }
    let ao = p.a - o;
    return vec3<f32>(cross2(ao, e) / den, cross2(ao, d) / den, den);
}

// Closest-hit acceptance, as `Geometry::cast` (f32), with the segment `cfg.tol` longer at
// both ends: the CPU resolves rays through an endpoint exactly (snapped boundary rays and their
// mirror images often meet endpoints exactly in f64), f32 rounding would put half of them just
// past it. Candidates only: the image method decides every path exactly.
fn accept_hit(tu: vec3<f32>, tb: f32, plen: f32) -> bool {
    let du = cfg.tol / max(plen, 1e-30);
    return tu.z != 0.0 && tu.x > cfg.eps && tu.x < tb && tu.y >= -du && tu.y <= 1.0 + du;
}

// ---- event-sequence hashes (two 32-bit lanes; `trace_cpu::hash_push`)
fn fnv1a32(basis: u32, kind: u32, id: u32) -> u32 {
    var h = basis;
    for (var i = 0u; i < 4u; i++) { h = (h ^ ((kind >> (8u * i)) & 0xffu)) * 16777619u; }
    for (var i = 0u; i < 4u; i++) { h = (h ^ ((id >> (8u * i)) & 0xffu)) * 16777619u; }
    return h;
}
fn hash_push(h: vec2<u32>, kind: u32, id: u32) -> vec2<u32> {
    return vec2<u32>(h.x * 1373u + fnv1a32(0x811C9DC5u, kind, id), h.y * 7919u + fnv1a32(0x050C5D1Fu, kind, id));
}

// ---- surface coefficients at the trees' f_ref: R and T against |cos θ| (257-entry tables built
// on the CPU from `Surface::refl / trans`, linear interpolation; pruning estimates only)
fn surf_rt(s: u32, c: f32) -> vec4<f32> {
    let x = clamp(c, 0.0, 1.0) * 256.0;
    let i = min(u32(x), 255u);
    let w = x - f32(i);
    let o = cfg.o_tabs + (s * 257u + i) * 4u;
    let a = vec4<f32>(gf(o), gf(o + 1u), gf(o + 2u), gf(o + 3u));
    let b = vec4<f32>(gf(o + 4u), gf(o + 5u), gf(o + 6u), gf(o + 7u));
    return mix(a, b, w);
}
fn cmul(a: vec2<f32>, b: vec2<f32>) -> vec2<f32> { return vec2<f32>(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x); }

// ---- lossy regions: attenuation (dB) along a→b, as `Geometry::lossy_db` (brute force over the
// region edges: regions are few, simple polygons)
fn in_poly(off: u32, n: u32, p: vec2<f32>) -> bool {
    var inside = false;
    var j = n - 1u;
    for (var i = 0u; i < n; i++) {
        let a = gv(cfg.o_rverts + 2u * (off + i));
        let b = gv(cfg.o_rverts + 2u * (off + j));
        if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) { inside = !inside; }
        j = i;
    }
    return inside;
}
fn lossy_db(a: vec2<f32>, b: vec2<f32>) -> f32 {
    if (cfg.n_regions == 0u) { return 0.0; }
    let d = b - a;
    let len = length(d);
    if (len <= 0.0) { return 0.0; }
    var db = 0.0;
    for (var r = 0u; r < cfg.n_regions; r++) {
        let ro = cfg.o_regions + r * 4u;
        let off = geo[ro];
        let n = geo[ro + 1u];
        let dbm = gf(ro + 2u);
        if (n < 3u || dbm == 0.0) { continue; }
        // crossing parameters (at most 30 per region here: the estimate only prunes)
        var ts: array<f32, 32>;
        ts[0] = 0.0;
        ts[1] = 1.0;
        var nt = 2u;
        for (var i = 0u; i < n; i++) {
            let p = gv(cfg.o_rverts + 2u * (off + i));
            let q = gv(cfg.o_rverts + 2u * (off + (i + 1u) % n));
            let e = q - p;
            let den = cross2(d, e);
            if (den == 0.0) { continue; }
            let t = cross2(p - a, e) / den;
            let u = cross2(p - a, d) / den;
            if (t > 0.0 && t < 1.0 && u >= 0.0 && u <= 1.0 && nt < 32u) { ts[nt] = t; nt++; }
        }
        // insertion sort
        for (var i = 1u; i < nt; i++) {
            let v = ts[i];
            var j = i;
            while (j > 0u && ts[j - 1u] > v) { ts[j] = ts[j - 1u]; j--; }
            ts[j] = v;
        }
        var inside = 0.0;
        for (var i = 0u; i + 1u < nt; i++) {
            if (in_poly(off, n, a + d * (0.5 * (ts[i] + ts[i + 1u])))) { inside += ts[i + 1u] - ts[i]; }
        }
        db += dbm * inside * len;
    }
    return db;
}

// |½H0^(2)(kd)| (TX roots) or 1/√d (vertex roots): the pruning estimate of the spreading
fn spread(kind: u32, d: f32) -> f32 {
    let dd = max(d, 1e-3);
    if (kind == 1u) { return inverseSqrt(dd); }
    let x = cfg.k * dd;
    if (x >= 1.0) {
        // Hankel expansion: |1 + j/(8x) − 9/(128x²)|·√(2/(πx))
        let re = 1.0 - 9.0 / (128.0 * x * x);
        let im = 1.0 / (8.0 * x);
        return 0.5 * sqrt(2.0 / (3.14159265 * x)) * sqrt(re * re + im * im);
    }
    // small argument: J0 ≈ 1 − x²/4, Y0 ≈ (2/π)(ln(x/2) + γ)·J0 (the near field is never pruned)
    let j0 = 1.0 - 0.25 * x * x;
    let y0 = 0.63661977 * (log(0.5 * x) + 0.57721566) * j0;
    return 0.5 * sqrt(j0 * j0 + y0 * y0);
}
