// ---- the heatmap raster (P5, design C5). Concatenated after common.wgsl (scene words: the R / T
// tables at the trees' f_ref = the heatmap frequency, the lossy regions) and heat_fn.wgsl (the
// uniforms, the words, the UTD).
//
// Every record r of a kept ray-tree batch is one instance: with its `next` it bounds a beam quad
// (same events, same end primitive: `RayTree::is_quad`), corners a.o, a.e, b.e, b.o, drawn as two
// triangles. Adjacent quads share their edge's vertices bit for bit (both computed from the same
// record), so the rasteriser's fill rule covers each cell centre once. The fragment shader gives
// the cell the beam's exact field from its virtual source x_v (the CPU form is
// `heatmap::raster_cpu`):
//   TX tree:  a(w)·lf·½H0^(2)(k|p − x_v|)
//   vertex fan: a(w)·lf·Σ_i E_i·D(φ, φ'_i; L_i)·e^{−jks}/√s,  L_i = s'_i s/(s'_i + s)
//     (v0.8.113: the sum from the fan's (φ, s) table, `fantab.wgsl`)
//   (P5b) facet fan: a(w)·lf·Σ_i e_i·PO(x_i → p')·e^{−jk(|c − x_i| + s)}, p' = p unfolded into
//     the facet's frame, PO the facet's physical-optics integral (`rf::po`, the same pieces)
// a(w): the two rays' coefficient products interpolated across the beam (`quad_weight`), lf the
// lossy regions (interpolated up to the beam's origin, exact after). Output (Re, Im, 1, 0) with
// additive blending (`fs`; without FLOAT32_BLENDABLE fixed-point atomics, `fs_fix`): the sum of
// every beam of one TX (`hu.src`) per cell, and the beam count.
// Vertical polarisation (TMz) only (owner I.6).
// Phases: the distance in wavelengths reduced to [−½, ½) turn before sin / cos (WGSL's sin / cos
// are only accurate on [−π, π]).

struct Rec {
    o: vec2<f32>, d: vec2<f32>, xv: vec2<f32>, amp: vec2<f32>,
    t: f32, lvl: f32, lossy: f32, ang: f32,
    hrd: vec2<u32>, hfull: vec2<u32>,
    parent: u32, next: u32, cr: u32, ct: u32,
    hit: u32, frm: u32, tree: u32, bits: u32,
    launch: u32, pad: u32,
};
@group(0) @binding(2) var<storage, read> recs: array<Rec>;

// 1: the record has a quad on its left (`heat_flags.wgsl`)
@group(0) @binding(5) var<storage, read> qflag: array<u32>;
// the fixed-point target of devices without FLOAT32_BLENDABLE (`fs_fix`): per TX and cell
// Re, Im × FIX and the beam count, summed with atomics
@group(0) @binding(6) var<storage, read_write> acc: array<atomic<i32>>;
const FIX: f32 = 16777216.0;
// (v0.8.113) the fans' tables (`fantab.wgsl`): Σ_i e_i·D_i(φ, L_i(s)) per fan and TX on a (φ, s)
// grid, each cell of a fan's beams interpolating it
@group(0) @binding(7) var<storage, read> ftab: array<vec2<f32>>;

// A fan's factor of TX hu.src at departure angle φ and distance s: its table's node interval
// (buckets, then a step or two), linear in φ (a boundary node's sides: the one toward the
// interval) and in u = ln(s·s_ref/(s + s_ref)) (`rf::fantab::FanTab::at`)
fn fan_tab(f: Fan, phi: f32, s: f32) -> vec2<f32> {
    let th = hx[f.tabs + hu.src];
    if (th == NONE) { return vec2<f32>(0.0, 0.0); }
    let nn = hx[th];
    let ns = hx[th + 1u];
    let no = hx[th + 2u];
    let vo = hx[th + 6u];
    let p = clamp(phi, 0.0, hxf(no + nn - 1u));
    var j = hx[hx[th + 3u] + min(u32(p * hxf(th + 9u)), hx[th + 4u] - 1u)];
    // (f32's bucket can round past the node: back, then on)
    while (j > 0u && hxf(no + j) > p) {
        j -= 1u;
    }
    while (j + 1u < nn && hxf(no + j + 1u) <= p) {
        j += 1u;
    }
    let j1 = min(j + 1u, nn - 1u);
    let a0 = hxf(no + j);
    let a1 = hxf(no + j1);
    var t = 0.0;
    if (a1 > a0) { t = clamp((p - a0) / (a1 - a0), 0.0, 1.0); }
    let sr = hxf(th + 10u);
    let u = clamp((log(max(s * sr / (s + sr), 1e-30)) - hxf(th + 11u)) / hxf(th + 12u), 0.0, f32(ns - 1u));
    let m = min(u32(u), ns - 2u);
    let w = u - f32(m);
    let lo = mix(ftab[vo + (2u * j + 1u) * ns + m], ftab[vo + 2u * j1 * ns + m], t);
    let hi = mix(ftab[vo + (2u * j + 1u) * ns + m + 1u], ftab[vo + 2u * j1 * ns + m + 1u], t);
    return mix(lo, hi, w);
}
fn ttab_kind(t: u32) -> u32 { return hx[hu.ttab + 4u * t]; }
fn ttab_a(t: u32) -> u32 { return hx[hu.ttab + 4u * t + 1u]; }
fn ttab_mask(t: u32) -> u32 { return hx[hu.ttab + 4u * t + 2u]; }
fn ra(v: vec2<f32>, w: vec2<f32>) -> f32 { return atan2(cross2(v, w), dot(v, w)); }

// edges: bit 0 the quad's a-ray, bit 1 its b-ray is an edge of the beam (tested exactly)
struct VOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) @interpolate(flat) rec: u32,
    @location(1) @interpolate(flat) edges: u32,
};

fn ndc(q: vec2<f32>) -> vec4<f32> {
    return vec4<f32>((q.x - hu.x0) / (hu.w * hu.cell) * 2.0 - 1.0, 1.0 - (hu.y1 - q.y) / (hu.h * hu.cell) * 2.0, 0.0, 1.0);
}

// end of a record's segment: its hit, or for an escaping ray a point beyond the whole grid
// (`heatmap::far_end`: a function of the record alone, so shared edges stay shared)
fn far_end(r: Rec) -> vec2<f32> {
    if (r.hit != NONE) { return r.o + r.d * r.t; }
    let c = vec2<f32>(hu.x0 + 0.5 * hu.w * hu.cell, hu.y1 - 0.5 * hu.h * hu.cell);
    let rad = 0.5 * hu.cell * sqrt(hu.w * hu.w + hu.h * hu.h) + 2.0 * hu.cell;
    return r.o + r.d * (length(r.o - c) + rad);
}

fn drawn(a: Rec) -> bool {
    if (a.tree == NONE || a.next == NONE) { return false; }
    let k = ttab_kind(a.tree);
    if (k == 0u) { return ttab_a(a.tree) == hu.src; }
    if (k == 1u || k == 3u) { return hu.src < 32u && (ttab_mask(a.tree) & (1u << hu.src)) != 0u; }
    return false;
}

@vertex
fn vs(@builtin(vertex_index) vi: u32, @builtin(instance_index) ii0: u32) -> VOut {
    let ii = ii0 + hu.p2;
    var o: VOut;
    // (a culled quad: all six vertices on one point, nothing is rasterised)
    o.pos = vec4<f32>(-2.0, -2.0, 0.0, 1.0);
    o.rec = ii;
    if (ii >= hu.n_recs) { return o; }
    let a = recs[ii];
    if (!drawn(a)) { return o; }
    let b = recs[a.next];
    if (b.tree != a.tree || any(a.hfull != b.hfull) || a.hit != b.hit) { return o; }
    var p0 = a.o;
    var p1 = far_end(a);
    var p2 = far_end(b);
    var p3 = b.o;
    // a sliver narrower than 1e-3 of a cell holds no cell centre (but by rounding): not drawn
    // (its edges' inside tests would be rounding noise)
    if (max(length(p2 - p1), length(p3 - p0)) < 1e-3 * hu.cell) { return o; }
    // the beam's own edges (no neighbour quad there) move out by a cell; the fragment shader
    // keeps exactly the cells on the inside of the true edge. Shared edges stay where they are
    // (both quads compute them from the same record: the fill rule covers each cell once).
    let lb = qflag[ii] == 0u;
    var rb = true;
    if (b.next != NONE) {
        let c = recs[b.next];
        rb = !(c.tree == b.tree && all(b.hfull == c.hfull) && b.hit == c.hit);
    }
    let ma = 0.5 * (p0 + p1);
    let mb = 0.5 * (p2 + p3);
    if (lb) {
        let da = normalize(p1 - p0);
        var nl = vec2<f32>(-da.y, da.x);
        if (dot(nl, mb - p0) > 0.0) { nl = -nl; }
        p0 += nl * hu.cell;
        p1 += nl * hu.cell;
    }
    if (rb) {
        let db = normalize(p2 - p3);
        var nr = vec2<f32>(-db.y, db.x);
        if (dot(nr, ma - p3) > 0.0) { nr = -nr; }
        p2 += nr * hu.cell;
        p3 += nr * hu.cell;
    }
    var q = p0;
    switch (vi) {
        case 1u: { q = p1; }
        case 2u, 4u: { q = p2; }
        case 5u: { q = p3; }
        default: { q = p0; }
    }
    o.pos = ndc(q);
    o.edges = u32(lb) | (u32(rb) << 1u);
    return o;
}

// ½H0^(2)(k s), s clamped at 0.05 λ: A&S 9.4.1–9.4.2 below x = 3, 9.4.3 above (|ε| < 1e-7)
fn half_h0(s0: f32) -> vec2<f32> {
    let s = max(s0, hu.rho_min);
    let x = hu.k * s;
    if (x >= 3.0) {
        let t = 3.0 / x;
        let f0 = 0.79788456 + t * (-0.00000077 + t * (-0.00552740 + t * (-0.00009512 + t * (0.00137237 + t * (-0.00072805 + t * 0.00014476)))));
        let thc = -0.78539816 + t * (-0.04166397 + t * (-0.00003954 + t * (0.00262573 + t * (-0.00054125 + t * (-0.00029333 + t * 0.00013558)))));
        // H0^(2) = f0/√x · e^{−j(x + thc)}, e^{−jx} from the distance in wavelengths
        return cmul(cis_turns_neg(s * hu.inv_lambda), cis(-thc)) * (0.5 * f0 / sqrt(x));
    }
    let y = x / 3.0;
    let y2 = y * y;
    let j0 = 1.0 + y2 * (-2.2499997 + y2 * (1.2656208 + y2 * (-0.3163866 + y2 * (0.0444479 + y2 * (-0.0039444 + y2 * 0.0002100)))));
    let y0 = 0.63661977 * log(0.5 * x) * j0 + 0.36746691 + y2 * (0.60559366 + y2 * (-0.74350384 + y2 * (0.25300117 + y2 * (-0.04261214 + y2 * (0.00427916 - y2 * 0.00024846)))));
    return vec2<f32>(0.5 * j0, -0.5 * y0);
}

// ---- (P5b) physical optics over one facet (`rf::po::facet_with`, same pieces and closed form)

// e^{−jx} for any x (reduced to [−π, π] first)
fn cisn(x: f32) -> vec2<f32> { return cis_turns_neg(x / TAU_F); }

// ½H0^(2)(k s)·e^{+jks}: `half_h0` without its delay phase
fn half_h0_nd(s0: f32) -> vec2<f32> {
    let s = max(s0, hu.rho_min);
    let x = hu.k * s;
    if (x >= 3.0) {
        let t = 3.0 / x;
        let f0 = 0.79788456 + t * (-0.00000077 + t * (-0.00552740 + t * (-0.00009512 + t * (0.00137237 + t * (-0.00072805 + t * 0.00014476)))));
        let thc = -0.78539816 + t * (-0.04166397 + t * (-0.00003954 + t * (0.00262573 + t * (-0.00054125 + t * (-0.00029333 + t * 0.00013558)))));
        return cis(-thc) * (0.5 * f0 / sqrt(x));
    }
    let y = x / 3.0;
    let y2 = y * y;
    let j0 = 1.0 + y2 * (-2.2499997 + y2 * (1.2656208 + y2 * (-0.3163866 + y2 * (0.0444479 + y2 * (-0.0039444 + y2 * 0.0002100)))));
    let y0 = 0.63661977 * log(0.5 * x) * j0 + 0.36746691 + y2 * (0.60559366 + y2 * (-0.74350384 + y2 * (0.25300117 + y2 * (-0.04261214 + y2 * (0.00427916 - y2 * 0.00024846)))));
    return cmul(vec2<f32>(0.5 * j0, -0.5 * y0), cis(x));
}

// −j·½H1^(2)(k s)·e^{+jks} (the normal-derivative wave, `physics::free_space_nodelay_d`): A&S
// 9.4.4–9.4.5 below x = 3, 9.4.6 above (|ε| ≤ 1.3e-7)
fn half_h1_nd(s0: f32) -> vec2<f32> {
    let s = max(s0, hu.rho_min);
    let x = hu.k * s;
    if (x >= 3.0) {
        let t = 3.0 / x;
        let f1 = 0.79788456 + t * (0.00000156 + t * (0.01659667 + t * (0.00017105 + t * (-0.00249511 + t * (0.00113653 - t * 0.00020033)))));
        let thc = -2.35619449 + t * (0.12499612 + t * (0.00005650 + t * (-0.00637879 + t * (0.00074348 + t * (0.00079824 - t * 0.00029166)))));
        // H1^(2) = f1/√x·e^{−j(x + thc)}; × e^{jx} × (−j/2)
        return cmul(vec2<f32>(0.0, -0.5), cis(-thc)) * (f1 / sqrt(x));
    }
    let y = x / 3.0;
    let y2 = y * y;
    let j1 = x * (0.5 + y2 * (-0.56249985 + y2 * (0.21093573 + y2 * (-0.03954289 + y2 * (0.00443319 + y2 * (-0.00031761 + y2 * 0.00001109))))));
    let y1 = (0.63661977 * x * log(0.5 * x) * j1 - 0.6366198 + y2 * (0.2212091 + y2 * (2.1682709 + y2 * (-1.3164827 + y2 * (0.3123951 + y2 * (-0.0400976 + y2 * 0.0027873)))))) / x;
    // −j/2·(J1 − jY1) = (−Y1/2, −J1/2)
    return cmul(vec2<f32>(-0.5 * y1, -0.5 * j1), cis(x));
}

// A facet: endpoints, normal, surface table, its incident fields
struct Fct { a: vec2<f32>, b: vec2<f32>, n: vec2<f32>, surf: u32, n_inc: u32, inc: u32 };
fn fct_at(o: u32) -> Fct {
    return Fct(vec2<f32>(hxf(o), hxf(o + 1u)), vec2<f32>(hxf(o + 2u), hxf(o + 3u)), vec2<f32>(hxf(o + 4u), hxf(o + 5u)), hx[o + 6u], hx[o + 7u], hx[o + 8u]);
}

// amplitude Γ(θ_F)·½σ·[c_i D_i A_s + c_s A_i D_s] and relative phase k(ρ_i + ρ_s − Φ_c) at q
fn po_at(f: Fct, xi: vec2<f32>, xo: vec2<f32>, q: vec2<f32>, phc: f32, sgn: f32) -> vec3<f32> {
    let vi = xi - q;
    let vo = xo - q;
    let ri = max(length(vi), 1e-6);
    let ro = max(length(vo), 1e-6);
    let ui = vi / ri;
    let uo = vo / ro;
    let ci = dot(ui, f.n);
    let co = dot(uo, f.n);
    let sg = 0.5 * sgn;
    let cf = min(0.5 * length(ui + uo), 1.0);
    let br = ci * cmul(half_h1_nd(ri), half_h0_nd(ro)) + co * cmul(half_h0_nd(ri), half_h1_nd(ro));
    let g = cmul(surf_rt(f.surf, cf).xy, br) * sg;
    return vec3<f32>(g, hu.k * (ri + ro - phc));
}

// ∫ over the facet's parameter range [u0, u1] in m pieces (`po::range`)
fn po_range(f: Fct, xi: vec2<f32>, xo: vec2<f32>, phc: f32, u0: f32, u1: f32, m: u32) -> vec2<f32> {
    let d = f.b - f.a;
    let h = length(d) * (u1 - u0) / f32(m);
    // σ of this sub-range from its middle (`po::range`)
    let qc = f.a + d * (0.5 * (u0 + u1));
    let sgn = sign(dot(normalize(xi - qc), f.n) + dot(normalize(xo - qc), f.n));
    var sum = vec2<f32>(0.0, 0.0);
    var pa = po_at(f, xi, xo, f.a + d * u0, phc, sgn);
    for (var i = 0u; i < m; i++) {
        let pb = po_at(f, xi, xo, f.a + d * (u0 + (u1 - u0) * f32(i + 1u) / f32(m)), phc, sgn);
        let pm = po_at(f, xi, xo, f.a + d * (u0 + (u1 - u0) * (f32(i) + 0.5) / f32(m)), phc, sgn);
        // the phase's deviation from its chord at the midpoint: the quadratic term
        let dev = pm.z - 0.5 * (pa.z + pb.z);
        sum += cmul(cisn(pa.z), piece_int(pa.xy, pm.xy, pb.xy, pb.z - pa.z, dev)) * h;
        pa = pb;
    }
    return sum;
}

// ∫0^1 g(u)·e^{−j(Δu + ε·4u(1−u))} du, g quadratic through g_a, g_m, g_b, e^{−jεw} to ε²
// (`po::piece_integral`): moments ∫0^1 u^m e^{−jΔu}du by series below |Δ| = 4, upward
// recursion above
fn piece_int(ga: vec2<f32>, gm: vec2<f32>, gb: vec2<f32>, d: f32, eps: f32) -> vec2<f32> {
    var im: array<vec2<f32>, 7>;
    if (abs(d) < 4.0) {
        var t = vec2<f32>(1.0, 0.0);
        for (var k = 0u; k < 24u; k++) {
            for (var m = 0u; m < 7u; m++) {
                im[m] += t / f32(m + k + 1u);
            }
            t = cmul(t, vec2<f32>(0.0, -d)) / f32(k + 1u);
        }
    } else {
        let em = cisn(d);
        let jd = vec2<f32>(0.0, 1.0 / d);
        im[0] = cmul(jd, em - vec2<f32>(1.0, 0.0));
        for (var m = 1u; m < 7u; m++) {
            im[m] = cmul(jd, em - f32(m) * im[m - 1u]);
        }
    }
    let e2 = eps * eps;
    var q: array<vec2<f32>, 5>;
    q[0] = vec2<f32>(1.0, 0.0);
    q[1] = vec2<f32>(0.0, -4.0 * eps);
    q[2] = vec2<f32>(-8.0 * e2, 4.0 * eps);
    q[3] = vec2<f32>(16.0 * e2, 0.0);
    q[4] = vec2<f32>(-8.0 * e2, 0.0);
    var p: array<vec2<f32>, 3>;
    p[0] = ga;
    p[1] = -3.0 * ga + 4.0 * gm - gb;
    p[2] = 2.0 * ga - 4.0 * gm + 2.0 * gb;
    var sum = vec2<f32>(0.0, 0.0);
    for (var m = 0u; m < 7u; m++) {
        var c = vec2<f32>(0.0, 0.0);
        for (var a = 0u; a < 3u; a++) {
            if (m >= a && m - a < 5u) { c += cmul(p[a], q[m - a]); }
        }
        sum += cmul(c, im[m]);
    }
    return sum;
}

// the facet's field at xo for a unit line source at xi, delay of the centre path removed
fn po_facet(f: Fct, xi: vec2<f32>, xo: vec2<f32>) -> vec2<f32> {
    let d = f.b - f.a;
    let l = length(d);
    let c = 0.5 * (f.a + f.b);
    // (the points' distances from the facet, at least the near-field clamp: `po::pieces`)
    let lmin = max(hu.rho_min, 1e-3);
    let dd = max(dot(d, d), 1e-30);
    let ri = max(length(f.a + d * clamp(dot(xi - f.a, d) / dd, 0.0, 1.0) - xi), lmin);
    let ro = max(length(f.a + d * clamp(dot(xo - f.a, d) / dd, 0.0, 1.0) - xo), lmin);
    let hp = sqrt(8.0 * 0.1 / (hu.k * (1.0 / ri + 1.0 / ro)));
    let h = min(hp, min(ri, ro));
    let m = u32(clamp(ceil(l / h), 1.0, 256.0));
    let phc = length(c - xi) + length(c - xo);
    // split where σ changes sign (`po::splits`: the internal and external division points of
    // the feet by |h_i| : |h_s|, when xi and xo lie on opposite sides)
    var cuts = array<f32, 4>(0.0, 1.0, 1.0, 1.0);
    var nc = 1u;
    let hi = dot(xi - f.a, f.n);
    let ho = dot(xo - f.a, f.n);
    if (hi * ho < 0.0) {
        let ui = dot(xi - f.a, d) / dd;
        let uo = dot(xo - f.a, d) / dd;
        let a = abs(hi);
        let b = abs(ho);
        var s0 = (a * uo + b * ui) / (a + b);
        var s1 = 2.0;
        if (abs(a - b) > 1e-6 * (a + b)) { s1 = (a * uo - b * ui) / (a - b); }
        if (s1 < s0) { let t = s0; s0 = s1; s1 = t; }
        if (s0 > 1e-6 && s0 < 1.0 - 1e-6) { cuts[nc] = s0; nc += 1u; }
        if (s1 > 1e-6 && s1 < 1.0 - 1e-6) { cuts[nc] = s1; nc += 1u; }
    }
    cuts[nc] = 1.0;
    var sum = vec2<f32>(0.0, 0.0);
    for (var i = 0u; i < nc; i++) {
        let mi = max(u32(ceil(f32(m) * (cuts[i + 1u] - cuts[i]))), 1u);
        sum += po_range(f, xi, xo, phc, cuts[i], cuts[i + 1u], mi);
    }
    return sum * hu.k;
}

// p strictly on the side of the line e0→e1 where the quad's other corners r1, r2 are (the one
// farther from the line decides: a robust sign for thin quads)
fn inside_edge(p: vec2<f32>, e0: vec2<f32>, e1: vec2<f32>, r1: vec2<f32>, r2: vec2<f32>) -> bool {
    let e = e1 - e0;
    let c1 = cross2(e, r1 - e0);
    let c2 = cross2(e, r2 - e0);
    var r = c1;
    if (abs(c2) > abs(c1)) { r = c2; }
    return cross2(e, p - e0) * r > 0.0;
}

// The beam's field at the fragment's cell, scaled by hu.scale; z = 0: the cell is outside the
// beam's exact edge (the caller discards it).
fn beam_field(v: VOut) -> vec3<f32> {
    let p = vec2<f32>(hu.x0 + v.pos.x * hu.cell, hu.y1 - v.pos.y * hu.cell);
    let a = recs[v.rec];
    let b = recs[a.next];
    // a quad with an edge of the beam was drawn larger (`vs`): keep exactly the cells inside it
    // — strictly inside its beam edges and its far and origin edges in f32 world coordinates (at
    // grazing incidence the widened quad reaches across the wall it ends on)
    if (v.edges != 0u) {
        let a1 = far_end(a);
        let b1 = far_end(b);
        // (a ray edge shared with the neighbour quad is left to the fill rule: testing it here
        // and not there would open a gap)
        if ((v.edges & 1u) != 0u && !inside_edge(p, a.o, a1, b1, b.o)) { return vec3<f32>(0.0, 0.0, 0.0); }
        if ((v.edges & 2u) != 0u && !inside_edge(p, b.o, b1, a1, a.o)) { return vec3<f32>(0.0, 0.0, 0.0); }
        if (!inside_edge(p, a1, b1, a.o, b.o)) { return vec3<f32>(0.0, 0.0, 0.0); }
        if (length(b.o - a.o) > 0.0 && !inside_edge(p, a.o, b.o, a1, b1)) { return vec3<f32>(0.0, 0.0, 0.0); }
    }
    // where p lies across the beam (`RayTree::quad_weight`): the fan angle (point fans) or the
    // origin point on the parent's primitive (rays from the virtual source)
    var w = 0.0;
    var o_pt = a.o;
    if (length(b.o - a.o) <= cfg.eps) {
        let dt = ra(a.d, b.d);
        if (dt != 0.0) { w = clamp(ra(a.d, p - a.o) / dt, 0.0, 1.0); }
    } else {
        let u = b.o - a.o;
        let wv = p - a.xv;
        let den = cross2(wv, u);
        var s = 0.0;
        if (den != 0.0) { s = cross2(a.o - a.xv, wv) / den; }
        w = clamp(s, 0.0, 1.0);
        o_pt = a.o + u * w;
    }
    let amp = mix(a.amp, b.amp, w);
    let lossy = mix(a.lossy, b.lossy, w) + lossy_db(o_pt, p);
    var lf = 1.0;
    if (lossy != 0.0) { lf = pow(10.0, -lossy / 20.0); }
    let s = length(p - a.xv);
    var e = vec2<f32>(0.0, 0.0);
    let tk = ttab_kind(a.tree);
    if (tk == 0u) {
        e = cmul(amp, half_h0(s)) * lf;
    } else if (tk == 3u) {
        // (P5b) a facet's beam: the cell unfolded into the facet's frame (the beam's reflections
        // undone, nr's parity), each incident field's PO integral to it
        let fc = fct_at(ttab_a(a.tree));
        let ctr = 0.5 * (fc.a + fc.b);
        let rel = ra(a.d, p - a.xv);
        var dep = a.ang + rel;
        if ((a.bits & 1u) == 1u) { dep = a.ang - rel; }
        dep = dep - TAU_F * round(dep / TAU_F);
        let pp = ctr + cis(dep) * s;
        var g = vec2<f32>(0.0, 0.0);
        for (var i = 0u; i < fc.n_inc; i++) {
            let o = fc.inc + 6u * i;
            if (hx[o + 4u] != hu.src) { continue; }
            let xin = vec2<f32>(hxf(o), hxf(o + 1u));
            let po = po_facet(fc, xin, pp);
            g += cmul(cmul(vec2<f32>(hxf(o + 2u), hxf(o + 3u)), po), cis_turns_neg((length(ctr - xin) + s) * hu.inv_lambda));
        }
        e = cmul(amp, g) * lf;
    } else {
        let f = fan_at(ttab_a(a.tree));
        // departure angle at the vertex: undo the beam's reflections (nr's parity)
        let rel = ra(a.d, p - a.xv);
        var ang = a.ang + rel;
        if ((a.bits & 1u) == 1u) { ang = a.ang - rel; }
        var phi = ang - f.th0;
        phi = phi - TAU_F * floor(phi / TAU_F);
        // (v0.8.113) Σ_i E_i·D(φ, φ'_i; L_i) from the fan's table (before: every incident field's
        // wedge coefficient here, 98 % of the heatmap's work)
        let g = fan_tab(f, phi, s);
        e = cmul(cmul(amp, g), cis_turns_neg(s * hu.inv_lambda)) * (lf * inverseSqrt(max(s, 1e-9)));
    }
    return vec3<f32>(e * hu.scale, 1.0);
}

// float32 target with additive blending: (Re, Im, 1, 0) per beam
@fragment
fn fs(v: VOut) -> @location(0) vec4<f32> {
    let f = beam_field(v);
    if (f.z == 0.0) { discard; }
    return vec4<f32>(f.xy, 1.0, 0.0);
}

// fixed-point fallback (no FLOAT32_BLENDABLE): the same sums with integer atomics
@fragment
fn fs_fix(v: VOut) -> @location(0) vec4<f32> {
    let f = beam_field(v);
    if (f.z == 0.0) { discard; }
    let c = (hu.src * u32(hu.w) * u32(hu.h) + u32(v.pos.y) * u32(hu.w) + u32(v.pos.x)) * 3u;
    atomicAdd(&acc[c], i32(round(f.x * FIX)));
    atomicAdd(&acc[c + 1u], i32(round(f.y * FIX)));
    atomicAdd(&acc[c + 2u], 1);
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
