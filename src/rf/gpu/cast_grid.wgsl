// ---- cast variant 2: compute only (any wgpu adapter). Up to 64 primitives brute force,
// otherwise a uniform grid (CSR cell lists built on the CPU, conservative: each primitive in
// every cell its slightly fattened segment touches) walked with Amanatides–Woo DDA (design C2).

struct Hit { t: f32, prim: u32 };

fn test_prim(o: vec2<f32>, d: vec2<f32>, sk: Skip, pid: u32, best: ptr<function, Hit>) {
    if (skipped(sk, pid)) { return; }
    let pr = prim(pid);
    let tu = seg_tu(o, d, pr);
    if (accept_hit(tu, (*best).t, pr.len)) { *best = Hit(tu.x, pid); }
}

// The ray's span inside the grid box and its first cell: (t0, t1) and the DDA state.
struct Dda { t0: f32, t1: f32, ix: i32, iy: i32, sx: i32, sy: i32, tnx: f32, tny: f32, tdx: f32, tdy: f32 };
fn dda_start(o: vec2<f32>, d: vec2<f32>, tlo: f32, thi: f32) -> Dda {
    let g0 = vec2<f32>(cfg.gx0, cfg.gy0);
    let cs = cfg.gcell;
    let g1 = g0 + vec2<f32>(f32(cfg.gnx), f32(cfg.gny)) * cs;
    var t0 = tlo;
    var t1 = thi;
    var r = Dda(1.0, 0.0, 0, 0, 1, 1, 1e30, 1e30, 1e30, 1e30);
    if (d.x != 0.0) {
        let a = (g0.x - o.x) / d.x;
        let b = (g1.x - o.x) / d.x;
        t0 = max(t0, min(a, b));
        t1 = min(t1, max(a, b));
    } else if (o.x < g0.x || o.x > g1.x) { return r; }
    if (d.y != 0.0) {
        let a = (g0.y - o.y) / d.y;
        let b = (g1.y - o.y) / d.y;
        t0 = max(t0, min(a, b));
        t1 = min(t1, max(a, b));
    } else if (o.y < g0.y || o.y > g1.y) { return r; }
    if (t0 > t1) { return r; }
    let p = o + d * t0;
    r.t0 = t0;
    r.t1 = t1;
    r.ix = clamp(i32(floor((p.x - g0.x) / cs)), 0, i32(cfg.gnx) - 1);
    r.iy = clamp(i32(floor((p.y - g0.y) / cs)), 0, i32(cfg.gny) - 1);
    if (d.x > 0.0) {
        r.sx = 1;
        r.tnx = (g0.x + f32(r.ix + 1) * cs - o.x) / d.x;
        r.tdx = cs / d.x;
    } else if (d.x < 0.0) {
        r.sx = -1;
        r.tnx = (g0.x + f32(r.ix) * cs - o.x) / d.x;
        r.tdx = -cs / d.x;
    }
    if (d.y > 0.0) {
        r.sy = 1;
        r.tny = (g0.y + f32(r.iy + 1) * cs - o.y) / d.y;
        r.tdy = cs / d.y;
    } else if (d.y < 0.0) {
        r.sy = -1;
        r.tny = (g0.y + f32(r.iy) * cs - o.y) / d.y;
        r.tdy = -cs / d.y;
    }
    return r;
}
// Step to the next cell; false when the ray leaves the grid or its span.
fn dda_step(r: ptr<function, Dda>) -> bool {
    if ((*r).tnx < (*r).tny) {
        if ((*r).tnx > (*r).t1) { return false; }
        (*r).ix += (*r).sx;
        (*r).tnx += (*r).tdx;
        if ((*r).ix < 0 || (*r).ix >= i32(cfg.gnx)) { return false; }
    } else {
        if ((*r).tny > (*r).t1) { return false; }
        (*r).iy += (*r).sy;
        (*r).tny += (*r).tdy;
        if ((*r).iy < 0 || (*r).iy >= i32(cfg.gny)) { return false; }
    }
    return true;
}
fn cell_of(r: Dda) -> u32 { return u32(r.iy) * cfg.gnx + u32(r.ix); }

// Closest hit of o + t·d (d unit), t ∈ (eps, tmax), skipping `sk`.
fn cast_ray(o: vec2<f32>, d: vec2<f32>, tmax: f32, sk: Skip) -> Hit {
    var best = Hit(tmax, NONE);
    if (cfg.brute != 0u) {
        for (var i = 0u; i < cfg.n_prims; i++) { test_prim(o, d, sk, i, &best); }
        return best;
    }
    var r = dda_start(o, d, 0.0, tmax);
    if (r.t0 > r.t1) { return best; }
    for (var guard = 0u; guard < 4096u; guard++) {
        let c = cell_of(r);
        let a = geo[cfg.o_goff + c];
        let b = geo[cfg.o_goff + c + 1u];
        for (var k = a; k < b; k++) { test_prim(o, d, sk, geo[cfg.o_gids + k], &best); }
        // a hit before this cell's exit is final (every crossing there was tested)
        if (best.t <= min(r.tnx, r.tny)) { break; }
        if (!dda_step(&r)) { break; }
    }
    return best;
}
