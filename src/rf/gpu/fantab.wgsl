// ---- (v0.8.113) the fans' tables (`rf::fantab`): per fan and TX, Σ_i e_i·D_i(φ, L_i(s)) on the
// layout the CPU made (angle nodes with both sides at the incident fields' boundaries, distance
// levels), each value from the raster's own UTD (heat_fn.wgsl), so each cell of a fan's beams
// costs a lookup instead of the sum. Concatenated after common.wgsl and heat_fn.wgsl.
//
// hu.ttab: the tables' list (2 words each: their first invocation, their header's offset),
// hu.n_recs: their number; this part's invocations [hu.p2, hu.p3) (one per node and level: both
// sides; the parts keep each submission near 2 ms).
// A table's header (16 words): nodes, levels, node angles' offset, buckets' offset, buckets,
// two-sided flags' offset, values' offset (in ftab), the fan's offset, the TX, the buckets a
// radian, s_ref, u0, du (`rf::fantab::Layout`).

@group(0) @binding(7) var<storage, read_write> ftab: array<vec2<f32>>;

// a boundary node's two sides (rad: inside the KP-limit band of cot_f, where the one-sided form
// holds; `fantab::SIDE_F32`)
const SIDE: f32 = 2e-5;

@compute @workgroup_size(64)
fn k_fantab(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nw: vec3<u32>) {
    let i = hu.p2 + gid.x + gid.y * nw.x * 64u;
    if (i >= hu.p3) { return; }
    // the table: the last whose first invocation is ≤ i
    var lo = 0u;
    var hi = hu.n_recs;
    while (hi - lo > 1u) {
        let mid = (lo + hi) / 2u;
        if (hx[hu.ttab + 2u * mid] <= i) { lo = mid; } else { hi = mid; }
    }
    let th = hx[hu.ttab + 2u * lo + 1u];
    let local = i - hx[hu.ttab + 2u * lo];
    let ns = hx[th + 1u];
    let node = local / ns;
    let m = local % ns;
    let f = fan_at(hx[th + 7u]);
    let tx = hx[th + 8u];
    let phi0 = hxf(hx[th + 2u] + node);
    var d = 0.0;
    if (hx[hx[th + 5u] + node] != 0u) { d = SIDE; }
    // level m's distance: L_ref = e^{u0 + m·du}, s = L_ref·s_ref/(s_ref − L_ref)
    let sr = hxf(th + 10u);
    let l_ref = exp(hxf(th + 11u) + f32(m) * hxf(th + 12u));
    let s = l_ref * sr / max(sr - l_ref, 1e-6 * sr);
    let vo = hx[th + 6u];
    for (var side = 0u; side < 2u; side++) {
        let phi = phi0 + select(d, -d, side == 0u);
        var g = vec2<f32>(0.0, 0.0);
        for (var k = 0u; k < f.n_inc; k++) {
            let o = f.inc + 6u * k;
            if (hx[o + 4u] != tx) { continue; }
            let s_in = hxf(o + 3u);
            let l = s_in * s / (s_in + s);
            let sl = hx[o + 5u];
            var dd: vec2<f32>;
            if (sl == 0u) {
                dd = wedge_d(f, phi, hxf(o + 2u), l);
            } else if (sl == 3u) {
                dd = wedge_d_tb(f, phi, hxf(o + 2u), l);
            } else {
                dd = wedge_d_slope(f, phi, hxf(o + 2u), l, select(-1.0, 1.0, sl == 1u));
            }
            g += cmul(vec2<f32>(hxf(o), hxf(o + 1u)), dd);
        }
        ftab[vo + (2u * node + side) * ns + m] = g;
    }
}
