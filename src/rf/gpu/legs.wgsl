// ---- path validation (design C4.3): the straight legs of every candidate path, all hits.
// The CPU's test (`Geometry::leg_crossings`) is exact in f64; here each primitive the leg may
// cross is reported with a tolerance band wide enough for f32 rounding, and the CPU repeats its
// exact test on those few primitives only, so the outcome is the CPU's, bit for bit. A crossing
// of an opaque primitive well inside both bands blocks the leg at once.
// Input `lin`: [n legs, skip base, 0, 0], 8 words per leg (a, b, skip offset, skip count), skip
// ids. Output `lout`: 18 words per leg: status (0 crossings listed, 1 blocked, 2 too many
// candidates: the CPU tests the leg itself), count, up to 16 primitive ids.

@group(0) @binding(2) var<storage, read> lin: array<u32>;
@group(0) @binding(3) var<storage, read_write> lout: array<u32>;

const LEG_W: u32 = 18u;
const LEG_K: u32 = 16u;

fn lf(i: u32) -> f32 { return bitcast<f32>(lin[i]); }

fn leg_skipped(off: u32, n: u32, p: u32) -> bool {
    let b = lin[1] + off;
    for (var i = 0u; i < n; i++) {
        if (lin[b + i] == p) { return true; }
    }
    return false;
}

// Consider primitive pid for leg li (a + t·du, t ∈ (0, len)); true: stop (blocked / full).
fn leg_consider(li: u32, a: vec2<f32>, du: vec2<f32>, len: f32, pid: u32) -> bool {
    let p = prim(pid);
    let e = p.b - p.a;
    let el = max(p.len, 1e-30);
    let den = cross2(du, e);
    let s = abs(den) / el;
    let ao = p.a - a;
    // f32 error bound (m) of the crossing's position along the leg and along the primitive
    let err = cfg.tol + 4e-7 * (length(ao) + el + len) / max(s, 1e-6);
    var cand = false;
    var certain = false;
    if (s < 1e-6) {
        // (nearly) parallel: a candidate when the primitive lies within the band of the leg
        let da = abs(cross2(du, ao));
        let db = abs(cross2(du, p.b - a));
        cand = min(da, db) <= err && max(dot(ao, du), dot(p.b - a, du)) >= -err && min(dot(ao, du), dot(p.b - a, du)) <= len + err;
    } else {
        let t = cross2(ao, e) / den;
        let u = cross2(ao, du) / den * el;
        cand = t > cfg.eps_x - err && t < len - cfg.eps_x + err && u >= -err && u <= el + err;
        certain = t > cfg.eps_x + err && t < len - cfg.eps_x - err && u > err && u < el - err;
    }
    if (!cand) { return false; }
    let o = li * LEG_W;
    if (certain && opaque(p)) {
        lout[o] = 1u;
        return true;
    }
    let n = lout[o + 1u];
    for (var k = 0u; k < n; k++) {
        if (lout[o + 2u + k] == pid) { return false; }
    }
    if (n >= LEG_K) {
        lout[o] = 2u;
        return true;
    }
    lout[o + 2u + n] = pid;
    lout[o + 1u] = n + 1u;
    return false;
}

@compute @workgroup_size(64)
fn k_legs(@builtin(global_invocation_id) g: vec3<u32>) {
    let li = g.x;
    if (li >= lin[0]) { return; }
    let w = 4u + li * 8u;
    let a = vec2<f32>(lf(w), lf(w + 1u));
    let b = vec2<f32>(lf(w + 2u), lf(w + 3u));
    let o = li * LEG_W;
    lout[o] = 0u;
    lout[o + 1u] = 0u;
    let dv = b - a;
    let len = length(dv);
    if (len <= cfg.eps_x) { return; }
    leg_scan(li, a, dv / len, len, lin[w + 4u], lin[w + 5u]);
}
