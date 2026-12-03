// ---- the H kernel (design C6.2): H(f_j) = Σ_p interp(C_p)(f_j) · e^{−j2πf_jτ_p} on each
// (TX, probe) pair's N-bin grid, natural order. C_p (everything but the delay) comes from the
// CPU in f64, here f32 and interpolated linearly on the pair's coefficient grid exactly as
// `channel::synth_h` (interval and weight per bin from the CPU).
// The delay phase needs more than f32: τ·f reaches 2·10^3 turns (20 µs at 100 MHz) and more for
// long delays at UHF. It runs in 48-bit fixed-point turns: the CPU reduces −τ·f_0 and −τ·Δf
// mod 1 in f64 (P0, D, each split 32 + 16 bits), the GPU adds j·D in wrapping integer
// arithmetic (exact), and the top 32 bits give the angle (2^−32 turn = 1.5 nrad). sin / cos come
// from octant reduction on those bits and short polynomials on ±π/4 (|error| < 1e-7, independent
// of the hardware's sin / cos accuracy, which WGSL leaves as loose as 2^−11).

// n_pairs, the word offset of the paths in `hin`, (P7) the first pair of this dispatch (the
// pairs are dispatched in parts of ≤ 2 ms)
struct HCfg { n_pairs: u32, paths: u32, p1: u32, p2: u32 };
@group(0) @binding(0) var<uniform> hc: HCfg;
// pairs (8 words: path offset, path count, iw word offset, bins, output offset, grid size, -, -),
// paths (4 words: P0 high, D high, P0 low | D low << 16, coefficient offset), iw (2 words per
// bin: interval, weight)
@group(0) @binding(1) var<storage, read> hin: array<u32>;
@group(0) @binding(2) var<storage, read> coef: array<vec2<f32>>;
@group(0) @binding(3) var<storage, read_write> hout: array<vec2<f32>>;

var<workgroup> tile: array<vec4<u32>, 64>;

fn cis_turns(ph: u32) -> vec2<f32> {
    let u = ph + 0x20000000u;
    let q = u >> 30u;
    let r = f32(i32(u & 0x3fffffffu) - 0x20000000) * (6.283185307179586 / 4294967296.0);
    let r2 = r * r;
    let s = r * (1.0 + r2 * (-1.0 / 6.0 + r2 * (1.0 / 120.0 + r2 * (-1.0 / 5040.0 + r2 * (1.0 / 362880.0)))));
    let c = 1.0 + r2 * (-0.5 + r2 * (1.0 / 24.0 + r2 * (-1.0 / 720.0 + r2 * (1.0 / 40320.0))));
    if (q == 0u) { return vec2<f32>(c, s); }
    if (q == 1u) { return vec2<f32>(-s, c); }
    if (q == 2u) { return vec2<f32>(-c, -s); }
    return vec2<f32>(s, -c);
}

@compute @workgroup_size(64)
fn k_h(@builtin(global_invocation_id) g: vec3<u32>, @builtin(local_invocation_id) l: vec3<u32>, @builtin(workgroup_id) w: vec3<u32>) {
    let pb = (w.y + hc.p1) * 8u;
    let p_off = hin[pb];
    let p_n = hin[pb + 1u];
    let iw_off = hin[pb + 2u];
    let n = hin[pb + 3u];
    let out_off = hin[pb + 4u];
    let paths_base = hc.paths;
    let j = g.x;
    let live = j < n;
    var i0 = 0u;
    var wt = 0.0;
    if (live) {
        i0 = hin[iw_off + 2u * j];
        wt = bitcast<f32>(hin[iw_off + 2u * j + 1u]);
    }
    var acc = vec2<f32>(0.0, 0.0);
    for (var base = 0u; base < p_n; base += 64u) {
        let k = base + l.x;
        if (k < p_n) {
            let o = paths_base + 4u * (p_off + k);
            tile[l.x] = vec4<u32>(hin[o], hin[o + 1u], hin[o + 2u], hin[o + 3u]);
        }
        workgroupBarrier();
        if (live) {
            let m_n = min(64u, p_n - base);
            var part = vec2<f32>(0.0, 0.0);
            for (var m = 0u; m < m_n; m++) {
                let t = tile[m];
                let c = mix(coef[t.w + i0], coef[t.w + i0 + 1u], wt);
                let lo = (t.z & 0xffffu) + j * (t.z >> 16u);
                let ph = t.x + j * t.y + (lo >> 16u);
                let z = cis_turns(ph);
                part += vec2<f32>(c.x * z.x - c.y * z.y, c.x * z.y + c.y * z.x);
            }
            acc += part;
        }
        workgroupBarrier();
    }
    if (live) { hout[out_off + j] = acc; }
}
