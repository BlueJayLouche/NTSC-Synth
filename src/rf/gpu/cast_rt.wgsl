// ---- cast variant 1: ray query on the RT cores (wgpu EXPERIMENTAL_RAY_QUERY; the Rust side
// puts `enable wgpu_ray_query;` in front of the module). One triangle per primitive (design C1:
// apex at the midpoint z = +1, base corners z = −1, so its z = 0 section is the segment, here
// lengthened by a small margin at both ends); primitive_index = primitive id. The geometry is
// non-opaque, so every candidate comes through the loop: the hardware finds them, the segment
// test (skip set, exact f32 t / u as the CPU's) decides.
// naga 30 emits invalid SPIR-V for a `ray_query` declared inside a loop body: queries are
// declared at the top of their function (the self-test at device creation checks the result).

@group(0) @binding(15) var acc: acceleration_structure;

struct Hit { t: f32, prim: u32 };

// Closest hit of o + t·d (d unit), t ∈ (eps, tmax), skipping `sk`.
fn cast_ray(o: vec2<f32>, d: vec2<f32>, tmax: f32, sk: Skip) -> Hit {
    var rq: ray_query;
    var best = Hit(tmax, NONE);
    rayQueryInitialize(&rq, acc, RayDesc(RAY_FLAG_NONE, 0xffu, 0.0, tmax, vec3<f32>(o, 0.0), vec3<f32>(d, 0.0)));
    while (rayQueryProceed(&rq)) {
        let c = rayQueryGetCandidateIntersection(&rq);
        if (c.kind != RAY_QUERY_INTERSECTION_TRIANGLE) { continue; }
        let pid = c.primitive_index;
        if (pid >= cfg.n_prims || skipped(sk, pid)) { continue; }
        let pr = prim(pid);
        let tu = seg_tu(o, d, pr);
        if (accept_hit(tu, best.t, pr.len)) {
            best = Hit(tu.x, pid);
            rayQueryConfirmIntersection(&rq);
        }
    }
    return best;
}
