// ---- leg candidates with ray query (all hits along the leg, started a margin before a)
@group(0) @binding(15) var acc: acceleration_structure;

fn leg_scan(li: u32, a: vec2<f32>, du: vec2<f32>, len: f32, soff: u32, sn: u32) {
    var rq: ray_query;
    let m = 8.0 * cfg.tol + 1e-4;
    let o = a - du * m;
    rayQueryInitialize(&rq, acc, RayDesc(RAY_FLAG_NONE, 0xffu, 0.0, len + 2.0 * m, vec3<f32>(o, 0.0), vec3<f32>(du, 0.0)));
    while (rayQueryProceed(&rq)) {
        let c = rayQueryGetCandidateIntersection(&rq);
        if (c.kind != RAY_QUERY_INTERSECTION_TRIANGLE) { continue; }
        let pid = c.primitive_index;
        if (pid >= cfg.n_prims || leg_skipped(soff, sn, pid)) { continue; }
        if (leg_consider(li, a, du, len, pid)) {
            rayQueryTerminate(&rq);
            break;
        }
    }
}
