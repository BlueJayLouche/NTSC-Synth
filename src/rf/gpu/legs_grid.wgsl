// ---- leg candidates on the grid (or every primitive up to 64): the cells along the leg,
// started a margin before a (the CSR lists are fattened by the same margin)
fn leg_scan(li: u32, a: vec2<f32>, du: vec2<f32>, len: f32, soff: u32, sn: u32) {
    if (cfg.brute != 0u) {
        for (var i = 0u; i < cfg.n_prims; i++) {
            if (leg_skipped(soff, sn, i)) { continue; }
            if (leg_consider(li, a, du, len, i)) { return; }
        }
        return;
    }
    let m = 8.0 * cfg.tol + 1e-4;
    let o = a - du * m;
    var r = dda_start(o, du, 0.0, len + 2.0 * m);
    if (r.t0 > r.t1) { return; }
    for (var guard = 0u; guard < 4096u; guard++) {
        let c = cell_of(r);
        let ka = geo[cfg.o_goff + c];
        let kb = geo[cfg.o_goff + c + 1u];
        for (var k = ka; k < kb; k++) {
            let pid = geo[cfg.o_gids + k];
            if (leg_skipped(soff, sn, pid)) { continue; }
            if (leg_consider(li, a, du, len, pid)) { return; }
        }
        if (!dda_step(&r)) { return; }
    }
}
