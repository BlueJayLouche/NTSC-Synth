// ---- SBR ray trees as wavefronts by depth (design C3; the CPU reference `trace_cpu::trace_tree`
// step for step). Per depth level d, in this order (as the CPU):
//   k_ctl(0)  level range [s, ce) = the records spawned by level d − 1 (indirect arguments)
//   k_cast    closest hit of every record of the level
//   k_adj     `next` of the level's records from their parents: next(child) = child(next(parent))
//   k_bnd     exact boundary rays where adjacent records of one beam end on different primitives
//   k_ctl(1)  the level's end (with its boundary records)
//   k_spawn   R / T children within the limits and the amplitude cutoff; every new reflection
//             sequence goes into the hash set (dedup on the GPU)
// then k_coll (hash collisions: equal hashes of different sequences, must stay 0) and k_seqs
// (one entry per unique sequence: its primitive ids, from the representative's parent chain).
// Many trees (TX fans, vertex fans) run in one wavefront; records carry their tree.

// One ray segment (104 bytes; `engine::GRec`).
struct Rec {
    o: vec2<f32>, d: vec2<f32>, xv: vec2<f32>, amp: vec2<f32>,
    t: f32, lvl: f32, lossy: f32, ang: f32,
    hrd: vec2<u32>, hfull: vec2<u32>,
    parent: u32, next: u32, cr: u32, ct: u32,
    hit: u32, frm: u32, tree: u32, bits: u32,
    launch: u32, pad: u32,
};
// (P7) `pad` holds the record's |Π R·T| since the root (f32 bits: the depth limit)
// bits: nr 0–7, nt 8–15, depth 16–23, bit 24 boundary ray, bit 25 R child (its last event is a
// reflection on `frm`)
const B_BOUNDARY: u32 = 0x1000000u;
const B_RCHILD: u32 = 0x2000000u;
fn nr_of(b: u32) -> u32 { return b & 0xffu; }
fn nt_of(b: u32) -> u32 { return (b >> 8u) & 0xffu; }

struct Lvl { d: u32, mode: u32, p0: u32, p1: u32 };

@group(0) @binding(2) var<storage, read_write> recs: array<Rec>;
// counters, level ranges, per-tree stats, the hash set (`engine` A_* offsets)
@group(0) @binding(3) var<storage, read_write> atom: array<atomic<u32>>;
@group(0) @binding(4) var<storage, read_write> seqs: array<u32>;
@group(0) @binding(5) var<uniform> lvl: Lvl;

const A_COUNTER: u32 = 0u;
const A_NSEQ: u32 = 1u;
// bit 0 record capacity reached, bit 1 hash set full, bit 2 sequence output full
const A_FLAGS: u32 = 2u;
const A_LS: u32 = 32u;
const A_CE: u32 = 64u;
const A_LE: u32 = 96u;
const SEQ_W: u32 = 20u;

fn o_table() -> u32 { return cfg.o_tstats + 4u * cfg.n_trees; }

// A new record slot for `tree` (per-tree and global caps; false: truncated).
fn alloc(tree: u32, n: u32, max_recs: u32) -> u32 {
    let c = atomicAdd(&atom[cfg.o_tstats + 4u * tree], n);
    if (c + n > max_recs) {
        atomicStore(&atom[cfg.o_tstats + 4u * tree + 1u], 1u);
        return NONE;
    }
    let i = atomicAdd(&atom[A_COUNTER], n);
    if (i + n > cfg.cap) {
        atomicOr(&atom[A_FLAGS], 1u);
        atomicStore(&atom[cfg.o_tstats + 4u * tree + 1u], 1u);
        // a slot inside the capacity that a pair could not complete is left dead
        if (i < cfg.cap) { recs[i].tree = NONE; }
        return NONE;
    }
    return i;
}

fn mix_tag(tree: u32, h: vec2<u32>) -> u32 { return (h.x ^ (h.y * 0x9E3779B1u) ^ (tree * 0x85EBCA77u)) | 1u; }
fn mix_slot(tree: u32, h: vec2<u32>) -> u32 { return (h.y ^ (h.x * 0xC2B2AE3Du) ^ (tree * 0x27D4EB2Fu) ^ (h.x >> 15u)) & cfg.hmask; }

// Insert a reflection sequence (tree, hash) whose representative is (parent record, its hit).
fn tab_insert(tree: u32, h: vec2<u32>, parent: u32) {
    let tag = mix_tag(tree, h);
    var s = mix_slot(tree, h);
    let ot = o_table();
    for (var k = 0u; k <= cfg.hmask; k++) {
        let a = ot + 2u * s;
        let r = atomicCompareExchangeWeak(&atom[a], 0u, tag);
        if (r.exchanged) {
            atomicStore(&atom[a + 1u], parent);
            return;
        }
        if (r.old_value == tag) { return; }
        if (r.old_value == 0u) { continue; }
        s = (s + 1u) & cfg.hmask;
    }
    atomicOr(&atom[A_FLAGS], 2u);
}

fn skip_of(r: Rec, tr: Tree) -> Skip {
    if (r.frm == NONE) { return Skip(tr.skip_off, tr.skip_n, NONE); }
    return Skip(0u, 0u, r.frm);
}

// ---- control: level ranges and the indirect dispatch sizes
@group(1) @binding(0) var<storage, read_write> args: array<u32>;
fn set_args(k: u32, n: u32) {
    args[4u * k] = (n + 63u) / 64u;
    args[4u * k + 1u] = 1u;
    args[4u * k + 2u] = 1u;
}
@compute @workgroup_size(1)
fn k_ctl() {
    let d = lvl.d;
    let cnt = min(atomicLoad(&atom[A_COUNTER]), cfg.cap);
    if (lvl.mode == 0u) {
        var s = 0u;
        if (d > 0u) { s = atomicLoad(&atom[A_LE + d - 1u]); }
        atomicStore(&atom[A_LS + d], s);
        atomicStore(&atom[A_CE + d], cnt);
        set_args(0u, cnt - s);
        if (d > 0u) {
            set_args(1u, atomicLoad(&atom[A_LE + d - 1u]) - atomicLoad(&atom[A_LS + d - 1u]));
        } else {
            set_args(1u, 0u);
        }
    } else if (lvl.mode == 1u) {
        atomicStore(&atom[A_LE + d], cnt);
        set_args(2u, cnt - atomicLoad(&atom[A_LS + d]));
    } else {
        set_args(3u, cnt);
    }
}

@compute @workgroup_size(64)
fn k_cast(@builtin(global_invocation_id) g: vec3<u32>) {
    let d = lvl.d;
    let i = atomicLoad(&atom[A_LS + d]) + g.x;
    if (i >= atomicLoad(&atom[A_CE + d])) { return; }
    let r = recs[i];
    if (r.tree == NONE) { return; }
    let h = cast_ray(r.o, r.d, cfg.range, skip_of(r, tree(r.tree)));
    recs[i].t = h.t;
    recs[i].hit = h.prim;
}

@compute @workgroup_size(64)
fn k_adj(@builtin(global_invocation_id) g: vec3<u32>) {
    let d = lvl.d;
    if (d == 0u) { return; }
    let pi = atomicLoad(&atom[A_LS + d - 1u]) + g.x;
    if (pi >= atomicLoad(&atom[A_LE + d - 1u])) { return; }
    let p = recs[pi];
    if (p.tree == NONE || p.next == NONE) { return; }
    let q = recs[p.next];
    if (p.cr != NONE && q.cr != NONE) { recs[p.cr].next = q.cr; }
    if (p.ct != NONE && q.ct != NONE) { recs[p.ct].next = q.ct; }
}

// ---- exact boundary rays (`trace_cpu::boundary_pair`)
fn rot(v: vec2<f32>, a: f32) -> vec2<f32> {
    let c = cos(a);
    let s = sin(a);
    return vec2<f32>(v.x * c - v.y * s, v.x * s + v.y * c);
}
// angle of w relative to v (both any length), in (−π, π]: accurate for small angles
fn rel_angle(v: vec2<f32>, w: vec2<f32>) -> f32 { return atan2(cross2(v, w), dot(v, w)); }

struct BRay { o: vec2<f32>, d: vec2<f32> };

@compute @workgroup_size(64)
fn k_bnd(@builtin(global_invocation_id) g: vec3<u32>) {
    let dl = lvl.d;
    let i = atomicLoad(&atom[A_LS + dl]) + g.x;
    if (i >= atomicLoad(&atom[A_CE + dl])) { return; }
    let r0 = recs[i];
    if (r0.tree == NONE) { return; }
    let tr = tree(r0.tree);
    if (tr.boundary == 0u) { return; }
    var cur = i;
    for (var it = 0u; it < 6u; it++) {
        let a = recs[cur];
        let n = a.next;
        if (n == NONE) { break; }
        let b = recs[n];
        if (!(all(a.hfull == b.hfull) && a.hit != b.hit)) { break; }
        // the two rays as a family: a point fan (common origin) or rays from the virtual source
        // through the parent primitive between a.o and b.o
        let point_fan = length(b.o - a.o) <= cfg.eps;
        let dt = rel_angle(a.d, b.d);
        let sk = skip_of(a, tr);
        // bisection on s ∈ [0, 1] for the change of hit
        var lo = 0.0;
        var hi = 1.0;
        var h_hi = b.hit;
        for (var k = 0u; k < 40u; k++) {
            let m = 0.5 * (lo + hi);
            var ro = a.o;
            var rd = rot(a.d, dt * m);
            if (!point_fan) {
                ro = a.o + (b.o - a.o) * m;
                rd = normalize(ro - a.xv);
            }
            let hh = cast_ray(ro, rd, cfg.range, sk).prim;
            if (hh == a.hit) { lo = m; } else { hi = m; h_hi = hh; }
            if (hi - lo < 1e-7) { break; }
        }
        if (h_hi == a.hit) { break; }
        let sm = 0.5 * (lo + hi);
        // snap to the obstacle endpoint nearest the change (within 2 % of the ray spacing: the
        // f32 parameter of a point is good to ~1e-3 of the spacing at 2^16 rays)
        var s_star = sm;
        var best = 0.02;
        var snapped = false;
        var pt = vec2<f32>(0.0, 0.0);
        for (var q = 0u; q < 2u; q++) {
            var pid = a.hit;
            if (q == 1u) { pid = h_hi; }
            if (pid == NONE) { continue; }
            let pr = prim(pid);
            for (var e = 0u; e < 2u; e++) {
                var p = pr.a;
                if (e == 1u) { p = pr.b; }
                var sp = -1.0;
                if (point_fan) {
                    if (dt != 0.0) { sp = rel_angle(a.d, p - a.o) / dt; }
                } else {
                    let u = b.o - a.o;
                    let w = p - a.xv;
                    let den = cross2(w, u);
                    if (den != 0.0) { sp = cross2(a.o - a.xv, w) / den; }
                }
                if (abs(sp - sm) < best) {
                    best = abs(sp - sm);
                    s_star = sp;
                    pt = p;
                    snapped = true;
                }
            }
        }
        // the boundary ray: exactly through the endpoint when snapped
        var br = BRay(a.o, rot(a.d, dt * s_star));
        if (point_fan) {
            if (snapped) { br.d = normalize(pt - a.o); }
        } else {
            if (snapped) {
                br.d = normalize(pt - a.xv);
                // origin on the parent primitive: line(xv, d) ∩ line(a.o, b.o)
                let u = b.o - a.o;
                let den = cross2(br.d, u);
                var tt = 0.0;
                if (den != 0.0) { tt = cross2(a.o - a.xv, u) / den; }
                br.o = a.xv + br.d * tt;
            } else {
                br.o = a.o + (b.o - a.o) * s_star;
                br.d = normalize(br.o - a.xv);
            }
        }
        let idx = alloc(a.tree, 2u, tr.max_recs);
        if (idx == NONE) { break; }
        let w = clamp(s_star, 0.0, 1.0);
        for (var q = 0u; q < 2u; q++) {
            var pid = a.hit;
            if (q == 1u) { pid = h_hi; }
            var nr = a;
            nr.o = br.o;
            nr.d = br.d;
            nr.t = cfg.range;
            if (pid != NONE) {
                let pr = prim(pid);
                let e = pr.b - pr.a;
                let den = cross2(br.d, e);
                if (den != 0.0) { nr.t = cross2(pr.a - br.o, e) / den; }
            }
            nr.hit = pid;
            nr.amp = mix(a.amp, b.amp, w);
            nr.lvl = mix(a.lvl, b.lvl, w);
            nr.lossy = mix(a.lossy, b.lossy, w);
            nr.pad = bitcast<u32>(mix(bitcast<f32>(a.pad), bitcast<f32>(b.pad), w));
            if (point_fan) { nr.ang = a.ang + dt * s_star; } else { nr.ang = mix(a.ang, b.ang, w); }
            nr.cr = NONE;
            nr.ct = NONE;
            nr.bits = a.bits | B_BOUNDARY;
            if (q == 0u) { nr.next = idx + 1u; } else { nr.next = n; }
            recs[idx + q] = nr;
        }
        recs[cur].next = idx;
        cur = idx + 1u;
    }
}

// ---- children (pruning as the CPU: root level · |coefficient product| · lossy · spreading)
fn reflect2(d: vec2<f32>, n: vec2<f32>) -> vec2<f32> { return d - n * (2.0 * dot(d, n)); }

@compute @workgroup_size(64)
fn k_spawn(@builtin(global_invocation_id) g: vec3<u32>) {
    let dl = lvl.d;
    let i = atomicLoad(&atom[A_LS + dl]) + g.x;
    if (i >= atomicLoad(&atom[A_LE + dl])) { return; }
    let r = recs[i];
    if (r.tree == NONE || r.hit == NONE) { return; }
    let tr = tree(r.tree);
    let p = prim(r.hit);
    let cs = min(abs(dot(r.d, p.nrm)), 1.0);
    let e = r.o + r.d * r.t;
    let dist = length(e - r.xv);
    let lossy = r.lossy + lossy_db(r.o, e);
    let lf = pow(10.0, -lossy / 20.0);
    let rt = surf_rt(p.surf, cs);
    let nr = nr_of(r.bits);
    let nt = nt_of(r.bits);
    let depth = (r.bits >> 16u) & 0xffu;
    let sp = spread(tr.kind, dist);
    // (a chain facet reflects by physical optics on the CPU side: no specular child, P5b)
    let att0 = bitcast<f32>(r.pad);
    if (nr < tr.max_refl && (!one_sided(p) || dot(r.d, p.nrm) < 0.0) && !is_facet(p)) {
        let amp = cmul(r.amp, rt.xy);
        let att = att0 * length(rt.xy);
        if (r.lvl * length(amp) * lf * sp > tr.cutoff && att * lf >= tr.att) {
            let hrd = hash_push(r.hrd, EV_R, r.hit);
            // the sequence exists once its first ray is spawned (also when the cap drops it)
            tab_insert(r.tree, hrd, i);
            let c = alloc(r.tree, 1u, tr.max_recs);
            if (c != NONE) {
                var ch: Rec;
                ch.o = e;
                ch.d = reflect2(r.d, p.nrm);
                ch.xv = r.xv - p.nrm * (2.0 * dot(r.xv - p.a, p.nrm));
                ch.amp = amp;
                ch.t = 0.0;
                ch.lvl = r.lvl;
                ch.lossy = lossy;
                ch.ang = r.ang;
                ch.hrd = hrd;
                ch.hfull = hash_push(r.hfull, EV_R, r.hit);
                ch.parent = i;
                ch.next = NONE;
                ch.cr = NONE;
                ch.ct = NONE;
                ch.hit = NONE;
                ch.frm = r.hit;
                ch.tree = r.tree;
                ch.bits = (nr + 1u) | (nt << 8u) | ((depth + 1u) << 16u) | B_RCHILD;
                ch.launch = r.launch;
                ch.pad = bitcast<u32>(att);
                recs[c] = ch;
                recs[i].cr = c;
            }
        }
    }
    if (!opaque(p) && nt < tr.max_trans) {
        let amp = cmul(r.amp, rt.zw);
        let att = att0 * length(rt.zw);
        if (r.lvl * length(amp) * lf * sp > tr.cutoff && att * lf >= tr.att) {
            let c = alloc(r.tree, 1u, tr.max_recs);
            if (c != NONE) {
                var ch: Rec;
                ch.o = e;
                ch.d = r.d;
                ch.xv = r.xv;
                ch.amp = amp;
                ch.t = 0.0;
                ch.lvl = r.lvl;
                ch.lossy = lossy;
                ch.ang = r.ang;
                ch.hrd = r.hrd;
                ch.hfull = hash_push(r.hfull, EV_T, r.hit);
                ch.parent = i;
                ch.next = NONE;
                ch.cr = NONE;
                ch.ct = NONE;
                ch.hit = NONE;
                ch.frm = r.hit;
                ch.tree = r.tree;
                ch.bits = nr | ((nt + 1u) << 8u) | ((depth + 1u) << 16u);
                ch.launch = r.launch;
                ch.pad = bitcast<u32>(att);
                recs[c] = ch;
                recs[i].ct = c;
            }
        }
    }
}

// ---- hash collisions: an R child whose (tree, hash) entry's representative has another
// sequence (different parent sequence or last primitive), or whose entry is missing
fn same_seq_key(p0: u32, tree: u32, h: vec2<u32>) -> bool {
    let q = recs[p0];
    return q.tree == tree && all(hash_push(q.hrd, EV_R, q.hit) == h);
}
@compute @workgroup_size(64)
fn k_coll(@builtin(global_invocation_id) g: vec3<u32>) {
    let i = g.x;
    if (i >= min(atomicLoad(&atom[A_COUNTER]), cfg.cap)) { return; }
    let r = recs[i];
    if (r.tree == NONE || (r.bits & B_RCHILD) == 0u || r.parent == NONE) { return; }
    let tag = mix_tag(r.tree, r.hrd);
    var s = mix_slot(r.tree, r.hrd);
    let ot = o_table();
    var found = NONE;
    for (var k = 0u; k <= cfg.hmask; k++) {
        let t = atomicLoad(&atom[ot + 2u * s]);
        if (t == 0u) { break; }
        if (t == tag) {
            let p0 = atomicLoad(&atom[ot + 2u * s + 1u]);
            if (p0 != NONE && same_seq_key(p0, r.tree, r.hrd)) { found = p0; break; }
        }
        s = (s + 1u) & cfg.hmask;
    }
    let pr = recs[r.parent];
    var bad = found == NONE;
    if (!bad) {
        let q = recs[found];
        bad = !(all(q.hrd == pr.hrd) && q.hit == pr.hit);
    }
    if (bad) { atomicAdd(&atom[cfg.o_tstats + 4u * r.tree + 2u], 1u); }
}

// ---- one output entry per unique sequence: [tree, length, primitive ids …]
@compute @workgroup_size(64)
fn k_seqs(@builtin(global_invocation_id) g: vec3<u32>) {
    let s = g.x;
    if (s > cfg.hmask) { return; }
    let ot = o_table();
    if (atomicLoad(&atom[ot + 2u * s]) == 0u) { return; }
    let p = atomicLoad(&atom[ot + 2u * s + 1u]);
    if (p == NONE) { return; }
    // events of the representative's parent chain (last first), then the new reflection
    var ids: array<u32, 17>;
    var n = 0u;
    ids[0] = recs[p].hit;
    n = 1u;
    var x = p;
    for (var k = 0u; k < 64u; k++) {
        if (x == NONE) { break; }
        let q = recs[x];
        if ((q.bits & B_RCHILD) != 0u && n < 17u) {
            ids[n] = q.frm;
            n++;
        }
        x = q.parent;
    }
    let o = atomicAdd(&atom[A_NSEQ], 1u);
    if (o >= cfg.seq_cap) {
        atomicOr(&atom[A_FLAGS], 4u);
        return;
    }
    let b = o * SEQ_W;
    seqs[b] = recs[p].tree;
    seqs[b + 1u] = n;
    for (var k = 0u; k < n; k++) { seqs[b + 2u + k] = ids[n - 1u - k]; }
}
