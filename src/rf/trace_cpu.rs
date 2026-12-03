//! CPU reference tracer (f64): 2D shooting-and-bouncing rays as wavefronts by depth, ray
//! adjacency (`next`), beams with exact shadow-edge rays, hash dedup of event sequences,
//! image-method refinement and vertex diffraction sources (design §C3–C4). The GPU tracer (P4)
//! mirrors this structure; this one serves the tests and machines without a GPU.
//!
//! Paths are found without a reception sphere: every unique reflection sequence a ray tree
//! produced is a candidate for every target, and the image method decides validity and gives
//! the exact geometry (Sionna RT's approach). Diffraction does not spawn rays from grazing rays;
//! each wedge vertex is validated as a target, then shoots its own fan (a secondary source).
//!
//! (P5b, owner I.11) Facets of a chain (curved reflectors) do not reflect specularly: each lit
//! facet is a secondary source like a vertex — its incident chains from the TX trees (virtual
//! source + coefficients), its own fan for the paths after it, and on every path the physical-
//! optics integral over that facet (`po`), so the chain's facets add coherently in H(f) and in
//! the heatmap. The tracer only sees facets; it does not know what shape they approximate.

use super::physics::{free_space, wavenumber, LossyWedge, Pol, Surface};
use super::scene::{point_in_poly, Geometry};
use super::{wrap_2pi, C64, V2};
use rayon::prelude::*;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// "No record / no primitive".
pub const NONE: u32 = u32::MAX;

/// Tracer settings (keys / ranges of design §E2; CPU defaults lower the ray count).
#[derive(Clone, Debug)]
pub struct TraceParams {
    /// Rays per TX = 2^rays_log2 (design 10–20, GPU default 16; CPU reference 12).
    pub rays_log2: u32,
    /// Most reflections per path (0–16, default 6).
    pub max_refl: u32,
    /// Most wall transmissions per path (0–8, default 4).
    pub max_trans: u32,
    /// Diffraction order (0–2, default 1).
    pub diff_order: u32,
    /// Rays per vertex fan = 2^diff_rays_log2 (8–14, default 11).
    pub diff_rays_log2: u32,
    /// Most reflections between the TX (or a previous vertex) and a diffracting vertex (design C3: 2).
    pub diff_incident_refl: u32,
    /// Amplitude cutoff (dB, relative to a 0 dBFS TX) below which a ray spawns no children.
    pub cutoff_db: f64,
    /// Frequency (Hz) of the rays' amplitudes (pruning, beams; the heatmap frequency).
    pub f_ref: f64,
    /// Record cap per tree (design: 2 M records).
    pub max_records: usize,
    /// Seed of the per-TX random angular offset of the launch fan.
    pub seed: u64,
    /// Lossy wedge heuristic.
    pub wedge: LossyWedge,
    /// Insert exact boundary rays where adjacent rays end on different primitives (beams).
    pub boundary_rays: bool,
    /// (P5b) Rays per lit facet's fan = 2^po_rays_log2 over 2π (the fan only finds the paths
    /// after the facet and draws its beams; the field is the facet's PO integral per point).
    pub po_rays_log2: u32,
    /// (P7) Interaction-loss depth (dB): a ray, and a path's chain between fixed points, ends
    /// once its interactions (|Π R|·|Π T|·lossy regions at f_ref, spreading and patterns not
    /// counted) have taken more than this — the realistic end of a reverberation tail (a power
    /// threshold, as ray launchers' "max. path loss of rays"), instead of a hard count of walls
    /// that leaves sharp-edged holes where a TX is reachable only through one wall more than the
    /// count. Trees prune `DEPTH_MARGIN_DB` deeper (their rays' angles are estimates), the
    /// image-method chains exactly (both directions drop the same paths). ∞: off (P1–P6 tests).
    pub depth_db: f64,
    /// (P7) Grazing corner-to-corner diffraction (`graze_pair`): from diffraction order 1 on, a
    /// lit vertex's straight leg along a face it shares with another vertex lights that vertex
    /// (a block's far corners: the field behind a building). Off: P1–P6 (order 2 then makes no
    /// grazing pairs either).
    pub graze: bool,
}

/// (P7) Trees prune this much deeper than `depth_db`: a ray's coefficient product is at its own
/// angles, the refined path's at the exact ones.
pub const DEPTH_MARGIN_DB: f64 = 6.0;

impl Default for TraceParams {
    fn default() -> Self {
        TraceParams {
            rays_log2: 12,
            max_refl: 6,
            max_trans: 4,
            diff_order: 1,
            diff_rays_log2: 11,
            diff_incident_refl: 2,
            cutoff_db: -120.0,
            f_ref: 80e6,
            max_records: 2_000_000,
            seed: 0x5eed,
            wedge: LossyWedge::Reciprocal,
            boundary_rays: true,
            po_rays_log2: 9,
            depth_db: f64::INFINITY,
            graze: false,
        }
    }
}

// ------------------------------------------------------------------------------------------------
// Hashes (two 32-bit lanes: WGSL has no u64 without SHADER_INT64)

pub const EV_R: u32 = 1;
pub const EV_T: u32 = 2;
pub const EV_D: u32 = 3;
/// (P5b) physical-optics re-radiation by a chain facet (paths only; ray trees never hold it)
pub const EV_P: u32 = 4;
pub const HASH_SEED: u64 = 0x811C_9DC5_2545_F491;

#[inline]
fn fnv1a32(basis: u32, kind: u32, id: u32) -> u32 {
    let mut h = basis;
    for b in kind.to_le_bytes().into_iter().chain(id.to_le_bytes()) {
        h ^= b as u32;
        h = h.wrapping_mul(16_777_619);
    }
    h
}

/// Rolling update of a sequence hash by one event: lane 1 FNV-1a with polynomial base 1373
/// (Sionna RT), lane 2 another basis and base 7919, so the lanes are independent.
#[inline]
pub fn hash_push(h: u64, kind: u32, id: u32) -> u64 {
    let (h1, h2) = ((h >> 32) as u32, h as u32);
    let n1 = h1.wrapping_mul(1373).wrapping_add(fnv1a32(0x811C_9DC5, kind, id));
    let n2 = h2.wrapping_mul(7919).wrapping_add(fnv1a32(0x050C_5D1F, kind, id));
    ((n1 as u64) << 32) | n2 as u64
}

// ------------------------------------------------------------------------------------------------
// Ray trees

/// One straight ray segment (a "segment record", design C3).
#[derive(Clone, Debug)]
pub struct Rec {
    pub o: V2,
    /// end: hit point, or far point for an escaping ray
    pub e: V2,
    /// unit direction
    pub d: V2,
    /// virtual source (image of the root); |x − xv| = unfolded length from the root
    pub xv: V2,
    /// coefficient product since the root at f_ref (TX root: includes the TX pattern)
    pub amp: C64,
    /// root strength estimate for pruning (vertex roots)
    pub lvl: f64,
    /// lossy-region dB accumulated up to `o`
    pub lossy_db: f64,
    /// (P7) |Π R·T| of the interactions since the root (at f_ref; the depth limit)
    pub att: f64,
    pub hash_rd: u64,
    pub hash_full: u64,
    /// index of its reflection sequence in `RayTree::seqs`
    pub seq: u32,
    /// world angle of the launch ray this record descends from
    pub launch_ang: f64,
    pub launch: u32,
    pub parent: u32,
    /// adjacent record of the same branch pattern (launch + 1), or NONE
    pub next: u32,
    pub child_r: u32,
    pub child_t: u32,
    /// primitive hit at `e`, or NONE
    pub hit: u32,
    /// primitive at `o` (NONE at the root)
    pub from: u32,
    pub nr: u8,
    pub nt: u8,
    pub depth: u8,
    /// inserted exact shadow-edge ray
    pub boundary: bool,
}

/// What a tree is rooted at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Root {
    Tx { pos: V2 },
    Vertex { v: u32 },
    /// (P5b) a lit chain facet (primitive id): a closed fan from its centre, its field the
    /// facet's PO integral of the incident fields
    Facet { prim: u32 },
}

/// A field incident on a diffracting vertex (at f_ref).
#[derive(Clone, Copy, Debug)]
pub struct Incident {
    /// complex field at the vertex (delay phase included)
    pub e: C64,
    /// incidence angle from face 0
    pub phi_p: f64,
    /// unfolded distance from the previous caustic (TX or vertex), m
    pub s_in: f64,
    /// (P5) the TX this field comes from (the heatmap draws each TX's field separately)
    pub tx: u32,
    /// (P5b) facet roots: the virtual source (TX image through the incident chain's
    /// reflections); `e` is then the chain's coefficient product (pattern, R, T, lossy) without
    /// spreading or delay, which the facet's PO integral supplies from `xin`
    pub xin: V2,
    /// (P7) a grazing incidence's slope term (±1: the exterior's side from the face at `phi_p`):
    /// the fan's field is e·∂D/∂u' (`Wedge::d_slope`) instead of e·D
    pub slope: i8,
    /// (v0.8.113) a junction of two penetrable walls lit from between them (`Wedge::d_tb`): the
    /// field goes on through the vertex into the exterior through face 0's wall on one side of
    /// its shadow boundary and face n's on the other; `phi_p` is that boundary's angle − π
    pub tb: bool,
}

impl Incident {
    /// The wedge factor of this incident field toward φ (D, or the slope term's ∂D/∂u').
    #[inline]
    pub fn d(&self, w: &super::physics::Wedge, f: f64, phi: f64, l: f64, h: LossyWedge) -> C64 {
        if self.tb {
            return w.d_tb(Pol::V, f, phi, self.phi_p, l);
        }
        if self.slope != 0 {
            w.d_slope(Pol::V, f, phi, self.phi_p, l, h, self.slope as f64)
        } else {
            w.d(Pol::V, f, phi, self.phi_p, l, h)
        }
    }
}

#[derive(Clone, Debug)]
pub struct RayTree {
    pub root: Root,
    /// TX index or vertex index
    pub src: u32,
    pub recs: Vec<Rec>,
    /// [start, end) of each depth level in `recs`
    pub levels: Vec<(usize, usize)>,
    /// unique reflection sequences (primitive ids), deduplicated by hash_rd
    pub seqs: Vec<Vec<u32>>,
    /// hash of each sequence
    pub seq_hash: Vec<u64>,
    /// equal hashes with different sequences (must stay 0)
    pub collisions: u32,
    /// the record cap stopped the tree
    pub truncated: bool,
    pub f_ref: f64,
    /// vertex roots: fields arriving at the vertex
    pub incident: Vec<Incident>,
    /// records traced (`recs.len()` on the CPU; the GPU keeps its records on the device)
    pub n_records: usize,
}

/// (v0.8.113) A vertex fan's rays along its faces: this far off each (rad).
pub const FACE_RAY: f64 = 1e-6;

/// Launch angles (world radians) of a tree: a TX fan uniform over 2π with a per-TX random
/// offset (seeded), a vertex fan uniform over its exterior sector (ray centres, and one along
/// each face).
pub fn launch_angles(geo: &Geometry, root: Root, src: u32, p: &TraceParams) -> Vec<f64> {
    match root {
        Root::Tx { .. } => {
            let n = 1usize << p.rays_log2;
            let off = {
                let h = hash_push(hash_push(HASH_SEED, 0xF00D, p.seed as u32), src, (p.seed >> 32) as u32);
                (h >> 11) as f64 / (1u64 << 53) as f64
            };
            (0..n).map(|i| TAU * (i as f64 + off) / n as f64).collect()
        }
        Root::Vertex { v } => {
            let vx = &geo.verts[v as usize];
            let n = 1usize << p.diff_rays_log2;
            let (t0, w) = (vx.theta0, vx.wedge.n * PI);
            // (v0.8.113) and one along each face (`FACE_RAY` off it): with the centres alone the
            // fan stopped half a step short of its faces, and a sliver along every face's line
            // had none of its field — where the next vertex on that line (a grazing pair) puts
            // its shadow boundary: a thin straight line along the walls' extensions
            let mut a = Vec::with_capacity(n + 2);
            a.push(t0 + FACE_RAY);
            a.extend((0..n).map(|i| t0 + w * (i as f64 + 0.5) / n as f64));
            a.push(t0 + w - FACE_RAY);
            a
        }
        Root::Facet { prim } => {
            // uniform over 2π from the facet's direction, half a step off it (no ray along the
            // facet's own line)
            let n = 1usize << p.po_rays_log2;
            let t0 = geo.prims[prim as usize].dir.angle();
            (0..n).map(|i| t0 + TAU * (i as f64 + 0.5) / n as f64).collect()
        }
    }
}

/// Where a tree's rays start.
pub fn root_pos(geo: &Geometry, root: Root) -> V2 {
    match root {
        Root::Tx { pos } => pos,
        Root::Vertex { v } => geo.verts[v as usize].p,
        Root::Facet { prim } => geo.prims[prim as usize].centre(),
    }
}

struct Spec {
    o: V2,
    d: V2,
    xv: V2,
    amp: C64,
    lvl: f64,
    lossy_db: f64,
    att: f64,
    hash_rd: u64,
    hash_full: u64,
    seq: u32,
    launch_ang: f64,
    launch: u32,
    parent: u32,
    from: u32,
    nr: u8,
    nt: u8,
    depth: u8,
}

/// Reflect a direction off a primitive.
#[inline]
fn reflect(d: V2, n: V2) -> V2 {
    d - n * (2.0 * d.dot(n))
}

/// Wrap to (−π, π].
#[inline]
fn wrap_pm(a: f64) -> f64 {
    let w = wrap_2pi(a);
    if w > PI {
        w - TAU
    } else {
        w
    }
}

impl RayTree {
    /// Records `r` and `next(r)` bound a beam quad (same events, same end primitive).
    pub fn is_quad(&self, r: usize) -> bool {
        let a = &self.recs[r];
        if a.next == NONE {
            return false;
        }
        let b = &self.recs[a.next as usize];
        a.hash_full == b.hash_full && a.hit == b.hit
    }

    /// Interpolation weight of point p inside the quad (r, next(r)) and the origin point there.
    pub fn quad_weight(&self, geo_eps: f64, r: usize, p: V2) -> (f64, V2) {
        self.quad_w(geo_eps, r).weight(p).0
    }

    /// (P9) What `quad_weight` needs of the quad alone (its rays' angles), for many points.
    pub fn quad_w(&self, geo_eps: f64, r: usize) -> QuadW {
        let a = &self.recs[r];
        let b = &self.recs[a.next as usize];
        if (b.o - a.o).len() <= geo_eps {
            let a_ang = a.d.angle();
            QuadW::Fan { o: a.o, a_ang, dt: wrap_pm(b.d.angle() - a_ang) }
        } else {
            QuadW::Line { o: a.o, u: b.o - a.o, xv: a.xv }
        }
    }
}

/// (P9) A beam quad's interpolation (`RayTree::quad_w`): `weight(p)` = `quad_weight`'s (weight,
/// origin point) to the bit, with the quad's own angles computed once.
#[derive(Clone, Copy, Debug)]
pub enum QuadW {
    /// fan from a point (level 0): origin, first ray's angle, the angle between the two rays
    Fan { o: V2, a_ang: f64, dt: f64 },
    /// origin on the parent's primitive: line(xv, p) ∩ line(o, o + u)
    Line { o: V2, u: V2, xv: V2 },
}

impl QuadW {
    /// (weight, origin point) of p, and for a fan the angle of p seen from its origin
    /// (`(p − o).angle()`, which a fan's caller needs again).
    #[inline]
    pub fn weight(&self, p: V2) -> ((f64, V2), Option<f64>) {
        match *self {
            QuadW::Fan { o, a_ang, dt } => {
                let pa = (p - o).angle();
                let da = wrap_pm(pa - a_ang);
                (((if dt.abs() > 0.0 { da / dt } else { 0.0 }).clamp(0.0, 1.0), o), Some(pa))
            }
            QuadW::Line { o, u, xv } => {
                let w = p - xv;
                let den = w.cross(u);
                let s = if den.abs() > 0.0 { (o - xv).cross(w) / den } else { 0.0 };
                let s = s.clamp(0.0, 1.0);
                ((s, o + u * s), None)
            }
        }
    }
}

/// Escape range of a tree's casts: 4·extent + 100 m, and at least far enough from the root to
/// reach every primitive (P5 fix: a TX farther than that from a small scene — one building in
/// a large world — never reached it, so its reflections were missing; later levels start on
/// the geometry, within the extent).
pub fn cast_range(geo: &Geometry, origin: V2) -> f64 {
    let far = geo.prims.iter().flat_map(|p| [p.a, p.b]).map(|q| (q - origin).len()).fold(0.0, f64::max);
    (4.0 * geo.extent + 100.0).max(1.01 * far + 1.0)
}

/// Trace one ray tree. `amp_fn(world angle)` gives a launch ray's complex amplitude at f_ref
/// (TX: its pattern; vertex: 1), `lvl_fn` the root strength for pruning.
pub fn trace_tree(
    geo: &Geometry,
    root: Root,
    src: u32,
    amp_fn: &(dyn Fn(f64) -> C64 + Sync),
    lvl_fn: &(dyn Fn(f64) -> f64 + Sync),
    incident: Vec<Incident>,
    p: &TraceParams,
) -> RayTree {
    let k = wavenumber(p.f_ref);
    let cutoff = 10f64.powf(p.cutoff_db / 20.0);
    // (P7) the interaction-loss depth, a little deeper for the trees (estimates)
    let att_floor = 10f64.powf(-(p.depth_db + DEPTH_MARGIN_DB) / 20.0);
    let (origin, root_skip, fan): (V2, Vec<u32>, bool) = match root {
        Root::Tx { pos } => (pos, Vec::new(), false),
        Root::Vertex { v } => (geo.verts[v as usize].p, geo.verts[v as usize].prims.clone(), true),
        // a facet's fan is closed (2π, cyclic adjacency like a TX's); its first leg passes
        // through its own chain (PO radiates the currents with the free-space Green's function:
        // a smooth surface does not shadow its own scattered field; other objects do, and the
        // chain does again after a reflection)
        Root::Facet { prim } => (geo.prims[prim as usize].centre(), geo.chain_of(prim), false),
    };
    let range = cast_range(geo, origin);
    // spreading estimate of a root at unfolded distance d
    let spread = |d: f64| -> f64 {
        match root {
            Root::Tx { .. } => free_space(k, d.max(1e-3)).norm(),
            Root::Vertex { .. } | Root::Facet { .. } => 1.0 / d.max(1e-3).sqrt(),
        }
    };
    let mut t = RayTree {
        root,
        src,
        recs: Vec::new(),
        levels: Vec::new(),
        seqs: vec![Vec::new()],
        seq_hash: vec![HASH_SEED],
        collisions: 0,
        truncated: false,
        f_ref: p.f_ref,
        incident,
        n_records: 0,
    };
    let mut seq_map: HashMap<u64, u32> = HashMap::new();
    seq_map.insert(HASH_SEED, 0);
    let mut seq_up: Vec<(u32, u32)> = vec![(NONE, NONE)];

    // launch fan
    // (P9) the rays' amplitudes and pruning levels in parallel (a vertex fan's level sums one
    // wedge coefficient per incident field: 2^11 rays × up to ~90 fields on the office floor;
    // the same values in the same order as the sequential loop)
    let angs = launch_angles(geo, root, src, p);
    let al: Vec<(C64, f64)> = angs.par_iter().map(|&ang| (amp_fn(ang), lvl_fn(ang))).collect();
    let mut specs: Vec<Spec> = angs
        .into_iter()
        .zip(al)
        .enumerate()
        .map(|(i, (ang, (amp, lvl)))| {
            Spec {
                o: origin,
                d: V2::from_angle(ang),
                xv: origin,
                amp,
                lvl,
                lossy_db: 0.0,
                att: 1.0,
                hash_rd: HASH_SEED,
                hash_full: HASH_SEED,
                seq: 0,
                launch_ang: ang,
                launch: i as u32,
                parent: NONE,
                from: NONE,
                nr: 0,
                nt: 0,
                depth: 0,
            }
        })
        .collect();
    let mut depth = 0u8;
    loop {
        // cast every spec of this level in parallel
        let start = t.recs.len();
        let new: Vec<Rec> = specs
            .par_iter()
            .map(|s| {
                // (P9) a slice, not a new Vec per ray
                let one = [s.from];
                let skip: &[u32] = if s.from == NONE { &root_skip } else { &one };
                let h = geo.cast(s.o, s.d, range, skip);
                let (e, hit) = match h {
                    Some(h) => (h.p, h.prim),
                    None => (s.o + s.d * range, NONE),
                };
                Rec {
                    o: s.o,
                    e,
                    d: s.d,
                    xv: s.xv,
                    amp: s.amp,
                    lvl: s.lvl,
                    lossy_db: s.lossy_db,
                    att: s.att,
                    hash_rd: s.hash_rd,
                    hash_full: s.hash_full,
                    seq: s.seq,
                    launch_ang: s.launch_ang,
                    launch: s.launch,
                    parent: s.parent,
                    next: NONE,
                    child_r: NONE,
                    child_t: NONE,
                    hit,
                    from: s.from,
                    nr: s.nr,
                    nt: s.nt,
                    depth: s.depth,
                    boundary: false,
                }
            })
            .collect();
        // children bookkeeping of the parents
        for (i, r) in new.iter().enumerate() {
            if r.parent != NONE {
                let pr = &mut t.recs[r.parent as usize];
                let idx = (start + i) as u32;
                if r.nr > pr.nr {
                    pr.child_r = idx;
                } else {
                    pr.child_t = idx;
                }
            }
        }
        t.recs.extend(new);
        let end = t.recs.len();
        // adjacency
        if depth == 0 {
            for i in start..end {
                let j = i + 1;
                t.recs[i].next = if j < end {
                    j as u32
                } else if !fan {
                    start as u32
                } else {
                    NONE
                };
            }
        } else {
            let (ps, pe) = *t.levels.last().unwrap();
            for pi in ps..pe {
                let q = t.recs[pi].next;
                if q == NONE {
                    continue;
                }
                let (cr, ct) = (t.recs[pi].child_r, t.recs[pi].child_t);
                let (qr, qt) = (t.recs[q as usize].child_r, t.recs[q as usize].child_t);
                if cr != NONE && qr != NONE {
                    t.recs[cr as usize].next = qr;
                }
                if ct != NONE && qt != NONE {
                    t.recs[ct as usize].next = qt;
                }
            }
        }
        t.levels.push((start, end));
        if p.boundary_rays {
            insert_boundaries(geo, &mut t, &root_skip, range);
        }
        let (ls, le) = *t.levels.last().unwrap();
        if t.recs.len() >= p.max_records {
            t.truncated = true;
            break;
        }
        // children of this level
        specs.clear();
        for ri in ls..le {
            let r = &t.recs[ri];
            if r.hit == NONE {
                continue;
            }
            let prim = &geo.prims[r.hit as usize];
            let cos = prim.cos_inc(r.d);
            let dist = (r.e - r.xv).len();
            let lossy = r.lossy_db + geo.lossy_db(r.o, r.e);
            let lf = 10f64.powf(-lossy / 20.0);
            // (a chain facet reflects by physical optics, not by a specular ray child)
            let refl_ok = r.nr < p.max_refl as u8 && (!prim.one_sided || r.d.dot(prim.nrm) < 0.0) && !prim.is_facet();
            let trans_ok = !prim.surf.opaque() && r.nt < p.max_trans as u8;
            // (P9) both children: R and T from one slab evaluation (`Surface::refl_trans`: the
            // values `refl` and `trans` give)
            let (rc_t, tc_t) = match (refl_ok, trans_ok) {
                (true, true) => {
                    let (a, b) = prim.surf.refl_trans(Pol::V, p.f_ref, cos);
                    (Some(a), Some(b))
                }
                (true, false) => (Some(prim.surf.refl(Pol::V, p.f_ref, cos)), None),
                (false, true) => (None, Some(prim.surf.trans(Pol::V, p.f_ref, cos))),
                (false, false) => (None, None),
            };
            if let Some(rc) = rc_t {
                let amp = r.amp * rc;
                let att = r.att * rc.norm();
                if r.lvl * amp.norm() * lf * spread(dist) > cutoff && att * lf >= att_floor {
                    let hash_rd = hash_push(r.hash_rd, EV_R, r.hit);
                    let seq = match seq_map.get(&hash_rd) {
                        Some(&s) => {
                            // collision check: same hash must mean the same sequence (same
                            // parent sequence + same last primitive)
                            if seq_up[s as usize] != (r.seq, r.hit) {
                                t.collisions += 1;
                            }
                            s
                        }
                        None => {
                            let mut v = t.seqs[r.seq as usize].clone();
                            v.push(r.hit);
                            t.seqs.push(v);
                            t.seq_hash.push(hash_rd);
                            seq_up.push((r.seq, r.hit));
                            let s = (t.seqs.len() - 1) as u32;
                            seq_map.insert(hash_rd, s);
                            s
                        }
                    };
                    specs.push(Spec {
                        o: r.e,
                        d: reflect(r.d, prim.nrm),
                        xv: prim.mirror(r.xv),
                        amp,
                        lvl: r.lvl,
                        lossy_db: lossy,
                        att,
                        hash_rd,
                        hash_full: hash_push(r.hash_full, EV_R, r.hit),
                        seq,
                        launch_ang: r.launch_ang,
                        launch: r.launch,
                        parent: ri as u32,
                        from: r.hit,
                        nr: r.nr + 1,
                        nt: r.nt,
                        depth: depth + 1,
                    });
                }
            }
            if let Some(tc) = tc_t {
                let amp = r.amp * tc;
                let att = r.att * tc.norm();
                if r.lvl * amp.norm() * lf * spread(dist) > cutoff && att * lf >= att_floor {
                    specs.push(Spec {
                        o: r.e,
                        d: r.d,
                        xv: r.xv,
                        amp,
                        lvl: r.lvl,
                        lossy_db: lossy,
                        att,
                        hash_rd: r.hash_rd,
                        hash_full: hash_push(r.hash_full, EV_T, r.hit),
                        seq: r.seq,
                        launch_ang: r.launch_ang,
                        launch: r.launch,
                        parent: ri as u32,
                        from: r.hit,
                        nr: r.nr,
                        nt: r.nt + 1,
                        depth: depth + 1,
                    });
                }
            }
        }
        if specs.is_empty() {
            break;
        }
        if t.recs.len() + specs.len() > p.max_records {
            specs.truncate(p.max_records.saturating_sub(t.recs.len()));
            t.truncated = true;
            if specs.is_empty() {
                break;
            }
        }
        depth += 1;
    }
    t.n_records = t.recs.len();
    t
}

/// Where adjacent records of one beam (same events) end on different primitives, insert the
/// exact boundary rays through the obstacle's endpoint (found by bisection, snapped to the
/// vertex), so the beam's geometric-optics edge is exact, not ray-quantised (design C3).
fn insert_boundaries(geo: &Geometry, t: &mut RayTree, root_skip: &[u32], range: f64) {
    let (s, e) = *t.levels.last().unwrap();
    let todo: Vec<usize> = (s..e)
        .filter(|&i| {
            let a = &t.recs[i];
            a.next != NONE && {
                let b = &t.recs[a.next as usize];
                a.hash_full == b.hash_full && a.hit != b.hit
            }
        })
        .collect();
    for i in todo {
        let mut cur = i;
        for _ in 0..6 {
            let n = t.recs[cur].next as usize;
            let (a, b) = (&t.recs[cur], &t.recs[n]);
            if !(a.hash_full == b.hash_full && a.hit != b.hit) {
                break;
            }
            match boundary_pair(geo, a, b, root_skip, range) {
                Some((mut b1, mut b2)) => {
                    let i1 = t.recs.len() as u32;
                    b1.next = i1 + 1;
                    b2.next = n as u32;
                    t.recs[cur].next = i1;
                    t.recs.push(b1);
                    t.recs.push(b2);
                    cur = (i1 + 1) as usize;
                }
                None => break,
            }
        }
    }
    let l = t.levels.last_mut().unwrap();
    l.1 = t.recs.len();
}

fn boundary_pair(geo: &Geometry, a: &Rec, b: &Rec, root_skip: &[u32], range: f64) -> Option<(Rec, Rec)> {
    let point_fan = (b.o - a.o).len() <= geo.eps;
    let (ta, dt) = (a.d.angle(), wrap_pm(b.d.angle() - a.d.angle()));
    let ray = |s: f64| -> (V2, V2) {
        if point_fan {
            (a.o, V2::from_angle(ta + dt * s))
        } else {
            let o = a.o + (b.o - a.o) * s;
            (o, (o - a.xv).norm())
        }
    };
    let skip: Vec<u32> = if a.from == NONE { root_skip.to_vec() } else { vec![a.from] };
    let hit_at = |s: f64| -> u32 {
        let (o, d) = ray(s);
        geo.cast(o, d, range, &skip).map_or(NONE, |h| h.prim)
    };
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    let mut h_hi = b.hit;
    for _ in 0..64 {
        let m = 0.5 * (lo + hi);
        let h = hit_at(m);
        if h == a.hit {
            lo = m;
        } else {
            hi = m;
            h_hi = h;
        }
        // 1e-11 of the ray spacing; the snap below makes the edge exact
        if hi - lo < 1e-11 {
            break;
        }
    }
    if h_hi == a.hit {
        return None;
    }
    // snap to the obstacle endpoint
    let sm = 0.5 * (lo + hi);
    let s_of = |pt: V2| -> f64 {
        if point_fan {
            if dt.abs() > 0.0 {
                wrap_pm((pt - a.o).angle() - ta) / dt
            } else {
                -1.0
            }
        } else {
            let u = b.o - a.o;
            let w = pt - a.xv;
            let den = w.cross(u);
            if den.abs() > 0.0 {
                (a.o - a.xv).cross(w) / den
            } else {
                -1.0
            }
        }
    };
    let mut s_star = sm;
    let mut best = 1e-7;
    for pid in [a.hit, h_hi] {
        if pid == NONE {
            continue;
        }
        let pr = &geo.prims[pid as usize];
        for pt in [pr.a, pr.b] {
            let sp = s_of(pt);
            if (sp - sm).abs() < best {
                best = (sp - sm).abs();
                s_star = sp;
            }
        }
    }
    let (o, d) = ray(s_star);
    let end_on = |pid: u32| -> V2 {
        if pid == NONE {
            return o + d * range;
        }
        let pr = &geo.prims[pid as usize];
        let e = pr.b - pr.a;
        let den = d.cross(e);
        if den.abs() < 1e-300 {
            return o + d * range;
        }
        o + d * ((pr.a - o).cross(e) / den)
    };
    let w = s_star.clamp(0.0, 1.0);
    let mk = |pid: u32| -> Rec {
        let mut r = a.clone();
        r.o = o;
        r.d = d;
        r.e = end_on(pid);
        r.hit = pid;
        r.amp = a.amp * (1.0 - w) + b.amp * w;
        r.lvl = a.lvl * (1.0 - w) + b.lvl * w;
        r.lossy_db = a.lossy_db * (1.0 - w) + b.lossy_db * w;
        r.att = a.att * (1.0 - w) + b.att * w;
        r.launch_ang = if point_fan { ta + dt * s_star } else { a.launch_ang * (1.0 - w) + b.launch_ang * w };
        r.child_r = NONE;
        r.child_t = NONE;
        r.boundary = true;
        r
    };
    Some((mk(a.hit), mk(h_hi)))
}

// ------------------------------------------------------------------------------------------------
// Image-method refinement

/// A validated specular chain between two fixed points.
#[derive(Clone, Debug)]
pub struct Chain {
    /// start, reflection points, end
    pub pts: Vec<V2>,
    /// |cos θ| at each reflection
    pub cos_r: Vec<f64>,
    /// penetrable walls crossed: (prim, |cos θ|)
    pub trans: Vec<(u32, f64)>,
    /// lossy-region attenuation, dB
    pub lossy_db: f64,
    /// unfolded length, m
    pub len: f64,
}

/// Exact 2D image method for the reflection sequence `seq` from a to b (design C4.3):
/// images A_i = mirror(A_{i−1}, w_i); backtrack Q_m = line(A_m, b) ∩ w_m, Q_{i−1} =
/// line(A_{i−1}, Q_i) ∩ w_{i−1}. Valid when every Q is on its segment, both neighbours of
/// each Q are on the same (reflecting) side, and no leg crosses an opaque primitive.
/// `skip_a` / `skip_b`: primitives touching a or b (vertices). Transmissions ≤ max_trans.
pub fn refine(geo: &Geometry, a: V2, skip_a: &[u32], b: V2, skip_b: &[u32], seq: &[u32], max_trans: u32) -> Option<Chain> {
    let m = seq.len();
    let (pts, cos_r, len) = refine_images(geo, a, b, seq)?;
    let mut trans = Vec::new();
    let mut lossy_db = 0.0;
    for j in 0..=m {
        let sa: Vec<u32> = if j == 0 { skip_a.to_vec() } else { vec![seq[j - 1]] };
        let sb: Vec<u32> = if j == m { skip_b.to_vec() } else { vec![seq[j]] };
        if !geo.leg_crossings(pts[j], pts[j + 1], &sa, &sb, &mut trans) {
            return None;
        }
        if trans.len() > max_trans as usize {
            return None;
        }
        lossy_db += geo.lossy_db(pts[j], pts[j + 1]);
    }
    Some(Chain { len, pts, cos_r, trans, lossy_db })
}

/// The image-method part of `refine` (exact, f64, no ray casts): reflection points, the side
/// checks and |cos θ| at each reflection, the unfolded length. The legs are checked separately
/// (`leg_crossings`, or a batch of them on the GPU).
pub fn refine_images(geo: &Geometry, a: V2, b: V2, seq: &[u32]) -> Option<(Vec<V2>, Vec<f64>, f64)> {
    let m = seq.len();
    let mut imgs = Vec::with_capacity(m + 1);
    imgs.push(a);
    for &w in seq {
        let last = *imgs.last().unwrap();
        imgs.push(geo.prims[w as usize].mirror(last));
    }
    let mut q = vec![V2::default(); m];
    let mut target = b;
    for i in (0..m).rev() {
        let pr = &geo.prims[seq[i] as usize];
        let src = imgs[i + 1];
        let d = target - src;
        let e = pr.b - pr.a;
        let den = d.cross(e);
        if den.abs() < 1e-300 {
            return None;
        }
        let u = (pr.a - src).cross(d) / den;
        if !(-1e-12..=1.0 + 1e-12).contains(&u) {
            return None;
        }
        q[i] = pr.a + e * u.clamp(0.0, 1.0);
        target = q[i];
    }
    let mut pts = Vec::with_capacity(m + 2);
    pts.push(a);
    pts.extend_from_slice(&q);
    pts.push(b);
    let mut cos_r = Vec::with_capacity(m);
    for i in 0..m {
        let pr = &geo.prims[seq[i] as usize];
        let (sa, sb) = (pr.side(pts[i]), pr.side(pts[i + 2]));
        if sa.abs() <= geo.eps || sb.abs() <= geo.eps || (sa > 0.0) != (sb > 0.0) {
            return None;
        }
        if pr.one_sided && sa < 0.0 {
            return None;
        }
        cos_r.push(pr.cos_inc(pts[i + 1] - pts[i]));
    }
    Some((pts, cos_r, (imgs[m] - b).len()))
}

// ------------------------------------------------------------------------------------------------
// Tracing engines: the CPU reference here, the GPU (`rf::gpu`) with the same interface. The path
// search (`trace_with`) is common: the engines only trace ray trees and test legs.

/// A ray tree to trace: its root, the launch rays' amplitude (world angle → complex at f_ref)
/// and pruning level, and the limits it runs with.
pub struct TreeRoot<'a> {
    pub root: Root,
    pub src: u32,
    pub amp: &'a (dyn Fn(f64) -> C64 + Sync),
    pub lvl: &'a (dyn Fn(f64) -> f64 + Sync),
    pub p: TraceParams,
}

/// A straight leg between two fixed points of a candidate path; primitives touching its ends
/// (the reflecting walls, a vertex's faces) are skipped.
pub struct Leg<'a> {
    pub a: V2,
    pub b: V2,
    pub sa: &'a [u32],
    pub sb: &'a [u32],
}

/// What a leg crosses.
#[derive(Clone, Debug, PartialEq)]
pub enum LegOut {
    /// an opaque primitive is in the way
    Blocked,
    /// the penetrable primitives crossed, in primitive order (as `Geometry::leg_crossings`)
    Cross(Vec<u32>),
}

/// A tracing backend.
pub trait Engine: Sync {
    /// Trace these trees (unique reflection sequences per tree; `recs` may stay on the device).
    fn trees(&self, geo: &Geometry, roots: &[TreeRoot]) -> Result<Vec<RayTree>, String>;
    /// The crossings of each leg.
    fn legs(&self, geo: &Geometry, legs: &[Leg]) -> Result<Vec<LegOut>, String>;
}

/// The CPU reference (f64, rayon).
pub struct CpuEngine;

/// One leg on the CPU (exactly `Geometry::leg_crossings`, primitive ids only).
pub fn cpu_leg(geo: &Geometry, l: &Leg) -> LegOut {
    let mut v = Vec::new();
    if geo.leg_crossings(l.a, l.b, l.sa, l.sb, &mut v) {
        LegOut::Cross(v.into_iter().map(|c| c.0).collect())
    } else {
        LegOut::Blocked
    }
}

impl Engine for CpuEngine {
    fn trees(&self, geo: &Geometry, roots: &[TreeRoot]) -> Result<Vec<RayTree>, String> {
        Ok(roots.iter().map(|r| trace_tree(geo, r.root, r.src, r.amp, r.lvl, Vec::new(), &r.p)).collect())
    }
    fn legs(&self, geo: &Geometry, legs: &[Leg]) -> Result<Vec<LegOut>, String> {
        Ok(legs.par_iter().map(|l| cpu_leg(geo, l)).collect())
    }
}

/// A refinement candidate: the reflection sequence `seq` from a (touching `sa`) to b (`sb`).
struct Cand<'a> {
    a: V2,
    sa: &'a [u32],
    b: V2,
    sb: &'a [u32],
    seq: &'a [u32],
}

/// `refine` for a batch of candidates: images on the CPU (f64, exact), every leg through the
/// engine, then the same checks in the same order as `refine` (same chains, bit for bit).
fn refine_batch<E: Engine + ?Sized>(eng: &E, geo: &Geometry, cands: &[Cand], p: &TraceParams) -> Result<Vec<Option<Chain>>, String> {
    let max_trans = p.max_trans;
    // (P7) the interaction-loss depth, exactly on the chain (f_ref)
    let floor = 10f64.powf(-p.depth_db / 20.0);
    let imgs: Vec<Option<(Vec<V2>, Vec<f64>, f64)>> = cands.par_iter().map(|c| refine_images(geo, c.a, c.b, c.seq)).collect();
    let mut legs: Vec<Leg> = Vec::new();
    let mut first = vec![usize::MAX; cands.len()];
    for (ci, (c, im)) in cands.iter().zip(&imgs).enumerate() {
        let Some((pts, _, _)) = im else { continue };
        first[ci] = legs.len();
        let m = c.seq.len();
        for j in 0..=m {
            let sa = if j == 0 { c.sa } else { &c.seq[j - 1..j] };
            let sb = if j == m { c.sb } else { &c.seq[j..j + 1] };
            legs.push(Leg { a: pts[j], b: pts[j + 1], sa, sb });
        }
    }
    let outs = if legs.is_empty() { Vec::new() } else { eng.legs(geo, &legs)? };
    Ok(imgs
        .into_par_iter()
        .enumerate()
        .map(|(ci, im)| {
            let (pts, cos_r, len) = im?;
            let m = cands[ci].seq.len();
            let mut trans = Vec::new();
            let mut lossy_db = 0.0;
            for j in 0..=m {
                let LegOut::Cross(ps) = &outs[first[ci] + j] else { return None };
                // |cos θ| exactly as `leg_crossings` computes it
                let d = pts[j + 1] - pts[j];
                let len_l = d.len();
                if len_l > geo.eps {
                    let du = d * (1.0 / len_l);
                    trans.extend(ps.iter().map(|&p| (p, geo.prims[p as usize].cos_inc(du))));
                }
                if trans.len() > max_trans as usize {
                    return None;
                }
                lossy_db += geo.lossy_db(pts[j], pts[j + 1]);
            }
            let c = Chain { len, pts, cos_r, trans, lossy_db };
            if floor > 0.0 && chain_att(geo, &c, cands[ci].seq, p.f_ref) < floor {
                return None;
            }
            Some(c)
        })
        .collect())
}

/// (P7) |Π R|·|Π T|·lossy of a chain at f: what its interactions took (the depth limit).
pub fn chain_att(geo: &Geometry, c: &Chain, seq: &[u32], f: f64) -> f64 {
    let mut a = 10f64.powf(-c.lossy_db / 20.0);
    for (&w, &cs) in seq.iter().zip(&c.cos_r) {
        a *= geo.prims[w as usize].surf.refl(Pol::V, f, cs).norm();
    }
    for &(w, cs) in &c.trans {
        a *= geo.prims[w as usize].surf.trans(Pol::V, f, cs).norm();
    }
    a
}

// ------------------------------------------------------------------------------------------------
// Paths

/// One interaction of a path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ev {
    /// Specular reflection on a primitive at |cos θ|.
    R { prim: u32, cos: f64 },
    /// Wedge diffraction at a vertex: φ (out), φ' (in) from face 0; unfolded distances to the
    /// previous caustic (s_in) and to the next fixed point (s_out). `side` = [incident,
    /// reflection] shadow-boundary side when the path lies within `UTD_EPS_LIMIT` of one
    /// (+1 the geometric-optics ray exists, −1 not, 0 decided by the angles).
    /// (P7) `slope`: a grazing pair (corner to corner along a face): ±1 on the first D (its
    /// outgoing leg grazes its face, the exterior on the ± side of φ), ±2 on the second (its
    /// incidence grazes its face): the pair's coefficient is `graze_pair` (leading term + slope
    /// diffraction), not the product of two D.
    D { vert: u32, phi: f64, phi_p: f64, s_in: f64, s_out: f64, side: [i8; 2], slope: i8 },
    /// (P5b) Physical-optics re-radiation by a chain facet: the TX's virtual source `xin` and the
    /// RX's virtual position `xout`, both unfolded into the facet's frame (images through the
    /// reflections before / after it). The path's point is the facet's centre; the coefficient
    /// is the facet's PO integral (it carries the spreading of both legs).
    P { prim: u32, xin: V2, xout: V2 },
}

/// A validated TX → RX path with exact geometry.
#[derive(Clone, Debug)]
pub struct Path {
    pub tx: u32,
    pub rx: u32,
    /// TX, every R / D point, RX
    pub pts: Vec<V2>,
    pub ev: Vec<Ev>,
    /// penetrable walls crossed (prim, |cos θ|)
    pub trans: Vec<(u32, f64)>,
    pub lossy_db: f64,
    /// unfolded length of the TX-rooted part (to the first vertex, or the RX)
    pub s0: f64,
    /// total unfolded length (τ = len / c)
    pub len: f64,
    /// departure angle at the TX, arrival angle at the RX (direction from the RX back along the
    /// arriving ray), world radians
    pub phi_d: f64,
    pub phi_a: f64,
    /// rolling hash of the R / D events
    pub hash: u64,
    pub n_refl: u32,
    pub n_diff: u32,
}

/// A TX for the tracer: position and pattern (world angle → complex amplitude at f_ref).
pub struct TxSpec<'a> {
    pub pos: V2,
    pub pat: &'a (dyn Fn(f64) -> C64 + Sync),
}

#[derive(Clone, Debug, Default)]
pub struct TraceStats {
    pub records: usize,
    pub sequences: usize,
    pub collisions: u32,
    pub duplicates: u32,
    /// paths dropped by the exact amplitude cutoff
    pub below_cutoff: u32,
    pub fans: usize,
    /// (P5b) lit chain facets (secondary PO sources)
    pub po_facets: usize,
    pub truncated: bool,
    pub ms_sbr: f64,
    pub ms_refine: f64,
    pub ms_diff: f64,
    /// part of ms_diff until the vertex fans are traced (incident validation + fans)
    pub ms_fans: f64,
    /// (P5b) physical optics: incident chains, facet fans, out chains, joins
    pub ms_po: f64,
}

pub struct TraceOutput {
    pub paths: Vec<Path>,
    /// TX trees first (index = TX), then vertex fans
    pub trees: Vec<RayTree>,
    pub stats: TraceStats,
}

fn seq_hash(ev: &[Ev]) -> u64 {
    ev.iter().fold(HASH_SEED, |h, e| match *e {
        Ev::R { prim, .. } => hash_push(h, EV_R, prim),
        Ev::D { vert, .. } => hash_push(h, EV_D, vert),
        Ev::P { prim, .. } => hash_push(h, EV_P, prim),
    })
}

/// (P7) Sign of the slope-diffraction term of a grazing pair relative to the leading term (the
/// normal derivative's orientation): fixed by the exact 2D solution of a PEC block (MoM,
/// `rf_grazing_double_diffraction_matches_mom`).
pub const SLOPE_SIGN: f64 = 1.0;

/// (P7) The coefficient of a grazing corner-to-corner pair `d1` → `d2` (the leg along a face
/// of both, e.g. a block's side: TMz's leading-order field along a soft face nearly vanishes, so
/// the slope-diffracted field carries the double diffraction into the deep shadow behind):
/// ½[D1·D2 + σ/(jk·s12)·∂D1/∂u·∂D2/∂u'] / (√s12·√s_out) — the grazing incidence on the second
/// edge halved (its incident field is the total of incident and reflected), ∂/∂u the angle into
/// the exterior from the face (Kouyoumjian–Pathak slope diffraction, the incident field's normal
/// derivative (1/s12)·∂E/∂φ). Reciprocal (the reciprocal heuristic's D is symmetric in φ ↔ φ').
pub fn graze_pair(geo: &Geometry, d1: &Ev, d2: &Ev, f: f64, h: LossyWedge) -> C64 {
    let (Ev::D { vert: v1, phi: p1, phi_p: q1, s_in: si1, s_out: s12, slope: g1, .. }, Ev::D { vert: v2, phi: p2, phi_p: q2, s_out: so2, slope: g2, .. }) = (*d1, *d2) else {
        return C64::new(0.0, 0.0);
    };
    let k = wavenumber(f);
    let (w1, w2) = (geo.verts[v1 as usize].wedge, geo.verts[v2 as usize].wedge);
    let l1 = si1 * s12 / (si1 + s12);
    let l2 = s12 * so2 / (s12 + so2);
    let lead = w1.d(Pol::V, f, p1, q1, l1, h) * w2.d(Pol::V, f, p2, q2, l2, h);
    let sl = w1.d_du(Pol::V, f, p1, q1, l1, h, true, g1.signum() as f64) * w2.d_slope(Pol::V, f, p2, q2, l2, h, (g2 / 2).signum() as f64) * (SLOPE_SIGN / (C64::new(0.0, k) * s12));
    (lead + sl) * (0.5 / (s12.max(1e-9).sqrt() * so2.max(1e-9).sqrt()))
}

/// A chain between fixed points, with its reflection events.
fn chain_events(seq: &[u32], c: &Chain) -> Vec<Ev> {
    seq.iter().zip(&c.cos_r).map(|(&prim, &cos)| Ev::R { prim, cos }).collect()
}

/// Field incident on a vertex at f along a chain rooted at a TX: pattern · ½H0 (leading order,
/// as the channel's diffracted paths) · R · T · lossy.
fn chain_field_tx(geo: &Geometry, c: &Chain, seq: &[u32], pat: C64, f: f64) -> C64 {
    let k = wavenumber(f);
    let mut v = pat * super::physics::free_space_far_nodelay(k, c.len) * C64::from_polar(10f64.powf(-c.lossy_db / 20.0), -k * c.len);
    for (&w, &cs) in seq.iter().zip(&c.cos_r) {
        v *= geo.prims[w as usize].surf.refl(Pol::V, f, cs);
    }
    for &(w, cs) in &c.trans {
        v *= geo.prims[w as usize].surf.trans(Pol::V, f, cs);
    }
    v
}

/// Coefficient product (R, T, lossy) of a chain at f, without spreading.
fn chain_coef(geo: &Geometry, c: &Chain, seq: &[u32], f: f64) -> C64 {
    let mut v = C64::new(10f64.powf(-c.lossy_db / 20.0), 0.0);
    for (&w, &cs) in seq.iter().zip(&c.cos_r) {
        v *= geo.prims[w as usize].surf.refl(Pol::V, f, cs);
    }
    for &(w, cs) in &c.trans {
        v *= geo.prims[w as usize].surf.trans(Pol::V, f, cs);
    }
    v
}

struct Seg {
    seq: Vec<u32>,
    chain: Chain,
}

/// Trace every TX to every RX on the CPU reference: SBR candidates, image refinement,
/// diffraction up to `p.diff_order`. Paths are unique per (tx, rx, event sequence).
pub fn trace(geo: &Geometry, txs: &[TxSpec], rxs: &[V2], p: &TraceParams) -> TraceOutput {
    trace_with(&CpuEngine, geo, txs, rxs, p).expect("the CPU engine does not fail")
}

/// The path search over a tracing engine (CPU reference or GPU): the engine traces the ray
/// trees and tests the legs; candidates, the image method (f64), incident fields, joins, dedup
/// and the exact cutoff are the same code for every engine, in the same order.
pub fn trace_with<E: Engine + ?Sized>(eng: &E, geo: &Geometry, txs: &[TxSpec], rxs: &[V2], p: &TraceParams) -> Result<TraceOutput, String> {
    let t0 = std::time::Instant::now();
    let mut stats = TraceStats::default();
    let one = |_: f64| 1.0;
    let roots: Vec<TreeRoot> = txs.iter().enumerate().map(|(i, tx)| TreeRoot { root: Root::Tx { pos: tx.pos }, src: i as u32, amp: tx.pat, lvl: &one, p: p.clone() }).collect();
    let mut trees: Vec<RayTree> = eng.trees(geo, &roots)?;
    drop(roots);
    stats.ms_sbr = t0.elapsed().as_secs_f64() * 1e3;
    let t1 = std::time::Instant::now();
    let mut paths: Vec<Path> = Vec::new();
    // ---- TX-rooted specular paths
    for (ti, tree) in trees.iter().enumerate() {
        let jobs: Vec<(usize, usize)> = (0..tree.seqs.len()).flat_map(|s| (0..rxs.len()).map(move |r| (s, r))).collect();
        let cands: Vec<Cand> = jobs.iter().map(|&(si, ri)| Cand { a: txs[ti].pos, sa: &[], b: rxs[ri], sb: &[], seq: &tree.seqs[si] }).collect();
        let chains = refine_batch(eng, geo, &cands, p)?;
        let found: Vec<Path> = jobs
            .par_iter()
            .zip(chains.into_par_iter())
            .filter_map(|(&(si, ri), c)| {
                let c = c?;
                let seq = &tree.seqs[si];
                let ev = chain_events(seq, &c);
                Some(Path {
                    tx: ti as u32,
                    rx: ri as u32,
                    phi_d: (c.pts[1] - c.pts[0]).angle(),
                    phi_a: (c.pts[c.pts.len() - 2] - rxs[ri]).angle(),
                    pts: c.pts.clone(),
                    hash: seq_hash(&ev),
                    ev,
                    trans: c.trans.clone(),
                    lossy_db: c.lossy_db,
                    s0: c.len,
                    len: c.len,
                    n_refl: seq.len() as u32,
                    n_diff: 0,
                })
            })
            .collect();
        paths.extend(found);
    }
    stats.ms_refine = t1.elapsed().as_secs_f64() * 1e3;

    // ---- diffraction
    let t2 = std::time::Instant::now();
    if p.diff_order >= 1 && !geo.verts.is_empty() {
        let nv = geo.verts.len();
        let k = wavenumber(p.f_ref);
        let cutoff = 10f64.powf(p.cutoff_db / 20.0);
        // reflections allowed on each side of a diffraction
        let dr = p.diff_incident_refl.min(p.max_refl) as usize;
        // (v0.8.113) transmission-boundary fields of junctions lit from between their walls
        // (`Incident::tb`): their fans' (the heatmap's), not paths of the channel
        let mut tb_inc: Vec<Vec<Incident>> = (0..nv).map(|_| Vec::new()).collect();
        // incident chains TX → v (≤ diff_incident_refl reflections)
        struct Inc {
            tx: u32,
            seg: Seg,
            phi_p: f64,
            e: C64,
        }
        let inc: Vec<Vec<Inc>> = {
            let mut key: Vec<(usize, usize, usize)> = Vec::new();
            let mut cands: Vec<Cand> = Vec::new();
            for vi in 0..nv {
                let v = &geo.verts[vi];
                for (ti, tree) in trees.iter().enumerate() {
                    for (si, seq) in tree.seqs.iter().enumerate().filter(|s| s.1.len() <= dr) {
                        key.push((vi, ti, si));
                        cands.push(Cand { a: txs[ti].pos, sa: &[], b: v.p, sb: &v.prims, seq });
                    }
                }
            }
            let chains = refine_batch(eng, geo, &cands, p)?;
            let mut inc: Vec<Vec<Inc>> = (0..nv).map(|_| Vec::new()).collect();
            for (&(vi, ti, si), c) in key.iter().zip(chains) {
                let Some(c) = c else { continue };
                let v = &geo.verts[vi];
                let seq = &trees[ti].seqs[si];
                let last = c.pts[c.pts.len() - 2];
                if let Some(phi_p) = v.in_sector(last) {
                    let pat = (txs[ti].pat)((c.pts[1] - c.pts[0]).angle());
                    let e = chain_field_tx(geo, &c, seq, pat, p.f_ref);
                    inc[vi].push(Inc { tx: ti as u32, seg: Seg { seq: seq.clone(), chain: c }, phi_p, e });
                } else if let Some(isb) = v.tb_boundary(last) {
                    // (v0.8.113) a junction of penetrable walls lit from between them: the
                    // field's shadow boundary through the vertex lies in the exterior, through
                    // one wall on one side and the other wall on the other (heatmap fans only)
                    let pat = (txs[ti].pat)((c.pts[1] - c.pts[0]).angle());
                    let e = chain_field_tx(geo, &c, seq, pat, p.f_ref);
                    tb_inc[vi].push(Incident { e, phi_p: isb - PI, s_in: c.len, tx: ti as u32, xin: V2::default(), slope: 0, tb: true });
                }
            }
            inc
        };
        // fans of vertices from their incident fields (the fan's pruning level: L → s_in, the
        // observer far away: the largest |D| near a shadow boundary)
        // (v0.8.113) Σ|e_i·D_i| on the fan's angle nodes (`fantab::Layout`: nodes across the
        // narrowest UTD transition and both sides of every incident field's boundary), linear
        // between them: a fan's 2^11 launch rays each took a wedge coefficient per incident
        // field (the office floor: 1.8 M on the CPU a trace, a quarter of the channel's time)
        let fan_lvl = |vi: usize, incs: Vec<Incident>| -> Box<dyn Fn(f64) -> f64 + Sync> {
            let v = &geo.verts[vi];
            let (w, th0, h, f) = (v.wedge, v.theta0, p.wedge, p.f_ref);
            let lay = {
                let refs: Vec<&Incident> = incs.iter().collect();
                super::fantab::Layout::new(w.n, k, &refs, 1.0)
            };
            let sum = |phi: f64| -> f64 { incs.iter().map(|i| (i.e * i.d(&w, f, phi, i.s_in, h)).norm()).sum() };
            let side = super::fantab::SIDE_F64;
            let vals: Vec<[f64; 2]> = lay
                .phi
                .par_iter()
                .zip(&lay.two)
                .map(|(&a, &two)| {
                    if two {
                        [sum(a - side), sum(a + side)]
                    } else {
                        let x = sum(a);
                        [x, x]
                    }
                })
                .collect();
            Box::new(move |ang: f64| -> f64 {
                let (j, j1, t) = lay.interval(wrap_2pi(ang - th0));
                vals[j][1] * (1.0 - t) + vals[j1][0] * t
            })
        };
        // fans prune 20 dB below the cutoff: their estimate is rougher than a TX's, and the
        // final paths are cut exactly (reciprocity: both directions drop the same paths)
        let pf = TraceParams { max_refl: dr as u32, cutoff_db: p.cutoff_db - 20.0, ..p.clone() };
        let unit = |_: f64| C64::new(1.0, 0.0);
        let make_fans = |list: &[(usize, Vec<Incident>)]| -> Result<Vec<RayTree>, String> {
            let lvls: Vec<Box<dyn Fn(f64) -> f64 + Sync>> = list.iter().map(|(vi, incs)| fan_lvl(*vi, incs.clone())).collect();
            let roots: Vec<TreeRoot> = list.iter().zip(&lvls).map(|((vi, _), l)| TreeRoot { root: Root::Vertex { v: *vi as u32 }, src: *vi as u32, amp: &unit, lvl: l.as_ref(), p: pf.clone() }).collect();
            let mut out = eng.trees(geo, &roots)?;
            for (t, (_, incs)) in out.iter_mut().zip(list) {
                t.incident = incs.clone();
            }
            Ok(out)
        };
        let mut fan_of: Vec<Option<usize>> = vec![None; nv];
        let lit: Vec<usize> = (0..nv).filter(|&vi| inc[vi].iter().any(|i| i.e.norm() > cutoff)).collect();
        {
            // (fans also where only a transmission boundary lights the vertex)
            let fanned: Vec<usize> = (0..nv).filter(|&vi| lit.contains(&vi) || tb_inc[vi].iter().any(|i| i.e.norm() > cutoff)).collect();
            let list: Vec<(usize, Vec<Incident>)> = fanned
                .iter()
                .map(|&vi| (vi, inc[vi].iter().map(|i| Incident { e: i.e, phi_p: i.phi_p, s_in: i.seg.chain.len, tx: i.tx, xin: V2::default(), slope: 0, tb: false }).chain(tb_inc[vi].iter().cloned()).collect()))
                .collect();
            for ((vi, _), tree) in list.iter().zip(make_fans(&list)?) {
                fan_of[*vi] = Some(trees.len());
                trees.push(tree);
            }
        }
        // order 2: v1 → v2 legs from v1's fan sequences
        struct Mid {
            v1: usize,
            v2: usize,
            seg: Seg,
            phi1: f64,
            phi_p2: f64,
            /// (P7) a straight leg along a face of both (corner to corner along a block's side):
            /// the exterior's side at v1 and at v2 (`Vertex::on_face`)
            graze: Option<(f64, f64)>,
        }
        let mut mids: Vec<Mid> = Vec::new();
        // vertices lit through another vertex (their fans get out chains too)
        let mut extra_v: Vec<usize> = Vec::new();
        // (P7) order 1 with `graze`: only the straight legs along a face two vertices share
        let full = p.diff_order >= 2;
        if full || p.graze {
            let shares = |a: usize, b: usize| geo.verts[a].prims.iter().any(|q| geo.verts[b].prims.contains(q));
            let pairs: Vec<(usize, usize)> = lit.iter().flat_map(|&a| (0..nv).filter(move |&b| b != a && (full || shares(a, b))).map(move |b| (a, b))).collect();
            let mut key: Vec<(usize, usize, usize)> = Vec::new();
            let mut cands: Vec<Cand> = Vec::new();
            for &(v1, v2) in &pairs {
                let (a, b) = (&geo.verts[v1], &geo.verts[v2]);
                let tree = &trees[fan_of[v1].unwrap()];
                for (si, seq) in tree.seqs.iter().enumerate().filter(|s| s.1.len() <= dr && (full || s.1.is_empty())) {
                    key.push((v1, v2, si));
                    cands.push(Cand { a: a.p, sa: &a.prims, b: b.p, sb: &b.prims, seq });
                }
            }
            let chains = refine_batch(eng, geo, &cands, p)?;
            for (&(v1, v2, si), c) in key.iter().zip(chains) {
                let Some(c) = c else { continue };
                let (a, b) = (&geo.verts[v1], &geo.verts[v2]);
                let seq = &trees[fan_of[v1].unwrap()].seqs[si];
                // (P7) corner to corner along a face (the leading-order TMz field there is ~0:
                // a soft face; the pair's slope-diffraction term carries it, `graze_pair`)
                let (phi1, phi_p2, graze) = match (a.in_sector(c.pts[1]), b.in_sector(c.pts[c.pts.len() - 2])) {
                    (Some(x), Some(y)) => (x, y, None),
                    _ if seq.is_empty() && p.graze => match (a.on_face(c.pts[1]), b.on_face(c.pts[0])) {
                        (Some((x, d1)), Some((y, d2))) => (x, y, Some((d1, d2))),
                        _ => continue,
                    },
                    _ => continue,
                };
                if !full && graze.is_none() {
                    continue;
                }
                mids.push(Mid { v1, v2, seg: Seg { seq: seq.clone(), chain: c }, phi1, phi_p2, graze });
            }
            // fans for vertices lit only through another vertex
            let mut extra: HashMap<usize, Vec<Incident>> = HashMap::new();
            for m in &mids {
                let w1 = geo.verts[m.v1].wedge;
                let s12 = m.seg.chain.len;
                for i in &inc[m.v1] {
                    let l1 = i.seg.chain.len * s12 / (i.seg.chain.len + s12);
                    let d1 = w1.d(Pol::V, p.f_ref, m.phi1, i.phi_p, l1, p.wedge);
                    let base = C64::from_polar(1.0 / s12.sqrt(), -k * s12) * chain_coef(geo, &m.seg.chain, &m.seg.seq, p.f_ref);
                    let e = i.e * d1 * base;
                    match m.graze {
                        None => extra.entry(m.v2).or_default().push(Incident { e, phi_p: m.phi_p2, s_in: s12, tx: i.tx, xin: V2::default(), slope: 0, tb: false }),
                        Some((dir1, dir2)) => {
                            // (P7) the grazing pair as two of v2's incident fields: ½e·D2 (the
                            // leading term) and ½e_s·∂D2/∂u' (the slope term, `graze_pair`)
                            let dd1 = w1.d_du(Pol::V, p.f_ref, m.phi1, i.phi_p, l1, p.wedge, true, dir1);
                            let es = i.e * dd1 * base * (SLOPE_SIGN / (C64::new(0.0, k) * s12));
                            let ex = extra.entry(m.v2).or_default();
                            ex.push(Incident { e: e * 0.5, phi_p: m.phi_p2, s_in: s12, tx: i.tx, xin: V2::default(), slope: 0, tb: false });
                            ex.push(Incident { e: es * 0.5, phi_p: m.phi_p2, s_in: s12, tx: i.tx, xin: V2::default(), slope: dir2 as i8, tb: false });
                        }
                    }
                }
            }
            let mut keys: Vec<usize> = extra.keys().copied().collect();
            keys.sort();
            extra_v.clone_from(&keys);
            let mut new_fans: Vec<(usize, Vec<Incident>)> = Vec::new();
            for v2 in keys {
                let incs = extra.remove(&v2).unwrap();
                match fan_of[v2] {
                    Some(ti) => trees[ti].incident.extend(incs),
                    None => new_fans.push((v2, incs)),
                }
            }
            for ((v2, _), tree) in new_fans.iter().zip(make_fans(&new_fans)?) {
                fan_of[*v2] = Some(trees.len());
                trees.push(tree);
            }
        }
        stats.fans = fan_of.iter().filter(|f| f.is_some()).count();
        stats.ms_fans = t2.elapsed().as_secs_f64() * 1e3;
        // out chains v → rx
        // (v0.8.113: not the fans only a transmission boundary lights: no paths go through them)
        let fans: Vec<usize> = (0..nv).filter(|&v| fan_of[v].is_some() && (lit.contains(&v) || extra_v.contains(&v))).collect();
        let outs: Vec<Vec<Vec<(Seg, f64)>>> = {
            let mut key: Vec<(usize, usize, usize)> = Vec::new();
            let mut cands: Vec<Cand> = Vec::new();
            for (fi, &vi) in fans.iter().enumerate() {
                let v = &geo.verts[vi];
                let tree = &trees[fan_of[vi].unwrap()];
                for (ri, &rx) in rxs.iter().enumerate() {
                    // ≤ diff_incident_refl reflections on this side too: the path set stays
                    // reciprocal (the reverse path's incident side has the same limit)
                    for (si, seq) in tree.seqs.iter().enumerate().filter(|s| s.1.len() <= dr) {
                        key.push((fi, ri, si));
                        cands.push(Cand { a: v.p, sa: &v.prims, b: rx, sb: &[], seq });
                    }
                }
            }
            let chains = refine_batch(eng, geo, &cands, p)?;
            let mut outs: Vec<Vec<Vec<(Seg, f64)>>> = fans.iter().map(|_| (0..rxs.len()).map(|_| Vec::new()).collect()).collect();
            for (&(fi, ri, si), c) in key.iter().zip(chains) {
                let Some(c) = c else { continue };
                let vi = fans[fi];
                if let Some(phi) = geo.verts[vi].in_sector(c.pts[1]) {
                    let seq = &trees[fan_of[vi].unwrap()].seqs[si];
                    outs[fi][ri].push((Seg { seq: seq.clone(), chain: c }, phi));
                }
            }
            outs
        };
        let out_of = |vi: usize| -> &Vec<Vec<(Seg, f64)>> { &outs[fans.iter().position(|&f| f == vi).unwrap()] };
        // assemble order 1
        for &vi in &lit {
            for i in &inc[vi] {
                for (ri, list) in out_of(vi).iter().enumerate() {
                    for (o, phi) in list {
                        if let Some(pth) = join(geo, txs, rxs, i.tx, ri as u32, &[(&i.seg, Some((vi, i.phi_p, *phi))), (o, None)], p) {
                            paths.push(pth);
                        }
                    }
                }
            }
        }
        // assemble order 2
        for m in &mids {
            for i in &inc[m.v1] {
                for (ri, list) in out_of(m.v2).iter().enumerate() {
                    for (o, phi2) in list {
                        let segs = [(&i.seg, Some((m.v1, i.phi_p, m.phi1))), (&m.seg, Some((m.v2, m.phi_p2, *phi2))), (o, None)];
                        if let Some(mut pth) = join(geo, txs, rxs, i.tx, ri as u32, &segs, p) {
                            if let Some((d1, d2)) = m.graze {
                                // (P7) mark the grazing pair (its two D events)
                                let ds: Vec<usize> = pth.ev.iter().enumerate().filter(|(_, e)| matches!(e, Ev::D { .. })).map(|(k, _)| k).collect();
                                if let [a, b] = ds[..] {
                                    if let Ev::D { slope, .. } = &mut pth.ev[a] {
                                        *slope = d1 as i8;
                                    }
                                    if let Ev::D { slope, .. } = &mut pth.ev[b] {
                                        *slope = 2 * d2 as i8;
                                    }
                                }
                            }
                            paths.push(pth);
                        }
                    }
                }
            }
        }
    }
    stats.ms_diff = t2.elapsed().as_secs_f64() * 1e3;
    let t3 = std::time::Instant::now();
    po_paths(eng, geo, txs, rxs, p, &mut trees, &mut paths, &mut stats)?;
    stats.ms_po = t3.elapsed().as_secs_f64() * 1e3;
    // uniqueness per (tx, rx, events)
    let mut seen: HashMap<(u32, u32, u64), ()> = HashMap::new();
    let n0 = paths.len();
    paths.retain(|pt| seen.insert((pt.tx, pt.rx, pt.hash), ()).is_none());
    stats.duplicates = (n0 - paths.len()) as u32;
    decide_boundary_sides(geo, &mut paths);
    // exact amplitude cutoff on the final paths (isotropic ends, f_ref): the trees' pruning is an
    // estimate, this makes the path set independent of which end launched the rays
    {
        let cut = 10f64.powf(p.cutoff_db / 20.0);
        let iso = |_: f64, _: f64| C64::new(1.0, 0.0);
        let n1 = paths.len();
        // (P9) through `coefs` on the one frequency: `path_coef`'s value to the bit, each distinct
        // reflection / transmission evaluated once, the paths in parallel
        let refs: Vec<&Path> = paths.iter().collect();
        let keep: Vec<bool> = super::channel::coefs(geo, &refs, &[p.f_ref], &iso, &iso, p.wedge).iter().map(|pc| pc.c[0].norm() >= cut).collect();
        drop(refs);
        let mut it = keep.into_iter();
        paths.retain(|_| it.next().unwrap());
        stats.below_cutoff = (n1 - paths.len()) as u32;
    }
    stats.records = trees.iter().map(|t| t.n_records).sum();
    stats.sequences = trees.iter().map(|t| t.seqs.len()).sum();
    stats.collisions = trees.iter().map(|t| t.collisions).sum();
    stats.truncated = trees.iter().any(|t| t.truncated);
    Ok(TraceOutput { paths, trees, stats })
}

/// (P5b) Physical optics over chain facets (owner I.11). Every facet is a target of the TX trees'
/// sequences with ≤ `diff_incident_refl` reflections, as a vertex is (lit when the image method
/// reaches its centre from the TX's virtual source with no opaque primitive in the way: the
/// illuminating field shadows facets per facet); each lit facet shoots a closed fan (its sequences
/// after the facet, ≤ the same reflections, and its beams for the heatmap); every (incident, out)
/// pair is a path whose PO event carries both virtual points. One PO bounce per path: facet →
/// facet (a dish lighting itself), vertex → facet and facet → vertex are not built.
#[allow(clippy::too_many_arguments)]
fn po_paths<E: Engine + ?Sized>(eng: &E, geo: &Geometry, txs: &[TxSpec], rxs: &[V2], p: &TraceParams, trees: &mut Vec<RayTree>, paths: &mut Vec<Path>, stats: &mut TraceStats) -> Result<(), String> {
    let facets: Vec<u32> = (0..geo.prims.len() as u32).filter(|&i| geo.prims[i as usize].is_facet()).collect();
    if facets.is_empty() || txs.is_empty() {
        return Ok(());
    }
    let k = wavenumber(p.f_ref);
    let cutoff = 10f64.powf(p.cutoff_db / 20.0);
    let dr = p.diff_incident_refl.min(p.max_refl) as usize;
    // incident legs end at the facet (only it is skipped: other facets of the chain shadow the
    // illuminating field); out legs start through the whole chain (as the facet's fan)
    let skips: Vec<[u32; 1]> = facets.iter().map(|&f| [f]).collect();
    let chain_skips: Vec<Vec<u32>> = facets.iter().map(|&f| geo.chain_of(f)).collect();
    // a point's image through reflections (in the order given)
    let image = |mut x: V2, seq: &mut dyn Iterator<Item = &u32>| -> V2 {
        for &w in seq {
            x = geo.prims[w as usize].mirror(x);
        }
        x
    };
    struct PoIn {
        tx: u32,
        seg: Seg,
        xin: V2,
        e: C64,
    }
    // incident chains TX → facet centre
    let inc: Vec<Vec<PoIn>> = {
        let mut key: Vec<(usize, usize, usize)> = Vec::new();
        let mut cands: Vec<Cand> = Vec::new();
        for (fi, &fp) in facets.iter().enumerate() {
            let c = geo.prims[fp as usize].centre();
            for ti in 0..txs.len() {
                for (si, seq) in trees[ti].seqs.iter().enumerate().filter(|s| s.1.len() <= dr) {
                    key.push((fi, ti, si));
                    cands.push(Cand { a: txs[ti].pos, sa: &[], b: c, sb: &skips[fi], seq });
                }
            }
        }
        let chains = refine_batch(eng, geo, &cands, p)?;
        let mut inc: Vec<Vec<PoIn>> = (0..facets.len()).map(|_| Vec::new()).collect();
        for (&(fi, ti, si), c) in key.iter().zip(chains) {
            let Some(c) = c else { continue };
            let pr = &geo.prims[facets[fi] as usize];
            let seq = &trees[ti].seqs[si];
            let xin = image(txs[ti].pos, &mut seq.iter());
            if pr.side(xin).abs() <= geo.eps {
                continue; // on the facet's own line: no lit face
            }
            let pat = (txs[ti].pat)((c.pts[1] - c.pts[0]).angle());
            let e = pat * chain_coef(geo, &c, seq, p.f_ref);
            inc[fi].push(PoIn { tx: ti as u32, seg: Seg { seq: seq.clone(), chain: c }, xin, e });
        }
        inc
    };
    // lit facets and their fans (pruning level: the PO field's bound k·L·|A_i|·½√(2/(πk)) per
    // 1/√d; fans prune 20 dB below the cutoff as vertex fans, the final paths are cut exactly)
    let lit: Vec<usize> = (0..facets.len()).filter(|&fi| inc[fi].iter().any(|i| i.e.norm() * free_space(k, i.seg.chain.len).norm() > cutoff)).collect();
    let lvls: Vec<f64> = lit
        .iter()
        .map(|&fi| {
            let l = geo.prims[facets[fi] as usize].len;
            inc[fi].iter().map(|i| i.e.norm() * free_space(k, i.seg.chain.len).norm()).sum::<f64>() * k * l * 0.5 * (2.0 / (PI * k)).sqrt()
        })
        .collect();
    let lvl_fns: Vec<Box<dyn Fn(f64) -> f64 + Sync>> = lvls.iter().map(|&v| Box::new(move |_: f64| v) as Box<dyn Fn(f64) -> f64 + Sync>).collect();
    let pf = TraceParams { max_refl: dr as u32, cutoff_db: p.cutoff_db - 20.0, ..p.clone() };
    let unit = |_: f64| C64::new(1.0, 0.0);
    let mut fans = {
        let roots: Vec<TreeRoot> = lit.iter().zip(&lvl_fns).map(|(&fi, l)| TreeRoot { root: Root::Facet { prim: facets[fi] }, src: facets[fi], amp: &unit, lvl: l.as_ref(), p: pf.clone() }).collect();
        if roots.is_empty() {
            Vec::new()
        } else {
            eng.trees(geo, &roots)?
        }
    };
    for (t, &fi) in fans.iter_mut().zip(&lit) {
        t.incident = inc[fi].iter().map(|i| Incident { e: i.e, phi_p: 0.0, s_in: i.seg.chain.len, tx: i.tx, xin: i.xin, slope: 0, tb: false }).collect();
    }
    stats.po_facets = lit.len();
    // out chains facet centre → RX, with the RX's virtual position (image through the out
    // chain's reflections, last first)
    let outs: Vec<Vec<(usize, Seg, V2)>> = {
        let mut key: Vec<(usize, usize, usize)> = Vec::new();
        let mut cands: Vec<Cand> = Vec::new();
        for (li, &fi) in lit.iter().enumerate() {
            let c = geo.prims[facets[fi] as usize].centre();
            for (ri, &rx) in rxs.iter().enumerate() {
                for (si, seq) in fans[li].seqs.iter().enumerate().filter(|s| s.1.len() <= dr) {
                    key.push((li, ri, si));
                    cands.push(Cand { a: c, sa: &chain_skips[fi], b: rx, sb: &[], seq });
                }
            }
        }
        let chains = refine_batch(eng, geo, &cands, p)?;
        let mut outs: Vec<Vec<(usize, Seg, V2)>> = (0..lit.len()).map(|_| Vec::new()).collect();
        for (&(li, ri, si), c) in key.iter().zip(chains) {
            let Some(c) = c else { continue };
            let seq = &fans[li].seqs[si];
            let xout = image(rxs[ri], &mut seq.iter().rev());
            outs[li].push((ri, Seg { seq: seq.clone(), chain: c }, xout));
        }
        outs
    };
    // join: incident chain, the facet's PO event, out chain
    for (li, &fi) in lit.iter().enumerate() {
        let prim = facets[fi];
        for i in &inc[fi] {
            for (ri, o, xout) in &outs[li] {
                let (a, b) = (&i.seg, o);
                let mut pts = a.chain.pts.clone();
                pts.extend_from_slice(&b.chain.pts[1..]);
                let mut ev = chain_events(&a.seq, &a.chain);
                ev.push(Ev::P { prim, xin: i.xin, xout: *xout });
                ev.extend(chain_events(&b.seq, &b.chain));
                let mut trans = a.chain.trans.clone();
                trans.extend_from_slice(&b.chain.trans);
                paths.push(Path {
                    tx: i.tx,
                    rx: *ri as u32,
                    phi_d: (pts[1] - pts[0]).angle(),
                    phi_a: (pts[pts.len() - 2] - rxs[*ri]).angle(),
                    hash: seq_hash(&ev),
                    pts,
                    ev,
                    trans,
                    lossy_db: a.chain.lossy_db + b.chain.lossy_db,
                    s0: a.chain.len,
                    len: a.chain.len + b.chain.len,
                    n_refl: (a.seq.len() + b.seq.len()) as u32,
                    n_diff: 0,
                });
            }
        }
    }
    trees.extend(fans);
    Ok(())
}

/// (P5b) The PO facet of a chain primitive.
#[inline]
pub fn po_facet(geo: &Geometry, prim: u32) -> super::po::Facet {
    let pr = &geo.prims[prim as usize];
    super::po::Facet { a: pr.a, b: pr.b, nrm: pr.nrm, surf: pr.surf }
}

/// A first-order diffracted path that lies on a shadow boundary (|ε| < `UTD_EPS_LIMIT`) takes
/// the boundary's side from the geometric-optics path the tracer did or did not find (incident:
/// the same reflections without the vertex, not through its faces; reflection: with a
/// reflection on one of its faces added), so diffracted and GO fields join without a half-field
/// error when rounding puts the two decisions on different sides.
fn decide_boundary_sides(geo: &Geometry, paths: &mut [Path]) {
    use super::physics::{boundary_eps, UTD_EPS_LIMIT};
    let mut go: HashMap<(u32, u32, u64), usize> = HashMap::new();
    for (i, p) in paths.iter().enumerate() {
        if p.n_diff == 0 {
            go.insert((p.tx, p.rx, p.hash), i);
        }
    }
    let mut fix: Vec<(usize, usize, [i8; 2])> = Vec::new();
    for (pi, p) in paths.iter().enumerate() {
        if p.n_diff != 1 {
            continue;
        }
        let di = p.ev.iter().position(|e| matches!(e, Ev::D { .. })).unwrap();
        let Ev::D { vert, phi, phi_p, .. } = p.ev[di] else { continue };
        let v = &geo.verts[vert as usize];
        let be = boundary_eps(v.wedge.n, phi, phi_p);
        if be[0] >= UTD_EPS_LIMIT && be[1] >= UTD_EPS_LIMIT {
            continue;
        }
        let before: Vec<Ev> = p.ev[..di].to_vec();
        let after: Vec<Ev> = p.ev[di + 1..].to_vec();
        let mut side = [0i8; 2];
        if be[0] < UTD_EPS_LIMIT {
            let h = seq_hash(&[before.clone(), after.clone()].concat());
            let lit = go.get(&(p.tx, p.rx, h)).is_some_and(|&g| !paths[g].trans.iter().any(|t| v.prims.contains(&t.0)));
            side[0] = if lit { 1 } else { -1 };
        }
        if be[1] < UTD_EPS_LIMIT {
            let lit = v.prims.iter().any(|&f| {
                let mid = [Ev::R { prim: f, cos: 0.0 }];
                let h = seq_hash(&[&before[..], &mid[..], &after[..]].concat());
                go.contains_key(&(p.tx, p.rx, h))
            });
            side[1] = if lit { 1 } else { -1 };
        }
        fix.push((pi, di, side));
    }
    for (pi, di, sd) in fix {
        if let Ev::D { ref mut side, .. } = paths[pi].ev[di] {
            *side = sd;
        }
    }
}

/// Join chain segments separated by diffraction vertices into one path. Each segment but the
/// last ends at a vertex: (vertex, φ' of arrival there, φ of the next segment's departure).
fn join(geo: &Geometry, txs: &[TxSpec], rxs: &[V2], tx: u32, rx: u32, segs: &[(&Seg, Option<(usize, f64, f64)>)], p: &TraceParams) -> Option<Path> {
    let mut pts: Vec<V2> = Vec::new();
    let mut ev: Vec<Ev> = Vec::new();
    let mut trans = Vec::new();
    let mut lossy = 0.0;
    let mut len = 0.0;
    let mut n_refl = 0;
    let mut n_diff = 0;
    let s0 = segs[0].0.chain.len;
    for (j, (seg, vtx)) in segs.iter().enumerate() {
        let c = &seg.chain;
        if j == 0 {
            pts.extend_from_slice(&c.pts);
        } else {
            pts.extend_from_slice(&c.pts[1..]);
        }
        ev.extend(chain_events(&seg.seq, c));
        trans.extend_from_slice(&c.trans);
        lossy += c.lossy_db;
        len += c.len;
        n_refl += seg.seq.len() as u32;
        if let Some((vi, phi_p, phi)) = vtx {
            let s_out = segs[j + 1].0.chain.len;
            ev.push(Ev::D { vert: *vi as u32, phi: *phi, phi_p: *phi_p, s_in: c.len, s_out, side: [0, 0], slope: 0 });
            n_diff += 1;
        }
    }
    // limits apply per chain between fixed points (TX, vertex, RX), as the vertex fans and
    // their beams apply them; the path set stays reciprocal
    let _ = (geo, txs, p);
    Some(Path {
        tx,
        rx,
        phi_d: (pts[1] - pts[0]).angle(),
        phi_a: (pts[pts.len() - 2] - rxs[rx as usize]).angle(),
        hash: seq_hash(&ev),
        pts,
        ev,
        trans,
        lossy_db: lossy,
        s0,
        len,
        n_refl,
        n_diff,
    })
}

// ------------------------------------------------------------------------------------------------
// Beam field (the CPU form of the heatmap's per-fragment evaluation, design C5)

/// Field at point `pt` at the trees' f_ref from every beam quad covering it. TX-rooted beams:
/// a·½H0(k|x − x_v|); vertex-rooted: a·Σ_i E_i D_i(φ, φ'_i, L_i)·e^{−jks}/√s. `a` interpolates
/// the two bounding rays' coefficient products; lossy regions are integrated exactly.
pub fn beam_field(geo: &Geometry, tree: &RayTree, pt: V2, h: LossyWedge) -> C64 {
    let k = wavenumber(tree.f_ref);
    let mut sum = C64::new(0.0, 0.0);
    for (ls, le) in &tree.levels {
        for r in *ls..*le {
            if !tree.is_quad(r) {
                continue;
            }
            let a = &tree.recs[r];
            let b = &tree.recs[a.next as usize];
            let quad = [a.o, a.e, b.e, b.o];
            if !point_in_poly(&quad, pt) {
                continue;
            }
            let (w, o_pt) = tree.quad_weight(geo.eps, r, pt);
            let amp = a.amp * (1.0 - w) + b.amp * w;
            let lossy = a.lossy_db * (1.0 - w) + b.lossy_db * w + geo.lossy_db(o_pt, pt);
            let lf = 10f64.powf(-lossy / 20.0);
            let s = (pt - a.xv).len();
            let g = match tree.root {
                Root::Tx { .. } => free_space(k, s),
                Root::Vertex { v } => {
                    let vx = &geo.verts[v as usize];
                    // departure angle: undo the beam's reflections (orthogonal map)
                    let ang = if a.nr % 2 == 0 {
                        (pt - a.xv).angle() - a.d.angle() + a.launch_ang
                    } else {
                        a.d.angle() + a.launch_ang - (pt - a.xv).angle()
                    };
                    let phi = wrap_2pi(ang - vx.theta0);
                    let mut g = C64::new(0.0, 0.0);
                    for i in &tree.incident {
                        let l = i.s_in * s / (i.s_in + s);
                        g += i.e * i.d(&vx.wedge, tree.f_ref, phi, l, h);
                    }
                    g * C64::from_polar(1.0 / s.max(1e-9).sqrt(), -k * s)
                }
                Root::Facet { prim } => {
                    // the facet's PO field at p unfolded into its frame, per incident field
                    let fc = po_facet(geo, prim);
                    let c = geo.prims[prim as usize].centre();
                    let pp = super::po::unfold(c, a.launch_ang, a.d, a.xv, a.nr, pt);
                    let mut g = C64::new(0.0, 0.0);
                    for i in &tree.incident {
                        g += i.e * super::po::facet(&fc, k, tree.f_ref, i.xin, pp) * C64::from_polar(1.0, -k * ((c - i.xin).len() + s));
                    }
                    g
                }
            };
            sum += amp * lf * g;
        }
    }
    sum
}

/// Path surface of a primitive (convenience for the channel).
#[inline]
pub fn prim_surface(geo: &Geometry, prim: u32) -> Surface {
    geo.prims[prim as usize].surf
}
