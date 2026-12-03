//! Scene geometry: walls (thin slabs drawn as centre lines), solid blocks (impenetrable polygons),
//! lossy regions (attenuation only), facet chains (P5b: curved reflectors as many short straight
//! facets), compiled into ray-traceable primitives and diffracting wedges.
//!
//! A facet chain is only a polyline here: whatever shape generator placed its points (the scene
//! JSON's `shapes`), the tracer knows nothing about it. Its facets are thin walls whose specular
//! reflection is replaced by physical optics (`po`), its joints do not diffract and its two free
//! ends (rims) are wedges with the incident-shadow-boundary terms only (owner I.11).

use super::physics::{Material, Surface, Wedge, WedgeKind};
use super::{wrap_2pi, V2};
use std::f64::consts::PI;

/// A thin wall: centre line a→b, material, thickness t (m).
#[derive(Clone, Debug, PartialEq)]
pub struct Wall {
    pub a: V2,
    pub b: V2,
    pub mat: Material,
    pub t: f64,
}

/// A solid block: polygon (either orientation), material of its faces (half-space Γ, no T).
#[derive(Clone, Debug, PartialEq)]
pub struct Block {
    pub poly: Vec<V2>,
    pub mat: Material,
}

/// (P5b) A smooth facet chain: consecutive points `pts` joined by straight facets, each a thin
/// slab of `mat` / `t` like a wall (owner I.11). The points come from a shape generator; nothing
/// here (or in the tracer) knows or stores the shape it approximates.
#[derive(Clone, Debug, PartialEq)]
pub struct FacetChain {
    pub pts: Vec<V2>,
    pub mat: Material,
    pub t: f64,
}

/// A lossy region (vegetation, crowds): γ dB/m along the crossed length, no reflection.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub poly: Vec<V2>,
    pub db_m: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Scene {
    pub walls: Vec<Wall>,
    pub blocks: Vec<Block>,
    pub regions: Vec<Region>,
    /// Diffract at junctions of 3+ walls (in their one sector wider than π). Off by default:
    /// such interior junctions are weak diffractors (design B4).
    pub t_junctions: bool,
    /// (P5b) curved reflectors as facet chains (physical optics)
    pub chains: Vec<FacetChain>,
}

/// Where a primitive came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PrimSrc {
    Wall(u32),
    /// (block, edge index)
    Block(u32, u32),
    /// (P5b) (chain, facet index)
    Facet(u32, u32),
}

/// A traceable segment.
#[derive(Clone, Debug)]
pub struct Prim {
    pub a: V2,
    pub b: V2,
    /// unit a→b
    pub dir: V2,
    pub len: f64,
    /// Unit normal: walls the left normal (two-sided); block edges the OUTWARD normal (one-sided).
    pub nrm: V2,
    pub surf: Surface,
    pub src: PrimSrc,
    /// Reflects only on the `nrm` side (block faces).
    pub one_sided: bool,
    /// (P5b) the facet chain it belongs to (NONE: a wall or block face). A chain facet reflects
    /// by physical optics only (no specular ray children, no image-method reflection).
    pub chain: u32,
}

impl Prim {
    /// Signed distance of p from the primitive's line along `nrm`.
    #[inline]
    pub fn side(&self, p: V2) -> f64 {
        (p - self.a).dot(self.nrm)
    }
    /// Mirror image of p across the line.
    #[inline]
    pub fn mirror(&self, p: V2) -> V2 {
        p - self.nrm * (2.0 * self.side(p))
    }
    /// |cos θ| of a direction against the normal.
    #[inline]
    pub fn cos_inc(&self, d: V2) -> f64 {
        d.norm().dot(self.nrm).abs().min(1.0)
    }
    /// (P5b) A facet of a chain: reflects by physical optics.
    #[inline]
    pub fn is_facet(&self) -> bool {
        self.chain != NO_CHAIN
    }
    /// Midpoint.
    #[inline]
    pub fn centre(&self) -> V2 {
        (self.a + self.b) * 0.5
    }
}

/// `Prim::chain` of walls and block faces.
pub const NO_CHAIN: u32 = u32::MAX;

/// A diffracting vertex: wedge with its exterior sector [θ0, θ0 + nπ] (world angles, CCW).
#[derive(Clone, Debug)]
pub struct Vertex {
    pub p: V2,
    pub wedge: Wedge,
    /// World angle of face 0 (pointing away from the vertex along it).
    pub theta0: f64,
    /// Primitives that touch the vertex (excluded from leg tests that start / end here).
    pub prims: Vec<u32>,
}

impl Vertex {
    /// Angle of a point seen from the vertex, measured from face 0 CCW, in [0, 2π).
    #[inline]
    pub fn local_angle(&self, p: V2) -> f64 {
        wrap_2pi((p - self.p).angle() - self.theta0)
    }
    /// (P7) The point lies on a face line (within 1e-9 rad): the face's angle (0 or nπ) and the
    /// side of the exterior (+1 increasing φ from face 0, −1 decreasing from face n).
    #[inline]
    pub fn on_face(&self, p: V2) -> Option<(f64, f64)> {
        let a = self.local_angle(p);
        let lim = self.wedge.n * PI;
        if a <= 1e-9 || a >= std::f64::consts::TAU - 1e-9 {
            Some((0.0, 1.0))
        } else if (a - lim).abs() <= 1e-9 {
            Some((lim, -1.0))
        } else {
            None
        }
    }
    /// (v0.8.113) A junction of two penetrable walls lit from `p` between them (inside the
    /// interior sector): the angle (from face 0) of the field's shadow boundary through the
    /// vertex, in the exterior, where it passes through one wall on one side and the other wall
    /// on the other (`Wedge::d_tb`). None elsewhere (and for blocks, wall ends, metal walls).
    #[inline]
    pub fn tb_boundary(&self, p: V2) -> Option<f64> {
        if self.wedge.kind != WedgeKind::Junction || self.wedge.face0.opaque() || self.wedge.facen.opaque() {
            return None;
        }
        let lim = self.wedge.n * PI;
        let a = self.local_angle(p);
        let b = a - PI;
        (a > lim + 1e-9 && b > 1e-9 && b < lim - 1e-9).then_some(b)
    }
    /// The point lies strictly inside the exterior sector (0, nπ).
    #[inline]
    pub fn in_sector(&self, p: V2) -> Option<f64> {
        let a = self.local_angle(p);
        let lim = self.wedge.n * PI;
        if a > 1e-9 && a < lim - 1e-9 {
            Some(a)
        } else {
            None
        }
    }
}

/// Compiled scene for tracing.
#[derive(Clone, Debug, Default)]
pub struct Geometry {
    pub prims: Vec<Prim>,
    pub verts: Vec<Vertex>,
    pub regions: Vec<Region>,
    /// Bounding size (m) of everything, used for epsilons and the escape range.
    pub extent: f64,
    /// Self-intersection epsilon (m).
    pub eps: f64,
}

/// Ray hit on a primitive.
#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub prim: u32,
    /// distance along the (unit) ray
    pub t: f64,
    pub p: V2,
}

fn signed_area(poly: &[V2]) -> f64 {
    let n = poly.len();
    (0..n).map(|i| poly[i].cross(poly[(i + 1) % n])).sum::<f64>() * 0.5
}

/// Even–odd point-in-polygon.
pub fn point_in_poly(poly: &[V2], p: V2) -> bool {
    let n = poly.len();
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Distance of p from segment ab, and the segment parameter u of the foot.
fn seg_dist(a: V2, b: V2, p: V2) -> (f64, f64) {
    let d = b - a;
    let l2 = d.dot(d);
    let u = if l2 > 0.0 { ((p - a).dot(d) / l2).clamp(0.0, 1.0) } else { 0.0 };
    ((a + d * u - p).len(), u)
}

impl Geometry {
    pub fn build(scene: &Scene) -> Geometry {
        let mut g = Geometry { regions: scene.regions.clone(), ..Default::default() };
        // extent
        let mut lo = V2::new(f64::INFINITY, f64::INFINITY);
        let mut hi = V2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut grow = |p: V2| {
            lo = V2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = V2::new(hi.x.max(p.x), hi.y.max(p.y));
        };
        scene.walls.iter().for_each(|w| {
            grow(w.a);
            grow(w.b)
        });
        scene.blocks.iter().for_each(|b| b.poly.iter().for_each(|&p| grow(p)));
        scene.regions.iter().for_each(|r| r.poly.iter().for_each(|&p| grow(p)));
        scene.chains.iter().for_each(|c| c.pts.iter().for_each(|&p| grow(p)));
        g.extent = if lo.x.is_finite() { (hi - lo).len().max(1.0) } else { 1.0 };
        g.eps = 1e-9 * g.extent.max(1.0);
        let tol = 1e-6;

        // walls
        for (i, w) in scene.walls.iter().enumerate() {
            let d = w.b - w.a;
            let len = d.len();
            if len < tol {
                continue;
            }
            let dir = d * (1.0 / len);
            g.prims.push(Prim {
                a: w.a,
                b: w.b,
                dir,
                len,
                nrm: dir.perp(),
                surf: Surface::Slab { mat: w.mat, t: w.t.max(0.0) },
                src: PrimSrc::Wall(i as u32),
                one_sided: false,
                chain: NO_CHAIN,
            });
        }
        let n_wall_prims = g.prims.len();
        // blocks: CCW, outward normal = right of a→b
        let mut block_polys: Vec<Vec<V2>> = Vec::new();
        for (bi, b) in scene.blocks.iter().enumerate() {
            if b.poly.len() < 3 {
                block_polys.push(Vec::new());
                continue;
            }
            let mut poly = b.poly.clone();
            if signed_area(&poly) < 0.0 {
                poly.reverse();
            }
            let n = poly.len();
            for e in 0..n {
                let (a, c) = (poly[e], poly[(e + 1) % n]);
                let d = c - a;
                let len = d.len();
                if len < tol {
                    continue;
                }
                let dir = d * (1.0 / len);
                g.prims.push(Prim {
                    a,
                    b: c,
                    dir,
                    len,
                    nrm: -dir.perp(),
                    surf: Surface::HalfSpace { mat: b.mat },
                    src: PrimSrc::Block(bi as u32, e as u32),
                    one_sided: true,
                    chain: NO_CHAIN,
                });
            }
            block_polys.push(poly);
        }
        let n_block_end = g.prims.len();
        // facet chains (P5b): thin two-sided slabs as walls, after the blocks (so the primitive
        // ids of a scene without chains are unchanged)
        for (ci, c) in scene.chains.iter().enumerate() {
            for (fi, w) in c.pts.windows(2).enumerate() {
                let d = w[1] - w[0];
                let len = d.len();
                if len < tol {
                    continue;
                }
                let dir = d * (1.0 / len);
                g.prims.push(Prim {
                    a: w[0],
                    b: w[1],
                    dir,
                    len,
                    nrm: dir.perp(),
                    surf: Surface::Slab { mat: c.mat, t: c.t.max(0.0) },
                    src: PrimSrc::Facet(ci as u32, fi as u32),
                    one_sided: false,
                    chain: ci as u32,
                });
            }
        }
        // the thin (two-sided) primitives whose ends can diffract: walls, then facets
        let thin: Vec<usize> = (0..n_wall_prims).chain(n_block_end..g.prims.len()).collect();

        // ---- diffracting vertices
        // wall endpoint clusters
        let mut clusters: Vec<(V2, Vec<(u32, f64)>)> = Vec::new(); // point, (prim, angle away)
        for &pi in &thin {
            let p = &g.prims[pi];
            for (pt, away) in [(p.a, p.dir), (p.b, -p.dir)] {
                match clusters.iter_mut().find(|c| (c.0 - pt).len() < tol) {
                    Some(c) => c.1.push((pi as u32, away.angle())),
                    None => clusters.push((pt, vec![(pi as u32, away.angle())])),
                }
            }
        }
        let touches_block = |pt: V2, g: &Geometry| -> bool {
            g.prims[n_wall_prims..n_block_end].iter().any(|q| seg_dist(q.a, q.b, pt).0 < tol)
        };
        for (pt, mut ws) in clusters {
            // an endpoint on another wall's interior is a T junction
            let on_interior = thin.iter().copied().any(|qi| {
                if ws.iter().any(|w| w.0 as usize == qi) {
                    return false;
                }
                let q = &g.prims[qi];
                let (d, u) = seg_dist(q.a, q.b, pt);
                d < tol && u > 1e-9 && u < 1.0 - 1e-9
            });
            if touches_block(pt, &g) {
                continue;
            }
            let degree = ws.len() + if on_interior { 2 } else { 0 };
            // (P5b) a joint inside one smooth chain does not diffract (owner I.11 a): the facets
            // approximate one smooth surface, whose field is their coherent physical-optics sum
            let ch = |w: u32| g.prims[w as usize].chain;
            if degree == 2 && ws.len() == 2 && ch(ws[0].0) != NO_CHAIN && ch(ws[0].0) == ch(ws[1].0) {
                continue;
            }
            if degree == 1 {
                let (w, ang) = ws[0];
                let s = g.prims[w as usize].surf;
                // a chain's free end is its rim: incident-shadow-boundary terms only
                let kind = if ch(w) != NO_CHAIN { WedgeKind::Rim } else { WedgeKind::WallEnd };
                g.verts.push(Vertex {
                    p: pt,
                    wedge: Wedge { n: 2.0, face0: s, facen: s, kind },
                    theta0: wrap_2pi(ang),
                    prims: vec![w],
                });
            } else if degree == 2 || (degree >= 3 && scene.t_junctions && !on_interior) {
                // the widest sector between consecutive walls, if wider than π
                ws.sort_by(|a, b| wrap_2pi(a.1).partial_cmp(&wrap_2pi(b.1)).unwrap());
                let m = ws.len();
                let mut best: Option<(usize, f64)> = None;
                for i in 0..m {
                    let gap = wrap_2pi(ws[(i + 1) % m].1 - ws[i].1);
                    let gap = if m == 1 { 2.0 * PI } else { gap };
                    if best.map_or(true, |b| gap > b.1) {
                        best = Some((i, gap));
                    }
                }
                let (i, gap) = best.unwrap();
                if gap > PI + 1e-6 {
                    let (w0, a0) = ws[i];
                    let (wn, _) = ws[(i + 1) % m];
                    g.verts.push(Vertex {
                        p: pt,
                        wedge: Wedge {
                            n: gap / PI,
                            face0: g.prims[w0 as usize].surf,
                            facen: g.prims[wn as usize].surf,
                            kind: WedgeKind::Junction,
                        },
                        theta0: wrap_2pi(a0),
                        prims: ws.iter().map(|w| w.0).collect(),
                    });
                }
            }
        }
        // block corners
        let mut prim_base = n_wall_prims;
        for (bi, poly) in block_polys.iter().enumerate() {
            let n = poly.len();
            if n < 3 {
                continue;
            }
            let my: Vec<u32> = (prim_base..g.prims.len())
                .filter(|&q| matches!(g.prims[q].src, PrimSrc::Block(b, _) if b as usize == bi))
                .map(|q| q as u32)
                .collect();
            prim_base += my.len();
            let mat = scene.blocks[bi].mat;
            for i in 0..n {
                let v = poly[i];
                let prev = poly[(i + n - 1) % n];
                let next = poly[(i + 1) % n];
                let a_prev = (prev - v).angle();
                let a_int = wrap_2pi(a_prev - (next - v).angle());
                let ext = 2.0 * PI - a_int;
                if ext <= PI + 1e-6 {
                    continue; // concave (seen from outside) or straight: not a diffracting wedge
                }
                if thin.iter().any(|&w| seg_dist(g.prims[w].a, g.prims[w].b, v).0 < tol) {
                    continue;
                }
                let touching: Vec<u32> = my.iter().copied().filter(|&q| {
                    let p = &g.prims[q as usize];
                    (p.a - v).len() < tol || (p.b - v).len() < tol
                }).collect();
                let s = Surface::HalfSpace { mat };
                g.verts.push(Vertex {
                    p: v,
                    wedge: Wedge { n: ext / PI, face0: s, facen: s, kind: WedgeKind::Block },
                    theta0: wrap_2pi(a_prev),
                    prims: touching,
                });
            }
        }
        g
    }

    /// (P5b) Every facet of the chain `prim` belongs to (ascending ids; empty for a wall or block
    /// face): a facet's own scattered field is radiated with the free-space Green's function
    /// (physical optics), so its first leg passes through its own chain.
    pub fn chain_of(&self, prim: u32) -> Vec<u32> {
        let c = self.prims[prim as usize].chain;
        if c == NO_CHAIN {
            return Vec::new();
        }
        (0..self.prims.len() as u32).filter(|&q| self.prims[q as usize].chain == c).collect()
    }

    /// Closest hit of the unit ray o + t·d, t ∈ (eps, t_max), skipping primitives in `skip`.
    pub fn cast(&self, o: V2, d: V2, t_max: f64, skip: &[u32]) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        let mut tb = t_max;
        for (i, p) in self.prims.iter().enumerate() {
            if skip.contains(&(i as u32)) {
                continue;
            }
            let e = p.b - p.a;
            let den = d.cross(e);
            if den.abs() < 1e-300 {
                continue;
            }
            let ao = p.a - o;
            let t = ao.cross(e) / den;
            if t <= self.eps || t >= tb {
                continue;
            }
            let u = ao.cross(d) / den;
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            tb = t;
            best = Some(Hit { prim: i as u32, t, p: o + d * t });
        }
        best
    }

    /// Every primitive crossed strictly inside the leg a→b (ends excluded by eps and `skip_a` /
    /// `skip_b`), as (prim, |cos θ|). Returns None if an opaque primitive is crossed.
    pub fn leg_crossings(&self, a: V2, b: V2, skip_a: &[u32], skip_b: &[u32], out: &mut Vec<(u32, f64)>) -> bool {
        self.leg_crossings_in(a, b, skip_a, skip_b, 0..self.prims.len() as u32, out)
    }

    /// `leg_crossings` over a subset of the primitives (ascending ids): the same test in the same
    /// order, so the same result whenever the subset holds every primitive the leg may cross (the
    /// GPU's candidates, P4).
    pub fn leg_crossings_in(&self, a: V2, b: V2, skip_a: &[u32], skip_b: &[u32], ids: impl IntoIterator<Item = u32>, out: &mut Vec<(u32, f64)>) -> bool {
        let d = b - a;
        let len = d.len();
        if len <= self.eps {
            return true;
        }
        let du = d * (1.0 / len);
        for iu in ids {
            let p = &self.prims[iu as usize];
            if skip_a.contains(&iu) || skip_b.contains(&iu) {
                continue;
            }
            let e = p.b - p.a;
            let den = du.cross(e);
            if den.abs() < 1e-300 {
                continue;
            }
            let ao = p.a - a;
            let t = ao.cross(e) / den;
            if t <= self.eps || t >= len - self.eps {
                continue;
            }
            let u = ao.cross(du) / den;
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            if p.surf.opaque() {
                return false;
            }
            out.push((iu, p.cos_inc(du)));
        }
        true
    }

    /// Total lossy-region attenuation (dB) along the segment a→b.
    pub fn lossy_db(&self, a: V2, b: V2) -> f64 {
        if self.regions.is_empty() {
            return 0.0;
        }
        let d = b - a;
        let len = d.len();
        if len <= 0.0 {
            return 0.0;
        }
        let mut db = 0.0;
        let mut ts: Vec<f64> = Vec::new();
        for r in &self.regions {
            if r.poly.len() < 3 || r.db_m == 0.0 {
                continue;
            }
            ts.clear();
            ts.push(0.0);
            ts.push(1.0);
            let n = r.poly.len();
            for i in 0..n {
                let (p, q) = (r.poly[i], r.poly[(i + 1) % n]);
                let e = q - p;
                let den = d.cross(e);
                if den.abs() < 1e-300 {
                    continue;
                }
                let t = (p - a).cross(e) / den;
                let u = (p - a).cross(d) / den;
                if t > 0.0 && t < 1.0 && (0.0..=1.0).contains(&u) {
                    ts.push(t);
                }
            }
            ts.sort_by(|x, y| x.partial_cmp(y).unwrap());
            let mut inside = 0.0;
            for w in ts.windows(2) {
                let m = a + d * (0.5 * (w[0] + w[1]));
                if point_in_poly(&r.poly, m) {
                    inside += w[1] - w[0];
                }
            }
            db += r.db_m * inside * len;
        }
        db
    }
}
