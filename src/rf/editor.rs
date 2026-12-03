//! (P6) The RF field's scene editor: the model behind the module face (design E1, owner I.8:
//! everything is edited on the face). Tools act on the scene JSON (`scene_json::SceneJ`), so
//! what the face does is unit-tested here without egui: placing, drawing, moving, rotating and
//! deleting objects, snapping, hit testing, measuring, undo / redo, examples and presets.
//!
//! Coordinates are world metres (x east, y north), angles degrees CCW from +x, as in the scene.
//! The face converts the pointer to world coordinates and calls `press` / `drag` / `release` /
//! `click` / `double_click` / `key`; it writes `data` back to the node whenever `dirty` is set.
//!
//! Reflectors (owner I.11) are placed as their generator's parameters (`ChainJ`: shape, vertex
//! `pos`, axis `az`, aperture, focal length / radius, facets, material); the facets come from
//! `shapes` (this file only asks it for points to draw and hit-test).

use super::physics::C0;
use super::scene_json::{examples, AntJ, BlockJ, ChainJ, Data, PresetJ, RegionJ, SceneJ, WallJ};
use serde_json::Map;

pub type P = [f64; 2];

/// Defaults of new objects (realistic, mild): a concrete wall 0.2 m, a building's outer walls
/// 0.25 m concrete, vegetation 0.05 dB/m (ITU-R P.833 woodland at VHF: 0.02–0.1 dB/m), a dipole
/// TX of 20 dBm (the scene's default: 100 mW), a dipole probe, a 20 m metal dish with f/D 0.4.
pub const WALL_MAT: &str = "concrete";
pub const WALL_T: f64 = 0.2;
pub const BUILDING_T: f64 = 0.25;
pub const BLOCK_MAT: &str = "concrete";
pub const REGION_DB_M: f64 = 0.05;
pub const DISH_APERTURE: f64 = 20.0;
pub const DISH_FOCAL: f64 = 8.0;
pub const ARC_RADIUS: f64 = 20.0;
/// World size limits (owner I.3: at least 100 m across, up to 2 km).
pub const WORLD_MIN: f64 = 100.0;
pub const WORLD_MAX: f64 = 2000.0;
/// Undo steps kept.
pub const HIST_CAP: usize = 200;
/// Edits of one field within this time are one undo step (s).
pub const COALESCE_S: f64 = 1.0;

/// Antenna types the scene knows (`AntJ::antenna`).
pub const ANT_TYPES: &[&str] = &["isotropic", "dipole", "yagi", "lpda", "corner", "array", "horn", "custom"];
/// TX feeds: "v1"–"v4", "a1"–"a4", "b1"–"b4" and their labels.
pub const FEEDS: [(&str, &str); 12] = [
    ("v1", "Video 1"),
    ("v2", "Video 2"),
    ("v3", "Video 3"),
    ("v4", "Video 4"),
    ("a1", "Audio 1"),
    ("a2", "Audio 2"),
    ("a3", "Audio 3"),
    ("a4", "Audio 4"),
    ("b1", "Band in 1"),
    ("b2", "Band in 2"),
    ("b3", "Band in 3"),
    ("b4", "Band in 4"),
];

#[inline]
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
#[inline]
fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1]]
}
#[inline]
fn len(a: P) -> f64 {
    a[0].hypot(a[1])
}
#[inline]
pub fn dist(a: P, b: P) -> f64 {
    len(sub(a, b))
}
/// Distance from p to the segment ab.
pub fn dist_seg(p: P, a: P, b: P) -> f64 {
    let ab = sub(b, a);
    let l2 = ab[0] * ab[0] + ab[1] * ab[1];
    let t = if l2 > 0.0 { (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / l2).clamp(0.0, 1.0) } else { 0.0 };
    dist(p, [a[0] + t * ab[0], a[1] + t * ab[1]])
}
/// Even-odd point in polygon.
pub fn inside(p: P, poly: &[P]) -> bool {
    let n = poly.len();
    let mut c = false;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + n - 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
            c = !c;
        }
    }
    c
}
/// Direction of an azimuth (degrees CCW from +x).
pub fn dir(az_deg: f64) -> P {
    let a = az_deg.to_radians();
    [a.cos(), a.sin()]
}
/// Azimuth (degrees, (−180, 180]) from a to b.
pub fn az_of(a: P, b: P) -> f64 {
    (b[1] - a[1]).atan2(b[0] - a[0]).to_degrees()
}
/// Round an angle to 15° steps.
pub fn round15(az: f64) -> f64 {
    (az / 15.0).round() * 15.0
}
/// p moved onto the nearest 15° direction from a (same distance): Shift while drawing.
pub fn step15(a: P, p: P) -> P {
    let r = dist(a, p);
    add(a, scale(dir(round15(az_of(a, p))), r))
}
#[inline]
fn scale(a: P, s: f64) -> P {
    [a[0] * s, a[1] * s]
}
/// A "nice" grid step (1, 2 or 5 × 10^k m) of at least `min_m` metres.
pub fn nice_step(min_m: f64) -> f64 {
    let m = min_m.max(1e-3);
    let e = 10f64.powf(m.log10().floor());
    for k in [1.0, 2.0, 5.0, 10.0] {
        if k * e >= m {
            return k * e;
        }
    }
    10.0 * e
}

/// Ear-clipping triangulation of a simple polygon (either orientation): index triples. The face
/// fills blocks and regions with it (concave ones too; egui only fills convex polygons).
pub fn triangulate(poly: &[P]) -> Vec<[usize; 3]> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    let area: f64 = (0..n).map(|i| poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1]).sum::<f64>() * 0.5;
    let ccw = area >= 0.0;
    let mut idx: Vec<usize> = (0..n).collect();
    let mut out = Vec::new();
    let cross = |a: P, b: P, c: P| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let mut guard = 0;
    while idx.len() > 3 && guard < 4 * n * n {
        guard += 1;
        let m = idx.len();
        let mut cut = None;
        for k in 0..m {
            let (i0, i1, i2) = (idx[(k + m - 1) % m], idx[k], idx[(k + 1) % m]);
            let (a, b, c) = (poly[i0], poly[i1], poly[i2]);
            let cr = cross(a, b, c);
            if (cr > 0.0) != ccw || cr == 0.0 {
                continue;
            }
            // no other vertex inside the ear
            let empty = idx.iter().all(|&j| {
                if j == i0 || j == i1 || j == i2 {
                    return true;
                }
                let q = poly[j];
                let (d1, d2, d3) = (cross(a, b, q), cross(b, c, q), cross(c, a, q));
                let neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
                let pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
                neg && pos
            });
            if empty {
                cut = Some(k);
                break;
            }
        }
        match cut {
            Some(k) => {
                let m = idx.len();
                out.push([idx[(k + m - 1) % m], idx[k], idx[(k + 1) % m]]);
                idx.remove(k);
            }
            // degenerate (self-intersecting / collinear): fan the rest
            None => break,
        }
    }
    for k in 1..idx.len().saturating_sub(1) {
        out.push([idx[0], idx[k], idx[k + 1]]);
    }
    out
}

// ------------------------------------------------------------------------------------------------
// objects, selection, hit testing

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    Wall,
    Block,
    Region,
    Ant,
    Chain,
}

/// A selected object: its kind and index in the scene's list.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Sel {
    pub kind: Kind,
    pub i: usize,
}

/// What part of an object the pointer holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Handle {
    /// the whole object (move)
    Body,
    /// a wall end (0 / 1), a polygon vertex, a polyline reflector's point; an antenna's or a
    /// shaped reflector's position is Vertex(0)
    Vertex(usize),
    /// the azimuth / axis handle (antennas, reflectors)
    Az,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hit {
    pub sel: Sel,
    pub handle: Handle,
}

/// Directional antenna types (an azimuth handle is drawn for them).
pub fn directional(kind: &str) -> bool {
    !matches!(kind, "isotropic" | "probe" | "dipole" | "whip")
}

/// Number of objects of a kind.
pub fn count(sc: &SceneJ, k: Kind) -> usize {
    match k {
        Kind::Wall => sc.walls.len(),
        Kind::Block => sc.blocks.len(),
        Kind::Region => sc.regions.len(),
        Kind::Ant => sc.ants.len(),
        Kind::Chain => sc.chains.len(),
    }
}

pub fn valid(sc: &SceneJ, s: Sel) -> bool {
    s.i < count(sc, s.kind)
}

/// The largest id in the scene + 1 (ids are unique across every kind for new objects; the
/// face matches its overlays to antennas by id).
pub fn next_id(sc: &SceneJ) -> u32 {
    let m = sc.walls.iter().map(|w| w.id).chain(sc.blocks.iter().map(|b| b.id)).chain(sc.regions.iter().map(|r| r.id)).chain(sc.ants.iter().map(|a| a.id)).chain(sc.chains.iter().map(|c| c.id)).max().unwrap_or(0);
    m + 1
}

/// The first probe jack (1–4) no probe uses (1 when all are taken).
pub fn free_jack(sc: &SceneJ) -> u32 {
    (1..=4).find(|o| !sc.ants.iter().any(|a| !a.is_tx() && a.out == *o)).unwrap_or(1)
}

/// The points that define an object (wall ends, polygon, antenna position, a reflector's vertex
/// or a polyline reflector's points).
pub fn vertices(sc: &SceneJ, s: Sel) -> Vec<P> {
    if !valid(sc, s) {
        return Vec::new();
    }
    match s.kind {
        Kind::Wall => vec![sc.walls[s.i].a, sc.walls[s.i].b],
        Kind::Block => sc.blocks[s.i].poly.clone(),
        Kind::Region => sc.regions[s.i].poly.clone(),
        Kind::Ant => vec![sc.ants[s.i].pos],
        Kind::Chain => {
            let c = &sc.chains[s.i];
            if is_poly(c) {
                c.pts.clone()
            } else {
                vec![c.pos]
            }
        }
    }
}

fn is_poly(c: &ChainJ) -> bool {
    matches!(c.shape.as_str(), "poly" | "polyline")
}

pub fn set_vertex(sc: &mut SceneJ, s: Sel, vi: usize, p: P) {
    if !valid(sc, s) {
        return;
    }
    match s.kind {
        Kind::Wall => {
            let w = &mut sc.walls[s.i];
            if vi == 0 {
                w.a = p
            } else {
                w.b = p
            }
        }
        Kind::Block => {
            if let Some(q) = sc.blocks[s.i].poly.get_mut(vi) {
                *q = p
            }
        }
        Kind::Region => {
            if let Some(q) = sc.regions[s.i].poly.get_mut(vi) {
                *q = p
            }
        }
        Kind::Ant => sc.ants[s.i].pos = p,
        Kind::Chain => {
            let c = &mut sc.chains[s.i];
            if is_poly(c) {
                if let Some(q) = c.pts.get_mut(vi) {
                    *q = p
                }
            } else {
                c.pos = p
            }
        }
    }
}

/// Move a whole object by d.
pub fn translate(sc: &mut SceneJ, s: Sel, d: P) {
    if !valid(sc, s) {
        return;
    }
    let mv = |q: &mut P| *q = add(*q, d);
    match s.kind {
        Kind::Wall => {
            mv(&mut sc.walls[s.i].a);
            mv(&mut sc.walls[s.i].b);
        }
        Kind::Block => sc.blocks[s.i].poly.iter_mut().for_each(mv),
        Kind::Region => sc.regions[s.i].poly.iter_mut().for_each(mv),
        Kind::Ant => mv(&mut sc.ants[s.i].pos),
        Kind::Chain => {
            let c = &mut sc.chains[s.i];
            mv(&mut c.pos);
            c.pts.iter_mut().for_each(mv);
        }
    }
}

/// Azimuth of an antenna / a reflector's axis (degrees).
pub fn az(sc: &SceneJ, s: Sel) -> Option<f64> {
    if !valid(sc, s) {
        return None;
    }
    match s.kind {
        Kind::Ant => Some(sc.ants[s.i].az),
        Kind::Chain if !is_poly(&sc.chains[s.i]) => Some(sc.chains[s.i].az),
        _ => None,
    }
}

pub fn set_az(sc: &mut SceneJ, s: Sel, a: f64) {
    if !valid(sc, s) {
        return;
    }
    // stored in (−180, 180]
    let a = (a + 180.0).rem_euclid(360.0) - 180.0;
    let a = if a == -180.0 { 180.0 } else { a };
    match s.kind {
        Kind::Ant => sc.ants[s.i].az = a,
        Kind::Chain => sc.chains[s.i].az = a,
        _ => {}
    }
}

/// Where the azimuth handle of an antenna / reflector is (len_m from its position).
pub fn az_handle(sc: &SceneJ, s: Sel, len_m: f64) -> Option<P> {
    let a = az(sc, s)?;
    let o = vertices(sc, s)[0];
    Some(add(o, scale(dir(a), len_m)))
}

/// The world points of a reflector as the tracer will make them (`f_top`: the band's top).
pub fn chain_pts(c: &ChainJ, f_top: f64) -> Vec<P> {
    c.points(f_top, &mut Vec::new()).iter().map(|q| [q.x, q.y]).collect()
}

/// A handle of the selected object under p (vertices, the azimuth handle).
pub fn pick_handle(sc: &SceneJ, s: Sel, p: P, tol: f64, az_len: f64) -> Option<Handle> {
    if !valid(sc, s) {
        return None;
    }
    let show_az = match s.kind {
        Kind::Ant => directional(&sc.ants[s.i].kind),
        Kind::Chain => !is_poly(&sc.chains[s.i]),
        _ => false,
    };
    if show_az {
        if let Some(h) = az_handle(sc, s, az_len) {
            if dist(h, p) <= tol {
                return Some(Handle::Az);
            }
        }
    }
    let vs = vertices(sc, s);
    let best = vs.iter().enumerate().map(|(i, &v)| (i, dist(v, p))).filter(|x| x.1 <= tol).min_by(|a, b| a.1.total_cmp(&b.1));
    best.map(|(i, _)| Handle::Vertex(i))
}

/// The object under p (world m, tolerance `tol` m): the selected object's handles first, then
/// antennas, reflectors, wall ends, walls, polygon vertices, blocks, lossy regions.
pub fn pick(sc: &SceneJ, p: P, tol: f64, f_top: f64, sel: Option<Sel>, az_len: f64) -> Option<Hit> {
    if let Some(s) = sel {
        if let Some(h) = pick_handle(sc, s, p, tol, az_len) {
            return Some(Hit { sel: s, handle: h });
        }
    }
    let nearest = |it: &mut dyn Iterator<Item = (usize, f64)>| it.filter(|x| x.1 <= tol).min_by(|a, b| a.1.total_cmp(&b.1)).map(|x| x.0);
    if let Some(i) = nearest(&mut sc.ants.iter().map(|a| dist(a.pos, p)).enumerate()) {
        return Some(Hit { sel: Sel { kind: Kind::Ant, i }, handle: Handle::Body });
    }
    for (i, c) in sc.chains.iter().enumerate() {
        if !is_poly(c) && dist(c.pos, p) <= tol {
            return Some(Hit { sel: Sel { kind: Kind::Chain, i }, handle: Handle::Body });
        }
    }
    let chain_d = |c: &ChainJ| {
        let q = chain_pts(c, f_top);
        q.windows(2).map(|w| dist_seg(p, w[0], w[1])).fold(f64::INFINITY, f64::min)
    };
    if let Some(i) = nearest(&mut sc.chains.iter().map(chain_d).enumerate()) {
        return Some(Hit { sel: Sel { kind: Kind::Chain, i }, handle: Handle::Body });
    }
    // wall ends: the nearest end within tol
    let mut best: Option<(usize, usize, f64)> = None;
    for (i, w) in sc.walls.iter().enumerate() {
        for (k, e) in [w.a, w.b].into_iter().enumerate() {
            let d = dist(e, p);
            if d <= tol && best.is_none_or(|b| d < b.2) {
                best = Some((i, k, d));
            }
        }
    }
    if let Some((i, k, _)) = best {
        return Some(Hit { sel: Sel { kind: Kind::Wall, i }, handle: Handle::Vertex(k) });
    }
    if let Some(i) = nearest(&mut sc.walls.iter().map(|w| dist_seg(p, w.a, w.b) - 0.5 * w.t).enumerate()) {
        return Some(Hit { sel: Sel { kind: Kind::Wall, i }, handle: Handle::Body });
    }
    for (kind, polys) in [(Kind::Block, sc.blocks.iter().map(|b| &b.poly).collect::<Vec<_>>()), (Kind::Region, sc.regions.iter().map(|r| &r.poly).collect())] {
        let mut best: Option<(usize, usize, f64)> = None;
        for (i, poly) in polys.iter().enumerate() {
            for (k, &v) in poly.iter().enumerate() {
                let d = dist(v, p);
                if d <= tol && best.is_none_or(|b| d < b.2) {
                    best = Some((i, k, d));
                }
            }
        }
        if let Some((i, k, _)) = best {
            return Some(Hit { sel: Sel { kind, i }, handle: Handle::Vertex(k) });
        }
        // the edge or the inside (the smallest polygon that contains p: a building in a park)
        let mut cand: Vec<(usize, f64)> = Vec::new();
        for (i, poly) in polys.iter().enumerate() {
            let n = poly.len();
            let edge = (0..n).map(|k| dist_seg(p, poly[k], poly[(k + 1) % n])).fold(f64::INFINITY, f64::min);
            if edge <= tol || (n >= 3 && inside(p, poly)) {
                let area = (0..n).map(|k| poly[k][0] * poly[(k + 1) % n][1] - poly[(k + 1) % n][0] * poly[k][1]).sum::<f64>().abs();
                cand.push((i, area));
            }
        }
        if let Some((i, _)) = cand.into_iter().min_by(|a, b| a.1.total_cmp(&b.1)) {
            return Some(Hit { sel: Sel { kind, i }, handle: Handle::Body });
        }
    }
    None
}

/// Snap (Ctrl): the nearest vertex of the scene within tol (not of `skip`), else the grid.
/// Returns the point and whether it is a vertex.
pub fn snap(sc: &SceneJ, p: P, tol: f64, grid: f64, skip: Option<Sel>) -> (P, bool) {
    let mut best: Option<(P, f64)> = None;
    let mut cand = |q: P, s: Sel| {
        if Some(s) == skip {
            return;
        }
        let d = dist(q, p);
        if d <= tol && best.is_none_or(|b| d < b.1) {
            best = Some((q, d));
        }
    };
    for (i, w) in sc.walls.iter().enumerate() {
        let s = Sel { kind: Kind::Wall, i };
        cand(w.a, s);
        cand(w.b, s);
    }
    for (i, b) in sc.blocks.iter().enumerate() {
        b.poly.iter().for_each(|&q| cand(q, Sel { kind: Kind::Block, i }));
    }
    for (i, r) in sc.regions.iter().enumerate() {
        r.poly.iter().for_each(|&q| cand(q, Sel { kind: Kind::Region, i }));
    }
    for (i, a) in sc.ants.iter().enumerate() {
        cand(a.pos, Sel { kind: Kind::Ant, i });
    }
    for (i, c) in sc.chains.iter().enumerate() {
        let s = Sel { kind: Kind::Chain, i };
        cand(c.pos, s);
        c.pts.iter().for_each(|&q| cand(q, s));
    }
    if let Some((q, _)) = best {
        return (q, true);
    }
    if grid > 0.0 {
        return ([(p[0] / grid).round() * grid, (p[1] / grid).round() * grid], false);
    }
    (p, false)
}

// ------------------------------------------------------------------------------------------------
// adding / deleting

/// A wall polyline (closed: back to its first point). Returns the new walls' indices.
pub fn add_walls(sc: &mut SceneJ, pts: &[P], closed: bool, mat: &str, t: f64) -> Vec<usize> {
    let mut pts: Vec<P> = pts.to_vec();
    pts.dedup_by(|a, b| dist(*a, *b) < 1e-9);
    if closed && pts.len() >= 3 && dist(pts[0], *pts.last().unwrap()) < 1e-9 {
        pts.pop();
    }
    let mut out = Vec::new();
    let n = pts.len();
    if n < 2 {
        return out;
    }
    let segs = if closed && n >= 3 { n } else { n - 1 };
    for k in 0..segs {
        let id = next_id(sc);
        out.push(sc.walls.len());
        sc.walls.push(WallJ { id, a: pts[k], b: pts[(k + 1) % n], mat: mat.into(), t, extra: Map::new() });
    }
    out
}

/// A building: the rectangle with opposite corners a, b as a closed loop of four walls (corners
/// shared exactly: L-junctions, design B4). Nothing for a degenerate rectangle.
pub fn add_building(sc: &mut SceneJ, a: P, b: P, mat: &str, t: f64) -> Vec<usize> {
    let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
    let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
    if x1 - x0 < 1e-6 || y1 - y0 < 1e-6 {
        return Vec::new();
    }
    add_walls(sc, &[[x0, y0], [x1, y0], [x1, y1], [x0, y1]], true, mat, t)
}

/// A solid block or a lossy region (≥ 3 points).
pub fn add_poly(sc: &mut SceneJ, kind: Kind, poly: &[P]) -> Option<usize> {
    let mut poly: Vec<P> = poly.to_vec();
    poly.dedup_by(|a, b| dist(*a, *b) < 1e-9);
    if poly.len() >= 3 && dist(poly[0], *poly.last().unwrap()) < 1e-9 {
        poly.pop();
    }
    if poly.len() < 3 {
        return None;
    }
    let id = next_id(sc);
    match kind {
        Kind::Block => {
            sc.blocks.push(BlockJ { id, poly, mat: BLOCK_MAT.into(), extra: Map::new() });
            Some(sc.blocks.len() - 1)
        }
        Kind::Region => {
            sc.regions.push(RegionJ { id, poly, db_m: REGION_DB_M, extra: Map::new() });
            Some(sc.regions.len() - 1)
        }
        _ => None,
    }
}

/// A TX (dipole on Video 1, 20 dBm) or a probe (dipole on the first free jack) at pos.
pub fn add_antenna(sc: &mut SceneJ, tx: bool, pos: P, az_deg: f64) -> usize {
    let id = next_id(sc);
    let a = if tx {
        AntJ { id, role: "tx".into(), kind: "dipole".into(), pos, az: az_deg, feed: "v1".into(), ..Default::default() }
    } else {
        AntJ { id, role: "rx".into(), kind: "dipole".into(), pos, az: az_deg, out: free_jack(sc), ..Default::default() }
    };
    sc.ants.push(a);
    sc.ants.len() - 1
}

/// A reflector (owner I.11): "parabola" (20 m, focal length 8 m) or "arc" (20 m, radius 20 m),
/// vertex at pos, concave side towards az, metal, facets from the λ/16 rule.
pub fn add_reflector(sc: &mut SceneJ, shape: &str, pos: P, az_deg: f64) -> usize {
    let id = next_id(sc);
    let mut c = ChainJ { id, shape: shape.into(), pos, az: az_deg, aperture: DISH_APERTURE, ..Default::default() };
    if shape == "arc" {
        c.radius = ARC_RADIUS;
    } else {
        c.focal = DISH_FOCAL;
    }
    sc.chains.push(c);
    sc.chains.len() - 1
}

pub fn delete(sc: &mut SceneJ, s: Sel) -> bool {
    if !valid(sc, s) {
        return false;
    }
    match s.kind {
        Kind::Wall => {
            sc.walls.remove(s.i);
        }
        Kind::Block => {
            sc.blocks.remove(s.i);
        }
        Kind::Region => {
            sc.regions.remove(s.i);
        }
        Kind::Ant => {
            sc.ants.remove(s.i);
        }
        Kind::Chain => {
            sc.chains.remove(s.i);
        }
    }
    true
}

/// Wall ends at the same place as `p` (within 1 mm) other than (wall i, end k): a building's
/// corners move together.
fn joined_ends(sc: &SceneJ, p: P, i: usize, k: usize) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    for (j, w) in sc.walls.iter().enumerate() {
        for (e, q) in [w.a, w.b].into_iter().enumerate() {
            if (j, e) != (i, k) && dist(q, p) < 1e-3 {
                out.push((j, e));
            }
        }
    }
    out
}

// ------------------------------------------------------------------------------------------------
// measure

/// A measured polyline: its length, the delay a wave takes along it, its length in wavelengths
/// at `f_hz`; with ≥ 3 points also the excess over the straight line first → last (a reflected
/// path's difference: delay of the ghost, phase in λ).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measure {
    pub len: f64,
    pub ns: f64,
    pub lam: f64,
    pub direct: f64,
    pub excess: f64,
    pub excess_ns: f64,
    pub excess_lam: f64,
}

pub fn measure(pts: &[P], f_hz: f64) -> Option<Measure> {
    if pts.len() < 2 {
        return None;
    }
    let l: f64 = pts.windows(2).map(|w| dist(w[0], w[1])).sum();
    let direct = dist(pts[0], *pts.last().unwrap());
    let lam = C0 / f_hz.max(1.0);
    let ex = l - direct;
    Some(Measure { len: l, ns: l / C0 * 1e9, lam: l / lam, direct, excess: ex, excess_ns: ex / C0 * 1e9, excess_lam: ex / lam })
}

// ------------------------------------------------------------------------------------------------
// undo / redo

/// Scene snapshots before each edit (the scene only: presets and the module's settings are not
/// undone). Edits of one field in quick succession (a number dragged) are one step.
#[derive(Clone, Debug, Default)]
pub struct History {
    undo: Vec<SceneJ>,
    redo: Vec<SceneJ>,
    last: Option<(u64, f64)>,
}

impl History {
    pub fn push(&mut self, before: &SceneJ) {
        self.undo.push(before.clone());
        if self.undo.len() > HIST_CAP {
            self.undo.remove(0);
        }
        self.redo.clear();
        self.last = None;
    }
    /// One step per field `key` while it is edited within `COALESCE_S` of its last change.
    pub fn push_coalesce(&mut self, key: u64, before: &SceneJ, now: f64) {
        if let Some((k, t)) = self.last {
            if k == key && now - t < COALESCE_S {
                self.last = Some((key, now));
                return;
            }
        }
        self.push(before);
        self.last = Some((key, now));
    }
    pub fn undo(&mut self, cur: &mut SceneJ) -> bool {
        let Some(s) = self.undo.pop() else { return false };
        self.redo.push(std::mem::replace(cur, s));
        self.last = None;
        true
    }
    pub fn redo(&mut self, cur: &mut SceneJ) -> bool {
        let Some(s) = self.redo.pop() else { return false };
        self.undo.push(std::mem::replace(cur, s));
        self.last = None;
        true
    }
    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }
    pub fn len(&self) -> (usize, usize) {
        (self.undo.len(), self.redo.len())
    }
}

// ------------------------------------------------------------------------------------------------
// tools and the editor state machine

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Tool {
    Select,
    Wall,
    Building,
    Block,
    Region,
    Tx,
    Probe,
    Parabola,
    Arc,
    Measure,
    Delete,
}

impl Tool {
    pub const ALL: [Tool; 11] = [Tool::Select, Tool::Wall, Tool::Building, Tool::Block, Tool::Region, Tool::Tx, Tool::Probe, Tool::Parabola, Tool::Arc, Tool::Measure, Tool::Delete];
    pub fn name(self) -> &'static str {
        match self {
            Tool::Select => "Select / move",
            Tool::Wall => "Wall",
            Tool::Building => "Building",
            Tool::Block => "Block",
            Tool::Region => "Lossy region",
            Tool::Tx => "TX antenna",
            Tool::Probe => "Probe (RX antenna)",
            Tool::Parabola => "Parabolic reflector",
            Tool::Arc => "Circular-arc reflector",
            Tool::Measure => "Measure",
            Tool::Delete => "Delete",
        }
    }
    /// Keyboard shortcut (pointer over the face).
    pub fn key(self) -> char {
        match self {
            Tool::Select => 'S',
            Tool::Wall => 'W',
            Tool::Building => 'B',
            Tool::Block => 'K',
            Tool::Region => 'L',
            Tool::Tx => 'T',
            Tool::Probe => 'P',
            Tool::Parabola => 'D',
            Tool::Arc => 'A',
            Tool::Measure => 'M',
            Tool::Delete => 'X',
        }
    }
    /// What the tool does (the face's hint line and tooltip).
    pub fn hint(self) -> &'static str {
        match self {
            Tool::Select => "click: select · drag: move (Shift fine 1/10, Ctrl snap to vertices / grid) · drag a handle: vertex / azimuth (Ctrl: 15°) · Del: delete",
            Tool::Wall => "click: points of a wall polyline · Shift: 15° steps · Ctrl: snap · double-click / Enter / right-click: finish · click the first point: closed · Backspace: last point · Esc: cancel",
            Tool::Building => "drag (or click two corners): a rectangle of four walls · Shift: square · Ctrl: snap",
            Tool::Block => "click: corners of a solid block · double-click / Enter / first point: close · Ctrl: snap · Shift: 15°",
            Tool::Region => "click: corners of a lossy region (vegetation) · double-click / Enter / first point: close",
            Tool::Tx => "click: place a TX antenna · drag: place and aim (azimuth; Shift / Ctrl: 15° steps)",
            Tool::Probe => "click: place a probe (RX antenna) · drag: place and aim",
            Tool::Parabola => "click: place a parabolic dish (vertex here) · drag: its axis · then: handles for position / rotation, fields for the rest",
            Tool::Arc => "click: place a circular-arc reflector · drag: its axis",
            Tool::Measure => "click: points · distance, delay, length in λ at the heatmap frequency; 3+ points: the excess over the straight line (a ghost's delay) · Esc: clear",
            Tool::Delete => "click an object: delete it",
        }
    }
    pub fn from_key(c: char) -> Option<Tool> {
        Tool::ALL.iter().copied().find(|t| t.key() == c.to_ascii_uppercase())
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mods {
    pub shift: bool,
    pub ctrl: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    Enter,
    Escape,
    Backspace,
    Delete,
    Undo,
    Redo,
}

#[derive(Clone, Debug)]
enum DragKind {
    /// moving an object / one of its vertices (from the scene as it was at the press)
    Move(Hit),
    /// aiming an antenna / reflector just placed (or its handle)
    Aim(Sel),
    /// a building's rectangle
    Rect,
    /// drawing tools: a segment from the press point to the release point
    Segment,
}

#[derive(Clone, Debug)]
struct Drag {
    kind: DragKind,
    orig: SceneJ,
    from: P,
    /// the pointer's movement so far (Shift: 1/10)
    acc: P,
    last: P,
    pushed: bool,
}

/// The editor: the node's data, the tool, the selection, the drawing in progress, undo.
#[derive(Clone, Debug)]
pub struct Editor {
    pub data: Data,
    pub tool: Tool,
    pub sel: Option<Sel>,
    pub hist: History,
    /// points of a wall / block / region being drawn (world m)
    pub draft: Vec<P>,
    /// the measure polyline (kept after it is finished, until the next one)
    pub meas: Vec<P>,
    pub meas_done: bool,
    /// a building's first corner (click-click)
    pub corner: Option<P>,
    drag: Option<Drag>,
    /// hit tolerance and the azimuth handle's length (m; the face sets them from its zoom)
    pub tol: f64,
    pub az_len: f64,
    /// snapping grid (m)
    pub grid: f64,
    /// the band's top (Hz): reflectors' facets as the tracer makes them
    pub f_top: f64,
    /// the scene changed: the face writes `data` to the node
    pub dirty: bool,
    /// the last snap landed on a vertex (the face marks it)
    pub snapped: Option<P>,
}

impl Editor {
    pub fn new(data: Data) -> Editor {
        Editor { data, tool: Tool::Select, sel: None, hist: History::default(), draft: Vec::new(), meas: Vec::new(), meas_done: false, corner: None, drag: None, tol: 1.0, az_len: 8.0, grid: 1.0, f_top: super::scene_json::DEFAULT_F_TOP, dirty: false, snapped: None }
    }
    pub fn scene(&self) -> &SceneJ {
        &self.data.scene
    }
    /// Replace the data (the node's data changed elsewhere: inspector, preset load); undo stays.
    pub fn reload(&mut self, data: Data) {
        self.data = data;
        self.drag = None;
        self.draft.clear();
        self.corner = None;
        if self.sel.is_some_and(|s| !valid(&self.data.scene, s)) {
            self.sel = None;
        }
    }
    /// A drag of the editor's is in progress (else a primary drag on the map pans it).
    pub fn has_drag(&self) -> bool {
        self.drag.is_some()
    }
    /// A drag is editing the scene now (the face marks the data: reduced quality, design C7).
    pub fn dragging(&self) -> bool {
        self.drag.as_ref().is_some_and(|d| d.pushed && !matches!(d.kind, DragKind::Segment | DragKind::Rect))
    }
    pub fn set_tool(&mut self, t: Tool) {
        if t != self.tool {
            self.draft.clear();
            self.corner = None;
            self.drag = None;
            if t == Tool::Measure {
                self.meas.clear();
                self.meas_done = false;
            }
        }
        self.tool = t;
    }
    fn commit_before(&mut self, before: &SceneJ) {
        self.hist.push(before);
        self.dirty = true;
    }
    /// A property edit made by the face (fields): one undo step per field while it changes.
    pub fn edited(&mut self, key: u64, before: &SceneJ, now: f64) {
        if *before != self.data.scene {
            self.hist.push_coalesce(key, before, now);
            self.dirty = true;
        }
    }
    /// Where a drawing tool's next point goes for the pointer at p.
    pub fn place(&mut self, p: P, m: Mods) -> P {
        self.snapped = None;
        let mut q = p;
        if m.ctrl {
            let (s, v) = snap(&self.data.scene, p, self.tol, self.grid, None);
            q = s;
            if v {
                self.snapped = Some(s);
            }
        }
        let last = match self.tool {
            Tool::Measure if !self.meas_done => self.meas.last().copied(),
            Tool::Building => self.corner,
            _ => self.draft.last().copied(),
        };
        if m.shift {
            if let Some(a) = last {
                if self.tool == Tool::Building {
                    // a square
                    let d = sub(q, a);
                    let s = d[0].abs().max(d[1].abs());
                    q = [a[0] + s * d[0].signum(), a[1] + s * d[1].signum()];
                } else {
                    q = step15(a, q);
                    if m.ctrl && self.grid > 0.0 {
                        let r = (dist(a, q) / self.grid).round() * self.grid;
                        q = add(a, scale(dir(az_of(a, q)), r));
                    }
                }
            }
        }
        q
    }
    fn closes(&self, p: P) -> bool {
        self.draft.len() >= 3 && dist(self.draft[0], p) <= self.tol
    }
    /// Finish the wall / block / region in progress.
    pub fn finish(&mut self, closed: bool) {
        let pts = std::mem::take(&mut self.draft);
        let before = self.data.scene.clone();
        let sc = &mut self.data.scene;
        let made = match self.tool {
            Tool::Wall => {
                let v = add_walls(sc, &pts, closed, WALL_MAT, WALL_T);
                v.last().map(|&i| Sel { kind: Kind::Wall, i })
            }
            Tool::Block => add_poly(sc, Kind::Block, &pts).map(|i| Sel { kind: Kind::Block, i }),
            Tool::Region => add_poly(sc, Kind::Region, &pts).map(|i| Sel { kind: Kind::Region, i }),
            Tool::Measure => {
                self.meas_done = true;
                None
            }
            _ => None,
        };
        if made.is_some() {
            self.sel = made;
            self.commit_before(&before);
        }
    }
    /// A click (press and release without a drag).
    pub fn click(&mut self, p: P, m: Mods) {
        match self.tool {
            Tool::Select => {
                self.sel = pick(&self.data.scene, p, self.tol, self.f_top, self.sel, self.az_len).map(|h| h.sel);
            }
            Tool::Delete => {
                if let Some(h) = pick(&self.data.scene, p, self.tol, self.f_top, None, self.az_len) {
                    let before = self.data.scene.clone();
                    if delete(&mut self.data.scene, h.sel) {
                        self.sel = None;
                        self.commit_before(&before);
                    }
                }
            }
            Tool::Wall | Tool::Block | Tool::Region => {
                let q = self.place(p, m);
                if self.closes(q) {
                    self.finish(true);
                } else {
                    self.draft.push(q);
                }
            }
            Tool::Building => {
                let q = self.place(p, m);
                match self.corner.take() {
                    None => self.corner = Some(q),
                    Some(a) => {
                        let before = self.data.scene.clone();
                        let v = add_building(&mut self.data.scene, a, q, WALL_MAT, BUILDING_T);
                        if let Some(&i) = v.last() {
                            self.sel = Some(Sel { kind: Kind::Wall, i });
                            self.commit_before(&before);
                        }
                    }
                }
            }
            Tool::Tx | Tool::Probe | Tool::Parabola | Tool::Arc => {
                let q = self.place(p, m);
                let before = self.data.scene.clone();
                let s = self.add_at(q, 0.0);
                self.sel = Some(s);
                self.commit_before(&before);
            }
            Tool::Measure => {
                if self.meas_done {
                    self.meas.clear();
                    self.meas_done = false;
                }
                let q = self.place(p, m);
                self.meas.push(q);
            }
        }
    }
    fn add_at(&mut self, q: P, az: f64) -> Sel {
        let sc = &mut self.data.scene;
        match self.tool {
            Tool::Tx | Tool::Probe => Sel { kind: Kind::Ant, i: add_antenna(sc, self.tool == Tool::Tx, q, az) },
            Tool::Arc => Sel { kind: Kind::Chain, i: add_reflector(sc, "arc", q, az) },
            _ => Sel { kind: Kind::Chain, i: add_reflector(sc, "parabola", q, az) },
        }
    }
    pub fn double_click(&mut self, p: P, m: Mods) {
        match self.tool {
            // (the double-click's first click already added the point)
            Tool::Wall | Tool::Block | Tool::Region => self.finish(false),
            Tool::Measure => self.meas_done = true,
            // (the second corner, clicked fast)
            Tool::Building => self.click(p, m),
            // (the first click placed / selected it: a second object would surprise)
            _ => {}
        }
    }
    /// The secondary button clicked: finish a drawing (else nothing).
    pub fn right_click(&mut self) {
        match self.tool {
            Tool::Wall | Tool::Block | Tool::Region if !self.draft.is_empty() => self.finish(false),
            Tool::Measure => self.meas_done = true,
            _ => {}
        }
    }
    /// The primary button went down at p and the pointer started moving (a drag).
    pub fn press(&mut self, p: P, m: Mods) {
        let orig = self.data.scene.clone();
        let mk = |kind| Some(Drag { kind, orig: orig.clone(), from: p, acc: [0.0; 2], last: p, pushed: false });
        self.drag = match self.tool {
            Tool::Select => match pick(&self.data.scene, p, self.tol, self.f_top, self.sel, self.az_len) {
                Some(h) => {
                    self.sel = Some(h.sel);
                    if h.handle == Handle::Az {
                        mk(DragKind::Aim(h.sel))
                    } else {
                        mk(DragKind::Move(h))
                    }
                }
                None => {
                    self.sel = None;
                    None
                }
            },
            Tool::Tx | Tool::Probe | Tool::Parabola | Tool::Arc => {
                let q = self.place(p, m);
                let s = self.add_at(q, 0.0);
                self.sel = Some(s);
                self.hist.push(&orig);
                self.dirty = true;
                let mut d = mk(DragKind::Aim(s));
                if let Some(d) = d.as_mut() {
                    d.pushed = true;
                    d.from = q;
                }
                d
            }
            Tool::Building => {
                self.corner = Some(self.place(p, m));
                mk(DragKind::Rect)
            }
            Tool::Wall | Tool::Block | Tool::Region | Tool::Measure => {
                if self.tool == Tool::Measure && self.meas_done {
                    self.meas.clear();
                    self.meas_done = false;
                }
                let q = self.place(p, m);
                let list = if self.tool == Tool::Measure { &mut self.meas } else { &mut self.draft };
                if list.last().is_none_or(|l| dist(*l, q) > 1e-9) {
                    list.push(q);
                }
                mk(DragKind::Segment)
            }
            Tool::Delete => None,
        };
    }
    /// The pointer moved to p with the button down.
    pub fn drag(&mut self, p: P, m: Mods) {
        let Some(mut d) = self.drag.take() else { return };
        let step = sub(p, d.last);
        d.last = p;
        let f = if m.shift && matches!(d.kind, DragKind::Move(_)) { 0.1 } else { 1.0 };
        d.acc = add(d.acc, scale(step, f));
        match d.kind.clone() {
            DragKind::Move(h) => {
                if !d.pushed {
                    self.hist.push(&d.orig);
                    d.pushed = true;
                }
                let mut sc = d.orig.clone();
                let target = add(d.from, d.acc);
                self.snapped = None;
                match h.handle {
                    Handle::Vertex(vi) => {
                        let orig_v = vertices(&d.orig, h.sel).get(vi).copied().unwrap_or(d.from);
                        let mut q = add(orig_v, d.acc);
                        if m.ctrl {
                            let (s, v) = snap(&d.orig, q, self.tol, self.grid, Some(h.sel));
                            q = s;
                            if v {
                                self.snapped = Some(s);
                            }
                        }
                        // a building's corner: the walls joined there move with it
                        if h.sel.kind == Kind::Wall {
                            for (j, e) in joined_ends(&d.orig, orig_v, h.sel.i, vi) {
                                set_vertex(&mut sc, Sel { kind: Kind::Wall, i: j }, e, q);
                            }
                        }
                        set_vertex(&mut sc, h.sel, vi, q);
                    }
                    _ => {
                        let mut dd = d.acc;
                        if m.ctrl {
                            // the object's first point onto a vertex / the grid
                            if let Some(&r) = vertices(&d.orig, h.sel).first() {
                                let (s, v) = snap(&d.orig, add(r, d.acc), self.tol, self.grid, Some(h.sel));
                                dd = sub(s, r);
                                if v {
                                    self.snapped = Some(s);
                                }
                            }
                        }
                        let _ = target;
                        translate(&mut sc, h.sel, dd);
                    }
                }
                if sc != self.data.scene {
                    self.data.scene = sc;
                    self.dirty = true;
                }
            }
            DragKind::Aim(s) => {
                let o = vertices(&self.data.scene, s).first().copied().unwrap_or(d.from);
                // only once the pointer is clearly away from the position
                if dist(o, p) > self.tol {
                    if !d.pushed {
                        self.hist.push(&d.orig);
                        d.pushed = true;
                    }
                    let mut a = az_of(o, p);
                    if m.shift || m.ctrl {
                        a = round15(a);
                    }
                    set_az(&mut self.data.scene, s, a);
                    self.dirty = true;
                }
            }
            DragKind::Rect | DragKind::Segment => {}
        }
        self.drag = Some(d);
    }
    /// The button came up at p (after a drag).
    pub fn release(&mut self, p: P, m: Mods) {
        let Some(d) = self.drag.take() else { return };
        match d.kind {
            DragKind::Rect => {
                let q = self.place(p, m);
                if let Some(a) = self.corner {
                    if dist(a, q) > self.tol {
                        self.corner = None;
                        let before = self.data.scene.clone();
                        let v = add_building(&mut self.data.scene, a, q, WALL_MAT, BUILDING_T);
                        if let Some(&i) = v.last() {
                            self.sel = Some(Sel { kind: Kind::Wall, i });
                            self.commit_before(&before);
                        }
                    }
                }
            }
            DragKind::Segment => {
                if dist(d.from, p) > self.tol {
                    // a press-drag-release segment: the release point is the next point
                    self.click(p, m);
                }
            }
            _ => {}
        }
    }
    pub fn key(&mut self, k: Key) {
        match k {
            Key::Enter => match self.tool {
                Tool::Wall | Tool::Block | Tool::Region => self.finish(false),
                Tool::Measure => self.meas_done = true,
                _ => {}
            },
            Key::Escape => {
                if !self.draft.is_empty() || self.corner.is_some() || self.drag.is_some() {
                    self.draft.clear();
                    self.corner = None;
                    if let Some(d) = self.drag.take() {
                        // a drag cancelled: back to where it started
                        if d.pushed && d.orig != self.data.scene {
                            self.data.scene = d.orig;
                            self.hist.undo.pop();
                            self.dirty = true;
                        }
                    }
                } else if self.tool == Tool::Measure && !self.meas.is_empty() {
                    self.meas.clear();
                } else if self.tool != Tool::Select {
                    self.set_tool(Tool::Select);
                } else {
                    self.sel = None;
                }
            }
            Key::Backspace => {
                if self.tool == Tool::Measure {
                    self.meas.pop();
                } else if !self.draft.is_empty() {
                    self.draft.pop();
                } else {
                    self.key(Key::Delete);
                }
            }
            Key::Delete => {
                if let Some(s) = self.sel {
                    let before = self.data.scene.clone();
                    if delete(&mut self.data.scene, s) {
                        self.sel = None;
                        self.commit_before(&before);
                    }
                }
            }
            Key::Undo => {
                self.drag = None;
                self.draft.clear();
                if self.hist.undo(&mut self.data.scene) {
                    self.dirty = true;
                    self.fix_sel();
                }
            }
            Key::Redo => {
                self.drag = None;
                if self.hist.redo(&mut self.data.scene) {
                    self.dirty = true;
                    self.fix_sel();
                }
            }
        }
    }
    fn fix_sel(&mut self) {
        if self.sel.is_some_and(|s| !valid(&self.data.scene, s)) {
            self.sel = None;
        }
    }
    /// Load example scene k (undoable; presets and `cur` kept).
    pub fn load_example(&mut self, k: usize) -> bool {
        let Some((_, sc)) = examples().into_iter().nth(k) else { return false };
        self.load_scene(sc);
        true
    }
    /// Load the user's preset k (`Data::presets`; unknown fields of the preset's scene kept).
    pub fn load_preset(&mut self, k: usize) -> bool {
        let Some(p) = self.data.presets.get(k) else { return false };
        let sc = p.scene.clone();
        self.data.cur = k;
        self.load_scene(sc);
        true
    }
    fn load_scene(&mut self, sc: SceneJ) {
        let before = self.data.scene.clone();
        self.data.v = self.data.v.max(1);
        self.data.scene = sc;
        self.sel = None;
        self.draft.clear();
        self.meas.clear();
        self.commit_before(&before);
    }
    /// Save the scene as a preset (a preset of the same name is replaced).
    pub fn save_preset(&mut self, name: &str) -> usize {
        let name = if name.trim().is_empty() { format!("Scene {}", self.data.presets.len() + 1) } else { name.trim().to_string() };
        let k = match self.data.presets.iter().position(|p| p.name == name) {
            Some(k) => {
                self.data.presets[k].scene = self.data.scene.clone();
                k
            }
            None => {
                self.data.presets.push(PresetJ { name, scene: self.data.scene.clone(), extra: Map::new() });
                self.data.presets.len() - 1
            }
        };
        self.data.cur = k;
        self.dirty = true;
        k
    }
    pub fn delete_preset(&mut self, k: usize) {
        if k < self.data.presets.len() {
            self.data.presets.remove(k);
            self.data.cur = self.data.cur.min(self.data.presets.len().saturating_sub(1));
            self.dirty = true;
        }
    }
    /// The hint for the tool and what is in progress.
    pub fn hint(&self) -> String {
        let n = self.draft.len();
        match self.tool {
            Tool::Wall if n > 0 => format!("wall: {n} point{} · double-click / Enter / right-click: finish · click the first point: closed · Esc: cancel", if n == 1 { "" } else { "s" }),
            Tool::Block | Tool::Region if n > 0 => format!("{} point{} · {}", n, if n == 1 { "" } else { "s" }, if n >= 3 { "click the first point / double-click / Enter: close" } else { "at least 3 corners" }),
            Tool::Building if self.corner.is_some() => "click (or release) at the opposite corner · Shift: square · Esc: cancel".into(),
            t => t.hint().into(),
        }
    }
}

/// Seconds since the UNIX epoch (the drag mark in the node data, design C7).
pub fn now_unix() -> f64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}
