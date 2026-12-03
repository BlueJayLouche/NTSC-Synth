//! The tube's surfaces as the light meets them, and its parts as the debug
//! view draws them (DECISIONS 300). Tube coordinates: metres, the layer (the
//! faceplate's back) at z = 0, z along the axis towards the gun, x along the
//! camera's right, y along its up.
//!
//! The rays (`shaders/tube_optics.comp`) are traced against these surfaces
//! with ray queries (an acceleration structure of their triangles): the
//! faceplate's front (Fresnel, total internal reflection inside: the
//! halation), the photoconductive layer on its back (Fresnel into it,
//! absorbed over its optical depth, some sent back diffusely, the rest out
//! of its beam side), the faceplate's rim and the target ring (black), the
//! mesh (its open share passes, its wires reflect diffusely), the electrodes
//! on the wall and the G2 plate (diffuse).

use super::prep::Prepared;
use super::spec::Spec;

/// The surfaces (the instances' custom indices; the shaders' too).
pub const FRONT: u32 = 0;
pub const LAYER: u32 = 1;
pub const RIM: u32 = 2;
pub const MESH: u32 = 3;
pub const WALL: u32 = 4;
pub const G2: u32 = 5;

/// Segments round a circle.
const ROUND: usize = 96;

/// A disk (or a ring from `r0` to `r1`) at z, as triangles.
fn ring(z: f64, r0: f64, r1: f64) -> (Vec<[f32; 3]>, Vec<u32>) {
    let mut v = Vec::new();
    let mut i = Vec::new();
    for k in 0..ROUND {
        let a = std::f64::consts::TAU * k as f64 / ROUND as f64;
        v.push([(r0 * a.cos()) as f32, (r0 * a.sin()) as f32, z as f32]);
        v.push([(r1 * a.cos()) as f32, (r1 * a.sin()) as f32, z as f32]);
    }
    for k in 0..ROUND as u32 {
        let n = (k + 1) % ROUND as u32;
        i.extend_from_slice(&[2 * k, 2 * k + 1, 2 * n, 2 * n, 2 * k + 1, 2 * n + 1]);
    }
    (v, i)
}

/// A cylinder of radius r from z0 to z1, as triangles.
fn tube(r: f64, z0: f64, z1: f64) -> (Vec<[f32; 3]>, Vec<u32>) {
    let mut v = Vec::new();
    let mut i = Vec::new();
    for k in 0..ROUND {
        let a = std::f64::consts::TAU * k as f64 / ROUND as f64;
        let (x, y) = ((r * a.cos()) as f32, (r * a.sin()) as f32);
        v.push([x, y, z0 as f32]);
        v.push([x, y, z1 as f32]);
    }
    for k in 0..ROUND as u32 {
        let n = (k + 1) % ROUND as u32;
        i.extend_from_slice(&[2 * k, 2 * k + 1, 2 * n, 2 * n, 2 * k + 1, 2 * n + 1]);
    }
    (v, i)
}

/// The surfaces the rays meet: (custom index, vertices, indices).
pub fn surfaces(s: &Spec) -> Vec<(u32, Vec<[f32; 3]>, Vec<u32>)> {
    let mut out = Vec::new();
    let (front_v, front_i) = ring(-s.faceplate, 0.0, s.envelope_r);
    out.push((FRONT, front_v, front_i));
    let (lv, li) = ring(0.0, 0.0, s.wall_r);
    out.push((LAYER, lv, li));
    // the faceplate's rim and the ring holding the target: black
    let (mut rv, mut ri) = tube(s.envelope_r, -s.faceplate, 0.0);
    let (av, ai) = ring(0.0, s.wall_r, s.envelope_r);
    let base = rv.len() as u32;
    rv.extend(av);
    ri.extend(ai.iter().map(|k| k + base));
    out.push((RIM, rv, ri));
    let (mv, mi) = ring(s.mesh_z, 0.0, s.wall_r);
    out.push((MESH, mv, mi));
    let (wv, wi) = tube(s.wall_r, 0.0, s.g2_z);
    out.push((WALL, wv, wi));
    let (gv, gi) = ring(s.g2_z, 0.0, s.wall_r);
    out.push((G2, gv, gi));
    out
}

/// One line of the debug view: from a to b (tube coordinates, or world
/// coordinates when `world`), in a colour (linear light, scRGB).
#[derive(Clone, Copy, Debug)]
pub struct Seg {
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub world: bool,
    pub colour: [f32; 3],
}

impl Seg {
    /// As the shader reads it: three vec4s.
    pub fn packed(&self) -> [f32; 12] {
        [self.a[0], self.a[1], self.a[2], if self.world { 1.0 } else { 0.0 }, self.b[0], self.b[1], self.b[2], 0.0, self.colour[0], self.colour[1], self.colour[2], 1.0]
    }
}

/// The colours: glass, electrodes, the focus coil, the yoke, the target's
/// scanned area, the electrons, the camera.
pub const GLASS: [f32; 3] = [0.55, 0.65, 0.8];
pub const METAL: [f32; 3] = [1.4, 1.0, 0.35];
pub const COPPER: [f32; 3] = [1.3, 0.55, 0.3];
pub const YOKE: [f32; 3] = [0.35, 1.3, 0.45];
pub const SCANNED: [f32; 3] = [1.6, 1.6, 1.6];
pub const ELECTRON: [f32; 3] = [0.4, 1.0, 2.2];
pub const CAMERA: [f32; 3] = [1.2, 1.2, 1.2];

fn circle(out: &mut Vec<Seg>, z: f64, r: f64, colour: [f32; 3]) {
    let n = 64;
    for k in 0..n {
        let (a0, a1) = (std::f64::consts::TAU * k as f64 / n as f64, std::f64::consts::TAU * (k + 1) as f64 / n as f64);
        out.push(Seg { a: [(r * a0.cos()) as f32, (r * a0.sin()) as f32, z as f32], b: [(r * a1.cos()) as f32, (r * a1.sin()) as f32, z as f32], world: false, colour });
    }
}

fn cylinder(out: &mut Vec<Seg>, r: f64, z0: f64, z1: f64, colour: [f32; 3]) {
    circle(out, z0, r, colour);
    circle(out, z1, r, colour);
    for k in 0..8 {
        let a = std::f64::consts::TAU * k as f64 / 8.0;
        let (x, y) = ((r * a.cos()) as f32, (r * a.sin()) as f32);
        out.push(Seg { a: [x, y, z0 as f32], b: [x, y, z1 as f32], world: false, colour });
    }
}

/// The tube's parts as they are in the model (tube coordinates): the
/// envelope and faceplate, the scanned area, the mesh, the wall electrodes
/// (G4, G3) and the G2 plate with its aperture, the focus coil's winding
/// space, the yoke's wires (the ones its field was summed over); with
/// `electrons`, the paths traced for the landing tables.
pub fn parts(p: &Prepared, tube_parts: bool, electrons: bool) -> Vec<Seg> {
    let s = &p.spec;
    let mut out = Vec::new();
    if tube_parts {
        // envelope: from the faceplate's front to the base
        let back = s.length - s.faceplate;
        cylinder(&mut out, s.envelope_r, -s.faceplate, back, GLASS);
        circle(&mut out, 0.0, s.envelope_r, GLASS);
        // the scanned area
        let (w, h) = ((s.scan_w / 2.0) as f32, (s.scan_h / 2.0) as f32);
        for (a, b) in [([-w, -h], [w, -h]), ([w, -h], [w, h]), ([w, h], [-w, h]), ([-w, h], [-w, -h])] {
            out.push(Seg { a: [a[0], a[1], 0.0], b: [b[0], b[1], 0.0], world: false, colour: SCANNED });
        }
        // mesh, G4 (mesh to its end), G3 (after a 0.5 mm gap), G2's plate and
        // its aperture
        circle(&mut out, s.mesh_z, s.wall_r, METAL);
        cylinder(&mut out, s.wall_r, s.mesh_z, s.g4_end, METAL);
        cylinder(&mut out, s.wall_r, s.g4_end + 0.5e-3, s.g3_end, METAL);
        circle(&mut out, s.g2_z, s.wall_r, METAL);
        circle(&mut out, s.g2_z, 0.5 * s.aperture, METAL);
        // focus coil: its winding space's four edges
        let [c0, c1, ri, ro] = s.coil;
        for (z, r) in [(c0, ri), (c0, ro), (c1, ri), (c1, ro)] {
            circle(&mut out, z, r, COPPER);
        }
        for k in 0..4 {
            let a = std::f64::consts::TAU * k as f64 / 4.0 + 0.4;
            let at = |r: f64, z: f64| [(r * a.cos()) as f32, (r * a.sin()) as f32, z as f32];
            for (pa, pb) in [(at(ri, c0), at(ro, c0)), (at(ro, c0), at(ro, c1)), (at(ro, c1), at(ri, c1)), (at(ri, c1), at(ri, c0))] {
                out.push(Seg { a: pa, b: pb, world: false, colour: COPPER });
            }
        }
        // the yoke's wires
        for w in &p.wires {
            for q in w.windows(2) {
                out.push(Seg { a: q[0], b: q[1], world: false, colour: YOKE });
            }
        }
    }
    if electrons {
        for path in &p.tables.paths {
            for q in path.windows(2) {
                out.push(Seg { a: q[0], b: q[1], world: false, colour: ELECTRON });
            }
        }
    }
    out
}
