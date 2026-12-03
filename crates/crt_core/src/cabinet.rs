//! Everything of the set behind the front panel: the clear rear shell with its
//! screw wells, and the parts seen through it. Nothing here affects the
//! electron physics; it is what the room light and the camera rays land on.
//!
//! Layout follows a typical 1990s set: the tube hangs from the front panel by
//! four steel ears on its rim band, the main board lies flat under the funnel with
//! the flyback at the back, and the neck board plugs onto the end of the gun.

use crate::mesh::{glass_half, panel, rounded_rect, Cabinet, Mesh};
use crate::params::TubeParams;
use glam::Vec3;

/// Surface kinds, shaded in camera.comp.
pub mod mat {
    pub const PLASTIC: u8 = 0;
    pub const GRAPHITE: u8 = 1;
    pub const STEEL: u8 = 2;
    pub const COPPER: u8 = 3;
    pub const YOKE: u8 = 4;
    pub const FERRITE: u8 = 5;
    pub const BOARD: u8 = 6;
    pub const RUBBER: u8 = 7;
    pub const RED: u8 = 8;
    pub const ALUMINIUM: u8 = 9;
    pub const CAPACITOR: u8 = 10;
    pub const EPOXY: u8 = 11;
    pub const CERAMIC: u8 = 12;
    pub const TAPE: u8 = 13;
    pub const LABEL: u8 = 14;
    pub const HEATER: u8 = 15;
    pub const BADGE: u8 = 17;
    pub const WHITE: u8 = 18;
    pub const BROWN: u8 = 19;
    pub const CONE: u8 = 20;
    pub const CHIP: u8 = 21;
    pub const CLEAR: u8 = 22;
    pub const NECK: u8 = 23;
    /// The power button's cap, with its symbol printed on it (camera.comp).
    pub const POWER: u8 = 24;
}

/// A mesh with one material per triangle.
#[derive(Default, Clone)]
pub struct Model {
    pub mesh: Mesh,
    pub mats: Vec<u8>,
    /// Main board's half width, front z and rear z, set once it is built.
    pub board: (f32, f32, f32),
    /// Plugs that must sit on the main board.
    pub board_plugs: Vec<Vec3>,
}

/// A little fixed sequence, so every set is built the same.
struct Seq(u32);
impl Seq {
    fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.0 >> 8) as f32 / (1u32 << 24) as f32
    }
    fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.next()
    }
}

fn basis(axis: Vec3) -> (Vec3, Vec3) {
    let u = if axis.y.abs() < 0.9 { axis.cross(Vec3::Y) } else { axis.cross(Vec3::X) }.normalize();
    (u, axis.cross(u).normalize())
}

impl Model {
    fn push_tris(&mut self, tris: &[[u32; 3]], m: u8) {
        for t in tris {
            self.mesh.indices.extend_from_slice(t);
            self.mats.push(m);
        }
    }
    fn vert(&mut self, p: Vec3) -> u32 {
        self.mesh.vertices.push(p.to_array());
        self.mesh.vertices.len() as u32 - 1
    }
    /// Quad between rings of equal size, closed around.
    fn bridge(&mut self, a: u32, b: u32, n: u32, m: u8) {
        for i in 0..n {
            let j = (i + 1) % n;
            self.push_tris(&[[a + i, b + i, a + j], [a + j, b + i, b + j]], m);
        }
    }
    fn fan(&mut self, ring: u32, n: u32, centre: Vec3, m: u8) {
        let c = self.vert(centre);
        for i in 0..n {
            let j = (i + 1) % n;
            self.push_tris(&[[c, ring + i, ring + j]], m);
        }
    }
    fn ring(&mut self, c: Vec3, u: Vec3, v: Vec3, r: f32, seg: u32) -> u32 {
        let base = self.mesh.vertices.len() as u32;
        for i in 0..seg {
            let a = i as f32 / seg as f32 * std::f32::consts::TAU;
            self.vert(c + (u * a.cos() + v * a.sin()) * r);
        }
        base
    }

    /// Solid of revolution. `profile` is (distance along the axis, radius). Each
    /// listed span has its own vertices when `sharp`, so edges stay crisp.
    fn lathe(&mut self, origin: Vec3, axis: Vec3, profile: &[(f32, f32)], seg: u32, m: u8, sharp: bool) {
        let axis = axis.normalize();
        let (u, v) = basis(axis);
        let mut prev = None;
        for w in profile.windows(2) {
            let a = match (sharp, prev) {
                (false, Some(r)) => r,
                _ => self.ring(origin + axis * w[0].0, u, v, w[0].1.max(1e-4), seg),
            };
            let b = self.ring(origin + axis * w[1].0, u, v, w[1].1.max(1e-4), seg);
            self.bridge(a, b, seg, m);
            prev = Some(b);
        }
        let (first, last) = (profile[0], profile[profile.len() - 1]);
        if first.1 > 1e-3 {
            let r = self.ring(origin + axis * first.0, u, v, first.1, seg);
            self.fan(r, seg, origin + axis * first.0, m);
        }
        if last.1 > 1e-3 {
            let r = self.ring(origin + axis * last.0, u, v, last.1, seg);
            self.fan(r, seg, origin + axis * last.0, m);
        }
    }
    fn cylinder(&mut self, a: Vec3, b: Vec3, r: f32, seg: u32, m: u8) {
        let l = (b - a).length();
        self.lathe(a, b - a, &[(0.0, r), (l, r)], seg, m, true);
    }
    /// Box along the axes, with crisp edges.
    fn cuboid(&mut self, c: Vec3, h: Vec3, m: u8) {
        self.oriented(c, Vec3::X * h.x, Vec3::Y * h.y, Vec3::Z * h.z, m);
    }
    /// Box with half-extent vectors along its own edges.
    fn oriented(&mut self, c: Vec3, a: Vec3, b: Vec3, d: Vec3, m: u8) {
        for (n, s, t) in [(a, b, d), (-a, d, b), (b, d, a), (-b, a, d), (d, a, b), (-d, b, a)] {
            let v = [c + n - s - t, c + n + s - t, c + n + s + t, c + n - s + t];
            let base = self.vert(v[0]);
            for p in &v[1..] {
                self.vert(*p);
            }
            self.push_tris(&[[base, base + 1, base + 2], [base, base + 2, base + 3]], m);
        }
    }
    /// A round cable through a smooth curve of control points.
    fn cable(&mut self, pts: &[Vec3], r: f32, seg: u32, closed: bool, m: u8) {
        let n = pts.len() as i32;
        let at = |i: i32| {
            if closed {
                pts[i.rem_euclid(n) as usize]
            } else {
                pts[i.clamp(0, n - 1) as usize]
            }
        };
        let steps = 10;
        let spans = if closed { n } else { n - 1 };
        let mut path = Vec::new();
        for i in 0..spans {
            let (p0, p1, p2, p3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
            for s in 0..steps {
                let t = s as f32 / steps as f32;
                let (t2, t3) = (t * t, t * t * t);
                path.push(0.5 * (p1 * 2.0 + (p2 - p0) * t + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2 + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * t3));
            }
        }
        if !closed {
            path.push(pts[pts.len() - 1]);
        }
        let count = path.len();
        let tangent = |i: usize| {
            let (a, b) = if closed {
                (path[(i + count - 1) % count], path[(i + 1) % count])
            } else {
                (path[i.saturating_sub(1)], path[(i + 1).min(count - 1)])
            };
            (b - a).normalize_or_zero()
        };
        let (mut u, _) = basis(tangent(0));
        let base = self.mesh.vertices.len() as u32;
        for i in 0..count {
            let t = tangent(i);
            u = (u - t * u.dot(t)).normalize_or_zero();
            let v = t.cross(u);
            self.ring(path[i], u, v, r, seg);
        }
        for i in 0..(count as u32 - 1) {
            self.bridge(base + i * seg, base + (i + 1) * seg, seg, m);
        }
        if closed {
            self.bridge(base + (count as u32 - 1) * seg, base, seg, m);
        } else {
            self.fan(base, seg, path[0], m);
            self.fan(base + (count as u32 - 1) * seg, seg, path[count - 1], m);
        }
    }
    /// Raised metal lettering, centred on x, sitting on the panel. Each outline is
    /// extruded with a chamfer round its top edge, which is what catches the light.
    fn lettering(&mut self, x: f32, baseline: f32, face_z: f32, cap: f32, proud: f32, m: u8) {
        use crate::logo_data::{CONTOURS, POINTS, TRIANGLES};
        let chamfer = cap * 0.03;
        let at = |p: [f32; 2]| Vec3::new(x + p[0] * cap, baseline + p[1] * cap, 0.0);
        // Top outline, moved in from the edge towards the solid side.
        let mut inner = vec![Vec3::ZERO; POINTS.len()];
        for &(first, count) in &CONTOURS {
            let (first, count) = (first as usize, count as usize);
            for i in 0..count {
                let p = at(POINTS[first + i]);
                let a = at(POINTS[first + (i + count - 1) % count]);
                let b = at(POINTS[first + (i + 1) % count]);
                let side = |d: Vec3| Vec3::new(d.y, -d.x, 0.0).normalize_or_zero();
                let (n1, n2) = (side(p - a), side(b - p));
                let n = (n1 + n2).normalize_or_zero();
                inner[first + i] = p + n * (chamfer / n.dot(n1).max(0.5));
            }
        }
        let (top, under) = (face_z + proud, face_z - 0.0006);
        // Flat top. It has its own vertices, so it stays flat.
        let base = self.mesh.vertices.len() as u32;
        for p in &inner {
            self.vert(Vec3::new(p.x, p.y, top));
        }
        for t in TRIANGLES.chunks(3) {
            self.push_tris(&[[base + t[0], base + t[1], base + t[2]]], m);
        }
        for &(first, count) in &CONTOURS {
            let (first, count) = (first as usize, count as usize);
            let ring = |model: &mut Model, pick: &dyn Fn(usize) -> Vec3, z: f32| {
                let start = model.mesh.vertices.len() as u32;
                for i in 0..count {
                    let p = pick(first + i);
                    model.vert(Vec3::new(p.x, p.y, z));
                }
                start
            };
            let edge = |i: usize| at(POINTS[i]);
            let upper = |i: usize| inner[i];
            // Chamfer, then the wall down into the panel.
            let a = ring(self, &upper, top);
            let b = ring(self, &edge, top - chamfer);
            self.bridge(a, b, count as u32, m);
            let c = ring(self, &edge, top - chamfer);
            let d = ring(self, &edge, under);
            self.bridge(c, d, count as u32, m);
        }
    }
}

/// Half-size of the funnel at z, as a share of the way from neck to faceplate.
fn funnel_share(z: f32, z_neck: f32) -> f32 {
    if z <= z_neck {
        return 0.0;
    }
    ((z - z_neck) / -z_neck).clamp(0.0, 1.0).powf(0.8)
}

const NECK_R: f32 = 0.0145;

/// Radius of the middle of the yoke's windings along the funnel.
pub fn yoke_former(t: &TubeParams, yoke_z: f32, yoke_w: f32) -> impl Fn(f32) -> f32 {
    let hx = t.width() * 0.5;
    let z_neck = neck_join(yoke_z, yoke_w);
    move |z| NECK_R + (hx - NECK_R) * funnel_share(z, z_neck) + 0.0055
}

/// Where the neck joins the funnel: just behind the yoke. `w` is half the yoke's length.
fn neck_join(yoke_z: f32, w: f32) -> f32 {
    yoke_z - 1.3 * w
}

/// Sizes the rest of the model hangs from.
#[derive(Clone, Copy, Debug)]
pub struct Layout {
    pub half_w: f32,
    pub top: f32,
    pub bottom: f32,
    pub z_joint: f32,
    pub z_step: f32,
    pub z_back: f32,
    pub z_neck_end: f32,
    pub wall: f32,
}

pub fn layout(t: &TubeParams, c: &Cabinet) -> Layout {
    let (half_w, top, bottom, z_joint) = panel(t, c);
    let z_neck_end = -t.throw() * 1.56;
    let z_back = z_neck_end - 0.055;
    let z_step = z_joint + (z_back - z_joint) * 0.3;
    Layout { half_w, top, bottom, z_joint, z_step, z_back, z_neck_end, wall: 0.0026 }
}

/// Opaque parts. Yoke and gun positions come from the factory calibration.
pub fn interior(t: &TubeParams, c: &Cabinet, yoke_z: f32, yoke_w: f32, z_lens: f32) -> Model {
    let l = layout(t, c);
    let mut m = Model::default();
    let (hx, hy) = glass_half(t);
    let z_neck = neck_join(yoke_z, yoke_w);
    tube_body(&mut m, hx, hy, z_neck);
    // Inside of the front panel, where the mounting screws end.
    rim_band(&mut m, hx, hy, t.glass_thickness + c.lip_depth - 0.003);
    let terminals = yoke(&mut m, hx, hy, yoke_z, yoke_w, z_neck);
    gun(&mut m, l.z_neck_end, z_neck, z_lens);
    degauss_coil(&mut m, hx, hy);
    let (fly_top, board_y) = main_board(&mut m, &l, hx);
    leads(&mut m, &l, hx, hy, fly_top, board_y, terminals);
    debug_assert!(!m.board_plugs.is_empty());
    speakers(&mut m, t, c);
    front_lettering(&mut m, t, c);
    power_button_model(&mut m, t, c);
    screws(&mut m, &l);
    m
}

fn tube_body(m: &mut Model, hx: f32, hy: f32, z_neck: f32) {
    let seg = 96u32;
    let z_seam = -0.062;
    let mut stations: Vec<(f32, f32)> = vec![(-0.002, 1.02), (z_seam * 0.9, 1.02), (z_seam, 1.012), (z_seam - 0.004, 0.995)];
    for i in 1..=32 {
        let z = (z_seam - 0.004) + (z_neck - z_seam + 0.004) * i as f32 / 32.0;
        stations.push((z, funnel_share(z, z_neck) * 0.995));
    }
    let base = m.mesh.vertices.len() as u32;
    for &(z, f) in &stations {
        for i in 0..seg {
            let a = i as f32 / seg as f32 * std::f32::consts::TAU;
            // Superellipse: round at the neck, rectangular at the faceplate.
            let p = 2.0 + 7.0 * f.min(1.0).powf(1.6);
            let (ca, sa) = (a.cos(), a.sin());
            let k = (ca.abs().powf(p) + sa.abs().powf(p)).powf(-1.0 / p);
            let rx = NECK_R + (hx - NECK_R) * f;
            let ry = NECK_R + (hy - NECK_R) * f;
            m.vert(Vec3::new(ca * k * rx, sa * k * ry, z));
        }
    }
    for r in 0..stations.len() as u32 - 1 {
        m.bridge(base + r * seg, base + (r + 1) * seg, seg, mat::GRAPHITE);
    }
    // A large label on the shoulder and a warning label, as stuck on at the factory.
    let lab = |z: f32| funnel_share(z, z_neck);
    let z = -0.13;
    let (ly, lx) = (NECK_R + (hy - NECK_R) * lab(z), NECK_R + (hx - NECK_R) * lab(z));
    m.oriented(Vec3::new(lx * 0.5, ly * 0.93, z), Vec3::X * 0.04, Vec3::Y * 0.0006, Vec3::new(0.0, -0.3, 1.0).normalize() * 0.026, mat::LABEL);
    m.oriented(Vec3::new(lx * 0.97, -ly * 0.3, z - 0.01), Vec3::Y * 0.03, Vec3::X * 0.0006, Vec3::new(-0.4, 0.0, 1.0).normalize() * 0.022, mat::LABEL);
}

fn rim_band(m: &mut Model, hx: f32, hy: f32, front: f32) {
    // Implosion band around the skirt, with a steel ear at each corner.
    let (bx, by) = (hx * 1.02 + 0.0012, hy * 1.02 + 0.0012);
    let outline = rounded_rect(bx, by, 0.02, 8);
    let n = outline.len() as u32;
    let base = m.mesh.vertices.len() as u32;
    for z in [-0.012, -0.05] {
        for &(x, y) in &outline {
            m.vert(Vec3::new(x, y, z));
        }
    }
    m.bridge(base, base + n, n, mat::STEEL);
    for (sx, sy) in [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
        let c = Vec3::new(sx * (bx + 0.004), sy * (by + 0.004), -0.03);
        let d = Vec3::new(sx, sy, 0.0).normalize();
        m.oriented(c, d * 0.017, Vec3::new(-d.y, d.x, 0.0) * 0.013, Vec3::Z * 0.0012, mat::STEEL);
        // Mounting screw into the front panel's boss.
        let s = c + d * 0.009;
        let end = |z: f32| Vec3::new(s.x, s.y, (s.z + z).min(front));
        m.cylinder(s + Vec3::Z * 0.002, end(0.06), 0.0022, 10, mat::STEEL);
        m.lathe(s - Vec3::Z * 0.003, Vec3::Z, &[(0.0, 0.0045), (0.0022, 0.0045), (0.0032, 0.0015)], 12, mat::STEEL, false);
        m.cylinder(s + Vec3::Z * 0.004, end(0.055), 0.0058, 14, mat::PLASTIC);
    }
}

fn yoke(m: &mut Model, hx: f32, hy: f32, zc: f32, w: f32, z_neck: f32) -> Vec3 {
    let _ = hy;
    let radius = |z: f32| NECK_R + (hx - NECK_R) * funnel_share(z, z_neck);
    let (z0, z1) = (zc - 1.25 * w, zc + 1.05 * w);
    let span = |a: f32, add: f32, m_: u8, model: &mut Model, b: f32| {
        let mut p = Vec::new();
        for i in 0..=10 {
            let z = a + (b - a) * i as f32 / 10.0;
            p.push((z, radius(z) + add));
        }
        model.lathe(Vec3::ZERO, Vec3::Z, &p, 48, m_, false);
    };
    // Plastic liner along the glass.
    span(z0, 0.0025, mat::YOKE, m, z1);
    // Copper saddle windings, bulging out of both ends of the core.
    span(zc - 1.12 * w, 0.0085, mat::COPPER, m, zc + 0.92 * w);
    // Ferrite core ring.
    span(zc - 0.36 * w, 0.0155, mat::FERRITE, m, zc + 0.3 * w);
    // Front flange and rear clamp.
    m.lathe(Vec3::new(0.0, 0.0, z1 - 0.003), Vec3::Z, &[(0.0, radius(z1) + 0.003), (0.0, radius(z1) + 0.014), (0.004, radius(z1) + 0.014), (0.004, radius(z1) + 0.003)], 48, mat::YOKE, true);
    let r = NECK_R + 0.003;
    m.lathe(Vec3::new(0.0, 0.0, z0 - 0.016), Vec3::Z, &[(0.0, r), (0.0, r + 0.004), (0.018, r + 0.004), (0.022, r + 0.009), (0.024, r + 0.002)], 40, mat::YOKE, true);
    m.cuboid(Vec3::new(0.0, r + 0.007, z0 - 0.008), Vec3::new(0.013, 0.0018, 0.004), mat::STEEL);
    m.cylinder(Vec3::new(-0.016, r + 0.007, z0 - 0.008), Vec3::new(0.016, r + 0.007, z0 - 0.008), 0.0016, 8, mat::STEEL);
    // Terminal block for the coil leads.
    let block = Vec3::new(0.0, -radius(zc) - 0.022, zc);
    m.cuboid(block, Vec3::new(0.022, 0.006, 0.012), mat::WHITE);
    block
}

fn gun(m: &mut Model, z_end: f32, z_neck: f32, z_lens: f32) {
    // Purity and convergence magnet rings on the neck.
    let mut z = z_neck - 0.032;
    for i in 0..6 {
        let tone = if i % 2 == 0 { mat::BROWN } else { mat::WHITE };
        m.lathe(Vec3::new(0.0, 0.0, z), Vec3::Z, &[(0.0, NECK_R + 0.002), (0.0, 0.03), (0.0026, 0.03), (0.0026, NECK_R + 0.002)], 40, tone, true);
        let a = i as f32 * 1.1 + 0.4;
        m.cuboid(Vec3::new(a.cos() * 0.033, a.sin() * 0.033, z + 0.0013), Vec3::new(0.0035, 0.0035, 0.0012), tone);
        z -= 0.0034;
    }
    // Electrodes inside the glass, cathode end at the back.
    let g = z_end + 0.012;
    // Gun length runs from the cathodes to the main lens the beams leave from.
    let k = (z_lens - g) / 0.1;
    let spans = [(0.0, 0.016, 0.0088), (0.0175, 0.022, 0.0100), (0.0235, 0.042, 0.0104), (0.0435, 0.056, 0.0104), (0.058, 0.085, 0.0100), (0.0875, 0.1, 0.0098)];
    for (a, b, r) in spans {
        m.cylinder(Vec3::new(0.0, 0.0, g + a * k), Vec3::new(0.0, 0.0, g + b * k), r, 18, mat::STEEL);
    }
    // Ceramic rods holding them together.
    for i in 0..3 {
        let a = 0.5 + i as f32 * std::f32::consts::TAU / 3.0;
        let p = Vec3::new(a.cos() * 0.0117, a.sin() * 0.0117, 0.0);
        m.cylinder(p + Vec3::Z * g, p + Vec3::Z * (g + 0.1 * k), 0.0012, 6, mat::WHITE);
    }
    // Heaters seen through the base of the gun.
    for x in [-0.0065f32, 0.0, 0.0065] {
        m.cylinder(Vec3::new(x, 0.0, g - 0.002), Vec3::new(x, 0.0, g + 0.0005), 0.0017, 8, mat::HEATER);
    }
    // Base, socket and neck board.
    m.lathe(Vec3::new(0.0, 0.0, z_end - 0.024), Vec3::Z, &[(0.0, 0.017), (0.02, 0.018), (0.024, 0.0155), (0.03, NECK_R)], 28, mat::EPOXY, true);
    m.cuboid(Vec3::new(0.0, 0.0, z_end - 0.027), Vec3::new(0.036, 0.036, 0.0008), mat::BOARD);
    let mut seq = Seq(77);
    for i in 0..14 {
        let a = Vec3::new(seq.range(-0.031, 0.031), seq.range(-0.031, 0.031), z_end - 0.0278);
        if a.x.abs() < 0.012 && a.y.abs() < 0.012 {
            continue;
        }
        if i % 3 == 0 {
            m.cylinder(a, a - Vec3::Z * 0.009, 0.0032, 10, mat::CAPACITOR);
        } else {
            m.cuboid(a - Vec3::Z * 0.0014, Vec3::new(0.0034, 0.0013, 0.0013), mat::CERAMIC);
        }
    }
}

fn degauss_coil(m: &mut Model, hx: f32, hy: f32) {
    // Runs around the bell of the funnel, taped, tied to the band at the corners.
    let z = -0.075;
    let mut pts = Vec::new();
    let n = 28;
    for i in 0..n {
        let a = i as f32 / n as f32 * std::f32::consts::TAU;
        let (ca, sa) = (a.cos(), a.sin());
        let k = (ca.abs().powi(5) + sa.abs().powi(5)).powf(-0.2);
        pts.push(Vec3::new(ca * k * hx * 0.985, sa * k * hy * 0.985, z + 0.012 * (2.0 * a).cos()));
    }
    m.cable(&pts, 0.0062, 8, true, mat::TAPE);
}

/// Builds the board and everything on it. Returns the top of the flyback, and the
/// height of the board's top face.
fn main_board(m: &mut Model, l: &Layout, hx: f32) -> (Vec3, f32) {
    let y = l.bottom + 0.03;
    let half = (hx * 0.66).min(l.half_w * 0.55);
    // The board runs back as far as the tapering shell leaves room for it.
    let z0 = l.z_joint - 0.01;
    let mut z1 = z0;
    while inside(l, Vec3::new(half, y - 0.003, z1 - 0.002), 0.006) {
        z1 -= 0.002;
    }
    // Top face in small quads, so baked shadows from the parts have somewhere to land.
    let (nx, nz) = (48u32, 64u32);
    let base = m.mesh.vertices.len() as u32;
    for j in 0..=nz {
        for i in 0..=nx {
            let (a, b) = (i as f32 / nx as f32, j as f32 / nz as f32);
            m.vert(Vec3::new(-half + 2.0 * half * a, y, z0 + (z1 - z0) * b));
        }
    }
    for j in 0..nz {
        for i in 0..nx {
            let a = base + j * (nx + 1) + i;
            let (b, c, d) = (a + 1, a + nx + 1, a + nx + 2);
            m.push_tris(&[[a, c, b], [b, c, d]], mat::BOARD);
        }
    }
    let (zm, zr) = ((z0 + z1) * 0.5, (z0 - z1) * 0.5);
    m.cuboid(Vec3::new(0.0, y - 0.0012, zm), Vec3::new(half, 0.0011, zr), mat::BOARD);
    let z = |f: f32| z0 + (z1 - z0) * f;

    // Mains input: large smoothing capacitor, transformer, choke.
    let can = |m: &mut Model, x: f32, zz: f32, r: f32, h: f32| {
        let b = Vec3::new(x, y, zz);
        m.lathe(b, Vec3::Y, &[(0.0, r * 0.97), (h * 0.94, r), (h * 0.965, r * 0.93), (h, r * 0.97)], 20, mat::CAPACITOR, false);
        m.cylinder(b + Vec3::Y * h, b + Vec3::Y * (h + 0.0004), r * 0.93, 20, mat::ALUMINIUM);
    };
    can(m, -half * 0.74, z(0.2), 0.016, 0.042);
    can(m, -half * 0.5, z(0.22), 0.012, 0.03);
    let tc = Vec3::new(-half * 0.74, y + 0.021, z(0.42));
    m.cuboid(tc, Vec3::new(0.022, 0.021, 0.02), mat::FERRITE);
    m.cuboid(tc, Vec3::new(0.013, 0.0225, 0.0215), mat::COPPER);
    m.cuboid(tc + Vec3::Y * 0.023, Vec3::new(0.024, 0.0012, 0.022), mat::STEEL);

    // Tuner in a steel can, near the front.
    m.cuboid(Vec3::new(half * 0.62, y + 0.012, z(0.1)), Vec3::new(0.042, 0.012, 0.024), mat::STEEL);

    // Horizontal output stage: finned heat sinks with their transistors.
    for (x, f, count) in [(half * 0.05, 0.56, 9i32), (-half * 0.3, 0.72, 7), (half * 0.22, 0.26, 8)] {
        let c = Vec3::new(x, y, z(f));
        for i in 0..count {
            let dz = (i as f32 - (count as f32 - 1.0) * 0.5) * 0.0042;
            m.cuboid(c + Vec3::new(0.0, 0.021, dz), Vec3::new(0.016, 0.021, 0.0007), mat::ALUMINIUM);
        }
        let plate = (count as f32) * 0.0021;
        m.cuboid(c + Vec3::new(-0.0165, 0.021, 0.0), Vec3::new(0.0012, 0.022, plate), mat::ALUMINIUM);
        m.cuboid(c + Vec3::new(-0.0195, 0.018, 0.0), Vec3::new(0.0018, 0.01, 0.0078), mat::CHIP);
    }

    // Flyback transformer: potted core with the high voltage lead out of its top.
    let fx = half * 0.56;
    let fz = z(0.72);
    let b = Vec3::new(fx, y, fz);
    m.cuboid(b + Vec3::Y * 0.011, Vec3::new(0.032, 0.011, 0.03), mat::EPOXY);
    m.lathe(b + Vec3::Y * 0.02, Vec3::Y, &[(0.0, 0.034), (0.006, 0.036), (0.012, 0.0335), (0.016, 0.0355), (0.022, 0.033), (0.026, 0.0355), (0.032, 0.0335), (0.036, 0.0355), (0.044, 0.033), (0.05, 0.03), (0.053, 0.017), (0.06, 0.012)], 36, mat::EPOXY, false);
    // Ferrite core loop through it.
    m.cuboid(b + Vec3::new(0.0, 0.05, 0.04), Vec3::new(0.012, 0.05, 0.005), mat::FERRITE);
    m.cuboid(b + Vec3::new(0.0, 0.1, 0.0), Vec3::new(0.012, 0.005, 0.044), mat::FERRITE);
    // Focus and screen knobs on its side.
    m.cylinder(b + Vec3::new(-0.034, 0.04, -0.008), b + Vec3::new(-0.042, 0.04, -0.008), 0.005, 12, mat::WHITE);
    m.cylinder(b + Vec3::new(-0.034, 0.04, 0.012), b + Vec3::new(-0.042, 0.04, 0.012), 0.005, 12, mat::WHITE);

    // Rows of small parts over the rest of the board.
    let mut seq = Seq(4242);
    for _ in 0..240 {
        let x = seq.range(-half * 0.95, half * 0.95);
        let f = seq.range(0.03, 0.97);
        let zz = z(f);
        let kind = seq.next();
        let p = Vec3::new(x, y, zz);
        // Keep out of the big parts.
        let big = [(fx, fz, 0.055), (tc.x, tc.z, 0.04), (half * 0.62, z(0.1), 0.05)];
        if big.iter().any(|&(bx, bz, r)| (bx - x).abs() < r && (bz - zz).abs() < r) {
            continue;
        }
        if kind < 0.32 {
            // Resistor lying flat on two bent leads.
            let along = if seq.next() < 0.5 { Vec3::X } else { Vec3::Z };
            let h = 0.0035;
            m.cylinder(p + Vec3::Y * h - along * 0.0048, p + Vec3::Y * h + along * 0.0048, 0.0017, 8, if seq.next() < 0.5 { mat::CERAMIC } else { mat::BROWN });
        } else if kind < 0.58 {
            let r = seq.range(0.0035, 0.0075);
            can(m, x, zz, r, r * seq.range(2.0, 3.0));
        } else if kind < 0.74 {
            // Disc ceramic capacitor, standing up.
            m.cylinder(p + Vec3::new(-0.0009, 0.0065, 0.0), p + Vec3::new(0.0009, 0.0065, 0.0), 0.0042, 10, mat::BROWN);
        } else if kind < 0.86 {
            let h = Vec3::new(seq.range(0.004, 0.011), 0.0016, 0.0032);
            m.cuboid(p + Vec3::Y * h.y, h, mat::CHIP);
        } else if kind < 0.95 {
            // Polyester capacitor block.
            let h = Vec3::new(0.0065, 0.0052, 0.0028);
            m.cuboid(p + Vec3::Y * h.y, h, mat::RED);
        } else {
            // Connector.
            let h = Vec3::new(0.0085, 0.0034, 0.0028);
            m.cuboid(p + Vec3::Y * h.y, h, mat::WHITE);
        }
    }
    m.board = (half, z0, z1);
    (b + Vec3::Y * 0.082, y)
}

/// White plug on a board. Wires end inside it.
fn plug(m: &mut Model, at: Vec3, half: Vec3) {
    m.cuboid(at, half, mat::WHITE);
}

fn leads(m: &mut Model, l: &Layout, hx: f32, hy: f32, fly_top: Vec3, board_y: f32, terminals: Vec3) {
    // Anode button on the funnel with its rubber cup, joined to the flyback.
    let z_cup = -0.11;
    let cup = Vec3::new(hx * 0.32, hy * 0.68, z_cup);
    let n = Vec3::new(0.15, 1.0, -0.42).normalize();
    m.lathe(cup, n, &[(0.0, 0.03), (0.004, 0.028), (0.012, 0.018), (0.024, 0.0075), (0.032, 0.0062)], 28, mat::RUBBER, false);
    let start = cup + n * 0.03;
    let mid = start + n * 0.04;
    m.cable(&[fly_top, fly_top + Vec3::Y * 0.06, Vec3::new(fly_top.x + 0.1, (fly_top.y + mid.y) * 0.5 + 0.03, (fly_top.z + mid.z) * 0.5), mid + Vec3::new(0.04, 0.0, -0.04), mid, start], 0.0042, 10, false, mat::RED);

    // Neck board: a plug on its rear face takes everything from the main board.
    let face = l.z_neck_end - 0.0284;
    plug(m, Vec3::new(0.0, -0.027, face - 0.0028), Vec3::new(0.016, 0.0036, 0.0028));
    plug(m, Vec3::new(0.022, 0.016, face - 0.0028), Vec3::new(0.0045, 0.0045, 0.0028));
    let wire_end = |x: f32| Vec3::new(x, -0.027, face - 0.003);

    // Focus lead from the flyback to its own plug.
    let f = Vec3::new(0.022, 0.016, face - 0.003);
    m.cable(&[fly_top + Vec3::new(-0.03, -0.03, -0.01), fly_top + Vec3::new(-0.05, 0.03, -0.03), f + Vec3::new(0.03, 0.0, -0.006), f], 0.0019, 8, false, mat::RUBBER);

    // Heater and cathode wires from a plug on the main board.
    // The board ends before the neck does, so this plug sits near its rear edge.
    let base = Vec3::new(-0.05, board_y + 0.0034, m.board.2 + 0.012);
    plug(m, base + Vec3::new(0.0075, 0.0, 0.0), Vec3::new(0.0125, 0.0034, 0.0028));
    m.board_plugs.push(base + Vec3::new(0.0075, 0.0, 0.0));
    for (i, tone) in [mat::RED, mat::WHITE, mat::RUBBER, mat::BROWN].iter().enumerate() {
        let d = i as f32 * 0.005;
        let a = base + Vec3::new(d, 0.0, 0.0);
        let e = wire_end(-0.0075 + d);
        m.cable(&[a, a + Vec3::new(0.0, 0.04, -0.02), e + Vec3::new(-0.008, -0.012, -0.014), e], 0.0012, 6, false, *tone);
    }

    // Yoke coils from the terminal block to a plug on the main board.
    let socket = Vec3::new(-0.02, board_y + 0.0034, terminals.z - 0.03);
    plug(m, socket + Vec3::new(0.009, 0.0, 0.0), Vec3::new(0.014, 0.0034, 0.0028));
    m.board_plugs.push(socket + Vec3::new(0.009, 0.0, 0.0));
    for (i, tone) in [mat::RED, mat::RUBBER, mat::WHITE, mat::BROWN].iter().enumerate() {
        let d = i as f32 * 0.006;
        let a = terminals + Vec3::new(-0.009 + d, -0.004, 0.0);
        let e = socket + Vec3::new(d, 0.0, 0.0);
        m.cable(&[a, a + Vec3::new(0.0, -0.02, -0.006), e + Vec3::new(0.0, 0.025, 0.012), e], 0.0012, 6, false, *tone);
    }

    // Earth braid held to the graphite by a steel clip, down to the main board.
    let a = Vec3::new(-hx * 0.34, hy * 0.72, -0.1);
    m.oriented(a, Vec3::X * 0.01, Vec3::Y * 0.0009, Vec3::new(0.0, -0.3, 1.0).normalize() * 0.006, mat::STEEL);
    let e = Vec3::new(-hx * 0.5, board_y + 0.0034, -0.12);
    plug(m, e, Vec3::new(0.004, 0.0034, 0.004));
    m.board_plugs.push(e);
    m.cable(&[a, a + Vec3::new(-0.09, -0.02, -0.04), a + Vec3::new(-0.13, -0.14, -0.05), e], 0.0016, 6, false, mat::RUBBER);
}

fn speakers(m: &mut Model, t: &TubeParams, c: &Cabinet) {
    let (gx, gy, _, gh) = grille(t, c);
    let z = t.glass_thickness + c.lip_depth - 0.0045;
    let r = (gh + 0.006).min(0.05);
    for s in [-1.0f32, 1.0] {
        let o = Vec3::new(s * gx, gy, z);
        m.lathe(o, -Vec3::Z, &[(0.0, r), (0.003, r), (0.0035, r * 0.9), (0.03, r * 0.34), (0.034, r * 0.3)], 28, mat::CONE, false);
        m.lathe(o, -Vec3::Z, &[(0.0, r * 1.06), (0.004, r * 1.06), (0.03, r * 0.5), (0.036, r * 0.5)], 12, mat::STEEL, true);
        m.lathe(o - Vec3::Z * 0.036, -Vec3::Z, &[(0.0, r * 0.62), (0.014, r * 0.62)], 22, mat::FERRITE, true);
    }
}

/// Speaker grille position: centre x, centre y, half width, half height.
pub fn grille(t: &TubeParams, c: &Cabinet) -> (f32, f32, f32, f32) {
    let (half_w, _, bottom, _) = panel(t, c);
    let seam = seam_y(t, c);
    let gh = ((seam - bottom) * 0.5 - 0.009).max(0.006);
    let gw = (half_w * 0.2).max(0.02);
    (half_w - gw - 0.016, (seam + bottom) * 0.5, gw, gh)
}

/// Height of the seam between the frame and the control strip.
pub fn seam_y(t: &TubeParams, c: &Cabinet) -> f32 {
    -(t.height() * 0.5 + c.lip_flare + 0.030)
}

/// The power button on the control strip, just inside the right speaker grille: a rectangular
/// key with rounded corners, nearly flush with the panel. Centre x and y, half width, half
/// height, and the height of its face.
pub fn power_button(t: &TubeParams, c: &Cabinet) -> (f32, f32, f32, f32, f32) {
    let (gx, gy, gw, gh) = grille(t, c);
    let (hw, hh) = (0.011, (gh * 0.4).clamp(0.008, 0.013));
    (gx - gw - 0.012 - hw, gy, hw, hh, panel_face(t, c) + POWER_PROUD)
}

/// The front panel's outer face, where things on it sit (the lettering, the power key).
fn panel_face(t: &TubeParams, c: &Cabinet) -> f32 {
    t.glass_thickness + c.lip_depth + 0.0004
}

/// How far the power key's face stands out of the panel's face.
const POWER_PROUD: f32 = 0.0006;
/// Corner radius of the power key, and the width of the seam round it.
const POWER_CORNER: f32 = 0.0025;
const POWER_SEAM: f32 = 0.0007;

/// Points round a rounded rectangle centred at (x, y), at height z.
fn key_outline(m: &mut Model, x: f32, y: f32, hw: f32, hh: f32, r: f32, z: f32) -> u32 {
    const PER_CORNER: u32 = 6;
    let base = m.mesh.vertices.len() as u32;
    let corners = [(hw - r, hh - r, 0.0f32), (-(hw - r), hh - r, 0.25), (-(hw - r), -(hh - r), 0.5), (hw - r, -(hh - r), 0.75)];
    for (cx, cy, turn) in corners {
        for i in 0..=PER_CORNER {
            let a = (turn + 0.25 * i as f32 / PER_CORNER as f32) * std::f32::consts::TAU;
            m.vert(Vec3::new(x + cx + r * a.cos(), y + cy + r * a.sin(), z));
        }
    }
    base
}
const RECT_POINTS: u32 = 4 * 7;

/// A flat rectangular key with rounded corners, in a narrow dark seam, as on the reference set.
fn power_button_model(m: &mut Model, t: &TubeParams, c: &Cabinet) {
    let (x, y, hw, hh, top) = power_button(t, c);
    let face = panel_face(t, c);
    let below = face - 0.0009;
    // The seam: a dark band just proud of the face, a little larger than the key.
    let (sw, sh, sr) = (hw + POWER_SEAM, hh + POWER_SEAM, POWER_CORNER + POWER_SEAM);
    let seam = face + 0.00008;
    let a = key_outline(m, x, y, sw, sh, sr, below);
    let b = key_outline(m, x, y, sw, sh, sr, seam);
    m.bridge(a, b, RECT_POINTS, mat::RUBBER);
    let c_ = key_outline(m, x, y, sw, sh, sr, seam);
    m.fan(c_, RECT_POINTS, Vec3::new(x, y, seam), mat::RUBBER);
    // The key: straight sides, and a flat face with its own vertices so its edge stays crisp.
    let a = key_outline(m, x, y, hw, hh, POWER_CORNER, below);
    let b = key_outline(m, x, y, hw, hh, POWER_CORNER, top);
    m.bridge(a, b, RECT_POINTS, mat::POWER);
    let c_ = key_outline(m, x, y, hw, hh, POWER_CORNER, top);
    m.fan(c_, RECT_POINTS, Vec3::new(x, y, top), mat::POWER);
}

/// The name on the panel, in raised metal, in the band above the seam.
fn front_lettering(m: &mut Model, t: &TubeParams, c: &Cabinet) {
    let cap = 0.0105;
    let flat_top = -(t.height() * 0.5 + c.lip_flare + 0.010);
    let baseline = 0.5 * (flat_top + seam_y(t, c)) - cap * 0.5 + 0.0024;
    m.lettering(0.0, baseline, panel_face(t, c), cap, 0.0012, mat::BADGE);
}

/// Clear plastic: the rear shell with its screw wells, and the neck glass.
pub fn shell(t: &TubeParams, c: &Cabinet, yoke_z: f32, yoke_w: f32) -> Model {
    let l = layout(t, c);
    let mut m = Model::default();
    skin(&mut m, &l);
    locating_rim(&mut m, &l);
    bosses(&mut m, &l);
    // Glass neck around the gun.
    let z_neck = neck_join(yoke_z, yoke_w) + 0.012;
    m.lathe(Vec3::new(0.0, 0.0, l.z_neck_end + 0.002), Vec3::Z, &[(0.0, 0.003), (0.012, NECK_R - 0.002), (0.016, NECK_R), (z_neck - l.z_neck_end, NECK_R)], 40, mat::NECK, false);
    m
}

/// Outline of the shell along its length, front to back:
/// (z, half width, top inset, bottom inset, corner radius).
fn stations(l: &Layout) -> Vec<(f32, f32, f32, f32, f32)> {
    let (hw, top, bot, zj) = (l.half_w, l.top, l.bottom, l.z_joint);
    let hh = (top - bot) * 0.5;
    let (zs, zb) = (l.z_step, l.z_back);
    let span = zb - zs;
    let inset = 0.004;
    let mut stations: Vec<(f32, f32, f32, f32, f32)> = vec![
        (zj + 0.004, hw - inset, inset, inset, 0.018),
        (zj - 0.002, hw - inset, inset, inset, 0.018),
        (zs + 0.02, hw - 0.012, 0.012, 0.006, 0.022),
        (zs + 0.006, hw - 0.015, 0.016, 0.006, 0.024),
        (zs - 0.002, hw - 0.022, 0.024, 0.006, 0.03),
        (zs - 0.009, hw * 0.83, hh * 0.2, 0.006, 0.042),
        (zs - 0.016, hw * 0.79, hh * 0.25, 0.006, 0.05),
    ];
    for i in 1..=9 {
        let f = i as f32 / 9.0;
        let z = zs - 0.016 + (span + 0.016) * 0.93 * f;
        stations.push((z, hw * (0.79 - 0.2 * f), hh * (0.25 + 0.3 * f), 0.006 + 0.022 * f * f, 0.05 + 0.03 * f));
    }
    // The back rounds over and closes.
    let &(z_last, w_last, a_last, b_last, r_last) = stations.last().unwrap();
    let (mid, half) = ((top - a_last + bot + b_last) * 0.5, (top - a_last - bot - b_last) * 0.5);
    for (f, k) in [(0.42, 0.985), (0.78, 0.93), (1.0, 0.84)] {
        let (w, h) = (w_last * k, half * k);
        stations.push((z_last + (zb - z_last) * f, w, top - (mid + h), (mid - h) - bot, r_last));
    }
    stations
}

/// True when p is inside the casing by at least `margin`.
pub fn inside(l: &Layout, p: Vec3, margin: f32) -> bool {
    if p.z > l.z_joint - 0.002 {
        return p.x.abs() < l.half_w - margin && p.y < l.top - margin && p.y > l.bottom + margin;
    }
    let s = stations(l);
    let Some(i) = s.windows(2).position(|w| p.z <= w[0].0 && p.z >= w[1].0) else { return false };
    let (a, b) = (s[i], s[i + 1]);
    let f = (p.z - a.0) / (b.0 - a.0).min(-1e-6);
    let mix = |x: f32, y: f32| x + (y - x) * f;
    let (w, t, u, r) = (mix(a.1, b.1), mix(a.2, b.2), mix(a.3, b.3), mix(a.4, b.4));
    let (y_top, y_bot) = (l.top - t, l.bottom + u);
    let (h, mid) = ((y_top - y_bot) * 0.5, (y_top + y_bot) * 0.5);
    let r = r.min(h * 0.9).min(w * 0.9);
    let q = glam::Vec2::new(p.x.abs() - w + r, (p.y - mid).abs() - h + r);
    q.max(glam::Vec2::ZERO).length() + q.x.max(q.y).min(0.0) - r < -margin
}

fn skin(m: &mut Model, l: &Layout) {
    let (top, bot) = (l.top, l.bottom);
    let stations = stations(l);
    let outline_size = rounded_rect(1.0, 1.0, 0.2, 8).len() as u32;
    let base = m.mesh.vertices.len() as u32;
    for &(z, w, a, b, r) in &stations {
        let h = (top - a - (bot + b)) * 0.5;
        let y_c = (top - a + bot + b) * 0.5;
        for (x, y) in rounded_rect(w, h, r.min(h * 0.9).min(w * 0.9), 8) {
            m.vert(Vec3::new(x, y + y_c, z));
        }
    }
    for r in 0..stations.len() as u32 - 1 {
        m.bridge(base + r * outline_size, base + (r + 1) * outline_size, outline_size, mat::CLEAR);
    }
    let last = base + (stations.len() as u32 - 1) * outline_size;
    let &(z, _, a, b, _) = stations.last().unwrap();
    m.fan(last, outline_size, Vec3::new(0.0, (top - a + bot + b) * 0.5, z - 0.002), mat::CLEAR);
}

fn locating_rim(m: &mut Model, l: &Layout) {
    // Locating rim where the shell meets the front panel.
    let (w, h) = (l.half_w - l.wall * 3.0, (l.top - l.bottom) * 0.5 - l.wall * 3.0);
    let outline = rounded_rect(w, h, 0.018, 8);
    let n = outline.len() as u32;
    let base = m.mesh.vertices.len() as u32;
    let cy = (l.top + l.bottom) * 0.5;
    for z in [l.z_joint + 0.018, l.z_joint - 0.012] {
        for &(x, y) in &outline {
            m.vert(Vec3::new(x, y + cy, z));
        }
    }
    m.bridge(base, base + n, n, mat::CLEAR);
}

/// Screw wells in the shoulder of the shell: where the wide front part steps in.
/// Each is a long tube running forward to a post on the front panel, with its
/// screw down at the bottom of the well. Returns x, and the y of the upper and
/// lower pairs.
pub fn screw_wells(l: &Layout) -> (f32, f32, f32) {
    (l.half_w * 0.9, l.top - (l.top - l.bottom) * 0.07, l.bottom + 0.05)
}

/// Well mouth and far end.
fn posts(l: &Layout) -> [(Vec3, Vec3); 4] {
    let (x, up, low) = screw_wells(l);
    let (a, b) = (l.z_step + 0.006, l.z_joint + 0.014);
    [
        (Vec3::new(x, up, a), Vec3::new(x, up, b)),
        (Vec3::new(-x, up, a), Vec3::new(-x, up, b)),
        (Vec3::new(x, low, a), Vec3::new(x, low, b)),
        (Vec3::new(-x, low, a), Vec3::new(-x, low, b)),
    ]
}

fn bosses(m: &mut Model, l: &Layout) {
    for (a, b) in posts(l) {
        let d = (b - a).normalize();
        let len = (b - a).length();
        // Outer wall of the well, tapering, with a cone where it seats on the panel.
        m.lathe(a, d, &[(0.0, 0.0105), (0.006, 0.0088), (0.02, 0.0070), (len * 0.7, 0.0058), (len - 0.016, 0.0052), (len - 0.004, 0.0026), (len, 0.0019)], 18, mat::CLEAR, false);
        // Bore the screwdriver goes down.
        m.lathe(a, d, &[(0.0, 0.0044), (0.012, 0.0036), (0.034, 0.0034)], 14, mat::CLEAR, true);
    }
}

/// Metal screws at the bottom of the wells. Part of the opaque model.
fn screws(m: &mut Model, l: &Layout) {
    for (a, b) in posts(l) {
        let d = (b - a).normalize();
        let len = (b - a).length();
        m.lathe(a + d * 0.034, d, &[(0.0, 0.0034), (0.0014, 0.0034), (0.0032, 0.0020), (len - 0.034 + 0.018, 0.0018)], 12, mat::STEEL, false);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set() -> (TubeParams, Cabinet, Layout, f32, f32) {
        let (t, c) = (TubeParams::default(), Cabinet::default());
        let l = layout(&t, &c);
        let (z, w) = (-t.throw(), t.yoke_length * 0.5);
        (t, c, l, z, w)
    }

    /// Nothing inside the set may poke through the casing.
    #[test]
    fn every_part_stays_inside_the_casing() {
        let (t, c, l, z, w) = set();
        let parts = interior(&t, &c, z, w, z - t.lens_to_yoke);
        let mut outside = 0;
        for v in &parts.mesh.vertices {
            if !inside(&l, Vec3::from(*v), 0.0005) {
                outside += 1;
                println!("outside: {v:?}");
            }
        }
        assert_eq!(outside, 0);
    }

    /// A plug that is meant to be on the main board has to be over the board.
    #[test]
    fn plugs_sit_on_the_board() {
        let (t, c, _, z, w) = set();
        let parts = interior(&t, &c, z, w, z - t.lens_to_yoke);
        let (half, front, rear) = parts.board;
        assert_eq!(parts.board_plugs.len(), 3);
        for p in &parts.board_plugs {
            assert!(p.x.abs() + 0.014 < half && p.z < front && p.z > rear + 0.003, "{p:?} off the board {:?}", parts.board);
        }
    }

    /// The shell's own wells, rim and neck glass stay within its skin.
    #[test]
    fn shell_parts_stay_inside_the_skin() {
        let (t, c, l, z, w) = set();
        let mut skin_only = Model::default();
        skin(&mut skin_only, &l);
        let whole = shell(&t, &c, z, w);
        let mut outside = 0;
        for v in &whole.mesh.vertices[skin_only.mesh.vertices.len()..] {
            if !inside(&l, Vec3::from(*v), 0.0) {
                outside += 1;
                println!("outside: {v:?}");
            }
        }
        assert_eq!(outside, 0);
    }
}

impl Model {
    /// Appends another model.
    pub fn add(&mut self, o: &Model) {
        let base = self.mesh.vertices.len() as u32;
        self.mesh.vertices.extend_from_slice(&o.mesh.vertices);
        self.mesh.indices.extend(o.mesh.indices.iter().map(|i| i + base));
        self.mats.extend_from_slice(&o.mats);
    }
}
