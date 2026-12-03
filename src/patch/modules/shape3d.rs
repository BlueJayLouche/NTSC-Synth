//! 3D shape: the pictures at the inputs mapped onto a shape in 3D — a plane,
//! a cube (one picture per face: six RGB inputs), a sphere, a cylinder, a
//! pyramid or a torus — turned (X / Y / Z rotation, and spin speeds),
//! moved (X / Y / Z position), sized and stretched, seen through a
//! perspective or orthographic camera, lit (a directional light: diffuse,
//! ambient, shine) and composited over the BG inputs. Key: the shape's
//! matte.
//!
//! Rendering: one ray per output sample (optionally 2×2 supersampled),
//! intersected with the shape analytically (planes, slabs, quadrics; the
//! torus by its quartic, solved inside its bounding sphere).
//!
//! Faces: 1 front, 2 right, 3 back, 4 left, 5 top, 6 bottom (cube); plane:
//! 1 front, 2 back; cylinder: 1 side, 2 top, 3 bottom; pyramid: 1–4 sides
//! (front, right, back, left), 5 base; sphere and torus: face 1 wrapped
//! around. A face whose input is not patched shows face 1's picture (or
//! black, or an orientation grid).

use super::digital::{picfx_with, Effect, FxCtx, Img};
use super::{turn_rad, Phase};
use crate::patch::{port, Category, Module, Port};
use crate::stage::Param;
use rayon::prelude::*;

pub const SHAPES: &[&str] = &["Plane", "Cube", "Sphere", "Cylinder", "Pyramid", "Torus"];
pub const PROJ: &[&str] = &["Perspective", "Orthographic"];
pub const ASPECTS: &[&str] = &["4:3", "16:9"];
pub const BACKFACES: &[&str] = &["Show (face 2 on a plane)", "Hide"];
pub const UNPATCHED: &[&str] = &["Face 1's picture", "Black", "Orientation grid"];
pub const BGS: &[&str] = &["BG inputs (black if unpatched)", "Black", "Face 1's picture"];
pub const QUALITY: &[&str] = &["1 sample", "Supersampled 2×2"];

// parameter indices (all listed: the order of `params()`)
#[allow(dead_code)]
mod ix {
    pub const SHAPE: usize = 0;
    pub const THICK: usize = 1;
    pub const CYL_H: usize = 2;
    pub const BACK: usize = 3;
    pub const RX: usize = 4;
    pub const RY: usize = 5;
    pub const RZ: usize = 6;
    pub const SPX: usize = 7;
    pub const SPY: usize = 8;
    pub const SPZ: usize = 9;
    pub const PX: usize = 10;
    pub const PY: usize = 11;
    pub const PZ: usize = 12;
    pub const SIZE: usize = 13;
    pub const SX: usize = 14;
    pub const SY: usize = 15;
    pub const SZ: usize = 16;
    pub const PROJ: usize = 17;
    pub const FOV: usize = 18;
    pub const DIST: usize = 19;
    pub const ASPECT: usize = 20;
    pub const TILE_U: usize = 21;
    pub const TILE_V: usize = 22;
    pub const SCROLL_U: usize = 23;
    pub const SCROLL_V: usize = 24;
    pub const UNPATCHED: usize = 25;
    pub const BORDER: usize = 26;
    pub const BORDER_L: usize = 27;
    pub const LIGHT: usize = 28;
    pub const AZ: usize = 29;
    pub const EL: usize = 30;
    pub const AMBIENT: usize = 31;
    pub const SHINE: usize = 32;
    pub const DEPTH: usize = 33;
    pub const BG: usize = 34;
    pub const QUALITY: usize = 35;
}

fn params() -> Vec<Param> {
    vec![
        Param::choice("shape", "Shape", SHAPES, 1).in_group("Shape"),
        Param::float("thick", "Torus thickness", 0.05, 0.95, 0.35, "").in_group("Shape"),
        Param::log("cyl_h", "Cylinder height", 0.1, 4.0, 1.0, "").in_group("Shape"),
        Param::choice("back", "Back faces", BACKFACES, 0).in_group("Shape"),
        Param::float("rx", "Rotate X", -180.0, 180.0, 20.0, "°").in_group("Rotation"),
        Param::float("ry", "Rotate Y", -180.0, 180.0, -30.0, "°").in_group("Rotation"),
        Param::float("rz", "Rotate Z", -180.0, 180.0, 0.0, "°").in_group("Rotation"),
        Param::float("spin_x", "Spin X", -360.0, 360.0, 0.0, "°/s").in_group("Rotation"),
        Param::float("spin_y", "Spin Y", -360.0, 360.0, 0.0, "°/s").in_group("Rotation"),
        Param::float("spin_z", "Spin Z", -360.0, 360.0, 0.0, "°/s").in_group("Rotation"),
        Param::float("pos_x", "Position X", -3.0, 3.0, 0.0, "").in_group("Position"),
        Param::float("pos_y", "Position Y", -3.0, 3.0, 0.0, "").in_group("Position"),
        Param::float("pos_z", "Position Z", -20.0, 3.0, 0.0, "").in_group("Position"),
        Param::log("size", "Size", 0.1, 5.0, 0.8, "").in_group("Position"),
        Param::log("sx", "Stretch X", 0.25, 4.0, 1.0, "×").in_group("Position"),
        Param::log("sy", "Stretch Y", 0.25, 4.0, 1.0, "×").in_group("Position"),
        Param::log("sz", "Stretch Z", 0.25, 4.0, 1.0, "×").in_group("Position"),
        Param::choice("proj", "Projection", PROJ, 0).in_group("Camera"),
        Param::float("fov", "Field of view", 5.0, 120.0, 40.0, "°").in_group("Camera"),
        Param::log("dist", "Camera distance", 1.5, 30.0, 4.0, "").in_group("Camera"),
        Param::choice("aspect", "Picture aspect", ASPECTS, 0).in_group("Camera"),
        Param::int("tile_u", "Texture repeats across", 1, 8, 1).in_group("Texture"),
        Param::int("tile_v", "Texture repeats down", 1, 8, 1).in_group("Texture"),
        Param::float("scroll_u", "Texture scroll across", -2.0, 2.0, 0.0, "/s").in_group("Texture"),
        Param::float("scroll_v", "Texture scroll down", -2.0, 2.0, 0.0, "/s").in_group("Texture"),
        Param::choice("unpatched", "Unpatched faces", UNPATCHED, 0).in_group("Texture"),
        Param::float("border", "Face border", 0.0, 0.25, 0.0, "").in_group("Texture"),
        Param::float("border_l", "Border brightness", 0.0, 1.0, 1.0, "").in_group("Texture"),
        Param::float("light", "Lighting", 0.0, 1.0, 0.6, "").in_group("Light"),
        Param::float("az", "Light azimuth", -180.0, 180.0, -35.0, "°").in_group("Light"),
        Param::float("el", "Light elevation", -90.0, 90.0, 35.0, "°").in_group("Light"),
        Param::float("ambient", "Ambient", 0.0, 1.0, 0.35, "").in_group("Light"),
        Param::float("shine", "Shine", 0.0, 1.0, 0.15, "").in_group("Light"),
        Param::float("depth", "Depth fade", 0.0, 1.0, 0.0, "").in_group("Light"),
        Param::choice("bg", "Background", BGS, 0).in_group("Output"),
        Param::choice("quality", "Quality", QUALITY, 0).in_group("Output"),
    ]
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct V3(f64, f64, f64);

impl V3 {
    #[inline(always)]
    fn dot(self, o: V3) -> f64 {
        self.0 * o.0 + self.1 * o.1 + self.2 * o.2
    }
    #[inline(always)]
    fn add(self, o: V3) -> V3 {
        V3(self.0 + o.0, self.1 + o.1, self.2 + o.2)
    }
    #[inline(always)]
    fn sub(self, o: V3) -> V3 {
        V3(self.0 - o.0, self.1 - o.1, self.2 - o.2)
    }
    #[inline(always)]
    fn mul(self, k: f64) -> V3 {
        V3(self.0 * k, self.1 * k, self.2 * k)
    }
    #[inline(always)]
    fn len(self) -> f64 {
        self.dot(self).sqrt()
    }
    #[inline(always)]
    fn norm(self) -> V3 {
        let l = self.len();
        if l > 0.0 {
            self.mul(1.0 / l)
        } else {
            self
        }
    }
}

/// Row-major 3×3 rotation.
#[derive(Clone, Copy, Debug)]
struct M3([f64; 9]);

impl M3 {
    /// Rz · Rx · Ry (radians): Y first (a turntable turn about the shape's
    /// own vertical axis), then X (the tilt towards the camera), then Z
    /// (roll) — a tilted shape spinning about Y keeps its tilt.
    fn euler(x: f64, y: f64, z: f64) -> M3 {
        let (sx, cx) = x.sin_cos();
        let (sy, cy) = y.sin_cos();
        let (sz, cz) = z.sin_cos();
        let rx = M3([1.0, 0.0, 0.0, 0.0, cx, -sx, 0.0, sx, cx]);
        let ry = M3([cy, 0.0, sy, 0.0, 1.0, 0.0, -sy, 0.0, cy]);
        let rz = M3([cz, -sz, 0.0, sz, cz, 0.0, 0.0, 0.0, 1.0]);
        rz.mul(&rx).mul(&ry)
    }
    fn mul(&self, o: &M3) -> M3 {
        let (a, b) = (&self.0, &o.0);
        let mut m = [0.0; 9];
        for r in 0..3 {
            for c in 0..3 {
                m[r * 3 + c] = a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
            }
        }
        M3(m)
    }
    #[inline(always)]
    fn apply(&self, v: V3) -> V3 {
        let m = &self.0;
        V3(m[0] * v.0 + m[1] * v.1 + m[2] * v.2, m[3] * v.0 + m[4] * v.1 + m[5] * v.2, m[6] * v.0 + m[7] * v.1 + m[8] * v.2)
    }
    /// The transpose (the inverse of a rotation).
    #[inline(always)]
    fn apply_t(&self, v: V3) -> V3 {
        let m = &self.0;
        V3(m[0] * v.0 + m[3] * v.1 + m[6] * v.2, m[1] * v.0 + m[4] * v.1 + m[7] * v.2, m[2] * v.0 + m[5] * v.1 + m[8] * v.2)
    }
}

/// A ray hit, in object space: distance along the (object-space) ray,
/// face (0-based), texture (u, v) and the object-space normal.
#[derive(Clone, Copy, Debug)]
struct Hit {
    t: f64,
    face: usize,
    u: f64,
    v: f64,
    n: V3,
}

const S5: f64 = 0.447_213_595_499_957_9; // 1 / √5
/// The pyramid's planes (outward normal, offset, face): base, front, right, back,
/// left (apex (0, 1, 0), base y = −1, |x|, |z| ≤ 1).
const PYR: [(V3, f64, usize); 5] = [
    (V3(0.0, -1.0, 0.0), 1.0, 4),
    (V3(0.0, S5, 2.0 * S5), S5, 0),
    (V3(2.0 * S5, S5, 0.0), S5, 1),
    (V3(0.0, S5, -2.0 * S5), S5, 2),
    (V3(-2.0 * S5, S5, 0.0), S5, 3),
];

/// Texture (u, v) on a box / pyramid face seen from outside (upright).
#[inline(always)]
fn face_uv(face: usize, p: V3, pyramid: bool) -> (f64, f64) {
    let (x, y, z) = (p.0, p.1, p.2);
    if pyramid && face == 4 {
        return ((x + 1.0) * 0.5, (1.0 - z) * 0.5);
    }
    match face {
        0 => ((x + 1.0) * 0.5, (1.0 - y) * 0.5),
        1 => ((1.0 - z) * 0.5, (1.0 - y) * 0.5),
        2 => ((1.0 - x) * 0.5, (1.0 - y) * 0.5),
        3 => ((z + 1.0) * 0.5, (1.0 - y) * 0.5),
        4 => ((x + 1.0) * 0.5, (z + 1.0) * 0.5),
        _ => ((x + 1.0) * 0.5, (1.0 - z) * 0.5),
    }
}

/// First hit of a convex polyhedron (half-spaces n·p ≤ d): the face the
/// ray enters by, or (the camera inside) the face it leaves by.
#[inline]
fn convex(o: V3, d: V3, planes: &[(V3, f64, usize)], pyramid: bool) -> Option<Hit> {
    let (mut t0, mut t1) = (f64::MIN, f64::MAX);
    let mut hit = (V3(0.0, 0.0, 0.0), 0usize);
    let mut leave = (V3(0.0, 0.0, 0.0), 0usize);
    for &(n, off, face) in planes {
        let den = n.dot(d);
        let dist = off - n.dot(o);
        if den.abs() < 1e-12 {
            if dist < 0.0 {
                return None;
            }
            continue;
        }
        let t = dist / den;
        if den < 0.0 {
            if t > t0 {
                t0 = t;
                hit = (n, face);
            }
        } else if t < t1 {
            t1 = t;
            leave = (n, face);
        }
        if t0 > t1 {
            return None;
        }
    }
    let (t, (n, face)) = if t0 > 1e-9 {
        (t0, hit)
    } else if t1 > 1e-9 && t1 < f64::MAX {
        // inside: the inner side of the face ahead
        (t1, leave)
    } else {
        return None;
    };
    let p = o.add(d.mul(t));
    let (u, v) = face_uv(face, p, pyramid);
    Some(Hit { t, face, u, v, n })
}

/// First hit of the cube |x|, |y|, |z| ≤ 1 (slabs): the face the ray
/// enters by, or (the camera inside) the face it leaves by.
#[inline]
fn cube(o: V3, d: V3) -> Option<Hit> {
    let (mut t0, mut t1, mut ax, mut ax1) = (f64::MIN, f64::MAX, 0usize, 0usize);
    for (k, (oc, dc)) in [(o.0, d.0), (o.1, d.1), (o.2, d.2)].into_iter().enumerate() {
        let ic = 1.0 / dc;
        let (a, b) = ((-1.0 - oc) * ic, (1.0 - oc) * ic);
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        if lo > t0 {
            t0 = lo;
            ax = k;
        }
        if hi < t1 {
            t1 = hi;
            ax1 = k;
        }
    }
    if t0 > t1 || !t0.is_finite() || !t1.is_finite() {
        return None;
    }
    let (t, ax) = if t0 > 1e-9 {
        (t0, ax)
    } else if t1 > 1e-9 {
        (t1, ax1)
    } else {
        return None;
    };
    let p = o.add(d.mul(t));
    let (face, n) = match ax {
        0 if p.0 > 0.0 => (1, V3(1.0, 0.0, 0.0)),
        0 => (3, V3(-1.0, 0.0, 0.0)),
        1 if p.1 > 0.0 => (4, V3(0.0, 1.0, 0.0)),
        1 => (5, V3(0.0, -1.0, 0.0)),
        _ if p.2 > 0.0 => (0, V3(0.0, 0.0, 1.0)),
        _ => (2, V3(0.0, 0.0, -1.0)),
    };
    let (u, v) = face_uv(face, p, false);
    Some(Hit { t, face, u, v, n })
}

/// Both real roots of a t² + b t + c, ordered (None: complex, or a ≈ 0).
#[inline(always)]
fn quad_roots(a: f64, b: f64, c: f64) -> Option<(f64, f64)> {
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 || a.abs() < 1e-15 {
        return None;
    }
    let s = disc.sqrt();
    let q = -0.5 * (b + b.signum() * s);
    let (r1, r2) = (q / a, if q != 0.0 { c / q } else { -b / a });
    Some((r1.min(r2), r1.max(r2)))
}

/// Real roots of x⁴ + b x³ + c x² + d x + e (Ferrari: depressed quartic,
/// resolvent cubic, two quadratics); up to four, unsorted.
fn quartic_roots(b: f64, c: f64, d: f64, e: f64) -> ([f64; 4], usize) {
    let mut out = [0.0; 4];
    let mut n = 0;
    let b4 = b * 0.25;
    let bb = b * b;
    // x = y − b/4: y⁴ + p y² + q y + r
    let p = c - 0.375 * bb;
    let q = d - 0.5 * b * c + 0.125 * bb * b;
    let r = e - 0.25 * b * d + 0.0625 * bb * c - 3.0 / 256.0 * bb * bb;
    let mut push = |y: f64| {
        if n < 4 {
            out[n] = y - b4;
            n += 1;
        }
    };
    if q.abs() < 1e-14 {
        // biquadratic: y² = (−p ± √(p² − 4r)) / 2
        let disc = p * p - 4.0 * r;
        if disc >= 0.0 {
            let s = disc.sqrt();
            for z in [(-p + s) * 0.5, (-p - s) * 0.5] {
                if z >= 0.0 {
                    let y = z.sqrt();
                    push(y);
                    push(-y);
                }
            }
        }
        return (out, n);
    }
    // resolvent cubic m³ + p m² + (p²/4 − r) m − q²/8 = 0: its largest root
    // (> 0 since q ≠ 0)
    let m = cubic_max_root(p, 0.25 * p * p - r, -0.125 * q * q);
    if m <= 0.0 {
        return (out, n);
    }
    let s2 = (2.0 * m).sqrt();
    let t = q / (2.0 * s2);
    // y² + s2 y + (p/2 + m − t) = 0 and y² − s2 y + (p/2 + m + t) = 0
    for (sb, cc) in [(s2, 0.5 * p + m - t), (-s2, 0.5 * p + m + t)] {
        let disc = sb * sb - 4.0 * cc;
        if disc >= 0.0 {
            let sq = disc.sqrt();
            push((-sb + sq) * 0.5);
            push((-sb - sq) * 0.5);
        }
    }
    (out, n)
}

/// The largest real root of m³ + a m² + b m + c.
fn cubic_max_root(a: f64, b: f64, c: f64) -> f64 {
    let a3 = a / 3.0;
    let p = b - a * a3;
    let q = 2.0 * a3 * a3 * a3 - a3 * b + c;
    let disc = 0.25 * q * q + p * p * p / 27.0;
    let m = if disc > 0.0 {
        let s = disc.sqrt();
        (-0.5 * q + s).cbrt() + (-0.5 * q - s).cbrt()
    } else {
        // three real roots: the trigonometric form, the largest
        let r = (-p / 3.0).max(0.0).sqrt();
        let phi = if r > 0.0 { (-0.5 * q / (r * r * r)).clamp(-1.0, 1.0).acos() } else { 0.0 };
        2.0 * r * (phi / 3.0).cos()
    } - a3;
    // a Newton step for the rounding of the closed forms
    let f = ((m + a) * m + b) * m + c;
    let df = (3.0 * m + 2.0 * a) * m + b;
    if df.abs() > 1e-300 { m - f / df } else { m }
}

/// Ray o + s·d (s > 0) against the torus around z: ring radius `rr`, tube
/// radius `r`. The quartic in the ray's distance from where it enters the
/// bounding sphere (small numbers: accurate), its smallest positive root
/// polished by Newton steps; a camera inside the tube sees where the ray
/// leaves it.
fn torus_hit(o: V3, d: V3, rr: f64, r: f64) -> Option<Hit> {
    let dl = d.len();
    let dn = d.mul(1.0 / dl);
    let (b0, b1) = quad_roots(1.0, 2.0 * o.dot(dn), o.dot(o) - (rr + r) * (rr + r))?;
    if b1 <= 0.0 {
        return None;
    }
    let t0 = b0.max(0.0);
    let o2 = o.add(dn.mul(t0));
    // (|p|² + R² − r²)² = 4R²(px² + py²), p = o2 + t·dn, |dn| = 1
    let beta = o2.dot(dn);
    let gamma = o2.dot(o2) + rr * rr - r * r;
    let dxy = dn.0 * dn.0 + dn.1 * dn.1;
    let oxy = o2.0 * dn.0 + o2.1 * dn.1;
    let pxy = o2.0 * o2.0 + o2.1 * o2.1;
    let k = 4.0 * rr * rr;
    let (cb, cc, cd, ce) = (4.0 * beta, 4.0 * beta * beta + 2.0 * gamma - k * dxy, 4.0 * beta * gamma - 2.0 * k * oxy, gamma * gamma - k * pxy);
    let (roots, n) = quartic_roots(cb, cc, cd, ce);
    let f = |t: f64| (((t + cb) * t + cc) * t + cd) * t + ce;
    let df = |t: f64| ((4.0 * t + 3.0 * cb) * t + 2.0 * cc) * t + cd;
    let mut best: Option<f64> = None;
    for &t in &roots[..n] {
        // polish (the closed form loses digits near double roots)
        let mut t = t;
        for _ in 0..2 {
            let g = df(t);
            if g.abs() > 1e-300 {
                t -= f(t) / g;
            }
        }
        if t > 1e-9 && t + t0 <= b1 + 1e-9 && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    }
    let t = best? + t0;
    let p = o.add(dn.mul(t));
    let l = (p.0 * p.0 + p.1 * p.1).sqrt().max(1e-12);
    let ring = V3(p.0 / l * rr, p.1 / l * rr, 0.0);
    let n = p.sub(ring);
    let u = 0.5 + p.1.atan2(p.0) / std::f64::consts::TAU;
    let v = 0.5 + p.2.atan2(l - rr) / std::f64::consts::TAU;
    Some(Hit { t: t / dl, face: 0, u, v, n })
}

/// Everything the per-sample work needs for a frame.
struct Scene {
    shape: usize,
    rot: M3,
    centre: V3,
    /// 1 / the object's scale per axis.
    inv_s: V3,
    persp: bool,
    tanf: f64,
    aspect: f64,
    dist: f64,
    thick: f64,
    cyl_h: f64,
    back: bool,
    light: f64,
    ldir: V3,
    ambient: f64,
    shine: f64,
    depth: f64,
    /// Nearest / farthest the shape can be (depth fade).
    near: f64,
    far: f64,
    /// Object-space bounding sphere radius (rays that miss it skip the
    /// shape).
    bound: f64,
}

impl Scene {
    /// Object-space hit of the shape by object-space ray (o, d).
    fn hit(&self, o: V3, d: V3) -> Option<Hit> {
        use std::f64::consts::{PI, TAU};
        // the bounding sphere first (most rays miss a small shape)
        let (a, b, c) = (d.dot(d), 2.0 * o.dot(d), o.dot(o) - self.bound * self.bound);
        if b * b - 4.0 * a * c < 0.0 || (c > 0.0 && b > 0.0) {
            return None;
        }
        match self.shape {
            0 => {
                // plane z = 0, the picture's aspect (|x| ≤ aspect, |y| ≤ 1)
                if d.2.abs() < 1e-12 {
                    return None;
                }
                let t = -o.2 / d.2;
                if t <= 1e-9 {
                    return None;
                }
                let p = o.add(d.mul(t));
                let a = self.aspect;
                if p.0.abs() > a || p.1.abs() > 1.0 {
                    return None;
                }
                let front = d.2 < 0.0;
                if !front && !self.back {
                    return None;
                }
                let (u, v) = if front { ((p.0 / a + 1.0) * 0.5, (1.0 - p.1) * 0.5) } else { ((1.0 - p.0 / a) * 0.5, (1.0 - p.1) * 0.5) };
                Some(Hit { t, face: if front { 0 } else { 1 }, u, v, n: V3(0.0, 0.0, if front { 1.0 } else { -1.0 }) })
            }
            1 => cube(o, d),
            2 => {
                let (t0, t1) = quad_roots(d.dot(d), 2.0 * o.dot(d), o.dot(o) - 1.0)?;
                let t = if t0 > 1e-9 { t0 } else if t1 > 1e-9 { t1 } else { return None };
                let p = o.add(d.mul(t));
                let u = 0.5 + p.0.atan2(p.2) / TAU;
                let v = p.1.clamp(-1.0, 1.0).acos() / PI;
                Some(Hit { t, face: 0, u, v, n: p })
            }
            3 => {
                // side x² + z² = 1, |y| ≤ h; caps y = ±h
                let h = self.cyl_h;
                let mut best: Option<Hit> = None;
                if let Some((t0, t1)) = quad_roots(d.0 * d.0 + d.2 * d.2, 2.0 * (o.0 * d.0 + o.2 * d.2), o.0 * o.0 + o.2 * o.2 - 1.0) {
                    for t in [t0, t1] {
                        if t > 1e-9 {
                            let p = o.add(d.mul(t));
                            if p.1.abs() <= h {
                                best = Some(Hit { t, face: 0, u: 0.5 + p.0.atan2(p.2) / TAU, v: (h - p.1) / (2.0 * h), n: V3(p.0, 0.0, p.2) });
                                break;
                            }
                        }
                    }
                }
                if d.1.abs() > 1e-12 {
                    for (y, face, ny) in [(h, 1usize, 1.0), (-h, 2, -1.0)] {
                        let t = (y - o.1) / d.1;
                        if t > 1e-9 && best.is_none_or(|b| t < b.t) {
                            let p = o.add(d.mul(t));
                            if p.0 * p.0 + p.2 * p.2 <= 1.0 {
                                let v = if ny > 0.0 { (p.2 + 1.0) * 0.5 } else { (1.0 - p.2) * 0.5 };
                                best = Some(Hit { t, face, u: (p.0 + 1.0) * 0.5, v, n: V3(0.0, ny, 0.0) });
                            }
                        }
                    }
                }
                best
            }
            4 => convex(o, d, &PYR, true),
            _ => {
                // torus around z (facing the camera): the analytic quartic
                torus_hit(o, d, 1.0, self.thick)
            }
        }
    }
    /// (v0.8.159) The world-space ray of output position (px, py) (pixels of w × h) in three
    /// parts — the horizontal slope at column position px (of w): a column's alone, tabled
    /// once per frame (the former `ray`'s own expressions) —
    #[inline(always)]
    fn nx(&self, px: f64, w: usize) -> f64 {
        (2.0 * px / w as f64 - 1.0) * self.aspect * self.tanf
    }
    /// — the vertical slope at row position py (of h): a row's alone —
    #[inline(always)]
    fn ny(&self, py: f64, h: usize) -> f64 {
        (1.0 - 2.0 * py / h as f64) * self.tanf
    }
    /// — and the world-space ray of the slopes (nx, ny).
    #[inline(always)]
    fn ray_n(&self, nx: f64, ny: f64) -> (V3, V3) {
        if self.persp {
            (V3(0.0, 0.0, 0.0), V3(nx, ny, -1.0))
        } else {
            (V3(nx * self.dist, ny * self.dist, 0.0), V3(0.0, 0.0, -1.0))
        }
    }
}

/// (v0.8.159) `x.rem_euclid(1.0)` without its `fmod` call (a library call per hit, two per
/// pixel): for finite x, fmod(x, 1) is x − trunc(x) — exact (the fraction's bits of x; fmod is
/// exact by definition, on every platform) — with fmod's sign on a zero result (x's: −0 for
/// negative whole numbers and −0); then `rem_euclid`'s own step (+1 below 0). ±∞ and NaN go
/// to `rem_euclid` itself (the NaN a library's fmod gives differs between libraries).
/// Bit for bit the same (`tests::frac1_is_rem_euclid`).
#[inline(always)]
fn frac1(x: f64) -> f64 {
    if !x.is_finite() {
        return x.rem_euclid(1.0);
    }
    let mut r = x - x.trunc();
    if r == 0.0 {
        r = 0.0f64.copysign(x);
    }
    if r < 0.0 {
        r + 1.0
    } else {
        r
    }
}

/// A face picture: three planes.
type Tex<'a> = [&'a [f32]; 3];

#[inline(always)]
fn tex3(t: &Tex, w: usize, h: usize, u: f64, v: f64) -> [f32; 3] {
    let x = (u * w as f64 - 0.5).clamp(0.0, (w - 1) as f64);
    let y = (v * h as f64 - 0.5).clamp(0.0, (h - 1) as f64);
    let (x0, y0) = (x as usize, y as usize);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    let (fx, fy) = ((x - x0 as f64) as f32, (y - y0 as f64) as f32);
    let mut o = [0.0f32; 3];
    for c in 0..3 {
        let p = t[c];
        let a = p[y0 * w + x0] + fx * (p[y0 * w + x1] - p[y0 * w + x0]);
        let b = p[y1 * w + x0] + fx * (p[y1 * w + x1] - p[y1 * w + x0]);
        o[c] = a + fy * (b - a);
    }
    o
}

/// The orientation grid of face `k`: an 8 × 6 checker in the face's colour
/// with a bright top edge.
fn grid_tex(k: usize, u: f64, v: f64) -> [f32; 3] {
    const COL: [[f32; 3]; 6] = [[0.9, 0.3, 0.3], [0.3, 0.9, 0.3], [0.3, 0.4, 0.95], [0.9, 0.9, 0.3], [0.3, 0.9, 0.9], [0.9, 0.3, 0.9]];
    let c = COL[k % 6];
    if v < 0.06 {
        return [1.0; 3];
    }
    let chk = ((u * 8.0).floor() as i64 + (v * 6.0).floor() as i64) & 1 == 0;
    let k = if chk { 1.0 } else { 0.45 };
    c.map(|x| x * k)
}

#[derive(Default)]
pub struct Shape3d {
    spin: [Phase; 3],
    scroll: [Phase; 2],
    /// Last frame's input planes, reused for this frame's output (no
    /// allocation per frame).
    spare: [Vec<f32>; 3],
    keybuf: Vec<f32>,
}

impl Effect for Shape3d {
    fn reset(&mut self) {
        self.spin = Default::default();
        self.scroll = Default::default();
    }
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        if w < 2 || h < 2 {
            return;
        }
        let pf = |i: usize| p.get(i).copied().unwrap_or(0.0) as f64;
        let pi = |i: usize| pf(i).round().max(0.0) as usize;
        let dt = 1.0 / cx.frame_rate.max(1.0);
        // rotation: the knobs plus the spins travelled so far
        let ang: [f64; 3] = std::array::from_fn(|k| pf(ix::RX + k).to_radians() + turn_rad(self.spin[k].at(cx.frame, p[ix::SPX + k], dt)) as f64);
        let su = self.scroll[0].at(cx.frame, p[ix::SCROLL_U], dt);
        let sv = self.scroll[1].at(cx.frame, p[ix::SCROLL_V], dt);
        let size = pf(ix::SIZE).max(1e-3);
        let dist = pf(ix::DIST).max(0.1);
        let shape = pi(ix::SHAPE).min(SHAPES.len() - 1);
        let aspect = if pi(ix::ASPECT) == 1 { 16.0 / 9.0 } else { 4.0 / 3.0 };
        let scale = V3(size * pf(ix::SX).max(1e-3), size * pf(ix::SY).max(1e-3), size * pf(ix::SZ).max(1e-3));
        let (az, el) = (pf(ix::AZ).to_radians(), pf(ix::EL).to_radians());
        let centre = V3(pf(ix::PX), pf(ix::PY), -dist + pf(ix::PZ));
        let reach = scale.len() * 1.8;
        let sc = Scene {
            shape,
            rot: M3::euler(ang[0], ang[1], ang[2]),
            centre,
            inv_s: V3(1.0 / scale.0, 1.0 / scale.1, 1.0 / scale.2),
            persp: pi(ix::PROJ) == 0,
            tanf: (pf(ix::FOV).clamp(1.0, 170.0).to_radians() * 0.5).tan(),
            aspect,
            dist,
            thick: pf(ix::THICK).clamp(0.01, 0.99),
            cyl_h: pf(ix::CYL_H).max(0.01),
            back: pi(ix::BACK) == 0,
            light: pf(ix::LIGHT).clamp(0.0, 1.0),
            ldir: V3(el.cos() * az.sin(), el.sin(), el.cos() * az.cos()),
            ambient: pf(ix::AMBIENT).clamp(0.0, 1.0),
            shine: pf(ix::SHINE).clamp(0.0, 1.0),
            depth: pf(ix::DEPTH).clamp(0.0, 1.0),
            near: (-centre.2 - reach).max(0.0),
            far: -centre.2 + reach,
            bound: match shape {
                0 => (aspect * aspect + 1.0).sqrt(),
                1 | 4 => 3f64.sqrt(),
                2 => 1.0,
                3 => (1.0 + pf(ix::CYL_H).max(0.01).powi(2)).sqrt(),
                _ => 1.0 + pf(ix::THICK).clamp(0.01, 0.99),
            } * 1.0001,
        };
        let (tile_u, tile_v) = (pf(ix::TILE_U).round().max(1.0), pf(ix::TILE_V).round().max(1.0));
        let unp = pi(ix::UNPATCHED);
        let (border, border_l) = (pf(ix::BORDER).max(0.0), pf(ix::BORDER_L) as f32);
        let bgm = pi(ix::BG);
        let ss = pi(ix::QUALITY) == 1;
        // face pictures: face 1 = the first three inputs, faces 2–6 the
        // next fifteen, then the background
        let src: [Vec<f32>; 3] = std::mem::take(&mut img.c);
        let ext = &img.ext;
        let plane = |k: usize| ext.get(k).filter(|e| e.len() == w * h).map(|e| &e[..]);
        let face1: Tex = [&src[0], &src[1], &src[2]];
        let faces: Vec<Option<Tex>> = (0..6)
            .map(|f| {
                if f == 0 {
                    return Some(face1);
                }
                let b = 3 * (f - 1);
                match (plane(b), plane(b + 1), plane(b + 2)) {
                    (Some(r), Some(g), Some(bb)) => Some([r, g, bb]),
                    _ => None,
                }
            })
            .collect();
        let bg: Option<Tex> = match (plane(15), plane(16), plane(17)) {
            (Some(r), Some(g), Some(b)) => Some([r, g, b]),
            _ => None,
        };
        let subs: &[(f64, f64)] = if ss { &[(-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25)] } else { &[(0.0, 0.0)] };
        // (every sample is written: no clearing)
        let mut out = std::mem::take(&mut self.spare);
        for o in &mut out {
            o.resize(w * h, 0.0);
        }
        let mut key = std::mem::take(&mut self.keybuf);
        key.resize(w * h, 0.0);
        let shade = |hit: &Hit, d_world: V3, t_world: f64| -> [f32; 3] {
            // texture
            // ((v0.8.159) `frac1`: `rem_euclid(1.0)`'s values without its library call)
            let (u, v) = (frac1(hit.u * tile_u + su), frac1(hit.v * tile_v + sv));
            let mut c = match faces[hit.face.min(5)] {
                Some(t) => tex3(&t, w, h, u, v),
                None => match unp {
                    1 => [0.0; 3],
                    2 => grid_tex(hit.face, u, v),
                    _ => tex3(&face1, w, h, u, v),
                },
            };
            if border > 0.0 && (hit.u < border || hit.u > 1.0 - border || hit.v < border || hit.v > 1.0 - border) && !matches!(sc.shape, 2 | 5) {
                c = [border_l; 3];
            }
            // light (world space): diffuse + ambient, a Blinn highlight
            if sc.light > 0.0 {
                let n = sc.rot.apply(V3(hit.n.0 * sc.inv_s.0, hit.n.1 * sc.inv_s.1, hit.n.2 * sc.inv_s.2)).norm();
                let view = d_world.mul(-1.0).norm();
                // (the side facing the camera)
                let n = if n.dot(view) < 0.0 { n.mul(-1.0) } else { n };
                let diff = n.dot(sc.ldir).max(0.0);
                let lit = (1.0 - sc.light) + sc.light * (sc.ambient + (1.0 - sc.ambient) * diff);
                let hv = sc.ldir.add(view).norm();
                let spec = sc.light * sc.shine * n.dot(hv).max(0.0).powi(32);
                c = c.map(|x| (x as f64 * lit + spec) as f32);
            }
            if sc.depth > 0.0 && sc.far > sc.near {
                let f = (sc.depth * ((t_world - sc.near) / (sc.far - sc.near)).clamp(0.0, 1.0)) as f32;
                c = c.map(|x| x * (1.0 - f));
            }
            c
        };
        {
            // (v0.8.159) the rays' slopes: per column (and sub-sample) once per frame, per row
            // once per row — `ray`'s expressions of the same positions, its two divisions no
            // longer per pixel and sub-sample
            let ns = subs.len();
            let nxs: Vec<f64> = (0..w).flat_map(|x| subs.iter().map(move |&(dx, _)| x as f64 + 0.5 + dx)).map(|px| sc.nx(px, w)).collect();
            let nxs = &nxs;
            let [o0, o1, o2] = &mut out;
            o0.par_chunks_mut(w)
                .zip(o1.par_chunks_mut(w))
                .zip(o2.par_chunks_mut(w))
                .zip(key.par_chunks_mut(w))
                .enumerate()
                .for_each(|(y, (((r0, r1), r2), kr))| {
                    let mut nys = [0.0f64; 4];
                    for (ny, &(_, dy)) in nys.iter_mut().zip(subs) {
                        *ny = sc.ny(y as f64 + 0.5 + dy, h);
                    }
                    for x in 0..w {
                        let i = y * w + x;
                        let nxr = &nxs[x * ns..(x + 1) * ns];
                        let back = match bgm {
                            0 => bg.map_or([0.0; 3], |t| [t[0][i], t[1][i], t[2][i]]),
                            2 => [src[0][i], src[1][i], src[2][i]],
                            _ => [0.0; 3],
                        };
                        let mut acc = [0.0f32; 3];
                        let mut cov = 0usize;
                        for (&nx, &ny) in nxr.iter().zip(&nys) {
                            let (o, d) = sc.ray_n(nx, ny);
                            // into object space
                            let rel = o.sub(sc.centre);
                            let ro = sc.rot.apply_t(rel);
                            let rd = sc.rot.apply_t(d);
                            let (oo, dd) = (V3(ro.0 * sc.inv_s.0, ro.1 * sc.inv_s.1, ro.2 * sc.inv_s.2), V3(rd.0 * sc.inv_s.0, rd.1 * sc.inv_s.1, rd.2 * sc.inv_s.2));
                            if let Some(hit) = sc.hit(oo, dd) {
                                // (the object-space t is the world one: the
                                // map is linear along the ray)
                                let tw = hit.t * d.len();
                                let c = shade(&hit, d, tw);
                                for k in 0..3 {
                                    acc[k] += c[k];
                                }
                                cov += 1;
                            }
                        }
                        let ns = subs.len() as f32;
                        let a = cov as f32 / ns;
                        let px = |k: usize| back[k] * (1.0 - a) + acc[k] / ns;
                        r0[x] = px(0);
                        r1[x] = px(1);
                        r2[x] = px(2);
                        kr[x] = a;
                    }
                });
        }
        img.c = out;
        self.keybuf = std::mem::replace(&mut img.aux, key);
        self.spare = src;
    }
}

fn ins() -> Vec<Port> {
    const K: [&str; 21] = [
        "f1r", "f1g", "f1b", "f2r", "f2g", "f2b", "f3r", "f3g", "f3b", "f4r", "f4g", "f4b", "f5r", "f5g", "f5b", "f6r", "f6g", "f6b", "bgr", "bgg", "bgb",
    ];
    const L: [&str; 21] = [
        "Face 1 R", "Face 1 G", "Face 1 B", "Face 2 R", "Face 2 G", "Face 2 B", "Face 3 R", "Face 3 G", "Face 3 B", "Face 4 R", "Face 4 G", "Face 4 B", "Face 5 R", "Face 5 G", "Face 5 B", "Face 6 R", "Face 6 G", "Face 6 B", "BG R",
        "BG G", "BG B",
    ];
    (0..21).map(|k| port(K[k], L[k])).collect()
}

pub fn shape3d() -> Box<dyn Module> {
    picfx_with(
        "shape3d",
        Category::Spatial,
        "3D shape: the input pictures mapped onto a shape in 3D — plane, cube, sphere, cylinder, pyramid or torus. Faces: cube 1 front, 2 right, 3 back, 4 left, 5 top, 6 bottom; plane 1 front, 2 back; cylinder 1 side, 2 top, 3 bottom; pyramid 1–4 sides, 5 base; sphere and torus wrap face 1. Unpatched faces show face 1 (or black, or an orientation grid). Rotate X / Y / Z (and Spin speeds), Position X / Y / Z, Size and Stretch; perspective or orthographic camera (field of view, distance); texture repeats / scroll, face borders; a directional light (azimuth, elevation, ambient, shine), depth fade; over the BG inputs, black or face 1. Key: the shape's matte.",
        &ins(),
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("k", "Key")],
        params(),
        Box::new(Shape3d::default()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (v0.8.159) `frac1` is `rem_euclid(1.0)` bit for bit: whole numbers of both signs, ±0,
    /// fractions, the edges of 2⁵², tiny and subnormal values, huge ones, ±∞, NaNs of either
    /// sign and payload, and a million bit patterns over the whole range.
    #[test]
    fn frac1_is_rem_euclid() {
        let mut xs: Vec<f64> = vec![
            0.0, -0.0, 1.0, -1.0, 3.0, -3.0, 0.5, -0.5, 0.25, -0.75, 1e-300, -1e-300, 5e-324, -5e-324, f64::MIN_POSITIVE, -f64::MIN_POSITIVE,
            4503599627370495.5, -4503599627370495.5, 4503599627370496.0, -4503599627370496.0, 9007199254740993.0, -9007199254740993.0, 1e300, -1e300,
            f64::MAX, f64::MIN, f64::EPSILON, -f64::EPSILON, 1.0 - f64::EPSILON, -(1.0 - f64::EPSILON), 0.999_999_999_999_999_9, -1e-17,
            f64::INFINITY, f64::NEG_INFINITY, f64::NAN, -f64::NAN, f64::from_bits(0x7ff8_0000_0000_1234), f64::from_bits(0xfff8_dead_beef_0001),
        ];
        let mut st: u64 = 0x9e37_79b9_7f4a_7c15;
        for k in 0..1_000_000u64 {
            st ^= st << 13;
            st ^= st >> 7;
            st ^= st << 17;
            // raw bit patterns (the whole range), and values of the size the textures see
            xs.push(if k % 2 == 0 { f64::from_bits(st) } else { (st >> 11) as f64 / (1u64 << 53) as f64 * 64.0 - 32.0 });
        }
        for x in xs {
            assert_eq!(frac1(x).to_bits(), x.rem_euclid(1.0).to_bits(), "x = {x:e} ({:016x})", x.to_bits());
        }
    }

    fn defaults() -> Vec<f32> {
        params().iter().map(|p| p.value).collect()
    }

    /// The analytic torus meets a sphere-traced one (the reference) on rays
    /// from outside and from inside the tube, at the same point.
    #[test]
    fn torus_quartic_matches_sphere_tracing() {
        let traced = |o: V3, d: V3, rr: f64, r: f64| -> Option<f64> {
            let dl = d.len();
            let dn = d.mul(1.0 / dl);
            let (b0, b1) = quad_roots(1.0, 2.0 * o.dot(dn), o.dot(o) - (rr + r) * (rr + r))?;
            if b1 <= 0.0 {
                return None;
            }
            let sdf = |p: V3| {
                let q = (p.0 * p.0 + p.1 * p.1).sqrt() - rr;
                (q * q + p.2 * p.2).sqrt() - r
            };
            let mut t = b0.max(0.0);
            let sg = if sdf(o.add(dn.mul(t))) < 0.0 { -1.0 } else { 1.0 };
            for _ in 0..4000 {
                let s = sg * sdf(o.add(dn.mul(t)));
                if s < 1e-9 && (sg > 0.0 || t > b0.max(0.0)) {
                    return Some(t / dl);
                }
                t += s.max(1e-9);
                if t > b1 {
                    return None;
                }
            }
            None
        };
        let mut seed = 7u64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        let (mut both, mut agree, mut odd) = (0, 0, 0);
        for k in 0..4000 {
            let r = 0.2 + 0.6 * (k % 5) as f64 / 5.0;
            let o = if k % 7 == 0 {
                // inside the tube
                V3(1.0 + 0.3 * r * rnd(), 0.3 * r * rnd(), 0.3 * r * rnd())
            } else {
                V3(3.0 * rnd(), 3.0 * rnd(), 2.0 + 2.0 * rnd().abs())
            };
            let d = V3(rnd(), rnd(), rnd() - 0.5);
            let a = torus_hit(o, d, 1.0, r).map(|h| h.t);
            let b = traced(o, d, 1.0, r);
            match (a, b) {
                (Some(a), Some(b)) => {
                    both += 1;
                    if (a - b).abs() < 1e-6 * (1.0 + b) {
                        agree += 1;
                    }
                }
                (None, None) => {}
                // a grazing ray may differ (sphere tracing stalls at a tangent)
                (x, y) => {
                    odd += 1;
                    eprintln!("{k}: analytic {x:?} traced {y:?}");
                }
            }
        }
        eprintln!("hits {both}, agree {agree}, one only {odd}");
        assert!(both > 500 && agree as f64 >= 0.999 * both as f64 && odd <= 4, "{agree} / {both}, {odd}");
    }

    /// Each face picture flat-coloured; the cube seen face-on (no rotation,
    /// no light): the middle shows face 1, the key covers it, the corners
    /// are background. Turned 90° about Y: face 4 (left) faces the camera.
    #[test]
    fn cube_faces_show_their_inputs() {
        let (w, h) = (80, 60);
        let mk = |rot_y: f32| {
            let mut im = Img::new(w, h);
            im.c = std::array::from_fn(|c| vec![if c == 0 { 0.9 } else { 0.1 }; w * h]);
            // faces 2–6: grey levels 0.2 .. 0.6 (R = G = B)
            im.ext = (0..15).map(|k| vec![0.2 + 0.1 * (k / 3) as f32; w * h]).collect();
            let mut p = defaults();
            p[ix::RX] = 0.0;
            p[ix::RY] = rot_y;
            p[ix::LIGHT] = 0.0;
            p[ix::QUALITY] = 0.0;
            Shape3d::default().run(&mut im, &p, &FxCtx::plain(0, false));
            im
        };
        let im = mk(0.0);
        let mid = (h / 2) * w + w / 2;
        assert!((im.c[0][mid] - 0.9).abs() < 1e-4 && (im.c[1][mid] - 0.1).abs() < 1e-4);
        assert_eq!(im.aux[mid], 1.0);
        assert_eq!(im.aux[0], 0.0);
        assert_eq!(im.c[0][0], 0.0);
        // +90° about Y turns the front to the right: the left face (4) faces us
        let im = mk(90.0);
        assert!((im.c[0][mid] - 0.4).abs() < 1e-4, "face 4: {}", im.c[0][mid]);
    }

    /// Time per frame of each shape at the NTSC picture size (run with
    /// `--ignored --nocapture`).
    #[test]
    #[ignore]
    fn bench_shapes() {
        let (w, h) = (754, 486);
        for s in 0..SHAPES.len() {
            for q in 0..2 {
                let mut im = Img::new(w, h);
                im.c = std::array::from_fn(|_| (0..w * h).map(|i| (i % 7) as f32 / 7.0).collect());
                let mut p = defaults();
                p[ix::SHAPE] = s as f32;
                p[ix::QUALITY] = q as f32;
                let mut fx = Shape3d::default();
                let t = std::time::Instant::now();
                for f in 0..10 {
                    fx.run(&mut im, &p, &FxCtx::plain(f, false));
                }
                eprintln!("{} q{q}: {:.2} ms/frame", SHAPES[s], t.elapsed().as_secs_f64() * 100.0);
            }
        }
    }

    /// Pictures of every shape (orientation grids) to look at:
    /// `SHAPE3D_PPM=dir cargo test … dump_shapes -- --ignored`.
    #[test]
    #[ignore]
    fn dump_shapes() {
        let dir = std::env::var("SHAPE3D_PPM").unwrap_or("/tmp".into());
        let (w, h) = (320, 240);
        for s in 0..SHAPES.len() {
            let mut im = Img::new(w, h);
            im.c = std::array::from_fn(|c| (0..w * h).map(|i| { let (x, y) = (i % w, i / w); if y < 12 { 1.0 } else if ((x / 20) + (y / 20)) % 2 == 0 { [0.9, 0.3, 0.3][c] } else { 0.3 } }).collect());
            let mut p = defaults();
            p[ix::SHAPE] = s as f32;
            p[ix::UNPATCHED] = 2.0;
            p[ix::QUALITY] = 1.0;
            if let Ok(ry) = std::env::var("SHAPE3D_RY") {
                p[ix::RY] = ry.parse().unwrap();
            }
            Shape3d::default().run(&mut im, &p, &FxCtx::plain(0, false));
            let mut out = format!("P6 {w} {h} 255\n").into_bytes();
            for i in 0..w * h {
                for c in 0..3 {
                    out.push((im.c[c][i].clamp(0.0, 1.0) * 255.0) as u8);
                }
            }
            std::fs::write(format!("{dir}/shape_{s}.ppm"), out).unwrap();
        }
    }

    /// The camera inside a shape (big, centred on the camera): every shape
    /// shows its inside.
    #[test]
    fn inside_a_shape_shows_its_inside() {
        let (w, h) = (48, 36);
        for s in 1..SHAPES.len() {
            let mut im = Img::new(w, h);
            im.c = std::array::from_fn(|_| vec![0.5; w * h]);
            let mut p = defaults();
            p[ix::SHAPE] = s as f32;
            p[ix::RX] = 0.0;
            p[ix::RY] = 0.0;
            p[ix::QUALITY] = 0.0;
            p[ix::DIST] = 1.5;
            p[ix::PZ] = 1.5;
            p[ix::SIZE] = 3.0;
            // the torus: the camera inside its tube
            if s == 5 {
                p[ix::PX] = -3.0;
                p[ix::THICK] = 0.5;
            }
            Shape3d::default().run(&mut im, &p, &FxCtx::plain(0, false));
            assert_eq!(im.aux[(h / 2) * w + w / 2], 1.0, "{}", SHAPES[s]);
        }
    }

    #[test]
    fn every_shape_covers_the_middle() {
        let (w, h) = (64, 48);
        for s in 0..SHAPES.len() {
            let mut im = Img::new(w, h);
            im.c = std::array::from_fn(|_| vec![0.5; w * h]);
            let mut p = defaults();
            p[ix::SHAPE] = s as f32;
            p[ix::RX] = 0.0;
            p[ix::RY] = 0.0;
            p[ix::QUALITY] = 0.0;
            Shape3d::default().run(&mut im, &p, &FxCtx::plain(0, false));
            // the torus has a hole in the middle: look on its ring
            let (x, y) = if s == 5 { (w / 2 + (w as f32 * 0.17) as usize, h / 2) } else { (w / 2, h / 2) };
            assert_eq!(im.aux[y * w + x], 1.0, "{}", SHAPES[s]);
            assert_eq!(im.aux[0], 0.0, "{}", SHAPES[s]);
            if s == 5 {
                assert_eq!(im.aux[(h / 2) * w + w / 2], 0.0, "torus hole");
            }
        }
    }
}
