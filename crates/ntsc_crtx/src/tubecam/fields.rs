//! The camera tube's fields (DECISIONS 300): the electrodes' electrostatic
//! field (Laplace's equation solved on an r–z grid, the tube being round),
//! the uniform decelerating field between the mesh and the target, the focus
//! coil's magnetic field (summed from its windings' loops, exact for each
//! loop: elliptic integrals) and the deflection yoke's (a transverse dipole
//! along z, with the terms that keep it free of divergence and curl off the
//! axis).

use super::spec::Spec;
use rayon::prelude::*;

/// μ0.
const MU0: f64 = 4.0e-7 * std::f64::consts::PI;

/// A field on an r–z grid (two components), bilinear between nodes.
#[derive(Clone, Debug)]
pub struct Grid2 {
    pub nr: usize,
    pub nz: usize,
    pub dr: f64,
    pub dz: f64,
    pub z0: f64,
    /// [r component, z component] per node, r fastest.
    pub v: Vec<[f64; 2]>,
}

impl Grid2 {
    /// (r, z) components at r, z (clamped to the grid).
    pub fn at(&self, r: f64, z: f64) -> [f64; 2] {
        let fr = (r / self.dr).clamp(0.0, (self.nr - 1) as f64 - 1e-9);
        let fz = ((z - self.z0) / self.dz).clamp(0.0, (self.nz - 1) as f64 - 1e-9);
        let (i, j) = (fr as usize, fz as usize);
        let (a, b) = (fr - i as f64, fz - j as f64);
        let n = |i: usize, j: usize| self.v[j * self.nr + i];
        let (p00, p10, p01, p11) = (n(i, j), n(i + 1, j), n(i, j + 1), n(i + 1, j + 1));
        let mut o = [0.0; 2];
        for k in 0..2 {
            o[k] = (p00[k] * (1.0 - a) + p10[k] * a) * (1.0 - b) + (p01[k] * (1.0 - a) + p11[k] * a) * b;
        }
        o
    }
}

/// The electrodes' potential on an r–z grid. The field is the gradient of
/// its bilinear interpolant (so the work done between two points is exactly
/// the interpolant's potential difference, whatever the path), with φ even
/// in r in the cells on the axis (no field across the axis).
#[derive(Clone, Debug)]
pub struct Pot {
    pub nr: usize,
    pub nz: usize,
    pub dr: f64,
    pub dz: f64,
    pub z0: f64,
    pub phi: Vec<f64>,
}

impl Pot {
    /// (E_r, E_z) at r, z (V/m).
    #[inline]
    pub fn e(&self, r: f64, z: f64) -> [f64; 2] {
        let fr = (r / self.dr).clamp(0.0, (self.nr - 1) as f64 - 1e-9);
        let fz = ((z - self.z0) / self.dz).clamp(0.0, (self.nz - 1) as f64 - 1e-9);
        let (i, j) = (fr as usize, fz as usize);
        let (a, b) = (fr - i as f64, fz - j as f64);
        let n = |i: usize, j: usize| self.phi[j * self.nr + i];
        let (p00, p10, p01, p11) = (n(i, j), n(i + 1, j), n(i, j + 1), n(i + 1, j + 1));
        let (dpr, wa) = if i == 0 {
            // φ = φ0 + (φ1 − φ0) (r/dr)² near the axis
            (2.0 * a * ((1.0 - b) * (p10 - p00) + b * (p11 - p01)) / self.dr, a * a)
        } else {
            (((1.0 - b) * (p10 - p00) + b * (p11 - p01)) / self.dr, a)
        };
        let dpz = ((1.0 - wa) * (p01 - p00) + wa * (p11 - p10)) / self.dz;
        [-dpr, -dpz]
    }

    /// φ at r, z.
    pub fn v(&self, r: f64, z: f64) -> f64 {
        let fr = (r / self.dr).clamp(0.0, (self.nr - 1) as f64 - 1e-9);
        let fz = ((z - self.z0) / self.dz).clamp(0.0, (self.nz - 1) as f64 - 1e-9);
        let (i, j) = (fr as usize, fz as usize);
        let (a, b) = (fr - i as f64, fz - j as f64);
        let wa = if i == 0 { a * a } else { a };
        let n = |i: usize, j: usize| self.phi[j * self.nr + i];
        (n(i, j) * (1.0 - wa) + n(i + 1, j) * wa) * (1.0 - b) + (n(i, j + 1) * (1.0 - wa) + n(i + 1, j + 1) * wa) * b
    }
}

/// The tube's fields.
#[derive(Clone, Debug)]
pub struct Fields {
    /// The electrodes' potential, from the mesh to G2.
    pub e: Pot,
    /// Potential on the axis (for the debug view and tests), V, at e's z
    /// nodes.
    pub axis_v: Vec<f64>,
    /// Focus coil field (B_r, B_z) per ampere-turn, T, from the target to G2.
    pub coil: Grid2,
    /// The coil's ampere-turns.
    pub coil_at: f64,
    /// Mesh and target: the field between (V/m, along −z it decelerates).
    pub mesh_z: f64,
    pub mesh_e: f64,
    /// The mesh's potential (V).
    pub mesh_v: f64,
    /// Yoke: the field of each of its two saddle coils per unit (1 at the
    /// centre: along x for the horizontal coil, along y for the vertical),
    /// and how much of each now.
    pub yoke: std::sync::Arc<Yoke>,
    pub bx: f64,
    pub by: f64,
}

/// The deflection yoke's two coils' fields on a 3D grid (Biot–Savart over
/// their wires: saddle coils, the wires spaced for a current ∝ cos φ round
/// the tube, which makes the field across a long coil uniform).
#[derive(Debug)]
pub struct Yoke {
    pub n: [usize; 3],
    pub lo: [f64; 3],
    pub d: [f64; 3],
    /// [horizontal coil's B (3), vertical coil's B (3)] per node, x fastest.
    pub v: Vec<[f32; 6]>,
    /// The wires (for the debug view): polylines, tube coordinates.
    pub wires: Vec<Vec<[f32; 3]>>,
}

impl Yoke {
    /// Field of a straight wire from a to b carrying 1 A, at p (T).
    fn segment(a: [f64; 3], b: [f64; 3], p: [f64; 3]) -> [f64; 3] {
        let r1 = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
        let r2 = [p[0] - b[0], p[1] - b[1], p[2] - b[2]];
        let l1 = (r1[0] * r1[0] + r1[1] * r1[1] + r1[2] * r1[2]).sqrt();
        let l2 = (r2[0] * r2[0] + r2[1] * r2[1] + r2[2] * r2[2]).sqrt();
        let c = [r1[1] * r2[2] - r1[2] * r2[1], r1[2] * r2[0] - r1[0] * r2[2], r1[0] * r2[1] - r1[1] * r2[0]];
        let den = l1 * l2 * (l1 * l2 + r1[0] * r2[0] + r1[1] * r2[1] + r1[2] * r2[2]);
        if den < 1e-30 {
            return [0.0; 3];
        }
        let k = 1e-7 * (l1 + l2) / den;
        [c[0] * k, c[1] * k, c[2] * k]
    }

    /// The two coils of radius `r` from z0 to z1, their field over the tube
    /// (radius `wall`, z from 0 to `top`).
    pub fn build(r: f64, z0: f64, z1: f64, wall: f64, top: f64) -> Yoke {
        // one coil: wires at φ_k (current +z) and π − φ_k (−z), joined over the
        // top (φ_k > 0) or the bottom by arcs at the ends; this one's field
        // inside is along y; turned a quarter turn, along x
        let nw = 24;
        let mut wires: Vec<Vec<[f64; 3]>> = Vec::new();
        for k in 0..nw {
            let phi = (-1.0 + (2 * k + 1) as f64 / nw as f64).asin();
            // (the return wire, reached over the top for the upper half and
            // under the bottom for the lower: two saddles)
            let back = if phi >= 0.0 { std::f64::consts::PI - phi } else { -std::f64::consts::PI - phi };
            let at = |a: f64, z: f64| [r * a.cos(), r * a.sin(), z];
            let mut w = vec![at(phi, z0), at(phi, z1)];
            let arc = |w: &mut Vec<[f64; 3]>, from: f64, to: f64, z: f64| {
                for q in 1..=16 {
                    let a = from + (to - from) * q as f64 / 16.0;
                    w.push(at(a, z));
                }
            };
            arc(&mut w, phi, back, z1);
            w.push(at(back, z0));
            arc(&mut w, back, phi, z0);
            wires.push(w);
        }
        let turn = |p: [f64; 3]| [p[1], -p[0], p[2]];
        let reach = 2.0 * r;
        let lo = [-wall, -wall, (z0 - reach).max(0.0)];
        let hi_z = (z1 + reach).min(top);
        let n = [33usize, 33usize, (((hi_z - lo[2]) / 0.8e-3).round() as usize + 1).max(2)];
        let d = [2.0 * wall / (n[0] - 1) as f64, 2.0 * wall / (n[1] - 1) as f64, (hi_z - lo[2]) / (n[2] - 1) as f64];
        let field = |p: [f64; 3], turned: bool| {
            let mut b = [0.0f64; 3];
            for w in &wires {
                for s in w.windows(2) {
                    let (a, c) = if turned { (turn(s[0]), turn(s[1])) } else { (s[0], s[1]) };
                    let f = Yoke::segment(a, c, p);
                    b[0] += f[0];
                    b[1] += f[1];
                    b[2] += f[2];
                }
            }
            b
        };
        let mid = [0.0, 0.0, 0.5 * (z0 + z1)];
        let (bv, bh) = (field(mid, false), field(mid, true));
        let (nv, nh) = (1.0 / bv[1], 1.0 / bh[0]);
        let v: Vec<[f32; 6]> = (0..n[0] * n[1] * n[2])
            .into_par_iter()
            .map(|k| {
                let (i, j, l) = (k % n[0], (k / n[0]) % n[1], k / (n[0] * n[1]));
                let p = [lo[0] + i as f64 * d[0], lo[1] + j as f64 * d[1], lo[2] + l as f64 * d[2]];
                let h = field(p, true);
                let vv = field(p, false);
                [(h[0] * nh) as f32, (h[1] * nh) as f32, (h[2] * nh) as f32, (vv[0] * nv) as f32, (vv[1] * nv) as f32, (vv[2] * nv) as f32]
            })
            .collect();
        let mut shown: Vec<Vec<[f32; 3]>> = wires.iter().map(|w| w.iter().map(|p| [p[0] as f32, p[1] as f32, p[2] as f32]).collect()).collect();
        shown.extend(wires.iter().map(|w| w.iter().map(|&p| { let q = turn(p); [q[0] as f32, q[1] as f32, q[2] as f32] }).collect()));
        Yoke { n, lo, d, v, wires: shown }
    }

    /// The two coils' fields at p (trilinear; nothing outside the grid).
    #[inline]
    pub fn at(&self, p: [f64; 3]) -> [f64; 6] {
        let mut f = [0.0f64; 3];
        let mut i = [0usize; 3];
        for k in 0..3 {
            let g = (p[k] - self.lo[k]) / self.d[k];
            if g < 0.0 || g > (self.n[k] - 1) as f64 {
                return [0.0; 6];
            }
            let gi = (g as usize).min(self.n[k] - 2);
            i[k] = gi;
            f[k] = g - gi as f64;
        }
        let mut o = [0.0f64; 6];
        for c in 0..8 {
            let (a, b, e) = (c & 1, (c >> 1) & 1, (c >> 2) & 1);
            let w = (if a == 1 { f[0] } else { 1.0 - f[0] }) * (if b == 1 { f[1] } else { 1.0 - f[1] }) * (if e == 1 { f[2] } else { 1.0 - f[2] });
            let node = &self.v[((i[2] + e) * self.n[1] + i[1] + b) * self.n[0] + i[0] + a];
            for k in 0..6 {
                o[k] += w * node[k] as f64;
            }
        }
        o
    }
}

/// Complete elliptic integrals K(m), E(m) (parameter m = k²), by the
/// arithmetic–geometric mean.
pub fn ellip(m: f64) -> (f64, f64) {
    let (mut a, mut b) = (1.0f64, (1.0 - m).max(0.0).sqrt());
    let mut s = 0.5 * m;
    let mut p = 0.5;
    for _ in 0..40 {
        let c = 0.5 * (a - b);
        let (a1, b1) = (0.5 * (a + b), (a * b).sqrt());
        p *= 2.0;
        s += p * c * c;
        a = a1;
        b = b1;
        if c.abs() < 1e-16 {
            break;
        }
    }
    let k = std::f64::consts::FRAC_PI_2 / a;
    (k, k * (1.0 - s))
}

/// Field (B_r, B_z) of a circular loop of radius `a` carrying `i` amperes,
/// at radius r and axial distance z from its plane.
pub fn loop_field(a: f64, i: f64, r: f64, z: f64) -> [f64; 2] {
    if r < 1e-9 {
        return [0.0, MU0 * i * a * a / (2.0 * (a * a + z * z).powf(1.5))];
    }
    let alpha2 = a * a + r * r + z * z - 2.0 * a * r;
    let beta2 = a * a + r * r + z * z + 2.0 * a * r;
    let beta = beta2.sqrt();
    let m = 1.0 - alpha2 / beta2;
    let (k, e) = ellip(m);
    let c = MU0 * i / (2.0 * std::f64::consts::PI * alpha2 * beta);
    let bz = c * ((a * a - r * r - z * z) * e + alpha2 * k);
    let br = c * z / r * ((a * a + r * r + z * z) * e - alpha2 * k);
    [br, bz]
}

/// Yokes already built (by their geometry): a few seconds' Biot–Savart each.
fn yoke_for(r: f64, z0: f64, z1: f64, wall: f64, top: f64) -> std::sync::Arc<Yoke> {
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex, OnceLock};
    static BUILT: OnceLock<Mutex<HashMap<[u64; 5], Arc<Yoke>>>> = OnceLock::new();
    let key = [r, z0, z1, wall, top].map(f64::to_bits);
    let map = BUILT.get_or_init(|| Mutex::new(HashMap::new()));
    if let Some(y) = map.lock().unwrap().get(&key) {
        return y.clone();
    }
    let y = Arc::new(Yoke::build(r, z0, z1, wall, top));
    map.lock().unwrap().insert(key, y.clone());
    y
}

impl Fields {
    /// Solves the fields of a tube with the target's surface at `v_surface`
    /// (the beam holds it near the cathode's potential).
    pub fn solve(s: &Spec, v_surface: f64) -> Fields {
        // -- electrostatics: φ(r, z) between the mesh plane and G2
        let nr = 41usize;
        let dr = s.wall_r / (nr - 1) as f64;
        let dz = 0.2e-3;
        let nz = ((s.g2_z - s.mesh_z) / dz).round() as usize + 1;
        let dz = (s.g2_z - s.mesh_z) / (nz - 1) as f64;
        let z_of = |j: usize| s.mesh_z + j as f64 * dz;
        // the wall's potential along z: G4, a 0.5 mm gap, G3, a gap to G2
        let g3_start = s.g4_end + 0.5e-3;
        let wall = |z: f64| -> f64 {
            if z <= s.g4_end {
                s.v_g4
            } else if z < g3_start {
                s.v_g4 + (s.v_g3 - s.v_g4) * (z - s.g4_end) / (g3_start - s.g4_end)
            } else if z <= s.g3_end {
                s.v_g3
            } else {
                s.v_g3 + (s.v_g2 - s.v_g3) * ((z - s.g3_end) / (s.g2_z - s.g3_end)).min(1.0)
            }
        };
        let mut phi = vec![0.0f64; nr * nz];
        let mut fixed = vec![false; nr * nz];
        for j in 0..nz {
            for i in 0..nr {
                let k = j * nr + i;
                let z = z_of(j);
                // a first guess: the wall's potential
                phi[k] = wall(z);
                if j == 0 {
                    phi[k] = s.v_g4;
                    fixed[k] = true;
                } else if j == nz - 1 {
                    phi[k] = s.v_g2;
                    fixed[k] = true;
                } else if i == nr - 1 {
                    phi[k] = wall(z);
                    fixed[k] = true;
                }
            }
        }
        // successive over-relaxation, red-black
        let (idr2, idz2) = (1.0 / (dr * dr), 1.0 / (dz * dz));
        let w = 1.92;
        for _ in 0..20000 {
            let mut change = 0.0f64;
            for colour in 0..2 {
                for j in 1..nz - 1 {
                    for i in 0..nr - 1 {
                        if (i + j) % 2 != colour {
                            continue;
                        }
                        let k = j * nr + i;
                        if fixed[k] {
                            continue;
                        }
                        let zs = (phi[k + nr] + phi[k - nr]) * idz2;
                        let new = if i == 0 {
                            (4.0 * phi[k + 1] * idr2 + zs) / (4.0 * idr2 + 2.0 * idz2)
                        } else {
                            let ri = i as f64;
                            let rs = (phi[k + 1] * (1.0 + 0.5 / ri) + phi[k - 1] * (1.0 - 0.5 / ri)) * idr2;
                            (rs + zs) / (2.0 * idr2 + 2.0 * idz2)
                        };
                        let d = new - phi[k];
                        phi[k] += w * d;
                        change = change.max(d.abs());
                    }
                }
            }
            if change < 1e-7 {
                break;
            }
        }
        let axis_v: Vec<f64> = (0..nz).map(|j| phi[j * nr]).collect();
        let e = Pot { nr, nz, dr, dz, z0: s.mesh_z, phi };

        // -- the focus coil, per ampere-turn: loops over its cross-section
        let [c0, c1, ra, rb] = s.coil;
        let (nlr, nlz) = (4usize, ((c1 - c0) / 0.5e-3).round().max(2.0) as usize);
        let each = 1.0 / (nlr * nlz) as f64;
        let loops: Vec<(f64, f64)> = (0..nlz)
            .flat_map(|q| (0..nlr).map(move |p| (ra + (rb - ra) * (p as f64 + 0.5) / nlr as f64, c0 + (c1 - c0) * (q as f64 + 0.5) / nlz as f64)))
            .collect();
        let (bnr, bdz) = (25usize, 0.4e-3);
        let bdr = s.wall_r / (bnr - 1) as f64;
        let bnz = (s.g2_z / bdz).round() as usize + 2;
        let bv: Vec<[f64; 2]> = (0..bnr * bnz)
            .into_par_iter()
            .map(|k| {
                let (i, j) = (k % bnr, k / bnr);
                let (r, z) = (i as f64 * bdr, j as f64 * bdz);
                let mut b = [0.0; 2];
                for &(a, zl) in &loops {
                    let f = loop_field(a, each, r, z - zl);
                    b[0] += f[0];
                    b[1] += f[1];
                }
                b
            })
            .collect();
        let coil = Grid2 { nr: bnr, nz: bnz, dr: bdr, dz: bdz, z0: 0.0, v: bv };
        // ampere-turns for the datasheet's field at the coil's centre
        let centre = coil.at(0.0, 0.5 * (c0 + c1).clamp(0.0, s.g2_z))[1];
        let coil_at = s.focus_gauss * 1e-4 / centre;
        let [y0, y1, yr] = s.yoke;
        let yoke = yoke_for(yr, y0, y1, s.wall_r, s.g2_z);
        Fields {
            e,
            axis_v,
            coil,
            coil_at,
            mesh_z: s.mesh_z,
            mesh_e: (s.v_g4 - v_surface) / s.mesh_z,
            mesh_v: s.v_g4,
            yoke,
            bx: 0.0,
            by: 0.0,
        }
    }

    /// The electric field (V/m) at x, y, z.
    #[inline]
    pub fn e_at(&self, p: [f64; 3]) -> [f64; 3] {
        if p[2] < self.mesh_z {
            // between the mesh and the target: uniform, pointing at the target
            return [0.0, 0.0, -self.mesh_e];
        }
        let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
        let [er, ez] = self.e.e(r, p[2]);
        if r < 1e-12 {
            return [0.0, 0.0, ez];
        }
        [er * p[0] / r, er * p[1] / r, ez]
    }

    /// The magnetic field (T) at x, y, z: the coil's at `focus` ampere-turns
    /// and the yoke's dipoles.
    #[inline]
    pub fn b_at(&self, p: [f64; 3], focus: f64) -> [f64; 3] {
        let (x, y, z) = (p[0], p[1], p[2]);
        let r = (x * x + y * y).sqrt();
        let [br, bz] = self.coil.at(r, z);
        let (mut b0, mut b1, mut b2) = if r < 1e-12 { (0.0, 0.0, bz * focus) } else { (br * focus * x / r, br * focus * y / r, bz * focus) };
        if self.bx != 0.0 || self.by != 0.0 {
            let y = self.yoke.at(p);
            b0 += self.bx * y[0] + self.by * y[3];
            b1 += self.bx * y[1] + self.by * y[4];
            b2 += self.bx * y[2] + self.by * y[5];
        }
        [b0, b1, b2]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tubecam::spec::{Kind, Size, Spec};

    /// A long solenoid's field inside is μ0 n I; a loop's on its axis is
    /// μ0 I a² / 2 (a² + z²)^1.5, and its off-axis formula agrees with the
    /// Biot–Savart sum.
    #[test]
    fn coil_fields_are_right() {
        let (k, e) = ellip(0.0);
        assert!((k - std::f64::consts::FRAC_PI_2).abs() < 1e-12 && (e - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        let (k, e) = ellip(0.5);
        assert!((k - 1.854_074_677_301_372).abs() < 1e-10 && (e - 1.350_643_881_047_675).abs() < 1e-10, "{k} {e}");
        // Biot–Savart, numerically, off the axis
        let (a, r, z) = (0.01, 0.006, 0.004);
        let n = 20000;
        let mut b = [0.0f64; 3];
        for q in 0..n {
            let t = q as f64 / n as f64 * std::f64::consts::TAU;
            let dt = std::f64::consts::TAU / n as f64;
            let src = [a * t.cos(), a * t.sin(), 0.0];
            let dl = [-a * t.sin() * dt, a * t.cos() * dt, 0.0];
            let d = [r - src[0], -src[1], z - src[2]];
            let l3 = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).powf(1.5);
            let c = [dl[1] * d[2] - dl[2] * d[1], dl[2] * d[0] - dl[0] * d[2], dl[0] * d[1] - dl[1] * d[0]];
            for i in 0..3 {
                b[i] += MU0 / (4.0 * std::f64::consts::PI) * c[i] / l3;
            }
        }
        let f = loop_field(a, 1.0, r, z);
        assert!((f[0] - b[0]).abs() < 1e-4 * f[0].abs() && (f[1] - b[2]).abs() < 1e-4 * f[1].abs(), "{f:?} {b:?}");
        // a long coil: n I inside
        let s = Spec::get(Kind::Saticon, Size::One);
        let fl = Fields::solve(&s, 0.0);
        let mid = 0.5 * (s.coil[0] + s.coil[1]);
        let len = s.coil[1] - s.coil[0];
        let b_mid = fl.coil.at(0.0, mid)[1] * fl.coil_at;
        assert!((b_mid - 52e-4).abs() < 1e-7, "{b_mid}");
        let n_i = fl.coil_at / len;
        let r_mean = 0.5 * (s.coil[2] + s.coil[3]);
        let finite = MU0 * n_i * len / (len * len + 4.0 * r_mean * r_mean).sqrt();
        assert!((b_mid - finite).abs() < 0.02 * finite, "{b_mid} {finite}");
    }

    /// The electrodes' potential: G4 at the mesh, G2 at the gun, the wall's
    /// between; Laplace holds (the solver converged).
    #[test]
    fn electrostatics_solve() {
        for kind in [Kind::Saticon, Kind::Vidicon] {
            let s = Spec::get(kind, Size::TwoThirds);
            let f = Fields::solve(&s, 0.0);
            assert!((f.axis_v[0] - s.v_g4).abs() < 1e-9);
            assert!((f.axis_v[f.axis_v.len() - 1] - s.v_g2).abs() < 1e-9);
            // in the middle of the long G3, the axis is at G3's potential
            let mid = ((0.5 * (s.g4_end + s.g3_end) - s.mesh_z) / f.e.dz) as usize;
            assert!((f.axis_v[mid] - s.v_g3).abs() < 0.5, "{} {}", f.axis_v[mid], s.v_g3);
            // the decelerating field
            let e = f.e_at([0.0, 0.0, 0.5 * s.mesh_z]);
            assert!((e[2] + s.v_g4 / s.mesh_z).abs() < 1e-6);
        }
    }

    /// The yoke: across its middle the field is uniform (a cos φ winding),
    /// along x for the horizontal coil and y for the vertical; beyond its
    /// ends it fades; and it has no divergence (Biot–Savart).
    #[test]
    fn yoke_field_is_a_saddle_coils() {
        let s = Spec::get(Kind::Saticon, Size::One);
        let f = Fields::solve(&s, 0.0);
        let mid = 0.5 * (s.yoke[0] + s.yoke[1]);
        let c = f.yoke.at([0.0, 0.0, mid]);
        assert!((c[0] - 1.0).abs() < 1e-3 && c[1].abs() < 1e-3 && (c[4] - 1.0).abs() < 1e-3 && c[3].abs() < 1e-3, "{c:?}");
        let off = f.yoke.at([4e-3, -3e-3, mid]);
        assert!((off[0] - 1.0).abs() < 0.03 && (off[4] - 1.0).abs() < 0.03, "{off:?}");
        let end = f.yoke.at([0.0, 0.0, s.yoke[1] + 2.0 * s.yoke[2]]);
        assert!(end[0].abs() < 0.05 && end[4].abs() < 0.05, "{end:?}");
        // divergence from the grid, against the field's own gradient
        let h = 0.8e-3;
        let p = [2e-3, 1.5e-3, s.yoke[0] + 3e-3];
        let g = |q: [f64; 3], k: usize| f.yoke.at(q)[k];
        let d = |i: usize, k: usize| {
            let (mut a, mut b) = (p, p);
            a[i] += h;
            b[i] -= h;
            (g(a, k) - g(b, k)) / (2.0 * h)
        };
        let div = d(0, 0) + d(1, 1) + d(2, 2);
        let grad = d(2, 2).abs() + d(0, 0).abs();
        assert!(div.abs() < 0.05 * grad, "div {div}, gradient {grad}");
    }
}
