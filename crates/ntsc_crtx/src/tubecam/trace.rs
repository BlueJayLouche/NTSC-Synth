//! Electrons through the camera tube (DECISIONS 300): from the G2 aperture
//! through the electrodes' field, the focus coil's and the yoke's, and the
//! mesh–target deceleration, onto the target, pushed with the Boris
//! integrator (the CRT Simulator's beam flies the same way). The camera's
//! setup is done as a technician does it, by tracing: the focus coil's
//! current for the smallest spot, then the yoke's gains and rotation for the
//! scanned area. Then bundles of electrons over the raster give the landing
//! tables the target's readout uses: where the spot lands, its shape, and
//! how many of its electrons can land on a surface at a given potential.

use super::fields::Fields;
use super::spec::Spec;
use rayon::prelude::*;

/// Electron charge to mass (C/kg) and the electron-volt (J).
pub const E_M: f64 = 1.758_820_01e11;
pub const EV: f64 = 1.602_176_634e-19;
const M_E: f64 = 9.109_383_7e-31;

/// The target's surface potential the bundles are traced to (V): a few
/// volts above the cathode so every electron lands in the trace. Whether one
/// lands on a surface at another potential is decided from its energy across
/// the axis (`t_ev`), which the decelerating field (along the axis) does not
/// change: energy is conserved exactly that way, where the integrator's
/// along-axis energy is good to a fraction of a volt.
pub const TRACE_SURFACE: f64 = 3.0;

/// One traced electron's end.
#[derive(Clone, Copy, Debug, Default)]
pub struct Landing {
    /// Where on the target (tube coordinates, m).
    pub x: f64,
    pub y: f64,
    /// Kinetic energy across the axis as it lands (eV): what it cannot use
    /// to reach a surface below the cathode's potential.
    pub t_ev: f64,
    /// Its whole kinetic energy as it lands (eV; for tests).
    pub ke_ev: f64,
    /// Whether it reached the target (not the wall).
    pub ok: bool,
}

/// One electron's start at the G2 aperture.
#[derive(Clone, Copy, Debug)]
pub struct Start {
    pub p: [f64; 3],
    pub v: [f64; 3],
}

/// The k-th of a low-discrepancy set of starts (Halton sequences): a point
/// of the crossover (Gaussian), a point of the aperture (uniform), the
/// electron through both.
pub fn start(s: &Spec, k: usize) -> Start {
    let h = |mut i: usize, b: usize| {
        let (mut f, mut r) = (1.0f64, 0.0f64);
        i += 1;
        while i > 0 {
            f /= b as f64;
            r += f * (i % b) as f64;
            i /= b;
        }
        r
    };
    let ra = 0.5 * s.aperture * h(k, 2).sqrt();
    let phi = std::f64::consts::TAU * h(k, 3);
    let (x, y) = (ra * phi.cos(), ra * phi.sin());
    // the crossover's point (Box–Muller)
    let (u1, u2) = (h(k, 5).max(1e-12), h(k, 7));
    let g = (-2.0 * u1.ln()).sqrt();
    let (cx, cy) = (s.crossover_sigma * g * (std::f64::consts::TAU * u2).cos(), s.crossover_sigma * g * (std::f64::consts::TAU * u2).sin());
    let (tx, ty) = ((x - cx) / s.crossover, (y - cy) / s.crossover);
    let v0 = (2.0 * E_M * s.v_g2).sqrt();
    let vz = -(1.0 - tx * tx - ty * ty).max(0.0).sqrt();
    Start { p: [x, y, s.g2_z - 0.05e-3], v: [v0 * tx, v0 * ty, v0 * vz] }
}

#[inline]
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// The Boris push: the velocity `v` turned by B and kicked by E over `dt`.
#[inline]
fn boris(v: [f64; 3], e: [f64; 3], b: [f64; 3], dt: f64) -> [f64; 3] {
    let h = -0.5 * E_M * dt;
    let vm = [v[0] + h * e[0], v[1] + h * e[1], v[2] + h * e[2]];
    let t = [h * b[0], h * b[1], h * b[2]];
    let t2 = t[0] * t[0] + t[1] * t[1] + t[2] * t[2];
    let sv = [2.0 * t[0] / (1.0 + t2), 2.0 * t[1] / (1.0 + t2), 2.0 * t[2] / (1.0 + t2)];
    let c = cross(vm, t);
    let vp = [vm[0] + c[0], vm[1] + c[1], vm[2] + c[2]];
    let c2 = cross(vp, sv);
    [vm[0] + c2[0] + h * e[0], vm[1] + c2[1] + h * e[1], vm[2] + c2[2] + h * e[2]]
}

/// Flies one electron to the target: leapfrog (positions at whole steps,
/// velocities half a step between, the Boris push between them), the step
/// adapted to the fields. `path`, when given, gets its positions (every few
/// steps, and the end).
pub fn fly(f: &Fields, focus: f64, wall_r: f64, st: Start, mut path: Option<&mut Vec<[f32; 3]>>) -> Landing {
    let top = f.coil.z0 + f.coil.dz * (f.coil.nz - 1) as f64;
    // the step: a hundredth of a gyration, a step in space that shrinks
    // towards the target (where the electron slows to nothing), at most 1 %
    // of its speed changed by the electric field, and ending just past the
    // mesh's plane rather than across it (the field changes there at once)
    let step = |x: &[f64; 3], v: &[f64; 3], e: &[f64; 3], b: &[f64; 3]| {
        let speed = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1.0);
        let mut dt = (0.25 * x[2]).clamp(0.2e-6, 0.1e-3) / speed;
        // (and not below a femtosecond: an electron turning back would
        // otherwise take ever shorter steps to its turning point)
        let bm = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
        if bm > 0.0 {
            dt = dt.min(std::f64::consts::TAU / (E_M * bm) / 100.0);
        }
        let em = (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt();
        if em > 0.0 {
            dt = dt.min(0.01 * speed / (E_M * em));
        }
        dt.max(1e-15)
    };
    let mut x = st.p;
    let (e, b) = (f.e_at(x), f.b_at(x, focus));
    let mut dt = step(&x, &st.v, &e, &b);
    let mut v = boris(st.v, e, b, 0.5 * dt);
    if let Some(p) = path.as_deref_mut() {
        p.push([x[0] as f32, x[1] as f32, x[2] as f32]);
    }
    for n in 0..400_000 {
        let xn = [x[0] + v[0] * dt, x[1] + v[1] * dt, x[2] + v[2] * dt];
        if xn[2] <= 0.0 {
            // landed during this drift: where it crossed z = 0
            let a = x[2] / (x[2] - xn[2]).max(1e-30);
            let (lx, ly) = (x[0] + (xn[0] - x[0]) * a, x[1] + (xn[1] - x[1]) * a);
            if let Some(p) = path.as_deref_mut() {
                p.push([lx as f32, ly as f32, 0.0]);
            }
            let t_ev = 0.5 * M_E * (v[0] * v[0] + v[1] * v[1]) / EV;
            let ke_ev = 0.5 * M_E * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) / EV;
            return Landing { x: lx, y: ly, t_ev, ke_ev, ok: true };
        }
        // through the mesh: stop on its plane, set the energy to the mesh's
        // potential exactly (the sum of the gun's field over the steps is
        // good to a few volts in a thousand; the landing needs the energy to
        // a fraction of a volt, and the gap's field is uniform and exact),
        // and start the leapfrog afresh in the gap (its field changes at the
        // plane at once: a kick spanning the plane would apply it early)
        if x[2] >= f.mesh_z && xn[2] < f.mesh_z && v[2] < 0.0 {
            let t1 = (x[2] - f.mesh_z) / -v[2];
            x = [x[0] + v[0] * t1, x[1] + v[1] * t1, f.mesh_z - 1e-12];
            let sp = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            let k = (2.0 * E_M * f.mesh_v).sqrt() / sp.max(1.0);
            v = [v[0] * k, v[1] * k, v[2] * k];
            let (e, b) = (f.e_at(x), f.b_at(x, focus));
            dt = step(&x, &v, &e, &b);
            v = boris(v, e, b, 0.5 * dt);
            continue;
        }
        // (a drift that would cross the plane ends short of it, on it)
        x = xn;
        if x[0] * x[0] + x[1] * x[1] > wall_r * wall_r || x[2] > top || v[2] > 0.0 && x[2] < f.mesh_z {
            if let Some(p) = path.as_deref_mut() {
                p.push([x[0] as f32, x[1] as f32, x[2] as f32]);
            }
            return Landing { x: x[0], y: x[1], t_ev: 0.0, ke_ev: 0.0, ok: false };
        }
        if n % 6 == 0 {
            if let Some(p) = path.as_deref_mut() {
                p.push([x[0] as f32, x[1] as f32, x[2] as f32]);
            }
        }
        let (e, b) = (f.e_at(x), f.b_at(x, focus));
        let dn = step(&x, &v, &e, &b);
        v = boris(v, e, b, 0.5 * (dt + dn));
        dt = dn;
    }
    Landing::default()
}

/// The camera's setup and its landing tables.
#[derive(Clone, Debug)]
pub struct Setup {
    /// Focus coil ampere-turns, and the field it makes at the coil's centre
    /// (gauss).
    pub focus: f64,
    pub focus_gauss: f64,
    /// Yoke: dipole fields (T) per unit of raster coordinate: [bx per u,
    /// bx per v, by per u, by per v].
    pub yoke: [f64; 4],
    /// The spot's RMS radius at the centre (m).
    pub spot_rms: f64,
    /// The crossover's sigma fitted for the datasheet's resolution (m).
    pub crossover_sigma: f64,
}

/// Where the picture's raster coordinate (u right, v down, ±0.5) is meant to
/// land on the target, in tube coordinates (the lens's image is upside down:
/// x along the camera's right, y along its up).
pub fn aim(s: &Spec, u: f64, v: f64) -> (f64, f64) {
    (-u * s.scan_w, v * s.scan_h)
}

/// Deflection fields for a raster coordinate.
pub fn deflect(y: &[f64; 4], u: f64, v: f64) -> (f64, f64) {
    (y[0] * u + y[1] * v, y[2] * u + y[3] * v)
}

/// The spread of a set of landings about their centre (m, RMS radius).
fn rms(l: &[Landing]) -> (f64, f64, f64) {
    let ok: Vec<&Landing> = l.iter().filter(|l| l.ok).collect();
    if ok.is_empty() {
        return (0.0, 0.0, 1.0);
    }
    let n = ok.len() as f64;
    let (mx, my) = (ok.iter().map(|l| l.x).sum::<f64>() / n, ok.iter().map(|l| l.y).sum::<f64>() / n);
    let r2 = ok.iter().map(|l| (l.x - mx).powi(2) + (l.y - my).powi(2)).sum::<f64>() / n;
    (mx, my, r2.sqrt() + (l.len() as f64 - n) * 1e-3)
}

/// Sets the camera up: focus for the smallest spot at the centre (golden
/// section over the coil's current, about the datasheet's field: the one-
/// loop focus), then the yoke's gains and rotation so the raster's edges land
/// on the scanned area's. `focus_trim` scales the found focus (the camera's
/// focus control).
pub fn setup(s0: &Spec, f: &mut Fields, focus_trim: f64) -> Setup {
    // the crossover for the datasheet's resolution: the spot's sigma grows
    // with it (its image, focused afresh each time): bisect on it, 0.5 to
    // 100 µm
    let mut s = *s0;
    let sigma_of = |s: &Spec, f: &mut Fields| {
        let st = setup_with(s, f, 1.0);
        (st.spot_rms / std::f64::consts::SQRT_2, st)
    };
    let (mut lo, mut hi) = (0.5e-6f64, 100e-6f64);
    s.crossover_sigma = s0.crossover_sigma.clamp(lo, hi);
    let (mut sigma, mut st) = sigma_of(&s, f);
    for _ in 0..14 {
        if (sigma - s0.spot_sigma).abs() < 0.02 * s0.spot_sigma {
            break;
        }
        if sigma < s0.spot_sigma {
            lo = s.crossover_sigma;
        } else {
            hi = s.crossover_sigma;
        }
        s.crossover_sigma = (lo * hi).sqrt();
        (sigma, st) = sigma_of(&s, f);
    }
    if focus_trim != 1.0 {
        st = setup_with(&s, f, focus_trim);
    }
    st.crossover_sigma = s.crossover_sigma;
    st
}

fn setup_with(s: &Spec, f: &mut Fields, focus_trim: f64) -> Setup {
    let probe: Vec<Start> = (0..96).map(|k| start(s, k)).collect();
    f.bx = 0.0;
    f.by = 0.0;
    let spot = |f: &Fields, focus: f64| {
        let l: Vec<Landing> = probe.par_iter().map(|&st| fly(f, focus, s.wall_r, st, None)).collect();
        rms(&l).2
    };
    let (mut a, mut b) = (0.7 * f.coil_at, 1.4 * f.coil_at);
    let g = 0.618_033_988_75;
    let (mut c, mut d) = (b - g * (b - a), a + g * (b - a));
    let (mut fc, mut fd) = (spot(f, c), spot(f, d));
    for _ in 0..40 {
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - g * (b - a);
            fc = spot(f, c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + g * (b - a);
            fd = spot(f, d);
        }
        if (b - a) < 1e-5 * f.coil_at {
            break;
        }
    }
    let focus = 0.5 * (a + b) * focus_trim;
    let spot_rms = spot(f, focus);
    let centre_z = 0.5 * (s.coil[0] + s.coil[1]).clamp(0.0, s.g2_z);
    let focus_gauss = f.coil.at(0.0, centre_z)[1] * focus * 1e4;
    // the central electron, deflected
    let axial = Start { p: [0.0, 0.0, s.g2_z - 0.05e-3], v: [0.0, 0.0, -(2.0 * E_M * s.v_g2).sqrt()] };
    let land = |f: &mut Fields, bx: f64, by: f64| {
        f.bx = bx;
        f.by = by;
        let l = fly(f, focus, s.wall_r, axial, None);
        f.bx = 0.0;
        f.by = 0.0;
        (l.x, l.y)
    };
    let o = land(f, 0.0, 0.0);
    // the linear map: landing per tesla of each dipole
    let dlt = 1e-5;
    let jx = land(f, dlt, 0.0);
    let jy = land(f, 0.0, dlt);
    let j = [[(jx.0 - o.0) / dlt, (jy.0 - o.0) / dlt], [(jx.1 - o.1) / dlt, (jy.1 - o.1) / dlt]];
    let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
    let inv = [[j[1][1] / det, -j[0][1] / det], [-j[1][0] / det, j[0][0] / det]];
    // fields for a wanted landing (x, y), from the linear map
    let want = |x: f64, y: f64| (inv[0][0] * (x - o.0) + inv[0][1] * (y - o.1), inv[1][0] * (x - o.0) + inv[1][1] * (y - o.1));
    let (ux, uy) = want(aim(s, 1.0, 0.0).0, aim(s, 1.0, 0.0).1);
    let (vx, vy) = want(aim(s, 0.0, 1.0).0, aim(s, 0.0, 1.0).1);
    let mut yoke = [ux, vx, uy, vy];
    // size: the edges' middles on the scanned area's edges (the yoke is not
    // quite linear across its whole sweep)
    for _ in 0..4 {
        let (bx, by) = deflect(&yoke, 0.5, 0.0);
        let l = land(f, bx, by);
        let t = aim(s, 0.5, 0.0);
        let k = (t.0 * t.0 + t.1 * t.1).sqrt() / ((l.0 - o.0).powi(2) + (l.1 - o.1).powi(2)).sqrt().max(1e-12);
        yoke[0] *= k;
        yoke[2] *= k;
        let (bx, by) = deflect(&yoke, 0.0, 0.5);
        let l = land(f, bx, by);
        let t = aim(s, 0.0, 0.5);
        let k = (t.0 * t.0 + t.1 * t.1).sqrt() / ((l.0 - o.0).powi(2) + (l.1 - o.1).powi(2)).sqrt().max(1e-12);
        yoke[1] *= k;
        yoke[3] *= k;
    }
    Setup { focus, focus_gauss, yoke, spot_rms, crossover_sigma: s.crossover_sigma }
}

/// Landing tables over the raster: per node of an `NU` × `NV` grid (raster
/// coordinates ±`EDGE`), the spot's centre, its shape (a `PROFILE`² density
/// over a box about the centre) and its acceptance: the share of its
/// electrons that land on a surface at a potential against the cathode,
/// over `ACCEPT` steps from `ACCEPT_LO` to `ACCEPT_HI` volts.
pub const NU: usize = 17;
pub const NV: usize = 13;
pub const EDGE: f64 = 0.52;
pub const PROFILE: usize = 16;
pub const ACCEPT: usize = 32;
pub const ACCEPT_LO: f64 = -1.5;
pub const ACCEPT_HI: f64 = 0.5;
/// Floats per node: centre x, y, box half-size, spare, the profile, the
/// acceptance.
pub const NODE_FLOATS: usize = 4 + PROFILE * PROFILE + ACCEPT;

/// The share of electrons of thermal energy ε (Γ(2, kT): the energy
/// distribution of the electrons a hot cathode emits) above `x` eV.
pub fn above(x: f64, kt: f64) -> f64 {
    if x <= 0.0 {
        1.0
    } else {
        (1.0 + x / kt) * (-x / kt).exp()
    }
}

/// The landing tables, and electrons' paths for the debug view.
#[derive(Clone, Debug, Default)]
pub struct Tables {
    pub nodes: Vec<f32>,
    /// Paths of a few electrons of a few nodes (tube coordinates, m).
    pub paths: Vec<Vec<[f32; 3]>>,
    /// The spot's RMS radius at each node (m), for tests and the panel.
    pub rms: Vec<f64>,
    /// Electrons that did not reach the target.
    pub lost: usize,
}

/// Traces the bundles: `per` electrons a node. Paths for the debug view:
/// `show` electrons of each of the centre, corners and edges' middles.
pub fn tables(s0: &Spec, f: &Fields, setup: &Setup, per: usize, show: usize) -> Tables {
    let s = &Spec { crossover_sigma: setup.crossover_sigma, ..*s0 };
    let nodes: Vec<(usize, usize)> = (0..NV).flat_map(|j| (0..NU).map(move |i| (i, j))).collect();
    let shown = |i: usize, j: usize| (i == 0 || i == NU / 2 || i == NU - 1) && (j == 0 || j == NV / 2 || j == NV - 1);
    let out: Vec<(Vec<f32>, Vec<Vec<[f32; 3]>>, f64, usize)> = nodes
        .par_iter()
        .map(|&(i, j)| {
            let u = -EDGE + 2.0 * EDGE * i as f64 / (NU - 1) as f64;
            let v = -EDGE + 2.0 * EDGE * j as f64 / (NV - 1) as f64;
            let mut fl = f.clone();
            let (bx, by) = deflect(&setup.yoke, u, v);
            fl.bx = bx;
            fl.by = by;
            let mut paths = Vec::new();
            let lands: Vec<Landing> = (0..per)
                .map(|k| {
                    if shown(i, j) && k < show {
                        let mut p = Vec::new();
                        let l = fly(&fl, setup.focus, s.wall_r, start(s, k), Some(&mut p));
                        paths.push(p);
                        l
                    } else {
                        fly(&fl, setup.focus, s.wall_r, start(s, k), None)
                    }
                })
                .collect();
            let ok: Vec<&Landing> = lands.iter().filter(|l| l.ok).collect();
            let lost = lands.len() - ok.len();
            let n = ok.len().max(1) as f64;
            let (mx, my) = (ok.iter().map(|l| l.x).sum::<f64>() / n, ok.iter().map(|l| l.y).sum::<f64>() / n);
            let sx = (ok.iter().map(|l| (l.x - mx).powi(2)).sum::<f64>() / n).sqrt();
            let sy = (ok.iter().map(|l| (l.y - my).powi(2)).sum::<f64>() / n).sqrt();
            let half = 4.0 * sx.max(sy).max(2e-6);
            let mut node = vec![0.0f32; NODE_FLOATS];
            node[0] = mx as f32;
            node[1] = my as f32;
            node[2] = half as f32;
            // the profile: each landing spread over its neighbourhood
            // (a kernel of 0.6 bin), normalised to a density per m²
            let nb = PROFILE as f64;
            let bin = 2.0 * half / nb;
            let mut prof = vec![0.0f64; PROFILE * PROFILE];
            let kern = 0.6f64;
            for l in &ok {
                let (fx, fy) = ((l.x - mx + half) / bin - 0.5, (l.y - my + half) / bin - 0.5);
                for b in 0..PROFILE {
                    let wy = (-0.5 * ((b as f64 - fy) / kern).powi(2)).exp();
                    if wy < 1e-4 {
                        continue;
                    }
                    for a in 0..PROFILE {
                        let wx = (-0.5 * ((a as f64 - fx) / kern).powi(2)).exp();
                        prof[b * PROFILE + a] += wx * wy;
                    }
                }
            }
            let total: f64 = prof.iter().sum::<f64>() * bin * bin;
            for (k, p) in prof.iter().enumerate() {
                node[4 + k] = (p / total.max(1e-30)) as f32;
            }
            // acceptance
            for k in 0..ACCEPT {
                let volts = ACCEPT_LO + (ACCEPT_HI - ACCEPT_LO) * k as f64 / (ACCEPT - 1) as f64;
                let a = ok.iter().map(|l| above(l.t_ev - volts, s.kt_ev)).sum::<f64>() / per as f64;
                node[4 + PROFILE * PROFILE + k] = a as f32;
            }
            (node, paths, (sx * sx + sy * sy).sqrt(), lost)
        })
        .collect();
    let mut t = Tables::default();
    for (node, paths, r, lost) in out {
        t.nodes.extend(node);
        t.paths.extend(paths);
        t.rms.push(r);
        t.lost += lost;
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tubecam::spec::{Kind, Size};

    /// The Boris push: a uniform magnetic field turns an electron in a
    /// circle of radius m v / e B and keeps its speed; an electric field
    /// alone gives it e V.
    #[test]
    fn boris_is_exact_enough() {
        let s = Spec::get(Kind::Saticon, Size::TwoThirds);
        let mut f = Fields::solve(&s, 0.0);
        // a uniform 50 G field along z, nothing else
        f.coil.v.iter_mut().for_each(|v| *v = [0.0, 1.0]);
        f.e.phi.iter_mut().for_each(|v| *v = 300.0);
        f.mesh_e = 0.0;
        f.mesh_v = 300.0;
        let b = 50e-4;
        let v0 = (2.0 * E_M * 300.0).sqrt();
        // straight down the axis with a small sideways speed: lands a full
        // turn later where it would without the sideways speed, if the flight
        // takes one gyration
        let vt = 0.01 * v0;
        let period = std::f64::consts::TAU / (E_M * b);
        let len = v0 * period;
        let mut g = f.clone();
        let st = Start { p: [0.0, 0.0, len], v: [vt, 0.0, -v0] };
        g.coil.z0 = 0.0;
        g.coil.dz = len;
        let l = fly(&g, b, 1.0, st, None);
        assert!(l.ok);
        assert!(l.x.abs() < 1e-3 * vt / (E_M * b) && l.y.abs() < 1e-3 * vt / (E_M * b), "{l:?}, gyration radius {}", vt / (E_M * b));
        let t_ev = 0.5 * M_E * vt * vt / EV;
        assert!((l.t_ev - t_ev).abs() < 1e-4 * t_ev, "{} {}", l.t_ev, t_ev);
    }

    /// Set up as a technician would: the one-loop focus is found near the
    /// datasheet's field, the spot is the aperture's size, and the raster's
    /// edges land on the scanned area's.
    #[test]
    fn setup_focuses_and_sizes() {
        for (kind, size) in [(Kind::Saticon, Size::TwoThirds), (Kind::Saticon, Size::One), (Kind::Vidicon, Size::TwoThirds), (Kind::Vidicon, Size::One)] {
            let s = Spec::get(kind, size);
            let mut f = Fields::solve(&s, TRACE_SURFACE);
            let st = setup(&s, &mut f, 1.0);
            eprintln!("{}: focus {:.1} G (datasheet {:.0}), spot RMS {:.1} µm, crossover sigma {:.1} µm, yoke {:.2?} G", s.name, st.focus_gauss, s.focus_gauss, st.spot_rms * 1e6, st.crossover_sigma * 1e6, st.yoke.map(|b| b * 1e4));
            assert!(st.focus_gauss > 0.6 * s.focus_gauss && st.focus_gauss < 1.5 * s.focus_gauss);
            // the spot as the datasheet's resolution asks
            assert!((st.spot_rms / std::f64::consts::SQRT_2 - s.spot_sigma).abs() < 0.08 * s.spot_sigma, "{} {}", st.spot_rms, s.spot_sigma);
            for (u, v) in [(0.5, 0.0), (0.0, 0.5), (-0.5, 0.0), (0.0, -0.5)] {
                let (bx, by) = deflect(&st.yoke, u, v);
                f.bx = bx;
                f.by = by;
                let axial = Start { p: [0.0, 0.0, s.g2_z - 0.05e-3], v: [0.0, 0.0, -(2.0 * E_M * s.v_g2).sqrt()] };
                let l = fly(&f, st.focus, s.wall_r, axial, None);
                // energy kept: it lands with what the surface's potential gives
                assert!((l.ke_ev - TRACE_SURFACE).abs() < 0.05, "{}: lands with {} eV", s.name, l.ke_ev);
                // and nearly square: little energy across the axis at the edges
                assert!(l.t_ev < 0.25, "{}: {u} {v} lands with {} eV across", s.name, l.t_ev);
                let t = aim(&s, u, v);
                assert!(((l.x - t.0).powi(2) + (l.y - t.1).powi(2)).sqrt() < 0.02 * s.scan_h, "{u} {v}: {l:?} {t:?}");
            }
        }
    }
}




