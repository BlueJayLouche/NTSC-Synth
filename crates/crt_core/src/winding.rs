//! The yoke's field worked out from its windings instead of an assumed curve.
//!
//! Each coil is a stack of saddle-shaped wire loops laid on the funnel. Biot-Savart over
//! the wires, plus an image of each wire in the ferrite ring, gives the field on small
//! circles around the axis, slice by slice. The dipole and sextupole of those circles
//! are what the beam sees. A second, trim winding carries the sextupole the factory tunes
//! for self-convergence. Horizontal and vertical coils share one shape, turned by 90
//! degrees, whereas a real set usually winds the vertical coil as a toroid on the core.

use glam::DVec3;

/// Slices along the yoke.
pub const WIND_SLICES: usize = 48;
/// One row per slice: dipole share, its slope, built-in sextupole, trim sextupole.
pub type WindTable = [[f32; 4]; WIND_SLICES];

const LOOPS: usize = 12;
const RING_POINTS: usize = 12;
const RING_RADIUS: f64 = 0.006;
const LONG_SEGMENTS: usize = 24;
const END_SEGMENTS: usize = 10;

/// One straight piece of wire. The field is taken from its middle.
#[derive(Clone, Copy)]
struct Piece {
    at: DVec3,
    dl: DVec3,
}

fn add_path(path: &[DVec3], out: &mut Vec<Piece>) {
    for w in path.windows(2) {
        out.push(Piece { at: (w[0] + w[1]) * 0.5, dl: w[1] - w[0] });
    }
}

fn on_former(radius: &dyn Fn(f64) -> f64, angle: f64, z: f64) -> DVec3 {
    let r = radius(z);
    DVec3::new(r * angle.cos(), r * angle.sin(), z)
}

/// The upper loop at angle `phi` and the lower one that mirrors it, with their ferrite
/// images. Current runs along +z on the +x side, so the field on the axis is along +y.
fn saddle(radius: &dyn Fn(f64) -> f64, phi: f64, z0: f64, z1: f64, core: (f64, f64)) -> Vec<Piece> {
    let mut pieces = Vec::new();
    for side in [1.0, -1.0] {
        let (a, b) = (side * phi, side * (std::f64::consts::PI - phi));
        let mut path = Vec::new();
        for i in 0..=LONG_SEGMENTS {
            path.push(on_former(radius, a, z0 + (z1 - z0) * i as f64 / LONG_SEGMENTS as f64));
        }
        for i in 1..=END_SEGMENTS {
            path.push(on_former(radius, a + (b - a) * i as f64 / END_SEGMENTS as f64, z1));
        }
        for i in 1..=LONG_SEGMENTS {
            path.push(on_former(radius, b, z1 + (z0 - z1) * i as f64 / LONG_SEGMENTS as f64));
        }
        for i in 1..=END_SEGMENTS {
            path.push(on_former(radius, b + (a - b) * i as f64 / END_SEGMENTS as f64, z0));
        }
        add_path(&path, &mut pieces);
    }
    // Ferrite much more permeable than air: the core mirrors each wire within its length,
    // with the same current, at radius R^2/r.
    let images: Vec<Piece> = pieces
        .iter()
        .filter(|p| p.at.z > core.0 && p.at.z < core.1 && p.dl.z.abs() > 1e-9)
        .map(|p| {
            let r = p.at.truncate().length();
            let ring = radius(p.at.z) * 1.25;
            let k = ring * ring / (r * r);
            Piece { at: DVec3::new(p.at.x * k, p.at.y * k, p.at.z), dl: p.dl }
        })
        .collect();
    pieces.extend(images);
    pieces
}

fn biot_savart(pieces: &[Piece], p: DVec3) -> DVec3 {
    let mut b = DVec3::ZERO;
    for w in pieces {
        let r = p - w.at;
        let d2 = r.length_squared();
        b += w.dl.cross(r) / (d2 * d2.sqrt());
    }
    b
}

/// Dipole and sextupole of a set of wires on a circle round the axis at `z`.
fn harmonics(pieces: &[Piece], z: f64) -> (f64, f64) {
    let (mut c1, mut c3) = (0.0, 0.0);
    for i in 0..RING_POINTS {
        let a = i as f64 / RING_POINTS as f64 * std::f64::consts::TAU;
        let b = biot_savart(pieces, DVec3::new(RING_RADIUS * a.cos(), RING_RADIUS * a.sin(), z));
        // By + iBx = c1 + c3 (x + iy)^2 near the axis.
        c1 += b.y;
        c3 += b.y * (2.0 * a).cos() + b.x * (2.0 * a).sin();
    }
    let n = RING_POINTS as f64;
    (c1 / n, c3 / n / (RING_RADIUS * RING_RADIUS))
}

/// Builds the table between `z_start` and `z_end` for a yoke centred at `zc` with half
/// length `w`, whose windings lie at `radius(z)`.
pub fn build(z_start: f64, z_end: f64, zc: f64, w: f64, radius: &dyn Fn(f64) -> f64) -> WindTable {
    let core = (zc - 1.0 * w, zc + 0.85 * w);
    let z_at = |i: usize| z_start + (z_end - z_start) * i as f64 / (WIND_SLICES - 1) as f64;
    let dz = (z_end - z_start) / (WIND_SLICES - 1) as f64;
    let (mut base, mut trim) = ([[0.0_f64; 2]; WIND_SLICES], [[0.0_f64; 2]; WIND_SLICES]);
    for j in 0..LOOPS {
        // Inner turns are a little shorter, as they are in a nested saddle.
        let phi = (j as f64 + 0.5) / LOOPS as f64 * std::f64::consts::FRAC_PI_2;
        let inset = 0.002 * (LOOPS - 1 - j) as f64 / (LOOPS - 1) as f64;
        let wires = saddle(radius, phi, zc - 1.12 * w + inset, zc + 0.92 * w - inset, core);
        // The trim sits in the front half, where the beams are far enough from the axis
        // for a sextupole to reach them.
        let trim_wires = saddle(radius, phi, zc + 0.1 * w + inset, zc + 0.92 * w - inset, core);
        for i in 0..WIND_SLICES {
            // Turn counts follow cos(theta) for a dipole, cos(3 theta) for the trim.
            let (c1, c3) = harmonics(&wires, z_at(i));
            base[i][0] += c1 * phi.cos();
            base[i][1] += c3 * phi.cos();
            let (c1, c3) = harmonics(&trim_wires, z_at(i));
            trim[i][0] += c1 * (3.0 * phi).cos();
            trim[i][1] += c3 * (3.0 * phi).cos();
        }
    }
    // Same field integral as the plain yoke, so drive currents stay in the same units.
    let total: f64 = base.iter().map(|b| b[0]).sum::<f64>() * dz;
    let trim_total: f64 = trim.iter().map(|b| b[1]).sum::<f64>() * dz;
    let (scale, trim_scale) = (2.0 * w / total, 2.0 * w / trim_total);
    let mut table = [[0.0_f32; 4]; WIND_SLICES];
    for i in 0..WIND_SLICES {
        let (a, b) = (i.saturating_sub(1), (i + 1).min(WIND_SLICES - 1));
        table[i] = [
            (base[i][0] * scale) as f32,
            ((base[b][0] - base[a][0]) * scale / (dz * (b - a) as f64)) as f32,
            (base[i][1] * scale) as f32,
            (trim[i][1] * trim_scale) as f32,
        ];
    }
    table
}
