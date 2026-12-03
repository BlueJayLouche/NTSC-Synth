//! Triangle meshes for everything light can touch: faceplate glass, the
//! cabinet front panel with its inner lip, and the funnel and yoke behind it.

use crate::params::TubeParams;
use glam::Vec3;

#[derive(Default, Clone)]
pub struct Mesh {
    pub vertices: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

impl Mesh {
    fn quad_strip(&mut self, a: u32, b: u32, n: u32, closed: bool) {
        let count = if closed { n } else { n - 1 };
        for i in 0..count {
            let j = (i + 1) % n;
            self.indices.extend_from_slice(&[a + i, b + i, a + j, a + j, b + i, b + j]);
        }
    }
    /// Smooth normal at each vertex.
    pub fn vertex_normals(&self) -> Vec<Vec3> {
        let p = |i: u32| Vec3::from(self.vertices[i as usize]);
        let mut normals = vec![Vec3::ZERO; self.vertices.len()];
        for t in self.indices.chunks(3) {
            let n = (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
            for &i in t {
                normals[i as usize] += n;
            }
        }
        normals
    }

    /// Smooth normal and packed light map coordinate for all three corners of
    /// every triangle, in triangle order, for the shaders.
    pub fn corner_attributes(&self) -> Vec<[f32; 4]> {
        let normals = self.vertex_normals();
        let mut out = Vec::with_capacity(self.indices.len());
        for &i in &self.indices {
            let n = normals[i as usize].normalize_or_zero();
            out.push([n.x, n.y, n.z, 0.0]);
        }
        out
    }

}

fn grid(nx: u32, ny: u32, hx: f32, hy: f32, f: impl Fn(f32, f32) -> f32) -> Mesh {
    let mut m = Mesh::default();
    for j in 0..=ny {
        for i in 0..=nx {
            let x = (i as f32 / nx as f32 * 2.0 - 1.0) * hx;
            let y = (j as f32 / ny as f32 * 2.0 - 1.0) * hy;
            m.vertices.push([x, y, f(x, y)]);
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            let a = j * (nx + 1) + i;
            let b = a + 1;
            let c = a + nx + 1;
            let d = c + 1;
            m.indices.extend_from_slice(&[a, b, c, c, b, d]);
        }
    }
    m
}

/// Half-size of the faceplate glass. Larger than the picture: its rim sits behind the bezel.
pub fn glass_half(t: &TubeParams) -> (f32, f32) {
    (t.width() * 0.5 + 0.03, t.height() * 0.5 + 0.03)
}

pub fn glass_outer(t: &TubeParams) -> Mesh {
    let (hx, hy) = glass_half(t);
    grid(256, 192, hx, hy, |x, y| t.z_out(x, y))
}

/// Inner glass surface, plus the rim that closes the slab.
pub fn glass_inner(t: &TubeParams) -> Mesh {
    let (hx, hy) = glass_half(t);
    let (nx, ny) = (256, 192);
    let mut m = grid(nx, ny, hx, hy, |x, y| t.z_in(x, y));
    // Rim wall around the edge of the slab.
    let mut edge = Vec::new();
    for i in 0..nx {
        edge.push((i as f32 / nx as f32 * 2.0 - 1.0, -1.0));
    }
    for j in 0..ny {
        edge.push((1.0, j as f32 / ny as f32 * 2.0 - 1.0));
    }
    for i in 0..nx {
        edge.push((1.0 - i as f32 / nx as f32 * 2.0, 1.0));
    }
    for j in 0..ny {
        edge.push((-1.0, 1.0 - j as f32 / ny as f32 * 2.0));
    }
    let base = m.vertices.len() as u32;
    let n = edge.len() as u32;
    for &(a, b) in &edge {
        let (x, y) = (a * hx, b * hy);
        m.vertices.push([x, y, t.z_in(x, y)]);
    }
    for &(a, b) in &edge {
        let (x, y) = (a * hx, b * hy);
        m.vertices.push([x, y, t.z_out(x, y)]);
    }
    m.quad_strip(base, base + n, n, true);
    m
}

/// Rounded rectangle outline, counter-clockwise from the viewer's side.
pub fn rounded_rect(hx: f32, hy: f32, r: f32, seg: u32) -> Vec<(f32, f32)> {
    let mut v = Vec::new();
    let corners = [(hx - r, hy - r, 0.0), (-hx + r, hy - r, 90.0), (-hx + r, -hy + r, 180.0), (hx - r, -hy + r, 270.0)];
    for (cx, cy, start) in corners {
        for i in 0..=seg {
            let a = (start + 90.0 * i as f32 / seg as f32).to_radians();
            v.push((cx + r * a.cos(), cy + r * a.sin()));
        }
    }
    // Fixed subdivision of each straight run, so every ring has the same count
    // and the lip can follow the curved glass.
    let mut out = Vec::new();
    let arc = seg as usize + 1;
    for i in 0..v.len() {
        let a = v[i];
        let b = v[(i + 1) % v.len()];
        let n = if i % arc == arc - 1 { if (i / arc) % 2 == 0 { 40 } else { 30 } } else { 1 };
        for k in 0..n {
            let f = k as f32 / n as f32;
            out.push((a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f));
        }
    }
    out
}

/// Rounded rectangle whose corners ease in and out of the straight edges. A circular
/// corner meets a straight edge with a jump in curvature, which a glossy surface shows
/// as a kink in every reflection. These corners are superellipses, whose curvature
/// falls to nothing at both ends. Point for point it matches any other soft_rect.
pub fn soft_rect(hx: f32, hy: f32, r: f32, seg: u32) -> Vec<(f32, f32)> {
    const N: f32 = 2.5;
    // Reach along each edge that gives the same corner cut as a circle of radius r.
    let l = (r * 1.21).min(hx.min(hy) * 0.98);
    let corners = [(hx - l, hy - l, 0.0_f32), (-hx + l, hy - l, 90.0), (-hx + l, -hy + l, 180.0), (hx - l, -hy + l, 270.0)];
    let mut out = Vec::new();
    for (k, (cx, cy, start)) in corners.into_iter().enumerate() {
        let arc: Vec<(f32, f32)> = (0..=seg)
            .map(|i| {
                let a = 90.0 * i as f32 / seg as f32;
                let (ca, sa) = (a.to_radians().cos().abs(), a.to_radians().sin().abs());
                let rho = l / (ca.powf(N) + sa.powf(N)).powf(1.0 / N);
                let t = (a + start).to_radians();
                (cx + rho * t.cos(), cy + rho * t.sin())
            })
            .collect();
        let last = arc[seg as usize];
        out.extend(arc);
        // The straight run to the next corner.
        let (nx, ny, ns) = corners[(k + 1) % 4];
        let next = (nx + l * ns.to_radians().cos(), ny + l * ns.to_radians().sin());
        let n = if k % 2 == 0 { 64 } else { 48 };
        for i in 1..n {
            let f = i as f32 / n as f32;
            out.push((last.0 + (next.0 - last.0) * f, last.1 + (next.1 - last.1) * f));
        }
    }
    out
}

/// Sizes of the cabinet front.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cabinet {
    /// How far the panel stands proud of the glass centre.
    pub lip_depth: f32,
    /// Slope of the inner lip, opening width gained from back to front.
    pub lip_flare: f32,
    /// Width of the panel around the opening.
    pub panel_width: f32,
    /// Extra panel height below the opening, where a set has its controls.
    pub chin: f32,
    /// How far the opening overlaps the picture edge.
    pub overlap: f32,
    /// Corner radius of the panel's outer edge.
    pub corner: f32,
    /// Depth of the panel from its face back to the rear shell.
    pub depth: f32,
}

impl Default for Cabinet {
    fn default() -> Self {
        Self { lip_depth: 0.0075, lip_flare: 0.024, panel_width: 0.046, chin: 0.07, overlap: 0.002, corner: 0.016, depth: 0.095 }
    }
}

/// Outer size of the panel: half width, top, bottom, and z of the shell joint.
pub fn panel(t: &TubeParams, c: &Cabinet) -> (f32, f32, f32, f32) {
    let edge = c.lip_flare + c.panel_width + 0.0025 - c.overlap;
    let (hx, hy) = (t.width() * 0.5 + edge, t.height() * 0.5 + edge);
    (hx, hy, -hy - c.chin, t.glass_thickness + c.lip_depth - c.depth)
}

/// Front panel: the sloped lip that faces the tube, a fine step around it, the
/// front face with its control strip, and the side walls back to the shell joint.
/// The inner rings follow the tube face's rounded shape, the outer ones the
/// panel's tighter corners.
pub fn bezel(t: &TubeParams, c: &Cabinet) -> Mesh {
    let (hx, hy) = (t.width() * 0.5 - c.overlap, t.height() * 0.5 - c.overlap);
    let r0 = (t.corner_radius - c.overlap).max(0.004);
    let zf = t.glass_thickness + c.lip_depth;
    let (f, w) = (c.lip_flare, c.panel_width);
    let z_joint = zf - c.depth;
    // The lip as one smooth curve from the glass to the nose of the panel:
    // (offset from the opening as a share of the flare, share of the height).
    const LIP: [(f32, f32); 6] = [(0.0, 0.0), (0.3, 0.46), (0.62, 0.78), (0.9, 0.95), (0.97, 0.985), (1.06, 1.0)];
    let curve = |pts: &[(f32, f32)], u: f32| {
        let last = pts.len() as i32 - 1;
        let at = u * last as f32;
        let i = (at.floor() as i32).min(last - 1);
        let (t, get) = (at - i as f32, |k: i32| pts[k.clamp(0, last) as usize]);
        let (a, b, c, d) = (get(i - 1), get(i), get(i + 1), get(i + 2));
        let cr = |p0: f32, p1: f32, p2: f32, p3: f32| {
            0.5 * (2.0 * p1 + (p2 - p0) * t + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t * t + (3.0 * p1 - p0 - 3.0 * p2 + p3) * t * t * t)
        };
        (cr(a.0, b.0, c.0, d.0), cr(a.1, b.1, c.1, d.1))
    };
    // Rings as (offset from the opening, height, chin share). `Glass` follows the
    // curved glass, `Blend` runs from there to the panel face.
    enum H {
        Tuck,
        Blend(f32),
        Flat(f32),
    }
    let mut rings: Vec<(f32, H, f32)> = vec![(-0.002, H::Tuck, 0.0)];
    const LIP_RINGS: u32 = 28;
    for i in 0..=LIP_RINGS {
        let (o, h) = curve(&LIP, i as f32 / LIP_RINGS as f32);
        rings.push((o * f, H::Blend(h.clamp(0.0, 1.0)), 0.0));
    }
    let g = f * 1.06;
    for (off, z, chin) in [
        (g + 0.0028, zf, 0.0),
        (g + 0.0036, zf - 0.0011, 0.0),
        (g + 0.0048, zf - 0.0011, 0.0),
        (g + 0.0056, zf, 0.0),
        (f + 0.012, zf + 0.0004, 0.0),
    ] {
        rings.push((off, H::Flat(z), chin));
    }
    // The face in even steps, so per vertex light has somewhere to land.
    for i in 1..=10 {
        let k = i as f32 / 10.0;
        rings.push((f + 0.012 + (w - 0.023) * k, H::Flat(zf + 0.0004), k));
    }
    for (off, z, chin) in [
        (f + w - 0.004, zf - 0.0003, 1.0),
        (f + w - 0.0012, zf - 0.0024, 1.0),
        (f + w, zf - 0.0062, 1.0),
        (f + w + 0.0012, zf - 0.03, 1.0),
        (f + w + 0.0025, z_joint, 1.0),
        (f + w - 0.004, z_joint, 1.0),
    ] {
        rings.push((off, H::Flat(z), chin));
    }
    let mut m = Mesh::default();
    let mut n = 0;
    for (off, z, chin) in rings.iter() {
        let (off, chin) = (*off, *chin);
        // Corner radius eases from the tube's round to the panel's tight corner.
        let out = ((off - f) / (w * 0.6)).clamp(0.0, 1.0);
        let r = (r0 + off.max(-r0 * 0.5)) * (1.0 - out) + c.corner * out;
        let outline = soft_rect(hx + off, hy + off, r, 40);
        n = outline.len() as u32;
        for &(x, y) in outline.iter() {
            let py = if y < 0.0 { y - c.chin * chin } else { y };
            let pz = match z {
                // The lip rises off the curved glass and meets the flat face.
                H::Tuck => t.z_out(x, py) - 0.02,
                H::Blend(b) => (t.z_out(x, py) + 0.0004) * (1.0 - b) + zf * b,
                H::Flat(v) => *v,
            };
            m.vertices.push([x, py, pz]);
        }
    }
    for r in 0..rings.len() as u32 - 1 {
        // Winding keeps normals pointing towards the viewer and the tube axis.
        m.quad_strip(n * r, n * (r + 1), n, true);
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every point of the panel must be a real number, or whole faces vanish.
    #[test]
    fn panel_mesh_is_whole() {
        let m = bezel(&TubeParams::default(), &Cabinet::default());
        assert!(m.vertices.iter().flatten().all(|v| v.is_finite()));
    }
}
