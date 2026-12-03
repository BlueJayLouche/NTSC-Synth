//! Shape generators for facet chains (P5b, owner I.11): the ONLY code that knows what curve a
//! chain approximates. They place the facets' points; the tracer, the physical optics, the
//! channel and the heatmap see a polyline of thin facets and nothing else (no focal point, gain
//! or pattern is stored or computed anywhere — a test guards that the solver files never read
//! these shapes' parameters). Focusing, squint, defocus or no gain at all then follow from the
//! facets' coherent PO sum for whatever feed the scene has, wherever it is.
//!
//! Local frame of a reflector: its vertex at the origin, its axis along +x (the concave side
//! faces +x), the aperture across y ∈ [−D/2, D/2]; then rotated by `az` and moved to `pos`.
//! * parabola, focal length f: x = y²/(4f);
//! * circular arc, radius R: x = R − √(R² − y²) (a spherical-cap reflector's 2D cut: focuses
//!   with aberration, the classic contrast to the parabola).
//! * polyline: the given points as facets.
//!
//! Facet count (owner I.11 b): the default is the fewest facets, evenly spaced in y, whose sag
//! (largest distance between a facet and the curve) is ≤ λ/16 at the top of the band; a smaller
//! count set by the user is kept and warned about.

use super::physics::C0;
use super::V2;

/// The curve of a shape in its local frame, parameter t ∈ [0, 1] across the aperture.
#[derive(Clone, Copy, Debug)]
pub enum Curve {
    Parabola { aperture: f64, focal: f64 },
    Arc { aperture: f64, radius: f64 },
}

impl Curve {
    pub fn at(&self, t: f64) -> V2 {
        match *self {
            Curve::Parabola { aperture, focal } => {
                let y = (t - 0.5) * aperture;
                V2::new(y * y / (4.0 * focal), y)
            }
            Curve::Arc { aperture, radius } => {
                let y = (t - 0.5) * aperture;
                V2::new(radius - (radius * radius - y * y).max(0.0).sqrt(), y)
            }
        }
    }
    /// n facets, evenly spaced in t: n + 1 points.
    pub fn points(&self, n: usize) -> Vec<V2> {
        (0..=n).map(|i| self.at(i as f64 / n as f64)).collect()
    }
    /// The largest distance between the curve and the chords of an n-facet chain (sampled
    /// densely per facet).
    pub fn max_sag(&self, n: usize) -> f64 {
        let mut worst = 0.0f64;
        for i in 0..n {
            let (t0, t1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
            let (a, b) = (self.at(t0), self.at(t1));
            let d = b - a;
            let l = d.len().max(1e-12);
            for s in 1..64 {
                let q = self.at(t0 + (t1 - t0) * s as f64 / 64.0);
                worst = worst.max(((q - a).cross(d) / l).abs());
            }
        }
        worst
    }
    /// The fewest facets with sag ≤ `tol` (≤ 4096).
    pub fn facets_for_sag(&self, tol: f64) -> usize {
        let mut n = 1usize;
        loop {
            let s = self.max_sag(n);
            if s <= tol || n >= 4096 {
                return n;
            }
            // sag ∝ 1/n²: jump close, then step
            n = (n + 1).max(((n as f64) * (s / tol).sqrt() * 0.98).floor() as usize).min(4096);
        }
    }
}

/// λ/16 at the band's top frequency (Hz): the largest facet sag allowed (owner I.11 b).
pub fn sag_limit(f_top: f64) -> f64 {
    C0 / f_top.max(1.0) / 16.0
}

/// A chain's world points from its JSON description (`shape` "parabola" | "arc" | "poly"):
/// local curve → `facets` (0 = from the sag rule at `f_top`) → rotated by `az_deg` (the axis
/// direction, the way the concave side faces) and moved to `pos` (the vertex). Problems go to
/// `warn` with the chain's id.
#[allow(clippy::too_many_arguments)]
pub fn chain_points(id: u32, shape: &str, pos: [f64; 2], az_deg: f64, aperture: f64, focal: f64, radius: f64, facets: u32, pts: &[[f64; 2]], f_top: f64, warn: &mut Vec<String>) -> Vec<V2> {
    let curve = match shape {
        "poly" | "polyline" => return pts.iter().map(|p| V2::new(p[0], p[1])).collect(),
        "parabola" => {
            if !(focal > 0.0) {
                warn.push(format!("reflector {id}: focal length must be > 0"));
                return Vec::new();
            }
            Curve::Parabola { aperture, focal }
        }
        "arc" => Curve::Arc { aperture, radius: radius.max(0.5 * aperture + 1e-9) },
        s => {
            warn.push(format!("reflector {id}: unknown shape \"{s}\""));
            return Vec::new();
        }
    };
    if !(aperture > 0.0) {
        warn.push(format!("reflector {id}: aperture must be > 0"));
        return Vec::new();
    }
    let tol = sag_limit(f_top);
    let need = curve.facets_for_sag(tol);
    let n = if facets == 0 {
        need
    } else {
        let n = facets.clamp(1, 4096) as usize;
        if n < need {
            warn.push(format!(
                "reflector {id}: {n} facets leave a sag of {:.3} m, more than λ/16 = {:.3} m at {:.1} MHz (the top of the band): {need} facets would keep it",
                curve.max_sag(n),
                tol,
                f_top * 1e-6
            ));
        }
        n
    };
    let (c, s) = (az_deg.to_radians().cos(), az_deg.to_radians().sin());
    curve.points(n).into_iter().map(|q| V2::new(pos[0] + c * q.x - s * q.y, pos[1] + s * q.x + c * q.y)).collect()
}
