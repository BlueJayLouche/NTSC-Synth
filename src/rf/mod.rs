//! Radio-waves module (v0.9.x): the physics core (P1: CPU, f64) and the patch module (P3).
//!
//! A true 2D, top-down radio world (x, y in metres; walls / blocks infinite along z). Time
//! convention e^{+jωt}: a delay τ is e^{−j2πfτ}, outgoing cylindrical waves are H0^(2).
//! Polarisation: vertical only (TMz, E along z — owner decision I.6); the APIs take `Pol` so
//! TEz can be added later without changing call sites.
//!
//! * `physics`   — 2D Green's function, ITU-R P.2040 materials, TMz Fresnel / slab, UTD F(X),
//!                 Kouyoumjian–Pathak wedge with the Luebbers lossy heuristic.
//! * `antenna`   — 2D MoM of parallel line currents (dipole, Yagi, LPDA, corner, array), horn
//!                 aperture, custom tables; complex pattern LUTs per coarse frequency.
//! * `scene`     — walls / blocks / lossy regions compiled to primitives and diffracting wedges.
//! * `trace_cpu` — 2D SBR (wavefront by depth, ray adjacency, beams with exact boundary rays),
//!                 hash dedup, image-method refinement, vertex diffraction sources, beam field.
//! * `channel`   — per-path coefficients C_p(f) on 33 coarse frequencies, H(f) on the band grid,
//!                 time limiting to taps.
//! * `module`    — (P3) the patch module "rf_field": modulators / band inputs → channels → probe jacks.
//! * `scene_json`— (P3) the scene as saved in the node data, example scenes.
//! * `worker`    — (P3) the channel worker thread: trace, calibrated H per (feed, probe), noise.
//! * `conv`      — (P3) overlap-save convolution with crossfades and P.372 noise.
//! * `gpu`       — (P4) the GPU tracer: own wgpu device, self-test, ray trees / dedup / leg
//!                 validation in WGSL (ray query or compute grid), the H kernel; fallback chain.
//! * `po`        — (P5b) physical optics over one straight facet (curved reflectors as chains).
//! * `shapes`    — (P5b) shape generators placing a chain's facets (parabola, arc, polyline).
//! * `editor`    — (P6) the face's scene editor model: tools, hit testing, snapping, undo.
//! * `fantab`    — (v0.8.113) a vertex fan's UTD sum as a (φ, s) table for the heatmap's cells.
//! * `heatmap`   — (P5) the live field heatmap: beams rastered on the GPU (`gpu::heat`) or the
//!                 CPU, absolute levels, the image (Power / |E| / Phase / Wave), its worker.
//! * `budget`    — (P7) the CPU / GPU budget governor: measured CPU (thread clocks, timed chunks)
//!                 and GPU time (timestamps), token buckets, reduction levels.
//!
//! Design: `scratchpad/rf/RF_DESIGN.md` (§B physics, §C algorithms). Later phases add the band
//! cable (P2), the module (P3), the GPU tracer (P4), heatmap (P5), editor (P6), budget (P7).

pub mod antenna;
pub mod budget;
pub mod channel;
pub mod conv;
pub mod diag;
pub mod editor;
pub mod fantab;
pub mod gpu;
pub mod heatmap;
pub mod module;
pub mod physics;
pub mod po;
pub mod scene;
pub mod scene_json;
pub mod shapes;
pub mod trace_cpu;
pub mod worker;
#[cfg(test)]
mod reference;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_p3;
#[cfg(test)]
mod tests_p5;
#[cfg(test)]
mod tests_p5b;
#[cfg(test)]
mod tests_p6;
#[cfg(test)]
mod tests_p7;
#[cfg(test)]
mod tests_p8;
#[cfg(test)]
mod tests_p9;
#[cfg(test)]
mod tests_p10;
#[cfg(test)]
pub(crate) mod test_cap;

pub use rustfft::num_complex::Complex64 as C64;

/// 2D point / vector in metres.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct V2 {
    pub x: f64,
    pub y: f64,
}

impl V2 {
    #[inline]
    pub const fn new(x: f64, y: f64) -> V2 {
        V2 { x, y }
    }
    #[inline]
    pub fn dot(self, o: V2) -> f64 {
        self.x * o.x + self.y * o.y
    }
    /// z of the 3D cross product (positive: `o` is counter-clockwise of `self`).
    #[inline]
    pub fn cross(self, o: V2) -> f64 {
        self.x * o.y - self.y * o.x
    }
    #[inline]
    pub fn len(self) -> f64 {
        self.x.hypot(self.y)
    }
    #[inline]
    pub fn norm(self) -> V2 {
        let l = self.len();
        if l > 0.0 {
            V2::new(self.x / l, self.y / l)
        } else {
            V2::new(1.0, 0.0)
        }
    }
    /// Angle from +x, radians in (−π, π].
    #[inline]
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    #[inline]
    pub fn from_angle(a: f64) -> V2 {
        V2::new(a.cos(), a.sin())
    }
    /// Left normal (rotated +90°).
    #[inline]
    pub fn perp(self) -> V2 {
        V2::new(-self.y, self.x)
    }
}

impl std::ops::Add for V2 {
    type Output = V2;
    #[inline]
    fn add(self, o: V2) -> V2 {
        V2::new(self.x + o.x, self.y + o.y)
    }
}
impl std::ops::Sub for V2 {
    type Output = V2;
    #[inline]
    fn sub(self, o: V2) -> V2 {
        V2::new(self.x - o.x, self.y - o.y)
    }
}
impl std::ops::Mul<f64> for V2 {
    type Output = V2;
    #[inline]
    fn mul(self, s: f64) -> V2 {
        V2::new(self.x * s, self.y * s)
    }
}
impl std::ops::Neg for V2 {
    type Output = V2;
    #[inline]
    fn neg(self) -> V2 {
        V2::new(-self.x, -self.y)
    }
}

/// Wrap an angle to [0, 2π).
#[inline]
pub fn wrap_2pi(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let r = a.rem_euclid(t);
    if r >= t {
        0.0
    } else {
        r
    }
}
