//! (v0.8.113) A vertex fan's field factor as a table, for the heatmap.
//!
//! A cell lit by a fan's beam gets a·Σ_i e_i·D(φ, φ'_i; L_i)·e^{−jks}/√s (`heatmap`): the sum
//! over the fan's incident fields (~36 a fan in the office floor) of the UTD wedge coefficient
//! at the cell's departure angle φ and its distance s (through L_i = s'_i s/(s'_i + s)). Every
//! cell of every beam of the fan evaluated that sum — 36 wedge coefficients a cell, ~360 fan
//! beams over each cell of the office floor: 98 % of the heatmap's work. The sum depends on φ
//! and s alone, so it is worked out once per fan (and TX) on a grid of (φ, s) and each cell
//! interpolates it (the e^{−jks}/√s and the beam's own amplitude stay exact per cell):
//!
//! - angles: a uniform grid over the exterior (0, nπ) with `NODES_PER_TRANSITION` nodes across
//!   the narrowest UTD transition (√(2/kL) of the farthest incident field), plus a node at each
//!   incident field's shadow and reflection boundaries (φ' ± π, π − φ', (2n − 1)π − φ'), where
//!   D jumps by the geometric-optics field it makes continuous: those nodes hold both sides, so
//!   the jump stays exactly on the boundary line (interpolated across, it would leave a streak
//!   of wrong cells along every boundary); a grazing incidence's slope term also at the edges
//!   of the bands `physics::slope_phi` holds it constant over;
//! - distances: u = ln(s·s_ref/(s + s_ref)) (the L of the farthest incident field, s_ref its
//!   s') in steps of `LEVEL_STEP`, from the nearest cell to s = 20 s_ref (beyond: the last
//!   level, every L_i within 5 % of its far limit s'_i);
//! - lookup: the node interval of φ through buckets, linear in φ and in u.
//!
//! The CPU raster (`heatmap::raster_cpu`, f64) and the GPU's (`gpu::heat`, the values computed
//! on the GPU in f32 by `fantab.wgsl`) use the same layout.

use super::trace_cpu::Incident;
use super::C64;
use std::f64::consts::PI;

/// Angle nodes across the narrowest UTD transition (√(2/kL)): linear interpolation of the
/// transition's Fresnel-like shape to ~0.3 % of a value (the office floor's cells: 99 % within
/// 0.12 dB of the per-cell sum, `rf_fan_tables_match_the_exact_sum`; 16 nodes or levels 0.15
/// apart did not change that: the rest is the minima's cancellation, not the grid).
pub const NODES_PER_TRANSITION: f64 = 8.0;
/// Distance levels: steps of u = ln L_ref (L_ref = s·s_ref/(s + s_ref)). D depends on s only
/// through each L_i, smoothly in ln L (F's transition spreads over decades of kL).
pub const LEVEL_STEP: f64 = 0.3;
/// The offset of a boundary node's two sides (rad): f64 on the CPU; the GPU's f32 uses
/// `SIDE_F32` (inside its KP-limit band, where the one-sided form is exact).
pub const SIDE_F64: f64 = 1e-6;
pub const SIDE_F32: f64 = 2e-5;
/// At most this many angle nodes (a 5.8 GHz fan with 100 m incident paths needs ~4 000).
pub const NODES_MAX: usize = 6000;

/// The (φ, s) grid of one fan and TX.
#[derive(Clone, Debug)]
pub struct Layout {
    /// the wedge's exterior nπ (rad)
    pub ext: f64,
    /// node angles from face 0 (rad), ascending over [0, ext]
    pub phi: Vec<f64>,
    /// the node is an incident field's shadow / reflection boundary: its sides differ
    pub two: Vec<bool>,
    /// per bucket of the angle (`bscale` buckets a radian): the last node at or below the
    /// bucket's start
    pub bucket: Vec<u32>,
    pub bscale: f64,
    /// u = ln(s·s_ref/(s + s_ref)): level m at u0 + m·du, `ns` levels
    pub s_ref: f64,
    pub u0: f64,
    pub du: f64,
    pub ns: usize,
}

impl Layout {
    /// The grid for a wedge of exterior nπ, wavenumber k, the fan's incident fields of one TX,
    /// cells from `s_lo` out.
    pub fn new(n: f64, k: f64, incs: &[&Incident], s_lo: f64) -> Layout {
        let ext = n * PI;
        let s_lo = s_lo.max(1e-4);
        let s_ref = incs.iter().map(|i| i.s_in).fold(0.0, f64::max).max(4.0 * s_lo);
        // the narrowest transition: the farthest incident field's, far from the vertex
        let width = (2.0 / (k * s_ref).max(1e-9)).sqrt();
        let n_u = ((ext / (width / NODES_PER_TRANSITION)).ceil() as usize).clamp(32, NODES_MAX);
        let mut nodes: Vec<(f64, bool)> = (0..=n_u).map(|j| (ext * j as f64 / n_u as f64, false)).collect();
        let w = 4.0 * super::physics::GRAZE_STEP;
        for i in incs {
            let pp = i.phi_p;
            for b in [pp + PI, pp - PI, PI - pp, (2.0 * n - 1.0) * PI - pp] {
                // the boundary; a grazing incidence's slope term (`physics::slope_phi`) also
                // holds its value over a band of ±4 steps round each boundary taken mod 2π: the
                // band's edges and the boundary mod 2π
                let mut at = vec![b];
                if i.slope != 0 {
                    at.extend([b.rem_euclid(2.0 * PI), (b - w).rem_euclid(2.0 * PI), (b + w).rem_euclid(2.0 * PI)]);
                }
                for b in at {
                    if b > 2.0 * SIDE_F32 && b < ext - 2.0 * SIDE_F32 {
                        nodes.push((b, true));
                    }
                }
            }
        }
        nodes.sort_by(|a, b| a.0.total_cmp(&b.0));
        // (nodes closer than both sides' offsets: one, a boundary if either is)
        let mut merged: Vec<(f64, bool)> = Vec::with_capacity(nodes.len());
        for (p, two) in nodes {
            match merged.last_mut() {
                Some(last) if p - last.0 < 4.0 * SIDE_F32 => {
                    if two && !last.1 {
                        // (the boundary's angle exactly)
                        *last = (p, true);
                    }
                }
                _ => merged.push((p, two)),
            }
        }
        // (the end nodes stay at 0 and nπ)
        if let Some(l) = merged.last_mut() {
            if !l.1 {
                l.0 = ext;
            }
        }
        let phi: Vec<f64> = merged.iter().map(|m| m.0).collect();
        let two: Vec<bool> = merged.iter().map(|m| m.1).collect();
        let nb = (2 * phi.len()).max(64);
        let bscale = nb as f64 / ext;
        let mut bucket = vec![0u32; nb];
        let mut j = 0usize;
        for (b, slot) in bucket.iter_mut().enumerate() {
            let start = b as f64 / bscale;
            while j + 1 < phi.len() && phi[j + 1] <= start {
                j += 1;
            }
            *slot = j as u32;
        }
        let lref = |s: f64| (s * s_ref / (s + s_ref)).ln();
        let u0 = lref(s_lo);
        let u_top = lref(20.0 * s_ref);
        let ns = (((u_top - u0) / LEVEL_STEP).ceil() as usize + 1).max(2);
        let du = (u_top - u0) / (ns - 1) as f64;
        Layout { ext, phi, two, bucket, bscale, s_ref, u0, du, ns }
    }

    /// Level m's distance.
    pub fn s_of(&self, m: usize) -> f64 {
        let l = (self.u0 + m as f64 * self.du).exp();
        l * self.s_ref / (self.s_ref - l).max(1e-12 * self.s_ref)
    }

    /// The node interval of φ and the weight of its upper node: (j, j + 1, t).
    #[inline]
    pub fn interval(&self, phi: f64) -> (usize, usize, f64) {
        let phi = phi.clamp(0.0, self.ext);
        let nb = self.bucket.len();
        let b = ((phi * self.bscale) as usize).min(nb - 1);
        let mut j = self.bucket[b] as usize;
        let last = self.phi.len() - 1;
        while j > 0 && self.phi[j] > phi {
            j -= 1;
        }
        while j < last && self.phi[j + 1] <= phi {
            j += 1;
        }
        let j1 = (j + 1).min(last);
        let span = self.phi[j1] - self.phi[j];
        let t = if span > 0.0 { ((phi - self.phi[j]) / span).clamp(0.0, 1.0) } else { 0.0 };
        (j, j1, t)
    }

    /// The fractional level of distance s.
    #[inline]
    pub fn level(&self, s: f64) -> (usize, f64) {
        let u = ((s * self.s_ref / (s + self.s_ref)).max(1e-300).ln() - self.u0) / self.du;
        let u = u.clamp(0.0, (self.ns - 1) as f64);
        let m = (u as usize).min(self.ns - 2);
        (m, u - m as f64)
    }

    /// Values in a table: one per node side and level.
    pub fn len(&self) -> usize {
        2 * self.phi.len() * self.ns
    }

    /// Wedge coefficients a full table takes (its sums × the incident fields).
    pub fn evaluations(&self, n_inc: usize) -> f64 {
        let sides = self.phi.len() + self.two.iter().filter(|&&t| t).count();
        (sides * self.ns * n_inc) as f64
    }
}

/// A fan's factor Σ_i e_i·D_i(φ, L_i(s)) of one TX on its layout (CPU, f64).
pub struct FanTab {
    pub lay: Layout,
    /// [(node · 2 + side) · ns + level]; side 0 from below the node, 1 from above
    pub val: Vec<C64>,
}

impl FanTab {
    /// The table: `d(i, φ, L)` is incident field i's wedge factor (D, or its slope term).
    pub fn build(lay: Layout, incs: &[&Incident], d: &(dyn Fn(&Incident, f64, f64) -> C64 + Sync)) -> FanTab {
        use rayon::prelude::*;
        let ns = lay.ns;
        let s: Vec<f64> = (0..ns).map(|m| lay.s_of(m)).collect();
        let mut val = vec![C64::new(0.0, 0.0); lay.len()];
        val.par_chunks_mut(2 * ns).enumerate().for_each(|(j, out)| {
            let sides = if lay.two[j] { 2 } else { 1 };
            for q in 0..sides {
                let phi = if lay.two[j] { lay.phi[j] + if q == 0 { -SIDE_F64 } else { SIDE_F64 } } else { lay.phi[j] };
                for (m, &sm) in s.iter().enumerate() {
                    out[q * ns + m] = incs.iter().map(|i| i.e * d(i, phi, i.s_in * sm / (i.s_in + sm))).sum();
                }
            }
            if sides == 1 {
                let (a, b) = out.split_at_mut(ns);
                b.copy_from_slice(a);
            }
        });
        FanTab { lay, val }
    }

    /// The factor at departure angle φ and distance s.
    #[inline]
    pub fn at(&self, phi: f64, s: f64) -> C64 {
        let (j, j1, t) = self.lay.interval(phi);
        let (m, w) = self.lay.level(s);
        let ns = self.lay.ns;
        let v = |node: usize, side: usize, m: usize| self.val[(node * 2 + side) * ns + m];
        let lo = v(j, 1, m) * (1.0 - t) + v(j1, 0, m) * t;
        let hi = v(j, 1, m + 1) * (1.0 - t) + v(j1, 0, m + 1) * t;
        lo * (1.0 - w) + hi * w
    }
}
