//! The live heatmap of the coherent field over the whole world (P5, design C5, owner I.4):
//! the traced beams (ray-tree quads, `trace_cpu`) drawn onto a grid of cells, each cell getting
//! the exact field of every beam that covers it from the beam's virtual source — TX-rooted:
//! a·½H0^(2)(k|x − x_v|), vertex-rooted (UTD fans): a·Σ_i E_i·D(φ, φ'_i; L_i)·e^{−jks}/√s,
//! (P5b) facet-rooted (a lit facet of a curved reflector): a·Σ_i e_i·PO_facet(x_i → x') with x'
//! the cell unfolded into the facet's frame —
//! so interference fringes, shadows, reflections, diffraction behind edges and through-wall
//! attenuation appear because the field is computed from the paths' physics, not painted.
//! Vertical polarisation only (owner I.6).
//!
//! Two raster backends draw the same beams with the same math: the GPU (`gpu::heat`: the
//! rasteriser, RGBA32F additive blending, f32 shader physics) and the CPU here (`raster_cpu`:
//! scanline over each quad, f64, the tracer's own rayon pool), the CPU one at a lower
//! resolution (`hm_cpu_res`) to stay within the module's CPU share.
//!
//! Levels are absolute (owner I.9): each TX's raw beam field × its √mW weight (power, phase,
//! the pattern at the heatmap frequency is in the beams) × √K(f) (the channel's calibration,
//! DECISIONS 220), so a cell reads the power (dBm) an isotropic lossless probe there would
//! receive at the heatmap frequency — the probe channel's level at that frequency.
//!
//! The worker (`spawn_heat`): one thread per module, the channel worker first (it waits while a
//! channel job is pending), at most `hm_rate` field updates per second, the trace and the CPU
//! raster on the tracer's pool (`worker::pool`, a quarter of the machine). `process()` never
//! waits for it (except in synchronous mode).

use super::channel::Band;
use super::gpu::{self, Backend, Choice};
use super::physics::{free_space, utd_pre, utd_sum, wavenumber, LossyWedge, Pol, Surface, Wedge, WedgeKind, C0};
use super::scene::Geometry;
use super::trace_cpu::{RayTree, Root, TraceParams, TxSpec};
use super::worker::{resolve_ants, Job, Shared};
use super::{wrap_2pi, C64, V2};
use rayon::prelude::*;
use super::worker::lk;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};

/// `hm_q` choices (appended only).
pub const HM_Q: &[&str] = &["Power (dBm)", "|E| (linear)", "Phase", "Wave (animated)"];
/// `hm_src` choices (appended only): 0 all TX (coherent within a feed), 1 power sum, 2.. one TX.
pub const HM_SRC: &[&str] = &["All TX (coherent per feed)", "All TX, power sum", "TX 1", "TX 2", "TX 3", "TX 4", "TX 5", "TX 6", "TX 7", "TX 8"];

/// Shift of the heatmap grid (fractions of a cell, irrational: (√2 − 1)/2, (√3 − 1)/2). A shift
/// of 1e-3 cell (tried first) still left cell centres ~1e-4 m from rational boundary lines, inside
/// the GPU's f32 angle precision of the UTD term's side (~1e-6 rad): a dotted line along the
/// knife edge's shadow boundary at 640 cells.
pub const GRID_SHIFT: [f64; 2] = [0.207_106_781_186_547_5, 0.366_025_403_784_438_6];

/// The heatmap grid: `w` × `h` square cells of `cell` metres, row 0 at the north edge `y1`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HmGrid {
    pub x0: f64,
    pub y1: f64,
    pub cell: f64,
    pub w: usize,
    pub h: usize,
}

impl HmGrid {
    /// `res` cells across the larger side of the world rectangle `b` = [x0, y0, x1, y1]. The
    /// grid is shifted by an irrational fraction of a cell (`GRID_SHIFT`): scenes are drawn on round
    /// coordinates, so shadow boundaries (lines through a TX or image and a wall end) pass exactly
    /// through cell centres of an unshifted grid, and a centre exactly on a boundary may take the
    /// geometric-optics beam's side opposite to the UTD term's (half the field missing or doubled,
    /// a dotted line along the boundary; seen in P5's tests).
    pub fn for_bounds(b: [f64; 4], res: usize) -> HmGrid {
        let (ww, wh) = ((b[2] - b[0]).max(1e-3), (b[3] - b[1]).max(1e-3));
        let cell = ww.max(wh) / res.clamp(8, 4096) as f64;
        HmGrid { x0: b[0] - GRID_SHIFT[0] * cell, y1: b[3] + GRID_SHIFT[1] * cell, cell, w: ((ww / cell).round() as usize).clamp(1, 4096), h: ((wh / cell).round() as usize).clamp(1, 4096) }
    }
    /// Centre of cell (i, j) (i east, j south from the top row).
    #[inline]
    pub fn centre(&self, i: usize, j: usize) -> V2 {
        V2::new(self.x0 + (i as f64 + 0.5) * self.cell, self.y1 - (j as f64 + 0.5) * self.cell)
    }
    /// The cell holding p.
    pub fn cell_of(&self, p: V2) -> Option<(usize, usize)> {
        let i = ((p.x - self.x0) / self.cell).floor();
        let j = ((self.y1 - p.y) / self.cell).floor();
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.w && (j as usize) < self.h).then_some((i as usize, j as usize))
    }
    /// [x0, y0, x1, y1] of the cells.
    pub fn rect(&self) -> [f64; 4] {
        [self.x0, self.y1 - self.h as f64 * self.cell, self.x0 + self.w as f64 * self.cell, self.y1]
    }
    pub fn len(&self) -> usize {
        self.w * self.h
    }
    /// The same world rectangle with `res` cells across its larger side.
    pub fn rescale(&self, res: usize) -> HmGrid {
        let x0 = self.x0 + GRID_SHIFT[0] * self.cell;
        let y1 = self.y1 - GRID_SHIFT[1] * self.cell;
        HmGrid::for_bounds([x0, y1 - self.h as f64 * self.cell, x0 + self.w as f64 * self.cell, y1], res)
    }
}

/// The CPU raster's time budget (design §A.8: the module's quarter of the machine; P7's
/// governor lowers it): seconds for trace + raster, and how the machine compares with the cost
/// model (`WORK_NS_*`: measured ns ÷ modelled ns, per tracer thread; 1 before any raster).
#[derive(Clone, Copy, Debug)]
pub struct CpuBudget {
    pub secs: f64,
    pub scale: f64,
}

/// (P7) The CPU raster's cost model per cell evaluation (ns on one thread of the 2-core test VM,
/// measured with `rf_heatmap_cost_model`, ignored): a TX beam (½H0 and the beam's weight), a
/// vertex fan's beam per incident field (the UTD wedge term) on top of a beam's base, a facet's
/// beam per incident field (its PO integral). Seeding the budget per kind fixes P5b's overrun of
/// the first update of a reflector scene (it assumed 2 µs per cell for every kind; PO costs ~2×).
pub const WORK_NS_TX: f64 = 330.0;
pub const WORK_NS_INC: f64 = 230.0;
pub const WORK_NS_PO: f64 = 3600.0;
/// (v0.8.113) A vertex fan's cell with its table (`fantab`): the lookup on top of a beam's base
/// (the table's own cost, `WORK_NS_INC` per wedge coefficient, is fixed per fan).
pub const WORK_NS_TAB: f64 = 60.0;

/// Cells across for the CPU raster within its budget: the beams' modelled work measured on a
/// coarse grid (64 across; it grows with the square of the resolution), the resolution then
/// lowered from `g`'s (at least 64 across) so that the evaluation takes about the budget left
/// after the trace.
pub fn cpu_grid(geo: &Geometry, trees: &[RayTree], n_tx: usize, g: &HmGrid, b: &CpuBudget, ms_trace: f64) -> HmGrid {
    let res = g.w.max(g.h);
    if res <= 64 {
        return *g;
    }
    let gc = g.rescale(64);
    let r64 = raster_impl(geo, trees, n_tx, &gc, LossyWedge::Reciprocal, false, false);
    // (the cells' work grows with the square of the resolution, the fans' tables do not)
    let w64 = r64.work - r64.work_fixed;
    let threads = super::worker::pool().current_num_threads().max(1) as f64;
    let left = (b.secs - ms_trace * 1e-3).max(0.25 * b.secs);
    let budget = (left * 1e9 * threads / b.scale.max(1e-3) - r64.work_fixed).max(0.25 * left * 1e9 * threads / b.scale.max(1e-3));
    let scale = gc.w.max(gc.h) as f64;
    let want = (scale * (budget / w64.max(1.0)).sqrt()).floor() as usize;
    if want >= res {
        *g
    } else {
        g.rescale(want.max(64))
    }
}

/// The number of cell evaluations a CPU raster of these trees on `grid` would make.
pub fn count_cpu(geo: &Geometry, trees: &[RayTree], n_tx: usize, grid: &HmGrid) -> u64 {
    raster_impl(geo, trees, n_tx, grid, LossyWedge::Reciprocal, false, false).frags
}

/// Raw beam fields per TX (before power / phase / calibration) and the number of beams that
/// covered each cell (diagnostics: gaps and overlaps).
pub struct Raster {
    /// per TX: complex field per cell (row-major, row 0 north)
    pub e: Vec<Vec<[f32; 2]>>,
    /// per TX: beams covering each cell
    pub cover: Vec<Vec<u16>>,
    pub quads: usize,
    pub frags: u64,
    /// (P7) the CPU raster's modelled work, ns at the `WORK_NS_*` costs (0 on the GPU); of it
    /// (v0.8.113) the fans' tables, which do not grow with the cells
    pub work: f64,
    pub work_fixed: f64,
}

/// One beam quad: the records `r` and `next(r)` of tree `t` (corners a.o, a.e, b.e, b.o).
struct Quad {
    t: u32,
    r: u32,
    poly: [V2; 4],
    j0: usize,
    j1: usize,
}

/// End of a record's segment for drawing: its hit, or for a ray that escapes, a point beyond
/// the whole grid (the tracer's escape range only covers the geometry). A function of the
/// record alone, so both quads sharing the ray get the same edge (`heat.wgsl` likewise).
#[inline]
pub fn far_end(r: &super::trace_cpu::Rec, g: &HmGrid) -> V2 {
    if r.hit != super::trace_cpu::NONE {
        return r.e;
    }
    let c = V2::new(g.x0 + 0.5 * g.w as f64 * g.cell, g.y1 - 0.5 * g.h as f64 * g.cell);
    let rad = 0.5 * g.cell * ((g.w * g.w + g.h * g.h) as f64).sqrt() + 2.0 * g.cell;
    r.o + r.d * ((r.o - c).len() + rad)
}

/// x where the edge (p, q) crosses the row line y (half-open in y, endpoints taken in a fixed
/// order so an edge shared by two quads gives the same x in both: shared edges cover once).
#[inline]
fn cross_x(p: V2, q: V2, y: f64) -> Option<f64> {
    let (u, v) = if (p.y, p.x) <= (q.y, q.x) { (p, q) } else { (q, p) };
    if u.y <= y && y < v.y {
        Some(u.x + (y - u.y) * (v.x - u.x) / (v.y - u.y))
    } else {
        None
    }
}

/// A surface's R and T against |cos θ| at one frequency (257 points, linear interpolation: the
/// GPU's tables, `gpu::engine`), so the raster's UTD face coefficients cost a lookup instead of a
/// slab evaluation per cell (the office floor's fans: ~15 incident fields × ~250 beams per cell).
struct SurfTab([(C64, C64); 257]);

impl SurfTab {
    fn new(s: &Surface, f: f64) -> SurfTab {
        let mut t = [(C64::new(0.0, 0.0), C64::new(0.0, 0.0)); 257];
        for (i, v) in t.iter_mut().enumerate() {
            let c = i as f64 / 256.0;
            *v = (s.refl(Pol::V, f, c), s.trans(Pol::V, f, c));
        }
        SurfTab(t)
    }
    #[inline]
    fn rt(&self, c: f64) -> (C64, C64) {
        let x = c.clamp(0.0, 1.0) * 256.0;
        let i = (x as usize).min(255);
        let w = x - i as f64;
        let (a, b) = (self.0[i], self.0[i + 1]);
        (a.0 * (1.0 - w) + b.0 * w, a.1 * (1.0 - w) + b.1 * w)
    }
}

/// `Wedge::d` with tabulated face coefficients (as `heat.wgsl`'s `wedge_d`). `pre`: the wedge's
/// `utd_pre(n, k)` (P9: once per wedge, not per cell).
#[allow(clippy::too_many_arguments)]
fn wedge_d_tab(w: &Wedge, t0: &SurfTab, tn: &SurfTab, k: f64, phi: f64, phi_p: f64, l: f64, h: LossyWedge, pre: C64) -> C64 {
    let n = w.n;
    let (psi0, psin, psit, psitn) = match h {
        LossyWedge::Luebbers => (phi_p, n * PI - phi, phi_p, n * PI - phi_p),
        LossyWedge::Reciprocal => (0.5 * (phi_p + PI - phi), 0.5 * (PI + phi - phi_p), 0.5 * (phi + phi_p - PI), 0.5 * ((2.0 * n + 1.0) * PI - phi - phi_p)),
    };
    // (P5b) a chain's rim: incident-shadow-boundary terms only (as `Wedge::d`)
    let (r0, rn) = if w.kind == WedgeKind::Rim { (C64::new(0.0, 0.0), C64::new(0.0, 0.0)) } else { (t0.rt(psi0.sin().abs()).0, tn.rt(psin.sin().abs()).0) };
    let one = C64::new(1.0, 0.0);
    let t12 = match w.kind {
        WedgeKind::Block => one,
        WedgeKind::WallEnd | WedgeKind::Rim => one - t0.rt(psit.sin().abs()).1,
        WedgeKind::Junction => one - t0.rt(psit.sin().abs()).1 * tn.rt(psitn.sin().abs()).1,
    };
    pre * utd_sum(n, phi, phi_p, k, l, r0, rn, t12, [0, 0])
}

/// (v0.8.113) `Wedge::d_tb` with tabulated face coefficients (as `heat_fn.wgsl`'s `wedge_d_tb`).
fn wedge_d_tb_tab(w: &Wedge, t0: &SurfTab, tn: &SurfTab, k: f64, phi: f64, phi_p: f64, l: f64) -> C64 {
    let b = phi_p + PI;
    let t12 = t0.rt(b.sin().abs()).1 - tn.rt((b - w.n * PI).sin().abs()).1;
    utd_pre(2.0, k) * utd_sum(2.0, phi, phi_p, k, l, C64::new(0.0, 0.0), C64::new(0.0, 0.0), t12, [0, 0])
}

/// The CPU raster: every beam quad of every tree (`trees` as `trace_with` returns them: TX
/// trees first, index = TX, then vertex fans with their incident fields), scanline over the cell
/// centres inside it (half-open, like the GPU's fill rule), the field from the beam's virtual
/// source (the CPU form of the GPU fragment shader, = `trace_cpu::beam_field` per cell). Rows
/// in bands on the tracer's pool; f64 sums.
pub fn raster_cpu(geo: &Geometry, trees: &[RayTree], n_tx: usize, grid: &HmGrid, h: LossyWedge) -> Raster {
    raster_impl(geo, trees, n_tx, grid, h, true, false)
}

/// (v0.8.113) `raster_cpu` with every fan cell's UTD sum evaluated in full (the fans' tables'
/// reference, for the tests).
pub fn raster_cpu_exact(geo: &Geometry, trees: &[RayTree], n_tx: usize, grid: &HmGrid, h: LossyWedge) -> Raster {
    raster_impl(geo, trees, n_tx, grid, h, true, true)
}

/// The nearest distance a fan's table covers (m): a quarter of a cell, at least 2 % of a
/// wavelength (closer cells take its value: the vertex's own cell).
pub fn fan_s_lo(grid: &HmGrid, k: f64) -> f64 {
    (0.25 * grid.cell).max(0.02 * TAU / k)
}

/// `raster_cpu`, or (eval false) only its cell count; `exact`: no fan tables.
fn raster_impl(geo: &Geometry, trees: &[RayTree], n_tx: usize, grid: &HmGrid, h: LossyWedge, eval: bool, exact: bool) -> Raster {
    let (w, hh) = (grid.w, grid.h);
    // quads and the rows their cell centres can fall in
    let mut quads: Vec<Quad> = Vec::new();
    for (ti, tree) in trees.iter().enumerate() {
        let used = match tree.root {
            Root::Tx { .. } => (tree.src as usize) < n_tx,
            Root::Vertex { .. } | Root::Facet { .. } => tree.incident.iter().any(|i| (i.tx as usize) < n_tx),
        };
        if !used {
            continue;
        }
        for &(ls, le) in &tree.levels {
            for r in ls..le {
                if !tree.is_quad(r) {
                    continue;
                }
                let a = &tree.recs[r];
                let b = &tree.recs[a.next as usize];
                let poly = [a.o, far_end(a, grid), far_end(b, grid), b.o];
                let (ymin, ymax) = poly.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p.y), hi.max(p.y)));
                // rows whose centre y_j = y1 − (j + ½)·cell lies in [ymin, ymax]
                let jf0 = ((grid.y1 - ymax) / grid.cell - 0.5).ceil().max(0.0);
                let jf1 = ((grid.y1 - ymin) / grid.cell - 0.5).floor().min(hh as f64 - 1.0);
                if !(jf0 <= jf1) {
                    continue;
                }
                quads.push(Quad { t: ti as u32, r: r as u32, poly, j0: jf0 as usize, j1: jf1 as usize });
            }
        }
    }
    const BAND: usize = 8;
    let nb = hh.div_ceil(BAND);
    let mut buckets: Vec<Vec<u32>> = vec![Vec::new(); nb];
    for (qi, q) in quads.iter().enumerate() {
        for b in q.j0 / BAND..=q.j1 / BAND {
            buckets[b].push(qi as u32);
        }
    }
    let k = trees.first().map_or(1.0, |t| wavenumber(t.f_ref));
    let f_ref = trees.first().map_or(1.0, |t| t.f_ref);
    // face tables of every vertex that has a fan
    let mut vtab: HashMap<u32, (SurfTab, SurfTab)> = HashMap::new();
    // (P5b) the reflection table of every lit facet's surface (Γ at its local-specular angle)
    let mut ftab: HashMap<u32, SurfTab> = HashMap::new();
    for t in trees {
        if let Root::Vertex { v } = t.root {
            if eval {
                vtab.entry(v).or_insert_with(|| {
                    let w = &geo.verts[v as usize].wedge;
                    (SurfTab::new(&w.face0, f_ref), SurfTab::new(&w.facen, f_ref))
                });
            }
        }
        if let Root::Facet { prim } = t.root {
            ftab.entry(prim).or_insert_with(|| SurfTab::new(&geo.prims[prim as usize].surf, f_ref));
        }
    }
    // (v0.8.113) each fan's UTD sum per TX as a (φ, s) table (`fantab`): built in parallel,
    // looked up per cell; their work is fixed (it does not grow with the cells)
    let s_lo = fan_s_lo(grid, k);
    let mut work_fixed = 0.0f64;
    let mut tab_jobs: Vec<(usize, u32, super::fantab::Layout)> = Vec::new();
    if !exact {
        // (a fan whose beams cover few cells — a small map, a weak fan — is cheaper evaluated
        // per cell: its cells estimated from its quads' areas)
        let mut area = vec![0.0f64; trees.len()];
        for q in &quads {
            let p = &q.poly;
            let a2: f64 = (0..4).map(|m| p[m].cross(p[(m + 1) % 4])).sum();
            area[q.t as usize] += 0.5 * a2.abs() / (grid.cell * grid.cell);
        }
        for (ti, t) in trees.iter().enumerate() {
            let Root::Vertex { v } = t.root else { continue };
            let n = geo.verts[v as usize].wedge.n;
            let mut jobs = Vec::new();
            let (mut tab_cost, mut cell_cost) = (0.0, 0.0);
            for tx in 0..n_tx.min(32) as u32 {
                let incs: Vec<&super::trace_cpu::Incident> = t.incident.iter().filter(|i| i.tx == tx).collect();
                if incs.is_empty() {
                    continue;
                }
                let lay = super::fantab::Layout::new(n, k, &incs, s_lo);
                tab_cost += lay.evaluations(incs.len()) * WORK_NS_INC;
                cell_cost += area[ti] * incs.len() as f64 * WORK_NS_INC;
                jobs.push((ti, tx, lay));
            }
            if tab_cost < cell_cost {
                work_fixed += tab_cost;
                tab_jobs.extend(jobs);
            }
        }
    }
    // (which trees the tables take: the work model counts them in count mode too)
    let mut tabbed = vec![false; trees.len()];
    for j in &tab_jobs {
        tabbed[j.0] = true;
    }
    let built: Vec<(usize, u32, super::fantab::FanTab)> = if eval {
        tab_jobs
            .into_par_iter()
            .map(|(ti, tx, lay)| {
                let t = &trees[ti];
                let Root::Vertex { v } = t.root else { unreachable!() };
                let vx = &geo.verts[v as usize];
                let (t0, tn) = &vtab[&v];
                let pre = utd_pre(vx.wedge.n, k);
                let incs: Vec<&super::trace_cpu::Incident> = t.incident.iter().filter(|i| i.tx == tx).collect();
                // (the per-cell sum's terms: D, or a grazing incidence's slope term)
                let d = |inc: &super::trace_cpu::Incident, phi: f64, l: f64| -> C64 {
                    if inc.tb {
                        wedge_d_tb_tab(&vx.wedge, t0, tn, k, phi, inc.phi_p, l)
                    } else if inc.slope != 0 {
                        let pe = super::physics::slope_phi(vx.wedge.n, phi, inc.phi_p);
                        let st = super::physics::GRAZE_STEP * inc.slope as f64;
                        let at = |u: f64| wedge_d_tab(&vx.wedge, t0, tn, k, pe, inc.phi_p + u, l, h, pre);
                        (at(0.0) * -3.0 + at(st) * 4.0 - at(2.0 * st)) / (2.0 * super::physics::GRAZE_STEP)
                    } else {
                        wedge_d_tab(&vx.wedge, t0, tn, k, phi, inc.phi_p, l, h, pre)
                    }
                };
                (ti, tx, super::fantab::FanTab::build(lay, &incs, &d))
            })
            .collect()
    } else {
        Vec::new()
    };
    let mut fan_tabs: Vec<Vec<(u32, super::fantab::FanTab)>> = (0..trees.len()).map(|_| Vec::new()).collect();
    for (ti, tx, tab) in built {
        fan_tabs[ti].push((tx, tab));
    }
    let res: Vec<(Vec<Vec<C64>>, Vec<Vec<u16>>, u64, f64)> = buckets
        .par_iter()
        .enumerate()
        .map(|(bi, list)| {
            let r0 = bi * BAND;
            let r1 = (r0 + BAND).min(hh);
            let n = if eval { (r1 - r0) * w } else { 0 };
            let mut e = vec![vec![C64::new(0.0, 0.0); n]; n_tx];
            let mut cov = vec![vec![0u16; n]; n_tx];
            let mut frags = 0u64;
            let mut work = 0.0f64;
            for &qi in list {
                let q = &quads[qi as usize];
                let tree = &trees[q.t as usize];
                let r = q.r as usize;
                let a = &tree.recs[r];
                let b = &tree.recs[a.next as usize];
                // (P7) modelled cost of one cell of this beam
                let n_inc = tree.incident.iter().filter(|i| (i.tx as usize) < n_tx).count() as f64;
                let unit = match tree.root {
                    Root::Tx { .. } => WORK_NS_TX,
                    Root::Vertex { .. } if fan_tabs[q.t as usize].is_empty() && !tabbed[q.t as usize] => WORK_NS_TX + WORK_NS_INC * n_inc,
                    Root::Vertex { .. } => WORK_NS_TX + WORK_NS_TAB,
                    Root::Facet { .. } => WORK_NS_TX + WORK_NS_PO * n_inc,
                };
                // (P9) what every cell of this quad shares, computed / looked up once — at its
                // first cell (most quads of a dense scene's fans cover none or one): the
                // interpolation's angles, the vertex's face tables and UTD factor, the facet's
                // PO description (the same values the cells computed before)
                let per_quad = || {
                    let qw = tree.quad_w(geo.eps, r);
                    let a_ang = a.d.angle();
                    // (a fan's level-0 beam: its virtual source is its origin, so the cell's
                    // angle from it is the one the interpolation just took)
                    let xv_is_o = a.xv.x.to_bits() == a.o.x.to_bits() && a.xv.y.to_bits() == a.o.y.to_bits();
                    let vq = match tree.root {
                        Root::Vertex { v } if fan_tabs[q.t as usize].is_empty() => {
                            let vx = &geo.verts[v as usize];
                            let (t0, tn) = &vtab[&v];
                            Some((vx, t0, tn, utd_pre(vx.wedge.n, k)))
                        }
                        _ => None,
                    };
                    let fq = match tree.root {
                        Root::Facet { prim } => Some((super::trace_cpu::po_facet(geo, prim), geo.prims[prim as usize].centre(), &ftab[&prim])),
                        _ => None,
                    };
                    (qw, a_ang, xv_is_o, vq, fq)
                };
                let mut qd = None;
                for j in q.j0.max(r0)..=q.j1.min(r1 - 1) {
                    let yc = grid.y1 - (j as f64 + 0.5) * grid.cell;
                    let (mut xl, mut xr) = (f64::INFINITY, f64::NEG_INFINITY);
                    for m in 0..4 {
                        if let Some(x) = cross_x(q.poly[m], q.poly[(m + 1) % 4], yc) {
                            xl = xl.min(x);
                            xr = xr.max(x);
                        }
                    }
                    if !(xl < xr) {
                        continue;
                    }
                    // cells with xl ≤ x_c < xr
                    let i0 = ((xl - grid.x0) / grid.cell - 0.5).ceil().max(0.0) as usize;
                    let i1 = (((xr - grid.x0) / grid.cell - 0.5).ceil().min(w as f64)).max(0.0) as usize;
                    work += unit * i1.saturating_sub(i0) as f64;
                    if !eval {
                        frags += i1.saturating_sub(i0) as u64;
                        continue;
                    }
                    for i in i0..i1 {
                        let (qw, a_ang, xv_is_o, vq, fq) = qd.get_or_insert_with(per_quad);
                        let (a_ang, xv_is_o, vq) = (*a_ang, *xv_is_o, *vq);
                        let p = V2::new(grid.x0 + (i as f64 + 0.5) * grid.cell, yc);
                        let ((wt, o_pt), pa) = qw.weight(p);
                        let amp = a.amp * (1.0 - wt) + b.amp * wt;
                        let lossy = a.lossy_db * (1.0 - wt) + b.lossy_db * wt + geo.lossy_db(o_pt, p);
                        let lf = if lossy != 0.0 { 10f64.powf(-lossy / 20.0) } else { 1.0 };
                        let s = (p - a.xv).len();
                        let c = (j - r0) * w + i;
                        frags += 1;
                        match tree.root {
                            Root::Tx { .. } => {
                                let t = tree.src as usize;
                                e[t][c] += amp * lf * free_space(k, s);
                                cov[t][c] = cov[t][c].saturating_add(1);
                            }
                            Root::Vertex { v } if !fan_tabs[q.t as usize].is_empty() => {
                                // (v0.8.113) the fan's table per TX
                                let vx = &geo.verts[v as usize];
                                let px = match pa {
                                    Some(x) if xv_is_o => x,
                                    _ => (p - a.xv).angle(),
                                };
                                let ang = if a.nr % 2 == 0 { px - a_ang + a.launch_ang } else { a_ang + a.launch_ang - px };
                                let phi = wrap_2pi(ang - vx.theta0);
                                let sp = amp * lf * C64::from_polar(1.0 / s.max(1e-9).sqrt(), -k * s);
                                for (tx, tab) in &fan_tabs[q.t as usize] {
                                    let t = *tx as usize;
                                    e[t][c] += sp * tab.at(phi, s);
                                    cov[t][c] = cov[t][c].saturating_add(1);
                                }
                            }
                            Root::Vertex { .. } => {
                                let (vx, t0, tn, pre) = vq.unwrap();
                                // departure angle at the vertex: undo the beam's reflections
                                let px = match pa {
                                    Some(x) if xv_is_o => x,
                                    _ => (p - a.xv).angle(),
                                };
                                let ang = if a.nr % 2 == 0 { px - a_ang + a.launch_ang } else { a_ang + a.launch_ang - px };
                                let phi = wrap_2pi(ang - vx.theta0);
                                let sp = amp * lf * C64::from_polar(1.0 / s.max(1e-9).sqrt(), -k * s);
                                let mut seen = 0u32;
                                for inc in &tree.incident {
                                    let t = inc.tx as usize;
                                    if t >= n_tx {
                                        continue;
                                    }
                                    let l = inc.s_in * s / (inc.s_in + s);
                                    let d = if inc.tb {
                                        wedge_d_tb_tab(&vx.wedge, t0, tn, k, phi, inc.phi_p, l)
                                    } else if inc.slope != 0 {
                                        // (P7) a grazing incidence's slope term (`Wedge::d_slope`)
                                        let pe = super::physics::slope_phi(vx.wedge.n, phi, inc.phi_p);
                                        let st = super::physics::GRAZE_STEP * inc.slope as f64;
                                        let at = |u: f64| wedge_d_tab(&vx.wedge, t0, tn, k, pe, inc.phi_p + u, l, h, pre);
                                        (at(0.0) * -3.0 + at(st) * 4.0 - at(2.0 * st)) / (2.0 * super::physics::GRAZE_STEP)
                                    } else {
                                        wedge_d_tab(&vx.wedge, t0, tn, k, phi, inc.phi_p, l, h, pre)
                                    };
                                    e[t][c] += sp * inc.e * d;
                                    if seen & (1 << (t & 31)) == 0 {
                                        seen |= 1 << (t & 31);
                                        cov[t][c] = cov[t][c].saturating_add(1);
                                    }
                                }
                            }
                            Root::Facet { .. } => {
                                // the cell unfolded into the facet's frame, the facet's PO
                                // integral from each incident field's virtual source
                                let (fc, ctr, tab) = fq.as_ref().unwrap();
                                let (fc, ctr, tab) = (fc, *ctr, *tab);
                                let pp = super::po::unfold(ctr, a.launch_ang, a.d, a.xv, a.nr, p);
                                let gam = |cf: f64| tab.rt(cf).0;
                                let al = amp * lf;
                                let mut seen = 0u32;
                                for inc in &tree.incident {
                                    let t = inc.tx as usize;
                                    if t >= n_tx {
                                        continue;
                                    }
                                    let po = super::po::facet_with(fc, k, inc.xin, pp, &gam);
                                    e[t][c] += al * inc.e * po * C64::from_polar(1.0, -k * ((ctr - inc.xin).len() + s));
                                    if seen & (1 << (t & 31)) == 0 {
                                        seen |= 1 << (t & 31);
                                        cov[t][c] = cov[t][c].saturating_add(1);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            (e, cov, frags, work)
        })
        .collect();
    let work: f64 = res.iter().map(|r| r.3).sum::<f64>() + work_fixed;
    if !eval {
        return Raster { e: Vec::new(), cover: Vec::new(), quads: quads.len(), frags: res.iter().map(|r| r.2).sum(), work, work_fixed };
    }
    let mut out = Raster { e: vec![vec![[0.0f32; 2]; w * hh]; n_tx], cover: vec![vec![0u16; w * hh]; n_tx], quads: quads.len(), frags: 0, work, work_fixed };
    for (bi, (e, cov, fr, _)) in res.into_iter().enumerate() {
        let o = bi * BAND * w;
        for t in 0..n_tx {
            for (c, v) in e[t].iter().enumerate() {
                out.e[t][o + c] = [v.re as f32, v.im as f32];
            }
            out.cover[t][o..o + cov[t].len()].copy_from_slice(&cov[t]);
        }
        out.frags += fr;
    }
    out
}

// ------------------------------------------------------------------------------------------------
// The field of a job and its image

/// The traced field of every TX on the grid (raw: before power / phase / calibration).
pub struct Field {
    pub grid: HmGrid,
    pub f_hz: f64,
    pub raster: Raster,
    pub backend: Backend,
    /// the GPU summed in fixed point (no FLOAT32_BLENDABLE on the device)
    pub fixed: bool,
    pub notes: Vec<String>,
    pub ms_trace: f64,
    pub ms_raster: f64,
}

/// What the image shows (the cheap part: no re-trace when only these change).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImgSet {
    /// `hm_q`
    pub q: usize,
    /// `hm_src`
    pub src: usize,
    pub db_lo: f64,
    pub db_hi: f64,
    pub grad: u8,
    /// seconds for a wave front to cross the world (Wave view)
    pub wave_s: f64,
    /// (P7, `hm_range` Auto) the levels follow the field: top at its 99.5th percentile, bottom at
    /// its 1st percentile but at most `db_hi − db_lo` below the top (both rounded outward to 5
    /// dB); the image's `set` carries the levels used (the colour bar reads them)
    pub auto: bool,
}

/// (P7) The levels `make_image` uses: the fixed ones, or (Auto) from the field's levels.
pub fn image_levels(s: &ImgSet, db: &[f32]) -> (f64, f64) {
    if !s.auto {
        return (s.db_lo, s.db_hi);
    }
    let mut v: Vec<f32> = db.iter().copied().filter(|&d| d > -998.0).collect();
    if v.len() < 16 {
        return (s.db_lo, s.db_hi);
    }
    let q = |p: f64, v: &mut Vec<f32>| -> f64 {
        let k = ((v.len() - 1) as f64 * p).round() as usize;
        *v.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1 as f64
    };
    let top = (q(0.995, &mut v) / 5.0).ceil() * 5.0;
    let bot = (q(0.01, &mut v) / 5.0).floor() * 5.0;
    let span = (s.db_hi - s.db_lo).max(10.0);
    (bot.max(top - span).min(top - 10.0), top)
}

/// The heatmap as the face draws it.
#[derive(Clone)]
pub struct RfImage {
    pub version: u64,
    pub w: usize,
    pub h: usize,
    /// world rectangle of the image [x0, y0, x1, y1] (m)
    pub rect: [f64; 4],
    /// colours, row 0 north (the Wave view's first frame)
    pub rgba: Vec<[u8; 4]>,
    /// level per cell (dBm, −999 = no field), for the hover readout
    pub db: Vec<f32>,
    /// Wave view: per cell a·(cos, sin) of the field's phase (a = the power level 0…1, ×127);
    /// a display frame at time t is level ½ + ½·(c·cos Ωt − s·sin Ωt) (`wave_frame`)
    pub wave: Vec<[i8; 2]>,
    /// Wave view: Ω (rad/s) = k · world size / `hm_wave_s` (the front's visual speed)
    pub omega: f64,
    pub set: ImgSet,
    pub f_hz: f64,
    pub backend: Backend,
    pub fallback: bool,
    /// the GPU summed in fixed point (no FLOAT32_BLENDABLE)
    pub fixed: bool,
    /// time of the last field update (trace + raster), ms
    pub ms_field: f64,
    pub ms_trace: f64,
    pub ms_raster: f64,
    pub notes: Vec<String>,
    /// (P7) the budget's reduction level the field was drawn at (0: full quality)
    pub gov: u32,
}

impl std::fmt::Debug for RfImage {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "RfImage {{ v{} {}×{} {:?} at {:.3} MHz, {:?} }}", self.version, self.w, self.h, self.set, self.f_hz * 1e-6, self.backend)
    }
}

impl RfImage {
    /// The Wave view at time `t` (s): colours of `wave` through the gradient (the UI calls it
    /// per display frame; the field is not re-traced).
    pub fn wave_frame(&self, t: f64, lut: &[[u8; 3]; 256], out: &mut Vec<[u8; 4]>) {
        let th = self.omega * t;
        let (c, s) = ((th.cos() * 0.5 / 127.0) as f32, (th.sin() * 0.5 / 127.0) as f32);
        out.clear();
        out.extend(self.wave.iter().map(|v| {
            let u = 0.5 + v[0] as f32 * c - v[1] as f32 * s;
            let [r, g, b] = lut[(u * 255.0).round().clamp(0.0, 255.0) as usize];
            [r, g, b, 255]
        }));
    }
}

/// The gradient's 256 colours.
pub fn grad_lut(g: u8) -> [[u8; 3]; 256] {
    let mut t = [[0u8; 3]; 256];
    for (l, c) in t.iter_mut().enumerate() {
        *c = crate::patch::modules::viz::grad_rgb(g, l as u8);
    }
    t
}

/// HSV (h in turns, s = 1) → RGB, for the Phase view (a cyclic map: none of the gradients is).
fn hue_rgb(h: f64, v: f64) -> [u8; 3] {
    let h6 = h.rem_euclid(1.0) * 6.0;
    let i = h6.floor() as i32;
    let f = h6 - i as f64;
    let (p, q, t) = (0.0, v * (1.0 - f), v * f);
    let (r, g, b) = match i {
        0 => (v, t, p),
        1 => (q, v, p),
        2 => (p, v, t),
        3 => (p, q, v),
        4 => (t, p, v),
        _ => (v, p, q),
    };
    [(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8]
}

/// Combine the TX fields with their weights `tx` (per TX in scene order: feed index, √mW·e^{jφ}
/// × √K(f), the channel's calibration) and colour them. All TX: coherent within a feed (one
/// signal: an array, a single-frequency network), power-summed across feeds (independent
/// signals do not interfere on average — what a receiver measures); Phase and Wave need one
/// complex field: the coherent sum of all TX (as if every carrier were locked; the face says so
/// when feeds differ). `world`: the world's size (m) for the Wave view's speed.
pub fn make_image(f: &Field, tx: &[(usize, C64)], s: &ImgSet, version: u64, world: f64) -> RfImage {
    let n = f.grid.len();
    let nt = tx.len().min(f.raster.e.len());
    let one = s.src >= 2;
    let k_one = s.src.saturating_sub(2);
    let mut feeds: Vec<usize> = tx.iter().take(nt).map(|t| t.0).collect();
    feeds.sort();
    feeds.dedup();
    let lut = grad_lut(s.grad);
    let wave = s.q == 3;
    let mut rgba = vec![[0u8, 0, 0, 255]; n];
    let mut db = vec![-999.0f32; n];
    let mut wv = if wave { vec![[0i8; 2]; n] } else { Vec::new() };
    let field = |t: usize, c: usize| -> C64 {
        let v = f.raster.e[t][c];
        tx[t].1 * C64::new(v[0] as f64, v[1] as f64)
    };
    // power (mW) and one complex field per cell
    let cells: Vec<(f64, C64)> = (0..n)
        .into_par_iter()
        .map(|c| {
            if one {
                if k_one < nt {
                    let e = field(k_one, c);
                    (e.norm_sqr(), e)
                } else {
                    (0.0, C64::new(0.0, 0.0))
                }
            } else {
                let ez: C64 = (0..nt).map(|t| field(t, c)).sum();
                let pw = if s.src == 1 {
                    (0..nt).map(|t| field(t, c).norm_sqr()).sum()
                } else if feeds.len() <= 1 {
                    ez.norm_sqr()
                } else {
                    feeds.iter().map(|&fd| (0..nt).filter(|&t| tx[t].0 == fd).map(|t| field(t, c)).sum::<C64>().norm_sqr()).sum()
                };
                (pw, ez)
            }
        })
        .collect();
    db.par_iter_mut().zip(&cells).for_each(|(d, &(pw, _))| *d = if pw > 0.0 { (10.0 * pw.log10()) as f32 } else { -999.0 });
    // (P7) the levels: fixed, or following the field
    let (db_lo, db_hi) = image_levels(s, &db);
    let span = (db_hi - db_lo).max(1e-3);
    let amp_hi = 10f64.powf(db_hi / 20.0);
    rgba.par_iter_mut().zip(cells.par_iter()).for_each(|(px, &(pw, ez))| {
        let dbm = if pw > 0.0 { 10.0 * pw.log10() } else { -999.0 };
        let lv = ((dbm - db_lo) / span).clamp(0.0, 1.0);
        let rgb = match s.q {
            1 => lut[((pw.sqrt() / amp_hi).clamp(0.0, 1.0) * 255.0).round() as usize],
            2 => hue_rgb((ez.arg() + PI) / TAU, lv),
            3 => {
                let u = 0.5 + 0.5 * lv * (ez.arg()).cos();
                lut[(u * 255.0).round().clamp(0.0, 255.0) as usize]
            }
            _ => lut[(lv * 255.0).round() as usize],
        };
        *px = [rgb[0], rgb[1], rgb[2], 255];
    });
    if wave {
        wv.par_iter_mut().enumerate().for_each(|(c, o)| {
            let e: C64 = if one { if k_one < nt { field(k_one, c) } else { C64::new(0.0, 0.0) } } else { (0..nt).map(|t| field(t, c)).sum() };
            let pw = e.norm_sqr();
            let lv = if pw > 0.0 { ((10.0 * pw.log10() - db_lo) / span).clamp(0.0, 1.0) } else { 0.0 };
            let a = e.arg();
            *o = [(127.0 * lv * a.cos()).round() as i8, (127.0 * lv * a.sin()).round() as i8];
        });
    }
    let omega = wavenumber(f.f_hz) * world / s.wave_s.max(0.05);
    RfImage {
        version,
        w: f.grid.w,
        h: f.grid.h,
        rect: f.grid.rect(),
        rgba,
        db,
        wave: wv,
        omega,
        set: ImgSet { db_lo, db_hi, ..*s },
        f_hz: f.f_hz,
        backend: f.backend,
        fallback: !f.notes.is_empty(),
        fixed: f.fixed,
        ms_field: f.ms_trace + f.ms_raster,
        ms_trace: f.ms_trace,
        ms_raster: f.ms_raster,
        notes: f.notes.clone(),
        gov: 0,
    }
}

// ------------------------------------------------------------------------------------------------
// The heatmap worker

/// A heatmap job: the channel's job (scene, band, tracer settings, calibration, feeds) and the
/// heatmap's settings.
#[derive(Clone)]
pub struct HeatJob {
    pub version: u64,
    pub job: Job,
    /// heatmap frequency (Hz, RF)
    pub f_hz: f64,
    /// cells across the world: GPU (`hm_res`), CPU (`hm_cpu_res`, the lower of the two is used)
    pub res: usize,
    pub cpu_res: usize,
    pub img: ImgSet,
    /// most field updates per second (`hm_rate`)
    pub rate: f64,
    /// the CPU heatmap's time budget, s (`hm_cpu_s`; 0: no budget, `cpu_res` as set)
    pub cpu_s: f64,
}

#[derive(Default)]
pub struct HeatShared {
    job: Mutex<Option<HeatJob>>,
    cv: Condvar,
    out: Mutex<Option<Arc<RfImage>>>,
    done: Mutex<u64>,
    done_cv: Condvar,
    stop: AtomicBool,
    /// the heatmap worker is computing
    pub busy: AtomicBool,
    /// (P6) total time spent computing, µs (the face's CPU estimate)
    pub busy_us: std::sync::atomic::AtomicU64,
    /// (P8) the watchdog's limit, a failed / abandoned job, the worker must be replaced (as the
    /// channel worker's `Shared`)
    limit_ms: std::sync::atomic::AtomicU64,
    fault: Mutex<Option<(String, std::time::Instant)>>,
    abandoned: AtomicBool,
}

impl HeatShared {
    pub fn set_limit(&self, secs: f64) {
        self.limit_ms.store((secs * 1e3) as u64, Ordering::Relaxed);
    }
    pub fn limit_s(&self) -> f64 {
        match self.limit_ms.load(Ordering::Relaxed) {
            0 => super::diag::JOB_LIMIT_S,
            ms => ms as f64 * 1e-3,
        }
    }
    pub fn fault(&self, msg: String) {
        *lk(&self.fault) = Some((msg, std::time::Instant::now()));
    }
    pub fn abandon(&self, msg: String) {
        self.fault(msg);
        self.abandoned.store(true, Ordering::Relaxed);
        self.stop();
    }
    pub fn is_abandoned(&self) -> bool {
        self.abandoned.load(Ordering::Relaxed)
    }
    /// (P8) A new worker's mailbox carries the old one's abandonment note (the face's chip).
    pub fn abandon_note(&self, msg: String) {
        self.fault(msg);
    }
    pub fn fault_note(&self, secs: f64) -> Option<String> {
        self.fault.try_lock().ok().and_then(|f| f.as_ref().filter(|(_, t)| t.elapsed().as_secs_f64() < secs).map(|(m, _)| m.clone()))
    }
    pub fn send(&self, job: HeatJob) {
        *self.job.lock().unwrap_or_else(|e| e.into_inner()) = Some(job);
        self.cv.notify_all();
    }
    /// The newest image (never blocks).
    pub fn latest(&self) -> Option<Arc<RfImage>> {
        self.out.try_lock().ok().and_then(|o| o.clone())
    }
    pub fn wait(&self, version: u64, secs: f64) {
        let t0 = std::time::Instant::now();
        let mut d = self.done.lock().unwrap_or_else(|e| e.into_inner());
        while *d < version && t0.elapsed().as_secs_f64() < secs {
            d = self.done_cv.wait_timeout(d, std::time::Duration::from_millis(50)).unwrap_or_else(|e| e.into_inner()).0;
        }
    }
    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
        self.cv.notify_all();
    }
    /// (P8) The version of the last finished job.
    pub fn done_version(&self) -> u64 {
        *self.done.lock().unwrap_or_else(|e| e.into_inner())
    }
}

/// What the heatmap worker keeps: pattern LUTs, the last field and its key.
#[derive(Default)]
pub struct HeatCache {
    luts: HashMap<String, Arc<super::antenna::PatternLut>>,
    key: String,
    field: Option<Arc<Field>>,
    /// start of the last field update (the `hm_rate` limit)
    last: Option<std::time::Instant>,
    /// (P7) the machine against the CPU raster's cost model (`CpuBudget::scale`; 0: not yet)
    scale: f64,
}

impl HeatCache {
    /// (P9, tests) The field the last job traced and rastered (the dump compares its raw cells).
    #[cfg(test)]
    pub(crate) fn field_for_test(&self) -> Option<Arc<Field>> {
        self.field.clone()
    }
}

/// (P7) A heatmap job at a budget reduction level (`budget::reduce` on its trace; cells across
/// halved every second level, the CPU raster's time budget halved per level).
pub fn heat_reduce(job: &mut HeatJob, level: u32) {
    if level == 0 {
        return;
    }
    let j = &mut job.job;
    super::budget::reduce(&mut j.tp, &mut j.cpu_rays_log2, &mut j.cpu_refl, level);
    let k = 0.5f64.powf(level as f64 * 0.5);
    job.res = ((job.res as f64 * k) as usize).max(32);
    job.cpu_res = ((job.cpu_res as f64 * k) as usize).max(32);
    job.cpu_s *= 0.5f64.powi(level as i32);
}

/// Start a heatmap worker (`chan`: the module's channel worker, which goes first).
///
/// (P7) After the channel and the `hm_rate` limit, the heatmap waits for half the CPU budget's
/// bucket (display only: its rate drops first, the channel keeps the rest; at most 10 s) and the
/// GPU duty, then takes the reduction level that keeps its own update within `HM_LAG_S` at half
/// the budget rate; a reduced field is drawn again at full quality once updates stop.
pub fn spawn_heat(sh: Arc<HeatShared>, chan: Arc<Shared>) {
    let _ = std::thread::Builder::new().name("rf-heatmap".into()).spawn(move || {
        let mut cache = HeatCache::default();
        let mut ctl = super::budget::Ctl::default();
        let mut redo: Option<HeatJob> = None;
        // (the heatmap's CPU cost over the channel's at full quality: learned per job)
        let mut ratio = super::budget::HM_PER_CH;
        // (the level of the field shown)
        let mut redo_level = 0u32;
        loop {
            let (mut job, is_redo) = {
                let mut j = sh.job.lock().unwrap_or_else(|e| e.into_inner());
                loop {
                    if sh.stop.load(Ordering::Relaxed) {
                        return;
                    }
                    if let Some(job) = j.take() {
                        redo = None;
                        break (job, false);
                    }
                    if let Some(r) = &redo {
                        let calm = ctl.last_end.is_none_or(|t| t.elapsed().as_secs_f64() >= super::budget::CONT_S);
                        let s = super::budget::gov().snap();
                        if calm && !chan.pending() && s.tok_s >= 0.5 * s.rho * super::budget::BURST_S {
                            let r = r.clone();
                            redo = None;
                            break (r, true);
                        }
                        j = sh.cv.wait_timeout(j, std::time::Duration::from_millis(50)).unwrap_or_else(|e| e.into_inner()).0;
                    } else {
                        j = sh.cv.wait(j).unwrap_or_else(|e| e.into_inner());
                    }
                }
            };
            let sync = job.job.sync;
            // the channel first (design C7: the probes never wait for the heatmap), then the
            // update-rate limit for a new field (a newer job replaces this one meanwhile)
            loop {
                let wait_rate = if sync { 0.0 } else { field_wait(&job, &mut cache) };
                if !sync && (chan.pending() || wait_rate > 0.0) {
                    let mut j = sh.job.lock().unwrap_or_else(|e| e.into_inner());
                    j = sh.cv.wait_timeout(j, std::time::Duration::from_secs_f64(wait_rate.clamp(0.01, 0.05))).unwrap_or_else(|e| e.into_inner()).0;
                    if let Some(n) = j.take() {
                        job = n;
                    }
                    if sh.stop.load(Ordering::Relaxed) {
                        return;
                    }
                    continue;
                }
                break;
            }
            let gov = super::budget::gov();
            let gpu = ctl.gpu.iter().any(|&g| g > 0.0);
            // (P7) the level, then the budget: continuous updates take the least reduction whose
            // job fits 0.8 of the bucket (a display update must not run up a debt the channel
            // then waits for) and wait until the bucket holds its cost; an isolated update keeps
            // its run within `HM_LAG_S` and waits for half the bucket (a newer job replaces this
            // one meanwhile; at most 20 s)
            let new_field = !field_same(&job, &mut cache);
            let s0 = gov.snap();
            let avail = (s0.rho - s0.share_eng * super::budget::cores() as f64).max(0.1 * s0.rho);
            let cont = ctl.continuous();
            // (the CPU cost model: the channel's of the current scene × the learned ratio —
            // the heatmap's own measurements may be of another scene; its GPU cost its own)
            let ch0 = chan.cost0_ns.load(Ordering::Relaxed) as f64;
            let mut est = ctl.clone();
            if ch0 > 0.0 {
                est.cpu = [0.0; super::budget::MAX_LEVEL as usize + 1];
                est.cpu[0] = ch0 * ratio;
            }
            let level = if sync || !new_field {
                0
            } else if cont {
                est.choose_fit(0.8 * avail * super::budget::BURST_S, gpu)
            } else {
                // (also a redo: once the edits stop, the best quality the budget allows — a CPU
                // heatmap can cost many times the channel: a full one would hold the channel's
                // quality down for minutes)
                est.choose_cont(&s0, super::budget::HM_LAG_S, 0.5, gpu, false)
            };
            if is_redo && level >= redo_level {
                // (no better than the field shown)
                continue;
            }
            if !sync && new_field {
                gov.set_cap(job.job.cpu_cap);
                let mut newer: Option<HeatJob> = None;
                let stop = &sh.stop;
                let need = if cont { est.cost_s(level).unwrap_or(0.0).min(0.8 * s0.rho * super::budget::BURST_S) } else { 0.5 * s0.rho * super::budget::BURST_S };
                let mut yielded = false;
                gov.wait(need, gpu, 20.0, &mut || {
                    if let Ok(mut q) = sh.job.try_lock() {
                        if let Some(n) = q.take() {
                            newer = Some(n);
                        }
                    }
                    // (the channel first, also while this waits: a new job or its redo)
                    yielded = chan.pending();
                    newer.is_some() || yielded || stop.load(Ordering::Relaxed)
                });
                if let Some(n) = newer {
                    // (a newer job: back to the channel / rate checks with it)
                    *sh.job.lock().unwrap_or_else(|e| e.into_inner()) = Some(n);
                    continue;
                }
                if yielded {
                    // (this job again after the channel's)
                    let mut q = sh.job.lock().unwrap_or_else(|e| e.into_inner());
                    if q.is_none() {
                        *q = Some(job);
                    }
                    continue;
                }
            }
            let mut jb = job.clone();
            heat_reduce(&mut jb, level);
            if std::env::var_os("RF_GOV_DEBUG").is_some() && new_field {
                let s = gov.snap();
                eprintln!("[gov] heatmap job v{}: cont {cont}, redo {is_redo}, level {level}, costs {:?}, bucket {:.2} CPU-s", job.version, ctl.cpu.map(|c| (c * 1e-9 * 100.0).round() / 100.0), s.tok_s);
            }
            sh.busy.store(true, Ordering::Relaxed);
            let v = job.version;
            let t0 = std::time::Instant::now();
            let (c0, g0) = (super::budget::pool_cpu_ns(), gov.gpu_total_ns());
            // (P8) tracked; the device (only for a new field) gated on this thread; panics caught
            let track = super::diag::begin("heatmap", format!("v{v}{} ({} cells across, level {level}{})", if is_redo { " redo" } else { "" }, jb.res, if new_field { "" } else { ", the image only" }), if sync { 0.0 } else { sh.limit_s() });
            track.backend(gpu::Choice::from_index(jb.job.tracer).label());
            {
                let w = Arc::downgrade(&sh);
                track.on_abandon(Box::new(move |m| {
                    if let Some(s) = w.upgrade() {
                        s.abandon(m);
                    }
                }));
            }
            let ctx = if new_field { super::worker::job_ctx(jb.job.tracer) } else { None };
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| super::worker::run_gated(ctx, Some(&track), |c| compute_heat_on(&jb, &mut cache, c, Some(&track)))));
            let wall = t0.elapsed();
            if track.abandoned() {
                track.end(Some("finished after it was abandoned: dropped"));
                return;
            }
            let mut img = match r {
                Ok(img) => {
                    track.backend(img.backend.label());
                    track.end(None);
                    img
                }
                Err(p) => {
                    let m = format!("heatmap job panicked: {}", super::diag::panic_msg(&*p));
                    track.end(Some(&m));
                    cache = HeatCache::default();
                    sh.fault(m);
                    sh.busy.store(false, Ordering::Relaxed);
                    *lk(&sh.done) = v;
                    sh.done_cv.notify_all();
                    continue;
                }
            };
            if new_field && !sync {
                let cpu_ns = match (c0, super::budget::pool_cpu_ns()) {
                    (Some(a), Some(b)) => b.saturating_sub(a) as f64,
                    _ => {
                        let e = wall.as_nanos() as f64 * super::worker::pool().current_num_threads() as f64;
                        gov.add_pool_estimate_ns(e as u64);
                        e
                    }
                };
                ctl.done(level, cpu_ns, gov.gpu_total_ns().saturating_sub(g0) as f64, wall.as_secs_f64());
                if ch0 > 0.0 {
                    let r = cpu_ns / (ch0 * super::budget::LEVEL_COST[level.min(super::budget::MAX_LEVEL) as usize]);
                    ratio = (0.5 * ratio + 0.5 * r).clamp(0.05, 200.0);
                }
            }
            img.gov = level;
            img.version = super::worker::next_serial();
            *sh.out.lock().unwrap_or_else(|e| e.into_inner()) = Some(Arc::new(img));
            sh.busy_us.fetch_add(wall.as_micros() as u64, Ordering::Relaxed);
            sh.busy.store(false, Ordering::Relaxed);
            *sh.done.lock().unwrap_or_else(|e| e.into_inner()) = v;
            sh.done_cv.notify_all();
            redo_level = level;
            if level > 0 {
                redo = Some(job);
            }
        }
    });
}

/// The job's field is the cached one (only the image changes).
fn field_same(job: &HeatJob, cache: &mut HeatCache) -> bool {
    let mut warn = Vec::new();
    let (txs, _) = resolve_ants(&job.job, &mut cache.luts, &mut warn);
    cache.field.is_some() && field_key(job, &txs) == cache.key
}

/// Seconds to wait before this job's field may be traced (0: now, or only the image changes).
fn field_wait(job: &HeatJob, cache: &mut HeatCache) -> f64 {
    let mut warn = Vec::new();
    let (txs, _) = resolve_ants(&job.job, &mut cache.luts, &mut warn);
    if cache.field.is_some() && field_key(job, &txs) == cache.key {
        return 0.0;
    }
    match cache.last {
        Some(t) => (1.0 / job.rate.max(0.01) - t.elapsed().as_secs_f64()).max(0.0),
        None => 0.0,
    }
}

/// Everything the traced field depends on (not the TX powers / phases: they weight the image).
fn field_key(job: &HeatJob, txs: &[super::worker::Ant]) -> String {
    let j = &job.job;
    let sc = &j.scene;
    format!(
        "{}|{:?}|{:?}|{:?}|{:?}",
        serde_json::to_string(&(&sc.walls, &sc.blocks, &sc.regions, &sc.mats, sc.t_junctions, sc.bounds(), &sc.chains, j.tp.po_rays_log2)).unwrap_or_default(),
        txs.iter().map(|t| (t.pos.x, t.pos.y, t.az, Arc::as_ptr(&t.lut) as usize, t.slot)).collect::<Vec<_>>(),
        (j.tp.rays_log2, j.tp.max_refl, j.tp.max_trans, j.tp.diff_order, j.tp.diff_rays_log2, j.tp.cutoff_db, j.tp.depth_db.to_bits(), j.tp.graze),
        (j.tracer, j.cpu_rays_log2, j.cpu_refl, j.cal_m.to_bits(), j.band),
        (job.f_hz.to_bits(), job.res, job.cpu_res, job.cpu_s.to_bits())
    )
}

/// The heatmap of a job: the field (traced and rastered again only when something it depends
/// on changed), then the image with the current TX weights. (Tests: the device resolved here;
/// the worker uses `compute_heat_on` with the device it gated.)
pub fn compute_heat(job: &HeatJob, cache: &mut HeatCache) -> RfImage {
    let ctx = super::worker::job_ctx(job.job.tracer).unwrap_or_else(|| Err("CPU chosen".into()));
    compute_heat_on(job, cache, ctx, None)
}

/// `compute_heat` on the job's device (`ctx`: gated by the worker, or why none).
pub fn compute_heat_on(job: &HeatJob, cache: &mut HeatCache, ctx: Result<Arc<gpu::Ctx>, String>, track: Option<&super::diag::Track>) -> RfImage {
    if let Some(t) = track {
        t.stage("field", true);
    }
    let mut warn = Vec::new();
    let (txs, _) = resolve_ants(&job.job, &mut cache.luts, &mut warn);
    let key = field_key(job, &txs);
    let field = match (&cache.field, cache.key == key) {
        (Some(f), true) => f.clone(),
        _ => {
            cache.last = Some(std::time::Instant::now());
            // (P7) the CPU raster's budget with the cost model, scaled by what this machine
            // measured (1 before the first raster)
            let budget = (job.cpu_s > 0.0).then_some(CpuBudget { secs: job.cpu_s, scale: if cache.scale > 0.0 { cache.scale } else { 1.0 } });
            let f = Arc::new(trace_field(job, &txs, budget, &mut warn, ctx));
            if f.backend == Backend::Cpu && f.raster.work > 2e7 {
                let threads = super::worker::pool().current_num_threads().max(1) as f64;
                let m = f.ms_raster * 1e6 * threads / f.raster.work;
                cache.scale = if cache.scale > 0.0 { 0.5 * cache.scale + 0.5 * m } else { m };
            }
            cache.key = key;
            cache.field = Some(f.clone());
            f
        }
    };
    if let Some(t) = track {
        t.stage("image", true);
    }
    let w = tx_weights(&job.job, &txs, job.f_hz);
    make_image(&field, &w, &job.img, job.version, world_size(&job.job))
}

pub(crate) fn world_size(j: &Job) -> f64 {
    let b = j.scene.bounds();
    (b[2] - b[0]).max(b[3] - b[1])
}

/// Trace the scene at the heatmap frequency (the backend chain of `tracer`, as the channel's)
/// and raster its beams on the grid of the world's bounds.
fn trace_field(job: &HeatJob, txs: &[super::worker::Ant], cpu: Option<CpuBudget>, warn: &mut Vec<String>, ctx: Result<Arc<gpu::Ctx>, String>) -> Field {
    let b = job.job.scene.bounds();
    let g_gpu = HmGrid::for_bounds(b, job.res);
    let g_cpu = HmGrid::for_bounds(b, job.res.min(job.cpu_res));
    field_on(ctx, job, txs, &g_gpu, &g_cpu, cpu, warn)
}

/// `trace_field` on a given device (or none) and grids (GPU, CPU).
pub(crate) fn field_on(ctx: Result<Arc<gpu::Ctx>, String>, job: &HeatJob, txs: &[super::worker::Ant], g_gpu: &HmGrid, g_cpu: &HmGrid, cpu: Option<CpuBudget>, warn: &mut Vec<String>) -> Field {
    let j = &job.job;
    let geo = Geometry::build(&j.scene.geometry_band(j.band.fc + 0.5 * j.band.fs, warn));
    let f = job.f_hz;
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let tp = TraceParams { f_ref: f, ..j.tp.clone() };
    let tp_cpu = TraceParams { rays_log2: j.tp.rays_log2.min(j.cpu_rays_log2), max_refl: j.tp.max_refl.min(j.cpu_refl), f_ref: f, ..j.tp.clone() };
    let ht = gpu::heat_on(ctx, Choice::from_index(j.tracer), &geo, &specs, &tp, &tp_cpu, g_gpu, g_cpu, cpu);
    let mut notes = ht.notes;
    notes.append(warn);
    Field { grid: ht.grid, f_hz: f, raster: ht.raster, backend: ht.backend, fixed: ht.fixed, notes, ms_trace: ht.ms_trace, ms_raster: ht.ms_raster }
}

/// The TX weights of a job at frequency f: per TX (scene order) its feed and √mW·e^{jφ}·√K(f).
pub(crate) fn tx_weights(job: &Job, txs: &[super::worker::Ant], f: f64) -> Vec<(usize, C64)> {
    let kcal = (C0 / f / (4.0 * job.cal_m.max(1e-3))).sqrt();
    txs.iter().map(|t| (t.slot, t.w * kcal)).collect()
}

/// The band of a heatmap frequency given as an offset in the band (MHz, like the modulators'
/// carriers): RF Hz, clamped into the band.
pub fn hm_freq(band: &Band, mhz: f64) -> f64 {
    band.fc + ((mhz * 1e6).clamp(0.0, band.fs) - band.fs * 0.5)
}
