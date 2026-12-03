//! The GPU tracing engine (P4): one scene on one device, implementing `trace_cpu::Engine` (ray
//! trees with GPU dedup, leg validation), so the common path search (`trace_cpu::trace_with`:
//! candidates, the f64 image method, incident fields, joins, the exact cutoff) runs unchanged on
//! top of it. Two variants share every kernel and differ in the cast only (`Variant`).
//!
//! What is f32 here and why it is safe:
//! * ray trees: they only propose reflection sequences; the image method (f64, CPU) decides
//!   every path and its exact geometry. A ray that passes within ~1e-4 m of an endpoint may take
//!   the other side than the CPU's would; a sequence then differs only if no other ray of the
//!   fan found it (at 2^12+ rays, rare; the tests compare the sets).
//! * pruning amplitudes (R / T tables at f_ref, spreading): estimates, as on the CPU.
//! * legs: the GPU lists every primitive within an f32 error band of the leg and the CPU repeats
//!   its exact test on those (`Geometry::leg_crossings_in`): leg results are the CPU's exactly.

use super::ctx::{cpass, Ctx, Variant};
use crate::rf::physics::{wavenumber, Pol};
use crate::rf::scene::Geometry;
use crate::rf::trace_cpu::{cast_range, cpu_leg, hash_push, launch_angles, root_pos, Engine, Leg, LegOut, RayTree, Root, TreeRoot, EV_R, HASH_SEED, NONE};
use crate::rf::V2;
use eframe::wgpu;
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

/// Kernel settings (`common.wgsl` Cfg, 28 words).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct Cfg {
    pub n_prims: u32,
    pub n_trees: u32,
    pub cap: u32,
    pub hmask: u32,
    pub eps: f32,
    pub range: f32,
    pub tol: f32,
    pub k: f32,
    pub n_regions: u32,
    pub o_prims: u32,
    pub o_tabs: u32,
    pub o_trees: u32,
    pub o_skips: u32,
    pub o_regions: u32,
    pub o_rverts: u32,
    pub o_goff: u32,
    pub o_gids: u32,
    pub gnx: u32,
    pub gny: u32,
    pub gcell: f32,
    pub gx0: f32,
    pub gy0: f32,
    pub brute: u32,
    pub o_tstats: u32,
    pub eps_x: f32,
    pub seq_cap: u32,
    pub pad0: u32,
    pub pad1: u32,
}

/// One ray segment record (`trace.wgsl` Rec, 104 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct GRec {
    pub o: [f32; 2],
    pub d: [f32; 2],
    pub xv: [f32; 2],
    pub amp: [f32; 2],
    pub t: f32,
    pub lvl: f32,
    pub lossy: f32,
    pub ang: f32,
    pub hrd: [u32; 2],
    pub hfull: [u32; 2],
    pub parent: u32,
    pub next: u32,
    pub cr: u32,
    pub ct: u32,
    pub hit: u32,
    pub frm: u32,
    pub tree: u32,
    pub bits: u32,
    pub launch: u32,
    pub pad: u32,
}
pub const REC_BYTES: u64 = std::mem::size_of::<GRec>() as u64;

/// Atomics buffer layout (`trace.wgsl` A_*): header words, per-tree stats from word 128.
const A_HEAD: usize = 128;
const SEQ_W: usize = 20;
/// Most records / hash slots of one batch (memory: 2^21 × 104 B = 218 MB, 2^21 slots 16 MB).
const MAX_RECS: u64 = 1 << 21;
const MAX_SLOTS: u64 = 1 << 21;
/// Legs below this count go to the CPU (same result; a GPU round trip costs more).
const MIN_GPU_LEGS: usize = 128;
const LEG_W: usize = 18;
const LEG_CHUNK: usize = 1 << 20;
/// (tests) parts of any size when the tests force them
const SPLIT_TEST_MIN: bool = cfg!(test);

pub(crate) fn as_bytes<T: Copy>(v: &[T]) -> &[u8] {
    // SAFETY: plain-old-data (u32 / f32 / repr(C) structs of them), read only.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}
pub(crate) fn words(b: &[u8]) -> Vec<u32> {
    b.chunks_exact(4).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect()
}
#[inline]
fn fb(x: f32) -> u32 {
    x.to_bits()
}

/// The records of one traced batch, kept on the device for the heatmap (P5): the batch's
/// record buffer, its record count and the global tree index of each of its trees (TX trees
/// first, then the vertex fans in the order `trace_with` appends them).
pub struct Kept {
    pub recs: wgpu::Buffer,
    pub n: u32,
    pub trees: Vec<u32>,
}

/// A scene on the device.
pub struct GpuEngine<'a> {
    ctx: &'a Ctx,
    var: Variant,
    /// world origin of the f32 coordinates (the scene's bounding-box centre)
    origin: V2,
    f_ref: f64,
    /// static scene words (primitives, tables, regions, grid) and their offsets
    stat: Vec<u32>,
    base: Cfg,
    geo_static: wgpu::Buffer,
    tlas: Option<wgpu::Tlas>,
    _blas: Option<wgpu::Blas>,
    /// surface key (`{:?}` of the `Surface`) → its R / T table
    surf_ix: HashMap<String, u32>,
    /// (P5) keep every batch's records (`keep_records`), and the trees asked for so far
    keep: Option<Mutex<Vec<Kept>>>,
    calls: AtomicUsize,
}

impl<'a> GpuEngine<'a> {
    pub fn new(ctx: &'a Ctx, var: Variant, geo: &Geometry, f_ref: f64) -> Result<GpuEngine<'a>, String> {
        ctx.check()?;
        if var == Variant::Rt && !ctx.rq {
            return Err("ray query not available".into());
        }
        // origin: bounding-box centre (f32 coordinates relative to it)
        let (mut lo, mut hi) = (V2::new(f64::INFINITY, f64::INFINITY), V2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        let mut grow = |p: V2| {
            lo = V2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = V2::new(hi.x.max(p.x), hi.y.max(p.y));
        };
        for p in &geo.prims {
            grow(p.a);
            grow(p.b);
        }
        for r in &geo.regions {
            r.poly.iter().for_each(|&q| grow(q));
        }
        let origin = if lo.x.is_finite() { (lo + hi) * 0.5 } else { V2::default() };
        let rel = |p: V2| -> [f32; 2] { [(p.x - origin.x) as f32, (p.y - origin.y) as f32] };
        let ext = geo.extent;
        // f32 error floor of the leg tests and the fattening of the grid lists / RT triangles
        let tol = 1e-6 * (ext + 100.0);
        let fat = 1e-4 * (ext + 100.0);
        let mut w: Vec<u32> = Vec::new();
        let mut c = Cfg { n_prims: geo.prims.len() as u32, eps: (2e-6 * (ext + 1.0)).max(geo.eps) as f32, range: (4.0 * ext + 100.0) as f32, tol: tol as f32, k: wavenumber(f_ref) as f32, eps_x: geo.eps as f32, ..Cfg::default() };
        // surfaces: one R / T table each at f_ref
        let mut surf_ix: HashMap<String, u32> = HashMap::new();
        let mut surfs = Vec::new();
        let mut prim_surf = Vec::with_capacity(geo.prims.len());
        for p in &geo.prims {
            let key = format!("{:?}", p.surf);
            let n = surf_ix.len() as u32;
            let i = *surf_ix.entry(key).or_insert_with(|| {
                surfs.push(p.surf);
                n
            });
            prim_surf.push(i);
        }
        // (P5) the faces of every diffracting wedge, for the heatmap's UTD (normally the same
        // surfaces as their primitives': then nothing is added)
        for v in &geo.verts {
            for s in [v.wedge.face0, v.wedge.facen] {
                let n = surf_ix.len() as u32;
                surf_ix.entry(format!("{s:?}")).or_insert_with(|| {
                    surfs.push(s);
                    n
                });
            }
        }
        c.o_prims = w.len() as u32;
        for (p, &si) in geo.prims.iter().zip(&prim_surf) {
            let (a, b) = (rel(p.a), rel(p.b));
            // flags: bit 0 opaque, 1 one-sided, 2 (P5b) a chain facet: reflects by physical
            // optics only (no specular child; its joints are no vertices: `Geometry::build`);
            // then the chain id (NONE for walls and blocks)
            let flags = p.surf.opaque() as u32 | (p.one_sided as u32) << 1 | (p.is_facet() as u32) << 2;
            let chain = if p.is_facet() { p.chain } else { NONE };
            w.extend_from_slice(&[fb(a[0]), fb(a[1]), fb(b[0]), fb(b[1]), fb(p.nrm.x as f32), fb(p.nrm.y as f32), fb(p.len as f32), flags, si, chain, 0, 0]);
        }
        c.o_tabs = w.len() as u32;
        for s in &surfs {
            for i in 0..=256 {
                let cs = i as f64 / 256.0;
                let (r, t) = (s.refl(Pol::V, f_ref, cs), s.trans(Pol::V, f_ref, cs));
                w.extend_from_slice(&[fb(r.re as f32), fb(r.im as f32), fb(t.re as f32), fb(t.im as f32)]);
            }
        }
        // lossy regions
        c.n_regions = geo.regions.len() as u32;
        c.o_regions = w.len() as u32;
        let mut off = 0u32;
        for r in &geo.regions {
            w.extend_from_slice(&[off, r.poly.len() as u32, fb(r.db_m as f32), 0]);
            off += r.poly.len() as u32;
        }
        c.o_rverts = w.len() as u32;
        for r in &geo.regions {
            for &q in &r.poly {
                let v = rel(q);
                w.extend_from_slice(&[fb(v[0]), fb(v[1])]);
            }
        }
        // grid (compute variant; ≤ 64 primitives: brute force)
        c.brute = 1;
        if var == Variant::Grid && geo.prims.len() > 64 {
            let (mut gl, mut gh) = ([f32::INFINITY; 2], [f32::NEG_INFINITY; 2]);
            for p in &geo.prims {
                for q in [rel(p.a), rel(p.b)] {
                    for k in 0..2 {
                        gl[k] = gl[k].min(q[k]);
                        gh[k] = gh[k].max(q[k]);
                    }
                }
            }
            let m = (2.0 * fat) as f32 + 1e-3;
            let (gx0, gy0) = (gl[0] - m, gl[1] - m);
            let (wx, wy) = (gh[0] - gl[0] + 2.0 * m, gh[1] - gl[1] + 2.0 * m);
            // cells of ≈ 2 m (design C2), at most 512 across
            let cell = (wx.max(wy) / 512.0).max(2.0);
            let (nx, ny) = (((wx / cell).ceil() as u32).max(1), ((wy / cell).ceil() as u32).max(1));
            let mut lists: Vec<Vec<u32>> = vec![Vec::new(); (nx * ny) as usize];
            let f = fat as f32;
            for (pi, p) in geo.prims.iter().enumerate() {
                let (a, b) = (rel(p.a), rel(p.b));
                let cx = |x: f32| (((x - gx0) / cell).floor() as i64).clamp(0, nx as i64 - 1) as u32;
                let cy = |y: f32| (((y - gy0) / cell).floor() as i64).clamp(0, ny as i64 - 1) as u32;
                let (x0, x1) = (cx(a[0].min(b[0]) - f), cx(a[0].max(b[0]) + f));
                let (y0, y1) = (cy(a[1].min(b[1]) - f), cy(a[1].max(b[1]) + f));
                let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
                let el = (ex * ex + ey * ey).sqrt().max(1e-30);
                for iy in y0..=y1 {
                    for ix in x0..=x1 {
                        // the fattened segment touches the cell box (separating axis: the line)
                        let bx = gx0 + ix as f32 * cell;
                        let by = gy0 + iy as f32 * cell;
                        let ds = [(bx, by), (bx + cell, by), (bx, by + cell), (bx + cell, by + cell)].map(|(x, y)| ((x - a[0]) * ey - (y - a[1]) * ex) / el);
                        let (mn, mx) = (ds.iter().cloned().fold(f32::INFINITY, f32::min), ds.iter().cloned().fold(f32::NEG_INFINITY, f32::max));
                        if mn > f || mx < -f {
                            continue;
                        }
                        lists[(iy * nx + ix) as usize].push(pi as u32);
                    }
                }
            }
            c.brute = 0;
            c.gnx = nx;
            c.gny = ny;
            c.gcell = cell;
            c.gx0 = gx0;
            c.gy0 = gy0;
            c.o_goff = w.len() as u32;
            let mut acc = 0u32;
            for l in &lists {
                w.push(acc);
                acc += l.len() as u32;
            }
            w.push(acc);
            c.o_gids = w.len() as u32;
            for l in &lists {
                w.extend_from_slice(l);
            }
        }
        let dev = &ctx.device;
        if (w.len() as u64 * 4) > ctx.max_binding {
            return Err("scene too large for the device".into());
        }
        let geo_static = ctx.buffer_init("rf geo", as_bytes(&w), wgpu::BufferUsages::STORAGE);
        // acceleration structure: one triangle per primitive, lengthened by `fat` at both ends
        let (mut tlas, mut blas) = (None, None);
        if var == Variant::Rt {
            let mut verts: Vec<f32> = Vec::with_capacity(geo.prims.len() * 9);
            for p in &geo.prims {
                let dir = if p.len > 0.0 { p.dir } else { V2::new(1.0, 0.0) };
                let (a, b) = (rel(p.a - dir * fat), rel(p.b + dir * fat));
                let m = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
                verts.extend_from_slice(&[2.0 * a[0] - m[0], 2.0 * a[1] - m[1], -1.0, 2.0 * b[0] - m[0], 2.0 * b[1] - m[1], -1.0, m[0], m[1], 1.0]);
            }
            if verts.is_empty() {
                // an empty scene still needs a valid structure: one triangle far away
                verts.extend_from_slice(&[1e6, 1e6, -1.0, 1e6 + 1.0, 1e6, -1.0, 1e6, 1e6 + 1.0, 1.0]);
            }
            let idx: Vec<u32> = (0..(verts.len() / 3) as u32).collect();
            let vb = ctx.buffer_init("rf blas v", as_bytes(&verts), wgpu::BufferUsages::BLAS_INPUT);
            let ib = ctx.buffer_init("rf blas i", as_bytes(&idx), wgpu::BufferUsages::BLAS_INPUT);
            let size = wgpu::BlasTriangleGeometrySizeDescriptor {
                vertex_format: wgpu::VertexFormat::Float32x3,
                vertex_count: (verts.len() / 3) as u32,
                index_format: Some(wgpu::IndexFormat::Uint32),
                index_count: Some(idx.len() as u32),
                flags: wgpu::AccelerationStructureGeometryFlags::empty(),
            };
            let bl = dev.create_blas(
                &wgpu::CreateBlasDescriptor { label: Some("rf blas"), flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE, update_mode: wgpu::AccelerationStructureUpdateMode::Build },
                wgpu::BlasGeometrySizeDescriptors::Triangles { descriptors: vec![size.clone()] },
            );
            let mut tl = dev.create_tlas(&wgpu::CreateTlasDescriptor { label: Some("rf tlas"), max_instances: 1, flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE, update_mode: wgpu::AccelerationStructureUpdateMode::Build });
            tl[0] = Some(wgpu::TlasInstance::new(&bl, [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0.], 0, 0xff));
            let mut enc = dev.create_command_encoder(&Default::default());
            enc.build_acceleration_structures(
                std::iter::once(&wgpu::BlasBuildEntry {
                    blas: &bl,
                    geometry: wgpu::BlasGeometries::TriangleGeometries(vec![wgpu::BlasTriangleGeometry { size: &size, vertex_buffer: &vb, first_vertex: 0, vertex_stride: 12, index_buffer: Some(&ib), first_index: Some(0), transform_buffer: None, transform_buffer_offset: None }]),
                }),
                std::iter::once(&tl),
            );
            ctx.submit_wait(enc.finish())?;
            tlas = Some(tl);
            blas = Some(bl);
        }
        Ok(GpuEngine { ctx, var, origin, f_ref, stat: w, base: c, geo_static, tlas, _blas: blas, surf_ix, keep: None, calls: AtomicUsize::new(0) })
    }

    /// Keep the records of every batch traced from now on (the heatmap draws them: P5).
    pub fn keep_records(mut self) -> Self {
        self.keep = Some(Mutex::new(Vec::new()));
        self
    }
    /// The kept batches (empties the list).
    pub fn take_kept(&self) -> Vec<Kept> {
        self.keep.as_ref().map(|k| std::mem::take(&mut *k.lock().unwrap_or_else(|e| e.into_inner()))).unwrap_or_default()
    }
    pub fn origin(&self) -> V2 {
        self.origin
    }
    pub fn variant(&self) -> Variant {
        self.var
    }
    pub fn f_ref(&self) -> f64 {
        self.f_ref
    }
    /// The kernel settings and the static scene words (primitives, R / T tables, regions).
    pub fn base_cfg(&self) -> Cfg {
        self.base
    }
    pub fn geo_static(&self) -> &wgpu::Buffer {
        &self.geo_static
    }
    /// Index of a surface's R / T table (at f_ref), if a primitive has that surface.
    pub fn surface_index(&self, s: &crate::rf::physics::Surface) -> Option<u32> {
        self.surf_ix.get(&format!("{s:?}")).copied()
    }

    fn rel(&self, p: V2) -> [f32; 2] {
        [(p.x - self.origin.x) as f32, (p.y - self.origin.y) as f32]
    }

    /// Trace a batch of trees (indices into `roots`) in one wavefront.
    fn run_batch(&self, geo: &Geometry, roots: &[TreeRoot], idx: &[usize], launches: &[Vec<f64>]) -> Result<Batch, String> {
        let ctx = self.ctx;
        let pipes = ctx.pipes(self.var)?;
        let nt = idx.len();
        let mut gw = self.stat.clone();
        let mut c = self.base;
        c.n_trees = nt as u32;
        // trees and their root skip lists
        c.o_trees = gw.len() as u32;
        let mut skips: Vec<u32> = Vec::new();
        let mut levels = 1u32;
        let mut est = 0u64;
        let mut n_launch = 0u64;
        let mut boundary = false;
        for &ri in idx {
            let r = &roots[ri];
            let (o, kind, sk): (V2, u32, Vec<u32>) = match r.root {
                Root::Tx { pos } => (pos, 0, Vec::new()),
                Root::Vertex { v } => (geo.verts[v as usize].p, 1, geo.verts[v as usize].prims.clone()),
                // (P5b) a facet's fan: spreading estimate 1/√d as a vertex's, its first leg
                // through its own chain (as `trace_tree`)
                Root::Facet { prim } => (geo.prims[prim as usize].centre(), 1, geo.chain_of(prim)),
            };
            let ov = self.rel(o);
            let max_recs = r.p.max_records.min(u32::MAX as usize) as u32;
            // (P7) the interaction-loss floor of the tree (`trace_cpu::DEPTH_MARGIN_DB` deeper)
            let att = 10f64.powf(-(r.p.depth_db + crate::rf::trace_cpu::DEPTH_MARGIN_DB) / 20.0) as f32;
            gw.extend_from_slice(&[fb(ov[0]), fb(ov[1]), kind, skips.len() as u32, sk.len() as u32, r.p.max_refl, r.p.max_trans, max_recs, fb(10f64.powf(r.p.cutoff_db / 20.0) as f32), r.p.boundary_rays as u32, fb(att), 0]);
            skips.extend_from_slice(&sk);
            let lv = r.p.max_refl + r.p.max_trans + 1;
            levels = levels.max(lv);
            let nl = launches[ri].len() as u64;
            n_launch += nl;
            est += (nl * lv as u64 * 3).min(max_recs as u64);
            boundary |= r.p.boundary_rays;
        }
        c.o_skips = gw.len() as u32;
        gw.extend_from_slice(&skips);
        // escape range: as the CPU's (`cast_range`), the farthest root of the batch
        for &ri in idx {
            let o = root_pos(geo, roots[ri].root);
            c.range = c.range.max(cast_range(geo, o) as f32);
        }
        let cap_max = (ctx.max_binding / REC_BYTES).min(MAX_RECS);
        if n_launch + 64 > cap_max {
            return Err(format!("{n_launch} launch rays exceed the device's record capacity"));
        }
        let cap = est.next_power_of_two().max((n_launch + 1024).next_power_of_two()).min(cap_max);
        let slots = cap.next_power_of_two().clamp(4096, MAX_SLOTS);
        c.cap = cap as u32;
        c.hmask = (slots - 1) as u32;
        c.o_tstats = A_HEAD as u32;
        c.seq_cap = (slots / 4).max(4096) as u32;
        let n_atom = A_HEAD + 4 * nt + 2 * slots as usize;
        if (n_atom as u64) * 4 > ctx.max_binding || (c.seq_cap as u64 * SEQ_W as u64 * 4) > ctx.max_binding {
            return Err("hash set too large for the device".into());
        }
        // level-0 records: the launch fans
        let mut l0: Vec<GRec> = Vec::with_capacity(n_launch as usize);
        let mut head = vec![0u32; A_HEAD + 4 * nt];
        head[0] = n_launch as u32;
        for (ti, &ri) in idx.iter().enumerate() {
            let r = &roots[ri];
            let o = root_pos(geo, r.root);
            let ov = self.rel(o);
            let start = l0.len() as u32;
            let n = launches[ri].len() as u32;
            let fan = matches!(r.root, Root::Vertex { .. });
            // (P9) the launch rays' amplitudes and pruning levels in parallel (a vertex fan's
            // level is a wedge coefficient per incident field per ray: the CPU part of the GPU
            // trace that grows with the scene); the same values as the sequential loop
            let al: Vec<(crate::rf::C64, f64)> = launches[ri].par_iter().map(|&ang| ((r.amp)(ang), (r.lvl)(ang))).collect();
            for (i, (&ang, &(amp, lvl))) in launches[ri].iter().zip(&al).enumerate() {
                let next = if (i as u32) + 1 < n {
                    start + i as u32 + 1
                } else if !fan {
                    start
                } else {
                    NONE
                };
                l0.push(GRec {
                    o: ov,
                    d: [ang.cos() as f32, ang.sin() as f32],
                    xv: ov,
                    amp: [amp.re as f32, amp.im as f32],
                    t: 0.0,
                    lvl: lvl as f32,
                    lossy: 0.0,
                    ang: ang as f32,
                    hrd: [(HASH_SEED >> 32) as u32, HASH_SEED as u32],
                    hfull: [(HASH_SEED >> 32) as u32, HASH_SEED as u32],
                    parent: NONE,
                    next,
                    cr: NONE,
                    ct: NONE,
                    hit: NONE,
                    frm: NONE,
                    tree: ti as u32,
                    bits: 0,
                    launch: i as u32,
                    // (P7) |Π R·T| of the root: 1
                    pad: fb(1.0),
                });
            }
            head[A_HEAD + 4 * ti] = n;
        }
        let dev = &ctx.device;
        let st = wgpu::BufferUsages::STORAGE;
        let geo_b = ctx.buffer_init("rf geo+trees", as_bytes(&gw), st);
        let cfg_b = ctx.buffer_init("rf cfg", as_bytes(&[c]), wgpu::BufferUsages::UNIFORM);
        let recs = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf recs"), size: cap * REC_BYTES, usage: st | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
        ctx.queue.write_buffer(&recs, 0, as_bytes(&l0));
        let atom = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf atom"), size: n_atom as u64 * 4, usage: st | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
        ctx.queue.write_buffer(&atom, 0, as_bytes(&head));
        let args = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf args"), size: 64, usage: st | wgpu::BufferUsages::INDIRECT, mapped_at_creation: false });
        let seqs = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf seqs"), size: c.seq_cap as u64 * SEQ_W as u64 * 4, usage: st | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
        // level uniforms (d, mode) at the device's dynamic-offset alignment
        let al = dev.limits().min_uniform_buffer_offset_alignment.max(16) as usize;
        let n_slots = 2 * levels as usize + 1;
        let mut lv = vec![0u8; al * n_slots];
        for d in 0..levels as usize {
            for m in 0..2 {
                let o = (2 * d + m) * al;
                lv[o..o + 4].copy_from_slice(&(d as u32).to_le_bytes());
                lv[o + 4..o + 8].copy_from_slice(&(m as u32).to_le_bytes());
            }
        }
        let o = 2 * levels as usize * al;
        lv[o + 4..o + 8].copy_from_slice(&2u32.to_le_bytes());
        let lvl_b = ctx.buffer_init("rf lvl", &lv, wgpu::BufferUsages::UNIFORM);
        let mut e0 = vec![
            wgpu::BindGroupEntry { binding: 0, resource: cfg_b.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: geo_b.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 2, resource: recs.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 3, resource: atom.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 4, resource: seqs.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: &lvl_b, offset: 0, size: wgpu::BufferSize::new(16) }) },
        ];
        if let Some(t) = &self.tlas {
            e0.push(wgpu::BindGroupEntry { binding: 15, resource: t.as_binding() });
        }
        let bg0 = dev.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("rf trace bg"), layout: &pipes.trace_bgl, entries: &e0 });
        let bg1 = dev.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("rf ctl bg"), layout: &pipes.ctl_bgl, entries: &[wgpu::BindGroupEntry { binding: 0, resource: args.as_entire_binding() }] });
        let off = |slot: usize| (slot * al) as u32;
        // (P7) the level submissions' GPU time (TIMESTAMP_QUERY): profile and duty
        let ts = ctx.ts(3 * levels + 2);
        // (control dispatches in passes of their own: `args` is storage there, indirect after)
        let ctl = |enc: &mut wgpu::CommandEncoder, slot: usize| {
            let mut p = enc.begin_compute_pass(&Default::default());
            p.set_pipeline(&pipes.k_ctl);
            p.set_bind_group(0, &bg0, &[off(slot)]);
            p.set_bind_group(1, &bg1, &[]);
            p.dispatch_workgroups(1, 1, 1);
        };
        for d in 0..levels as usize {
            let mut enc = dev.create_command_encoder(&Default::default());
            ctl(&mut enc, 2 * d);
            {
                let mut p = cpass(&mut enc, Some(&ts), "trace: cast (one level)", 0.0);
                p.set_bind_group(0, &bg0, &[off(2 * d)]);
                p.set_pipeline(&pipes.k_cast);
                p.dispatch_workgroups_indirect(&args, 0);
                if d > 0 {
                    p.set_pipeline(&pipes.k_adj);
                    p.dispatch_workgroups_indirect(&args, 16);
                }
                if boundary {
                    p.set_pipeline(&pipes.k_bnd);
                    p.dispatch_workgroups_indirect(&args, 0);
                }
            }
            ctl(&mut enc, 2 * d + 1);
            {
                let mut p = cpass(&mut enc, Some(&ts), "trace: spawn (one level)", 0.0);
                p.set_bind_group(0, &bg0, &[off(2 * d + 1)]);
                p.set_pipeline(&pipes.k_spawn);
                p.dispatch_workgroups_indirect(&args, 32);
            }
            ctx.submit("engine", enc.finish());
        }
        let mut enc = dev.create_command_encoder(&Default::default());
        ctl(&mut enc, 2 * levels as usize);
        {
            let mut p = cpass(&mut enc, Some(&ts), "trace: dedup", 0.0);
            p.set_bind_group(0, &bg0, &[off(2 * levels as usize)]);
            p.set_pipeline(&pipes.k_coll);
            p.dispatch_workgroups_indirect(&args, 48);
            p.set_pipeline(&pipes.k_seqs);
            p.dispatch_workgroups((slots as u32).div_ceil(64), 1, 1);
        }
        ts.resolve(&mut enc);
        ctx.submit("engine", enc.finish());
        let hw = words(&ctx.read(&atom, 0, (head.len() * 4) as u64)?);
        ctx.collect(&ts);
        let flags = hw[2];
        if flags & 2 != 0 {
            return Err("GPU hash set full".into());
        }
        if flags & 4 != 0 {
            return Err("GPU sequence output full".into());
        }
        let nseq = (hw[1] as usize).min(c.seq_cap as usize);
        let sq = if nseq > 0 { words(&ctx.read(&seqs, 0, (nseq * SEQ_W * 4) as u64)?) } else { Vec::new() };
        let mut per: Vec<Vec<Vec<u32>>> = vec![Vec::new(); nt];
        for e in sq.chunks_exact(SEQ_W) {
            let (t, n) = (e[0] as usize, e[1] as usize);
            if t >= nt || n == 0 || n > 16 {
                return Err(format!("bad sequence entry (tree {t}, length {n})"));
            }
            per[t].push(e[2..2 + n].to_vec());
        }
        let trees = (0..nt)
            .map(|ti| {
                let s = &hw[A_HEAD + 4 * ti..A_HEAD + 4 * ti + 4];
                let max = roots[idx[ti]].p.max_records as u64;
                TreeOut { seqs: std::mem::take(&mut per[ti]), records: (s[0] as u64).min(max) as usize, truncated: s[1] != 0, collisions: s[2] }
            })
            .collect();
        let n_recs = (hw[0] as u64).min(cap) as u32;
        Ok(Batch { trees, global_trunc: flags & 1 != 0, recs: self.keep.as_ref().map(|_| (recs, n_recs)) })
    }

    fn trees_rec(&self, geo: &Geometry, roots: &[TreeRoot], idx: &[usize], launches: &[Vec<f64>], out: &mut [Option<TreeOut>], base: usize) -> Result<(), String> {
        let b = self.run_batch(geo, roots, idx, launches)?;
        if b.global_trunc && idx.len() > 1 {
            // the batch did not fit: halves
            let (l, r) = idx.split_at(idx.len() / 2);
            self.trees_rec(geo, roots, l, launches, out, base)?;
            return self.trees_rec(geo, roots, r, launches, out, base);
        }
        if let (Some(k), Some((recs, n))) = (&self.keep, b.recs) {
            k.lock().unwrap_or_else(|e| e.into_inner()).push(Kept { recs, n, trees: idx.iter().map(|&i| (base + i) as u32).collect() });
        }
        for (k, t) in b.trees.into_iter().enumerate() {
            out[idx[k]] = Some(t);
        }
        Ok(())
    }
}

struct TreeOut {
    seqs: Vec<Vec<u32>>,
    records: usize,
    truncated: bool,
    collisions: u32,
}
struct Batch {
    trees: Vec<TreeOut>,
    global_trunc: bool,
    /// the record buffer and its record count (only when the engine keeps records)
    recs: Option<(wgpu::Buffer, u32)>,
}

impl Engine for GpuEngine<'_> {
    fn trees(&self, geo: &Geometry, roots: &[TreeRoot]) -> Result<Vec<RayTree>, String> {
        // (global tree index of roots[0]: trees are numbered in the order they are asked for)
        let base = self.calls.fetch_add(roots.len(), Ordering::Relaxed);
        if roots.is_empty() {
            return Ok(Vec::new());
        }
        for r in roots {
            if r.p.f_ref != self.f_ref {
                return Err("trees of another reference frequency".into());
            }
            if r.p.max_refl > 16 {
                return Err("more than 16 reflections".into());
            }
        }
        let launches: Vec<Vec<f64>> = roots.iter().map(|r| launch_angles(geo, r.root, r.src, &r.p)).collect();
        // batches: trees together while their estimated records fit
        let cap_max = (self.ctx.max_binding / REC_BYTES).min(MAX_RECS);
        let mut batches: Vec<Vec<usize>> = Vec::new();
        let mut cur: Vec<usize> = Vec::new();
        let mut sum = 0u64;
        for (i, r) in roots.iter().enumerate() {
            let lv = (r.p.max_refl + r.p.max_trans + 1) as u64;
            let e = (launches[i].len() as u64 * lv * 3).min(r.p.max_records as u64);
            if !cur.is_empty() && sum + e > cap_max {
                batches.push(std::mem::take(&mut cur));
                sum = 0;
            }
            cur.push(i);
            sum += e;
        }
        batches.push(cur);
        let mut outs: Vec<Option<TreeOut>> = (0..roots.len()).map(|_| None).collect();
        for b in &batches {
            self.trees_rec(geo, roots, b, &launches, &mut outs, base)?;
        }
        Ok(roots
            .iter()
            .zip(outs)
            .map(|(r, o)| {
                let o = o.expect("every tree traced");
                let mut s = o.seqs;
                s.sort_by(|a, b| (a.len(), a).cmp(&(b.len(), b)));
                s.dedup();
                let mut seqs = vec![Vec::new()];
                seqs.extend(s);
                let seq_hash = seqs.iter().map(|q| q.iter().fold(HASH_SEED, |h, &p| hash_push(h, EV_R, p))).collect();
                RayTree { root: r.root, src: r.src, recs: Vec::new(), levels: Vec::new(), seqs, seq_hash, collisions: o.collisions, truncated: o.truncated, f_ref: r.p.f_ref, incident: Vec::new(), n_records: o.records }
            })
            .collect())
    }

    fn legs(&self, geo: &Geometry, legs: &[Leg]) -> Result<Vec<LegOut>, String> {
        if legs.len() < MIN_GPU_LEGS {
            return Ok(legs.iter().map(|l| cpu_leg(geo, l)).collect());
        }
        let mut out = Vec::with_capacity(legs.len());
        // (P7) chunks of about `budget::SUBMIT_NS` of GPU time each (measured per leg; a software
        // adapter runs on the CPU cores: no point in splitting)
        let per = self.ctx.units_per_submit("legs", 65536.0).map_or(LEG_CHUNK, |u| (u as usize).clamp(if SPLIT_TEST_MIN { 1 } else { 4096 }, LEG_CHUNK));
        for ch in legs.chunks(per) {
            out.extend(self.legs_chunk(geo, ch, false)?);
        }
        Ok(out)
    }
}

impl GpuEngine<'_> {
    /// One chunk of legs: GPU candidates, exact CPU test on them. `sentinel`: pre-fill the
    /// output so a kernel that did not run is detected (self-test).
    pub(crate) fn legs_chunk(&self, geo: &Geometry, legs: &[Leg], sentinel: bool) -> Result<Vec<LegOut>, String> {
        let ctx = self.ctx;
        let pipes = ctx.pipes(self.var)?;
        let n = legs.len();
        let mut lin: Vec<u32> = Vec::with_capacity(4 + 8 * n);
        lin.extend_from_slice(&[n as u32, 0, 0, 0]);
        let mut sk: Vec<u32> = Vec::new();
        for l in legs {
            let (a, b) = (self.rel(l.a), self.rel(l.b));
            lin.extend_from_slice(&[fb(a[0]), fb(a[1]), fb(b[0]), fb(b[1]), sk.len() as u32, (l.sa.len() + l.sb.len()) as u32, 0, 0]);
            sk.extend_from_slice(l.sa);
            sk.extend_from_slice(l.sb);
        }
        lin[1] = lin.len() as u32;
        lin.extend_from_slice(&sk);
        let dev = &ctx.device;
        let cfg_b = ctx.buffer_init("rf cfg", as_bytes(&[self.base]), wgpu::BufferUsages::UNIFORM);
        let lin_b = ctx.buffer_init("rf legs in", as_bytes(&lin), wgpu::BufferUsages::STORAGE);
        let lout = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf legs out"), size: (n * LEG_W * 4) as u64, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        if sentinel {
            ctx.queue.write_buffer(&lout, 0, &vec![0xffu8; n * LEG_W * 4]);
        }
        let mut e = vec![
            wgpu::BindGroupEntry { binding: 0, resource: cfg_b.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: self.geo_static.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 2, resource: lin_b.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 3, resource: lout.as_entire_binding() },
        ];
        if let Some(t) = &self.tlas {
            e.push(wgpu::BindGroupEntry { binding: 15, resource: t.as_binding() });
        }
        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("rf legs bg"), layout: &pipes.legs_bgl, entries: &e });
        let ts = ctx.ts(1);
        let mut enc = dev.create_command_encoder(&Default::default());
        {
            let mut p = cpass(&mut enc, Some(&ts), "legs", n as f64);
            p.set_pipeline(&pipes.k_legs);
            p.set_bind_group(0, &bg, &[]);
            p.dispatch_workgroups((n as u32).div_ceil(64), 1, 1);
        }
        ts.resolve(&mut enc);
        ctx.submit("engine", enc.finish());
        let r = words(&ctx.read(&lout, 0, (n * LEG_W * 4) as u64)?);
        ctx.collect(&ts);
        let mut out = Vec::with_capacity(n);
        for (l, o) in legs.iter().zip(r.chunks_exact(LEG_W)) {
            // very short legs: the CPU's own test (its epsilon is below f32 resolution)
            if (l.b - l.a).len() <= 1e3 * geo.eps {
                out.push(cpu_leg(geo, l));
                continue;
            }
            match o[0] {
                0 => {
                    let mut ids: Vec<u32> = o[2..2 + (o[1] as usize).min(16)].to_vec();
                    ids.sort_unstable();
                    let mut v = Vec::new();
                    out.push(if geo.leg_crossings_in(l.a, l.b, l.sa, l.sb, ids, &mut v) { LegOut::Cross(v.into_iter().map(|c| c.0).collect()) } else { LegOut::Blocked });
                }
                1 => out.push(LegOut::Blocked),
                2 => out.push(cpu_leg(geo, l)),
                s => return Err(format!("leg kernel did not run (status {s:#x})")),
            }
        }
        Ok(out)
    }
}
