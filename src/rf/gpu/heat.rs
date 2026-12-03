//! The heatmap raster on the GPU (P5, design C5): the ray-tree records the tracing engine kept
//! on the device (`GpuEngine::keep_records`) are drawn as beam quads by the rasteriser into an
//! RGBA32F target with additive blending (FLOAT32_BLENDABLE, requested as an optional feature;
//! without it the same sums in fixed point with integer atomics in the fragment shader — a
//! 16-bit float target was tried and lost 0.6 dB (median) in the office scene's sums of ~500
//! beams), one pass per TX; the fragment shader (`heat.wgsl`) evaluates each beam's exact field
//! from its virtual source. The results are read back (16 / 12 bytes per cell) and combined /
//! coloured on the CPU (`heatmap::make_image`: cheap, and a change of view or TX power needs no
//! GPU work). A beam's own edges (shadow boundaries) are tested exactly per cell (the
//! rasteriser snaps vertices to ~1/256 of a cell); shared edges keep the fill rule.
//!
//! (v0.8.113) A vertex fan's cells take its UTD sum from a (φ, s) table (`rf::fantab`: the
//! layout made here on the CPU, the values by a compute pass, `fantab.wgsl`, before the draws)
//! instead of evaluating every incident field's wedge coefficient per cell.

use super::ctx::{scoped, Ctx, COMMON};
use super::engine::{as_bytes, GpuEngine, Kept};
use crate::rf::heatmap::{HmGrid, Raster};
use crate::rf::physics::{utd_f_table_values, wavenumber, LossyWedge, WedgeKind, C0};
use crate::rf::scene::Geometry;
use crate::rf::trace_cpu::{RayTree, Root};
use eframe::wgpu;

const HEAT: &str = include_str!("heat.wgsl");
const HEAT_FN: &str = include_str!("heat_fn.wgsl");
const FANTAB: &str = include_str!("fantab.wgsl");
const FLAGS: &str = include_str!("heat_flags.wgsl");
/// Fixed-point scale of the atomics fallback (`heat.wgsl` FIX): raw beam fields are ≤ ~3 per
/// beam (½H0 at the 0.05 λ clamp × a high-gain pattern), sums per cell ≤ 2^31 / 2^24 = 128;
/// resolution 6e-8 (−144 dB of a unit field).
pub const FIX_SCALE: f64 = 16_777_216.0;
/// UTD shadow-boundary limit in f32 (|ε| below it: KP's boundary form; `physics` uses 1e-9 in f64).
const EPS_LIM: f32 = 2e-4;

/// The heatmap pipelines: RGBA32F blending (when the device has FLOAT32_BLENDABLE) and the
/// fixed-point atomics (when it has fragment-stage storage writes).
pub struct HeatPipe {
    pub bgl: wgpu::BindGroupLayout,
    pub p32: Option<wgpu::RenderPipeline>,
    pub pfix: Option<wgpu::RenderPipeline>,
    /// which records have a quad on their left (`heat_flags.wgsl`)
    pub fbgl: wgpu::BindGroupLayout,
    pub k_flags: wgpu::ComputePipeline,
    /// (v0.8.113) the fans' tables (`fantab.wgsl`)
    pub tbgl: wgpu::BindGroupLayout,
    pub k_fantab: wgpu::ComputePipeline,
}

fn entry(binding: u32, ty: wgpu::BindingType) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT, ty, count: None }
}
fn storage_ro() -> wgpu::BindingType {
    wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: true }, has_dynamic_offset: false, min_binding_size: None }
}
fn uniform() -> wgpu::BindingType {
    wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None }
}

/// Build the pipelines (inside error scopes, at device creation).
pub fn build(dev: &wgpu::Device, blend32: bool, frag_atomics: bool) -> Result<HeatPipe, String> {
    scoped(dev, || {
        let acc = wgpu::BindGroupLayoutEntry { binding: 6, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: false }, has_dynamic_offset: false, min_binding_size: None }, count: None };
        let ftab = wgpu::BindGroupLayoutEntry { binding: 7, visibility: wgpu::ShaderStages::FRAGMENT, ty: storage_ro(), count: None };
        let bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf heat"), entries: &[entry(0, uniform()), entry(1, storage_ro()), entry(2, storage_ro()), entry(3, uniform()), entry(4, storage_ro()), entry(5, storage_ro()), acc, ftab] });
        let cs = |binding: u32, ty: wgpu::BindingType| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::COMPUTE, ty, count: None };
        let rw = wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: false }, has_dynamic_offset: false, min_binding_size: None };
        let tbgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf heat fan tables"), entries: &[cs(0, uniform()), cs(1, storage_ro()), cs(3, uniform()), cs(4, storage_ro()), cs(7, rw)] });
        let tpl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&tbgl)], immediate_size: 0 });
        let tm = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("rf heat fan tables"), source: wgpu::ShaderSource::Wgsl(format!("{COMMON}\n{HEAT_FN}\n{FANTAB}").into()) });
        let k_fantab = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some("k_fantab"), layout: Some(&tpl), module: &tm, entry_point: Some("k_fantab"), compilation_options: Default::default(), cache: None });
        let fbgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf heat flags"), entries: &[cs(0, storage_ro()), cs(1, wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: false }, has_dynamic_offset: false, min_binding_size: None }), cs(2, uniform())] });
        let fpl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&fbgl)], immediate_size: 0 });
        let fm = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("rf heat flags"), source: wgpu::ShaderSource::Wgsl(FLAGS.into()) });
        let k_flags = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some("k_flags"), layout: Some(&fpl), module: &fm, entry_point: Some("k_flags"), compilation_options: Default::default(), cache: None });
        let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&bgl)], immediate_size: 0 });
        let m = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("rf heat"), source: wgpu::ShaderSource::Wgsl(format!("{COMMON}\n{HEAT_FN}\n{HEAT}").into()) });
        let add = wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add };
        let mk = |format: wgpu::TextureFormat, fs: &str, blend: bool| {
            dev.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("rf heat"),
                layout: Some(&pl),
                vertex: wgpu::VertexState { module: &m, entry_point: Some("vs"), compilation_options: Default::default(), buffers: &[] },
                primitive: wgpu::PrimitiveState { topology: wgpu::PrimitiveTopology::TriangleList, cull_mode: None, ..Default::default() },
                depth_stencil: None,
                multisample: Default::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &m,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState { format, blend: blend.then_some(wgpu::BlendState { color: add, alpha: add }), write_mask: if blend { wgpu::ColorWrites::ALL } else { wgpu::ColorWrites::empty() } })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        HeatPipe { p32: blend32.then(|| mk(wgpu::TextureFormat::Rgba32Float, "fs", true)), pfix: frag_atomics.then(|| mk(wgpu::TextureFormat::R8Unorm, "fs_fix", false)), bgl, fbgl, k_flags, tbgl, k_fantab }
    })
}

/// The GPU raster's result.
pub struct HeatOut {
    pub raster: Raster,
    /// summed in fixed point (no FLOAT32_BLENDABLE)
    pub fixed: bool,
}

/// Draw every kept batch's beams, one pass per TX (`n_tx`), on `grid`. `trees`: the trace's
/// trees (TX trees first, then the vertex fans with their incident fields), `kept`: their
/// records on the device. `force_fixed`: the fixed-point path even with FLOAT32_BLENDABLE (tests).
#[allow(clippy::too_many_arguments)]
pub fn render(ctx: &Ctx, eng: &GpuEngine, geo: &Geometry, trees: &[RayTree], kept: &[Kept], grid: &HmGrid, n_tx: usize, h: LossyWedge) -> Result<HeatOut, String> {
    render_with(ctx, eng, geo, trees, kept, grid, n_tx, h, false)
}

#[allow(clippy::too_many_arguments)]
pub fn render_with(ctx: &Ctx, eng: &GpuEngine, geo: &Geometry, trees: &[RayTree], kept: &[Kept], grid: &HmGrid, n_tx: usize, h: LossyWedge, force_fixed: bool) -> Result<HeatOut, String> {
    let hp = ctx.heat.as_ref().ok_or("heat: pipeline missing")?;
    let (pipe, fixed) = match (&hp.p32, &hp.pfix, force_fixed) {
        (Some(p), _, false) => (p, false),
        (_, Some(p), _) => (p, true),
        _ => return Err("heat: neither float32 blending nor fragment-stage atomics on this device".into()),
    };
    if grid.w > 8192 || grid.h > 8192 || n_tx > 32 {
        return Err("heat: grid or TX count too large".into());
    }
    let dev = &ctx.device;
    let f = eng.f_ref();
    let k = wavenumber(f);
    let org = eng.origin();
    // ---- words: the F(X) table, the fans, the batches' tree tables
    let fb = |x: f32| x.to_bits();
    let mut hx: Vec<u32> = Vec::with_capacity(1024);
    for v in utd_f_table_values() {
        hx.extend_from_slice(&[fb(v.re as f32), fb(v.im as f32)]);
    }
    let mut fan_off = vec![u32::MAX; trees.len()];
    let mut fan_mask = vec![0u32; trees.len()];
    for (g, t) in trees.iter().enumerate() {
        let Root::Vertex { v } = t.root else { continue };
        let vx = &geo.verts[v as usize];
        let incs: Vec<_> = t.incident.iter().filter(|i| (i.tx as usize) < n_tx).collect();
        if incs.is_empty() {
            continue;
        }
        let s0 = eng.surface_index(&vx.wedge.face0).ok_or("heat: wedge face without a surface table")?;
        let sn = eng.surface_index(&vx.wedge.facen).ok_or("heat: wedge face without a surface table")?;
        let kind = match vx.wedge.kind {
            WedgeKind::Block => 0u32,
            WedgeKind::WallEnd => 1,
            WedgeKind::Junction => 2,
            WedgeKind::Rim => 3,
        };
        let o = hx.len() as u32;
        let inc_off = o + 12;
        hx.extend_from_slice(&[fb((vx.p.x - org.x) as f32), fb((vx.p.y - org.y) as f32), fb(vx.theta0 as f32), fb(vx.wedge.n as f32), kind, s0, sn, incs.len() as u32, inc_off, 0, 0, 0]);
        for i in &incs {
            // (P7) word 5: a grazing incidence's slope term (0 none, 1 / 2: exterior + / −), (v0.8.113)
            // 3 a transmission boundary (`Incident::tb`)
            hx.extend_from_slice(&[fb(i.e.re as f32), fb(i.e.im as f32), fb(i.phi_p as f32), fb(i.s_in as f32), i.tx, if i.tb { 3 } else { match i.slope { 0 => 0, s if s > 0 => 1, _ => 2 } }]);
            fan_mask[g] |= 1 << i.tx;
        }
        fan_off[g] = o;
    }
    // (P5b) lit facets: endpoints, normal, surface table, incident fields (virtual source,
    // coefficient product, TX)
    let mut fac_off = vec![u32::MAX; trees.len()];
    for (g, t) in trees.iter().enumerate() {
        let Root::Facet { prim } = t.root else { continue };
        let pr = &geo.prims[prim as usize];
        let incs: Vec<_> = t.incident.iter().filter(|i| (i.tx as usize) < n_tx).collect();
        if incs.is_empty() {
            continue;
        }
        let si = eng.surface_index(&pr.surf).ok_or("heat: facet without a surface table")?;
        let o = hx.len() as u32;
        let inc_off = o + 12;
        let rel = |p: crate::rf::V2| [fb((p.x - org.x) as f32), fb((p.y - org.y) as f32)];
        let (a, b) = (rel(pr.a), rel(pr.b));
        hx.extend_from_slice(&[a[0], a[1], b[0], b[1], fb(pr.nrm.x as f32), fb(pr.nrm.y as f32), si, incs.len() as u32, inc_off, 0, 0, 0]);
        for i in &incs {
            let x = rel(i.xin);
            hx.extend_from_slice(&[x[0], x[1], fb(i.e.re as f32), fb(i.e.im as f32), i.tx, 0]);
            fan_mask[g] |= 1 << i.tx;
        }
        fac_off[g] = o;
    }
    // (v0.8.113) the fans' tables: per fan and TX its layout (`fantab::Layout`, the CPU's) and
    // header, its word 9 the headers per TX; the values come from the GPU (`fantab.wgsl`)
    let s_lo = crate::rf::heatmap::fan_s_lo(grid, k);
    let mut tab_list: Vec<u32> = Vec::new();
    let (mut inv_total, mut val_total) = (0u64, 0u64);
    for (g, t) in trees.iter().enumerate() {
        let Root::Vertex { v } = t.root else { continue };
        if fan_off[g] == u32::MAX {
            continue;
        }
        let n = geo.verts[v as usize].wedge.n;
        let tabs = hx.len() as u32;
        hx.extend(std::iter::repeat_n(u32::MAX, 32));
        hx[fan_off[g] as usize + 9] = tabs;
        for tx in 0..n_tx as u32 {
            let incs: Vec<&crate::rf::trace_cpu::Incident> = t.incident.iter().filter(|i| i.tx == tx).collect();
            if incs.is_empty() {
                continue;
            }
            let lay = crate::rf::fantab::Layout::new(n, k, &incs, s_lo);
            let (nn, ns, nb) = (lay.phi.len() as u32, lay.ns as u32, lay.bucket.len() as u32);
            let th = hx.len() as u32;
            let (node_off, bucket_off) = (th + 16, th + 16 + nn);
            let two_off = bucket_off + nb;
            hx.extend_from_slice(&[nn, ns, node_off, bucket_off, nb, two_off, val_total as u32, fan_off[g], tx, fb(lay.bscale as f32), fb(lay.s_ref as f32), fb(lay.u0 as f32), fb(lay.du as f32), 0, 0, 0]);
            hx.extend(lay.phi.iter().map(|&p| fb(p as f32)));
            hx.extend_from_slice(&lay.bucket);
            hx.extend(lay.two.iter().map(|&t| t as u32));
            hx[(tabs + tx) as usize] = th;
            tab_list.extend_from_slice(&[inv_total as u32, th]);
            inv_total += nn as u64 * ns as u64;
            val_total += 2 * nn as u64 * ns as u64;
        }
    }
    if val_total * 8 > ctx.max_binding || inv_total > u32::MAX as u64 / 2 {
        return Err(format!("heat: the fans' tables ({:.0} MB) exceed the device's binding size", val_total as f64 * 8e-6));
    }
    let tabs_off = hx.len() as u32;
    hx.extend_from_slice(&tab_list);
    let mut ttab = Vec::with_capacity(kept.len());
    for kb in kept {
        ttab.push(hx.len() as u32);
        for &g in &kb.trees {
            let g = g as usize;
            let w = match trees.get(g).map(|t| t.root) {
                Some(Root::Tx { .. }) if trees[g].src < n_tx as u32 => [0, trees[g].src, 0, 0],
                Some(Root::Vertex { .. }) if fan_off[g] != u32::MAX => [1, fan_off[g], fan_mask[g], 0],
                Some(Root::Facet { .. }) if fac_off[g] != u32::MAX => [3, fac_off[g], fan_mask[g], 0],
                _ => [2, 0, 0, 0],
            };
            hx.extend_from_slice(&w);
        }
    }
    let hx_b = ctx.buffer_init("rf heat hx", as_bytes(&hx), wgpu::BufferUsages::STORAGE);
    let cfg_b = ctx.buffer_init("rf heat cfg", as_bytes(&[eng.base_cfg()]), wgpu::BufferUsages::UNIFORM);
    let ftab = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf heat fan tables"), size: val_total.max(1) * 8, usage: wgpu::BufferUsages::STORAGE, mapped_at_creation: false });
    // ---- target and readback (rows padded to 256 bytes); the fixed-point sums
    let (fmt, bpp) = if fixed { (wgpu::TextureFormat::R8Unorm, 1u32) } else { (wgpu::TextureFormat::Rgba32Float, 16) };
    let (w, hh) = (grid.w as u32, grid.h as u32);
    let bpr = (w * bpp).next_multiple_of(256);
    let acc_n = if fixed { 3 * grid.len() as u64 * n_tx.max(1) as u64 } else { 4 };
    let acc = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf heat acc"), size: acc_n * 4, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
    let tex = dev.create_texture(&wgpu::TextureDescriptor { label: Some("rf heat"), size: wgpu::Extent3d { width: w, height: hh, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1, dimension: wgpu::TextureDimension::D2, format: fmt, usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC, view_formats: &[] });
    let view = tex.create_view(&Default::default());
    let per_tx = bpr as u64 * hh as u64;
    let rb = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf heat readback"), size: per_tx * n_tx.max(1) as u64, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
    // per batch: which records have a quad on their left
    let flags: Vec<wgpu::Buffer> = kept
        .iter()
        .map(|kb| {
            let fbuf = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf heat qflag"), size: (kb.n.max(1) as u64) * 4, usage: wgpu::BufferUsages::STORAGE, mapped_at_creation: false });
            let ub = ctx.buffer_init("rf heat fu", as_bytes(&[kb.n, 0, 0, 0]), wgpu::BufferUsages::UNIFORM);
            let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("rf heat flags bg"),
                layout: &hp.fbgl,
                entries: &[wgpu::BindGroupEntry { binding: 0, resource: kb.recs.as_entire_binding() }, wgpu::BindGroupEntry { binding: 1, resource: fbuf.as_entire_binding() }, wgpu::BindGroupEntry { binding: 2, resource: ub.as_entire_binding() }],
            });
            let mut enc = dev.create_command_encoder(&Default::default());
            {
                let mut p = enc.begin_compute_pass(&Default::default());
                p.set_pipeline(&hp.k_flags);
                p.set_bind_group(0, &bg, &[]);
                p.dispatch_workgroups(kb.n.div_ceil(64).max(1), 1, 1);
            }
            ctx.submit("heat", enc.finish());
            fbuf
        })
        .collect();
    let scale = 1.0f32;
    let lambda = C0 / f;
    let (gx0, gy1) = ((grid.x0 - org.x) as f32, (grid.y1 - org.y) as f32);
    // (P7, design D6.5) each TX's draws in parts of about 2 ms of GPU time (measured per record,
    // first guess 2^16 records), each its own pass and submission, so the UI's frames on the same
    // GPU are not held up; a software adapter (the CPU cores) draws in one part
    let per = ctx.units_per_submit("heatmap raster", 65536.0).map_or(u32::MAX, |u| (u as u32).max(if super::ctx::SPLIT_FOR_TEST.load(std::sync::atomic::Ordering::Relaxed) > 0 { 1 } else { 1024 }));
    let n_parts: u32 = kept.iter().map(|k| k.n.div_ceil(per).max(1)).sum::<u32>() * n_tx as u32;
    // (v0.8.113) the fans' tables, one invocation per node and level (both sides), before the
    // draws that read them; in parts of about 2 ms too (measured per invocation, first guess
    // 2^16), each its own pass and submission
    let per_t = ctx.units_per_submit("heatmap fan tables", 65536.0).map_or(u64::MAX, |u| (u as u64).max(if super::ctx::SPLIT_FOR_TEST.load(std::sync::atomic::Ordering::Relaxed) > 0 { 1 } else { 1024 }));
    let t_parts = if inv_total > 0 { inv_total.div_ceil(per_t) } else { 0 };
    let ts = ctx.ts((n_parts as u64 + t_parts).min(2048) as u32);
    let mut i0 = 0u64;
    while i0 < inv_total {
        let cnt = per_t.min(inv_total - i0);
        let u: [u32; 16] = [0, 0, 0, 0, 0, fb(k as f32), fb((f / C0) as f32), fb((0.05 * C0 / f) as f32), 0, (h == LossyWedge::Reciprocal) as u32, tabs_off, (tab_list.len() / 2) as u32, fb(1.0), fb(EPS_LIM), i0 as u32, (i0 + cnt) as u32];
        let ub = ctx.buffer_init("rf heat fan tables u", as_bytes(&u), wgpu::BufferUsages::UNIFORM);
        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rf heat fan tables bg"),
            layout: &hp.tbgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: cfg_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: eng.geo_static().as_entire_binding() },
                wgpu::BindGroupEntry { binding: 3, resource: ub.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 4, resource: hx_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 7, resource: ftab.as_entire_binding() },
            ],
        });
        let wg = cnt.div_ceil(64) as u32;
        let (x, y) = if wg <= 65535 { (wg, 1) } else { (65535, wg.div_ceil(65535)) };
        let mut enc = dev.create_command_encoder(&Default::default());
        {
            let mut p = super::ctx::cpass(&mut enc, Some(&ts), "heatmap fan tables", cnt as f64);
            p.set_pipeline(&hp.k_fantab);
            p.set_bind_group(0, &bg, &[]);
            p.dispatch_workgroups(x, y, 1);
        }
        ctx.submit("heat", enc.finish());
        i0 += cnt;
    }
    for src in 0..n_tx {
        // the parts (batch, first record, records), and their uniforms / bind groups
        let mut parts: Vec<(wgpu::BindGroup, u32)> = Vec::new();
        for ((kb, &tt), fbuf) in kept.iter().zip(&ttab).zip(&flags) {
            let mut r0 = 0u32;
            while r0 < kb.n {
                let cnt = per.min(kb.n - r0);
                let u: [u32; 16] = [fb(gx0), fb(gy1), fb(grid.cell as f32), fb(grid.w as f32), fb(grid.h as f32), fb(k as f32), fb((1.0 / lambda) as f32), fb((0.05 * lambda) as f32), src as u32, (h == LossyWedge::Reciprocal) as u32, tt, kb.n, fb(scale), fb(EPS_LIM), r0, 0];
                let ub = ctx.buffer_init("rf heat u", as_bytes(&u), wgpu::BufferUsages::UNIFORM);
                let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("rf heat bg"),
                    layout: &hp.bgl,
                    entries: &[
                        wgpu::BindGroupEntry { binding: 0, resource: cfg_b.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 1, resource: eng.geo_static().as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 2, resource: kb.recs.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 3, resource: ub.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 4, resource: hx_b.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 5, resource: fbuf.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 6, resource: acc.as_entire_binding() },
                        wgpu::BindGroupEntry { binding: 7, resource: ftab.as_entire_binding() },
                    ],
                });
                parts.push((bg, cnt));
                r0 += cnt;
            }
        }
        // (no records at all: one empty pass still clears the target before it is read)
        let np = parts.len().max(1);
        for pi in 0..np {
            let mut enc = dev.create_command_encoder(&Default::default());
            {
                let load = if pi == 0 { wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT) } else { wgpu::LoadOp::Load };
                let units = parts.get(pi).map_or(0.0, |p| p.1 as f64);
                let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rf heat"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &view, depth_slice: None, resolve_target: None, ops: wgpu::Operations { load, store: wgpu::StoreOp::Store } })],
                    depth_stencil_attachment: None,
                    timestamp_writes: ts.rw("heatmap raster", units),
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                if let Some((bg, n)) = parts.get(pi) {
                    rp.set_pipeline(pipe);
                    rp.set_bind_group(0, bg, &[]);
                    rp.draw(0..6, 0..*n);
                }
            }
            if pi + 1 == np {
                if !fixed {
                    enc.copy_texture_to_buffer(
                        wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
                        wgpu::TexelCopyBufferInfo { buffer: &rb, layout: wgpu::TexelCopyBufferLayout { offset: per_tx * src as u64, bytes_per_row: Some(bpr), rows_per_image: Some(hh) } },
                        wgpu::Extent3d { width: w, height: hh, depth_or_array_layers: 1 },
                    );
                }
                if src + 1 == n_tx {
                    ts.resolve(&mut enc);
                }
            }
            ctx.submit("heat", enc.finish());
        }
    }
    let n = grid.len();
    let mut out = Raster { e: vec![vec![[0.0f32; 2]; n]; n_tx], cover: vec![vec![0u16; n]; n_tx], quads: kept.iter().map(|k| k.n as usize).sum(), frags: 0, work: 0.0, work_fixed: 0.0 };
    if n_tx == 0 {
        return Ok(HeatOut { raster: out, fixed });
    }
    if fixed {
        let bytes = ctx.read(&acc, 0, acc_n * 4).map_err(|e| format!("heat: {e}"))?;
        ctx.check().map_err(|e| format!("heat: {e}"))?;
        ctx.collect(&ts);
        let iv = |q: usize| i32::from_le_bytes([bytes[4 * q], bytes[4 * q + 1], bytes[4 * q + 2], bytes[4 * q + 3]]);
        for src in 0..n_tx {
            for c in 0..n {
                let o = 3 * (src * n + c);
                out.e[src][c] = [(iv(o) as f64 / FIX_SCALE) as f32, (iv(o + 1) as f64 / FIX_SCALE) as f32];
                out.cover[src][c] = iv(o + 2).clamp(0, 65535) as u16;
                out.frags += out.cover[src][c] as u64;
            }
        }
        return Ok(HeatOut { raster: out, fixed });
    }
    let bytes = ctx.read(&rb, 0, per_tx * n_tx as u64).map_err(|e| format!("heat: {e}"))?;
    ctx.check().map_err(|e| format!("heat: {e}"))?;
    ctx.collect(&ts);
    for src in 0..n_tx {
        for j in 0..grid.h {
            let row = per_tx as usize * src + j * bpr as usize;
            for i in 0..grid.w {
                let o = row + i * bpp as usize;
                let g = |q: usize| f32::from_le_bytes([bytes[o + 4 * q], bytes[o + 4 * q + 1], bytes[o + 4 * q + 2], bytes[o + 4 * q + 3]]);
                let c = j * grid.w + i;
                out.e[src][c] = [g(0), g(1)];
                out.cover[src][c] = g(2).round().clamp(0.0, 65535.0) as u16;
                out.frags += out.cover[src][c] as u64;
            }
        }
    }
    Ok(HeatOut { raster: out, fixed })
}

/// First-use self-test of the heatmap pipeline on this device and variant (a pipeline that
/// silently does not run, as naga's ray-query bug did in P4, would otherwise draw nothing): a
/// wall with a free end in front of one TX (direct, reflected, transmitted and diffracted
/// beams), 1024 rays, 64 × 48 cells, against the CPU raster of the CPU reference's trace — 95 %
/// of the lit cells within 0.1 dB.
pub fn selftest(ctx: &Ctx, var: super::ctx::Variant) -> Result<(), String> {
    use crate::rf::physics::Material;
    use crate::rf::scene::{Scene, Wall};
    use crate::rf::trace_cpu::{trace_with, CpuEngine, TraceParams, TxSpec};
    use crate::rf::{C64, V2};
    let geo = Geometry::build(&Scene { walls: vec![Wall { a: V2::new(10.0, -30.0), b: V2::new(10.0, 5.0), mat: Material::Concrete, t: 0.2 }], ..Scene::default() });
    let p = TraceParams { rays_log2: 10, max_refl: 2, max_trans: 2, diff_order: 1, diff_rays_log2: 9, f_ref: 80e6, ..TraceParams::default() };
    let iso = |_: f64| C64::new(1.0, 0.0);
    let txs = [TxSpec { pos: V2::new(0.0, 0.0), pat: &iso }];
    let grid = HmGrid { x0: -5.0, y1: 18.0, cell: 40.0 / 64.0, w: 64, h: 48 };
    let eng = GpuEngine::new(ctx, var, &geo, p.f_ref)?.keep_records();
    let og = trace_with(&eng, &geo, &txs, &[], &p)?;
    let g = render(ctx, &eng, &geo, &og.trees, &eng.take_kept(), &grid, 1, LossyWedge::Reciprocal)?;
    let oc = trace_with(&CpuEngine, &geo, &txs, &[], &p)?;
    let c = crate::rf::heatmap::raster_cpu(&geo, &oc.trees, 1, &grid, LossyWedge::Reciprocal);
    let db = |v: [f32; 2]| 10.0 * ((v[0] as f64).powi(2) + (v[1] as f64).powi(2)).max(1e-30).log10();
    let (mut lit, mut ok) = (0usize, 0usize);
    for (a, b) in g.raster.e[0].iter().zip(&c.e[0]) {
        if db(*b) > -200.0 {
            lit += 1;
            ok += ((db(*a) - db(*b)).abs() < 0.1) as usize;
        }
    }
    if lit < grid.len() / 2 || ok * 100 < lit * 95 {
        return Err(format!("heat: self-test: {ok} of {lit} cells within 0.1 dB of the CPU"));
    }
    Ok(())
}

