//! The tube camera's frame on the GPU (DECISIONS 300). Each CRTX tube frame,
//! after the renderer has drawn it (the virtual camera's picture with it):
//!
//! 1. the optics (`tube_optics.comp`, ray queries against the tube's
//!    surfaces): for each of the three tubes, rays from the lens's exit pupil
//!    through the faceplate to the layer and on, the flare they leave where
//!    they land; a share of the GPU's measured rays (at most half), set by
//!    the source;
//! 2. their sums (`tube_resolve.comp`): the share of the light the layer
//!    takes at once and in all;
//! 3. the target (`tube_target.comp`): every element of the three layers
//!    over the frame's slice of the camera's clock (it runs with the time
//!    the CRT draws), exposed and read by the beam line after line, the charge
//!    landed summed per sample of the field's lines;
//! 4. each field the slice finishes copied back for the CPU (`take`);
//! 5. with the debug view on, its lines drawn into the CRTX picture
//!    (`tube_overlay.comp`): the tube's parts and the electrons' paths as
//!    the model has them, the camera's lines, the rays the optics recorded.

use super::optics::{self, Seg};
use super::prep::Prepared;
use super::spec::{Photo, Spec};
use super::target::READ;
use super::trace::{self, ACCEPT, ACCEPT_HI, ACCEPT_LO, EDGE, NODE_FLOATS, NU, NV, PROFILE};
use super::{Debug, Request, Scanned, LENS_T};
use ash::vk;
use bytemuck::{bytes_of, cast_slice, Pod, Zeroable};
use crt_gpu::{Accel, Buf, Camera, Gpu};
use glam::Vec3;
use std::sync::Arc;
use std::time::Instant;

/// Optics cells across and down the scanned area (each tube).
pub const CELLS: (u32, u32) = (128, 96);
/// Rays the debug view records, and points of each (the shaders' too).
const REC_RAYS: u32 = 24;
const REC_VERTS: u32 = 16;
/// The signal's fixed point: units a coulomb; the flare's: units a ray's
/// light (the shaders' FLARE_ONE).
const Q_UNITS: f64 = 1e21;
#[cfg(test)]
const FLARE_ONE: f64 = 4096.0;
/// Rays a cell, least and most.
const RAYS_MIN: u32 = 8;
const RAYS_MAX: u32 = 4096;

/// The shaders' `Cam` block (std140: vec4s), tube_common.glsl.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Default)]
struct Uniforms {
    scan: [f32; 4],
    geo: [f32; 4],
    geo2: [f32; 4],
    grid: [f32; 4],
    grid0: [f32; 4],
    cells: [f32; 4],
    band: [[f32; 4]; 3],
    photo: [f32; 4],
    photo_k: [f32; 4],
    dark: [f32; 4],
    misc: [f32; 4],
    traps: [[f32; 4]; 3],
    beam: [f32; 4],
    tline: [f32; 4],
    tline2: [f32; 4],
    rowpar: [f32; 4],
    fld: [[f32; 4]; 3],
    lens: [f32; 4],
    view_pos: [f32; 4],
    view_right: [f32; 4],
    view_up: [f32; 4],
    view_fwd: [f32; 4],
    tube_pos: [f32; 4],
    tube_fwd: [f32; 4],
    tube_right: [f32; 4],
    tube_up: [f32; 4],
    ids: [u32; 4],
    extra: [f32; 4],
}

const PIPE_OPTICS: usize = 0;
const PIPE_RESOLVE: usize = 1;
const PIPE_TARGET: usize = 2;
const PIPE_OVERLAY: usize = 3;

macro_rules! spv {
    ($n:literal) => {
        include_bytes!(concat!("shaders/spv/", $n, ".spv"))
    };
}

/// What the frame's GPU work is for.
pub struct FrameIn<'a> {
    pub req: &'a Request,
    /// The CRT stream's seconds this frame drew (from, to): the camera scans
    /// as long (its clock runs with the time the CRT draws).
    pub slice: (f64, f64),
    /// Tube frames a second, and the rays a second this GPU traces.
    pub fps: f64,
    pub ray_capacity: f64,
    /// The renderer's GPU time last frame (ms): the optics get what the
    /// frame has left; whether the last frame came late (it then halves).
    pub render_ms: f32,
    pub late: bool,
    /// How many fields' light the lens picture holds per field time (`second_light_fields`; 1
    /// since v0.8.119: the picture is light per second, DECISIONS 325).
    pub lens_fields: f32,
    /// The virtual camera as drawn this frame (its lens), the CRTX view's
    /// camera and its picture's size.
    pub vcam: Camera,
    pub view: Camera,
    pub out_size: (u32, u32),
    pub debug: Debug,
}

/// A field's signal on its way back to the CPU.
struct FieldRead {
    buf: Buf,
    event: vk::Event,
    busy: bool,
    n: u64,
    req: Request,
    dark: [f64; 3],
}

/// What a set of buffers was made for.
#[derive(Clone, Copy, PartialEq)]
struct Shape {
    key: super::prep::Key,
    detail: u32,
    rows: u32,
    samples: u32,
}

pub struct TubeCam {
    ds_layout: vk::DescriptorSetLayout,
    layout: vk::PipelineLayout,
    pipes: [vk::Pipeline; 4],
    pool: vk::DescriptorPool,
    set: vk::DescriptorSet,
    uniforms: Buf,
    glob: Buf,
    stats: Buf,
    rec: Buf,
    segs: Buf,
    seg_cap: u64,
    /// Made for a tube and scan (`prepare`).
    shape: Option<Shape>,
    prep: Option<Arc<Prepared>>,
    accels: Vec<Accel>,
    tlas: Option<Accel>,
    nodes: Option<Buf>,
    state: Option<Buf>,
    signal: Option<Buf>,
    flare: Option<Buf>,
    parts: Option<Buf>,
    pub grid: (u32, u32),
    pitch: f64,
    lines: u32,
    samples: u32,
    reads: Vec<FieldRead>,
    /// The lens picture's size (`bind_images`).
    lens_size: (u32, u32),
    /// The camera's clock.
    clock: CamClock,
    frame: u32,
    pub rays_per_cell: u32,
    /// Static lines of the debug view, and what they were made of.
    parts_segs: Vec<Seg>,
    parts_key: Option<(super::prep::Key, bool, bool)>,
    /// Last frame's sums per tube (direct, total, light launched, queries).
    pub sums: [[f32; 4]; 3],
    pub fields: u64,
    /// Only these elements (first column, row, columns, rows), and rays a
    /// cell fixed: for tests.
    pub window: Option<[u32; 4]>,
    pub fixed_rays: Option<u32>,
    /// GPU timing: the pool (four stamps: start, after the optics, after the
    /// target, after the debug view), whether last frame wrote them, ns a
    /// tick; last frame's optics, target and debug view (ms); the optics'
    /// cost a ray slot (ms, smoothed).
    query: vk::QueryPool,
    stamped: bool,
    ts_period: f32,
    pub gpu_ms: [f32; 3],
    /// (v0.8.123) The last frame: camera time scanned (s) and fields the
    /// beams finished (for the hiccup log).
    pub scanned: (f64, u32),
    ms_per_slot: f64,
}

fn barrier(d: &ash::Device, cmd: vk::CommandBuffer) {
    let m = [vk::MemoryBarrier::default().src_access_mask(vk::AccessFlags::MEMORY_WRITE).dst_access_mask(vk::AccessFlags::MEMORY_READ | vk::AccessFlags::MEMORY_WRITE)];
    unsafe { d.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::ALL_COMMANDS, vk::PipelineStageFlags::ALL_COMMANDS, vk::DependencyFlags::empty(), &m, &[], &[]) };
}

impl TubeCam {
    pub fn new(gpu: &Gpu) -> TubeCam {
        unsafe {
            let d = &gpu.device;
            let mut binds = vec![
                (0u32, vk::DescriptorType::UNIFORM_BUFFER),
                (1, vk::DescriptorType::ACCELERATION_STRUCTURE_KHR),
                (2, vk::DescriptorType::STORAGE_IMAGE),
                (3, vk::DescriptorType::STORAGE_IMAGE),
            ];
            binds.extend((4..=12).map(|b| (b, vk::DescriptorType::STORAGE_BUFFER)));
            let lb: Vec<_> = binds.iter().map(|&(b, t)| vk::DescriptorSetLayoutBinding::default().binding(b).descriptor_type(t).descriptor_count(1).stage_flags(vk::ShaderStageFlags::COMPUTE)).collect();
            let ds_layout = d.create_descriptor_set_layout(&vk::DescriptorSetLayoutCreateInfo::default().bindings(&lb), None).unwrap();
            let push = [vk::PushConstantRange::default().stage_flags(vk::ShaderStageFlags::COMPUTE).size(16)];
            let layouts = [ds_layout];
            let layout = d.create_pipeline_layout(&vk::PipelineLayoutCreateInfo::default().set_layouts(&layouts).push_constant_ranges(&push), None).unwrap();
            let codes: [&[u8]; 4] = [spv!("tube_optics"), spv!("tube_resolve"), spv!("tube_target"), spv!("tube_overlay")];
            let pipes: Vec<vk::Pipeline> = codes
                .iter()
                .map(|bytes| {
                    let words = ash::util::read_spv(&mut std::io::Cursor::new(bytes)).unwrap();
                    let m = d.create_shader_module(&vk::ShaderModuleCreateInfo::default().code(&words), None).unwrap();
                    let info = vk::ComputePipelineCreateInfo::default().layout(layout).stage(vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::COMPUTE).module(m).name(c"main"));
                    let p = d.create_compute_pipelines(vk::PipelineCache::null(), &[info], None).map_err(|e| e.1).unwrap()[0];
                    d.destroy_shader_module(m, None);
                    p
                })
                .collect();
            let sizes = [
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::UNIFORM_BUFFER).descriptor_count(1),
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::ACCELERATION_STRUCTURE_KHR).descriptor_count(1),
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::STORAGE_IMAGE).descriptor_count(2),
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::STORAGE_BUFFER).descriptor_count(9),
            ];
            let pool = d.create_descriptor_pool(&vk::DescriptorPoolCreateInfo::default().max_sets(1).pool_sizes(&sizes), None).unwrap();
            let set = d.allocate_descriptor_sets(&vk::DescriptorSetAllocateInfo::default().descriptor_pool(pool).set_layouts(&layouts)).unwrap()[0];
            let storage = vk::BufferUsageFlags::STORAGE_BUFFER;
            let uniforms = Buf::new(gpu, std::mem::size_of::<Uniforms>() as u64, vk::BufferUsageFlags::UNIFORM_BUFFER, true);
            // (D and A start at 1: no optics yet, the light as it comes)
            let glob = Buf::new(gpu, 3 * 16, storage, true);
            glob.write(cast_slice(&[[1.0f32, 1.0, 0.0, 0.0]; 3]));
            let stats = Buf::new(gpu, 16 * 4, storage, false);
            let rec = Buf::with_data(gpu, cast_slice(&vec![[0.0f32, 0.0, 0.0, -1.0]; (REC_RAYS * REC_VERTS) as usize]), storage);
            let seg_cap = 4096u64;
            let segs = Buf::new(gpu, seg_cap * 48, storage, true);
            gpu.one_shot(|cmd| d.cmd_fill_buffer(cmd, stats.buffer, 0, vk::WHOLE_SIZE, 0));
            let query = d.create_query_pool(&vk::QueryPoolCreateInfo::default().query_type(vk::QueryType::TIMESTAMP).query_count(4), None).unwrap();
            let ts_period = gpu.instance.get_physical_device_properties(gpu.physical).limits.timestamp_period;
            let t = TubeCam {
                ds_layout,
                layout,
                pipes: pipes.try_into().unwrap(),
                pool,
                set,
                uniforms,
                glob,
                stats,
                rec,
                segs,
                seg_cap,
                shape: None,
                prep: None,
                accels: Vec::new(),
                tlas: None,
                nodes: None,
                state: None,
                signal: None,
                flare: None,
                parts: None,
                grid: (0, 0),
                pitch: 0.0,
                lines: 0,
                samples: 0,
                reads: Vec::new(),
                lens_size: (1, 1),
                clock: CamClock::default(),
                frame: 0,
                rays_per_cell: 64,
                parts_segs: Vec::new(),
                parts_key: None,
                sums: [[0.0; 4]; 3],
                fields: 0,
                window: None,
                fixed_rays: None,
                query,
                stamped: false,
                ts_period,
                gpu_ms: [0.0; 3],
                scanned: (0.0, 0),
                ms_per_slot: 0.0,
            };
            t.write_buffers(gpu);
            t
        }
    }

    fn write_buffers(&self, gpu: &Gpu) {
        let s = vk::DescriptorType::STORAGE_BUFFER;
        let mut list: Vec<(u32, vk::DescriptorType, vk::Buffer)> = vec![(0, vk::DescriptorType::UNIFORM_BUFFER, self.uniforms.buffer), (9, s, self.glob.buffer), (10, s, self.segs.buffer), (11, s, self.rec.buffer), (12, s, self.stats.buffer)];
        for (b, buf) in [(4u32, &self.nodes), (5, &self.state), (6, &self.signal), (7, &self.flare), (8, &self.parts)] {
            // (a stand-in until `prepare`: the stats buffer, never read through it)
            list.push((b, s, buf.as_ref().map_or(self.stats.buffer, |x| x.buffer)));
        }
        unsafe {
            for (binding, ty, buffer) in list {
                let info = [vk::DescriptorBufferInfo::default().buffer(buffer).range(vk::WHOLE_SIZE)];
                gpu.device.update_descriptor_sets(&[vk::WriteDescriptorSet::default().dst_set(self.set).dst_binding(binding).descriptor_type(ty).buffer_info(&info)], &[]);
            }
        }
    }

    /// Point the set at the lens's picture and the CRTX picture, every frame. (v0.8.121 wrote
    /// it only when they were made anew — a view made after one was destroyed can reuse its
    /// handle, and the set then kept the freed image: the virtual camera flashing after it was
    /// switched on with CRTX running, reloaded, or its tube changed. (v0.8.122) Written every
    /// frame instead: CRTX calls this after waiting for the last frame's fence, before this
    /// frame records anything with the set, so nothing in flight uses it (DECISIONS 328), and no
    /// way of re-making an image can be missed.)
    pub fn bind_images(&mut self, gpu: &Gpu, lens: vk::ImageView, lens_size: (u32, u32), out: vk::ImageView) {
        self.lens_size = lens_size;
        unsafe {
            for (binding, view) in [(2u32, lens), (3, out)] {
                let info = [vk::DescriptorImageInfo::default().image_view(view).image_layout(vk::ImageLayout::GENERAL)];
                gpu.device.update_descriptor_sets(&[vk::WriteDescriptorSet::default().dst_set(self.set).dst_binding(binding).descriptor_type(vk::DescriptorType::STORAGE_IMAGE).image_info(&info)], &[]);
            }
        }
    }

    /// Whether `prepare` must run for this tube and request.
    pub fn needs(&self, prep: &Prepared, req: &Request) -> bool {
        self.shape != Some(Shape { key: prep.key, detail: req.detail.clamp(1, 3), rows: req.scan.rows, samples: req.scan.samples })
    }

    /// The buffers for a tube and a scan: the tube's surfaces for the rays,
    /// the landing tables, the three layers' elements (the scanned area and
    /// a margin, `detail` a picture row), the signal of three fields.
    /// Waits for the GPU.
    pub fn prepare(&mut self, gpu: &Gpu, prep: &Arc<Prepared>, req: &Request) {
        unsafe {
            let _ = gpu.device.device_wait_idle();
        }
        self.drop_shaped(gpu);
        let s = &prep.spec;
        let storage = vk::BufferUsageFlags::STORAGE_BUFFER;
        // the surfaces
        for (id, v, i) in optics::surfaces(s) {
            let a = crt_gpu::accel_triangles(gpu, &v, &i);
            self.accels.push(a);
            let _ = id;
        }
        let ids: Vec<u32> = optics::surfaces(s).iter().map(|p| p.0).collect();
        let inst: Vec<(&Accel, u32, u8)> = self.accels.iter().zip(&ids).map(|(a, &id)| (a, id, 0xFFu8)).collect();
        let tlas = crt_gpu::accel_instances(gpu, &inst);
        unsafe {
            let handles = [tlas.handle];
            let mut w = vk::WriteDescriptorSetAccelerationStructureKHR::default().acceleration_structures(&handles);
            let mut write = vk::WriteDescriptorSet::default().dst_set(self.set).dst_binding(1).descriptor_type(vk::DescriptorType::ACCELERATION_STRUCTURE_KHR).push_next(&mut w);
            write.descriptor_count = 1;
            gpu.device.update_descriptor_sets(&[write], &[]);
        }
        self.tlas = Some(tlas);
        self.nodes = Some(Buf::with_data(gpu, cast_slice(&prep.tables.nodes), storage));
        // the elements: `detail` a picture row, over ±0.53 of the raster
        let detail = req.detail.clamp(1, 3);
        let rows = req.scan.rows.max(2);
        self.pitch = s.scan_h / (rows * detail) as f64;
        let nx = (1.06 * s.scan_w / self.pitch).ceil() as u32;
        let ny = (1.06 * s.scan_h / self.pitch).ceil() as u32;
        self.grid = (nx, ny);
        let state = Buf::new(gpu, 3 * nx as u64 * ny as u64 * 16, storage, false);
        self.lines = rows / 2;
        self.samples = req.scan.samples.max(16);
        let signal = Buf::new(gpu, 3 * 3 * self.lines as u64 * self.samples as u64 * 4, storage, false);
        let cells = (CELLS.0 * CELLS.1) as u64;
        let flare = Buf::new(gpu, 3 * cells * 4, storage, false);
        let parts = Buf::new(gpu, 3 * cells * 16, storage, false);
        gpu.one_shot(|cmd| unsafe {
            for b in [&state, &signal, &flare, &parts] {
                gpu.device.cmd_fill_buffer(cmd, b.buffer, 0, vk::WHOLE_SIZE, 0);
            }
        });
        self.state = Some(state);
        self.signal = Some(signal);
        self.flare = Some(flare);
        self.parts = Some(parts);
        self.write_buffers(gpu);
        self.shape = Some(Shape { key: prep.key, detail, rows: req.scan.rows, samples: req.scan.samples });
        // (tests on a software GPU: only a square of elements in the middle,
        // rays a cell fixed)
        if let Some(n) = std::env::var("CRTX_TUBE_TEST_WINDOW").ok().and_then(|v| v.parse::<u32>().ok()) {
            let n = n.clamp(8, nx.min(ny));
            self.window = Some([(nx - n) / 2, (ny - n) / 2, n, n]);
        }
        if let Some(n) = std::env::var("CRTX_TUBE_TEST_RAYS").ok().and_then(|v| v.parse::<u32>().ok()) {
            self.fixed_rays = Some(n.max(1));
        }
        self.prep = Some(prep.clone());
        self.clock.t = f64::NAN;
        self.parts_key = None;
    }

    fn drop_shaped(&mut self, gpu: &Gpu) {
        if let Some(t) = self.tlas.take() {
            t.destroy(gpu);
        }
        for a in self.accels.drain(..) {
            a.destroy(gpu);
        }
        for b in [self.nodes.take(), self.state.take(), self.signal.take(), self.flare.take(), self.parts.take()].into_iter().flatten() {
            b.destroy(gpu);
        }
        for r in self.reads.drain(..) {
            r.buf.destroy(gpu);
            unsafe { gpu.device.destroy_event(r.event, None) };
        }
        self.shape = None;
        self.prep = None;
    }

    /// The layer's constants and the rest of the uniforms that follow the
    /// tube and the request.
    fn uniforms_for(&self, s: &Spec, req: &Request) -> Uniforms {
        let mut u = Uniforms::default();
        let f = |x: f64| x as f32;
        u.scan = [f(s.scan_w), f(s.scan_h), f(s.faceplate), f(s.n_glass)];
        u.geo = [f(s.mesh_z), f(s.mesh_open), f(s.mesh_reflect), f(s.electrode_reflect)];
        u.geo2 = [f(s.wall_r), f(s.envelope_r), f(s.g2_z), 0.0];
        let (nx, ny) = self.grid;
        u.grid = [nx as f32, ny as f32, f(self.pitch), f(self.pitch * self.pitch)];
        u.grid0 = [f(-0.5 * (nx - 1) as f64 * self.pitch), f(-0.5 * (ny - 1) as f64 * self.pitch), 0.0, 0.0];
        u.cells = [CELLS.0 as f32, CELLS.1 as f32, f(s.scan_w / CELLS.0 as f64), f(s.scan_h / CELLS.1 as f64)];
        for k in 0..3 {
            u.band[k] = [f(s.n_layer[k]), f(s.depth[k]), f(s.diffuse[k]), f(s.band[k])];
        }
        let v_t = if s.v_target_range.0 < s.v_target_range.1 { req.v_target.clamp(s.v_target_range.0, s.v_target_range.1) } else { s.v_target };
        let temp = 2f64.powf((req.temp_c - 30.0) / s.dark_double_c);
        match s.photo {
            Photo::Blocking { s: k, m } => {
                u.photo = [0.0, f(k), f(m), f(v_t)];
                u.photo_k = [0.0, 0.0, 0.0, f(s.c_area())];
                u.dark = [f(s.dark * temp), 0.0, 0.0, f(s.v_target.log10())];
            }
            Photo::Ohmic { gamma, k } => {
                u.photo = [1.0, f(gamma), 0.0, f(v_t)];
                u.photo_k = [f(k[0]), f(k[1]), f(k[2]), f(s.c_area())];
                u.dark = [f(s.dark * temp), f(s.dark_slope[0]), f(s.dark_slope[1]), f(s.v_target.log10())];
            }
        }
        // the bias light as lux (target.rs `Layer::new`)
        let layer = super::target::Layer::new(s, v_t, req.temp_c, req.bias_na.max(0.0) * 1e-9);
        u.misc = [f(s.v_target), f(layer.e_bias), 0.0, f(Q_UNITS)];
        for k in 0..3 {
            let (p, cap, tau) = s.traps[k];
            u.traps[k] = [f(p), f(cap), f(tau), 0.0];
        }
        u.beam = [f(s.beam * req.beam.clamp(0.1, 4.0)), f(EDGE), f(ACCEPT_LO), f(ACCEPT_HI)];
        let sc = &req.scan;
        u.tline = [f(sc.t_line), f(sc.t_active), f(sc.h_front), sc.rows as f32];
        u.tline2 = [f(sc.line_off[0]), f(sc.line_off[1]), self.lines as f32, self.samples as f32];
        u.rowpar = [sc.row_parity[0] as f32, sc.row_parity[1] as f32, 0.0, (1.0 / sc.field_rate) as f32];
        u
    }

    /// Records the frame's work into `cmd` (after the renderer's frame: the
    /// virtual camera's picture drawn, the CRTX picture done).
    pub fn record(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer, fr: &FrameIn) {
        let Some(prep) = self.prep.clone() else { return };
        let Some(signal) = self.signal.as_ref().map(|b| b.buffer) else { return };
        let s = &prep.spec;
        let req = fr.req;
        let d = &gpu.device;
        self.frame = self.frame.wrapping_add(1);
        // last frame's sums (the fence has passed): the rays it used; its GPU
        // time
        let sums: &[[f32; 4]] = unsafe { std::slice::from_raw_parts(self.glob.mapped as *const [f32; 4], 3) };
        self.sums.copy_from_slice(sums);
        let cells = (CELLS.0 * CELLS.1) as f64;
        if self.stamped {
            let mut t = [0u64; 4];
            if unsafe { d.get_query_pool_results(self.query, 0, &mut t, vk::QueryResultFlags::TYPE_64) }.is_ok() {
                let ms = |a: usize, b: usize| (t[b].saturating_sub(t[a])) as f32 * self.ts_period * 1e-6;
                let last_rays = self.rays_per_cell as f64;
                self.gpu_ms = [ms(0, 1), ms(1, 2), ms(2, 3)];
                if self.gpu_ms[0] > 0.0 && last_rays > 0.0 {
                    let per = self.gpu_ms[0] as f64 / (last_rays * cells * 3.0);
                    self.ms_per_slot = if self.ms_per_slot > 0.0 { self.ms_per_slot + 0.2 * (per - self.ms_per_slot) } else { per };
                }
            }
        }
        // -- the clock: the camera's time runs with the time the CRT draws:
        // each frame it scans as long as the frame drew (at most 2 fields),
        // on from where it stopped. Stream the drive skipped (a late frame)
        // the camera skips too, so its fields stay whole; it is not locked to
        // the TV's raster (a camera is not, unless genlocked). (v0.8.124) Its
        // fields begin `phase` of a field before the CRT's frames do (the
        // clock starts that far into its field 0, a part field not read),
        // and which fields a frame scans, starts and ends comes from one
        // boundary expression (`frame_fields`): each field is read once.
        let tf = 1.0 / req.scan.field_rate;
        let (t0, t1, ff) = self.clock.frame(fr.slice.1 - fr.slice.0, tf);
        let mut u = self.uniforms_for(s, req);
        for (i, &n) in ff.touched.iter().enumerate() {
            u.fld[i] = [(n as f64 * tf - t0) as f32, (n % 2) as f32, (n % 3) as f32, 1.0];
        }
        let FrameFields { starting, ending, .. } = ff;
        u.rowpar[2] = (t1 - t0) as f32;
        self.scanned = (t1 - t0, ending.len() as u32);
        // -- the rays: at most the source's share of what this GPU traces a
        // frame, and only the time the frame has left: the frame's GPU work
        // (the renderer's, the target's, the debug view's, the optics') kept
        // within 88 % of the frame period, the optics within the share of it
        // (the frame rate first: it is the TV's refresh)
        let share = req.ray_share.clamp(0.0, 0.5);
        let budget = fr.ray_capacity * share / fr.fps.max(1.0);
        let optics = budget > 0.0;
        if optics {
            let queries: f64 = self.sums.iter().map(|g| g[3] as f64).sum();
            let per_slot = (queries / (self.rays_per_cell as f64 * cells * 3.0)).max(0.5);
            let by_rays = budget / (per_slot * cells * 3.0);
            let others = (fr.render_ms + self.gpu_ms[1] + self.gpu_ms[2]) as f64;
            self.rays_per_cell = rays_for(self.rays_per_cell, by_rays, 1000.0 / fr.fps.max(1.0), others, share, self.ms_per_slot * cells * 3.0, fr.late);
        }
        if let Some(r) = self.fixed_rays {
            self.rays_per_cell = r;
        }
        u.geo2[3] = if optics { self.rays_per_cell as f32 } else { 0.0 };
        let lux = std::f64::consts::PI * LENS_T * 80.0 / (4.0 * req.f_number.max(0.5).powi(2));
        u.lens = [self.lens_size.0 as f32, self.lens_size.1 as f32, lux as f32, req.f_number as f32];
        // the CRTX view, and the virtual camera's lens and target
        let (vf, vr, vu) = fr.view.basis();
        let fpx = fr.out_size.1 as f32 * 0.5 / (fr.view.fov_y_deg.to_radians() * 0.5).tan();
        u.view_pos = [fr.view.pos.x, fr.view.pos.y, fr.view.pos.z, fpx];
        u.view_right = [vr.x, vr.y, vr.z, fr.out_size.0 as f32];
        u.view_up = [vu.x, vu.y, vu.z, fr.out_size.1 as f32];
        u.view_fwd = [vf.x, vf.y, vf.z, 0.0];
        let (tf_, tr, tu) = fr.vcam.basis();
        let f_l = image_distance(s, fr.vcam.fov_y_deg);
        u.tube_pos = [fr.vcam.pos.x, fr.vcam.pos.y, fr.vcam.pos.z, f_l as f32];
        u.tube_fwd = [tf_.x, tf_.y, tf_.z, 0.0];
        u.tube_right = [tr.x, tr.y, tr.z, 0.0];
        u.tube_up = [tu.x, tu.y, tu.z, 0.0];
        let record_rays = fr.debug.on && fr.debug.rays && optics;
        u.ids = [self.frame.wrapping_mul(2_654_435_761), fr.debug.tube.min(2) as u32, 0, record_rays as u32];
        u.extra = [1.0 / fr.lens_fields.max(1e-3), Self::landing_floor(&prep), 0.0, 0.0];
        // the debug view's lines
        let segs = if fr.debug.on { self.debug_segments(gpu, &prep, fr, t1) } else { 0 };
        u.ids[2] = segs;
        self.uniforms.write(bytes_of(&u));
        let (nx, ny) = match self.window {
            Some([i0, j0, ni, nj]) => {
                let mut u2 = u;
                u2.grid0[2] = i0 as f32;
                u2.grid0[3] = j0 as f32;
                self.uniforms.write(bytes_of(&u2));
                (ni, nj)
            }
            None => self.grid,
        };
        unsafe {
            // fields starting now: their signal from nothing; the flare too
            let field_bytes = 3 * self.lines as u64 * self.samples as u64 * 4;
            for &n in &starting {
                d.cmd_fill_buffer(cmd, signal, (n % 3) * field_bytes, field_bytes, 0);
            }
            if optics {
                d.cmd_fill_buffer(cmd, self.flare.as_ref().unwrap().buffer, 0, vk::WHOLE_SIZE, 0);
            }
            barrier(d, cmd);
            d.cmd_reset_query_pool(cmd, self.query, 0, 4);
            d.cmd_write_timestamp(cmd, vk::PipelineStageFlags::COMPUTE_SHADER, self.query, 0);
            d.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::COMPUTE, self.layout, 0, &[self.set], &[]);
            if optics {
                d.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::COMPUTE, self.pipes[PIPE_OPTICS]);
                d.cmd_dispatch(cmd, CELLS.0, CELLS.1, 3);
                barrier(d, cmd);
                d.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::COMPUTE, self.pipes[PIPE_RESOLVE]);
                d.cmd_dispatch(cmd, 3, 1, 1);
                barrier(d, cmd);
            }
            d.cmd_write_timestamp(cmd, vk::PipelineStageFlags::COMPUTE_SHADER, self.query, 1);
            d.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::COMPUTE, self.pipes[PIPE_TARGET]);
            d.cmd_dispatch(cmd, nx.div_ceil(8), ny.div_ceil(8), 1);
            barrier(d, cmd);
            d.cmd_write_timestamp(cmd, vk::PipelineStageFlags::COMPUTE_SHADER, self.query, 2);
            for &n in &ending {
                self.record_read(gpu, cmd, n, req, s);
            }
            if fr.debug.on {
                d.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::COMPUTE, self.pipes[PIPE_OVERLAY]);
                let push = [0u32, segs, 0, 0];
                d.cmd_push_constants(cmd, self.layout, vk::ShaderStageFlags::COMPUTE, 0, cast_slice(&push));
                d.cmd_dispatch(cmd, segs.div_ceil(64).max(1), 1, 1);
                if record_rays {
                    let push = [1u32, 0, 0, 0];
                    d.cmd_push_constants(cmd, self.layout, vk::ShaderStageFlags::COMPUTE, 0, cast_slice(&push));
                    d.cmd_dispatch(cmd, (REC_RAYS * (REC_VERTS - 1)).div_ceil(64), 1, 1);
                }
                barrier(d, cmd);
            }
            d.cmd_write_timestamp(cmd, vk::PipelineStageFlags::COMPUTE_SHADER, self.query, 3);
        }
        self.stamped = true;
    }
}

/// (v0.8.124) Where the camera's fields begin against the CRT's frames, as a
/// share of a field: its clock starts this far into its field 0, so a field
/// of the camera begins 0.41 of a field before a field of the stream does,
/// and the camera's beam reads a line 0.59 of a field after the TV's beam
/// drew it (the phosphor has long gone dark). Not 0: the CRT's frames each
/// draw a whole field of the stream (the drive's grid starts on a field),
/// so they would end right on the camera's field boundaries and which frame
/// ends a field would come down to the rounding of the clock (until
/// v0.8.123 fields were read twice or not at all, in runs: the source
/// repeated and dropped camera frames). Not ½ or another simple fraction
/// either: slower speeds cut the fields into halves, quarters, tenths.
pub const CLOCK_PHASE: f64 = 0.41;

/// (v0.8.124) The camera's clock: the end of the last frame (seconds of the
/// time the CRT drew since the camera started; NaN: start again), the first
/// field whose whole was scanned, and where its fields begin against the
/// CRT's frames (`CLOCK_PHASE`; tests set 0: they then begin with the
/// frames).
#[derive(Debug, Clone, Copy)]
pub struct CamClock {
    pub t: f64,
    pub first_full: u64,
    pub phase: f64,
}

impl Default for CamClock {
    fn default() -> CamClock {
        CamClock { t: f64::NAN, first_full: 0, phase: CLOCK_PHASE }
    }
}

impl CamClock {
    /// A frame that drew `len` s of the stream, the camera's fields `tf` s
    /// long: where it starts and ends on the clock, and its fields. After
    /// the clock started, the part field it started in is among those
    /// starting (its signal from nothing) but not among those ending (a
    /// part field is not read).
    pub fn frame(&mut self, len: f64, tf: f64) -> (f64, f64, FrameFields) {
        let fresh = !self.t.is_finite();
        if fresh {
            let phase = self.phase.clamp(0.0, 0.99);
            self.t = phase * tf;
            self.first_full = (phase > 0.0) as u64;
        }
        let t0 = self.t;
        let (t1, mut ff) = frame_fields(t0, t0 + len.clamp(0.0, 2.0 * tf), tf);
        self.t = t1;
        if fresh {
            ff.starting = ff.touched.clone();
        }
        let first = self.first_full;
        ff.ending.retain(|&n| n >= first);
        (t0, t1, ff)
    }
}

/// (v0.8.124) The camera's fields a frame scans: those it touches (at most
/// three, earliest first; the slots of the target's uniforms), those
/// starting in it and those ending in it.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct FrameFields {
    pub touched: Vec<u64>,
    pub starting: Vec<u64>,
    pub ending: Vec<u64>,
}

/// (v0.8.124) The fields of a frame scanning the camera's clock from `t0` to
/// `t1` (s), field n spanning [n tf, (n + 1) tf): touched (start < t1 and
/// end > t0), starting (t0 ≤ start < t1), ending (t0 < end ≤ t1). A field's
/// end is the next one's start, the one expression `n as f64 * tf`, and the
/// frames follow each other (one's end the next one's start, as the clock
/// keeps it), so every field starts in one frame and ends in one, whatever
/// the rounding. At most three fields: a frame that would reach a fourth
/// (its two fields' time and a rounding more) ends where that one starts —
/// the end returned, for the clock.
pub fn frame_fields(t0: f64, t1: f64, tf: f64) -> (f64, FrameFields) {
    let mut f = FrameFields::default();
    // (nothing scanned, or no fields to scan: the clock as far as it can go)
    if !(t1 > t0 && t0 >= 0.0 && t1.is_finite() && tf > 0.0 && tf.is_finite()) {
        return (if t1.is_finite() && t1 > t0 { t1 } else { t0 }, f);
    }
    let at = |n: u64| n as f64 * tf;
    // the field t0 is in: at(n0) ≤ t0 < at(n0 + 1), by the same expression
    let mut n0 = (t0 / tf).floor() as u64;
    while n0 > 0 && at(n0) > t0 {
        n0 -= 1;
    }
    while at(n0 + 1) <= t0 {
        n0 += 1;
    }
    let t1 = t1.min(at(n0 + 3));
    for n in n0..n0 + 3 {
        let (start, end) = (at(n), at(n + 1));
        if start >= t1 {
            break;
        }
        f.touched.push(n);
        if start >= t0 {
            f.starting.push(n);
        }
        if end <= t1 {
            f.ending.push(n);
        }
    }
    (t1, f)
}

/// The share of the frame period the frame's GPU work is kept within (the
/// rest: the frame's own variation, so frames are not late).
pub const FRAME_SHARE: f64 = 0.75;

/// The optics' rays a cell next frame: the fewer of what the source's share
/// of the GPU's measured rays allows (`by_rays`) and what the frame's time
/// left allows — the frame's GPU work kept within `FRAME_SHARE` of the
/// period (ms), the optics within the share of it; `others`: the rest of the
/// frame's GPU time (ms); `ms_per_ray_a_cell`: what one more ray a cell
/// costs (ms; 0 not yet measured). Down by half at most (at once when the
/// last frame came late), up by a quarter a frame.
pub fn rays_for(now: u32, by_rays: f64, period_ms: f64, others: f64, share: f64, ms_per_ray_a_cell: f64, late: bool) -> u32 {
    let left = FRAME_SHARE * period_ms - others;
    let by_time = if ms_per_ray_a_cell > 0.0 { left.min(share * period_ms) / ms_per_ray_a_cell } else { RAYS_MIN as f64 };
    let mut want = by_rays.min(by_time).clamp(RAYS_MIN as f64, RAYS_MAX as f64);
    let now = now as f64;
    if late {
        want = want.min(now / 2.0);
    }
    want.clamp(now / 2.0, now * 1.25).round().clamp(RAYS_MIN as f64, RAYS_MAX as f64) as u32
}

/// How far behind the lens its picture of a distant scene forms (m): the
/// distance at which the scanned area's height spans the camera's vertical
/// field of view (the virtual camera's projection is the lens).
pub fn image_distance(s: &Spec, fov_y_deg: f32) -> f64 {
    0.5 * s.scan_h / (fov_y_deg.clamp(0.5, 170.0) as f64 * 0.5).to_radians().tan()
}

/// The landed spot's centre (tube coordinates) for raster (u, v): the
/// tables' nodes blended (as the target shader does).
pub fn landed(nodes: &[f32], u: f64, v: f64) -> (f64, f64) {
    let gi = ((u + EDGE) / (2.0 * EDGE) * (NU - 1) as f64).clamp(0.0, (NU - 1) as f64 - 1e-3);
    let gj = ((v + EDGE) / (2.0 * EDGE) * (NV - 1) as f64).clamp(0.0, (NV - 1) as f64 - 1e-3);
    let (i0, j0) = (gi as usize, gj as usize);
    let (fi, fj) = (gi - i0 as f64, gj - j0 as f64);
    let at = |i: usize, j: usize, c: usize| nodes[(j * NU + i) * NODE_FLOATS + c] as f64;
    let mix = |c: usize| (at(i0, j0, c) * (1.0 - fi) + at(i0 + 1, j0, c) * fi) * (1.0 - fj) + (at(i0, j0 + 1, c) * (1.0 - fi) + at(i0 + 1, j0 + 1, c) * fi) * fj;
    (mix(0), mix(1))
}

impl TubeCam {
    /// The beam's raster position at camera time t (None in the blanking).
    fn beam_at(req: &Request, t: f64) -> Option<(f64, f64)> {
        let sc = &req.scan;
        let tf = 1.0 / sc.field_rate;
        let n = (t / tf).floor();
        let f = (n as u64 % 2) as usize;
        let tau = t - n * tf - sc.line_off[f];
        if tau < 0.0 {
            return None;
        }
        let l = (tau / sc.t_line).floor();
        if l >= (sc.rows / 2) as f64 {
            return None;
        }
        let x = (tau - l * sc.t_line - sc.h_front) / sc.t_active;
        if !(0.0..1.0).contains(&x) {
            return None;
        }
        let row = 2.0 * l + sc.row_parity[f] as f64;
        Some((x - 0.5, -0.5 + (row + 0.5) / sc.rows as f64))
    }

    /// The debug view's lines into the segment buffer: the tube's parts and
    /// the electrons' paths (kept while the tube and the choices hold), the
    /// camera's lines and where the beam is (each frame). Returns their
    /// number.
    fn debug_segments(&mut self, gpu: &Gpu, prep: &Arc<Prepared>, fr: &FrameIn, t: f64) -> u32 {
        let key = (prep.key, fr.debug.tube_parts, fr.debug.electrons);
        if self.parts_key != Some(key) {
            self.parts_segs = optics::parts(prep, fr.debug.tube_parts, fr.debug.electrons);
            self.parts_key = Some(key);
        }
        let s = &prep.spec;
        let mut segs = self.parts_segs.clone();
        if fr.debug.camera {
            let c = &fr.vcam;
            let (fwd, right, up) = c.basis();
            let p = c.pos;
            let w = |v: Vec3| v.to_array();
            let col = optics::CAMERA;
            // the lens's point
            for a in [right, up, fwd] {
                segs.push(Seg { a: w(p - a * 0.004), b: w(p + a * 0.004), world: true, colour: col });
            }
            // its view's corner rays (4:3), 0.3 m out, and from the lens to
            // the target's corners (the image the lens forms)
            let ty = (c.fov_y_deg.to_radians() * 0.5).tan();
            let tx = ty * (s.scan_w / s.scan_h) as f32;
            let f_l = image_distance(s, c.fov_y_deg) as f32;
            for (sx, sy) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let d = (fwd + right * (sx * tx) + up * (sy * ty)).normalize();
                segs.push(Seg { a: w(p), b: w(p + d * 0.3), world: true, colour: col });
                // (the scene's corner at sx, sy lands at −sx, −sy on the target)
                let q = p - fwd * f_l - right * (sx * tx * f_l) - up * (sy * ty * f_l);
                segs.push(Seg { a: w(p), b: w(q), world: true, colour: [0.6, 0.6, 0.6] });
            }
        }
        // where the beam is now: a cross on the target (the landed centre)
        if let Some((u, v)) = Self::beam_at(fr.req, t) {
            let (x, y) = landed(&prep.tables.nodes, u, v);
            let r = 4.0 * s.spot_sigma;
            let (x, y) = (x as f32, y as f32);
            let r = r as f32;
            segs.push(Seg { a: [x - r, y, 0.0], b: [x + r, y, 0.0], world: false, colour: [3.0, 0.6, 2.4] });
            segs.push(Seg { a: [x, y - r, 0.0], b: [x, y + r, 0.0], world: false, colour: [3.0, 0.6, 2.4] });
        }
        let n = segs.len() as u64;
        if n > self.seg_cap {
            self.seg_cap = n.next_power_of_two();
            self.segs.destroy(gpu);
            self.segs = Buf::new(gpu, self.seg_cap * 48, vk::BufferUsageFlags::STORAGE_BUFFER, true);
            self.write_buffers(gpu);
        }
        let packed: Vec<[f32; 12]> = segs.iter().map(Seg::packed).collect();
        self.segs.write(cast_slice(&packed));
        n as u32
    }

    /// Copies field n's signal back for the CPU.
    fn record_read(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer, n: u64, req: &Request, s: &Spec) {
        let bytes = 3 * self.lines as u64 * self.samples as u64 * 4;
        let free = self.reads.iter().position(|r| !r.busy);
        let i = match free {
            Some(i) => i,
            None if self.reads.len() < 6 => {
                let buf = Buf::readback(gpu, bytes, vk::BufferUsageFlags::empty());
                let event = unsafe { gpu.device.create_event(&vk::EventCreateInfo::default(), None).unwrap() };
                self.reads.push(FieldRead { buf, event, busy: false, n: 0, req: *req, dark: [0.0; 3] });
                self.reads.len() - 1
            }
            // (all six still on their way: this field is dropped)
            None => return,
        };
        let v_t = if s.v_target_range.0 < s.v_target_range.1 { req.v_target.clamp(s.v_target_range.0, s.v_target_range.1) } else { s.v_target };
        let black = s.dark_at(v_t, req.temp_c) * s.area() / READ + req.bias_na.max(0.0) * 1e-9;
        let r = &mut self.reads[i];
        r.busy = true;
        r.n = n;
        r.req = *req;
        r.dark = [black; 3];
        let signal = self.signal.as_ref().unwrap();
        let d = &gpu.device;
        unsafe {
            d.cmd_copy_buffer(cmd, signal.buffer, r.buf.buffer, &[vk::BufferCopy::default().src_offset((n % 3) * bytes).size(bytes)]);
            let m = [vk::MemoryBarrier::default().src_access_mask(vk::AccessFlags::TRANSFER_WRITE).dst_access_mask(vk::AccessFlags::HOST_READ)];
            d.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::TRANSFER, vk::PipelineStageFlags::HOST, vk::DependencyFlags::empty(), &m, &[], &[]);
            d.cmd_set_event(cmd, r.event, vk::PipelineStageFlags::TRANSFER);
        }
    }

    /// The fields whose signal has come back (never waits).
    pub fn take(&mut self, gpu: &Gpu) -> Vec<Scanned> {
        let mut out = Vec::new();
        let (lines, samples) = (self.lines, self.samples);
        for r in self.reads.iter_mut().filter(|r| r.busy) {
            if !unsafe { gpu.device.get_event_status(r.event) }.unwrap_or(false) {
                continue;
            }
            let units = unsafe { std::slice::from_raw_parts(r.buf.mapped as *const u32, 3 * lines as usize * samples as usize) };
            let sample_t = r.req.scan.t_active / samples as f64;
            let k = (1.0 / (Q_UNITS * sample_t)) as f32;
            out.push(Scanned { n: r.n, field: (r.n % 2) as u32, lines, samples, current: units.iter().map(|&q| q as f32 * k).collect(), req: r.req, dark: r.dark, at: Instant::now() });
            unsafe { gpu.device.reset_event(r.event).unwrap() };
            r.busy = false;
            self.fields += 1;
        }
        out.sort_by_key(|s| s.n);
        out
    }

    pub fn destroy(mut self, gpu: &Gpu) {
        unsafe {
            let _ = gpu.device.device_wait_idle();
        }
        self.drop_shaped(gpu);
        let d = &gpu.device;
        for b in [&self.uniforms, &self.glob, &self.stats, &self.rec, &self.segs] {
            b.destroy(gpu);
        }
        unsafe {
            d.destroy_query_pool(self.query, None);
            for p in self.pipes {
                d.destroy_pipeline(p, None);
            }
            d.destroy_pipeline_layout(self.layout, None);
            d.destroy_descriptor_pool(self.pool, None);
            d.destroy_descriptor_set_layout(self.ds_layout, None);
        }
    }

    /// The potential the beam leaves an element at (V): where the centre
    /// node's acceptance falls to 2 % (a fresh target starts there: read
    /// down, as after a field).
    fn landing_floor(prep: &Prepared) -> f32 {
        let node = &prep.tables.nodes[((NV / 2) * NU + NU / 2) * NODE_FLOATS..][..NODE_FLOATS];
        let acc = &node[4 + PROFILE * PROFILE..];
        let step = (ACCEPT_HI - ACCEPT_LO) / (ACCEPT - 1) as f64;
        match acc.iter().position(|&a| a >= 0.02) {
            Some(0) | None => ACCEPT_LO as f32,
            Some(i) => {
                let f = (0.02 - acc[i - 1]) / (acc[i] - acc[i - 1]).max(1e-9);
                (ACCEPT_LO + (i as f64 - 1.0 + f as f64) * step) as f32
            }
        }
    }

    /// The tube it is made for.
    pub fn prepared(&self) -> Option<&Arc<Prepared>> {
        self.prep.as_ref()
    }
}

// (the shaders' layout constants against trace.rs's)
const _: () = assert!(NU == 17 && NV == 13 && PROFILE == 16 && ACCEPT == 32 && NODE_FLOATS == 292);
#[allow(dead_code)]
fn _uses() -> f64 {
    trace::TRACE_SURFACE
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tubecam::prep::Key;
    use crate::tubecam::spec::{Kind, Size};
    use crate::tubecam::target::{tests as cpu, Layer};

    /// A storage image (RGBA16F, GENERAL) of one colour.
    pub(crate) struct Img {
        pub image: vk::Image,
        pub view: vk::ImageView,
        memory: vk::DeviceMemory,
    }

    pub(crate) fn image(gpu: &Gpu, w: u32, h: u32) -> Img {
        unsafe {
            let d = &gpu.device;
            let image = d
                .create_image(
                    &vk::ImageCreateInfo::default()
                        .image_type(vk::ImageType::TYPE_2D)
                        .format(vk::Format::R16G16B16A16_SFLOAT)
                        .extent(vk::Extent3D { width: w, height: h, depth: 1 })
                        .mip_levels(1)
                        .array_layers(1)
                        .samples(vk::SampleCountFlags::TYPE_1)
                        .usage(vk::ImageUsageFlags::STORAGE | vk::ImageUsageFlags::TRANSFER_DST | vk::ImageUsageFlags::TRANSFER_SRC),
                    None,
                )
                .unwrap();
            let req = d.get_image_memory_requirements(image);
            let memory = d.allocate_memory(&vk::MemoryAllocateInfo::default().allocation_size(req.size).memory_type_index(gpu.memory_type(req.memory_type_bits, vk::MemoryPropertyFlags::DEVICE_LOCAL)), None).unwrap();
            d.bind_image_memory(image, memory, 0).unwrap();
            let range = vk::ImageSubresourceRange { aspect_mask: vk::ImageAspectFlags::COLOR, base_mip_level: 0, level_count: 1, base_array_layer: 0, layer_count: 1 };
            let view = d.create_image_view(&vk::ImageViewCreateInfo::default().image(image).view_type(vk::ImageViewType::TYPE_2D).format(vk::Format::R16G16B16A16_SFLOAT).subresource_range(range), None).unwrap();
            gpu.one_shot(|cmd| crt_gpu::image_barrier(d, cmd, image, vk::ImageLayout::UNDEFINED, vk::ImageLayout::GENERAL));
            Img { image, view, memory }
        }
    }

    fn half(v: f32) -> u16 {
        if v <= 0.0 {
            return 0;
        }
        let e = v.log2().floor() as i32;
        if e < -14 {
            return (v / 2f32.powi(-24)).round() as u16;
        }
        let m = ((v / 2f32.powi(e) - 1.0) * 1024.0).round() as u16;
        (((e + 15) as u16) << 10) + m
    }

    /// A picture into an image (RGB per pixel, rows from the top).
    pub(crate) fn upload(gpu: &Gpu, i: &Img, w: u32, h: u32, rgb: impl Fn(u32, u32) -> [f32; 3]) {
        let mut texels = Vec::with_capacity((w * h * 4) as usize);
        for y in 0..h {
            for x in 0..w {
                let c = rgb(x, y);
                texels.extend_from_slice(&[half(c[0]), half(c[1]), half(c[2]), half(1.0)]);
            }
        }
        let staging = Buf::new(gpu, texels.len() as u64 * 2, vk::BufferUsageFlags::empty(), true);
        staging.write(cast_slice(&texels));
        gpu.one_shot(|cmd| unsafe {
            let r = vk::BufferImageCopy::default().image_subresource(vk::ImageSubresourceLayers { aspect_mask: vk::ImageAspectFlags::COLOR, mip_level: 0, base_array_layer: 0, layer_count: 1 }).image_extent(vk::Extent3D { width: w, height: h, depth: 1 });
            gpu.device.cmd_copy_buffer_to_image(cmd, staging.buffer, i.image, vk::ImageLayout::GENERAL, &[r]);
        });
        staging.destroy(gpu);
    }

    pub(crate) fn fill(gpu: &Gpu, i: &Img, c: [f32; 4]) {
        let range = vk::ImageSubresourceRange { aspect_mask: vk::ImageAspectFlags::COLOR, base_mip_level: 0, level_count: 1, base_array_layer: 0, layer_count: 1 };
        gpu.one_shot(|cmd| unsafe {
            gpu.device.cmd_clear_color_image(cmd, i.image, vk::ImageLayout::GENERAL, &vk::ClearColorValue { float32: c }, &[range]);
        });
    }

    impl Img {
        pub(crate) fn destroy(self, gpu: &Gpu) {
            unsafe {
                gpu.device.destroy_image_view(self.view, None);
                gpu.device.destroy_image(self.image, None);
                gpu.device.free_memory(self.memory, None);
            }
        }
    }

    /// The mean signal current over the window's middle, per tube (A).
    fn window_mean(tc: &TubeCam, s: &Spec, f: &Scanned, margin: (f64, f64)) -> [f64; 3] {
        let [i0, j0, ni, nj] = tc.window.unwrap();
        let (nx, ny) = tc.grid;
        let x0 = -0.5 * (nx - 1) as f64 * tc.pitch;
        let y0 = -0.5 * (ny - 1) as f64 * tc.pitch;
        // the window's raster span
        let (xa, xb) = (x0 + i0 as f64 * tc.pitch, x0 + (i0 + ni - 1) as f64 * tc.pitch);
        let (ya, yb) = (y0 + j0 as f64 * tc.pitch, y0 + (j0 + nj - 1) as f64 * tc.pitch);
        let (ua, ub) = (-xb / s.scan_w, -xa / s.scan_w);
        let (va, vb) = (ya / s.scan_h, yb / s.scan_h);
        let sc = &f.req.scan;
        let par = sc.row_parity[f.field as usize] as f64;
        let mut out = [0.0; 3];
        for k in 0..3 {
            let (mut sum, mut n) = (0.0, 0usize);
            for l in 0..f.lines {
                let row = 2.0 * l as f64 + par;
                let v = -0.5 + (row + 0.5) / sc.rows as f64;
                if v < va + margin.1 || v > vb - margin.1 {
                    continue;
                }
                for si in 0..f.samples {
                    let u = -0.5 + (si as f64 + 0.5) / f.samples as f64;
                    if u < ua + margin.0 || u > ub - margin.0 {
                        continue;
                    }
                    sum += f.current[(k * f.lines as usize + l as usize) * f.samples as usize + si as usize] as f64;
                    n += 1;
                }
            }
            out[k] = sum / n.max(1) as f64;
        }
        out
    }

    /// The target on the GPU against the CPU reference (target.rs) and the
    /// datasheet: a Saticon 1" with 10 lx on each of its three layers gives
    /// the CPU's signal current (and the datasheet's 0.3 µA) at the steady
    /// state; its lag at 1/20 s is the CPU's. Needs Vulkan with ray query
    /// (llvmpipe will do): run with --ignored.
    #[test]
    #[ignore]
    fn gpu_target_matches_the_cpu() {
        let gpu = match Gpu::new(&[], &[]) {
            Ok(g) => g,
            Err(e) => {
                eprintln!("no Vulkan: {e}");
                return;
            }
        };
        let t0 = Instant::now();
        let prep = Arc::new(Prepared::make(Key::new(Kind::Saticon, Size::One, 1.0)));
        eprintln!("setup {:.1} s", t0.elapsed().as_secs_f64());
        let s = prep.spec;
        let req = Request { kind: Kind::Saticon, size: Size::One, ray_share: 0.0, bias_na: 0.0, detail: 2, ..Request::default() };
        let mut tc = TubeCam::new(&gpu);
        tc.prepare(&gpu, &prep, &req);
        // (the camera's fields begin with the frames: the timing below)
        tc.clock.phase = 0.0;
        let (nx, ny) = tc.grid;
        tc.window = Some([nx / 2 - 48, ny / 2 - 48, 96, 96]);
        let lens = image(&gpu, 64, 48);
        let out = image(&gpu, 16, 16);
        tc.bind_images(&gpu, lens.view, (64, 48), out.view);
        let lux = std::f64::consts::PI * LENS_T * 80.0 / (4.0 * req.f_number * req.f_number);
        let val = |k: usize| (10.0 / (s.band[k] * lux)) as f32;
        let tf = 1.0 / req.scan.field_rate;
        let mut fields: Vec<Scanned> = Vec::new();
        // (frame k scans the camera's time from (k − ½) to (k + ½) fields: the
        // first frame half a field)
        let mut run = |tc: &mut TubeCam, k: u64| {
            let len = if k == 0 { 0.5 * tf } else { tf };
            // (the lens picture as a late frame's holds it: two fields' light,
            // which the camera takes as one field's)
            let fr = FrameIn { req: &req, slice: (0.0, len), fps: req.scan.field_rate, ray_capacity: 0.0, render_ms: 0.0, late: false, lens_fields: 2.0, vcam: Camera::default(), view: Camera::default(), out_size: (16, 16), debug: Debug::default() };
            gpu.one_shot(|cmd| tc.record(&gpu, cmd, &fr));
            fields.extend(tc.take(&gpu));
        };
        fill(&gpu, &lens, [2.0 * val(0), 2.0 * val(1), 2.0 * val(2), 1.0]);
        let lit = 14u64;
        for k in 0..lit {
            run(&mut tc, k);
        }
        fill(&gpu, &lens, [0.0, 0.0, 0.0, 1.0]);
        for k in lit..lit + 5 {
            run(&mut tc, k);
        }
        let margin = (6.0 / 720.0, 4.0 / 486.0);
        let means: Vec<(u64, [f64; 3])> = fields.iter().map(|f| (f.n, window_mean(&tc, &s, f, margin))).collect();
        for (n, m) in &means {
            eprintln!("field {n}: {:.4} {:.4} {:.4} µA", m[0] * 1e6, m[1] * 1e6, m[2] * 1e6);
        }
        // the last field read wholly lit (the light goes out half way through
        // field `lit` − 1, just before the window's lines are read)
        let steady = means.iter().find(|(n, _)| *n == lit - 2).unwrap().1;
        // the CPU's, from the same tables
        let spot = cpu::spot_of_tables(&prep.tables);
        let layer = Layer::new(&s, s.v_target, 30.0, 0.0);
        let sig = cpu::patch_signal(&s, &layer, s.beam, &spot, |_, _| 10.0, 12);
        let want = sig[sig.len() - 1];
        eprintln!("GPU {:.4} µA, CPU {:.4} µA, datasheet 0.3 µA (+ dark)", steady[1] * 1e6, want * 1e6);
        for k in 0..3 {
            assert!((steady[k] - want).abs() < 0.06 * want, "tube {k}: GPU {} CPU {}", steady[k], want);
            assert!((steady[k] - 0.3e-6).abs() < 0.12 * 0.3e-6, "tube {k}: {}", steady[k]);
        }
        // lag: the third field after the light went out (1/20 s), against
        // the CPU's (dark: the CPU's dark run)
        let after = |i: u64| means.iter().find(|(n, _)| *n == lit - 1 + i).map(|m| m.1[1]).unwrap();
        let dark = cpu::patch_signal(&s, &layer, s.beam, &spot, |_, _| 0.0, 12);
        let black = dark[dark.len() - 1];
        let gpu_lag = (after(3) - black) / (steady[1] - black);
        let (_, lag) = cpu::decay(&s, &spot, &layer, s.beam, steady[1] - black, 4);
        eprintln!("lag at 1/20 s: GPU {:.2} %, CPU {:.2} %", gpu_lag * 100.0, lag[3] * 100.0);
        assert!((gpu_lag - lag[3]).abs() < 0.01 + 0.25 * lag[3], "{gpu_lag} {}", lag[3]);
        lens.destroy(&gpu);
        out.destroy(&gpu);
        tc.destroy(&gpu);
    }

    /// (v0.8.125) The target pass's output for a fixed scene, for comparing two builds of the
    /// shader: a lens picture of bars and a ramp, the optics off, frames of 1, ¼, 1.75, ½ and 2
    /// fields (the fields split every way), NTSC and PAL, a 200 × 150 window; every field's
    /// currents (f32 bits) to `CAM_DUMP` (a file), and a hash printed.
    #[test]
    #[ignore]
    fn dump_camera_fields() {
        let gpu = match Gpu::new(&[], &[]) {
            Ok(g) => g,
            Err(e) => {
                eprintln!("no Vulkan: {e}");
                return;
            }
        };
        let prep = Arc::new(Prepared::make(Key::new(Kind::Saticon, Size::TwoThirds, 1.0)));
        let mut out_bytes: Vec<u8> = Vec::new();
        for scan in [super::super::ScanGeom::default(), pal_scan()] {
            let req = Request { kind: Kind::Saticon, size: Size::TwoThirds, ray_share: 0.0, detail: 2, scan, ..Request::default() };
            let mut tc = TubeCam::new(&gpu);
            tc.prepare(&gpu, &prep, &req);
            let (nx, ny) = tc.grid;
            tc.window = Some([nx / 2 - 100, ny / 2 - 75, 200, 150]);
            let lens = image(&gpu, 64, 48);
            let out = image(&gpu, 16, 16);
            tc.bind_images(&gpu, lens.view, (64, 48), out.view);
            upload(&gpu, &lens, 64, 48, |x, y| {
                let bar = (x / 8) as f32 / 7.0;
                [bar * 0.9, (y as f32 / 47.0) * 0.8, if (x + y) % 5 == 0 { 0.7 } else { 0.1 }]
            });
            let tf = 1.0 / scan.field_rate;
            let lens_per = [1.0, 0.25, 1.75, 0.5, 2.0, 1.0, 1.0, 0.5, 0.5, 1.0];
            for (k, per) in lens_per.iter().enumerate() {
                let fr = FrameIn { req: &req, slice: (0.0, per * tf), fps: scan.field_rate, ray_capacity: 0.0, render_ms: 0.0, late: false, lens_fields: 1.0, vcam: Camera::default(), view: Camera::default(), out_size: (16, 16), debug: Debug::default() };
                gpu.one_shot(|cmd| tc.record(&gpu, cmd, &fr));
                for f in tc.take(&gpu) {
                    out_bytes.extend_from_slice(&f.n.to_le_bytes());
                    for x in &f.current {
                        out_bytes.extend_from_slice(&x.to_bits().to_le_bytes());
                    }
                }
                let _ = k;
            }
            lens.destroy(&gpu);
            out.destroy(&gpu);
            tc.destroy(&gpu);
        }
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for b in &out_bytes {
            h = (h ^ *b as u64).wrapping_mul(0x100_0000_01b3);
        }
        eprintln!("camera fields: {} bytes, hash {h:016x}", out_bytes.len());
        if let Ok(p) = std::env::var("CAM_DUMP") {
            std::fs::write(p, &out_bytes).unwrap();
        }
    }

    /// (v0.8.125) The PAL scan of the patch's raster (576 rows, 64 µs lines, 50 fields).
    pub(crate) fn pal_scan() -> super::super::ScanGeom {
        let t_line = 64e-6;
        super::super::ScanGeom { field_rate: 50.0, t_line, t_active: 52e-6, h_front: 10.5e-6, line_off: [23.0 * t_line, 22.5 * t_line], rows: 576, row_parity: [0, 1], samples: 720 }
    }

    /// (v0.8.125) The camera's GPU time a frame (optics, target, reads) by the TV system and
    /// the stream a frame scans, on a window of the target (`CAM_BENCH_WINDOW` elements square,
    /// default 160): what a frame of two fields costs against two frames of one (the optics with
    /// `CAM_BENCH_OPTICS`). Run:
    /// `cargo test --profile fastdev -p ntsc_crtx --lib bench_camera_cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn bench_camera_cost() {
        let gpu = match Gpu::new(&[], &[]) {
            Ok(g) => g,
            Err(e) => {
                eprintln!("no Vulkan: {e}");
                return;
            }
        };
        let prep = Arc::new(Prepared::make(Key::new(Kind::Saticon, Size::TwoThirds, 1.0)));
        let side: u32 = std::env::var("CAM_BENCH_WINDOW").ok().and_then(|v| v.parse().ok()).unwrap_or(160);
        // (the optics too with CAM_BENCH_OPTICS: on llvmpipe its rays take seconds a frame)
        let capacity = if std::env::var("CAM_BENCH_OPTICS").is_ok() { 1e15 } else { 0.0 };
        for (name, scan) in [("NTSC", super::super::ScanGeom::default()), ("PAL", pal_scan())] {
            for per_frame in [1.0f64, 2.0, 0.5] {
                for phase in [0.0, CLOCK_PHASE] {
                    let req = Request { kind: Kind::Saticon, size: Size::TwoThirds, ray_share: 0.5, detail: 2, scan, ..Request::default() };
                    let mut tc = TubeCam::new(&gpu);
                    tc.prepare(&gpu, &prep, &req);
                    tc.clock.phase = phase;
                    tc.fixed_rays = Some(8);
                    let (nx, ny) = tc.grid;
                    tc.window = Some([nx / 2 - side / 2, ny / 2 - side / 2, side, side]);
                    let lens = image(&gpu, 64, 48);
                    let out = image(&gpu, 16, 16);
                    tc.bind_images(&gpu, lens.view, (64, 48), out.view);
                    fill(&gpu, &lens, [0.5, 0.5, 0.5, 1.0]);
                    let tf = 1.0 / scan.field_rate;
                    let frames = 14usize;
                    let mut sums = [0.0f64; 3];
                    let mut n = 0;
                    for k in 0..=frames {
                        let fr = FrameIn { req: &req, slice: (0.0, per_frame * tf), fps: scan.field_rate / per_frame, ray_capacity: capacity, render_ms: 0.0, late: false, lens_fields: 1.0, vcam: Camera::default(), view: Camera::default(), out_size: (16, 16), debug: Debug::default() };
                        gpu.one_shot(|cmd| tc.record(&gpu, cmd, &fr));
                        let _ = tc.take(&gpu);
                        // (the times read at a record are the last frame's)
                        if k >= 3 {
                            for i in 0..3 {
                                sums[i] += tc.gpu_ms[i] as f64;
                            }
                            n += 1;
                        }
                    }
                    let m = sums.map(|s| s / n as f64);
                    eprintln!(
                        "{name} {per_frame} fields a frame, phase {phase}: optics {:.2} target {:.2} reads {:.2} ms a frame → target {:.2} ms a field ({}×{} of {}×{} elements)",
                        m[0], m[1], m[2], m[1] / per_frame, side, side, nx, ny
                    );
                    lens.destroy(&gpu);
                    out.destroy(&gpu);
                    tc.destroy(&gpu);
                }
            }
        }
    }
}

#[cfg(test)]
mod optics_tests {
    use super::tests::{image, upload};
    use super::*;
    use crate::tubecam::prep::Key;
    use crate::tubecam::spec::{Kind, Size};

    /// The flare buffer and the sums after one optics frame.
    fn flare_of(gpu: &Gpu, tc: &TubeCam) -> (Vec<u32>, [[f32; 4]; 3]) {
        let f = tc.flare.as_ref().unwrap();
        let host = Buf::new(gpu, f.size, vk::BufferUsageFlags::empty(), true);
        gpu.one_shot(|cmd| unsafe { gpu.device.cmd_copy_buffer(cmd, f.buffer, host.buffer, &[vk::BufferCopy::default().size(f.size)]) });
        let v = unsafe { std::slice::from_raw_parts(host.mapped as *const u32, (f.size / 4) as usize) }.to_vec();
        host.destroy(gpu);
        let g: &[[f32; 4]] = unsafe { std::slice::from_raw_parts(tc.glob.mapped as *const [f32; 4], 3) };
        (v, [g[0], g[1], g[2]])
    }

    /// The light in the tube (ray queries, llvmpipe will do): energy is kept
    /// (the layer takes no more than came: D ≤ A ≤ 1); a black patch a tenth
    /// of the picture high in a white field gets the datasheets' flare
    /// (Saticon 1 %, vidicon 5 %, of white, green tube, f/4); a bright spot
    /// in black lights a ring about it at the faceplate's halation radius
    /// (light sent back into the glass past the critical angle, totally
    /// reflected by the front: 2 t tan θc out). Run with --ignored.
    #[test]
    #[ignore]
    fn optics_keeps_energy_and_gives_the_flare() {
        let gpu = match Gpu::new(&[], &[]) {
            Ok(g) => g,
            Err(e) => {
                eprintln!("no Vulkan: {e}");
                return;
            }
        };
        let scan = std::env::var("FLARE_SCAN").is_ok();
        for (kind, want) in [(Kind::Saticon, 0.01), (Kind::Vidicon, 0.05)] {
          let made = Prepared::make(Key::new(kind, Size::One, 1.0));
          for diffuse in if scan { vec![0.0, made.spec.diffuse[1]] } else { vec![made.spec.diffuse[1]] } {
            let prep = Arc::new(Prepared { spec: Spec { diffuse: [diffuse; 3], ..made.spec }, setup: made.setup.clone(), tables: made.tables.clone(), wires: made.wires.clone(), ..made });
            let s = prep.spec;
            let req = Request { kind, size: Size::One, ray_share: 0.5, f_number: 4.0, ..Request::default() };
            let mut tc = TubeCam::new(&gpu);
            tc.prepare(&gpu, &prep, &req);
            tc.window = Some([0, 0, 8, 8]);
            tc.fixed_rays = Some(64);
            let (w, h) = (CELLS.0, CELLS.1);
            let lens = image(&gpu, w, h);
            let out = image(&gpu, 16, 16);
            tc.bind_images(&gpu, lens.view, (w, h), out.view);
            // white with a black square a tenth of the picture high in the middle
            let side = (h as f32 * 0.1).round() as u32;
            let (bx, by) = ((w - side) / 2, (h - side) / 2);
            upload(&gpu, &lens, w, h, |x, y| if x >= bx && x < bx + side && y >= by && y < by + side { [0.0; 3] } else { [1.0; 3] });
            let fr = FrameIn { req: &req, slice: (0.0, 0.5 / 59.94), fps: 59.94, ray_capacity: 1e9, render_ms: 0.0, late: false, lens_fields: 1.0, vcam: Camera::default(), view: Camera::default(), out_size: (16, 16), debug: Debug::default() };
            gpu.one_shot(|cmd| tc.record(&gpu, cmd, &fr));
            let (fl, g) = flare_of(&gpu, &tc);
            let rays = tc.rays_per_cell as f64;
            let cells = (w * h) as usize;
            for k in 0..3 {
                let (d, a) = (g[k][0] as f64, g[k][1] as f64);
                assert!(d > 0.3 && d <= a + 1e-6 && a <= 1.0, "{}: tube {k}: D {d} A {a}", s.name);
                // the patch's middle (cells; the lens picture's pixels are
                // the cells), and white well away from it
                let val = |cx: u32, cy: u32| {
                    // (the cell for picture pixel x is at tube x = −u W: mirrored)
                    let (tx, ty) = (w - 1 - cx, cy);
                    fl[k * cells + (ty * w + tx) as usize] as f64 / (FLARE_ONE * rays)
                };
                // (the patch's inner cells; white: a ring of cells from 1.5
                // to 2 patch sides out)
                let mut mid = 0.0;
                for cy in by + 2..by + side - 2 {
                    for cx in bx + 2..bx + side - 2 {
                        mid += val(cx, cy);
                    }
                }
                mid /= ((side - 4) * (side - 4)) as f64;
                let (mut white, mut nw) = (0.0, 0);
                for cy in 0..h {
                    for cx in 0..w {
                        let (dx, dy) = ((cx as f64 + 0.5 - w as f64 / 2.0).abs(), (cy as f64 + 0.5 - h as f64 / 2.0).abs());
                        let m = dx.max(dy) / side as f64;
                        if (1.5..2.0).contains(&m) {
                            white += val(cx, cy);
                            nw += 1;
                        }
                    }
                }
                white /= nw as f64;
                let flare = mid / (d + white);
                eprintln!("{} tube {k}: D {d:.3} A {a:.3}, flare in white {:.2} %, in the black patch {:.2} % of white", s.name, white / (d + white) * 100.0, flare * 100.0);
                if k == 1 && !scan {
                    assert!((flare - want).abs() < 0.35 * want, "{}: flare {flare} want {want}", s.name);
                }
            }
            // a bright spot in black: the ring
            upload(&gpu, &lens, w, h, |x, y| if (x as i32 - w as i32 / 2).abs() <= 1 && (y as i32 - h as i32 / 2).abs() <= 1 { [16.0; 3] } else { [0.0; 3] });
            let fr = FrameIn { slice: (0.0, 1.0 / 59.94), ..fr };
            gpu.one_shot(|cmd| tc.record(&gpu, cmd, &fr));
            let (fl, _) = flare_of(&gpu, &tc);
            // flare against the distance from the spot, per 0.4 mm
            let mut ring = [0.0f64; 24];
            let mut count = [0usize; 24];
            for cy in 0..h {
                for cx in 0..w {
                    let x = -0.5 * s.scan_w + (cx as f64 + 0.5) * s.scan_w / w as f64;
                    let y = -0.5 * s.scan_h + (cy as f64 + 0.5) * s.scan_h / h as f64;
                    let r = (x * x + y * y).sqrt();
                    let b = (r / 0.4e-3) as usize;
                    if b < 24 {
                        ring[b] += fl[cells + (cy * w + cx) as usize] as f64;
                        count[b] += 1;
                    }
                }
            }
            let prof: Vec<f64> = ring.iter().zip(&count).map(|(a, &n)| a / n.max(1) as f64).collect();
            let theta_c = (1.0 / s.n_glass).asin();
            let r_ring = 2.0 * s.faceplate * theta_c.tan();
            eprintln!("{}: halation radius {:.2} mm; flare by distance (0.4 mm bins): {:?}", s.name, r_ring * 1e3, prof.iter().map(|v| format!("{:.0}", v)).collect::<Vec<_>>());
            // the ring: more light at its radius than half way to it
            let at = |r: f64| prof[((r / 0.4e-3) as usize).min(23)];
            assert!(diffuse == 0.0 || at(r_ring * 1.05) > 2.0 * at(r_ring * 0.5), "no ring at {r_ring}");
            lens.destroy(&gpu);
            out.destroy(&gpu);
            tc.destroy(&gpu);
          }
        }
    }
}

#[cfg(test)]
mod overlay_tests {
    use super::tests::{fill, image};
    use super::*;
    use crate::tubecam::prep::Key;
    use crate::tubecam::spec::{Kind, Size};

    /// The debug view's lines land where the tube is: the virtual camera
    /// half a metre in front of the view, aimed at the screen; the tube
    /// behind its lens is drawn (its electrodes' colour in the picture,
    /// around where the lens's point projects), and nothing is drawn with
    /// the camera behind the view. Run with --ignored.
    #[test]
    #[ignore]
    fn overlay_draws_the_tube_where_it_is() {
        let gpu = match Gpu::new(&[], &[]) {
            Ok(g) => g,
            Err(e) => {
                eprintln!("no Vulkan: {e}");
                return;
            }
        };
        let prep = Arc::new(Prepared::make(Key::new(Kind::Saticon, Size::TwoThirds, 1.0)));
        let req = Request { kind: Kind::Saticon, size: Size::TwoThirds, ray_share: 0.0, detail: 1, ..Request::default() };
        let mut tc = TubeCam::new(&gpu);
        tc.prepare(&gpu, &prep, &req);
        tc.window = Some([0, 0, 8, 8]);
        let (w, h) = (160u32, 120u32);
        let lens = image(&gpu, 64, 48);
        let out = image(&gpu, w, h);
        tc.bind_images(&gpu, lens.view, (64, 48), out.view);
        let view = Camera::default();
        let count = |tc: &mut TubeCam, vcam: Camera| {
            fill(&gpu, &out, [0.0, 0.0, 0.0, 1.0]);
            let fr = FrameIn { req: &req, slice: (0.0, 0.5 / 59.94), fps: 59.94, ray_capacity: 0.0, render_ms: 0.0, late: false, lens_fields: 1.0, vcam, view, out_size: (w, h), debug: Debug { on: true, ..Debug::default() } };
            gpu.one_shot(|cmd| tc.record(&gpu, cmd, &fr));
            // read the picture back
            let host = Buf::new(&gpu, (w * h * 8) as u64, vk::BufferUsageFlags::empty(), true);
            gpu.one_shot(|cmd| unsafe {
                let r = vk::BufferImageCopy::default().image_subresource(vk::ImageSubresourceLayers { aspect_mask: vk::ImageAspectFlags::COLOR, mip_level: 0, base_array_layer: 0, layer_count: 1 }).image_extent(vk::Extent3D { width: w, height: h, depth: 1 });
                gpu.device.cmd_copy_image_to_buffer(cmd, out.image, vk::ImageLayout::GENERAL, host.buffer, &[r]);
            });
            let px = unsafe { std::slice::from_raw_parts(host.mapped as *const [u16; 4], (w * h) as usize) }.to_vec();
            host.destroy(&gpu);
            let lit: Vec<(u32, u32)> = (0..w * h).filter(|&i| px[i as usize][0] != 0 || px[i as usize][1] != 0).map(|i| (i % w, i / w)).collect();
            lit
        };
        let mut vcam = Camera { pos: Vec3::new(0.05, 0.0, 0.6), target: Vec3::ZERO, fov_y_deg: 30.0, roll_deg: 0.0 };
        let lit = count(&mut tc, vcam);
        // where the lens's point projects in the view
        let (vf, vr, vu) = view.basis();
        let d = vcam.pos - view.pos;
        let f = h as f32 * 0.5 / (view.fov_y_deg.to_radians() * 0.5).tan();
        let (px, py) = (w as f32 * 0.5 + f * d.dot(vr) / d.dot(vf), h as f32 * 0.5 - f * d.dot(vu) / d.dot(vf));
        let near = lit.iter().filter(|&&(x, y)| (x as f32 - px).abs() < 20.0 && (y as f32 - py).abs() < 20.0).count();
        eprintln!("{} pixels drawn, {near} within 20 px of the lens at ({px:.0}, {py:.0})", lit.len());
        assert!(near > 50, "{} drawn, {near} near the lens", lit.len());
        // behind the view: nothing
        vcam.pos = Vec3::new(0.0, 0.0, 2.5);
        let lit = count(&mut tc, vcam);
        assert!(lit.is_empty(), "{} drawn behind the view", lit.len());
        lens.destroy(&gpu);
        out.destroy(&gpu);
        tc.destroy(&gpu);
    }
}

#[cfg(test)]
mod picture_tests {
    use super::tests::{image, upload};
    use super::*;
    use crate::tubecam::prep::Key;
    use crate::tubecam::spec::{Kind, Size};

    /// A look at what the tubes read (for a person: writes the signal
    /// currents of the last two fields to $TUBE_PICTURE as raw f32, lines ×
    /// samples per tube, R G B, interlaced into frame rows): a test scene
    /// (white with a black patch, colour bars, a grey wedge, fine bars, a
    /// small bright spot) through a Saticon 2/3" with its optics, after the
    /// light has been on for a while. Run with --ignored.
    #[test]
    #[ignore]
    fn tube_picture_for_a_look() {
        let Ok(path) = std::env::var("TUBE_PICTURE") else { return };
        let gpu = match Gpu::new(&[], &[]) {
            Ok(g) => g,
            Err(e) => {
                eprintln!("no Vulkan: {e}");
                return;
            }
        };
        let kind = if std::env::var("TUBE_VIDICON").is_ok() { Kind::Vidicon } else { Kind::Saticon };
        let prep = Arc::new(Prepared::make(Key::new(kind, Size::TwoThirds, 1.0)));
        let req = Request { kind, size: Size::TwoThirds, ray_share: 0.5, detail: 2, f_number: 2.8, bias_na: 5.0, ..Request::default() };
        let mut tc = TubeCam::new(&gpu);
        tc.prepare(&gpu, &prep, &req);
        tc.fixed_rays = Some(32);
        let (w, h) = (320u32, 240u32);
        let lens = image(&gpu, w, h);
        let out = image(&gpu, 16, 16);
        tc.bind_images(&gpu, lens.view, (w, h), out.view);
        // the scene, scRGB (white 3.0 = 240 cd/m²)
        let white = 3.0f32;
        upload(&gpu, &lens, w, h, |x, y| {
            let (fx, fy) = (x as f32 / w as f32, y as f32 / h as f32);
            if fy < 0.3 {
                // colour bars
                let bars = [[1.0, 1.0, 1.0], [1.0, 1.0, 0.0], [0.0, 1.0, 1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0]];
                let c = bars[((fx * 8.0) as usize).min(7)];
                return [c[0] * white * 0.75, c[1] * white * 0.75, c[2] * white * 0.75];
            }
            if fy < 0.45 {
                // a grey wedge
                let g = fx * white;
                return [g, g, g];
            }
            if fy < 0.6 {
                // bars finer to the right: 50 to 400 TV lines
                let tvl = 50.0 + 350.0 * fx;
                let on = ((fx * tvl * 4.0 / 3.0 * 0.5).fract() < 0.5) as u32 as f32;
                return [on * white, on * white, on * white];
            }
            // white, a black patch a tenth high, a bright spot (16× white)
            let (dx, dy) = (fx - 0.3, fy - 0.8);
            if dx.abs() < 0.05 && dy.abs() < 0.05 {
                return [0.0; 3];
            }
            let (sx, sy) = ((fx - 0.75) * w as f32, (fy - 0.8) * h as f32);
            if sx * sx + sy * sy < 4.0 {
                return [16.0 * white; 3];
            }
            [white; 3]
        });
        let tf = 1.0 / req.scan.field_rate;
        let mut fields: Vec<Scanned> = Vec::new();
        for k in 0..6u64 {
            let fr = FrameIn { req: &req, slice: (0.0, tf), fps: 59.94, ray_capacity: 1e9, render_ms: 0.0, late: false, lens_fields: 1.0, vcam: Camera::default(), view: Camera::default(), out_size: (16, 16), debug: Debug::default() };
            gpu.one_shot(|cmd| tc.record(&gpu, cmd, &fr));
            fields.extend(tc.take(&gpu));
            eprintln!("frame {k}: {} fields", fields.len());
        }
        let n = fields.len();
        let (a, b) = (&fields[n - 2], &fields[n - 1]);
        let (lines, samples) = (a.lines as usize, a.samples as usize);
        let rows = 2 * lines;
        let mut img = vec![0.0f32; 3 * rows * samples];
        for f in [a, b] {
            let par = f.req.scan.row_parity[f.field as usize] as usize;
            for k in 0..3 {
                for l in 0..lines {
                    let row = 2 * l + par;
                    for si in 0..samples {
                        img[(k * rows + row) * samples + si] = f.current[(k * lines + l) * samples + si];
                    }
                }
            }
        }
        std::fs::write(&path, bytemuck::cast_slice(&img)).unwrap();
        let s = &prep.spec;
        eprintln!("{} rows × {samples} samples × 3 → {path}; band shares {:?}, rated white {} µA, black {:.4} µA", rows, s.band, s.white * 1e6, a.dark[0] * 1e6);
        lens.destroy(&gpu);
        out.destroy(&gpu);
        tc.destroy(&gpu);
    }
}

#[cfg(test)]
mod clock_tests {
    use super::*;

    /// NTSC as the CRTX's drive has it: 4 fsc samples a second, 238 875 a
    /// field, and the camera's field rate the standard's (fh / 262.5).
    fn ntsc() -> (f64, f64, f64) {
        let fs = 4.0 * 315e6 / 88.0;
        let fh = 2.0 * 315e6 / 88.0 / 455.0;
        (fs, fs / 238_875.0, 1.0 / (fh / 262.5))
    }

    /// The frames' slices as the drive cuts them (lib.rs `take`): a cursor
    /// in samples, far into the stream, on by `slot` samples a frame (times
    /// `mul(k)` slots: 0 none drawn, 2 a late frame), the slice its seconds
    /// (to / fs − from / fs).
    fn slices(fs: f64, start: f64, slot: f64, frames: usize, mul: impl Fn(usize) -> f64) -> Vec<f64> {
        let mut cursor = start;
        (0..frames)
            .map(|k| {
                let from = cursor;
                cursor = from + mul(k) * slot;
                cursor / fs - from / fs
            })
            .collect()
    }

    /// Every field starts in one frame, is touched from then on in the frames
    /// that follow it without a gap (but frames that drew nothing; at most
    /// three a frame, the slots of the target's uniforms) and ends in one,
    /// the last it is touched in; the fields read (ended) are each read
    /// once, in order, without a gap.
    fn check(frames: &[(f64, f64, FrameFields)], what: &str) -> Vec<u64> {
        use std::collections::HashMap;
        let mut started: HashMap<u64, usize> = HashMap::new();
        let mut last_touched: HashMap<u64, usize> = HashMap::new();
        let mut ended: Vec<u64> = Vec::new();
        for (k, (t0, t1, f)) in frames.iter().enumerate() {
            assert!(t1 >= t0 && f.touched.len() <= 3, "{what}: frame {k}: {t0} {t1} {f:?}");
            if k > 0 {
                assert_eq!(*t0, frames[k - 1].1, "{what}: frame {k} does not follow on");
            }
            for &n in &f.starting {
                assert!(started.insert(n, k).is_none(), "{what}: field {n} started twice (frame {k})");
                assert!(f.touched.contains(&n), "{what}: field {n} started untouched (frame {k})");
            }
            for &n in &f.touched {
                let s = *started.get(&n).unwrap_or_else(|| panic!("{what}: field {n} touched before it started (frame {k})"));
                if let Some(&l) = last_touched.get(&n) {
                    let empty = frames[l + 1..k].iter().all(|f| f.1 == f.0);
                    assert!(empty, "{what}: field {n} touched with a gap (frames {l}, {k})");
                } else {
                    assert_eq!(s, k, "{what}: field {n} first touched after its start");
                }
                last_touched.insert(n, k);
                // (read in order without a gap: those up to the last read are)
                assert!(ended.last().is_none_or(|&p| n > p), "{what}: field {n} touched after it was read (frame {k})");
            }
            for &n in &f.ending {
                assert!(f.touched.contains(&n), "{what}: field {n} ends untouched (frame {k})");
                if let Some(&p) = ended.last() {
                    assert_eq!(n, p + 1, "{what}: field {n} read after {p} (frame {k})");
                }
                ended.push(n);
            }
        }
        ended
    }

    fn run(clock: &mut CamClock, tf: f64, lens: &[f64]) -> Vec<(f64, f64, FrameFields)> {
        lens.iter().map(|&len| clock.frame(len, tf)).collect()
    }

    /// The hiccup logs of v0.8.123: the CRT drawing one field of the stream
    /// a frame, the camera at the stream's field rate, far into the stream.
    /// The camera reads one field each frame, every field once (before,
    /// the frames ended on the fields' boundaries and the rounding of the
    /// clock decided: runs of fields not read, others twice).
    #[test]
    fn the_camera_reads_each_field_once_one_a_frame() {
        let (fs, field_rate, tf) = ntsc();
        for start in [0.0, 1.234e9 + 0.37, 3.7e10, 9.87654321e11 + 17.0] {
            let lens = slices(fs, start, fs / field_rate, 100_000, |_| 1.0);
            let mut clock = CamClock::default();
            let frames = run(&mut clock, tf, &lens);
            let ended = check(&frames, &format!("from {start}"));
            // (the first frame ends the part field the clock started in: not read)
            assert!(frames[0].2.ending.is_empty(), "{:?}", frames[0]);
            for (k, f) in frames.iter().enumerate().skip(1) {
                assert_eq!(f.2.ending.len(), 1, "from {start}: frame {k}: {f:?}");
            }
            assert_eq!(ended.first(), Some(&1));
            assert_eq!(ended.len(), 100_000 - 1);
        }
    }

    /// Whatever the frames: the CRT's own rate apart from the stream's (60
    /// frames a second), slow motion, late frames (two fields at once),
    /// frames that drew nothing, the camera's fields beginning with the
    /// frames (phase 0: the edge) or between them, PAL: every field still
    /// starts once and is read once, in order.
    #[test]
    fn the_camera_reads_each_field_once_whatever_the_frames() {
        let (fs, field_rate, tf) = ntsc();
        let pal = (17_734_475.0, 50.0);
        let mut rng = 12345u64;
        let mut rnd = move || {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (rng >> 33) as f64 / (1u64 << 31) as f64
        };
        let odd: Vec<f64> = (0..20_000).map(|_| rnd()).collect();
        for phase in [0.0, CLOCK_PHASE, 0.5, 0.99] {
            for (fs, field_rate, tf, name) in [(fs, field_rate, tf, "NTSC"), (pal.0, pal.1, 1.0 / pal.1, "PAL")] {
                for (fps, speed) in [(field_rate, 1.0), (60.0, 1.0), (field_rate, 0.1), (field_rate, 0.5), (165.0, 1.0)] {
                    let slot = fs / fps * speed;
                    let cases: [(&str, Box<dyn Fn(usize) -> f64>); 2] = [
                        ("steady", Box::new(|_| 1.0)),
                        // (a frame in 20 late, one in 30 drew nothing)
                        ("uneven", Box::new(|k: usize| if odd[k] < 0.05 { 2.0 } else if odd[k] > 0.967 { 0.0 } else { 1.0 })),
                    ];
                    for (case, mul) in cases.iter() {
                        let lens = slices(fs, 3.7e10 + 0.5, slot, 20_000, mul);
                        let mut clock = CamClock { phase, ..CamClock::default() };
                        let frames = run(&mut clock, tf, &lens);
                        let what = format!("{name}, phase {phase}, {fps} frames a second at {speed}×, {case}");
                        let ended = check(&frames, &what);
                        // (all the time scanned is in fields read, but the
                        // part field the clock started in and the one it is in)
                        let scanned = frames.last().unwrap().1 / tf;
                        assert!((ended.len() as f64 - scanned).abs() <= 2.0, "{what}: {} fields read in {scanned} fields' time", ended.len());
                    }
                }
            }
        }
    }

    /// The edges: a frame starting on a boundary, ending on one, longer
    /// than two fields by a rounding (ends where a fourth field would
    /// start), nothing drawn, no field rate.
    #[test]
    fn frame_fields_at_the_edges() {
        let tf = 0.02;
        let (t1, f) = frame_fields(2.0 * tf, 3.0 * tf, tf);
        assert_eq!((t1, f.touched.clone(), f.starting.clone(), f.ending.clone()), (3.0 * tf, vec![2], vec![2], vec![2]));
        let (t1, f) = frame_fields(2.5 * tf, 4.5 * tf, tf);
        assert_eq!((t1, f.touched.clone(), f.starting.clone(), f.ending.clone()), (4.5 * tf, vec![2, 3, 4], vec![3, 4], vec![2, 3]));
        let over = 2.0 * tf + 2.0 * tf + 1e-12;
        let (t1, f) = frame_fields(2.0 * tf - 1e-12, over, tf);
        assert_eq!((t1, f.touched.len()), (4.0 * tf, 3), "{f:?}");
        assert_eq!(frame_fields(0.1, 0.1, tf).0, 0.1);
        assert!(frame_fields(0.1, 0.1, tf).1.touched.is_empty());
        assert_eq!(frame_fields(0.1, 0.2, f64::INFINITY), (0.2, FrameFields::default()));
        assert_eq!(frame_fields(0.1, f64::NAN, tf).0, 0.1);
    }
}

#[cfg(test)]
mod governor_tests {
    use super::*;

    /// The optics keep the frame rate: with a 16.7 ms frame, 10 ms of the
    /// rest and 0.01 ms a ray a cell, they settle at (0.75 × 16.7 − 10) /
    /// 0.01 ≈ 251 rays a cell, under the share's 8.3 ms (834) and the rays'
    /// cap; with no time left, the least; falling at most by half a frame
    /// (at once after a late frame), rising by a quarter.
    #[test]
    fn optics_get_the_time_the_frame_has_left() {
        let (p, cost) = (1000.0 / 59.94, 0.01);
        let mut r = 64;
        for _ in 0..40 {
            r = rays_for(r, 4000.0, p, 10.0, 0.5, cost, false);
        }
        let want = (FRAME_SHARE * p - 10.0) / cost;
        assert!((r as f64 - want).abs() <= 1.0, "{r} {want}");
        // an emptier frame: the share caps it
        for _ in 0..40 {
            r = rays_for(r, 4000.0, p, 1.0, 0.5, cost, false);
        }
        assert_eq!(r as f64, (0.5 * p / cost).round());
        // the rays' cap
        assert_eq!(rays_for(r, 100.0, p, 1.0, 0.5, cost, false), (r / 2).max(100));
        // a late frame: half at once, though there is time
        assert_eq!(rays_for(r, 4000.0, p, 1.0, 0.5, cost, true), r / 2);
        // no time left: down by half a frame to the least
        let mut n = 0;
        while r > RAYS_MIN {
            let next = rays_for(r, 4000.0, p, 20.0, 0.5, cost, false);
            assert!(next as f64 >= (r as f64 / 2.0).floor());
            r = next;
            n += 1;
        }
        assert!(n <= 8, "{n} frames to the least");
        // up by a quarter at most
        assert!(rays_for(100, 4000.0, p, 0.0, 0.5, cost, false) <= 125);
    }
}
