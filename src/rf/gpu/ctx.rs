//! The RF tracer's own GPU device (design D6): a wgpu Instance / Adapter / Device / Queue of its
//! own, never the UI's (egui renders on whatever it chose; nothing is shared), used only from
//! the RF worker threads. Pipelines for both variants and the H kernel are built at creation
//! inside error scopes, then self-tested against the CPU reference (D6.3: naga 30 can emit an
//! invalid ray-query pipeline that no error scope reports; a wrong result is the only symptom).
//!
//! Adapter choice: discrete before integrated GPUs, an adapter with ray query before one
//! without, Vulkan before DX12 before Metal. Software adapters (lavapipe / llvmpipe, WARP) only
//! when asked (`soft`: a forced backend or the tests): under Auto they would run the trace on
//! the CPU cores without the CPU tracer's thread cap. wgpu 30 offers ray query on Vulkan
//! (VK_KHR_ray_query) and on DX12 (raytracing tier 1.1 and shader model 6.5, which needs DXC:
//! `dxcompiler.dll` on the PATH — with the default FXC there is no ray query on DX12), not on
//! Metal. So on Windows + NVIDIA, Auto takes Vulkan's ray query; DX12 is used for ray query only
//! where Vulkan has none, and for the compute variant where only DX12 exists.

use super::engine::GpuEngine;
use crate::rf::physics::Material;
use crate::rf::scene::{Block, Geometry, Scene, Wall};
use crate::rf::trace_cpu::{cpu_leg, CpuEngine, Engine, Leg, LegOut, Root, TraceParams, TreeRoot};
use crate::rf::{C64, V2};
use eframe::wgpu;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

thread_local! {
    /// (P7) This thread's GPU errors go to its own error scopes (`Ctx::scoped_job`): `check`
    /// then leaves the shared uncaptured slot to the threads that report through it.
    static SCOPED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The two GPU tracer variants (same kernels, different cast).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    /// ray query on the RT cores
    Rt,
    /// compute grid / brute force
    Grid,
}

impl Variant {
    pub fn label(self) -> &'static str {
        match self {
            Variant::Rt => "ray query",
            Variant::Grid => "compute grid",
        }
    }
    fn ix(self) -> usize {
        self as usize
    }
}

/// Pipelines of one variant.
pub struct Pipes {
    pub trace_bgl: wgpu::BindGroupLayout,
    pub ctl_bgl: wgpu::BindGroupLayout,
    pub legs_bgl: wgpu::BindGroupLayout,
    pub k_ctl: wgpu::ComputePipeline,
    pub k_cast: wgpu::ComputePipeline,
    pub k_adj: wgpu::ComputePipeline,
    pub k_bnd: wgpu::ComputePipeline,
    pub k_spawn: wgpu::ComputePipeline,
    pub k_coll: wgpu::ComputePipeline,
    pub k_seqs: wgpu::ComputePipeline,
    pub k_legs: wgpu::ComputePipeline,
}

/// The H kernel's pipeline.
pub struct HPipe {
    pub bgl: wgpu::BindGroupLayout,
    pub k_h: wgpu::ComputePipeline,
}

pub(crate) const COMMON: &str = include_str!("common.wgsl");
const CAST_RT: &str = include_str!("cast_rt.wgsl");
const CAST_GRID: &str = include_str!("cast_grid.wgsl");
const TRACE: &str = include_str!("trace.wgsl");
const LEGS: &str = include_str!("legs.wgsl");
const LEGS_RT: &str = include_str!("legs_rt.wgsl");
const LEGS_GRID: &str = include_str!("legs_grid.wgsl");
const HK: &str = include_str!("h.wgsl");

/// Waits for GPU work at most this long (a hung device is then treated as lost).
const TIMEOUT: Duration = Duration::from_secs(30);

pub struct Ctx {
    pub info: wgpu::AdapterInfo,
    /// a software adapter (lavapipe, WARP)
    pub soft: bool,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    /// the device has ray query enabled
    pub rq: bool,
    /// largest storage binding (bytes)
    pub max_binding: u64,
    pipes: [Option<Pipes>; 2],
    pub hk: Option<HPipe>,
    /// (P5) the heatmap raster pipelines (RGBA32F additive blending when the device has
    /// FLOAT32_BLENDABLE, else fixed-point atomics)
    pub heat: Option<super::heat::HeatPipe>,
    /// (P7) the convolution's pipelines, why they are unusable (None: usable), its buffers
    pub conv: Option<super::conv::ConvPipe>,
    conv_state: Mutex<Option<String>>,
    pub conv_cache: Mutex<super::conv::Cache>,
    /// FLOAT32_BLENDABLE enabled (optional feature)
    pub blend32: bool,
    /// TIMESTAMP_QUERY enabled (optional; P7's GPU timing hook)
    pub timestamps: bool,
    /// per variant: why it is unusable (None: self-test passed); the H kernel likewise
    state: Mutex<([Option<String>; 2], Option<String>)>,
    /// (P5) why the heatmap pipeline is unusable (None: usable; its self-test runs at first use)
    heat_state: Mutex<(Option<String>, bool)>,
    lost: Arc<AtomicBool>,
    lost_why: Arc<Mutex<Option<String>>>,
    uncaptured: Arc<Mutex<Option<String>>>,
    /// one job on the device at a time (memory, error attribution)
    pub run: Mutex<()>,
    /// creation + self-test time, ms
    pub ms_start: f64,
    /// (P7) GPU time of the timed passes so far (TIMESTAMP_QUERY), ns; wall time spent waiting
    /// for the GPU (the duty estimate where the device has no timestamps), ns
    pub gpu_ns: std::sync::atomic::AtomicU64,
    pub wait_ns: std::sync::atomic::AtomicU64,
    /// ns per timestamp tick
    pub ts_period: f64,
    /// (P7) measured GPU cost per unit of work of each split kernel (ns per record / leg /
    /// pair-bin…, mean of the last measurements): submissions are cut to `budget::SUBMIT_NS`
    cost: Mutex<std::collections::HashMap<&'static str, f64>>,
}

/// (P7) Timestamps of one GPU job (design D6.5): every timed pass writes its begin / end into a
/// query set, resolved after the job's last pass; `collect` (after the job's readback, so the
/// GPU is done) adds the intervals to the context's GPU time, the governor's profile and the
/// per-unit costs the submissions are split by. A device without TIMESTAMP_QUERY times nothing
/// (the duty then comes from the wall time spent waiting, `Ctx::wait_ns`).
pub struct Ts {
    qs: Option<wgpu::QuerySet>,
    cap: u32,
    used: std::cell::Cell<u32>,
    /// per pass pair: label, units of work
    labels: std::cell::RefCell<Vec<(&'static str, f64)>>,
    buf: Option<wgpu::Buffer>,
}

impl Ts {
    /// Begin / end writes for one compute pass (None: no timestamps, or the set is full).
    pub fn cw(&self, label: &'static str, units: f64) -> Option<wgpu::ComputePassTimestampWrites<'_>> {
        let i = self.slot(label, units)?;
        Some(wgpu::ComputePassTimestampWrites { query_set: self.qs.as_ref()?, beginning_of_pass_write_index: Some(i), end_of_pass_write_index: Some(i + 1) })
    }
    /// The same for a render pass.
    pub fn rw(&self, label: &'static str, units: f64) -> Option<wgpu::RenderPassTimestampWrites<'_>> {
        let i = self.slot(label, units)?;
        Some(wgpu::RenderPassTimestampWrites { query_set: self.qs.as_ref()?, beginning_of_pass_write_index: Some(i), end_of_pass_write_index: Some(i + 1) })
    }
    fn slot(&self, label: &'static str, units: f64) -> Option<u32> {
        self.qs.as_ref()?;
        let i = self.used.get();
        if i + 2 > self.cap {
            return None;
        }
        self.used.set(i + 2);
        self.labels.borrow_mut().push((label, units));
        Some(i)
    }
    /// Resolve the written timestamps (into the last encoder of the job).
    pub fn resolve(&self, enc: &mut wgpu::CommandEncoder) {
        if let (Some(q), Some(b)) = (&self.qs, &self.buf) {
            let n = self.used.get();
            if n > 0 {
                enc.resolve_query_set(q, 0..n, b, 0);
            }
        }
    }
}

/// (P7, tests) Parts of this many units in every split GPU job (0: measured, as in the app).
pub static SPLIT_FOR_TEST: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// A compute pass, timed when `ts` has room (`Ts::cw`).
pub fn cpass<'e>(enc: &'e mut wgpu::CommandEncoder, ts: Option<&Ts>, label: &'static str, units: f64) -> wgpu::ComputePass<'e> {
    let tw = ts.and_then(|t| t.cw(label, units));
    enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some(label), timestamp_writes: tw })
}

/// Minimal executor for wgpu's futures (they resolve on the native backends without an event
/// loop; no pollster in the library).
pub fn block_on<F: std::future::Future>(f: F) -> F::Output {
    use std::task::{Context, Poll, Wake, Waker};
    struct T(std::thread::Thread);
    impl Wake for T {
        fn wake(self: Arc<Self>) {
            self.0.unpark()
        }
    }
    let waker = Waker::from(Arc::new(T(std::thread::current())));
    let mut cx = Context::from_waker(&waker);
    let mut f = std::pin::pin!(f);
    loop {
        match f.as_mut().poll(&mut cx) {
            Poll::Ready(v) => return v,
            Poll::Pending => std::thread::park_timeout(Duration::from_millis(1)),
        }
    }
}

fn type_rank(t: wgpu::DeviceType) -> u32 {
    match t {
        wgpu::DeviceType::DiscreteGpu => 0,
        wgpu::DeviceType::IntegratedGpu => 1,
        wgpu::DeviceType::VirtualGpu => 2,
        wgpu::DeviceType::Other => 3,
        wgpu::DeviceType::Cpu => 4,
    }
}
fn api_rank(b: wgpu::Backend) -> u32 {
    match b {
        wgpu::Backend::Vulkan => 0,
        wgpu::Backend::Dx12 => 1,
        wgpu::Backend::Metal => 2,
        _ => 3,
    }
}

impl Ctx {
    /// The best adapter's context (see the module doc), self-tested. `soft`: software adapters
    /// allowed.
    pub fn create(soft: bool) -> Result<Ctx, String> {
        let t0 = std::time::Instant::now();
        let backends = wgpu::Backends::VULKAN | wgpu::Backends::DX12 | wgpu::Backends::METAL;
        let inst = wgpu::Instance::new(wgpu::InstanceDescriptor { backends, ..wgpu::InstanceDescriptor::new_without_display_handle() });
        let mut ads: Vec<wgpu::Adapter> = block_on(inst.enumerate_adapters(backends));
        ads.retain(|a| soft || a.get_info().device_type != wgpu::DeviceType::Cpu);
        let rq = |a: &wgpu::Adapter| a.features().contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY);
        ads.sort_by_key(|a| {
            let i = a.get_info();
            (type_rank(i.device_type), !rq(a) as u32, api_rank(i.backend))
        });
        let Some(first) = ads.first() else {
            return Err(if soft { "no GPU adapter" } else { "no hardware GPU adapter (software rasterisers are used only when a GPU tracer is chosen explicitly)" }.into());
        };
        let mut best = Ctx::on_adapter(first)?;
        if best.usable(Variant::Rt).is_err() {
            // ray query missing or failing here: the same GPU through another API
            let name = best.info.name.clone();
            for a in ads.iter().skip(1).filter(|a| a.get_info().name == name && rq(a)) {
                if let Ok(c) = Ctx::on_adapter(a) {
                    if c.usable(Variant::Rt).is_ok() {
                        best = c;
                        break;
                    }
                }
            }
        }
        best.ms_start = t0.elapsed().as_secs_f64() * 1e3;
        Ok(best)
    }

    fn on_adapter(a: &wgpu::Adapter) -> Result<Ctx, String> {
        let info = a.get_info();
        let al = a.limits();
        let want_rq = a.features().contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY);
        // optional features (P5 / P7): float32 blending for the heatmap target, timestamps
        let opt = a.features() & (wgpu::Features::FLOAT32_BLENDABLE | wgpu::Features::TIMESTAMP_QUERY);
        let req = |rq: bool| {
            let mut lim = wgpu::Limits::default();
            if rq {
                lim = lim.using_acceleration_structure_values(al.clone());
            }
            lim.max_storage_buffer_binding_size = al.max_storage_buffer_binding_size.min(1 << 30);
            lim.max_buffer_size = al.max_buffer_size.min(1 << 30);
            block_on(a.request_device(&wgpu::DeviceDescriptor {
                label: Some("rf tracer"),
                required_features: opt | if rq { wgpu::Features::EXPERIMENTAL_RAY_QUERY } else { wgpu::Features::empty() },
                required_limits: lim,
                // SAFETY: wgpu's experimental ray-query API (design D6.2); its known defect
                // (naga's ray query in a loop) is avoided in the shaders and caught by the self-test
                experimental_features: if rq { unsafe { wgpu::ExperimentalFeatures::enabled() } } else { wgpu::ExperimentalFeatures::disabled() },
                memory_hints: wgpu::MemoryHints::Performance,
                trace: Default::default(),
            }))
        };
        let (rq, (device, queue)) = match want_rq.then(|| req(true)) {
            Some(Ok(dq)) => (true, dq),
            _ => (false, req(false).map_err(|e| format!("{}: device: {e}", info.name))?),
        };
        let lost = Arc::new(AtomicBool::new(false));
        let lost_why = Arc::new(Mutex::new(None));
        {
            let (l, w) = (lost.clone(), lost_why.clone());
            device.set_device_lost_callback(move |r, m| {
                l.store(true, Ordering::SeqCst);
                *w.lock().unwrap_or_else(|e| e.into_inner()) = Some(format!("{r:?} {m}"));
            });
        }
        let uncaptured = Arc::new(Mutex::new(None));
        {
            let u = uncaptured.clone();
            device.on_uncaptured_error(Arc::new(move |e: wgpu::Error| {
                if std::env::var_os("RF_GPU_DEBUG").is_some() {
                    use std::io::Write;
                    let _ = writeln!(std::io::stderr(), "[gpu] uncaptured error on thread {:?}: {e}", std::thread::current().name());
                }
                let mut g = u.lock().unwrap_or_else(|e| e.into_inner());
                if g.is_none() {
                    *g = Some(e.to_string());
                }
            }));
        }
        let max_binding = device.limits().max_storage_buffer_binding_size.min(device.limits().max_buffer_size);
        let soft = info.device_type == wgpu::DeviceType::Cpu;
        let mut st: [Option<String>; 2] = [None, None];
        let grid = build_pipes(&device, Variant::Grid);
        let rt = if rq { build_pipes(&device, Variant::Rt) } else { Err("not offered by this adapter / API".into()) };
        let hk = build_h(&device);
        let blend32 = device.features().contains(wgpu::Features::FLOAT32_BLENDABLE);
        let timestamps = device.features().contains(wgpu::Features::TIMESTAMP_QUERY);
        // (fragment-stage storage writes: the heatmap's fixed-point fallback without float blending)
        let frag_atomics = a.get_downlevel_capabilities().flags.contains(wgpu::DownlevelFlags::FRAGMENT_WRITABLE_STORAGE);
        let heat = super::heat::build(&device, blend32, frag_atomics);
        let conv = super::conv::build(&device);
        let conv_st = conv.as_ref().err().cloned();
        let pipes = [
            match rt {
                Ok(p) => Some(p),
                Err(e) => {
                    st[0] = Some(e);
                    None
                }
            },
            match grid {
                Ok(p) => Some(p),
                Err(e) => {
                    st[1] = Some(e);
                    None
                }
            },
        ];
        let hst = hk.as_ref().err().cloned();
        let heat_st = heat.as_ref().err().cloned();
        let ts_period = if timestamps { queue.get_timestamp_period() as f64 } else { 0.0 };
        let ctx = Ctx { info, soft, device, queue, rq, max_binding, pipes, hk: hk.ok(), heat: heat.ok(), conv: conv.ok(), conv_state: Mutex::new(conv_st), conv_cache: Mutex::new(Default::default()), blend32, timestamps, state: Mutex::new((st, hst)), heat_state: Mutex::new((heat_st, false)), lost, lost_why, uncaptured, run: Mutex::new(()), ms_start: 0.0, gpu_ns: Default::default(), wait_ns: Default::default(), ts_period, cost: Mutex::new(Default::default()) };
        for v in [Variant::Rt, Variant::Grid] {
            if ctx.usable(v).is_ok() {
                if let Err(e) = ctx.selftest(v) {
                    ctx.disable(v, &format!("self-test failed: {e}"));
                }
            }
        }
        if ctx.hk.is_some() {
            if let Err(e) = super::hk::selftest(&ctx) {
                ctx.state.lock().unwrap_or_else(|e| e.into_inner()).1 = Some(format!("self-test failed: {e}"));
            }
        }
        Ok(ctx)
    }

    pub fn pipes(&self, v: Variant) -> Result<&Pipes, String> {
        self.pipes[v.ix()].as_ref().ok_or_else(|| format!("{} pipelines missing", v.label()))
    }
    pub fn is_lost(&self) -> bool {
        self.lost.load(Ordering::SeqCst)
    }
    /// Mark the device lost (a hang, an error the backend cannot recover from).
    pub fn mark_lost(&self, why: &str) {
        self.lost.store(true, Ordering::SeqCst);
        let mut w = self.lost_why.lock().unwrap_or_else(|e| e.into_inner());
        if w.is_none() {
            *w = Some(why.to_string());
        }
    }
    pub fn lost_reason(&self) -> Option<String> {
        self.lost_why.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
    /// Can this variant be used (device alive, pipelines built, self-test passed)?
    pub fn usable(&self, v: Variant) -> Result<(), String> {
        if self.is_lost() {
            return Err(format!("device lost ({})", self.lost_reason().unwrap_or_default()));
        }
        match &self.state.lock().unwrap_or_else(|e| e.into_inner()).0[v.ix()] {
            Some(e) => Err(e.clone()),
            None => Ok(()),
        }
    }
    pub fn h_usable(&self) -> Result<(), String> {
        if self.is_lost() {
            return Err("device lost".into());
        }
        match &self.state.lock().unwrap_or_else(|e| e.into_inner()).1 {
            Some(e) => Err(e.clone()),
            None if self.hk.is_none() => Err("H kernel missing".into()),
            None => Ok(()),
        }
    }
    /// Can the heatmap raster be used (device alive, pipeline built, its first-use self-test not
    /// failed)?
    pub fn heat_usable(&self) -> Result<(), String> {
        if self.is_lost() {
            return Err("device lost".into());
        }
        match &self.heat_state.lock().unwrap_or_else(|e| e.into_inner()).0 {
            Some(e) => Err(e.clone()),
            None if self.heat.is_none() => Err("heatmap pipeline missing".into()),
            None => Ok(()),
        }
    }
    /// (P7) Can the convolution run here (device alive, pipelines built, no failure)?
    pub fn conv_usable(&self) -> Result<&super::conv::ConvPipe, String> {
        if self.is_lost() {
            return Err("device lost".into());
        }
        if let Some(e) = &*self.conv_state.lock().unwrap_or_else(|e| e.into_inner()) {
            return Err(e.clone());
        }
        self.conv.as_ref().ok_or_else(|| "convolution pipelines missing".into())
    }
    pub fn disable_conv(&self, why: &str) {
        let mut s = self.conv_state.lock().unwrap_or_else(|e| e.into_inner());
        if s.is_none() {
            *s = Some(why.to_string());
        }
    }
    pub fn disable_heat(&self, why: &str) {
        let mut s = self.heat_state.lock().unwrap_or_else(|e| e.into_inner());
        if s.0.is_none() {
            s.0 = Some(why.to_string());
        }
    }
    /// The heatmap self-test has run (and passed): `heat::render` checks this once.
    pub fn heat_tested(&self) -> bool {
        self.heat_state.lock().unwrap_or_else(|e| e.into_inner()).1
    }
    pub fn set_heat_tested(&self) {
        self.heat_state.lock().unwrap_or_else(|e| e.into_inner()).1 = true;
    }
    pub fn disable(&self, v: Variant, why: &str) {
        let mut s = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if s.0[v.ix()].is_none() {
            s.0[v.ix()] = Some(why.to_string());
        }
    }
    pub fn disable_h(&self, why: &str) {
        let mut s = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if s.1.is_none() {
            s.1 = Some(why.to_string());
        }
    }
    /// Device alive and no uncaptured error since the last check.
    pub fn check(&self) -> Result<(), String> {
        if self.is_lost() {
            return Err(format!("device lost ({})", self.lost_reason().unwrap_or_default()));
        }
        if SCOPED.with(|s| s.get()) {
            return Ok(());
        }
        if let Some(e) = self.uncaptured.lock().unwrap_or_else(|e| e.into_inner()).take() {
            return Err(format!("GPU error: {e}"));
        }
        Ok(())
    }

    /// A buffer with these contents (at least 16 bytes, padded to 4).
    pub fn buffer_init(&self, label: &str, data: &[u8], usage: wgpu::BufferUsages) -> wgpu::Buffer {
        let size = (data.len() as u64).max(16).next_multiple_of(4);
        let b = self.device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size, usage: usage | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        if !data.is_empty() {
            let n = data.len() & !3;
            if n > 0 {
                self.queue.write_buffer(&b, 0, &data[..n]);
            }
            if n < data.len() {
                let mut t = [0u8; 4];
                t[..data.len() - n].copy_from_slice(&data[n..]);
                self.queue.write_buffer(&b, n as u64, &t);
            }
        }
        b
    }

    fn wait(&self, idx: wgpu::SubmissionIndex) -> Result<(), String> {
        let t0 = std::time::Instant::now();
        let r = self.device.poll(wgpu::PollType::Wait { submission_index: Some(idx), timeout: Some(TIMEOUT) });
        let waited = t0.elapsed().as_nanos() as u64;
        self.wait_ns.fetch_add(waited, Ordering::Relaxed);
        if !self.timestamps {
            // (no timestamps: the wall time waited for the GPU is its duty estimate)
            self.report_gpu(waited as f64);
        }
        match r {
            Ok(_) => self.check(),
            Err(e) => {
                if std::env::var_os("RF_GPU_DEBUG").is_some() {
                    use std::io::Write;
                    let _ = writeln!(std::io::stderr(), "[gpu] wait failed on {:?}: {e}", std::thread::current().name());
                }
                let m = format!("GPU wait failed: {e}");
                self.mark_lost(&m);
                Err(m)
            }
        }
    }

    pub fn submit_wait(&self, cmd: wgpu::CommandBuffer) -> Result<(), String> {
        let i = self.submit("submit_wait", cmd);
        self.wait(i)
    }

    /// (P7) A GPU job that runs beside the run lock's holders (the convolution thread: its
    /// ≤ 2 ms parts interleave with the tracer's and the heatmap's, design D6.5): its errors are
    /// caught in this thread's own error scopes (wgpu's are thread-local), so they are neither
    /// taken from nor left in the shared uncaptured slot of the jobs under the lock.
    pub fn scoped_job<T>(&self, f: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
        let s1 = self.device.push_error_scope(wgpu::ErrorFilter::Validation);
        let s2 = self.device.push_error_scope(wgpu::ErrorFilter::Internal);
        let s3 = self.device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
        let was = SCOPED.with(|s| s.replace(true));
        let r = f();
        SCOPED.with(|s| s.set(was));
        let e3 = block_on(s3.pop());
        let e2 = block_on(s2.pop());
        let e1 = block_on(s1.pop());
        match (e1.or(e2).or(e3), r) {
            (Some(e), _) => Err(format!("GPU error: {e}")),
            (None, r) => r,
        }
    }

    /// Every RF submission (`RF_GPU_DEBUG=2`: logged with its index, thread and whether the run
    /// lock is held — by anyone: `try_lock` fails).
    pub fn submit(&self, what: &str, cmd: wgpu::CommandBuffer) -> wgpu::SubmissionIndex {
        let dbg = std::env::var("RF_GPU_DEBUG").is_ok_and(|v| v == "2");
        let locked = dbg && self.run.try_lock().is_err();
        let i = self.queue.submit([cmd]);
        if dbg {
            use std::io::Write;
            let _ = writeln!(std::io::stderr(), "[gpu] submit {what} → {i:?} on {:?} (run lock held: {locked})", std::thread::current().name());
        }
        i
    }

    /// Copy `size` bytes of `src` from `off` to the host (waits for every submission before).
    pub fn read(&self, src: &wgpu::Buffer, off: u64, size: u64) -> Result<Vec<u8>, String> {
        let size = size.max(4).next_multiple_of(4);
        let rb = self.device.create_buffer(&wgpu::BufferDescriptor { label: Some("rf readback"), size, usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(src, off, &rb, 0, size);
        let i = self.submit("read", enc.finish());
        let done: Arc<Mutex<Option<Result<(), String>>>> = Arc::new(Mutex::new(None));
        let d2 = done.clone();
        rb.slice(..).map_async(wgpu::MapMode::Read, move |r| *d2.lock().unwrap_or_else(|e| e.into_inner()) = Some(r.map_err(|e| e.to_string())));
        self.wait(i)?;
        match done.lock().unwrap_or_else(|e| e.into_inner()).take() {
            Some(Ok(())) => {}
            Some(Err(e)) => return Err(format!("readback: {e}")),
            None => return Err("readback did not complete".into()),
        }
        let v = rb.slice(..).get_mapped_range().map_err(|e| format!("readback: {e}"))?.to_vec();
        rb.unmap();
        Ok(v)
    }

    /// The rqtest scene and more (design D6.3): a room of concrete walls with gaps, a glass
    /// partition, a metal block, a free wall end; one TX tree of 512 rays (3 reflections, 2
    /// transmissions, boundary rays) and 600 legs, against the CPU reference.
    fn selftest(&self, v: Variant) -> Result<(), String> {
        let geo = selftest_geometry();
        let p = TraceParams { rays_log2: 9, max_refl: 3, max_trans: 2, diff_order: 0, f_ref: 80e6, ..TraceParams::default() };
        let one = |_: f64| 1.0;
        let iso = |_: f64| C64::new(1.0, 0.0);
        let roots = [TreeRoot { root: Root::Tx { pos: V2::new(3.0, 2.5) }, src: 0, amp: &iso, lvl: &one, p: p.clone() }];
        let eng = GpuEngine::new(self, v, &geo, p.f_ref)?;
        let g = eng.trees(&geo, &roots)?;
        let c = CpuEngine.trees(&geo, &roots)?;
        let mut gs = g[0].seqs.clone();
        let mut cs = c[0].seqs.clone();
        gs.sort();
        cs.sort();
        // equal but for rays through an exact endpoint coincidence (f32 vs f64: 0–1 here); a
        // broken pipeline differs wholesale
        let miss = cs.iter().filter(|s| gs.binary_search(s).is_err()).count();
        let extra = gs.iter().filter(|s| cs.binary_search(s).is_err()).count();
        if miss + extra > (cs.len() / 33).max(3) {
            return Err(format!("ray tree: {} sequences ({} missing, {} extra) vs {} on the CPU", gs.len(), miss, extra, cs.len()));
        }
        if g[0].collisions != 0 {
            return Err("hash collisions".into());
        }
        // legs between pseudo-random points, some from a wall's own points (skips)
        let mut s = 0x2545F491u64;
        let mut rnd = || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 11) as f64 / (1u64 << 53) as f64
        };
        let pts: Vec<V2> = (0..1200).map(|_| V2::new(-4.0 + 32.0 * rnd(), -4.0 + 22.0 * rnd())).collect();
        let sk = [0u32];
        let legs: Vec<Leg> = pts.chunks_exact(2).enumerate().map(|(i, w)| Leg { a: w[0], b: w[1], sa: if i % 7 == 0 { &sk } else { &[] }, sb: &[] }).collect();
        let lg = eng.legs_chunk(&geo, &legs, true)?;
        let lc: Vec<LegOut> = legs.iter().map(|l| cpu_leg(&geo, l)).collect();
        let bad = lg.iter().zip(&lc).filter(|(a, b)| a != b).count();
        if bad > 0 {
            return Err(format!("legs: {bad} of {} differ", legs.len()));
        }
        if !lc.iter().any(|l| *l == LegOut::Blocked) || !lc.iter().any(|l| matches!(l, LegOut::Cross(v) if !v.is_empty())) {
            return Err("self-test scene degenerate".into());
        }
        Ok(())
    }

    /// (P7) Timestamps for a job of at most `passes` timed passes (none without TIMESTAMP_QUERY).
    pub fn ts(&self, passes: u32) -> Ts {
        let cap = (2 * passes).clamp(2, 4096);
        let (qs, buf) = if self.timestamps {
            let qs = self.device.create_query_set(&wgpu::QuerySetDescriptor { label: Some("rf ts"), ty: wgpu::QueryType::Timestamp, count: cap });
            let buf = self.device.create_buffer(&wgpu::BufferDescriptor { label: Some("rf ts resolve"), size: cap as u64 * 8, usage: wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
            (Some(qs), Some(buf))
        } else {
            (None, None)
        };
        Ts { qs, cap, used: std::cell::Cell::new(0), labels: std::cell::RefCell::new(Vec::new()), buf }
    }

    /// Read a finished job's timestamps (its passes are done: call after its readback): GPU time
    /// per pass into the context's total, the governor's profile and the per-unit costs. Returns
    /// the job's GPU time, ns.
    pub fn collect(&self, ts: &Ts) -> f64 {
        let n = ts.used.get();
        let Some(b) = ts.buf.as_ref().filter(|_| n > 0) else { return 0.0 };
        let Ok(raw) = self.read(b, 0, n as u64 * 8) else { return 0.0 };
        let t: Vec<u64> = raw.chunks_exact(8).map(|c| u64::from_le_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]])).collect();
        let mut total = 0.0;
        let labels = ts.labels.borrow();
        let mut per: std::collections::HashMap<&'static str, (f64, f64)> = Default::default();
        for (k, &(label, units)) in labels.iter().enumerate() {
            let (a, b) = (t[2 * k], t[2 * k + 1]);
            let ns = if b > a { (b - a) as f64 * self.ts_period } else { 0.0 };
            // (P8) an unwritten or wrapped timestamp is no GPU time: it would owe the duty bucket
            // for hours (`budget::TS_MAX_NS`)
            let ns = if ns > crate::rf::budget::TS_MAX_NS {
                crate::rf::diag::event("gpu", &format!("timestamp of {label} ignored: {:.1} s ({a} → {b} ticks)", ns * 1e-9), false);
                0.0
            } else {
                ns
            };
            total += ns;
            crate::rf::budget::gov().prof_gpu(label, ns);
            let e = per.entry(label).or_default();
            e.0 += ns;
            e.1 += units;
        }
        let mut cost = self.cost.lock().unwrap_or_else(|e| e.into_inner());
        for (label, (ns, units)) in per {
            if units > 0.0 && ns > 0.0 {
                let c = ns / units;
                let e = cost.entry(label).or_insert(c);
                *e = 0.5 * *e + 0.5 * c;
            }
        }
        self.gpu_ns.fetch_add(total as u64, Ordering::Relaxed);
        self.report_gpu(total);
        total
    }

    /// GPU time into the governor (the duty bucket); a software adapter's "GPU" is the CPU's
    /// cores (lavapipe spreads a dispatch over all of them): counted as CPU time too.
    fn report_gpu(&self, ns: f64) {
        let g = crate::rf::budget::gov();
        g.add_gpu_ns(ns as u64);
        if self.soft {
            g.add_pool_estimate_ns((ns * crate::rf::budget::cores() as f64) as u64);
        }
    }

    /// (P7) How many units of `label`'s work fit one submission of `budget::SUBMIT_NS` (from the
    /// measured cost; `first` before any measurement), at least 1. None: no splitting (a software
    /// adapter runs on the CPU's cores, where the UI's frames do not wait for it) — unless the
    /// tests force parts of a size (`SPLIT_FOR_TEST`).
    pub fn units_per_submit(&self, label: &'static str, first: f64) -> Option<f64> {
        let forced = SPLIT_FOR_TEST.load(Ordering::Relaxed);
        if forced > 0 {
            return Some(forced as f64);
        }
        if self.soft {
            return None;
        }
        Some(match self.cost.lock().unwrap_or_else(|e| e.into_inner()).get(label) {
            Some(&c) if c > 0.0 => (crate::rf::budget::SUBMIT_NS / c).max(1.0),
            _ => first.max(1.0),
        })
    }

    /// GPU time so far (timestamps where the device has them, else the wall time waited), ns.
    pub fn gpu_time_ns(&self) -> u64 {
        if self.timestamps {
            self.gpu_ns.load(Ordering::Relaxed)
        } else {
            self.wait_ns.load(Ordering::Relaxed)
        }
    }

    /// One line for the inspector.
    pub fn describe(&self) -> String {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let v = |i: usize| match &st.0[i] {
            None => "ok".to_string(),
            Some(e) => e.clone(),
        };
        let hs = self.heat_state.lock().unwrap_or_else(|e| e.into_inner());
        let heat = match (&hs.0, self.blend32) {
            (Some(e), _) => e.clone(),
            (None, true) => "ok (float32 blending)".into(),
            (None, false) => "ok (fixed-point sums: no FLOAT32_BLENDABLE)".into(),
        };
        let conv = self.conv_state.lock().unwrap_or_else(|e| e.into_inner()).clone().unwrap_or_else(|| if self.conv.is_some() { "ok".into() } else { "missing".into() });
        let ts = if self.timestamps { "timestamps" } else { "no timestamps (duty from waits)" };
        let mut s = format!("{} ({:?}{}) · ray query: {} · compute: {} · H kernel: {} · heatmap: {} · convolution: {} · {ts}", self.info.name, self.info.backend, if self.soft { ", software" } else { "" }, v(0), v(1), st.1.clone().unwrap_or_else(|| "ok".into()), heat, conv);
        if self.is_lost() {
            s.push_str(&format!(" · LOST: {}", self.lost_reason().unwrap_or_default()));
        }
        s
    }
}

/// The self-test scene (also used by the tests).
pub fn selftest_geometry() -> Geometry {
    let c = Material::Concrete;
    let w = |a: (f64, f64), b: (f64, f64), mat: Material, t: f64| Wall { a: V2::new(a.0, a.1), b: V2::new(b.0, b.1), mat, t };
    Geometry::build(&Scene {
        walls: vec![
            w((0.0, 0.0), (19.0, 0.0), c, 0.25),
            w((20.0, 0.7), (20.0, 14.0), c, 0.25),
            w((20.0, 14.0), (1.2, 14.0), c, 0.25),
            w((0.0, 13.0), (0.0, 0.5), c, 0.25),
            w((9.0, 3.0), (11.0, 9.5), Material::Glass, 0.01),
            w((14.0, 12.0), (16.5, 5.0), Material::Plasterboard, 0.1),
        ],
        blocks: vec![Block { poly: vec![V2::new(5.0, 8.0), V2::new(7.0, 8.0), V2::new(7.0, 10.5), V2::new(5.0, 10.5)], mat: Material::Metal }],
        ..Scene::default()
    })
}

fn sbuf(binding: u32, ro: bool) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: ro }, has_dynamic_offset: false, min_binding_size: None }, count: None }
}
fn ubuf(binding: u32, dynamic: bool) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: dynamic, min_binding_size: if dynamic { wgpu::BufferSize::new(16) } else { None } }, count: None }
}
fn accel(binding: u32) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::AccelerationStructure { vertex_return: false }, count: None }
}

/// Build a module and its pipelines inside validation / internal error scopes.
pub(crate) fn scoped<T>(dev: &wgpu::Device, f: impl FnOnce() -> T) -> Result<T, String> {
    let s1 = dev.push_error_scope(wgpu::ErrorFilter::Validation);
    let s2 = dev.push_error_scope(wgpu::ErrorFilter::Internal);
    let r = f();
    let e2 = block_on(s2.pop());
    let e1 = block_on(s1.pop());
    match (e1, e2) {
        (None, None) => Ok(r),
        (Some(e), _) | (None, Some(e)) => Err(format!("{e}")),
    }
}

fn pipe(dev: &wgpu::Device, layout: &wgpu::PipelineLayout, m: &wgpu::ShaderModule, entry: &str) -> wgpu::ComputePipeline {
    dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some(entry), layout: Some(layout), module: m, entry_point: Some(entry), compilation_options: Default::default(), cache: None })
}

fn build_pipes(dev: &wgpu::Device, v: Variant) -> Result<Pipes, String> {
    scoped(dev, || {
        let rt = v == Variant::Rt;
        let (en, cast, legs_scan) = if rt { ("enable wgpu_ray_query;\n", CAST_RT, LEGS_RT) } else { ("", CAST_GRID, LEGS_GRID) };
        let trace_src = format!("{en}{COMMON}\n{cast}\n{TRACE}");
        let legs_src = if rt { format!("{en}{COMMON}\n{legs_scan}\n{LEGS}") } else { format!("{COMMON}\n{CAST_GRID}\n{legs_scan}\n{LEGS}") };
        let mut te = vec![ubuf(0, false), sbuf(1, true), sbuf(2, false), sbuf(3, false), sbuf(4, false), ubuf(5, true)];
        let mut le = vec![ubuf(0, false), sbuf(1, true), sbuf(2, true), sbuf(3, false)];
        if rt {
            te.push(accel(15));
            le.push(accel(15));
        }
        let trace_bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf trace"), entries: &te });
        let ctl_bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf ctl"), entries: &[sbuf(0, false)] });
        let legs_bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf legs"), entries: &le });
        let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&trace_bgl)], immediate_size: 0 });
        let pl_ctl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&trace_bgl), Some(&ctl_bgl)], immediate_size: 0 });
        let pl_legs = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&legs_bgl)], immediate_size: 0 });
        let tm = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("rf trace"), source: wgpu::ShaderSource::Wgsl(trace_src.into()) });
        let lm = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("rf legs"), source: wgpu::ShaderSource::Wgsl(legs_src.into()) });
        Pipes {
            k_ctl: pipe(dev, &pl_ctl, &tm, "k_ctl"),
            k_cast: pipe(dev, &pl, &tm, "k_cast"),
            k_adj: pipe(dev, &pl, &tm, "k_adj"),
            k_bnd: pipe(dev, &pl, &tm, "k_bnd"),
            k_spawn: pipe(dev, &pl, &tm, "k_spawn"),
            k_coll: pipe(dev, &pl, &tm, "k_coll"),
            k_seqs: pipe(dev, &pl, &tm, "k_seqs"),
            k_legs: pipe(dev, &pl_legs, &lm, "k_legs"),
            trace_bgl,
            ctl_bgl,
            legs_bgl,
        }
    })
}

fn build_h(dev: &wgpu::Device) -> Result<HPipe, String> {
    scoped(dev, || {
        let bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf h"), entries: &[ubuf(0, false), sbuf(1, true), sbuf(2, true), sbuf(3, false)] });
        let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&bgl)], immediate_size: 0 });
        let m = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("rf h"), source: wgpu::ShaderSource::Wgsl(HK.into()) });
        let k_h = pipe(dev, &pl, &m, "k_h");
        HPipe { bgl, k_h }
    })
}
