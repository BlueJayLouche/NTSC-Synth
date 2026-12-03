//! The GPU tracer (P4, design C1–C4, C6.2, D6): ray trees, dedup and path validation on the
//! GPU, in two variants — ray query on the RT cores (`Variant::Rt`) and a compute-only uniform
//! grid (`Variant::Grid`) — plus the H kernel (paths → H(f) on the band grid). Both plug into
//! the CPU reference's path search (`trace_cpu::trace_with` over the `Engine` trait), so the
//! image method, incident fields, joins and the exact cutoff are the same f64 code for every
//! backend, and the worker fills the same `Job` → `ChannelSet` whatever traced.
//!
//! Backends and fallback (`tracer` setting, P3's choices kept: Auto / GPU ray query / GPU
//! compute / CPU reference): Auto tries ray query (if the device offers it and its self-test
//! passed), then the compute grid, then the CPU reference; a forced GPU backend falls back the
//! same way. Any GPU error, a hang (30 s) or a lost device fails over to the next backend for
//! that job (noted in the channel's warnings and the inspector's GPU line); a lost device is
//! recreated after `RETRY_S`. All GPU work runs on the RF worker threads, never on the engine
//! or UI thread.
//!
//! Forward compatibility (owner I.11, curved reflectors as facet chains, after P5): every GPU
//! primitive carries flags (bits 2.. free: "joint of a smooth chain, no diffraction") and a
//! chain id, so physical optics over a chain's facets needs no new geometry layout.

pub mod conv;
pub mod ctx;
pub mod engine;
pub mod heat;
pub mod hk;
#[cfg(test)]
mod tests;

pub use ctx::{Ctx, Variant};

// ------------------------------------------------------------------------------------------------
// (P8) The run lock and the tracer pool (the wedge of v0.8.100)
//
// A GPU job holds its device's run lock for the whole job (one job on the device at a time:
// memory, error attribution). Up to v0.8.100 the job took it on a tracer-pool thread, inside
// `pool().install`, and then ran the CPU half of the trace (`trace_with`'s `par_iter`s) on that
// pool. A rayon worker that waits inside a join runs other jobs of its pool meanwhile — also a
// job another RF worker had just injected (an edit's channel trace while the heatmap traced, or
// another module's): that job asked for the same run lock on the same thread, below the frame
// that held it, and waited for ever (std's Mutex is not re-entrant). The device's run lock stayed
// held, so every later GPU job of every module — a new module's too — waited behind it ("stuck
// at generating the field"). The device's STATE lock had the same flaw while a device was being
// made (its self-tests run on the pool).
//
// Now the run lock is taken only by the RF workers on their own threads, before they hand a job
// to the pool (`Ctx::gate`), and the job's pool code knows it runs under that gate (`under_gate`,
// a thread-local the closure sets and restores, so a job stolen into it is not under it). Pool
// code that finds the lock not held by its own job never blocks on it (`Ctx::hold`: try once,
// else "GPU busy" and the next backend — the CPU); threads outside the pool (tests, simtest, the
// convolution thread) block as before. A device is made with no lock that pool code waits on.

thread_local! {
    /// the device whose run lock the job running on this thread holds (its address; 0: none)
    static GATED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Run `f` as the body of a job whose worker holds `c`'s run lock (`Ctx::gate`): `Ctx::hold`
/// inside it takes nothing. Restores the previous mark (a job stolen into a join) also on unwind.
pub fn under_gate<T>(c: Option<&Ctx>, f: impl FnOnce() -> T) -> T {
    struct Restore(usize);
    impl Drop for Restore {
        fn drop(&mut self) {
            GATED.with(|g| g.set(self.0));
        }
    }
    let v = c.map_or(0, |c| c as *const Ctx as usize);
    let _r = Restore(GATED.with(|g| g.replace(v)));
    f()
}

/// A hold on a device's run lock for a GPU section (`Ctx::hold`).
pub enum Hold<'a> {
    /// the job's worker holds it (`under_gate`)
    Gated,
    Locked(#[allow(dead_code)] std::sync::MutexGuard<'a, ()>),
}

impl Ctx {
    /// (P8) The run lock for a worker's whole job, taken on the worker's own thread (never a
    /// tracer-pool thread), waiting at most `max_s` (None: still held by another job — a stuck
    /// one is the watchdog's). A lock poisoned by a panicked job is taken over.
    pub fn gate(&self, max_s: f64) -> Option<std::sync::MutexGuard<'_, ()>> {
        let t0 = Instant::now();
        loop {
            match self.run.try_lock() {
                Ok(g) => return Some(g),
                Err(std::sync::TryLockError::Poisoned(p)) => return Some(p.into_inner()),
                Err(std::sync::TryLockError::WouldBlock) => {}
            }
            if t0.elapsed().as_secs_f64() >= max_s {
                return None;
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }
    /// (P8) The run lock for a GPU section: nothing when this job's worker holds it; on a
    /// tracer-pool thread one try (never a wait: the holder may be a frame below on this very
    /// thread, or wait for this pool); elsewhere a wait.
    pub fn hold(&self) -> Result<Hold<'_>, String> {
        if GATED.with(|g| g.get()) == self as *const Ctx as usize {
            return Ok(Hold::Gated);
        }
        if crate::rf::worker::in_pool() && !LEGACY_BLOCKING.load(std::sync::atomic::Ordering::Relaxed) {
            return match self.run.try_lock() {
                Ok(g) => Ok(Hold::Locked(g)),
                Err(std::sync::TryLockError::Poisoned(p)) => Ok(Hold::Locked(p.into_inner())),
                Err(std::sync::TryLockError::WouldBlock) => Err(BUSY.to_string()),
            };
        }
        Ok(Hold::Locked(self.run.lock().unwrap_or_else(|p| p.into_inner())))
    }
}

/// (P8, tests) Pool code blocks on the run lock as up to v0.8.100 did (the wedge's reproduction:
/// `rf_pool_jobs_never_wait_on_the_run_lock` shows it hangs with this on).
pub static LEGACY_BLOCKING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// (P8) What a GPU section on the pool reports when another job holds the device.
pub const BUSY: &str = "GPU busy (another RF job holds the device)";

use crate::rf::channel::{synth_h, Band, PathCoef};
use crate::rf::scene::Geometry;
use crate::rf::trace_cpu::{trace, trace_with, TraceOutput, TraceParams, TxSpec};
use crate::rf::{C64, V2};
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// Which tracer computed a channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Backend {
    #[default]
    Cpu,
    Rt,
    Compute,
}

impl Backend {
    pub fn label(self) -> &'static str {
        match self {
            Backend::Cpu => "CPU tracer",
            Backend::Rt => "GPU ray query",
            Backend::Compute => "GPU compute",
        }
    }
    /// For `Viz::Values` (module::vals::BACKEND).
    pub fn code(self) -> f32 {
        match self {
            Backend::Cpu => 0.0,
            Backend::Rt => 1.0,
            Backend::Compute => 2.0,
        }
    }
    pub fn from_code(c: f32) -> Backend {
        match c.round() as i32 {
            1 => Backend::Rt,
            2 => Backend::Compute,
            _ => Backend::Cpu,
        }
    }
}

/// The `tracer` setting (choice index; P3's order, appended only).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Choice {
    Auto,
    Rt,
    Compute,
    Cpu,
}

impl Choice {
    pub fn from_index(i: usize) -> Choice {
        match i {
            1 => Choice::Rt,
            2 => Choice::Compute,
            3 => Choice::Cpu,
            _ => Choice::Auto,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Choice::Auto => "Auto",
            Choice::Rt => "GPU ray query (forced)",
            Choice::Compute => "GPU compute (forced)",
            Choice::Cpu => "CPU reference",
        }
    }
    /// Backends tried in order.
    pub fn order(self) -> &'static [Backend] {
        match self {
            Choice::Auto | Choice::Rt => &[Backend::Rt, Backend::Compute, Backend::Cpu],
            Choice::Compute => &[Backend::Compute, Backend::Cpu],
            Choice::Cpu => &[Backend::Cpu],
        }
    }
}

/// Seconds before a lost / failed device is created again.
pub const RETRY_S: f64 = 10.0;

#[derive(Default)]
struct Slot {
    ctx: Option<Arc<Ctx>>,
    err: Option<String>,
    at: Option<Instant>,
    /// no adapter at all: not tried again (adapters do not appear while the app runs)
    none: bool,
}

#[derive(Default)]
struct State {
    /// [hardware only (Auto), software allowed (forced GPU backends)]
    slots: [Slot; 2],
    /// recent fallbacks, newest last
    log: Vec<String>,
}

static STATE: Mutex<State> = Mutex::new(State { slots: [Slot { ctx: None, err: None, at: None, none: false }, Slot { ctx: None, err: None, at: None, none: false }], log: Vec::new() });

/// (P7) A note for the inspector's GPU lines (e.g. the convolution's way back to the CPU).
pub fn log_note(msg: String) {
    note(msg)
}

fn note(msg: String) {
    crate::rf::diag::event("fallback", &msg, false);
    let mut s = STATE.lock().unwrap_or_else(|e| e.into_inner());
    s.log.push(msg);
    let n = s.log.len();
    if n > 6 {
        s.log.drain(..n - 6);
    }
}

/// (P8) Held while a device is made (by worker / test / convolution threads; pool code only
/// tries it): STATE itself is never held across the creation, whose self-tests run on the pool.
static MAKE: Mutex<()> = Mutex::new(());

/// The slot's live context, or why there is none now (`Ok(None)`: make one).
fn slot_ctx(soft: bool) -> Result<Option<Arc<Ctx>>, String> {
    let mut s = STATE.lock().unwrap_or_else(|e| e.into_inner());
    let slot = &mut s.slots[soft as usize];
    if let Some(c) = &slot.ctx {
        if !c.is_lost() {
            return Ok(Some(c.clone()));
        }
        let why = c.lost_reason().unwrap_or_default();
        slot.err = Some(format!("device lost: {why}"));
        slot.ctx = None;
        slot.at = Some(Instant::now());
        drop(s);
        crate::rf::diag::event("gpu", &format!("device lost: {why} (a new one in {RETRY_S:.0} s)"), true);
        return slot_ctx(soft);
    }
    if let (Some(at), Some(e)) = (slot.at, &slot.err) {
        if slot.none || at.elapsed().as_secs_f64() < RETRY_S {
            return Err(e.clone());
        }
    }
    Ok(None)
}

/// The shared GPU context (`soft`: software adapters allowed), created on first use and again
/// `RETRY_S` after it was lost or could not be created. (P8) A device is made on the tracer pool
/// (its self-tests) with no lock held that pool code waits for; called on the pool while another
/// thread makes it, it says "GPU starting" instead of waiting.
pub fn context(soft: bool) -> Result<Arc<Ctx>, String> {
    if let Some(c) = slot_ctx(soft)? {
        return Ok(c);
    }
    let pooled = crate::rf::worker::in_pool();
    let _m = if pooled {
        match MAKE.try_lock() {
            Ok(g) => g,
            Err(std::sync::TryLockError::Poisoned(p)) => p.into_inner(),
            Err(std::sync::TryLockError::WouldBlock) => return Err("GPU starting (a device is being made)".into()),
        }
    } else {
        MAKE.lock().unwrap_or_else(|e| e.into_inner())
    };
    // (made by another thread meanwhile?)
    if let Some(c) = slot_ctx(soft)? {
        return Ok(c);
    }
    STARTING.store(true, std::sync::atomic::Ordering::Relaxed);
    let t0 = Instant::now();
    let made = if pooled { Ctx::create(soft) } else { crate::rf::worker::pool().install(|| Ctx::create(soft)) };
    STARTING.store(false, std::sync::atomic::Ordering::Relaxed);
    crate::rf::diag::event("gpu", &format!("device {}: {} ({:.0} ms)", if soft { "(software allowed)" } else { "(hardware)" }, match &made { Ok(c) => c.describe(), Err(e) => e.clone() }, t0.elapsed().as_secs_f64() * 1e3), made.is_err());
    let mut s = STATE.lock().unwrap_or_else(|e| e.into_inner());
    let slot = &mut s.slots[soft as usize];
    match made {
        Ok(c) => {
            let c = Arc::new(c);
            slot.ctx = Some(c.clone());
            slot.err = None;
            Ok(c)
        }
        Err(e) => {
            slot.none = e.starts_with("no ");
            slot.err = Some(e.clone());
            slot.at = Some(Instant::now());
            Err(e)
        }
    }
}

/// (P7) The shared context if one exists now (never creates one: the engine thread asks this
/// for `conv` Auto, which must not wait for a device being made).
pub fn existing(soft: bool) -> Option<Arc<Ctx>> {
    let s = STATE.try_lock().ok()?;
    s.slots[soft as usize].ctx.clone().filter(|c| !c.is_lost())
}

/// (P6) A device is being created (adapter, pipelines, self-tests): the face's "GPU starting".
static STARTING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub fn starting() -> bool {
    STARTING.load(std::sync::atomic::Ordering::Relaxed)
}

/// The GPU state for the inspector (never blocks: "busy" while a device is being created).
pub fn status_text() -> String {
    let Ok(s) = STATE.try_lock() else { return "GPU: starting / busy…".into() };
    let mut out = Vec::new();
    for (i, sl) in s.slots.iter().enumerate() {
        let what = if i == 0 { "GPU (Auto)" } else { "GPU (forced, software allowed)" };
        match (&sl.ctx, &sl.err) {
            (Some(c), _) => out.push(format!("{what}: {}", c.describe())),
            (None, Some(e)) => out.push(format!("{what}: {e}")),
            _ => {}
        }
    }
    if out.is_empty() {
        out.push("GPU: not started (Auto starts it at the first trace)".into());
    }
    for l in &s.log {
        out.push(format!("fallback: {l}"));
    }
    out.join("\n")
}

/// A trace and what made it.
pub struct Traced {
    pub out: TraceOutput,
    pub backend: Backend,
    /// fallbacks on the way (empty: the first backend of the choice ran)
    pub notes: Vec<String>,
    /// the device that traced (for the H kernel)
    pub ctx: Option<Arc<Ctx>>,
}

/// Trace with the backend chain of `choice` on the shared device. `tp`: the GPU settings;
/// `tp_cpu`: the CPU reference's (fewer rays / reflections, design D6.4).
pub fn trace_paths(choice: Choice, geo: &Geometry, txs: &[TxSpec], rxs: &[V2], tp: &TraceParams, tp_cpu: &TraceParams) -> Traced {
    let ctx = match choice {
        Choice::Cpu => Err("CPU chosen".to_string()),
        _ => context(choice != Choice::Auto),
    };
    trace_on(ctx, choice, geo, txs, rxs, tp, tp_cpu)
}

/// `trace_paths` on a given device (or none: `Err` says why).
pub fn trace_on(ctx: Result<Arc<Ctx>, String>, choice: Choice, geo: &Geometry, txs: &[TxSpec], rxs: &[V2], tp: &TraceParams, tp_cpu: &TraceParams) -> Traced {
    let mut notes: Vec<String> = Vec::new();
    for &b in choice.order() {
        let var = match b {
            Backend::Cpu => {
                for n in &notes {
                    note(n.clone());
                }
                return Traced { out: trace(geo, txs, rxs, tp_cpu), backend: Backend::Cpu, notes, ctx: None };
            }
            Backend::Rt => Variant::Rt,
            Backend::Compute => Variant::Grid,
        };
        let c = match &ctx {
            Ok(c) => c.clone(),
            Err(e) => {
                // (Auto without a GPU is no fallback: the face says "CPU tracer", the inspector why)
                if choice != Choice::Auto && !notes.iter().any(|n: &String| n.contains(e.as_str())) {
                    notes.push(format!("no GPU: {e}"));
                }
                continue;
            }
        };
        if let Err(e) = c.usable(var) {
            if choice != Choice::Auto || var == Variant::Grid || c.rq {
                notes.push(format!("{}: {e}", b.label()));
            }
            continue;
        }
        let r = {
            // (P8: never a wait on the pool; busy → the next backend, the variant not disabled)
            let _g = match c.hold() {
                Ok(g) => g,
                Err(e) => {
                    notes.push(format!("{}: {e}", b.label()));
                    continue;
                }
            };
            engine::GpuEngine::new(&c, var, geo, tp.f_ref).and_then(|eng| trace_with(&eng, geo, txs, rxs, tp))
        };
        match r.and_then(|o| c.check().map(|_| o)) {
            Ok(out) => {
                for n in &notes {
                    note(n.clone());
                }
                return Traced { out, backend: b, notes, ctx: Some(c) };
            }
            Err(e) => {
                let m = format!("{} failed: {e}", b.label());
                if !c.is_lost() {
                    c.disable(var, &m);
                }
                notes.push(m);
            }
        }
    }
    unreachable!("the CPU reference ends every chain")
}

/// A heatmap field and what drew it (P5).
pub struct HeatTraced {
    pub raster: crate::rf::heatmap::Raster,
    pub grid: crate::rf::heatmap::HmGrid,
    pub backend: Backend,
    /// the GPU summed in fixed point (no FLOAT32_BLENDABLE)
    pub fixed: bool,
    pub notes: Vec<String>,
    pub ms_trace: f64,
    pub ms_raster: f64,
}

/// The heatmap's field (P5): trace the scene at the heatmap frequency (`tp.f_ref`) without
/// probes — TX trees, the vertices' incident fields, their fans — and raster every beam, on the
/// backend chain of `choice` (the channel's). GPU: the engine keeps its records on the device
/// and the rasteriser draws them (`heat::render`) on `grid` (a software adapter: `grid_cpu`);
/// CPU: `trace_cpu` + `raster_cpu` on `grid_cpu`, made coarser when its fragment count would
/// exceed the time budget `cpu` (`heatmap::cpu_grid`). Any GPU failure falls back as the
/// channel's trace does.
#[allow(clippy::too_many_arguments)]
pub fn heat_on(ctx: Result<Arc<Ctx>, String>, choice: Choice, geo: &Geometry, txs: &[TxSpec], tp: &TraceParams, tp_cpu: &TraceParams, grid: &crate::rf::heatmap::HmGrid, grid_cpu: &crate::rf::heatmap::HmGrid, cpu: Option<crate::rf::heatmap::CpuBudget>) -> HeatTraced {
    use crate::rf::physics::LossyWedge;
    let mut notes: Vec<String> = Vec::new();
    for &b in choice.order() {
        let var = match b {
            Backend::Cpu => {
                for n in &notes {
                    note(format!("heatmap: {n}"));
                }
                let t0 = Instant::now();
                let out = trace_with(&crate::rf::trace_cpu::CpuEngine, geo, txs, &[], tp_cpu).expect("the CPU engine does not fail");
                let ms_trace = t0.elapsed().as_secs_f64() * 1e3;
                let t1 = Instant::now();
                let g = match cpu {
                    Some(b) => crate::rf::heatmap::cpu_grid(geo, &out.trees, txs.len(), grid_cpu, &b, ms_trace),
                    None => *grid_cpu,
                };
                let raster = crate::rf::heatmap::raster_cpu(geo, &out.trees, txs.len(), &g, LossyWedge::Reciprocal);
                return HeatTraced { raster, grid: g, backend: Backend::Cpu, fixed: false, notes, ms_trace, ms_raster: t1.elapsed().as_secs_f64() * 1e3 };
            }
            Backend::Rt => Variant::Rt,
            Backend::Compute => Variant::Grid,
        };
        let c = match &ctx {
            Ok(c) => c.clone(),
            Err(e) => {
                if choice != Choice::Auto && !notes.iter().any(|n: &String| n.contains(e.as_str())) {
                    notes.push(format!("no GPU: {e}"));
                }
                continue;
            }
        };
        if let Err(e) = c.usable(var).and_then(|_| c.heat_usable()) {
            if choice != Choice::Auto || var == Variant::Grid || c.rq {
                notes.push(format!("{}: {e}", b.label()));
            }
            continue;
        }
        let r = {
            let _g = match c.hold() {
                Ok(g) => g,
                Err(e) => {
                    notes.push(format!("{} heatmap: {e}", b.label()));
                    continue;
                }
            };
            // (the pipeline's self-test, once per device)
            if !c.heat_tested() {
                match heat::selftest(&c, var) {
                    Ok(()) => c.set_heat_tested(),
                    Err(e) => {
                        let m = format!("heatmap {e}");
                        c.disable_heat(&m);
                        notes.push(m);
                        continue;
                    }
                }
            }
            let t0 = Instant::now();
            engine::GpuEngine::new(&c, var, geo, tp.f_ref).map(|e| e.keep_records()).and_then(|eng| {
                let out = trace_with(&eng, geo, txs, &[], tp)?;
                let ms_trace = t0.elapsed().as_secs_f64() * 1e3;
                let t1 = Instant::now();
                let kept = eng.take_kept();
                // (a software adapter rasterises on the CPU cores: the CPU raster's resolution)
                let g = if c.soft { grid_cpu } else { grid };
                let h = heat::render(&c, &eng, geo, &out.trees, &kept, g, txs.len(), LossyWedge::Reciprocal)?;
                Ok((h, ms_trace, t1.elapsed().as_secs_f64() * 1e3))
            })
        };
        match r.and_then(|o| c.check().map(|_| o)) {
            Ok((h, ms_trace, ms_raster)) => {
                for n in &notes {
                    note(format!("heatmap: {n}"));
                }
                let g = if c.soft { *grid_cpu } else { *grid };
                return HeatTraced { raster: h.raster, grid: g, backend: b, fixed: h.fixed, notes, ms_trace, ms_raster };
            }
            Err(e) => {
                let m = format!("{} heatmap failed: {e}", b.label());
                if !c.is_lost() {
                    // (a raster failure disables the heatmap pipeline, a trace failure the variant)
                    if e.starts_with("heat: ") {
                        c.disable_heat(&m);
                    } else {
                        c.disable(var, &m);
                    }
                }
                notes.push(m);
            }
        }
    }
    unreachable!("the CPU reference ends every chain")
}

/// H on each pair's N-bin grid: the GPU H kernel when `ctx` is given and works, else
/// `synth_h` (a failure is noted and disables the kernel on that device).
pub fn synth_pairs(ctx: Option<&Ctx>, band: &Band, jobs: &[hk::HJob], notes: &mut Vec<String>) -> (Vec<Vec<C64>>, bool) {
    if let Some(c) = ctx {
        if c.h_usable().is_ok() {
            let r = match c.hold() {
                Ok(_g) => hk::synth(c, band, jobs),
                Err(e) => {
                    // (busy: the CPU synthesises this time, the kernel stays enabled)
                    crate::rf::diag::event("gpu", &format!("H kernel: {e} (CPU synthesis this time)"), false);
                    return (jobs.iter().map(|j| synth_h(band, j.grid, j.pcs, j.n)).collect(), false);
                }
            };
            match r {
                Ok(h) => return (h, true),
                Err(e) => {
                    let m = format!("GPU H kernel failed: {e} (CPU synthesis)");
                    c.disable_h(&m);
                    note(m.clone());
                    notes.push(m);
                }
            }
        }
    }
    (jobs.iter().map(|j| synth_h(band, j.grid, j.pcs, j.n)).collect(), false)
}

/// (for tests: the kept paths as `HJob`s)
pub fn hjob<'a>(grid: &'a [f64], pcs: &'a [PathCoef], n: usize) -> hk::HJob<'a> {
    hk::HJob { grid, pcs, n }
}
