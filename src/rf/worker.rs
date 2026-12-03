//! The RF module's channel worker (design C7, P3: CPU reference tracer): one thread per module,
//! never the engine / audio thread. It takes the newest job (latest wins), traces the scene
//! (`trace_cpu`) on a small dedicated rayon pool (a quarter of the machine, design §A note 3 / F:
//! the module's CPU cap), turns the paths into one frequency response per (feed, probe jack) on
//! the convolution grid and publishes it as an `Arc<ChannelSet>` (`process()` picks it up at its
//! next frame, never waiting — except in synchronous mode, used by simtest and the tests).
//!
//! Absolute levels (owner I.9, orchestrator's calibration): a TX of P dBm at its terminals, the
//! antennas' 2D patterns (√G per unit power: gain on top of P, as ERP = P·G), the 2D channel ½H0
//! (2D Friis P_r/P_t = λ/(4π²ρ)), times the calibration K(f) = λ/(4·cal_m) (power) so that free
//! space at `cal_m` (default 100 m) equals 3D Friis (λ/(4πd))² there; beyond, the world's own 2D
//! spreading (10 dB per decade, I.1). Environmental noise per ITU-R P.372 at each probe.

use super::antenna::PatternLut;
use super::channel::{coefs, tl_finish, tl_keep, Band, PathCoef, TimeLimit};
use super::gpu::{self, Backend, Choice};
use super::physics::{LossyWedge, C0};
use super::scene::Geometry;
use super::scene_json::SceneJ;
use super::trace_cpu::{Path, TraceOutput, TraceParams, TxSpec};
use super::{C64, V2};
use rustfft::num_complex::Complex32 as C;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};

/// Feeds: 0–3 video modulators, 4–7 sound modulators, 8–11 band inputs.
pub const N_FEEDS: usize = 12;
/// Probe output jacks.
pub const N_OUT: usize = 4;

/// ITU-R P.372-18 Table 1 (§6.1, eq. 17): median external noise figure F_am = c − d·log10 f_MHz
/// of a short vertical lossless grounded monopole; man-made curves valid 0.3–250 MHz (beyond:
/// extrapolated, as the line is the Recommendation's only VHF/UHF model), galactic (curve E)
/// above the ionosphere's critical frequency. Index = the `env_noise` choice − 1.
pub const ENV_NOISE: [(&str, f64, f64); 5] = [("Quiet rural", 53.6, 28.6), ("Rural", 67.2, 27.7), ("Residential", 72.5, 27.7), ("City", 76.8, 27.7), ("Galactic only", 52.0, 23.0)];
/// `env_noise` choices (index 0 = off; appended only).
pub const ENV_CHOICES: &[&str] = &["Off", "Quiet rural (P.372 curve D)", "Rural (curve C)", "Residential (curve B)", "City (curve A)", "Galactic noise only (curve E)"];
/// 10·log10(k·T0), T0 = 290 K, in dBm/Hz.
pub const KT0_DBM_HZ: f64 = -173.975;

/// External noise figure F_a (dB) at f (Hz) for an `env_noise` choice (0 = off → None): the
/// man-made median power-summed with the galactic noise (which reaches the ground at VHF / UHF
/// and dominates the quiet-rural curve there).
pub fn fa_db(env: usize, f: f64) -> Option<f64> {
    if env == 0 || env > ENV_NOISE.len() {
        return None;
    }
    let lf = (f * 1e-6).max(0.3).log10();
    let (_, c, d) = ENV_NOISE[env - 1];
    let gal = 52.0 - 23.0 * lf;
    let mm = c - d * lf;
    Some(if env == ENV_NOISE.len() { gal } else { 10.0 * (10f64.powf(mm / 10.0) + 10f64.powf(gal / 10.0)).log10() })
}

/// What the worker needs (a snapshot; the worker owns it).
#[derive(Clone)]
pub struct Job {
    pub version: u64,
    pub scene: Arc<SceneJ>,
    pub band: Band,
    /// tracer settings for the GPU backends (`rays_log2`, `refl` …)
    pub tp: TraceParams,
    /// `tracer` choice (P4: Auto / GPU ray query / GPU compute / CPU reference)
    pub tracer: usize,
    /// the CPU reference's caps (`cpu_rays_log2`, `cpu_refl`: design D6.4), also on fallback
    pub cpu_rays_log2: u32,
    pub cpu_refl: u32,
    pub tl: TimeLimit,
    /// calibration distance (m): free space there equals 3D Friis
    pub cal_m: f64,
    /// `env_noise` choice
    pub env: usize,
    /// RF carrier (Hz) of each modulator feed (0–7): auto design frequency of its TX antennas
    pub feed_hz: [f64; 8],
    /// (P6) traced at the reduced quality while the scene is dragged (design C7; the settings
    /// above are already reduced — this only tells the face)
    pub reduced: bool,
    /// (P7) the module's synchronous mode when it sent the job (simtest / tests: no budget waits
    /// or reductions, reproducible runs); the CPU cap (fraction of the machine, `cpu_cap`)
    pub sync: bool,
    pub cpu_cap: f64,
}

impl Default for Job {
    fn default() -> Self {
        let band = Band::from_start(54e6, 3.0 * 14_318_181.8);
        Job { version: 0, scene: Arc::new(SceneJ::default()), band, tp: TraceParams::default(), tracer: 3, cpu_rays_log2: 12, cpu_refl: 4, tl: TimeLimit::default(), cal_m: 100.0, env: 0, feed_hz: [band.fc; 8], reduced: false, sync: true, cpu_cap: 0.25 }
    }
}

/// (P7) A process-wide serial number for every channel set and heatmap image a worker publishes
/// (a full-quality re-trace of a reduced job keeps the job's version: the module takes it by
/// its serial).
pub fn next_serial() -> u64 {
    static S: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    S.fetch_add(1, Ordering::Relaxed)
}

/// One (feed, probe jack) response: H(k)/N in rustfft bin order (bin k ↔ baseband k·fs/N,
/// negative above N/2), with the TX power / phase, the probe gain and the `pre`-sample bulk delay.
pub struct Pair {
    pub feed: usize,
    pub out: usize,
    pub h: Vec<C>,
}

#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub txs: usize,
    pub probes: usize,
    pub paths: usize,
    /// paths longer than the impulse-response window (`ir_us`), dropped
    pub dropped: usize,
    pub ms_trace: f64,
    pub ms_channel: f64,
    pub warnings: Vec<String>,
    /// who traced (P4) and whether that was a fallback from the chosen backend
    pub backend: Backend,
    pub fallback: bool,
    /// H synthesised by the GPU kernel
    pub gpu_h: bool,
    /// (P6) the job was traced at the reduced quality while dragging (design C7)
    pub reduced: bool,
    /// (P7) the budget's reduction level it was traced at (0: full quality; `budget::reduce`),
    /// and what the job cost: CPU (the tracer pool's threads) and GPU time, ms
    pub gov: u32,
    pub ms_cpu: f64,
    pub ms_gpu: f64,
    /// (P8) the scene was traced for this set (false: the last trace's paths re-weighted — a
    /// change of levels, phases, the noise or a modulator's carrier)
    pub traced: bool,
}

/// (P6) Paths drawn per (TX, probe) pair on the face (the strongest), and the points of |H(f)|.
pub const OV_PATHS: usize = 256;
pub const OV_H: usize = 512;

/// (P6) One path for the face: its points (TX, every interaction, probe), the power a CW
/// carrier of the TX's power at its carrier frequency (`PairViz::f_hz`) receives through it
/// (dBm; dB for a band feed), its delay and what it does on the way.
#[derive(Clone, Debug, Default)]
pub struct PathViz {
    pub pts: Vec<[f32; 2]>,
    pub dbm: f32,
    pub ns: f32,
    pub n_refl: u8,
    pub n_diff: u8,
    pub n_trans: u8,
    /// re-radiated by a reflector facet (physical optics)
    pub po: bool,
}

/// (P6) The face's overlays of one (TX, probe) pair (design E1): its paths, |H(f)| across the
/// band and the power-delay profile, all as received at the probe (its gain included) for a CW
/// carrier of the TX's power: dBm for a modulator feed, dB re the cable for a band feed (`dbm`
/// false: a band cable's power is the cable's).
#[derive(Clone, Debug, Default)]
pub struct PairViz {
    /// the antennas' scene ids
    pub tx_id: u32,
    pub rx_id: u32,
    pub dbm: bool,
    /// the TX's carrier (Hz): its feed's carrier for a modulator, the band centre for a band
    /// feed; the paths' levels are at the grid point nearest to it
    pub f_hz: f64,
    /// the strongest `OV_PATHS` paths, strongest first, and how many the pair has
    pub paths: Vec<PathViz>,
    pub n_paths: usize,
    /// |H|² at `OV_H` frequencies f_lo + k·fs/OV_H (the time-limited channel the probe uses)
    pub h_db: Vec<f32>,
    /// |h(t)|² per band sample from the direct-path origin t = 0 (the bulk delay removed)
    pub pdp_db: Vec<f32>,
}

/// (P6) Overlays of a channel set (one per job: the face draws the newest).
#[derive(Clone, Debug, Default)]
pub struct Overlay {
    pub version: u64,
    /// band edges (Hz) and the band rate (Hz)
    pub f_lo: f64,
    pub fs: f64,
    pub pairs: Vec<PairViz>,
}

/// The channels the convolution runs with.
pub struct ChannelSet {
    pub version: u64,
    /// (P7) unique per published set (`next_serial`)
    pub serial: u64,
    pub band: Band,
    /// FIR length L, FFT size N = 4L, the bulk delay (samples) every pair carries
    pub l: usize,
    pub n: usize,
    pub pre: usize,
    pub pairs: Vec<Pair>,
    /// per probe jack: noise amplitude per bin (rustfft order, /N scale: E|y|² = Σ a_k²), or
    /// None (no probe on the jack, or environmental noise off)
    pub noise: Vec<Option<Vec<f32>>>,
    /// noise power at the jack, dBm over the band (for the face)
    pub noise_dbm: [f64; N_OUT],
    pub stats: Stats,
    /// (P6) what the face draws: paths, |H(f)| and the power-delay profile per (TX, probe)
    pub ov: Arc<Overlay>,
}

/// Mailbox between a module and its worker.
#[derive(Default)]
pub struct Shared {
    job: Mutex<Option<Job>>,
    cv: Condvar,
    out: Mutex<Option<Arc<ChannelSet>>>,
    /// version of the last finished job
    done: Mutex<u64>,
    done_cv: Condvar,
    stop: AtomicBool,
    /// the worker is computing
    pub busy: AtomicBool,
    /// (P6) total time spent computing, µs (the face's CPU estimate)
    pub busy_us: std::sync::atomic::AtomicU64,
    /// (P7) a reduced channel waits for its full-quality trace (the heatmap waits for it too)
    pub redo: AtomicBool,
    /// (P7) the channel's predicted CPU cost at full quality (ns; 0: none yet), the current
    /// scene's: the heatmap's first estimate of its own
    pub cost0_ns: std::sync::atomic::AtomicU64,
    /// (P8) the watchdog's limit for this worker's jobs (ms; 0: `diag::JOB_LIMIT_S`), a job that
    /// failed (panicked) or was abandoned (why, when), the worker must be replaced (abandoned)
    limit_ms: std::sync::atomic::AtomicU64,
    fault: Mutex<Option<(String, std::time::Instant)>>,
    abandoned: AtomicBool,
}

static SYNC: AtomicBool = AtomicBool::new(false);

/// Synchronous mode (simtest, tests): `process()` waits for each new channel set, so a scene
/// change takes effect at the frame it was made and runs are reproducible. Never in the app.
pub fn set_synchronous(on: bool) {
    SYNC.store(on, Ordering::Relaxed);
}
pub fn synchronous() -> bool {
    SYNC.load(Ordering::Relaxed)
}

/// The tracer's own thread pool: a quarter of the machine (at least one thread), shared by
/// every RF module, so a trace never takes the engine's pool. (P8) Renewed by the watchdog when a
/// job stayed stuck on it (`renew_pool`): later jobs run on the new one.
pub fn pool() -> Arc<rayon::ThreadPool> {
    {
        let p = POOL.read().unwrap_or_else(|e| e.into_inner());
        if let Some(p) = p.as_ref() {
            return p.clone();
        }
    }
    let mut p = POOL.write().unwrap_or_else(|e| e.into_inner());
    p.get_or_insert_with(|| Arc::new(make_pool())).clone()
}

static POOL: std::sync::RwLock<Option<Arc<rayon::ThreadPool>>> = std::sync::RwLock::new(None);
static POOL_GEN: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
/// (P8) The most pools the watchdog makes in a process (each renewal leaves the stuck threads).
pub const POOL_RENEW_MAX: u32 = 8;

thread_local! {
    /// (P8) this thread is a tracer-pool thread (`gpu::Ctx::hold`, `gpu::context`)
    static IN_POOL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// (P8) The calling thread is one of the tracer pool's (any generation).
pub fn in_pool() -> bool {
    IN_POOL.with(|c| c.get())
}

fn make_pool() -> rayon::ThreadPool {
    let n = std::thread::available_parallelism().map_or(1, |n| n.get());
    // (P8) `RF_POOL_THREADS=k` sizes it by hand (diagnostics, the stress tests: the owner's
    // 16 threads give 4, this 2-core VM 1 — a 1-thread pool never steals inside a join)
    let k = std::env::var("RF_POOL_THREADS").ok().and_then(|v| v.parse::<usize>().ok()).filter(|&k| (1..=64).contains(&k)).unwrap_or((n / 4).max(1));
    let g = POOL_GEN.load(Ordering::Relaxed);
    // (P7) every pool thread registers its CPU clock: the budget measures the pool's CPU time
    rayon::ThreadPoolBuilder::new()
        .num_threads(k)
        .thread_name(move |i| if g == 0 { format!("rf-trace-{i}") } else { format!("rf-trace-{g}.{i}") })
        .start_handler(|_| {
            IN_POOL.with(|c| c.set(true));
            super::budget::register_pool_thread()
        })
        .build()
        .expect("rf pool")
}

/// (P8, the watchdog) A new tracer pool for the jobs to come (a job is stuck on the old one);
/// false once `POOL_RENEW_MAX` were made.
pub fn renew_pool() -> bool {
    if POOL_GEN.fetch_add(1, Ordering::Relaxed) + 1 >= POOL_RENEW_MAX {
        return false;
    }
    let p = Arc::new(make_pool());
    *POOL.write().unwrap_or_else(|e| e.into_inner()) = Some(p);
    true
}

/// The tracer pool's threads (none made yet: what it would have).
pub fn pool_threads() -> usize {
    POOL.read().unwrap_or_else(|e| e.into_inner()).as_ref().map_or(0, |p| p.current_num_threads())
}

/// (P8) How long a worker waits for a device another job holds before tracing on the CPU (s).
pub const GATE_WAIT_S: f64 = 10.0;

/// (P8) The device a job may trace on, resolved on the worker's own thread (never the pool's:
/// a device is made there, its run lock is taken there): None for the CPU tracer.
pub(crate) fn job_ctx(tracer: usize) -> Option<Result<Arc<gpu::Ctx>, String>> {
    match Choice::from_index(tracer) {
        Choice::Cpu => None,
        c => Some(gpu::context(c != Choice::Auto)),
    }
}

/// (P8) Run `f` (a job's work) on the tracer pool with the job's device gated: the run lock taken
/// on this (the worker's) thread first — at most `GATE_WAIT_S`, then the job goes without the
/// device (`Err`: the CPU tracer; a note says why) — and the pool code marked as under it.
pub(crate) fn run_gated<T: Send>(ctx: Option<Result<Arc<gpu::Ctx>, String>>, track: Option<&super::diag::Track>, f: impl FnOnce(Result<Arc<gpu::Ctx>, String>) -> T + Send) -> T {
    let ctx = ctx.unwrap_or_else(|| Err("CPU chosen".to_string()));
    if let Some(t) = track {
        t.stage("gate", false);
    }
    let held: Option<Arc<gpu::Ctx>> = ctx.as_ref().ok().cloned();
    let gate = held.as_ref().and_then(|c| c.gate(GATE_WAIT_S).map(|g| (c.clone(), g)));
    let ctx = match (&ctx, &gate) {
        (Ok(_), None) => {
            let m = format!("GPU busy for {GATE_WAIT_S:.0} s (another RF job holds the device): this job on the CPU tracer");
            super::diag::event("fallback", &m, false);
            Err(m)
        }
        _ => ctx,
    };
    if let (Some(t), Ok(c)) = (track, &ctx) {
        t.device(c);
    }
    let gated = gate.as_ref().map(|g| g.0.clone());
    let r = pool().install(move || gpu::under_gate(gated.as_deref(), || f(ctx)));
    drop(gate);
    r
}

impl Shared {
    /// Hand the worker a job (replaces one not started yet).
    pub fn send(&self, job: Job) {
        *self.job.lock().unwrap_or_else(|e| e.into_inner()) = Some(job);
        self.cv.notify_all();
    }
    /// The newest channel set, if one is ready (never blocks: try_lock).
    pub fn latest(&self) -> Option<Arc<ChannelSet>> {
        self.out.try_lock().ok().and_then(|o| o.clone())
    }
    /// Wait until job `version` is done (synchronous mode), at most `secs`.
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
    /// (P8) The watchdog's limit for the jobs (s).
    pub fn set_limit(&self, secs: f64) {
        self.limit_ms.store((secs * 1e3) as u64, Ordering::Relaxed);
    }
    pub fn limit_s(&self) -> f64 {
        match self.limit_ms.load(Ordering::Relaxed) {
            0 => super::diag::JOB_LIMIT_S,
            ms => ms as f64 * 1e-3,
        }
    }
    /// (P8) A job failed: the face says so for a while (`fault_note`).
    pub fn fault(&self, msg: String) {
        *lk(&self.fault) = Some((msg, std::time::Instant::now()));
    }
    /// (P8) The watchdog abandoned this worker's job: the module replaces the worker.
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
    /// (P8) The last fault, if younger than `secs`.
    pub fn fault_note(&self, secs: f64) -> Option<String> {
        self.fault.try_lock().ok().and_then(|f| f.as_ref().filter(|(_, t)| t.elapsed().as_secs_f64() < secs).map(|(m, _)| m.clone()))
    }
    /// A channel job is waiting or being computed (the heatmap worker gives the channel
    /// priority: design C7, "the probes' channel never waits for the heatmap").
    pub fn pending(&self) -> bool {
        self.busy.load(Ordering::Relaxed) || self.redo.load(Ordering::Relaxed) || self.job.try_lock().map_or(true, |j| j.is_some())
    }
}

/// Start a worker for `sh` (it ends when `stop` is set).
///
/// (P7) Before a job the worker waits for the CPU budget (`budget`: at most `CH_WAIT_S`, a newer
/// job replaces the waiting one) and the GPU duty when a GPU traced the last job, then picks the
/// reduction level from the measured cost of its jobs (continuous updates within `LAG_S`). A
/// job traced reduced is traced again at full quality once updates have stopped and the budget
/// allows (the same version, a new serial) — (P8) at the latest `REDO_MAX_S` after they stopped.
///
/// (P8) Each job is tracked (`diag`: stages, backend, the watchdog's limit); its device is gated
/// on this thread (`run_gated`); a panic in a job is caught (logged, the face told, the cache
/// dropped, the worker goes on); a job the watchdog abandoned is not published and this thread
/// ends (the module starts a new worker).
pub fn spawn(sh: Arc<Shared>) {
    let _ = std::thread::Builder::new().name("rf-worker".into()).spawn(move || {
        let mut cache = Cache::default();
        let mut ctl = super::budget::Ctl::default();
        let mut redo: Option<Job> = None;
        loop {
            let (mut job, is_redo) = {
                let mut j = lk(&sh.job);
                loop {
                    if sh.stop.load(Ordering::Relaxed) {
                        return;
                    }
                    if let Some(job) = j.take() {
                        redo = None;
                        sh.redo.store(false, Ordering::Relaxed);
                        break (job, false);
                    }
                    if let Some(r) = &redo {
                        // (the full-quality trace of a reduced job: once updates stopped and the
                        // budget is not owed — or, P8, `REDO_MAX_S` after they stopped: an engine
                        // side that takes the whole cap would never let the bucket fill, and the
                        // heatmap waits for this redo)
                        let since = ctl.last_end.map_or(f64::INFINITY, |t| t.elapsed().as_secs_f64());
                        let calm = since >= super::budget::CONT_S;
                        if calm && (super::budget::gov().snap().tok_s >= 0.0 || since >= super::budget::CONT_S + super::budget::REDO_MAX_S) {
                            let r = r.clone();
                            redo = None;
                            sh.redo.store(false, Ordering::Relaxed);
                            break (r, true);
                        }
                        j = sh.cv.wait_timeout(j, std::time::Duration::from_millis(50)).unwrap_or_else(|e| e.into_inner()).0;
                    } else {
                        j = sh.cv.wait(j).unwrap_or_else(|e| e.into_inner());
                    }
                }
            };
            let gov = super::budget::gov();
            let gpu = ctl.gpu.iter().any(|&g| g > 0.0);
            // (continuous: the job came within CONT_S of the last one's end — decided now, the
            // wait below takes longer)
            let cont = ctl.continuous();
            if !job.sync {
                gov.set_cap(job.cpu_cap);
                // the budget first (latest job wins meanwhile; `CH_WAIT_S` in all: a newer job
                // replaces the waiting one but does not restart the wait, or a drag faster than
                // the budget would hold the channel until it stops)
                let t_wait = std::time::Instant::now();
                loop {
                    let mut newer: Option<Job> = None;
                    let stop = &sh.stop;
                    let left = (super::budget::CH_WAIT_S - t_wait.elapsed().as_secs_f64()).max(0.0);
                    gov.wait(0.0, gpu, left, &mut || {
                        if let Ok(mut q) = sh.job.try_lock() {
                            if let Some(n) = q.take() {
                                newer = Some(n);
                            }
                        }
                        newer.is_some() || stop.load(Ordering::Relaxed)
                    });
                    match newer {
                        Some(n) if left > 0.0 => job = n,
                        Some(n) => {
                            job = n;
                            break;
                        }
                        None => break,
                    }
                }
            }
            let level = if job.sync || is_redo { 0 } else { ctl.choose_cont(&gov.snap(), super::budget::LAG_S, 1.0, gpu, cont) };
            let mut jb = job.clone();
            super::budget::reduce(&mut jb.tp, &mut jb.cpu_rays_log2, &mut jb.cpu_refl, level);
            if std::env::var_os("RF_GOV_DEBUG").is_some() {
                let s = gov.snap();
                eprintln!("[gov] channel job v{}: cont {cont}, redo {is_redo}, level {level}, costs {:?} par {:.2}, bucket {:.2} CPU-s, rho {:.2}, engine {:.1} %", job.version, ctl.cpu.map(|c| (c * 1e-9 * 100.0).round() / 100.0), ctl.par, s.tok_s, s.rho, 100.0 * s.share_eng);
            }
            sh.busy.store(true, Ordering::Relaxed);
            let v = job.version;
            let t0 = std::time::Instant::now();
            let (c0, g0) = (super::budget::pool_cpu_ns(), gov.gpu_total_ns());
            // (P8) tracked, gated on this thread, panics caught
            let n_tx = jb.scene.ants.iter().filter(|a| a.is_tx()).count();
            let track = super::diag::begin("channel", format!("v{v}{} ({n_tx} TX, {} probes, level {level})", if is_redo { " redo" } else { "" }, jb.scene.ants.len() - n_tx), if jb.sync { 0.0 } else { sh.limit_s() });
            track.backend(Choice::from_index(jb.tracer).label());
            {
                let w = Arc::downgrade(&sh);
                track.on_abandon(Box::new(move |m| {
                    if let Some(s) = w.upgrade() {
                        s.abandon(m);
                    }
                }));
            }
            let ctx = job_ctx(jb.tracer);
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run_gated(ctx, Some(&track), |c| compute(&jb, &mut cache, c, Some(&track)))));
            let wall = t0.elapsed();
            let cpu_ns = match (c0, super::budget::pool_cpu_ns()) {
                (Some(a), Some(b)) => b.saturating_sub(a) as f64,
                _ => {
                    // (no thread clocks here: busy time × the pool's threads, conservative)
                    let e = wall.as_nanos() as f64 * pool().current_num_threads() as f64;
                    gov.add_pool_estimate_ns(e as u64);
                    e
                }
            };
            let gpu_ns = gov.gpu_total_ns().saturating_sub(g0) as f64;
            if !job.sync {
                ctl.done(level, cpu_ns, gpu_ns, wall.as_secs_f64());
                sh.cost0_ns.store(ctl.cost_s(0).map_or(0, |c| (c * 1e9) as u64), Ordering::Relaxed);
            }
            if track.abandoned() {
                // (the watchdog gave up on it: the module has a new worker; nothing published)
                track.end(Some("finished after it was abandoned: dropped"));
                return;
            }
            match r {
                Ok(mut set) => {
                    track.backend(set.stats.backend.label());
                    track.end(None);
                    set.stats.gov = level;
                    set.stats.ms_cpu = cpu_ns * 1e-6;
                    set.stats.ms_gpu = gpu_ns * 1e-6;
                    *lk(&sh.out) = Some(Arc::new(set));
                }
                Err(p) => {
                    let m = format!("channel job panicked: {}", super::diag::panic_msg(&*p));
                    track.end(Some(&m));
                    // (whatever it left half built)
                    cache = Cache::default();
                    sh.fault(m);
                }
            }
            sh.busy_us.fetch_add(wall.as_micros() as u64, Ordering::Relaxed);
            sh.busy.store(false, Ordering::Relaxed);
            *lk(&sh.done) = v;
            sh.done_cv.notify_all();
            if level > 0 {
                redo = Some(job);
                sh.redo.store(true, Ordering::Relaxed);
            }
        }
    });
}

/// Poison-tolerant lock (P8: a panicked job must not wedge what it shared).
pub(crate) fn lk<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// What the worker keeps between jobs: pattern LUTs (by antenna and band) and the last trace
/// (geometry + paths, reused when only levels, phases, gains or the noise changed).
#[derive(Default)]
struct Cache {
    luts: HashMap<String, Arc<PatternLut>>,
    trace_key: String,
    trace: Option<(Arc<Geometry>, Arc<TraceOutput>, Backend, Option<Arc<gpu::Ctx>>)>,
}

/// A TX / probe resolved for the job.
pub(crate) struct Ant {
    /// the antenna's scene id (P6: the face's overlays)
    pub(crate) id: u32,
    pub(crate) pos: V2,
    pub(crate) az: f64,
    pub(crate) lut: Arc<PatternLut>,
    /// TX: feed index, complex weight (√mW of the power, or the band feed's gain; phase);
    /// probe: output jack, amplitude gain
    pub(crate) slot: usize,
    pub(crate) w: C64,
    /// (P8) the antenna's design without an automatic design frequency (type, settings, an
    /// explicit f0): the channel's trace cache key — a TX on auto follows its feed's carrier, and
    /// a carrier moved from the face changes the feed, not the scene (its paths are kept, their
    /// coefficients evaluated with the antenna for the new carrier)
    pub(crate) design: String,
}

/// The job's TX antennas and probes in scene order, with their pattern LUTs (cached by the
/// antenna's JSON and the band; shared with the heatmap worker, P5).
pub(crate) fn resolve_ants(job: &Job, luts: &mut HashMap<String, Arc<PatternLut>>, warn: &mut Vec<String>) -> (Vec<Ant>, Vec<Ant>) {
    let band = job.band;
    let sc = &job.scene;
    let coarse = band.coarse();
    if luts.len() > 64 {
        luts.clear();
    }
    // antennas → LUTs (cached by their JSON and the band)
    let mut get_lut = |a: &super::scene_json::AntJ, f_auto: f64, warn: &mut Vec<String>| -> Option<Arc<PatternLut>> {
        let key = format!("{}|{}|{:.0}|{:.0}|{:.0}", a.kind, serde_json::to_string(&a.p).unwrap_or_default(), if a.f0 > 0.0 { a.f0 * 1e6 } else { f_auto }, band.fc, band.fs);
        if let Some(l) = luts.get(&key) {
            return Some(l.clone());
        }
        match a.antenna(f_auto) {
            Ok(ant) => {
                let l = Arc::new(ant.lut(&coarse));
                luts.insert(key, l.clone());
                Some(l)
            }
            Err(e) => {
                warn.push(e);
                None
            }
        }
    };
    let mut txs: Vec<Ant> = Vec::new();
    let mut rxs: Vec<Ant> = Vec::new();
    for a in &sc.ants {
        if a.pol != "V" && !a.pol.is_empty() {
            warn.push(format!("antenna {}: polarisation {} not built (vertical only): vertical", a.id, a.pol));
        }
        let pos = V2::new(a.pos[0], a.pos[1]);
        let az = a.az.to_radians();
        if a.is_tx() {
            let Some(feed) = a.feed_index() else {
                warn.push(format!("TX {}: unknown feed \"{}\"", a.id, a.feed));
                continue;
            };
            let f_auto = if feed < 8 { job.feed_hz[feed] } else { band.fc };
            let Some(lut) = get_lut(a, f_auto, warn) else { continue };
            let amp = if feed < 8 { 10f64.powf(a.dbm / 20.0) } else { 10f64.powf(a.amp_db / 20.0) };
            let design = format!("{}|{}|{}", a.kind, serde_json::to_string(&a.p).unwrap_or_default(), if a.f0 > 0.0 { format!("{:.0}", a.f0 * 1e6) } else { "auto".into() });
            txs.push(Ant { id: a.id, pos, az, lut, slot: feed, w: C64::from_polar(amp, a.ph.to_radians()), design });
        } else {
            let out = (a.out.clamp(1, N_OUT as u32) - 1) as usize;
            let Some(lut) = get_lut(a, band.fc, warn) else { continue };
            rxs.push(Ant { id: a.id, pos, az, lut, slot: out, w: C64::new(10f64.powf(a.gain / 20.0), 0.0), design: String::new() });
        }
    }
    (txs, rxs)
}

/// Mean |p|² over angles at each LUT frequency (the antenna's azimuth-average gain η(1−|Γ|²)).
fn mean_gain(l: &PatternLut) -> Vec<f64> {
    (0..l.freqs.len()).map(|i| l.data[i * l.n_ang..(i + 1) * l.n_ang].iter().map(|v| v.norm_sqr()).sum::<f64>() / l.n_ang as f64).collect()
}

fn interp(xs: &[f64], ys: &[f64], x: f64) -> f64 {
    let n = xs.len();
    if n == 1 || x <= xs[0] {
        return ys[0];
    }
    if x >= xs[n - 1] {
        return ys[n - 1];
    }
    let j = xs.partition_point(|&g| g <= x).clamp(1, n - 1);
    let w = (x - xs[j - 1]) / (xs[j] - xs[j - 1]);
    ys[j - 1] * (1.0 - w) + ys[j] * w
}

/// One job without a worker (tests): a fresh cache; the device resolved and gated here (on the
/// pool: not gated, `Ctx::hold` tries).
#[cfg(test)]
pub(crate) fn compute_once(job: &Job) -> ChannelSet {
    let ctx = job_ctx(job.tracer).unwrap_or_else(|| Err("CPU chosen".into()));
    let c = ctx.as_ref().ok().cloned();
    let _g = c.as_ref().filter(|_| !in_pool()).and_then(|c| c.gate(600.0));
    gpu::under_gate(c.as_deref().filter(|_| _g.is_some()), || compute(job, &mut Cache::default(), ctx, None))
}

/// (P8, tests) A scene of world width 777.25 m makes the job hang (until `TEST_RELEASE` or 60 s:
/// the watchdog's test), 778.25 m makes it panic (the worker's recovery).
#[cfg(test)]
pub static TEST_RELEASE: AtomicBool = AtomicBool::new(false);
#[cfg(test)]
fn test_faults(job: &Job) {
    if job.scene.world.w == 777.25 {
        let t0 = std::time::Instant::now();
        while !TEST_RELEASE.load(Ordering::Relaxed) && t0.elapsed().as_secs_f64() < 60.0 {
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
    }
    if job.scene.world.w == 778.25 {
        panic!("test: a job that panics");
    }
}

/// Trace and build the channel set (`ctx`: the job's device, gated by its worker, or why none;
/// `track`: the job's stages for the watchdog and the log).
fn compute(job: &Job, cache: &mut Cache, ctx: Result<Arc<gpu::Ctx>, String>, track: Option<&super::diag::Track>) -> ChannelSet {
    let stage = |s: &'static str| {
        if let Some(t) = track {
            t.stage(s, true);
        }
    };
    stage("resolve");
    #[cfg(test)]
    test_faults(job);
    let t0 = std::time::Instant::now();
    let band = job.band;
    let mut warn = Vec::new();
    let sc = &job.scene;
    let (txs, rxs) = resolve_ants(job, &mut cache.luts, &mut warn);
    // the trace (reused when geometry, positions, patterns and tracer settings are the same;
    // a fallback trace is not kept, so the chosen backend is tried again at the next job)
    let choice = Choice::from_index(job.tracer);
    let tp_cpu = TraceParams { rays_log2: job.tp.rays_log2.min(job.cpu_rays_log2), max_refl: job.tp.max_refl.min(job.cpu_refl), ..job.tp.clone() };
    // (P5b: a reflector's default facet count follows the band's top frequency)
    let geo_scene = sc.geometry_band(band.fc + 0.5 * band.fs, &mut warn);
    let tkey = format!(
        "{:?}|{:?}|{:?}|{:?}|{:?}|{:?}",
        serde_json::to_string(&(&sc.walls, &sc.blocks, &sc.regions, &sc.mats, sc.t_junctions)).unwrap_or_default(),
        (serde_json::to_string(&sc.chains).unwrap_or_default(), band.fs.to_bits(), job.tp.po_rays_log2),
        // (P8: the antenna's design, not its LUT: an auto design frequency follows the feed's
        // carrier, which only weights the paths — the trees' amplitude cutoff, −120 dB, is the one
        // thing the pattern changes in the trace, and only for paths that far down)
        txs.iter().map(|t| (t.pos.x, t.pos.y, t.az, t.design.as_str())).collect::<Vec<_>>(),
        rxs.iter().map(|t| (t.pos.x, t.pos.y)).collect::<Vec<_>>(),
        (job.tp.rays_log2, job.tp.max_refl, job.tp.max_trans, job.tp.diff_order, job.tp.diff_rays_log2, job.tp.cutoff_db, job.tp.f_ref, job.tp.depth_db.to_bits(), job.tp.graze),
        (choice, tp_cpu.rays_log2, tp_cpu.max_refl)
    );
    let mut fallback = false;
    let mut traced = false;
    let (geo, out, backend, gctx) = match (&cache.trace, cache.trace_key == tkey) {
        (Some((g, o, b, c)), true) => (g.clone(), o.clone(), *b, c.clone()),
        _ => {
            traced = true;
            let geo = Arc::new(Geometry::build(&geo_scene));
            let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
                .iter()
                .map(|t| {
                    let (lut, az, f) = (t.lut.clone(), t.az, job.tp.f_ref);
                    Box::new(move |phi: f64| lut.eval(f, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
                })
                .collect();
            let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
            let rpos: Vec<V2> = rxs.iter().map(|r| r.pos).collect();
            let (out, backend, gctx) = if specs.is_empty() || rpos.is_empty() {
                (TraceOutput { paths: Vec::new(), trees: Vec::new(), stats: Default::default() }, Backend::Cpu, None)
            } else {
                stage("trace");
                let t = gpu::trace_on(ctx, choice, &geo, &specs, &rpos, &job.tp, &tp_cpu);
                fallback = !t.notes.is_empty();
                warn.extend(t.notes);
                (t.out, t.backend, t.ctx)
            };
            let out = Arc::new(out);
            if fallback {
                cache.trace_key.clear();
                cache.trace = None;
            } else {
                cache.trace_key = tkey;
                cache.trace = Some((geo.clone(), out.clone(), backend, gctx.clone()));
            }
            (geo, out, backend, gctx)
        }
    };
    let ms_trace = t0.elapsed().as_secs_f64() * 1e3;
    if out.stats.truncated {
        warn.push("ray tree truncated (record cap): weak paths may be missing".into());
    }
    let t1 = std::time::Instant::now();
    stage("paths → C_p");
    // the FIR / FFT size is the same for every pair (from ir_us), so every pair carries the same
    // `pre` bulk delay (DECISIONS 209): the probes stay aligned with each other
    let pre = job.tl.pre;
    let span = (job.tl.ir_us * 1e-6 * band.fs).ceil() as usize;
    let l = (span + pre).next_power_of_two().max(64);
    let n = 4 * l;
    // calibration (power): K(f) = λ/(4·cal_m) — free space at cal_m reads 3D Friis
    let cal = job.cal_m.max(1e-3);
    let kcal = |f: f64| (C0 / f / (4.0 * cal)).sqrt();
    // keep as much of the 2D wake (the ½H0 response's 1/√(t² − τ²) tail) as the window holds:
    // the guard after each pair's last path is the room the job's longest path leaves (at least
    // P1's 64). Cutting the wake 64 samples after the path left 0.13 dB of error at 1.25 MHz
    // from the band's lower edge (channel 2's vision carrier), 0.06 dB with it (DECISIONS 219;
    // the rest is the 32-tap precursor's, DECISIONS 209)
    let room = l - pre;
    let tau_max = out.paths.iter().map(|p| p.len / C0).filter(|&t| ((t * band.fs) as usize) + job.tl.guard + job.tl.taper <= room).fold(0.0, f64::max);
    let tlim = TimeLimit { guard: room.saturating_sub((tau_max * band.fs).ceil() as usize + job.tl.taper).max(job.tl.guard), ..job.tl };
    // per (TX, probe): C_p on the pair's grid (CPU, f64, calibrated), the paths the window holds
    struct Work {
        slots: (usize, usize),
        w: C64,
        grid: Vec<f64>,
        keep: Vec<PathCoef>,
        dropped: usize,
        n: usize,
        /// (P6) the face's overlay of the pair (paths now; |H| and the profile after the taps)
        ov: PairViz,
        amp: f64,
    }
    let mut work: Vec<Work> = Vec::new();
    for (ti, t) in txs.iter().enumerate() {
        for (ri, r) in rxs.iter().enumerate() {
            let ps: Vec<&Path> = out.paths.iter().filter(|p| p.tx == ti as u32 && p.rx == ri as u32).collect();
            if ps.is_empty() {
                continue;
            }
            // (P5b) pairs with physical-optics paths: a grid fine enough for the facets' own
            // frequency dependence (`Band::grid_po`)
            let l_po = ps.iter().flat_map(|p| p.ev.iter()).filter_map(|e| if let super::trace_cpu::Ev::P { prim, .. } = e { Some(geo.prims[*prim as usize].len) } else { None }).fold(0.0, f64::max);
            let grid = if l_po > 0.0 { band.grid_po(&[&t.lut, &r.lut], l_po) } else { band.grid(&[&t.lut, &r.lut]) };
            let (tl, tz, rl, rz) = (t.lut.clone(), t.az, r.lut.clone(), r.az);
            let tp = move |phi: f64, f: f64| tl.eval(f, phi - tz);
            let rp = move |phi: f64, f: f64| rl.eval(f, phi - rz);
            let mut pcs: Vec<PathCoef> = coefs(&geo, &ps, &grid, &tp, &rp, LossyWedge::Reciprocal);
            for pc in &mut pcs {
                for (c, &f) in pc.c.iter_mut().zip(&grid) {
                    *c *= kcal(f);
                }
            }
            // (P6) the pair's paths for the face: power at the TX's carrier, strongest first
            let amp = (t.w * r.w).norm();
            let f_c = if t.slot < 8 { job.feed_hz[t.slot] } else { band.fc };
            let ic = grid.iter().enumerate().min_by(|a, b| (a.1 - f_c).abs().total_cmp(&(b.1 - f_c).abs())).map_or(0, |x| x.0);
            let db = |c: C64| (20.0 * (c.norm() * amp).max(1e-30).log10()) as f32;
            let mut pv: Vec<PathViz> = ps
                .iter()
                .zip(&pcs)
                .map(|(p, pc)| PathViz {
                    pts: p.pts.iter().map(|q| [q.x as f32, q.y as f32]).collect(),
                    dbm: db(pc.c[ic]),
                    ns: (p.len / C0 * 1e9) as f32,
                    n_refl: p.n_refl.min(255) as u8,
                    n_diff: p.n_diff.min(255) as u8,
                    n_trans: p.trans.len().min(255) as u8,
                    po: p.ev.iter().any(|e| matches!(e, super::trace_cpu::Ev::P { .. })),
                })
                .collect();
            pv.sort_by(|a, b| b.dbm.total_cmp(&a.dbm));
            let n_paths = pv.len();
            pv.truncate(OV_PATHS);
            let ov = PairViz { tx_id: t.id, rx_id: r.id, dbm: t.slot < 8, f_hz: f_c, paths: pv, n_paths, h_db: Vec::new(), pdp_db: Vec::new() };
            let (keep, dropped, nn) = tl_keep(&band, &pcs, &tlim);
            debug_assert_eq!(nn, n);
            work.push(Work { slots: (t.slot, r.slot), w: t.w * r.w * (1.0 / n as f64), grid, keep, dropped, n: nn, ov, amp });
        }
    }
    // H on the band grid: the GPU H kernel when a GPU traced, else the CPU (`synth_h`)
    stage("H");
    let hjobs: Vec<gpu::hk::HJob> = work.iter().map(|w| gpu::hjob(&w.grid, &w.keep, w.n)).collect();
    let (hns, gpu_h) = gpu::synth_pairs(if backend == Backend::Cpu { None } else { gctx.as_deref() }, &band, &hjobs, &mut warn);
    drop(hjobs);
    stage("taps, noise");
    let mut acc: HashMap<(usize, usize), Vec<C64>> = HashMap::new();
    let mut dropped = 0;
    let mut ovs: Vec<PairViz> = Vec::new();
    for (wk, hn) in work.iter_mut().zip(&hns) {
        let taps = tl_finish(&band, &wk.keep, wk.dropped, hn, &tlim);
        dropped += taps.dropped;
        // (P6) |H(f)| over the band (the time-limited channel, bulk delay removed) and the
        // power-delay profile |h(t)|² from t = 0 (taps are IFFT(H)/N: a single path of
        // coefficient c peaks at |c|², the path's own power)
        let db = |x: f64| (20.0 * (x * wk.amp).max(1e-30).log10()) as f32;
        let nn = taps.n as isize;
        wk.ov.h_db = (0..OV_H).map(|k| (-nn / 2 + (k as isize * nn) / OV_H as isize).rem_euclid(nn) as usize).map(|i| db(taps.h_band(i).norm())).collect();
        let last = taps.taps.iter().rposition(|v| v.norm() > 0.0).unwrap_or(0);
        wk.ov.pdp_db = taps.taps.iter().take(last + 1).skip(taps.pre).map(|v| db(v.norm())).collect();
        ovs.push(std::mem::take(&mut wk.ov));
        let h = acc.entry(wk.slots).or_insert_with(|| vec![C64::new(0.0, 0.0); n]);
        for (y, x) in h.iter_mut().zip(&taps.h_fft) {
            *y += wk.w * x;
        }
    }
    let mut pairs: Vec<Pair> = acc.into_iter().map(|((feed, out), h)| Pair { feed, out, h: h.iter().map(|v| C::new(v.re as f32, v.im as f32)).collect() }).collect();
    pairs.sort_by_key(|p| (p.out, p.feed));
    // environmental noise per probe jack: N0(f) = kT0·F_a(f)·mean gain·gain², amplitude per bin
    // √(fs·N0/N) (power sums over the probes on a jack: independent)
    let mut noise: Vec<Option<Vec<f32>>> = (0..N_OUT).map(|_| None).collect();
    let mut noise_dbm = [f64::NEG_INFINITY; N_OUT];
    if job.env > 0 {
        let mut pw: Vec<Option<Vec<f64>>> = (0..N_OUT).map(|_| None).collect();
        for r in &rxs {
            let mg = mean_gain(&r.lut);
            let g2 = r.w.norm_sqr();
            let v = pw[r.slot].get_or_insert_with(|| vec![0.0; n]);
            for (k, y) in v.iter_mut().enumerate() {
                let nu = if k < n / 2 { k as f64 } else { k as f64 - n as f64 };
                let f = band.fc + nu * band.fs / n as f64;
                let n0 = 10f64.powf((KT0_DBM_HZ + fa_db(job.env, f).unwrap_or(-300.0)) / 10.0) * interp(&r.lut.freqs, &mg, f) * g2;
                *y += band.fs * n0 / n as f64;
            }
        }
        for (o, v) in pw.into_iter().enumerate() {
            if let Some(v) = v {
                noise_dbm[o] = 10.0 * v.iter().sum::<f64>().log10();
                noise[o] = Some(v.iter().map(|&p| p.sqrt() as f32).collect());
            }
        }
    }
    let stats = Stats { txs: txs.len(), probes: rxs.len(), paths: out.paths.len(), dropped, ms_trace, ms_channel: t1.elapsed().as_secs_f64() * 1e3, warnings: warn, backend, fallback, gpu_h, reduced: job.reduced, traced, ..Default::default() };
    let ov = Arc::new(Overlay { version: job.version, f_lo: band.fc - 0.5 * band.fs, fs: band.fs, pairs: ovs });
    ChannelSet { version: job.version, serial: next_serial(), band, l, n, pre, pairs, noise, noise_dbm, stats, ov }
}
