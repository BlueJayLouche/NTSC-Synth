//! (P7) The RF module's CPU / GPU budget (design §A.8, C7, D6.5, F; owner: the whole module at
//! most 25 % of the machine). One process-wide governor for every RF field module:
//!
//! * Measured, not assumed: the tracer pool's threads (`worker::pool`, the channel and heatmap
//!   traces / rasters) by their own CPU clocks (Linux `clock_gettime` on each thread's CPU clock,
//!   Windows `GetThreadTimes`; elsewhere the workers' busy time × the pool's threads), the engine
//!   side (modulators, band feeds, convolution) by the wall time of every rayon chunk of RF work
//!   (design F), the GPU by TIMESTAMP_QUERY intervals of every RF submission (wall time of the
//!   GPU part where the device has no timestamps).
//! * Held by a token bucket: the budget accrues at cap × cores CPU-seconds per second and holds
//!   at most `BURST_S` of it; every measured CPU-nanosecond is taken from it. A worker starts a
//!   job only when the bucket is not empty (the channel at most `CH_WAIT_S` late; the heatmap,
//!   display only, waits for half the bucket: its rate drops first). The engine side is never
//!   throttled (the audio / video path never waits): what it takes is missing for the tracers.
//!   The GPU has its own bucket at `GPU_DUTY` (30 % of the GPU's time, design D6.5).
//! * Quality: while updates follow each other (an edit, a drag, a modulated knob) the steady
//!   period is a job's cost over the budget rate; when that would exceed `LAG_S` (design C7: a
//!   full update within 2.5 s) the worker traces at a reduced level (`reduce`: rays halved per
//!   level, then the depth), chosen from the measured cost of the last jobs; the face says
//!   "quality reduced (budget)", and once the budget allows the worker traces the same job again
//!   at full quality by itself.
//!
//! Nothing here runs on the engine or UI thread but the cheap counters (`add_engine_ns`).

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

/// Bucket depth (s of budget): a single edit after a pause runs at once.
pub const BURST_S: f64 = 1.0;
/// Most wait of a channel job for the budget (s): the lag target; beyond it the channel runs
/// anyway (the engine side alone may take the whole cap: the probes must still follow).
pub const CH_WAIT_S: f64 = 2.5;
/// Design C7: a full update within 2.5 s (the channel lags an edit at most ~3 s).
pub const LAG_S: f64 = 2.5;
/// The heatmap's own lag target (display only, after the channel).
pub const HM_LAG_S: f64 = 3.0;
/// Design D6.5: the RF module's share of the GPU's time.
pub const GPU_DUTY: f64 = 0.30;
/// Design D6.5: target length of one GPU submission (frame pacing of the UI on the same GPU).
pub const SUBMIT_NS: f64 = 2.0e6;
/// Highest reduction level (`reduce`).
pub const MAX_LEVEL: u32 = 4;
/// Updates closer than this (s) after the previous job ended count as continuous.
pub const CONT_S: f64 = 1.0;
/// A job's cost at each reduction level relative to level 0 (`reduce`; measured: the office
/// floor's channel on the CPU tracer, `rf_budget_levels_cut_the_cost`, 4.13 / 1.62 / 0.68 / 0.42 /
/// 0.10 CPU-s). The level model between measured levels (it corrects itself from the levels a
/// worker measured).
pub const LEVEL_COST: [f64; MAX_LEVEL as usize + 1] = [1.0, 0.39, 0.165, 0.10, 0.024];
/// (P8) The most the buckets can owe, s of their rate: a debt beyond it (a 25 CPU-s heatmap at a
/// 0.5 CPU-s/s budget owes 50 s; a garbage GPU timestamp could owe hours) would hold every RF job
/// of the process for that long — the governor would wedge the field instead of pacing it.
pub const DEBT_MAX_S: f64 = 30.0;
/// (P8) A channel job traced reduced is traced again at full quality once the updates stopped and
/// the bucket is not owed — or at the latest this long after the updates stopped (the engine side
/// alone may take the whole cap for good: the bucket would never fill, the redo would never run
/// and the heatmap, which yields to it, would never update again).
pub const REDO_MAX_S: f64 = 10.0;
/// (P8) A GPU pass longer than this (ns) is a timestamp error, not GPU time (a real pass that long
/// trips the OS's GPU watchdog first: Windows TDR 2 s).
pub const TS_MAX_NS: f64 = 10.0e9;
/// The heatmap's first estimate of its CPU cost: the channel's level-0 cost of the same scene ×
/// this (measured here: the office floor's CPU heatmap 23.1 CPU-s, its channel 3.8); then learned
/// per job.
pub const HM_PER_CH: f64 = 6.0;

// ------------------------------------------------------------------------------------------------
// thread CPU clocks (no new crate: libc / kernel32 are linked by std)

#[cfg(all(target_os = "linux", target_pointer_width = "64"))]
mod clk {
    #[repr(C)]
    struct Ts {
        s: i64,
        ns: i64,
    }
    extern "C" {
        fn clock_gettime(c: i32, t: *mut Ts) -> i32;
        fn pthread_self() -> usize;
        fn pthread_getcpuclockid(t: usize, c: *mut i32) -> i32;
    }
    pub type Clock = i32;
    /// CLOCK_THREAD_CPUTIME_ID
    const THREAD: i32 = 3;
    pub fn this() -> Option<Clock> {
        let mut c = 0i32;
        // SAFETY: pthread_self is always valid for the calling thread; c is a valid out pointer.
        (unsafe { pthread_getcpuclockid(pthread_self(), &mut c) } == 0).then_some(c)
    }
    pub fn read(c: Clock) -> Option<u64> {
        let mut t = Ts { s: 0, ns: 0 };
        // SAFETY: t is a valid timespec (64-bit Linux layout); c a clock id from `this`.
        (unsafe { clock_gettime(c, &mut t) } == 0).then(|| t.s as u64 * 1_000_000_000 + t.ns as u64)
    }
    pub fn own() -> Option<u64> {
        read(THREAD)
    }
}

#[cfg(windows)]
mod clk {
    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentThreadId() -> u32;
        fn GetCurrentThread() -> isize;
        fn OpenThread(access: u32, inherit: i32, id: u32) -> isize;
        fn GetThreadTimes(h: isize, creation: *mut u64, exit: *mut u64, kernel: *mut u64, user: *mut u64) -> i32;
    }
    /// a thread HANDLE (pointer sized)
    pub type Clock = isize;
    const THREAD_QUERY_LIMITED_INFORMATION: u32 = 0x0800;
    pub fn this() -> Option<Clock> {
        // SAFETY: plain Win32 calls; the handle is kept for the thread's (the process's) life.
        let h = unsafe { OpenThread(THREAD_QUERY_LIMITED_INFORMATION, 0, GetCurrentThreadId()) };
        (h != 0).then_some(h)
    }
    pub fn read(h: Clock) -> Option<u64> {
        let (mut c, mut e, mut k, mut u) = (0u64, 0u64, 0u64, 0u64);
        // SAFETY: FILETIME is two u32 (low, high): the layout of a little-endian u64; h is valid.
        (unsafe { GetThreadTimes(h, &mut c, &mut e, &mut k, &mut u) } != 0).then(|| (k + u) * 100)
    }
    pub fn own() -> Option<u64> {
        // SAFETY: the pseudo handle of the calling thread
        read(unsafe { GetCurrentThread() })
    }
}

#[cfg(not(any(all(target_os = "linux", target_pointer_width = "64"), windows)))]
mod clk {
    pub type Clock = ();
    pub fn this() -> Option<Clock> {
        None
    }
    pub fn read(_: Clock) -> Option<u64> {
        None
    }
    pub fn own() -> Option<u64> {
        None
    }
}

/// The calling thread's CPU clock, readable from any thread (tests: measuring a pool).
pub fn this_thread_clock() -> Option<Box<dyn Fn() -> Option<u64> + Send>> {
    let c = clk::this()?;
    Some(Box::new(move || clk::read(c)))
}

/// CPU time of the calling thread, ns (None: no thread clock on this platform).
pub fn thread_cpu_ns() -> Option<u64> {
    clk::own()
}

static POOL_CLOCKS: Mutex<Vec<clk::Clock>> = Mutex::new(Vec::new());
static POOL_BAD: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Called by every tracer-pool thread when it starts (`worker::pool`).
pub fn register_pool_thread() {
    match clk::this() {
        Some(c) => POOL_CLOCKS.lock().unwrap_or_else(|e| e.into_inner()).push(c),
        None => POOL_BAD.store(true, Ordering::Relaxed),
    }
}

/// Total CPU time of the tracer pool's threads so far, ns (None: not measurable here).
pub fn pool_cpu_ns() -> Option<u64> {
    if POOL_BAD.load(Ordering::Relaxed) {
        return None;
    }
    let cl = POOL_CLOCKS.lock().unwrap_or_else(|e| e.into_inner());
    if cl.is_empty() {
        return None;
    }
    cl.iter().map(|&c| clk::read(c)).sum()
}

pub fn cores() -> usize {
    std::thread::available_parallelism().map_or(1, |n| n.get())
}

// ------------------------------------------------------------------------------------------------
// the governor

/// What the governor knows now.
#[derive(Clone, Copy, Debug, Default)]
pub struct Snap {
    /// CPU budget in the bucket, CPU-seconds (negative: owed)
    pub tok_s: f64,
    /// budget rate, CPU-seconds per second (cap × cores)
    pub rho: f64,
    /// the cap (fraction of the machine)
    pub cap: f64,
    /// measured RF share of the machine over the last ~2 s (0…1): all of it, the engine side
    pub share: f64,
    pub share_eng: f64,
    /// GPU budget in its bucket (GPU-seconds), the GPU duty over the last ~2 s (0…1)
    pub gtok_s: f64,
    pub gpu_duty: f64,
}

struct St {
    t: Instant,
    tok: f64,
    gtok: f64,
    pool_seen: Option<u64>,
    est_seen: u64,
    eng_seen: u64,
    gpu_seen: u64,
    cap: f64,
    cap_t: Option<Instant>,
    /// (time, total CPU ns, engine ns, GPU ns) samples for the measured shares
    hist: VecDeque<(Instant, u64, u64, u64)>,
    total: u64,
    eng_total: u64,
    gpu_total: u64,
}

pub struct Governor {
    st: Mutex<St>,
    eng_ns: AtomicU64,
    gpu_ns: AtomicU64,
    /// pool CPU estimated from busy time (platforms without thread clocks)
    est_ns: AtomicU64,
    /// the GPU per-kernel profile for the performance log
    prof: Mutex<std::collections::BTreeMap<&'static str, (f64, f64, u64)>>,
}

/// The process-wide governor.
pub fn gov() -> &'static Governor {
    static G: OnceLock<Governor> = OnceLock::new();
    G.get_or_init(|| Governor {
        st: Mutex::new(St { t: Instant::now(), tok: 0.25 * cores() as f64 * BURST_S * 1e9, gtok: GPU_DUTY * BURST_S * 1e9, pool_seen: None, est_seen: 0, eng_seen: 0, gpu_seen: 0, cap: 0.25, cap_t: None, hist: VecDeque::new(), total: 0, eng_total: 0, gpu_total: 0 }),
        eng_ns: AtomicU64::new(0),
        gpu_ns: AtomicU64::new(0),
        est_ns: AtomicU64::new(0),
        prof: Mutex::new(Default::default()),
    })
}

impl Governor {
    /// Engine-side RF work (a rayon chunk's wall time), ns.
    pub fn add_engine_ns(&self, ns: u64) {
        self.eng_ns.fetch_add(ns, Ordering::Relaxed);
    }
    /// GPU time of RF submissions, ns (timestamps, or the wall time of the GPU part).
    pub fn add_gpu_ns(&self, ns: u64) {
        self.gpu_ns.fetch_add(ns, Ordering::Relaxed);
    }
    /// All GPU time reported so far, ns (a job's share: the difference around it).
    pub fn gpu_total_ns(&self) -> u64 {
        self.gpu_ns.load(Ordering::Relaxed)
    }
    /// Tracer-pool CPU where no thread clock exists: a job's wall time × the pool's threads.
    pub fn add_pool_estimate_ns(&self, ns: u64) {
        self.est_ns.fetch_add(ns, Ordering::Relaxed);
    }
    /// (tests) A fresh budget: a full bucket, no shares, and what was measured so far (the
    /// suite's other tests' synchronous traces on the shared tracer pool) not owed — as at an
    /// app's start.
    #[cfg(test)]
    pub fn reset_for_test(&self) {
        let mut s = self.st.lock().unwrap_or_else(|e| e.into_inner());
        let rho = s.cap * cores() as f64;
        s.t = Instant::now();
        s.tok = rho * BURST_S * 1e9;
        s.gtok = GPU_DUTY * BURST_S * 1e9;
        if let Some(p) = pool_cpu_ns() {
            s.pool_seen = Some(p);
        }
        s.est_seen = self.est_ns.load(Ordering::Relaxed);
        s.eng_seen = self.eng_ns.load(Ordering::Relaxed);
        s.gpu_seen = self.gpu_ns.load(Ordering::Relaxed);
        s.hist.clear();
    }
    /// (P8, the watchdog's recovery) Forget what the buckets owe (what was measured stays).
    pub fn reset_debt(&self) {
        let mut s = self.st.lock().unwrap_or_else(|e| e.into_inner());
        s.tok = s.tok.max(0.0);
        s.gtok = s.gtok.max(0.0);
    }
    /// One GPU kernel / submission timing for the performance log (ns).
    pub fn prof_gpu(&self, what: &'static str, ns: f64) {
        let mut p = self.prof.lock().unwrap_or_else(|e| e.into_inner());
        let e = p.entry(what).or_insert((0.0, 0.0, 0));
        e.0 += ns;
        e.1 = e.1.max(ns);
        e.2 += 1;
    }
    /// The cap (fraction of the machine) a module asks for; the smallest asked within 2 s holds.
    pub fn set_cap(&self, cap: f64) {
        let mut s = self.st.lock().unwrap_or_else(|e| e.into_inner());
        let now = Instant::now();
        let stale = s.cap_t.is_none_or(|t| now.duration_since(t).as_secs_f64() > 2.0);
        if stale || cap <= s.cap {
            s.cap = cap.clamp(0.01, 1.0);
            s.cap_t = Some(now);
        }
    }

    /// Refill the buckets, take what was measured since the last call, return the state.
    pub fn snap(&self) -> Snap {
        let mut s = self.st.lock().unwrap_or_else(|e| e.into_inner());
        let now = Instant::now();
        let dt = now.duration_since(s.t).as_secs_f64();
        s.t = now;
        let rho = s.cap * cores() as f64;
        // measured since the last call
        let pool = pool_cpu_ns();
        let d_pool = match (pool, s.pool_seen) {
            (Some(p), Some(q)) => p.saturating_sub(q),
            _ => 0,
        };
        if pool.is_some() {
            s.pool_seen = pool;
        }
        let est = self.est_ns.load(Ordering::Relaxed);
        let d_est = est.saturating_sub(s.est_seen);
        s.est_seen = est;
        let eng = self.eng_ns.load(Ordering::Relaxed);
        let d_eng = eng.saturating_sub(s.eng_seen);
        s.eng_seen = eng;
        let gpu = self.gpu_ns.load(Ordering::Relaxed);
        let d_gpu = gpu.saturating_sub(s.gpu_seen);
        s.gpu_seen = gpu;
        let d_cpu = d_pool + d_est + d_eng;
        let cap_tok = rho * BURST_S * 1e9;
        // (P8) the debt is bounded (`DEBT_MAX_S`)
        s.tok = (s.tok + rho * dt * 1e9 - d_cpu as f64).min(cap_tok).max(-DEBT_MAX_S * rho * 1e9);
        s.gtok = (s.gtok + GPU_DUTY * dt * 1e9 - d_gpu as f64).min(GPU_DUTY * BURST_S * 1e9).max(-DEBT_MAX_S * GPU_DUTY * 1e9);
        s.total += d_cpu;
        s.eng_total += d_eng;
        s.gpu_total += d_gpu;
        let (tot, et, gt) = (s.total, s.eng_total, s.gpu_total);
        if s.hist.back().is_none_or(|h| now.duration_since(h.0).as_secs_f64() >= 0.1) {
            s.hist.push_back((now, tot, et, gt));
        }
        while s.hist.len() > 2 && now.duration_since(s.hist[1].0).as_secs_f64() > 2.0 {
            s.hist.pop_front();
        }
        let (share, share_eng, duty) = match s.hist.front() {
            Some(h0) if now.duration_since(h0.0).as_secs_f64() > 0.2 => {
                let w = now.duration_since(h0.0).as_secs_f64() * 1e9;
                let c = cores() as f64;
                ((tot - h0.1) as f64 / (w * c), (et - h0.2) as f64 / (w * c), (gt - h0.3) as f64 / w)
            }
            _ => (0.0, 0.0, 0.0),
        };
        Snap { tok_s: s.tok * 1e-9, rho, cap: s.cap, share, share_eng, gtok_s: s.gtok * 1e-9, gpu_duty: duty }
    }

    /// Wait (in steps, on the calling worker thread) until the CPU bucket holds `min_tok_s` and,
    /// with `gpu`, the GPU bucket is not empty — at most `max_s`, or until `stop()` (a newer job,
    /// the module gone). Returns the time waited (s).
    pub fn wait(&self, min_tok_s: f64, gpu: bool, max_s: f64, stop: &mut dyn FnMut() -> bool) -> f64 {
        let t0 = Instant::now();
        loop {
            let s = self.snap();
            let need = (min_tok_s - s.tok_s).max(0.0) / s.rho.max(1e-6);
            let gneed = if gpu { (-s.gtok_s).max(0.0) / GPU_DUTY } else { 0.0 };
            let w = need.max(gneed);
            let el = t0.elapsed().as_secs_f64();
            if w <= 0.0 || el >= max_s || stop() {
                return el;
            }
            std::thread::sleep(std::time::Duration::from_secs_f64(w.min(max_s - el).clamp(0.002, 0.02)));
        }
    }

    /// The performance log's RF section (P7: the numbers the owner's machine reports).
    pub fn report(&self) -> String {
        let s = self.snap();
        let mut o = format!(
            "RF field (radio waves): CPU {:.1} % of the machine (cap {:.0} %; engine side {:.1} %), GPU duty {:.1} % (cap {:.0} %), {} hardware threads, tracer pool {} threads\n",
            100.0 * s.share,
            100.0 * s.cap,
            100.0 * s.share_eng,
            100.0 * s.gpu_duty,
            100.0 * GPU_DUTY,
            cores(),
            POOL_CLOCKS.lock().unwrap_or_else(|e| e.into_inner()).len()
        );
        let p = self.prof.lock().unwrap_or_else(|e| e.into_inner());
        for (k, (sum, max, n)) in p.iter() {
            o.push_str(&format!("  GPU {k:<28} {n:6} × avg {:8.3} ms, worst {:8.3} ms\n", sum / (*n).max(1) as f64 * 1e-6, max * 1e-6));
        }
        o
    }
}

// ------------------------------------------------------------------------------------------------
// per-worker quality control

/// What one worker measured of its jobs: cost per reduction level (EMA), parallel speed-up, and
/// when the last job ended (continuous updates).
#[derive(Clone, Debug, Default)]
pub struct Ctl {
    /// CPU ns and GPU ns of a job at each level (0: unknown)
    pub cpu: [f64; MAX_LEVEL as usize + 1],
    pub gpu: [f64; MAX_LEVEL as usize + 1],
    /// CPU time / wall time of the last job (the pool's effective threads)
    pub par: f64,
    pub last_end: Option<Instant>,
    /// the level the last job ran at
    pub level: u32,
}

impl Ctl {
    /// Cost of a level from the measured ones (the nearest measured level, scaled by
    /// `LEVEL_COST`).
    fn cost(v: &[f64], l: usize) -> Option<f64> {
        (0..v.len()).filter(|&i| v[i] > 0.0).min_by_key(|&i| (i as i64 - l as i64).abs()).map(|i| v[i] * LEVEL_COST[l] / LEVEL_COST[i])
    }
    /// The level for the next job: the least reduction whose predicted lag fits `lag_s` — while
    /// updates are continuous the steady period (cost over the budget rate `rho`, GPU cost over
    /// its duty), else the job's own run time (cost over the pool's threads). `share`: the part
    /// of the budget this worker may plan with.
    pub fn choose(&self, s: &Snap, lag_s: f64, share: f64, gpu: bool) -> u32 {
        self.choose_cont(s, lag_s, share, gpu, self.continuous())
    }
    /// `choose` with continuity decided by the caller (when the job arrived: before the
    /// budget wait, which itself takes longer than `CONT_S`).
    /// A job that starts with the bucket owed (its wait ran out) is paid for like a continuous
    /// one: its own run time alone would add to the debt. An isolated job's cost must be paid
    /// within the lag from the bucket and the budget rate left by the engine side.
    pub fn choose_cont(&self, s: &Snap, lag_s: f64, share: f64, gpu: bool, cont: bool) -> u32 {
        let cont = cont || s.tok_s < 0.0;
        let par = self.par.max(1.0);
        // (what the engine side takes is not there for the tracers)
        let avail = (s.rho - s.share_eng * cores() as f64).max(0.1 * s.rho);
        for l in 0..=MAX_LEVEL as usize {
            let Some(c) = Ctl::cost(&self.cpu, l) else { return 0 };
            let g = if gpu { Ctl::cost(&self.gpu, l).unwrap_or(0.0) } else { 0.0 };
            let run = c * 1e-9 / par;
            // (continuous: the steady period; isolated: its run time, and paid for within the lag
            // from the bucket and the budget the engine side leaves — an edit's burst must not
            // take what the engine side's share and the cap leave for several seconds)
            let lag = if cont { (c * 1e-9 / (avail * share).max(1e-6)).max(g * 1e-9 / GPU_DUTY).max(run) } else { run.max((c * 1e-9 - s.tok_s.max(0.0)).max(0.0) / (avail * share).max(1e-6)) };
            if lag <= lag_s {
                return l as u32;
            }
        }
        MAX_LEVEL
    }
    /// (the heatmap while updates are continuous) The least reduction whose job fits `fit_s`
    /// CPU-seconds (and the GPU bucket's 0.8): a display update must not run up a debt the
    /// channel would then wait for.
    pub fn choose_fit(&self, fit_s: f64, gpu: bool) -> u32 {
        for l in 0..=MAX_LEVEL as usize {
            let Some(c) = Ctl::cost(&self.cpu, l) else { return 0 };
            let g = if gpu { Ctl::cost(&self.gpu, l).unwrap_or(0.0) } else { 0.0 };
            if c * 1e-9 <= fit_s && g * 1e-9 <= 0.8 * GPU_DUTY * BURST_S {
                return l as u32;
            }
        }
        MAX_LEVEL
    }
    /// Continuous updates: the last job ended less than `CONT_S` ago.
    pub fn continuous(&self) -> bool {
        self.last_end.is_some_and(|t| t.elapsed().as_secs_f64() < CONT_S)
    }
    /// The predicted CPU cost (s) of a level (None: nothing measured).
    pub fn cost_s(&self, l: u32) -> Option<f64> {
        Ctl::cost(&self.cpu, l as usize).map(|c| c * 1e-9)
    }
    /// Record a finished job (CPU ns, GPU ns, wall s) at `level`.
    ///
    /// The model is the last measured level (the others follow by `LEVEL_COST`), averaged with
    /// the prediction while the two agree within 2× — else (another scene) the new measurement
    /// replaces it.
    pub fn done(&mut self, level: u32, cpu_ns: f64, gpu_ns: f64, wall_s: f64) {
        let l = (level.min(MAX_LEVEL)) as usize;
        let upd = |v: &mut [f64; MAX_LEVEL as usize + 1], new: f64| {
            let new = match Ctl::cost(&v[..], l) {
                Some(p) if p > 0.0 && new > 0.0 && (0.5..=2.0).contains(&(new / p)) => 0.5 * p + 0.5 * new,
                _ => new,
            };
            *v = [0.0; MAX_LEVEL as usize + 1];
            v[l] = new;
        };
        upd(&mut self.cpu, cpu_ns.max(1e3));
        upd(&mut self.gpu, gpu_ns);
        if wall_s > 1e-3 {
            self.par = (cpu_ns * 1e-9 / wall_s).clamp(0.25, cores() as f64);
        }
        self.level = level;
        self.last_end = Some(Instant::now());
    }
}

/// The settings of a reduction level (P7, design C7 / F "trace quality"): rays (TX, vertex and
/// facet fans, the CPU tracer's cap) halved per level, and the tree's depth cut, which is what
/// costs (the office floor on the CPU tracer, DECISIONS 275: rays halved −3 %, depth 40 → 30 dB
/// −15 %, → 20 dB −53 %, transmissions 16 → 4 −49 %, → 2 −84 %; reflections 4 → 3 −1 %): level 1
/// the interaction-loss depth 20 dB shallower; 2 also wall transmissions ≤ 4 and reflections ≤ 4;
/// 3 the depth −25 dB, reflections ≤ 3; 4 transmissions ≤ 2 (as drag quality does), diffraction
/// order ≤ 1. Returns whether anything changed.
pub fn reduce(tp: &mut super::trace_cpu::TraceParams, cpu_rays_log2: &mut u32, cpu_refl: &mut u32, level: u32) -> bool {
    if level == 0 {
        return false;
    }
    let d = level;
    tp.rays_log2 = tp.rays_log2.saturating_sub(d).max(8);
    tp.diff_rays_log2 = tp.diff_rays_log2.saturating_sub(d).max(6);
    tp.po_rays_log2 = tp.po_rays_log2.saturating_sub(d).max(6);
    *cpu_rays_log2 = cpu_rays_log2.saturating_sub(d).max(8);
    let cut = [0.0, 20.0, 20.0, 25.0, 25.0][level.min(MAX_LEVEL) as usize];
    tp.depth_db = (tp.depth_db - cut).max(10.0);
    if level >= 2 {
        tp.max_refl = tp.max_refl.min(4);
        *cpu_refl = (*cpu_refl).min(4);
        tp.max_trans = tp.max_trans.min(4);
    }
    if level >= 3 {
        tp.max_refl = tp.max_refl.min(3);
        *cpu_refl = (*cpu_refl).min(3);
    }
    if level >= 4 {
        tp.max_trans = tp.max_trans.min(2);
        tp.diff_order = tp.diff_order.min(1);
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The bucket: a full bucket lets a job start at once; a debt makes `wait` wait about debt /
    /// rate; the level controller reduces when the steady period would exceed the lag.
    #[test]
    fn rf_budget_bucket_and_levels() {
        let _cap = crate::rf::test_cap::Cap::new("rf_budget_bucket_and_levels", 120.0);
        let s = Snap { tok_s: 0.5, rho: 0.5, cap: 0.25, ..Default::default() };
        let mut c = Ctl::default();
        assert_eq!(c.choose(&s, LAG_S, 1.0, false), 0, "nothing measured: full quality");
        // a 4 CPU-s job, isolated: run time 4 s on one thread → level 1 (1.6 s, `LEVEL_COST`; paid
        // from the 0.5 CPU-s bucket and 0.5 CPU-s/s within 2.1 s)
        c.done(0, 4e9, 0.0, 4.0);
        c.last_end = Some(Instant::now() - std::time::Duration::from_secs(5));
        assert_eq!(c.choose(&s, LAG_S, 1.0, false), 1);
        // continuous: period = cost / 0.5 CPU-s/s → 8 s at level 0, 3.1 s at 1, 1.3 s at level 2
        c.last_end = Some(Instant::now());
        assert_eq!(c.choose(&s, LAG_S, 1.0, false), 2);
        // a GPU job of 1 GPU-s at 30 % duty: 3.3 s at level 0, 1.3 at level 1 (CPU cheap)
        let mut g = Ctl::default();
        g.done(0, 1e6, 1e9, 1.0);
        assert_eq!(g.choose(&s, LAG_S, 1.0, true), 1);
        // thread clocks work here (the test machine is Linux)
        if cfg!(target_os = "linux") {
            let a = thread_cpu_ns().unwrap();
            let mut x = 0u64;
            for i in 0..20_000_000u64 {
                x = x.wrapping_mul(6364136223846793005).wrapping_add(i);
            }
            std::hint::black_box(x);
            assert!(thread_cpu_ns().unwrap() > a);
        }
    }
}
