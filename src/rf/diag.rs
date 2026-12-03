//! (P8) RF job diagnostics and the watchdog (owner report after v0.8.100: the field stopped
//! updating for good, also in a new module).
//!
//! * Every RF job (a channel trace, a heatmap field, a GPU convolution frame) is a `Track`
//!   while it runs: what it is, its module and version, its stage (`stage("trace")`: the
//!   backend gate, the trace, the H kernel, the raster …), the device it holds, when it started.
//! * The watchdog thread (started with the first track) abandons a track that runs past its
//!   limit (the `job_limit` param, 120 s by default: generous — the office floor's full CPU
//!   heatmap is ~25 CPU-s here): it logs the track with its stage, marks the device it holds
//!   lost (the next job makes a new one: a job stuck in a GPU wait keeps the old device's run
//!   lock, not the new one's), renews the tracer pool when the job was stuck inside it (a stuck
//!   pool thread would hold every later job), and tells the module (`on_abandon`), which starts a
//!   fresh worker and shows "job abandoned (watchdog)" on its face. Nothing is killed: a stuck
//!   thread stays stuck, but nothing waits for it any more.
//! * The last `RING` events (job ends with stage times and backend, fallbacks, errors, panics,
//!   watchdog actions) are kept and written to `rf_log.txt` in the `logs` folder beside the program (the
//!   performance log's place), at most every `WRITE_S` and at once after an error, so the owner
//!   can send it; the inspector and the performance log show the tail.
//!
//! Locks here are short (no job work under them) and poison-tolerant.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::Instant;

/// Events kept (and written).
pub const RING: usize = 200;
/// Most often the log file is rewritten (s); an error writes at once.
pub const WRITE_S: f64 = 3.0;
/// Default job limit (s): the `job_limit` param.
pub const JOB_LIMIT_S: f64 = 120.0;

fn lk<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn t_start() -> Instant {
    static T: OnceLock<Instant> = OnceLock::new();
    *T.get_or_init(Instant::now)
}

struct Ring {
    ev: VecDeque<String>,
    dirty: bool,
    /// an error came: write at the next watchdog tick
    urgent: bool,
    last_write: Option<Instant>,
    /// the file written (None: not yet / not writable)
    path: Option<String>,
}

fn ring() -> &'static Mutex<Ring> {
    static R: OnceLock<Mutex<Ring>> = OnceLock::new();
    R.get_or_init(|| Mutex::new(Ring { ev: VecDeque::new(), dirty: false, urgent: false, last_write: None, path: None }))
}

/// Log one event (`err`: write the file now).
pub fn event(kind: &str, msg: &str, err: bool) {
    let line = format!("{:9.3} s  {kind:<9} {msg}", t_start().elapsed().as_secs_f64());
    if std::env::var_os("RF_DIAG_DEBUG").is_some() {
        eprintln!("[rf] {line}");
    }
    {
        let mut r = lk(ring());
        r.ev.push_back(line);
        while r.ev.len() > RING {
            r.ev.pop_front();
        }
        r.dirty = true;
        r.urgent |= err;
    }
    // (the file is written by the watchdog thread: never on the caller's, which may be the
    // engine's)
    watchdog();
}

/// The newest `n` events, oldest first.
pub fn tail(n: usize) -> Vec<String> {
    let r = lk(ring());
    r.ev.iter().skip(r.ev.len().saturating_sub(n)).cloned().collect()
}

/// Where the log goes: `RF_LOG` (a file path), else `rf_log.txt` in the logs folder
/// (`hiccup::log_dir`); none in the unit tests unless `RF_LOG` is set.
fn log_path() -> Option<std::path::PathBuf> {
    if let Some(p) = std::env::var_os("RF_LOG") {
        return Some(p.into());
    }
    if cfg!(test) {
        return None;
    }
    Some(crate::hiccup::log_dir().join("rf_log.txt"))
}

/// Rewrite the log file if events came since (rate-limited; `now` or an error: at once).
pub fn flush(now: bool) {
    let text = {
        let mut r = lk(ring());
        if !r.dirty || (!now && !r.urgent && r.last_write.is_some_and(|t| t.elapsed().as_secs_f64() < WRITE_S)) {
            return;
        }
        r.dirty = false;
        r.urgent = false;
        r.last_write = Some(Instant::now());
        r.ev.iter().cloned().collect::<Vec<_>>().join("\n")
    };
    let Some(p) = log_path() else { return };
    // (the GPU and budget state as of now: non-blocking reads)
    let head = format!(
        "NTSC Synth RF field log (radio-waves module) — the last {RING} RF job events, oldest first; send this file with a report.\nversion: {}\nmachine: {} hardware threads, RF tracer pool {} threads\n{}\n{}\n\nevents (s since the first RF job):\n",
        option_env!("NTSC_SYNTH_VERSION").unwrap_or("dev build"),
        super::budget::cores(),
        super::worker::pool_threads(),
        super::gpu::status_text(),
        super::budget::gov().report().trim_end()
    );
    let ok = std::fs::write(&p, format!("{head}{text}\n")).is_ok();
    lk(ring()).path = ok.then(|| p.display().to_string());
}

/// The log file written so far (the inspector's line).
pub fn log_file() -> Option<String> {
    lk(ring()).path.clone()
}

/// A running RF job (see the module doc).
pub struct Track {
    pub id: u64,
    pub what: &'static str,
    pub label: String,
    t0: Instant,
    limit_s: f64,
    st: Mutex<TrackSt>,
    abandoned: AtomicBool,
    on_abandon: Mutex<Option<Box<dyn FnOnce(String) + Send>>>,
}

struct TrackSt {
    stage: &'static str,
    stage_t: Instant,
    /// (stage, ms) of the stages done
    done: Vec<(&'static str, f64)>,
    backend: String,
    dev: Option<Weak<super::gpu::Ctx>>,
    /// the stage runs on the tracer pool (a stuck pool thread: the pool is renewed)
    in_pool: bool,
}

fn tracks() -> &'static Mutex<Vec<Arc<Track>>> {
    static T: OnceLock<Mutex<Vec<Arc<Track>>>> = OnceLock::new();
    T.get_or_init(|| Mutex::new(Vec::new()))
}

static NEXT: AtomicU64 = AtomicU64::new(1);
/// (tests) jobs the watchdog abandoned so far
pub static ABANDONED: AtomicU64 = AtomicU64::new(0);

/// Start tracking a job (`limit_s` ≤ 0: no limit).
pub fn begin(what: &'static str, label: String, limit_s: f64) -> Arc<Track> {
    watchdog();
    let t = Arc::new(Track {
        id: NEXT.fetch_add(1, Ordering::Relaxed),
        what,
        label,
        t0: Instant::now(),
        limit_s,
        st: Mutex::new(TrackSt { stage: "start", stage_t: Instant::now(), done: Vec::new(), backend: String::new(), dev: None, in_pool: false }),
        abandoned: AtomicBool::new(false),
        on_abandon: Mutex::new(None),
    });
    lk(tracks()).push(t.clone());
    t
}

impl Track {
    /// The job enters `stage` (`in_pool`: it runs on the tracer pool).
    pub fn stage(&self, stage: &'static str, in_pool: bool) {
        let mut s = lk(&self.st);
        let ms = s.stage_t.elapsed().as_secs_f64() * 1e3;
        let prev = s.stage;
        if prev != "start" || ms > 0.5 {
            s.done.push((prev, ms));
        }
        s.stage = stage;
        s.stage_t = Instant::now();
        s.in_pool = in_pool;
    }
    pub fn backend(&self, b: &str) {
        lk(&self.st).backend = b.to_string();
    }
    /// The device this job holds (its run lock): marked lost if the job is abandoned.
    pub fn device(&self, c: &Arc<super::gpu::Ctx>) {
        lk(&self.st).dev = Some(Arc::downgrade(c));
    }
    pub fn on_abandon(&self, f: Box<dyn FnOnce(String) + Send>) {
        *lk(&self.on_abandon) = Some(f);
    }
    pub fn abandoned(&self) -> bool {
        self.abandoned.load(Ordering::Relaxed)
    }
    pub fn elapsed_s(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }
    fn describe(&self) -> String {
        let s = lk(&self.st);
        let mut parts: Vec<String> = s.done.iter().map(|(k, ms)| format!("{k} {ms:.0} ms")).collect();
        parts.push(format!("{} {:.0} ms", s.stage, s.stage_t.elapsed().as_secs_f64() * 1e3));
        format!("{} {} [{}]{}: {}", self.what, self.label, if s.backend.is_empty() { "?" } else { &s.backend }, if s.in_pool { " (on the tracer pool)" } else { "" }, parts.join(", "))
    }
    /// The job ended without a log line (a frequent job: the convolution's frames).
    pub fn forget(self: &Arc<Self>) {
        lk(tracks()).retain(|t| t.id != self.id);
    }
    /// The job ended (`err`: why it failed): logged with its stage times, untracked.
    pub fn end(self: &Arc<Self>, err: Option<&str>) {
        self.stage("end", false);
        lk(tracks()).retain(|t| t.id != self.id);
        let late = if self.abandoned() { " — after the watchdog abandoned it" } else { "" };
        let d = self.describe();
        match err {
            Some(e) => event("error", &format!("{d} — {e}{late}"), true),
            None => event("job", &format!("{d} — {:.0} ms{late}", self.elapsed_s() * 1e3), false),
        }
    }
}

/// The watchdog thread (once per process).
fn watchdog() {
    static ON: OnceLock<()> = OnceLock::new();
    ON.get_or_init(|| {
        let _ = std::thread::Builder::new().name("rf-watchdog".into()).spawn(|| loop {
            std::thread::sleep(std::time::Duration::from_millis(250));
            let over: Vec<Arc<Track>> = lk(tracks()).iter().filter(|t| t.limit_s > 0.0 && !t.abandoned() && t.elapsed_s() > t.limit_s).cloned().collect();
            for t in over {
                abandon(&t);
            }
            flush(false);
        });
    });
}

/// Abandon a job (the watchdog; tests): log it, recover, tell its module.
pub fn abandon(t: &Arc<Track>) {
    if t.abandoned.swap(true, Ordering::Relaxed) {
        return;
    }
    ABANDONED.fetch_add(1, Ordering::Relaxed);
    let d = t.describe();
    let (dev, in_pool) = {
        let s = lk(&t.st);
        (s.dev.as_ref().and_then(|w| w.upgrade()), s.in_pool)
    };
    let mut acts = Vec::new();
    if let Some(c) = dev {
        // (a new device for the next job: this one's run lock is held by the stuck job)
        c.mark_lost(&format!("watchdog: a {} job held it for {:.0} s", t.what, t.elapsed_s()));
        acts.push("its GPU device is dropped (a new one is made)");
    }
    if in_pool && super::worker::renew_pool() {
        acts.push("the tracer pool is renewed");
    }
    super::budget::gov().reset_debt();
    acts.push("the budget's debt is cleared");
    let msg = format!("{} job abandoned after {:.0} s (limit {:.0} s) at its stage {}", t.what, t.elapsed_s(), t.limit_s, lk(&t.st).stage);
    event("watchdog", &format!("{d} — abandoned (limit {:.0} s): {}", t.limit_s, acts.join("; ")), true);
    if let Some(f) = lk(&t.on_abandon).take() {
        f(msg);
    }
}

/// A caught panic's message.
pub fn panic_msg(p: &(dyn std::any::Any + Send)) -> String {
    if let Some(s) = p.downcast_ref::<&str>() {
        s.to_string()
    } else if let Some(s) = p.downcast_ref::<String>() {
        s.clone()
    } else {
        "(no message)".into()
    }
}
