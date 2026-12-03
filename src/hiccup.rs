//! Hiccup recorder: an always-on, lock-free ring of timestamped records
//! (the last ~30 s) from every thread that can make the sound drop out or
//! the picture lag — the UI/present thread, the patch thread, the receiver,
//! the audio device callback, the ffmpeg audio input — plus a 4 Hz system
//! sampler (process CPU, the audio callback thread's CPU, and on Windows
//! the GPU use of this process vs every other process).
//!
//! On every audio under-run (rate-limited: one per `AUTO_GAP_S`) a
//! low-priority thread waits `AFTER_S`, then writes
//! `hiccup_log_<date>_<time>.txt` in the `logs` folder beside the program with the `BEFORE_S`
//! before and `AFTER_S` after the event: a header (machine, threads,
//! priorities, monitor, GPU adapter, audio device), a summary that says
//! which stage stalled first and for how long, and a CSV block of every
//! record. The Status tab has a manual dump button and live worst-case
//! numbers (`live`).
//!
//! Cost: a record is one `fetch_add` and eight relaxed atomic stores into a
//! preallocated slot (no lock, no allocation — also from the audio
//! callback). Nothing here changes pacing, audio or decoding: it only
//! reads clocks and counters. Recording is on when `ON` is set (the app
//! sets it at start-up; tests leave it off unless they use their own
//! `Recorder`).
//!
//! One clock for every thread: microseconds since the recorder's first use
//! (`now_us`, monotonic `Instant`).

use std::fmt::Write as _;
use std::sync::atomic::{fence, AtomicBool, AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

/// Slots in the ring: ~30 s at ~1000 records/s (a 144 Hz monitor, 10 ms
/// audio callbacks, 60 Hz receiver / patch / push / input records).
pub const SLOTS: usize = 1 << 15;
/// Seconds of history before / after an under-run written to a dump.
pub const BEFORE_S: f64 = 10.0;
pub const AFTER_S: f64 = 2.0;
/// Minimum seconds between two automatic dumps.
pub const AUTO_GAP_S: f64 = 30.0;

/// Record kinds; the meaning of fields a..e per kind is in `LEGEND`.
pub mod kind {
    pub const UI: u64 = 1;
    pub const GPU: u64 = 2;
    pub const RX: u64 = 3;
    pub const FREERUN: u64 = 4;
    pub const PATCH: u64 = 5;
    pub const APUSH: u64 = 6;
    pub const ACB: u64 = 7;
    pub const UNDERRUN: u64 = 8;
    pub const OVERFLOW: u64 = 9;
    pub const RESUME: u64 = 10;
    pub const AIN: u64 = 11;
    pub const SYS: u64 = 12;
    pub const ATHREAD: u64 = 13;
    pub const MARK: u64 = 14;
    pub const TUBE: u64 = 15;
    pub const TUBE_COST: u64 = 16;
    /// (v0.8.123) The patch's CRTX camera source, a frame of the patch.
    pub const VCAM: u64 = 17;
    /// (v0.8.123) The CRTX tube camera, a tube frame.
    pub const TUBE_CAM: u64 = 18;
    /// (v0.8.123) CRTX's GPU governor (on a change and once a second).
    pub const CRTX_GOV: u64 = 19;
    /// (v0.8.125) A CRTX frame's GPU work by part.
    pub const TUBE_GPU: u64 = 20;
}

/// Names and field meanings (all times in µs; fill = audio buffered ahead
/// of the device, µs of 48 kHz audio).
pub const LEGEND: &[(u64, &str, &str)] = &[
    (kind::UI, "ui", "a=time in the app's update (egui ui) · b=time outside it since the last update (eframe paint + surface acquire + submit + present, incl. vsync wait) · c=update-start interval · d=UI thread CPU during the update · e=main display queue depth + 256 × deepest TV-window queue"),
    (kind::GPU, "gpu", "a=UI GPU queue latency: registration of queue.on_submitted_work_done at an update's start → callback (all of this app's GPU work submitted so far done; delivered at the next wgpu poll, so ≥ one update) · b=refresh period measured by the presenter"),
    (kind::RX, "rx", "a=receiver blocked waiting for the patch thread (recv) · b=decode wall time · c=blocked on display back-pressure (queue full) · d=receiver thread CPU during decode (rayon workers' CPU not included) · e=display queue depth after the push + 256 × fields pushed"),
    (kind::FREERUN, "freerun", "a=1 engaged (the window — or the CRTX tube — took nothing for 250 ms, or for as long as the speakers' buffered sound lasted less 60 ms: pacing by the clock) / 0 released"),
    (kind::PATCH, "patch", "a=patch run wall time · b=patch thread CPU during it · c=blocked sending to the receiver (receiver busy / back-pressured) · d=the Sources' time waiting for video pictures (ffmpeg / clip) in this run"),
    (kind::APUSH, "apush", "a=frames pushed · b=fill after the push · c=lock + push time · d=buffer target"),
    (kind::ACB, "acb", "a=frames requested by the device · b=fill before render · c=callback duration (lock wait + render) · d=drift ratio adj in ppm + 1e6 · e=state (e mod 16: 0 buffering, 1 playing, 2 draining, 3 skipping) + 16 × device rate in Hz"),
    (kind::UNDERRUN, "UNDERRUN", "a=fill · b=new buffer target (the device drained the ring: fade-out done, re-buffering)"),
    (kind::OVERFLOW, "overflow", "a=fill · b=target · c=1 hard cap (callback not running) / 2 excess skipped"),
    (kind::RESUME, "resume", "a=fill · b=target (re-buffered: playing again)"),
    (kind::AIN, "ain", "a=ffmpeg audio chunks waiting in the input channel (2048 frames each) · b=time waited for a chunk · c=frames padded with silence (input starved)"),
    (kind::SYS, "sys", "a=process CPU, ‰ of the whole machine · b=GPU 3D+compute use of OTHER processes ‰ (Windows PDH, max engine) · c=GPU use of this process ‰ · d=dedicated VRAM of other processes MB · e=dedicated VRAM of this process MB"),
    (kind::ATHREAD, "athread", "a=audio callback thread CPU in the last sample period · b=wall time of the period (Windows only)"),
    (kind::MARK, "mark", "a=1 manual dump request"),
    (kind::TUBE, "tube", "CRTX tube frame: a=real time since the last frame · b=stream drawn, as real time · c=stream skipped (more than 2 fields owed) · d=frame slots owed · e=drive queue depth + 256 × ran out of drive"),
    (kind::TUBE_COST, "tubecost", "CRTX tube frame's cost: a=advance (the beam's CPU part) · b=the last frame's GPU work · c=beam entries · d=time waiting for the last frame's GPU work · e=the frame slots' real time (its budget)"),
    (kind::VCAM, "vcam", "the patch's CRTX camera, a frame of the patch: a=the camera frame sent (tubes: its number; lens picture: the newest picture's) · b=the newest whole camera frame waiting (lens picture: the older picture's number) · c=0 the next frame, 1 THE LAST AGAIN (none new: a repeated frame), 2 the newest (start), 3 + k: k frames dropped · d=the sent frame's age (since its last field came back from the GPU) · e=the camera's fields (pictures) waiting"),
    (kind::TUBE_CAM, "tubecam", "CRTX tube camera, a tube frame: a=camera time scanned this frame · b=fields the beams finished this frame · c=fields come back from the GPU (handed to the source) · d=optics rays a cell · e=its GPU time (optics + target) last frame"),
    (kind::TUBE_GPU, "tubegpu", "a CRTX frame's GPU work (its last measured): a=the tube camera's optics · b=its target (the beams reading the layers) · c=its reads and debug view · d=the frame's whole GPU work (the renderer's and the camera's) · e=tube frames per field × 2 + 1 while the governor holds the coarsest cut after a late frame"),
    (kind::CRTX_GOV, "crtxgov", "CRTX's GPU governor, on a change and once a second: a=the GPU work per submission it asks for (the frame cut finer while another process shares the GPU) · b=1 another process shares the GPU · c=mean time between two submissions · d=GPU work a frame, mean over about a second · e=the most in the last second"),
];

pub fn kind_name(k: u64) -> &'static str {
    LEGEND.iter().find(|l| l.0 == k).map_or("?", |l| l.1)
}

/// Recording switch (the app turns it on at start-up).
pub static ON: AtomicBool = AtomicBool::new(false);

static T0: OnceLock<Instant> = OnceLock::new();

/// Microseconds on the recorder's clock.
pub fn now_us() -> u64 {
    T0.get_or_init(Instant::now).elapsed().as_micros() as u64
}

/// An `Instant` on the recorder's clock.
pub fn at_us(t: Instant) -> u64 {
    t.saturating_duration_since(*T0.get_or_init(Instant::now)).as_micros() as u64
}

/// Duration in whole µs.
pub fn dur_us(d: Duration) -> u64 {
    d.as_micros() as u64
}

/// One slot: a sequence number (0 = empty, u64::MAX = being written) and
/// the record: time, kind, a..e.
struct Slot {
    seq: AtomicU64,
    w: [AtomicU64; 7],
}

/// A record read back.
#[derive(Clone, Copy, Debug, Default)]
pub struct Rec {
    pub t: u64,
    pub kind: u64,
    pub v: [u64; 5],
}

/// The ring (multi-producer, lock-free; readers use a seqlock check and
/// skip a slot being overwritten).
pub struct Recorder {
    head: AtomicU64,
    slots: Box<[Slot]>,
    /// Under-runs recorded, and the time of the last one.
    pub underruns: AtomicU64,
    pub last_underrun: AtomicU64,
}

impl Recorder {
    pub fn new(n: usize) -> Self {
        let slots = (0..n.max(16)).map(|_| Slot { seq: AtomicU64::new(0), w: Default::default() }).collect();
        Recorder { head: AtomicU64::new(0), slots, underruns: AtomicU64::new(0), last_underrun: AtomicU64::new(0) }
    }

    /// Append a record at time `t` (µs, `now_us` clock).
    pub fn rec_at(&self, t: u64, k: u64, v: [u64; 5]) {
        let i = self.head.fetch_add(1, Ordering::Relaxed);
        let s = &self.slots[(i % self.slots.len() as u64) as usize];
        s.seq.store(u64::MAX, Ordering::Relaxed);
        fence(Ordering::Release);
        s.w[0].store(t, Ordering::Relaxed);
        s.w[1].store(k, Ordering::Relaxed);
        for (w, x) in s.w[2..].iter().zip(v) {
            w.store(x, Ordering::Relaxed);
        }
        s.seq.store(i + 1, Ordering::Release);
        if k == kind::UNDERRUN {
            self.last_underrun.store(t.max(1), Ordering::Relaxed);
            self.underruns.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub fn rec(&self, k: u64, v: [u64; 5]) {
        self.rec_at(now_us(), k, v);
    }

    /// Records with `from <= t <= to`, oldest first.
    pub fn snapshot(&self, from: u64, to: u64) -> Vec<Rec> {
        let head = self.head.load(Ordering::Acquire);
        let n = self.slots.len() as u64;
        let mut out = Vec::new();
        // newest first; records are written in about time order (a few are
        // stamped with their frame's start, up to a frame or a stall
        // earlier): stop 2 s past `from`
        for i in (head.saturating_sub(n)..head).rev() {
            let s = &self.slots[(i % n) as usize];
            let a = s.seq.load(Ordering::Acquire);
            if a != i + 1 {
                continue; // overwritten or being written
            }
            let mut w = [0u64; 7];
            for (x, y) in w.iter_mut().zip(&s.w) {
                *x = y.load(Ordering::Relaxed);
            }
            fence(Ordering::Acquire);
            if s.seq.load(Ordering::Relaxed) != a {
                continue;
            }
            if w[0] >= from && w[0] <= to {
                out.push(Rec { t: w[0], kind: w[1], v: [w[2], w[3], w[4], w[5], w[6]] });
            } else if w[0].saturating_add(2_000_000) < from {
                break;
            }
        }
        out.sort_by_key(|r| r.t);
        out
    }
}

/// The app's recorder.
pub fn global() -> &'static Recorder {
    static G: OnceLock<Recorder> = OnceLock::new();
    G.get_or_init(|| Recorder::new(SLOTS))
}

/// Record into the app's recorder when recording is on.
#[inline]
pub fn rec(k: u64, v: [u64; 5]) {
    if ON.load(Ordering::Relaxed) {
        global().rec(k, v);
    }
}

#[inline]
pub fn rec_at(t: u64, k: u64, v: [u64; 5]) {
    if ON.load(Ordering::Relaxed) {
        global().rec_at(t, k, v);
    }
}

pub fn on() -> bool {
    ON.load(Ordering::Relaxed)
}

// ---------------------------------------------------------------------------
// Header information (set once by the parts that know it)
// ---------------------------------------------------------------------------

static INFO: Mutex<Vec<(String, String)>> = Mutex::new(Vec::new());

/// (v0.8.125) Patch runs longer than this (ms) keep their modules' times for the dump.
pub const LONG_RUN_MS: f32 = 100.0;
/// The long runs kept (the newest).
const LONG_RUNS: usize = 16;
/// (v0.8.125) Long patch runs: when (µs, the recorder's clock), how long (ms), the modules'
/// times (ms). The owner's 320 ms first PAL frame after a standard switch (2026-11-12 08:09)
/// could not be traced to a module: the dump now names them.
static LONG: Mutex<std::collections::VecDeque<(u64, f32, Vec<(String, f32)>)>> = Mutex::new(std::collections::VecDeque::new());

/// (v0.8.125) Keep a long patch run's modules' times (`LONG_RUN_MS`).
pub fn note_long_run(t_us: u64, run_ms: f32, times: &[(String, f32)]) {
    if run_ms < LONG_RUN_MS {
        return;
    }
    let mut l = LONG.lock().unwrap_or_else(|e| e.into_inner());
    if l.len() >= LONG_RUNS {
        l.pop_front();
    }
    l.push_back((t_us, run_ms, times.to_vec()));
}

/// The long patch runs between `from` and `to` (µs), each as one line: its time against the
/// event, its length, the modules by time (the longest 8) and what no module accounts for.
pub fn long_runs(from: u64, to: u64, te: u64) -> Vec<String> {
    let l = LONG.lock().unwrap_or_else(|e| e.into_inner());
    l.iter()
        .filter(|r| r.0 >= from && r.0 <= to)
        .map(|(t, ms, times)| {
            let mut v = times.clone();
            v.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
            let sum: f32 = v.iter().map(|x| x.1).sum();
            let top: Vec<String> = v.iter().take(8).map(|(n, m)| format!("{n} {m:.1}")).collect();
            format!("t={:+.1} ms: {ms:.0} ms — {}; not in a module {:.0} ms", (*t as f64 - te as f64) / 1e3, top.join(", "), (ms - sum).max(0.0))
        })
        .collect()
}

/// Set a header line (`key: value`), replacing an earlier one.
pub fn set_info(key: &str, value: String) {
    let mut i = INFO.lock().unwrap_or_else(|e| e.into_inner());
    match i.iter_mut().find(|x| x.0 == key) {
        Some(x) => x.1 = value,
        None => i.push((key.to_string(), value)),
    }
}

// ---------------------------------------------------------------------------
// Thread CPU time
// ---------------------------------------------------------------------------

/// CPU time of the calling thread (µs), or None where unavailable.
/// Linux: CLOCK_THREAD_CPUTIME_ID. Windows: QueryThreadCycleTime scaled by
/// the cycle rate calibrated by the sampler thread (None until then).
pub fn thread_cpu_us() -> Option<u64> {
    #[cfg(target_os = "linux")]
    {
        #[repr(C)]
        struct Ts {
            s: i64,
            ns: i64,
        }
        extern "C" {
            fn clock_gettime(id: i32, ts: *mut Ts) -> i32;
        }
        let mut ts = Ts { s: 0, ns: 0 };
        // SAFETY: plain libc call writing into `ts`; 3 = CLOCK_THREAD_CPUTIME_ID
        if unsafe { clock_gettime(3, &mut ts) } == 0 {
            return Some(ts.s as u64 * 1_000_000 + ts.ns as u64 / 1000);
        }
        None
    }
    #[cfg(windows)]
    {
        let k = f64::from_bits(win::CYC_PER_US.load(Ordering::Relaxed));
        if k <= 0.0 {
            return None;
        }
        win::thread_cycles(None).map(|c| (c as f64 / k) as u64)
    }
    #[cfg(not(any(target_os = "linux", windows)))]
    None
}

/// CPU time between two `thread_cpu_us` readings (0 when unknown).
pub fn cpu_delta(a: Option<u64>, b: Option<u64>) -> u64 {
    match (a, b) {
        (Some(a), Some(b)) => b.saturating_sub(a),
        _ => 0,
    }
}

/// Header line with the calling thread's scheduling priority (Windows:
/// `GetThreadPriority`, and the process's priority class; elsewhere the
/// thread is only named). Called once at a thread's start.
pub fn note_thread(name: &str) {
    #[cfg(windows)]
    // SAFETY: pseudo-handles of this thread / process
    let p = unsafe {
        use windows_sys::Win32::System::Threading::{GetCurrentProcess, GetCurrentThread, GetPriorityClass, GetThreadPriority};
        format!("thread priority {} (process priority class 0x{:x})", GetThreadPriority(GetCurrentThread()), GetPriorityClass(GetCurrentProcess()))
    };
    #[cfg(not(windows))]
    let p = "running (priority not read on this OS)".to_string();
    set_info(&format!("thread {name}"), p);
}

/// The audio device callback's thread id (Windows), registered by the
/// callback on its first run (one atomic store) for the sampler.
pub static AUDIO_TID: AtomicU64 = AtomicU64::new(0);

/// Called from the audio callback: register its thread once.
#[inline]
pub fn audio_thread_seen() {
    #[cfg(windows)]
    if AUDIO_TID.load(Ordering::Relaxed) == 0 {
        // SAFETY: no arguments, returns the calling thread's id
        let id = unsafe { windows_sys::Win32::System::Threading::GetCurrentThreadId() } as u64;
        AUDIO_TID.store(id, Ordering::Relaxed);
    }
}

#[cfg(windows)]
mod win {
    use std::sync::atomic::AtomicU64;
    use windows_sys::Win32::Foundation::{CloseHandle, FILETIME, HANDLE};
    use windows_sys::Win32::System::Threading::{GetCurrentProcess, GetCurrentThread, GetProcessTimes, OpenThread, THREAD_QUERY_LIMITED_INFORMATION};
    use windows_sys::Win32::System::WindowsProgramming::QueryThreadCycleTime;

    /// Thread cycles per µs (f64 bits; 0 = not calibrated yet).
    pub static CYC_PER_US: AtomicU64 = AtomicU64::new(0);

    /// Cycles of the calling thread (None) or of thread `tid`.
    pub fn thread_cycles(tid: Option<u32>) -> Option<u64> {
        let mut c = 0u64;
        // SAFETY: valid handles; the opened one is closed
        unsafe {
            match tid {
                None => (QueryThreadCycleTime(GetCurrentThread(), &mut c) != 0).then_some(c),
                Some(id) => {
                    let h: HANDLE = OpenThread(THREAD_QUERY_LIMITED_INFORMATION, 0, id);
                    if h.is_null() {
                        return None;
                    }
                    let ok = QueryThreadCycleTime(h, &mut c) != 0;
                    CloseHandle(h);
                    ok.then_some(c)
                }
            }
        }
    }

    /// Scheduling priority of thread `tid`.
    pub fn thread_priority(tid: u32) -> Option<i32> {
        // SAFETY: the opened handle is closed
        unsafe {
            let h: HANDLE = OpenThread(THREAD_QUERY_LIMITED_INFORMATION, 0, tid);
            if h.is_null() {
                return None;
            }
            let p = windows_sys::Win32::System::Threading::GetThreadPriority(h);
            CloseHandle(h);
            Some(p)
        }
    }

    /// Calibrate cycles/µs: spin 10 ms three times, keep the highest rate
    /// (a preempted trial reads low).
    pub fn calibrate() {
        let mut best = 0.0f64;
        for _ in 0..3 {
            let (t, c0) = (std::time::Instant::now(), thread_cycles(None).unwrap_or(0));
            while t.elapsed() < std::time::Duration::from_millis(10) {
                std::hint::spin_loop();
            }
            let c1 = thread_cycles(None).unwrap_or(0);
            best = best.max((c1 - c0) as f64 / t.elapsed().as_secs_f64() / 1e6);
        }
        CYC_PER_US.store(best.to_bits(), std::sync::atomic::Ordering::Relaxed);
    }

    fn ft(f: FILETIME) -> u64 {
        ((f.dwHighDateTime as u64) << 32) | f.dwLowDateTime as u64
    }

    /// Process kernel + user CPU time (µs).
    pub fn process_cpu_us() -> Option<u64> {
        let z = FILETIME { dwLowDateTime: 0, dwHighDateTime: 0 };
        let (mut a, mut b, mut k, mut u) = (z, z, z, z);
        // SAFETY: pseudo-handle of this process, out-pointers to locals
        let ok = unsafe { GetProcessTimes(GetCurrentProcess(), &mut a, &mut b, &mut k, &mut u) } != 0;
        ok.then(|| (ft(k) + ft(u)) / 10)
    }
}

/// Process CPU time (µs) where available.
fn process_cpu_us() -> Option<u64> {
    #[cfg(windows)]
    return win::process_cpu_us();
    #[cfg(target_os = "linux")]
    {
        // utime + stime, fields 14 and 15 of /proc/self/stat, in 1/100 s
        let s = std::fs::read_to_string("/proc/self/stat").ok()?;
        let rest = &s[s.rfind(')')? + 2..];
        let f: Vec<&str> = rest.split(' ').collect();
        let t = f.get(11)?.parse::<u64>().ok()? + f.get(12)?.parse::<u64>().ok()?;
        Some(t * 10_000)
    }
    #[cfg(not(any(target_os = "linux", windows)))]
    None
}

// ---------------------------------------------------------------------------
// GPU use per process (Windows PDH)
// ---------------------------------------------------------------------------

#[cfg(windows)]
mod gpu {
    //! "\GPU Engine(*)\Utilization Percentage" (instances
    //! `pid_<pid>_luid_…_engtype_<type>`) and "\GPU Process Memory(*)\
    //! Dedicated Usage" (instances `pid_<pid>_luid_…`), summed per process
    //! and split into this process vs all others. The 3D and Compute
    //! engines count; per process the busiest engine is taken (engines run
    //! in parallel).
    use windows_sys::Win32::System::Performance::*;

    pub struct Pdh {
        q: PDH_HQUERY,
        eng: PDH_HCOUNTER,
        mem: PDH_HCOUNTER,
        buf: Vec<u8>,
    }

    fn wide(s: &str) -> Vec<u16> {
        s.encode_utf16().chain(Some(0)).collect()
    }

    impl Pdh {
        pub fn open() -> Option<Self> {
            // SAFETY: PDH calls with valid out-pointers; strings NUL-terminated
            unsafe {
                let mut q: PDH_HQUERY = std::ptr::null_mut();
                if PdhOpenQueryW(std::ptr::null(), 0, &mut q) != 0 {
                    return None;
                }
                let (mut eng, mut mem): (PDH_HCOUNTER, PDH_HCOUNTER) = (std::ptr::null_mut(), std::ptr::null_mut());
                if PdhAddEnglishCounterW(q, wide("\\GPU Engine(*)\\Utilization Percentage").as_ptr(), 0, &mut eng) != 0 {
                    PdhCloseQuery(q);
                    return None;
                }
                PdhAddEnglishCounterW(q, wide("\\GPU Process Memory(*)\\Dedicated Usage").as_ptr(), 0, &mut mem);
                PdhCollectQueryData(q);
                Some(Pdh { q, eng, mem, buf: Vec::new() })
            }
        }

        /// Per-process values of a counter: (pid, engine type, value).
        fn read(&mut self, c: PDH_HCOUNTER) -> Vec<(u32, String, f64)> {
            let mut out = Vec::new();
            if c.is_null() {
                return out;
            }
            // SAFETY: the buffer is sized by the first call; items point into it
            unsafe {
                let (mut size, mut count) = (0u32, 0u32);
                PdhGetFormattedCounterArrayW(c, PDH_FMT_DOUBLE, &mut size, &mut count, std::ptr::null_mut());
                if size == 0 {
                    return out;
                }
                self.buf.resize(size as usize + 16, 0);
                let items = self.buf.as_mut_ptr() as *mut PDH_FMT_COUNTERVALUE_ITEM_W;
                if PdhGetFormattedCounterArrayW(c, PDH_FMT_DOUBLE, &mut size, &mut count, items) != 0 {
                    return out;
                }
                for i in 0..count as usize {
                    let it = &*items.add(i);
                    let mut n = 0;
                    while *it.szName.add(n) != 0 {
                        n += 1;
                    }
                    let name = String::from_utf16_lossy(std::slice::from_raw_parts(it.szName, n));
                    let pid = name.strip_prefix("pid_").and_then(|r| r.split('_').next()).and_then(|p| p.parse().ok()).unwrap_or(0);
                    let ty = name.rsplit("engtype_").next().unwrap_or("").to_string();
                    out.push((pid, ty, it.FmtValue.Anonymous.doubleValue));
                }
            }
            out
        }

        /// (others' GPU %, ours %, others' VRAM MB, ours MB)
        pub fn sample(&mut self) -> (f64, f64, f64, f64) {
            // SAFETY: open query
            unsafe { PdhCollectQueryData(self.q) };
            let me = std::process::id();
            let mut per: std::collections::HashMap<u32, f64> = Default::default();
            let eng = self.eng;
            for (pid, ty, v) in self.read(eng) {
                if ty.starts_with("3D") || ty.starts_with("Compute") {
                    let e = per.entry(pid).or_insert(0.0);
                    *e = e.max(v);
                }
            }
            let ours = per.get(&me).copied().unwrap_or(0.0);
            let others: f64 = per.iter().filter(|x| *x.0 != me).map(|x| *x.1).sum::<f64>().min(100.0);
            let (mut mo, mut mm) = (0.0, 0.0);
            let mem = self.mem;
            for (pid, _, v) in self.read(mem) {
                if pid == me {
                    mm += v;
                } else {
                    mo += v;
                }
            }
            (others, ours, mo / 1048576.0, mm / 1048576.0)
        }
    }

    impl Drop for Pdh {
        fn drop(&mut self) {
            // SAFETY: open query
            unsafe { PdhCloseQuery(self.q) };
        }
    }
}

// ---------------------------------------------------------------------------
// Sampler / dump thread
// ---------------------------------------------------------------------------

/// Manual dump request (Status tab) and the last dump's result.
pub static DUMP_REQ: AtomicBool = AtomicBool::new(false);
pub static LAST_MSG: Mutex<Option<String>> = Mutex::new(None);

/// Start recording and the low-priority sampler / dump thread (once).
pub fn start() {
    static STARTED: AtomicBool = AtomicBool::new(false);
    if STARTED.swap(true, Ordering::Relaxed) {
        return;
    }
    let _ = now_us();
    global();
    ON.store(true, Ordering::Relaxed);
    set_info("hardware threads", std::thread::available_parallelism().map_or("?".into(), |n| n.get().to_string()));
    let _ = std::thread::Builder::new().name("ntsc-hiccup".into()).spawn(sampler);
}

/// (v0.8.136) The folder of every log the program writes — the hiccup dumps, the frame log,
/// the performance logs, the RF log, the crash logs: `logs` beside the program (owner: "The
/// log files should all go into a log folder and not the main hierarchy where the binaries
/// are"), made when first needed; the program's own folder if it cannot be made.
pub fn log_dir() -> std::path::PathBuf {
    let exe_dir = std::env::current_exe().ok().and_then(|p| p.parent().map(|d| d.to_path_buf())).unwrap_or_else(|| std::path::PathBuf::from("."));
    let dir = exe_dir.join("logs");
    if std::fs::create_dir_all(&dir).is_ok() { dir } else { exe_dir }
}

fn sampler() {
    #[cfg(windows)]
    // SAFETY: lowers this thread's own priority
    unsafe {
        use windows_sys::Win32::System::Threading::{GetCurrentThread, SetThreadPriority, THREAD_PRIORITY_BELOW_NORMAL};
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
        win::calibrate();
    }
    #[cfg(windows)]
    let mut pdh = gpu::Pdh::open();
    #[cfg(windows)]
    set_info("GPU per-process counters (PDH)", if pdh.is_some() { "available".into() } else { "unavailable".into() });
    let ncpu = std::thread::available_parallelism().map_or(1, |n| n.get()) as f64;
    let g = global();
    let mut last = (now_us(), process_cpu_us());
    #[allow(unused_mut, unused_variables)]
    let mut acb_last: Option<(u64, u64)> = None;
    let mut handled_underruns = g.underruns.load(Ordering::Relaxed);
    let mut pending: Option<u64> = None;
    let mut last_auto: Option<u64> = None;
    loop {
        std::thread::sleep(Duration::from_millis(250));
        let t = now_us();
        let p = process_cpu_us();
        let cpu = match (last.1, p) {
            (Some(a), Some(b)) => (b.saturating_sub(a) as f64 / (t - last.0).max(1) as f64 / ncpu * 1000.0) as u64,
            _ => 0,
        };
        last = (t, p);
        #[allow(unused_mut)]
        let mut v = [cpu, 0, 0, 0, 0];
        #[cfg(windows)]
        if let Some(q) = pdh.as_mut() {
            let (o, m, mo, mm) = q.sample();
            v = [cpu, (o * 10.0) as u64, (m * 10.0) as u64, mo as u64, mm as u64];
        }
        rec_at(t, kind::SYS, v);
        // the audio callback thread's CPU (it records nothing but atomics)
        #[cfg(windows)]
        {
            let tid = AUDIO_TID.load(Ordering::Relaxed) as u32;
            let k = f64::from_bits(win::CYC_PER_US.load(Ordering::Relaxed));
            if tid != 0 && acb_last.is_none() {
                set_info("thread audio callback", win::thread_priority(tid).map_or("priority unreadable".into(), |p| format!("thread priority {p}")));
            }
            if let (true, Some(c)) = (tid != 0 && k > 0.0, win::thread_cycles(Some(tid))) {
                if let Some((t0, c0)) = acb_last {
                    rec_at(t, kind::ATHREAD, [((c.saturating_sub(c0)) as f64 / k) as u64, t - t0, 0, 0, 0]);
                }
                acb_last = Some((t, c));
            }
        }
        // automatic dump AFTER_S after an under-run (rate-limited)
        let u = g.underruns.load(Ordering::Relaxed);
        if u != handled_underruns {
            handled_underruns = u;
            let te = g.last_underrun.load(Ordering::Relaxed);
            if pending.is_none() && last_auto.is_none_or(|l| te.saturating_sub(l) as f64 >= AUTO_GAP_S * 1e6) {
                pending = Some(te);
            }
        }
        if let Some(te) = pending {
            if t >= te + (AFTER_S * 1e6) as u64 {
                pending = None;
                last_auto = Some(te);
                let msg = match write_dump(g, &log_dir(), te, "audio under-run") {
                    Ok(p) => format!("hiccup log written: {p}"),
                    Err(e) => format!("hiccup log: could not write: {e}"),
                };
                *LAST_MSG.lock().unwrap_or_else(|e| e.into_inner()) = Some(msg);
            }
        }
        if DUMP_REQ.swap(false, Ordering::Relaxed) {
            g.rec_at(t, kind::MARK, [1, 0, 0, 0, 0]);
            let msg = match write_dump(g, &log_dir(), t, "manual request") {
                Ok(p) => format!("hiccup log written: {p}"),
                Err(e) => format!("hiccup log: could not write: {e}"),
            };
            *LAST_MSG.lock().unwrap_or_else(|e| e.into_inner()) = Some(msg);
        }
    }
}

// ---------------------------------------------------------------------------
// Analysis
// ---------------------------------------------------------------------------

/// Live worst cases over the last `secs` (Status tab).
#[derive(Clone, Copy, Debug, Default)]
pub struct Live {
    pub audio_min_ms: Option<f64>,
    pub underruns: u64,
    pub worst_present_ms: f64,
    pub missed_vsyncs: u64,
    pub worst_gpu_ms: f64,
    pub worst_backpressure_ms: f64,
    /// Worst wall − CPU of a work section (patch run, decode, UI update).
    pub worst_preempt_ms: f64,
    pub worst_acb_gap_ms: f64,
    pub others_gpu_pct: f64,
}

pub fn live(r: &Recorder, secs: f64) -> Live {
    let t = now_us();
    let recs = r.snapshot(t.saturating_sub((secs * 1e6) as u64), t);
    let mut l = live_over(&recs);
    l.underruns = r.underruns.load(Ordering::Relaxed);
    l
}

/// One paragraph for the performance log: the worst cases over the last
/// `secs` (and the hint to dump a hiccup log for the detail).
pub fn summary_line(r: &Recorder, secs: f64) -> String {
    let l = live(r, secs);
    format!(
        "Hiccup recorder (last {secs:.0} s): audio buffer min {} · under-runs {} (since start) · worst present interval {:.1} ms ({} missed vsyncs) · worst UI GPU queue latency {:.1} ms · worst display back-pressure wait {:.1} ms · worst preemption (wall − CPU) {:.1} ms · worst audio callback gap {:.1} ms · other processes' GPU up to {:.0} %. (Status tab → Dump hiccup log for the per-frame detail.)",
        l.audio_min_ms.map_or("—".into(), |m| format!("{m:.0} ms")),
        l.underruns,
        l.worst_present_ms,
        l.missed_vsyncs,
        l.worst_gpu_ms,
        l.worst_backpressure_ms,
        l.worst_preempt_ms,
        l.worst_acb_gap_ms,
        l.others_gpu_pct
    )
}

/// The refresh period (µs) the presenter measured (latest GPU record), or
/// the median UI interval.
fn refresh_us(recs: &[Rec]) -> u64 {
    if let Some(g) = recs.iter().rev().find(|r| r.kind == kind::GPU && r.v[1] > 0) {
        return g.v[1];
    }
    let mut iv: Vec<u64> = recs.iter().filter(|r| r.kind == kind::UI).map(|r| r.v[2]).filter(|&v| v > 0).collect();
    iv.sort_unstable();
    iv.get(iv.len() / 2).copied().unwrap_or(0)
}

/// A stall found around the event: what, when it started, how long.
#[derive(Clone, Debug)]
pub struct Stall {
    pub what: &'static str,
    pub start: u64,
    pub len: u64,
    pub note: String,
}

/// The stalls in the `look` µs before `te` (and up to `te`), each stage's
/// worst, sorted by start time; and the longest gap between audio pushes.
pub fn stalls(recs: &[Rec], te: u64, look: u64) -> (Vec<Stall>, Option<(u64, u64)>) {
    let from = te.saturating_sub(look);
    let inw = |t: u64, len: u64| t + len >= from && t <= te;
    let refresh = refresh_us(recs).max(1);
    // the device's usual callback period (median interval): a gap counts
    // beyond it
    let acb_period = {
        let t: Vec<u64> = recs.iter().filter(|r| r.kind == kind::ACB).map(|r| r.t).collect();
        let mut iv: Vec<u64> = t.windows(2).map(|w| w[1] - w[0]).collect();
        iv.sort_unstable();
        iv.get(iv.len() / 2).copied().unwrap_or(0)
    };
    let mut best: std::collections::BTreeMap<&'static str, Stall> = Default::default();
    let mut put = |what: &'static str, start: u64, len: u64, note: String| {
        if !inw(start, len) {
            return;
        }
        let e = best.entry(what).or_insert(Stall { what, start, len: 0, note: String::new() });
        if len > e.len {
            *e = Stall { what, start, len, note };
        }
    };
    let mut acb_prev: Option<u64> = None;
    let mut push_prev: Option<u64> = None;
    let mut push_gap: Option<(u64, u64)> = None;
    for x in recs {
        let v = x.v;
        match x.kind {
            kind::UI => {
                // the interval ends at this update's start
                let over = v[2].saturating_sub(refresh);
                put("UI present interval (beyond one refresh)", x.t.saturating_sub(v[2]), over, format!("interval {:.1} ms, outside update {:.1} ms, update {:.1} ms (CPU {:.1} ms)", ms(v[2]), ms(v[1]), ms(v[0]), ms(v[3])));
                put("UI update itself (CPU side)", x.t, v[0], format!("CPU {:.1} ms of {:.1} ms wall", ms(v[3]), ms(v[0])));
            }
            kind::GPU => put("UI GPU queue latency", x.t.saturating_sub(v[0]), v[0], String::new()),
            kind::RX => {
                // (t = the frame's start, after the wait for the job)
                put("receiver blocked on display back-pressure", x.t + v[1], v[2], format!("queue {} after", v[4] & 255));
                put("receiver waiting for the patch thread", x.t.saturating_sub(v[0]), v[0], String::new());
                put("receiver decode (wall)", x.t, v[1], format!("CPU {:.1} ms", ms(v[3])));
                if v[3] > 0 {
                    put("receiver preempted / waiting for workers (decode wall − CPU)", x.t, v[1].saturating_sub(v[3]), String::new());
                }
            }
            kind::PATCH => {
                put("patch run (wall)", x.t, v[0], format!("CPU {:.1} ms", ms(v[1])));
                if v[1] > 0 {
                    put("patch preempted / waiting for workers (run wall − CPU)", x.t, v[0].saturating_sub(v[1]), String::new());
                }
                put("patch blocked sending to the receiver", x.t + v[0], v[2], String::new());
                put("video input wait (Sources waiting for pictures, inside the patch run)", x.t, v[3], String::new());
            }
            kind::ACB => {
                if let Some(p) = acb_prev {
                    put("audio device callback gap (beyond its usual period)", p, (x.t - p).saturating_sub(acb_period), format!("interval {:.1} ms, usual {:.1} ms, {} frames requested", ms(x.t - p), ms(acb_period), v[0]));
                }
                acb_prev = Some(x.t);
                put("audio callback duration", x.t, v[2], String::new());
            }
            kind::APUSH => {
                if let Some(p) = push_prev {
                    if x.t > from && p < te && push_gap.is_none_or(|g| x.t - p > g.1) {
                        push_gap = Some((p, x.t - p));
                    }
                }
                push_prev = Some(x.t);
            }
            kind::AIN => put("ffmpeg audio input wait", x.t, v[1], format!("{} chunks queued, {} frames padded", v[0], v[2])),
            _ => {}
        }
    }
    // the gap still open at the event
    if let Some(p) = push_prev.filter(|&p| p < te) {
        if push_gap.is_none_or(|g| te - p > g.1) {
            push_gap = Some((p, te - p));
        }
    }
    let mut v: Vec<Stall> = best.into_values().filter(|s| s.len >= 2_000).collect();
    v.sort_by_key(|s| s.start);
    (v, push_gap)
}

/// Rates over the seconds before the event: is the simulation delivering
/// audio slower than the device plays it (a gradual drain, no single stall)?
#[derive(Clone, Copy, Debug, Default)]
pub struct Rates {
    pub secs: f64,
    /// 48 kHz frames per second pushed by the receiver / consumed by the
    /// device (while playing; drift ratio included).
    pub pushed: f64,
    pub pulled: f64,
    /// Share of the time the receiver was blocked on back-pressure / waiting
    /// for the patch thread, and in decode.
    pub bp_share: f64,
    pub wait_share: f64,
    pub dec_share: f64,
    /// UI updates, of which missed vsyncs; mean UI GPU latency (µs).
    pub ui_n: u64,
    pub missed: u64,
    pub gpu_mean: f64,
    /// CRTX: tube frames, the stream they drew and skipped (µs), their real
    /// time (µs), the longest, frames out of drive.
    pub tube_n: u64,
    pub tube_drawn: f64,
    pub tube_skipped: f64,
    pub tube_wall: f64,
    pub tube_max: u64,
    pub tube_starved: u64,
    /// CRTX cost rows: how many, `advance`, GPU work, the budget (µs) and
    /// beam entries, summed.
    pub cost_n: u64,
    pub cost_adv: f64,
    pub cost_gpu: f64,
    pub cost_budget: f64,
    pub cost_entries: f64,
    /// (v0.8.125) CRTX GPU rows: how many, the tube camera's optics, target and reads, the
    /// frame's whole GPU work (µs, summed), frames the governor held at its coarsest cut, tube
    /// frames per field (the last row's).
    pub gpu_n: u64,
    pub cam_optics: f64,
    pub cam_target: f64,
    pub cam_reads: f64,
    pub frame_gpu: f64,
    pub held: u64,
    pub per_field: u64,
}

pub fn rates(recs: &[Rec], te: u64, secs: f64) -> Rates {
    let from = te.saturating_sub((secs * 1e6) as u64);
    // (v0.8.125) only as far back as anything was recorded: a recorder started (or a program
    // run) later than `secs` before gave rates over the whole window — 08:18's log said 5.2
    // tube frames a second for 26 frames 45 ms apart
    let from = from.max(recs.iter().map(|x| x.t).min().unwrap_or(from));
    let secs = (te.saturating_sub(from) as f64 / 1e6).clamp(1e-3, secs);
    let w: Vec<&Rec> = recs.iter().filter(|x| x.t >= from && x.t <= te).collect();
    let span = secs * 1e6;
    let refresh = refresh_us(recs).max(1) as f64;
    let mut r = Rates { secs, ..Default::default() };
    let (mut gs, mut gn) = (0.0, 0u64);
    for x in &w {
        match x.kind {
            kind::APUSH => r.pushed += x.v[0] as f64,
            kind::ACB if (1..=3).contains(&(x.v[4] % 16)) => {
                let dev = (x.v[4] / 16) as f64;
                let base = if dev > 0.0 { 48_000.0 / dev } else { 1.0 };
                r.pulled += x.v[0] as f64 * base * (x.v[3] as f64 / 1e6).max(0.5);
            }
            kind::RX => {
                r.bp_share += x.v[2] as f64;
                r.wait_share += x.v[0] as f64;
                r.dec_share += x.v[1] as f64;
            }
            kind::UI => {
                r.ui_n += 1;
                if x.v[2] as f64 > 1.5 * refresh {
                    r.missed += 1;
                }
            }
            kind::GPU => {
                gs += x.v[0] as f64;
                gn += 1;
            }
            kind::TUBE => {
                r.tube_n += 1;
                r.tube_wall += x.v[0] as f64;
                r.tube_drawn += x.v[1] as f64;
                r.tube_skipped += x.v[2] as f64;
                r.tube_max = r.tube_max.max(x.v[0]);
                r.tube_starved += (x.v[4] >= 256) as u64;
            }
            kind::TUBE_COST => {
                r.cost_n += 1;
                r.cost_adv += x.v[0] as f64;
                r.cost_gpu += x.v[1] as f64;
                r.cost_entries += x.v[2] as f64;
                r.cost_budget += x.v[4] as f64;
            }
            kind::TUBE_GPU => {
                r.gpu_n += 1;
                r.cam_optics += x.v[0] as f64;
                r.cam_target += x.v[1] as f64;
                r.cam_reads += x.v[2] as f64;
                r.frame_gpu += x.v[3] as f64;
                r.held += x.v[4] % 2;
                r.per_field = x.v[4] / 2;
            }
            _ => {}
        }
    }
    (r.pushed, r.pulled) = (r.pushed / secs, r.pulled / secs);
    (r.bp_share, r.wait_share, r.dec_share) = (r.bp_share / span, r.wait_share / span, r.dec_share / span);
    r.gpu_mean = if gn > 0 { gs / gn as f64 } else { 0.0 };
    r
}

fn ms(us: u64) -> f64 {
    us as f64 / 1000.0
}

/// The CRTX tube's mean cost a frame, against its frame slots (empty
/// without cost rows).
pub fn tube_cost(rt: &Rates) -> String {
    if rt.cost_n == 0 {
        return String::new();
    }
    let n = rt.cost_n as f64;
    let mut s = format!(
        " Tube cost a frame: advance {:.1} ms, GPU {:.1} ms, {:.0} beam entries, against {:.1} ms of frame slots.",
        rt.cost_adv / n / 1e3,
        rt.cost_gpu / n / 1e3,
        rt.cost_entries / n,
        rt.cost_budget / n / 1e3
    );
    // (v0.8.125) the frame's GPU work by part, and the governor
    if rt.gpu_n > 0 {
        let g = rt.gpu_n as f64;
        let _ = write!(
            s,
            " GPU a frame in all {:.1} ms (tube camera: optics {:.1}, target {:.1}, reads {:.1} ms); {} frames per field; the governor held its coarsest cut after a late frame in {:.0} % of the frames.",
            rt.frame_gpu / g / 1e3,
            rt.cam_optics / g / 1e3,
            rt.cam_target / g / 1e3,
            rt.cam_reads / g / 1e3,
            rt.per_field,
            rt.held as f64 / g * 100.0
        );
    }
    s
}

/// The summary's verdict: which chain of stalls starved the audio.
pub fn verdict(st: &[Stall], push_gap: Option<(u64, u64)>, others_gpu: f64, rt: &Rates) -> String {
    let get = |w: &str| st.iter().find(|s| s.what.starts_with(w));
    let len = |w: &str| get(w).map_or(0, |s| s.len);
    let gap = push_gap.map_or(0, |g| g.1);
    let mut s = String::new();
    let bp = len("receiver blocked on display");
    let ui = len("UI present interval");
    let gpu = len("UI GPU queue latency");
    let acb = len("audio device callback gap");
    if gap < 40_000 && acb >= 40_000 {
        let _ = write!(s, "AUDIO DEVICE CALLBACK: the sim kept pushing (longest push gap {:.0} ms) but the device callback paused {:.0} ms — callback / driver jitter, not starvation by this program.", ms(gap), ms(acb));
        return s;
    }
    // no long stall, but audio delivered slower than played: a gradual drain
    if gap < 100_000 && rt.pulled > 0.0 && rt.pushed < rt.pulled * 0.995 {
        let _ = write!(s, "GRADUAL DRAIN: over the {:.0} s before, the simulation pushed {:.0} audio frames/s but the device played {:.0}/s ({:.0} ms of buffer lost per s; longest push gap only {:.0} ms). ", rt.secs, rt.pushed, rt.pulled, (rt.pulled - rt.pushed) / 48.0, ms(gap));
        if rt.bp_share >= 0.3 && rt.tube_n > 0 {
            let _ = write!(
                s,
                "The receiver was blocked on the CRTX tube's drive queue {:.0} % of the time → the TUBE took the drive too slowly: it drew {:.1} % of real time ({} frames, {:.1} ms each on average, longest {:.0} ms; {:.0} ms skipped; out of drive {} times).",
                rt.bp_share * 100.0,
                (rt.tube_drawn + rt.tube_skipped) / (rt.secs * 1e6) * 100.0,
                rt.tube_n,
                rt.tube_wall / rt.tube_n as f64 / 1e3,
                ms(rt.tube_max),
                rt.tube_skipped / 1e3,
                rt.tube_starved
            );
            s.push_str(&tube_cost(rt));
        } else if rt.bp_share >= 0.3 {
            let _ = write!(s, "The receiver was blocked on display back-pressure {:.0} % of the time → the DISPLAY consumed fields too slowly: {} of {} UI updates missed a vsync, mean UI GPU queue latency {:.1} ms{}.", rt.bp_share * 100.0, rt.missed, rt.ui_n, rt.gpu_mean / 1e3, if others_gpu > 0.0 { format!(", other processes' GPU up to {others_gpu:.0} %") } else { String::new() });
        } else if rt.wait_share >= 0.3 {
            let _ = write!(s, "The receiver waited for the PATCH THREAD {:.0} % of the time → the patch is too slow (CPU-bound or preempted: see the patch rows, wall vs CPU).", rt.wait_share * 100.0);
        } else {
            let _ = write!(s, "The receiver was decoding {:.0} % of the time (back-pressure {:.0} %, waiting for the patch {:.0} %) → the receiver is too slow (CPU-bound or preempted: see the rx rows, wall vs CPU).", rt.dec_share * 100.0, rt.bp_share * 100.0, rt.wait_share * 100.0);
        }
        return s;
    }
    match push_gap {
        Some(_) => {
            let _ = write!(s, "Audio pushes stopped for {:.0} ms before the event. ", ms(gap));
        }
        None => s.push_str("No audio pushes recorded (speakers off?). "),
    }
    if bp * 2 >= gap && bp > 0 {
        let _ = write!(s, "The receiver was BLOCKED ON DISPLAY BACK-PRESSURE for {:.0} ms (the window took no fields; queue full). ", ms(bp));
        if gpu >= 20_000 && gpu * 2 >= ui {
            let _ = write!(s, "The UI's GPU work waited {:.0} ms in the GPU queue (present interval {:.0} ms beyond a refresh){} → GPU CONTENTION delayed this program's presents.", ms(gpu), ms(ui), if others_gpu > 0.0 { format!("; other processes used up to {others_gpu:.0} % GPU") } else { String::new() });
        } else if ui > 0 && len("UI update itself") * 2 >= ui {
            let _ = write!(s, "The UI thread's own update took {:.0} ms → UI CPU work (or its preemption) delayed the presents.", ms(len("UI update itself")));
        } else if ui > 0 {
            let _ = write!(s, "The UI present interval stretched {:.0} ms beyond a refresh, outside the app's update (surface acquire / present / compositor), with GPU queue latency only {:.0} ms → PRESENT/ACQUIRE BLOCKED (compositor / vsync / window), not this app's GPU work.", ms(ui), ms(gpu));
        } else {
            s.push_str("No UI interval stretch was recorded (UI thread not recording?).");
        }
        return s;
    }
    let pre_p = len("patch preempted");
    let pre_r = len("receiver preempted");
    let wait_p = len("receiver waiting for the patch");
    if wait_p * 2 >= gap && wait_p > 0 {
        let _ = write!(s, "The receiver waited {:.0} ms for the PATCH THREAD (patch run {:.0} ms, of which {:.0} ms wall − CPU: {}).", ms(wait_p), ms(len("patch run")), ms(pre_p), if pre_p * 2 >= len("patch run") { "CPU STARVATION / PREEMPTION or waiting for rayon workers" } else { "its own CPU work" });
        if len("video input wait") >= 10_000 {
            let _ = write!(s, " The Sources waited {:.0} ms for video pictures inside the patch run (VIDEO INPUT STARVATION: ffmpeg / clip).", ms(len("video input wait")));
        }
        if len("ffmpeg audio input wait") >= 10_000 {
            let _ = write!(s, " The ffmpeg audio input also waited {:.0} ms (INPUT STARVATION).", ms(len("ffmpeg audio input wait")));
        }
        return s;
    }
    let dec = len("receiver decode");
    if dec * 2 >= gap && dec > 0 {
        let _ = write!(s, "The receiver's DECODE took {:.0} ms ({:.0} ms wall − CPU: {}).", ms(dec), ms(pre_r), if pre_r * 2 >= dec { "PREEMPTION / waiting for rayon workers" } else { "its own CPU work" });
        return s;
    }
    s.push_str("No single stage accounts for the push gap: see the stall list and the CSV.");
    s
}

/// Write a dump around event time `te` into `dir`; returns the path.
pub fn write_dump(r: &Recorder, dir: &std::path::Path, te: u64, reason: &str) -> Result<String, String> {
    let from = te.saturating_sub((BEFORE_S * 1e6) as u64);
    let recs = r.snapshot(from, te + (AFTER_S * 1e6) as u64);
    let text = format_dump(&recs, te, reason);
    let name = format!("hiccup_log_{}.txt", crate::perflog::stamp());
    let path = dir.join(name);
    std::fs::write(&path, text).map_err(|e| e.to_string())?;
    Ok(path.display().to_string())
}

/// (v0.8.123) The CRTX camera source's frames over the window: how many went
/// out, repeated (no new camera frame: the picture stands a frame) or
/// dropped, and for each repeat what the tube did in the 300 ms before it
/// (its longest frame, stream skipped, the drive running out, camera time
/// scanned, fields read back).
pub fn vcam_summary(recs: &[Rec], te: u64) -> Option<String> {
    let v: Vec<&Rec> = recs.iter().filter(|x| x.kind == kind::VCAM).collect();
    if v.is_empty() {
        return None;
    }
    let rep: Vec<&&Rec> = v.iter().filter(|x| x.v[2] == 1).collect();
    let dropped: u64 = v.iter().filter(|x| x.v[2] >= 3).map(|x| x.v[2] - 3).sum();
    let mut s = format!(
        "CRTX camera source over the window: {} frames, {} REPEATED (no new camera frame), {} dropped; age of the frames sent {:.0}–{:.0} ms.",
        v.len(),
        rep.len(),
        dropped,
        v.iter().map(|x| x.v[3]).min().unwrap_or(0) as f64 / 1e3,
        v.iter().map(|x| x.v[3]).max().unwrap_or(0) as f64 / 1e3
    );
    for r in rep.iter().take(12) {
        let near = |k: u64| recs.iter().filter(move |x| x.kind == k && x.t + 300_000 >= r.t && x.t <= r.t);
        let longest = near(kind::TUBE).map(|x| x.v[0]).max().unwrap_or(0);
        let skipped: u64 = near(kind::TUBE).map(|x| x.v[2]).sum();
        let ran_out = near(kind::TUBE).filter(|x| x.v[4] >= 256).count();
        let scanned: u64 = near(kind::TUBE_CAM).map(|x| x.v[0]).sum();
        let back: u64 = near(kind::TUBE_CAM).map(|x| x.v[2]).sum();
        // the governor as it stood (its last row before), and whether it changed in the 300 ms
        let gov = recs.iter().filter(|x| x.kind == kind::CRTX_GOV && x.t <= r.t).last();
        let gov_before = recs.iter().filter(|x| x.kind == kind::CRTX_GOV && x.t + 300_000 < r.t).last();
        let gov_changed = match (gov_before, gov) {
            (Some(a), Some(b)) => a.v[0] != b.v[0] || a.v[1] != b.v[1],
            _ => false,
        };
        let _ = write!(
            s,
            "\n  repeat at t={:+.1} ms: the tube in the 300 ms before: longest frame {:.1} ms, {:.1} ms of stream skipped, drive ran out {}×, camera scanned {:.0} ms, {} fields came back{}",
            r.t as f64 / 1e3 - te as f64 / 1e3,
            longest as f64 / 1e3,
            skipped as f64 / 1e3,
            ran_out,
            scanned as f64 / 1e3,
            back,
            gov.map_or(String::new(), |g| format!(
                "; the GPU governor: {:.1} ms a submission, {}{}",
                g.v[0] as f64 / 1e3,
                if g.v[1] == 1 { "GPU shared" } else { "GPU alone" },
                if gov_changed { ", CHANGED in those 300 ms" } else { "" }
            ))
        );
    }
    Some(s)
}

/// The dump's text (header, summary, CSV).
pub fn format_dump(recs: &[Rec], te: u64, reason: &str) -> String {
    let mut o = String::new();
    let _ = writeln!(o, "NTSC Synth hiccup log — {reason}");
    let _ = writeln!(o, "version {}", option_env!("NTSC_SYNTH_VERSION").unwrap_or(env!("CARGO_PKG_VERSION")));
    let _ = writeln!(o, "OS {} {}", std::env::consts::OS, std::env::consts::ARCH);
    for (k, v) in INFO.lock().unwrap_or_else(|e| e.into_inner()).iter() {
        let _ = writeln!(o, "{k}: {v}");
    }
    let _ = writeln!(o, "window: {:.1} s before and {:.1} s after the event (t = 0)\n", BEFORE_S, AFTER_S);

    // ---- summary
    let _ = writeln!(o, "== SUMMARY ==");
    let unders: Vec<&Rec> = recs.iter().filter(|x| x.kind == kind::UNDERRUN).collect();
    let _ = writeln!(o, "under-runs in the window: {} · overflow drops: {} · free-run engaged: {}", unders.len(), recs.iter().filter(|x| x.kind == kind::OVERFLOW).count(), recs.iter().filter(|x| x.kind == kind::FREERUN && x.v[0] == 1).count());
    let others = recs.iter().filter(|x| x.kind == kind::SYS && x.t + 2_000_000 >= te && x.t <= te).map(|x| x.v[1] as f64 / 10.0).fold(0.0, f64::max);
    let (st, gap) = stalls(recs, te, 1_500_000);
    let rt = rates(recs, te, 5.0);
    let _ = writeln!(o, "VERDICT: {}", verdict(&st, gap, others, &rt));
    let _ = writeln!(
        o,
        "Rates over the {:.1} s before: audio pushed {:.0} frames/s, played {:.0} frames/s · receiver blocked on back-pressure {:.0} %, waiting for the patch {:.0} %, decoding {:.0} % · UI updates {} of which missed vsyncs {} · mean UI GPU queue latency {:.1} ms",
        rt.secs, rt.pushed, rt.pulled, rt.bp_share * 100.0, rt.wait_share * 100.0, rt.dec_share * 100.0, rt.ui_n, rt.missed, rt.gpu_mean / 1e3
    );
    // (v0.8.126) the lost and repeated pictures so far, by place (`lost.rs`; their times are in
    // frame_log.txt)
    let c = crate::lost::counts();
    let places: Vec<String> = c.iter().enumerate().filter(|(_, (l, r))| l + r > 0).map(|(i, (l, r))| format!("{} {l} / {r}", crate::lost::NAMES[i])).collect();
    let _ = writeln!(o, "Pictures lost / repeated since start or reset: {}", if places.is_empty() { "none".to_string() } else { places.join(" · ") });
    // (v0.8.125) the long patch runs, by module
    for l in long_runs(te.saturating_sub((BEFORE_S * 1e6) as u64), te + (AFTER_S * 1e6) as u64, te) {
        let _ = writeln!(o, "Long patch run {l}");
    }
    if rt.tube_n > 0 {
        // (v0.8.125: frames a second over the frames' own time, not the window's)
        let _ = writeln!(o, "CRTX tube over the {:.1} s before: {} frames ({:.1} a second, {:.1} ms apart on average, longest {:.0} ms), {:.0} ms skipped.{}", rt.secs, rt.tube_n, rt.tube_n as f64 / (rt.tube_wall / 1e6).max(1e-6), rt.tube_wall / rt.tube_n as f64 / 1e3, ms(rt.tube_max), rt.tube_skipped / 1e3, tube_cost(&rt));
    }
    if let Some(v) = vcam_summary(recs, te) {
        let _ = writeln!(o, "{v}");
    }
    let _ = writeln!(o, "\nStalls in the 1.5 s before the event, by start time (each stage's worst, ≥ 2 ms; first = what stalled first):");
    for s in &st {
        let _ = writeln!(o, "  t={:+9.1} ms  {:7.1} ms  {}{}", s.start as f64 / 1000.0 - te as f64 / 1000.0, ms(s.len), s.what, if s.note.is_empty() { String::new() } else { format!("  ({})", s.note) });
    }
    if let Some((p, g)) = gap {
        let _ = writeln!(o, "  longest gap between audio pushes: {:.1} ms from t={:+.1} ms", ms(g), p as f64 / 1000.0 - te as f64 / 1000.0);
    }
    // the audio buffer's lowest fill and the system load around it
    let fill = recs.iter().filter(|x| x.kind == kind::ACB && x.t + 1_500_000 >= te && x.t <= te).map(|x| x.v[1]).min();
    if let Some(f) = fill {
        let _ = writeln!(o, "  lowest audio buffer fill in the last 1.5 s: {:.1} ms", ms(f));
    }
    let cpu = recs.iter().filter(|x| x.kind == kind::SYS && x.t + 2_000_000 >= te && x.t <= te).map(|x| x.v[0]).max();
    if let Some(c) = cpu {
        let _ = writeln!(o, "  process CPU (2 s before): up to {:.1} % of the machine · other processes' GPU: up to {:.1} %", c as f64 / 10.0, others);
    }
    // whole-window worst cases
    let l = live_over(recs);
    let _ = writeln!(o, "Whole window: worst present interval {:.1} ms · missed vsyncs {} · worst UI GPU latency {:.1} ms · worst back-pressure wait {:.1} ms · worst preemption (wall − CPU) {:.1} ms · worst audio callback gap {:.1} ms\n", l.worst_present_ms, l.missed_vsyncs, l.worst_gpu_ms, l.worst_backpressure_ms, l.worst_preempt_ms, l.worst_acb_gap_ms);

    // ---- CSV
    let _ = writeln!(o, "== LEGEND (times µs) ==");
    for (_, n, d) in LEGEND {
        let _ = writeln!(o, "{n}: {d}");
    }
    let _ = writeln!(o, "\n== CSV ==\nt_ms,kind,a,b,c,d,e");
    for x in recs {
        let _ = writeln!(o, "{:.3},{},{},{},{},{},{}", (x.t as f64 - te as f64) / 1000.0, kind_name(x.kind), x.v[0], x.v[1], x.v[2], x.v[3], x.v[4]);
    }
    o
}

/// Worst cases over a set of records (`underruns`: those among them).
fn live_over(recs: &[Rec]) -> Live {
    let mut l = Live { underruns: recs.iter().filter(|x| x.kind == kind::UNDERRUN).count() as u64, ..Default::default() };
    let refresh = refresh_us(recs);
    let mut acb_prev: Option<u64> = None;
    for x in recs {
        accumulate(&mut l, x, refresh, &mut acb_prev);
    }
    l
}

fn accumulate(l: &mut Live, x: &Rec, refresh: u64, acb_prev: &mut Option<u64>) {
    let ms = |v: u64| v as f64 / 1000.0;
    match x.kind {
        kind::UI => {
            l.worst_present_ms = l.worst_present_ms.max(ms(x.v[2]));
            if refresh > 0 && x.v[2] as f64 > 1.5 * refresh as f64 {
                l.missed_vsyncs += 1;
            }
            if x.v[3] > 0 {
                l.worst_preempt_ms = l.worst_preempt_ms.max(ms(x.v[0].saturating_sub(x.v[3])));
            }
        }
        kind::GPU => l.worst_gpu_ms = l.worst_gpu_ms.max(ms(x.v[0])),
        kind::RX => {
            l.worst_backpressure_ms = l.worst_backpressure_ms.max(ms(x.v[2]));
            if x.v[3] > 0 {
                l.worst_preempt_ms = l.worst_preempt_ms.max(ms(x.v[1].saturating_sub(x.v[3])));
            }
        }
        kind::PATCH if x.v[1] > 0 => l.worst_preempt_ms = l.worst_preempt_ms.max(ms(x.v[0].saturating_sub(x.v[1]))),
        kind::ACB => {
            let f = ms(x.v[1]);
            l.audio_min_ms = Some(l.audio_min_ms.map_or(f, |m: f64| m.min(f)));
            if let Some(p) = *acb_prev {
                l.worst_acb_gap_ms = l.worst_acb_gap_ms.max(ms(x.t - p));
            }
            *acb_prev = Some(x.t);
        }
        kind::SYS => l.others_gpu_pct = l.others_gpu_pct.max(x.v[1] as f64 / 10.0),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::OutRing;
    use std::collections::VecDeque;
    use std::sync::{Arc, Condvar};

    /// The ring keeps the newest records, in order, across wrap-around.
    #[test]
    fn ring_wraps_and_keeps_the_newest() {
        let r = Recorder::new(64);
        for i in 0..200u64 {
            r.rec_at(i, kind::MARK, [i, 0, 0, 0, 0]);
        }
        let s = r.snapshot(0, u64::MAX);
        assert_eq!(s.len(), 64);
        assert_eq!(s.first().unwrap().v[0], 136);
        assert_eq!(s.last().unwrap().v[0], 199);
        assert!(s.windows(2).all(|w| w[0].t < w[1].t));
    }

    /// Cost of a record and of a thread-CPU reading (printed; the bound
    /// is loose, for slow CI machines).
    #[test]
    fn recording_is_cheap() {
        let r = Recorder::new(1 << 12);
        let n = 200_000u64;
        let t = Instant::now();
        for i in 0..n {
            r.rec_at(i, kind::MARK, [i, 1, 2, 3, 4]);
        }
        let per_rec = t.elapsed().as_nanos() as f64 / n as f64;
        let t = Instant::now();
        let mut x = 0;
        for _ in 0..10_000 {
            x += thread_cpu_us().unwrap_or(0) & 1;
        }
        let per_cpu = t.elapsed().as_nanos() as f64 / 10_000.0;
        let t = Instant::now();
        let s = r.snapshot(0, u64::MAX);
        let snap = t.elapsed().as_secs_f64() * 1e3;
        eprintln!("record {per_rec:.1} ns · thread CPU reading {per_cpu:.0} ns ({x}) · snapshot of {} records {snap:.2} ms", s.len());
        assert!(per_rec < 2_000.0, "{per_rec} ns per record");
    }

    /// No single stall, but the display takes fields slower than real time
    /// (every 4th update misses a vsync): the receiver spends half its time
    /// on back-pressure, pushes 5 % less audio than the device plays, and
    /// the verdict must call it a gradual drain caused by the display.
    #[test]
    fn gradual_drain_is_named() {
        let mut recs = Vec::new();
        let te = 10_000_000u64;
        for i in 0..1000u64 {
            let t = te - 5_000_000 + i * 5_000;
            if i % 2 == 0 {
                recs.push(Rec { t, kind: kind::ACB, v: [480, 60_000, 50, 1_000_000, 1 + 16 * 48_000] });
            }
            if i % 4 == 0 {
                recs.push(Rec { t, kind: kind::APUSH, v: [912, 60_000, 20, 140_000, 0] });
                recs.push(Rec { t, kind: kind::RX, v: [1_000, 9_000, 10_000, 9_000, 8 + 256] });
                recs.push(Rec { t, kind: kind::UI, v: [2_000, 14_000, if i % 16 == 0 { 33_333 } else { 16_667 }, 2_000, 8] });
                recs.push(Rec { t, kind: kind::GPU, v: [9_000, 16_667, 0, 0, 0] });
            }
        }
        recs.push(Rec { t: te, kind: kind::UNDERRUN, v: [0, 160_000, 0, 0, 0] });
        let text = format_dump(&recs, te, "test: gradual drain");
        let verdict = text.lines().find(|l| l.starts_with("VERDICT")).unwrap();
        eprintln!("{}", text.split("== LEGEND").next().unwrap());
        assert!(verdict.contains("GRADUAL DRAIN") && verdict.contains("DISPLAY"), "{verdict}");
    }

    /// CRTX (v0.8.106): the same drain with the tube's frames recorded — a
    /// tube drawing 80 ms a frame, but each frame only 70 ms of stream (the
    /// old 0.1 s cap's kind of loss) — is put on the TUBE, with the share of
    /// real time it drew.
    #[test]
    fn tube_drain_is_named() {
        let mut recs = Vec::new();
        let te = 10_000_000u64;
        for i in 0..1000u64 {
            let t = te - 5_000_000 + i * 5_000;
            if i % 2 == 0 {
                recs.push(Rec { t, kind: kind::ACB, v: [480, 60_000, 50, 1_000_000, 1 + 16 * 48_000] });
            }
            if i % 4 == 0 {
                recs.push(Rec { t, kind: kind::APUSH, v: [912, 60_000, 20, 140_000, 0] });
                recs.push(Rec { t, kind: kind::RX, v: [1_000, 9_000, 10_000, 9_000, 8 + 256] });
            }
            if i % 16 == 0 {
                recs.push(Rec { t, kind: kind::TUBE, v: [80_000, 70_000, 0, 4, 8] });
                recs.push(Rec { t, kind: kind::TUBE_COST, v: [12_500, 14_000, 171_000, 2_000, 66_733] });
                recs.push(Rec { t, kind: kind::TUBE_GPU, v: [500, 9_000, 300, 23_000, 2 + 1] });
            }
        }
        recs.push(Rec { t: te, kind: kind::UNDERRUN, v: [0, 160_000, 0, 0, 0] });
        let text = format_dump(&recs, te, "test: tube drain");
        let verdict = text.lines().find(|l| l.starts_with("VERDICT")).unwrap();
        assert!(verdict.contains("GRADUAL DRAIN") && verdict.contains("TUBE") && verdict.contains("88.2 %"), "{verdict}");
        // (v0.8.107: and its cost a frame, in the verdict and the rates)
        assert!(verdict.contains("advance 12.5 ms, GPU 14.0 ms, 171000 beam entries, against 66.7 ms"), "{verdict}");
        // (v0.8.125: frames a second over the frames' own time; the GPU work by part)
        assert!(text.contains("CRTX tube over the 5.0 s before: 63 frames (12.5 a second, 80.0 ms apart"), "{text}");
        assert!(text.contains("GPU a frame in all 23.0 ms (tube camera: optics 0.5, target 9.0, reads 0.3 ms); 1 frames per field; the governor held its coarsest cut after a late frame in 100 % of the frames."), "{text}");
    }

    /// (v0.8.125) A patch run over `LONG_RUN_MS` keeps its modules' times; the dump names the
    /// longest and what no module accounts for; shorter runs are not kept.
    #[test]
    fn long_patch_runs_name_their_modules() {
        let te = 50_000_000_000u64;
        note_long_run(te - 200_000, 320.0, &[("Source (file / bars)".into(), 1.1), ("VCR (record -> tape -> playback)".into(), 25.9), ("TV (receiver + screen)".into(), 0.0)]);
        note_long_run(te - 100_000, 40.0, &[("VCR (record -> tape -> playback)".into(), 30.0)]);
        let l = long_runs(te - 1_000_000, te, te);
        assert_eq!(l.len(), 1, "{l:?}");
        assert_eq!(l[0], "t=-200.0 ms: 320 ms — VCR (record -> tape -> playback) 25.9, Source (file / bars) 1.1, TV (receiver + screen) 0.0; not in a module 293 ms");
    }

    /// (v0.8.125) Rates over what was recorded: records only in the last 1.5 s of the window
    /// (08:18's log: the recorder's rows began 1.5 s before the event) give rates over 1.5 s.
    #[test]
    fn rates_cover_only_what_was_recorded() {
        let te = 10_000_000u64;
        let recs: Vec<Rec> = (0..30u64).map(|i| Rec { t: te - 1_500_000 + i * 50_000, kind: kind::APUSH, v: [2_400, 100_000, 1, 140_000, 0] }).collect();
        let rt = rates(&recs, te, 5.0);
        assert!((rt.secs - 1.5).abs() < 1e-9, "{rt:?}");
        assert!((rt.pushed - 30.0 * 2_400.0 / 1.5).abs() < 1e-6, "{rt:?}");
    }

    /// (v0.8.123) The CRTX camera source's frames in the summary: a repeat
    /// (no new camera frame) is counted and shown with what the tube did
    /// before it (its longest frame, stream skipped, the drive running out).
    #[test]
    fn camera_repeats_are_named() {
        let mut recs = Vec::new();
        let te = 10_000_000u64;
        for i in 0..300u64 {
            let t = te - 9_000_000 + i * 30_000;
            // the 100th frame: the last again; the 200th: two dropped
            let code = match i {
                100 => 1,
                200 => 5,
                _ => 0,
            };
            recs.push(Rec { t, kind: kind::VCAM, v: [i, i + 1, code, 40_000, 8] });
            recs.push(Rec { t: t + 1, kind: kind::TUBE, v: [if i == 98 { 52_000 } else { 16_700 }, 16_700, if i == 98 { 20_000 } else { 0 }, 1, 8] });
            recs.push(Rec { t: t + 2, kind: kind::TUBE_CAM, v: [16_700, 1, 1, 16, 3_000] });
            // the governor: alone, then (just before the repeat) another process on the GPU
            if i % 33 == 0 || i == 97 {
                recs.push(Rec { t: t + 3, kind: kind::CRTX_GOV, v: if i >= 97 { [1_500, 1, 400, 7_000, 9_000] } else { [4_000, 0, 50, 6_000, 8_000] } });
            }
        }
        let text = format_dump(&recs, te, "test: camera repeat");
        assert!(text.contains("CRTX camera source over the window: 300 frames, 1 REPEATED (no new camera frame), 2 dropped"), "{text}");
        let line = text.lines().find(|l| l.contains("repeat at t=")).unwrap();
        assert!(line.contains("longest frame 52.0 ms, 20.0 ms of stream skipped"), "{line}");
        assert!(line.contains("the GPU governor: 1.5 ms a submission, GPU shared, CHANGED in those 300 ms"), "{line}");
        assert!(text.contains("vcam: the patch's CRTX camera, a frame of the patch: a=the camera frame sent"), "legend");
        assert!(text.contains(",vcam,100,101,1,40000,8"), "rows: {}", text.lines().filter(|l| l.contains(",vcam,")).take(3).collect::<Vec<_>>().join(" / "));
    }

    /// The hypothesis the recorder is built to test, staged: the display
    /// stops taking fields for 200 ms (its presents delayed behind another
    /// process's GPU work: the GPU probe sees ~200 ms), the receiver blocks
    /// on the full display queue (as `receiver_loop` does, < DISPLAY_STALL
    /// so no free-run), audio pushes stop, and the real `OutRing` under-runs
    /// while a device thread keeps pulling 10 ms callbacks. The dump must
    /// name back-pressure and GPU contention, and be written to disk.
    #[test]
    fn display_stall_underrun_is_explained_in_the_dump() {
        let rec: &'static Recorder = Box::leak(Box::new(Recorder::new(1 << 14)));
        let mut ring = OutRing::new(48_000.0);
        ring.diag = Some(rec);
        let ring = Arc::new(Mutex::new(ring));
        let q = Arc::new((Mutex::new(VecDeque::<u32>::new()), Condvar::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let period = Duration::from_micros(16_667);
        let t_start = Instant::now();
        let stall_at = Duration::from_millis(1500);
        // device: 480 frames every 10 ms
        let dev = {
            let (ring, stop) = (ring.clone(), stop.clone());
            std::thread::spawn(move || {
                let mut buf = vec![0.0f32; 960];
                let mut next = Instant::now();
                while !stop.load(Ordering::Relaxed) {
                    next += Duration::from_millis(10);
                    if let Some(d) = next.checked_duration_since(Instant::now()) {
                        std::thread::sleep(d);
                    }
                    let t0 = now_us();
                    let mut g = ring.lock().unwrap();
                    let (fill, _, _, _) = g.diag_state();
                    g.render(&mut buf, 2);
                    let (_, _, st, adj) = g.diag_state();
                    rec.rec_at(t0, kind::ACB, [480, fill, now_us() - t0, adj, st]);
                }
            })
        };
        // receiver: one field + 800 audio frames per field period, blocked
        // by the full queue (capacity 8)
        let rx = {
            let (ring, q, stop) = (ring.clone(), q.clone(), stop.clone());
            std::thread::spawn(move || {
                let mut idle = Instant::now();
                let (l, r) = (vec![0.1f32; 800], vec![0.1f32; 800]);
                while !stop.load(Ordering::Relaxed) {
                    let t = Instant::now();
                    let wait = t - idle;
                    std::thread::sleep(Duration::from_millis(3)); // "decode"
                    let dec = t.elapsed();
                    let (lk, cv) = &*q;
                    let mut g = lk.lock().unwrap();
                    let tw = Instant::now();
                    while g.len() >= 8 && !stop.load(Ordering::Relaxed) {
                        g = cv.wait_timeout(g, Duration::from_millis(50)).unwrap().0;
                    }
                    let bp = tw.elapsed();
                    g.push_back(0);
                    let depth = g.len() as u64;
                    drop(g);
                    rec.rec_at(at_us(t), kind::RX, [dur_us(wait), dur_us(dec), dur_us(bp), dur_us(dec), depth + 256]);
                    let tp = now_us();
                    let mut a = ring.lock().unwrap();
                    a.push_stereo(&l, &r);
                    let (fill, target, _, _) = a.diag_state();
                    drop(a);
                    rec.rec(kind::APUSH, [800, fill, now_us() - tp, target, 0]);
                    idle = Instant::now();
                }
            })
        };
        // UI: takes one field per refresh; at 1.5 s nothing for 200 ms
        let mut prev: Option<(Instant, Instant)> = None;
        let mut next = Instant::now();
        let mut stalled = false;
        while t_start.elapsed() < Duration::from_millis(3200) {
            next += period;
            if let Some(d) = next.checked_duration_since(Instant::now()) {
                std::thread::sleep(d);
            }
            if !stalled && t_start.elapsed() >= stall_at {
                stalled = true;
                let tg = now_us();
                std::thread::sleep(Duration::from_millis(200));
                next = Instant::now();
                rec.rec(kind::GPU, [now_us() - tg, 16_667, 0, 0, 0]);
            }
            let t0 = Instant::now();
            let (lk, cv) = &*q;
            let depth = {
                let mut g = lk.lock().unwrap();
                g.pop_front();
                g.len() as u64
            };
            cv.notify_all();
            let end = Instant::now();
            let (outside, interval) = prev.map_or((0, 0), |(s, e)| (dur_us(t0 - e), dur_us(t0 - s)));
            prev = Some((t0, end));
            rec.rec_at(at_us(t0), kind::UI, [dur_us(end - t0), outside, interval, dur_us(end - t0), depth]);
            if !stalled {
                rec.rec(kind::GPU, [1_000, 16_667, 0, 0, 0]);
            }
        }
        stop.store(true, Ordering::Relaxed);
        q.1.notify_all();
        rx.join().unwrap();
        dev.join().unwrap();

        assert!(rec.underruns.load(Ordering::Relaxed) >= 1, "the 200 ms display stall should under-run the audio");
        let te = rec.snapshot(0, u64::MAX).iter().find(|x| x.kind == kind::UNDERRUN).unwrap().t;
        let dir = std::env::var("NTSC_HICCUP_TEST_DIR").map(std::path::PathBuf::from).unwrap_or_else(|_| std::env::temp_dir());
        let path = write_dump(rec, &dir, te, "test: display stalled 200 ms").unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        eprintln!("{path}\n{}", text.split("== LEGEND").next().unwrap());
        if std::env::var("NTSC_HICCUP_TEST_DIR").is_err() {
            let _ = std::fs::remove_file(&path);
        }
        let verdict = text.lines().find(|l| l.starts_with("VERDICT")).unwrap();
        assert!(verdict.contains("BLOCKED ON DISPLAY BACK-PRESSURE"), "{verdict}");
        assert!(verdict.contains("GPU CONTENTION"), "{verdict}");
        // what stalled first: the display (present interval / GPU), before the receiver
        let stl: Vec<&str> = text.lines().skip_while(|l| !l.starts_with("Stalls")).skip(1).take_while(|l| l.starts_with("  t=")).collect();
        let first_ui = stl.iter().position(|l| l.contains("UI present interval") || l.contains("UI GPU")).unwrap();
        let bp = stl.iter().position(|l| l.contains("back-pressure")).unwrap();
        assert!(first_ui < bp, "{stl:#?}");
        assert!(text.contains("\n== CSV ==\nt_ms,kind,a,b,c,d,e\n"));
        assert!(text.lines().filter(|l| l.contains(",UNDERRUN,")).count() >= 1);
    }
}
