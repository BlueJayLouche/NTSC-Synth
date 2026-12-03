//! Tiny section profiler (simtest `PROF=1`, and the performance log):
//! accumulates wall-clock time per named section. Off (one relaxed load)
//! unless enabled.

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

pub static ON: AtomicBool = AtomicBool::new(false);
const N: usize = 88;
static NS: [AtomicU64; N] = [const { AtomicU64::new(0) }; N];
static NAMES: Mutex<[&str; N]> = Mutex::new([""; N]);
/// (v0.8.157) Per section, the address and length of the name last written to `NAMES`: a
/// lap takes the lock only when its name differs (before, every lap locked the one global
/// mutex — the rayon workers' laps queued behind each other there, inside the times they
/// measured). The last name to lap a section still names it, as before.
static NAME_AT: [(AtomicUsize, AtomicUsize); N] = [const { (AtomicUsize::new(0), AtomicUsize::new(0)) }; N];

/// (v0.8.157) `NAMES[i] = name`, locking only for a new name (see `NAME_AT`).
#[inline]
fn set_name(i: usize, name: &'static str) {
    let (p, l) = &NAME_AT[i];
    let (np, nl) = (name.as_ptr() as usize, name.len());
    if p.load(Ordering::Relaxed) != np || l.load(Ordering::Relaxed) != nl {
        NAMES.lock().unwrap()[i] = name;
        p.store(np, Ordering::Relaxed);
        l.store(nl, Ordering::Relaxed);
    }
}

pub struct Mark(Option<Instant>);

#[inline]
pub fn start() -> Mark {
    Mark(ON.load(Ordering::Relaxed).then(Instant::now))
}

impl Mark {
    /// Add the time since the last lap to section `i` and restart.
    #[inline]
    pub fn lap(&mut self, i: usize, name: &'static str) {
        if let Some(t) = self.0 {
            let now = Instant::now();
            NS[i].fetch_add((now - t).as_nanos() as u64, Ordering::Relaxed);
            set_name(i, name);
            self.0 = Some(now);
        }
    }
}

pub fn report(frames: usize) {
    let names = NAMES.lock().unwrap();
    for i in 0..N {
        let v = NS[i].load(Ordering::Relaxed);
        if v > 0 {
            println!("  prof {:>2} {:<22} {:7.3} ms/frame", i, names[i], v as f64 * 1e-6 / frames as f64);
        }
    }
}

/// Every section's running total (index, name, ns) — for differences over
/// time (the performance log).
pub fn snapshot() -> Vec<(usize, &'static str, u64)> {
    let names = NAMES.lock().unwrap();
    (0..N).filter(|&i| !names[i].is_empty()).map(|i| (i, names[i], NS[i].load(Ordering::Relaxed))).collect()
}

/// Every section back to zero (benches that report several runs).
pub fn reset() {
    for v in NS.iter() {
        v.store(0, Ordering::Relaxed);
    }
}

/// Adds `ns` to section `i` (when profiling is on).
#[inline]
pub fn add(i: usize, name: &'static str, ns: u64) {
    if ON.load(Ordering::Relaxed) && i < N {
        NS[i].fetch_add(ns, Ordering::Relaxed);
        set_name(i, name);
    }
}
