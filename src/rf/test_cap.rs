//! Test helpers (P7): a hard time cap per test and the gate of the by-hand measurements.
//!
//! * `Cap::new(name, secs)`: a watchdog. `check()` at a test's loop points fails the test with a
//!   clear message once the cap is passed; a test stuck inside one call (no loop point reached)
//!   is ended by the watchdog at 1.5 × the cap: it prints which test passed its cap and aborts
//!   the test process (a hang never blocks the suite). Every `rf_` test holds one.
//! * `Cap::exclusive`: the same for a test that measures the machine (the CPU governor's share,
//!   the GPU convolution's timing): no other capped test runs meanwhile (the suite's tests share
//!   the tracer pool and the governor; the others run in parallel as usual).
//! * `bench()`: `RF_BENCH=1` runs the full measurement sweeps of the ignored tests (scenes ×
//!   configs, printed tables); without it each runs its 2–3 configs that matter, quickly, and
//!   checks that the numbers are sane.

use std::sync::{mpsc, RwLock, RwLockReadGuard, RwLockWriteGuard};
use std::time::{Duration, Instant};

static MACHINE: RwLock<()> = RwLock::new(());

#[allow(dead_code)]
enum Hold {
    Shared(RwLockReadGuard<'static, ()>),
    Exclusive(RwLockWriteGuard<'static, ()>),
}

pub struct Cap {
    name: &'static str,
    secs: f64,
    t0: Instant,
    stop: Option<mpsc::Sender<()>>,
    _hold: Hold,
}

impl Cap {
    /// A test's time cap (s).
    pub fn new(name: &'static str, secs: f64) -> Cap {
        let h = Hold::Shared(MACHINE.read().unwrap_or_else(|e| e.into_inner()));
        Cap::start(name, secs, h)
    }

    /// A test's time cap, the machine to itself (the cap counts from when it has it).
    pub fn exclusive(name: &'static str, secs: f64) -> Cap {
        let h = Hold::Exclusive(MACHINE.write().unwrap_or_else(|e| e.into_inner()));
        Cap::start(name, secs, h)
    }

    fn start(name: &'static str, secs: f64, hold: Hold) -> Cap {
        let (tx, rx) = mpsc::channel::<()>();
        let hard = Duration::from_secs_f64(1.5 * secs);
        std::thread::Builder::new()
            .name(format!("cap-{name}"))
            .spawn(move || {
                if let Err(mpsc::RecvTimeoutError::Timeout) = rx.recv_timeout(hard) {
                    // (straight to stderr: the harness captures eprintln! of a test's threads)
                    use std::io::Write;
                    let msg = format!("\n*** TIME CAP: test {name} did not finish within {:.0} s (cap {secs:.0} s) — aborting the test process ***\n", 1.5 * secs);
                    let _ = std::io::stderr().write_all(msg.as_bytes());
                    let _ = std::io::stderr().flush();
                    std::process::abort();
                }
            })
            .unwrap();
        Cap { name, secs, t0: Instant::now(), stop: Some(tx), _hold: hold }
    }

    /// Seconds since the test started.
    pub fn elapsed(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    /// Fails the test (a panic with a clear message) once its time cap has passed.
    pub fn check(&self, at: &str) {
        let t = self.elapsed();
        assert!(t <= self.secs, "TIME CAP: test {} took {t:.1} s (cap {:.0} s) at {at}", self.name, self.secs);
    }
}

impl Drop for Cap {
    fn drop(&mut self) {
        if let Some(tx) = self.stop.take() {
            let _ = tx.send(());
        }
    }
}

/// `RF_BENCH` set: the full by-hand sweeps.
pub fn bench() -> bool {
    std::env::var_os("RF_BENCH").is_some()
}

/// The items to sweep: all with `RF_BENCH`, else the ones at `keep` (indices).
pub fn pick<T>(v: Vec<T>, keep: &[usize]) -> Vec<T> {
    if bench() {
        return v;
    }
    v.into_iter().enumerate().filter(|(i, _)| keep.contains(i)).map(|(_, x)| x).collect()
}
