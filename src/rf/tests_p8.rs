//! P8 tests: the field never wedges (owner report after v0.8.100: after deleting / moving an
//! antenna, a probe and a TX while the field was computing, the field stopped updating for good,
//! and a new module instance was stuck "generating the field" too).
//!
//! The stress tests run the module as in the app (asynchronous workers, the budget governor,
//! the tracer pool) in a child process of this test binary — with a tracer pool of 4 threads
//! (`RF_POOL_THREADS`: the owner's 16-thread machine has 4; this 2-core VM 1, and a 1-thread pool
//! never steals a job while it waits inside a join, so the wedge could not show here) and a hard
//! time limit the parent enforces (a wedged child is killed and its log printed, the suite goes
//! on). While the workers trace, the child edits the scene at random (antennas, probes and TX
//! moved, deleted and added, walls moved and deleted, powers changed, drags), sometimes removes
//! the module mid-job and makes a new one, and keeps a second module running beside it; every
//! few edits it stops and requires the channel and the heatmap of the newest scene within a
//! limit. CPU tracer and a forced GPU backend (here lavapipe). `RF_BENCH=1`: longer runs.

use super::scene_json::{examples, AntJ, Data, SceneJ};
use crate::patch::band::BandFrame;
use crate::patch::{Io, Module, Raster as PRaster};
use crate::standard::{Standard, System};
use rustfft::num_complex::Complex32 as C;
use std::time::{Duration, Instant};

/// A tiny deterministic generator (xorshift64*).
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
    fn f(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
}

/// One frame: band input 1 fed, all four probes patched; the face values.
fn frame(m: &mut super::module::Rf, std: &Standard, r: &PRaster, f: usize, bf: &BandFrame) -> Vec<f32> {
    let n = r.frame_len;
    let na = (crate::stage::AUDIO_RATE / std.frame_rate).round() as usize;
    let ins_all: Vec<Option<&[f32]>> = vec![None; 12];
    let mut bands: Vec<Option<&BandFrame>> = vec![None; 12];
    bands[8] = Some(bf);
    let mut outs: Vec<BandFrame> = (0..4).map(|_| BandFrame::default()).collect();
    let pm = Vec::new();
    let mut audio = (vec![0.0; na], vec![0.0; na]);
    let used = [true; 4];
    {
        let band_out: Vec<Option<&mut BandFrame>> = outs.iter_mut().map(Some).collect();
        let mut io = Io { std, r, abs: (f * n) as u64, frame: f as u64, n, ins: &ins_all, outs: vec![&mut [][..], &mut [][..], &mut [][..], &mut [][..]], band_in: &bands, band_out, pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
    }
    match m.take_viz() {
        Some(crate::patch::Viz::Rf { vals, .. }) => vals,
        _ => Vec::new(),
    }
}

/// A module as in the app (asynchronous, governor), `tracer` 3 CPU / 1 GPU ray query (forced:
/// software adapters allowed; falls back to the compute grid), the scene's TX on band input 1.
fn module(std: &Standard, tracer: f32, light: bool) -> super::module::Rf {
    let mut m = super::module::Rf::new(std);
    let mut ps: Vec<(&str, f32)> = vec![("tracer", tracer), ("env_noise", 3.0), ("rate", 0.0), ("hm", 1.0), ("hm_res", 192.0), ("hm_cpu_res", 128.0), ("hm_cpu_s", 0.5), ("cpu_cap", 50.0), ("rays_log2", 12.0)];
    if light {
        // (the office floor at settings this 2-core machine traces in ~1 s: the wedge is about
        // jobs in flight, not about the physics)
        ps.extend([("trans", 4.0), ("depth_db", 25.0), ("cpu_rays_log2", 10.0), ("refl", 3.0), ("cpu_refl", 3.0)]);
    }
    for (k, v) in ps {
        m.params_mut().set(k, v);
    }
    m.force_async();
    m.reset(std);
    m
}

fn json(sc: &SceneJ, drag: bool) -> String {
    Data { v: 1, scene: sc.clone(), drag_t: if drag { super::editor::now_unix() } else { 0.0 }, ..Default::default() }.to_json()
}

/// One random edit (what the face's tools do to the scene JSON); returns its name.
fn edit(sc: &mut SceneJ, rng: &mut Rng, next_id: &mut u32) -> &'static str {
    let (w, h) = (sc.world.w.max(10.0), sc.world.h.max(10.0));
    let n_tx = sc.ants.iter().filter(|a| a.is_tx()).count();
    let n_rx = sc.ants.len() - n_tx;
    match rng.below(9) {
        0 | 1 if !sc.ants.is_empty() => {
            let i = rng.below(sc.ants.len());
            let a = &mut sc.ants[i];
            a.pos[0] = (a.pos[0] + (rng.f() - 0.5) * 10.0).clamp(1.0, w - 1.0);
            a.pos[1] = (a.pos[1] + (rng.f() - 0.5) * 10.0).clamp(1.0, h - 1.0);
            "move antenna"
        }
        2 if !sc.ants.is_empty() => {
            let i = rng.below(sc.ants.len());
            sc.ants.remove(i);
            "delete antenna"
        }
        3 if n_tx < 3 => {
            *next_id += 1;
            sc.ants.push(AntJ { id: *next_id, role: "tx".into(), kind: "dipole".into(), pos: [1.0 + rng.f() * (w - 2.0), 1.0 + rng.f() * (h - 2.0)], feed: "b1".into(), dbm: 20.0, ..Default::default() });
            "add TX"
        }
        4 if n_rx < 5 => {
            *next_id += 1;
            sc.ants.push(AntJ { id: *next_id, role: "rx".into(), kind: if rng.below(2) == 0 { "isotropic" } else { "dipole" }.into(), pos: [1.0 + rng.f() * (w - 2.0), 1.0 + rng.f() * (h - 2.0)], out: 1 + rng.below(4) as u32, ..Default::default() });
            "add probe"
        }
        5 if !sc.walls.is_empty() => {
            let i = rng.below(sc.walls.len());
            sc.walls[i].a[0] += (rng.f() - 0.5) * 4.0;
            "move wall"
        }
        6 if !sc.walls.is_empty() => {
            let i = rng.below(sc.walls.len());
            sc.walls.remove(i);
            "delete wall"
        }
        7 if !sc.ants.is_empty() => {
            let i = rng.below(sc.ants.len());
            sc.ants[i].dbm = 5.0 + rng.f() * 25.0;
            "TX power"
        }
        _ => {
            // (a probe moved to another jack, or the TX to another feed and back)
            if let Some(a) = sc.ants.iter_mut().find(|a| !a.is_tx()) {
                a.out = 1 + (a.out % 4);
            }
            "probe jack"
        }
    }
}

/// The child's run (`RF_STRESS_CHILD` = cpu | gpu): seconds of random edits per scene, settle
/// checks; prints a line per settle and panics (non-zero exit) when a settle passes its limit.
fn child(backend: &str, secs: f64, settle_s: f64) {
    super::worker::set_synchronous(false);
    let tracer = if backend == "gpu" { 1.0 } else { 3.0 };
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let nb = r.frame_len * 2;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 2), fs: std.fs * 2.0, r: 2, data: (0..nb).map(|i| { let t = i as f32 * 0.017; C::new(t.cos(), t.sin()) * 0.1 }).collect() };
    let ex = examples();
    // (the small ghost scene, the office floor at light settings; on the software GPU here the
    // office only with RF_BENCH or RF_STRESS_ALL: ~30 s of settling)
    let scenes: Vec<(usize, bool)> = if backend == "gpu" && std::env::var_os("RF_STRESS_ALL").is_none() && !super::test_cap::bench() { vec![(0, false)] } else { vec![(0, false), (4, true)] };
    for (si, light) in scenes {
        let (name, mut sc) = ex[si].clone();
        for a in sc.ants.iter_mut().filter(|a| a.is_tx()) {
            a.feed = "b1".into();
        }
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15 ^ (si as u64 + 1) * 0x1234_5678);
        let mut next_id = 10_000u32;
        let mut m = module(&std, tracer, light);
        m.set_data(&json(&sc, false));
        // (a second module beside it, the free-space example: contention for the shared device,
        // the pool and the governor)
        let (_, sc2) = ex[1].clone();
        let mut sc2 = sc2;
        sc2.ants.iter_mut().filter(|a| a.is_tx()).for_each(|a| a.feed = "b1".into());
        let mut m2 = module(&std, tracer, false);
        m2.set_data(&json(&sc2, false));
        let t0 = Instant::now();
        let (mut f, mut ops, mut settles, mut respawns) = (0usize, 0usize, 0usize, 0usize);
        let mut worst = 0.0f64;
        let mut log: Vec<&'static str> = Vec::new();
        while t0.elapsed().as_secs_f64() < secs {
            // a burst of 3–12 edits, one every 1–4 frames (some while dragging: reduced jobs)
            let burst = 3 + rng.below(10);
            let drag = rng.below(3) == 0;
            for _ in 0..burst {
                let what = edit(&mut sc, &mut rng, &mut next_id);
                log.push(what);
                ops += 1;
                m.set_data(&json(&sc, drag));
                if rng.below(4) == 0 {
                    sc2.ants[0].pos[0] = 20.0 + rng.f() * 40.0;
                    m2.set_data(&json(&sc2, false));
                }
                for _ in 0..1 + rng.below(4) {
                    frame(&mut m, &std, &r, f, &bf);
                    frame(&mut m2, &std, &r, f, &bf);
                    f += 1;
                    std::thread::sleep(Duration::from_millis(12));
                }
                // the module removed mid-job and a new one made (the owner's "removing the module
                // and respawning it")
                if rng.below(12) == 0 {
                    drop(std::mem::replace(&mut m, module(&std, tracer, light)));
                    m.set_data(&json(&sc, false));
                    respawns += 1;
                    log.push("respawn");
                }
            }
            // settle: no edits until the newest scene's channel and heatmap are there
            let ts = Instant::now();
            loop {
                let v = frame(&mut m, &std, &r, f, &bf);
                frame(&mut m2, &std, &r, f, &bf);
                f += 1;
                let (ch, hm) = m.settled();
                if ch && hm {
                    break;
                }
                if ts.elapsed().as_secs_f64() > settle_s {
                    let tail: Vec<&str> = log.iter().rev().take(16).rev().copied().collect();
                    eprintln!("{}", super::gpu::status_text());
                    eprintln!("governor: {:?}", super::budget::gov().snap());
                    for l in super::diag::tail(40) {
                        eprintln!("  {l}");
                    }
                    panic!(
                        "WEDGED: {name} ({backend}): channel settled {ch}, heatmap settled {hm} after {:.0} s without edits (busy {}, heatmap busy {}, state {}); last edits {tail:?}",
                        ts.elapsed().as_secs_f64(),
                        v.get(super::module::vals::BUSY).copied().unwrap_or(-1.0),
                        v.get(super::module::vals::HM_BUSY).copied().unwrap_or(-1.0),
                        v.get(super::module::vals::STATE).copied().unwrap_or(-1.0)
                    );
                }
                std::thread::sleep(Duration::from_millis(15));
            }
            let dt = ts.elapsed().as_secs_f64();
            worst = worst.max(dt);
            settles += 1;
            log.clear();
        }
        let (ch2, hm2) = m2.settled();
        println!("STRESS {name} ({backend}): {ops} edits, {respawns} respawns, {settles} settles, worst settle {worst:.1} s, second module settled {ch2}/{hm2}, {:.0} s", t0.elapsed().as_secs_f64());
    }
}

/// The child entry (does nothing in a normal suite run).
#[test]
fn rf_stress_child() {
    let Some(b) = std::env::var("RF_STRESS_CHILD").ok() else { return };
    let secs = std::env::var("RF_STRESS_SECS").ok().and_then(|v| v.parse().ok()).unwrap_or(15.0);
    // (60 s: the software GPU here takes ~20 s to settle the office floor with the governor's
    // waits; a wedge never settles)
    let settle = std::env::var("RF_STRESS_SETTLE").ok().and_then(|v| v.parse().ok()).unwrap_or(60.0);
    if b == "lock" || b == "lock-legacy" {
        lock_child(b == "lock-legacy", secs);
    } else if b == "yield" || b == "yield-legacy" {
        yield_child(b == "yield-legacy");
    } else {
        child(&b, secs, settle);
    }
}

/// The wedge's mechanism directly: GPU jobs handed to the tracer pool from several threads at
/// once — three as the workers hand them (`run_gated`: the run lock taken on their own thread),
/// one as plain pool code (`Ctx::hold` on the pool: one try, else the CPU) — for `secs`; prints
/// how many ran and on what. `legacy`: every job plain pool code that blocks on the run lock
/// inside the pool, as up to v0.8.100 (it wedges: a pool thread waiting in a join runs another
/// thread's job, which waits for the lock its own stack holds).
fn lock_child(legacy: bool, secs: f64) {
    use super::gpu::{self, Choice};
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::Arc;
    gpu::LEGACY_BLOCKING.store(legacy, Ordering::Relaxed);
    let c = gpu::context(true).expect("a GPU adapter");
    let (_, sc) = examples().into_iter().nth(4).unwrap();
    let job = super::worker::Job { scene: Arc::new(sc.clone()), tracer: 2, tp: super::trace_cpu::TraceParams { rays_log2: 11, max_refl: 3, max_trans: 3, diff_order: 1, depth_db: 25.0, ..Default::default() }, ..Default::default() };
    let job = super::worker::Job { tp: super::trace_cpu::TraceParams { f_ref: job.band.fc, ..job.tp.clone() }, ..job };
    let hj = super::heatmap::HeatJob { version: 1, job: job.clone(), f_hz: job.band.fc, res: 96, cpu_res: 96, img: super::heatmap::ImgSet { q: 0, src: 0, db_lo: -150.0, db_hi: 0.0, grad: 0, wave_s: 3.0, auto: false }, rate: 5.0, cpu_s: 0.0 };
    let geo = Arc::new(super::scene::Geometry::build(&sc.geometry(&mut Vec::new())));
    let (done, on_gpu, busy) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));
    let t0 = Instant::now();
    // (legacy: one thread of channel traces and one of heatmaps, as the two workers of a module:
    // while one job holds the lock the pool's other threads steal its subtasks, and the other
    // job, injected meanwhile, is run by whichever pool thread looks for work first — the holder
    // itself, waiting in a join, is one of them)
    let kinds: Vec<usize> = if legacy { vec![0, 3] } else { vec![0, 1, 2, 3] };
    let hs: Vec<_> = kinds
        .into_iter()
        .map(|k| {
            let (c, geo, job, hj) = (c.clone(), geo.clone(), job.clone(), hj.clone());
            let (done, on_gpu, busy) = (done.clone(), on_gpu.clone(), busy.clone());
            std::thread::spawn(move || {
                let mut luts = std::collections::HashMap::new();
                let (txs, rxs) = super::worker::resolve_ants(&job, &mut luts, &mut Vec::new());
                while t0.elapsed().as_secs_f64() < secs {
                    let gated = !legacy && k < 3;
                    let (gpu_ok, was_busy) = if k == 3 {
                        let work = |ctx: Result<Arc<gpu::Ctx>, String>| {
                            let g = super::heatmap::HmGrid::for_bounds(job.scene.bounds(), 96);
                            let f = super::heatmap::field_on(ctx, &hj, &txs, &g, &g, None, &mut Vec::new());
                            (f.backend != super::gpu::Backend::Cpu, f.notes.iter().any(|n| n.contains(gpu::BUSY)))
                        };
                        super::worker::pool().install(|| work(Ok(c.clone())))
                    } else {
                        let pats: Vec<Box<dyn Fn(f64) -> super::C64 + Sync>> = txs.iter().map(|t| {
                            let (lut, az, f) = (t.lut.clone(), t.az, job.tp.f_ref);
                            Box::new(move |phi: f64| lut.eval(f, phi - az)) as Box<dyn Fn(f64) -> super::C64 + Sync>
                        }).collect();
                        let specs: Vec<super::trace_cpu::TxSpec> = txs.iter().zip(&pats).map(|(t, p)| super::trace_cpu::TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
                        let rpos: Vec<super::V2> = rxs.iter().map(|r| r.pos).collect();
                        let work = |ctx: Result<Arc<gpu::Ctx>, String>| {
                            let t = gpu::trace_on(ctx, Choice::Compute, &geo, &specs, &rpos, &job.tp, &job.tp);
                            (t.backend != super::gpu::Backend::Cpu, t.notes.iter().any(|n| n.contains(gpu::BUSY)))
                        };
                        if gated {
                            super::worker::run_gated(Some(Ok(c.clone())), None, work)
                        } else {
                            super::worker::pool().install(|| work(Ok(c.clone())))
                        }
                    };
                    done.fetch_add(1, Ordering::Relaxed);
                    on_gpu.fetch_add(gpu_ok as u64, Ordering::Relaxed);
                    busy.fetch_add(was_busy as u64, Ordering::Relaxed);
                }
            })
        })
        .collect();
    for h in hs {
        h.join().unwrap();
    }
    println!("STRESS lock ({}): {} jobs in {:.0} s, {} on the GPU, {} found it busy (CPU)", if legacy { "legacy blocking" } else { "gated" }, done.load(Ordering::Relaxed), t0.elapsed().as_secs_f64(), on_gpu.load(Ordering::Relaxed), busy.load(Ordering::Relaxed));
}

/// The wedge made deterministic (a 1-thread pool): a GPU job holds the run lock on the pool
/// while another thread hands the pool a GPU job, and the holder lets the pool run other work
/// (`rayon::yield_now`: what a pool thread waiting inside a join does). `legacy`: the holder took
/// the lock on the pool, as v0.8.100's `trace_on` / `heat_on` / `synth_pairs` did — the injected
/// job runs on the holder's thread, asks for the same lock below the frame that holds it and
/// never returns. Else the holder is a worker's job (`run_gated`): the injected job, run on its
/// stack, finds the device gated and finishes.
fn yield_child(legacy: bool) {
    use super::gpu::{self, Choice};
    use std::sync::Arc;
    gpu::LEGACY_BLOCKING.store(legacy, std::sync::atomic::Ordering::Relaxed);
    let c = gpu::context(true).expect("a GPU adapter");
    let (_, sc) = examples().into_iter().nth(2).unwrap();
    let job = super::worker::Job { scene: Arc::new(sc.clone()), tracer: 2, ..Default::default() };
    let geo = Arc::new(super::scene::Geometry::build(&sc.geometry(&mut Vec::new())));
    let mut luts = std::collections::HashMap::new();
    let (txs, rxs) = super::worker::resolve_ants(&job, &mut luts, &mut Vec::new());
    let rpos: Vec<super::V2> = rxs.iter().map(|r| r.pos).collect();
    let lut = txs[0].lut.clone();
    let (pos, az, f) = (txs[0].pos, txs[0].az, job.band.fc);
    let tp = super::trace_cpu::TraceParams { rays_log2: 10, max_refl: 2, max_trans: 2, f_ref: f, ..Default::default() };
    // the injected job: a channel trace as plain pool code
    let inject = {
        let (c, geo, rpos, tp, lut) = (c.clone(), geo.clone(), rpos.clone(), tp.clone(), lut.clone());
        move || {
            let (c, geo, rpos, tp, lut) = (c.clone(), geo.clone(), rpos.clone(), tp.clone(), lut.clone());
            std::thread::spawn(move || {
                super::worker::pool().install(move || {
                    let pat = move |phi: f64| lut.eval(f, phi - az);
                    let specs = [super::trace_cpu::TxSpec { pos, pat: &pat }];
                    gpu::trace_on(Ok(c.clone()), Choice::Compute, &geo, &specs, &rpos, &tp, &tp).backend
                })
            })
        }
    };
    let body = |inject: &dyn Fn() -> std::thread::JoinHandle<gpu::Backend>| -> std::thread::JoinHandle<gpu::Backend> {
        let h = inject();
        // (the injected job reaches the pool's queue)
        std::thread::sleep(Duration::from_millis(300));
        let t0 = Instant::now();
        while !h.is_finished() && t0.elapsed().as_secs_f64() < 20.0 {
            rayon::yield_now();
            std::thread::sleep(Duration::from_millis(5));
        }
        h
    };
    let h = if legacy {
        // v0.8.100: the holder took the lock on the pool
        super::worker::pool().install(|| {
            let _g = c.hold().expect("the lock");
            body(&inject)
        })
    } else {
        super::worker::run_gated(Some(Ok(c.clone())), None, |_ctx| body(&inject))
    };
    let b = h.join().unwrap();
    println!("STRESS yield ({}): the injected job finished on {:?}", if legacy { "legacy blocking" } else { "gated" }, b);
}

/// Run the child for `backend` with a 4-thread tracer pool; kill it at `limit_s` (wedged).
fn parent(test: &'static str, backend: &str, secs: f64, limit_s: f64) {
    if let Err(e) = run_child(test, backend, secs, limit_s) {
        panic!("{e}");
    }
}

/// `parent`'s run: Err(why) when the child failed or was killed at `limit_s`.
fn run_child(test: &'static str, backend: &str, secs: f64, limit_s: f64) -> Result<String, String> {
    run_child_on(test, backend, secs, limit_s, 4)
}

/// `run_child` with a tracer pool of `threads`.
fn run_child_on(test: &'static str, backend: &str, secs: f64, limit_s: f64, threads: usize) -> Result<String, String> {
    use std::io::Read;
    let exe = std::env::current_exe().unwrap();
    let mut ch = std::process::Command::new(exe)
        .args(["--exact", "rf::tests_p8::rf_stress_child", "--nocapture", "--test-threads", "1"])
        .env("RF_STRESS_CHILD", backend)
        .env("RF_STRESS_SECS", format!("{secs}"))
        .env("RF_POOL_THREADS", format!("{threads}"))
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .expect("child test process");
    let mut so = ch.stdout.take().unwrap();
    let mut se = ch.stderr.take().unwrap();
    let ro = std::thread::spawn(move || {
        let mut s = String::new();
        let _ = so.read_to_string(&mut s);
        s
    });
    let re = std::thread::spawn(move || {
        let mut s = String::new();
        let _ = se.read_to_string(&mut s);
        s
    });
    let t0 = Instant::now();
    let status = loop {
        if let Some(st) = ch.try_wait().unwrap() {
            break Some(st);
        }
        if t0.elapsed().as_secs_f64() > limit_s {
            let _ = ch.kill();
            let _ = ch.wait();
            break None;
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    let (out, err) = (ro.join().unwrap_or_default(), re.join().unwrap_or_default());
    let keep = |s: &str| s.lines().filter(|l| !l.trim().is_empty() && !l.starts_with("running ") && !l.starts_with("test result")).collect::<Vec<_>>().join("\n");
    eprintln!("{test} child ({backend}, {:.0} s):\n{}\n{}", t0.elapsed().as_secs_f64(), keep(&out), keep(&err));
    match status {
        None => Err(format!("{test}: the child did not finish within {limit_s:.0} s: the RF workers wedged")),
        Some(st) if st.success() && out.contains("STRESS") => Ok(out),
        Some(st) => Err(format!("{test}: the child failed ({st})")),
    }
}

/// The run lock is never waited for on the tracer pool. Deterministically (1-thread pool): a
/// job holding the device lets the pool run another thread's GPU job on its own stack — the
/// v0.8.100 locking wedges (the child is killed), the gate finishes. `RF_BENCH=1` then also hands
/// a 4-thread pool GPU jobs from four threads at once for 10 s: all finish (the gated ones on the
/// GPU). `RF_BENCH=1` also runs
/// the v0.8.100 locking (`LEGACY_BLOCKING`) and reports whether it wedged (it is expected to:
/// that is the bug; not asserted, a race).
#[test]
fn rf_pool_jobs_never_wait_on_the_run_lock() {
    let _cap = super::test_cap::Cap::exclusive("rf_pool_jobs_never_wait_on_the_run_lock", 150.0);
    if super::gpu::context(true).is_err() {
        eprintln!("rf_pool_jobs_never_wait_on_the_run_lock: skipped (no GPU adapter)");
        return;
    }
    // deterministic (a 1-thread pool, the holder yields to the pool): v0.8.100's locking wedges,
    // the gate does not
    let legacy = run_child_on("rf_pool_jobs_never_wait_on_the_run_lock (v0.8.100 locking)", "yield-legacy", 0.0, 10.0, 1);
    assert!(legacy.is_err(), "v0.8.100's locking did not wedge: the reproduction is broken ({legacy:?})");
    let fixed = run_child_on("rf_pool_jobs_never_wait_on_the_run_lock (gated)", "yield", 0.0, 60.0, 1).unwrap_or_else(|e| panic!("{e}"));
    assert!(fixed.contains("finished on"), "{fixed}");
    if !super::test_cap::bench() && std::env::var_os("RF_P8_LEGACY").is_none() {
        return;
    }
    let out = run_child("rf_pool_jobs_never_wait_on_the_run_lock", "lock", 10.0, 90.0).unwrap_or_else(|e| panic!("{e}"));
    let line = out.lines().find_map(|l| l.find("STRESS lock").map(|i| l[i..].to_string())).unwrap_or_default();
    let n = |key: &str| -> u64 { line.split(", ").find(|p| p.contains(key)).and_then(|p| p.split_whitespace().find_map(|w| w.parse().ok())).unwrap_or(0) };
    let (jobs, gpu) = (line.split_whitespace().nth(3).and_then(|w| w.parse::<u64>().ok()).unwrap_or(0), n("on the GPU"));
    assert!(jobs >= 4, "too few jobs ran: {line}");
    assert!(gpu * 2 >= jobs, "the gated jobs should run on the GPU: {line}");
    if super::test_cap::bench() || std::env::var_os("RF_P8_LEGACY").is_some() {
        match run_child("rf_pool_jobs_never_wait_on_the_run_lock (legacy)", "lock-legacy", 30.0, 90.0) {
            Ok(o) => eprintln!("v0.8.100 locking did not wedge this time: {}", o.lines().find_map(|l| l.find("STRESS").map(|i| &l[i..])).unwrap_or_default()),
            Err(e) => eprintln!("v0.8.100 locking: {e}"),
        }
    }
}

/// The watchdog (DECISIONS 28x): a channel job that hangs past the module's `job_limit` (10 s,
/// its least) is abandoned and logged with its stage; the module starts a new worker, its face
/// says so, and the next scene's channel and heatmap come as usual.
#[test]
fn rf_watchdog_abandons_a_stuck_job_and_recovers() {
    let cap = super::test_cap::Cap::new("rf_watchdog_abandons_a_stuck_job_and_recovers", 90.0);
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let nb = r.frame_len * 2;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 2), fs: std.fs * 2.0, r: 2, data: vec![C::new(0.01, 0.0); nb] };
    let (_, mut sc) = examples().into_iter().nth(1).unwrap();
    sc.ants.iter_mut().filter(|a| a.is_tx()).for_each(|a| a.feed = "b1".into());
    let mut m = module(&std, 3.0, false);
    m.params_mut().set("job_limit", 10.0);
    let a0 = super::diag::ABANDONED.load(std::sync::atomic::Ordering::Relaxed);
    // a job that hangs (the test hook: world width 777.25 m)
    let mut hang = sc.clone();
    hang.world.w = 777.25;
    m.set_data(&json(&hang, false));
    let t0 = Instant::now();
    let mut f = 0;
    let mut fault = 0.0f32;
    while t0.elapsed().as_secs_f64() < 30.0 {
        let v = frame(&mut m, &std, &r, f, &bf);
        f += 1;
        fault = fault.max(v.get(super::module::vals::FAULT).copied().unwrap_or(0.0));
        if fault >= 1.5 {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
        cap.check("waiting for the watchdog");
    }
    let t_ab = t0.elapsed().as_secs_f64();
    assert!(fault >= 1.5, "no abandonment on the face after {t_ab:.0} s");
    assert!(t_ab >= 9.5 && t_ab < 15.0, "abandoned after {t_ab:.1} s (limit 10 s)");
    assert!(super::diag::ABANDONED.load(std::sync::atomic::Ordering::Relaxed) > a0);
    let tail = super::diag::tail(RING_TAIL).join("\n");
    // (the log names the job and the stage it hung in)
    assert!(tail.contains("watchdog") && tail.contains("channel v") && tail.contains("resolve"), "the log: {tail}");
    // the stuck thread is released later (as a hang that ends): its result must be dropped
    super::worker::TEST_RELEASE.store(true, std::sync::atomic::Ordering::Relaxed);
    // the next scene works with the new worker
    m.set_data(&json(&sc, false));
    let t1 = Instant::now();
    loop {
        frame(&mut m, &std, &r, f, &bf);
        f += 1;
        if m.settled() == (true, true) && m.channel().is_some_and(|c| c.stats.paths > 0) {
            break;
        }
        assert!(t1.elapsed().as_secs_f64() < 30.0, "no channel after the recovery");
        std::thread::sleep(Duration::from_millis(20));
    }
    eprintln!("abandoned after {t_ab:.1} s; recovered (channel and heatmap of the next scene) {:.1} s later", t1.elapsed().as_secs_f64());
    m.quiesce_for_test(30.0);
    // (the hung job has seen the release by now: it polls every 20 ms)
    std::thread::sleep(Duration::from_millis(200));
    super::worker::TEST_RELEASE.store(false, std::sync::atomic::Ordering::Relaxed);
}

const RING_TAIL: usize = 60;

/// A job that panics: the worker survives (the panic caught, logged, the face says "a job
/// failed"), and the next scene's channel comes.
#[test]
fn rf_worker_survives_a_panicking_job() {
    let cap = super::test_cap::Cap::new("rf_worker_survives_a_panicking_job", 60.0);
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let nb = r.frame_len * 2;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 2), fs: std.fs * 2.0, r: 2, data: vec![C::new(0.01, 0.0); nb] };
    let (_, mut sc) = examples().into_iter().nth(1).unwrap();
    sc.ants.iter_mut().filter(|a| a.is_tx()).for_each(|a| a.feed = "b1".into());
    let mut m = module(&std, 3.0, false);
    let mut bad = sc.clone();
    bad.world.w = 778.25;
    m.set_data(&json(&bad, false));
    let mut f = 0;
    let mut fault = 0.0f32;
    let t0 = Instant::now();
    while fault < 0.5 {
        let v = frame(&mut m, &std, &r, f, &bf);
        f += 1;
        fault = v.get(super::module::vals::FAULT).copied().unwrap_or(0.0);
        assert!(t0.elapsed().as_secs_f64() < 20.0, "no fault shown");
        std::thread::sleep(Duration::from_millis(20));
        cap.check("the panic");
    }
    assert!(fault < 1.5, "a panic is a failed job, not an abandoned one");
    m.set_data(&json(&sc, false));
    let t1 = Instant::now();
    loop {
        frame(&mut m, &std, &r, f, &bf);
        f += 1;
        if m.settled() == (true, true) && m.channel().is_some_and(|c| c.stats.paths > 0) {
            break;
        }
        assert!(t1.elapsed().as_secs_f64() < 20.0, "the worker died with the panic");
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(super::diag::tail(RING_TAIL).iter().any(|l| l.contains("panicked")));
    m.quiesce_for_test(30.0);
}

/// A device whose run lock a panicked job poisoned still traces (the lock is taken over), on a
/// test thread and through a worker's gate (a private device: the shared one stays clean).
#[test]
fn rf_poisoned_run_lock_is_recovered() {
    let _cap = super::test_cap::Cap::new("rf_poisoned_run_lock_is_recovered", 120.0);
    use super::gpu::{self, Choice, Ctx};
    use std::sync::Arc;
    let c = match Ctx::create(true) {
        Ok(c) => Arc::new(c),
        Err(e) => {
            eprintln!("rf_poisoned_run_lock_is_recovered: skipped ({e})");
            return;
        }
    };
    let c2 = c.clone();
    let _ = std::thread::spawn(move || {
        let _g = c2.run.lock().unwrap();
        panic!("test: a job panics holding the run lock");
    })
    .join();
    assert!(c.run.is_poisoned());
    let (_, sc) = examples().into_iter().nth(2).unwrap();
    let job = super::worker::Job { scene: Arc::new(sc.clone()), tracer: 2, ..Default::default() };
    let geo = super::scene::Geometry::build(&sc.geometry(&mut Vec::new()));
    let mut luts = std::collections::HashMap::new();
    let (txs, rxs) = super::worker::resolve_ants(&job, &mut luts, &mut Vec::new());
    let pats: Vec<Box<dyn Fn(f64) -> super::C64 + Sync>> = txs.iter().map(|t| {
        let (lut, az, f) = (t.lut.clone(), t.az, job.band.fc);
        Box::new(move |phi: f64| lut.eval(f, phi - az)) as Box<dyn Fn(f64) -> super::C64 + Sync>
    }).collect();
    let specs: Vec<super::trace_cpu::TxSpec> = txs.iter().zip(&pats).map(|(t, p)| super::trace_cpu::TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let rpos: Vec<super::V2> = rxs.iter().map(|r| r.pos).collect();
    let tp = super::trace_cpu::TraceParams { rays_log2: 10, max_refl: 2, max_trans: 2, f_ref: job.band.fc, ..Default::default() };
    let t = gpu::trace_on(Ok(c.clone()), Choice::Compute, &geo, &specs, &rpos, &tp, &tp);
    assert_eq!(t.backend, gpu::Backend::Compute, "test thread: {:?}", t.notes);
    let t = super::worker::run_gated(Some(Ok(c.clone())), None, |ctx| gpu::trace_on(ctx, Choice::Compute, &geo, &specs, &rpos, &tp, &tp));
    assert_eq!(t.backend, gpu::Backend::Compute, "through the gate: {:?}", t.notes);
    assert!(!t.out.paths.is_empty());
}

/// The engine side takes the whole CPU cap for good (the bucket never fills): a channel traced
/// reduced is still traced again at full quality, at most `REDO_MAX_S` after the edits stop, and
/// the heatmap — which yields to that redo — updates after it (before P8: neither, for ever: the
/// redo waited for a bucket that never filled, the heatmap for the redo).
#[test]
fn rf_redo_runs_when_the_engine_takes_the_cap() {
    let cap = super::test_cap::Cap::exclusive("rf_redo_runs_when_the_engine_takes_the_cap", 120.0);
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let nb = r.frame_len * 2;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 2), fs: std.fs * 2.0, r: 2, data: vec![C::new(0.01, 0.0); nb] };
    let (_, mut sc) = examples().into_iter().nth(4).unwrap();
    sc.ants.iter_mut().filter(|a| a.is_tx()).for_each(|a| a.feed = "b1".into());
    super::budget::gov().reset_for_test();
    let mut m = module(&std, 3.0, true);
    m.params_mut().set("cpu_cap", 25.0);
    m.set_data(&json(&sc, false));
    let g = super::budget::gov();
    let cores = super::budget::cores() as f64;
    let mut f = 0;
    // one frame; with `load` the engine side "takes" twice the cap meanwhile
    let step = |m: &mut super::module::Rf, f: &mut usize, load: bool| {
        let t = Instant::now();
        frame(m, &std, &r, *f, &bf);
        *f += 1;
        std::thread::sleep(Duration::from_millis(30));
        if load {
            g.add_engine_ns((2.0 * 0.25 * cores * t.elapsed().as_secs_f64() * 1e9) as u64);
        }
    };
    // settled without the load (the channel's cost measured)
    let t0 = Instant::now();
    while m.settled() != (true, true) {
        step(&mut m, &mut f, false);
        assert!(t0.elapsed().as_secs_f64() < 40.0, "no first channel / heatmap");
        cap.check("settling");
    }
    // the load on, an edit every 1.2 s for 5 s: each channel job waits its 2.5 s for a bucket that
    // stays empty and is then traced reduced
    let t1 = Instant::now();
    let mut levels = Vec::new();
    let mut last = Instant::now() - Duration::from_secs(10);
    while t1.elapsed().as_secs_f64() < 5.0 {
        if last.elapsed().as_secs_f64() >= 1.2 {
            sc.ants[0].pos[0] += 0.5;
            m.set_data(&json(&sc, false));
            last = Instant::now();
        }
        step(&mut m, &mut f, true);
        if let Some(c) = m.channel() {
            if levels.last().is_none_or(|l: &(u64, u32)| l.0 != c.serial) {
                levels.push((c.serial, c.stats.gov));
            }
        }
        cap.check("the edits");
    }
    // the edits stop (the load stays): the redo — after it the channel is no longer pending, so
    // the heatmap goes on (its own budget wait is P7's, ≤ 20 s: waited for with RF_BENCH)
    let t2 = Instant::now();
    let (mut t_full, mut t_hm) = (None, None);
    let want_hm = super::test_cap::bench();
    while t2.elapsed().as_secs_f64() < 45.0 && (t_full.is_none() || (want_hm && t_hm.is_none())) {
        step(&mut m, &mut f, true);
        if t_full.is_none() && m.channel().is_some_and(|c| c.stats.gov == 0) && m.settled().0 && !m.channel_pending() {
            t_full = Some(t2.elapsed().as_secs_f64());
        }
        if t_full.is_some() && m.settled() == (true, true) {
            t_hm = Some(t2.elapsed().as_secs_f64());
        }
        cap.check("waiting for the redo");
    }
    m.quiesce_for_test(60.0);
    let snap = g.snap();
    eprintln!("engine side at 2× the cap: channel levels during the edits {:?}; full quality {t_full:?} s and the heatmap {t_hm:?} s after the last edit (bucket {:.2} CPU-s, floor {:.2})", levels.iter().map(|l| l.1).collect::<Vec<_>>(), snap.tok_s, -super::budget::DEBT_MAX_S * snap.rho);
    g.reset_for_test();
    assert!(snap.tok_s >= -super::budget::DEBT_MAX_S * snap.rho - 1e-6, "the debt is bounded");
    assert!(levels.iter().any(|l| l.1 > 0), "never reduced: the test did not reach the redo");
    let tf = t_full.expect("no full-quality channel with the engine side over the cap");
    assert!(tf < super::budget::CH_WAIT_S + super::budget::CONT_S + super::budget::REDO_MAX_S + 20.0, "the redo came {tf:.1} s after the edits");
    assert!(!want_hm || t_hm.is_some(), "no heatmap after the redo");
}

/// (Task: the modulators on the face) A modulator's settings change the feed, not the scene: its
/// modulation, level, deviation … send no new channel job at all; its carrier sends one (the
/// paths' levels are at the carrier, and a TX on an automatic design frequency is the antenna for
/// that carrier) that keeps the traced paths (`Stats::traced` false) — and the overlay's carrier
/// is the new one at once. CPU tracer, a dipole TX on Video 1 (auto f0) and an explicit-f0 one.
#[test]
fn rf_modulator_changes_do_not_retrace() {
    let cap = super::test_cap::Cap::new("rf_modulator_changes_do_not_retrace", 60.0);
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let nb = r.frame_len * 2;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 2), fs: std.fs * 2.0, r: 2, data: vec![C::new(0.01, 0.0); nb] };
    for f0 in [0.0, 60.0] {
        let (_, mut sc) = examples().into_iter().nth(2).unwrap();
        sc.ants[0].f0 = f0;
        let mut m = module(&std, 3.0, false);
        m.params_mut().set("hm", 0.0);
        m.set_data(&json(&sc, false));
        let mut f = 0;
        let settle = |m: &mut super::module::Rf, f: &mut usize, what: &str| {
            let t0 = Instant::now();
            loop {
                frame(m, &std, &r, *f, &bf);
                *f += 1;
                if m.settled().0 {
                    break;
                }
                assert!(t0.elapsed().as_secs_f64() < 20.0, "{what}: no channel");
                std::thread::sleep(Duration::from_millis(10));
                cap.check(what);
            }
        };
        settle(&mut m, &mut f, "the first channel");
        let s0 = m.channel().unwrap().clone();
        assert!(s0.stats.traced && s0.stats.paths > 0);
        // modulation, level, deviation, sound: no new job
        for (k, v) in [("v1_mod", 2.0), ("v1_db", -6.0), ("v1_dev", 6.0), ("v1_snd", 1.0)] {
            m.params_mut().set(k, v);
            for _ in 0..3 {
                frame(&mut m, &std, &r, f, &bf);
                f += 1;
            }
            assert_eq!(m.channel().unwrap().serial, s0.serial, "{k}: a new channel job");
        }
        // the carrier: a new set, the paths kept, the overlay at the new carrier
        let off = 7.25f32;
        m.params_mut().set("v1_f", off);
        frame(&mut m, &std, &r, f, &bf);
        f += 1;
        settle(&mut m, &mut f, "the carrier's channel");
        let s1 = m.channel().unwrap().clone();
        assert_ne!(s1.serial, s0.serial);
        assert!(!s1.stats.traced, "f0 {f0}: the carrier re-traced the scene");
        assert_eq!(s1.stats.paths, s0.stats.paths);
        let want = s1.band.fc - 0.5 * s1.band.fs + off as f64 * 1e6;
        let fc = s1.ov.pairs[0].f_hz;
        assert!((fc - want).abs() < 1.0, "the overlay's carrier {fc} vs {want}");
        eprintln!("f0 {f0}: carrier → {:.2} MHz: new set without a trace; direct path {:.2} → {:.2} dBm", want * 1e-6, s0.ov.pairs[0].paths[0].dbm, s1.ov.pairs[0].paths[0].dbm);
        m.quiesce_for_test(30.0);
    }
}

/// CPU tracer: random edits while jobs are in flight never leave the channel or the heatmap
/// unfinished; a module removed mid-job and a new one made works at once.
#[test]
fn rf_stress_edits_mid_job_cpu() {
    let _cap = super::test_cap::Cap::exclusive("rf_stress_edits_mid_job_cpu", 200.0);
    let secs = if super::test_cap::bench() { 120.0 } else { 5.0 };
    parent("rf_stress_edits_mid_job_cpu", "cpu", secs, 2.0 * secs + 150.0);
}

/// The same on a forced GPU backend (here lavapipe; the owner's case is Auto on an RTX card:
/// the same shared device, run lock and tracer pool).
#[test]
fn rf_stress_edits_mid_job_gpu() {
    let _cap = super::test_cap::Cap::exclusive("rf_stress_edits_mid_job_gpu", 200.0);
    if super::gpu::context(true).is_err() {
        eprintln!("rf_stress_edits_mid_job_gpu: skipped (no GPU adapter)");
        return;
    }
    let secs = if super::test_cap::bench() { 120.0 } else { 5.0 };
    parent("rf_stress_edits_mid_job_gpu", "gpu", secs, 2.0 * secs + 150.0);
}
