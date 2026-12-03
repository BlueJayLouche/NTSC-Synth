//! P9 tests: the performance pass (behaviour-preserving: same channels, same heatmaps, only
//! faster). By hand (ignored):
//!
//! * `rf_p9_dump` — the channel sets (H per pair, the noise amplitudes, the overlay's paths)
//!   and the CPU heatmaps (raw field per TX and cell, cover counts, the image) of the office
//!   floor, the two-element array and the parabolic dish at the module's defaults, written as
//!   raw little-endian files into `RF_P9_DUMP` (a directory): built from two trees (before /
//!   after a change), the files are compared byte by byte or by their largest deviation. The
//!   heatmap grid is fixed (no time budget: `cpu_s` 0) so the image cannot depend on timing.
//!   Without `RF_P9_DUMP` it only checks the ghost scene's pair is finite (quick).
//! * `rf_p9_bench` — per scene the channel's and the CPU heatmap's update at the module's
//!   defaults (wall time and the tracer pool's CPU time, the trace's stages). `RF_BENCH=1`: the
//!   office floor, the array and the dish; else the ghost scene only.
//! * `rf_p9_edit_latency` (`RF_BENCH=1`, else returns) — the module as in the app (asynchronous
//!   workers, the governor): the office floor loaded and settled, then single edits (the TX moved
//!   0.5 m); per edit the time to the new channel at full quality and to the heatmap drawn after
//!   it at full quality.

use super::channel::{Band, TimeLimit};
use super::heatmap::{HeatCache, HeatJob, ImgSet};
use super::scene_json::{examples, Data, SceneJ};
use super::trace_cpu::TraceParams;
use super::worker::{compute_once, Job};
use crate::patch::band::BandFrame;
use crate::patch::{Io, Module, Raster as PRaster};
use crate::standard::{Standard, System};
use rustfft::num_complex::Complex32 as C;
use std::io::Write;
use std::sync::Arc;

/// The channel job and the heatmap job the module sends for `sc` at its default parameters
/// (NTSC; the module's own job building in `module::process`, read from its `ParamSet`; CPU
/// tracer; synchronous). `cpu_res`: the CPU heatmap's cells across, with no time budget (a grid
/// that does not depend on the machine's speed).
fn default_jobs(sc: &SceneJ, cpu_res: usize) -> (Job, HeatJob) {
    use crate::patch::modules::sdr::{key, R_CHOICES};
    let std = Standard::new(System::NtscM);
    let m = super::module::Rf::new(&std);
    let p = m.params();
    let g = |k: &str| p.get(k);
    let gi = |k: &str| g(k).round().max(0.0) as usize;
    let r = R_CHOICES[p.idx("rate").min(2)];
    let fs = std.fs * r as f64;
    let band = Band::from_start(g("start") as f64 * 1e6, fs);
    let fband = |mhz: f32| -> f64 { ((mhz as f64 * 1e6).clamp(0.0, fs) - fs * 0.5) / fs };
    let mut feed_hz = [0.0f64; 8];
    for k in 0..super::module::NV {
        feed_hz[k] = band.fc + fband(g(key("v", k + 1, "f"))) * fs;
    }
    for k in 0..super::module::NA {
        feed_hz[super::module::NV + k] = band.fc + fband(g(key("a", k + 1, "f"))) * fs;
    }
    let tp = TraceParams {
        rays_log2: gi("rays_log2") as u32,
        max_refl: gi("refl") as u32,
        max_trans: gi("trans") as u32,
        diff_order: gi("diff") as u32,
        diff_rays_log2: gi("diff_rays_log2") as u32,
        cutoff_db: g("cutoff") as f64,
        f_ref: band.fc,
        po_rays_log2: gi("po_rays_log2") as u32,
        depth_db: g("depth_db") as f64,
        graze: g("graze") >= 0.5,
        ..TraceParams::default()
    };
    let tl = TimeLimit { ir_us: g("ir_us") as f64, pre: gi("pre_taps").clamp(1, 4096), ..TimeLimit::default() };
    let job = Job {
        version: 1,
        scene: Arc::new(sc.clone()),
        band,
        tp,
        // (the CPU reference: Auto here, without a hardware GPU; `RF_P9_TRACER` another backend)
        tracer: std::env::var("RF_P9_TRACER").ok().and_then(|s| s.parse().ok()).unwrap_or(3),
        cpu_rays_log2: gi("cpu_rays_log2") as u32,
        cpu_refl: gi("cpu_refl") as u32,
        tl,
        cal_m: g("cal_m") as f64,
        env: gi("env_noise"),
        feed_hz,
        reduced: false,
        sync: true,
        cpu_cap: (g("cpu_cap") as f64 * 0.01).clamp(0.01, 1.0),
    };
    let f_hz = super::heatmap::hm_freq(&band, g("hm_f") as f64);
    let img = ImgSet { q: gi("hm_q"), src: gi("hm_src"), db_lo: g("hm_db_lo") as f64, db_hi: (g("hm_db_hi") as f64).max(g("hm_db_lo") as f64 + 1.0), grad: gi("hm_grad").min(255) as u8, wave_s: g("hm_wave_s") as f64, auto: gi("hm_range") == 1 };
    let hj = HeatJob { version: 1, job: job.clone(), f_hz, res: gi("hm_res").clamp(16, 4096), cpu_res, img, rate: g("hm_rate") as f64, cpu_s: 0.0 };
    (job, hj)
}

fn put(dir: &str, name: &str, bytes: &[u8]) {
    let mut f = std::fs::File::create(format!("{dir}/{name}")).unwrap();
    f.write_all(bytes).unwrap();
}

fn f32s(v: impl Iterator<Item = f32>) -> Vec<u8> {
    v.flat_map(|x| x.to_le_bytes()).collect()
}

/// The scenes of the dump and the bench: (tag, scene, CPU heatmap cells across).
fn scenes() -> Vec<(&'static str, SceneJ, usize)> {
    let ex = examples();
    vec![("office", ex[4].1.clone(), 64), ("array", ex[5].1.clone(), 128), ("dish", ex[6].1.clone(), 128), ("ghost", ex[0].1.clone(), 256)]
}

#[test]
#[ignore]
fn rf_p9_dump() {
    let cap = super::test_cap::Cap::new("rf_p9_dump", 280.0);
    let Some(dir) = std::env::var_os("RF_P9_DUMP").map(|d| d.to_string_lossy().into_owned()) else {
        // (quick: the ghost scene's channel is finite)
        let (j, _) = default_jobs(&examples()[0].1, 64);
        let cs = super::worker::pool().install(|| compute_once(&j));
        assert!(!cs.pairs.is_empty() && cs.pairs.iter().all(|p| p.h.iter().all(|v| v.re.is_finite() && v.im.is_finite())));
        return;
    };
    std::fs::create_dir_all(&dir).unwrap();
    let mut summary = String::new();
    for (tag, sc, cpu_res) in scenes() {
        let (j, hj) = default_jobs(&sc, cpu_res);
        let cs = super::worker::pool().install(|| compute_once(&j));
        for p in &cs.pairs {
            put(&dir, &format!("{tag}_h_{}_{}.f32", p.out, p.feed), &f32s(p.h.iter().flat_map(|v| [v.re, v.im])));
        }
        for (o, nz) in cs.noise.iter().enumerate() {
            if let Some(v) = nz {
                put(&dir, &format!("{tag}_noise_{o}.f32"), &f32s(v.iter().copied()));
            }
        }
        // (the overlay: every pair's strongest paths, |H| and the power-delay profile)
        let mut ov = Vec::new();
        for pv in &cs.ov.pairs {
            ov.extend(f32s([pv.n_paths as f32, pv.paths.len() as f32].into_iter()));
            for p in &pv.paths {
                ov.extend(f32s([p.dbm, p.ns, p.n_refl as f32, p.n_diff as f32, p.n_trans as f32, p.po as u8 as f32].into_iter()));
                ov.extend(f32s(p.pts.iter().flat_map(|q| [q[0], q[1]])));
            }
            ov.extend(f32s(pv.h_db.iter().copied()));
            ov.extend(f32s(pv.pdp_db.iter().copied()));
        }
        put(&dir, &format!("{tag}_ov.f32"), &ov);
        summary += &format!("{tag}: channel {} paths, {} dropped, {} pairs, L {}, N {}, noise {:?}\n", cs.stats.paths, cs.stats.dropped, cs.pairs.len(), cs.l, cs.n, cs.noise_dbm);
        cap.check(tag);
        if std::env::var_os("RF_P9_NO_HM").is_some() {
            continue;
        }
        let mut cache = HeatCache::default();
        let im = super::worker::pool().install(|| super::heatmap::compute_heat(&hj, &mut cache));
        let f = cache.field_for_test().unwrap();
        for (t, e) in f.raster.e.iter().enumerate() {
            put(&dir, &format!("{tag}_hm_e{t}.f32"), &f32s(e.iter().flat_map(|v| [v[0], v[1]])));
            put(&dir, &format!("{tag}_hm_cov{t}.u16"), &f.raster.cover[t].iter().flat_map(|c| c.to_le_bytes()).collect::<Vec<u8>>());
        }
        put(&dir, &format!("{tag}_img_db.f32"), &f32s(im.db.iter().copied()));
        put(&dir, &format!("{tag}_img_rgba.u8"), &im.rgba.iter().flat_map(|p| *p).collect::<Vec<u8>>());
        summary += &format!("{tag}: heatmap {}×{}, {} quads, {} frags, work {:.0}\n", im.w, im.h, f.raster.quads, f.raster.frags, f.raster.work);
        cap.check(tag);
    }
    put(&dir, "summary.txt", summary.as_bytes());
    eprint!("{summary}");
}

/// Pool CPU seconds and wall seconds of `f` on the tracer pool.
fn timed_pool<T: Send>(f: impl FnOnce() -> T + Send) -> (T, f64, f64) {
    let c0 = super::budget::pool_cpu_ns();
    let t0 = std::time::Instant::now();
    let r = super::worker::pool().install(f);
    let wall = t0.elapsed().as_secs_f64();
    let cpu = match (c0, super::budget::pool_cpu_ns()) {
        (Some(a), Some(b)) => (b - a) as f64 * 1e-9,
        _ => wall * super::worker::pool().current_num_threads() as f64,
    };
    (r, cpu, wall)
}

#[test]
#[ignore]
fn rf_p9_bench() {
    let cap = super::test_cap::Cap::exclusive("rf_p9_bench", 280.0);
    let keep: Vec<_> = if super::test_cap::bench() { scenes().into_iter().take(3).collect() } else { scenes().into_iter().skip(3).collect() };
    let reps = std::env::var("RF_P9_REPS").ok().and_then(|s| s.parse().ok()).unwrap_or(1usize);
    for (tag, sc, cpu_res) in keep {
        let (j, mut hj) = default_jobs(&sc, cpu_res);
        for rep in 0..reps {
            let (cs, cpu, wall) = timed_pool(|| compute_once(&j));
            // (the trace's stages: the same trace again, alone)
            let geo = super::scene::Geometry::build(&j.scene.geometry_band(j.band.fc + 0.5 * j.band.fs, &mut Vec::new()));
            let mut luts = std::collections::HashMap::new();
            let (txs, rxs) = super::worker::resolve_ants(&j, &mut luts, &mut Vec::new());
            let pats: Vec<Box<dyn Fn(f64) -> super::C64 + Sync>> = txs.iter().map(|t| {
                let (lut, az, f) = (t.lut.clone(), t.az, j.tp.f_ref);
                Box::new(move |phi: f64| lut.eval(f, phi - az)) as Box<dyn Fn(f64) -> super::C64 + Sync>
            }).collect();
            let specs: Vec<super::trace_cpu::TxSpec> = txs.iter().zip(&pats).map(|(t, p)| super::trace_cpu::TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
            let rpos: Vec<super::V2> = rxs.iter().map(|r| r.pos).collect();
            let tp_cpu = TraceParams { rays_log2: j.tp.rays_log2.min(j.cpu_rays_log2), max_refl: j.tp.max_refl.min(j.cpu_refl), ..j.tp.clone() };
            let (out, tcpu, twall) = timed_pool(|| super::trace_cpu::trace(&geo, &specs, &rpos, &tp_cpu));
            let s = &out.stats;
            // (how much the paths' reflection / transmission events repeat: (prim, |cos θ|))
            {
                let (mut n_r, mut n_t, mut n_d) = (0usize, 0usize, 0usize);
                let mut ur = std::collections::HashSet::new();
                let mut ut = std::collections::HashSet::new();
                for p in &out.paths {
                    for e in &p.ev {
                        match *e {
                            super::trace_cpu::Ev::R { prim, cos } => {
                                n_r += 1;
                                ur.insert((prim, cos.to_bits()));
                            }
                            super::trace_cpu::Ev::D { .. } => n_d += 1,
                            _ => {}
                        }
                    }
                    for &(prim, cos) in &p.trans {
                        n_t += 1;
                        ut.insert((prim, cos.to_bits()));
                    }
                }
                let grids: Vec<usize> = txs.iter().flat_map(|t| rxs.iter().map(move |r| j.band.grid(&[&t.lut, &r.lut]).len())).collect();
                let incs: Vec<usize> = out.trees.iter().filter(|t| matches!(t.root, super::trace_cpu::Root::Vertex { .. })).map(|t| t.incident.len()).collect();
                eprintln!("{tag}: events R {n_r} ({} unique), T {n_t} ({} unique), D {n_d}; pair grids {grids:?}; incident fields per fan {incs:?}", ur.len(), ut.len());
            }
            eprintln!(
                "{tag} #{rep}: channel {wall:.3} s wall, {cpu:.2} CPU-s (trace {:.0} ms, C_p + H + taps {:.0} ms), {} paths | trace alone {twall:.3} s, {tcpu:.2} CPU-s: sbr {:.0}, refine {:.0}, diff {:.0} (fans {:.0}), po {:.0} ms; {} records, {} fans",
                cs.stats.ms_trace, cs.stats.ms_channel, cs.stats.paths, s.ms_sbr, s.ms_refine, s.ms_diff, s.ms_fans, s.ms_po, s.records, s.fans
            );
            cap.check(tag);
            // the heatmap at the module's defaults (CPU budget hm_cpu_s), and on the fixed grid
            let std = Standard::new(System::NtscM);
            let m = super::module::Rf::new(&std);
            hj.cpu_s = m.params().get("hm_cpu_s") as f64;
            hj.cpu_res = m.params().get("hm_cpu_res") as usize;
            let mut cache = HeatCache::default();
            let (im, hcpu, hwall) = timed_pool(|| super::heatmap::compute_heat(&hj, &mut cache));
            eprintln!("{tag} #{rep}: heatmap (defaults) {}×{}: {hwall:.3} s wall, {hcpu:.2} CPU-s (trace {:.0} ms, raster {:.0} ms)", im.w, im.h, im.ms_trace, im.ms_raster);
            cap.check(tag);
            hj.cpu_s = 0.0;
            hj.cpu_res = cpu_res;
        }
    }
}

/// One frame of the module: band input 1 fed with `bf` (when given) and probe 1 patched.
fn frame(m: &mut super::module::Rf, std: &Standard, r: &PRaster, f: usize, bf: Option<&BandFrame>) {
    let n = r.frame_len;
    let na = (crate::stage::AUDIO_RATE / std.frame_rate).round() as usize;
    let ins_all: Vec<Option<&[f32]>> = vec![None; 12];
    let mut bands: Vec<Option<&BandFrame>> = vec![None; 12];
    bands[8] = bf;
    let mut outs: Vec<BandFrame> = (0..4).map(|_| BandFrame::default()).collect();
    let pm = Vec::new();
    let mut audio = (vec![0.0; na], vec![0.0; na]);
    let used = [true, false, false, false];
    {
        let band_out: Vec<Option<&mut BandFrame>> = outs.iter_mut().enumerate().map(|(i, o)| (i == 0).then_some(o)).collect();
        let mut io = Io { std, r, abs: (f * n) as u64, frame: f as u64, n, ins: &ins_all, outs: vec![&mut [][..], &mut [][..], &mut [][..], &mut [][..]], band_in: &bands, band_out, pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
    }
    let _ = m.take_viz();
}

#[test]
#[ignore]
fn rf_p9_edit_latency() {
    let cap = super::test_cap::Cap::exclusive("rf_p9_edit_latency", 280.0);
    if !super::test_cap::bench() {
        return;
    }
    let fed = std::env::var_os("RF_P9_FED").is_some();
    let edits = std::env::var("RF_P9_EDITS").ok().and_then(|s| s.parse().ok()).unwrap_or(1usize);
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    super::budget::gov().reset_for_test();
    let mut m = super::module::Rf::new(&std);
    // (the module's defaults; the CPU tracer as Auto picks it here)
    m.params_mut().set("tracer", 3.0);
    m.force_async();
    m.reset(&std);
    let mut sc = examples()[4].1.clone();
    let tx_i = sc.ants.iter().position(|a| a.is_tx()).unwrap();
    if fed {
        sc.ants[tx_i].feed = "b1".into();
    }
    // (the module's band: its default rate)
    let rr = crate::patch::modules::sdr::R_CHOICES[m.params().idx("rate").min(2)];
    let start = m.params().get("start") as f64;
    let nb = r.frame_len * rr;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(start, std.fs, rr), fs: std.fs * rr as f64, r: rr as u8, data: (0..nb).map(|i| { let t = i as f32 * 0.017; C::new(t.cos(), t.sin()) * 0.1 }).collect() };
    let period = std::time::Duration::from_secs_f64(1.0 / std.frame_rate);
    let mut f = 0usize;
    let mut t_next = std::time::Instant::now();
    let mut step = |m: &mut super::module::Rf| {
        frame(m, &std, &r, f, fed.then_some(&bf));
        f += 1;
        t_next += period;
        if let Some(d) = t_next.checked_duration_since(std::time::Instant::now()) {
            std::thread::sleep(d);
        } else {
            t_next = std::time::Instant::now();
        }
    };
    // settle: every new channel set and heatmap image after the change, until both are at full
    // quality (or `limit` s): (first channel, full-quality channel, first heatmap, full-quality
    // heatmap) in seconds, and the timeline
    let limit = std::env::var("RF_P9_LIMIT").ok().and_then(|s| s.parse().ok()).unwrap_or(100.0f64);
    let settle = |m: &mut super::module::Rf, step: &mut dyn FnMut(&mut super::module::Rf)| -> ([Option<f64>; 4], String) {
        let t0 = std::time::Instant::now();
        // (any new set / image after the change: the scene before it was settled at full quality)
        let mut t = [None; 4];
        let (mut last_ch, mut last_hm) = (m.channel().map_or(0, |c| c.serial), m.heat_image().map_or(0, |i| i.version));
        let mut first_serial = u64::MAX;
        let mut log = String::new();
        while t0.elapsed().as_secs_f64() < limit {
            step(m);
            let now = t0.elapsed().as_secs_f64();
            if let Some(c) = m.channel().filter(|c| c.serial != last_ch) {
                last_ch = c.serial;
                log += &format!(" ch@{now:.1}s L{}", c.stats.gov);
                if t[0].is_none() {
                    t[0] = Some(now);
                    first_serial = c.serial;
                }
                if t[1].is_none() && c.stats.gov == 0 {
                    t[1] = Some(now);
                }
            }
            if let Some(i) = m.heat_image().filter(|i| i.version != last_hm && i.version > first_serial) {
                last_hm = i.version;
                log += &format!(" hm@{now:.1}s L{} {}x{}", i.gov, i.w, i.h);
                if t[2].is_none() {
                    t[2] = Some(now);
                }
                if t[3].is_none() && i.gov == 0 && t[1].is_some() {
                    t[3] = Some(now);
                }
            }
            if t[1].is_some() && t[3].is_some() {
                break;
            }
        }
        (t, log)
    };
    let fmt = |t: Option<f64>| t.map_or("—".to_string(), |x| format!("{x:.1} s"));
    m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
    let (t, log) = settle(&mut m, &mut step);
    eprintln!("office loaded ({}): channel {} (full quality {}), heatmap {} (full quality {}) |{log}", if fed { "band feed into probe 1" } else { "no feed" }, fmt(t[0]), fmt(t[1]), fmt(t[2]), fmt(t[3]));
    cap.check("load");
    for e in 0..edits {
        // (an idle second between edits, as a user would)
        for _ in 0..30 {
            step(&mut m);
        }
        sc.ants[tx_i].pos[0] += 0.5;
        m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
        let (t, log) = settle(&mut m, &mut step);
        let c = m.channel().unwrap();
        eprintln!("edit {e}: channel {} (full quality {}; {:.2} CPU-s), heatmap {} (full quality {}) |{log}", fmt(t[0]), fmt(t[1]), c.stats.ms_cpu * 1e-3, fmt(t[2]), fmt(t[3]));
        cap.check("edit");
    }
    m.quiesce_for_test(30.0);
}

/// (P9) `physics::round_ha` is `f64::round` bit for bit (halves away from zero, the sign of
/// zero, large and non-finite values), on a sweep round the halves and random values.
#[test]
fn rf_p9_round_ha_is_round() {
    let _cap = super::test_cap::Cap::new("rf_p9_round_ha_is_round", 30.0);
    let mut xs: Vec<f64> = vec![0.0, -0.0, 0.5, -0.5, 1.5, -1.5, 2.5, -2.5, 0.49999999999999994, -0.49999999999999994, 4503599627370495.5, -4503599627370495.5, 4503599627370496.0, 1e300, -1e300, f64::INFINITY, f64::NEG_INFINITY, f64::MIN_POSITIVE, -f64::MIN_POSITIVE];
    for k in -2000..2000 {
        let h = k as f64 * 0.5;
        xs.extend([h, h.next_up(), h.next_down(), k as f64 * 0.37 + 0.001]);
    }
    let mut s = 0x1234_5678_9abc_def0u64;
    for _ in 0..100_000 {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        xs.push(f64::from_bits(s));
    }
    for x in xs {
        let (a, b) = (super::physics::round_ha(x), x.round());
        assert!(a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan()), "round_ha({x:e}) = {a:e}, round = {b:e}");
    }
}
