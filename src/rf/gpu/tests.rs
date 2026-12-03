//! P4 tests: the GPU tracer against the CPU reference (`cargo test … --lib -- rf_gpu_`). They run
//! on any wgpu adapter (here lavapipe, with ray query) and skip cleanly where none exists.

use super::ctx::{selftest_geometry, Ctx, Variant};
use super::engine::GpuEngine;
use super::{trace_on, Backend, Choice};
use crate::rf::channel::{Band, TimeLimit};
use crate::rf::physics::Material;
use crate::rf::scene::{Block, Geometry, Region, Scene, Wall};
use crate::rf::scene_json::examples;
use crate::rf::trace_cpu::{trace, trace_with, TraceOutput, TraceParams, TxSpec};
use crate::rf::worker::{compute_once, ChannelSet, Job};
use crate::rf::{C64, V2};
use std::collections::HashMap;
use std::sync::Arc;

/// A private device (software adapters allowed), or None: no adapter here → the test skips.
fn ctx_or_skip(test: &str) -> Option<Ctx> {
    match Ctx::create(true) {
        Ok(c) => Some(c),
        Err(e) => {
            eprintln!("{test}: skipped ({e})");
            None
        }
    }
}

fn iso(_a: f64) -> C64 {
    C64::new(1.0, 0.0)
}

/// The mixed P1 scene (walls of three materials, a metal block, a lossy region).
fn mixed() -> Scene {
    Scene {
        walls: vec![
            Wall { a: V2::new(10.0, -20.0), b: V2::new(10.0, 15.0), mat: Material::Concrete, t: 0.25 },
            Wall { a: V2::new(25.0, -10.0), b: V2::new(25.0, 30.0), mat: Material::Glass, t: 0.01 },
            Wall { a: V2::new(40.0, 0.0), b: V2::new(40.0, 20.0), mat: Material::Brick, t: 0.2 },
            Wall { a: V2::new(40.0, 20.0), b: V2::new(60.0, 20.0), mat: Material::Brick, t: 0.2 },
        ],
        blocks: vec![Block { poly: vec![V2::new(30.0, -30.0), V2::new(40.0, -30.0), V2::new(40.0, -20.0), V2::new(30.0, -20.0)], mat: Material::Metal }],
        regions: vec![Region { poly: vec![V2::new(15.0, -5.0), V2::new(20.0, -5.0), V2::new(20.0, 25.0), V2::new(15.0, 25.0)], db_m: 0.08 }],
        t_junctions: false,
        chains: Vec::new(),
    }
}

/// The example scenes plus the mixed scene (second-order diffraction): geometry, TX and probe
/// positions, tracer settings.
fn cases() -> Vec<(String, Geometry, Vec<V2>, Vec<V2>, TraceParams)> {
    let mut v = Vec::new();
    for (name, sc) in examples() {
        let mut w = Vec::new();
        let s = sc.geometry(&mut w);
        let txs = sc.ants.iter().filter(|a| a.is_tx()).map(|a| V2::new(a.pos[0], a.pos[1])).collect();
        let rxs = sc.ants.iter().filter(|a| !a.is_tx()).map(|a| V2::new(a.pos[0], a.pos[1])).collect();
        v.push((name.to_string(), Geometry::build(&s), txs, rxs, TraceParams { rays_log2: 12, max_refl: 4, max_trans: 4, diff_order: 1, f_ref: 80e6, ..TraceParams::default() }));
    }
    v.push(("mixed, diffraction 2".into(), Geometry::build(&mixed()), vec![V2::new(0.0, 0.0), V2::new(55.0, -5.0)], vec![V2::new(50.0, 10.0), V2::new(5.0, 22.0)], TraceParams { rays_log2: 12, max_refl: 4, max_trans: 3, diff_order: 2, f_ref: 80e6, ..TraceParams::default() }));
    v
}

fn path_set(o: &TraceOutput) -> HashMap<(u32, u32, u64), f64> {
    o.paths.iter().map(|p| ((p.tx, p.rx, p.hash), p.len)).collect()
}

/// Self-test at device creation: every variant the adapter offers passes it (the sequence set of
/// a 512-ray tree, 600 legs, the H kernel against the CPU).
#[test]
fn rf_gpu_selftest() {
    let _cap = crate::rf::test_cap::Cap::new("rf_gpu_selftest", 120.0);
    let Some(c) = ctx_or_skip("rf_gpu_selftest") else { return };
    eprintln!("rf_gpu_selftest: {} ({:.0} ms incl. self-tests)", c.describe(), c.ms_start);
    assert!(c.usable(Variant::Grid).is_ok(), "compute variant: {:?}", c.usable(Variant::Grid));
    if c.rq {
        assert!(c.usable(Variant::Rt).is_ok(), "ray query variant: {:?}", c.usable(Variant::Rt));
    } else {
        eprintln!("rf_gpu_selftest: this adapter has no ray query; the RT variant is not tested here");
    }
    assert!(c.h_usable().is_ok(), "H kernel: {:?}", c.h_usable());
    // the self-test scene, once more with the boundary rays off and with 2^12 rays
    let geo = selftest_geometry();
    for v in [Variant::Rt, Variant::Grid] {
        if c.usable(v).is_err() {
            continue;
        }
        // (the device's run lock, as the module's paths take it: the suite's GPU tests share one
        // device, and wgpu's submissions from two threads at once lost it — "wait using a
        // submission index that has not been returned by a successful submission")
        let _g = c.run.lock().unwrap_or_else(|p| p.into_inner());
        let eng = GpuEngine::new(&c, v, &geo, 80e6).unwrap();
        for p in [TraceParams { rays_log2: 12, max_refl: 4, max_trans: 3, diff_order: 1, f_ref: 80e6, ..TraceParams::default() }, TraceParams { rays_log2: 10, boundary_rays: false, f_ref: 80e6, ..TraceParams::default() }] {
            let spec = [TxSpec { pos: V2::new(3.0, 2.5), pat: &iso }];
            let rx = [V2::new(17.0, 11.0), V2::new(12.0, 2.0), V2::new(25.0, 7.0)];
            let a = trace(&geo, &spec, &rx, &p);
            let b = trace_with(&eng, &geo, &spec, &rx, &p).unwrap();
            eprintln!("self-test scene / {v:?}, 2^{} rays, boundary rays {}: {} paths; sequences CPU {} GPU {}", p.rays_log2, p.boundary_rays, a.paths.len(), a.stats.sequences, b.stats.sequences);
            assert_eq!(path_set(&a), path_set(&b), "{v:?}: path sets differ");
        }
    }
}

/// GPU (both variants) vs CPU reference on the example scenes: the same path-hash set (and the
/// same unfolded lengths, bit for bit: the image method is shared), and through the worker the
/// same channel set: |ΔH| < 1e-4 of each pair's peak.
#[test]
fn rf_gpu_paths_and_channels_match_cpu() {
    let _cap = crate::rf::test_cap::Cap::new("rf_gpu_paths_and_channels_match_cpu", 120.0);
    let Some(c) = ctx_or_skip("rf_gpu_paths_and_channels_match_cpu") else { return };
    for (name, geo, txs, rxs, p) in cases() {
        let specs: Vec<TxSpec> = txs.iter().map(|&pos| TxSpec { pos, pat: &iso }).collect();
        let cpu = trace(&geo, &specs, &rxs, &p);
        let pc = path_set(&cpu);
        for v in [Variant::Rt, Variant::Grid] {
            if c.usable(v).is_err() {
                continue;
            }
            // (the device's run lock, as the module's paths take it: see `rf_gpu_selftest`)
            let _g = c.run.lock().unwrap_or_else(|e| e.into_inner());
            let eng = GpuEngine::new(&c, v, &geo, p.f_ref).unwrap();
            let gpu = trace_with(&eng, &geo, &specs, &rxs, &p).unwrap();
            let pg = path_set(&gpu);
            let miss: Vec<_> = pc.keys().filter(|k| !pg.contains_key(k)).collect();
            let extra: Vec<_> = pg.keys().filter(|k| !pc.contains_key(k)).collect();
            eprintln!("{name} / {v:?}: CPU {} paths ({} sequences), GPU {} ({} sequences); missing {}, extra {}", pc.len(), cpu.stats.sequences, pg.len(), gpu.stats.sequences, miss.len(), extra.len());
            if name.starts_with("mixed") {
                // integer corners in a row (a fan ray from one wall end grazing a block corner
                // back to that wall end): the GPU's f32 ray ends inside the endpoint tolerance,
                // the CPU's f64 one a hair outside — extra valid (image-checked) paths only
                assert!(miss.is_empty() && extra.len() * 20 <= pc.len(), "{name} / {v:?}: path sets differ beyond endpoint coincidences");
                let pb = TraceParams { boundary_rays: false, ..p.clone() };
                let (a, b) = (trace(&geo, &specs, &rxs, &pb), trace_with(&eng, &geo, &specs, &rxs, &pb).unwrap());
                eprintln!("{name} / {v:?} without boundary rays: CPU {} GPU {} paths", a.paths.len(), b.paths.len());
                assert_eq!(path_set(&a), path_set(&b), "{name} / {v:?} without boundary rays");
            } else {
                assert!(miss.is_empty() && extra.is_empty(), "{name} / {v:?}: path sets differ");
            }
            for (k, l) in &pc {
                assert_eq!(l.to_bits(), pg[k].to_bits(), "{name}: path length");
            }
            assert_eq!(gpu.stats.collisions, 0);
        }
    }
    // the channel sets through the worker (antennas, calibration, H kernel, time limiting)
    for (name, sc) in examples() {
        let band = Band::from_start(54e6, 3.0 * 14_318_181.8);
        let job = |tracer: usize| Job {
            version: 1,
            scene: Arc::new(sc.clone()),
            band,
            tp: TraceParams { rays_log2: 12, max_refl: 4, max_trans: 4, diff_order: 1, f_ref: band.fc, ..TraceParams::default() },
            tracer,
            cpu_rays_log2: 12,
            cpu_refl: 4,
            tl: TimeLimit::default(),
            cal_m: 100.0,
            env: 3,
            feed_hz: [band.fc; 8], reduced: false, sync: true, cpu_cap: 0.25,
        };
        let cpu = compute_once(&job(3));
        assert_eq!(cpu.stats.backend, Backend::Cpu);
        for (tracer, want) in [(1usize, Backend::Rt), (2, Backend::Compute)] {
            if (want == Backend::Rt && c.usable(Variant::Rt).is_err()) || c.usable(Variant::Grid).is_err() {
                continue;
            }
            let g = compute_once(&job(tracer));
            assert_eq!(g.stats.backend, want, "{name}: backend ({:?})", g.stats.warnings);
            assert!(g.stats.gpu_h, "{name}: H not from the GPU ({:?})", g.stats.warnings);
            let e = max_rel_dh(&cpu, &g);
            eprintln!("{name} / {want:?}: {} paths, max |ΔH| / peak = {e:.2e}", g.stats.paths);
            assert_eq!(cpu.stats.paths, g.stats.paths);
            assert!(e < 1e-4, "{name} / {want:?}: |ΔH| {e:e}");
        }
    }
}

fn max_rel_dh(a: &ChannelSet, b: &ChannelSet) -> f64 {
    assert_eq!(a.pairs.len(), b.pairs.len());
    let mut e = 0.0f64;
    for (p, q) in a.pairs.iter().zip(&b.pairs) {
        assert_eq!((p.feed, p.out), (q.feed, q.out));
        let peak = p.h.iter().map(|v| v.norm() as f64).fold(0.0, f64::max).max(1e-30);
        let d = p.h.iter().zip(&q.h).map(|(x, y)| (x - y).norm() as f64).fold(0.0, f64::max);
        e = e.max(d / peak);
    }
    e
}

/// Forced fallbacks: ray query unusable → the compute grid (noted); the compute choice runs the
/// grid; the results equal the CPU reference's paths.
#[test]
fn rf_gpu_forced_compute_fallback() {
    let _cap = crate::rf::test_cap::Cap::new("rf_gpu_forced_compute_fallback", 120.0);
    let Some(c) = ctx_or_skip("rf_gpu_forced_compute_fallback") else { return };
    if c.usable(Variant::Grid).is_err() {
        eprintln!("rf_gpu_forced_compute_fallback: skipped (no compute variant: {:?})", c.usable(Variant::Grid));
        return;
    }
    let c = Arc::new(c);
    let (name, geo, txs, rxs, p) = cases().swap_remove(4);
    let specs: Vec<TxSpec> = txs.iter().map(|&pos| TxSpec { pos, pat: &iso }).collect();
    let cpu = trace(&geo, &specs, &rxs, &p);
    let t = trace_on(Ok(c.clone()), Choice::Compute, &geo, &specs, &rxs, &p, &p);
    assert_eq!(t.backend, Backend::Compute);
    assert!(t.notes.is_empty());
    c.disable(Variant::Rt, "disabled by the test");
    let t = trace_on(Ok(c.clone()), Choice::Rt, &geo, &specs, &rxs, &p, &p);
    eprintln!("{name}: forced RT with RT disabled → {:?}, notes {:?}", t.backend, t.notes);
    assert_eq!(t.backend, Backend::Compute);
    assert!(t.notes.iter().any(|n| n.contains("disabled by the test")));
    assert_eq!(path_set(&t.out), path_set(&cpu));
    let t = trace_on(Ok(c.clone()), Choice::Auto, &geo, &specs, &rxs, &p, &p);
    assert_eq!(t.backend, Backend::Compute);
    // no device at all: CPU, with the reason
    let t = trace_on(Err("none here".into()), Choice::Rt, &geo, &specs, &rxs, &p, &p);
    assert_eq!(t.backend, Backend::Cpu);
    assert!(t.notes.iter().any(|n| n.contains("none here")));
}

/// A lost device (simulated: destroyed) → the job falls back to the CPU reference, with the
/// CPU's settings, quickly (no stall), noted; the H synthesis falls back too.
#[test]
fn rf_gpu_device_loss_falls_back() {
    let _cap = crate::rf::test_cap::Cap::new("rf_gpu_device_loss_falls_back", 120.0);
    let Some(c) = ctx_or_skip("rf_gpu_device_loss_falls_back") else { return };
    let c = Arc::new(c);
    let (_, geo, txs, rxs, p) = cases().swap_remove(2);
    let specs: Vec<TxSpec> = txs.iter().map(|&pos| TxSpec { pos, pat: &iso }).collect();
    let p_cpu = TraceParams { rays_log2: 10, ..p.clone() };
    let cpu = trace(&geo, &specs, &rxs, &p_cpu);
    c.device.destroy();
    let t0 = std::time::Instant::now();
    let t = trace_on(Ok(c.clone()), Choice::Auto, &geo, &specs, &rxs, &p, &p_cpu);
    let ms = t0.elapsed().as_secs_f64() * 1e3;
    eprintln!("device destroyed → {:?} in {ms:.0} ms, notes {:?}, lost {}", t.backend, t.notes, c.is_lost());
    assert_eq!(t.backend, Backend::Cpu);
    assert!(!t.notes.is_empty());
    assert_eq!(path_set(&t.out), path_set(&cpu));
    assert!(ms < 20_000.0);
    let band = Band::from_start(54e6, 42.95e6);
    let pcs = vec![crate::rf::channel::PathCoef { tau: 1e-6, c: vec![C64::new(1.0, 0.0); 33] }];
    let grid = band.coarse();
    let mut notes = Vec::new();
    let (h, on_gpu) = super::synth_pairs(Some(&c), &band, &[super::hjob(&grid, &pcs, 1024)], &mut notes);
    assert!(!on_gpu);
    assert_eq!(h[0].len(), 1024);
}

/// Channel update time per example scene and backend (design C7: ≤ 3 s), the GPU defaults
/// (2^16 rays, 6 reflections) on the GPU and the CPU caps (2^12, 4) on the CPU.
#[test]
#[ignore]
fn rf_gpu_update_time_of_the_examples() {
    let Some(c) = ctx_or_skip("rf_gpu_update_time_of_the_examples") else { return };
    // (quick: the ghost, CPU and GPU compute at the defaults; RF_BENCH: every example and config)
    let cap = crate::rf::test_cap::Cap::new("rf_gpu_update_time_of_the_examples", 120.0);
    eprintln!("device: {}", c.describe());
    drop(c);
    for (name, sc) in crate::rf::test_cap::pick(examples(), &[0]) {
        let band = Band::from_start(54e6, 3.0 * 14_318_181.8);
        // CPU (its caps), GPU compute / ray query at the GPU defaults, and both at the CPU's caps
        for (tracer, rays, refl) in crate::rf::test_cap::pick(vec![(3usize, 16u32, 6u32), (2, 16, 6), (1, 16, 6), (2, 12, 4), (1, 12, 4)], &[0, 1]) {
            let job = Job {
                version: 1,
                scene: Arc::new(sc.clone()),
                band,
                tp: TraceParams { rays_log2: rays, max_refl: refl, max_trans: 4, diff_order: 1, f_ref: band.fc, ..TraceParams::default() },
                tracer,
                cpu_rays_log2: 12,
                cpu_refl: 4,
                tl: TimeLimit::default(),
                cal_m: 100.0,
                env: 3,
                feed_hz: [band.fc; 8], reduced: false, sync: true, cpu_cap: 0.25,
            };
            // twice: the first run of a backend includes the device / pipeline start
            let _ = compute_once(&job);
            let t0 = std::time::Instant::now();
            let s = crate::rf::worker::pool().install(|| compute_once(&job));
            eprintln!("{name}: {:?}{} 2^{} rays, {} reflections: {} paths: trace {:.0} ms, channel {:.0} ms (H on GPU {}), total {:.0} ms", s.stats.backend, if s.stats.fallback { " (fallback)" } else { "" }, if tracer == 3 { 12 } else { rays }, if tracer == 3 { 4 } else { refl }, s.stats.paths, s.stats.ms_trace, s.stats.ms_channel, s.stats.gpu_h, t0.elapsed().as_secs_f64() * 1e3);
            assert!(s.stats.paths > 0, "{name}: no paths");
            cap.check(name);
        }
    }
}
