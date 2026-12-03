//! P5 tests: the field heatmap (`cargo test … --lib -- rf_`). GPU tests (`rf_gpu_heat…`) run on
//! any wgpu adapter (here lavapipe: ray query, FLOAT32_BLENDABLE) and skip where none exists.

use super::channel::{Band, TimeLimit};
use super::gpu::{self, Backend, Ctx};
use super::heatmap::{field_on, make_image, tx_weights, world_size, Field, HeatJob, HmGrid, ImgSet, GRID_SHIFT};
use super::physics::C0;
use super::scene_json::{examples, AntJ, Data, SceneJ, WallJ, WorldJ};
use super::trace_cpu::TraceParams;
use super::worker::{compute_once, resolve_ants, set_synchronous, ChannelSet, Job};
use super::{C64, V2};
use std::collections::HashMap;
use std::sync::Arc;

fn band() -> Band {
    Band::from_start(54e6, 3.0 * 14_318_181.8)
}

/// A job as the module sends it (×3 NTSC from 54 MHz, the CPU caps, no noise).
fn job(sc: &SceneJ, tracer: usize, rays: u32, refl: u32) -> Job {
    let b = band();
    Job { version: 1, scene: Arc::new(sc.clone()), band: b, tp: TraceParams { rays_log2: rays, max_refl: refl, max_trans: 4, diff_order: 1, f_ref: b.fc, ..TraceParams::default() }, tracer, cpu_rays_log2: 12, cpu_refl: 4, tl: TimeLimit::default(), cal_m: 100.0, env: 0, feed_hz: [b.fc; 8], reduced: false, sync: true, cpu_cap: 0.25 }
}

fn hjob(j: Job, f_hz: f64) -> HeatJob {
    HeatJob { version: 1, job: j, f_hz, res: 640, cpu_res: 256, img: ImgSet { q: 0, src: 0, db_lo: -150.0, db_hi: 0.0, grad: 0, wave_s: 3.0, auto: false }, rate: 5.0, cpu_s: 2.0 }
}

/// The field of a heatmap job on `grid` (both backends' grid), with its TX weights.
fn field(ctx: Result<Arc<Ctx>, String>, hj: &HeatJob, grid: &HmGrid) -> (Field, Vec<(usize, C64)>) {
    let mut luts = HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = resolve_ants(&hj.job, &mut luts, &mut warn);
    let f = field_on(ctx, hj, &txs, grid, grid, None, &mut warn);
    (f, tx_weights(&hj.job, &txs, hj.f_hz))
}

/// Coherent power (mW) of every TX at each cell (one feed).
fn power(f: &Field, w: &[(usize, C64)]) -> Vec<f64> {
    (0..f.grid.len()).map(|c| w.iter().enumerate().map(|(t, (_, wt))| wt * C64::new(f.raster.e[t][c][0] as f64, f.raster.e[t][c][1] as f64)).sum::<C64>().norm_sqr()).collect()
}

fn db(p: f64) -> f64 {
    10.0 * p.max(1e-300).log10()
}

/// A grid of `cell` metres over the bounds `b` with a cell centre at q (shifted by the module's
/// irrational `GRID_SHIFT`: see `HmGrid::for_bounds`).
fn grid_at(b: [f64; 4], q: V2, cell: f64) -> HmGrid {
    let i = ((q.x - b[0]) / cell).floor();
    let j = ((b[3] - q.y) / cell).floor();
    let x0 = q.x - (i + 0.5 + GRID_SHIFT[0]) * cell;
    let y1 = q.y + (j + 0.5 + GRID_SHIFT[1]) * cell;
    HmGrid { x0, y1, cell, w: ((b[2] - x0) / cell).ceil() as usize, h: ((y1 - b[1]) / cell).ceil() as usize }
}

/// A bin frequency of the channel's grid near `start + mhz` (H is compared at a bin: the delay
/// phase turns by up to 0.6 rad between bins).
fn bin_freq(cs: &ChannelSet, mhz: f64) -> (f64, usize) {
    let b = cs.band;
    let start = b.fc - b.fs / 2.0;
    let k = ((start + mhz * 1e6 - b.fc) * cs.n as f64 / b.fs).round() as i64;
    (b.fc + k as f64 * b.fs / cs.n as f64, if k < 0 { (cs.n as i64 + k) as usize } else { k as usize })
}

/// The shared GPU context with software adapters allowed, or None (no adapter: skip).
fn gpu_or_skip(test: &str) -> Option<Arc<Ctx>> {
    match gpu::context(true) {
        Ok(c) => Some(c),
        Err(e) => {
            eprintln!("{test}: skipped ({e})");
            None
        }
    }
}

/// Heatmap at each isotropic probe's cell vs the probe channel (the worker's channel set, H at
/// a bin 10 MHz into the band: the inner band, where time limiting leaves < 0.01 dB) for every
/// example scene. `tracer`: 3 CPU, 1 GPU ray query, 2 GPU compute.
fn heat_vs_probe(tracer: usize, ctx: Result<Arc<Ctx>, String>, cell: f64) {
    let mut worst = 0.0f64;
    for (name, sc0) in examples() {
        for (ri, a) in sc0.ants.iter().filter(|a| !a.is_tx()).enumerate() {
            if a.kind != "isotropic" || a.gain != 0.0 {
                continue;
            }
            // the probe moved to its cell's centre (the cells are shifted off round coordinates);
            // the grid a 16 m window round the probe (each cell's field is its own: the probe
            // cell's level does not depend on the grid's extent, and the office floor's 1.2 M
            // beam quads then raster ~1 % of the world)
            let wb = sc0.bounds();
            let win = [(a.pos[0] - 8.0).max(wb[0]), (a.pos[1] - 8.0).max(wb[1]), (a.pos[0] + 8.0).min(wb[2]), (a.pos[1] + 8.0).min(wb[3])];
            let g = grid_at(win, V2::new(a.pos[0], a.pos[1]), cell);
            let (ci, cj) = g.cell_of(V2::new(a.pos[0], a.pos[1])).unwrap();
            let q = g.centre(ci, cj);
            let mut sc = sc0.clone();
            for b in sc.ants.iter_mut().filter(|b| b.id == a.id) {
                b.pos = [q.x, q.y];
            }
            let j = job(&sc, tracer, 12, 4);
            let cs = compute_once(&j);
            let (f_hz, idx) = bin_freq(&cs, 10.0);
            let hj = hjob(j.clone(), f_hz);
            let (f, w) = field(ctx.clone(), &hj, &g);
            let want_b = match tracer {
                1 => Backend::Rt,
                2 => Backend::Compute,
                _ => Backend::Cpu,
            };
            assert_eq!(f.backend, want_b, "{name}: backend ({:?})", f.notes);
            let ph = power(&f, &w)[cj * g.w + ci];
            let out = (a.out - 1) as usize;
            let pc: C64 = cs.pairs.iter().filter(|p| p.out == out).map(|p| C64::new(p.h[idx].re as f64, p.h[idx].im as f64) * cs.n as f64).sum();
            let d = db(ph) - db(pc.norm_sqr());
            eprintln!("{name} / probe {} ({backend:?}): heatmap {:.3} dBm, channel {:.3} dBm at {:.4} MHz: Δ {d:+.3} dB ({} quads)", ri + 1, db(ph), db(pc.norm_sqr()), f_hz * 1e-6, f.raster.quads, backend = f.backend);
            worst = worst.max(d.abs());
            assert!(d.abs() <= 0.2, "{name}: heatmap {:.3} vs channel {:.3} dBm", db(ph), db(pc.norm_sqr()));
        }
    }
    eprintln!("worst |Δ| {worst:.3} dB");
}

#[test]
fn rf_heatmap_matches_probe_channel() {
    let _cap = super::test_cap::Cap::new("rf_heatmap_matches_probe_channel", 120.0);
    heat_vs_probe(3, Err("CPU".into()), 0.5);
}

#[test]
fn rf_gpu_heatmap_matches_probe_channel() {
    let _cap = super::test_cap::Cap::new("rf_gpu_heatmap_matches_probe_channel", 300.0);
    let Some(c) = gpu_or_skip("rf_gpu_heatmap_matches_probe_channel") else { return };
    for tracer in [1usize, 2] {
        if (tracer == 1 && c.usable(gpu::Variant::Rt).is_err()) || c.usable(gpu::Variant::Grid).is_err() {
            continue;
        }
        heat_vs_probe(tracer, Ok(c.clone()), 0.25);
    }
}

/// Spatial frequency (cycles per metre) of the strongest fringe in `x` (cells `cell` m apart):
/// mean removed, Hann window, zero-padded FFT, parabolic peak.
fn fringe_freq(x: &[f64], cell: f64, f_lo: f64) -> f64 {
    use rustfft::FftPlanner;
    let n = x.len();
    let m = x.iter().sum::<f64>() / n as f64;
    let np = (n * 32).next_power_of_two();
    let mut buf: Vec<C64> = (0..np).map(|i| if i < n { C64::new((x[i] - m) * (0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / (n - 1) as f64).cos()), 0.0) } else { C64::new(0.0, 0.0) }).collect();
    FftPlanner::new().plan_fft_forward(np).process(&mut buf);
    let k_lo = (f_lo * np as f64 * cell).ceil() as usize;
    let (mut kb, mut vb) = (k_lo, 0.0);
    for (k, v) in buf.iter().enumerate().take(np / 2).skip(k_lo) {
        if v.norm() > vb {
            vb = v.norm();
            kb = k;
        }
    }
    let (a, b, c) = (buf[kb - 1].norm(), buf[kb].norm(), buf[kb + 1].norm());
    let d = 0.5 * (a - c) / (a - 2.0 * b + c);
    (kb as f64 + d) / (np as f64 * cell)
}

fn tx_at(id: u32, pos: [f64; 2]) -> AntJ {
    AntJ { id, role: "tx".into(), kind: "isotropic".into(), pos, feed: "v1".into(), dbm: 20.0, ..Default::default() }
}

/// Two-ray fringes along a row against the analytic spacing: (a) a TX before a metal wall
/// (direct + reflected, standing wave on the wall's normal: λ/2), (b) two TX on one feed, on
/// the line between them (λ/2), (c) the same two TX seen 30 m off their axis (the spacing
/// changes along the row: against the analytic two-source intensity through the same FFT
/// estimator). CPU and (when an adapter exists) GPU.
fn fringes(tracer: usize, ctx: Result<Arc<Ctx>, String>) {
    let world = WorldJ { w: 160.0, h: 120.0, extra: Default::default() };
    let wall = SceneJ { world: world.clone(), walls: vec![WallJ { id: 1, a: [100.0, -100.0], b: [100.0, 220.0], mat: "metal".into(), t: 0.01, extra: Default::default() }], ants: vec![tx_at(1, [40.0, 60.0])], ..Default::default() };
    let pair = SceneJ { world, ants: vec![tx_at(1, [20.0, 60.0]), tx_at(2, [140.0, 60.0])], ..Default::default() };
    let f_hz = 61.25e6;
    let lam = C0 / f_hz;
    let cases: [(&str, &SceneJ, f64, f64, f64); 3] = [("wall", &wall, 60.0, 50.0, 95.0), ("pair, on axis", &pair, 60.0, 40.0, 120.0), ("pair, 30 m off axis", &pair, 90.0, 60.0, 100.0)];
    for (name, sc, y, xl, xr) in cases {
        let hj = hjob(job(sc, tracer, 12, 4), f_hz);
        let g = grid_at(sc.bounds(), V2::new(80.0, y), 0.25);
        let (f, w) = field(ctx.clone(), &hj, &g);
        let p = power(&f, &w);
        let j = g.cell_of(V2::new(80.0, y)).unwrap().1;
        let (il, ir) = (g.cell_of(V2::new(xl, y)).unwrap().0, g.cell_of(V2::new(xr, y)).unwrap().0);
        let row: Vec<f64> = (il..=ir).map(|i| p[j * g.w + i]).collect();
        let (xa, xb) = (g.centre(il, j).x, g.centre(ir, j).x);
        let want = match name {
            "wall" | "pair, on axis" => 2.0 / lam,
            _ => {
                // off axis the spacing changes along the row (λ/(2 sin(Δθ/2)) locally, 2.74 m at
                // the middle): the analytic two-source intensity |½H0(kr1) + ½H0(kr2)|² through
                // the same estimator
                let k = super::physics::wavenumber(f_hz);
                let an: Vec<f64> = (il..=ir).map(|i| {
                    let q = g.centre(i, j);
                    (super::physics::free_space(k, (q - V2::new(20.0, 60.0)).len()) + super::physics::free_space(k, (q - V2::new(140.0, 60.0)).len())).norm_sqr()
                }).collect();
                let _ = (xa, xb);
                fringe_freq(&an, g.cell, 0.3 * 2.0 / lam * 0.9)
            }
        };
        let got = fringe_freq(&row, g.cell, 0.3 * want);
        eprintln!("{name} ({:?}): fringe spacing {:.4} m, analytic {:.4} m ({:+.3} %)", f.backend, 1.0 / got, 1.0 / want, (want / got - 1.0) * 100.0);
        assert!((got / want - 1.0).abs() < 0.005, "{name}: fringe frequency {got} vs {want} /m");
    }
}

#[test]
fn rf_heatmap_two_ray_fringe_spacing() {
    let _cap = super::test_cap::Cap::new("rf_heatmap_two_ray_fringe_spacing", 120.0);
    fringes(3, Err("CPU".into()));
}

#[test]
fn rf_gpu_heatmap_two_ray_fringe_spacing() {
    let _cap = super::test_cap::Cap::new("rf_gpu_heatmap_two_ray_fringe_spacing", 120.0);
    let Some(c) = gpu_or_skip("rf_gpu_heatmap_two_ray_fringe_spacing") else { return };
    fringes(if c.usable(gpu::Variant::Rt).is_ok() { 1 } else { 2 }, Ok(c));
}

/// Largest jump (dB) of the level along columns crossing a shadow boundary: per three cells,
/// the middle increment's deviation from its neighbours' mean (a discontinuity of J dB shows
/// as ≈ J; a smooth field, however steep, as its tiny curvature).
fn max_step(p: &[f64], g: &HmGrid, cols: &[(f64, f64)], half: f64) -> (f64, f64, f64) {
    let mut worst = (0.0f64, 0.0, 0.0);
    for &(x, yc) in cols {
        let (i, j0) = g.cell_of(V2::new(x, yc + half)).unwrap();
        let j1 = g.cell_of(V2::new(x, yc - half)).unwrap().1;
        let lv: Vec<f64> = (j0..=j1).map(|j| db(p[j * g.w + i])).collect();
        for k in 1..lv.len() - 2 {
            let d = |m: usize| lv[m + 1] - lv[m];
            let s = (d(k) - 0.5 * (d(k - 1) + d(k + 1))).abs();
            if s > worst.0 {
                worst = (s, x, g.centre(i, j0 + k).y);
            }
        }
    }
    worst
}

/// Knife edge (the example: concrete wall x = 80 up to its free end at (80, 60), TX at (20, 40)):
/// the level is continuous across the incident shadow boundary behind the edge (direct / through
/// the wall + diffracted) and the reflection shadow boundary before it (reflected + diffracted):
/// no step > 0.1 dB across three cells, on several columns. Also the GPU's boundary rays (it
/// inserts slightly more than the CPU): no gaps or overlaps at the beam edges.
fn knife(tracer: usize, ctx: Result<Arc<Ctx>, String>) {
    let sc = examples().into_iter().find(|e| e.0 == "Knife edge").unwrap().1;
    let hj = hjob(job(&sc, tracer, 12, 4), 61.25e6);
    let g = grid_at(sc.bounds(), V2::new(80.123, 60.0), 0.25);
    let (f, w) = field(ctx, &hj, &g);
    let p = power(&f, &w);
    // ISB: y = 60 + (x − 80)/3 behind the edge; RSB (image TX at (140, 40)): y = 60 + (80 − x)/3
    let isb: Vec<(f64, f64)> = [100.0, 115.0, 130.0, 150.0].iter().map(|&x| (x, 60.0 + (x - 80.0) / 3.0)).collect();
    let rsb: Vec<(f64, f64)> = [30.0, 45.0, 60.0, 70.0].iter().map(|&x| (x, 60.0 + (80.0 - x) / 3.0)).collect();
    for (what, cols) in [("incident shadow boundary", &isb), ("reflection shadow boundary", &rsb)] {
        let (s, x, y) = max_step(&p, &g, cols, 8.0);
        eprintln!("knife edge ({:?}), {what}: largest step {s:.4} dB (at {x:.1}, {y:.2})", f.backend);
        assert!(s <= 0.1, "{what}: step {s} dB at ({x}, {y})");
    }
}

#[test]
fn rf_heatmap_shadow_boundary_is_continuous() {
    let _cap = super::test_cap::Cap::new("rf_heatmap_shadow_boundary_is_continuous", 120.0);
    knife(3, Err("CPU".into()));
}

#[test]
fn rf_gpu_heatmap_shadow_boundary_is_continuous() {
    let _cap = super::test_cap::Cap::new("rf_gpu_heatmap_shadow_boundary_is_continuous", 120.0);
    let Some(c) = gpu_or_skip("rf_gpu_heatmap_shadow_boundary_is_continuous") else { return };
    for tracer in [1usize, 2] {
        if (tracer == 1 && c.usable(gpu::Variant::Rt).is_err()) || c.usable(gpu::Variant::Grid).is_err() {
            continue;
        }
        knife(tracer, Ok(c.clone()));
    }
}

/// Free space: the TX's fan covers every cell exactly once (no gaps at the fan's closing
/// quad, no overlaps), on the CPU and the GPU.
#[test]
fn rf_heatmap_beams_cover_once() {
    let _cap = super::test_cap::Cap::new("rf_heatmap_beams_cover_once", 120.0);
    let sc = examples().into_iter().find(|e| e.0.starts_with("Free space")).unwrap().1;
    let mut runs: Vec<(usize, Result<Arc<Ctx>, String>)> = vec![(3, Err("CPU".into()))];
    if let Some(c) = gpu_or_skip("rf_heatmap_beams_cover_once (GPU part)") {
        runs.push((2, Ok(c.clone())));
        if c.usable(gpu::Variant::Rt).is_ok() {
            runs.push((1, Ok(c)));
        }
    }
    for (tracer, ctx) in runs {
        let hj = hjob(job(&sc, tracer, 12, 4), 61.25e6);
        let g = HmGrid::for_bounds(sc.bounds(), 320);
        let (f, _) = field(ctx, &hj, &g);
        let bad = f.raster.cover[0].iter().filter(|&&c| c != 1).count();
        eprintln!("free space ({:?}): {} cells, {bad} not covered exactly once", f.backend, g.len());
        assert_eq!(bad, 0);
    }
}

/// The GPU heatmap equals the CPU's (both traced at the same settings; the GPU's f32 trees and
/// shader physics against f64): per example scene, cells above −130 dBm: median |Δ| < 0.01 dB,
/// 99 % within 0.1 dB (beam edges: a cell centre on an edge may fall to either side). Also the
/// fixed-point fallback (no FLOAT32_BLENDABLE): the same limits.
#[test]
fn rf_gpu_heatmap_matches_cpu() {
    let _cap = super::test_cap::Cap::new("rf_gpu_heatmap_matches_cpu", 300.0);
    let Some(c) = gpu_or_skip("rf_gpu_heatmap_matches_cpu") else { return };
    for (name, sc) in examples() {
        let b = sc.bounds();
        // (128 cells across, ≥ 8 000 cells per scene: the GPU's cell equals the CPU's whatever
        // the cell count; the software GPU of the test machine rasters the office floor's 1.2 M
        // beam quads at 256 cells for ~1.5 min)
        let g = HmGrid::for_bounds(b, 128);
        let hc = hjob(job(&sc, 3, 12, 4), 61.25e6);
        let (fc, w) = field(Err("CPU".into()), &hc, &g);
        let pc = power(&fc, &w);
        let mut variants: Vec<(usize, bool)> = vec![(2, false), (2, true)];
        if c.usable(gpu::Variant::Rt).is_ok() {
            variants.push((1, false));
        }
        for (tracer, half) in variants {
            let hg = hjob(job(&sc, tracer, 12, 4), 61.25e6);
            let pg = if half {
                // the fixed-point path directly (the device here blends f32, so force it)
                let geo = super::scene::Geometry::build(&sc.geometry(&mut Vec::new()));
                let mut luts = HashMap::new();
                let (txs, _) = resolve_ants(&hg.job, &mut luts, &mut Vec::new());
                let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs.iter().map(|t| {
                    let (lut, az) = (t.lut.clone(), t.az);
                    Box::new(move |phi: f64| lut.eval(61.25e6, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
                }).collect();
                let specs: Vec<super::trace_cpu::TxSpec> = txs.iter().zip(&pats).map(|(t, p)| super::trace_cpu::TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
                let tp = TraceParams { f_ref: 61.25e6, ..hg.job.tp.clone() };
                let _gl = c.run.lock().unwrap();
                let eng = gpu::engine::GpuEngine::new(&c, gpu::Variant::Grid, &geo, tp.f_ref).unwrap().keep_records();
                let out = super::trace_cpu::trace_with(&eng, &geo, &specs, &[], &tp).unwrap();
                let h = gpu::heat::render_with(&c, &eng, &geo, &out.trees, &eng.take_kept(), &g, txs.len(), super::physics::LossyWedge::Reciprocal, true).unwrap();
                assert!(h.fixed);
                let f = Field { grid: g, f_hz: 61.25e6, raster: h.raster, backend: Backend::Compute, fixed: true, notes: Vec::new(), ms_trace: 0.0, ms_raster: 0.0 };
                power(&f, &w)
            } else {
                let (fg, _) = field(Ok(c.clone()), &hg, &g);
                assert_ne!(fg.backend, Backend::Cpu, "{name}: {:?}", fg.notes);
                power(&fg, &w)
            };
            let mut d: Vec<f64> = pc.iter().zip(&pg).filter(|(a, _)| db(**a) > -130.0).map(|(a, b)| (db(*a) - db(*b)).abs()).collect();
            // (where the largest differences are: beam edges)
            let mut big: Vec<(f64, usize)> = pc.iter().zip(&pg).enumerate().filter(|(_, (a, _))| db(**a) > -130.0).map(|(c, (a, b))| ((db(*a) - db(*b)).abs(), c)).filter(|x| x.0 > 1.0).collect();
            big.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
            for &(e, c) in big.iter().take(3) {
                let q = g.centre(c % g.w, c / g.w);
                eprintln!("    {e:.2} dB at ({:.2}, {:.2}): CPU {:.2}, GPU {:.2} dBm", q.x, q.y, db(pc[c]), db(pg[c]));
            }
            d.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let (med, p99, max) = (d[d.len() / 2], d[d.len() * 99 / 100], d[d.len() - 1]);
            eprintln!("{name} / tracer {tracer}{}: {} cells, |Δ| median {med:.2e} dB, 99th {p99:.3} dB, max {max:.2} dB, {} cells > 1 dB", if half { " (fixed point)" } else { "" }, d.len(), big.len());
            let (m_lim, p_lim) = (0.01, 0.1);
            assert!(med < m_lim && p99 < p_lim, "{name}: CPU vs GPU heatmap differ");
        }
    }
}

// ------------------------------------------------------------------------------------------------
// through the module

fn frame(m: &mut super::module::Rf, std: &crate::standard::Standard, r: &crate::patch::Raster, f: usize) -> Option<crate::patch::Viz> {
    use crate::patch::band::BandFrame;
    use crate::patch::{Io, Module};
    let n = r.frame_len;
    let na = (crate::stage::AUDIO_RATE / std.frame_rate).round() as usize;
    let ins_all: Vec<Option<&[f32]>> = vec![None; 12];
    let bands: Vec<Option<&BandFrame>> = vec![None; 12];
    let mut outs: Vec<BandFrame> = (0..4).map(|_| BandFrame::default()).collect();
    let pm = Vec::new();
    let mut audio = (vec![0.0; na], vec![0.0; na]);
    let used = [true; 4];
    {
        let band_out: Vec<Option<&mut BandFrame>> = outs.iter_mut().map(Some).collect();
        let mut io = Io { std, r, abs: (f * n) as u64, frame: f as u64, n, ins: &ins_all, outs: vec![&mut [][..], &mut [][..], &mut [][..], &mut [][..]], band_in: &bands, band_out, pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
    }
    m.take_viz()
}

/// The module hands out the heatmap (synchronous mode): an image of the world's grid (CPU here:
/// `hm_cpu_res` cells across), levels that follow the TX power without a new trace, nothing
/// while the heatmap is off, the image again when it is switched back on.
#[test]
fn rf_heatmap_through_the_module() {
    let _cap = super::test_cap::Cap::new("rf_heatmap_through_the_module", 120.0);
    use crate::patch::{Module, Viz};
    use crate::standard::{Standard, System};
    set_synchronous(true);
    let std = Standard::new(System::NtscM);
    let r = crate::patch::Raster::new(&std);
    let mut m = super::module::Rf::new(&std);
    for (k, v) in [("env_noise", 0.0), ("tracer", 3.0), ("hm_cpu_res", 128.0), ("hm_db_lo", -120.0)] {
        m.params_mut().set(k, v);
    }
    m.reset(&std);
    let mut sc = examples()[0].1.clone();
    m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
    let map_of = |v: Option<Viz>| -> (Vec<f32>, Option<Arc<super::heatmap::RfImage>>) {
        match v {
            Some(Viz::Rf { vals, map, .. }) => (vals, map),
            other => panic!("expected Viz::Rf, got {other:?}"),
        }
    };
    let (vals, map) = map_of(frame(&mut m, &std, &r, 0));
    let img = map.expect("a heatmap in synchronous mode");
    assert_eq!(vals[super::module::vals::HM], 1.0);
    let b = sc.bounds();
    assert_eq!(img.w, 128);
    assert_eq!(img.h, ((b[3] - b[1]) / ((b[2] - b[0]) / 128.0)).round() as usize);
    assert_eq!(img.backend, Backend::Cpu);
    // the probe's cell reads about the channel's level (free space + a weak ghost: 20 dBm at
    // 50 m, 61.25 MHz → 20 + 20·log10(λ/4π·100) − 3.0 ≈ −31.1 dBm, the 2D world's 50 m)
    let q = V2::new(sc.ants[1].pos[0], sc.ants[1].pos[1]);
    let g = HmGrid { x0: img.rect[0], y1: img.rect[3], cell: (img.rect[2] - img.rect[0]) / img.w as f64, w: img.w, h: img.h };
    let (i, j) = g.cell_of(q).unwrap();
    let lv = img.db[j * img.w + i] as f64;
    let lam = C0 / img.f_hz;
    let friis = 20.0 + 20.0 * (lam / (4.0 * std::f64::consts::PI * 100.0)).log10() + 10.0 * (100.0 / 50.0f64).log10();
    eprintln!("probe cell {lv:.2} dBm, free space {friis:.2} dBm (ghost ≈ ±1.4 dB), field {:.0} ms", img.ms_field);
    assert!((lv - friis).abs() < 2.0);
    // nothing new while nothing changes
    let (_, map) = map_of(frame(&mut m, &std, &r, 1));
    assert!(map.is_none());
    // +6 dB of TX power: the same field, 6 dB up
    sc.ants[0].dbm += 6.0;
    m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
    let (_, map) = map_of(frame(&mut m, &std, &r, 2));
    let img2 = map.expect("a new image");
    assert_eq!((img2.ms_trace, img2.ms_raster), (img.ms_trace, img.ms_raster), "re-traced for a power change");
    let lv2 = img2.db[j * img.w + i] as f64;
    assert!((lv2 - lv - 6.0).abs() < 1e-3, "{lv2} vs {lv}");
    // off: no map; on again: the image is handed out again
    m.params_mut().set("hm", 0.0);
    let (vals, map) = map_of(frame(&mut m, &std, &r, 3));
    assert!(map.is_none() && vals[super::module::vals::HM] == 0.0);
    m.params_mut().set("hm", 1.0);
    let (_, map) = map_of(frame(&mut m, &std, &r, 4));
    assert!(map.is_some());
}

// ------------------------------------------------------------------------------------------------
// snapshots and timing (ignored: run by hand)

fn ppm(path: &str, w: usize, h: usize, px: &[[u8; 4]]) {
    let mut v = format!("P6\n{w} {h}\n255\n").into_bytes();
    for p in px {
        v.extend_from_slice(&p[..3]);
    }
    std::fs::write(path, v).unwrap();
}

/// The scene over an image: walls / block edges light grey, TX red crosses, probes cyan rings.
fn overlay(img: &mut [[u8; 4]], g: &HmGrid, sc: &SceneJ) {
    let mut put = |x: f64, y: f64, c: [u8; 4]| {
        if let Some((i, j)) = g.cell_of(V2::new(x, y)) {
            img[j * g.w + i] = c;
        }
    };
    let line = |a: [f64; 2], b: [f64; 2], c: [u8; 4], put: &mut dyn FnMut(f64, f64, [u8; 4])| {
        let n = (((b[0] - a[0]).hypot(b[1] - a[1])) / (0.5 * g.cell)).ceil().max(1.0) as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            put(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, c);
        }
    };
    for w in &sc.walls {
        line(w.a, w.b, [200, 200, 200, 255], &mut put);
    }
    for b in &sc.blocks {
        for k in 0..b.poly.len() {
            line(b.poly[k], b.poly[(k + 1) % b.poly.len()], [200, 200, 200, 255], &mut put);
        }
    }
    for a in &sc.ants {
        let r = 4.0 * g.cell;
        if a.is_tx() {
            line([a.pos[0] - r, a.pos[1]], [a.pos[0] + r, a.pos[1]], [255, 40, 40, 255], &mut put);
            line([a.pos[0], a.pos[1] - r], [a.pos[0], a.pos[1] + r], [255, 40, 40, 255], &mut put);
        } else {
            for k in 0..24 {
                let t = std::f64::consts::TAU * k as f64 / 24.0;
                put(a.pos[0] + r * t.cos(), a.pos[1] + r * t.sin(), [40, 230, 255, 255]);
            }
        }
    }
}

/// PNG-able snapshots (PPM) of every example scene: Power (dBm, the module's defaults −90…−10,
/// Classic colours) and one Wave frame, CPU (256 cells) and GPU (640) when an adapter exists.
/// `RF_SNAP_DIR` (default /tmp/rf_p5).
#[test]
#[ignore]
fn rf_heatmap_snapshots() {
    // (quick: the ghost and the knife edge; RF_BENCH: every example)
    let cap = super::test_cap::Cap::new("rf_heatmap_snapshots", 120.0);
    let dir = std::env::var("RF_SNAP_DIR").unwrap_or_else(|_| "/tmp/rf_p5".into());
    std::fs::create_dir_all(&dir).unwrap();
    let c = if std::env::var("RF_SNAP_CPU_ONLY").is_ok() { None } else { gpu_or_skip("rf_heatmap_snapshots (GPU part)") };
    for (k, (name, sc)) in super::test_cap::pick(examples().into_iter().enumerate().collect(), &[0, 3]) {
        let mut runs: Vec<(&str, usize, usize, Result<Arc<Ctx>, String>)> = vec![("cpu", 3, 256, Err("CPU".into()))];
        if let Some(c) = &c {
            runs.push(("gpu", if c.usable(gpu::Variant::Rt).is_ok() { 1 } else { 2 }, 640, Ok(c.clone())));
        }
        for (tag, tracer, res, ctx) in runs {
            let (rays, refl) = if tracer == 3 { (12, 4) } else { (16, 6) };
            let hj = hjob(job(&sc, tracer, rays, refl), band().fc - band().fs / 2.0 + 1.25e6);
            let g = HmGrid::for_bounds(sc.bounds(), res);
            let t0 = std::time::Instant::now();
            let (f, w) = field(ctx, &hj, &g);
            let ms = t0.elapsed().as_secs_f64() * 1e3;
            for (q, qn) in [(0usize, "power"), (3, "wave")] {
                let s = ImgSet { q, src: 0, db_lo: -90.0, db_hi: -10.0, grad: 0, wave_s: 3.0, auto: false };
                let im = make_image(&f, &w, &s, 1, world_size(&hj.job));
                let mut px = im.rgba.clone();
                overlay(&mut px, &g, &sc);
                ppm(&format!("{dir}/{k}_{tag}_{qn}.ppm"), im.w, im.h, &px);
            }
            eprintln!("{name} / {tag} ({:?}): {}×{} cells, {} quads, {} fragments, trace {:.0} ms, raster {:.0} ms (total {ms:.0} ms)", f.backend, g.w, g.h, f.raster.quads, f.raster.frags, f.ms_trace, f.ms_raster);
            assert!(f.raster.frags > 0, "{name} / {tag}: an empty field");
            cap.check(name);
        }
    }
}

/// Heatmap update time per example scene and backend with the module's defaults (GPU: 2^16 rays,
/// 6 reflections, 640 cells; CPU: its caps 2^12 / 4, 256 cells), on the tracer's pool, through
/// the worker's own `compute_heat` (second run: the first includes the device start).
#[test]
#[ignore]
fn rf_heatmap_update_time() {
    // (quick: the ghost at 256 cells; RF_BENCH: every example, CPU at 256 and 128 cells)
    let cap = super::test_cap::Cap::new("rf_heatmap_update_time", 90.0);
    let c = gpu_or_skip("rf_heatmap_update_time (GPU part)");
    for (name, sc) in super::test_cap::pick(examples(), &[0]) {
        let mut tracers = vec![3usize];
        if let Some(c) = &c {
            tracers.push(2);
            if c.usable(gpu::Variant::Rt).is_ok() {
                tracers.push(1);
            }
        }
        for tracer in tracers {
            for cpu_res in [256usize, 128] {
                if (tracer != 3 || !super::test_cap::bench()) && cpu_res != 256 {
                    continue;
                }
                let mut hj = hjob(job(&sc, tracer, 16, 6), band().fc - band().fs / 2.0 + 1.25e6);
                hj.cpu_res = cpu_res;
                let mut cache = super::heatmap::HeatCache::default();
                let _ = super::worker::pool().install(|| super::heatmap::compute_heat(&hj, &mut cache));
                let mut cache = super::heatmap::HeatCache::default();
                let t0 = std::time::Instant::now();
                let im = super::worker::pool().install(|| super::heatmap::compute_heat(&hj, &mut cache));
                let t1 = std::time::Instant::now();
                // a view change alone (no trace)
                hj.img.q = 3;
                hj.version = 2;
                let _ = super::worker::pool().install(|| super::heatmap::compute_heat(&hj, &mut cache));
                eprintln!("{name} / {:?}: {}×{}: total {:.0} ms (trace {:.0}, raster {:.0}); a view change {:.0} ms", im.backend, im.w, im.h, (t1 - t0).as_secs_f64() * 1e3, im.ms_trace, im.ms_raster, t1.elapsed().as_secs_f64() * 1e3);
                assert!(im.w > 0 && im.h > 0, "{name}: no image");
                cap.check(name);
            }
        }
    }
}


/// A TX far from a small scene still reaches it (`trace_cpu::cast_range`; before P5 the escape
/// range was 4·extent + 100 m: a 10 m metal wall 1 km away gave no reflection). CPU and GPU.
#[test]
fn rf_far_tx_reaches_a_small_scene() {
    let _cap = super::test_cap::Cap::new("rf_far_tx_reaches_a_small_scene", 120.0);
    use super::physics::Material;
    use super::scene::{Geometry, Scene, Wall};
    use super::trace_cpu::{trace, trace_with, TxSpec};
    let geo = Geometry::build(&Scene { walls: vec![Wall { a: V2::new(1000.0, -5.0), b: V2::new(1000.0, 5.0), mat: Material::Metal, t: 0.01 }], ..Scene::default() });
    let iso = |_: f64| C64::new(1.0, 0.0);
    let txs = [TxSpec { pos: V2::new(0.0, 0.0), pat: &iso }];
    let rxs = [V2::new(0.0, 3.0)];
    let p = TraceParams { rays_log2: 16, max_refl: 2, max_trans: 2, diff_order: 0, f_ref: 61.25e6, ..TraceParams::default() };
    let n_refl = |o: &super::trace_cpu::TraceOutput| o.paths.iter().filter(|q| q.n_refl == 1).count();
    let o = trace(&geo, &txs, &rxs, &p);
    assert_eq!(n_refl(&o), 1, "CPU: the wall's reflection");
    if let Some(c) = gpu_or_skip("rf_far_tx_reaches_a_small_scene (GPU part)") {
        let _g = c.run.lock().unwrap();
        let eng = gpu::engine::GpuEngine::new(&c, gpu::Variant::Grid, &geo, p.f_ref).unwrap();
        let og = trace_with(&eng, &geo, &txs, &rxs, &p).unwrap();
        assert_eq!(n_refl(&og), 1, "GPU: the wall's reflection");
    }
}

