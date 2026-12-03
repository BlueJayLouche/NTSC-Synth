//! v0.8.113 tests: the heatmap's speed (the fans' UTD sums as tables, `fantab`).
//!
//! * `rf_fan_tables_match_the_exact_sum` — the CPU raster with the fans' tables against every
//!   cell's sum in full (`raster_cpu_exact`): the knife edge, the ghost scene's block and (with
//!   `RF_BENCH=1`) the office floor at 128 cells.

use super::heatmap::{raster_cpu, raster_cpu_exact, HmGrid};
use super::physics::LossyWedge;
use super::scene::Geometry;
use super::scene_json::examples;
use super::trace_cpu::{trace_with, CpuEngine, TraceParams, TxSpec};
use super::worker::Job;
use super::C64;
use std::sync::Arc;

/// Per scene: the trace at the module's defaults (CPU caps), the raster both ways, and per lit
/// cell (above −100 dB of the brightest) the difference in dB. Returns (cells, the 99th
/// percentile, the largest, ms exact, ms tables).
fn compare(k: usize, res: usize) -> (usize, f64, f64, f64, f64) {
    let (name, sc) = examples().into_iter().nth(k).unwrap();
    let tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
    let job = Job { tp: TraceParams { f_ref: f_hm, ..job.tp.clone() }, ..job };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f_hm, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let g = HmGrid::for_bounds(sc.bounds(), res);
    let out = super::worker::pool().install(|| trace_with(&CpuEngine, &geo, &specs, &[], &job.tp)).unwrap();
    let t0 = std::time::Instant::now();
    let ex = super::worker::pool().install(|| raster_cpu_exact(&geo, &out.trees, txs.len(), &g, LossyWedge::Reciprocal));
    let ms_ex = t0.elapsed().as_secs_f64() * 1e3;
    let t1 = std::time::Instant::now();
    let tb = super::worker::pool().install(|| raster_cpu(&geo, &out.trees, txs.len(), &g, LossyWedge::Reciprocal));
    let ms_tb = t1.elapsed().as_secs_f64() * 1e3;
    let db = |v: [f32; 2]| 10.0 * ((v[0] as f64).powi(2) + (v[1] as f64).powi(2)).max(1e-300).log10();
    let top = ex.e[0].iter().map(|&v| db(v)).fold(f64::NEG_INFINITY, f64::max);
    let mut d: Vec<f64> = ex.e[0].iter().zip(&tb.e[0]).filter(|(a, _)| db(**a) > top - 100.0).map(|(a, b)| (db(*a) - db(*b)).abs()).collect();
    if std::env::var_os("RF_WORST").is_some() {
        let mut idx: Vec<usize> = (0..ex.e[0].len()).filter(|&c| db(ex.e[0][c]) > top - 100.0).collect();
        idx.sort_by(|&a, &b| (db(ex.e[0][b]) - db(tb.e[0][b])).abs().total_cmp(&(db(ex.e[0][a]) - db(tb.e[0][a])).abs()));
        for &c in idx.iter().take(12) {
            let p = g.centre(c % g.w, c / g.w);
            let near = geo.verts.iter().map(|v| ((v.p - p).len(), v.p)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
            println!("  cell ({:.2}, {:.2}): exact {:.2} dB, table {:.2} dB (top {top:.1}); nearest vertex ({:.1}, {:.1}) at {:.2} m; cover {}", p.x, p.y, db(ex.e[0][c]), db(tb.e[0][c]), near.1.x, near.1.y, near.0, ex.cover[0][c]);
        }
    }
    d.sort_by(|a, b| a.total_cmp(b));
    let p99 = d.get(d.len() * 99 / 100).copied().unwrap_or(0.0);
    let most = d.last().copied().unwrap_or(0.0);
    println!("{name}: {}×{} cells, {} lit: |Δ| 99th percentile {p99:.4} dB, most {most:.3} dB; exact {ms_ex:.0} ms, tables {ms_tb:.0} ms", g.w, g.h, d.len());
    (d.len(), p99, most, ms_ex, ms_tb)
}

/// (Limits: the knife edge and the ghost scene 99 % of their lit cells within 0.05 dB and all
/// within 0.5 dB — a fan's cells nearer than a quarter cell take its nearest level; the office
/// floor's interference minima ~45 dB under the brightest cell (330 beams cancelling) magnify the
/// tables' ~0.3 % error: 99 % within 0.25 dB, all within 2 dB.)
#[test]
fn rf_fan_tables_match_the_exact_sum() {
    let cap = super::test_cap::Cap::new("rf_fan_tables_match_the_exact_sum", 600.0);
    for (k, res, p_lim, m_lim) in super::test_cap::pick(vec![(3usize, 96usize, 0.05, 0.5), (0, 96, 0.05, 0.5), (4, 128, 0.25, 2.0)], &[0, 1]) {
        let (n, p99, most, _, _) = compare(k, res);
        assert!(n > 1000, "scene {k}: {n} lit cells");
        assert!(p99 < p_lim && most < m_lim, "scene {k}: 99th percentile {p99} dB, most {most} dB");
        cap.check("a scene");
    }
}

/// (by hand) One fan of the ghost scene: its table against the exact sum along angles near a
/// boundary.
#[test]
#[ignore]
fn rf_fan_table_scan() {
    use super::trace_cpu::Root;
    let scene: usize = std::env::var("RF_SCENE").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let (_, sc) = examples().into_iter().nth(scene).unwrap();
    let tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
    let job = Job { tp: TraceParams { f_ref: f_hm, ..job.tp.clone() }, ..job };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f_hm, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let out = trace_with(&CpuEngine, &geo, &specs, &[], &job.tp).unwrap();
    let k = super::physics::wavenumber(f_hm);
    for t in &out.trees {
        let Root::Vertex { v } = t.root else { continue };
        let vx = &geo.verts[v as usize];
        let incs: Vec<&super::trace_cpu::Incident> = t.incident.iter().collect();
        println!("vertex {v} at ({:.1}, {:.1}) θ0 {:.4} n {}: {} incident fields", vx.p.x, vx.p.y, vx.theta0, vx.wedge.n, incs.len());
        let lay = super::fantab::Layout::new(vx.wedge.n, k, &incs, 0.5);
        println!("  {} nodes ({} two-sided), {} levels, s_ref {:.1}", lay.phi.len(), lay.two.iter().filter(|&&x| x).count(), lay.ns, lay.s_ref);
        let d = |inc: &super::trace_cpu::Incident, phi: f64, l: f64| inc.d(&vx.wedge, f_hm, phi, l, LossyWedge::Reciprocal);
        let tab = super::fantab::FanTab::build(lay, &incs, &d);
        for s in [3.0, 60.0] {
            let mut worst = (0.0, 0.0, C64::new(0.0, 0.0), C64::new(0.0, 0.0));
            for i in 0..=4000 {
                let phi = vx.wedge.n * std::f64::consts::PI * i as f64 / 4000.0;
                let ex: C64 = incs.iter().map(|inc| inc.e * d(inc, phi, inc.s_in * s / (inc.s_in + s))).sum();
                let tb = tab.at(phi, s);
                let r = (ex - tb).norm() / ex.norm().max(1e-300);
                if r > worst.0 {
                    worst = (r, phi, ex, tb);
                }
            }
            println!("  s {s}: worst relative error {:.4} at φ {:.5} (exact {:.3e}, table {:.3e})", worst.0, worst.1, worst.2.norm(), worst.3.norm());
            if worst.0 > 0.02 {
                // around the worst angle: the exact sum's steps
                let w0 = worst.1;
                for i in -6..=6 {
                    let phi = w0 + i as f64 * 2e-3;
                    let ex: C64 = incs.iter().map(|inc| inc.e * d(inc, phi, inc.s_in * s / (inc.s_in + s))).sum();
                    println!("    φ {phi:.5}: exact {:.4e} ∠{:.3}, table {:.4e} ∠{:.3}", ex.norm(), ex.arg(), tab.at(phi, s).norm(), tab.at(phi, s).arg());
                }
            }
        }
    }
}

/// (by hand) The office floor's field along a vertical line right of the building (x =
/// `RF_X`, default 70 m), fine: the TX tree's (geometric optics) and the fans' parts and the
/// sum, and where each jumps from one cell to the next.
#[test]
#[ignore]
fn rf_office_line_jumps() {
    use super::trace_cpu::Root;
    let (_, sc) = examples().into_iter().nth(4).unwrap();
    let tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
    let job = Job { tp: TraceParams { f_ref: f_hm, ..job.tp.clone() }, ..job };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f_hm, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let out = super::worker::pool().install(|| trace_with(&CpuEngine, &geo, &specs, &[], &job.tp)).unwrap();
    let x: f64 = std::env::var("RF_X").ok().and_then(|v| v.parse().ok()).unwrap_or(70.0);
    let g = HmGrid { x0: x - 0.025, y1: 60.0, cell: 0.05, w: 1, h: 1000 };
    let txt: Vec<_> = out.trees.iter().filter(|t| matches!(t.root, Root::Tx { .. })).cloned().collect();
    let fans: Vec<_> = out.trees.iter().filter(|t| !matches!(t.root, Root::Tx { .. })).cloned().collect();
    let go = raster_cpu(&geo, &txt, 1, &g, LossyWedge::Reciprocal);
    let fd = raster_cpu(&geo, &fans, 1, &g, LossyWedge::Reciprocal);
    let c = |v: [f32; 2]| C64::new(v[0] as f64, v[1] as f64);
    let db = |z: C64| 20.0 * z.norm().max(1e-300).log10();
    println!("x = {x}: jumps of more than 1.5 dB between cells 5 cm apart (y, GO before → after, fans before → after, sum before → after)");
    for j in 1..g.h {
        let y = g.y1 - (j as f64 + 0.5) * g.cell;
        let (g0, g1, f0, f1) = (c(go.e[0][j - 1]), c(go.e[0][j]), c(fd.e[0][j - 1]), c(fd.e[0][j]));
        let (s0, s1) = (g0 + f0, g1 + f1);
        let jump = |a: C64, b: C64| (db(a) - db(b)).abs() > 1.5 && (a - b).norm() > 0.1 * a.norm().max(b.norm());
        if jump(s0, s1) || jump(g0, g1) {
            println!("  y {y:7.3}: GO {:7.2} → {:7.2} dB, fans {:7.2} → {:7.2} dB, sum {:7.2} → {:7.2} dB{}", db(g0), db(g1), db(f0), db(f1), db(s0), db(s1), if jump(s0, s1) { "   ← the sum jumps" } else { "" });
        }
    }
}

/// (by hand) The TX tree's beams over two points either side of a jump (`RF_P`: x,y1,y2): each
/// beam's history (its interactions back to the TX), virtual source and field.
#[test]
#[ignore]
fn rf_office_beams_at() {
    use super::trace_cpu::{Root, NONE};
    use super::V2;
    let (_, sc) = examples().into_iter().nth(4).unwrap();
    let tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
    let job = Job { tp: TraceParams { f_ref: f_hm, ..job.tp.clone() }, ..job };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f_hm, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let out = super::worker::pool().install(|| trace_with(&CpuEngine, &geo, &specs, &[], &job.tp)).unwrap();
    let v: Vec<f64> = std::env::var("RF_P").unwrap_or_else(|_| "70,48.6,48.55".into()).split(',').map(|x| x.parse().unwrap()).collect();
    let g = HmGrid { x0: v[0] - 1.0, y1: 80.0, cell: 0.05, w: 40, h: 1600 };
    let k = super::physics::wavenumber(f_hm);
    for &y in &v[1..] {
        let p = V2::new(v[0], y);
        println!("point ({:.3}, {:.3}):", p.x, p.y);
        for (ti, t) in out.trees.iter().enumerate() {
            if !matches!(t.root, Root::Tx { .. }) && std::env::var_os("RF_FANS").is_none() {
                continue;
            }
            for r in 0..t.recs.len() {
                if !t.is_quad(r) {
                    continue;
                }
                let a = &t.recs[r];
                let b = &t.recs[a.next as usize];
                let poly = [a.o, super::heatmap::far_end(a, &g), super::heatmap::far_end(b, &g), b.o];
                // inside the quad (both orientations)
                let mut pos = 0;
                let mut neg = 0;
                for m in 0..4 {
                    let (e0, e1) = (poly[m], poly[(m + 1) % 4]);
                    let c = (e1 - e0).cross(p - e0);
                    if c > 0.0 {
                        pos += 1;
                    } else if c < 0.0 {
                        neg += 1;
                    }
                }
                if pos != 4 && neg != 4 {
                    continue;
                }
                // its history: (hit primitive, reflected / transmitted) back to the root
                let mut hist = Vec::new();
                let mut q = r;
                loop {
                    let rq = &t.recs[q];
                    if rq.parent == NONE {
                        break;
                    }
                    let par = &t.recs[rq.parent as usize];
                    hist.push(format!("{}{}", if par.child_r as usize == q { "R" } else { "T" }, rq.from));
                    q = rq.parent as usize;
                }
                hist.reverse();
                let s = (p - a.xv).len();
                let amp = a.amp;
                let e = amp * super::physics::free_space(k, s);
                println!("  tree {ti} rec {r} depth {} nr {} nt {} boundary {}/{} xv ({:.2}, {:.2}) |amp| {:.3e} field {:.2} dB ∠{:.2}: {}", a.depth, a.nr, a.nt, a.boundary, b.boundary, a.xv.x, a.xv.y, amp.norm(), 20.0 * e.norm().log10(), e.arg(), hist.join(" "));
            }
        }
    }
    for (i, pr) in geo.prims.iter().enumerate().take(80) {
        println!("  prim {i}: ({:.1}, {:.1}) – ({:.1}, {:.1})", pr.a.x, pr.a.y, pr.b.x, pr.b.y);
    }
}

/// (by hand) Each fan's field at points along x = `RF_X` (y from `RF_Y0` down, 5 cm steps, 9
/// points): which fan makes a band.
#[test]
#[ignore]
fn rf_office_fans_at() {
    use super::trace_cpu::Root;
    let (_, sc) = examples().into_iter().nth(4).unwrap();
    let tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
    let job = Job { tp: TraceParams { f_ref: f_hm, ..job.tp.clone() }, ..job };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f_hm, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let out = super::worker::pool().install(|| trace_with(&CpuEngine, &geo, &specs, &[], &job.tp)).unwrap();
    let x: f64 = std::env::var("RF_X").ok().and_then(|v| v.parse().ok()).unwrap_or(70.0);
    let y0: f64 = std::env::var("RF_Y0").ok().and_then(|v| v.parse().ok()).unwrap_or(36.2);
    let g = HmGrid { x0: x - 0.025, y1: y0 + 0.025, cell: 0.05, w: 1, h: 9 };
    let db = |v: [f32; 2]| 10.0 * ((v[0] as f64).powi(2) + (v[1] as f64).powi(2)).max(1e-300).log10();
    for (ti, t) in out.trees.iter().enumerate() {
        let Root::Vertex { v } = t.root else { continue };
        let r = if std::env::var_os("RF_EXACT").is_some() { raster_cpu_exact(&geo, std::slice::from_ref(t), 1, &g, LossyWedge::Reciprocal) } else { raster_cpu(&geo, std::slice::from_ref(t), 1, &g, LossyWedge::Reciprocal) };
        let vals: Vec<f64> = r.e[0].iter().map(|&e| db(e)).collect();
        let (lo, hi) = vals.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &v| (a.min(v), b.max(v)));
        if hi > -60.0 && hi - lo > 3.0 {
            let vx = &geo.verts[v as usize];
            println!("tree {ti} vertex {v} ({:.1}, {:.1}) n {}: {:?} (incident fields: {}, of them tb {}, slope {})", vx.p.x, vx.p.y, vx.wedge.n, vals.iter().map(|v| (v * 10.0).round() / 10.0).collect::<Vec<_>>(), t.incident.len(), t.incident.iter().filter(|i| i.tb).count(), t.incident.iter().filter(|i| i.slope != 0).count());
        }
    }
}

/// (by hand) One office vertex's (`RF_V`) incident fields' terms across φ = `RF_PHI` ± 0.006 at
/// s = `RF_S`: which field steps where.
#[test]
#[ignore]
fn rf_office_vertex_terms() {
    use super::trace_cpu::Root;
    let (_, sc) = examples().into_iter().nth(4).unwrap();
    let tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
    let job = Job { tp: TraceParams { f_ref: f_hm, ..job.tp.clone() }, ..job };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f_hm, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let out = super::worker::pool().install(|| trace_with(&CpuEngine, &geo, &specs, &[], &job.tp)).unwrap();
    let env = |k: &str, d: f64| std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d);
    let (vw, phi0, s) = (env("RF_V", 24.0) as u32, env("RF_PHI", std::f64::consts::PI), env("RF_S", 35.0));
    for t in &out.trees {
        if t.root != (Root::Vertex { v: vw }) {
            continue;
        }
        let vx = &geo.verts[vw as usize];
        println!("vertex {vw} ({:.1}, {:.1}) n {} θ0 {:.4}", vx.p.x, vx.p.y, vx.wedge.n, vx.theta0);
        for (ii, inc) in t.incident.iter().enumerate() {
            let vals: Vec<f64> = (-6..=6).map(|j| {
                let phi = phi0 + j as f64 * 1e-3;
                let l = inc.s_in * s / (inc.s_in + s);
                20.0 * (inc.e * inc.d(&vx.wedge, f_hm, phi, l, LossyWedge::Reciprocal)).norm().max(1e-300).log10()
            }).collect();
            let (lo, hi) = vals.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &v| (a.min(v), b.max(v)));
            if hi > -70.0 && hi - lo > 2.0 {
                println!("  inc {ii}: φ' {:.4} s' {:.2} slope {} tb {} |e| {:.2e}: {:?}", inc.phi_p, inc.s_in, inc.slope, inc.tb, inc.e.norm(), vals.iter().map(|v| (v * 10.0).round() / 10.0).collect::<Vec<_>>());
            }
        }
    }
}
