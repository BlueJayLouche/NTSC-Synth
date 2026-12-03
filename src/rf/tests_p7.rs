//! P7 tests: the CPU / GPU budget, the depth limit, the precursor, double diffraction, auto
//! levels, the GPU convolution and split submissions (`cargo test … --lib -- rf_`). GPU tests
//! run on any wgpu adapter (here lavapipe) and skip where none exists.

use super::budget;
use super::channel::{time_limit, tl_keep, Band, PathCoef, TimeLimit, PRE_DEFAULT};
use super::gpu::{self, Ctx};
use super::heatmap::{make_image, Field, HmGrid, ImgSet, Raster};
use super::physics::{free_space, free_space_nodelay, wavenumber, Material, Pol, C0};
use super::scene::{Block, Geometry, Scene, Wall};
use super::scene_json::{examples, AntJ, Data, SceneJ, WallJ};
use super::trace_cpu::{chain_att, trace, trace_with, TraceParams, TxSpec};
use super::worker::{compute_once, ChannelSet, Job};
use super::{C64, V2};
use crate::patch::band::BandFrame;
use crate::patch::{Io, Module, Raster as PRaster, Viz};
use crate::standard::{Standard, System};
use rustfft::num_complex::Complex32 as C;
use std::sync::Arc;

fn db(p: f64) -> f64 {
    10.0 * p.max(1e-300).log10()
}

fn gpu_or_skip(test: &str) -> Option<Arc<Ctx>> {
    match gpu::context(true) {
        Ok(c) => Some(c),
        Err(e) => {
            eprintln!("{test}: skipped ({e})");
            None
        }
    }
}

// ------------------------------------------------------------------------------------------------
// the precursor (DECISIONS 209 / 219 → 273)

/// The six band widths (NTSC / PAL × 2, 3, 4) from 54 MHz.
fn bands() -> Vec<(&'static str, Band)> {
    let (fn_, fp) = (14_318_181.8, 17_734_475.0);
    vec![("NTSC ×2", Band::from_start(54e6, 2.0 * fn_)), ("NTSC ×3", Band::from_start(54e6, 3.0 * fn_)), ("NTSC ×4", Band::from_start(54e6, 4.0 * fn_)), ("PAL ×2", Band::from_start(54e6, 2.0 * fp)), ("PAL ×3", Band::from_start(54e6, 3.0 * fp)), ("PAL ×4", Band::from_start(54e6, 4.0 * fp))]
}

/// Distances from the band edges (MHz) the precursor's error is measured at.
const EDGE_MHZ: [f64; 7] = [0.25, 0.5, 0.75, 1.0, 1.25, 2.0, 3.0];

/// Largest level error (dB) of the time-limited channel of one free-space path against the
/// exact ½H0, over paths of 8 fractional delays (the worker's guard: the room the path leaves),
/// at the bins nearest `EDGE_MHZ` from either band edge and in the middle 80 % of the band; and
/// L.
fn precursor_error(band: &Band, pre: usize) -> ([f64; 7], f64, usize) {
    let grid = band.coarse();
    let (mut e_edge, mut e_in, mut l_out) = ([0.0f64; 7], 0.0f64, 0);
    for k in 0..8 {
        let d = 100.0 + k as f64 * C0 / band.fs / 8.0 + 0.37;
        let tau = d / C0;
        let pc = PathCoef { tau, c: grid.iter().map(|&f| free_space_nodelay(wavenumber(f), d)).collect() };
        let tl0 = TimeLimit { pre, ..TimeLimit::default() };
        let (_, _, n) = tl_keep(band, std::slice::from_ref(&pc), &tl0);
        let l = n / 4;
        let room = l - pre;
        let guard = room.saturating_sub((tau * band.fs).ceil() as usize + tl0.taper).max(tl0.guard);
        let taps = time_limit(band, &grid, std::slice::from_ref(&pc), &TimeLimit { guard, ..tl0 });
        l_out = taps.l;
        let err = |nu: f64| -> f64 {
            let i = (nu.round() as isize).rem_euclid(n as isize) as usize;
            let nu = if i < n / 2 { i as f64 } else { i as f64 - n as f64 };
            let f = band.fc + nu * band.fs / n as f64;
            (db(taps.h_band(i).norm_sqr()) - db(free_space(wavenumber(f), d).norm_sqr())).abs()
        };
        let bin = band.fs / n as f64;
        for (q, &mhz) in EDGE_MHZ.iter().enumerate() {
            let off = (0.5 * band.fs - mhz * 1e6) / bin;
            e_edge[q] = e_edge[q].max(err(-off)).max(err(off));
        }
        for i in 0..n {
            let nu = if i < n / 2 { i as f64 } else { i as f64 - n as f64 };
            if nu.abs() * bin < 0.4 * band.fs {
                e_in = e_in.max(err(nu));
            }
        }
    }
    (e_edge, e_in, l_out)
}

/// The default precursor (160 taps) keeps the level within 0.13 dB 1.25 MHz from the band edges
/// at every band width (channel 2's vision carrier with the band at 54 MHz; 32 taps: up to 0.52
/// dB over the paths' fractional delays, DECISIONS 219) and ≤ 0.016 dB in the middle 80 %
/// (32: 0.06), without lengthening the FIR (L as with 32 taps at the default 20 µs); its bulk
/// delay is 160 samples.
#[test]
fn rf_precursor_default_keeps_band_edges() {
    let _cap = super::test_cap::Cap::new("rf_precursor_default_keeps_band_edges", 120.0);
    assert_eq!(TimeLimit::default().pre, PRE_DEFAULT);
    for (name, b) in bands() {
        let (e32, _, l32) = precursor_error(&b, 32);
        let (e, ei, l) = precursor_error(&b, PRE_DEFAULT);
        eprintln!("{name}: at 1.25 / 0.5 MHz from the edges {:.3} / {:.3} dB with 32 taps, {:.3} / {:.3} dB with {PRE_DEFAULT} (middle {ei:.4}); L {l32} → {l}, bulk delay {:.2} µs", e32[4], e32[1], e[4], e[1], PRE_DEFAULT as f64 / b.fs * 1e6);
        assert!(e[4] < 0.13 && ei < 0.016, "{name}: edge {} middle {ei}", e[4]);
        assert!(e[4] < 0.75 * e32[4], "{name}: not better than 32 taps");
        assert_eq!(l, l32, "{name}: the FIR grew");
    }
}

/// (ignored: the measurement behind the default) Error at `EDGE_MHZ` from the edges, L and the
/// bulk delay per precursor length.
#[test]
#[ignore]
fn rf_precursor_error_vs_length() {
    // (quick: NTSC ×3 and PAL ×4 at 32 / 160 / 256 taps — the old default, the new one and the
    // first length that lengthens the FIR; RF_BENCH: the six widths × eight lengths)
    let cap = super::test_cap::Cap::new("rf_precursor_error_vs_length", 120.0);
    for (name, b) in super::test_cap::pick(bands(), &[1, 5]) {
        for pre in super::test_cap::pick(vec![16usize, 32, 64, 96, 128, 160, 256, 512], &[1, 5, 6]) {
            let (e, ei, l) = precursor_error(&b, pre);
            assert!(e.iter().all(|v| v.is_finite()) && ei.is_finite() && l > pre);
            cap.check(name);
            let es: Vec<String> = e.iter().zip(EDGE_MHZ).map(|(v, m)| format!("{m}:{v:.3}")).collect();
            println!("{name:8} pre {pre:3}: L {l:5}, bulk {:5.2} µs, middle {ei:.4} dB, from the edges (MHz: dB) {}", pre as f64 / b.fs * 1e6, es.join(" "));
        }
    }
}

// ------------------------------------------------------------------------------------------------
// the depth limit (DECISIONS 271)

/// Eight parallel walls between a TX and a probe (each 400 m long: their ends are far away).
fn walls8(mat: Material, t: f64) -> Geometry {
    Geometry::build(&Scene { walls: (1..=8).map(|i| Wall { a: V2::new(10.0 * i as f64, -200.0), b: V2::new(10.0 * i as f64, 200.0), mat, t }).collect(), ..Scene::default() })
}

/// A path ends by the loss of its interactions, not by a count: through eight plasterboard
/// walls (0.1 dB each at VHF) the direct path exists with the default depth (40 dB) and the
/// default count cap (12) — the old count (4) dropped it, leaving the hard-edged hole of the P5
/// snapshots — and its level is free space × Π|T|²; through eight 1.5 m concrete walls (Π|T|
/// beyond the depth) it ends exactly as the depth says (and exists with 100 dB), both directions
/// alike; the GPU tracer finds the same paths.
#[test]
fn rf_depth_limit_by_loss_not_by_count() {
    let _cap = super::test_cap::Cap::new("rf_depth_limit_by_loss_not_by_count", 120.0);
    let f = 61.25e6;
    let iso = |_: f64| C64::new(1.0, 0.0);
    let (tx, rx) = (V2::new(0.0, 0.0), V2::new(90.0, 3.0));
    let direct = |o: &super::trace_cpu::TraceOutput| o.paths.iter().find(|p| p.n_refl == 0 && p.n_diff == 0 && p.tx == 0 && p.rx == 0).cloned();
    let new = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 0, depth_db: super::module::DEPTH_DB as f64, f_ref: f, ..TraceParams::default() };
    let old = TraceParams { max_trans: 4, depth_db: f64::INFINITY, ..new.clone() };
    // plasterboard: transparent at VHF
    let geo = walls8(Material::Plasterboard, 0.1);
    let o_old = trace(&geo, &[TxSpec { pos: tx, pat: &iso }], &[rx], &old);
    assert!(direct(&o_old).is_none(), "the old count of 4 walls kept the direct path");
    let o_new = trace(&geo, &[TxSpec { pos: tx, pat: &iso }], &[rx], &new);
    let p = direct(&o_new).expect("the direct path through 8 plasterboard walls");
    assert_eq!(p.trans.len(), 8);
    let t2: f64 = p.trans.iter().map(|&(w, c)| geo.prims[w as usize].surf.trans(Pol::V, f, c).norm_sqr()).product();
    let lvl = db(super::channel::path_coef(&geo, &p, f, &|_, _| C64::new(1.0, 0.0), &|_, _| C64::new(1.0, 0.0), super::physics::LossyWedge::Reciprocal).norm_sqr());
    let want = db(free_space_nodelay(wavenumber(f), p.len).norm_sqr() * t2);
    eprintln!("8 plasterboard walls: Π|T|² {:.2} dB, direct path {lvl:.3} dB (want {want:.3}); {} paths (old count: {})", db(t2), o_new.paths.len(), o_old.paths.len());
    assert!((lvl - want).abs() < 1e-9 && db(t2) > -3.0);
    // concrete: the direct path's interaction loss decides
    let geo_c = walls8(Material::Concrete, 1.5);
    let o_c = trace(&geo_c, &[TxSpec { pos: tx, pat: &iso }], &[rx], &TraceParams { max_trans: 16, ..new.clone() });
    let o_deep = trace(&geo_c, &[TxSpec { pos: tx, pat: &iso }], &[rx], &TraceParams { max_trans: 16, depth_db: 100.0, ..new.clone() });
    let pd = direct(&o_deep).expect("with 100 dB depth");
    let ch = super::trace_cpu::Chain { pts: pd.pts.clone(), cos_r: Vec::new(), trans: pd.trans.clone(), lossy_db: 0.0, len: pd.len };
    let att_db = 20.0 * chain_att(&geo_c, &ch, &[], f).log10();
    eprintln!("8 concrete walls of 1.5 m: interaction loss {att_db:.1} dB: direct path {} at 40 dB depth", if direct(&o_c).is_some() { "kept" } else { "ended" });
    assert!(att_db < -(super::module::DEPTH_DB as f64), "the test needs walls beyond the depth");
    assert_eq!(direct(&o_c).is_some(), att_db >= -(super::module::DEPTH_DB as f64), "the depth decides exactly");
    // every final path of the default run respects the depth (its whole R / T product)
    for q in &o_new.paths {
        let c = super::trace_cpu::Chain { pts: q.pts.clone(), cos_r: q.ev.iter().filter_map(|e| if let super::trace_cpu::Ev::R { cos, .. } = e { Some(*cos) } else { None }).collect(), trans: q.trans.clone(), lossy_db: q.lossy_db, len: q.len };
        let seq: Vec<u32> = q.ev.iter().filter_map(|e| if let super::trace_cpu::Ev::R { prim, .. } = e { Some(*prim) } else { None }).collect();
        assert!(20.0 * chain_att(&geo, &c, &seq, f).log10() >= -(super::module::DEPTH_DB as f64) - 1e-9);
    }
    // reciprocity: the same path set from the other end
    let o_rev = trace(&geo, &[TxSpec { pos: rx, pat: &iso }], &[tx], &new);
    assert_eq!(o_rev.paths.len(), o_new.paths.len(), "reciprocal path set");
    // the GPU tracer: the same paths
    if let Some(c) = gpu_or_skip("rf_depth_limit_by_loss_not_by_count (GPU part)") {
        for var in [gpu::Variant::Rt, gpu::Variant::Grid] {
            if c.usable(var).is_err() {
                continue;
            }
            let _g = c.run.lock().unwrap();
            let eng = gpu::engine::GpuEngine::new(&c, var, &geo, f).unwrap();
            let og = trace_with(&eng, &geo, &[TxSpec { pos: tx, pat: &iso }], &[rx], &new).unwrap();
            let mut a: Vec<u64> = o_new.paths.iter().map(|p| p.hash).collect();
            let mut b: Vec<u64> = og.paths.iter().map(|p| p.hash).collect();
            a.sort();
            b.sort();
            eprintln!("GPU {:?}: {} paths (CPU {})", var, b.len(), a.len());
            assert_eq!(a, b, "{var:?}: GPU path set");
        }
    }
}

// ------------------------------------------------------------------------------------------------
// double diffraction behind a building (DECISIONS 272)

/// The exact 2D TMz field (relative to the source's free-space field) of a line source beside a
/// PEC rectangle at the points `obs`: EFIE, pulse basis, point matching (λ/12 segments; the self
/// term with the small-argument Hankel form). A reference that knows nothing of rays.
fn mom_pec_rect(rect: [f64; 4], src: V2, f: f64, obs: &[V2]) -> Vec<f64> {
    use super::physics::hankel2_0;
    let k = wavenumber(f);
    let lam = C0 / f;
    let [x0, y0, x1, y1] = rect;
    let (mut pts, mut ws) = (Vec::new(), Vec::new());
    for (a, b) in [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))] {
        let l: f64 = ((b.0 - a.0) as f64).hypot(b.1 - a.1);
        let n = (l / (lam / 12.0)).ceil() as usize;
        for i in 0..n {
            let t = (i as f64 + 0.5) / n as f64;
            pts.push(V2::new(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t));
            ws.push(l / n as f64);
        }
    }
    let n = pts.len();
    let g = 1.781_072_418;
    let z: Vec<Vec<C64>> = (0..n)
        .map(|m| {
            (0..n)
                .map(|j| if m == j { C64::new(ws[m], -ws[m] * 2.0 / std::f64::consts::PI * ((g * k * ws[m] / 4.0).ln() - 1.0)) } else { hankel2_0(k * (pts[m] - pts[j]).len()) * ws[j] })
                .collect()
        })
        .collect();
    let rhs: Vec<Vec<C64>> = pts.iter().map(|p| vec![-hankel2_0(k * (*p - src).len())]).collect();
    let jv = super::antenna::solve_dense(z, rhs);
    obs.iter()
        .map(|q| {
            let ei = hankel2_0(k * (*q - src).len());
            let es: C64 = (0..n).map(|j| jv[j][0] * ws[j] * hankel2_0(k * (*q - pts[j]).len())).sum();
            20.0 * ((ei + es).norm() / ei.norm()).log10()
        })
        .collect()
}

/// Behind a building (the ghost scene's 20 × 100 m block; PEC here, where an exact 2D solution
/// is cheap) the field comes from double diffraction round its corners (2D: no roof). Its
/// corner-to-corner legs run along the block's sides, where TMz's leading-order field vanishes
/// (a soft face): P5's order 1 — and order 2 without the grazing pair — left the area black. With
/// the grazing pair's slope diffraction (`graze_pair`, `graze` on: the module's default, from
/// order 1) the tracer
/// follows the exact MoM field: the local mean power behind the block (patches of 3 × 3 points
/// 2 m apart: the two routes round the block interfere, and their relative phase is where the
/// order-2 model errs) within 3 dB, and across the far corner's shadow boundary (the side's line
/// beyond the corner) point by point within 2 dB, joining the field beside the block smoothly.
#[test]
fn rf_grazing_double_diffraction_matches_mom() {
    let _cap = super::test_cap::Cap::new("rf_grazing_double_diffraction_matches_mom", 120.0);
    let f = 61.25e6;
    let rect = [220.0, 30.0, 240.0, 130.0];
    let geo = Geometry::build(&Scene { blocks: vec![Block { poly: vec![V2::new(rect[0], rect[1]), V2::new(rect[2], rect[1]), V2::new(rect[2], rect[3]), V2::new(rect[0], rect[3])], mat: Material::Metal }], ..Scene::default() });
    let iso = |_: f64| C64::new(1.0, 0.0);
    let src = V2::new(20.0, 80.0);
    let txs = [TxSpec { pos: src, pat: &iso }];
    let centres = [V2::new(260.0, 80.0), V2::new(252.0, 60.0), V2::new(258.0, 100.0), V2::new(300.0, 80.0), V2::new(280.0, 45.0)];
    let behind: Vec<V2> = centres.iter().flat_map(|c| (0..9).map(move |q| *c + V2::new(2.0 * (q % 3) as f64 - 2.0, 2.0 * (q / 3) as f64 - 2.0))).collect();
    let line: Vec<V2> = (0..=12).map(|i| V2::new(262.0, 118.0 + 2.0 * i as f64)).collect();
    let obs: Vec<V2> = behind.iter().chain(line.iter()).copied().collect();
    let mom = mom_pec_rect(rect, src, f, &obs);
    let level = |o: &super::trace_cpu::TraceOutput, ri: usize| -> f64 {
        let ps: Vec<&super::trace_cpu::Path> = o.paths.iter().filter(|p| p.rx == ri as u32).collect();
        let h = super::channel::h_at(&geo, &ps, f, &|_, _| C64::new(1.0, 0.0), &|_, _| C64::new(1.0, 0.0), super::physics::LossyWedge::Reciprocal);
        let fs = free_space(wavenumber(f), (obs[ri] - src).len());
        20.0 * (h.norm() / fs.norm()).max(1e-30).log10()
    };
    let p1 = TraceParams { rays_log2: 12, max_refl: 2, max_trans: 4, diff_order: 1, f_ref: f, ..TraceParams::default() };
    let o1 = trace(&geo, &txs, &obs, &p1);
    // the module's default: order 1 with the grazing pairs (and order 2 with them: the same here)
    let o2 = trace(&geo, &txs, &obs, &TraceParams { graze: true, ..p1.clone() });
    let o3 = trace(&geo, &txs, &obs, &TraceParams { graze: true, diff_order: 2, ..p1.clone() });
    let o4 = trace(&geo, &txs, &obs, &TraceParams { diff_order: 2, ..p1.clone() });
    let mut worst = 0.0f64;
    for (ri, q) in obs.iter().enumerate() {
        let (l1, l2) = (level(&o1, ri), level(&o2, ri));
        let n2 = o2.paths.iter().filter(|p| p.rx == ri as u32).count();
        if ri >= behind.len() || ri % 9 == 4 {
            eprintln!("({:5.1}, {:5.1}): MoM {:7.2} dB, tracer order 1 {:7.2}, order 2 {:7.2} ({n2} paths): Δ {:+.2}", q.x, q.y, mom[ri], l1, l2, l2 - mom[ri]);
        }
        if ri < behind.len() {
            assert!(l1 < -200.0 && level(&o4, ri) < -200.0, "order 1 / order 2 without grazing pairs reach behind the building");
            assert!((level(&o3, ri) - l2).abs() < 1.0, "order 2 with grazing pairs differs");
        }
    }
    let mean = |v: &mut dyn Iterator<Item = f64>| -> f64 { let x: Vec<f64> = v.collect(); 10.0 * (x.iter().map(|d| 10f64.powf(d / 10.0)).sum::<f64>() / x.len() as f64).log10() };
    for (ci, c) in centres.iter().enumerate() {
        let m = mean(&mut (0..9).map(|q| mom[9 * ci + q]));
        let t = mean(&mut (0..9).map(|q| level(&o2, 9 * ci + q)));
        eprintln!("patch at ({}, {}): mean power MoM {m:.2} dB, tracer {t:.2} dB: Δ {:+.2}", c.x, c.y, t - m);
        worst = worst.max((t - m).abs());
    }
    let dl: Vec<f64> = (0..line.len()).map(|i| level(&o2, behind.len() + i) - mom[behind.len() + i]).collect();
    eprintln!("behind: worst |Δ| {worst:.2} dB; across the boundary: Δ {:?}", dl.iter().map(|d| format!("{d:+.2}")).collect::<Vec<_>>());
    assert!(worst < 3.0, "behind the building: {worst} dB from the exact field");
    assert!(dl.iter().all(|d| d.abs() < 2.0), "across the far corner's shadow boundary: {dl:?}");
}

// ------------------------------------------------------------------------------------------------
// auto levels (DECISIONS 274)

/// Auto levels follow the field: top at its 99.5th percentile rounded up to 5 dB, bottom at its
/// 1st percentile (rounded down) but at most top − (hm_db_hi − hm_db_lo); the image's set holds
/// the levels used (the colour bar reads them); Fixed keeps the levels as set.
#[test]
fn rf_heatmap_auto_levels_follow_the_field() {
    let _cap = super::test_cap::Cap::new("rf_heatmap_auto_levels_follow_the_field", 120.0);
    let g = HmGrid { x0: 0.0, y1: 100.0, cell: 1.0, w: 100, h: 100 };
    // a field of −10 … −45 dBm (a small world's) and a region of no field
    let e: Vec<[f32; 2]> = (0..g.len()).map(|c| {
        let x = (c % 100) as f64;
        if x >= 90.0 { [0.0, 0.0] } else { let a = 10f64.powf((-10.0 - 35.0 * x / 89.0) / 20.0); [a as f32, 0.0] }
    }).collect();
    let f = Field { grid: g, f_hz: 61.25e6, raster: Raster { e: vec![e], cover: vec![vec![1; g.len()]], quads: 0, frags: 0, work: 0.0, work_fixed: 0.0 }, backend: gpu::Backend::Cpu, fixed: false, notes: Vec::new(), ms_trace: 0.0, ms_raster: 0.0 };
    let w = [(0usize, C64::new(1.0, 0.0))];
    let s = ImgSet { q: 0, src: 0, db_lo: -90.0, db_hi: -10.0, grad: 0, wave_s: 3.0, auto: true };
    let im = make_image(&f, &w, &s, 1, 100.0);
    eprintln!("auto: {} … {} dBm", im.set.db_lo, im.set.db_hi);
    assert_eq!((im.set.db_lo, im.set.db_hi), (-45.0, -10.0));
    // the colours span the gradient (bottom colour at the weakest cells, top at the strongest)
    let lut = super::heatmap::grad_lut(0);
    assert_eq!(&im.rgba[0][..3], &lut[255][..]);
    assert_eq!(&im.rgba[89][..3], &lut[0][..]);
    // the span is capped by the set levels
    let s2 = ImgSet { db_lo: -30.0, db_hi: -10.0, ..s };
    let im2 = make_image(&f, &w, &s2, 1, 100.0);
    assert_eq!((im2.set.db_lo, im2.set.db_hi), (-30.0, -10.0));
    // fixed
    let im3 = make_image(&f, &w, &ImgSet { auto: false, ..s }, 1, 100.0);
    assert_eq!((im3.set.db_lo, im3.set.db_hi), (-90.0, -10.0));
}

// ------------------------------------------------------------------------------------------------
// the GPU convolution (DECISIONS 275)

/// A channel set of the metal-wall scene (residential noise) for the feed b1 → jacks 1 and 2.
fn conv_set(version: u64, probe_x: f64) -> Arc<ChannelSet> {
    let mut sc = SceneJ::default();
    sc.walls = vec![WallJ { id: 1, a: [220.0, 20.0], b: [220.0, 180.0], mat: "metal".into(), t: 0.01, extra: Default::default() }];
    sc.ants = vec![
        AntJ { id: 1, role: "tx".into(), kind: "isotropic".into(), pos: [20.0, 100.0], feed: "b1".into(), ..Default::default() },
        AntJ { id: 2, role: "rx".into(), kind: "isotropic".into(), pos: [probe_x, 100.0], out: 1, ..Default::default() },
        AntJ { id: 3, role: "rx".into(), kind: "isotropic".into(), pos: [probe_x, 60.0], out: 2, ..Default::default() },
    ];
    let j = Job { version, scene: Arc::new(sc), env: 3, tp: TraceParams { rays_log2: 10, max_refl: 2, max_trans: 2, diff_order: 1, ..TraceParams::default() }, ..Job::default() };
    let j = Job { tp: TraceParams { f_ref: j.band.fc, ..j.tp.clone() }, ..j };
    Arc::new(compute_once(&j))
}

/// The GPU's overlap-save equals the CPU's (`Conv::run`) frame by frame — blocks, history across
/// frames, the noise bins at the same offsets, the crossfade to a new set — within f32 rounding
/// (rms of the difference ≤ 1e-5 of the signal's), also when its frame is cut into parts of one
/// block (the ≤ 2 ms submissions).
#[test]
fn rf_gpu_convolution_matches_cpu() {
    let _cap = super::test_cap::Cap::new("rf_gpu_convolution_matches_cpu", 120.0);
    let Some(c) = gpu_or_skip("rf_gpu_convolution_matches_cpu") else { return };
    let pipe = c.conv_usable().expect("the convolution's pipelines on this adapter");
    let s1 = conv_set(1, 70.0);
    let s2 = conv_set(2, 71.3);
    let nb = 3 * 525 * 910;
    let mut rng = crate::dsp::Rng(0x5EED);
    let mut cpu = super::conv::Conv::default();
    cpu.salt = 77;
    let cache = std::sync::Mutex::new(gpu::conv::Cache::default());
    let want = [true, true, false, false];
    let mut worst = 0.0f64;
    for (fr, split) in [(0usize, 0u32), (1, 0), (2, 1), (3, 0)] {
        // a tone and noise on b1 (feed slot 8)
        let x: Vec<C> = (0..nb).map(|i| { let ph = 0.013 * i as f32; C::new(ph.cos() + 0.3 * rng.gauss(), ph.sin() + 0.3 * rng.gauss()) * 0.1 }).collect();
        let mut feeds_o: Vec<Option<Vec<C>>> = vec![None; super::worker::N_FEEDS];
        feeds_o[8] = Some(x.clone());
        let (set, old) = match fr {
            0 | 1 => (&s1, None),
            2 => (&s2, Some(&s1)),
            _ => (&s2, None),
        };
        let st = cpu.state();
        let feeds: Vec<Option<&[C]>> = feeds_o.iter().map(|f| f.as_deref()).collect();
        let mut o_cpu: Vec<Vec<C>> = vec![Vec::new(); 4];
        {
            let mut outs: Vec<Option<&mut Vec<C>>> = o_cpu.iter_mut().zip(want).map(|(v, w)| w.then_some(v)).collect();
            cpu.run(&feeds, nb, set, old.map(|v| &**v), &mut outs);
        }
        gpu::ctx::SPLIT_FOR_TEST.store(split, std::sync::atomic::Ordering::Relaxed);
        let fi = gpu::conv::FrameIn { feeds: &feeds_o, hist: st.hist(), blocks0: st.blocks(), salt: st.salt, nb, set, old: old.map(|v| &**v), want };
        let r = {
            let _g = c.run.lock().unwrap();
            gpu::conv::run(&c, pipe, &cache, &fi)
        };
        gpu::ctx::SPLIT_FOR_TEST.store(0, std::sync::atomic::Ordering::Relaxed);
        let (o_gpu, ns) = r.expect("GPU convolution");
        for j in 0..2 {
            let a = &o_cpu[j];
            let b = o_gpu[j].as_ref().unwrap();
            assert_eq!(a.len(), b.len());
            let (mut se, mut ss) = (0.0f64, 0.0f64);
            for (u, v) in a.iter().zip(b) {
                se += (*u - *v).norm_sqr() as f64;
                ss += u.norm_sqr() as f64;
            }
            let rel = (se / ss.max(1e-300)).sqrt();
            worst = worst.max(rel);
            eprintln!("frame {fr} (parts of {}), jack {}: rms difference {rel:.2e} of the signal, GPU {:.1} ms", if split > 0 { split.to_string() } else { "all".into() }, j + 1, ns * 1e-6);
            assert!(rel < 1e-5, "frame {fr} jack {}: {rel}", j + 1);
        }
    }
    eprintln!("worst {worst:.2e}");
}

/// The module with `conv` GPU: its probe output is the CPU module's one frame later (the GPU's
/// frames, or the CPU's for a frame the GPU did not finish in time), and the face says so.
#[test]
fn rf_gpu_convolution_through_the_module_is_one_frame_later() {
    let _cap = super::test_cap::Cap::exclusive("rf_gpu_convolution_through_the_module_is_one_frame_later", 120.0);
    if gpu_or_skip("rf_gpu_convolution_through_the_module_is_one_frame_later").is_none() {
        return;
    }
    super::worker::set_synchronous(true);
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let mut sc = SceneJ::default();
    sc.ants = vec![AntJ { id: 1, role: "tx".into(), kind: "isotropic".into(), pos: [0.0, 0.0], feed: "b1".into(), ..Default::default() }, AntJ { id: 2, role: "rx".into(), kind: "isotropic".into(), pos: [80.0, 0.0], out: 1, ..Default::default() }];
    let mk = |conv: f32| {
        let mut m = super::module::Rf::new(&std);
        for (k, v) in [("env_noise", 0.0), ("tracer", 3.0), ("hm", 0.0), ("conv", conv)] {
            m.params_mut().set(k, v);
        }
        m.reset(&std);
        m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
        m
    };
    let (mut a, mut b) = (mk(1.0), mk(2.0));
    let nb = r.frame_len * 3;
    let mut outs_a: Vec<Vec<C>> = Vec::new();
    let mut outs_b: Vec<Vec<C>> = Vec::new();
    let mut last = Vec::new();
    // (RF_GPU_DEBUG: which threads of this process take the CPU meanwhile — the software GPU
    // runs on the same cores)
    let threads = || -> std::collections::HashMap<String, u64> {
        let mut m = std::collections::HashMap::new();
        if let Ok(rd) = std::fs::read_dir("/proc/self/task") {
            for e in rd.flatten() {
                let Ok(st) = std::fs::read_to_string(e.path().join("stat")) else { continue };
                let (Some(a), Some(b)) = (st.find('('), st.rfind(')')) else { continue };
                let name = st[a + 1..b].to_string();
                let f: Vec<&str> = st[b + 2..].split(' ').collect();
                let t = f.get(11).and_then(|x| x.parse::<u64>().ok()).unwrap_or(0) + f.get(12).and_then(|x| x.parse::<u64>().ok()).unwrap_or(0);
                *m.entry(format!("{name} [{}]", e.file_name().to_string_lossy())).or_insert(0) += t;
            }
        }
        m
    };
    let dbg = std::env::var_os("RF_GPU_DEBUG").is_some();
    let frame_in = |f: usize| BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 3), fs: std.fs * 3.0, r: 3, data: (0..nb).map(|i| { let t = (f * nb + i) as f32 * 0.021; C::new(t.cos(), (1.3 * t).sin()) * 0.01 }).collect() };
    // the CPU module's frames first (the reference: not on the cores the software GPU of the
    // test machine runs on while it computes the GPU module's frames)
    // (probe 1 patched, the jack compared: the software GPU's frame time grows with the patched
    // jacks — all four took it to 0.65–1.0 s, past the frame spacing; the GPU's convolution of
    // several jacks is `rf_gpu_convolution_matches_cpu`'s)
    let jacks = [true, false, false, false];
    for f in 0..8usize {
        outs_a.push(run_frame_on(&mut a, &std, &r, f, Some(&frame_in(f)), jacks).0);
    }
    let bfs: Vec<BandFrame> = (0..8).map(frame_in).collect();
    let th0 = if dbg { threads() } else { Default::default() };
    let tw0 = std::time::Instant::now();
    for (f, bf) in bfs.iter().enumerate() {
        let (o, v) = run_frame_on(&mut b, &std, &r, f, Some(bf), jacks);
        outs_b.push(o);
        last = v;
        // (time for the software GPU of the test machine to finish a frame: ~0.3 s alone here)
        std::thread::sleep(std::time::Duration::from_millis(700));
    }
    super::worker::set_synchronous(false);
    if dbg {
        let th1 = threads();
        let mut d: Vec<(u64, String)> = th1.iter().map(|(k, v)| (v.saturating_sub(*th0.get(k).unwrap_or(&0)), k.clone())).filter(|x| x.0 > 0).collect();
        d.sort_by(|a, b| b.cmp(a));
        let tot: u64 = d.iter().map(|x| x.0).sum();
        eprintln!("[gpu] threads' CPU over the {:.1} s of frames: {:.1} CPU-s in all; busiest: {:?}", tw0.elapsed().as_secs_f64(), tot as f64 / 100.0, d.iter().take(12).map(|(t, n)| format!("{n} {:.2} s", *t as f64 / 100.0)).collect::<Vec<_>>());
    }
    eprintln!("{}", gpu::status_text());
    let (frames, late) = b.gpu_conv_stats().expect("the GPU path ran");
    eprintln!("GPU convolution: {frames} frames, {late} late (computed by the CPU)");
    assert!(late * 2 < frames, "most frames late: the GPU did not deliver");
    assert!(last[super::module::vals::CONV_GPU] >= 0.5);
    // frame 0 repeated once (the switch), then one frame later than the CPU module
    for f in 1..8 {
        let (x, y) = (&outs_a[f - 1], &outs_b[f]);
        assert_eq!(x.len(), y.len());
        let (mut se, mut ss) = (0.0f64, 0.0f64);
        for (u, v) in x.iter().zip(y) {
            se += (*u - *v).norm_sqr() as f64;
            ss += u.norm_sqr() as f64;
        }
        let rel = (se / ss.max(1e-300)).sqrt();
        eprintln!("GPU module frame {f} vs CPU module frame {}: {rel:.2e}", f - 1);
        assert!(rel < 1e-5);
    }
}

/// One frame of a module with band input 1 and all four probes patched: probe 1's samples and
/// the face values.
fn run_frame(m: &mut super::module::Rf, std: &Standard, r: &PRaster, f: usize, b1: Option<&BandFrame>) -> (Vec<C>, Vec<f32>) {
    run_frame_on(m, std, r, f, b1, [true; 4])
}

/// `run_frame` with the patched probe jacks `jacks`.
fn run_frame_on(m: &mut super::module::Rf, std: &Standard, r: &PRaster, f: usize, b1: Option<&BandFrame>, jacks: [bool; 4]) -> (Vec<C>, Vec<f32>) {
    let n = r.frame_len;
    let na = (crate::stage::AUDIO_RATE / std.frame_rate).round() as usize;
    let ins_all: Vec<Option<&[f32]>> = vec![None; 12];
    let mut bands: Vec<Option<&BandFrame>> = vec![None; 12];
    bands[8] = b1;
    let mut outs: Vec<BandFrame> = (0..4).map(|_| BandFrame::default()).collect();
    let pm = Vec::new();
    let mut audio = (vec![0.0; na], vec![0.0; na]);
    let used = [true; 4];
    {
        let band_out: Vec<Option<&mut BandFrame>> = outs.iter_mut().zip(jacks).map(|(o, j)| j.then_some(o)).collect();
        let mut io = Io { std, r, abs: (f * n) as u64, frame: f as u64, n, ins: &ins_all, outs: vec![&mut [][..], &mut [][..], &mut [][..], &mut [][..]], band_in: &bands, band_out, pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
    }
    let v = match m.take_viz() {
        Some(Viz::Rf { vals, .. }) => vals,
        _ => Vec::new(),
    };
    (outs.swap_remove(0).data, v)
}

// ------------------------------------------------------------------------------------------------
// split submissions and timestamps (DECISIONS 276)

/// GPU jobs cut into parts (the ≤ 2 ms submissions, forced here to tiny parts) give the same
/// results: the heatmap raster (draws in parts) bit for bit, the H kernel (pairs in parts) and
/// the legs (chunks) exactly; every timed pass reports its GPU time to the governor.
#[test]
fn rf_gpu_split_submissions_and_timestamps() {
    let _cap = super::test_cap::Cap::new("rf_gpu_split_submissions_and_timestamps", 120.0);
    let Some(c) = gpu_or_skip("rf_gpu_split_submissions_and_timestamps") else { return };
    let (name, sc) = examples().into_iter().nth(3).unwrap();
    let job = Job { scene: Arc::new(sc.clone()), tracer: 2, tp: TraceParams { rays_log2: 11, max_refl: 3, max_trans: 4, diff_order: 1, ..TraceParams::default() }, ..Job::default() };
    let job = Job { tp: TraceParams { f_ref: job.band.fc, ..job.tp.clone() }, ..job };
    let hj = super::heatmap::HeatJob { version: 1, job: job.clone(), f_hz: job.band.fc, res: 160, cpu_res: 160, img: ImgSet { q: 0, src: 0, db_lo: -150.0, db_hi: 0.0, grad: 0, wave_s: 3.0, auto: false }, rate: 5.0, cpu_s: 0.0 };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let g = HmGrid::for_bounds(sc.bounds(), 160);
    let g0 = budget::gov().gpu_total_ns();
    let whole = super::heatmap::field_on(Ok(c.clone()), &hj, &txs, &g, &g, None, &mut warn);
    gpu::ctx::SPLIT_FOR_TEST.store(777, std::sync::atomic::Ordering::Relaxed);
    let parts = super::heatmap::field_on(Ok(c.clone()), &hj, &txs, &g, &g, None, &mut warn);
    let s_parts = compute_once(&job);
    gpu::ctx::SPLIT_FOR_TEST.store(0, std::sync::atomic::Ordering::Relaxed);
    let s_whole = compute_once(&job);
    assert_ne!(whole.backend, gpu::Backend::Cpu, "{name}: {:?}", whole.notes);
    assert_eq!(whole.raster.e, parts.raster.e, "{name}: raster in parts differs");
    assert_eq!(s_whole.pairs.len(), s_parts.pairs.len());
    for (a, b) in s_whole.pairs.iter().zip(&s_parts.pairs) {
        assert_eq!(a.h, b.h, "{name}: H in parts differs");
    }
    let dg = budget::gov().gpu_total_ns() - g0;
    eprintln!("{name}: GPU time reported {:.1} ms; profile:\n{}", dg as f64 * 1e-6, budget::gov().report());
    assert!(dg > 0, "no GPU time reported");
    if c.timestamps {
        let r = budget::gov().report();
        assert!(r.contains("heatmap raster") && r.contains("trace: cast"), "{r}");
    }
}

// ------------------------------------------------------------------------------------------------
// the governor (design G7)

/// The CPU time of a set of threads (their CPU clocks).
struct Clocks(std::sync::Mutex<Vec<Box<dyn Fn() -> Option<u64> + Send>>>);

/// The governor holds the RF module at or below its cap with the CPU backend (design G7): the
/// office floor (the heavy example) on the CPU tracer, the scene edited every frame (a drag)
/// for ~10 s at the video frame rate with a band feed convolved into a probe, the heatmap on.
/// Measured by the threads' own CPU clocks (the tracer pool's, the engine pool's the module ran
/// on, the test thread's) over the run: ≤ the cap + the bucket's one second over the window.
/// The channel keeps following (several updates), at a reduced level while the edits come
/// faster than the budget allows ("quality reduced (budget)"), and a full-quality channel
/// follows by itself once the edits stop.
#[test]
fn rf_governor_holds_the_cpu_cap() {
    // (the machine to itself: the suite's other tests share the tracer pool it measures)
    let cap_t = super::test_cap::Cap::exclusive("rf_governor_holds_the_cpu_cap", 90.0);
    if !cfg!(target_os = "linux") {
        return;
    }
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let (_, sc0) = examples().into_iter().nth(4).unwrap();
    // (a fresh budget, as at the app's start: the suite's other tests ran synchronous traces on
    // the shared tracer pool, which the process-wide bucket would otherwise still owe)
    budget::gov().reset_for_test();
    let mut m = super::module::Rf::new(&std);
    // (×2: the 2-core test machine's convolution of one feed into one probe then takes ~12 % of
    // it, leaving the tracers about half the cap)
    for (k, v) in [("tracer", 3.0), ("env_noise", 3.0), ("rate", 0.0)] {
        m.params_mut().set(k, v);
    }
    m.force_async();
    m.reset(&std);
    // the engine side on a pool of its own (its threads' clocks are measured)
    let clocks: Arc<Clocks> = Arc::new(Clocks(std::sync::Mutex::new(Vec::new())));
    let c2 = clocks.clone();
    let eng = rayon::ThreadPoolBuilder::new().num_threads(2).start_handler(move |_| {
        if let Some(f) = budget::this_thread_clock() {
            c2.0.lock().unwrap().push(f);
        }
    }).build().unwrap();
    let cpu_now = |clocks: &Clocks| -> u64 {
        let e: u64 = clocks.0.lock().unwrap().iter().filter_map(|f| f()).sum();
        e + budget::pool_cpu_ns().unwrap_or(0) + budget::thread_cpu_ns().unwrap_or(0)
    };
    let mut sc = sc0.clone();
    let tx_i = sc.ants.iter().position(|a| a.is_tx()).unwrap();
    // feed: the band input b1 (the office TX is on v1: move it to b1)
    sc.ants[tx_i].feed = "b1".into();
    let nb = r.frame_len * 2;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 2), fs: std.fs * 2.0, r: 2, data: (0..nb).map(|i| { let t = i as f32 * 0.017; C::new(t.cos(), t.sin()) * 0.1 }).collect() };
    let period = std::time::Duration::from_secs_f64(1.0 / std.frame_rate);
    let (mut serials, mut levels) = (Vec::new(), Vec::new());
    let mut f = 0usize;
    let mut t_next = std::time::Instant::now();
    // one frame at the video frame rate (probe 1 patched; a drag edits the scene first)
    let run = |m: &mut super::module::Rf, f: &mut usize, t_next: &mut std::time::Instant, sc: &SceneJ, edit: bool| -> Vec<f32> {
        if edit {
            m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
        }
        let (_, v) = eng.install(|| run_frame_on(m, &std, &r, *f, Some(&bf), [true, false, false, false]));
        *f += 1;
        *t_next += period;
        if let Some(d) = t_next.checked_duration_since(std::time::Instant::now()) {
            std::thread::sleep(d);
        }
        v
    };
    // warm up: the office loaded and settled — its first channel at full quality (its cost
    // measured) and then its first heatmap (drawn after the channel, within its budget)
    m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
    let t_w = std::time::Instant::now();
    let mut first: Option<u64> = None;
    loop {
        run(&mut m, &mut f, &mut t_next, &sc, false);
        if first.is_none() {
            first = m.channel().filter(|c| c.stats.paths > 100).map(|c| c.serial);
        }
        if first.is_some_and(|s| m.heat_image().is_some_and(|i| i.version > s)) {
            break;
        }
        cap_t.check("the warm-up (no office channel and heatmap)");
    }
    eprintln!("office settled after {:.1} s", t_w.elapsed().as_secs_f64());
    t_next = std::time::Instant::now();
    let (t0, c0) = (std::time::Instant::now(), cpu_now(&clocks));
    // ~10 s of a drag: the TX moves 5 cm per frame
    while t0.elapsed().as_secs_f64() < 10.0 {
        sc.ants[tx_i].pos[0] += 0.05;
        let v = run(&mut m, &mut f, &mut t_next, &sc, true);
        if let Some(cs) = m.channel() {
            if serials.last() != Some(&cs.serial) {
                serials.push(cs.serial);
                levels.push(cs.stats.gov);
            }
        }
        let _ = v;
        cap_t.check("the drag");
    }
    let (wall, cpu) = (t0.elapsed().as_secs_f64(), cpu_now(&clocks) - c0);
    let share = cpu as f64 * 1e-9 / (wall * budget::cores() as f64);
    let cap = 0.25;
    let tol = cap * budget::BURST_S / wall + 0.02;
    eprintln!("office floor, drag for {wall:.1} s: RF CPU {:.1} % of the machine (cap {:.0} %, allowed {:.1} %), {} channel updates at levels {levels:?}", 100.0 * share, 100.0 * cap, 100.0 * (cap + tol), serials.len());
    assert!(share <= cap + tol, "RF CPU {share} above the cap");
    assert!(serials.len() >= 2, "the channel stopped following");
    assert!(levels.iter().any(|&l| l > 0), "never reduced: the cap would not have held");
    // the edits stop: a full-quality channel follows by itself (here, after the bucket's debt is
    // repaid — the engine side keeps taking ~14 % of the 25 % meanwhile — and the full trace, which
    // alone takes longer than design C7's 2.5–3 s on this machine's one tracer thread)
    let owed = -budget::gov().snap().tok_s.min(0.0);
    let t1 = std::time::Instant::now();
    let mut full = false;
    while t1.elapsed().as_secs_f64() < 20.0 {
        let v = run(&mut m, &mut f, &mut t_next, &sc, false);
        if m.channel().is_some_and(|c| c.stats.gov == 0) && v[super::module::vals::GOV] == 0.0 {
            full = true;
            break;
        }
        cap_t.check("waiting for full quality");
    }
    eprintln!(
        "full quality {:.1} s after the last edit (bucket owed {owed:.2} CPU-s at the release; the full-quality trace {:.2} CPU-s on {} tracer thread(s); design C7: ≤ 3 s)",
        t1.elapsed().as_secs_f64(),
        m.channel().map_or(0.0, |c| c.stats.ms_cpu * 1e-3),
        super::worker::pool().current_num_threads()
    );
    assert!(full, "no full-quality channel after the edits stopped");
}

/// The office floor's channel (the module's CPU defaults) at each reduction level (`budget::
/// reduce`): each level cuts the cost, level 1 by ≥ 25 %, level 4 to ≤ 1/8, and within 2× of
/// the governor's model (`budget::LEVEL_COST`, which it corrects from the levels it measured);
/// the paths stay (≥ 100). `RF_BENCH`: also each cut alone (rays, depth, transmissions,
/// reflections).
#[test]
fn rf_budget_levels_cut_the_cost() {
    let cap = super::test_cap::Cap::new("rf_budget_levels_cut_the_cost", 90.0);
    let (_, sc) = examples().into_iter().nth(4).unwrap();
    let base = Job { scene: Arc::new(sc), tracer: 3, tp: TraceParams { rays_log2: 16, max_refl: 6, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, depth_db: super::module::DEPTH_DB as f64, graze: true, ..TraceParams::default() }, ..Job::default() };
    let base = Job { tp: TraceParams { f_ref: base.band.fc, ..base.tp.clone() }, ..base };
    let cost = |j: &Job| -> (f64, usize, f64, f64) {
        let c0 = budget::pool_cpu_ns();
        let t0 = std::time::Instant::now();
        let cs = super::worker::pool().install(|| compute_once(j));
        let wall = t0.elapsed().as_secs_f64();
        let cpu = match (c0, budget::pool_cpu_ns()) {
            (Some(a), Some(b)) => (b - a) as f64 * 1e-9,
            _ => wall * super::worker::pool().current_num_threads() as f64,
        };
        (cpu, cs.stats.paths, cs.stats.ms_trace, cs.stats.ms_channel)
    };
    let mut c = Vec::new();
    for l in 0..=budget::MAX_LEVEL {
        let mut j = base.clone();
        budget::reduce(&mut j.tp, &mut j.cpu_rays_log2, &mut j.cpu_refl, l);
        let (cpu, paths, mt, mc) = cost(&j);
        eprintln!("level {l}: {cpu:.2} CPU-s, {paths} paths (trace {mt:.0} ms, C_p + H {mc:.0} ms); rays 2^{}, refl {}, trans {}, depth {} dB", j.cpu_rays_log2, j.cpu_refl, j.tp.max_trans, j.tp.depth_db);
        assert!(paths >= 100, "level {l}: {paths} paths");
        c.push(cpu);
        cap.check("a level");
    }
    if super::test_cap::bench() {
        for (tag, f) in [("rays −1", 0usize), ("rays −2", 1), ("depth 30", 2), ("depth 20", 3), ("trans 8", 4), ("trans 4", 5), ("trans 2", 6), ("refl 3", 7), ("refl 2", 8)] {
            let mut j = base.clone();
            match f {
                0 => j.cpu_rays_log2 -= 1,
                1 => j.cpu_rays_log2 -= 2,
                2 => j.tp.depth_db = 30.0,
                3 => j.tp.depth_db = 20.0,
                4 => j.tp.max_trans = 8,
                5 => j.tp.max_trans = 4,
                6 => j.tp.max_trans = 2,
                7 => j.cpu_refl = 3,
                _ => j.cpu_refl = 2,
            }
            let (cpu, paths, mt, mc) = cost(&j);
            println!("{tag:8}: {cpu:.2} CPU-s ({:.0} % of full), {paths} paths (trace {mt:.0} ms, C_p + H {mc:.0} ms)", 100.0 * cpu / c[0]);
        }
    }
    assert!(c[1] <= 0.75 * c[0], "level 1 cuts too little: {c:?}");
    assert!(c[4] <= c[0] / 8.0, "level 4 cuts too little: {c:?}");
    for l in 1..c.len() {
        assert!(c[l] < c[l - 1] * 1.1, "level {l} costs more than {}: {c:?}", l - 1);
        let k = c[l] / c[0] / budget::LEVEL_COST[l];
        assert!((0.5..=2.0).contains(&k), "level {l}: {:.3} of level 0, the model {}", c[l] / c[0], budget::LEVEL_COST[l]);
    }
}

// ------------------------------------------------------------------------------------------------
// measurements (ignored: run by hand)

/// RF CPU share per example scene here (module, CPU tracer, a band feed into one probe, heatmap
/// on): a static scene after it settled, and a drag (the TX moving every frame), ~6 s each.
#[test]
#[ignore]
fn rf_p7_cpu_per_scene() {
    // (quick: the ghost, 1 s settle + 2 s static + 2 s drag; RF_BENCH: every example, 4 + 6 + 6 s)
    let cap = super::test_cap::Cap::exclusive("rf_p7_cpu_per_scene", 120.0);
    let (w_settle, w_meas) = if super::test_cap::bench() { (4.0, 6.0) } else { (1.0, 2.0) };
    let std = Standard::new(System::NtscM);
    let r = PRaster::new(&std);
    let nb = r.frame_len * 3;
    let bf = BandFrame { centre_hz: crate::patch::band::centre_of(54.0, std.fs, 3), fs: std.fs * 3.0, r: 3, data: (0..nb).map(|i| { let t = i as f32 * 0.017; C::new(t.cos(), t.sin()) * 0.1 }).collect() };
    let period = std::time::Duration::from_secs_f64(1.0 / std.frame_rate);
    for (name, sc0) in super::test_cap::pick(examples(), &[0]) {
        budget::gov().reset_for_test();
        let mut m = super::module::Rf::new(&std);
        for (k, v) in [("tracer", 3.0), ("env_noise", 3.0)] {
            m.params_mut().set(k, v);
        }
        m.force_async();
        m.reset(&std);
        let mut sc = sc0.clone();
        let txi: Vec<usize> = (0..sc.ants.len()).filter(|&i| sc.ants[i].is_tx()).collect();
        for &i in &txi {
            sc.ants[i].feed = "b1".into();
        }
        m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
        let mut f = 0usize;
        let mut meas = |m: &mut super::module::Rf, sc: &mut SceneJ, secs: f64, drag: bool| -> (f64, f64, u32, u32, usize) {
            let mut t_next = std::time::Instant::now();
            let c0 = budget::pool_cpu_ns().unwrap_or(0);
            let e0 = budget::gov().snap();
            let _ = e0;
            let t0 = std::time::Instant::now();
            let (mut lv, mut hl, mut n) = (0u32, 0u32, 0usize);
            let mut last = 0u64;
            let mut eng_ns = 0.0;
            while t0.elapsed().as_secs_f64() < secs {
                if drag {
                    sc.ants[txi[0]].pos[0] += 0.05;
                    m.set_data(&Data { v: 1, scene: sc.clone(), ..Default::default() }.to_json());
                }
                let te = budget::thread_cpu_ns().unwrap_or(0);
                let tw = std::time::Instant::now();
                let (_, v) = run_frame(m, &std, &r, f, Some(&bf));
                let _ = te;
                eng_ns += tw.elapsed().as_nanos() as f64;
                f += 1;
                if v.len() > super::module::vals::HM_GOV {
                    lv = lv.max(v[super::module::vals::GOV] as u32);
                    hl = hl.max(v[super::module::vals::HM_GOV] as u32);
                }
                if let Some(c) = m.channel() {
                    if c.serial != last {
                        last = c.serial;
                        n += 1;
                    }
                }
                t_next += period;
                if let Some(d) = t_next.checked_duration_since(std::time::Instant::now()) {
                    std::thread::sleep(d);
                }
            }
            let wall = t0.elapsed().as_secs_f64();
            let pool = (budget::pool_cpu_ns().unwrap_or(0) - c0) as f64;
            let cores = budget::cores() as f64;
            (100.0 * pool * 1e-9 / (wall * cores), 100.0 * eng_ns * 1e-9 / (wall * cores), lv, hl, n)
        };
        // settle (first channel + heatmap), then static and drag
        let _ = meas(&mut m, &mut sc, w_settle, false);
        let (ps, es, _, _, _) = meas(&mut m, &mut sc, w_meas, false);
        let (pd, ed, lv, hl, n) = meas(&mut m, &mut sc, w_meas, true);
        assert!(ps.is_finite() && pd.is_finite() && es.is_finite() && ed.is_finite());
        cap.check(name);
        println!("{name:28} static: tracers {ps:5.1} % + engine ≤ {es:4.1} % | drag: tracers {pd:5.1} % + engine ≤ {ed:4.1} %, {n} channel updates, levels channel ≤ {lv}, heatmap ≤ {hl}");
    }
}

/// The CPU raster's cost model (`heatmap::WORK_NS_*`): ns per cell evaluation of each tree kind
/// on one tracer thread (TX beams: free space; vertex fans: the knife edge / office; facets: the
/// dish).
#[test]
#[ignore]
fn rf_heatmap_cost_model() {
    // (quick: free space (TX beams only) and the knife edge (a vertex fan); RF_BENCH: all)
    let cap = super::test_cap::Cap::new("rf_heatmap_cost_model", 120.0);
    for (name, sc) in super::test_cap::pick(examples(), &[1, 3]) {
        let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp: TraceParams { rays_log2: 12, max_refl: 4, max_trans: 12, diff_order: 2, depth_db: 40.0, ..TraceParams::default() }, ..Job::default() };
        let job = Job { tp: TraceParams { f_ref: job.band.fc, ..job.tp.clone() }, ..job };
        let hj = super::heatmap::HeatJob { version: 1, job: job.clone(), f_hz: job.band.fc, res: 256, cpu_res: 256, img: ImgSet { q: 0, src: 0, db_lo: -150.0, db_hi: 0.0, grad: 0, wave_s: 3.0, auto: false }, rate: 5.0, cpu_s: 0.0 };
        let mut luts = std::collections::HashMap::new();
        let mut warn = Vec::new();
        let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
        let g = HmGrid::for_bounds(sc.bounds(), 128);
        let f = super::worker::pool().install(|| super::heatmap::field_on(Err("CPU".into()), &hj, &txs, &g, &g, None, &mut warn));
        let thr = super::worker::pool().current_num_threads() as f64;
        println!("{name:28} {}×{}: raster {:.0} ms, model {:.0} ms (measured / model {:.2}), {} cells evaluated, trace {:.0} ms", g.w, g.h, f.ms_raster, f.raster.work * 1e-6 / thr, f.ms_raster * 1e6 * thr / f.raster.work.max(1.0), f.raster.frags, f.ms_trace);
        assert!(f.raster.work > 0.0, "{name}: no work counted");
        cap.check(name);
    }
}

/// PPM snapshots of the office floor and the ghost scene before (P5's defaults: 4 wall
/// transmissions, no depth limit, no grazing pairs, fixed levels −90 … −10 dBm) and after (P7's:
/// depth 40 dB with 12 transmissions, grazing corner-to-corner pairs, auto levels), CPU tracer
/// (its caps 2^12 rays / 4 reflections) at 256 cells. `RF_SNAP_DIR`.
#[test]
#[ignore]
fn rf_p7_snapshots() {
    let dir = std::env::var("RF_SNAP_DIR").unwrap_or_else(|_| "/tmp/rf_p7".into());
    std::fs::create_dir_all(&dir).unwrap();
    // (quick: the ghost scene; RF_BENCH: the office floor too)
    let cap = super::test_cap::Cap::new("rf_p7_snapshots", 120.0);
    for k in super::test_cap::pick(vec![4usize, 0], &[1]) {
        let (name, sc) = examples().into_iter().nth(k).unwrap();
        for (tag, trans, graze, depth, auto) in [("before", 4u32, false, f64::INFINITY, false), ("after", super::module::TRANS_DEF as u32, true, super::module::DEPTH_DB as f64, true)] {
            let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp: TraceParams { rays_log2: 12, max_refl: 4, max_trans: trans, diff_order: 1, graze, depth_db: depth, ..TraceParams::default() }, ..Job::default() };
            let job = Job { tp: TraceParams { f_ref: job.band.fc, ..job.tp.clone() }, ..job };
            let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
            let hj = super::heatmap::HeatJob { version: 1, job: job.clone(), f_hz: f_hm, res: 256, cpu_res: 256, img: ImgSet { q: 0, src: 0, db_lo: -90.0, db_hi: -10.0, grad: 0, wave_s: 3.0, auto }, rate: 5.0, cpu_s: 0.0 };
            let mut luts = std::collections::HashMap::new();
            let mut warn = Vec::new();
            let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
            let g = HmGrid::for_bounds(sc.bounds(), 256);
            let t0 = std::time::Instant::now();
            let f = super::worker::pool().install(|| super::heatmap::field_on(Err("CPU".into()), &hj, &txs, &g, &g, None, &mut warn));
            let w = super::heatmap::tx_weights(&job, &txs, f_hm);
            let im = make_image(&f, &w, &hj.img, 1, super::heatmap::world_size(&job));
            let mut px = im.rgba.clone();
            snap_overlay(&mut px, &g, &sc);
            ppm(&format!("{dir}/{k}_{tag}.ppm"), im.w, im.h, &px);
            let cs = compute_once(&job);
            println!("{name} / {tag}: {}×{} cells, levels {} … {} dBm, field {:.0} ms ({} quads), channel {} paths in {:.0} + {:.0} ms", g.w, g.h, im.set.db_lo, im.set.db_hi, t0.elapsed().as_secs_f64() * 1e3, f.raster.quads, cs.stats.paths, cs.stats.ms_trace, cs.stats.ms_channel);
            assert!(cs.stats.paths > 0 && im.set.db_hi > im.set.db_lo);
            cap.check(name);
        }
    }
}

fn ppm(path: &str, w: usize, h: usize, px: &[[u8; 4]]) {
    let mut v = format!("P6\n{w} {h}\n255\n").into_bytes();
    for p in px {
        v.extend_from_slice(&p[..3]);
    }
    std::fs::write(path, v).unwrap();
}

fn snap_overlay(img: &mut [[u8; 4]], g: &HmGrid, sc: &SceneJ) {
    let mut put = |x: f64, y: f64, c: [u8; 4]| {
        if let Some((i, j)) = g.cell_of(V2::new(x, y)) {
            img[j * g.w + i] = c;
        }
    };
    let mut line = |a: [f64; 2], b: [f64; 2], c: [u8; 4]| {
        let n = (((b[0] - a[0]).hypot(b[1] - a[1])) / (0.5 * g.cell)).ceil().max(1.0) as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            put(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, c);
        }
    };
    for w in &sc.walls {
        line(w.a, w.b, [200, 200, 200, 255]);
    }
    for b in &sc.blocks {
        for k in 0..b.poly.len() {
            line(b.poly[k], b.poly[(k + 1) % b.poly.len()], [200, 200, 200, 255]);
        }
    }
    for a in &sc.ants {
        let r = 4.0 * g.cell;
        if a.is_tx() {
            line([a.pos[0] - r, a.pos[1]], [a.pos[0] + r, a.pos[1]], [255, 40, 40, 255]);
            line([a.pos[0], a.pos[1] - r], [a.pos[0], a.pos[1] + r], [255, 40, 40, 255]);
        } else {
            for k in 0..24 {
                let t = std::f64::consts::TAU * k as f64 / 24.0;
                line([a.pos[0] + r * t.cos(), a.pos[1] + r * t.sin()], [a.pos[0] + r * t.cos(), a.pos[1] + r * t.sin()], [40, 230, 255, 255]);
            }
        }
    }
}

/// (ignored) The office floor's channel and heatmap cost and the probes' levels against the
/// depth / transmission count, CPU tracer 2^12 / 4: the measurement behind the defaults. The
/// heatmap (128 cells) against the deepest setting: cells (with field) more than 1 / 3 dB off,
/// all and right of the building (x > 62 m: P5's dark wedges).
#[test]
#[ignore]
fn rf_depth_default_measure() {
    // (quick: a 48-cell heatmap and the old default against the new one; RF_BENCH: 128 cells and
    // the seven settings of DECISIONS 271. The fraction of cells off the deepest setting does not
    // depend on the cell size: the same field sampled more coarsely.)
    let cap = super::test_cap::Cap::new("rf_depth_default_measure", 120.0);
    let res = if super::test_cap::bench() { 128 } else { 48 };
    let (_, sc) = examples().into_iter().nth(4).unwrap();
    let run = |trans: u32, depth: f64, graze: bool| -> (ChannelSet, f64, Vec<f32>, usize, f64, HmGrid) {
        let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp: TraceParams { rays_log2: 12, max_refl: 4, max_trans: trans, diff_order: 1, graze, depth_db: depth, ..TraceParams::default() }, ..Job::default() };
        let job = Job { tp: TraceParams { f_ref: job.band.fc, ..job.tp.clone() }, ..job };
        let t0 = std::time::Instant::now();
        let cs = super::worker::pool().install(|| compute_once(&job));
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
        let hj = super::heatmap::HeatJob { version: 1, job: job.clone(), f_hz: f_hm, res, cpu_res: res, img: ImgSet { q: 0, src: 0, db_lo: -90.0, db_hi: -10.0, grad: 0, wave_s: 3.0, auto: false }, rate: 5.0, cpu_s: 0.0 };
        let mut luts = std::collections::HashMap::new();
        let mut warn = Vec::new();
        let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
        let g = HmGrid::for_bounds(sc.bounds(), res);
        let t1 = std::time::Instant::now();
        let f = super::worker::pool().install(|| super::heatmap::field_on(Err("CPU".into()), &hj, &txs, &g, &g, None, &mut warn));
        let w = super::heatmap::tx_weights(&job, &txs, f_hm);
        let im = make_image(&f, &w, &hj.img, 1, 80.0);
        (cs, ms, im.db, f.raster.quads, t1.elapsed().as_secs_f64() * 1e3, g)
    };
    let (_, _, reference, _, _, g) = run(16, 80.0, true);
    for (trans, depth) in super::test_cap::pick(vec![(4u32, f64::INFINITY), (8, f64::INFINITY), (12, 20.0), (12, 30.0), (12, 40.0), (12, 50.0), (16, 40.0)], &[0, 6]) {
        cap.check("a setting");
        let (cs, ms, dbs, quads, hm_ms, _) = run(trans, depth, true);
        let lv: Vec<String> = cs.ov.pairs.iter().map(|p| format!("{:.2}", 10.0 * p.paths.iter().map(|q| 10f64.powf(q.dbm as f64 / 10.0)).sum::<f64>().log10())).collect();
        let (mut n1, mut n3, mut r3, mut n, mut nr) = (0, 0, 0, 0, 0);
        for (c, (&a, &b)) in dbs.iter().zip(&reference).enumerate() {
            if b < -998.0 {
                continue;
            }
            let right = g.centre(c % g.w, c / g.w).x > 62.0;
            let d = if a < -998.0 { 99.0 } else { (a - b).abs() };
            n += 1;
            nr += right as usize;
            n1 += (d > 1.0) as usize;
            n3 += (d > 3.0) as usize;
            r3 += (right && d > 3.0) as usize;
        }
        println!("trans {trans:2} depth {depth:5}: channel {ms:6.0} ms, {:5} paths, probe sums {lv:?} dBm; heatmap {hm_ms:6.0} ms ({quads} quads); cells off the deepest by > 1 dB {n1}/{n}, > 3 dB {n3}/{n}, right of the building > 3 dB {r3}/{nr}", cs.stats.paths);
    }
}

/// (v0.8.113, by hand) The office floor with the module's defaults on the CPU tracer (its caps):
/// the trace and the raster timed, the trees by kind (records, beams, cells covered, a fan's
/// incident fields), a picture (`RF_SNAP_DIR`, cells across `RF_CELLS`, default 256).
#[test]
#[ignore]
fn rf_office_floor_profile() {
    use super::trace_cpu::Root;
    let cap = super::test_cap::Cap::new("rf_office_floor_profile", 1800.0);
    let dir = std::env::var("RF_SNAP_DIR").unwrap_or_else(|_| "/tmp/rf_p7".into());
    std::fs::create_dir_all(&dir).unwrap();
    let res: usize = std::env::var("RF_CELLS").ok().and_then(|v| v.parse().ok()).unwrap_or(256);
    let (name, sc) = examples().into_iter().nth(4).unwrap();
    let env = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<f64>().ok());
    let mut tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    // (variants by hand: RF_DIR incident reflections, RF_DEPTH, RF_DIFF order, RF_RAYS, RF_DRAYS)
    if let Some(v) = env("RF_DIR") {
        tp.diff_incident_refl = v as u32;
    }
    if let Some(v) = env("RF_DEPTH") {
        tp.depth_db = v;
    }
    if let Some(v) = env("RF_DIFF") {
        tp.diff_order = v as u32;
    }
    if let Some(v) = env("RF_RAYS") {
        tp.rays_log2 = v as u32;
    }
    if let Some(v) = env("RF_DRAYS") {
        tp.diff_rays_log2 = v as u32;
    }
    let tag = std::env::var("RF_TAG").unwrap_or_default();
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let f_hm = job.band.fc - 0.5 * job.band.fs + 1.25e6;
    let job = Job { tp: TraceParams { f_ref: f_hm, ..job.tp.clone() }, ..job };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
    let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
    let f = f_hm;
    let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
        .iter()
        .map(|t| {
            let (lut, az) = (t.lut.clone(), t.az);
            Box::new(move |phi: f64| lut.eval(f, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
        })
        .collect();
    let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
    let g = HmGrid::for_bounds(sc.bounds(), res);
    let t0 = std::time::Instant::now();
    let out = super::worker::pool().install(|| trace_with(&super::trace_cpu::CpuEngine, &geo, &specs, &[], &job.tp)).unwrap();
    let ms_trace = t0.elapsed().as_secs_f64() * 1e3;
    cap.check("trace");
    let kinds: [(&str, fn(&Root) -> bool); 3] = [("TX", |r| matches!(r, Root::Tx { .. })), ("vertex fans", |r| matches!(r, Root::Vertex { .. })), ("facets", |r| matches!(r, Root::Facet { .. }))];
    for (kn, is) in kinds {
        let sub: Vec<_> = out.trees.iter().filter(|t| is(&t.root)).cloned().collect();
        if sub.is_empty() {
            continue;
        }
        let recs: usize = sub.iter().map(|t| t.recs.len()).sum();
        let quads: usize = sub.iter().map(|t| (0..t.recs.len()).filter(|&r| t.is_quad(r)).count()).sum();
        let incs: Vec<usize> = sub.iter().map(|t| t.incident.len()).collect();
        let frags = super::heatmap::count_cpu(&geo, &sub, txs.len(), &g);
        let inc_frags: u64 = sub.iter().map(|t| super::heatmap::count_cpu(&geo, std::slice::from_ref(t), txs.len(), &g) * t.incident.len().max(1) as u64).sum();
        println!(
            "{kn:12}: {} trees, {recs} records, {quads} beams, {frags} cells covered ({:.1} a cell), incident fields a tree: mean {:.1}, most {}, cells × incident fields {inc_frags}",
            sub.len(),
            frags as f64 / (g.w * g.h) as f64,
            incs.iter().sum::<usize>() as f64 / incs.len() as f64,
            incs.iter().max().unwrap()
        );
        cap.check(kn);
    }
    let t1 = std::time::Instant::now();
    let raster = super::worker::pool().install(|| super::heatmap::raster_cpu(&geo, &out.trees, txs.len(), &g, super::physics::LossyWedge::Reciprocal));
    let ms_raster = t1.elapsed().as_secs_f64() * 1e3;
    println!("{name}: {}×{} cells, trace {ms_trace:.0} ms, raster {ms_raster:.0} ms ({} beams, {} cells covered), pool {} threads", g.w, g.h, raster.quads, raster.frags, super::worker::pool().current_num_threads());
    let field = Field { grid: g, f_hz: f_hm, raster, backend: gpu::Backend::Cpu, fixed: false, notes: Vec::new(), ms_trace, ms_raster };
    let hj_img = ImgSet { q: 0, src: 0, db_lo: -90.0, db_hi: -10.0, grad: 0, wave_s: 3.0, auto: true };
    let w = super::heatmap::tx_weights(&job, &txs, f_hm);
    let im = make_image(&field, &w, &hj_img, 1, super::heatmap::world_size(&job));
    let mut px = im.rgba.clone();
    snap_overlay(&mut px, &g, &sc);
    ppm(&format!("{dir}/office_{res}{tag}.ppm"), im.w, im.h, &px);
}

/// (v0.8.113, by hand) The office floor's channel (two probes) with the module's defaults on the
/// CPU tracer: the trace's stages and the paths → C_p, timed (`RF_REPEAT` runs, default 1).
#[test]
#[ignore]
fn rf_office_channel_profile() {
    let cap = super::test_cap::Cap::new("rf_office_channel_profile", 1800.0);
    let (name, sc) = examples().into_iter().nth(4).unwrap();
    let tp = TraceParams { rays_log2: 12, max_refl: 4, max_trans: super::module::TRANS_DEF as u32, diff_order: 1, diff_rays_log2: 11, graze: true, depth_db: super::module::DEPTH_DB as f64, ..TraceParams::default() };
    let job = Job { scene: Arc::new(sc.clone()), tracer: 3, tp, ..Job::default() };
    let job = Job { tp: TraceParams { f_ref: job.band.fc, ..job.tp.clone() }, ..job };
    let n: usize = std::env::var("RF_REPEAT").ok().and_then(|v| v.parse().ok()).unwrap_or(1);
    {
        // the trace's stages
        let mut luts = std::collections::HashMap::new();
        let mut warn = Vec::new();
        let (txs, rxs) = super::worker::resolve_ants(&job, &mut luts, &mut warn);
        let geo = Geometry::build(&job.scene.geometry_band(job.band.fc + 0.5 * job.band.fs, &mut warn));
        let f = job.tp.f_ref;
        let pats: Vec<Box<dyn Fn(f64) -> C64 + Sync>> = txs
            .iter()
            .map(|t| {
                let (lut, az) = (t.lut.clone(), t.az);
                Box::new(move |phi: f64| lut.eval(f, phi - az)) as Box<dyn Fn(f64) -> C64 + Sync>
            })
            .collect();
        let specs: Vec<TxSpec> = txs.iter().zip(&pats).map(|(t, p)| TxSpec { pos: t.pos, pat: p.as_ref() }).collect();
        let rpos: Vec<V2> = rxs.iter().map(|r| r.pos).collect();
        let out = super::worker::pool().install(|| trace_with(&super::trace_cpu::CpuEngine, &geo, &specs, &rpos, &job.tp)).unwrap();
        let st = &out.stats;
        println!("trace stages: trees {:.0} ms, TX paths (refine) {:.0} ms, fans {:.0} ms, diffraction {:.0} ms, PO {:.0} ms; {} fans, {} paths, {} records", st.ms_sbr, st.ms_refine, st.ms_fans, st.ms_diff, st.ms_po, st.fans, out.paths.len(), st.records);
    }
    for _ in 0..n {
        let t0 = std::time::Instant::now();
        let cs = super::worker::pool().install(|| compute_once(&job));
        println!("{name}: {} paths, trace {:.0} ms, paths → C_p {:.0} ms, all {:.0} ms", cs.stats.paths, cs.stats.ms_trace, cs.stats.ms_channel, t0.elapsed().as_secs_f64() * 1e3);
        cap.check("run");
    }
}
