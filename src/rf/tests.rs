//! RF physics core tests (design §B9 validation cases, antenna sanity checks, tracer correctness,
//! runtime numbers). All `rf_` prefixed: `cargo test --profile fastdev --target-dir target-perf --lib -- rf_`.

use super::antenna::*;
use super::channel::*;
use super::physics::*;
use super::reference::*;
use super::scene::*;
use super::trace_cpu::*;
use super::{C64, V2};
use std::f64::consts::{PI, TAU};

fn db(x: C64) -> f64 {
    20.0 * x.norm().max(1e-300).log10()
}
fn deg(x: f64) -> f64 {
    x.to_degrees()
}
fn iso_w(_a: f64) -> C64 {
    C64::new(1.0, 0.0)
}
fn polar(r: f64, a_deg: f64) -> V2 {
    V2::new(r * a_deg.to_radians().cos(), r * a_deg.to_radians().sin())
}

/// Run the tracer with isotropic antennas.
fn run(scene: &Scene, txs: &[V2], rxs: &[V2], p: &TraceParams) -> (Geometry, TraceOutput) {
    let geo = Geometry::build(scene);
    let specs: Vec<TxSpec> = txs.iter().map(|&pos| TxSpec { pos, pat: &iso_w }).collect();
    let out = trace(&geo, &specs, rxs, p);
    (geo, out)
}

/// Exact channel of one (tx, rx) pair at f with patterns.
fn h_pair(geo: &Geometry, out: &TraceOutput, tx: u32, rx: u32, f: f64, tp: PatternFn, rp: PatternFn, h: LossyWedge) -> C64 {
    let ps: Vec<&Path> = out.paths.iter().filter(|p| p.tx == tx && p.rx == rx).collect();
    h_at(geo, &ps, f, tp, rp, h)
}

fn h_iso(geo: &Geometry, out: &TraceOutput, tx: u32, rx: u32, f: f64) -> C64 {
    h_pair(geo, out, tx, rx, f, &isotropic, &isotropic, LossyWedge::Reciprocal)
}

fn params(rays: u32, refl: u32, diff: u32, f: f64) -> TraceParams {
    TraceParams { rays_log2: rays, max_refl: refl, diff_order: diff, f_ref: f, ..TraceParams::default() }
}

// ------------------------------------------------------------------------------------------------
// physics primitives

#[test]
fn rf_hankel_matches_scipy() {
    let _cap = super::test_cap::Cap::new("rf_hankel_matches_scipy", 120.0);
    // scipy.special.hankel2(0, x)
    let refs = [
        (0.1, 0.9975015620660401, 1.5342386513503667),
        (1.0, 0.7651976865579664, -0.088256964215677),
        (5.0, -0.1775967713143384, 0.3085176252490338),
        (8.0, 0.17165080713755398, -0.22352148938756625),
        (11.9, 0.025049441699589642, 0.2298332139433751),
        (12.1, 0.06966677360680734, 0.21843838055092551),
        (20.0, 0.1670246643405832, -0.06264059680938386),
        (100.0, 0.019985850304223136, 0.07724431336508318),
        (1000.0, 0.024786686152420176, -0.004715917977622814),
    ];
    for (x, re, im) in refs {
        let h = hankel2_0(x);
        let e = (h - C64::new(re, im)).norm() / C64::new(re, im).norm();
        assert!(e < 1e-10, "H0({x}) rel err {e:e}");
    }
    // fractional-order Bessel reference (test-only) against scipy jv / yv
    let bref = [
        (2.0 / 3.0, 18.85, -0.04657671033719962, -0.177799742314259),
        (40.0 / 3.0, 25.1, 0.1310745831908931, 0.11279400721218535),
        (40.0, 12.0, 6.744882148469e-18, -1236834733480856.5),
        (0.5, 3.0, 0.06500818287737592, 0.4560488207946333),
        (2.5, 30.0, 0.14120285879928213, 0.036788354967208274),
        (60.0, 31.4, 1.0378695293137964e-12, -5999257212.3969755),
    ];
    for (nu, x, j, y) in bref {
        let (bj, by) = (bessel_j(nu, x), bessel_y(nu, x));
        assert!((bj - j).abs() <= 1e-8 * j.abs().max(1e-3), "J_{nu}({x}) = {bj:e} want {j:e}");
        assert!((by - y).abs() <= 1e-8 * y.abs().max(1e-3), "Y_{nu}({x}) = {by:e} want {y:e}");
    }
}

#[test]
fn rf_utd_f_piecewise_matches_exact() {
    let _cap = super::test_cap::Cap::new("rf_utd_f_piecewise_matches_exact", 120.0);
    // Fresnel integrals against scipy.special.fresnel
    for (z, c, s) in [
        (0.3, 0.2994009760520472, 0.014116998006576587),
        (1.0, 0.779893400376823, 0.4382591473903547),
        (1.49, 0.45458652017763695, 0.7011132249982798),
        (1.51, 0.4361161680360173, 0.693461421915976),
        (3.0, 0.6057207892976857, 0.496312998967375),
        (10.0, 0.49989869420551575, 0.46816997858488224),
    ] {
        let (cc, ss) = fresnel_cs(z);
        assert!((cc - c).abs() < 1e-13 && (ss - s).abs() < 1e-13, "fresnel({z}) = {cc}, {ss}");
    }
    // F(X): limits and the GPU-shared piecewise form
    assert!((utd_f_exact(1e4) - 1.0).norm() < 1e-4);
    let mut worst: f64 = 0.0;
    for i in 0..4000 {
        let x = 10f64.powf(-4.0 + 8.0 * i as f64 / 3999.0);
        worst = worst.max((utd_f(x) - utd_f_exact(x)).norm());
    }
    eprintln!("utd_f piecewise max |error| {worst:.2e}");
    assert!(worst < 2e-5, "piecewise F(X) error {worst:e}");
    // small-argument behaviour: F → √(πX)e^{jπ/4}
    let x = 1e-6;
    assert!((utd_f_exact(x) / ((PI * x).sqrt() * C64::from_polar(1.0, PI / 4.0)) - 1.0).norm() < 1e-2);
}

#[test]
fn rf_materials_follow_itu_p2040() {
    let _cap = super::test_cap::Cap::new("rf_materials_follow_itu_p2040", 120.0);
    // ε_c = a f^b − j·17.98·c·f^(d−1) (f in GHz)
    let c = Material::Concrete.eps_c(1e9);
    assert!((c.re - 5.24).abs() < 1e-12);
    assert!((c.im + 17.98 * 0.0462).abs() < 0.01 * 17.98 * 0.0462);
    let w = Material::Wood.eps_c(100e6);
    let want = -17.98 * 0.0047 * 0.1f64.powf(1.0718 - 1.0);
    assert!((w.im - want).abs() < 0.002 * want.abs());
    assert!(Material::Concrete.extrapolated(80e6) && !Material::Wood.extrapolated(80e6));
    for m in Material::PRESETS {
        assert_eq!(Material::from_key(m.key()), Some(m));
    }
    // PEC: Γ = −1, T = 0, opaque
    let s = Surface::Slab { mat: Material::Metal, t: 0.0 };
    assert!((s.refl(Pol::V, 80e6, 0.7) + 1.0).norm() < 1e-12 && s.trans(Pol::V, 80e6, 0.7).norm() == 0.0 && s.opaque());
}

#[test]
fn rf_slab_matches_matrix_and_resonance() {
    let _cap = super::test_cap::Cap::new("rf_slab_matches_matrix_and_resonance", 120.0);
    for mat in [Material::Concrete, Material::Glass, Material::Brick, Material::Custom { eps_r: 4.0, sigma: 0.02 }] {
        for f in [55e6, 80e6, 107e6] {
            for th in [0.0f64, 60.0] {
                let c = th.to_radians().cos();
                let eps = mat.eps_c(f);
                let k0 = wavenumber(f);
                let (r, t) = slab_rt_faces(Pol::V, eps, 0.3, k0, c);
                let (rm, tm) = slab_matrix(eps, 0.3, k0, c);
                assert!((r - rm).norm() < 1e-12 && (t - tm).norm() < 1e-12, "{mat:?} {f} {th}: {r} {rm} {t} {tm}");
            }
        }
    }
    // lossless half-wave resonance: R = 0, |T| = 1 at t = λ/(2√(ε − sin²θ))
    let eps = C64::new(4.0, 0.0);
    let f = 80e6;
    let lam = C0 / f;
    for th in [0.0f64, 60.0] {
        let s2 = th.to_radians().sin().powi(2);
        let t = lam / (2.0 * (4.0 - s2).sqrt());
        let (r, tr) = slab_rt_faces(Pol::V, eps, t, wavenumber(f), th.to_radians().cos());
        assert!(r.norm() < 1e-12 && (tr.norm() - 1.0).abs() < 1e-12, "resonance {th}: R {r} T {tr}");
    }
    // vacuum slab: T_eff = 1 (the straight ray already carries the phase), R = 0
    let (r, t) = slab_rt_eff(Pol::V, C64::new(1.0, 0.0), 0.3, wavenumber(f), 0.6);
    assert!(r.norm() < 1e-15 && (t - 1.0).norm() < 1e-12);
    // TMz grazing: Γ → −1 for any dielectric
    assert!((gamma(Pol::V, Material::Glass.eps_c(f), 1e-9) + 1.0).norm() < 1e-6);
}

#[test]
fn rf_reciprocal_wedge_heuristic() {
    let _cap = super::test_cap::Cap::new("rf_reciprocal_wedge_heuristic", 120.0);
    let w = Wedge {
        n: 1.6,
        face0: Surface::HalfSpace { mat: Material::Concrete },
        facen: Surface::HalfSpace { mat: Material::Brick },
        kind: WedgeKind::Block,
    };
    let f = 70e6;
    let mut asym_l: f64 = 0.0;
    for (phi, php) in [(0.4, 2.0), (3.5, 0.7), (1.3, 4.6), (2.2, 2.9)] {
        let a = w.d(Pol::V, f, phi, php, 7.0, LossyWedge::Reciprocal);
        let b = w.d(Pol::V, f, php, phi, 7.0, LossyWedge::Reciprocal);
        assert!((a - b).norm() < 1e-12 * a.norm(), "reciprocal heuristic not symmetric");
        let a = w.d(Pol::V, f, phi, php, 7.0, LossyWedge::Luebbers);
        let b = w.d(Pol::V, f, php, phi, 7.0, LossyWedge::Luebbers);
        asym_l = asym_l.max((a - b).norm() / a.norm());
    }
    eprintln!("Luebbers (published) asymmetry under φ↔φ': {asym_l:.3}");
    assert!(asym_l > 1e-4);
    // PEC: both forms are KP's D_s
    let p = Wedge { face0: Surface::HalfSpace { mat: Material::Metal }, facen: Surface::HalfSpace { mat: Material::Metal }, ..w };
    let (a, b) = (p.d(Pol::V, f, 0.9, 2.4, 5.0, LossyWedge::Luebbers), p.d(Pol::V, f, 0.9, 2.4, 5.0, LossyWedge::Reciprocal));
    assert!((a - b).norm() < 1e-14);
}

// ------------------------------------------------------------------------------------------------
// B9.1 free space

#[test]
fn rf_free_space_level_and_slope() {
    let _cap = super::test_cap::Cap::new("rf_free_space_level_and_slope", 120.0);
    // 2D Friis: |½H0|² = λ/(4π²ρ) in the far field
    for f in [54e6, 80e6, 107e6] {
        let lam = C0 / f;
        for rho in [10.0, 100.0, 1000.0] {
            let a = 10.0 * (lam / (4.0 * PI * PI * rho)).log10();
            let b = db(free_space(wavenumber(f), rho));
            assert!((a - b).abs() < 0.005, "{f} {rho}: {a} vs {b}");
        }
    }
    // a 0 dBFS TX at 100 m reads ≈ −29 dBFS: −29.07 dB at 61.25 MHz (NTSC ch 3 vision)
    let l100 = db(free_space(wavenumber(61.25e6), 100.0));
    eprintln!("free space 100 m @ 61.25 MHz: {l100:.3} dB");
    assert!((l100 + 29.0).abs() < 0.1, "level at 100 m {l100}");
    // 10 dB per decade of distance, −10·log10(f) over the band
    let k = wavenumber(80e6);
    assert!((db(free_space(k, 100.0)) - db(free_space(k, 1000.0)) - 10.0).abs() < 0.01);
    let s = db(free_space(wavenumber(50e6), 100.0)) - db(free_space(wavenumber(110e6), 100.0));
    assert!((s - 10.0 * (110.0f64 / 50.0).log10()).abs() < 0.01, "band slope {s}");
}

#[test]
fn rf_free_space_channel_matches_h0() {
    let _cap = super::test_cap::Cap::new("rf_free_space_channel_matches_h0", 120.0);
    let band = Band { fc: 80e6, fs: 60e6 }; // 50–110 MHz
    let n = 2048;
    let p = params(10, 0, 0, 80e6);
    for rho in [1.0, 10.0, 100.0, 1000.0] {
        let (geo, out) = run(&Scene::default(), &[V2::new(0.0, 0.0)], &[polar(rho, 33.0)], &p);
        assert_eq!(out.paths.len(), 1);
        let path = &out.paths[0];
        assert!((path.len / C0 - rho / C0).abs() < 1e-12, "τ error");
        let ps = vec![path];
        let pcs = coefs(&geo, &ps, &band.coarse(), &isotropic, &isotropic, LossyWedge::Reciprocal);
        let h = synth_h(&band, &band.coarse(), &pcs, n);
        let (mut emag, mut eph): (f64, f64) = (0.0, 0.0);
        for (j, hj) in h.iter().enumerate() {
            let f = band.bin_freq(j, n);
            let want = free_space(wavenumber(f), rho);
            emag = emag.max((db(*hj) - db(want)).abs());
            eph = eph.max(deg((hj / want).arg()).abs());
        }
        eprintln!("free space {rho} m: max |ΔdB| {emag:.2e}, max |Δφ| {eph:.2e}°");
        assert!(emag < 0.01 && eph < 0.1, "{rho} m: {emag} dB, {eph}°");
    }
}

#[test]
fn rf_impulse_arrives_at_tau() {
    let _cap = super::test_cap::Cap::new("rf_impulse_arrives_at_tau", 120.0);
    // PAL ×3 band from 54 MHz
    let fs = 3.0 * 17.734_475e6;
    let band = Band::from_start(54e6, fs);
    let p = params(10, 0, 0, band.fc);
    for rho in [7.0, 100.0, 750.0] {
        let (geo, out) = run(&Scene::default(), &[V2::new(0.0, 0.0)], &[V2::new(rho, 0.0)], &p);
        let ps: Vec<&Path> = out.paths.iter().collect();
        let pcs = coefs(&geo, &ps, &band.coarse(), &isotropic, &isotropic, LossyWedge::Reciprocal);
        let taps = time_limit(&band, &band.coarse(), &pcs, &TimeLimit::default());
        // an impulse through the FIR (direct convolution)
        let nx = taps.n;
        let mut x = vec![C64::new(0.0, 0.0); nx];
        x[0] = C64::new(1.0, 0.0);
        let mut y = vec![C64::new(0.0, 0.0); nx];
        for i in 0..nx {
            for (m, t) in taps.taps.iter().enumerate() {
                if i >= m && x[i - m].norm() > 0.0 {
                    y[i] += t * x[i - m];
                }
            }
        }
        // group delay at the band centre from the DFT phase slope
        let dft = |nu: f64| -> C64 { y.iter().enumerate().map(|(i, v)| v * C64::from_polar(1.0, -TAU * nu * i as f64 / nx as f64)).sum() };
        let (a, b) = (dft(-0.5), dft(0.5));
        let gd = -(b / a).arg() / (TAU / nx as f64) - taps.pre as f64;
        let want = rho / C0 * fs;
        eprintln!("impulse {rho} m: arrives {gd:.4} samples, τ·fs {want:.4}");
        assert!((gd - want).abs() < 0.01, "{rho} m: {gd} vs {want}");
        // the time-limited H against the exact one in the inner 80 % of the band
        let h = synth_h(&band, &band.coarse(), &pcs, taps.n);
        let mut worst: f64 = 0.0;
        let mut worst_ph: f64 = 0.0;
        for j in taps.n / 10..taps.n * 9 / 10 {
            let i = (j + taps.n / 2) % taps.n;
            let ht = taps.h_band(i);
            worst = worst.max((db(ht) - db(h[j])).abs());
            worst_ph = worst_ph.max(deg((ht / h[j]).arg()).abs());
        }
        eprintln!("  time-limited H vs exact (inner 80 %): {worst:.3e} dB, {worst_ph:.3e}°");
        assert!(worst < 0.05 && worst_ph < 0.5, "time limiting error {worst} dB {worst_ph}°");
    }
}

// ------------------------------------------------------------------------------------------------
// B9.4 two coherent TX

#[test]
fn rf_two_ray_fringes_and_nulls() {
    let _cap = super::test_cap::Cap::new("rf_two_ray_fringes_and_nulls", 120.0);
    let f = 61.25e6;
    let lam = C0 / f;
    let k = wavenumber(f);
    let (t1, t2) = (V2::new(0.0, 10.0 * lam), V2::new(0.0, -10.0 * lam));
    let x = 100.0;
    let delta = |y: f64| (V2::new(x, y) - t1).len() - (V2::new(x, y) - t2).len();
    // y where the path difference is (m + ½)λ (Δ decreases with y)
    let solve = |target: f64| -> f64 {
        let (mut lo, mut hi) = (-300.0, 300.0);
        for _ in 0..200 {
            let m = 0.5 * (lo + hi);
            if delta(m) > target {
                lo = m;
            } else {
                hi = m;
            }
        }
        0.5 * (lo + hi)
    };
    let ms: Vec<i32> = (-3..3).collect();
    let ys: Vec<f64> = ms.iter().map(|&m| solve((m as f64 + 0.5) * lam)).collect();
    let mut rxs = Vec::new();
    for &y in &ys {
        for dy in [0.0, -0.01, 0.01, -0.5, 0.5] {
            rxs.push(V2::new(x, y + dy));
        }
    }
    let p = params(10, 0, 0, f);
    let (geo, out) = run(&Scene::default(), &[t1, t2], &rxs, &p);
    let h = |ri: usize| h_iso(&geo, &out, 0, ri as u32, f) + h_iso(&geo, &out, 1, ri as u32, f);
    for (i, &y) in ys.iter().enumerate() {
        let b = i * 5;
        let single = free_space(k, (V2::new(x, y) - t1).len());
        let depth = db(h(b)) - db(single);
        eprintln!("null m={} at y={y:.3} m: {depth:.1} dB below one TX", ms[i]);
        assert!(depth < -20.0, "null depth {depth}");
        for d in 1..5 {
            assert!(h(b).norm() < h(b + d).norm(), "not a minimum at y={y}");
        }
    }
    // local fringe spacing λ/(2 sin(Δθ/2)) between the two nulls around the axis
    for w in [&ys[2..4]] {
        let ym = 0.5 * (w[0] + w[1]);
        let pm = V2::new(x, ym);
        let dth = ((t1 - pm).angle() - (t2 - pm).angle()).abs();
        let want = lam / (2.0 * (dth / 2.0).sin());
        let got = (w[1] - w[0]).abs();
        assert!((got / want - 1.0).abs() < 0.01, "fringe spacing {got} vs {want}");
    }
}

// ------------------------------------------------------------------------------------------------
// B9.3 single wall

#[test]
fn rf_wall_reflection_and_transmission_match_closed_forms() {
    let _cap = super::test_cap::Cap::new("rf_wall_reflection_and_transmission_match_closed_forms", 120.0);
    let (tx, rx_up, rx_dn) = (V2::new(0.0, 10.0), V2::new(50.0, 5.0), V2::new(50.0, -5.0));
    let img = V2::new(0.0, -10.0);
    let p = params(12, 2, 0, 80e6);
    for mat in [Material::Concrete, Material::Glass, Material::Metal] {
        // solid block (half-space Γ)
        let blk = Block { poly: vec![V2::new(-5000.0, 0.0), V2::new(-5000.0, -100.0), V2::new(5000.0, -100.0), V2::new(5000.0, 0.0)], mat };
        let scene = Scene { blocks: vec![blk], ..Scene::default() };
        let (geo, out) = run(&scene, &[tx], &[rx_up], &p);
        for f in [55e6, 80e6, 105e6] {
            let k = wavenumber(f);
            let (d1, d2) = ((rx_up - tx).len(), (rx_up - img).len());
            let g = gamma(Pol::V, mat.eps_c(f), 15.0 / d2);
            let g = if mat.is_pec() { C64::new(-1.0, 0.0) } else { g };
            let want = 0.5 * (hankel2_0(k * d1) + g * hankel2_0(k * d2));
            let got = h_iso(&geo, &out, 0, 0, f);
            assert!((got - want).norm() < 1e-9 * want.norm(), "{mat:?} block {f}: {got} vs {want}");
        }
        // thin wall 0.2 m: R_eff above, T_eff behind
        let wall = Wall { a: V2::new(-5000.0, 0.0), b: V2::new(5000.0, 0.0), mat, t: 0.2 };
        let scene = Scene { walls: vec![wall], ..Scene::default() };
        let (geo, out) = run(&scene, &[tx], &[rx_up, rx_dn], &p);
        let s = Surface::Slab { mat, t: 0.2 };
        for f in [55e6, 80e6, 105e6] {
            let k = wavenumber(f);
            let (d1, d2) = ((rx_up - tx).len(), (rx_up - img).len());
            let want = 0.5 * (hankel2_0(k * d1) + s.refl(Pol::V, f, 15.0 / d2) * hankel2_0(k * d2));
            let got = h_iso(&geo, &out, 0, 0, f);
            assert!((got - want).norm() < 1e-9 * want.norm(), "{mat:?} wall refl {f}");
            let d = (rx_dn - tx).len();
            let want = 0.5 * hankel2_0(k * d) * s.trans(Pol::V, f, 15.0 / d);
            let got = h_iso(&geo, &out, 0, 1, f);
            assert!((got - want).norm() <= 1e-9 * want.norm().max(1e-30), "{mat:?} wall trans {f}");
        }
    }
}

#[test]
fn rf_lossy_region_attenuates_the_crossed_length() {
    let _cap = super::test_cap::Cap::new("rf_lossy_region_attenuates_the_crossed_length", 120.0);
    let reg = Region { poly: vec![V2::new(40.0, -10.0), V2::new(60.0, -10.0), V2::new(60.0, 10.0), V2::new(40.0, 10.0)], db_m: 0.05 };
    let scene = Scene { regions: vec![reg], ..Scene::default() };
    let (geo, out) = run(&scene, &[V2::new(0.0, 0.0)], &[V2::new(100.0, 0.0)], &params(10, 0, 0, 80e6));
    let got = db(h_iso(&geo, &out, 0, 0, 80e6)) - db(free_space(wavenumber(80e6), 100.0));
    assert!((got + 1.0).abs() < 1e-9, "20 m × 0.05 dB/m: {got}");
}

// ------------------------------------------------------------------------------------------------
// B9.2 half-plane / knife edge, B9.5 wedge

#[test]
fn rf_half_plane_utd_matches_exact_series() {
    let _cap = super::test_cap::Cap::new("rf_half_plane_utd_matches_exact_series", 120.0);
    let f = 80e6;
    let lam = C0 / f;
    let k = wavenumber(f);
    // PEC half-plane: face 0 along +x from the edge at the origin
    let scene = Scene { walls: vec![Wall { a: V2::new(0.0, 0.0), b: V2::new(5000.0, 0.0), mat: Material::Metal, t: 0.0 }], ..Scene::default() };
    let (rs, phs) = (3.0 * lam, 50f64.to_radians());
    let tx = V2::new(rs * phs.cos(), rs * phs.sin());
    let radii = [1.5 * lam, 2.0 * lam, 5.0 * lam];
    let phis: Vec<f64> = (1..72).map(|i| (5.0 * i as f64).to_radians()).collect();
    let rxs: Vec<V2> = radii.iter().flat_map(|&r| phis.iter().map(move |&a| V2::new(r * a.cos(), r * a.sin()))).collect();
    let (geo, out) = run(&scene, &[tx], &rxs, &params(12, 2, 1, f));
    let mut worst: f64 = 0.0;
    for (ri, &r) in radii.iter().enumerate() {
        let exact = wedge_series(2.0, k, rs, phs, r);
        let ex: Vec<C64> = phis.iter().map(|&a| exact(a)).collect();
        let peak = ex.iter().map(|e| e.norm()).fold(0.0, f64::max);
        for (ai, e) in ex.iter().enumerate() {
            let u = h_iso(&geo, &out, 0, (ri * phis.len() + ai) as u32, f);
            if e.norm() > 0.1 * peak {
                worst = worst.max((db(u) - db(*e)).abs());
            } else {
                assert!((u - e).norm() < 0.05 * peak, "null region error at r {r}, φ {}", deg(phis[ai]));
            }
        }
    }
    eprintln!("half-plane UTD vs exact series (1.5–5 λ): max {worst:.3} dB");
    assert!(worst < 0.5, "half-plane error {worst} dB");
}

#[test]
fn rf_shadow_boundaries_are_continuous() {
    let _cap = super::test_cap::Cap::new("rf_shadow_boundaries_are_continuous", 120.0);
    let f = 80e6;
    let lam = C0 / f;
    let k = wavenumber(f);
    // screen perpendicular to the path: wall from the edge (origin) down; TX 200 λ to the left
    let scene = Scene { walls: vec![Wall { a: V2::new(0.0, 0.0), b: V2::new(0.0, -5000.0), mat: Material::Metal, t: 0.0 }], ..Scene::default() };
    let d = 200.0 * lam;
    let tx = V2::new(-d, 0.0);
    // ISB: continuation of the TX → edge line; RSB: mirror of it on the TX side
    let eps = 1e-6;
    let isb = |s: f64| V2::new(d * (s * eps).cos(), d * (s * eps).sin());
    let rsb = |s: f64| V2::new(-0.5 * d * (s * eps).cos(), -0.5 * d * (s * eps).sin());
    let rxs = vec![isb(1.0), isb(-1.0), rsb(1.0), rsb(-1.0)];
    let (geo, out) = run(&scene, &[tx], &rxs, &params(12, 2, 1, f));
    let h: Vec<C64> = (0..4).map(|i| h_iso(&geo, &out, 0, i, f)).collect();
    let inc = free_space(k, 2.0 * d);
    let half = db(h[0]) - db(inc);
    eprintln!("ISB: lit {:.4} / shadow {:.4} dB re incident; RSB jump {:.2e} dB", db(h[0]) - db(inc), db(h[1]) - db(inc), db(h[2]) - db(h[3]));
    assert!((half + 6.02).abs() < 0.1, "field on the ISB {half} dB");
    assert!((db(h[0]) - db(h[1])).abs() < 0.05, "ISB jump");
    assert!((db(h[2]) - db(h[3])).abs() < 0.05, "RSB jump");
    // the direct path exists on exactly one side
    let direct = |ri: u32| out.paths.iter().any(|p| p.rx == ri && p.ev.is_empty());
    assert!(direct(1) && !direct(0) || direct(0) && !direct(1));
}

#[test]
fn rf_knife_edge_matches_fresnel_kirchhoff() {
    let _cap = super::test_cap::Cap::new("rf_knife_edge_matches_fresnel_kirchhoff", 120.0);
    let f = 80e6;
    let lam = C0 / f;
    let k = wavenumber(f);
    let scene = Scene { walls: vec![Wall { a: V2::new(0.0, 0.0), b: V2::new(0.0, -5000.0), mat: Material::Metal, t: 0.0 }], ..Scene::default() };
    let (d1, d2) = (200.0 * lam, 200.0 * lam);
    let tx = V2::new(-d1, 0.0);
    let nus: Vec<f64> = (0..17).map(|i| -2.0 + 0.25 * i as f64).collect();
    // ν = h·√(2(d1+d2)/(λ d1 d2)), h = obstruction above the line of sight at the screen
    let rxs: Vec<V2> = nus
        .iter()
        .map(|&nu| {
            let h = nu / (2.0 * (d1 + d2) / (lam * d1 * d2)).sqrt();
            V2::new(d2, -h * (d1 + d2) / d1)
        })
        .collect();
    let (geo, out) = run(&scene, &[tx], &rxs, &params(12, 2, 1, f));
    let v = &geo.verts[0];
    let (mut worst_pec, mut worst_black): (f64, f64) = (0.0, 0.0);
    for (i, &nu) in nus.iter().enumerate() {
        let rx = rxs[i];
        let rel = h_iso(&geo, &out, 0, i as u32, f) / free_space(k, (rx - tx).len());
        // the same edge as a black (absorbing) screen: no face reflections, R0 = Rn = 0 —
        // the Kirchhoff screen; a PEC screen differs by its face-reflection terms
        let (php, phi) = (v.local_angle(tx), v.local_angle(rx));
        let (sp, s) = (tx.len(), rx.len());
        let z = C64::new(0.0, 0.0);
        let dbk = utd_wedge(2.0, phi, php, k, sp * s / (sp + s), z, z, C64::new(1.0, 0.0), [0, 0]);
        let mut black = free_space(k, sp) * dbk * C64::from_polar(1.0 / s.sqrt(), -k * s);
        if out.paths.iter().any(|p| p.rx == i as u32 && p.ev.is_empty()) {
            black += free_space(k, (rx - tx).len());
        }
        let black = black / free_space(k, (rx - tx).len());
        let fk = knife_edge(nu);
        worst_pec = worst_pec.max((db(rel) - db(fk)).abs());
        worst_black = worst_black.max((db(black) - db(fk)).abs());
        eprintln!("knife edge ν {nu:+.2}: UTD PEC {:.3} dB, black screen {:.3} dB, Fresnel–Kirchhoff {:.3} dB", db(rel), db(black), db(fk));
    }
    assert!(worst_black < 0.1, "black screen vs FK {worst_black} dB");
    assert!(worst_pec < 1.0, "PEC knife edge vs FK {worst_pec} dB");
}

#[test]
fn rf_right_angle_wedge_matches_exact_series() {
    let _cap = super::test_cap::Cap::new("rf_right_angle_wedge_matches_exact_series", 120.0);
    let f = 80e6;
    let lam = C0 / f;
    let k = wavenumber(f);
    let l = 5000.0;
    // PEC block in the quadrant x > 0, y < 0: exterior wedge 3π/2 (n = 1.5), face 0 along +x
    let blk = Block { poly: vec![V2::new(0.0, 0.0), V2::new(0.0, -l), V2::new(l, -l), V2::new(l, 0.0)], mat: Material::Metal };
    let scene = Scene { blocks: vec![blk], ..Scene::default() };
    let (rs, phs) = (3.0 * lam, 45f64.to_radians());
    let tx = V2::new(rs * phs.cos(), rs * phs.sin());
    let radii = [1.5 * lam, 2.0 * lam, 5.0 * lam];
    let phis: Vec<f64> = (1..54).map(|i| (5.0 * i as f64).to_radians()).collect();
    let rxs: Vec<V2> = radii.iter().flat_map(|&r| phis.iter().map(move |&a| V2::new(r * a.cos(), r * a.sin()))).collect();
    let (geo, out) = run(&scene, &[tx], &rxs, &params(12, 2, 1, f));
    assert!(geo.verts.iter().any(|v| v.p.len() < 1e-9 && (v.wedge.n - 1.5).abs() < 1e-12));
    let mut worst: f64 = 0.0;
    for (ri, &r) in radii.iter().enumerate() {
        let exact = wedge_series(1.5, k, rs, phs, r);
        let ex: Vec<C64> = phis.iter().map(|&a| exact(a)).collect();
        let peak = ex.iter().map(|e| e.norm()).fold(0.0, f64::max);
        for (ai, e) in ex.iter().enumerate() {
            let u = h_iso(&geo, &out, 0, (ri * phis.len() + ai) as u32, f);
            if e.norm() > 0.1 * peak {
                worst = worst.max((db(u) - db(*e)).abs());
            } else {
                assert!((u - e).norm() < 0.05 * peak);
            }
        }
    }
    eprintln!("right-angle wedge UTD vs exact series (1.5–5 λ): max {worst:.3} dB");
    assert!(worst < 1.0, "wedge error {worst} dB");
}

// ------------------------------------------------------------------------------------------------
// B9.6 corridor: multiple bounces, delays, dedup

fn corridor_images(tx: V2, rx: V2, w: f64, m_max: usize) -> Vec<(Vec<u32>, f64, Vec<f64>)> {
    // (sequence of walls: 0 = bottom y=0, 1 = top y=w), image distance, cos θ per bounce
    let mut out = vec![(Vec::new(), (rx - tx).len(), Vec::new())];
    for m in 1..=m_max {
        for first in 0..2u32 {
            let seq: Vec<u32> = (0..m as u32).map(|i| (first + i) % 2).collect();
            let mut y = tx.y;
            for &s in &seq {
                y = if s == 0 { -y } else { 2.0 * w - y };
            }
            let d = (rx - V2::new(tx.x, y)).len();
            let c = (rx.y - y).abs() / d;
            out.push((seq, d, vec![c; m]));
        }
    }
    out
}

#[test]
fn rf_corridor_image_set_is_exact_and_unique() {
    let _cap = super::test_cap::Cap::new("rf_corridor_image_set_is_exact_and_unique", 120.0);
    let w = 10.0;
    let (tx, rx) = (V2::new(0.0, 3.0), V2::new(40.0, 7.0));
    let f = 80e6;
    for (mat, solid) in [(Material::Metal, false), (Material::Concrete, true)] {
        let scene = if solid {
            Scene {
                blocks: vec![
                    Block { poly: vec![V2::new(-3000.0, 0.0), V2::new(-3000.0, -50.0), V2::new(3000.0, -50.0), V2::new(3000.0, 0.0)], mat },
                    Block { poly: vec![V2::new(-3000.0, w), V2::new(3000.0, w), V2::new(3000.0, w + 50.0), V2::new(-3000.0, w + 50.0)], mat },
                ],
                ..Scene::default()
            }
        } else {
            Scene {
                walls: vec![Wall { a: V2::new(-3000.0, 0.0), b: V2::new(3000.0, 0.0), mat, t: 0.0 }, Wall { a: V2::new(-3000.0, w), b: V2::new(3000.0, w), mat, t: 0.0 }],
                ..Scene::default()
            }
        };
        let p = TraceParams { boundary_rays: false, cutoff_db: -250.0, ..params(16, 16, 0, f) };
        let t0 = std::time::Instant::now();
        let (geo, out) = run(&scene, &[tx], &[rx], &p);
        eprintln!(
            "corridor {mat:?}: {} records, {} sequences, {} paths, {:.0} ms (SBR {:.0} ms, refine {:.0} ms)",
            out.stats.records,
            out.stats.sequences,
            out.paths.len(),
            t0.elapsed().as_secs_f64() * 1e3,
            out.stats.ms_sbr,
            out.stats.ms_refine
        );
        assert_eq!(out.stats.collisions, 0);
        assert_eq!(out.stats.duplicates, 0);
        assert!(!out.stats.truncated);
        let want = corridor_images(tx, rx, w, 16);
        assert_eq!(out.paths.len(), want.len(), "path count");
        // prim ids: bottom / top surfaces
        let bottom = |pid: u32| geo.prims[pid as usize].a.y.abs() < 1e-9 && geo.prims[pid as usize].b.y.abs() < 1e-9;
        let mut h_want = C64::new(0.0, 0.0);
        let k = wavenumber(f);
        for (seq, d, cs) in &want {
            let found = out.paths.iter().find(|p| {
                p.ev.len() == seq.len()
                    && p.ev.iter().zip(seq).all(|(e, &s)| match e {
                        Ev::R { prim, .. } => bottom(*prim) == (s == 0),
                        _ => false,
                    })
            });
            let pth = found.unwrap_or_else(|| panic!("missing image path {seq:?}"));
            assert!((pth.len - d).abs() < 1e-9, "delay of {seq:?}: {} vs {d}", pth.len);
            let mut c = C64::new(1.0, 0.0);
            for &cc in cs {
                c *= if mat.is_pec() { C64::new(-1.0, 0.0) } else { gamma(Pol::V, mat.eps_c(f), cc) };
            }
            h_want += c * 0.5 * hankel2_0(k * d);
        }
        let got = h_iso(&geo, &out, 0, 0, f);
        assert!((got - h_want).norm() < 1e-9 * h_want.norm(), "{mat:?}: H {got} vs {h_want}");
    }
}

// ------------------------------------------------------------------------------------------------
// B9.7 reciprocity, refinement correctness

fn mixed_scene() -> Scene {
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

#[test]
fn rf_reciprocity_with_diffraction_and_antennas() {
    let _cap = super::test_cap::Cap::new("rf_reciprocity_with_diffraction_and_antennas", 120.0);
    let (a, b) = (V2::new(0.0, 0.0), V2::new(50.0, 10.0));
    let p = TraceParams { max_refl: 3, ..params(14, 3, 1, 80e6) };
    let band = Band { fc: 80e6, fs: 53.2e6 };
    let ya = Antenna::yagi(80e6, 4).lut(&band.coarse());
    let lb = Antenna::lpda(54e6, 108e6).lut(&band.coarse());
    let (az_a, az_b) = (20f64.to_radians(), 200f64.to_radians());
    let pa = |phi: f64, f: f64| ya.eval(f, phi - az_a);
    let pb = |phi: f64, f: f64| lb.eval(f, phi - az_b);
    let (geo, ab) = run(&mixed_scene(), &[a], &[b], &p);
    let (_, ba) = run(&mixed_scene(), &[b], &[a], &p);
    let nd = ab.paths.iter().filter(|p| p.n_diff > 0).count();
    eprintln!("reciprocity: {} paths A→B ({} diffracted), {} B→A", ab.paths.len(), nd, ba.paths.len());
    assert_eq!(ab.paths.len(), ba.paths.len());
    assert!(nd > 0);
    for f in [56e6, 80e6, 104e6] {
        for (h1, h2) in [
            (h_iso(&geo, &ab, 0, 0, f), h_iso(&geo, &ba, 0, 0, f)),
            (h_pair(&geo, &ab, 0, 0, f, &pa, &pb, LossyWedge::Reciprocal), h_pair(&geo, &ba, 0, 0, f, &pb, &pa, LossyWedge::Reciprocal)),
        ] {
            assert!((h1 - h2).norm() < 1e-6 * h1.norm(), "{f}: {h1} vs {h2}");
        }
    }
}

#[test]
fn rf_refinement_is_exact_and_dedup_unique() {
    let _cap = super::test_cap::Cap::new("rf_refinement_is_exact_and_dedup_unique", 120.0);
    let (a, b) = (V2::new(0.0, 0.0), V2::new(50.0, 10.0));
    let (geo, out) = run(&mixed_scene(), &[a], &[b], &params(13, 4, 2, 80e6));
    assert_eq!(out.stats.collisions, 0);
    assert_eq!(out.stats.duplicates, 0);
    let mut hashes: Vec<u64> = out.paths.iter().map(|p| p.hash).collect();
    hashes.sort();
    hashes.dedup();
    assert_eq!(hashes.len(), out.paths.len());
    assert!(out.paths.iter().any(|p| p.n_diff == 2), "no second-order diffraction found");
    for p in &out.paths {
        // geometry: each reflection point on its segment, angle in = angle out
        let mut idx = 1;
        for e in &p.ev {
            let (prev, q, next) = (p.pts[idx - 1], p.pts[idx], p.pts[idx + 1]);
            match *e {
                Ev::R { prim, cos } => {
                    let pr = &geo.prims[prim as usize];
                    assert!(pr.side(q).abs() < 1e-9, "Q off its line");
                    let u = (q - pr.a).dot(pr.dir) / pr.len;
                    assert!((-1e-9..=1.0 + 1e-9).contains(&u), "Q off its segment");
                    let (ci, co) = (pr.cos_inc(q - prev), pr.cos_inc(next - q));
                    assert!((ci - co).abs() < 1e-9 && (ci - cos).abs() < 1e-9, "Snell");
                }
                Ev::D { vert, .. } => assert!((geo.verts[vert as usize].p - q).len() < 1e-12),
                Ev::P { .. } => {}
            }
            idx += 1;
        }
        // unfolded length ≥ straight distance, delays consistent with the geometry
        let poly: f64 = p.pts.windows(2).map(|w| (w[1] - w[0]).len()).sum();
        assert!((poly - p.len).abs() < 1e-9, "unfolded length {} vs polyline {poly}", p.len);
    }
    // a blocked reflection is rejected: a metal block between TX and the wall's reflection point
    let scene = Scene {
        walls: vec![Wall { a: V2::new(-100.0, 0.0), b: V2::new(100.0, 0.0), mat: Material::Concrete, t: 0.2 }],
        blocks: vec![Block { poly: vec![V2::new(8.0, 1.0), V2::new(9.0, 1.0), V2::new(9.0, 2.5), V2::new(8.0, 2.5)], mat: Material::Metal }],
        ..Scene::default()
    };
    let (_, out) = run(&scene, &[V2::new(0.0, 10.0)], &[V2::new(20.0, 10.0)], &params(12, 1, 0, 80e6));
    assert!(out.paths.iter().any(|p| p.ev.is_empty()), "direct path missing");
    assert!(!out.paths.iter().any(|p| p.n_refl == 1 && p.trans.is_empty()), "blocked reflection accepted");
}

// ------------------------------------------------------------------------------------------------
// beams (ray adjacency + exact boundary rays) against the refined paths

#[test]
fn rf_beams_tile_and_match_paths() {
    let _cap = super::test_cap::Cap::new("rf_beams_tile_and_match_paths", 120.0);
    let f = 80e6;
    let tx = V2::new(0.0, 0.0);
    for diff in [0u32, 1] {
        let p = TraceParams { max_refl: 2, max_trans: 2, ..params(14, 2, diff, f) };
        // probe points on a jittered grid, away from walls
        let geo0 = Geometry::build(&mixed_scene());
        let mut pts = Vec::new();
        let mut s = 12345u64;
        let mut rnd = || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (s >> 11) as f64 / (1u64 << 53) as f64
        };
        while pts.len() < 150 {
            let q = V2::new(-15.0 + 80.0 * rnd(), -35.0 + 70.0 * rnd());
            let near = geo0.prims.iter().any(|pr| {
                let u = ((q - pr.a).dot(pr.dir) / pr.len).clamp(0.0, 1.0);
                (pr.a + pr.dir * (u * pr.len) - q).len() < 0.5
            });
            let inside = point_in_poly(&mixed_scene().blocks[0].poly, q);
            if !near && !inside && q.len() > 2.0 {
                pts.push(q);
            }
        }
        let (geo, out) = run(&mixed_scene(), &[tx], &pts, &p);
        let mut errs: Vec<f64> = Vec::new();
        for (i, &q) in pts.iter().enumerate() {
            let hb: C64 = out.trees.iter().map(|t| beam_field(&geo, t, q, LossyWedge::Reciprocal)).sum();
            let hp = h_iso(&geo, &out, 0, i as u32, f);
            errs.push((db(hb) - db(hp)).abs());
        }
        let mut sorted = errs.clone();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let ok = errs.iter().filter(|&&e| e < 0.2).count();
        eprintln!(
            "beams vs paths (diff {diff}): median {:.2e} dB, 95th {:.2e} dB, max {:.2e} dB, {}/{} within 0.2 dB",
            sorted[sorted.len() / 2],
            sorted[sorted.len() * 95 / 100],
            sorted[sorted.len() - 1],
            ok,
            errs.len()
        );
        assert!(ok * 100 >= errs.len() * 97, "beam field disagrees at too many points");
        assert!(sorted[sorted.len() / 2] < 0.01);
    }
}

// ------------------------------------------------------------------------------------------------
// antennas

fn directivity_db(a: &Antenna, f: f64, phi: f64) -> f64 {
    // D = |p|² / (η (1 − |Γ|²))
    let acc = a.mom().map_or(1.0, |m| m.solve(f).accepted);
    10.0 * (a.pattern(f, phi).norm_sqr() / (a.eff * acc)).log10()
}

#[test]
fn rf_antenna_power_is_conserved() {
    let _cap = super::test_cap::Cap::new("rf_antenna_power_is_conserved", 120.0);
    let f = 70e6;
    let ants = [
        Antenna::dipole(65e6),
        Antenna::yagi(67e6, 6),
        Antenna::lpda(54e6, 108e6),
        Antenna::new(AntennaType::Corner { f0: 70e6, angle_deg: 90.0, s: 0.5, side: 1.0, gap: 0.1 }),
        Antenna::new(AntennaType::Array { f0: 70e6, n: 4, spacing: 0.5, steer_deg: 20.0, weights: vec![] }),
    ];
    for a in &ants {
        let m = a.mom().unwrap();
        let s = m.solve(f);
        let n = 2880;
        let num: f64 = (0..n).map(|i| a.pattern(f, TAU * i as f64 / n as f64).norm_sqr()).sum::<f64>() / n as f64;
        assert!((num - s.accepted).abs() < 1e-6, "{:?}: mean |p|² {num} vs accepted {}", a.kind, s.accepted);
        let pi = m.power_integral(&s) * R_ELEM / TAU;
        assert!((pi - s.accepted).abs() < 1e-9, "power identity");
    }
}

#[test]
fn rf_dipole_is_omni_and_matched_at_resonance() {
    let _cap = super::test_cap::Cap::new("rf_dipole_is_omni_and_matched_at_resonance", 120.0);
    let a = Antenna::dipole(65e6);
    let z = a.zin(65e6).unwrap();
    assert!((z - C64::new(73.0, 0.0)).norm() < 1e-6, "Zin at resonance {z}");
    let g: Vec<f64> = (0..36).map(|i| db(a.pattern(65e6, i as f64 * 0.17))).collect();
    let rip = g.iter().cloned().fold(f64::MIN, f64::max) - g.iter().cloned().fold(f64::MAX, f64::min);
    assert!(rip < 1e-9 && g[0].abs() < 1e-9, "dipole: ripple {rip}, gain {}", g[0]);
    // detuned: capacitive below, inductive above, mismatch loss
    let (zl, zh) = (a.zin(58e6).unwrap(), a.zin(72e6).unwrap());
    assert!(zl.im < -50.0 && zh.im > 50.0, "{zl} {zh}");
    assert!(db(a.pattern(58e6, 0.0)) < -0.5);
}

#[test]
fn rf_yagi_matches_design_measurement() {
    let _cap = super::test_cap::Cap::new("rf_yagi_matches_design_measurement", 120.0);
    // design §B6 (scratchpad py/checks.py): 4 el at 67 MHz, 0.2 λ, f_m 0.95/1.00/1.05/1.05
    let a = Antenna { z0: 50.0, ..Antenna::yagi(67e6, 4) };
    for (f, d_fwd, fb, zin) in [(61e6, 3.1, -0.2, C64::new(36.0, -72.0)), (67e6, 6.1, 12.0, C64::new(59.0, -14.0)), (73e6, -6.9, -8.3, C64::new(59.0, 133.0))] {
        let df = directivity_db(&a, f, 0.0);
        let fbm = df - directivity_db(&a, f, PI);
        let z = a.zin(f).unwrap();
        eprintln!("Yagi {:.0} MHz: D {df:.2} dBi2D, F/B {fbm:.2} dB, Zin {:.1}{:+.1}j", f / 1e6, z.re, z.im);
        assert!((df - d_fwd).abs() < 0.1 && (fbm - fb).abs() < 0.1 && (z - zin).norm() < 1.0);
    }
    assert!(directivity_db(&a, 67e6, 0.0) - directivity_db(&a, 67e6, PI) > 10.0, "F/B at f0");
}

#[test]
fn rf_lpda_is_flat_over_two_to_one() {
    let _cap = super::test_cap::Cap::new("rf_lpda_is_flat_over_two_to_one", 120.0);
    let a = Antenna::lpda(54e6, 108e6);
    let (mut gmin, mut gmax, mut fbmin, mut gam): (f64, f64, f64, f64) = (f64::MAX, f64::MIN, f64::MAX, 0.0);
    for i in 0..=108 {
        let f = 54e6 + 0.5e6 * i as f64;
        let g = db(a.pattern(f, 0.0));
        let fb = g - db(a.pattern(f, PI));
        let z = a.zin(f).unwrap();
        let zr = a.z0 * a.balun;
        gam = gam.max(((z - zr) / (z + zr)).norm());
        gmin = gmin.min(g);
        gmax = gmax.max(g);
        fbmin = fbmin.min(fb);
    }
    eprintln!("LPDA 54–108 MHz: gain {gmin:.2}…{gmax:.2} dBi2D (incl. mismatch), F/B ≥ {fbmin:.1} dB, |Γ| ≤ {gam:.2}");
    assert!(gmax - gmin < 3.0 && fbmin > 15.0 && gam < 0.5);
}

#[test]
fn rf_corner_array_horn_and_custom() {
    let _cap = super::test_cap::Cap::new("rf_corner_array_horn_and_custom", 120.0);
    let f0 = 70e6;
    // corner reflector: well above a dipole, strong F/B
    let c = Antenna::new(AntennaType::Corner { f0, angle_deg: 90.0, s: 0.5, side: 1.0, gap: 0.1 });
    let (g, fb) = (db(c.pattern(f0, 0.0)), db(c.pattern(f0, 0.0)) - db(c.pattern(f0, PI)));
    eprintln!("corner 90°: {g:.2} dBi2D, F/B {fb:.1} dB");
    assert!(g > 5.0 && fb > 15.0);
    // phased array: beam at the steering angle at f0, squints off f0
    let ar = Antenna::new(AntennaType::Array { f0, n: 6, spacing: 0.5, steer_deg: 25.0, weights: vec![] });
    let peak = |f: f64| -> f64 {
        (0..3600).map(|i| (i as f64 * 0.05 - 90.0).to_radians()).max_by(|&x, &y| ar.pattern(f, x).norm().partial_cmp(&ar.pattern(f, y).norm()).unwrap()).unwrap()
    };
    let p0 = deg(peak(f0));
    let p1 = deg(peak(1.1 * f0));
    eprintln!("array steered 25°: peak {p0:.2}° at f0, {p1:.2}° at 1.1 f0");
    assert!((p0 - 25.0).abs() < 1.5 && p1 < p0 - 1.0);
    // horn: forward beam, more directive with a wider aperture, cut off below the guide
    let horn = |a: f64| Antenna::new(AntennaType::Horn { aperture: a, flare: 100.0, throat: 3.0 });
    let (h1, h2) = (db(horn(6.0).pattern(80e6, 0.0)), db(horn(12.0).pattern(80e6, 0.0)));
    assert!(h2 > h1 + 2.0 && h1 > 3.0, "horn {h1} {h2}");
    assert!(db(horn(6.0).pattern(30e6, 0.0)) < h1 - 20.0, "horn below cut-off");
    // custom table
    let t = CustomPattern::parse("f_MHz,angle,dB,phase\n60,0,6,0\n60,180,-10,0\n80,0,3,90\n80,180,-3,0\n").unwrap();
    let a = Antenna::new(AntennaType::Custom(t));
    assert!((db(a.pattern(60e6, 0.0)) - 6.0).abs() < 1e-9);
    assert!((a.pattern(80e6, 0.0) - C64::new(0.0, 10f64.powf(0.15))).norm() < 1e-9);
    assert!(db(a.pattern(70e6, PI)).is_finite());
}

#[test]
fn rf_pattern_lut_matches_direct() {
    let _cap = super::test_cap::Cap::new("rf_pattern_lut_matches_direct", 120.0);
    let band = Band::from_start(54e6, 53.2e6);
    let fr = band.coarse();
    for a in [Antenna::yagi(67e6, 6), Antenna::lpda(54e6, 108e6), Antenna::new(AntennaType::Array { f0: 80e6, n: 8, spacing: 0.5, steer_deg: 0.0, weights: vec![] })] {
        let lut = a.lut(&fr);
        let mut worst: f64 = 0.0;
        for i in 0..200 {
            let f = band.fc - 0.5 * band.fs + band.fs * (i as f64 * 0.618).fract();
            let phi = TAU * (i as f64 * 0.377).fract();
            let d = a.pattern(f, phi);
            let peak = a.pattern(f, 0.0).norm().max(1.0);
            worst = worst.max((lut.eval(f, phi) - d).norm() / peak);
        }
        eprintln!("LUT {} angles × {} freqs: max error {worst:.2e} of peak", lut.n_ang, lut.freqs.len());
        assert!(worst < 0.02, "{:?} LUT error {worst}", a.kind);
        // the channel's coefficient grid follows the LUT: H of a free-space path through it
        let (geo, out) = run(&Scene::default(), &[V2::new(0.0, 0.0)], &[V2::new(80.0, 30.0)], &params(10, 0, 0, band.fc));
        let ps: Vec<&Path> = out.paths.iter().collect();
        let pat = |phi: f64, f: f64| lut.eval(f, phi);
        let grid = band.grid(&[&lut]);
        let n = 4096;
        let h = synth_h(&band, &grid, &coefs(&geo, &ps, &grid, &pat, &isotropic, LossyWedge::Reciprocal), n);
        let ex: Vec<C64> = (0..n).map(|j| h_at(&geo, &ps, band.bin_freq(j, n), &|phi, f| a.pattern(f, phi), &isotropic, LossyWedge::Reciprocal)).collect();
        let pk = ex.iter().map(|x| x.norm()).fold(0.0, f64::max);
        let e = h.iter().zip(&ex).map(|(x, y)| (x - y).norm()).fold(0.0, f64::max) / pk;
        eprintln!("  channel through the LUT ({} grid points): max |ΔH| {e:.2e} of peak", grid.len());
        assert!(e < 0.02);
    }
}

// ------------------------------------------------------------------------------------------------
// runtime numbers (CPU reference on this machine)

#[test]
fn rf_runtime_numbers() {
    let _cap = super::test_cap::Cap::new("rf_runtime_numbers", 120.0);
    // office floor: 6 × 4 rooms of 8 m with doors, concrete outer walls, plasterboard inside
    let mut walls = Vec::new();
    let (nx, ny, s) = (6, 4, 8.0);
    for i in 0..=nx {
        for j in 0..ny {
            let x = i as f64 * s;
            let (y0, y1) = (j as f64 * s, (j + 1) as f64 * s);
            let mat = if i == 0 || i == nx { Material::Concrete } else { Material::Plasterboard };
            if i == 0 || i == nx {
                walls.push(Wall { a: V2::new(x, y0), b: V2::new(x, y1), mat, t: 0.25 });
            } else {
                walls.push(Wall { a: V2::new(x, y0), b: V2::new(x, y1 - 1.0), mat, t: 0.1 });
            }
        }
    }
    for j in 0..=ny {
        for i in 0..nx {
            let y = j as f64 * s;
            let (x0, x1) = (i as f64 * s, (i + 1) as f64 * s);
            let mat = if j == 0 || j == ny { Material::Concrete } else { Material::Plasterboard };
            walls.push(Wall { a: V2::new(x0, y), b: V2::new(x1, y), mat, t: 0.2 });
        }
    }
    let scene = Scene { walls, ..Scene::default() };
    let geo = Geometry::build(&scene);
    let txs = [V2::new(3.0, 3.0)];
    let rxs = [V2::new(43.0, 29.0), V2::new(20.0, 12.0), V2::new(-20.0, 15.0), V2::new(28.0, 3.5)];
    let band = Band::from_start(54e6, 53.2e6);
    eprintln!("runtime: {} primitives, {} diffracting vertices", geo.prims.len(), geo.verts.len());
    for rays in [12u32, 14] {
        let p = TraceParams { max_refl: 4, max_trans: 4, ..params(rays, 4, 1, band.fc) };
        let spec = [TxSpec { pos: txs[0], pat: &iso_w }];
        let t0 = std::time::Instant::now();
        let out = trace(&geo, &spec, &rxs, &p);
        let tt = t0.elapsed().as_secs_f64() * 1e3;
        let fan_recs: usize = out.trees[1..].iter().map(|t| t.recs.len()).sum();
        let fan_bnd: usize = out.trees[1..].iter().map(|t| t.recs.iter().filter(|r| r.boundary).count()).sum();
        let tx_bnd = out.trees[0].recs.iter().filter(|r| r.boundary).count();
        eprintln!("  TX tree {} records ({} boundary), fans {} records ({} boundary), {} paths below cutoff", out.trees[0].recs.len(), tx_bnd, fan_recs, fan_bnd, out.stats.below_cutoff);
        let t1 = std::time::Instant::now();
        let mut ntaps = 0;
        for ri in 0..rxs.len() as u32 {
            let ps: Vec<&Path> = out.paths.iter().filter(|p| p.rx == ri).collect();
            let pcs = coefs(&geo, &ps, &band.coarse(), &isotropic, &isotropic, LossyWedge::Reciprocal);
            ntaps = time_limit(&band, &band.coarse(), &pcs, &TimeLimit::default()).n;
        }
        let tc = t1.elapsed().as_secs_f64() * 1e3;
        eprintln!(
            "  2^{rays} rays, refl 4, trans 4, diff 1: {} records, {} seqs, {} fans, {} paths; trace {tt:.0} ms (SBR {:.0}, refine {:.0}, diffraction {:.0}, of it incident + fans {:.0}); channel (C_p + H on {ntaps} bins + taps, 4 probes) {tc:.0} ms",
            out.stats.records, out.stats.sequences, out.stats.fans, out.paths.len(), out.stats.ms_sbr, out.stats.ms_refine, out.stats.ms_diff, out.stats.ms_fans
        );
    }
    let t2 = std::time::Instant::now();
    let _ = Antenna::yagi(67e6, 6).lut(&band.coarse());
    let ty = t2.elapsed().as_secs_f64() * 1e3;
    let t3 = std::time::Instant::now();
    let l = Antenna::lpda(54e6, 108e6).lut(&band.coarse());
    eprintln!("  antenna LUT 33 × angles: Yagi-6 {ty:.1} ms, LPDA ({} angles) {:.1} ms", l.n_ang, t3.elapsed().as_secs_f64() * 1e3);
}

