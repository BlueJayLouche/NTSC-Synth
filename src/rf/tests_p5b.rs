//! P5b tests: curved reflectors as facet chains with physical optics (owner I.11;
//! `cargo test … --lib -- rf_`). GPU tests (`rf_gpu_…`) run on any wgpu adapter and skip where
//! none exists.

use super::channel::{h_at, isotropic};
use super::physics::{free_space, hankel2_1, wavenumber, Material, WedgeKind, C0};
use super::po;
use super::scene::{FacetChain, Geometry, Scene, Wall};
use super::shapes::{sag_limit, Curve};
use super::trace_cpu::{trace, Ev, Path, TraceOutput, TraceParams, TxSpec};
use super::{C64, V2};

fn iso(_: f64) -> C64 {
    C64::new(1.0, 0.0)
}

fn db(x: f64) -> f64 {
    10.0 * x.max(1e-300).log10()
}

/// A chain from a curve's local points: vertex at `v`, axis (the concave side) toward `az` (rad).
fn place(pts: Vec<V2>, v: V2, az: f64) -> Vec<V2> {
    let (c, s) = (az.cos(), az.sin());
    pts.into_iter().map(|q| V2::new(v.x + c * q.x - s * q.y, v.y + s * q.x + c * q.y)).collect()
}

/// A metal parabolic dish of `n` facets (vertex at the origin, axis +x).
fn dish(aperture: f64, focal: f64, n: usize, mat: Material) -> FacetChain {
    FacetChain { pts: Curve::Parabola { aperture, focal }.points(n), mat, t: 0.01 }
}

fn params(f: f64) -> TraceParams {
    TraceParams { rays_log2: 12, max_refl: 2, max_trans: 2, diff_order: 1, f_ref: f, cutoff_db: -200.0, ..TraceParams::default() }
}

fn run(scene: &Scene, txs: &[V2], rxs: &[V2], p: &TraceParams) -> (Geometry, TraceOutput) {
    let geo = Geometry::build(scene);
    let specs: Vec<TxSpec> = txs.iter().map(|&pos| TxSpec { pos, pat: &iso }).collect();
    let out = trace(&geo, &specs, rxs, p);
    (geo, out)
}

fn is_po(p: &Path) -> bool {
    p.ev.iter().any(|e| matches!(e, Ev::P { .. }))
}

/// H at f for the paths of (tx, rx) passing `keep`.
fn h_of(geo: &Geometry, out: &TraceOutput, tx: u32, rx: u32, f: f64, keep: &dyn Fn(&Path) -> bool) -> C64 {
    let ps: Vec<&Path> = out.paths.iter().filter(|p| p.tx == tx && p.rx == rx && keep(p)).collect();
    h_at(geo, &ps, f, &isotropic, &isotropic, super::physics::LossyWedge::Reciprocal)
}

// ------------------------------------------------------------------------------------------------
// the facet integral

/// H1^(2) (physical optics' exact surface derivative) against SciPy, on both sides of the
/// series / asymptotic switch at x = 12.
#[test]
fn rf_hankel1_matches_scipy() {
    let _cap = super::test_cap::Cap::new("rf_hankel1_matches_scipy", 120.0);
    let refs = [
        (0.05, 0.024992188313759697, -12.789855171174974),
        (1.0, 0.44005058574493355, -0.7812128213002889),
        (3.0, 0.33905895852593626, 0.32467442479180014),
        (7.5, 0.13524842757970548, -0.25912851048611635),
        (12.0, -0.22344710449062757, -0.05709921826089657),
        (12.0001, -0.22344047241850992, -0.057121265789926136),
        (13.0, -0.07031805212177861, -0.21008140842069353),
        (30.0, -0.11875106261662291, 0.08442557066174725),
        (250.0, -0.043269038410330744, 0.025966992185484573),
    ];
    for (x, j, y) in refs {
        let h = hankel2_1(x);
        let e = (h - C64::new(j, -y)).norm() / C64::new(j, y).norm();
        assert!(e < 1e-10, "H1({x}) = {h}, want {j} − j{y} ({e:.1e})");
    }
}

/// The closed-form piecewise integral against 4096-point Gauss–Legendre of the exact integrand,
/// for facets from 0.3 λ to 6 λ, sources and observers near and far, specular and far off it,
/// metal and concrete.
#[test]
fn rf_po_facet_integral_is_accurate() {
    let _cap = super::test_cap::Cap::new("rf_po_facet_integral_is_accurate", 120.0);
    let f = 90e6;
    let k = wavenumber(f);
    let lam = C0 / f;
    let mut worst = 0.0f64;
    for &(len_l, mat) in &[(0.3, Material::Metal), (1.0, Material::Metal), (2.5, Material::Concrete), (6.0, Material::Metal)] {
        let l = len_l * lam;
        let fc = po::Facet { a: V2::new(-0.5 * l, 0.0), b: V2::new(0.5 * l, 0.0), nrm: V2::new(0.0, 1.0), surf: super::physics::Surface::Slab { mat, t: 0.2 } };
        let gam = |c: f64| fc.surf.refl(super::physics::Pol::V, f, c);
        // (xi = (−0.2, 0.4) with xo = (−5, −8): σ changes sign twice on the 1 m facet — the
        // crossing and the external division point)
        for &xi in &[V2::new(-3.0, 4.0), V2::new(0.5, 12.0), V2::new(-40.0, 15.0), V2::new(2.0, 1.2 * lam), V2::new(-0.2, 0.4)] {
            for &xo in &[V2::new(3.0, 4.0), V2::new(-0.5, 12.0), V2::new(300.0, 40.0), V2::new(-10.0, -6.0), V2::new(0.3 * l, 0.6 * l), V2::new(60.0, 1.0), V2::new(-5.0, -8.0)] {
                let a = po::facet_with(&fc, k, xi, xo, &gam);
                let r = po::facet_reference(&fc, k, xi, xo, &gam, 512);
                // relative to the facet's own scale (k·L·|A_i||A_o| at the centre): off-specular
                // values far below it are compared absolutely
                let scale = k * l * free_space(k, xi.len()).norm() * free_space(k, xo.len()).norm();
                let e = (a - r).norm() / r.norm().max(0.02 * scale);
                worst = worst.max(e);
                assert!(e < 2e-3, "L {len_l} λ, {mat:?}, xi {xi:?}, xo {xo:?}: {a} vs {r} ({e:.2e}, {} pieces)", po::pieces(&fc, k, xi, xo));
            }
        }
    }
    eprintln!("worst relative error {worst:.2e}");
}

// ------------------------------------------------------------------------------------------------
// a flat chain is the flat wall

/// A long flat chain (metal and concrete, 1 m and 7.5 m facets, one 300 m facet) gives the image
/// method's reflection of the same wall: the chain's PO paths against the wall scene's reflected
/// path, at probes well away from the ends.
#[test]
fn rf_po_flat_chain_matches_the_image_wall() {
    let _cap = super::test_cap::Cap::new("rf_po_flat_chain_matches_the_image_wall", 120.0);
    let mut worst = (0.0f64, 0.0f64);
    for &(mat, t) in &[(Material::Metal, 0.01), (Material::Concrete, 0.2)] {
        for &n in &[300usize, 40, 1] {
            let pts: Vec<V2> = (0..=n).map(|i| V2::new(-150.0 + 300.0 * i as f64 / n as f64, 0.0)).collect();
            let chain = Scene { chains: vec![FacetChain { pts, mat, t }], ..Scene::default() };
            let wall = Scene { walls: vec![Wall { a: V2::new(-150.0, 0.0), b: V2::new(150.0, 0.0), mat, t }], ..Scene::default() };
            let tx = V2::new(-7.0, 12.0);
            let rxs = [V2::new(6.0, 9.0), V2::new(25.0, 30.0), V2::new(-30.0, 4.0)];
            for &f in &[54e6, 97e6] {
                let p = params(f);
                let (gc, oc) = run(&chain, &[tx], &rxs, &p);
                let (gw, ow) = run(&wall, &[tx], &rxs, &p);
                for ri in 0..rxs.len() as u32 {
                    let hc = h_of(&gc, &oc, 0, ri, f, &|p| is_po(p));
                    let hw = h_of(&gw, &ow, 0, ri, f, &|p| p.n_refl == 1 && p.n_diff == 0);
                    let d_db = db(hc.norm_sqr()) - db(hw.norm_sqr());
                    let d_ph = (hc / hw).arg().to_degrees();
                    worst = (worst.0.max(d_db.abs()), worst.1.max(d_ph.abs()));
                    eprintln!("{mat:?} {n} facets {:.0} MHz probe {ri}: PO {:.3} dB vs image {:.3} dB (Δ {d_db:+.4} dB, {d_ph:+.3}°)", f * 1e-6, db(hc.norm_sqr()), db(hw.norm_sqr()));
                    // metal: Green's theorem with the exact reflected field (numerics only);
                    // concrete: Γ at the local-specular angle differs from GO's Γ(θ_spec) at
                    // first order in 1/kρ (2.4° at 34° grazing here)
                    let ph_tol = if mat == Material::Metal { 0.5 } else { 3.0 };
                    assert!(d_db.abs() < 0.1 && d_ph.abs() < ph_tol, "{mat:?}, {n} facets, {f} Hz, probe {ri}: Δ {d_db} dB, {d_ph}°");
                }
            }
        }
    }
    eprintln!("worst Δ {:.4} dB, {:.3}°", worst.0, worst.1);
}

// ------------------------------------------------------------------------------------------------
// the dish: emergent gain, beamwidth, squint, defocus, a dish too small

/// 2D aperture theory for a line-source feed at the focus of a parabola of aperture D, focal f:
/// the aperture field a(y) ∝ 1/√ρ(y) (ρ = f + y²/4f, the feed's cylindrical spreading mapped
/// through dy/dψ = ρ), spillover η_s = (angle the dish subtends at the focus)/2π, aperture
/// directivity kD·η_t with η_t = (∫a)²/(D∫a²) (2D: D(φ) = 2π|F|²/∫|F|²dφ, a uniform line
/// aperture gives kD = 2πD/λ). Returns (gain, the far-field pattern's power at angle θ re the
/// axis).
fn aperture_theory(d: f64, foc: f64, k: f64) -> (f64, impl Fn(f64) -> f64) {
    let n = 20000;
    let ys: Vec<f64> = (0..n).map(|i| -0.5 * d + d * (i as f64 + 0.5) / n as f64).collect();
    let a: Vec<f64> = ys.iter().map(|&y| (foc + y * y / (4.0 * foc)).powf(-0.5)).collect();
    let s1: f64 = a.iter().sum::<f64>() * d / n as f64;
    let s2: f64 = a.iter().map(|x| x * x).sum::<f64>() * d / n as f64;
    let eta_t = s1 * s1 / (d * s2);
    let edge = (0.5 * d).atan2(foc - d * d / (16.0 * foc));
    let eta_s = 2.0 * edge / std::f64::consts::TAU;
    let pat = move |th: f64| -> f64 {
        let u = k * th.sin();
        let (mut re, mut im) = (0.0, 0.0);
        for (y, w) in ys.iter().zip(&a) {
            re += w * (u * y).cos();
            im += w * (u * y).sin();
        }
        (re * re + im * im) / (s1 * n as f64 / d).powi(2)
    };
    (k * d * eta_t * eta_s, pat)
}

/// The dish's gain toward each probe: |H_PO|² / |½H0(kR)|² (the PO paths only: the feed's own
/// direct wave and the rims' diffraction excluded), R from the feed.
fn po_gain(sc: &Scene, feed: V2, rxs: &[V2], f: f64) -> Vec<f64> {
    let (g, o) = run(sc, &[feed], rxs, &params(f));
    let k = wavenumber(f);
    (0..rxs.len()).map(|ri| h_of(&g, &o, 0, ri as u32, f, &|p| is_po(p)).norm_sqr() / free_space(k, (rxs[ri] - feed).len()).norm_sqr()).collect()
}

/// Probes on an arc of radius r around `c`, angles (deg) re +x.
fn arc_probes(c: V2, r: f64, degs: &[f64]) -> Vec<V2> {
    degs.iter().map(|d| c + V2::from_angle(d.to_radians()) * r).collect()
}

/// Half-power width (deg) of a sampled pattern around its peak.
fn hpbw(degs: &[f64], g: &[f64]) -> (f64, f64) {
    let (ip, gp) = g.iter().enumerate().fold((0, 0.0), |b, (i, &v)| if v > b.1 { (i, v) } else { b });
    let half = 0.5 * gp;
    let cross = |range: &mut dyn Iterator<Item = usize>| -> f64 {
        let mut prev = ip;
        for i in range {
            if g[i] < half {
                let t = (g[prev] - half) / (g[prev] - g[i]);
                return degs[prev] + (degs[i] - degs[prev]) * t;
            }
            prev = i;
        }
        f64::NAN
    };
    let lo = cross(&mut (0..ip).rev());
    let hi = cross(&mut (ip + 1..g.len()));
    (hi - lo, degs[ip])
}

/// The emergent on-axis gain of a 30 m, f/D 0.4 metal dish fed at its focus, against 2D aperture
/// theory, with the default facets (λ/16 at the band's top) and with many; the half-power width
/// against the theory's pattern (~λ/D). Tolerance 0.5 dB: the facets' phase error (rms ≈ 0.3 of
/// the λ/16 sag's 2k·sag peak: Ruze loss ≤ 0.1 dB), the feed's near field (kf ≈ 23: < 0.05 dB),
/// PO's end-point waves vs the aperture model (the rims' contribution on axis, ~0.1–0.2 dB).
#[test]
fn rf_po_dish_gain_matches_aperture_theory() {
    let _cap = super::test_cap::Cap::new("rf_po_dish_gain_matches_aperture_theory", 120.0);
    let (d, foc, f) = (30.0, 12.0, 90e6);
    let k = wavenumber(f);
    let f_top = 54e6 + 3.0 * 14_318_181.818;
    let n_def = Curve::Parabola { aperture: d, focal: foc }.facets_for_sag(sag_limit(f_top));
    let feed = V2::new(foc, 0.0);
    let (g_th, pat) = aperture_theory(d, foc, k);
    let degs: Vec<f64> = (0..=160).map(|i| -8.0 + 0.1 * i as f64).collect();
    let r = 3000.0;
    let rxs = arc_probes(feed, r, &degs);
    let w_th = {
        let gt: Vec<f64> = degs.iter().map(|d| pat(d.to_radians())).collect();
        hpbw(&degs, &gt).0
    };
    for &n in &[n_def, 64] {
        let sc = Scene { chains: vec![dish(d, foc, n, Material::Metal)], ..Scene::default() };
        let g = po_gain(&sc, feed, &rxs, f);
        let g_axis = g[80];
        let (w, peak) = hpbw(&degs, &g);
        eprintln!(
            "{n} facets: on-axis gain {:.2} dBi2D vs aperture theory {:.2} (Δ {:+.2} dB); half-power width {w:.2}° vs {w_th:.2}° (λ/D = {:.2}°), peak at {peak:+.2}°",
            db(g_axis),
            db(g_th),
            db(g_axis) - db(g_th),
            (C0 / f / d).to_degrees()
        );
        assert!((db(g_axis) - db(g_th)).abs() < 0.5, "{n} facets: gain {:.2} vs {:.2} dB", db(g_axis), db(g_th));
        assert!((w / w_th - 1.0).abs() < 0.1, "{n} facets: width {w:.2}° vs {w_th:.2}°");
        assert!(peak.abs() < 0.15, "{n} facets: peak at {peak}°");
    }
}


/// An off-focus feed: moved across the axis by 15 % of f the beam squints to the other side by
/// about δ/f (the beam-deviation factor of a parabola, < 1) with a small scan loss; by 50 % of f
/// the coma loss is large; moved along the axis by λ/2 toward the dish the on-axis gain drops
/// (defocus). Nothing in the solver knows where the focus is: the facets' coherent sum does it.
#[test]
fn rf_po_off_focus_feed_squints_and_defocuses() {
    let _cap = super::test_cap::Cap::new("rf_po_off_focus_feed_squints_and_defocuses", 120.0);
    let (d, foc, f) = (30.0, 12.0, 90e6);
    let lam = C0 / f;
    let n = Curve::Parabola { aperture: d, focal: foc }.facets_for_sag(sag_limit(97e6));
    let sc = Scene { chains: vec![dish(d, foc, n, Material::Metal)], ..Scene::default() };
    let degs: Vec<f64> = (0..=200).map(|i| -10.0 + 0.1 * i as f64).collect();
    let r = 3000.0;
    let centre = V2::new(foc, 0.0);
    let rxs = arc_probes(centre, r, &degs);
    let on = po_gain(&sc, centre, &rxs, f);
    let (_, p_on) = hpbw(&degs, &on);
    let g_on = on.iter().cloned().fold(0.0, f64::max);
    let delta = 0.15 * foc;
    let lat = po_gain(&sc, V2::new(foc, delta), &rxs, f);
    let (_, p_lat) = hpbw(&degs, &lat);
    let g_lat = lat.iter().cloned().fold(0.0, f64::max);
    let ax = po_gain(&sc, V2::new(foc - 0.5 * lam, 0.0), &rxs, f);
    let bdf = -p_lat.to_radians() / (delta / foc);
    let far = po_gain(&sc, V2::new(foc, 0.5 * foc), &arc_probes(centre, r, &(0..=300).map(|i| -30.0 + 0.1 * i as f64).collect::<Vec<_>>()), f);
    let g_far = far.iter().cloned().fold(0.0, f64::max);
    eprintln!(
        "on focus: peak {:.2} dB at {p_on:+.2}°; lateral +{delta:.1} m: peak {:.2} dB at {p_lat:+.2}° (beam deviation factor {bdf:.2}); lateral +{:.1} m: peak {:.2} dB; axial −λ/2: on-axis {:.2} dB",
        db(g_on),
        db(g_lat),
        0.5 * foc,
        db(g_far),
        db(ax[100])
    );
    assert!(p_on.abs() < 0.15);
    // squint away from the feed's side, by a beam-deviation factor between 0.6 and 1
    assert!(p_lat < 0.0 && (0.6..=1.0).contains(&bdf), "lateral squint {p_lat}° (BDF {bdf})");
    assert!(db(g_lat) < db(g_on) - 0.1, "lateral: no scan loss ({:.2} vs {:.2} dB)", db(g_lat), db(g_on));
    assert!(db(g_far) < db(g_on) - 1.0, "lateral 0.5 f: no coma loss ({:.2} vs {:.2} dB)", db(g_far), db(g_on));
    assert!(db(ax[100]) < db(on[100]) - 1.0, "axial defocus: {:.2} vs {:.2} dB", db(ax[100]), db(on[100]));
}

/// A dish much smaller than λ (0.25 λ across, f/D 0.4) focuses nothing: on axis the field (all
/// paths) stays within a few dB of the feed alone, as a reflector rod would, far from the 2D
/// aperture gain a large dish of the same shape shows, and its pattern has no beam.
#[test]
fn rf_po_dish_too_small_has_no_gain() {
    let _cap = super::test_cap::Cap::new("rf_po_dish_too_small_has_no_gain", 120.0);
    let f = 90e6;
    let lam = C0 / f;
    let k = wavenumber(f);
    let (d, foc) = (0.25 * lam, 0.1 * lam);
    let sc = Scene { chains: vec![dish(d, foc, 4, Material::Metal)], ..Scene::default() };
    let feed = V2::new(foc, 0.0);
    let degs: Vec<f64> = (0..=12).map(|i| -90.0 + 15.0 * i as f64).collect();
    let rxs = arc_probes(feed, 3000.0, &degs);
    let (g, o) = run(&sc, &[feed], &rxs, &params(f));
    let tot: Vec<f64> = (0..rxs.len()).map(|ri| h_of(&g, &o, 0, ri as u32, f, &|_| true).norm_sqr() / free_space(k, 3000.0).norm_sqr()).collect();
    let axis = db(tot[6]);
    let spread = tot.iter().map(|&x| db(x)).fold(f64::NEG_INFINITY, f64::max) - tot.iter().map(|&x| db(x)).fold(f64::INFINITY, f64::min);
    eprintln!("dish 0.25 λ: on-axis {axis:.2} dB re the feed alone, pattern ±90° spread {spread:.2} dB ({:?})", tot.iter().map(|&x| (db(x) * 100.0).round() / 100.0).collect::<Vec<_>>());
    assert!(axis < 3.0 && spread < 6.0, "a 0.25 λ dish: {axis} dB on axis, {spread} dB spread");
}

// ------------------------------------------------------------------------------------------------
// reciprocity, the sag rule, joints and rims

/// Swapping TX and RX gives the same H(f) with a dish, a concrete wall behind the probe (dish →
/// wall → probe and wall → dish paths) and a glass reflector (PO reflection, transmission), at
/// three frequencies.
#[test]
fn rf_po_reciprocity() {
    let _cap = super::test_cap::Cap::new("rf_po_reciprocity", 120.0);
    let mut sc = Scene { chains: vec![dish(20.0, 8.0, 0, Material::Metal)], ..Scene::default() };
    sc.chains[0] = FacetChain { pts: Curve::Parabola { aperture: 20.0, focal: 8.0 }.points(9), ..sc.chains[0].clone() };
    sc.chains.push(FacetChain { pts: place(Curve::Arc { aperture: 12.0, radius: 20.0 }.points(6), V2::new(70.0, -25.0), 2.4), mat: Material::Glass, t: 0.02 });
    sc.walls.push(Wall { a: V2::new(90.0, -40.0), b: V2::new(95.0, 40.0), mat: Material::Concrete, t: 0.25 });
    let (a, b) = (V2::new(9.0, 1.5), V2::new(60.0, 12.0));
    let p = TraceParams { rays_log2: 13, cutoff_db: -160.0, ..params(70e6) };
    let (g1, o1) = run(&sc, &[a], &[b], &p);
    let (g2, o2) = run(&sc, &[b], &[a], &p);
    let n_po = o1.paths.iter().filter(|p| is_po(p)).count();
    let n_po_wall = o1.paths.iter().filter(|p| is_po(p) && p.n_refl > 0).count();
    assert!(n_po > 0 && n_po_wall > 0, "PO paths {n_po}, with a wall {n_po_wall}");
    assert_eq!(o1.paths.len(), o2.paths.len(), "path counts");
    for f in [55e6, 70e6, 96e6] {
        let h1 = h_of(&g1, &o1, 0, 0, f, &|_| true);
        let h2 = h_of(&g2, &o2, 0, 0, f, &|_| true);
        let e = (h1 - h2).norm() / h1.norm();
        eprintln!("{:.0} MHz: {} paths ({n_po} PO, {n_po_wall} of them with a wall), |ΔH|/|H| {e:.1e}", f * 1e-6, o1.paths.len());
        assert!(e < 1e-6, "{f}: {h1} vs {h2}");
    }
}

/// The default facet count keeps the sag ≤ λ/16 at the band's top and is the fewest that does;
/// a smaller count the user sets is kept and warned about.
#[test]
fn rf_po_default_facets_meet_the_sag_rule() {
    let _cap = super::test_cap::Cap::new("rf_po_default_facets_meet_the_sag_rule", 120.0);
    for &(d, foc, f_top) in &[(30.0, 12.0, 97e6), (30.0, 12.0, 125e6), (8.0, 2.0, 97e6), (60.0, 15.0, 400e6)] {
        let c = Curve::Parabola { aperture: d, focal: foc };
        let tol = sag_limit(f_top);
        let n = c.facets_for_sag(tol);
        eprintln!("D {d} m, f {foc} m, band top {:.0} MHz: {n} facets, sag {:.3} m ≤ λ/16 = {tol:.3} m ({} facets: {:.3} m)", f_top * 1e-6, c.max_sag(n), n - 1, if n > 1 { c.max_sag(n - 1) } else { 0.0 });
        assert!(c.max_sag(n) <= tol && (n == 1 || c.max_sag(n - 1) > tol));
        // through the scene JSON: auto, and a user count below the rule (warned)
        let mut w = Vec::new();
        let pts = super::shapes::chain_points(7, "parabola", [0.0, 0.0], 0.0, d, foc, 0.0, 0, &[], f_top, &mut w);
        assert_eq!(pts.len(), n + 1);
        assert!(w.is_empty());
        if n > 2 {
            let pts = super::shapes::chain_points(7, "parabola", [0.0, 0.0], 0.0, d, foc, 0.0, (n - 2) as u32, &[], f_top, &mut w);
            assert_eq!(pts.len(), n - 1);
            assert!(w.len() == 1 && w[0].contains("λ/16"), "{w:?}");
        }
    }
    // the example scene: its facets meet the rule at the module's default band top
    let (_, sc) = super::scene_json::examples().into_iter().find(|e| e.0 == "Parabolic dish").unwrap();
    let mut w = Vec::new();
    let s = sc.geometry_band(super::scene_json::DEFAULT_F_TOP, &mut w);
    assert!(w.is_empty(), "{w:?}");
    let c = &sc.chains[0];
    let curve = Curve::Parabola { aperture: c.aperture, focal: c.focal };
    assert!(curve.max_sag(s.chains[0].pts.len() - 1) <= sag_limit(super::scene_json::DEFAULT_F_TOP));
}

/// A chain's joints are no diffracting vertices; its two rims are (incident-shadow-boundary
/// terms only); a probe in the dish's shadow gets its field from the rims' diffraction, and the
/// field is continuous across a rim's shadow boundary.
#[test]
fn rf_po_joints_do_not_diffract_rims_do() {
    let _cap = super::test_cap::Cap::new("rf_po_joints_do_not_diffract_rims_do", 120.0);
    let ch = dish(30.0, 12.0, 7, Material::Metal);
    let (r0, r1) = (ch.pts[0], *ch.pts.last().unwrap());
    let geo = Geometry::build(&Scene { chains: vec![ch.clone()], ..Scene::default() });
    assert_eq!(geo.verts.len(), 2, "vertices: {:?}", geo.verts.iter().map(|v| v.p).collect::<Vec<_>>());
    for v in &geo.verts {
        assert_eq!(v.wedge.kind, WedgeKind::Rim);
        assert!((v.p - r0).len() < 1e-9 || (v.p - r1).len() < 1e-9);
    }
    // the same polyline as plain walls: every joint diffracts (the contrast)
    let walls: Vec<Wall> = ch.pts.windows(2).map(|w| Wall { a: w[0], b: w[1], mat: Material::Metal, t: 0.01 }).collect();
    let gw = Geometry::build(&Scene { walls, ..Scene::default() });
    assert_eq!(gw.verts.len(), 2 + 6, "walls: {} vertices", gw.verts.len());
    // a probe behind the dish (TX at the focus): the direct path is blocked; only rim
    // diffraction (and the facets' back residue) reaches it
    let f = 70e6;
    let feed = V2::new(12.0, 0.0);
    let behind = V2::new(-60.0, 3.0);
    let (g, o) = run(&Scene { chains: vec![ch.clone()], ..Scene::default() }, &[feed], &[behind], &params(f));
    assert!(!o.paths.iter().any(|p| p.ev.is_empty()), "direct path through the metal dish");
    let dif: Vec<&Path> = o.paths.iter().filter(|p| p.n_diff > 0).collect();
    assert!(!dif.is_empty());
    for p in &dif {
        for e in &p.ev {
            if let Ev::D { vert, .. } = e {
                assert_eq!(geo.verts[*vert as usize].wedge.kind, WedgeKind::Rim);
            }
        }
    }
    let h_d = h_of(&g, &o, 0, 0, f, &|p| p.n_diff > 0).norm();
    let h_po = h_of(&g, &o, 0, 0, f, &|p| is_po(p)).norm();
    eprintln!("behind the dish: rim diffraction {:.2} dB, PO back residue {:.2} dB", db(h_d * h_d), db(h_po * h_po));
    assert!(h_d > 3.0 * h_po, "the shadow's field should come from the rims");
    // across the upper rim's incident shadow boundary (the line feed → rim, continued): steps
    // between neighbouring points ≤ 0.2 dB (a missing or doubled half field would be 6 dB)
    let dir = (r1 - feed).norm();
    let nrm = dir.perp();
    let pts: Vec<V2> = (0..=60).map(|i| r1 + dir * 40.0 + nrm * (-3.0 + 0.1 * i as f64)).collect();
    let (g, o) = run(&Scene { chains: vec![ch], ..Scene::default() }, &[feed], &pts, &params(f));
    let lv: Vec<f64> = (0..pts.len()).map(|i| db(h_of(&g, &o, 0, i as u32, f, &|_| true).norm_sqr())).collect();
    let step = lv.windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0, f64::max);
    eprintln!("across the rim's shadow boundary: {:.2} … {:.2} dB, largest step {step:.3} dB", lv[0], lv[60]);
    assert!(step < 0.2, "step {step} dB");
}

// ------------------------------------------------------------------------------------------------
// the guard: focusing is emergent

/// No solver file knows a parabola: the generator (`shapes`) is the only code that reads a focal
/// length or names the shape; the scene JSON only carries the field to it. The tracer, physical
/// optics, channel, heatmap, worker, module and every GPU file (Rust and WGSL) must not contain
/// "parab", "focal" or a focal point / focus variable.
#[test]
fn rf_po_solver_has_no_shape_logic() {
    let _cap = super::test_cap::Cap::new("rf_po_solver_has_no_shape_logic", 120.0);
    let solver: &[(&str, &str)] = &[
        ("po.rs", include_str!("po.rs")),
        ("trace_cpu.rs", include_str!("trace_cpu.rs")),
        ("channel.rs", include_str!("channel.rs")),
        ("physics.rs", include_str!("physics.rs")),
        ("scene.rs", include_str!("scene.rs")),
        ("heatmap.rs", include_str!("heatmap.rs")),
        ("worker.rs", include_str!("worker.rs")),
        ("module.rs", include_str!("module.rs")),
        ("conv.rs", include_str!("conv.rs")),
        ("antenna.rs", include_str!("antenna.rs")),
        ("gpu/mod.rs", include_str!("gpu/mod.rs")),
        ("gpu/engine.rs", include_str!("gpu/engine.rs")),
        ("gpu/heat.rs", include_str!("gpu/heat.rs")),
        ("gpu/ctx.rs", include_str!("gpu/ctx.rs")),
        ("gpu/hk.rs", include_str!("gpu/hk.rs")),
        ("gpu/common.wgsl", include_str!("gpu/common.wgsl")),
        ("gpu/trace.wgsl", include_str!("gpu/trace.wgsl")),
        ("gpu/heat.wgsl", include_str!("gpu/heat.wgsl")),
        ("gpu/heat_flags.wgsl", include_str!("gpu/heat_flags.wgsl")),
        ("gpu/legs.wgsl", include_str!("gpu/legs.wgsl")),
    ];
    for (name, src) in solver {
        let low = src.to_lowercase();
        for bad in ["parab", "focal", "focus_", "f_focus", "focus:", "focus ="] {
            assert!(!low.contains(bad), "{name} contains \"{bad}\": shape knowledge outside the generator");
        }
        assert!(!src.contains("shapes::") && !src.contains("Curve::"), "{name} calls the shape generator");
    }
    // the generator does read it, and the physics scene's chain is only points + material
    assert!(include_str!("shapes.rs").contains("focal"));
    let c = FacetChain { pts: Vec::new(), mat: Material::Metal, t: 0.0 };
    let FacetChain { pts: _, mat: _, t: _ } = c;
}

// ------------------------------------------------------------------------------------------------
// snapshots, timing, the GPU (ignored ones run by hand)

use super::channel::TimeLimit;
use super::heatmap::{field_on, make_image, tx_weights, world_size, Field, HeatJob, HmGrid, ImgSet};
use super::scene_json::{examples, SceneJ};
use super::worker::{compute_once, resolve_ants, Job};
use std::sync::Arc;

fn band() -> super::channel::Band {
    super::channel::Band::from_start(54e6, 3.0 * 14_318_181.8)
}

fn job(sc: &SceneJ, tracer: usize, rays: u32, refl: u32) -> Job {
    let b = band();
    Job { version: 1, scene: Arc::new(sc.clone()), band: b, tp: TraceParams { rays_log2: rays, max_refl: refl, max_trans: 4, diff_order: 1, f_ref: b.fc, ..TraceParams::default() }, tracer, cpu_rays_log2: 12, cpu_refl: 4, tl: TimeLimit::default(), cal_m: 100.0, env: 0, feed_hz: [b.fc; 8], reduced: false, sync: true, cpu_cap: 0.25 }
}

fn heat_field(ctx: Result<Arc<super::gpu::Ctx>, String>, j: &Job, f_hz: f64, g: &HmGrid) -> (Field, Vec<(usize, C64)>) {
    let hj = HeatJob { version: 1, job: j.clone(), f_hz, res: 640, cpu_res: 256, img: ImgSet { q: 0, src: 0, db_lo: -150.0, db_hi: 0.0, grad: 0, wave_s: 3.0, auto: false }, rate: 5.0, cpu_s: 0.0 };
    let mut luts = std::collections::HashMap::new();
    let mut warn = Vec::new();
    let (txs, _) = resolve_ants(j, &mut luts, &mut warn);
    let f = field_on(ctx, &hj, &txs, g, g, None, &mut warn);
    (f, tx_weights(j, &txs, f_hz))
}

/// The dish example and its variants: the feed off focus (0.25 f across the axis) and a dish
/// too small (3 m across, 0.55 λ at V1's 55.25 MHz, the same f/D).
fn dish_variants() -> Vec<(&'static str, SceneJ)> {
    let (_, sc) = examples().into_iter().find(|e| e.0 == "Parabolic dish").unwrap();
    let mut off = sc.clone();
    off.ants[0].pos[1] += 0.25 * sc.chains[0].focal;
    let mut small = sc.clone();
    small.chains[0].aperture = 3.0;
    small.chains[0].focal = 1.2;
    small.ants[0].pos = [31.2, 80.0];
    vec![("on_focus", sc), ("off_focus", off), ("too_small", small)]
}

fn ppm(path: &str, w: usize, h: usize, px: &[[u8; 4]]) {
    let mut v = format!("P6\n{w} {h}\n255\n").into_bytes();
    for p in px {
        v.extend_from_slice(&p[..3]);
    }
    std::fs::write(path, v).unwrap();
}

/// The scene over an image: reflectors light grey, TX red crosses, probes cyan rings.
fn overlay(img: &mut [[u8; 4]], g: &HmGrid, sc: &SceneJ) {
    let mut put = |x: f64, y: f64, c: [u8; 4]| {
        if let Some((i, j)) = g.cell_of(V2::new(x, y)) {
            img[j * g.w + i] = c;
        }
    };
    let line = |a: V2, b: V2, c: [u8; 4], put: &mut dyn FnMut(f64, f64, [u8; 4])| {
        let n = ((b - a).len() / (0.5 * g.cell)).ceil().max(1.0) as usize;
        for k in 0..=n {
            let q = a + (b - a) * (k as f64 / n as f64);
            put(q.x, q.y, c);
        }
    };
    for c in &sc.chains {
        let pts = c.points(band().fc + 0.5 * band().fs, &mut Vec::new());
        for w in pts.windows(2) {
            line(w[0], w[1], [210, 210, 210, 255], &mut put);
        }
    }
    for a in &sc.ants {
        let p = V2::new(a.pos[0], a.pos[1]);
        let r = 4.0 * g.cell;
        if a.is_tx() {
            line(p - V2::new(r, 0.0), p + V2::new(r, 0.0), [255, 40, 40, 255], &mut put);
            line(p - V2::new(0.0, r), p + V2::new(0.0, r), [255, 40, 40, 255], &mut put);
        } else {
            for k in 0..24 {
                let t = std::f64::consts::TAU * k as f64 / 24.0;
                put(p.x + r * t.cos(), p.y + r * t.sin(), [40, 230, 255, 255]);
            }
        }
    }
}

/// PPM snapshots of the dish (on focus, off focus, too small): Power (dBm, −90 … −10, Classic) and
/// one Wave frame, CPU (256 cells) and GPU (640) when an adapter exists. `RF_SNAP_DIR` (default
/// /tmp/rf_p5b).
#[test]
#[ignore]
fn rf_po_dish_snapshots() {
    // (quick: the first variant; RF_BENCH: all)
    let cap = super::test_cap::Cap::new("rf_po_dish_snapshots", 90.0);
    let dir = std::env::var("RF_SNAP_DIR").unwrap_or_else(|_| "/tmp/rf_p5b".into());
    std::fs::create_dir_all(&dir).unwrap();
    let c = super::gpu::context(true).ok();
    for (tag, sc) in super::test_cap::pick(dish_variants(), &[0]) {
        let mut runs: Vec<(&str, usize, usize, Result<Arc<super::gpu::Ctx>, String>)> = vec![("cpu", 3, 256, Err("CPU".into()))];
        if let Some(c) = &c {
            runs.push(("gpu", if c.usable(super::gpu::Variant::Rt).is_ok() { 1 } else { 2 }, 640, Ok(c.clone())));
        }
        for (be, tracer, res, ctx) in runs {
            let (rays, refl) = if tracer == 3 { (12, 4) } else { (16, 6) };
            let j = job(&sc, tracer, rays, refl);
            let g = HmGrid::for_bounds(sc.bounds(), res);
            let t0 = std::time::Instant::now();
            let (f, w) = heat_field(ctx, &j, band().fc - band().fs / 2.0 + 1.25e6, &g);
            let ms = t0.elapsed().as_secs_f64() * 1e3;
            for (q, qn) in [(0usize, "power"), (3, "wave")] {
                let s = ImgSet { q, src: 0, db_lo: -90.0, db_hi: -10.0, grad: 0, wave_s: 3.0, auto: false };
                let im = make_image(&f, &w, &s, 1, world_size(&j));
                let mut px = im.rgba.clone();
                overlay(&mut px, &g, &sc);
                ppm(&format!("{dir}/dish_{tag}_{be}_{qn}.ppm"), im.w, im.h, &px);
            }
            eprintln!("{tag} / {be} ({:?}): {}×{} cells, {} quads, {} fragments, trace {:.0} ms, raster {:.0} ms (total {ms:.0} ms)", f.backend, g.w, g.h, f.raster.quads, f.raster.frags, f.ms_trace, f.ms_raster);
            assert!(f.raster.frags > 0, "{tag} / {be}: an empty field");
            cap.check(tag);
        }
    }
}

/// Update time of the dish example on the CPU path (the module's CPU defaults: 2^12 rays, 4
/// reflections; one tracer-pool thread): the channel (trace + C_p + H) and the heatmap (trace +
/// raster at 256 cells, no budget cut), each a fresh job.
#[test]
#[ignore]
fn rf_po_dish_update_time() {
    // (quick: the first variant; RF_BENCH: all and 64 facets)
    let cap = super::test_cap::Cap::new("rf_po_dish_update_time", 90.0);
    let mut v = dish_variants();
    let mut many = v[0].1.clone();
    many.chains[0].facets = 64;
    v.push(("64_facets", many));
    let v = super::test_cap::pick(v, &[0]);
    for (tag, sc) in v {
        let j = job(&sc, 3, 12, 4);
        let t0 = std::time::Instant::now();
        let cs = super::worker::pool().install(|| compute_once(&j));
        let ms_ch = t0.elapsed().as_secs_f64() * 1e3;
        let g = HmGrid::for_bounds(sc.bounds(), 256);
        let t1 = std::time::Instant::now();
        let (f, _) = super::worker::pool().install(|| heat_field(Err("CPU".into()), &j, band().fc - band().fs / 2.0 + 1.25e6, &g));
        let ms_hm = t1.elapsed().as_secs_f64() * 1e3;
        eprintln!(
            "{tag}: channel {ms_ch:.0} ms (trace {:.0} ms, C_p + H {:.0} ms, {} paths); heatmap {ms_hm:.0} ms (trace {:.0}, raster {:.0} ms, {} fragments, {}×{} cells); pool threads {}",
            cs.stats.ms_trace,
            cs.stats.ms_channel,
            cs.stats.paths,
            f.ms_trace,
            f.ms_raster,
            f.raster.frags,
            g.w,
            g.h,
            super::worker::pool().current_num_threads()
        );
        assert!(cs.stats.paths > 0 && f.raster.frags > 0, "{tag}: nothing traced");
        cap.check(tag);
    }
}






/// The dish's channel through the worker (CPU tracer, the band's coefficient grid refined for
/// PO paths) against the exact per-frequency evaluation of the same paths (every PO integral at
/// that frequency) across the inner band: the frequency dependence comes from the integrals, and
/// the grid's interpolation keeps it (inner 80 %: ≤ 0.005 dB; measured ≤ 0.0003 dB).
#[test]
fn rf_po_channel_follows_the_band() {
    let _cap = super::test_cap::Cap::new("rf_po_channel_follows_the_band", 120.0);
    let (_, mut sc) = examples().into_iter().find(|e| e.0 == "Parabolic dish").unwrap();
    sc.ants[0].kind = "isotropic".into();
    let j = job(&sc, 3, 12, 4);
    let cs = compute_once(&j);
    let b = cs.band;
    let mut w = Vec::new();
    let geo = Geometry::build(&sc.geometry_band(b.fc + 0.5 * b.fs, &mut w));
    let p = TraceParams { rays_log2: 12, max_refl: 4, ..j.tp.clone() };
    let tx = V2::new(sc.ants[0].pos[0], sc.ants[0].pos[1]);
    let rx = V2::new(sc.ants[1].pos[0], sc.ants[1].pos[1]);
    let out = trace(&geo, &[TxSpec { pos: tx, pat: &iso }], &[rx], &p);
    assert!(out.paths.iter().any(is_po));
    let pair = cs.pairs.iter().find(|q| q.out == 0).unwrap();
    let (mut lo, mut hi, mut worst) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
    for mhz in [3.0, 8.0, 13.0, 18.0, 23.0, 28.0, 33.0, 38.0] {
        let k = ((b.fc - b.fs / 2.0 + mhz * 1e6 - b.fc) * cs.n as f64 / b.fs).round() as i64;
        let f = b.fc + k as f64 * b.fs / cs.n as f64;
        let idx = if k < 0 { (cs.n as i64 + k) as usize } else { k as usize };
        let hc = C64::new(pair.h[idx].re as f64, pair.h[idx].im as f64) * cs.n as f64;
        let kcal = (C0 / f / (4.0 * j.cal_m)).sqrt();
        let he = h_of(&geo, &out, 0, 0, f, &|_| true) * kcal * 10f64.powf(sc.ants[0].dbm / 20.0);
        let he_po = h_of(&geo, &out, 0, 0, f, &|p| is_po(p)) * kcal * 10f64.powf(sc.ants[0].dbm / 20.0);
        let d = db(hc.norm_sqr()) - db(he.norm_sqr());
        lo = lo.min(db(he_po.norm_sqr()));
        hi = hi.max(db(he_po.norm_sqr()));
        worst = worst.max(d.abs());
        eprintln!("{:.3} MHz: channel {:.3} dBm, exact {:.3} dBm (Δ {d:+.4} dB); the dish's PO part {:.2} dBm", f * 1e-6, db(hc.norm_sqr()), db(he.norm_sqr()), db(he_po.norm_sqr()));
        // (the bins 3 and 38 MHz in, near the band's edges, also carry P3's time-limiting edge
        // error, DECISIONS 219: printed, not tested)
        if (8.0..=33.0).contains(&mhz) {
            assert!(d.abs() < 0.005, "{f}: Δ {d} dB");
        }
    }
    eprintln!("worst {worst:.4} dB; the PO part spans {:.2} dB across the band", hi - lo);
}
