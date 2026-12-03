//! 2D antennas (vertical / TMz only, owner decision I.6): parallel line currents perpendicular to
//! the map, coupled exactly through H0^(2) (a tiny 2D MoM), plus an aperture horn and custom tables.
//!
//! MoM (design B6): Z_mn = 73·H0^(2)(k d_mn) for m ≠ n; a resonant element's self term
//! Z_mm = 73 + jX_m(f), X_m = −Z_d·cot(πf/(2f_m)) (Schelkunoff's dipole reactance, Z_d =
//! 120(ln(ℓ/a) − 1), f_m the element's own resonance = its "length"); a long passive rod (corner
//! screens) Z_mm = 73·H0^(2)(k a). Since Re Z_mn = 73·J0(k d_mn) and ∫|F|²dφ = 2πΣ I_m I_n* J0(k d_mn),
//! the input power equals the radiated power (lossless MoM), so the complex pattern per unit
//! forward wave is exactly p(φ) = √(η·73)·F(φ), F(φ) = Σ I_m e^{jk(x_m cos φ + y_m sin φ)}:
//! |p|² = η·(1 − |Γ|²)·D(φ), D = 2π|F|²/∫|F|², phase included (mismatch phase, phase centre).
//! An isolated matched element gives p = 1 (0 dBi2D). Patterns are local: beam along +x.

use super::physics::{hankel2_0, wavenumber, C0};
use super::{wrap_2pi, C64, V2};
use std::f64::consts::{PI, TAU};

/// Pattern-LUT frequency refinement tolerance (fraction of the pattern's peak).
pub const LUT_TOL: f64 = 0.003;
/// Deepest bisection of a coarse interval (2^10: ~1.6 kHz steps in a 53 MHz band). The lossless
/// MoM has very sharp coupled resonances (an LPDA's at 73.44 MHz is ~30 kHz wide).
pub const LUT_DEPTH: u32 = 10;

/// Self resistance an isolated element is scaled to (a real half-wave dipole), Ω.
pub const R_ELEM: f64 = 73.0;

/// Self impedance model of one line element.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SelfZ {
    /// Resonant element (dipole / whip): resonance f_m, Z_d = 120(ln(ℓ/a) − 1).
    Resonant { f_m: f64, zd: f64 },
    /// Long passive rod of radius a (m): 73·(J0(0) − jY0(k a)) (an infinite wire's self term).
    Wire { radius: f64 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Element {
    /// local position, m (beam along +x)
    pub pos: V2,
    pub z: SelfZ,
    /// driven: complex forward-wave weight (normalised over all ports); None = passive (shorted)
    pub port: Option<C64>,
}

/// LPDA feeder: a two-wire line through the elements in feed order (element 0 at the feed point),
/// crossed between neighbours (alternating feed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feeder {
    /// characteristic impedance, Ω
    pub z: f64,
    /// velocity factor
    pub vf: f64,
    /// load across the far end (None: open)
    pub term: Option<C64>,
}

/// A 2D MoM antenna.
#[derive(Clone, Debug, PartialEq)]
pub struct Mom {
    pub el: Vec<Element>,
    pub feeder: Option<Feeder>,
    /// impedance the feed is referred to (system Z0 × balun ratio), Ω
    pub z_ref: f64,
}

/// MoM solution per unit forward wave (Σ|a_m|² = 1).
#[derive(Clone, Debug)]
pub struct Solution {
    pub k: f64,
    pub currents: Vec<C64>,
    /// input impedance of each driven port (feeder antennas: the feed point)
    pub zin: Vec<C64>,
    /// fraction of the available power delivered (1 − |Γ|², power-weighted over ports)
    pub accepted: f64,
}

/// Dense complex Gaussian elimination with partial pivoting: solves A·X = B (B: n × m columns).
pub fn solve_dense(mut a: Vec<Vec<C64>>, mut b: Vec<Vec<C64>>) -> Vec<Vec<C64>> {
    let n = a.len();
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].norm().partial_cmp(&a[j][c].norm()).unwrap()).unwrap();
        a.swap(c, p);
        b.swap(c, p);
        let piv = a[c][c];
        let piv = if piv.norm() < 1e-300 { C64::new(1e-300, 0.0) } else { piv };
        for r in c + 1..n {
            let f = a[r][c] / piv;
            if f.norm() == 0.0 {
                continue;
            }
            for k in c..n {
                let v = a[c][k];
                a[r][k] -= f * v;
            }
            for k in 0..b[r].len() {
                let v = b[c][k];
                b[r][k] -= f * v;
            }
        }
    }
    let m = b.first().map_or(0, |r| r.len());
    let mut x = vec![vec![C64::new(0.0, 0.0); m]; n];
    for c in (0..n).rev() {
        for k in 0..m {
            let mut s = b[c][k];
            for j in c + 1..n {
                s -= a[c][j] * x[j][k];
            }
            x[c][k] = s / a[c][c];
        }
    }
    x
}

impl Mom {
    /// Impedance matrix at frequency f.
    pub fn zmat(&self, f: f64) -> Vec<Vec<C64>> {
        let k = wavenumber(f);
        let n = self.el.len();
        let mut z = vec![vec![C64::new(0.0, 0.0); n]; n];
        for m in 0..n {
            for q in 0..n {
                z[m][q] = if m == q {
                    match self.el[m].z {
                        SelfZ::Resonant { f_m, zd } => {
                            let mut t = (PI * f / (2.0 * f_m)).tan();
                            if t.abs() < 1e-12 {
                                t = 1e-12f64.copysign(t);
                            }
                            C64::new(R_ELEM, -zd / t)
                        }
                        // Re = 73·J0(0) exactly (input power = radiated power), Im from Y0(ka)
                        SelfZ::Wire { radius } => C64::new(R_ELEM, R_ELEM * hankel2_0(k * radius).im),
                    }
                } else {
                    R_ELEM * hankel2_0(k * (self.el[m].pos - self.el[q].pos).len())
                };
            }
        }
        z
    }

    /// Currents per unit forward wave at f.
    pub fn solve(&self, f: f64) -> Solution {
        let k = wavenumber(f);
        let n = self.el.len();
        let z = self.zmat(f);
        let zr = self.z_ref;
        if let Some(fd) = self.feeder {
            // nodal analysis: (Y_A + Y_F + 1/Z_ref at node 0)·V = I_s e_0, I = Y_A·V
            let eye: Vec<Vec<C64>> = (0..n).map(|i| (0..n).map(|j| C64::new((i == j) as u8 as f64, 0.0)).collect()).collect();
            let ya = solve_dense(z, eye);
            let mut y = ya.clone();
            let kf = k / fd.vf;
            for i in 0..n.saturating_sub(1) {
                let dl = (self.el[i].pos - self.el[i + 1].pos).len();
                let y0 = 1.0 / fd.z;
                let y11 = C64::new(0.0, -y0 / (kf * dl).tan());
                let y12 = -C64::new(0.0, y0 / (kf * dl).sin()); // crossed line: sign flip
                y[i][i] += y11;
                y[i + 1][i + 1] += y11;
                y[i][i + 1] += y12;
                y[i + 1][i] += y12;
            }
            if let Some(zt) = fd.term {
                y[n - 1][n - 1] += C64::new(1.0, 0.0) / zt;
            }
            y[0][0] += C64::new(1.0 / zr, 0.0);
            let is = 2.0 / zr.sqrt(); // Norton current of a unit forward wave
            let rhs: Vec<Vec<C64>> = (0..n).map(|i| vec![C64::new(if i == 0 { is } else { 0.0 }, 0.0)]).collect();
            let v: Vec<C64> = solve_dense(y, rhs).into_iter().map(|r| r[0]).collect();
            let currents: Vec<C64> = (0..n).map(|i| (0..n).map(|j| ya[i][j] * v[j]).sum()).collect();
            let zin = v[0] / (C64::new(is, 0.0) - v[0] / zr);
            let g = ((zin - zr) / (zin + zr)).norm_sqr();
            return Solution { k, currents, zin: vec![zin], accepted: 1.0 - g };
        }
        // independent ports: Thevenin 2√Z_ref·a_m behind Z_ref
        let w: Vec<C64> = self.el.iter().map(|e| e.port.unwrap_or_default()).collect();
        let norm = w.iter().map(|x| x.norm_sqr()).sum::<f64>().sqrt().max(1e-300);
        let a: Vec<C64> = w.iter().map(|x| x / norm).collect();
        let mut zz = z;
        for m in 0..n {
            if self.el[m].port.is_some() {
                zz[m][m] += zr;
            }
        }
        let rhs: Vec<Vec<C64>> = a.iter().map(|x| vec![2.0 * zr.sqrt() * x]).collect();
        let currents: Vec<C64> = solve_dense(zz, rhs).into_iter().map(|r| r[0]).collect();
        let mut zin = Vec::new();
        let mut refl = 0.0;
        for m in 0..n {
            if self.el[m].port.is_some() {
                let vt = 2.0 * zr.sqrt() * a[m] - zr * currents[m];
                let zi = if currents[m].norm() > 1e-300 { vt / currents[m] } else { C64::new(1e12, 0.0) };
                // reflected wave b = (V − Z_ref I)/(2√Z_ref)
                let b = (vt - zr * currents[m]) / (2.0 * zr.sqrt());
                refl += b.norm_sqr();
                zin.push(zi);
            }
        }
        Solution { k, currents, zin, accepted: 1.0 - refl }
    }

    /// Array factor F(φ) of a solution (local angle).
    pub fn far(&self, s: &Solution, phi: f64) -> C64 {
        let u = V2::from_angle(phi);
        self.el.iter().zip(&s.currents).map(|(e, i)| i * C64::from_polar(1.0, s.k * e.pos.dot(u))).sum()
    }

    /// ∫|F|²dφ = 2π·Σ I_m I_n* J0(k d_mn) (exact, from Re Z).
    pub fn power_integral(&self, s: &Solution) -> f64 {
        let n = self.el.len();
        let mut acc = 0.0;
        for m in 0..n {
            for q in 0..n {
                let d = (self.el[m].pos - self.el[q].pos).len();
                let j0 = if d == 0.0 { 1.0 } else { hankel2_0(s.k * d).re };
                acc += (s.currents[m] * s.currents[q].conj()).re * j0;
            }
        }
        TAU * acc
    }
}

/// Custom pattern table (design B6 #10): per frequency, (angle, complex amplitude) samples.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct CustomPattern {
    /// (frequency Hz, samples sorted by local angle rad in [0, 2π))
    pub rows: Vec<(f64, Vec<(f64, C64)>)>,
}

impl CustomPattern {
    /// CSV lines `f_MHz, angle_deg, gain_dBi2D[, phase_deg]`, or `angle_deg, gain_dB[, phase_deg]`
    /// for one table at every frequency. `#` starts a comment. Header lines are skipped.
    pub fn parse(text: &str) -> Result<CustomPattern, String> {
        let mut rows: Vec<(f64, Vec<(f64, C64)>)> = Vec::new();
        for (ln, line) in text.lines().enumerate() {
            let line = line.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let v: Vec<f64> = match line.split([',', ';', '\t']).map(|s| s.trim().parse::<f64>()).collect() {
                Ok(v) => v,
                Err(_) if ln == 0 => continue,
                Err(e) => return Err(format!("line {}: {e}", ln + 1)),
            };
            let (f, ang, db, ph) = match v.len() {
                2 => (0.0, v[0], v[1], 0.0),
                3 => (0.0, v[0], v[1], v[2]),
                4 => (v[0] * 1e6, v[1], v[2], v[3]),
                n => return Err(format!("line {}: {n} columns", ln + 1)),
            };
            let a = C64::from_polar(10f64.powf(db / 20.0), ph.to_radians());
            let ang = wrap_2pi(ang.to_radians());
            match rows.iter_mut().find(|r| r.0 == f) {
                Some(r) => r.1.push((ang, a)),
                None => rows.push((f, vec![(ang, a)])),
            }
        }
        if rows.is_empty() {
            return Err("empty pattern".into());
        }
        rows.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        for r in &mut rows {
            r.1.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        }
        Ok(CustomPattern { rows })
    }

    fn at_row(r: &[(f64, C64)], phi: f64) -> C64 {
        let phi = wrap_2pi(phi);
        let n = r.len();
        if n == 1 {
            return r[0].1;
        }
        let i = r.partition_point(|s| s.0 <= phi);
        let (a, b) = if i == 0 || i == n { (r[n - 1], r[0]) } else { (r[i - 1], r[i]) };
        let span = wrap_2pi(b.0 - a.0);
        let w = if span > 0.0 { wrap_2pi(phi - a.0) / span } else { 0.0 };
        a.1 * (1.0 - w) + b.1 * w
    }

    pub fn eval(&self, f: f64, phi: f64) -> C64 {
        let r = &self.rows;
        if r.len() == 1 || f <= r[0].0 {
            return Self::at_row(&r[0].1, phi);
        }
        if f >= r[r.len() - 1].0 {
            return Self::at_row(&r[r.len() - 1].1, phi);
        }
        let i = r.partition_point(|x| x.0 <= f);
        let (a, b) = (&r[i - 1], &r[i]);
        let w = (f - a.0) / (b.0 - a.0);
        Self::at_row(&a.1, phi) * (1.0 - w) + Self::at_row(&b.1, phi) * w
    }
}

/// Antenna types (design B6; TMz only — #8 / #9, the horizontal TEz types, are not built).
#[derive(Clone, Debug, PartialEq)]
pub enum AntennaType {
    /// #1 Field probe: ideal, D = 1, matched.
    Isotropic,
    /// #2 Vertical dipole / whip: one resonant element (omni), resonance f0.
    Dipole { f0: f64 },
    /// #3 Yagi-Uda: reflector, driven element, n − 2 directors; uniform spacing (λ0);
    /// resonances f_refl·f0, f0, f_dir·f0. Measured design (§B6): 4 el, 0.2 λ, 0.95 / 1.05.
    Yagi { f0: f64, n: usize, spacing: f64, f_refl: f64, f_dir: f64 },
    /// #4 Log-periodic dipole array: resonances from 1.25·f_hi down by τ to ≤ f_lo/1.25,
    /// spacing σ·λ_m behind each element, crossed feeder of z_feed Ω, open at the back.
    Lpda { f_lo: f64, f_hi: f64, tau: f64, sigma: f64, z_feed: f64 },
    /// #5 Corner / panel reflector: driven dipole at s (λ0) on the bisector before two screens of
    /// passive rods (spacing gap λ0, side length side λ0, rod radius 0.005 λ0) at angle_deg
    /// (180 = flat panel).
    Corner { f0: f64, angle_deg: f64, s: f64, side: f64, gap: f64 },
    /// #6 Phased array: n dipoles along local y, spacing (λ0), progressive phase for a beam at
    /// steer_deg (phase shifters set at f0: the beam squints with frequency), optional per-element
    /// (amplitude, phase°) weights; one feed split equally in power.
    Array { f0: f64, n: usize, spacing: f64, steer_deg: f64, weights: Vec<(f64, f64)> },
    /// #7 H-plane sectoral horn (TMz: E across the flare plates): cos-tapered aperture `aperture`
    /// (m) with quadratic phase from the flare length (m), fed by a guide of `throat` (m) width
    /// (cut-off c/(2·throat); below it the mode is evanescent over half a cut-off wavelength).
    Horn { aperture: f64, flare: f64, throat: f64 },
    /// #10 Custom table.
    Custom(CustomPattern),
}

/// An antenna: type, feed system and efficiency.
#[derive(Clone, Debug, PartialEq)]
pub struct Antenna {
    pub kind: AntennaType,
    /// system impedance, Ω (TV: 75; the design's 50 / 75 choice)
    pub z0: f64,
    /// impedance ratio of the balun / matching transformer at the feed (1 = none; LPDA 2: 150 → 75)
    pub balun: f64,
    /// radiation efficiency η (0–1)
    pub eff: f64,
    /// element slenderness ℓ/a (Z_d = 120(ln(ℓ/a) − 1))
    pub ld: f64,
}

impl Antenna {
    pub fn new(kind: AntennaType) -> Antenna {
        let balun = if matches!(kind, AntennaType::Lpda { .. }) { 2.0 } else { 1.0 };
        Antenna { kind, z0: 75.0, balun, eff: 1.0, ld: 200.0 }
    }
    pub fn isotropic() -> Antenna {
        Antenna::new(AntennaType::Isotropic)
    }
    pub fn dipole(f0: f64) -> Antenna {
        Antenna { z0: 73.0, ..Antenna::new(AntennaType::Dipole { f0 }) }
    }
    /// Yagi with the design's measured defaults (4 elements, 0.2 λ0, 0.95 / 1.05).
    pub fn yagi(f0: f64, n: usize) -> Antenna {
        Antenna::new(AntennaType::Yagi { f0, n, spacing: 0.2, f_refl: 0.95, f_dir: 1.05 })
    }
    /// LPDA defaults τ 0.93, σ 0.12, 150 Ω feeder (flattest found over 54–108 MHz in the 2D MoM:
    /// 5.2–7.8 dBi2D, F/B ≥ 18 dB, |Γ| ≤ 0.43 against 150 Ω).
    pub fn lpda(f_lo: f64, f_hi: f64) -> Antenna {
        Antenna::new(AntennaType::Lpda { f_lo, f_hi, tau: 0.93, sigma: 0.12, z_feed: 150.0 })
    }

    fn zd(&self) -> f64 {
        120.0 * (self.ld.max(3.0).ln() - 1.0)
    }

    /// The MoM model, for the line-current types.
    pub fn mom(&self) -> Option<Mom> {
        let zd = self.zd();
        let z_ref = self.z0 * self.balun;
        let res = |f_m: f64| SelfZ::Resonant { f_m, zd };
        let one = Some(C64::new(1.0, 0.0));
        let (el, feeder) = match &self.kind {
            AntennaType::Dipole { f0 } => (vec![Element { pos: V2::default(), z: res(*f0), port: one }], None),
            AntennaType::Yagi { f0, n, spacing, f_refl, f_dir } => {
                let l0 = C0 / f0;
                let n = (*n).max(2);
                let el = (0..n)
                    .map(|i| {
                        let x = (i as f64 - 1.0) * spacing * l0;
                        let fm = match i {
                            0 => f_refl * f0,
                            1 => *f0,
                            _ => f_dir * f0,
                        };
                        Element { pos: V2::new(x, 0.0), z: res(fm), port: if i == 1 { one } else { None } }
                    })
                    .collect();
                (el, None)
            }
            AntennaType::Lpda { f_lo, f_hi, tau, sigma, z_feed } => {
                let (f1, fnn) = (1.25 * f_hi, f_lo / 1.25);
                let tau = tau.clamp(0.5, 0.99);
                let n = (1.0 + (f1 / fnn).ln() / (1.0 / tau).ln()).ceil().max(2.0) as usize;
                let mut x = 0.0;
                let mut el = Vec::with_capacity(n);
                for i in 0..n {
                    let fm = f1 * tau.powi(i as i32);
                    el.push(Element { pos: V2::new(x, 0.0), z: res(fm), port: None });
                    x -= sigma * C0 / fm;
                }
                (el, Some(Feeder { z: *z_feed, vf: 1.0, term: None }))
            }
            AntennaType::Corner { f0, angle_deg, s, side, gap } => {
                let l0 = C0 / f0;
                let half = (angle_deg.clamp(30.0, 180.0) * 0.5).to_radians();
                let mut el = vec![Element { pos: V2::new(s * l0, 0.0), z: res(*f0), port: one }];
                let wire = SelfZ::Wire { radius: 0.005 * l0 };
                let nw = ((side / gap).round() as usize).max(1);
                el.push(Element { pos: V2::default(), z: wire, port: None });
                for sgn in [-1.0, 1.0] {
                    // screens from the vertex at ±half of +x: the corner opens toward the beam
                    let dir = V2::new(half.cos(), sgn * half.sin());
                    for i in 1..=nw {
                        el.push(Element { pos: dir * (i as f64 * gap * l0), z: wire, port: None });
                    }
                }
                (el, None)
            }
            AntennaType::Array { f0, n, spacing, steer_deg, weights } => {
                let l0 = C0 / f0;
                let k0 = TAU / l0;
                let n = (*n).max(1);
                let el = (0..n)
                    .map(|i| {
                        let y = (i as f64 - 0.5 * (n as f64 - 1.0)) * spacing * l0;
                        let (a, ph) = weights.get(i).copied().unwrap_or((1.0, 0.0));
                        let w = C64::from_polar(a, ph.to_radians() - k0 * y * steer_deg.to_radians().sin());
                        Element { pos: V2::new(0.0, y), z: res(*f0), port: Some(w) }
                    })
                    .collect();
                (el, None)
            }
            _ => return None,
        };
        Some(Mom { el, feeder, z_ref })
    }

    /// Local complex pattern p(φ) at f per unit forward wave: |p|² = η(1 − |Γ|²)D(φ).
    /// For repeated use build a `PatternLut`.
    pub fn pattern(&self, f: f64, phi: f64) -> C64 {
        self.patterns(f, &[phi])[0]
    }

    /// Pattern at several local angles (one MoM solve).
    pub fn patterns(&self, f: f64, phis: &[f64]) -> Vec<C64> {
        let eta = self.eff.clamp(0.0, 1.0);
        match &self.kind {
            AntennaType::Isotropic => vec![C64::new(eta.sqrt(), 0.0); phis.len()],
            AntennaType::Custom(t) => phis.iter().map(|&p| t.eval(f, p) * eta.sqrt()).collect(),
            AntennaType::Horn { aperture, flare, throat } => horn_pattern(f, *aperture, *flare, *throat, phis).into_iter().map(|p| p * eta.sqrt()).collect(),
            _ => {
                let m = self.mom().unwrap();
                let s = m.solve(f);
                let g = (eta * R_ELEM).sqrt();
                phis.iter().map(|&p| m.far(&s, p) * g).collect()
            }
        }
    }

    /// Input impedance at the feed (MoM types; first port), Ω.
    pub fn zin(&self, f: f64) -> Option<C64> {
        self.mom().map(|m| m.solve(f).zin[0])
    }

    /// The frequency grid a LUT needs: `freqs` (the band's coarse points) bisected wherever the
    /// pattern is not linear between neighbours to `LUT_TOL` of its peak (high-Q antennas: a
    /// 6-element Yagi changes completely within 2 MHz of its backfire), at most `LUT_DEPTH` deep.
    pub fn lut_grid(&self, freqs: &[f64]) -> Vec<f64> {
        let probe: Vec<f64> = (0..72).map(|i| TAU * i as f64 / 72.0).collect();
        let pat = |f: f64| self.patterns(f, &probe);
        let peak = |v: &[C64]| v.iter().map(|x| x.norm()).fold(0.1, f64::max);
        let mut out: Vec<f64> = Vec::new();
        fn rec(f0: f64, p0: &[C64], f1: f64, p1: &[C64], depth: u32, pat: &dyn Fn(f64) -> Vec<C64>, peak: &dyn Fn(&[C64]) -> f64, out: &mut Vec<f64>) {
            let fm = 0.5 * (f0 + f1);
            let pm = pat(fm);
            let pk = peak(p0).max(peak(p1)).max(peak(&pm));
            let err = pm.iter().zip(p0.iter().zip(p1)).map(|(m, (a, b))| (m - (a + b) * 0.5).norm()).fold(0.0, f64::max);
            if err > LUT_TOL * pk && depth < LUT_DEPTH {
                rec(f0, p0, fm, &pm, depth + 1, pat, peak, out);
                out.push(fm);
                rec(fm, &pm, f1, p1, depth + 1, pat, peak, out);
            }
        }
        let ps: Vec<Vec<C64>> = freqs.iter().map(|&f| pat(f)).collect();
        for i in 0..freqs.len() {
            out.push(freqs[i]);
            if i + 1 < freqs.len() {
                rec(freqs[i], &ps[i], freqs[i + 1], &ps[i + 1], 0, &pat, &peak, &mut out);
            }
        }
        out
    }

    /// Complex pattern LUT on `lut_grid(freqs)` (`freqs`: the band's coarse frequencies).
    pub fn lut(&self, freqs: &[f64]) -> PatternLut {
        let freqs = &self.lut_grid(freqs)[..];
        // enough angles that the phase of the largest element offset moves < 0.05 rad per step
        let f_max = freqs.iter().copied().fold(0.0, f64::max);
        let r_max = self.mom().map_or(0.0, |m| m.el.iter().map(|e| e.pos.len()).fold(0.0, f64::max));
        let r_max = match &self.kind {
            AntennaType::Horn { aperture, .. } => 0.5 * aperture,
            _ => r_max,
        };
        let need = (TAU * wavenumber(f_max) * r_max / 0.05).ceil() as usize;
        let n_ang = need.clamp(720, 8192);
        let phis: Vec<f64> = (0..n_ang).map(|i| TAU * i as f64 / n_ang as f64).collect();
        let mut data = Vec::with_capacity(freqs.len() * n_ang);
        let mut zin = Vec::with_capacity(freqs.len());
        for &f in freqs {
            data.extend(self.patterns(f, &phis));
            zin.push(self.zin(f));
        }
        PatternLut { freqs: freqs.to_vec(), n_ang, data, zin }
    }
}

/// H-plane sectoral horn: aperture field cos(πy/A)·e^{−jky²/(2R)}, far field with the Huygens
/// obliquity (1 + cos φ)/2, normalised to 2π|F|²/∫|F|².
fn horn_pattern(f: f64, a: f64, r: f64, throat: f64, phis: &[f64]) -> Vec<C64> {
    let k = wavenumber(f);
    let ns = 257;
    let field = |phi: f64| -> C64 {
        let mut s = C64::new(0.0, 0.0);
        for i in 0..ns {
            let y = a * (i as f64 / (ns - 1) as f64 - 0.5);
            let w = if i == 0 || i == ns - 1 { 0.5 } else { 1.0 };
            s += C64::from_polar(w * (PI * y / a).cos(), -k * y * y / (2.0 * r.max(1e-6)) + k * y * phi.sin());
        }
        s * (0.5 * (1.0 + phi.cos()))
    };
    let nn = 720;
    let integ: f64 = (0..nn).map(|i| field(TAU * i as f64 / nn as f64).norm_sqr()).sum::<f64>() * TAU / nn as f64;
    let fc = C0 / (2.0 * throat.max(1e-6));
    let cut = if f < fc {
        let alpha = k * ((fc / f).powi(2) - 1.0).sqrt();
        (-alpha * 0.5 * C0 / fc).exp()
    } else {
        1.0
    };
    phis.iter().map(|&p| field(p) * ((TAU / integ.max(1e-300)).sqrt() * cut)).collect()
}

/// Complex pattern table [freq × angle] (design B6: 33 × 720), linear in both.
#[derive(Clone, Debug)]
pub struct PatternLut {
    pub freqs: Vec<f64>,
    pub n_ang: usize,
    pub data: Vec<C64>,
    /// input impedance per frequency (MoM types)
    pub zin: Vec<Option<C64>>,
}

impl PatternLut {
    /// p at frequency f and LOCAL angle φ (world angle − azimuth).
    pub fn eval(&self, f: f64, phi: f64) -> C64 {
        let x = wrap_2pi(phi) / TAU * self.n_ang as f64;
        let i0 = (x.floor() as usize) % self.n_ang;
        let i1 = (i0 + 1) % self.n_ang;
        let wa = x - x.floor();
        let row = |fi: usize| -> C64 {
            let b = fi * self.n_ang;
            self.data[b + i0] * (1.0 - wa) + self.data[b + i1] * wa
        };
        let nf = self.freqs.len();
        if nf == 1 || f <= self.freqs[0] {
            return row(0);
        }
        if f >= self.freqs[nf - 1] {
            return row(nf - 1);
        }
        let j = self.freqs.partition_point(|&g| g <= f).clamp(1, nf - 1);
        let w = (f - self.freqs[j - 1]) / (self.freqs[j] - self.freqs[j - 1]);
        row(j - 1) * (1.0 - w) + row(j) * w
    }
}
