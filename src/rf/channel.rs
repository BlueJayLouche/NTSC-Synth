//! Channel per (TX, probe): per-path coefficients C_p(f) at 33 coarse frequencies (everything
//! but the delay), H(f) on the band's convolution grid with the exact delay phase per bin, and
//! time limiting to a short FIR (design §C6.1–3).
//!
//! Band convention (as the SDR's `fband`): complex baseband at fs_b around fc = start + fs_b/2;
//! bin j of an N-point grid sits at RF f_j = fc + (j − N/2)·fs_b/N. Coefficients are evaluated
//! at the physical f_j, not at baseband.

use super::physics::{free_space_far_nodelay, free_space_nodelay, wavenumber, LossyWedge, Pol, C0};
use super::scene::Geometry;
use super::antenna::PatternLut;
use super::trace_cpu::{Ev, Path};
use super::C64;
use rayon::prelude::*;
use rustfft::FftPlanner;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// Coarse frequencies per band (coefficients are smooth on MHz scales; design B8.6).
pub const N_COARSE: usize = 33;

/// A complex-baseband band.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    /// centre, Hz
    pub fc: f64,
    /// band sample rate, Hz
    pub fs: f64,
}

impl Band {
    /// The SDR's band: `start` (Hz) and rate fs = R·fs_video.
    pub fn from_start(start: f64, fs: f64) -> Band {
        Band { fc: start + 0.5 * fs, fs }
    }
    /// RF frequency of bin j (natural order) of an n-point grid.
    #[inline]
    pub fn bin_freq(&self, j: usize, n: usize) -> f64 {
        self.fc + (j as f64 - (n / 2) as f64) * self.fs / n as f64
    }
    /// The coarse frequencies: N_COARSE points from fc − fs/2 to fc + fs/2.
    pub fn coarse(&self) -> Vec<f64> {
        (0..N_COARSE).map(|i| self.fc - 0.5 * self.fs + self.fs * i as f64 / (N_COARSE - 1) as f64).collect()
    }
    /// The coefficient grid of a (TX, probe) pair: the coarse points plus every frequency the
    /// antennas' LUTs were refined at inside the band (high-Q antennas need it).
    pub fn grid(&self, luts: &[&PatternLut]) -> Vec<f64> {
        let (lo, hi) = (self.fc - 0.5 * self.fs, self.fc + 0.5 * self.fs);
        let mut g = self.coarse();
        for l in luts {
            g.extend(l.freqs.iter().copied().filter(|&f| f > lo && f < hi));
        }
        g.sort_by(|a, b| a.partial_cmp(b).unwrap());
        g.dedup_by(|a, b| (*a - *b).abs() < 1.0);
        g
    }
    /// (P5b) `grid` refined for physical-optics paths: a facet's delay-free coefficient turns by
    /// up to k·ΔΦ across it (ΔΦ ≤ 2·the facet length `l_max`), so between grid points Δk·2·l_max
    /// stays ≤ 0.1 rad (linear interpolation of the coefficient then errs < 0.13 %).
    pub fn grid_po(&self, luts: &[&PatternLut], l_max: f64) -> Vec<f64> {
        let mut g = self.grid(luts);
        let dk = super::physics::wavenumber(self.fs) - super::physics::wavenumber(0.0);
        let n = ((dk * 2.0 * l_max / 0.1).ceil() as usize).clamp(0, 4096);
        if n + 1 > N_COARSE {
            let (lo, hi) = (self.fc - 0.5 * self.fs, self.fc + 0.5 * self.fs);
            g.extend((0..=n).map(|i| lo + (hi - lo) * i as f64 / n as f64));
            g.sort_by(|a, b| a.partial_cmp(b).unwrap());
            g.dedup_by(|a, b| (*a - *b).abs() < 1.0);
        }
        g
    }
}

/// Antenna pattern: (world angle, frequency) → complex amplitude √G·e^{jψ}.
pub type PatternFn<'a> = &'a (dyn Fn(f64, f64) -> C64 + Sync);

/// The isotropic, matched antenna (field probe).
pub fn isotropic(_phi: f64, _f: f64) -> C64 {
    C64::new(1.0, 0.0)
}

/// C_p(f): every factor of the path except the delay e^{−j2πfτ}:
/// P_t(φ_d)·P_r(φ_a)·½H0(k s0)e^{jks0}·Π D_i/√s_out,i·Π R·Π T·lossy (design B5).
/// (P5b) A path with a facet's PO event: P_t·P_r·Π R·Π T·lossy·(the facet's PO integral from the
/// TX's virtual source to the RX's virtual position at f, delay of the centre path removed) — the
/// integral carries both legs' spreading, so no ½H0 factor; its frequency dependence (the
/// facet's own pattern sharpening with f) comes from evaluating it at every grid frequency.
pub fn path_coef(geo: &Geometry, p: &Path, f: f64, tx: PatternFn, rx: PatternFn, h: LossyWedge) -> C64 {
    path_coef_with(geo, p, f, tx, rx, h, |prim, cos| geo.prims[prim as usize].surf.refl(Pol::V, f, cos), |prim, cos| geo.prims[prim as usize].surf.trans(Pol::V, f, cos))
}

/// (P9) `path_coef` with the reflection and transmission coefficients of its events from the
/// caller (`refl(prim, |cos θ|)`, `trans(prim, |cos θ|)` at f): `coefs` hands in each event's
/// value from a table of the pair's distinct events. The factors and their order are
/// `path_coef`'s, so the coefficient is the same to the bit.
#[allow(clippy::too_many_arguments)]
#[inline]
fn path_coef_with(geo: &Geometry, p: &Path, f: f64, tx: PatternFn, rx: PatternFn, h: LossyWedge, refl: impl Fn(u32, f64) -> C64, trans: impl Fn(u32, f64) -> C64) -> C64 {
    let k = wavenumber(f);
    let po = p.ev.iter().any(|e| matches!(e, Ev::P { .. }));
    // diffracted paths: leading-order incident wave (UTD's own form; keeps H reciprocal)
    let fs = if po {
        C64::new(1.0, 0.0)
    } else if p.n_diff > 0 {
        free_space_far_nodelay(k, p.s0)
    } else {
        free_space_nodelay(k, p.s0)
    };
    let mut c = tx(p.phi_d, f) * rx(p.phi_a, f) * fs * 10f64.powf(-p.lossy_db / 20.0);
    let mut skip = false;
    for (ei, e) in p.ev.iter().enumerate() {
        if skip {
            skip = false;
            continue;
        }
        match *e {
            Ev::R { prim, cos } => c *= refl(prim, cos),
            // (P7) a grazing corner-to-corner pair: one coefficient for both
            Ev::D { slope, .. } if slope == 1 || slope == -1 => {
                c *= super::trace_cpu::graze_pair(geo, e, &p.ev[ei + 1], f, h);
                skip = true;
            }
            Ev::D { vert, phi, phi_p, s_in, s_out, side, .. } => {
                let l = s_in * s_out / (s_in + s_out);
                c *= geo.verts[vert as usize].wedge.d_side(Pol::V, f, phi, phi_p, l, h, side) / s_out.max(1e-9).sqrt();
            }
            Ev::P { prim, xin, xout } => c *= super::po::facet(&super::trace_cpu::po_facet(geo, prim), k, f, xin, xout),
        }
    }
    for &(prim, cos) in &p.trans {
        c *= trans(prim, cos);
    }
    c
}

/// A path's delay and coarse coefficients.
#[derive(Clone, Debug)]
pub struct PathCoef {
    /// delay, s (unfolded length / c)
    pub tau: f64,
    /// C_p on the pair's coefficient grid (`Band::grid`)
    pub c: Vec<C64>,
}

/// C_p on a coefficient grid (ascending frequencies) for a set of paths (parallel over paths).
///
/// (P9) The paths of a pair share most of their reflection and transmission events — every
/// diffracted path through a vertex repeats its incident chain's walls (same primitive, same
/// angle) for each of the vertex's out chains, and the other way round (the office floor: ~10×
/// fewer distinct events than events). Each distinct (primitive, |cos θ|) is evaluated once per
/// grid frequency (the slab formulas: complex roots, exponentials, the material's power laws)
/// and the paths multiply the table's values in `path_coef`'s order: the same C_p to the bit.
pub fn coefs(geo: &Geometry, paths: &[&Path], grid: &[f64], tx: PatternFn, rx: PatternFn, h: LossyWedge) -> Vec<PathCoef> {
    let ng = grid.len();
    // distinct events in first-seen order (index into the tables)
    let mut ri: HashMap<(u32, u64), usize> = HashMap::new();
    let mut ti: HashMap<(u32, u64), usize> = HashMap::new();
    let (mut rk, mut tk): (Vec<(u32, f64)>, Vec<(u32, f64)>) = (Vec::new(), Vec::new());
    for p in paths {
        for e in &p.ev {
            if let Ev::R { prim, cos } = *e {
                ri.entry((prim, cos.to_bits())).or_insert_with(|| {
                    rk.push((prim, cos));
                    rk.len() - 1
                });
            }
        }
        for &(prim, cos) in &p.trans {
            ti.entry((prim, cos.to_bits())).or_insert_with(|| {
                tk.push((prim, cos));
                tk.len() - 1
            });
        }
    }
    // [event][grid point], evaluated in parallel
    let rt: Vec<C64> = rk.par_iter().flat_map_iter(|&(prim, cos)| grid.iter().map(move |&f| geo.prims[prim as usize].surf.refl(Pol::V, f, cos))).collect();
    let tt: Vec<C64> = tk.par_iter().flat_map_iter(|&(prim, cos)| grid.iter().map(move |&f| geo.prims[prim as usize].surf.trans(Pol::V, f, cos))).collect();
    paths
        .par_iter()
        .map(|p| {
            // (the path's events → table rows, looked up once per path; found again by
            // (primitive, |cos θ|) in the path's own short lists)
            let rows_r: Vec<(u32, u64, usize)> = p.ev.iter().filter_map(|e| if let Ev::R { prim, cos } = *e { Some((prim, cos.to_bits(), ri[&(prim, cos.to_bits())])) } else { None }).collect();
            let rows_t: Vec<(u32, u64, usize)> = p.trans.iter().map(|&(prim, cos)| (prim, cos.to_bits(), ti[&(prim, cos.to_bits())])).collect();
            let row = |rows: &[(u32, u64, usize)], prim: u32, cos: f64| rows.iter().find(|r| r.0 == prim && r.1 == cos.to_bits()).map(|r| r.2).unwrap();
            let c = (0..ng).map(|gi| path_coef_with(geo, p, grid[gi], tx, rx, h, |prim, cos| rt[row(&rows_r, prim, cos) * ng + gi], |prim, cos| tt[row(&rows_t, prim, cos) * ng + gi])).collect();
            PathCoef { tau: p.len / C0, c }
        })
        .collect()
}

/// Exact channel at one frequency (all factors evaluated there, delay included).
pub fn h_at(geo: &Geometry, paths: &[&Path], f: f64, tx: PatternFn, rx: PatternFn, h: LossyWedge) -> C64 {
    paths.iter().map(|p| path_coef(geo, p, f, tx, rx, h) * C64::from_polar(1.0, -TAU * f * p.len / C0)).sum()
}

/// H(f_j) = Σ_p interp(C_p)(f_j)·e^{−j2πf_jτ_p} on an n-point grid, natural order (f ascending).
/// The delay phasor runs by recurrence, re-seeded exactly every 64 bins.
pub fn synth_h(band: &Band, grid: &[f64], pcs: &[PathCoef], n: usize) -> Vec<C64> {
    let df = band.fs / n as f64;
    let ng = grid.len();
    // per bin: interpolation interval and weight on the grid
    let iw: Vec<(usize, f64)> = (0..n)
        .map(|j| {
            let f = band.bin_freq(j, n);
            let i = grid.partition_point(|&g| g <= f).clamp(1, ng - 1) - 1;
            let w = ((f - grid[i]) / (grid[i + 1] - grid[i])).clamp(0.0, 1.0);
            (i, w)
        })
        .collect();
    let chunk = 1024usize;
    let mut out = vec![C64::new(0.0, 0.0); n];
    // (P9) the paths four at a time: their delay phasors run side by side (independent
    // recurrences, so they overlap in the pipeline instead of waiting on one), and each bin still
    // adds the paths' terms in path order — the same sums as one path after the other
    const G: usize = 4;
    out.par_chunks_mut(chunk).enumerate().for_each(|(ci, buf)| {
        let j0 = ci * chunk;
        for grp in pcs.chunks(G) {
            let g = grp.len();
            let mut z = [C64::new(0.0, 0.0); G];
            let mut dz = [C64::new(0.0, 0.0); G];
            for (q, pc) in grp.iter().enumerate() {
                dz[q] = C64::from_polar(1.0, -TAU * df * pc.tau);
            }
            for (jj, o) in buf.iter_mut().enumerate() {
                let j = j0 + jj;
                if jj % 64 == 0 {
                    // exact re-seed: e^{−j2πfτ} with the phase reduced mod 2π in f64
                    let f = band.bin_freq(j, n);
                    for q in 0..g {
                        z[q] = C64::from_polar(1.0, -TAU * (f * grp[q].tau).fract());
                    }
                }
                let (i, w) = iw[j];
                let mut t = [C64::new(0.0, 0.0); G];
                for q in 0..g {
                    let pc = &grp[q];
                    t[q] = (pc.c[i] * (1.0 - w) + pc.c[i + 1] * w) * z[q];
                    z[q] *= dz[q];
                }
                for tq in &t[..g] {
                    *o += *tq;
                }
            }
        }
    });
    out
}

/// Time-limiting settings (design C6.3, plus a precursor: see `Taps::pre`).
#[derive(Clone, Copy, Debug)]
pub struct TimeLimit {
    /// Max delay spread, µs (param `ir_us`, 1–100, default 20).
    pub ir_us: f64,
    /// Taps kept before t = 0 (band-limited impulses ring before their delay; P7: the
    /// `pre_taps` parameter, default `PRE_DEFAULT`).
    pub pre: usize,
    /// Guard after the longest path, samples (design: 64).
    pub guard: usize,
    /// Raised-cosine taper length at the end, samples (design: 32).
    pub taper: usize,
}

impl Default for TimeLimit {
    fn default() -> Self {
        TimeLimit { ir_us: 20.0, pre: PRE_DEFAULT, guard: 64, taper: 32 }
    }
}

/// (P7) The precursor's default (DECISIONS 273): the longest that never lengthens the FIR at the
/// default 20 µs delay spread (×3 NTSC allows 165: L stays 1024 / 2048 at every band width and
/// standard): 1.25 MHz from the band edges ≤ 0.12 dB (32 taps: up to 0.52 dB), the middle 80 %
/// ≤ 0.015 dB (0.06); the common bulk delay 2.3–5.6 µs (32: 0.5–1.1 µs).
pub const PRE_DEFAULT: usize = 160;

/// A time-limited channel ready for overlap-save.
#[derive(Clone, Debug)]
pub struct Taps {
    pub band: Band,
    /// tap index i ↔ time (i − pre)/fs: the FIR carries a bulk delay of `pre` samples
    pub pre: usize,
    /// FIR length L (power of two)
    pub l: usize,
    pub taps: Vec<C64>,
    /// FFT size N = 4L (OLS hop 3L)
    pub n: usize,
    /// FFT of `taps` zero-padded to N (rustfft order: bin i ↔ baseband i·fs/N, negative above N/2)
    pub h_fft: Vec<C64>,
    /// paths dropped because their delay exceeds the window
    pub dropped: usize,
}

impl Taps {
    /// The time-limited channel at baseband bin i (FFT order), with the bulk delay removed.
    pub fn h_band(&self, i: usize) -> C64 {
        let nu = if i < self.n / 2 { i as f64 } else { i as f64 - self.n as f64 };
        self.h_fft[i] * C64::from_polar(1.0, TAU * nu * self.pre as f64 / self.n as f64)
    }
}

/// h = IFFT(H) kept on [−pre, n_end) with raised-cosine tapers (8 at the start, `taper` at the
/// end, n_end = τ_max·fs + guard + taper ≤ L − pre), re-FFT to N = 4L.
pub fn time_limit(band: &Band, grid: &[f64], pcs: &[PathCoef], tl: &TimeLimit) -> Taps {
    let (keep, dropped, n) = tl_keep(band, pcs, tl);
    let hn = synth_h(band, grid, &keep, n);
    tl_finish(band, &keep, dropped, &hn, tl)
}

/// The first part of `time_limit`: the paths that fit the window (and how many did not), and
/// the FFT size N = 4L. H on the N-bin grid (`synth_h`, or the GPU's H kernel, P4) goes into
/// `tl_finish` with them.
pub fn tl_keep(band: &Band, pcs: &[PathCoef], tl: &TimeLimit) -> (Vec<PathCoef>, usize, usize) {
    let span = (tl.ir_us * 1e-6 * band.fs).ceil() as usize;
    let l = (span + tl.pre).next_power_of_two().max(64);
    let room = l - tl.pre;
    let keep: Vec<PathCoef> = pcs.iter().filter(|p| ((p.tau * band.fs) as usize) + tl.guard + tl.taper <= room).cloned().collect();
    let dropped = pcs.len() - keep.len();
    (keep, dropped, 4 * l)
}

/// The rest of `time_limit`: H on the N-bin grid (natural order) of the kept paths → taps.
pub fn tl_finish(band: &Band, keep: &[PathCoef], dropped: usize, hn: &[C64], tl: &TimeLimit) -> Taps {
    let n = hn.len();
    let l = n / 4;
    let room = l - tl.pre;
    let tau_max = keep.iter().map(|p| p.tau).fold(0.0, f64::max);
    let n_end = (((tau_max * band.fs).ceil() as usize) + tl.guard + tl.taper).min(room);
    let mut buf: Vec<C64> = (0..n).map(|i| hn[(i + n / 2) % n]).collect();
    let mut planner = FftPlanner::<f64>::new();
    planner.plan_fft_inverse(n).process(&mut buf);
    let scale = 1.0 / n as f64;
    let mut taps = vec![C64::new(0.0, 0.0); l];
    let lead = 8.min(tl.pre);
    for (m, t) in taps.iter_mut().enumerate() {
        let tt = m as isize - tl.pre as isize; // time index
        if tt >= n_end as isize {
            continue;
        }
        let src = tt.rem_euclid(n as isize) as usize;
        let mut w = 1.0;
        if m < lead {
            w = 0.5 * (1.0 - (PI * (m as f64 + 0.5) / lead as f64).cos());
        }
        let te = n_end as isize - tl.taper as isize;
        if tt >= te {
            w *= 0.5 * (1.0 + (PI * ((tt - te) as f64 + 0.5) / tl.taper as f64).cos());
        }
        *t = buf[src] * (w * scale);
    }
    let mut h_fft = vec![C64::new(0.0, 0.0); n];
    h_fft[..l].copy_from_slice(&taps);
    planner.plan_fft_forward(n).process(&mut h_fft);
    Taps { band: *band, pre: tl.pre, l, taps, n, h_fft, dropped }
}
