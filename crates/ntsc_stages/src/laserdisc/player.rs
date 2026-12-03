//! The player: pickup geometry, optical readout, RF equaliser, video FM
//! demodulation, de-emphasis, dropout compensation and time base.
//!
//! GEOMETRY (per output half-line "segment")
//!   The spot sits at lateral position x (in track pitches) relative to the
//!   track being played. It reads the nearest tracks k with a radial profile
//!   g(d) = exp(−c (√(d² + 0.01) − 0.1)), d = (k − x − s)/w: quadratic near
//!   the track centre, exponential beyond (the readout falls to ≈ −17 dB at
//!   half pitch for −38 dB crosstalk, which is why track crossings are
//!   noisy); c is set by the
//!   on-track crosstalk (g(1) = crosstalk), radial tilt (coma) widens it (w)
//!   and shifts it (s: one neighbour louder).
//!   Track k holds the signal one revolution later/earlier: disc time
//!   p + k·T_rev. CAV: T_rev = exactly one frame and the syncs are aligned
//!   radially, so crosstalk is the previous/next FRAME (a ghost only where
//!   the picture moves). CLV: T_rev = 2πr/v is not a whole number of lines
//!   or frames, so the neighbour is a different picture position whose FM
//!   carrier beats with the wanted one (moiré / herring-bone patterns).
//!   The simulator only knows the past, so the outer neighbour (k = +1) is
//!   taken from the track two revolutions back (same beat structure), unless
//!   "look-ahead" delays the whole programme by one revolution.
//!   Residual eccentricity adds a once-per-revolution tracking wobble; disc
//!   warp adds a once-per-revolution tilt that grows toward the outer edge.
//!   Modes: Play; Still (CAV: one-track jump back every revolution, in the
//!   vertical interval → the same frame repeats, defects included); Scan
//!   (multi-track jumps: the spot sweeps across ~15 tracks per jump step →
//!   rolling noise bars with track-crossing beats; segments from different
//!   revolutions). The mastering clock wander (disc.rs) makes the carrier
//!   phase of successive revolutions random, as on real discs.
//!
//! READOUT  RF(t) = Σ_k g_k · env_k(t) · pit(p_k(t)), read at fractional disc
//!   positions p = p0 − τ(t) (time-base error τ, linear within a segment).
//!   Digital TBC (τ = 0): integer positions, readout values precomputed at
//!   mastering, all tracks summed in one pass. The baseband (n = 0) part of
//!   the main track goes to the sound receiver; the video channel keeps 3 %
//!   of it (the player's sound-carrier traps).
//! PLAYER   analytic band-pass H = MTF(f)·EQ(f)·BPF(f) (complex FIR; the
//!   pickup MTF is folded in because it is linear; EQ = inverse MTF at the
//!   current linear velocity, ≤ +20 dB). The RF channel (~2–14 MHz) is
//!   narrower than fs, so the analytic signal is only computed at every
//!   os-th RF sample (base rate). RF noise is added after the filter from a
//!   table pre-filtered by EQ·BPF (white noise between pickup and equaliser:
//!   photodiode / preamp / disc noise) ─ limiter + discriminator over one
//!   base sample with the phase step de-rotated by 2π·fc/fs (fc = channel
//!   centre, unique for fc ± fs/2; no atan2: Δφ = 2·atan(Im/(|z||z'|+Re))) ─
//!   video LPF (with sinc(f/fs) compensation of the one-sample
//!   discriminator) ─ de-emphasis ─ dropout compensator (RF envelope ~12 dB
//!   low → substitute the composite line 2H above (525: hue-correct, = 1H
//!   with comb chroma inversion) / 1H above (625)) ─ output.
//! TIME BASE  Analog players (tangential mirror servo) leave residual
//!   time-base error: once- and twice-per-revolution eccentricity residue,
//!   spindle hunting and smoothed (~300 Hz) servo noise. A digital TBC
//!   re-clocks the output: τ = 0.

use super::disc::{pit, rot_map, Disc, A_SCALE, PV_SCALE};
use crate::filt::*;
use super::spec::{self, LdSpec};
use ntsc_base::dsp::Rng;
use ntsc_base::standard::Standard;
use rayon::prelude::*;
use std::f64::consts::PI;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Play,
    Still,
    Scan,
}

#[derive(Clone, Debug)]
pub struct PlayCfg {
    pub mode: Mode,
    /// Revolution length at the play position (os samples).
    pub t_rev: f64,
    pub pos_u: f64,
    pub tracking: f64,
    pub tilt: f64,
    /// On-track adjacent-track crosstalk (dB, negative).
    pub xt_db: f64,
    pub lookahead: bool,
    /// (v0.8.127) CAV disc (a revolution is a frame), and NTSC colour (a frame repeated or
    /// skipped by one inverts the subcarrier against the sequence: the player inverts its
    /// chroma back)
    pub cav: bool,
    pub ntsc: bool,
    /// (v0.8.127) The play position's radius (m): laser rot's patches are on the disc.
    pub radius: f64,
    pub tbc: bool,
    pub jitter_ns: f64,
    pub scan_n: i64,
    pub cnr_db: f64,
    pub rot: f64,
    pub doc: bool,
}

/// Largest time-base excursion (s).
pub const TAU_MAX: f64 = 1.5e-6;
/// (v0.8.127) The dropout detector reacts to an RF envelope low for at least this long (s): its
/// envelope detector integrates. A shorter loss — the smaller of laser rot's pinhole
/// "sparkles", a core under ~0.15 µs with the spot's edges — gets through as an FM click, as on
/// real players (the DOC hides streaks, not all the snow of a rotting disc); a long dropout is
/// hidden from its start: the substitution covers the video
/// filter's window, which reaches further back (0.42 µs) than the detector's delay (critic: the
/// line above takes over ~0.14 µs before the loss reaches the picture, as a delay-matched DOC).
pub const DOC_MIN_S: f64 = 0.3e-6;
const KNOT_BITS: usize = 12;
/// 1 / std of the cascaded AR(1) (ρ = 0.94) jitter process (measured: 0.706).
const JIT_NORM: f64 = 1.416;
const NOISE_BITS: usize = 20;
/// (v0.8.127) The electronic (photodiode / preamp) noise density against the disc's noise at
/// MTF 1 and the nominal velocity: 30 dB under it. The level is not from a source: 20 dB under
/// (the critic's guess) put CLV's video S/N at 35 dB — the equaliser lifts the floor where the
/// MTF is small — under Pioneer's 38–43 dB for discs of VCNR 58–63 dB; 30 dB gives 40 dB.
pub const ELEC: f64 = 0.001;
/// (v0.8.127) The bandwidth the `cnr` setting is measured in (Hz): a spectrum analyser's 30
/// kHz, as the disc C/N figures are (Pioneer: VCNR 58–63 dB with a video S/N of 38–43 dB, the
/// FM relation of a 30 kHz figure).
pub const CNR_BW: f64 = 30e3;

thread_local! {
    /// (v0.8.158) Per-thread scratch of `demod`'s fused chunk pass: the chunk's phase steps.
    static DT: std::cell::RefCell<Vec<f32>> = const { std::cell::RefCell::new(Vec::new()) };
}

#[derive(Clone, Copy, Default)]
pub struct Seg {
    pub n: usize,
    /// Disc position (os samples) of each track read at the segment start (before τ).
    pub pos: [i64; 3],
    pub g: [f32; 3],
    pub tau0: f32,
    pub tau1: f32,
    /// RF noise gain (laser rot).
    pub noise: f32,
    /// (v0.8.127) The frame read is an odd number of frames from the one the time would
    /// play (an NTSC CAV still or scan): its subcarrier is inverted against the sequence — the
    /// player inverts the chroma (Pioneer EP0206199).
    pub inv: bool,
}

#[derive(Default)]
struct ScanSt {
    init: bool,
    last_h: i64,
    next_jump: i64,
    oa: i64,
    ob: i64,
    hj: i64,
    dur: i64,
    ncr: i64,
}

pub struct Player {
    /// Noise salt (the LaserDisc instance's, `Stage::set_salt`).
    pub salt: u64,
    os: usize,
    fs: f64,
    fs_os: f64,
    half: i64,
    /// samples a line, a frame
    spl: i64,
    fl: i64,
    g0: i64,
    pub d0: i64,
    jump: i64,
    /// total video delay through the stage (base samples): `Stage::latency`
    pub latency: usize,
    spec: LdSpec,
    f_blank: f64,
    v0: f32,
    kv: f32,
    vlo: f32,
    vhi: f32,
    // ---- filters
    zf: CDec,
    /// discriminator de-rotation (cos, sin of 2π fc / fs)
    rot: (f32, f32),
    zkey: (i64, i64, bool),
    ztaps: usize,
    nkey: Option<(i64, i64, bool)>,
    nzr: Vec<f32>,
    nzi: Vec<f32>,
    /// (v0.8.158) The noise table's white input (unit Gaussian, os rate) and its (salt, length):
    /// the same on every rebuild, so generated once (`update_filters`).
    nw: Vec<f32>,
    nw_key: (u64, usize),
    mtf_nom_b: f64,
    ylp: SFir,
    de: Iir1,
    zprev: (f32, f32),
    flag_hist: Vec<u8>,
    /// the output's last `doc_d` + half `dbp`'s length samples (the DOC's line 2H above, its chroma
    /// band-pass's reach)
    doc_hist: Vec<f32>,
    /// (v0.8.127) the chroma band-pass (odd length, linear phase) of the colour framing's
    /// inversion, and the PAL DOC's (`doc_bp`: its response within [0, 1], for the line it
    /// recirculates)
    pub cbp: Vec<f32>,
    dbp: Vec<f32>,
    /// (v0.8.127) output sample ranges (absolute) whose frame is read an odd number of frames
    /// off (`Seg::inv`), collected by `read` for the stage, and the filters' delay from the
    /// read to the picture (samples)
    pub inv_runs: Vec<(i64, i64)>,
    pub inv_delay: i64,
    /// (v0.8.127) PAL: the DOC's line 2H above has its chroma inverted
    doc_inv: bool,
    /// DOC substitution distance (samples): 2H
    doc_d: usize,
    /// (v0.8.127) The dropout detector's shortest dropout (samples, `DOC_MIN_S`) and the low
    /// envelope's current run (carried across blocks).
    doc_min: usize,
    doc_run: usize,
    /// (v0.8.127) Dropouts the detector has found (counted at the `doc_min`-th low sample), for
    /// the face: what the DOC conceals (or, off, lets through).
    pub drop_events: u64,
    // ---- geometry / time base state
    knots: Vec<f32>,
    knot_next: i64,
    knot_init: bool,
    jit: f64,
    jit0: f64,
    rng: Rng,
    pub frozen: Option<i64>,
    scan: ScanSt,
    last_seg: Option<(i64, Seg)>,
    // ---- scratch
    segs: Vec<Seg>,
    pub rf: Vec<f32>,
    /// trapped-out baseband part of the readout (audio carriers / EFM), for the sound receiver
    pub bb: Vec<f32>,
    vv: Vec<f32>,
    env: Vec<f32>,
    b: Vec<f32>,
    /// (v0.8.158) the dropout detector's flag stream [flag_hist | this block's flags], kept
    ext: Vec<u8>,
}

impl Player {
    pub fn new(std: &Standard, spec: LdSpec, os: usize, seed: u64) -> Self {
        let fs = std.fs;
        let fs_os = fs * os as f64;
        let spl = std.spl as i64;
        let half = spl / 2;
        let span = std.v_white - std.v_sync;
        let df = spec.f_white - spec.f_sync;
        // demodulation at the base rate: Δφ per base sample, measured relative
        // to the centre of the RF channel fc (unique for fc ± fs/2)
        let fc = 0.5 * (spec.rf_lo + spec.rf_hi);
        let th = 2.0 * PI * fc / fs;
        let kv = (fs / (2.0 * PI) / df) as f32 * span;
        let v0 = std.v_sync + ((fc - spec.f_sync) / df) as f32 * span;
        let ztaps = ntaps(0.65e-6, fs_os, os);
        // player video LPF; the one-sample discriminator averages the frequency
        // over 1/fs (response sinc(f/fs)), compensated here in the pass band
        let vbw = spec.video_bw;
        let yt = real_taps(
            |f| {
                let lp = if f < vbw { 1.0 } else if f < 1.3 * vbw { 0.5 + 0.5 * (PI * (f - vbw) / (0.3 * vbw)).cos() } else { 0.0 };
                let x = PI * f / fs;
                lp * x / x.sin().max(1e-9)
            },
            fs,
            ntaps(0.9e-6, fs, 1),
        );
        let ylp = SFir::new(yt, 1);
        let de = Iir1::shelf(1.0 / (2.0 * PI * spec.emph_tp), 1.0 / (2.0 * PI * spec.emph_tz), fs);
        let d0 = (TAU_MAX * fs).ceil() as i64 + 4;
        let dz = (ztaps - 1) / 2;
        let latency = d0 as usize + super::disc::UP_DELAY + dz / os + ylp.delay();
        let dl = ylp.delay();
        let tail = (0.6e-6 * fs) as usize; // de-emphasis decay
        let f_blank = spec.f_blank(std);
        // ((v0.8.127) 2H for both: 625-line with its chroma inverted (`demod`))
        let doc_d = 2 * std.spl;
        let mtf_nom_b = spec::mtf(f_blank, spec.v_clv, 0.0);
        let cbp = chroma_bp(std);
        let dbp = doc_bp(std);
        Player {
            os,
            fs,
            fs_os,
            half,
            spl,
            fl: spl * std.lines as i64,
            g0: std.lead as i64 + (2e-6 * fs).round() as i64,
            d0,
            // the still-frame jump happens in the vertical interval, after the field-1 V sync
            jump: spl * (std.first_hsync_line[0] as i64 + 1),
            latency,
            f_blank,
            v0,
            kv,
            vlo: std.v_sync - 0.6 * span,
            vhi: std.v_white + 0.8 * span,
            zf: CDec::new(vec![0.0; ztaps], vec![0.0; ztaps], os),
            rot: (th.cos() as f32, th.sin() as f32),
            zkey: (-1, -1, false),
            ztaps,
            nkey: None,
            nzr: Vec::new(),
            nzi: Vec::new(),
            nw: Vec::new(),
            nw_key: (0, 0),
            mtf_nom_b,
            ylp,
            de,
            zprev: (0.0, 0.0),
            flag_hist: vec![0; 2 * dl + tail + 2],
            doc_hist: vec![0.0; doc_d + dbp.len() / 2],
            inv_runs: Vec::new(),
            inv_delay: (dz / os + dl) as i64,
            doc_inv: matches!(std.color, ntsc_base::standard::ColorSystem::Pal),
            cbp,
            dbp,
            doc_d,
            doc_min: ((DOC_MIN_S * fs).round() as usize).max(1),
            doc_run: 0,
            drop_events: 0,
            knots: vec![0.0; 1 << KNOT_BITS],
            knot_next: 0,
            knot_init: false,
            jit: 0.0,
            jit0: 0.0,
            rng: Rng(seed | 1),
            salt: 0,
            frozen: None,
            scan: ScanSt::default(),
            last_seg: None,
            segs: Vec::new(),
            rf: Vec::new(),
            bb: Vec::new(),
            vv: Vec::new(),
            env: Vec::new(),
            b: Vec::new(),
            ext: Vec::new(),
            spec,
        }
    }

    /// Player RF equaliser: inverse of the pickup MTF at the linear velocity
    /// `v` the player is set up for (players switch/adapt the equaliser with
    /// CAV/CLV and radius), at most +20 dB, normalised so the carrier at
    /// blanking comes out at the readout level of a perfect pickup. Off: flat
    /// gain only.
    fn eq(&self, f: f64, on: bool, v: f64) -> f64 {
        let nb = 1.0 / spec::mtf(self.f_blank, v, 0.0);
        if !on {
            return nb;
        }
        let m = spec::mtf(f, v, 0.0);
        (1.0 / m.max(1e-6)).min(10.0 * nb)
    }

    /// (Re)design the analytic RF filter (pickup MTF × EQ × BPF) and the
    /// pre-filtered noise table when the optical conditions change.
    pub fn update_filters(&mut self, v_lin: f64, tilt: f64, eq_on: bool) {
        // the equaliser follows the velocity in 0.5 m/s steps (noise table rebuild)
        let v_eq = (v_lin * 2.0).round() / 2.0;
        let key = ((v_lin * 20.0).round() as i64, (tilt.abs() * 20.0).round() as i64, eq_on);
        if key != self.zkey {
            self.zkey = key;
            let (v, t) = (key.0 as f64 / 20.0, key.1 as f64 / 20.0);
            let (lo, hi) = (self.spec.rf_lo, self.spec.rf_hi);
            let me = &*self;
            let (re, im) = analytic_taps(|f| spec::mtf(f, v, t) * me.eq(f, eq_on, v_eq) * spec::rf_bpf(f, lo, hi), self.fs_os, self.ztaps);
            // keep the filter history (continuous stream), swap the taps
            let mut nz = CDec::new(re, im, self.os);
            std::mem::swap(&mut nz, &mut self.zf);
            self.zf.take_history(&nz);
        }
        // ((v0.8.127) the noise: the disc's, white on the disc and read through the optics —
        // MTF² · v_clv / v — over the electronics' white floor (critic: white noise before the
        // equaliser made the EQ lift it where the carrier is weak; CAV came out 7–14 dB cleaner
        // than real players' 45–50 dB). Rebuilt with the velocity (0.5 m/s) and the mean tilt
        // (0.1°).)
        let t_n = (tilt.abs() * 10.0).round() / 10.0;
        let nkey = ((v_eq * 2.0) as i64, (t_n * 10.0) as i64, eq_on);
        if self.nkey != Some(nkey) {
            self.nkey = Some(nkey);
            let (lo, hi) = (self.spec.rf_lo, self.spec.rf_hi);
            let me = &*self;
            let vr = self.spec.v_clv / v_eq;
            let shape = |f: f64| (spec::mtf(f, v_eq, t_n).powi(2) * vr + ELEC).sqrt();
            let (re, im) = analytic_taps(|f| shape(f) * me.eq(f, eq_on, v_eq) * spec::rf_bpf(f, lo, hi), self.fs_os, self.ztaps);
            // base-rate (decimated) analytic noise, like the signal path
            let n = 1usize << NOISE_BITS;
            let t = re.len();
            let os = self.os;
            // (v0.8.158) the white noise is the same on every rebuild (its seed is fixed by the
            // salt): generated once per (salt, length) and kept — ~3.15 M sequential `gauss()`
            // (~25 ms) and a 12.6 MB allocation were redone on every CAV velocity (0.5 m/s) /
            // tilt (0.1°) / EQ step. The same generator from the same seed: the same values.
            let len = (n + t) * os;
            if self.nw_key != (self.salt, len) || self.nw.len() != len {
                let mut rng = Rng(ntsc_base::dsp::salted(0x1D_15C0_5EED, self.salt));
                self.nw.clear();
                self.nw.extend((0..len).map(|_| rng.gauss()));
                self.nw_key = (self.salt, len);
            }
            let w = &self.nw;
            let mut f = CDec::new(re, im, os);
            // (v0.8.158) the first t outputs (from the filter's zero history) were dropped by two
            // 4 MB `drain`s: the first t·os inputs now only prime the history (t outputs to a
            // small scratch) and the rest go straight into the table. Output i of the second run
            // reads [w[t·os − hist..t·os] | w[t·os..]] at the places output t + i of the single run
            // read [zeros | w]: the same inputs, the same operations (`CDec`'s outputs do not
            // depend on the block or chunk they are in).
            let (mut h_r, mut h_i) = (vec![0f32; t], vec![0f32; t]);
            f.run(&w[..t * os], &mut h_r, &mut h_i);
            self.nzr.resize(n, 0.0);
            self.nzi.resize(n, 0.0);
            f.run(&w[t * os..], &mut self.nzr, &mut self.nzi);
        }
    }

    /// (v0.8.127) The disc position (os samples) the pickup read last: the strongest track's at
    /// the start of the last strip's last half line (before the time-base error). The face's
    /// picture number / time and laser rot's turn come from it — what is played, in still and
    /// scan too.
    pub fn main_pos(&self) -> Option<i64> {
        let (_, sg) = self.last_seg?;
        (0..sg.n).max_by(|&a, &b| sg.g[a].total_cmp(&sg.g[b])).map(|k| sg.pos[k])
    }

    /// (v0.8.127) The RF noise's mean power gain over the last strip read (laser rot's patches;
    /// 1 without rot), for the face's noise floor.
    pub fn noise_pow(&self) -> f32 {
        if self.segs.is_empty() {
            return 1.0;
        }
        self.segs.iter().map(|s| s.noise * s.noise).sum::<f32>() / self.segs.len() as f32
    }

    /// (v0.8.127) The disc noise's density (a Hz, one-sided, at MTF 1 and the nominal CLV
    /// velocity) for the carrier-to-noise ratio `cnr_db`: the readout carrier at blanking at
    /// the nominal velocity against the noise at its frequency (the disc's through the MTF and
    /// the electronics') in `CNR_BW`.
    pub fn noise_density(&self, cnr_db: f64) -> f64 {
        let m2 = self.mtf_nom_b * self.mtf_nom_b;
        let c = 0.5 * (4.0 / PI) * (4.0 / PI) * m2;
        c / ((m2 + ELEC) * CNR_BW * 10f64.powf(cnr_db / 10.0))
    }

    /// The sigma (per os sample) that scales the noise table (`update_filters`: unit white
    /// noise through √(MTF² v_clv / v + ELEC)) to the density `noise_density`.
    pub fn noise_sigma(&self, cnr_db: f64) -> f32 {
        (self.noise_density(cnr_db) * self.fs_os / 2.0).sqrt() as f32
    }

    /// (v0.8.127) The noise's density (a Hz) at `f` against an unfiltered readout — the disc's
    /// through the optics over the electronics', divided by the MTF² there: the sound
    /// receiver reads the readout without the MTF, so its noise is lifted instead.
    pub fn noise_density_raw(&self, cnr_db: f64, f: f64, v: f64, tilt: f64) -> f64 {
        let m = spec::mtf(f, v, tilt).max(1e-3);
        self.noise_density(cnr_db) * (self.spec.v_clv / v + ELEC / (m * m))
    }

    // =====================================================================
    // TIME BASE
    // =====================================================================
    fn knots_ensure(&mut self, h_lo: i64, h_hi: i64, cfg: &PlayCfg) {
        let n = 1i64 << KNOT_BITS;
        if !self.knot_init || h_lo > self.knot_next + 2000 || h_lo + n / 2 < self.knot_next {
            self.knot_init = true;
            self.knot_next = h_lo;
            self.jit = 0.0;
            self.jit0 = 0.0;
        }
        let r = cfg.jitter_ns * 1e-9 * self.fs; // samples
        let lim = (TAU_MAX * self.fs) as f32;
        let f_rev = self.fs_os / cfg.t_rev;
        let rho = 0.94f64;
        while self.knot_next <= h_hi + 1 {
            let h = self.knot_next;
            let t = h as f64 * self.half as f64 / self.fs;
            // servo residual noise: 2nd-order smoothed (~300 Hz), so the time
            // base wanders smoothly like a mirror servo's residual (a white
            // line-rate jitter would also phase-modulate the sound carriers)
            self.jit0 = rho * self.jit0 + (1.0 - rho * rho).sqrt() * self.rng.gauss() as f64;
            self.jit = rho * self.jit + (1.0 - rho) * self.jit0;
            let rnd = 0.3 * r * self.jit * JIT_NORM;
            let ecc = r * (0.8 * (2.0 * PI * f_rev * t + 0.6).sin() + 0.25 * (4.0 * PI * f_rev * t + 2.0).sin())
                + 0.3 * r * (2.0 * PI * 0.43 * t).sin();
            self.knots[(h & (n - 1)) as usize] = ((rnd + ecc) as f32).clamp(-lim, lim);
            self.knot_next += 1;
        }
    }

    // =====================================================================
    // GEOMETRY
    // =====================================================================
    /// Scan: returns the spot position x (in virtual track units) and, while
    /// a jump is in progress, the content map (track k -> content offset).
    /// A jump sweeps the spot across `scan_n` tracks — the programme advances as many
    /// revolutions ((v0.8.127) critic: it crossed 15 × as many; RCA's players bump ~2 tracks
    /// in slow scan, 5 or more fast); the simulator only holds a few revolutions of past
    /// programme, so the swept tracks cycle through the available revolutions and the sweep
    /// ends exactly on the target offset.
    fn scan_x(&mut self, h: i64, cfg: &PlayCfg, disc: &Disc) -> (f64, Option<(i64, i64, i64)>) {
        let os = self.os as f64;
        // content depth available behind the cutting head, in revolutions
        let avail = (disc.len as f64 - 1.5 * self.fl as f64 * os) / cfg.t_rev;
        let omin = (-(avail.floor() as i64 - 2)).min(-1);
        let cyc = -omin + 1;
        let st = &mut self.scan;
        if !st.init || h + 10 < st.last_h || h > st.last_h + 5000 {
            *st = ScanSt { init: true, last_h: h - 1, next_jump: h + 10, oa: omin, ob: omin, hj: h, dur: 1, ncr: 0 };
        }
        if h > st.last_h {
            if h >= st.next_jump {
                st.oa = st.ob;
                let step = cfg.scan_n.clamp(1, 6);
                st.ob = omin + (st.oa - omin + step).rem_euclid(cyc);
                // tracks physically crossed: the step, ≡ (ob - oa) mod cyc
                let want = step;
                let base = (st.ob - st.oa).rem_euclid(cyc);
                st.ncr = base + cyc * ((want - base) / cyc).max(0);
                st.hj = h;
                st.dur = (((0.2e-3 + 0.05e-3 * st.ncr as f64) * self.fs / self.half as f64).round() as i64).max(1);
                // jumps are not locked to the revolution: the noise bars roll
                st.next_jump = h + (cfg.t_rev / os / self.half as f64).round() as i64 + 75;
            }
            st.last_h = h;
        }
        let t = (h - st.hj) as f64 / st.dur as f64;
        if t < 1.0 {
            // during the sweep: virtual track index X = ncr * t; virtual track m
            // shows content offset omin + (m + oa - omin) mod cyc
            (st.ncr as f64 * t, Some((st.oa, omin, cyc)))
        } else {
            (st.ob as f64, None)
        }
    }

    fn geom(&mut self, h: i64, disc: &Disc, cfg: &PlayCfg) -> Seg {
        let os = self.os as i64;
        let rs = self.g0 + h * self.half;
        let mut b = rs - self.d0;
        let mut x = cfg.tracking;
        let mut gmain = 1.0f32;
        // (look-ahead: the programme read this much late (os samples), so the true outer
        // neighbour — cut one revolution after the track played — is on the disc already)
        let mut back = 0i64;
        let mut true_outer = false;
        let mut vmap: Option<(i64, i64, i64)> = None;
        // (frames the content read is off the one the time would play: odd inverts NTSC's
        // subcarrier against the sequence)
        let mut off_frames = 0i64;
        match cfg.mode {
            Mode::Play => {
                if cfg.lookahead {
                    // ((v0.8.127) a whole number of lines at least one revolution long: the
                    // output's line sync stays on the line grid the module pads to (`Stage::
                    // latency`); CAV: exactly one revolution, a frame, as before. One revolution
                    // on CLV put the sync off the grid by a fraction of a line.)
                    let line = self.spl * os;
                    back = (cfg.t_rev.ceil() as i64 + line - 1) / line * line;
                    true_outer = true;
                }
            }
            Mode::Still => {
                if let Some(f) = self.frozen {
                    let fi = floor_div(b - self.jump, self.fl);
                    b -= (fi - f) * self.fl;
                    off_frames = fi - f;
                    true_outer = true;
                    // tracking re-settles after the jump back at each revolution start
                    if (rs - self.d0 - self.jump).rem_euclid(self.fl) < 3 * self.half {
                        gmain = 0.35;
                    }
                }
            }
            Mode::Scan => {
                let (xs, m) = self.scan_x(h, cfg, disc);
                x += xs;
                vmap = m;
            }
        }
        let pb = b * os;
        let ang = (pb as f64 / cfg.t_rev).rem_euclid(1.0);
        // once-per-revolution residual eccentricity (tracking) and warp (tilt)
        x += 0.03 * (2.0 * PI * ang).sin();
        let tilt = cfg.tilt + 0.5 * cfg.pos_u * (2.0 * PI * ang + 1.0).sin();
        // radial readout profile: quadratic near the track centre, exponential
        // beyond (≈ -17 dB at half pitch for -38 dB crosstalk), widened by tilt
        let w = 1.0 + 0.35 * tilt.abs();
        let c = -cfg.xt_db / 20.0 * std::f64::consts::LN_10 / ((1.0f64 + 0.01).sqrt() - 0.1);
        let sh = 0.06 * tilt;
        let kc = x.round() as i64;
        let mut sg = Seg::default();
        let margin = ((TAU_MAX * self.fs) as i64 + 8) * os;
        let lo_ok = disc.oldest() + margin;
        // only the part of the segment inside this strip is read now (r < strip end)
        let hi_ok = disc.written - margin;
        for k in kc - 1..=kc + 1 {
            let d = (k as f64 - x - sh) / w;
            let mut g = (-c * ((d * d + 0.01).sqrt() - 0.1)).exp() as f32;
            if g < 1e-3 {
                continue;
            }
            if k == kc {
                g *= gmain;
            }
            let mut kk = k;
            if let Some((oa, omin, cyc)) = vmap {
                kk = omin + (k + oa - omin).rem_euclid(cyc);
            } else if !true_outer && kk > 0 {
                // (the outer track, cut one revolution later, not on the disc yet: the track
                // two revolutions back — (v0.8.127) three on CAV, an odd number of frames away
                // like the real one, its colour sequence the same (critic: two back carried the
                // played frame's own chroma, no crosstalk from it on a still picture))
                kk = if cfg.cav { -2 - kk } else { -1 - kk };
            }
            if k == kc && cfg.mode == Mode::Scan {
                off_frames = kk;
            }
            let p = pb - back + (kk as f64 * cfg.t_rev).round() as i64;
            if p < lo_ok || p > hi_ok {
                continue;
            }
            sg.pos[sg.n] = p;
            sg.g[sg.n] = g;
            sg.n += 1;
        }
        sg.inv = cfg.ntsc && cfg.cav && off_frames.rem_euclid(2) == 1;
        // laser rot: the C/N lost here (6 dB × rot everywhere, 16 more in a patch) — (v0.8.127)
        // 40 % of it the carrier (the oxidised aluminium is transparent: a weaker reflection the
        // DOC can see; critic), 60 % more noise (the corroded layer scatters)
        sg.noise = if cfg.rot > 0.0 {
            let bm = rot_map(pb as f64, cfg.t_rev, cfg.radius, cfg.rot, self.salt) as f64;
            let l = cfg.rot * (6.0 + 16.0 * bm);
            let gc = 10f64.powf(-0.4 * l / 20.0) as f32;
            for g in sg.g.iter_mut().take(sg.n) {
                *g *= gc;
            }
            10f64.powf(0.6 * l / 20.0) as f32
        } else {
            1.0
        };
        if !cfg.tbc {
            let n = (1i64 << KNOT_BITS) - 1;
            sg.tau0 = self.knots[(h & n) as usize];
            sg.tau1 = self.knots[((h + 1) & n) as usize];
        }
        sg
    }

    /// Enter / leave still mode (CAV): freeze on the newest complete frame (from jump to
    /// jump: the one before the frame being played; (v0.8.127) critic: it went two back) — its
    /// next frame, the outer neighbour, is on the disc too but for its vertical interval.
    pub fn set_still(&mut self, on: bool, disc: &Disc) {
        if !on {
            self.frozen = None;
            return;
        }
        if self.frozen.is_none() && disc.written != i64::MIN {
            let w = disc.written / self.os as i64;
            let f = floor_div(w - 1 - self.jump, self.fl) - 1;
            if ((f - 1) * self.fl + self.jump) * self.os as i64 >= disc.oldest() {
                self.frozen = Some(f);
            }
        }
    }

    // =====================================================================
    // READ: RF (os rate) for output samples [r0, r0 + n)  -> self.rf
    // =====================================================================
    pub fn read(&mut self, r0: i64, n: usize, disc: &Disc, cfg: &PlayCfg) {
        let os = self.os;
        let (g0, half) = (self.g0, self.half);
        let h_lo = floor_div(r0 - g0, half);
        let h_hi = floor_div(r0 + n as i64 - 1 - g0, half);
        if !cfg.tbc {
            self.knots_ensure(h_lo, h_hi, cfg);
        }
        let mut segs = std::mem::take(&mut self.segs);
        segs.clear();
        for h in h_lo..=h_hi {
            let s = match self.last_seg {
                Some((lh, s)) if lh == h => s,
                _ => self.geom(h, disc, cfg),
            };
            segs.push(s);
        }
        self.last_seg = Some((h_hi, *segs.last().unwrap()));
        // ((v0.8.127) the output samples whose frame is read odd frames off, for the stage's
        // chroma inversion: where they reach the picture, after the filters)
        for (j, sg) in segs.iter().enumerate() {
            if sg.inv {
                let a = g0 + (h_lo + j as i64) * half + self.inv_delay;
                // (a strip's first segment is the last one's again: merge, never twice)
                match self.inv_runs.last_mut() {
                    Some(r) if a <= r.1 => r.1 = r.1.max(a + half),
                    _ => self.inv_runs.push((a, a + half)),
                }
            }
        }
        self.rf.resize(n * os, 0.0);
        self.bb.resize(n * os, 0.0);
        let mut rf = std::mem::take(&mut self.rf);
        let mut bb = std::mem::take(&mut self.bb);
        {
            let segs = &segs;
            // ((v0.8.127) no zeroing of the chunk first: the fused read sets its segment, the
            // track-by-track one zeroes its own)
            rf.par_chunks_mut(CHUNK * os).zip(bb.par_chunks_mut(CHUNK * os)).enumerate().for_each(|(ci, (rfc, bbc))| {
                let mut envb: Vec<f32> = Vec::new();
                let ib = (ci * CHUNK) as i64;
                let nb = rfc.len() / os;
                let mut i = 0usize;
                while i < nb {
                    let r = r0 + ib + i as i64;
                    let h = floor_div(r - g0, half);
                    let sg = &segs[(h - h_lo) as usize];
                    let rs = g0 + h * half;
                    let end = ((rs + half - r0 - ib) as usize).min(nb);
                    let d = (sg.tau1 - sg.tau0) as f64 / half as f64;
                    let step = 1.0 - d;
                    let jseg = (os as i64 * (r - rs)) as f64;
                    let (o, b) = (&mut rfc[i * os..end * os], &mut bbc[i * os..end * os]);
                    let l = o.len();
                    // main track = strongest (carries the sound-carrier trap / baseband)
                    let mut km = 0;
                    for k in 1..sg.n {
                        if sg.g[k] > sg.g[km] {
                            km = k;
                        }
                    }
                    // fast path (digital TBC, no defects, no ring wrap): all tracks in one pass
                    if sg.n > 0 && step == 1.0 && sg.tau0 == 0.0 {
                        let mut ix = [0usize; 3];
                        let mut ok = true;
                        for k in 0..sg.n {
                            let p0 = sg.pos[k] + os as i64 * (r - rs);
                            let i0 = p0.rem_euclid(disc.len as i64) as usize;
                            ok &= i0 + l <= disc.len && !disc.has_defect(p0 as f64, l as f64);
                            ix[k] = i0;
                        }
                        if ok {
                            let pvs = |k: usize| &disc.pv[ix[k]..ix[k] + l];
                            let ams = |k: usize| &disc.am[ix[k]..ix[k] + l];
                            let (k1, k2) = ((km + 1) % sg.n.max(1), (km + 2) % sg.n.max(1));
                            let g1 = if sg.n > 1 { sg.g[k1] } else { 0.0 };
                            let g2 = if sg.n > 2 { sg.g[k2] } else { 0.0 };
                            read_multi(o, b, [pvs(km), pvs(k1), pvs(k2)], [ams(km), ams(k1), ams(k2)], [sg.g[km], g1, g2]);
                            i = end;
                            continue;
                        }
                    }
                    o.fill(0.0);
                    b.fill(0.0);
                    for k in 0..sg.n {
                        let p0 = sg.pos[k] as f64 - os as f64 * sg.tau0 as f64 + jseg * step;
                        read_track(disc, o, b, p0, step, sg.g[k], &mut envb);
                    }
                    i = end;
                }
            });
        }
        self.bb = bb;
        self.rf = rf;
        self.segs = segs;
    }

    // =====================================================================
    // DEMODULATE self.rf -> composite video x (same samples as read())
    // =====================================================================
    pub fn demod(&mut self, x: &mut [f32], r0: i64, cfg: &PlayCfg) {
        let n = x.len();
        // ---- RF noise (pickup / disc / preamp), shaped by EQ·BPF
        let sigma = self.noise_sigma(cfg.cnr_db);
        // (the dropout detector's threshold on the envelope, below)
        let thr = (0.25f32 * 4.0 / std::f32::consts::PI).powi(2);
        self.vv.resize(n, 0.0);
        self.env.resize(n, 0.0);
        // (v0.8.158) The analytic band-pass (evaluated at the base rate: the decimated analytic
        // signal), the RF noise, the limiter + discriminator (phase step de-rotated by 2π fc /
        // fs), its video and the RF envelope (dropout detection) in one pass a chunk while the
        // chunk is in cache (as the VCR, deck.rs `playback` 3) — four strip-wide passes and the
        // whole-strip z / phase-step arrays before. The noisy z(jb − 1) the chunk's first
        // phase step needs is recomputed (`CDec::run_chunks` gives its z, the noise is added
        // here with the same segment gain and table entry): every sample's arithmetic is
        // unchanged. Each chunk also says whether its envelope never falls under `thr` (the
        // detector's flags are then all zero).
        let quiet = {
            let nmask = (1usize << NOISE_BITS) - 1;
            let off = (self.rng.next_u64() as usize) & nmask;
            let (nr, ni) = (&self.nzr, &self.nzi);
            let segs = &self.segs;
            let (g0, half) = (self.g0, self.half);
            let h_lo = floor_div(r0 - g0, half);
            let (cr, sr) = (self.rot.0, self.rot.1);
            let (v0, kv, vlo, vhi) = (self.v0, self.kv, self.vlo, self.vhi);
            let zp = self.zprev;
            let (quiet, last) = self.zf.run_chunks(&self.rf, zp, &mut self.vv, &mut self.env, |ci, zr, zi, vc, ec| {
                let ib = ci * CHUNK;
                let nb = vc.len();
                if ci > 0 {
                    // z(ib − 1), the previous chunk's last: its noise as that chunk adds it
                    let i = ib - 1;
                    let h = floor_div(r0 + i as i64 - g0, half);
                    let sg = &segs[((h - h_lo) as usize).min(segs.len() - 1)];
                    let t0 = (off + i) & nmask;
                    noise_add(&mut zr[..1], &mut zi[..1], &nr[t0..t0 + 1], &ni[t0..t0 + 1], sigma * sg.noise);
                }
                // this chunk's samples (z[1 + i] = z(ib + i))
                let (zc, zs) = (&mut zr[1..], &mut zi[1..]);
                let mut i = 0usize;
                while i < nb {
                    let r = r0 + (ib + i) as i64;
                    let h = floor_div(r - g0, half);
                    let sg = &segs[((h - h_lo) as usize).min(segs.len() - 1)];
                    let end = ((g0 + (h + 1) * half - r0) as usize - ib).min(nb);
                    let s = sigma * sg.noise;
                    let mut j = i;
                    while j < end {
                        let t0 = (off + ib + j) & nmask;
                        let l = (end - j).min(nmask + 1 - t0);
                        noise_add(&mut zc[j..j + l], &mut zs[j..j + l], &nr[t0..t0 + l], &ni[t0..t0 + l], s);
                        j += l;
                    }
                    i = end;
                }
                DT.with(|t| {
                    let mut t = t.borrow_mut();
                    t.resize(nb, 0.0);
                    disc_half_tan_rot(&zr[1..], &zi[1..], &zr[..nb], &zi[..nb], cr, sr, &mut t);
                    disc_to_video(&t, vc, v0, kv, vlo, vhi);
                });
                envelope(&zr[1..], &zi[1..], ec);
                ec.iter().all(|&e| !(e < thr))
            });
            self.zprev = last;
            quiet
        };
        // ---- video LPF (with discriminator sinc compensation) + de-emphasis
        self.b.resize(n, 0.0);
        self.ylp.run(&self.vv, &mut self.b);
        // ((v0.8.158) straight into x — the dropout compensation below works there — instead
        // of a strip buffer copied into x at the end: the same values)
        self.de.run(&self.b, x);
        // ---- dropout compensation: RF envelope ~12 dB low -> repeat the line above
        {
            let hlen = self.flag_hist.len();
            // (v0.8.158) the flag stream in a kept buffer (allocated per block before); a chunk
            // whose envelope is nowhere under `thr` restarts the low run at its every sample and
            // flags nothing (`doc_min` ≥ 1): its flags stay the zeros `resize` wrote and the run
            // ends at 0 — the state machine runs only on the chunks with a low sample (as the
            // VCR's detector, deck.rs `playback` 5). The same flags, run and count.
            let mut ext = std::mem::take(&mut self.ext);
            ext.clear();
            ext.extend_from_slice(&self.flag_hist);
            ext.resize(hlen + n, 0);
            let mut any = self.flag_hist.iter().any(|&f| f != 0);
            // ((v0.8.127) a dropout once the envelope has been low for `doc_min` samples)
            let (m, mut run, mut ev) = (self.doc_min, self.doc_run, 0u64);
            for ((ec, fc), &q) in self.env.chunks(CHUNK).zip(ext[hlen..].chunks_mut(CHUNK)).zip(&quiet) {
                if q {
                    run = 0;
                    continue;
                }
                for (&e, f) in ec.iter().zip(fc.iter_mut()) {
                    run = if e < thr { run + 1 } else { 0 };
                    ev += (run == m) as u64;
                    *f = (run >= m) as u8;
                    any |= run >= m;
                }
            }
            self.doc_run = run;
            self.drop_events += ev;
            let spl = self.doc_d;
            let hl = self.doc_hist.len();
            if cfg.doc && any {
                // output sample i depends on discriminator samples [i - 2 dl - tail, i]
                let back = (hlen - 1) as i64;
                let mut ps = vec![0u32; ext.len() + 1];
                for (k, &f) in ext.iter().enumerate() {
                    ps[k + 1] = ps[k] + f as u32;
                }
                let (y, hist, h) = (&mut *x, &self.doc_hist, &self.dbp);
                let kc = h.len() / 2;
                // ((v0.8.127) the line 2H above: 525-line as it is (the subcarrier in step); 625-line
                // with its chroma inverted (2 × 283.75 cycles: 180° off, the V switch the same) —
                // (critic) the line above's hue error was not from a source; 3M's PAL DOC
                // (US3586762) takes the chroma 2H back, inverted)
                let inv = self.doc_inv;
                // (a sample is substituted when the detector flagged one within `back` before it)
                let sub = |i: usize| {
                    let e = i as i64 + hlen as i64;
                    ps[e as usize + 1] - ps[(e - back).max(0) as usize] > 0
                };
                let at = |y: &[f32], j: i64| if j >= 0 { y[j as usize] } else { hist[(hl as i64 + j) as usize] };
                // ((v0.8.127) in runs: a run up to 2H less the band-pass's half length reads only
                // lines already final, so it is one vectorised FIR — a long loss substitutes every
                // sample: the look-ahead's empty first turn took 1.1 s a sample at a time)
                let lmax = spl - kc;
                let (mut buf, mut bp) = (Vec::new(), Vec::new());
                let mut i = 0;
                while i < n {
                    if !sub(i) {
                        i += 1;
                        continue;
                    }
                    let mut j = i + 1;
                    while j < n && j - i < lmax && sub(j) {
                        j += 1;
                    }
                    let m = j - i;
                    if inv {
                        // the line 2H above, its chroma band-passed (the reach: kc either side)
                        let s0 = i as i64 - spl as i64 - kc as i64;
                        let len = m + 2 * kc;
                        buf.clear();
                        if s0 >= 0 {
                            buf.extend_from_slice(&y[s0 as usize..s0 as usize + len]);
                        } else {
                            buf.extend((0..len as i64).map(|t| at(y, s0 + t)));
                        }
                        bp.resize(m, 0.0);
                        fir_kernel(&buf, h, Sym::Even, &mut bp);
                        for t in 0..m {
                            y[i + t] = buf[kc + t] - 2.0 * bp[t];
                        }
                    } else {
                        for t in i..j {
                            let v = at(y, t as i64 - spl as i64);
                            y[t] = v;
                        }
                    }
                    i = j;
                }
            }
            let l = ext.len();
            self.flag_hist.copy_from_slice(&ext[l - hlen..]);
            self.ext = ext;
            if n >= hl {
                self.doc_hist.copy_from_slice(&x[n - hl..]);
            } else {
                self.doc_hist.rotate_left(n);
                let k = hl - n;
                self.doc_hist[k..].copy_from_slice(x);
            }
        }
    }
}

/// Audio-carrier trap of the player's video RF channel: the baseband part of
/// the readout (n = 0 term: sound carriers, EFM) reaches the FM demodulator
/// only at this residual level (real players use LC traps / steep high-pass
/// filters at 2.3/2.8 MHz; the short RF band-pass FIR cannot realise them).
const TRAP: f32 = 0.03;
const KB: f32 = (1.0 - TRAP) * 2.0 / std::f32::consts::PI;

/// Read one track (os samples at disc positions p0 + j*step) and accumulate
/// g · env · readout: video path into `out` (baseband trapped), the trapped
/// baseband into `bb` (out + bb = full readout, used by the sound receiver).
/// ((v0.8.127) every track's baseband goes to the sound receiver, the neighbours' too (critic):
/// off track their sound carriers are not 30 dB down — −20 dB at a quarter track, −8 dB at 0.4
/// — and the receiver's limiter and discriminator make the interference.)
#[allow(clippy::too_many_arguments)]
fn read_track(disc: &Disc, out: &mut [f32], bb: &mut [f32], p0: f64, step: f64, g: f32, envb: &mut Vec<f32>) {
    let n = out.len();
    let has_env = disc.defect_env(p0, step, envb, n);
    let env: &[f32] = if has_env { &envb[..n] } else { &[] };
    let len = disc.len;
    let (th, am) = (&disc.th, &disc.am);
    if step == 1.0 && p0 == p0.floor() {
        let i0 = (p0 as i64).rem_euclid(len as i64) as usize;
        if i0 + n <= len {
            read_int(out, bb, &disc.pv[i0..i0 + n], &am[i0..i0 + n], g, g, env);
            return;
        }
    } else {
        let ip = ffloor(p0);
        let f = p0 - ip;
        let df = step - 1.0;
        let fe = f + df * (n as f64 - 1.0);
        let i0 = (ip as i64).rem_euclid(len as i64) as usize;
        if (0.0..1.0).contains(&fe) && i0 + n < len {
            read_frac(out, bb, &th[i0..i0 + n + 1], &am[i0..i0 + n + 1], f as f32, df as f32, g, KB, env);
            return;
        }
    }
    // general path: index slips / ring wrap
    let li = len as i64;
    for j in 0..n {
        let p = p0 + step * j as f64;
        let ip = ffloor(p);
        let f = (p - ip) as f32;
        let i = (ip as i64).rem_euclid(li) as usize;
        let i1 = if i + 1 == len { 0 } else { i + 1 };
        let t = (th[i] as f32 + f * th[i1].wrapping_sub(th[i]) as f32) * (1.0 / 65536.0);
        let a = (am[i] as f32 + f * (am[i1] as f32 - am[i] as f32)) * (1.0 / A_SCALE);
        let e = if env.is_empty() { 1.0 } else { env[j] };
        let b = KB * a;
        out[j] += g * e * (pit(t, a) - b);
        bb[j] += g * e * b;
    }
}

simd_dispatch! {
    /// Integer-position track read (digital-TBC player: no time-base error):
    /// the readout values precomputed when the disc was cut.
    fn read_int(out: &mut [f32], bb: &mut [f32], pv: &[i16], am: &[i16], g: f32, ga: f32, env: &[f32]) {
        let gp = g * (1.0 / PV_SCALE);
        let ga = ga * (KB / A_SCALE);
        if env.is_empty() {
            for (((o, b), &p), &a) in out.iter_mut().zip(bb.iter_mut()).zip(pv).zip(am) {
                let ab = ga * a as f32;
                *o += gp * p as f32 - ab;
                *b += ab;
            }
        } else {
            for ((((o, b), &p), &a), &e) in out.iter_mut().zip(bb.iter_mut()).zip(pv).zip(am).zip(env) {
                let ab = e * ga * a as f32;
                *o += e * gp * p as f32 - ab;
                *b += ab;
            }
        }
    }
}

simd_dispatch! {
    /// Fractional-position track read (time-base error): exact FM phase
    /// interpolation θ = θ[i] + f·Δθ[i], linear for a.
    ///
    /// ((v0.8.128) The slices cut to the segment's length and the envelope's test out of the
    /// loop: it vectorises — the bounds checks and the per-sample test kept it scalar, half the
    /// stage's time with an analog time base (the owner's patch: 31 ms a frame against 16 with
    /// the digital TBC). Each sample's arithmetic is the same: the output identical.)
    fn read_frac(out: &mut [f32], bb: &mut [f32], th: &[u16], am: &[i16], f0: f32, df: f32, g: f32, kb: f32, env: &[f32]) {
        const S: f32 = 1.0 / 65536.0;
        const SA: f32 = 1.0 / A_SCALE;
        let n = out.len();
        let (out, bb) = (&mut out[..n], &mut bb[..n]);
        let (t0s, t1s) = (&th[..n], &th[1..n + 1]);
        let (a0s, a1s) = (&am[..n], &am[1..n + 1]);
        // (a macro, not a closure: a closure is not inlined into the target's version)
        macro_rules! one {
            ($j:expr, $e:expr) => {{
                let j = $j;
                let e = $e;
                let f = f0 + df * (j as i32) as f32;
                let t0 = t0s[j] as f32;
                let d = t1s[j].wrapping_sub(t0s[j]) as f32;
                let a0 = a0s[j] as f32;
                let a1 = a1s[j] as f32;
                let a = (a0 + f * (a1 - a0)) * SA;
                let b = kb * a;
                out[j] += e * (pit((t0 + f * d) * S, a) - b);
                bb[j] += e * b;
            }};
        }
        if env.is_empty() {
            for j in 0..n {
                one!(j, g);
            }
        } else {
            let env = &env[..n];
            for j in 0..n {
                one!(j, g * env[j]);
            }
        }
    }
}

simd_dispatch! {
    /// e[k] = |z[k]|^2 (a NaN sample gives f32::MAX: `min` drops the NaN).
    fn envelope(zr: &[f32], zi: &[f32], e: &mut [f32]) {
        for ((o, &r), &i) in e.iter_mut().zip(zr).zip(zi) {
            *o = f32::MAX.min(r * r + i * i);
        }
    }
}

simd_dispatch! {
    fn noise_add(zr: &mut [f32], zi: &mut [f32], nr: &[f32], ni: &[f32], s: f32) {
        for ((a, b), (&u, &v)) in zr.iter_mut().zip(zi.iter_mut()).zip(nr.iter().zip(ni)) {
            *a += s * u;
            *b += s * v;
        }
    }
}

simd_dispatch! {
    /// Fused integer read of the main track and two neighbours (gain 0: none), each with the
    /// sound trap: its baseband to `bb`. Sets `out` and `bb` (the segment's only read).
    fn read_multi(out: &mut [f32], bb: &mut [f32], p: [&[i16]; 3], a: [&[i16]; 3], g: [f32; 3]) {
        let n = out.len();
        let gp = g.map(|x| x * (1.0 / PV_SCALE));
        let ga = g.map(|x| x * (KB / A_SCALE));
        let (p0, p1, p2) = (&p[0][..n], &p[1][..n], &p[2][..n]);
        let (a0, a1, a2) = (&a[0][..n], &a[1][..n], &a[2][..n]);
        let bb = &mut bb[..n];
        for j in 0..n {
            let ab = ga[0] * a0[j] as f32 + ga[1] * a1[j] as f32 + ga[2] * a2[j] as f32;
            out[j] = gp[0] * p0[j] as f32 + gp[1] * p1[j] as f32 + gp[2] * p2[j] as f32 - ab;
            bb[j] = ab;
        }
    }
}

/// (v0.8.127) The carrier-to-noise ratio (dB in `CNR_BW`) at blanking where the MTF is `m` and
/// the velocity ratio v_clv / v is `vr`, for the setting `cnr_db` (at the nominal: MTF `m0`,
/// `vr` 1): the carrier goes with m², the disc's noise with m² · vr over the electronics' floor.
pub fn cnr_at(cnr_db: f64, m0: f64, m: f64, vr: f64) -> f64 {
    cnr_db + 10.0 * ((m * m) / (m0 * m0)).log10() - 10.0 * ((m * m * vr + ELEC) / (m0 * m0 + ELEC)).log10()
}

/// (v0.8.127) The chroma band's response: the subcarrier ± 1.0 MHz flat, a raised-cosine edge to
/// nothing beyond ± 1.6 MHz.
fn chroma_band(fsc: f64, f: f64) -> f64 {
    let d = (f - fsc).abs();
    if d < 1.0e6 {
        1.0
    } else if d < 1.6e6 {
        0.5 + 0.5 * (PI * (d - 1.0e6) / 0.6e6).cos()
    } else {
        0.0
    }
}

/// (v0.8.127) A linear-phase band-pass over the chroma (`chroma_band`; odd length, about 1.5
/// µs): `y − 2 · bp(y)` inverts a line's chroma and leaves its luma (the NTSC colour framing of a
/// still: each frame inverted once).
pub fn chroma_bp(std: &Standard) -> Vec<f32> {
    real_taps(|f| chroma_band(std.fsc, f), std.fs, ntaps(1.5e-6, std.fs, 1))
}

/// (v0.8.127) The PAL DOC's chroma band-pass: the same band as |H|² — H designed on its square
/// root, convolved with itself (zero phase, about 3 µs) — scaled to a peak just under 1, so its
/// response lies within [0, 1] at every frequency and `y − 2 · bp(y)` never gains. A dropout
/// longer than 2H substitutes lines that were substituted (the line 2H above, inverted, from
/// the output: the last good line repeated, its chroma in step every other time); through
/// `chroma_bp` the window's ripple (~0.7 %) grew ~1.5 % a pass: a tracking offset of 0.4, a
/// scan or the look-ahead's empty first turn blew the PAL picture up (to 10²⁴; found at the
/// knobs' extremes).
pub(super) fn doc_bp(std: &Standard) -> Vec<f32> {
    let h = real_taps(|f| chroma_band(std.fsc, f).sqrt(), std.fs, ntaps(1.5e-6, std.fs, 1));
    let n = h.len();
    let mut bp = vec![0f64; 2 * n - 1];
    for (i, &a) in h.iter().enumerate() {
        for (j, &b) in h.iter().enumerate() {
            bp[i + j] += a as f64 * b as f64;
        }
    }
    // the peak of H's zero-phase amplitude squared, on a grid far finer than the band's edges
    let c = (n / 2) as f64;
    let peak = (0..=8192)
        .map(|k| {
            let w = PI * k as f64 / 8192.0;
            let a: f64 = h.iter().enumerate().map(|(i, &x)| x as f64 * (w * (i as f64 - c)).cos()).sum();
            a * a
        })
        .fold(0.0f64, f64::max);
    let g = 1.0 / (peak * (1.0 + 1e-5));
    // (exactly symmetric: the FIR folds its taps)
    let m = bp.len();
    (0..m).map(|i| (0.5 * (bp[i] + bp[m - 1 - i]) * g) as f32).collect()
}
