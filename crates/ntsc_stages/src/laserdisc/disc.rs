//! Mastering (encoder) and the disc itself.
//!
//! MASTERING (input time base, base-rate sample u = disc time)
//!   composite ─ pre-emphasis ─ deviation clip ─ FM modulator ─▶ video carrier phase θ(t)
//!   audio L/R (48 kHz) ─ 75 µs pre-emphasis ─ FM modulators (2.3/2.8 MHz NTSC,
//!     0.68/1.07 MHz PAL, ±100 kHz) ─┐
//!   EFM digital audio (optional): run-length-limited (3T…11T) channel bits at
//!     4.3218 Mbit/s, low-passed to 1.75 MHz ─┤
//!                                            └▶ δ(t) = Σ (small carriers)
//!   The disc cutter's laser is switched by a HARD LIMITER on the summed
//!   signal cos θ + δ: the pit pattern is the two-level signal
//!   sign(cos θ + δ) — a pulse-width (duty-cycle) modulation of the video
//!   carrier by the audio/EFM signals. For a pulse train of width π + 2a,
//!   a = asin δ, the Fourier series is
//!       pit(t) = 2a/π + (4/π) cos(a) cos θ + Σ_{n≥2} (4/(nπ)) sin(n(π/2 + a)) cos nθ.
//!   The n = 0 term carries the audio carriers and EFM at baseband (that is
//!   how the player recovers them); cos(a) puts δ² products (2·f_a, f_R − f_L,
//!   EFM²) as AM sidebands around the video carrier — the characteristic
//!   LaserDisc intermodulation. Harmonics n ≥ 2 are not modelled. (v0.8.127) critic: n = 2's
//!   lower sidebands 2f_c − f_a (from 12.4 MHz, −28 dBc) do reach the player's RF band edge and,
//!   outward on CAV, the optics; but its upper ones (to 21 MHz) fold into the video band in the
//!   base-rate analytic filter — tried, they set a 44 dB floor on CAV's S/N that is the
//!   simulation's, not the disc's. n ≥ 3 would alias at the RF rate itself.
//!
//! THE DISC is a ring buffer indexed by disc time at the oversampled rate
//! (os × fs): θ as u16 fractional cycles, a = asin δ as i16, and the readout
//! value pit(θ, a) as i16 (used directly for integer-position reads). θ and
//! a are smooth, so the player can read them at any fractional position
//! (time-base error) without aliasing. The modulating video is interpolated
//! to the RF rate (Lanczos) before the FM: a zero-order hold would leave a
//! chroma image at fs − fsc whose FM sidebands fold into the RF band. Defects (dropouts, laser-rot specks, scratches) are
//! events stored with their disc position, so a still frame or a
//! neighbouring track shows the same defects again.

use crate::filt::*;
use ntsc_base::dsp::{Biquad, Rng};
use ntsc_base::stage::AUDIO_RATE;
use rayon::prelude::*;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// a (= asin δ) i16 scale.
pub const A_SCALE: f32 = 16384.0;
/// pit readout value i16 scale (|pit| < 1.44 for any a).
pub const PV_SCALE: f32 = 8192.0;
const K0: f32 = 2.0 / std::f32::consts::PI;
const K1: f32 = 4.0 / std::f32::consts::PI;

/// Optical readout of the pulse-width-modulated pit pattern (n = 0, 1 terms):
/// θ in cycles, a = asin δ.
#[inline(always)]
pub fn pit(th: f32, a: f32) -> f32 {
    let a2 = a * a;
    K0 * a + K1 * (1.0 - a2 * (0.5 - a2 * (1.0 / 24.0))) * cos2pi(th)
}

/// `x` within [lo, hi], a NaN giving `lo`: plain compares, which vectorise ((v0.8.127) `max` /
/// `min` with their NaN rules and the saturating `as` conversions kept the hot loops scalar).
#[inline(always)]
fn clampv(x: f32, lo: f32, hi: f32) -> f32 {
    let y = if x > lo { x } else { lo };
    if y < hi { y } else { hi }
}

/// f32 → i32, truncating like `as`, of a value its caller keeps finite and well inside i32
/// (the saturating `as` does not vectorise).
#[inline(always)]
fn to_i32(x: f32) -> i32 {
    debug_assert!(x.is_finite() && x.abs() < 2.1e9);
    // SAFETY: every caller clamps x to a finite range far inside i32's.
    unsafe { x.to_int_unchecked::<i32>() }
}

/// FM modulator: in place, the modulating voltage -> phase step per os
/// sample as 32-bit fixed point (2^32 = one cycle; stored as f32 bits);
/// returns the wrapping sum over the chunk. f32 is plenty: the carrier
/// (< 0.4 cycle/sample) is represented to ~1e-7 cycle/sample.
fn fm_incs(o: &mut [f32], f0: f32, kf: f32, vlo: f32, vhi: f32) -> u32 {
    fm_incs_k(o, f0, kf, vlo, vhi);
    o.iter().fold(0u32, |s, w| s.wrapping_add(w.to_bits()))
}

simd_dispatch! {
    fn fm_incs_k(o: &mut [f32], f0: f32, kf: f32, vlo: f32, vhi: f32) {
        for o in o.iter_mut() {
            // (the clip keeps it < 2^31)
            let w = to_i32(f0 + kf * clampv(*o, vlo, vhi)) as u32;
            *o = f32::from_bits(w);
        }
    }
}

simd_dispatch! {
    /// out[u] = Σ_k h[k] x[u + k]  (fractional-delay interpolator branch).
    fn frac_delay(x: &[f32], h: &[f32], out: &mut [f32]) {
        out.fill(0.0);
        for (k, &c) in h.iter().enumerate() {
            for (o, &v) in out.iter_mut().zip(&x[k..]) {
                *o += c * v;
            }
        }
    }
}

/// Interpolator taps (Lanczos-4, 8 taps) for each os phase q: output at
/// input time u - UP_DELAY + q/os from x[u .. u+8] (x = 7 history + input).
fn up_taps(os: usize) -> Vec<Vec<f32>> {
    let sinc = |x: f64| if x.abs() < 1e-12 { 1.0 } else { (PI * x).sin() / (PI * x) };
    (0..os)
        .map(|q| {
            let h: Vec<f64> = (0..UP_TAPS)
                .map(|k| {
                    let x = k as f64 - 3.0 - q as f64 / os as f64;
                    if x.abs() >= 4.0 { 0.0 } else { sinc(x) * sinc(x / 4.0) }
                })
                .collect();
            let s: f64 = h.iter().sum();
            h.iter().map(|v| (v / s) as f32).collect()
        })
        .collect()
}

simd_dispatch! {
    /// d[m] = amp (cos 2π(pl + il k) + cos 2π(pr + ir k)), k = k0 + m.
    fn carriers(d: &mut [f32], k0: f32, pl: f32, il: f32, pr: f32, ir: f32, amp: f32) {
        for (m, v) in d.iter_mut().enumerate() {
            let k = k0 + (m as i32) as f32;
            *v = amp * (cos2pi(pl + il * k) + cos2pi(pr + ir * k));
        }
    }
}

simd_dispatch! {
    /// a = asin δ and the readout value pit(θ, a), both quantised for the ring (|a| ≤ 0.644:
    /// ≤ 10543; |pit| < 1.44: < 11797 — inside i16).
    fn finish(d: &[f32], th: &[u16], am: &mut [i16], pv: &mut [i16]) {
        let n = d.len().min(th.len()).min(am.len()).min(pv.len());
        let (d, th, am, pv) = (&d[..n], &th[..n], &mut am[..n], &mut pv[..n]);
        for i in 0..n {
            let a = asin_small(d[i]);
            am[i] = to_i32(a * A_SCALE) as i16;
            pv[i] = to_i32(pit(th[i] as f32 * (1.0 / 65536.0), a) * PV_SCALE) as i16;
        }
    }
}
const EFM_BITS: usize = 19;
const UP_TAPS: usize = 8;
/// Mastering delay of the interpolator (base samples): disc time u holds input u - UP_DELAY.
pub const UP_DELAY: usize = 4;

#[derive(Clone, Copy, Debug)]
pub struct Event {
    /// Disc position (os samples) and length (os samples).
    pub start: f64,
    pub len: f64,
    /// Residual RF amplitude inside the defect (0 = total loss). A layer defect
    /// (the reflective layer missing / oxidised) leaves almost no modulated signal:
    /// a residual of a few % would still be ~25 dB above the RF noise and the FM
    /// demodulator would ride straight through it. A surface scratch is out of
    /// focus: it dims the beam only partly.
    pub depth: f32,
    /// (v0.8.127) The edges' ramp (os samples): the spot (~1 µm) crossing a layer
    /// defect's edge; the defocused beam's footprint (0.86 mm) crossing a scratch.
    pub ramp: f64,
}

/// (v0.8.127) Defects are things on the disc: track pitch (m), the read beam's footprint on the
/// surface (m: NA 0.5 through the 1.2 mm substrate, n 1.49 — 0.86 mm), the most tracks a defect
/// is cut into here.
pub const PITCH: f64 = 1.67e-6;
const FOOTPRINT: f64 = 0.86e-3;
const MAX_TRACKS: usize = 64;

/// Everything the mastering/defect generator needs for one strip.
pub struct WriteCfg {
    /// Analog audio carriers recorded / EFM recorded.
    pub analog_audio: bool,
    pub digital: bool,
    /// (v0.8.127) The analog sound CX-encoded.
    pub cx: bool,
    /// Random dropout rate (/s) and typical length (µs).
    pub drop_rate: f64,
    pub drop_len_us: f64,
    /// Laser rot 0..1.
    pub rot: f64,
    /// Radial scratches: count, width (µm).
    pub scratches: usize,
    pub scratch_um: f64,
    /// Revolution length (os samples) and linear velocity (m/s) at the play position.
    pub t_rev: f64,
    pub v_lin: f64,
    /// (v0.8.127) The nominal CLV velocity (m/s; the knobs' lengths and rates are at it) and
    /// the play position's radius (m).
    pub v_clv: f64,
    pub radius: f64,
}

pub struct Disc {
    /// Noise salt (the LaserDisc instance's): where the scratches are.
    pub salt: u64,
    pub os: usize,
    fs: f64,
    fs_os: f64,
    /// Ring length (os samples).
    pub len: usize,
    pub th: Vec<u16>,
    pub am: Vec<i16>,
    /// precomputed readout value pit(θ, a) * PV_SCALE (integer-position reads)
    pub pv: Vec<i16>,
    /// Disc time (os samples) written so far (exclusive end); i64::MIN = nothing.
    pub written: i64,
    /// first disc time written (os samples)
    pub first: i64,
    pub events: VecDeque<Event>,
    /// Longest event in the queue (os samples), for range queries.
    pub max_ev: f64,
    next: [f64; 3],
    rng: Rng,
    // ---- mastering
    pre: Iir1,
    /// Video FM: carrier (Hz) = f0 + kf * v, v clipped to [vlo, vhi].
    f0: f64,
    kf: f64,
    vlo: f32,
    vhi: f32,
    phase: u32,
    /// mastering clock wander (Hz)
    fwalk: f64,
    f_audio: [f64; 2],
    audio_dev: f64,
    aphase: [f64; 2],
    apre: [Biquad; 2],
    /// (v0.8.127) the CX encoders (L, R)
    cx: [super::cx::Cx; 2],
    /// last pre-emphasised audio sample: (global index, L/R value)
    alast: (i64, [f32; 2]),
    /// last programme-audio sample of the previous block (L, R)
    pub aprev: [f32; 2],
    /// Carrier amplitudes inside δ (relative to the video carrier = 1).
    pub amp_audio: f32,
    pub amp_efm: f32,
    efm: Vec<f32>,
    efm_seed: u64,
    // ---- scratch
    a: Vec<f32>,
    inc: Vec<f32>,
    up: Vec<Vec<f32>>,
    up_hist: Vec<f32>,
    ext: Vec<f32>,
}

/// splitmix64 hash -> uniform 0..1
fn hash01(mut z: u64) -> f64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    (z >> 11) as f64 / (1u64 << 53) as f64
}

/// (v0.8.127) The disc angle (0 … 1 of a revolution) radial scratch `s` lies at.
pub fn scratch_angle(s: usize, salt: u64) -> f64 {
    hash01(ntsc_base::dsp::salted(0x5C7A + s as u64 * 7919, salt))
}

/// Laser-rot map 0 … 1 at a disc position (os samples along the spiral, `t_rev` a revolution,
/// the play position's radius `r0`; `rot` how far it has gone): (v0.8.127) patches fixed on the
/// disc — round blobs 0.5–5 mm across (log-uniform) in 5 mm cells of the disc's plane, more
/// of them the worse the rot — and the oxidation creeping in from the edges, inner and outer
/// (critic: the old map's lobes repeated every 27–77 tracks and crawled through a CAV picture;
/// real rot is "transparent patches or small dots", "black circles … slowly grew larger",
/// starting "from either edge"). On a CAV disc a patch sits at the same place in the picture
/// for as many frames as it is tracks wide.
pub fn rot_map(pos: f64, t_rev: f64, r0: f64, rot: f64, salt: u64) -> f32 {
    let x = pos / t_rev;
    let r = r0 + x * PITCH;
    let phi = 2.0 * PI * x.rem_euclid(1.0);
    let (px, py) = (r * phi.cos(), r * phi.sin());
    const CELL: f64 = 5e-3;
    let (cx, cy) = ((px / CELL).floor() as i64, (py / CELL).floor() as i64);
    let mut m = 0f64;
    for i in -1..=1 {
        for j in -1..=1 {
            let (gx, gy) = (cx + i, cy + j);
            for b in 0..2u64 {
                let h = |k: u64| hash01(ntsc_base::dsp::salted((gx as u64).wrapping_mul(0x9E37_79B9) ^ (gy as u64).wrapping_mul(0x85EB_CA6B) ^ (b << 56) ^ k, salt));
                if h(1) >= rot {
                    continue;
                }
                let (bx, by) = ((gx as f64 + h(2)) * CELL, (gy as f64 + h(3)) * CELL);
                let rb = 0.25e-3 * 10f64.powf(h(4));
                let d = ((px - bx).powi(2) + (py - by).powi(2)).sqrt() / rb;
                // (solid to 0.7 of its radius, fading to the edge)
                let v = ((1.0 - d) / 0.3).clamp(0.0, 1.0);
                m = m.max(v * v * (3.0 - 2.0 * v));
            }
        }
    }
    let edge = ((-(r - 0.055) / 0.008).exp() + (-(0.145 - r) / 0.008).exp()) * rot;
    m.max(edge).min(1.0) as f32
}

/// asin(δ) for |δ| ≤ 0.6 (series to δ^7; error < 2e-4).
#[inline(always)]
fn asin_small(d: f32) -> f32 {
    let d = clampv(d, -0.6, 0.6);
    let d2 = d * d;
    d * (1.0 + d2 * (1.0 / 6.0 + d2 * (3.0 / 40.0 + d2 * (15.0 / 336.0))))
}

impl Disc {
    #[allow(clippy::too_many_arguments)]
    pub fn new(fs: f64, os: usize, len: usize, f_lin: (f64, f64), vclip: (f32, f32), emph: (f64, f64), f_audio: [f64; 2], audio_dev: f64, audio_tau: f64, amps: (f32, f32), seed: u64) -> Self {
        let pre = Iir1::shelf(1.0 / (2.0 * PI * emph.0), 1.0 / (2.0 * PI * emph.1), fs);
        // audio pre-emphasis (75 µs, upper corner ~21 kHz) at 48 kHz
        let fz = 1.0 / (2.0 * PI * audio_tau);
        // ((v0.8.127) critic: pre-warped — the plain bilinear map put the 21 kHz pole at 14.4 kHz,
        // +1 … +2.6 dB at 10 … 20 kHz; the 75 µs zero's place unchanged)
        let apre = [Biquad::lead_lag(fz, warp(21e3), AUDIO_RATE), Biquad::lead_lag(fz, warp(21e3), AUDIO_RATE)];
        Disc {
            os,
            fs,
            fs_os: fs * os as f64,
            len,
            th: vec![0; len],
            am: vec![0; len],
            pv: vec![0; len],
            written: i64::MIN,
            first: i64::MAX,
            events: VecDeque::new(),
            max_ev: 0.0,
            next: [f64::INFINITY; 3],
            rng: Rng(seed | 1),
            salt: 0,
            pre,
            f0: f_lin.0,
            kf: f_lin.1,
            vlo: vclip.0,
            vhi: vclip.1,
            phase: 0,
            fwalk: 0.0,
            f_audio,
            audio_dev,
            aphase: [0.0; 2],
            apre,
            cx: [super::cx::Cx::new(AUDIO_RATE), super::cx::Cx::new(AUDIO_RATE)],
            alast: (i64::MIN, [0.0; 2]),
            aprev: [0.0; 2],
            amp_audio: amps.0,
            amp_efm: amps.1,
            // ((v0.8.127) made when a disc first has it: 2^19 samples through a 41-tap filter,
            // ~40 ms at every rebuild of the module otherwise)
            efm: Vec::new(),
            efm_seed: seed ^ 0xEF,
            a: Vec::new(),
            inc: Vec::new(),
            up: up_taps(os),
            up_hist: vec![0.0; UP_TAPS - 1],
            ext: Vec::new(),
        }
    }

    /// Master one strip: x = composite (base rate) starting at disc time u0
    /// (base samples); `al`/`ar` = the programme audio of the same time span.
    /// `a0` = global index of al[0]/ar[0] in the 48 kHz programme-audio stream
    /// (audio sample k plays at time k / 48 kHz, video sample u at u / fs).
    pub fn write(&mut self, x: &[f32], u0: i64, al: &[f32], ar: &[f32], a0: i64, cfg: &WriteCfg) {
        let n = x.len();
        let os = self.os;
        let no = n * os;
        let fs_os = self.fs_os;
        // ---- video FM: pre-emphasis, interpolation to the RF rate, deviation
        // clip, phase accumulation. The modulating signal must be interpolated
        // properly: holding the frequency constant over a base-rate sample
        // (zero-order hold) leaves a chroma image at fs - fsc (≈ 13 MHz at
        // -10 dB) whose FM sideband folds into the RF band and beats.
        self.a.resize(n, 0.0);
        self.pre.run(x, &mut self.a);
        self.ext.clear();
        self.ext.extend_from_slice(&self.up_hist);
        self.ext.extend_from_slice(&self.a);
        let el = self.ext.len();
        self.up_hist.copy_from_slice(&self.ext[el - (UP_TAPS - 1)..]);
        // instantaneous frequency as a 32-bit fixed-point phase increment per
        // os sample (2^32 = one cycle): exact, wrapping phase accumulator
        let sc = 4294967296.0 / fs_os;
        // cutting-lathe clock / spindle wander (~1e-6): invisible in the
        // picture, but it makes the carrier phase of successive revolutions
        // random, as on real discs (identical frames are not phase-coherent
        // track to track, so track crossings in scan give noisy beats)
        self.fwalk = 0.95 * self.fwalk + 4.0 * self.rng.gauss() as f64;
        let (f0, kf, vlo, vhi) = (((self.f0 + self.fwalk) * sc) as f32, (self.kf * sc) as f32, self.vlo, self.vhi);
        self.inc.resize(no, 0.0);
        let sums: Vec<u32> = {
            let (ext, up) = (&self.ext, &self.up);
            self.inc
                .par_chunks_mut(CHUNK * os)
                .enumerate()
                .map(|(ci, o)| {
                    let c = ci * CHUNK;
                    let l = o.len() / os;
                    let mut t = vec![0f32; l];
                    // phase 0 is the input itself (delayed by UP_DELAY)
                    for (oo, &v) in o.chunks_exact_mut(os).zip(&ext[c + UP_DELAY - 1..c + UP_DELAY - 1 + l]) {
                        oo[0] = v;
                    }
                    for (q, h) in up.iter().enumerate().skip(1) {
                        frac_delay(&ext[c..c + l + UP_TAPS - 1], h, &mut t);
                        for (oo, &v) in o.chunks_exact_mut(os).zip(&t) {
                            oo[q] = v;
                        }
                    }
                    fm_incs(o, f0, kf, vlo, vhi)
                })
                .collect()
        };
        let mut offs = Vec::with_capacity(sums.len());
        let mut acc = self.phase;
        for s in &sums {
            offs.push(acc);
            acc = acc.wrapping_add(*s);
        }
        self.phase = acc;
        // ---- δ: audio FM carriers + EFM, then a = asin δ
        let na = al.len().min(ar.len()) as i64;
        // audio sample k covers base samples [ceil((k+1)/r), ceil((k+2)/r)), r = 48 kHz / fs:
        // piecewise-constant carrier frequency, mapped by absolute time (the
        // pipeline delivers 1601/1602 samples per NTSC frame)
        let r = AUDIO_RATE / self.fs;
        let ue = u0 + n as i64;
        // audio sample k is played one sample late, during [(k+1)/r, (k+2)/r):
        // the last video samples of a block can lie in the time of the next
        // block's first audio sample, which has not arrived yet
        let kg0 = (u0 as f64 * r + 1e-7).floor() as i64 - 1;
        let kg1 = ((ue - 1) as f64 * r + 1e-7).floor() as i64 - 1;
        let mut spans: Vec<(usize, [f64; 2], [f32; 2])> = Vec::with_capacity((kg1 - kg0 + 3) as usize);
        // One audio sample of margin at both ends: the fixed 1e-7 tolerance
        // does not cover the f64 rounding of u0·r at large u0, and kg0 could
        // then be one too high (the first span starting at b0 = 1, sample 0
        // uncovered). Spans outside the block come out empty and are skipped.
        for kg in kg0 - 1..=kg1 + 1 {
            let b0 = (((kg + 1) as f64 / r - 1e-7).ceil() as i64).max(u0) - u0;
            let b1 = (((kg + 2) as f64 / r - 1e-7).ceil() as i64).min(ue) - u0;
            if b1 <= b0 {
                continue;
            }
            // pre-emphasis runs once per audio sample (strips may split a sample)
            if kg > self.alast.0 {
                // (a sample just before this block: the previous block's last one)
                let j = (kg - a0).min(na - 1);
                for c in 0..2 {
                    let raw = if j < 0 {
                        self.aprev[c]
                    } else if c == 0 {
                        al[j as usize]
                    } else {
                        ar[j as usize]
                    };
                    // ((v0.8.127) CX-encoded first, when the disc has it; the encoder follows the
                    // programme either way, so switching it on brings no stale level)
                    let enc = self.cx[c].encode(raw);
                    let raw = if cfg.cx { enc } else { raw };
                    self.alast.1[c] = self.apre[c].tick(raw).clamp(-1.5, 1.5);
                }
                self.alast.0 = kg;
            }
            let mut incs = [0f32; 2];
            let mut ph = [0f64; 2];
            for c in 0..2 {
                let f = (self.f_audio[c] + self.audio_dev * self.alast.1[c] as f64) / fs_os;
                incs[c] = f as f32;
                ph[c] = self.aphase[c];
                self.aphase[c] += f * ((b1 - b0) as usize * os) as f64;
                self.aphase[c] -= ffloor(self.aphase[c]);
            }
            spans.push((b0 as usize, ph, incs));
        }
        let aa = if cfg.analog_audio { self.amp_audio } else { 0.0 };
        let ae = if cfg.digital { self.amp_efm } else { 0.0 };
        if cfg.digital && self.efm.is_empty() {
            self.efm = make_efm(self.fs, self.efm_seed);
        }
        let emask = (1usize << EFM_BITS) - 1;
        let efm = &self.efm;
        let ub = u0.rem_euclid(1 << EFM_BITS) as usize;
        let inv_os = 1.0 / os as f32;
        // ---- (v0.8.127) the phase, δ, a and the readout straight into the ring, a chunk at a
        // time (it was cut into temporary buffers and copied: the copies were 5 % of the stage)
        let p0 = u0 * os as i64;
        let i0 = p0.rem_euclid(self.len as i64) as usize;
        let co = CHUNK * os;
        let jobs: Vec<_> = ring_chunks(&mut self.th, i0, no, co).into_iter().zip(ring_chunks(&mut self.am, i0, no, co)).zip(ring_chunks(&mut self.pv, i0, no, co)).collect();
        {
            let inc = &self.inc;
            jobs.into_par_iter().enumerate().for_each(|(ci, (((t1, t2), (a1, a2)), (v1, v2)))| {
                let c0 = ci * CHUNK;
                let lx = t1.len();
                let l = lx + t2.len();
                let nb = l / os;
                // the phase (wrapping fixed point) from the chunk's offset (the two parts one
                // after the other: a chained iterator kept the loop from vectorising)
                let mut p = offs[ci];
                let ic = &inc[c0 * os..c0 * os + l];
                for (t, d) in t1.iter_mut().zip(&ic[..lx]) {
                    *t = (p >> 16) as u16;
                    p = p.wrapping_add(d.to_bits());
                }
                for (t, d) in t2.iter_mut().zip(&ic[lx..]) {
                    *t = (p >> 16) as u16;
                    p = p.wrapping_add(d.to_bits());
                }
                let mut d = vec![0f32; l];
                if aa != 0.0 {
                    let mut j = spans.partition_point(|s| s.0 <= c0).max(1) - 1;
                    let mut k = 0usize;
                    while k < nb {
                        let s_end = if j + 1 < spans.len() { spans[j + 1].0 } else { n };
                        let end = (s_end - c0).min(nb);
                        let (s0, ph, incs) = spans[j];
                        // phases relative to the span start (f32 is exact enough within a span)
                        // (saturating: the first span starts at 0, see above)
                        let kk0 = (os * (c0 + k).saturating_sub(s0)) as f32;
                        carriers(&mut d[k * os..end * os], kk0, ph[0] as f32, incs[0], ph[1] as f32, incs[1], aa);
                        k = end;
                        j += 1;
                    }
                }
                if ae != 0.0 {
                    for uu in 0..nb {
                        let gu = ub + c0 + uu;
                        let e0 = efm[gu & emask];
                        let e1 = efm[(gu + 1) & emask];
                        for q in 0..os {
                            d[uu * os + q] += ae * (e0 + q as f32 * inv_os * (e1 - e0));
                        }
                    }
                }
                finish(&d[..lx], t1, a1, v1);
                finish(&d[lx..], t2, a2, v2);
            });
        }
        let p1 = p0 + no as i64;
        self.make_events(p0, p1, cfg);
        if self.written == i64::MIN {
            self.first = p0;
        }
        self.written = p1;
    }

    /// (v0.8.127) The programme sound of a block not cut (a CAV still): the CX encoders follow
    /// it, as they would on the master tape going on.
    pub fn cx_idle(&mut self, al: &[f32], ar: &[f32]) {
        for &v in al {
            self.cx[0].encode(v);
        }
        for &v in ar {
            self.cx[1].encode(v);
        }
    }

    /// A defect put on the disc by hand (os samples; the spot's edge ramp), for the tests.
    #[cfg(test)]
    pub fn push_defect(&mut self, start: f64, len: f64, depth: f32) {
        let ramp = 1e-6 / 10.37 * self.fs_os;
        let e = Event { start, len, depth, ramp };
        self.max_ev = self.max_ev.max(len + 2.0 * ramp);
        let i = self.events.partition_point(|x| x.start < start);
        self.events.insert(i, e);
    }

    /// Oldest disc position still in the ring (os samples).
    pub fn oldest(&self) -> i64 {
        if self.written == i64::MIN {
            i64::MAX
        } else {
            (self.written - self.len as i64).max(self.first)
        }
    }

    /// Defects for the newly cut disc range [p0, p1) (os samples).
    /// (v0.8.127) A layer defect is a thing on the disc (critic): its size s (µm) is the
    /// knob's length at the nominal velocity, its duration s / v, its edges 1 µm / v, and it lies
    /// across s / 1.67 µm tracks (at most 64) — cut on as many revolutions, each crossing its
    /// chord: on a CAV disc the same place in the picture for as many frames. The knob's rate is
    /// the dropouts seen a second at the nominal velocity: defects are made that much rarer
    /// (by their mean track count) and come v / v_clv as often.
    fn make_events(&mut self, p0: i64, p1: i64, cfg: &WriteCfg) {
        let (a, b) = (p0 as f64, p1 as f64);
        let rot = cfg.rot.clamp(0.0, 1.0);
        let v = cfg.v_lin.max(1.0);
        let vr = v / cfg.v_clv.max(1.0);
        // (os samples a metre of track, here)
        let per_m = self.fs_os / v;
        let edge = 1e-6 * per_m;
        let mut new: Vec<Event> = Vec::new();
        // a defect of size s (m) at `pos`: one event a track it lies across
        let cut = |new: &mut Vec<Event>, pos: f64, s: f64, depth: f32| {
            let n = ((s / PITCH).round() as usize).clamp(1, MAX_TRACKS);
            for k in 0..n {
                let c = if n == 1 { 1.0 } else { (1.0 - (2.0 * (k as f64 + 0.5) / n as f64 - 1.0).powi(2)).sqrt() };
                let l = s * c * per_m;
                let mid = pos + k as f64 * cfg.t_rev;
                new.push(Event { start: mid - 0.5 * l, len: l, depth, ramp: edge });
            }
        };
        // the mean track count of the random dropouts' sizes (typical lm: 85 % around it ×
        // 10^±0.5, 15 % 3 – 30 × it)
        let lm = cfg.drop_len_us * 1e-6 * cfg.v_clv * (1.0 + 4.0 * rot);
        let mean_tr = {
            let tr = |s: f64| (s / PITCH).round().clamp(1.0, MAX_TRACKS as f64);
            let k = 64;
            (0..k).map(|i| (i as f64 + 0.5) / k as f64).map(|u| 0.85 * tr(lm * 10f64.powf(u - 0.5)) + 0.15 * tr(3.0 * lm * 10f64.powf(u))).sum::<f64>() / k as f64
        };
        // three Poisson classes: random dropouts, laser-rot specks ("sparkles"),
        // laser-rot growing dropouts. Rates per os sample.
        let rates = [cfg.drop_rate * vr / mean_tr / self.fs_os, 30000.0 * rot * rot * 1.25 * vr / self.fs_os, 500.0 * rot * rot * vr / self.fs_os];
        for (c, &rate) in rates.iter().enumerate() {
            if rate <= 0.0 {
                self.next[c] = f64::INFINITY;
                continue;
            }
            if !self.next[c].is_finite() || self.next[c] < a - self.fs_os || self.next[c] > b + 10.0 / rate {
                self.next[c] = a - (self.rng.uniform() as f64).max(1e-9).ln() / rate;
            }
            while self.next[c] < b {
                let pos = self.next[c];
                self.next[c] += -(self.rng.uniform() as f64).max(1e-9).ln() / rate;
                let r1 = self.rng.uniform() as f64;
                let r2 = self.rng.uniform() as f64;
                let r3 = self.rng.uniform();
                match c {
                    0 => {
                        let s = if r1 < 0.85 { lm * 10f64.powf(r2 - 0.5) } else { lm * 3.0 * 10f64.powf(r2) };
                        cut(&mut new, pos, s, 0.004 * r3);
                    }
                    1 => {
                        // thinning by the patch map: specks concentrate in the rotten patches
                        let bm = rot_map(pos, cfg.t_rev, cfg.radius, rot, self.salt) as f64;
                        if r1 * 1.25 < 0.25 + bm {
                            let s = 0.08e-6 * cfg.v_clv * 10f64.powf(r2);
                            cut(&mut new, pos, s, 0.02 * r3);
                        }
                    }
                    _ => {
                        let bm = rot_map(pos, cfg.t_rev, cfg.radius, rot, self.salt) as f64;
                        if r1 < bm {
                            let s = 3e-6 * cfg.v_clv * 15f64.powf(r2) * (1.0 + 4.0 * rot);
                            cut(&mut new, pos, s, 0.006 * r3);
                        }
                    }
                }
            }
        }
        // radial scratches: each crosses every track once per revolution at a fixed disc angle
        // (CAV: a fixed place in the picture). (v0.8.127) On the surface, 1.2 mm above the pits:
        // out of focus (critic) — it takes the share A it covers of the beam's 0.86 mm footprint,
        // the light through twice: (1 − 0.9 A)²; the dip lasts (0.86 mm + w) / v, its edges the
        // footprint crossing it; its depth varies smoothly along it (over ~300 tracks). A 150 µm
        // scratch dims the RF 3 dB, no dropout; the DOC's −12 dB needs ~0.35 mm.
        if cfg.scratches > 0 && cfg.t_rev > 0.0 {
            let w = cfg.scratch_um * 1e-6;
            let a0 = (w / FOOTPRINT).min(1.0);
            for s in 0..cfg.scratches {
                let alpha = scratch_angle(s, self.salt);
                let k0 = (a / cfg.t_rev - alpha).ceil() as i64;
                let k1 = (b / cfg.t_rev - alpha).ceil() as i64;
                for k in k0..k1 {
                    // (smooth along the scratch: hashed knots 300 tracks apart, interpolated)
                    let q = k as f64 / 300.0;
                    let (q0, fq) = (q.floor() as i64, q - q.floor());
                    let kn = |j: i64| hash01((j as u64).wrapping_mul(0x9E37) ^ (s as u64) << 40 ^ self.salt);
                    let sm = kn(q0) + (kn(q0 + 1) - kn(q0)) * (0.5 - 0.5 * (PI * fq).cos());
                    let aa = (a0 * (0.4 + 1.2 * sm)).min(1.0);
                    let depth = ((1.0 - 0.9 * aa) * (1.0 - 0.9 * aa)) as f32;
                    // (the footprint D over the scratch w: the covered share rises over min(w, D),
                    // holds over |D − w|, falls: D + w in all)
                    let c = (k as f64 + alpha) * cfg.t_rev;
                    let l = (FOOTPRINT - w).abs() * per_m;
                    let ramp = w.min(FOOTPRINT) * per_m;
                    new.push(Event { start: c - 0.5 * l, len: l, depth, ramp });
                }
            }
        }
        if !new.is_empty() {
            new.sort_by(|x, y| x.start.partial_cmp(&y.start).unwrap());
            let unsorted = self.events.back().is_some_and(|e| e.start > new[0].start);
            for e in new {
                self.max_ev = self.max_ev.max(e.len + 2.0 * e.ramp);
                self.events.push_back(e);
            }
            if unsorted {
                self.events.make_contiguous().sort_by(|x, y| x.start.partial_cmp(&y.start).unwrap());
            }
        }
        let keep = (p1 - self.len as i64) as f64 - self.max_ev;
        while self.events.front().is_some_and(|e| e.start < keep) {
            self.events.pop_front();
        }
        if self.events.is_empty() {
            self.max_ev = 0.0;
        }
    }

    /// Any defect within [p0, p0 + len] (os samples)?
    pub fn has_defect(&self, p0: f64, len: f64) -> bool {
        if self.events.is_empty() {
            return false;
        }
        // (`max_ev`: the longest event with both ramps — an event starting before `lo` ends
        // before p0; the events are sorted by start, a ramp at most `max_ev`)
        let lo = p0 - self.max_ev;
        let mut i = self.events.partition_point(|e| e.start < lo);
        while let Some(e) = self.events.get(i) {
            if e.start - self.max_ev > p0 + len {
                return false;
            }
            if e.start - e.ramp <= p0 + len && e.start + e.len + e.ramp >= p0 {
                return true;
            }
            i += 1;
        }
        false
    }

    /// Fill `env` (RF amplitude factor, 1 = intact) for positions
    /// p0 + j*step, j = 0..env.len(). Returns false (env untouched) when no
    /// defect touches the range.
    pub fn defect_env(&self, p0: f64, step: f64, env: &mut Vec<f32>, n: usize) -> bool {
        if self.events.is_empty() {
            return false;
        }
        let p1 = p0 + step * n as f64;
        let lo = p0 - self.max_ev;
        let mut i = self.events.partition_point(|e| e.start < lo);
        let mut any = false;
        while let Some(e) = self.events.get(i) {
            if e.start - self.max_ev > p1 {
                break;
            }
            i += 1;
            let ramp = e.ramp.max(1e-9);
            let (es, ee) = (e.start - ramp, e.start + e.len + ramp);
            if es > p1 {
                continue;
            }
            if ee < p0 {
                continue;
            }
            if !any {
                env.clear();
                env.resize(n, 1.0);
                any = true;
            }
            let j0 = (((es - p0) / step).floor().max(0.0)) as usize;
            let j1 = (((ee - p0) / step).ceil().max(0.0) as usize).min(n);
            for (j, v) in env.iter_mut().enumerate().take(j1).skip(j0) {
                let p = p0 + step * j as f64;
                let a = ((p - es) / ramp).min((ee - p) / ramp).clamp(0.0, 1.0) as f32;
                *v = v.min(1.0 - (1.0 - e.depth) * a);
            }
        }
        any
    }
}

/// EFM-like digital-audio channel signal (base rate, cyclic table): random
/// run lengths 3T..11T at 4.3218 Mbit/s (geometric-ish distribution as in
/// real EFM), area-sampled, then low-passed to 1.75 MHz like the LaserDisc
/// EFM recording filter.
fn make_efm(fs: f64, seed: u64) -> Vec<f32> {
    let n = 1usize << EFM_BITS;
    let tb = fs / 4.3218e6;
    let mut rng = Rng(seed | 1);
    let mut raw = vec![0f32; n];
    let mut t = 0.0f64; // time of the next transition (samples)
    let mut level = 1.0f32;
    let mut k = 0usize;
    while k < n {
        // run length 3..11 bits, P ∝ 0.72^(L-3)
        let mut l = 3;
        while l < 11 && rng.uniform() < 0.72 {
            l += 1;
        }
        let t1 = t + l as f64 * tb;
        while k < n && (k as f64 + 1.0) <= t1 {
            let a = (t - k as f64).clamp(0.0, 1.0); // part of sample k before t (old level)
            raw[k] = if a > 0.0 { -level * a as f32 + level * (1.0 - a as f32) } else { level };
            k += 1;
        }
        t = t1;
        level = -level;
    }
    let h = lp_taps(1.75e6, fs, 41);
    let m = h.len() / 2;
    let lp: Vec<f32> = (0..n).map(|i| h.iter().enumerate().map(|(j, &c)| c * raw[(i + n + j - m) % n]).sum::<f32>()).collect();
    // ((v0.8.127) the EFM's pre-emphasis (Immink et al., JAES 1984): 23 dB more below ~30 kHz,
    // falling 6 dB an octave to 500 kHz, flat above — a first-order shelf, zero 500 kHz, pole
    // 30 kHz; run twice round the periodic table to settle. Then the level: rms 1/√2, a sine
    // of amplitude 1's (× `amp_efm`: −22 dB re the video carrier, as Immink gives it).)
    let mut sh = Iir1::shelf(500e3, 30e3, fs);
    let mut y = vec![0f32; n];
    for _ in 0..2 {
        sh.run(&lp, &mut y);
    }
    let mean = y.iter().map(|&v| v as f64).sum::<f64>() / n as f64;
    let rms = (y.iter().map(|&v| (v as f64 - mean).powi(2)).sum::<f64>() / n as f64).sqrt();
    let k = (std::f64::consts::FRAC_1_SQRT_2 / rms.max(1e-9)) as f32;
    y.iter().map(|&v| (v - mean as f32) * k).collect()
}

/// (v0.8.127) The ring's slices a strip of `no` samples from ring index `i0` is cut into, a
/// chunk of `c` samples each: (the part before the ring's end, the part after it — empty but
/// for the chunk across the end).
fn ring_chunks<T>(ring: &mut [T], i0: usize, no: usize, c: usize) -> Vec<(&mut [T], &mut [T])> {
    let n1 = no.min(ring.len() - i0);
    let (head, tail) = ring.split_at_mut(i0);
    let (mut a, mut b) = (&mut tail[..n1], &mut head[..no - n1]);
    let mut out = Vec::with_capacity(no.div_ceil(c.max(1)));
    let mut o = 0;
    while o < no {
        let cl = c.min(no - o);
        let ta = cl.min(a.len());
        let (x, ra) = std::mem::take(&mut a).split_at_mut(ta);
        let (y, rb) = std::mem::take(&mut b).split_at_mut(cl - ta);
        (a, b) = (ra, rb);
        out.push((x, y));
        o += cl;
    }
    out
}

/// (v0.8.127) A corner frequency pre-warped for a bilinear design at 48 kHz.
fn warp(f: f64) -> f64 {
    AUDIO_RATE / PI * (PI * f / AUDIO_RATE).tan()
}
