//! Cable TV plant (CATV): headend modulator (+ scrambler) → trunk/feeder
//! amplifier cascade → subscriber set-top converter (+ descrambler).
//!
//! This stage is an ALTERNATIVE RF PATH to `rf` (it contains its own
//! modulator and demodulator); it models a multi-channel analog cable system
//! as seen by ONE subscriber channel. Everything between the two composite
//! ends is simulated in COMPLEX BASEBAND at the video rate `fs`, centred on
//! this channel's vision carrier (same conventions as `rf.rs`: envelope 1.0 =
//! peak (sync-tip) carrier, VSB / Nyquist-IF filters, IF gain 2 in the flat
//! region so the detected video has unity gain).
//!
//! ## Headend
//! * VSB AM modulator, negative modulation (positive for SECAM-L), depth
//!   `depth_pct` (87.5 % nominal: sync tip 1.0, blanking 0.75, white 0.125).
//! * Scrambling (`scramble`):
//!   - **Gated sync suppression** (Jerrold/Scientific-Atlanta style): during
//!     the horizontal blanking interval of every line that starts with an
//!     H-sync pulse (the equalising / broad-pulse lines are left alone) the
//!     RF carrier is
//!     attenuated by 6 or 10 dB ("dynamic": 6/10 dB chosen per field). The
//!     sync tips then sit at a grey level, so an ordinary receiver cannot find
//!     H sync and the picture tears. The restoration timing is carried as an
//!     **AM tag on the sound carrier** (a pulse coincident with the gate).
//!   - **SSAVI** (Zenith): H-sync pulses of the picture lines are removed at
//!     baseband (replaced by blanking) and the active video of keyed fields is
//!     inverted; the vertical interval keeps its sync (timing reference).
//!   - `invert` adds active-video inversion (around mid grey) keyed per field
//!     or per line by a pseudo-random key (also usable alone, "Oak"-style).
//!     The burst is not inverted, so inverted lines also show complementary
//!     hues, as on real scrambled channels.
//! * Headend modulator noise floor (`cnr_he_db`).
//!
//! ## Trunk / feeder plant (cascade of `amps` identical, unity-gain-spaced
//! amplifiers, each run at `out_dbmv` per channel)
//! * Thermal noise: CNR of one amp = (out − gain) + 59.2 − NF − 10·log(B/4 MHz)
//!   (−59.2 dBmV = kTB in 4 MHz / 75 Ω); the cascade degrades it by
//!   10·log N; total CNR adds the headend noise.
//! * Distortion of the channel lineup (`channels`, 35–110), referenced to one
//!   amp at 44 dBmV / 77 channels (`ctb_ref_dbc`, `cso_ref_dbc`,
//!   `xmod_ref_db`):
//!   - CTB: +2 dB per dB of output level, +20·log N (voltage addition in a
//!     cascade), +20·log(M/77) (beat count ∝ M²).
//!   - CSO: +1 dB/dB, +15·log N, +10·log(M/77) (beat count ∝ M).
//!   - XMOD: +2 dB/dB, +20·log N, +20·log(M/77).
//! * In-channel result, synthesised physically as clusters of CW beats added
//!   to the RF (each cluster: 8–128 tones with random phases, small
//!   random frequency offsets, slow drift and slow amplitude fluctuation):
//!   (The CSO offsets below are the 6 MHz plans'; 7 MHz rasters put them at
//!   ±0.25 MHz, 8 MHz ones at ±0.75 MHz: `update_clusters`.)
//!   - STD plan: CTB within ±≈30 kHz of the vision carrier (the FCC 12.5/25
//!     kHz aeronautical offsets + modulator tolerances) → slowly moving
//!     horizontal "windshield-wiper"/herringbone bands; CSO clusters at
//!     ±1.25 MHz → fine diagonal lines, and at ±0.75 MHz from the two
//!     channels off the comb (5 and 6) alone, `CSO_075_DB` under them (the
//!     lower ones are mostly removed by the receiver's Nyquist slope, as in
//!     reality).
//!   - IRC (phase-locked comb, carriers 6n+1.25 MHz): CTB zero-beats on the
//!     carrier (invisible), CSO exactly at ±1.25 MHz (static pattern).
//!   - HRC (comb at 6n MHz): CTB and CSO both zero-beat (invisible).
//!   The clusters are synthesised at fs/64 (tone sum, SoA rotators) and
//!   linearly interpolated + mixed to their centre at fs.
//! * XMOD: other channels' modulation (dominated by their carrier peaks: the
//!   sync pulses; peak white in positive modulation) transferred onto our
//!   carrier through amplifier gain compression.
//!   The interferer is a delayed, slowly drifting copy of this signal's own
//!   sync envelope (an unlocked channel) → faint moving horizontal bar
//!   (its vertical sync) and vertical bar (its H sync).
//! * Hum modulation from power-passing amplifiers (`hum_pct` p-p per amp,
//!   × N): carrier AM at the mains frequency (60 Hz 525-line, 50 Hz 625-line)
//!   with 30 % second harmonic → slow dark/bright bars.
//! * Cable tilt (`tilt_db` across one channel width) and micro-reflections
//!   (two echoes, ns–µs, dBc; carrier phase = −2π·f_RF·τ with the channel's
//!   RF frequency `rf_mhz`) → in-channel response ripple, ghosts/ringing.
//! * Ingress (`ingress_n` off-air/shortwave AM carriers at random in-band
//!   offsets, `ingress_dbc` each) → beat patterns.
//!
//! ## Set-top converter
//! * LO fine-tuning error (`tune_khz`) and LO phase noise (`pn_deg` rms, low-
//!   pass spectrum of bandwidth `pn_bw_khz`).
//! * IF with Nyquist slope (as rf.rs), envelope or synchronous (PLL) detector
//!   (with a frequency aid while unlocked, as a PLL demodulator's AFC: it
//!   catches the whole fine-tuning range),
//!   keyed (back porch, default: works on sync-less SSAVI lines) or peak
//!   (sync tip) AGC; output composite at nominal levels.
//! * Descrambler (`descrambler`): detects the sound-carrier tag (sound IF
//!   envelope + noise, threshold detector; timing jitter and missed tags
//!   emerge at low CNR) and switches the IF gain back up during the gate;
//!   re-inverts keyed lines/fields and re-inserts SSAVI sync pulses (line-
//!   locked, `desc_skew_ns` timing error). Without it: tearing, rolling,
//!   inverted fields — produced by the receiver's own sync separator.
//!
//! ## Implementation notes
//! * Everything LTI in the vision path (VSB × tilt × micro-reflections ×
//!   IF(f+Δtune)) is folded into ONE complex FIR (509 taps, Tukey window so
//!   echoes up to 5 µs keep their level) run by FFT overlap-save. Envelope
//!   multipliers (scrambling gate, XMOD, hum) act on the real envelope
//!   before it; beats/ingress are added after it with the scalar IF gain at
//!   their frequency, thermal noise from an IF-shaped noise table; the LO
//!   error is a rotation after it (exact for
//!   the tuning offset, a narrow-band approximation for phase noise).
//! * The aural carrier is not added to the vision IF (ideal sound trap). The
//!   programme audio (`block.audio`, L / R) goes over it on its own path
//!   (`catv_sound.rs`, v0.8.115): BTSC stereo or mono FM (SECAM-L: AM) at
//!   `snd_db`, the plant's tilt, echoes, hum and C/N on it, intercarrier or
//!   quasi-split sound against the vision carrier as the IF passes it
//!   (`sound_if`), the BTSC decoder; it comes out ≈ 2.6 ms later. The scrambling
//!   tag on that carrier is simulated per line, below.
//! * Net vision delay is exactly one line (padded), like `rf`.
//! * Neutral defaults (1 amp at 34 dBmV, no scrambling, no impairments
//!   switched on) give a clean picture (CNR ≈ 61 dB, CTB ≈ −92 dBc).
//!
//! * The distortion references (`ctb_ref_dbc`, `cso_ref_dbc`, `xmod_ref_db`, per amplifier at
//!   44 dBmV, 77 channels) are taken as the time-averaged levels with modulated carriers (as
//!   76.605 measures them, and as the beats are drawn: the cluster's power). Hybrid datasheets
//!   quote unmodulated (CW) carriers, which read worse (by how much depends on the programme:
//!   not modelled): e.g. the Philips BGD502 (550 MHz power doubler) CTB −65, CSO −62, XMOD −68
//!   dB max at 44 dBmV, 77 channels flat.
//!
//! Known limits: the CSO offsets follow the standard's channel raster (6, 7
//! or 8 MHz, the usual carrier offset in it); the plans' locking (IRC, HRC)
//! is the North American idea applied to any raster; the AM tag is simulated per line in a short
//! window around the gate (not as a continuous sound carrier); SECAM-L
//! positive modulation works but its scramblers (Discret line shifting) are
//! not modelled.

use ntsc_base::dsp::{rc_step, Rng};
use ntsc_base::stage::{Block, Ctx, Param, ParamSet, Stage};
use ntsc_base::standard::{Pulse, Standard};
use rayon::prelude::*;
use rustfft::{num_complex::Complex32, Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

#[path = "catv_sound.rs"]
mod sound;

const PCH: usize = 16 * 1024;
const FFT_N: usize = 4096;
/// Combined (VSB · plant · IF) filter length.
const COMB_TAPS: usize = 509;
const IF_TAPS: usize = 255;
const NOISE_LEN: usize = 1 << 18;
/// Synchronous-detector PLL update block (as rf.rs; 16 halves the cost but
/// the extra block of loop delay prevents pull-in beyond ≈100 kHz).
const PLL_B: usize = 8;
const AGC_B: usize = 8;
/// LO-rotation block (samples).
const LO_B: usize = 16;
/// Beat-cluster decimation (fs/64 ≈ 224 / 277 kHz): clusters span ±≈30 kHz,
/// so the linear-interpolation images stay ≥ 33 dB below the cluster.
const DEC: usize = 64;
/// Max micro-reflection delay (s).
const MAX_REFL: f64 = 5e-6;
/// Below this level (dBc / dB, after the set-top's IF) a distortion product is not synthesised:
/// beats become visible at about −57 dBc (CSO) and −53 dBc (CTB); at −70 dBc a beat is 0.05 IRE
/// (v0.8.114: was −80).
const SKIP_DB: f64 = -70.0;
/// Tag: depth of the sound-carrier AM pulse, detector bandwidth, window.
const TAG_DEPTH: f32 = 0.5;
const TAG_BW: f64 = 1.0e6;
const TAG_W: usize = 24;
/// Headend gate / inversion edge rise times (10–90 %).
const GATE_RISE: f64 = 0.2e-6;
const INV_RISE: f64 = 0.1e-6;

/// (the names short enough for the panel's lines; "dynamic": 6 or 10 dB chosen a field; SSAVI:
/// the picture lines' H sync removed and keyed fields inverted)
const SCRAMBLE: &[&str] = &["Off", "Gated sync −6 dB", "Gated sync −10 dB", "Gated sync 6/10 dB", "SSAVI"];
const INVERT: &[&str] = &["Off", "Per field (keyed)", "Per line (keyed)"];
const PLANS: &[&str] = &["STD (standard)", "IRC (incrementally related)", "HRC (harmonically related)"];
const DETECTORS: &[&str] = &["Envelope (diode)", "Synchronous (PLL)"];
/// (v0.8.115) The headend's sound: BTSC stereo where the standard has it (NTSC-M, PAL-M), else
/// mono; or a mono modulator. The set-top's sound IF: intercarrier (the aural carrier beaten
/// against the vision carrier itself) or quasi-split (against a loop-filtered vision carrier).
const SOUND: &[&str] = &["Auto (BTSC stereo on M)", "Mono"];
const SOUND_IF: &[&str] = &["Intercarrier", "Quasi-split (QSS)"];
const AGC_MODES: &[&str] = &["Peak (sync tip)", "Keyed (back porch)", "Off (fixed gain)"];

// ---------------------------------------------------------------------------
// Small kernels (copied from rf.rs, which keeps them private)
// ---------------------------------------------------------------------------

/// sin(2π x), x in cycles (|x| < 2^22), vectorisable polynomial.
#[inline(always)]
fn sin_cyc(x: f32) -> f32 {
    const M: f32 = 12_582_912.0;
    let r = x - ((x + M) - M);
    let h = 2.0 * r.clamp(-0.25, 0.25) - r;
    let a = h * std::f32::consts::TAU;
    let a2 = a * a;
    a * (0.999_996_6 + a2 * (-0.166_648_24 + a2 * (0.008_306_29 - a2 * 0.000_183_63)))
}

#[inline(always)]
fn sincos_poly(x: f32) -> (f32, f32) {
    (sin_cyc(x + 0.25), sin_cyc(x))
}

#[inline]
fn frac64(x: f64) -> f64 {
    let f = x - (x as i64) as f64;
    if f < 0.0 {
        f + 1.0
    } else {
        f
    }
}

/// Phase step from a to b in cycles (−½ … ½): atan2(Im(b·a*), Re(b·a*)) / 2π (|err| ≈ 1e-4
/// rad; as satellite.rs).
#[inline(always)]
fn dphi(ar: f32, ai: f32, br: f32, bi: f32) -> f32 {
    use std::f32::consts::{FRAC_PI_2, PI};
    let (y, x) = (ar * bi - ai * br, ar * br + ai * bi);
    let (ax, ay) = (x.abs(), y.abs());
    let a = ax.min(ay) / ax.max(ay).max(1e-30);
    let s = a * a;
    let r = ((-0.046_496_47 * s + 0.159_314_22) * s - 0.327_622_76) * s * a + a;
    let r = if ay > ax { FRAC_PI_2 - r } else { r };
    let r = if x < 0.0 { PI - r } else { r };
    r.copysign(y) * (0.5 * std::f32::consts::FRAC_1_PI)
}

/// splitmix64 hash → deterministic scrambler keys.
#[inline]
fn hash64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

#[inline]
fn taper(x: f64, a: f64, b: f64) -> f64 {
    if x <= a {
        0.0
    } else if x >= b {
        1.0
    } else {
        0.5 - 0.5 * (PI * (x - a) / (b - a)).cos()
    }
}

/// Headend VSB filter (re vision carrier).
fn vsb_response(s: &Standard, f: f64) -> f64 {
    let lo = s.vsb_lower;
    let hi = s.rf_video_bw;
    taper(f, -lo - 0.5e6, -lo) * (1.0 - taper(f, hi, hi + 0.3e6))
}

/// Set-top IF response (re vision carrier): Nyquist slope, flat video,
/// sound shelf, finite rejection floor; gain 2 in the flat region.
fn if_response(s: &Standard, f: f64) -> f64 {
    let n = s.vsb_lower.min(0.75e6);
    let so = s.sound_offset;
    let shelf = 0.1;
    let t0 = (so - 0.6e6).max(0.5 * (s.rf_video_bw + so) - 0.3e6);
    let t1 = so - 0.2e6;
    let t2 = so + 0.2e6;
    let t3 = so + 0.55e6;
    let h = if f < -n {
        0.0
    } else if f < n {
        0.5 + 0.5 * f / n
    } else if f < t1 {
        1.0 - (1.0 - shelf) * taper(f, t0, t1)
    } else if f < t2 {
        shelf
    } else {
        shelf * (1.0 - taper(f, t2, t3))
    };
    2.0 * h.max(0.003)
}

/// Complex FIR from a complex frequency response (windowed IFFT), Tukey
/// window (flat middle half) so long echoes keep their level.
fn design_tukey(resp: impl Fn(f64) -> (f64, f64), fs: f64, taps: usize) -> (Vec<f32>, Vec<f32>) {
    let n = 8192usize;
    let mut buf: Vec<rustfft::num_complex::Complex<f64>> = (0..n)
        .map(|k| {
            let f = if k < n / 2 { k as f64 } else { k as f64 - n as f64 } * fs / n as f64;
            let (r, i) = resp(f);
            rustfft::num_complex::Complex::new(r, i)
        })
        .collect();
    FftPlanner::new().plan_fft_inverse(n).process(&mut buf);
    let m = taps / 2;
    let (mut re, mut im) = (Vec::with_capacity(taps), Vec::with_capacity(taps));
    for i in 0..taps {
        let k = (i as isize - m as isize).rem_euclid(n as isize) as usize;
        let x = (i as f64 - m as f64).abs() / m as f64; // 0 centre .. 1 ends
        let w = if x <= 0.5 { 1.0 } else { 0.5 + 0.5 * (PI * (x - 0.5) / 0.5).cos() };
        re.push((buf[k].re / n as f64 * w) as f32);
        im.push((buf[k].im / n as f64 * w) as f32);
    }
    (re, im)
}

/// Overlap-save FFT convolution (complex taps), real input:
/// `ext = [taps-1 history | body]`, output = body length, delay (taps-1)/2.
struct FftConv {
    n: usize,
    taps: usize,
    hop: usize,
    spec: Vec<Complex32>,
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    scratch_len: usize,
}

impl FftConv {
    fn new(hr: &[f32], hi: &[f32], n: usize) -> Self {
        let taps = hr.len();
        let mut planner = FftPlanner::<f32>::new();
        let fwd = planner.plan_fft_forward(n);
        let inv = planner.plan_fft_inverse(n);
        let mut spec = vec![Complex32::new(0.0, 0.0); n];
        for k in 0..taps {
            spec[k] = Complex32::new(hr[k] / n as f32, hi[k] / n as f32);
        }
        fwd.process(&mut spec);
        let scratch_len = fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len());
        FftConv { n, taps, hop: n - (taps - 1), spec, fwd, inv, scratch_len }
    }
    /// `noise` is added to each hop as it is written (`add_noise`, the hop still in cache;
    /// v0.8.114: was a pass of its own). (Two real hops in one forward FFT, parted by the
    /// spectrum's symmetry, was tried: three FFTs for two hops, no faster here — the FFTs are
    /// rustfft's AVX ones, the loops round them cost as much as the FFT saved.)
    fn run(&self, er: &[f32], or: &mut [f32], oi: &mut [f32], noise: Option<&Noise>) {
        let m = self.taps - 1;
        let (n, hop, len) = (self.n, self.hop, er.len());
        let zero = Complex32::new(0.0, 0.0);
        or.par_chunks_mut(hop).zip(oi.par_chunks_mut(hop)).enumerate().for_each_init(
            || (vec![zero; n], vec![zero; self.scratch_len]),
            |(buf, scr), (c, (r, i))| {
                let s = c * hop;
                let avail = (len - s).min(n);
                for k in 0..avail {
                    buf[k] = Complex32::new(er[s + k], 0.0);
                }
                buf[avail..].fill(zero);
                self.fwd.process_with_scratch(buf, scr);
                for (b, h) in buf.iter_mut().zip(&self.spec) {
                    *b *= *h;
                }
                self.inv.process_with_scratch(buf, scr);
                for k in 0..r.len() {
                    r[k] = buf[m + k].re;
                    i[k] = buf[m + k].im;
                }
                if let Some(nz) = noise {
                    add_noise(nz, s, r, i);
                }
            },
        );
    }
}

/// Thermal noise for the filter's output: the IF-shaped table, a random place in it a line,
/// × sigma.
struct Noise<'a> {
    nr: &'a [f32],
    ni: &'a [f32],
    offsets: &'a [usize],
    spl: usize,
    sigma: f32,
}

/// Adds the noise to the samples of `r`, `i` that start at `g0` of the frame.
fn add_noise(nz: &Noise, g0: usize, r: &mut [f32], i: &mut [f32]) {
    let mut k = 0;
    while k < r.len() {
        let g = g0 + k;
        let (l, pos) = (g / nz.spl, g % nz.spl);
        let len = (nz.spl - pos).min(r.len() - k);
        let mut t = (nz.offsets[l] + pos) % NOISE_LEN;
        let (rr, ii) = (&mut r[k..k + len], &mut i[k..k + len]);
        let mut j = 0;
        while j < len {
            let run = (len - j).min(NOISE_LEN - t);
            let (nr, ni) = (&nz.nr[t..t + run], &nz.ni[t..t + run]);
            for q in 0..run {
                rr[j + q] += nz.sigma * nr[q];
                ii[j + q] += nz.sigma * ni[q];
            }
            j += run;
            t = 0;
        }
        k += len;
    }
}

// ---------------------------------------------------------------------------
// Beat / ingress clusters
// ---------------------------------------------------------------------------

/// One CW component of a cluster (offset from the cluster centre).
#[derive(Clone, Copy)]
struct Tone {
    /// Static offset (Hz), drift amplitude (× the drift parameter, Hz),
    /// drift rate (Hz), drift phase.
    f0: f64,
    da: f64,
    dr: f64,
    dp: f64,
    /// Relative amplitude (cluster normalised to unit total power), slow
    /// amplitude fluctuation rate (Hz) and phase.
    a0: f32,
    ar: f64,
    ap: f64,
}

/// A group of tones around centre `fc`, synthesised at fs/DEC as a complex
/// envelope and mixed up to `fc` at fs (linear interpolation).
struct Cluster {
    fc: f64,
    tones: Vec<Tone>,
    /// Tone phases (cycles) valid at decimated index `jv`.
    phase: Vec<f64>,
    jv: i64,
    /// Envelope samples for decimated indices env_j0 .. env_j0+len.
    er: Vec<f32>,
    ei: Vec<f32>,
    env_j0: i64,
    /// AM noise modulation (ingress): depth, one-pole coeff, state, rng.
    am_depth: f32,
    am_a: f32,
    am_y: f32,
    rng: Rng,
    /// Mixer tables: e^{j2π fc k/fs} and k·e^{...}/DEC for k in 0..DEC.
    tr: Vec<f32>,
    ti: Vec<f32>,
    ktr: Vec<f32>,
    kti: Vec<f32>,
    /// Linear amplitude this frame (incl. IF gain); 0 = inactive.
    gain: f32,
}

impl Cluster {
    fn new(fc: f64, tones: Vec<Tone>, fs: f64, seed: u64) -> Self {
        let mut rng = Rng(seed | 1);
        let k = tones.len().div_ceil(8) * 8;
        let mut tones = tones;
        while tones.len() < k {
            tones.push(Tone { f0: 0.0, da: 0.0, dr: 0.0, dp: 0.0, a0: 0.0, ar: 0.0, ap: 0.0 });
        }
        let p: f64 = tones.iter().map(|t| (t.a0 as f64).powi(2)).sum::<f64>().max(1e-30);
        for t in tones.iter_mut() {
            t.a0 = (t.a0 as f64 / p.sqrt()) as f32;
        }
        let phase = tones.iter().map(|_| rng.uniform() as f64).collect();
        let mut tr = Vec::with_capacity(DEC);
        let mut ti = Vec::with_capacity(DEC);
        let mut ktr = Vec::with_capacity(DEC);
        let mut kti = Vec::with_capacity(DEC);
        for k in 0..DEC {
            let a = 2.0 * PI * fc * k as f64 / fs;
            let (s, c) = a.sin_cos();
            tr.push(c as f32);
            ti.push(s as f32);
            ktr.push((c * k as f64 / DEC as f64) as f32);
            kti.push((s * k as f64 / DEC as f64) as f32);
        }
        Cluster {
            fc,
            tones,
            phase,
            jv: i64::MIN,
            er: Vec::new(),
            ei: Vec::new(),
            env_j0: 0,
            am_depth: 0.0,
            am_a: 0.0,
            am_y: 0.0,
            rng,
            tr,
            ti,
            ktr,
            kti,
            gain: 0.0,
        }
    }

    /// Synthesise the envelope for the frame [v0, v0+n) (time `t` s).
    fn generate(&mut self, v0: u64, n: usize, t: f64, fs: f64, drift_hz: f64) {
        let d = DEC as i64;
        let ja = (v0 / DEC as u64) as i64;
        let jb = ((v0 + n as u64 - 1) / DEC as u64) as i64 + 1;
        let cnt = (jb - ja + 1) as usize;
        let k = self.tones.len();
        // per-tone frequency (cycles per decimated sample) and amplitude
        let mut f = vec![0f64; k];
        let mut a = vec![0f32; k];
        for (i, tn) in self.tones.iter().enumerate() {
            let fo = tn.f0 + tn.da * drift_hz * (2.0 * PI * tn.dr * t + tn.dp).sin();
            f[i] = fo * d as f64 / fs;
            a[i] = tn.a0 * (1.0 + 0.3 * (2.0 * PI * tn.ar * t + tn.ap).sin()) as f32;
        }
        if self.jv != i64::MIN && self.jv != ja {
            for i in 0..k {
                self.phase[i] = frac64(self.phase[i] + f[i] * (ja - self.jv) as f64);
            }
        }
        self.jv = ja;
        self.er.resize(cnt, 0.0);
        self.ei.resize(cnt, 0.0);
        self.env_j0 = ja;
        const GC: usize = 1024;
        let ph = &self.phase;
        self.er.par_chunks_mut(GC).zip(self.ei.par_chunks_mut(GC)).enumerate().for_each(|(c, (or, oi))| {
            let j0 = (c * GC) as f64;
            let mut pr = vec![0f32; k];
            let mut pi = vec![0f32; k];
            let mut sr = vec![0f32; k];
            let mut si = vec![0f32; k];
            for i in 0..k {
                let (s, co) = (2.0 * PI * frac64(ph[i] + f[i] * j0)).sin_cos();
                pr[i] = a[i] * co as f32;
                pi[i] = a[i] * s as f32;
                let (s, co) = (2.0 * PI * f[i]).sin_cos();
                sr[i] = co as f32;
                si[i] = s as f32;
            }
            for (yr, yi) in or.iter_mut().zip(oi.iter_mut()) {
                let (mut ar, mut ai) = ([0f32; 8], [0f32; 8]);
                for ((((r, im), c), s), _) in pr
                    .chunks_exact_mut(8)
                    .zip(pi.chunks_exact_mut(8))
                    .zip(sr.chunks_exact(8))
                    .zip(si.chunks_exact(8))
                    .zip(0..)
                {
                    for l in 0..8 {
                        ar[l] += r[l];
                        ai[l] += im[l];
                        let t = r[l] * c[l] - im[l] * s[l];
                        im[l] = r[l] * s[l] + im[l] * c[l];
                        r[l] = t;
                    }
                }
                *yr = ar.iter().sum();
                *yi = ai.iter().sum();
            }
        });
        // AM noise (ingress programme modulation), sequential
        if self.am_depth > 0.0 {
            let (dpt, aa) = (self.am_depth, self.am_a);
            let g = (aa / (2.0 - aa)).sqrt().recip() * 0.5;
            for j in 0..cnt {
                self.am_y += aa * (g * self.rng.gauss() - self.am_y);
                let m = (1.0 + dpt * self.am_y.clamp(-1.0, 1.0)).max(0.0);
                self.er[j] *= m;
                self.ei[j] *= m;
            }
        }
        // phase at the next frame's first decimated index
        let jn = ((v0 + n as u64) / DEC as u64) as i64;
        for i in 0..k {
            self.phase[i] = frac64(self.phase[i] + f[i] * (jn - ja) as f64);
        }
        self.jv = jn;
    }
}

/// Add all active clusters to z (frame starting at absolute sample v0).
fn mix_clusters(cl: &[&Cluster], v0: u64, fs: f64, zr: &mut [f32], zi: &mut [f32]) {
    zr.par_chunks_mut(PCH).zip(zi.par_chunks_mut(PCH)).enumerate().for_each(|(c, (r, i))| {
        let o = c * PCH;
        for cs in cl {
            let g = cs.gain;
            let cps = cs.fc / fs;
            let step = 2.0 * PI * frac64(cps * DEC as f64);
            let (ss, sc) = step.sin_cos();
            let mut p = 0usize;
            // exact rotator at the first segment, recurrence after
            let a0 = v0 + o as u64;
            let j_first = a0 / DEC as u64;
            let (s0, c0) = (2.0 * PI * frac64((j_first * DEC as u64) as f64 * cps)).sin_cos();
            let (mut rr, mut ri) = (c0, s0);
            while p < r.len() {
                let a = v0 + (o + p) as u64;
                let j = a / DEC as u64;
                let k0 = (a % DEC as u64) as usize;
                let len = (DEC - k0).min(r.len() - p);
                let e = (j as i64 - cs.env_j0) as usize;
                let (e0r, e0i, e1r, e1i) = (cs.er[e], cs.ei[e], cs.er[e + 1], cs.ei[e + 1]);
                let (rrf, rif) = (rr as f32 * g, ri as f32 * g);
                let ar = e0r * rrf - e0i * rif;
                let ai = e0r * rif + e0i * rrf;
                let (dr, di) = (e1r - e0r, e1i - e0i);
                let br = dr * rrf - di * rif;
                let bi = dr * rif + di * rrf;
                let (tr, ti) = (&cs.tr[k0..k0 + len], &cs.ti[k0..k0 + len]);
                let (kr, ki) = (&cs.ktr[k0..k0 + len], &cs.kti[k0..k0 + len]);
                let (yr, yi) = (&mut r[p..p + len], &mut i[p..p + len]);
                for q in 0..len {
                    yr[q] += ar * tr[q] - ai * ti[q] + br * kr[q] - bi * ki[q];
                    yi[q] += ar * ti[q] + ai * tr[q] + br * ki[q] + bi * kr[q];
                }
                p += len;
                let t = rr * sc - ri * ss;
                ri = rr * ss + ri * sc;
                rr = t;
            }
        }
    });
}

/// The synchronous detector's carrier loop: NCO phase and frequency (cycles, cycles a block),
/// the magnitude estimate, the last phase error; the lock indicator (the smoothed
/// i/(|i| + |q|) of the de-rotated carrier: ≈ 1 locked, ≈ 0 beating), whether it is hunting
/// (the frequency aid on), the aid's smoothed residual frequency and the last de-rotated block.
#[derive(Clone, Copy)]
struct Pll {
    theta: f32,
    omega: f32,
    mag: f32,
    pe: f32,
    lock: f32,
    hunt: bool,
    fd: f32,
    last: (f32, f32),
}

impl Default for Pll {
    fn default() -> Self {
        Pll { theta: 0.0, omega: 0.0, mag: 1.0, pe: 0.0, lock: 0.0, hunt: true, fd: 0.0, last: (0.0, 0.0) }
    }
}

/// The detector's frequency aid (as a PLL vision demodulator's AFC / frequency detector: the
/// type-2 loop alone pulls in only about ±120 kHz here, its pull-in force falling as 1/Δf and
/// its loop delay; real PLL demodulators catch about ±1 MHz): while the lock indicator is
/// under `LOCK_OFF` until it passes `LOCK_ON`, the residual frequency (the de-rotated
/// carrier's phase step a block, smoothed over `1/FD_A` blocks) steers the NCO by `FD_K` of
/// it a block. The lock indicator follows over 1/`LOCK_A` blocks (0.3 ms).
const LOCK_A: f32 = 0.002;
const LOCK_ON: f32 = 0.7;
const LOCK_OFF: f32 = 0.35;
const FD_A: f32 = 1.0 / 16.0;
const FD_K: f32 = 1.0 / 64.0;
/// Locked, the loop updates once every this many blocks (2.2 µs; ωn 18 kHz).
const LOCKED_B: usize = 4;
/// The CSO clusters ±0.75 MHz from the vision carrier (STD plan) under the ±1.25 MHz ones:
/// only the two channels off the 6 MHz comb (5 and 6, 2 MHz up) make them, about two beats
/// against the 15–35 sum products at +1.25 MHz of a mid-to-high channel (10·log(2/25)),
/// and their count does not grow with the lineup.
const CSO_075_DB: f64 = 12.0;

/// Per-line headend scrambling decisions.
#[derive(Clone, Copy, Default)]
struct LineKey {
    /// Carrier ratio during the H-blanking gate (1 = not suppressed).
    sup: f32,
    inv: bool,
    ssavi: bool,
}

// ---------------------------------------------------------------------------
// The plant's figures (the stage's levels; the panel shows them)
// ---------------------------------------------------------------------------

/// The channel's figures at the subscriber, from the knobs (dB; distortion in dBc, negative).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Figures {
    /// Each amplifier's input (dBmV): its output less the span loss before it.
    pub amp_in: f64,
    /// Carrier-to-noise: the cascade's thermal noise, the headend's, both.
    pub cnr_plant: f64,
    pub cnr_he: f64,
    pub cnr: f64,
    /// Composite triple beat, composite second order (the ±1.25 MHz clusters on the 6 MHz
    /// plans), cross modulation.
    pub ctb: f64,
    pub cso: f64,
    pub xmod: f64,
    /// Hum modulation, peak to peak (fraction of the carrier).
    pub hum: f64,
}

/// The figures with the amplifiers run at `out_dbmv` (the panel's operating window draws them
/// over the level range): unity-gain spacing (each amplifier's gain makes up the span before
/// it), N identical amplifiers.
/// - thermal C/N of one amplifier: input + 59.2 − NF − 10·log(B/4 MHz) (−59.2 dBmV: kTB in
///   4 MHz across 75 Ω), the cascade −10·log N, the headend's added as power;
/// - CTB +2 dB a dB of level, +20·log N (voltage addition), +20·log(M/77) (beats ∝ M²);
/// - CSO +1 dB/dB, +15·log N, +10·log(M/77);
/// - XMOD +2 dB/dB, +20·log N, +20·log(M/77);
/// - hum: each power-passing amplifier's, adding in phase (× N).
pub fn figures_at(p: &ParamSet, s: &Standard, out_dbmv: f64) -> Figures {
    let na = p.get("amps").round().max(1.0) as f64;
    let mch = p.get("channels").round() as f64;
    let amp_in = out_dbmv - p.get("amp_gain_db") as f64;
    let cnr_amp = amp_in + 59.2 - p.get("nf_db") as f64 - 10.0 * (s.rf_video_bw / 4.0e6).log10();
    let cnr_plant = cnr_amp - 10.0 * na.log10();
    let cnr_he = p.get("cnr_he_db") as f64;
    let cnr = -10.0 * (10f64.powf(-cnr_plant / 10.0) + 10f64.powf(-cnr_he / 10.0)).log10();
    let dl = out_dbmv - 44.0;
    let mr = (mch / 77.0).log10();
    Figures {
        amp_in,
        cnr_plant,
        cnr_he,
        cnr,
        ctb: p.get("ctb_ref_dbc") as f64 + 2.0 * dl + 20.0 * na.log10() + 20.0 * mr,
        cso: p.get("cso_ref_dbc") as f64 + dl + 15.0 * na.log10() + 10.0 * mr,
        xmod: p.get("xmod_ref_db") as f64 + 2.0 * dl + 20.0 * na.log10() + 20.0 * mr,
        hum: p.get("hum_pct") as f64 * 0.01 * na,
    }
}

/// The figures at the amplifiers' set output level.
pub fn figures(p: &ParamSet, s: &Standard) -> Figures {
    figures_at(p, s, p.get("out_dbmv") as f64)
}

/// The modulator's carrier envelope (1 = peak carrier) for video `v` (V) at modulation depth
/// `depth` (0.875 nominal), as the headend makes it.
pub fn envelope(s: &Standard, depth: f32, v: f32) -> f32 {
    let (a, g) = Catv::nominal_map(s, depth);
    a + g * v
}

/// Where the second-order beats fall (MHz from the vision carrier, the sum products'; the
/// differences' at minus that) for the standard's channel raster and the plan (`plan` index:
/// HRC zero-beats): see `Catv::update_clusters`.
pub fn cso_offset(s: &Standard, plan: usize) -> f64 {
    let raster = s.channel_width;
    if plan == 2 {
        return 0.0;
    }
    let phi = if raster < 6.5e6 {
        1.25e6
    } else if raster < 7.5e6 {
        0.25e6
    } else {
        7.25e6
    };
    let x = phi % raster;
    if x > raster / 2.0 {
        x - raster
    } else {
        x
    }
}

/// The level (dB re the carrier) of the CSO clusters ±0.75 MHz from the carrier on the 6 MHz
/// STD plan (channels 5 and 6), None elsewhere.
pub fn cso_075(f: &Figures, s: &Standard, plan: usize, channels: f64) -> Option<f64> {
    (s.channel_width < 6.5e6 && plan == 0).then(|| f.cso - 10.0 * (channels / 77.0).log10() - CSO_075_DB)
}

/// The vision path's gain (linear, re the carrier's) at `f` Hz from the vision carrier:
/// headend VSB filter × in-channel tilt × micro-reflections (the plant), and with `set_top`
/// the set-top's IF at its fine-tuning error, as the stage's filter (`update_filter`).
pub fn response(p: &ParamSet, s: &Standard, f: f64, set_top: bool) -> f64 {
    let tilt = p.get("tilt_db") as f64;
    let frf = p.get("rf_mhz") as f64 * 1e6;
    let mut g = vsb_response(s, f) * 10f64.powf(tilt * f / s.channel_width / 20.0);
    let (mut pr, mut pi) = (1.0, 0.0);
    for (ns, db) in [(p.get("refl1_ns"), p.get("refl1_dbc")), (p.get("refl2_ns"), p.get("refl2_dbc"))] {
        if db > -79.9 {
            let tau = (ns as f64 * 1e-9).min(MAX_REFL);
            let a = 10f64.powf(db as f64 / 20.0);
            let ph = -2.0 * PI * frac64((frf + f) * tau);
            pr += a * ph.cos();
            pi += a * ph.sin();
        }
    }
    g *= (pr * pr + pi * pi).sqrt();
    if set_top {
        g *= if_response(s, f + p.get("tune_khz") as f64 * 1e3) / 2.0;
    }
    g
}

// ---------------------------------------------------------------------------
// The stage
// ---------------------------------------------------------------------------

pub struct Catv {
    p: ParamSet,
    std: Standard,
    built: bool,
    n: usize,
    rng: Rng,
    seed: u64,
    /// Noise salt (`Stage::set_salt`).
    salt: u64,
    a_off: f32,
    a_gain: f32,
    /// Combined VSB · plant · IF filter and its cache key.
    comb: Option<FftConv>,
    comb_key: Vec<f32>,
    d_c: usize,
    ext: Vec<f32>,
    z_r: Vec<f32>,
    z_i: Vec<f32>,
    det: Vec<f32>,
    /// The noise table at the fine tuning `noise_tune` (Hz; NaN: none yet), and the one it is
    /// turned from (built at no tuning error).
    noise_r: Vec<f32>,
    noise_tune: f64,
    noise_i: Vec<f32>,
    noise_r0: Vec<f32>,
    noise_i0: Vec<f32>,
    offsets: Vec<usize>,
    /// Beat clusters and their cache key (plan, channels, ingress count, raster in kHz).
    clusters: Vec<(u8, Cluster)>,
    cl_key: (usize, usize, usize, usize),
    /// XMOD interferer sync envelope, previous and current frame.
    m_prev: Vec<f32>,
    m_cur: Vec<f32>,
    /// Line table info.
    hsync_line: Vec<bool>,
    pic_line: Vec<bool>,
    /// Per-line windows (input line coordinates): gate over [-spl, spl),
    /// active-video inversion window, SSAVI sync-removal window.
    w_gate: Vec<f32>,
    w_inv: Vec<f32>,
    w_ssr: Vec<f32>,
    /// Descrambler templates (output coordinates, with skew): inversion
    /// window and sync pulse shape; cache key = skew.
    d_inv: Vec<f32>,
    d_sync: Vec<f32>,
    d_skew: f32,
    keys: Vec<LineKey>,
    gate0: f64,
    gate1: f64,
    tag_shape: Vec<f32>,
    tag_nom: f32,
    pll: Pll,
    agc_level: f32,
    /// Keyed-AGC blanking-level estimate.
    agc_key: f32,
    gains: Vec<f32>,
    out_hist: Vec<f32>,
    pb_r: Vec<f32>,
    pb_i: Vec<f32>,
    pb_th: Vec<f32>,
    pb_om: Vec<f32>,
    pn_y: f32,
    lo_c: Vec<f32>,
    lo_s: Vec<f32>,
    lo_wc: Vec<f32>,
    lo_ws: Vec<f32>,
    vid_count: u64,
    /// (v0.8.115) The sound path (made by the first frame after a build) and the vision
    /// carrier it is beaten against.
    snd: Option<sound::Sound>,
    vref: Vec<(f32, f32)>,
    vref_z: Vec<(f32, f32)>,
}

impl Catv {
    pub fn new(std: &Standard) -> Self {
        let he = "Headend";
        let pl = "Plant";
        let it = "Interference";
        let st = "Set-top";
        let v = vec![
            Param::choice("scramble", "Scrambling", SCRAMBLE, 0).in_group(he),
            Param::choice("invert", "Video inversion", INVERT, 0).in_group(he),
            Param::float("depth_pct", "Modulation depth", 70.0, 100.0, 87.5, "%").in_group(he),
            Param::choice("sound", "Sound (modulator)", SOUND, 0).in_group(he),
            Param::float("snd_db", "Aural carrier level (carries the tag)", -25.0, -6.0, -15.0, "dB").in_group(he),
            Param::float("cnr_he_db", "Headend modulator CNR", 40.0, 80.0, 65.0, "dB").in_group(he),
            Param::int("amps", "Amplifiers in cascade", 1, 64, 1).in_group(pl),
            Param::float("out_dbmv", "Amplifier output level (per channel)", 24.0, 54.0, 34.0, "dBmV").in_group(pl),
            Param::float("amp_gain_db", "Amplifier gain (= span loss)", 10.0, 34.0, 22.0, "dB").in_group(pl),
            Param::float("nf_db", "Amplifier noise figure", 4.0, 16.0, 8.0, "dB").in_group(pl),
            Param::float("tilt_db", "In-channel tilt (across channel)", -6.0, 6.0, 0.0, "dB").in_group(pl),
            Param::log("refl1_ns", "Micro-reflection 1 delay", 10.0, 5000.0, 300.0, "ns").in_group(pl),
            Param::float("refl1_dbc", "Micro-reflection 1 level (−80 = off)", -80.0, -6.0, -80.0, "dBc").in_group(pl),
            Param::log("refl2_ns", "Micro-reflection 2 delay", 10.0, 5000.0, 1200.0, "ns").in_group(pl),
            Param::float("refl2_dbc", "Micro-reflection 2 level (−80 = off)", -80.0, -6.0, -80.0, "dBc").in_group(pl),
            Param::float("rf_mhz", "Channel RF frequency (echo phase)", 50.0, 1000.0, 211.25, "MHz").in_group(pl),
            Param::int("channels", "Channels in lineup", 35, 110, 77).in_group(it),
            Param::choice("plan", "Channel plan", PLANS, 0).in_group(it),
            Param::float("ctb_ref_dbc", "CTB per amp @44 dBmV, 77 ch", -100.0, -40.0, -72.0, "dBc").in_group(it),
            Param::float("cso_ref_dbc", "CSO per amp @44 dBmV, 77 ch", -100.0, -40.0, -74.0, "dBc").in_group(it),
            Param::float("xmod_ref_db", "XMOD per amp @44 dBmV, 77 ch", -100.0, -30.0, -70.0, "dB").in_group(it),
            Param::float("xmod_drift", "XMOD interferer drift", -60.0, 60.0, 0.3, "lines/s").in_group(it),
            Param::float("beat_drift_hz", "Beat frequency drift", 0.0, 3000.0, 300.0, "Hz").in_group(it),
            Param::float("hum_pct", "Hum modulation per power-passing amp (p-p)", 0.0, 5.0, 0.0, "%").in_group(it),
            Param::int("ingress_n", "Ingress carriers", 0, 8, 0).in_group(it),
            Param::float("ingress_dbc", "Ingress carrier level", -80.0, -10.0, -50.0, "dBc").in_group(it),
            Param::toggle("descrambler", "Descrambler (authorised)", true).in_group(st),
            Param::float("desc_skew_ns", "Descrambler timing error", -500.0, 500.0, 0.0, "ns").in_group(st),
            Param::float("tune_khz", "Fine-tuning error (+ = up the IF curve)", -500.0, 500.0, 0.0, "kHz").in_group(st),
            Param::float("pn_deg", "LO phase noise (rms)", 0.0, 30.0, 0.0, "°").in_group(st),
            Param::log("pn_bw_khz", "LO phase-noise bandwidth", 0.1, 100.0, 5.0, "kHz").in_group(st),
            Param::choice("detector", "Vision detector", DETECTORS, 1).in_group(st),
            Param::choice("sound_if", "Sound IF", SOUND_IF, 0).in_group(st),
            Param::choice("agc", "AGC", AGC_MODES, 1).in_group(st),
            Param::log("agc_attack_ms", "AGC attack", 0.005, 10.0, 0.02, "ms").in_group(st),
            Param::log("agc_release_ms", "AGC release", 1.0, 1000.0, 50.0, "ms").in_group(st),
        ];
        let mut s = Catv {
            p: ParamSet::new(v),
            std: std.clone(),
            built: false,
            n: 0,
            rng: Rng(0xCA7F_00D5_1234_5679),
            seed: 0x5EED_CA7F,
            salt: 0,
            a_off: 0.0,
            a_gain: 0.0,
            comb: None,
            comb_key: Vec::new(),
            d_c: 0,
            ext: Vec::new(),
            z_r: Vec::new(),
            z_i: Vec::new(),
            det: Vec::new(),
            noise_r: Vec::new(),
            noise_tune: f64::NAN,
            noise_i: Vec::new(),
            noise_r0: Vec::new(),
            noise_i0: Vec::new(),
            offsets: Vec::new(),
            clusters: Vec::new(),
            cl_key: (usize::MAX, 0, 0, 0),
            m_prev: Vec::new(),
            m_cur: Vec::new(),
            hsync_line: Vec::new(),
            pic_line: Vec::new(),
            w_gate: Vec::new(),
            w_inv: Vec::new(),
            w_ssr: Vec::new(),
            d_inv: Vec::new(),
            d_sync: Vec::new(),
            d_skew: f32::NAN,
            keys: Vec::new(),
            gate0: 0.0,
            gate1: 0.0,
            tag_shape: Vec::new(),
            tag_nom: 0.0,
            pll: Pll::default(),
            agc_level: 1.0,
            agc_key: 0.75,
            gains: Vec::new(),
            out_hist: Vec::new(),
            pb_r: Vec::new(),
            pb_i: Vec::new(),
            pb_th: Vec::new(),
            pb_om: Vec::new(),
            pn_y: 0.0,
            lo_c: Vec::new(),
            lo_s: Vec::new(),
            lo_wc: Vec::new(),
            lo_ws: Vec::new(),
            vid_count: 0,
            snd: None,
            vref: Vec::new(),
            vref_z: Vec::new(),
        };
        s.reset(std);
        s
    }

    /// Nominal receiver mapping: envelope = a_off + a_gain · volts.
    fn nominal_map(s: &Standard, depth: f32) -> (f32, f32) {
        let span = s.v_white - s.v_sync;
        if s.positive_mod {
            let g = 0.99 * depth / 0.875;
            (1.0 - g - g * s.v_sync / span, g / span)
        } else {
            (1.0 + depth * s.v_sync / span, -depth / span)
        }
    }

    /// IF-shaped noise table (as rf.rs), at no fine-tuning error (`noise_r0`, `noise_i0`). The
    /// noise is added in the frame of the received carrier, where a fine-tuning offset moves
    /// the IF passband by `tune` (as the signal's own IF shaping, `f + tune`): `tune_noise`
    /// turns the table's samples by −tune (white noise's shaped spectrum moved: the same
    /// statistics as a table built at that tuning; v0.8.114: the table, a 2^18-point FFT pair,
    /// was built anew at every change of the fine tuning, 24 ms a frame while the knob turned).
    fn build_noise(&mut self) {
        let s = self.std.clone();
        let fs = s.fs;
        let (ir, ii) = ntsc_base::dsp::design_from_response(|f| (if_response(&s, f), 0.0), fs, IF_TAPS);
        let nl = NOISE_LEN;
        let mut planner = FftPlanner::<f32>::new();
        let fwd = planner.plan_fft_forward(nl);
        let inv = planner.plan_fft_inverse(nl);
        let mut h = vec![Complex32::new(0.0, 0.0); nl];
        for k in 0..IF_TAPS {
            h[k] = Complex32::new(ir[k], ii[k]);
        }
        fwd.process(&mut h);
        let mut rng = Rng(ntsc_base::dsp::salted(0x2468_ACE0_1357_9BDF, self.salt));
        let mut u = || ((rng.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        let sd = (nl as f64 / 2.0).sqrt();
        for b in h.iter_mut() {
            let (r, a) = ((-2.0 * u().ln()).sqrt() * sd, 2.0 * PI * u());
            *b *= Complex32::new((r * a.cos()) as f32, (r * a.sin()) as f32);
        }
        inv.process(&mut h);
        let sc = 1.0 / nl as f32;
        self.noise_r0 = h.iter().map(|c| c.re * sc).collect();
        self.noise_i0 = h.iter().map(|c| c.im * sc).collect();
        self.noise_tune = f64::NAN;
    }

    /// The noise table at fine tuning `tune` (Hz): the base table's sample t turned by
    /// e^{−j2π·tune·t/fs} (exact phasors every 4096 samples, a rotator between).
    fn tune_noise(&mut self, tune: f64) {
        if self.noise_r0.len() != NOISE_LEN {
            self.build_noise();
        }
        let shift = tune / self.std.fs;
        self.noise_r.resize(NOISE_LEN, 0.0);
        self.noise_i.resize(NOISE_LEN, 0.0);
        let (r0, i0) = (&self.noise_r0, &self.noise_i0);
        const C: usize = 4096;
        self.noise_r.par_chunks_mut(C).zip(self.noise_i.par_chunks_mut(C)).enumerate().for_each(|(c, (r, i))| {
            let (s0, c0) = (-2.0 * PI * frac64(shift * (c * C) as f64)).sin_cos();
            let (sw, cw) = (-2.0 * PI * shift).sin_cos();
            let (mut pr, mut pi) = (c0, s0);
            for k in 0..r.len() {
                let (a, b) = (r0[c * C + k] as f64, i0[c * C + k] as f64);
                r[k] = (a * pr - b * pi) as f32;
                i[k] = (a * pi + b * pr) as f32;
                let x = pr * cw - pi * sw;
                pi = pr * sw + pi * cw;
                pr = x;
            }
        });
        self.noise_tune = tune;
    }

    fn build(&mut self, n: usize) {
        let s = self.std.clone();
        let fs = s.fs;
        let spl = s.spl;
        self.n = n;
        let (ao, ag) = Self::nominal_map(&s, 0.875);
        self.a_off = ao;
        self.a_gain = ag;
        self.d_c = (COMB_TAPS - 1) / 2;
        assert!(self.d_c + 64 < spl);
        self.ext = vec![0.0; COMB_TAPS - 1 + n];
        self.z_r = vec![0.0; n];
        self.z_i = vec![0.0; n];
        self.det = vec![0.0; n];
        self.out_hist = vec![0.0; spl - self.d_c];
        self.comb_key.clear();
        self.m_prev = vec![0.0; n];
        self.m_cur = vec![0.0; n];
        self.gains = Vec::with_capacity(n / AGC_B + 1);
        // --- IF-shaped noise table: built (for the salt) and turned to the tuning in process
        self.noise_tune = f64::NAN;
        self.noise_r0.clear();
        // --- line table
        let lt = s.line_table(0);
        self.hsync_line = lt.iter().map(|li| li.first == Pulse::HSync).collect();
        self.pic_line = lt.iter().map(|li| li.video.is_some()).collect();
        self.keys = vec![LineKey::default(); s.lines];
        // --- headend windows (input line coordinates, k = sample in line)
        let h = 1.0 / s.fh;
        // gate: from the end of the previous line's active video (front porch)
        // to the start of active video (end of back porch)
        self.gate0 = s.active_end - h; // negative (s, rel 0H)
        self.gate1 = s.active_start;
        let t_of = |k: f64| (k - s.lead as f64) / fs;
        self.w_gate = (0..2 * spl)
            .map(|k| {
                let t = t_of(k as f64 - spl as f64);
                (rc_step(t - self.gate0, GATE_RISE) * (1.0 - rc_step(t - self.gate1, GATE_RISE))) as f32
            })
            .collect();
        self.w_inv = (0..spl)
            .map(|k| {
                let t = t_of(k as f64);
                (rc_step(t - s.active_start, INV_RISE) * (1.0 - rc_step(t - s.active_end, INV_RISE))) as f32
            })
            .collect();
        let (r0, r1) = (-0.35e-6, s.hsync_w + 0.35e-6);
        self.w_ssr = (0..spl)
            .map(|k| {
                let t = t_of(k as f64);
                (rc_step(t - r0, 0.1e-6) * (1.0 - rc_step(t - r1, 0.1e-6))) as f32
            })
            .collect();
        self.d_skew = f32::NAN;
        // --- tag pulse shape (window ±TAG_W samples around the gate start)
        self.tag_shape = (0..2 * TAG_W)
            .map(|k| TAG_DEPTH * rc_step((k as f64 - TAG_W as f64) / fs, GATE_RISE) as f32)
            .collect();
        let a = (1.0 - (-2.0 * PI * TAG_BW / fs).exp()) as f32;
        let mut r0 = Rng(1);
        self.tag_nom = Self::tag_detect(&self.tag_shape, a, 0.0, &mut r0).unwrap_or(TAG_W as f32);
        self.cl_key = (usize::MAX, 0, 0, 0);
        self.clusters.clear();
        self.built = true;
        self.clear_state();
    }

    fn clear_state(&mut self) {
        self.ext.fill(0.0);
        self.out_hist.fill(0.0);
        self.m_prev.fill(0.0);
        self.pll = Pll::default();
        self.agc_level = 1.0;
        self.agc_key = self.a_off;
        self.pn_y = 0.0;
        self.vid_count = 0;
        self.snd = None;
    }

    /// Set-top tag detector: sound-IF envelope (1 + tag + noise) through a
    /// one-pole low-pass, first crossing of the 50 % threshold. Returns the
    /// crossing position (samples from the window start) or None (missed).
    fn tag_detect(shape: &[f32], a: f32, sigma: f32, rng: &mut Rng) -> Option<f32> {
        let thr = 1.0 + 0.5 * TAG_DEPTH;
        let mut y = 1.0 + sigma * rng.gauss() * (a / (2.0 - a)).sqrt();
        let mut prev = y;
        for (k, &e) in shape.iter().enumerate() {
            let x = 1.0 + e + sigma * rng.gauss();
            y += a * (x - y);
            if y >= thr {
                let f = if y > prev { (thr - prev) / (y - prev) } else { 0.0 };
                return Some(k as f32 - 1.0 + f);
            }
            prev = y;
        }
        None
    }

    /// Scrambler key of an absolute input line: (inverted?, dynamic 10 dB?).
    fn key_of(&self, abs_line: u64, inv_mode: usize, ssavi: bool) -> (bool, bool) {
        let lines = self.std.lines as u64;
        let fr = abs_line / lines;
        let l = (abs_line % lines) as usize + 1;
        let fld = 2 * fr + self.std.field_of(l) as u64;
        let hf = hash64(self.seed ^ fld.wrapping_mul(0x1000_0001));
        let inv = match inv_mode {
            1 => hf & 1 == 1,
            2 => hash64(self.seed ^ 0xABCD ^ abs_line.wrapping_mul(0x0051_ED27)) & 1 == 1,
            _ => ssavi && hf & 1 == 1,
        };
        (inv, hf & 2 == 2)
    }

    /// Rebuild the combined filter if any LTI parameter changed.
    fn update_filter(&mut self) {
        let key = vec![
            self.p.get("tilt_db"),
            self.p.get("refl1_ns"),
            self.p.get("refl1_dbc"),
            self.p.get("refl2_ns"),
            self.p.get("refl2_dbc"),
            self.p.get("rf_mhz"),
            self.p.get("tune_khz"),
        ];
        if key == self.comb_key && self.comb.is_some() {
            return;
        }
        let s = self.std.clone();
        let tilt = key[0] as f64;
        let mut echoes = Vec::new();
        for (ns, db) in [(key[1], key[2]), (key[3], key[4])] {
            if db > -79.9 {
                let tau = (ns as f64 * 1e-9).min(MAX_REFL);
                echoes.push((tau, 10f64.powf(db as f64 / 20.0)));
            }
        }
        let frf = key[5] as f64 * 1e6;
        let tune = key[6] as f64 * 1e3;
        let cw = s.channel_width;
        let resp = |f: f64| {
            let g = vsb_response(&s, f) * 10f64.powf(tilt * f / cw / 20.0) * if_response(&s, f + tune);
            // plant: 1 + Σ a e^{-j2π (f_RF + f) τ}
            let (mut pr, mut pi) = (1.0, 0.0);
            for &(tau, a) in &echoes {
                let ph = -2.0 * PI * frac64((frf + f) * tau);
                pr += a * ph.cos();
                pi += a * ph.sin();
            }
            (g * pr, g * pi)
        };
        let (hr, hi) = design_tukey(resp, s.fs, COMB_TAPS);
        self.comb = Some(FftConv::new(&hr, &hi, FFT_N));
        self.comb_key = key;
    }

    /// Rebuild the beat/ingress cluster set when the plan or counts change.
    fn update_clusters(&mut self) {
        let plan = self.p.idx("plan");
        let m = self.p.get("channels").round() as usize;
        let ni = self.p.get("ingress_n").round() as usize;
        let raster = self.std.channel_width;
        let key = (plan, m, ni, (raster / 1e3).round() as usize);
        if self.cl_key == key {
            return;
        }
        self.cl_key = key;
        let fs = self.std.fs;
        // Second-order beats of carriers on a raster R at offset φ (f = R·k + φ): sums land φ
        // above a carrier, differences φ below (mod R). φ: 1.25 MHz on the 6 MHz North American
        // plans (channel 2 at 55.25), 0.25 MHz on 7 MHz (CCIR band III, the S channels: E5 at
        // 175.25), 7.25 MHz on 8 MHz (UHF, the hyperband: E21 at 471.25), i.e. ±0.75 MHz; HRC
        // carriers are the raster's harmonics (φ = 0: the beats zero-beat; that plan's own
        // clusters are made at 0 below).
        let cso_at = cso_offset(&self.std, 0);
        let drift = |rng: &mut Rng, locked: bool| {
            let s = if locked { 1e-3 } else { 0.3 + 0.7 * rng.uniform() as f64 };
            (s, 1.0 / (5.0 + 35.0 * rng.uniform() as f64), 2.0 * PI * rng.uniform() as f64)
        };
        let mk = |rng: &mut Rng, k: usize, spread: bool, locked: bool| -> Vec<Tone> {
            (0..k)
                .map(|_| {
                    let f0 = if spread {
                        let r = rng.uniform();
                        let sgn = if rng.uniform() < 0.5 { -1.0 } else { 1.0 };
                        let base = if r < 0.5 {
                            0.0
                        } else if r < 0.9 {
                            12.5e3 * sgn
                        } else {
                            25e3 * sgn
                        };
                        base + 2.0e3 * rng.gauss() as f64
                    } else {
                        0.0
                    };
                    let (da, dr, dp) = drift(rng, locked);
                    Tone {
                        f0,
                        da,
                        dr,
                        dp,
                        a0: 0.3 + rng.uniform(),
                        ar: 0.05 + 0.5 * rng.uniform() as f64,
                        ap: 2.0 * PI * rng.uniform() as f64,
                    }
                })
                .collect()
        };
        // kind tags: 0 = CTB, 1 = CSO main (±1.25 / zero-beat), 2 = CSO 0.75, 3 = ingress
        let mut cl: Vec<(u8, Cluster)> = Vec::new();
        let k_ctb = (3 * m / 2).clamp(48, 128);
        let k_cso = (m / 4).clamp(8, 24);
        let mut r2 = Rng(ntsc_base::dsp::salted(0x1357_2468 ^ m as u64, self.salt));
        match plan {
            0 => {
                cl.push((0, Cluster::new(0.0, mk(&mut r2, k_ctb, true, false), fs, r2.next_u64())));
                for fc in [cso_at, -cso_at] {
                    cl.push((1, Cluster::new(fc, mk(&mut r2, k_cso, true, false), fs, r2.next_u64())));
                }
                // (the North American plan's channels 5 and 6, 2 MHz off the comb)
                if raster < 6.5e6 {
                    for fc in [0.75e6, -0.75e6] {
                        cl.push((2, Cluster::new(fc, mk(&mut r2, k_cso, true, false), fs, r2.next_u64())));
                    }
                }
            }
            1 => {
                cl.push((0, Cluster::new(0.0, mk(&mut r2, 8, false, true), fs, r2.next_u64())));
                for fc in [cso_at, -cso_at] {
                    cl.push((1, Cluster::new(fc, mk(&mut r2, 8, false, true), fs, r2.next_u64())));
                }
            }
            _ => {
                cl.push((0, Cluster::new(0.0, mk(&mut r2, 8, false, true), fs, r2.next_u64())));
                cl.push((1, Cluster::new(0.0, mk(&mut r2, 8, false, true), fs, r2.next_u64())));
            }
        }
        // ingress: single AM carriers at random in-band offsets
        let mut ri = Rng(ntsc_base::dsp::salted(0x1A9_E55, self.salt));
        for _ in 0..ni {
            let fc = -0.6e6 + (self.std.rf_video_bw + 0.6e6) * ri.uniform() as f64;
            let t = vec![Tone {
                f0: 0.0,
                da: 40.0,
                dr: 0.05 + 0.1 * ri.uniform() as f64,
                dp: 2.0 * PI * ri.uniform() as f64,
                a0: 1.0,
                ar: 0.0,
                ap: 0.0,
            }];
            let mut c = Cluster::new(fc, t, fs, ri.next_u64());
            c.am_depth = 0.6;
            c.am_a = (1.0 - (-2.0 * PI * 3e3 * DEC as f64 / fs).exp()) as f32;
            cl.push((3, c));
        }
        self.clusters = cl;
    }
}

impl Stage for Catv {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.built = false;
    }
    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        self.rng = Rng(ntsc_base::dsp::salted(0xCA7F_00D5_1234_5679, salt));
        self.seed = ntsc_base::dsp::salted(0x5EED_CA7F, salt);
        self.built = false;
    }

    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        let n = b.video.len();
        if ctx.std.system != self.std.system {
            self.std = ctx.std.clone();
            self.built = false;
        }
        if !self.built || n != self.n {
            self.build(n);
        }
        // (section profile, simtest PROF=1: sections 72–84)
        let mut pm = ntsc_base::prof::start();
        self.update_filter();
        self.update_clusters();
        let s = self.std.clone();
        let (fs, spl, lines) = (s.fs, s.spl, s.lines);
        let v0 = self.vid_count;
        let t0 = v0 as f64 / fs;
        let frame_idx = v0 / n as u64;
        let mv = COMB_TAPS - 1;

        // ------------------------------------------------------------------
        // Derived plant figures
        // ------------------------------------------------------------------
        let fig = figures(&self.p, &s);
        let (cnr, ctb, cso, xmod, hum) = (fig.cnr, fig.ctb, fig.cso, fig.xmod, fig.hum);
        let mch = self.p.get("channels").round() as f64;

        // ------------------------------------------------------------------
        // Headend scrambler keys for this frame's lines
        // ------------------------------------------------------------------
        let scr = self.p.idx("scramble");
        let inv_mode = self.p.idx("invert");
        let ssavi = scr == 4;
        for l in 0..lines {
            let abs = frame_idx * lines as u64 + l as u64;
            let (inv, dyn10) = self.key_of(abs, inv_mode, ssavi);
            let sup_db = match scr {
                1 => 6.0,
                2 => 10.0,
                3 => {
                    if dyn10 {
                        10.0
                    } else {
                        6.0
                    }
                }
                _ => 0.0,
            };
            let sup = if sup_db > 0.0 && self.hsync_line[l] { 10f32.powf(-sup_db / 20.0) } else { 1.0 };
            self.keys[l] = LineKey { sup, inv: inv && self.pic_line[l], ssavi: ssavi && self.pic_line[l] && self.hsync_line[l] };
        }

        // ------------------------------------------------------------------
        // XMOD interferer: sync envelope of an unlocked channel (our own sync,
        // delayed by a slowly drifting amount).
        // ------------------------------------------------------------------
        let xm = if xmod > SKIP_DB { 10f64.powf(xmod / 20.0) as f32 } else { 0.0 };
        let xd = if xm > 0.0 {
            std::mem::swap(&mut self.m_prev, &mut self.m_cur);
            // (its carrier's peaks: the sync tips; white in positive modulation, where the sync
            // tips are the carrier's lowest)
            let inv_vs = 1.0 / if s.positive_mod { s.v_white } else { s.v_sync };
            self.m_cur.par_chunks_mut(PCH).zip(b.video.par_chunks(PCH)).for_each(|(m, v)| {
                for (o, &x) in m.iter_mut().zip(v) {
                    *o = (x * inv_vs).clamp(0.0, 1.0);
                }
            });
            let drift = self.p.get("xmod_drift") as f64 * spl as f64 * t0;
            ((n as f64 / 3.0 + 137.0 + drift).rem_euclid(n as f64 - 2.0) as usize) + 1
        } else {
            0
        };

        pm.lap(72, "catv keys, xmod env");
        // ------------------------------------------------------------------
        // 1. Headend + plant envelope: scrambling (baseband removal/inversion,
        //    RF gate), AM modulator, XMOD and hum (carrier AM).
        // ------------------------------------------------------------------
        let (a_off_tx, a_gain_tx) = Self::nominal_map(&s, self.p.get("depth_pct") * 0.01);
        let pivot = 0.5 * (s.v_black + s.v_white);
        let mains = if s.scan == ntsc_base::standard::Scan::L525 { 60.0 } else { 50.0 };
        {
            let keys = &self.keys;
            let (wg, wi, ws) = (&self.w_gate, &self.w_inv, &self.w_ssr);
            let (mp, mc) = (&self.m_prev, &self.m_cur);
            self.ext[mv..].par_chunks_mut(spl).zip(b.video.par_chunks(spl)).enumerate().for_each(|(l, (e, v))| {
                let k = keys[l];
                let knext = if l + 1 < lines { keys[l + 1] } else { LineKey { sup: 1.0, ..Default::default() } };
                e.copy_from_slice(v);
                if k.ssavi {
                    for (x, &w) in e.iter_mut().zip(ws) {
                        *x *= 1.0 - w;
                    }
                }
                if k.inv {
                    for (x, &w) in e.iter_mut().zip(wi) {
                        *x += 2.0 * w * (pivot - *x);
                    }
                }
                let th = t0 + (l * spl + spl / 2) as f64 / fs;
                // (a carrier cuts off, it does not invert: the hum's dip and the XMOD factor stop at
                //  0 — v0.8.115, 64 amplifiers at 5 % each inverted it)
                let hm = if hum > 0.0 {
                    let w = 2.0 * PI * mains * th;
                    (1.0 - 0.5 * hum * (w.sin() + 0.3 * (2.0 * w + 0.7).sin())).max(0.0) as f32
                } else {
                    1.0
                };
                for x in e.iter_mut() {
                    *x = (a_off_tx + a_gain_tx * *x).clamp(0.0, 1.2) * hm;
                }
                if k.sup < 1.0 {
                    let g = 1.0 - k.sup;
                    for (x, &w) in e.iter_mut().zip(&wg[spl..]) {
                        *x *= 1.0 - g * w;
                    }
                }
                if knext.sup < 1.0 {
                    let g = 1.0 - knext.sup;
                    for (x, &w) in e.iter_mut().zip(&wg[..spl]) {
                        *x *= 1.0 - g * w;
                    }
                }
                if xm > 0.0 {
                    // (the interferer xd samples back: the previous frame's tail, then this one's;
                    //  two plain loops, v0.8.115: was a branch a sample)
                    let o = l * spl;
                    let split = xd.saturating_sub(o).min(e.len());
                    let (ea, eb) = e.split_at_mut(split);
                    if !ea.is_empty() {
                        for (x, &m) in ea.iter_mut().zip(&mp[n - xd + o..]) {
                            *x *= (1.0 - xm * m).max(0.0);
                        }
                    }
                    if !eb.is_empty() {
                        for (x, &m) in eb.iter_mut().zip(&mc[o + split - xd..]) {
                            *x *= (1.0 - xm * m).max(0.0);
                        }
                    }
                }
            });
        }

        pm.lap(73, "catv headend env");
        // ------------------------------------------------------------------
        // 2. Combined VSB · plant · IF filter → z, with the thermal noise (IF-shaped table,
        //    random offset per line) added as it is written.
        // ------------------------------------------------------------------
        let tune = self.p.get("tune_khz") as f64 * 1e3;
        let sigma = if cnr < 99.0 {
            if tune.to_bits() != self.noise_tune.to_bits() {
                self.tune_noise(tune);
            }
            self.offsets.clear();
            for _ in 0..n.div_ceil(spl) {
                self.offsets.push((self.rng.next_u64() % NOISE_LEN as u64) as usize);
            }
            Some((10f64.powf(-cnr / 10.0) * fs / s.rf_video_bw).sqrt() as f32)
        } else {
            None
        };
        let noise = sigma.map(|sigma| Noise { nr: &self.noise_r, ni: &self.noise_i, offsets: &self.offsets, spl, sigma });
        self.comb.as_ref().unwrap().run(&self.ext, &mut self.z_r, &mut self.z_i, noise.as_ref());
        self.ext.copy_within(n..n + mv, 0);
        pm.lap(74, "catv filter, noise");

        // ------------------------------------------------------------------
        // 3. Beats (CTB/CSO) and ingress carriers, scaled by the IF gain.
        // ------------------------------------------------------------------
        let bdrift = self.p.get("beat_drift_hz") as f64;
        let ing = self.p.get("ingress_dbc") as f64;
        for (kind, c) in self.clusters.iter_mut() {
            let db = match *kind {
                0 => ctb,
                1 => cso,
                2 => cso_075(&fig, &s, 0, mch).unwrap_or(cso - CSO_075_DB),
                _ => ing,
            };
            // level after the set-top IF (skip what the Nyquist slope /
            // rejection removes, e.g. the lower CSO clusters)
            let mut g = 10f64.powf(db / 20.0) * if_response(&s, c.fc + tune);
            if 20.0 * g.log10() < SKIP_DB {
                g = 0.0;
            }
            if *kind == 3 && self.p.get("ingress_n") < 0.5 {
                g = 0.0;
            }
            c.gain = g as f32;
            if g > 0.0 {
                c.generate(v0, n, t0, fs, if *kind == 3 { 1.0 } else { bdrift });
            }
        }
        {
            let act: Vec<&Cluster> = self.clusters.iter().map(|c| &c.1).filter(|c| c.gain > 0.0).collect();
            if !act.is_empty() {
                mix_clusters(&act, v0, fs, &mut self.z_r, &mut self.z_i);
            }
        }

        pm.lap(75, "catv beats");
        // (4. the thermal noise: added in the filter, step 2)
        // ------------------------------------------------------------------
        // 5. Descrambler, IF part: detect the sound-carrier tag per line and
        //    switch the IF gain back up during the gate.
        // ------------------------------------------------------------------
        let desc = self.p.on("descrambler");
        let skew = self.p.get("desc_skew_ns") as f64 * 1e-9 * fs;
        if desc && (1..=3).contains(&scr) {
            let a_s = 10f64.powf(self.p.get("snd_db") as f64 / 20.0);
            let sig_c = (10f64.powf(-cnr / 10.0) * fs / s.rf_video_bw).sqrt();
            let sig = (sig_c / std::f64::consts::SQRT_2 / a_s) as f32;
            let a = (1.0 - (-2.0 * PI * TAG_BW / fs).exp()) as f32;
            let base = s.lead as f64 + self.gate0 * fs + self.d_c as f64 + skew;
            let len = (self.gate1 - self.gate0) * fs;
            for l in 0..lines {
                let k = self.keys[l];
                if k.sup >= 1.0 {
                    continue;
                }
                let det = Self::tag_detect(&self.tag_shape, a, sig, &mut self.rng);
                let Some(pos) = det else { continue };
                let st = l as f64 * spl as f64 + base + (pos - self.tag_nom) as f64;
                let en = st + len;
                let rg = (1.0 / k.sup - 1.0) as f64;
                let i0 = ((st - 8.0).max(0.0)) as usize;
                let i1 = ((en + 8.0) as usize).min(n);
                // (the edges by the raised cosine, the flat middle at the full gain: the same
                //  values, without two rc_step a sample; v0.8.115)
                let hw = 0.5 * GATE_RISE / 0.59 * fs + 1.0;
                let a = ((st + hw).ceil().max(i0 as f64) as usize).min(i1);
                let e = (((en - hw).floor() + 1.0).max(a as f64) as usize).min(i1);
                for i in (i0..a).chain(e..i1) {
                    let x = i as f64;
                    let w = rc_step((x - st) / fs, GATE_RISE) * (1.0 - rc_step((x - en) / fs, GATE_RISE));
                    let g = (1.0 + rg * w) as f32;
                    self.z_r[i] *= g;
                    self.z_i[i] *= g;
                }
                let flat = (1.0 + rg) as f32;
                for (r, q) in self.z_r[a..e].iter_mut().zip(&mut self.z_i[a..e]) {
                    *r *= flat;
                    *q *= flat;
                }
            }
        }

        pm.lap(77, "catv descr IF");
        // ------------------------------------------------------------------
        // 5b. (v0.8.115) The sound: the programme audio over the aural carrier, beaten against
        //     the vision carrier as the IF passes it (before the tuner's LO, which the two
        //     carriers share: it cancels). The envelope detector's 4.5 MHz beat is, for a weak
        //     aural carrier S, Re(S·V*/|V|): S against the vision carrier's own phase, sample by
        //     sample (the picture's quadrature — the vestigial sideband, the Nyquist slope — and
        //     what the |V| division folds of it down into the sound band), then the sound IF's
        //     band-pass. So V here: the IF's unit phasor z/|z| averaged over each composite
        //     sample's 32 video samples, smoothed [1 2 1] / 4 (with the average: the sound IF; the
        //     average's sidelobes alone would fold the picture's upper sideband in). Quasi-split
        //     limits the vision carrier too, then filters it narrowly (`sound_if`). The IF's
        //     18 µs delay is left: nothing in the model is common to the two carriers' phases.
        // ------------------------------------------------------------------
        if b.audio.is_empty() {
            // (no programme audio, or nothing takes the sound: `DeviceM` sends none; the path
            // starts afresh when it is wanted again)
            self.snd = None;
        } else {
            let d = sound::SND_D;
            let (c0, c1) = sound::span(v0, n);
            let last = n.saturating_sub(d);
            let (zr, zi) = (&self.z_r, &self.z_i);
            let bx = |c: i64| -> [f32; 4] {
                let i0 = ((c * d as i64 - v0 as i64).max(0) as usize).min(last);
                let i1 = (i0 + d).min(n);
                // (eight lanes: the sums vectorise; the unit phasor's and the IF's own)
                let (mut sr, mut si, mut zr8, mut zi8) = ([0.0f32; 8], [0.0f32; 8], [0.0f32; 8], [0.0f32; 8]);
                for (x8, y8) in zr[i0..i1].chunks_exact(8).zip(zi[i0..i1].chunks_exact(8)) {
                    for l in 0..8 {
                        let (x, y) = (x8[l], y8[l]);
                        let m = 1.0 / (x * x + y * y).max(1e-24).sqrt();
                        sr[l] += x * m;
                        si[l] += y * m;
                        zr8[l] += x;
                        zi8[l] += y;
                    }
                }
                let k = 1.0 / d as f32;
                [sr.iter().sum::<f32>() * k, si.iter().sum::<f32>() * k, zr8.iter().sum::<f32>() * k, zi8.iter().sum::<f32>() * k]
            };
            let bs: Vec<[f32; 4]> = (c0 - 1..c1 + 1).into_par_iter().map(bx).collect();
            let smooth = |w: &[[f32; 4]], a: usize| (0.25 * w[0][a] + 0.5 * w[1][a] + 0.25 * w[2][a], 0.25 * w[0][a + 1] + 0.5 * w[1][a + 1] + 0.25 * w[2][a + 1]);
            self.vref.clear();
            self.vref.extend(bs.windows(3).map(|w| smooth(w, 0)));
            self.vref_z.clear();
            self.vref_z.extend(bs.windows(3).map(|w| smooth(w, 2)));
            let refl = |k: u8| {
                let ns = self.p.get(if k == 1 { "refl1_ns" } else { "refl2_ns" }) as f64;
                let db = self.p.get(if k == 1 { "refl1_dbc" } else { "refl2_dbc" }) as f64;
                ((ns * 1e-9).min(MAX_REFL), db)
            };
            let pl = sound::Plant {
                cnr,
                snd_db: self.p.get("snd_db") as f64,
                tilt_db: self.p.get("tilt_db") as f64,
                rf_hz: self.p.get("rf_mhz") as f64 * 1e6,
                echoes: [refl(1), refl(2)],
                hum,
                mains,
                qss: self.p.idx("sound_if") == 1,
                sync_det: self.p.idx("detector") == 1,
                mono: self.p.idx("sound") == 1,
                vref: &self.vref,
                vref_z: &self.vref_z,
                c0,
            };
            let salt = self.salt;
            self.snd.get_or_insert_with(|| sound::Sound::new(&s, salt)).process(&s, v0, n, b, &pl);
        }
        pm.lap(84, "catv sound");
        // ------------------------------------------------------------------
        // 6. Set-top LO: fine-tuning offset + phase noise (rotation). Irrelevant
        //    for the envelope detector (|z| is invariant).
        // ------------------------------------------------------------------
        let sync_det = self.p.idx("detector") == 1;
        let pn = self.p.get("pn_deg") as f64 * PI / 180.0;
        if sync_det && (tune != 0.0 || pn > 0.0) {
            let nb = n.div_ceil(LO_B);
            for v in [&mut self.lo_c, &mut self.lo_s, &mut self.lo_wc, &mut self.lo_ws] {
                v.resize(nb, 0.0);
            }
            let bw = self.p.get("pn_bw_khz") as f64 * 1e3;
            let a = (1.0 - (-2.0 * PI * bw * LO_B as f64 / fs).exp()) as f32;
            let gin = (pn * ((2.0 - a as f64) / a as f64).sqrt()) as f32;
            let tp = (1.0 / (2.0 * PI)) as f32;
            let cps = tune / fs;
            let mut y = self.pn_y;
            for bk in 0..nb {
                let y0 = y;
                if pn > 0.0 {
                    y += a * (gin * self.rng.gauss() - y);
                }
                let ph = frac64((v0 + (bk * LO_B) as u64) as f64 * cps) as f32 + y0 * tp;
                let (c, sn) = sincos_poly(ph);
                let st = (cps as f32) + (y - y0) * tp / LO_B as f32;
                let (wc, ws) = sincos_poly(st);
                self.lo_c[bk] = c;
                self.lo_s[bk] = sn;
                self.lo_wc[bk] = wc;
                self.lo_ws[bk] = ws;
            }
            self.pn_y = y;
            let (lc, ls, lwc, lws) = (&self.lo_c, &self.lo_s, &self.lo_wc, &self.lo_ws);
            self.z_r.par_chunks_mut(PCH).zip(self.z_i.par_chunks_mut(PCH)).enumerate().for_each(|(c, (r, i))| {
                let o = c * PCH / LO_B;
                for (j, (br, bi)) in r.chunks_mut(LO_B).zip(i.chunks_mut(LO_B)).enumerate() {
                    let (mut cr, mut ci) = (lc[o + j], ls[o + j]);
                    let (wc, ws) = (lwc[o + j], lws[o + j]);
                    for k in 0..br.len() {
                        let (x, yv) = (br[k], bi[k]);
                        br[k] = x * cr - yv * ci;
                        bi[k] = x * ci + yv * cr;
                        let t = cr * wc - ci * ws;
                        ci = cr * ws + ci * wc;
                        cr = t;
                    }
                }
            });
        }

        pm.lap(78, "catv LO");
        // ------------------------------------------------------------------
        // 7. Vision detector (as rf.rs).
        // ------------------------------------------------------------------
        if !sync_det {
            self.det.par_chunks_mut(PCH).zip(self.z_r.par_chunks(PCH)).zip(self.z_i.par_chunks(PCH)).for_each(
                |((d, r), i)| {
                    for k in 0..d.len() {
                        d[k] = (r[k] * r[k] + i[k] * i[k]).sqrt();
                    }
                },
            );
        } else {
            let fb = fs / PLL_B as f64;
            // ((v0.8.136, the RF link's critic) ωn 18 kHz, ζ 0.707: a loop bandwidth B_L of 60
            // kHz, the TDA9800's acquisition figure — 10 kHz before, half a real one)
            let wn = 2.0 * PI * 18e3 / fb;
            let (kp, ki) = (2.0 * 0.707 * wn, wn * wn);
            let nb = n.div_ceil(PLL_B);
            for v in [&mut self.pb_r, &mut self.pb_i, &mut self.pb_th, &mut self.pb_om] {
                v.resize(nb, 0.0);
            }
            const BPC: usize = PCH / PLL_B;
            {
                let (zr, zi) = (&self.z_r, &self.z_i);
                self.pb_r.par_chunks_mut(BPC).zip(self.pb_i.par_chunks_mut(BPC)).enumerate().for_each(
                    |(c, (br, bi))| {
                        let o = c * PCH;
                        let zr = &zr[o..(o + PCH).min(n)];
                        let zi = &zi[o..(o + PCH).min(n)];
                        for (j, (a, bb)) in zr.chunks(PLL_B).zip(zi.chunks(PLL_B)).enumerate() {
                            br[j] = a.iter().sum();
                            bi[j] = bb.iter().sum();
                        }
                    },
                );
            }
            pm.lap(82, "catv det: block sums");
            let mut pll = self.pll;
            let tp = (1.0 / (2.0 * PI)) as f32;
            let (kp, ki) = (kp as f32, ki as f32);
            let half = 0.5 * (PLL_B - 1) as f32 / PLL_B as f32;
            let frac = |t: f32| {
                let f = t - (t as i32) as f32;
                if f < 0.0 {
                    f + 1.0
                } else {
                    f
                }
            };
            let mut bk = 0;
            while bk < nb {
                if pll.hunt {
                    // hunting: an update a block, the frequency aid on
                    let bl = (n - bk * PLL_B).min(PLL_B) as f32;
                    let (c, sn) = sincos_poly(pll.theta);
                    let (sr, si) = (self.pb_r[bk], self.pb_i[bk]);
                    let i = sr * c + si * sn;
                    let q = si * c - sr * sn;
                    // (the block's reference: its phasors are worked out in the parallel pass
                    // below, from this phase and frequency, as rf.rs does)
                    self.pb_th[bk] = pll.theta;
                    self.pb_om[bk] = pll.omega;
                    let pe_prev = pll.pe;
                    // (one division: the block's i and q against the magnitude it should have)
                    let rn = 1.0 / (pll.mag.max(1e-3) * bl);
                    pll.pe = (q * rn).clamp(-1.0, 1.0);
                    pll.mag += 0.002 * ((i.abs() + q.abs()) * (1.0 / bl) - pll.mag);
                    pll.omega += ki * pe_prev * tp;
                    // lock indicator (in phase against |i| + |q|: the carrier's level, which the
                    // picture moves, falls out); the aid
                    pll.lock += LOCK_A * (i / (i.abs() + q.abs()).max(1e-20) - pll.lock);
                    pll.fd += FD_A * (dphi(pll.last.0, pll.last.1, i, q) - pll.fd);
                    pll.omega += FD_K * pll.fd;
                    pll.hunt = pll.lock < LOCK_ON;
                    pll.last = (i, q);
                    pll.theta = frac(pll.theta + pll.omega + kp * pe_prev * tp);
                    bk += 1;
                    continue;
                }
                // locked: one update for `LOCKED_B` blocks (the NCO free over them, each block
                // de-rotated by its own phase: the loop's 18 kHz needs no update every 0.56 µs;
                // the sequential loop is the detector's one part that does not share out)
                let m = LOCKED_B.min(nb - bk);
                let (mut cr, mut ci) = sincos_poly(pll.theta);
                let (cw, sw) = sincos_poly(pll.omega);
                let (mut i, mut q, mut bl) = (0.0f32, 0.0f32, 0.0f32);
                for k in 0..m {
                    let b = bk + k;
                    self.pb_th[b] = frac(pll.theta + k as f32 * pll.omega);
                    self.pb_om[b] = pll.omega;
                    let (sr, si) = (self.pb_r[b], self.pb_i[b]);
                    i += sr * cr + si * ci;
                    q += si * cr - sr * ci;
                    bl += (n - b * PLL_B).min(PLL_B) as f32;
                    let x = cr * cw - ci * sw;
                    ci = cr * sw + ci * cw;
                    cr = x;
                }
                let mf = m as f32;
                let rn = 1.0 / (pll.mag.max(1e-3) * bl);
                let pe = (q * rn).clamp(-1.0, 1.0);
                pll.mag += 0.002 * mf * ((i.abs() + q.abs()) / bl - pll.mag);
                pll.lock += LOCK_A * mf * (i / (i.abs() + q.abs()).max(1e-20) - pll.lock);
                pll.omega += ki * mf * pe * tp;
                pll.theta = frac(pll.theta + mf * pll.omega + kp * mf * pe * tp);
                pll.pe = pe;
                pll.last = (i / mf, q / mf);
                if pll.lock < LOCK_OFF {
                    pll.hunt = true;
                    pll.fd = 0.0;
                }
                bk += m;
            }
            // (a non-finite IF sample must not latch the loop: start over)
            self.pll = if pll.theta.is_finite() && pll.omega.is_finite() && pll.mag.is_finite() && pll.pe.is_finite() { pll } else { Pll::default() };
            pm.lap(83, "catv det: loop");
            let (th, om) = (&self.pb_th, &self.pb_om);
            let (zr, zi) = (&self.z_r, &self.z_i);
            // (a rotator carried along each block from its reference phasor: each sample's
            // phasor worked out on its own vectorises but was no faster, SSE2 or AVX-512)
            self.det.par_chunks_mut(PCH).enumerate().for_each(|(c, d)| {
                let o = c * PCH;
                for (j, blk) in d.chunks_mut(PLL_B).enumerate() {
                    let bk = o / PLL_B + j;
                    let (mut rr, mut ri) = sincos_poly(th[bk] - om[bk] * half);
                    let (cw, sw) = sincos_poly(om[bk] * (1.0 / PLL_B as f32));
                    let base = o + j * PLL_B;
                    for (k, v) in blk.iter_mut().enumerate() {
                        *v = zr[base + k] * rr + zi[base + k] * ri;
                        let t = rr * cw - ri * sw;
                        ri = rr * sw + ri * cw;
                        rr = t;
                    }
                }
            });
        }

        pm.lap(79, "catv detector");
        // ------------------------------------------------------------------
        // 8. AGC → composite volts (nominal receiver mapping).
        // ------------------------------------------------------------------
        let (a_off, a_gain) = (self.a_off, self.a_gain);
        let inv_g = 1.0 / a_gain;
        // (v0.8.158) The AGC's output goes straight to its places — the vision delay padded to
        // exactly one line: [out_hist | det[..n − e]] into b.video, det[n − e..] the next
        // out_hist — instead of in place into det and then two sequential whole-frame copies
        // (det is not read again: the detector rewrites it whole every frame). Each output is
        // the same expression of the same det sample and gain.
        let e = self.out_hist.len();
        let ne = n - e;
        b.video[..e].copy_from_slice(&self.out_hist);
        let (det, vo, oh) = (&self.det, &mut b.video[e..], &mut self.out_hist);
        if self.p.idx("agc") == 0 {
            let att = (self.p.get("agc_attack_ms") as f64 * 1e-3).max(1e-7);
            let mut rel = (self.p.get("agc_release_ms") as f64 * 1e-3).max(1e-5);
            if s.positive_mod {
                rel *= 20.0;
            }
            let ka = (1.0 - (-(AGC_B as f64) / (fs * att)).exp()) as f32;
            let kr = (-(AGC_B as f64) / (fs * rel)).exp() as f32;
            let mut lv = self.agc_level;
            let inv_b = 1.0 / AGC_B as f32;
            // (v0.8.158) the AGC_B-sample block means are independent: computed in parallel
            // first (into `gains`, the same expression, as rf.rs's AGC), then the recursion over
            // them turns each into its block's gain
            self.gains.resize(n.div_ceil(AGC_B), 0.0);
            self.gains.par_chunks_mut(PCH / AGC_B).zip(det.par_chunks(PCH)).for_each(|(mo, x)| {
                for (m, blk) in mo.iter_mut().zip(x.chunks(AGC_B)) {
                    *m = blk.iter().sum::<f32>() * inv_b;
                }
            });
            for gm in self.gains.iter_mut() {
                let m = *gm;
                lv *= kr;
                if m > lv {
                    lv += ka * (m - lv);
                }
                lv = lv.max(0.1); // AGC range limit (+20 dB)
                *gm = 1.0 / lv;
            }
            self.agc_level = lv;
            let g = &self.gains;
            vo.par_chunks_mut(PCH).zip(det[..ne].par_chunks(PCH)).enumerate().for_each(|(c, (o, x))| {
                let gb = &g[c * PCH / AGC_B..];
                for (j, (ob, blk)) in o.chunks_mut(AGC_B).zip(x.chunks(AGC_B)).enumerate() {
                    let gl = gb[j];
                    for (v, &d) in ob.iter_mut().zip(blk) {
                        *v = (gl * d - a_off) * inv_g;
                    }
                }
            });
            for (k, v) in oh.iter_mut().enumerate() {
                let i = ne + k;
                *v = (g[i / AGC_B] * det[i] - a_off) * inv_g;
            }
        } else if self.p.idx("agc") == 1 {
            // Keyed AGC: per line, average the detector output on the back
            // porch after the burst (blanking level, present on every line
            // even when sync is removed / suppressed-and-restored, as used in
            // descrambling set-tops); vertical-interval lines are not keyed.
            // One symmetric time constant √(attack·release) (≈1 ms default).
            let att = (self.p.get("agc_attack_ms") as f64 * 1e-3).max(1e-7);
            let rel = (self.p.get("agc_release_ms") as f64 * 1e-3).max(1e-5);
            let w0 = s.burst_start + s.burst_cycles / s.fsc.max(1e6) + 0.3e-6;
            let w1 = s.active_start - 0.3e-6;
            let base = s.lead + self.d_c;
            let k0 = base + (w0 * fs) as usize;
            let k1 = (base + (w1 * fs) as usize).max(k0 + 4);
            let kk = (1.0 - (-(spl as f64 / fs) / (att * rel).sqrt()).exp()) as f32;
            let mut lv = self.agc_key;
            self.gains.clear();
            for l in 0..n / spl {
                if self.hsync_line[l] {
                    let seg = &det[l * spl + k0..l * spl + k1];
                    let m = seg.iter().sum::<f32>() / seg.len() as f32;
                    lv += kk * (m - lv);
                    // AGC range limit: at most +20 dB of gain
                    lv = lv.max(0.1 * a_off.abs().max(0.05));
                }
                self.gains.push(a_off / lv);
            }
            self.agc_key = lv;
            let g = &self.gains;
            vo.par_chunks_mut(spl).zip(det[..ne].par_chunks(spl)).enumerate().for_each(|(l, (o, x))| {
                let gl = g[l.min(g.len() - 1)];
                for (v, &d) in o.iter_mut().zip(x) {
                    *v = (gl * d - a_off) * inv_g;
                }
            });
            for (k, v) in oh.iter_mut().enumerate() {
                let i = ne + k;
                *v = (g[(i / spl).min(g.len() - 1)] * det[i] - a_off) * inv_g;
            }
        } else {
            vo.par_chunks_mut(PCH).zip(det[..ne].par_chunks(PCH)).for_each(|(o, x)| {
                for (v, &d) in o.iter_mut().zip(x) {
                    *v = (d - a_off) * inv_g;
                }
            });
            for (v, &d) in oh.iter_mut().zip(&det[ne..]) {
                *v = (d - a_off) * inv_g;
            }
        }
        pm.lap(80, "catv AGC");

        // ------------------------------------------------------------------
        // 9. Descrambler, video part (output = input delayed by one line):
        //    re-invert keyed lines, re-insert SSAVI sync pulses.
        // ------------------------------------------------------------------
        if desc && (ssavi || inv_mode > 0) {
            if self.d_skew != skew as f32 {
                let t_of = |k: f64| (k - s.lead as f64 - skew) / fs;
                self.d_inv = (0..spl)
                    .map(|k| {
                        let t = t_of(k as f64);
                        (rc_step(t - s.active_start, INV_RISE) * (1.0 - rc_step(t - s.active_end, INV_RISE))) as f32
                    })
                    .collect();
                self.d_sync = (0..spl)
                    .map(|k| {
                        let t = t_of(k as f64);
                        (s.v_sync as f64 * (rc_step(t, s.sync_rise) - rc_step(t - s.hsync_w, s.sync_rise))) as f32
                    })
                    .collect();
                self.d_skew = skew as f32;
            }
            let base = frame_idx * lines as u64;
            let flags: Vec<(bool, bool)> = (0..lines)
                .map(|lo| {
                    // output line lo carries input line lo-1
                    let abs = (base + lo as u64).wrapping_sub(1);
                    if base + (lo as u64) == 0 {
                        return (false, false);
                    }
                    let li = (abs % lines as u64) as usize;
                    let (inv, _) = self.key_of(abs, inv_mode, ssavi);
                    (inv && self.pic_line[li], ssavi && self.pic_line[li] && self.hsync_line[li])
                })
                .collect();
            let (di, ds) = (&self.d_inv, &self.d_sync);
            b.video.par_chunks_mut(spl).zip(flags.par_iter()).for_each(|(v, &(inv, sy))| {
                if inv {
                    for (x, &w) in v.iter_mut().zip(di) {
                        *x += 2.0 * w * (pivot - *x);
                    }
                }
                if sy {
                    for (x, &p) in v.iter_mut().zip(ds) {
                        *x += p;
                    }
                }
            });
        }
        self.vid_count += n as u64;
        pm.lap(81, "catv out, descr video");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    /// A frame: H sync on every line, a grey picture with a white window in the middle third of
    /// each line (as rf.rs's tests).
    fn window_frame(s: &Standard) -> Vec<f32> {
        let mut v = vec![0.0f32; s.samples_per_frame()];
        let sw = (s.hsync_w * s.fs) as usize;
        let (a, e) = ((s.active_start * s.fs) as usize, (s.active_end * s.fs) as usize);
        let third = (e - a) / 3;
        for line in v.chunks_exact_mut(s.spl) {
            line[s.lead..s.lead + sw].fill(s.v_sync);
            line[s.lead + a..s.lead + e].fill(0.3 * s.v_white);
            line[s.lead + a + third..s.lead + a + 2 * third].fill(0.9 * s.v_white);
        }
        v
    }

    /// Frames through a plant set by `set`: the last frame's video.
    fn run(sys: System, set: &[(&str, f32)], frames: usize) -> Vec<f32> {
        let s = Standard::new(sys);
        let mut c = Catv::new(&s);
        for (k, v) in set {
            c.params_mut().set(k, *v);
        }
        let n = s.samples_per_frame() as u64;
        let mut vid = Vec::new();
        for f in 0..frames {
            let ctx = Ctx { std: &s, frame: f as u64, abs_start: f as u64 * n };
            let mut b = Block { video: window_frame(&s), ..Block::new() };
            c.process(&ctx, &mut b);
            vid = b.video;
        }
        vid
    }

    /// Mean |a − b| (V) over whole lines (sync, blanking and picture) of the picture lines of
    /// both fields, and over their active video alone.
    fn diffs(s: &Standard, a: &[f32], b: &[f32]) -> (f32, f32) {
        let (x0, x1) = (s.lead + (s.active_start * s.fs) as usize + 8, s.lead + (s.active_end * s.fs) as usize - 8);
        let (mut all, mut act, mut na, mut nb) = (0.0, 0.0, 0usize, 0usize);
        for l in (40..240).chain(300..500) {
            let o = l * s.spl;
            for k in 0..s.spl {
                let d = (a[o + k] - b[o + k]).abs();
                all += d;
                na += 1;
                if (x0..x1).contains(&k) {
                    act += d;
                    nb += 1;
                }
            }
        }
        (all / na as f32, act / nb as f32)
    }

    /// (v0.8.115) A whole frame as a receiver gets it: the vertical interval's equalising and
    /// broad pulses, H sync, and on the picture lines grey with a white window and a caption-like
    /// band of sharp white bars (what puts the picture into intercarrier sound).
    fn vbi_frame(s: &Standard) -> Vec<f32> {
        use ntsc_base::standard::Pulse;
        let mut v = vec![0.0f32; s.samples_per_frame()];
        let half = s.spl / 2;
        let (a, e) = ((s.active_start * s.fs) as usize, (s.active_end * s.fs) as usize);
        let third = (e - a) / 3;
        for (line, info) in v.chunks_exact_mut(s.spl).zip(s.line_table(0)) {
            if let Some((row, _)) = info.video {
                line[s.lead + a..s.lead + e].fill(0.3 * s.v_white);
                line[s.lead + a + third..s.lead + a + 2 * third].fill(0.9 * s.v_white);
                if (300..360).contains(&row) {
                    for (k, x) in line[s.lead + a..s.lead + e].iter_mut().enumerate() {
                        if (k / 9) % 3 == 0 {
                            *x = s.v_white;
                        }
                    }
                }
            }
            for (k, p) in [(0, info.first), (half, info.second)] {
                let w = match p {
                    Pulse::HSync => s.hsync_w,
                    Pulse::Eq => s.eq_w,
                    Pulse::Broad => s.broad_w,
                    Pulse::None => 0.0,
                };
                let o = s.lead + k;
                line[o..(o + (w * s.fs) as usize).min(s.spl)].fill(s.v_sync);
            }
        }
        v
    }

    /// (v0.8.115) `frames` frames of the window picture with the programme audio `gen(t)` (L, R);
    /// the sound out of the last `keep` frames (L, R) and the 48 kHz index of its first sample.
    fn run_sound(sys: System, set: &[(&str, f32)], frames: usize, keep: usize, gen: impl Fn(f64) -> (f32, f32)) -> (Vec<f32>, Vec<f32>, usize) {
        run_sound_pic(sys, set, frames, keep, gen, window_frame)
    }

    fn run_sound_pic(sys: System, set: &[(&str, f32)], frames: usize, keep: usize, gen: impl Fn(f64) -> (f32, f32), pic: fn(&Standard) -> Vec<f32>) -> (Vec<f32>, Vec<f32>, usize) {
        use ntsc_base::stage::AUDIO_RATE;
        let s = Standard::new(sys);
        let mut c = Catv::new(&s);
        for (k, v) in set {
            c.params_mut().set(k, *v);
        }
        let n = s.samples_per_frame();
        let per = n as f64 / s.fs * AUDIO_RATE;
        let pic = pic(&s);
        let (mut l, mut r, mut a0) = (Vec::new(), Vec::new(), 0);
        for f in 0..frames {
            let (s0, s1) = ((f as f64 * per).round() as usize, ((f + 1) as f64 * per).round() as usize);
            let (al, ar): (Vec<f32>, Vec<f32>) = (s0..s1).map(|j| gen(j as f64 / AUDIO_RATE)).unzip();
            let ctx = Ctx { std: &s, frame: f as u64, abs_start: (f * n) as u64 };
            let mut b = Block { video: pic.clone(), audio: al, audio_r: ar, ..Block::new() };
            c.process(&ctx, &mut b);
            assert_eq!(b.audio.len(), s1 - s0);
            if f + keep >= frames {
                if l.is_empty() {
                    a0 = s0;
                }
                l.extend_from_slice(&b.audio);
                r.extend_from_slice(&b.audio_r);
            }
        }
        (l, r, a0)
    }

    /// Amplitude and phase (rad, to cos 2πft at the absolute time) of `f` Hz in x (48 kHz, its
    /// first sample at index a0), Hann window.
    fn tone(x: &[f32], a0: usize, f: f64) -> (f64, f64) {
        let nn = x.len() as f64;
        let (mut re, mut im, mut ws) = (0.0, 0.0, 0.0);
        for (j, &v) in x.iter().enumerate() {
            let w = 0.5 - 0.5 * (2.0 * PI * j as f64 / nn).cos();
            let ph = 2.0 * PI * f * (a0 + j) as f64 / ntsc_base::stage::AUDIO_RATE;
            re += w * v as f64 * ph.cos();
            im -= w * v as f64 * ph.sin();
            ws += w;
        }
        ((2.0 * re / ws).hypot(2.0 * im / ws), im.atan2(re))
    }

    /// (v0.8.115) The sound through the plant: a tone keeps its level and comes out ≈ 2.6 ms
    /// later; BTSC (NTSC-M) keeps L and R apart; the mono modulator gives (L+R)/2 on both; at a
    /// low C/N the BTSC decoder falls back to mono; PAL-B/G's FM and SECAM-L's AM sound pass.
    #[test]
    fn sound_through_the_plant() {
        let f = 200.0;
        let left = |t: f64| ((0.3 * (2.0 * PI * f * t).cos()) as f32, 0.0f32);
        let db = |a: f64| 20.0 * a.max(1e-9).log10();
        // BTSC stereo, a clean plant
        let (l, r, a0) = run_sound(System::NtscM, &[], 150, 30, left);
        let ((al, pl), (ar, _)) = (tone(&l, a0, f), tone(&r, a0, f));
        let lat = (-pl / (2.0 * PI * f)).rem_euclid(1.0 / f) * 1e3;
        eprintln!("BTSC: L {:.2} dB, R {:.1} dB under L, {lat:.2} ms", db(al / 0.3), db(al / ar));
        assert!(db(al / 0.3).abs() < 1.0, "L {al}");
        assert!(db(al / ar) > 20.0, "separation {} dB", db(al / ar));
        assert!((1.5..4.0).contains(&lat), "latency {lat} ms");
        // the mono modulator: (L+R)/2 on both sides
        let (l, r, a0) = run_sound(System::NtscM, &[("sound", 1.0)], 40, 20, left);
        let (al, ar) = (tone(&l, a0, f).0, tone(&r, a0, f).0);
        eprintln!("mono: L {:.2} dB, R {:.2} dB re 0.15", db(al / 0.15), db(ar / 0.15));
        assert!(db(al / 0.15).abs() < 1.0 && db(ar / 0.15).abs() < 1.0, "{al} {ar}");
        // a poor plant: the decoder's noise detector blends to mono
        let poor = [("amps", 64.0), ("out_dbmv", 24.0), ("nf_db", 16.0)];
        let fg = {
            let s = Standard::new(System::NtscM);
            let mut c = Catv::new(&s);
            for (k, v) in poor {
                c.params_mut().set(k, v);
            }
            figures(&c.p, &s)
        };
        let (l, r, a0) = run_sound(System::NtscM, &poor, 150, 30, left);
        let (al, ar) = (tone(&l, a0, f).0, tone(&r, a0, f).0);
        eprintln!("C/N {:.1} dB: L {:.2} dB, R {:.1} dB under L", fg.cnr, db(al / 0.3), db(al / ar));
        assert!(db(al / ar) < 6.0, "still stereo at C/N {} dB: {} dB", fg.cnr, db(al / ar));
        // PAL-B/G: mono FM (A2 is the RF link's); SECAM-L: AM
        for sys in [System::PalBG, System::SecamL] {
            let (l, r, a0) = run_sound(sys, &[], 40, 20, |t| {
                let v = (0.3 * (2.0 * PI * f * t).cos()) as f32;
                (v, v)
            });
            let (al, ar) = (tone(&l, a0, f).0, tone(&r, a0, f).0);
            eprintln!("{sys:?}: L {:.2} dB, R {:.2} dB re 0.3", db(al / 0.3), db(ar / 0.3));
            assert!(db(al / 0.3).abs() < 1.0 && db(ar / 0.3).abs() < 1.0, "{sys:?}: {al} {ar}");
        }
        // the start: no click while the filters and the reference fill (v0.8.115: −9 dB)
        let (l, r, _) = run_sound(System::NtscM, &[], 4, 4, |_t| (0.0, 0.0));
        let peak = l.iter().chain(&r).fold(0.0f32, |m, &v| m.max(v.abs()));
        eprintln!("start, silence in: peak {:.1} dB", db(peak as f64));
        assert!(peak < 0.003, "{peak}");
        // a strong micro-reflection: the FM sound keeps its level (multipath distorts it a little;
        // L = R: the stereo blend's settling stays out of it)
        let both = |t: f64| {
            let v = (0.3 * (2.0 * PI * f * t).cos()) as f32;
            (v, v)
        };
        let (l, _, a0) = run_sound(System::NtscM, &[("refl1_dbc", -10.0), ("refl1_ns", 1000.0)], 40, 20, both);
        let al = tone(&l, a0, f).0;
        let h3 = tone(&l, a0, 3.0 * f).0;
        eprintln!("echo −10 dBc 1 µs: L {:.2} dB, 3rd harmonic {:.1} dB under", db(al / 0.3), db(al / h3));
        assert!(db(al / 0.3).abs() < 1.5, "{al}");
        // hum (2 % p-p): heard on AM sound (about hum / 2 / depth), not on FM
        let quiet = |_t: f64| (0.0f32, 0.0f32);
        for (sys, mains) in [(System::SecamL, 50.0), (System::PalBG, 50.0)] {
            let (l, _, a0) = run_sound(sys, &[("hum_pct", 2.0)], 40, 25, quiet);
            let h = tone(&l, a0, mains).0;
            eprintln!("{sys:?}, hum 2 %: {:.1} dB re full scale", db(h));
            if sys == System::SecamL {
                assert!((db(h) - db(0.01 / 0.8)).abs() < 2.0, "{h}");
            } else {
                assert!(db(h) < -80.0, "{h}");
            }
        }
    }

    /// (v0.8.115) What the picture puts in the sound (silence in; a whole frame with its
    /// vertical interval and a caption band; a quiet plant; dB re full deviation): intercarrier
    /// mono takes the vision carrier's quadrature — the line-rate whine at fH under the
    /// de-emphasis, more of it tuned down the Nyquist slope; quasi-split's narrow reference
    /// keeps it out; BTSC's pilot filter takes it out of the sum.
    #[test]
    fn sound_whine_from_the_picture() {
        let quiet = |_t: f64| (0.0f32, 0.0f32);
        let hi = [("sound", 1.0), ("nf_db", 4.0), ("amp_gain_db", 10.0), ("cnr_he_db", 80.0)];
        let mut fh = Vec::new();
        for (name, extra) in [
            ("intercarrier, PLL detector", vec![]),
            ("intercarrier, PLL, −400 kHz", vec![("tune_khz", -400.0)]),
            ("quasi-split, −400 kHz", vec![("tune_khz", -400.0), ("sound_if", 1.0)]),
            ("intercarrier, BTSC", vec![("sound", 0.0)]),
            ("intercarrier, envelope detector", vec![("detector", 0.0)]),
        ] {
            let mut set: Vec<(&str, f32)> = hi.to_vec();
            set.extend(extra);
            let (l, _, a0) = run_sound_pic(System::NtscM, &set, 60, 30, quiet, vbi_frame);
            let w = 20.0 * tone(&l, a0, 15_734.264).0.max(1e-12).log10();
            eprintln!("{name}: fH {w:.1} dB");
            fh.push(w);
        }
        assert!(fh[0] < -55.0, "{fh:?}");
        assert!(fh[1] > fh[0] + 3.0, "{fh:?}");
        assert!(fh[2] < fh[1] - 12.0, "{fh:?}");
        assert!(fh[3] < -100.0, "{fh:?}");
        // (the envelope detector beats against the carrier's own phase, the PLL against its
        //  loop's: no less whine — (v0.8.136) its loop at a real one's 18 kHz follows the line
        //  rate nearly whole: about the same)
        assert!(fh[4] >= fh[0], "{fh:?}");
    }

    /// The synchronous detector holds the carrier over the whole fine-tuning range (v0.8.114:
    /// the type-2 loop alone lost it past about ±120 kHz and the picture beat): at ±250 and
    /// ±450 kHz the picture is the one at 0 but for what the IF slope does to it.
    #[test]
    fn sync_detector_catches_the_tuning_range() {
        let s = Standard::new(System::NtscM);
        let base = run(System::NtscM, &[], 3);
        for k in [-450.0, -250.0, 250.0, 450.0] {
            let v = run(System::NtscM, &[("tune_khz", k)], 3);
            let (all, act) = diffs(&s, &base, &v);
            eprintln!("{k} kHz: {all:.4} V over the lines, {act:.4} V over the picture");
            assert!(all < 0.03 && act < 0.03, "{k} kHz: {all} V, {act} V");
        }
    }

    /// The detector's loop locks (the frequency aid off) and stays locked, at 0 and across the
    /// fine-tuning range, scrambled too.
    #[test]
    fn sync_detector_locks() {
        let s = Standard::new(System::NtscM);
        for set in [&[][..], &[("tune_khz", 450.0)][..], &[("tune_khz", -450.0)][..], &[("scramble", 2.0)][..], &[("scramble", 4.0)][..], &[("white", 1.0)][..]] {
            let mut c = Catv::new(&s);
            for (k, v) in set {
                c.params_mut().set(k, *v);
            }
            // (a white picture: the carrier at 12.5 % most of each line)
            let white = set.iter().any(|p| p.0 == "white");
            let mut frame = window_frame(&s);
            if white {
                let (a, e) = ((s.active_start * s.fs) as usize, (s.active_end * s.fs) as usize);
                for line in frame.chunks_exact_mut(s.spl) {
                    line[s.lead + a..s.lead + e].fill(s.v_white);
                }
            }
            let n = s.samples_per_frame() as u64;
            for f in 0..3 {
                let ctx = Ctx { std: &s, frame: f, abs_start: f * n };
                let mut b = Block { video: frame.clone(), ..Block::new() };
                c.process(&ctx, &mut b);
            }
            eprintln!("{set:?}: lock {:.3}, hunting {}", c.pll.lock, c.pll.hunt);
            assert!(!c.pll.hunt && c.pll.lock > LOCK_ON, "{set:?}: lock {}, hunting {}", c.pll.lock, c.pll.hunt);
        }
    }

    /// Scrambled and descrambled, the picture is the clear one (the gate's restored edges
    /// aside); not descrambled, it is not.
    #[test]
    fn descrambler_restores_the_picture() {
        let s = Standard::new(System::NtscM);
        let clean = run(System::NtscM, &[], 3);
        for (scr, inv) in [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (4.0, 0.0), (0.0, 1.0), (0.0, 2.0), (3.0, 2.0)] {
            let on = run(System::NtscM, &[("scramble", scr), ("invert", inv)], 3);
            let off = run(System::NtscM, &[("scramble", scr), ("invert", inv), ("descrambler", 0.0)], 3);
            let (d_on, d_off) = (diffs(&s, &clean, &on).0, diffs(&s, &clean, &off).0);
            eprintln!("scramble {scr} invert {inv}: descrambled {d_on:.4} V, not {d_off:.4} V");
            assert!(d_on < 0.01 && d_off > 0.04, "scramble {scr} invert {inv}: {d_on} V descrambled, {d_off} V not");
        }
    }

    /// The second-order beats follow the channel raster: ±1.25 MHz on the 6 MHz plans (and
    /// ±0.75 MHz from channels 5 and 6 on STD), ±0.25 MHz on 7 MHz, ±0.75 MHz on 8 MHz; HRC
    /// zero-beats.
    #[test]
    fn cso_follows_the_channel_raster() {
        use System::*;
        for (sys, plan, want) in [
            (NtscM, 0, vec![1.25e6, -1.25e6, 0.75e6, -0.75e6]),
            (NtscM, 1, vec![1.25e6, -1.25e6]),
            (NtscM, 2, vec![0.0]),
            (PalBG, 0, vec![0.25e6, -0.25e6]),
            (PalI, 0, vec![-0.75e6, 0.75e6]),
            (SecamL, 1, vec![-0.75e6, 0.75e6]),
        ] {
            let s = Standard::new(sys);
            let mut c = Catv::new(&s);
            c.params_mut().set("plan", plan as f32);
            c.update_clusters();
            let got: Vec<f64> = c.clusters.iter().filter(|c| c.0 == 1 || c.0 == 2).map(|c| c.1.fc).collect();
            assert_eq!(got, want, "{sys:?} plan {plan}");
            assert!(got.iter().all(|f| f.abs() == cso_offset(&s, plan).abs() || f.abs() == 0.75e6));
        }
    }

    /// The filter is the plain convolution, the last short hop too; the noise lands on each
    /// line from its own offset in the table, wrapping round its end.
    #[test]
    fn filter_is_the_convolution() {
        let mut rng = Rng(7);
        let taps = 63;
        let hr: Vec<f32> = (0..taps).map(|_| rng.gauss()).collect();
        let hi: Vec<f32> = (0..taps).map(|_| rng.gauss()).collect();
        let fc = FftConv::new(&hr, &hi, 256);
        let body = 3 * fc.hop + 77;
        let ext: Vec<f32> = (0..taps - 1 + body).map(|_| rng.gauss()).collect();
        let (mut r, mut i) = (vec![0.0f32; body], vec![0.0f32; body]);
        fc.run(&ext, &mut r, &mut i, None);
        let m = taps - 1;
        for g in 0..body {
            let (mut yr, mut yi) = (0.0f64, 0.0f64);
            for t in 0..taps {
                let x = ext[g + m - t] as f64;
                yr += hr[t] as f64 * x;
                yi += hi[t] as f64 * x;
            }
            assert!((r[g] as f64 - yr).abs() < 1e-3 && (i[g] as f64 - yi).abs() < 1e-3, "sample {g}: {} {} against {yr} {yi}", r[g], i[g]);
        }
        // the noise: line l from offsets[l], wrapping round the table's end
        let spl = 100;
        let nr: Vec<f32> = (0..NOISE_LEN).map(|k| k as f32).collect();
        let ni: Vec<f32> = (0..NOISE_LEN).map(|k| -(k as f32)).collect();
        let offsets: Vec<usize> = (0..body.div_ceil(spl)).map(|l| if l == 2 { NOISE_LEN - 30 } else { 1000 * l }).collect();
        let nz = Noise { nr: &nr, ni: &ni, offsets: &offsets, spl, sigma: 1.0 };
        let (mut r2, mut i2) = (r.clone(), i.clone());
        fc.run(&ext, &mut r2, &mut i2, Some(&nz));
        for g in 0..body {
            let t = ((offsets[g / spl] + g % spl) % NOISE_LEN) as f32;
            let tol = 1e-3 + 1e-6 * t;
            assert!(((r2[g] - r[g]) - t).abs() <= tol && ((i2[g] - i[g]) + t).abs() <= tol, "sample {g}: {} {} against {t}", r2[g] - r[g], i2[g] - i[g]);
        }
    }

    /// Fine-tuned, the noise table is the base one turned by −2π·tune·t/fs at its sample t
    /// (its spectrum moved with the IF curve).
    #[test]
    fn noise_follows_the_fine_tuning() {
        let s = Standard::new(System::NtscM);
        let mut c = Catv::new(&s);
        let tune = 237e3;
        c.tune_noise(tune);
        let shift = tune / s.fs;
        for t in [0usize, 1, 4095, 4096, 100_000, NOISE_LEN - 1] {
            let (sn, cs) = (-2.0 * PI * frac64(shift * t as f64)).sin_cos();
            let (a, b) = (c.noise_r0[t] as f64, c.noise_i0[t] as f64);
            let (er, ei) = (a * cs - b * sn, a * sn + b * cs);
            assert!((c.noise_r[t] as f64 - er).abs() < 1e-5 && (c.noise_i[t] as f64 - ei).abs() < 1e-5, "sample {t}");
        }
        // (back at 0: the base table)
        c.tune_noise(0.0);
        assert_eq!(c.noise_r, c.noise_r0);
    }

    /// Bench (not a guard): ms a frame of the stage alone, default and busy, with its sections
    /// (--ignored --nocapture).
    #[test]
    #[ignore]
    fn bench_catv() {
        let s = Standard::new(System::NtscM);
        let busy: &[(&str, f32)] = &[("amps", 32.0), ("out_dbmv", 44.0), ("scramble", 3.0), ("hum_pct", 1.0), ("ingress_n", 2.0)];
        for (name, set) in [("default", &[][..]), ("busy", busy), ("envelope", &[("detector", 0.0)][..]), ("turning fine tune", &[("tune_khz", 0.0)][..]), ("turning tilt", &[("tilt_db", 0.0)][..])] {
            let mut c = Catv::new(&s);
            for (k, v) in set {
                c.params_mut().set(k, *v);
            }
            // (a knob turned every frame: the filter / noise rebuilt)
            let turning = name.starts_with("turning");
            let n = s.samples_per_frame() as u64;
            let frame = window_frame(&s);
            let frames = 40;
            let mut t = std::time::Duration::ZERO;
            for f in 0..frames {
                ntsc_base::prof::ON.store(f >= 10, std::sync::atomic::Ordering::Relaxed);
                let ctx = Ctx { std: &s, frame: f as u64, abs_start: f as u64 * n };
                let mut b = Block { video: frame.clone(), ..Block::new() };
                if turning {
                    let k = set[0].0;
                    c.params_mut().set(k, (f % 7) as f32 * 0.5);
                }
                let t0 = std::time::Instant::now();
                c.process(&ctx, &mut b);
                if f >= 10 {
                    t += t0.elapsed();
                }
            }
            ntsc_base::prof::ON.store(false, std::sync::atomic::Ordering::Relaxed);
            eprintln!("{name}: {:.2} ms a frame", t.as_secs_f64() * 1e3 / (frames - 10) as f64);
            ntsc_base::prof::report(frames - 10);
            ntsc_base::prof::reset();
        }
    }

    /// Bench (not a guard): the vision filter and the noise a frame, the noise added in the
    /// filter's hops against a pass of its own (the v0.8.113 way) (--ignored).
    #[test]
    #[ignore]
    fn bench_filter() {
        let s = Standard::new(System::NtscM);
        let n = s.samples_per_frame();
        let mut rng = Rng(3);
        let hr: Vec<f32> = (0..COMB_TAPS).map(|_| rng.gauss() * 0.01).collect();
        let hi: Vec<f32> = (0..COMB_TAPS).map(|_| rng.gauss() * 0.01).collect();
        let fc = FftConv::new(&hr, &hi, FFT_N);
        let ext: Vec<f32> = (0..COMB_TAPS - 1 + n).map(|_| rng.gauss()).collect();
        let nr: Vec<f32> = (0..NOISE_LEN).map(|_| rng.gauss()).collect();
        let ni: Vec<f32> = (0..NOISE_LEN).map(|_| rng.gauss()).collect();
        let offsets: Vec<usize> = (0..n.div_ceil(s.spl)).map(|_| (rng.next_u64() % NOISE_LEN as u64) as usize).collect();
        let nz = Noise { nr: &nr, ni: &ni, offsets: &offsets, spl: s.spl, sigma: 0.01 };
        let (mut r, mut i) = (vec![0.0f32; n], vec![0.0f32; n]);
        for round in 0..2 {
            let t0 = std::time::Instant::now();
            for _ in 0..20 {
                fc.run(&ext, &mut r, &mut i, Some(&nz));
            }
            let t1 = std::time::Instant::now();
            for _ in 0..20 {
                fc.run(&ext, &mut r, &mut i, None);
                r.par_chunks_mut(s.spl).zip(i.par_chunks_mut(s.spl)).enumerate().for_each(|(l, (r, i))| add_noise(&nz, l * s.spl, r, i));
            }
            let t2 = std::time::Instant::now();
            eprintln!("round {round}: noise in the hops {:.2} ms, a pass of its own {:.2} ms", (t1 - t0).as_secs_f64() * 50.0, (t2 - t1).as_secs_f64() * 50.0);
        }
    }

    /// The plant's figures: the defaults (one amplifier at 34 dBmV after a 22 dB span, NF 8 dB:
    /// C/N 63.0 dB in 4.2 MHz, 60.9 with the headend's 65 dB) and a long cascade (32 at 44
    /// dBmV: the references + 20·log 32 / 15·log 32).
    #[test]
    fn plant_figures() {
        let s = Standard::new(System::NtscM);
        let mut c = Catv::new(&s);
        let f = figures(c.params(), &s);
        let cnr_amp = 12.0 + 59.2 - 8.0 - 10.0 * (4.2f64 / 4.0).log10();
        assert!((f.amp_in - 12.0).abs() < 1e-9 && (f.cnr_plant - cnr_amp).abs() < 1e-9, "{f:?}");
        assert!((f.cnr - 60.87).abs() < 0.01, "{f:?}");
        assert!((f.ctb + 92.0).abs() < 1e-9 && (f.cso + 84.0).abs() < 1e-9 && (f.xmod + 90.0).abs() < 1e-9, "{f:?}");
        c.params_mut().set("amps", 32.0);
        c.params_mut().set("out_dbmv", 44.0);
        let f = figures(c.params(), &s);
        let n = 32f64.log10();
        assert!((f.ctb - (-72.0 + 20.0 * n)).abs() < 1e-9 && (f.cso - (-74.0 + 15.0 * n)).abs() < 1e-9, "{f:?}");
        assert!((f.cnr_plant - (cnr_amp + 10.0 - 10.0 * n)).abs() < 1e-9, "{f:?}");
    }
}
