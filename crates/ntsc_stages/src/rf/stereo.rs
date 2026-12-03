//! Multichannel FM TV sound: BTSC (MTS) and A2 / Zweiton, plus the shared
//! building blocks (48 kHz → composite-rate interpolation, composite-rate FM
//! modulation streams, dbx-TV style companding).
//!
//! # Rates and time bases
//! * Programme audio arrives at 48 kHz. Everything that is "audio" (band
//!   limiting, pre-emphasis, companding) is done at 48 kHz.
//! * The FM *composite* (what modulates the carrier: audio + pilot +
//!   subcarriers) is built at `fd = fs/32` (447 kHz for 525 lines, 555 kHz for
//!   625 lines) — the same rate at which the receiver's FM discriminator runs.
//!   Composite sample `c` belongs to absolute video sample `32·c`. Since
//!   `fs = spl·fH`, every fH-locked tone (BTSC pilot fH, subcarrier 2fH, SAP
//!   5fH, A2 pilot 3.5fH and its ident tone) has an exact rational phase per
//!   composite sample — the pilots really are line-locked as in the standards.
//!
//! # BTSC (US "MTS", also PAL-M Brazil) — main FM carrier composite
//! ```text
//!  (L+R)/2 · 25 kHz dev (75 µs pre-emphasis)          0 … 15 kHz
//!  pilot cos(θ), θ = 2π·fH·t      5 kHz dev            15.734 kHz
//!  dbx(L−R)/2 · cos 2θ           50 kHz dev peak       2fH ± 15 kHz (AM-DSB-SC)
//!  SAP: FM subcarrier at 5fH, ±10 kHz, 15 kHz dev      78.7 kHz
//! ```
//! Receiver: FM discriminator (shared with mono) → pilot PLL (2nd order,
//! 8 Hz) → L−R synchronous demodulation with cos 2θ̂ → identical 15 kHz
//! low-pass + fH notch in the sum and difference paths → 48 kHz → 75 µs
//! de-emphasis on the sum, dbx expander on the difference → matrix.
//! Stereo needs the pilot (level detector with hysteresis); a noise detector
//! on the quadrature product y·sin 2θ̂ (2fH ± 1.5–6 kHz: no programme there,
//! the L−R is on cos 2θ) estimates the noise density seen by the difference
//! channel (FM noise rises with frequency, so the L−R at
//! 2fH is ≈ 20 dB noisier than the L+R at baseband) and blends the L−R
//! gradually to mono as it rises — like the stereo-blend of real decoders.
//! Multipath (FM distortion of the composite), mistuning (limiter → AM/PM),
//! pilot phase jitter at low CNR and IF band limiting therefore degrade
//! separation and noise by themselves.
//!
//! ## dbx-TV companding ((v0.8.136, critic) the BTSC parameters)
//! The dbx-TV encoder (OET-60; the digital implementation of US 6,037,993): fixed pre-emphasis
//! → 2:1 wideband compressor (RMS detector) → spectral compressor (signal-dependent
//! high-frequency emphasis, RMS detector on the high band). Here:
//! * fixed pre-emphasis: the BTSC network — zeros at 408.8 Hz (the 390 µs) and 2.191 kHz, poles
//!   at 5.23 kHz and 60.3 kHz (read off the patent's 96 kHz coefficients through the bilinear
//!   transform): about +39 dB from 20 Hz to 15 kHz;
//! * wideband: gain g = REF / rms(y) (feedback detector on the encoder *output*, band-limited
//!   50 Hz–8 kHz, τ = 34.7 ms: 125 dB/s) ⇒ 2:1 in dB around REF (a 300 Hz tone 17 dB below
//!   100 % modulation), gain limited to −18 … +36 dB;
//! * spectral: S(f) = (1 + j(f/f₀)·A) / (1 + j(f/f₀)·B), A = (b + 51)/(b + 1),
//!   B = (1 + 51b)/(b + 1), f₀ = 20.1 kHz: flat at b = 1, up to ±34 dB (51:1) of high
//!   emphasis; b = √(rms_hf(y) / REF_S) from the output's high band (> 3 kHz, τ = 11.4 ms:
//!   381 dB/s), 0.0316 … 31.6. (The standard's detector band-passes are approximated by
//!   first-order sections.)
//! Because both detectors look at the transmitted signal, the decoder sees
//! the same detector inputs and inverts the encoder sample by sample
//! (feed-forward expander, exact algebraic inverse of the time-varying shelf).
//! Channel noise in quiet passages is thus pushed down by up to ~36 dB, and
//! the expander "breathes" with noise at low CNR exactly as real ones do.
//!
//! # A2 / Zweiton (IRT, B/G; also D/K and Korean NTSC-M)
//! Carrier 1 at the normal sound carrier carries M = (L+R)/2, carrier 2
//! 15.5 fH above it (B/G: 5.742 1875 MHz; 525-line Korea: 14.25 fH) carries R,
//! both FM ±50 kHz (25 kHz on 525) with the standard pre-emphasis. Carrier 2
//! also carries the identification pilot at 3.5 fH (54.6875 kHz), ±2.5 kHz,
//! AM-modulated 50 % at fH/133 = 117.5 Hz (stereo; 274.1 Hz would be dual
//! language; 525-line: 149.9 Hz). Receiver: both carriers demodulated
//! identically; L = 2M − R, R = R once the ident (pilot envelope correlated
//! with the 117.5 Hz tone, ~0.25 s integration plus a 0.5 s hold-off) says
//! stereo. Carrier 2 is 7 dB below carrier 1, so the right channel's noise
//! (which also enters L through the matrix) dominates — real A2 behaviour.

use ntsc_base::dsp::Biquad;
use std::f64::consts::PI;

// ---------------------------------------------------------------------------
// Band-limited interpolation from 48 kHz
// ---------------------------------------------------------------------------

pub const INTERP_TAPS: usize = 16;
const INTERP_PH: usize = 64;
/// Taps reach this many samples before the read position.
pub const INTERP_BACK: usize = 7;

/// Modified Bessel I0 (series), for Kaiser windows.
fn bessel_i0(x: f64) -> f64 {
    let (mut s, mut t) = (1.0, 1.0);
    for k in 1..40 {
        t *= (x / (2.0 * k as f64)).powi(2);
        s += t;
        if t < 1e-14 * s {
            break;
        }
    }
    s
}

/// Fractional-position reader for 48 kHz streams: Kaiser-windowed sinc
/// (16 taps, β = 8, cut-off 21 kHz), 64 phases with linear interpolation
/// between phases. Reading 0–15 kHz audio at a higher rate leaves images
/// (33–63 kHz) > 80 dB down, so the sum signal cannot leak into a stereo
/// subcarrier band.
pub struct Interp48 {
    t: Vec<f32>,
}

impl Interp48 {
    pub fn new() -> Self {
        let fc = 21_000.0 / 48_000.0;
        let beta = 8.0;
        let i0b = bessel_i0(beta);
        let mut t = Vec::with_capacity((INTERP_PH + 1) * INTERP_TAPS);
        for p in 0..=INTERP_PH {
            let f = p as f64 / INTERP_PH as f64;
            let mut row: Vec<f64> = (0..INTERP_TAPS)
                .map(|j| {
                    let x = j as f64 - INTERP_BACK as f64 - f;
                    let sinc = if x.abs() < 1e-12 {
                        2.0 * fc
                    } else {
                        (2.0 * PI * fc * x).sin() / (PI * x)
                    };
                    let r = x / 8.5;
                    let w = if r.abs() < 1.0 {
                        bessel_i0(beta * (1.0 - r * r).sqrt()) / i0b
                    } else {
                        0.0
                    };
                    sinc * w
                })
                .collect();
            let s: f64 = row.iter().sum();
            row.iter_mut().for_each(|v| *v /= s);
            t.extend(row.into_iter().map(|v| v as f32));
        }
        Interp48 { t }
    }

    /// Values of two equally indexed streams at fractional index `pos`
    /// (taps interpolated once).
    #[inline]
    pub fn at2(&self, x: &[f32], y: &[f32], pos: f64) -> (f32, f32) {
        let i = pos.floor();
        let pf = (pos - i) * INTERP_PH as f64;
        let p = (pf as usize).min(INTERP_PH - 1);
        let w = (pf - p as f64) as f32;
        let a = &self.t[p * INTERP_TAPS..(p + 1) * INTERP_TAPS];
        let b = &self.t[(p + 1) * INTERP_TAPS..(p + 2) * INTERP_TAPS];
        let base = i as usize - INTERP_BACK;
        let (xs, ys) = (&x[base..base + INTERP_TAPS], &y[base..base + INTERP_TAPS]);
        let (mut ax, mut ay) = (0.0f32, 0.0f32);
        for j in 0..INTERP_TAPS {
            let h = a[j] + w * (b[j] - a[j]);
            ax += xs[j] * h;
            ay += ys[j] * h;
        }
        (ax, ay)
    }

    /// Value of `x` at fractional index `pos` (needs `pos-7 ≥ 0`,
    /// `pos+9 ≤ len`).
    #[inline]
    pub fn at(&self, x: &[f32], pos: f64) -> f32 {
        let i = pos.floor();
        let pf = (pos - i) * INTERP_PH as f64;
        let p = (pf as usize).min(INTERP_PH - 1);
        let w = (pf - p as f64) as f32;
        let a = &self.t[p * INTERP_TAPS..(p + 1) * INTERP_TAPS];
        let b = &self.t[(p + 1) * INTERP_TAPS..(p + 2) * INTERP_TAPS];
        let base = i as usize - INTERP_BACK;
        let xs = &x[base..base + INTERP_TAPS];
        let mut acc = 0.0f32;
        for j in 0..INTERP_TAPS {
            acc += xs[j] * (a[j] + w * (b[j] - a[j]));
        }
        acc
    }
}

/// 48 kHz processed audio signals (up to 3) with history, absolute index
/// `h0` for element 0 (negative at start-up: zero history).
pub struct Aud48 {
    pub ch: [Vec<f32>; 3],
    pub h0: i64,
}

const AUD48_KEEP: usize = 96;

impl Aud48 {
    pub fn new() -> Self {
        Aud48 {
            ch: [
                vec![0.0; AUD48_KEEP],
                vec![0.0; AUD48_KEEP],
                vec![0.0; AUD48_KEEP],
            ],
            h0: -(AUD48_KEEP as i64),
        }
    }
    /// Drop all but the last `AUD48_KEEP` samples (call before pushing a frame).
    pub fn trim(&mut self) {
        let l = self.ch[0].len();
        if l > AUD48_KEEP {
            let k = l - AUD48_KEEP;
            for c in self.ch.iter_mut() {
                c.drain(..k);
            }
            self.h0 += k as i64;
        }
    }
    #[inline]
    pub fn at(&self, ip: &Interp48, k: usize, abs_pos: f64) -> f32 {
        ip.at(&self.ch[k], abs_pos - self.h0 as f64)
    }
    /// Channels 0 and 1 at the same position.
    #[inline]
    pub fn at2(&self, ip: &Interp48, abs_pos: f64) -> (f32, f32) {
        ip.at2(&self.ch[0], &self.ch[1], abs_pos - self.h0 as f64)
    }
}

// ---------------------------------------------------------------------------
// Composite-rate FM modulation stream
// ---------------------------------------------------------------------------

/// History kept in a composite stream (composite samples).
pub const COMP_HIST: usize = 24;

/// Modulating signal of one FM carrier at `fd = fs/32` plus its integrated
/// carrier phase. `m[i]` is composite sample `c0 + i` (video sample 32·c).
pub struct CompStream {
    pub m: Vec<f32>,
    pub phi: Vec<f64>,
    pub phf: Vec<f32>,
    pub c0: i64,
    /// Last two raw (uncompensated) samples, see `push`.
    raw: [f32; 2],
}

impl CompStream {
    pub fn new() -> Self {
        CompStream {
            m: vec![0.0; COMP_HIST],
            phi: vec![0.0; COMP_HIST],
            phf: Vec::new(),
            c0: -(COMP_HIST as i64),
            raw: [0.0; 2],
        }
    }
    /// Next composite index to generate.
    pub fn next(&self) -> i64 {
        self.c0 + self.m.len() as i64
    }
    /// Keep only the last `COMP_HIST` samples (re-based phase).
    pub fn trim(&mut self) {
        let l = self.m.len();
        if l > COMP_HIST {
            let k = l - COMP_HIST;
            self.m.drain(..k);
            self.phi.drain(..k);
            self.c0 += k as i64;
        }
        let base = self.phi[0].floor();
        self.phi.iter_mut().for_each(|p| *p -= base);
    }
    /// Append one sample with modulation `v`; carrier `fc` Hz, deviation
    /// `dev` Hz per unit, at rate `fd`: exact integral of the linearly
    /// interpolated instantaneous frequency (matches `SoundGen`).
    /// The modulator interpolates the frequency linearly between composite
    /// samples, a sinc² droop (−1.6 % at 2fH) that a continuous-time
    /// modulator does not have: a 3-tap pre-compensation
    /// (1 + (2 − z⁻¹ − z)/12 ≈ 1/sinc², one sample of latency) flattens it.
    #[inline]
    pub fn push(&mut self, v: f32, fc: f64, dev: f64, fd: f64) {
        let [r0, r1] = self.raw;
        self.raw = [r1, v];
        let v = r1 + (2.0 * r1 - r0 - v) * (1.0 / 12.0);
        let l = self.m.len();
        let (pm, pp) = (self.m[l - 1], self.phi[l - 1]);
        self.m.push(v);
        self.phi.push(pp + (fc + dev * 0.5 * (pm + v) as f64) / fd);
    }
    /// Rebuild `phf` (phase mod 1 as f32) for the modulator.
    pub fn finish(&mut self) {
        self.phf.clear();
        self.phf
            .extend(self.phi.iter().map(|&p| (p - p.floor()) as f32));
    }
}

/// fH-locked phase (cycles, [0,1)) of `mult·fH` at composite sample `c`:
/// frac(mult_num·32·c / (mult_den·spl)), exact in integers.
#[inline]
pub fn lock_phase(c: i64, spl: usize, num: i64, den: i64) -> f32 {
    let p = den * spl as i64;
    let k = (num * 32 * c).rem_euclid(p);
    (k as f64 / p as f64) as f32
}

// ---------------------------------------------------------------------------
// dbx-TV style compander
// ---------------------------------------------------------------------------

/// (v0.8.136) The wideband reference: rms of a 300 Hz tone 17 dB below 100 % modulation.
const DBX_REF: f32 = 0.1;
const DBX_REF_S: f32 = 0.05;
const DBX_GMIN: f32 = 0.125;
const DBX_GMAX: f32 = 64.0;
/// (v0.8.136) The spectral control b's range (the patent's 0.03162 … 31.62) and the spectral
/// network's corner.
const DBX_BMIN: f32 = 0.031_62;
const DBX_BMAX: f32 = 31.62;
const DBX_F0: f64 = 20_100.0;

/// One end (encoder or decoder) of the dbx-TV style compander (module doc).
#[derive(Clone)]
pub struct Dbx {
    /// Fixed (de-)emphasis (two first-order sections: the BTSC network's two zeros and poles).
    fixed: [Biquad; 2],
    /// Detector states (both driven by the *compressed* signal).
    w_hpx: f32,
    w_hpy: f32,
    w_lp: f32,
    w_ms: f32,
    s_hpx: f32,
    s_hpy: f32,
    s_ms: f32,
    a_hp_w: f32,
    a_lp_w: f32,
    a_hp_s: f32,
    k_w: f32,
    k_s: f32,
    /// Spectral shelf states: previous shelf input (u) and output (y).
    u1: f32,
    y1: f32,
    k2: f32,
    wc: f32,
}

impl Dbx {
    fn new(fs: f64, encoder: bool) -> Self {
        // the BTSC fixed network: zeros 408.8 Hz / 2191 Hz, poles 5230 Hz / 60.3 kHz
        let (z1, z2, p1, p2) = (408.8, 2191.0, 5230.0, 60_300.0);
        let fixed = if encoder {
            [Biquad::lead_lag(z1, p1, fs), Biquad::lead_lag(z2, p2, fs)]
        } else {
            [Biquad::lead_lag(p1, z1, fs), Biquad::lead_lag(p2, z2, fs)]
        };
        let a = |fc: f64| (-2.0 * PI * fc / fs).exp() as f32;
        let k = |tau: f64| (1.0 - (-1.0 / (tau * fs)).exp()) as f32;
        Dbx {
            fixed,
            w_hpx: 0.0,
            w_hpy: 0.0,
            w_lp: 0.0,
            w_ms: DBX_REF * DBX_REF,
            s_hpx: 0.0,
            s_hpy: 0.0,
            s_ms: DBX_REF_S * DBX_REF_S,
            a_hp_w: a(50.0),
            a_lp_w: 1.0 - a(8000.0),
            a_hp_s: a(3000.0),
            k_w: k(0.0347),
            k_s: k(0.0114),
            u1: 0.0,
            y1: 0.0,
            k2: (2.0 * fs) as f32,
            wc: (2.0 * PI * DBX_F0) as f32,
        }
    }
    pub fn encoder(fs: f64) -> Self {
        Self::new(fs, true)
    }
    pub fn decoder(fs: f64) -> Self {
        Self::new(fs, false)
    }

    /// Wideband gain and shelf coefficients (b0, b1, a1) for this sample.
    #[inline]
    fn coeffs(&self) -> (f32, f32, f32, f32) {
        let g = (DBX_REF / self.w_ms.max(1e-14).sqrt()).clamp(DBX_GMIN, DBX_GMAX);
        // the spectral network (1 + s·A/ω₀)/(1 + s·B/ω₀): zero at ω₀/A, pole at ω₀/B
        let b = (self.s_ms.max(1e-14).sqrt() / DBX_REF_S).sqrt().clamp(DBX_BMIN, DBX_BMAX);
        let (a_, b_) = ((b + 51.0) / (b + 1.0), (1.0 + 51.0 * b) / (b + 1.0));
        let (wz, wp) = (self.wc / a_, self.wc / b_);
        let a0 = 1.0 + self.k2 / wp;
        let b0 = (1.0 + self.k2 / wz) / a0;
        let b1 = (1.0 - self.k2 / wz) / a0;
        let a1 = (1.0 - self.k2 / wp) / a0;
        (g, b0, b1, a1)
    }

    #[inline]
    fn detect(&mut self, y: f32) {
        // wideband: 50 Hz high-pass, 8 kHz low-pass, mean square
        let h = self.a_hp_w * (self.w_hpy + y - self.w_hpx);
        self.w_hpx = y;
        self.w_hpy = h;
        self.w_lp += self.a_lp_w * (h - self.w_lp);
        self.w_ms += self.k_w * (self.w_lp * self.w_lp - self.w_ms);
        // spectral: 3 kHz high-pass, mean square
        let s = self.a_hp_s * (self.s_hpy + y - self.s_hpx);
        self.s_hpx = y;
        self.s_hpy = s;
        self.s_ms += self.k_s * (s * s - self.s_ms);
    }

    /// Encoder: x → compressed y, clipped to ±`lim` (the transmitter's
    /// deviation limit). The clip comes before the detectors and the shelf
    /// state see the sample, so they follow the transmitted value exactly as
    /// the decoder's do; after a clip the shelf input state is the one the
    /// decoder's recursion recovers from the clipped value, so encoder and
    /// decoder stay in step through an overload.
    #[inline]
    pub fn encode(&mut self, x: f32, lim: f32) -> f32 {
        let x1 = self.fixed[0].tick(x);
        let x1 = self.fixed[1].tick(x1);
        let (g, b0, b1, a1) = self.coeffs();
        let u = g * x1;
        let y = b0 * u + b1 * self.u1 - a1 * self.y1;
        let yc = y.clamp(-lim, lim);
        self.u1 = if yc == y {
            u
        } else {
            (yc + a1 * self.y1 - b1 * self.u1) / b0
        };
        self.y1 = yc;
        self.detect(yc);
        yc
    }

    /// Decoder: compressed y → x (exact inverse when fed the encoder output).
    #[inline]
    pub fn decode(&mut self, y: f32) -> f32 {
        let (g, b0, b1, a1) = self.coeffs();
        let u = (y + a1 * self.y1 - b1 * self.u1) / b0;
        self.u1 = u;
        self.y1 = y;
        self.detect(y);
        let x = self.fixed[1].tick(u / g);
        self.fixed[0].tick(x)
    }
}

// ---------------------------------------------------------------------------
// Receiver helpers
// ---------------------------------------------------------------------------

/// 15 kHz 6th-order Butterworth (+ optional notch) and DC block at `fd`.
#[derive(Clone)]
pub struct AudioPath {
    bq: [Biquad; 3],
    notch: Option<Biquad>,
    hx: f32,
    hy: f32,
    ha: f32,
}

impl AudioPath {
    pub fn new(fd: f64, notch: Option<f64>) -> Self {
        AudioPath {
            bq: [
                Biquad::lowpass(15_000.0, 0.5176, fd),
                Biquad::lowpass(15_000.0, std::f64::consts::FRAC_1_SQRT_2, fd),
                Biquad::lowpass(15_000.0, 1.9319, fd),
            ],
            notch: notch.map(|f| Biquad::notch(f, f / 900.0, fd)),
            hx: 0.0,
            hy: 0.0,
            ha: (1.0 - 2.0 * PI * 8.0 / fd) as f32,
        }
    }
    #[inline]
    pub fn tick(&mut self, x: f32) -> f32 {
        let mut y = x;
        for b in self.bq.iter_mut() {
            y = b.tick(y);
        }
        if let Some(n) = self.notch.as_mut() {
            y = n.tick(y);
        }
        let h = self.ha * (self.hy + y - self.hx);
        self.hx = y;
        self.hy = h;
        h
    }
}

/// Algebraic FM discriminator step (Δφ / 2π in cycles) between successive
/// complex samples, no atan2 (same polynomial as the main sound demod).
#[inline]
pub fn disc_cycles(prev: (f32, f32), i: f32, q: f32) -> f32 {
    let (pr, pi) = prev;
    let cross = pr * q - pi * i;
    let dot = pr * i + pi * q;
    let r2 = 0.5 * (i * i + q * q + pr * pr + pi * pi);
    half_angle(cross, r2 + dot) * (1.0 / std::f32::consts::PI)
}

/// (v0.8.136, critic) atan(y / x) for x ≥ 0 (the half phase step tan(Δφ/2) = cross / (r² + dot)),
/// the whole ±π/2 — range-reduced through atan(t) = ±π/2 − atan(1/t) beyond |t| = 1 (clamped at
/// ±1 before: a step past ±π/2 read as π/2 and a 2π noise click lost half its area, the threshold
/// crackle too quiet).
#[inline]
pub fn half_angle(y: f32, x: f32) -> f32 {
    let poly = |t: f32| {
        let t2 = t * t;
        t * (0.999_866 + t2 * (-0.330_299_5 + t2 * (0.180_141 + t2 * (-0.085_133 + t2 * 0.020_835_1))))
    };
    if y.abs() <= x.abs() {
        poly(y / (x + 1e-20))
    } else {
        std::f32::consts::FRAC_PI_2.copysign(y) - poly(x / y)
    }
}

/// BTSC composite decoder at `fd` (see module doc).
pub struct BtscRx {
    /// Pilot PLL: phase (cycles), frequency (cycles/sample).
    theta: f32,
    omega: f32,
    omega0: f32,
    kp: f32,
    ki: f32,
    /// Pilot level (≈ 0.2 = nominal 5 kHz of 25 kHz).
    pub lvl: f32,
    k_lvl: f32,
    /// (v0.8.136) The pilot's band-pass in front of the loop and the level detector (two
    /// resonators at fH, Q 8: no phase at fH). The bare composite drove them before: a loud
    /// L − R (its products at fH ± f) against the picture's line-rate buzz rectified in the
    /// phase detector's clamp — a programme-dependent phase error that put the L − R into
    /// quadrature (−1.4 dB and 14 dB separation at 3 kHz, the blend read it as noise).
    pil_bp: [Biquad; 2],
    pub stereo: bool,
    s_path: AudioPath,
    d_path: AudioPath,
    /// Noise detector: quadrature product y·sin 2θ̂, band-pass 1.5–6 kHz; (v0.8.136) the
    /// in-phase product through the same band-pass, and their smoothed correlation and the
    /// in-phase power (the programme's share of the quadrature, taken out).
    nbp: [Biquad; 5],
    nbp_i: [Biquad; 5],
    iq: (f32, f32),
    pub noise: f32,
    k_nz: f32,
    /// SAP: complex low-pass (I/Q), discriminator, scale, audio path.
    sap_lp: [Biquad; 4],
    sap_prev: (f32, f32),
    sap_k: f32,
    sap_path: AudioPath,
    /// Discriminator droop compensation state (last two samples).
    yd: [f32; 2],
    /// Block scratch: compensated composite, cos 2θ̂, 5θ̂, sin 2θ̂.
    yb: Vec<f32>,
    c2b: Vec<f32>,
    th5b: Vec<f32>,
    s2b: Vec<f32>,
}

impl BtscRx {
    pub fn new(fd: f64, fh: f64) -> Self {
        let wn = 2.0 * PI * 8.0 / fd;
        let k = |tau: f64| (1.0 - (-1.0 / (tau * fd)).exp()) as f32;
        let w0 = (fh / fd) as f32;
        BtscRx {
            theta: 0.0,
            omega: w0,
            omega0: w0,
            kp: (2.0 * 0.707 * wn) as f32,
            ki: (wn * wn) as f32,
            lvl: 0.0,
            k_lvl: k(0.03),
            pil_bp: [Biquad::bandpass(fh, 8.0, fd); 2],
            stereo: false,
            s_path: AudioPath::new(fd, Some(fh)),
            d_path: AudioPath::new(fd, Some(fh)),
            nbp: [
                Biquad::lowpass(6_000.0, 0.5176, fd),
                Biquad::lowpass(6_000.0, std::f64::consts::FRAC_1_SQRT_2, fd),
                Biquad::lowpass(6_000.0, 1.9319, fd),
                Biquad::highpass(1_500.0, 0.5412, fd),
                Biquad::highpass(1_500.0, 1.3066, fd),
            ],
            noise: 0.0,
            nbp_i: [
                Biquad::lowpass(6_000.0, 0.5176, fd),
                Biquad::lowpass(6_000.0, std::f64::consts::FRAC_1_SQRT_2, fd),
                Biquad::lowpass(6_000.0, 1.9319, fd),
                Biquad::highpass(1_500.0, 0.5412, fd),
                Biquad::highpass(1_500.0, 1.3066, fd),
            ],
            iq: (0.0, 0.0),
            k_nz: k(0.05),
            sap_lp: [
                Biquad::lowpass(22_000.0, 0.5412, fd),
                Biquad::lowpass(22_000.0, 1.3066, fd),
                Biquad::lowpass(22_000.0, 0.5412, fd),
                Biquad::lowpass(22_000.0, 1.3066, fd),
            ],
            sap_prev: (1.0, 0.0),
            sap_k: (fd / 10_000.0) as f32,
            sap_path: AudioPath::new(fd, None),
            yd: [0.0; 2],
            yb: Vec::new(),
            c2b: Vec::new(),
            th5b: Vec::new(),
            s2b: Vec::new(),
        }
    }

    /// A block of composite samples (units of the rated deviation, no
    /// de-emphasis) → sum S, difference D_c (compressed), SAP audio, all
    /// appended. Pass 1 (sequential): droop compensation + pilot PLL,
    /// storing cos 2θ̂, sin 2θ̂ (and 5θ̂ for SAP); pass 2: the sum path (+
    /// noise detector) and the difference path in parallel, then SAP.
    pub fn process(
        &mut self,
        yin: &[f32],
        want_sap: bool,
        s_out: &mut Vec<f32>,
        d_out: &mut Vec<f32>,
        sap_out: &mut Vec<f32>,
    ) {
        let n = yin.len();
        let mut y = std::mem::take(&mut self.yb);
        let mut c2 = std::mem::take(&mut self.c2b);
        let mut th5 = std::mem::take(&mut self.th5b);
        let mut s2 = std::mem::take(&mut self.s2b);
        y.clear();
        c2.clear();
        th5.clear();
        s2.clear();
        for &x in yin {
            // The sampled discriminator measures the phase step over one
            // sample (a boxcar average of the frequency, sinc droop −0.8 % at
            // 2fH): 3-tap compensation 1 + (2 − z⁻¹ − z)/24, 1 sample latency.
            let [y0, y1] = self.yd;
            self.yd = [y1, x];
            let v = y1 + (2.0 * y1 - y0 - x) * (1.0 / 24.0);
            let (c, s) = super::sincos_poly(self.theta);
            // pilot level / phase detector (on the band-passed pilot)
            let pv = self.pil_bp[0].tick(v);
            let pv = self.pil_bp[1].tick(pv);
            self.lvl += self.k_lvl * (2.0 * pv * c - self.lvl);
            let a = self.lvl.max(0.04);
            let pe = (-pv * s / (std::f32::consts::PI * a)).clamp(-0.25, 0.25);
            self.omega += self.ki * pe;
            // keep the VCO within ±1 % of nominal (crystal-controlled VCO)
            self.omega = self.omega.clamp(0.99 * self.omega0, 1.01 * self.omega0);
            if want_sap {
                th5.push(5.0 * self.theta);
            }
            let t = self.theta + self.omega + self.kp * pe;
            self.theta = t - t.floor();
            y.push(v);
            c2.push(c * c - s * s);
            s2.push(2.0 * c * s);
        }
        if self.stereo {
            if self.lvl < 0.08 {
                self.stereo = false;
            }
        } else if self.lvl > 0.12 {
            self.stereo = true;
        }
        let base = s_out.len();
        s_out.resize(base + n, 0.0);
        d_out.resize(base + n, 0.0);
        sap_out.resize(base + n, 0.0);
        let (so, dout, sapo) = (&mut s_out[base..], &mut d_out[base..], &mut sap_out[base..]);
        let (sp, dp, nbp, nbp_i, iq) = (&mut self.s_path, &mut self.d_path, &mut self.nbp, &mut self.nbp_i, &mut self.iq);
        let noise = &mut self.noise;
        let k_nz = self.k_nz;
        let k_iq = self.k_lvl;
        let (yr, c2r, s2r) = (&y, &c2, &s2);
        rayon::join(
            || {
                for j in 0..n {
                    so[j] = sp.tick(yr[j]);
                }
                // Noise: the L−R is DSB-SC on cos 2θ, so the quadrature
                // product y·sin 2θ̂ carries no programme, only the noise (and
                // multipath distortion) the difference channel sees; taken
                // 1.5–6 kHz from 2fH (the line-locked buzz lines at 2fH and
                // its field-rate sidebands stay out; L+R, pilot and SAP land
                // ≥ 15.7 kHz). (A band-pass in the gap at 52 kHz would also
                // pick up the L−R's upper band edge and the SAP sidebands:
                // loud HF stereo / SAP would blend to mono at perfect CNR.)
                // ((v0.8.136) The pilot's phase is never exact — the picture's line-rate buzz
                // sits on it — so the L − R leans into the quadrature by that angle: the part of
                // the quadrature that follows the in-phase L − R (their correlation over its
                // power, smoothed over 30 ms) is the programme's, taken out; the rest is noise.
                // Loud 1.5–6 kHz stereo read as noise and blended to mono before.)
                for ((&v, &q), &c) in yr.iter().zip(s2r.iter()).zip(c2r.iter()) {
                    let (mut nb, mut ib) = (v * q, v * c);
                    for f in nbp.iter_mut() {
                        nb = f.tick(nb);
                    }
                    for f in nbp_i.iter_mut() {
                        ib = f.tick(ib);
                    }
                    iq.0 += k_iq * (nb * ib - iq.0);
                    iq.1 += k_iq * (ib * ib - iq.1);
                    let r = nb - iq.0 / iq.1.max(1e-12) * ib;
                    *noise += k_nz * (r * r - *noise);
                }
            },
            || {
                // difference: synchronous demodulation with cos 2θ̂ (×2,
                // then /2 for the 2× injection of D_c)
                for j in 0..n {
                    dout[j] = dp.tick(yr[j] * c2r[j]);
                }
            },
        );
        if want_sap {
            for j in 0..n {
                let (c5, s5) = super::sincos_poly(th5[j]);
                let (mut i, mut q) = (y[j] * c5, -y[j] * s5);
                i = self.sap_lp[0].tick(i);
                i = self.sap_lp[1].tick(i);
                q = self.sap_lp[2].tick(q);
                q = self.sap_lp[3].tick(q);
                let f = disc_cycles(self.sap_prev, i, q);
                self.sap_prev = (i, q);
                sapo[j] = self.sap_path.tick(f * self.sap_k);
            }
        }
        self.yb = y;
        self.c2b = c2;
        self.th5b = th5;
        self.s2b = s2;
    }
}

/// A2 identification detector on carrier 2's discriminator output.
pub struct A2Ident {
    i: f32,
    q: f32,
    k1: f32,
    dc: f32,
    mi: f32,
    mq: f32,
    /// (v0.8.136) the dual-sound ident's correlator (fH/57: 274.1 Hz)
    di: f32,
    dq: f32,
    k2: f32,
    pub ratio: f32,
    pub ratio_dual: f32,
    pub level: f32,
    pub stereo: bool,
    pub dual: bool,
    hold: f32,
}

impl A2Ident {
    pub fn new(fd: f64) -> Self {
        let k = |tau: f64| (1.0 - (-1.0 / (tau * fd)).exp()) as f32;
        A2Ident {
            i: 0.0,
            q: 0.0,
            k1: k(1.0 / (2.0 * PI * 400.0)),
            dc: 0.0,
            mi: 0.0,
            mq: 0.0,
            di: 0.0,
            dq: 0.0,
            k2: k(0.25),
            ratio: 0.0,
            ratio_dual: 0.0,
            level: 0.0,
            stereo: false,
            dual: false,
            hold: 0.0,
        }
    }
    /// `pil`, `id`: receiver's nominal pilot / ident phases (cycles);
    /// `slow`: update the (slow) ident correlators on this sample (they
    /// run at 1/8 of the rate, with 8× the coefficient).
    #[inline]
    pub fn tick(&mut self, y2: f32, pil: f32, id: f32, id2: f32, slow: bool) {
        let (c, s) = super::sincos_poly(pil);
        self.i += self.k1 * (y2 * c - self.i);
        self.q += self.k1 * (-y2 * s - self.q);
        if slow {
            let env = 2.0 * (self.i * self.i + self.q * self.q).sqrt();
            let k2 = 8.0 * self.k2;
            self.dc += k2 * (env - self.dc);
            let (ci, si) = super::sincos_poly(id);
            self.mi += k2 * (env * ci - self.mi);
            self.mq += k2 * (env * si - self.mq);
            let (cd, sd) = super::sincos_poly(id2);
            self.di += k2 * (env * cd - self.di);
            self.dq += k2 * (env * sd - self.dq);
        }
    }
    /// Decision, once per block (`secs` = block duration).
    pub fn decide(&mut self, secs: f32) {
        self.level = self.dc;
        self.ratio = 2.0 * (self.mi * self.mi + self.mq * self.mq).sqrt() / self.dc.max(1e-6);
        self.ratio_dual = 2.0 * (self.di * self.di + self.dq * self.dq).sqrt() / self.dc.max(1e-6);
        // nominal pilot = 0.05 (2.5 of 50 kHz), ratio 0.5 (50 % AM) at the mode's tone
        let on = |was: bool, r: f32| if was { self.dc > 0.012 && r > 0.18 && r < 0.9 } else { self.dc > 0.02 && r > 0.3 && r < 0.75 };
        let (ws, wd) = (on(self.stereo, self.ratio), on(self.dual, self.ratio_dual));
        // (the two idents exclude each other: the stronger one wins)
        let (ws, wd) = if ws && wd { (self.ratio >= self.ratio_dual, self.ratio_dual > self.ratio) } else { (ws, wd) };
        if (ws, wd) != (self.stereo, self.dual) {
            self.hold += secs;
            if self.hold >= 0.5 {
                self.stereo = ws;
                self.dual = wd;
                self.hold = 0.0;
            }
        } else {
            self.hold = 0.0;
        }
    }
}

/// (v0.8.136, critic) EIAJ (Japan's FM-FM TV sound multiplex, 1978) receiver on the main
/// carrier's composite: the main channel (0–15 kHz: (L + R)/2, or programme A), the FM
/// subcarrier at 2 fH (±10 kHz: (L − R)/2, or programme B; injected ±20 kHz stereo / ±15 kHz
/// dual), the control carrier at 3.5 fH (±2 kHz) AM-modulated with 982.5 Hz (stereo) or
/// 922.5 Hz (dual: two programmes) — the mode the set switches to (0.25 s correlators, 0.5 s
/// hold-off).
pub struct EiajRx {
    sub_lp: [Biquad; 4],
    /// (v0.8.136) The main channel through the same 4th-order 16 kHz low-pass as the sub
    /// channel's subcarrier: the two matched in delay and response (the sub channel came 26 µs
    /// late — 28° at 3 kHz, the separation 11 dB)
    main_lp: [Biquad; 2],
    sub_prev: (f32, f32),
    sub_k: f32,
    sub_path: AudioPath,
    main_path: AudioPath,
    ctl_lp: [Biquad; 4],
    k_dc: f32,
    dc: f32,
    corr: [(f32, f32); 2],
    w_tone: [f64; 2],
    /// 0 no control signal (mono), 1 stereo, 2 dual
    pub mode: u8,
    pub ratio: [f32; 2],
    hold: f32,
    pend: u8,
}

impl EiajRx {
    pub fn new(fd: f64) -> Self {
        let k = |tau: f64| (1.0 - (-1.0 / (tau * fd)).exp()) as f32;
        EiajRx {
            sub_lp: [
                Biquad::lowpass(16_000.0, 0.5412, fd),
                Biquad::lowpass(16_000.0, 1.3066, fd),
                Biquad::lowpass(16_000.0, 0.5412, fd),
                Biquad::lowpass(16_000.0, 1.3066, fd),
            ],
            main_lp: [Biquad::lowpass(16_000.0, 0.5412, fd), Biquad::lowpass(16_000.0, 1.3066, fd)],
            sub_prev: (1.0, 0.0),
            sub_k: (fd / 10_000.0) as f32,
            sub_path: AudioPath::new(fd, None),
            main_path: AudioPath::new(fd, None),
            ctl_lp: [
                Biquad::lowpass(2_500.0, 0.5412, fd),
                Biquad::lowpass(2_500.0, 1.3066, fd),
                Biquad::lowpass(2_500.0, 0.5412, fd),
                Biquad::lowpass(2_500.0, 1.3066, fd),
            ],
            k_dc: k(0.25),
            dc: 0.0,
            corr: [(0.0, 0.0); 2],
            w_tone: [982.5 / fd, 922.5 / fd],
            mode: 0,
            ratio: [0.0; 2],
            hold: 0.0,
            pend: 0,
        }
    }

    /// A block of composite samples (units of the rated deviation, no de-emphasis), composite
    /// index `c0` of the first (for the line-locked carriers' phases) → main and sub channels
    /// appended; the mode decided once a block (`secs` long).
    pub fn process(&mut self, yin: &[f32], c0: i64, spl: usize, secs: f32, main_out: &mut Vec<f32>, sub_out: &mut Vec<f32>) {
        for (j, &y) in yin.iter().enumerate() {
            let c = c0 + j as i64;
            let ym = self.main_lp[0].tick(y);
            let ym = self.main_lp[1].tick(ym);
            main_out.push(self.main_path.tick(ym));
            // the subcarrier: mixed to 0, low-passed, FM-discriminated
            let (c2, s2) = super::sincos_poly(lock_phase(c, spl, 2, 1));
            let (mut i, mut q) = (y * c2, -y * s2);
            i = self.sub_lp[0].tick(i);
            i = self.sub_lp[1].tick(i);
            q = self.sub_lp[2].tick(q);
            q = self.sub_lp[3].tick(q);
            let f = disc_cycles(self.sub_prev, i, q);
            self.sub_prev = (i, q);
            sub_out.push(self.sub_path.tick(f * self.sub_k));
            // the control carrier's envelope and its tone
            let (c7, s7) = super::sincos_poly(lock_phase(c, spl, 7, 2));
            let (mut ci, mut cq) = (y * c7, -y * s7);
            ci = self.ctl_lp[0].tick(ci);
            ci = self.ctl_lp[1].tick(ci);
            cq = self.ctl_lp[2].tick(cq);
            cq = self.ctl_lp[3].tick(cq);
            let env = 2.0 * (ci * ci + cq * cq).sqrt();
            self.dc += self.k_dc * (env - self.dc);
            for (t, w) in self.corr.iter_mut().zip(self.w_tone) {
                let (ct, st) = super::sincos_poly((c as f64 * w).fract() as f32);
                t.0 += self.k_dc * (env * ct - t.0);
                t.1 += self.k_dc * (env * st - t.1);
            }
        }
        for (r, t) in self.ratio.iter_mut().zip(self.corr) {
            *r = 2.0 * t.0.hypot(t.1) / self.dc.max(1e-6);
        }
        // nominal control 0.08 (2 of 25 kHz), 60 % AM
        let want = if self.dc < 0.03 {
            0
        } else if self.ratio[0] > 0.3 && self.ratio[0] >= self.ratio[1] {
            1
        } else if self.ratio[1] > 0.3 {
            2
        } else {
            0
        };
        if want != self.mode {
            if want != self.pend {
                self.pend = want;
                self.hold = 0.0;
            }
            self.hold += secs;
            if self.hold >= 0.5 {
                self.mode = want;
                self.hold = 0.0;
            }
        } else {
            self.hold = 0.0;
            self.pend = want;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dbx_inverse_exact() {
        let fs = 48_000.0;
        let mut e = Dbx::encoder(fs);
        let mut d = Dbx::decoder(fs);
        let mut max_err = 0.0f32;
        let mut peak_y = 0.0f32;
        for n in 0..96_000 {
            let t = n as f64 / fs;
            // level steps from -60 dB to 0 dB
            let a = 10f64.powf(-3.0 + 3.0 * ((n / 12_000) as f64 / 7.0));
            let x = (a * (2.0 * PI * 1000.0 * t).sin() + 0.3 * a * (2.0 * PI * 7000.0 * t).sin())
                as f32;
            let y = e.encode(x, f32::INFINITY);
            peak_y = peak_y.max(y.abs());
            let z = d.decode(y);
            if n > 10 {
                max_err = max_err.max((z - x).abs() / (a as f32));
            }
        }
        assert!(max_err < 1e-3, "dbx inverse error {max_err}");
        // ((v0.8.136) the published dbx-TV: the test's top steps — 0 dB with 30 % at 7 kHz —
        // overload, as on air (the transmitter's clip holds the deviation); the compressor's
        // output stays bounded, and a full-scale 1 kHz tone alone fits 100 %)
        assert!(peak_y < 3.0, "compressed peak {peak_y}");
        let mut e = Dbx::encoder(fs);
        let mut pk = 0.0f32;
        for n in 0..48_000 {
            let y = e.encode((2.0 * PI * 1000.0 * n as f64 / fs).sin() as f32, f32::INFINITY);
            if n > 24_000 {
                pk = pk.max(y.abs());
            }
        }
        assert!(pk < 1.0, "a full-scale 1 kHz tone compresses to {pk}");
    }

    #[test]
    fn dbx_detectors_track_through_clips() {
        // overload: the encoder's output is clipped hard; its detectors must
        // still see exactly what the decoder sees
        let fs = 48_000.0;
        let mut e = Dbx::encoder(fs);
        let mut d = Dbx::decoder(fs);
        let mut clipped = 0;
        for n in 0..9_600 {
            let t = n as f64 / fs;
            let x = (2.0 * (2.0 * PI * 5000.0 * t).sin()) as f32;
            let y = e.encode(x, 0.3);
            clipped += (y.abs() == 0.3) as usize;
            d.decode(y);
        }
        assert!(clipped > 100, "test signal must clip ({clipped})");
        assert_eq!((e.w_ms, e.s_ms, e.y1), (d.w_ms, d.s_ms, d.y1));
    }

    #[test]
    fn interp_flat_and_images() {
        let ip = Interp48::new();
        // 10 kHz sine read at random fractional positions
        let x: Vec<f32> = (0..400)
            .map(|n| (2.0 * PI * 10_000.0 * n as f64 / 48_000.0).sin() as f32)
            .collect();
        let mut err = 0.0f32;
        for k in 0..1000 {
            let p = 20.0 + k as f64 * 0.3517;
            let v = ip.at(&x, p);
            let e = (2.0 * PI * 10_000.0 * p / 48_000.0).sin() as f32;
            err = err.max((v - e).abs());
        }
        assert!(err < 0.01, "interp error {err}");
    }
}
