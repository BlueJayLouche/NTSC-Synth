//! Radio-band cables (`PortKind::Band`, v0.9.x radio-waves module, P2).
//!
//! A band cable carries what an antenna cable carries: one radio band as
//! complex baseband at R × the standard's sample rate (R = 2, 3, 4: the
//! SDR's "Band width"; NTSC 28.6 / 43.0 / 57.3, PAL 35.5 / 53.3 / 71.0 MS/s),
//! with its centre frequency. One `BandFrame` per video frame, frame
//! aligned (`n` · R samples for a frame of `n` video samples).
//!
//! ## Units: absolute power (owner decision RF_DESIGN I.9)
//! Samples are the complex envelope in √mW, rms-normalised: the RF signal is
//! s(t) = Re{x(t)·√2·e^{j2πf_c t}} across a 1 Ω-normalised load, so
//! mean |x|² is the power in mW. A carrier of P dBm is |x| = 10^(P/20)
//! (0 dBm ↔ |x| = 1); noise of N dBm over the band has mean |x|² = 10^(N/10).
//! A receiver maps that to its own scale with its front end: the SDR reads
//! a carrier of `ant_fs_dbm` (default −10 dBm) at 0 dBFS with RF gain 0 dB
//! (`sdr.rs`), and its transmitters leave Band out at `tx_fs_dbm` for
//! 0 dBFS. So a probe that delivers realistic dBm (a strong local VHF
//! station −30 dBm, a fringe one −70 dBm, residential man-made noise
//! ≈ −67 dBm over 53 MHz at 100 MHz) lands where a real SDR would show it.
//!
//! ## Alignment (`Align`)
//! A reader whose band differs from the cable's (centre, rate) gets the
//! part of the cable's spectrum that falls into its own band, as its
//! anti-alias filter and ADC would see it:
//! * same rate, centre within half a bin, ideal anti-alias filter: the
//!   samples themselves (no copy, no delay; the sub-bin offset is the
//!   reader's carrier rotation);
//! * otherwise a fast-convolution resampler (overlap-save, one block per
//!   TV line): FFT at the cable's rate, an integer-bin shift by the centre
//!   difference, the response, then an inverse FFT at the reader's rate.
//!   Ideal anti-alias: nothing from outside the reader's band (a
//!   time-limited Kaiser kernel, ≥ 80 dB down outside, the outermost
//!   ≈ 0.6 MHz of each edge is its transition); real: the reader's
//!   anti-alias response at the true frequency and content beyond its band
//!   folds in (complex sampling wraps), as the SDR's own transmitters beyond
//!   its band do. The kernel is centred: the band arrives p/2 video
//!   samples late (`delay_s`, ≈ 4 µs; a real IF / anti-alias filter delays
//!   by about as much). The residual sub-bin offset (≤ ½ bin ≈ 7 kHz) is
//!   again the reader's carrier rotation.
//! * a band from another standard (other base rate): silence — a band's
//!   rate belongs to its standard and the frame clocks differ (the patch
//!   bay marks such a cable).

use rayon::prelude::*;
use rustfft::{num_complex::Complex32 as C, Fft, FftPlanner};
use std::sync::Arc;

/// One frame of a radio band (see the module comment for the units).
#[derive(Clone, Debug, Default)]
pub struct BandFrame {
    /// RF frequency at the band's centre (Hz): band start + rate / 2.
    pub centre_hz: f64,
    /// Sample rate (Hz) = `r` × the standard's video rate.
    pub fs: f64,
    /// Band rate / video rate (2, 3, 4).
    pub r: u8,
    /// `n` · r samples (empty = silence).
    pub data: Vec<C>,
}

impl BandFrame {
    /// Mean power over the frame (dBm; −inf for silence).
    pub fn mean_dbm(&self) -> f64 {
        if self.data.is_empty() {
            return f64::NEG_INFINITY;
        }
        let p: f64 = self.data.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / self.data.len() as f64;
        10.0 * p.max(1e-300).log10()
    }
}

/// dBm → band amplitude (√mW): a carrier of `dbm` has |x| = this.
#[inline]
pub fn dbm_amp(dbm: f64) -> f64 {
    10f64.powf(dbm / 20.0)
}

/// Centre frequency (Hz) of a band starting at `start_mhz`, `r` × `fsv` wide.
#[inline]
pub fn centre_of(start_mhz: f64, fsv: f64, r: usize) -> f64 {
    start_mhz * 1e6 + 0.5 * r as f64 * fsv
}

/// The reader's anti-alias filter: what passes from the cable into its band.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Aa {
    /// Nothing from outside the band.
    Ideal,
    /// The SDR's real filter: flat to `edge_hz` from the centre, then
    /// `slope_db_mhz` dB per MHz (at most 140 dB); beyond the band edge the
    /// rest folds in (complex sampling wraps).
    Real { edge_hz: f64, slope_db_mhz: f64 },
}

impl Aa {
    /// Amplitude response at `f` Hz from the reader's centre (Real only).
    fn gain(&self, f: f64) -> f64 {
        match *self {
            Aa::Ideal => 1.0,
            Aa::Real { edge_hz, slope_db_mhz } => {
                let over = (f.abs() - edge_hz).max(0.0);
                10f64.powf(-(slope_db_mhz * over * 1e-6).min(140.0) / 20.0)
            }
        }
    }
}

/// How the reader takes the aligned band (see `Align::run`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Aligned {
    /// No band (unpatched, silent, another standard, a wrong length).
    None,
    /// The cable's samples as they are, still to be rotated by `res_hz`.
    Direct { res_hz: f64 },
    /// The aligned samples in the caller's buffer, still to be rotated by `res_hz`.
    Buffer { res_hz: f64 },
}

/// Overlap of the resampler's blocks, in video samples: the smallest even p
/// ≥ 12 % of a line with spl + p a product of 2, 3, 5, 7 (fast FFT sizes:
/// 910 + 114 = 1024 in 525, 1136 + 144 = 1280 in 625). The kernel spans p
/// video samples (≈ 8 µs), its transition ≈ 5 · fsv / p (≈ 0.6 MHz).
pub fn block_p(spl: usize) -> usize {
    let smooth = |mut x: usize| {
        for f in [2, 3, 5, 7] {
            while x % f == 0 {
                x /= f;
            }
        }
        x == 1
    };
    let mut p = (spl * 12).div_ceil(100).max(16);
    p += p % 2;
    while !smooth(spl + p) {
        p += 2;
    }
    p
}

/// Delay of the resampled path (s): half the kernel.
pub fn delay_s(spl: usize, fsv: f64) -> f64 {
    (block_p(spl) / 2) as f64 / fsv
}

/// Stopband of the kernel window (dB) and its Kaiser β (Kaiser's formula).
const STOP_DB: f64 = 80.0;

fn bessel_i0(x: f64) -> f64 {
    let (mut s, mut t, mut k) = (1.0f64, 1.0f64, 1.0f64);
    while t > 1e-14 * s {
        t *= (0.5 * x / k) * (0.5 * x / k);
        s += t;
        k += 1.0;
    }
    s
}

#[derive(Clone, Copy, PartialEq, Debug)]
struct PlanKey {
    r1: usize,
    r2: usize,
    s: i64,
    spl: usize,
    fsv: u64,
    aa: [u64; 3],
}

struct Plan {
    key: PlanKey,
    n1: usize,
    n2: usize,
    h1: usize,
    h2: usize,
    p1: usize,
    d2: usize,
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    /// (input bin, output bin, gain incl. 1 / n1): Y[o] += X[i] · g
    map: Vec<(u32, u32, C)>,
}

/// Aligns a band cable to a reader's band (state across frames: the
/// resampler's overlap and the block phase reference).
#[derive(Default)]
pub struct Align {
    plan: Option<Plan>,
    /// The last p1 input samples of the previous frame.
    hist: Vec<C>,
    /// Stream index (cable samples) of this frame's first sample.
    next: u64,
}

impl Align {
    /// Forget the stream (the next resampled frame starts from silence).
    pub fn reset(&mut self) {
        self.hist.clear();
        self.next = 0;
    }

    /// Align `src` to the reader's band: `n` video samples per frame (whole
    /// lines of `spl`), rate `r2` × `fsv`, centre `c2` (Hz), its anti-alias
    /// filter `aa`. A resampled band is written to `out` (`n` · r2 samples).
    #[allow(clippy::too_many_arguments)]
    pub fn run(&mut self, src: &BandFrame, n: usize, spl: usize, fsv: f64, r2: usize, c2: f64, aa: Aa, out: &mut Vec<C>) -> Aligned {
        let r1 = src.r as usize;
        // (another standard: its rate is not R × this one's)
        if src.data.is_empty() || r1 == 0 || (src.fs - r1 as f64 * fsv).abs() > 1e-6 * src.fs || src.data.len() != n * r1 || spl == 0 || n % spl != 0 {
            self.reset();
            return Aligned::None;
        }
        let p = block_p(spl);
        let base = spl + p;
        let bin = fsv / base as f64;
        let df = src.centre_hz - c2;
        if r1 == r2 && df.abs() <= 0.5 * bin && aa == Aa::Ideal {
            self.reset();
            return Aligned::Direct { res_hz: df };
        }
        let s = (df / bin).round() as i64;
        let res_hz = df - s as f64 * bin;
        let aa_k = match aa {
            Aa::Ideal => [0, 0, 0],
            Aa::Real { edge_hz, slope_db_mhz } => [1, edge_hz.to_bits(), slope_db_mhz.to_bits()],
        };
        let key = PlanKey { r1, r2, s, spl, fsv: fsv.to_bits(), aa: aa_k };
        if self.plan.as_ref().is_none_or(|pl| pl.key != key) {
            let old = self.plan.as_ref().map(|pl| (pl.key.r1, pl.key.spl));
            self.plan = Some(make_plan(key, p, aa));
            if old != Some((r1, spl)) {
                self.reset();
            }
        }
        let pl = self.plan.as_ref().unwrap();
        let (n1, n2, h1, h2, p1, d2) = (pl.n1, pl.n2, pl.h1, pl.h2, pl.p1, pl.d2);
        if self.hist.len() != p1 {
            self.hist = vec![C::new(0.0, 0.0); p1];
        }
        let lines = n / spl;
        out.resize(n * r2, C::new(0.0, 0.0));
        let data = &src.data;
        let hist = &self.hist;
        let next = self.next as i128;
        let (fwd, inv, map) = (&pl.fwd, &pl.inv, &pl.map);
        let (sf, si) = (fwd.get_inplace_scratch_len(), inv.get_inplace_scratch_len());
        out[..lines * h2].par_chunks_mut(h2).enumerate().for_each_init(
            || (vec![C::new(0.0, 0.0); n1], vec![C::new(0.0, 0.0); n2], vec![C::new(0.0, 0.0); sf.max(si)]),
            |(xb, yb, sc), (b, o)| {
                // input [b·h1 − p1, (b + 1)·h1) of this frame (block 0: the
                // previous frame's tail first)
                if b == 0 {
                    xb[..p1].copy_from_slice(hist);
                    xb[p1..].copy_from_slice(&data[..h1]);
                } else {
                    xb.copy_from_slice(&data[b * h1 - p1..b * h1 + h1]);
                }
                fwd.process_with_scratch(xb, &mut sc[..sf]);
                yb.fill(C::new(0.0, 0.0));
                for &(i1, i2, g) in map {
                    yb[i2 as usize] += xb[i1 as usize] * g;
                }
                // the shift by s bins is e^{j2π s t / n1} in stream time:
                // each block's start phase (exact integer arithmetic)
                let b0 = next - p1 as i128 + (b * h1) as i128;
                let ph = (s as i128 * b0).rem_euclid(n1 as i128) as f64 / n1 as f64;
                let w = 2.0 * std::f64::consts::PI * ph;
                let rot = C::new(w.cos() as f32, w.sin() as f32);
                inv.process_with_scratch(yb, &mut sc[..si]);
                // the centred kernel: block samples [d2, d2 + h2) are whole
                for (y, v) in o.iter_mut().zip(&yb[d2..d2 + h2]) {
                    *y = *v * rot;
                }
            },
        );
        let nd = data.len();
        self.hist.copy_from_slice(&data[nd - p1..]);
        self.next += nd as u64;
        Aligned::Buffer { res_hz }
    }
}

/// The resampler for one configuration: the kernel designed on the grid of
/// the faster rate (bins fsv / (spl + p) at both rates), time-limited to p
/// video samples by a Kaiser window, then mapped bin to bin.
fn make_plan(key: PlanKey, p: usize, aa: Aa) -> Plan {
    let PlanKey { r1, r2, s, spl, .. } = key;
    let fsv = f64::from_bits(key.fsv);
    let base = spl + p;
    let (n1, n2) = (base * r1, base * r2);
    let rm = r1.max(r2);
    let m = base * rm;
    let bin = fsv / base as f64;
    let (fs1, fs2) = (r1 as f64 * fsv, r2 as f64 * fsv);
    // window length (samples at the fast rate) and its half transition
    let lw = (p * rm) as f64;
    let half_tr = 0.5 * (STOP_DB - 8.0) / (2.285 * 2.0 * std::f64::consts::PI * lw) * (rm as f64 * fsv);
    let beta = 0.1102 * (STOP_DB - 8.7);
    let signed = |i: usize, len: usize| if i < len / 2 { i as i64 } else { i as i64 - len as i64 };
    // desired response per bin k of the cable's baseband (true reader
    // frequency (k + s)·bin): inside the cable's band (its Nyquist edge less
    // the transition) × the reader's filter
    let mut g: Vec<rustfft::num_complex::Complex64> = (0..m)
        .map(|i| {
            let k = signed(i, m);
            let f1 = k as f64 * bin;
            let f2 = (k + s) as f64 * bin;
            let inside = f1.abs() <= 0.5 * fs1 - half_tr;
            let v = match aa {
                Aa::Ideal => (inside && f2.abs() <= 0.5 * fs2 - half_tr) as u8 as f64,
                Aa::Real { .. } => inside as u8 as f64 * aa.gain(f2),
            };
            rustfft::num_complex::Complex64::new(v, 0.0)
        })
        .collect();
    let mut pl64 = FftPlanner::<f64>::new();
    pl64.plan_fft_inverse(m).process(&mut g);
    // time-limit: Kaiser over ±lw/2 samples around t = 0 (circular)
    let half = lw * 0.5;
    let i0b = bessel_i0(beta);
    for (i, v) in g.iter_mut().enumerate() {
        let t = signed(i, m) as f64;
        let w = if t.abs() > half { 0.0 } else { bessel_i0(beta * (1.0 - (t / half).powi(2)).max(0.0).sqrt()) / i0b };
        *v *= w / m as f64;
    }
    pl64.plan_fft_forward(m).process(&mut g);
    let mut map = Vec::new();
    for i1 in 0..n1 {
        let k1 = signed(i1, n1);
        let gk = g[k1.rem_euclid(m as i64) as usize];
        if gk.norm() < 1e-7 {
            continue;
        }
        let k2 = k1 + s;
        // ideal: nothing outside the reader's band (folding is the real
        // filter's)
        if aa == Aa::Ideal && (k2 < -((n2 / 2) as i64) || k2 >= (n2 - n2 / 2) as i64) {
            continue;
        }
        let i2 = k2.rem_euclid(n2 as i64) as u32;
        map.push((i1 as u32, i2, C::new((gk.re / n1 as f64) as f32, (gk.im / n1 as f64) as f32)));
    }
    let mut pl = FftPlanner::<f32>::new();
    Plan { key, n1, n2, h1: spl * r1, h2: spl * r2, p1: p * r1, d2: p * r2 / 2, fwd: pl.plan_fft_forward(n1), inv: pl.plan_fft_inverse(n2), map }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The resampler's block overlap: fast FFT sizes in both line lengths.
    #[test]
    fn rf_band_block_sizes() {
        let _cap = crate::rf::test_cap::Cap::new("rf_band_block_sizes", 120.0);
        assert_eq!(block_p(910), 114);
        assert_eq!(block_p(1136), 144);
        // ≈ 4 µs: half of each kernel
        assert!((delay_s(910, 4.5e6 / 286.0 * 910.0) - 3.98e-6).abs() < 0.01e-6);
        assert!((delay_s(1136, 15625.0 * 1136.0) - 4.06e-6).abs() < 0.01e-6);
    }

    /// `frames` frames of a tone of amplitude `a` at RF `f_rf` in a band of
    /// `r1` × `fsv` around `c1`, through `Align` into `r2` × `fsv` around
    /// `c2`; returns the last frame as the reader takes it (the residual
    /// offset applied as its carrier rotation, in stream time) and the
    /// stream index of its first sample.
    #[allow(clippy::too_many_arguments)]
    fn through(spl: usize, lines: usize, fsv: f64, r1: usize, c1: f64, r2: usize, c2: f64, aa: Aa, f_rf: f64, a: f64, frames: usize) -> (Vec<C>, usize) {
        let n = spl * lines;
        let fs1 = r1 as f64 * fsv;
        let mut al = Align::default();
        let mut out = Vec::new();
        let mut last = Vec::new();
        for f in 0..frames {
            let data: Vec<C> = (0..n * r1)
                .map(|i| {
                    let t = (f * n * r1 + i) as f64 / fs1;
                    let w = 2.0 * std::f64::consts::PI * (f_rf - c1) * t;
                    C::new((a * w.cos()) as f32, (a * w.sin()) as f32)
                })
                .collect();
            let src = BandFrame { centre_hz: c1, fs: fs1, r: r1 as u8, data };
            let res = match al.run(&src, n, spl, fsv, r2, c2, aa, &mut out) {
                Aligned::Direct { res_hz } => {
                    out = src.data.clone();
                    res_hz
                }
                Aligned::Buffer { res_hz } => res_hz,
                Aligned::None => panic!("no band"),
            };
            let fs2 = r2 as f64 * fsv;
            last = out
                .iter()
                .enumerate()
                .map(|(m, v)| {
                    let t = (f * n * r2 + m) as f64 / fs2;
                    let w = 2.0 * std::f64::consts::PI * (res * t).fract();
                    *v * C::new(w.cos() as f32, w.sin() as f32)
                })
                .collect();
        }
        (last, (frames - 1) * spl * lines * r2)
    }

    /// The tone as the reader sees it, against the exact one: y(t) =
    /// a·e^{j2π(f_rf − c2)t}·e^{jφ} with a constant φ (the delay). Returns
    /// (mean amplitude / a, rms deviation / a, φ).
    fn against_tone(y: &[C], m0: usize, fs2: f64, f_rf: f64, c2: f64, a: f64) -> (f64, f64, f64) {
        let z: Vec<(f64, f64)> = y
            .iter()
            .enumerate()
            .map(|(m, v)| {
                let t = (m0 + m) as f64 / fs2;
                let w = -2.0 * std::f64::consts::PI * ((f_rf - c2) * t).fract();
                let (c, s) = (w.cos(), w.sin());
                (v.re as f64 * c - v.im as f64 * s, v.re as f64 * s + v.im as f64 * c)
            })
            .collect();
        let k = z.len() as f64;
        let mean = z.iter().fold((0.0, 0.0), |s, v| (s.0 + v.0 / k, s.1 + v.1 / k));
        let dev = (z.iter().map(|v| (v.0 - mean.0).powi(2) + (v.1 - mean.1).powi(2)).sum::<f64>() / k).sqrt();
        ((mean.0.hypot(mean.1)) / a, dev / a, mean.1.atan2(mean.0))
    }

    /// Every rate pair and a centre shift, both line lengths: a tone comes
    /// out at its RF frequency with its level (±0.01 dB), continuous across
    /// the blocks and frames, everything else (images of the resampling,
    /// block seams, the kernel's leakage) ≥ 70 dB down, delayed by exactly
    /// half the kernel (the constant phase −2π f_in·D).
    #[test]
    fn rf_band_resampler_keeps_level_and_images_are_small() {
        let _cap = crate::rf::test_cap::Cap::new("rf_band_resampler_keeps_level_and_images_are_small", 120.0);
        for (spl, fsv) in [(910usize, 4.5e6 / 286.0 * 910.0), (1136, 15625.0 * 1136.0)] {
            let p = block_p(spl);
            let bin = fsv / (spl + p) as f64;
            for (r1, r2) in [(4usize, 3usize), (3, 4), (2, 4), (4, 2), (3, 2), (2, 3), (3, 3)] {
                for shift in [0.0f64, 6.3e6, -4.71e6] {
                    let c2 = 75.5e6;
                    let c1 = c2 + shift;
                    // inside both bands, away from their edges
                    let half = 0.5 * fsv * r1.min(r2) as f64 - 1.5e6 - shift.abs();
                    let f_rf = c2 + 0.37 * half;
                    let a = 0.01; // −40 dBm
                    let (y, m0) = through(spl, 30, fsv, r1, c1, r2, c2, Aa::Ideal, f_rf, a, 3);
                    let fs2 = r2 as f64 * fsv;
                    let (lvl, dev, ph) = against_tone(&y, m0, fs2, f_rf, c2, a);
                    let tag = format!("spl {spl} ×{r1} → ×{r2} shift {shift}");
                    assert!((20.0 * lvl.log10()).abs() < 0.01, "{tag}: level {} dB", 20.0 * lvl.log10());
                    assert!(20.0 * dev.log10() < -70.0, "{tag}: residue {} dB", 20.0 * dev.log10());
                    if r1 != r2 || shift != 0.0 {
                        // the shifted / resampled path: delayed by D
                        let s = (shift / bin).round();
                        let want = -2.0 * std::f64::consts::PI * (f_rf - c1 + s * bin) * delay_s(spl, fsv);
                        let d = (ph - want).rem_euclid(2.0 * std::f64::consts::PI);
                        let d = d.min(2.0 * std::f64::consts::PI - d);
                        assert!(d < 1e-3, "{tag}: phase {ph} want {want}");
                    }
                }
            }
        }
    }

    /// Ideal anti-alias filter: a tone of the cable outside the reader's
    /// band is gone (≥ 80 dB down). Real: it folds in from the other edge
    /// (complex sampling wraps) at the filter's attenuation for its true
    /// frequency, as the SDR's own transmitters beyond its band do.
    #[test]
    fn rf_band_outside_tones_cut_or_folded() {
        let _cap = crate::rf::test_cap::Cap::new("rf_band_outside_tones_cut_or_folded", 120.0);
        let (spl, fsv) = (910usize, 4.5e6 / 286.0 * 910.0);
        let (r1, r2) = (4usize, 3usize);
        let c2 = 75.5e6;
        let fs2 = r2 as f64 * fsv;
        // 2 MHz beyond the reader's upper edge, inside the cable's band
        let f_rf = c2 + 0.5 * fs2 + 2.0e6;
        let a = 0.1;
        let (y, _) = through(spl, 30, fsv, r1, c2, r2, c2, Aa::Ideal, f_rf, a, 3);
        let p = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / y.len() as f64;
        assert!(10.0 * (p / (a * a)).log10() < -80.0, "ideal leaks {} dB", 10.0 * (p / (a * a)).log10());
        let aa = Aa::Real { edge_hz: 0.85 * 0.5 * fs2, slope_db_mhz: 6.0 };
        let (y, m0) = through(spl, 30, fsv, r1, c2, r2, c2, aa, f_rf, a, 3);
        // folded: at f_rf − fs2, attenuated by the filter at its true offset
        let (lvl, dev, _) = against_tone(&y, m0, fs2, f_rf - fs2, c2, a);
        let want = aa.gain(f_rf - c2);
        assert!((20.0 * (lvl / want).log10()).abs() < 0.05, "folded {} dB want {} dB", 20.0 * lvl.log10(), 20.0 * want.log10());
        assert!(dev < 1e-3 * want.max(1e-3), "folded tone not clean: {dev}");
    }

    /// A band of another standard (another video rate) or the wrong length
    /// is no band.
    #[test]
    fn rf_band_other_standard_is_silent() {
        let _cap = crate::rf::test_cap::Cap::new("rf_band_other_standard_is_silent", 120.0);
        let mut al = Align::default();
        let fsv = 4.5e6 / 286.0 * 910.0;
        let n = 910 * 4;
        let pal = BandFrame { centre_hz: 75e6, fs: 3.0 * 15625.0 * 1136.0, r: 3, data: vec![C::new(1.0, 0.0); n * 3] };
        assert_eq!(al.run(&pal, n, 910, fsv, 3, 75e6, Aa::Ideal, &mut Vec::new()), Aligned::None);
        let short = BandFrame { centre_hz: 75e6, fs: 3.0 * fsv, r: 3, data: vec![C::new(1.0, 0.0); n * 3 - 1] };
        assert_eq!(al.run(&short, n, 910, fsv, 3, 75e6, Aa::Ideal, &mut Vec::new()), Aligned::None);
        let ok = BandFrame { centre_hz: 75e6 + 10.0, fs: 3.0 * fsv, r: 3, data: vec![C::new(1.0, 0.0); n * 3] };
        assert_eq!(al.run(&ok, n, 910, fsv, 3, 75e6, Aa::Ideal, &mut Vec::new()), Aligned::Direct { res_hz: 10.0 });
    }
}
