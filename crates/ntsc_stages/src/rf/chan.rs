//! (v0.8.136) The RF link's channel models, after four critics: fractional delays by a windowed
//! sinc (the echoes' and the aircraft's), the aircraft's flyover (its delay, Doppler and level
//! from the geometry), impulse-noise clusters (random traffic or one engine's regular firing),
//! slow log-normal fading, the co-channel carrier's wander, phase-continuous oscillators.

use ntsc_base::dsp::Rng;
use std::f64::consts::PI;

/// Taps of the fractional-delay kernel and the samples the direct path runs late by so a delay
/// under that stays causal (`frac_taps`: taps for x[m − 8 … m + 7] around the delayed sample).
pub const SINC_N: usize = 16;
pub const DPRE: usize = 8;

/// A Kaiser-windowed sinc (β = 6) delaying by `mu` ∈ [0, 1) samples: x(m − mu) ≈ Σᵢ w[i]·x[m + i −
/// 8], i = 0 … 15 (error < 0.03 dB / 0.1° up to 0.37 fs). Linear interpolation before filtered
/// the ghost by the delay's fraction: at half a sample −3 dB at the colour subcarrier, −5 dB at
/// the sound carrier, −8 dB at NICAM — sweeping the knob pulsed the ghost's colour.
pub fn frac_taps(mu: f64) -> [f32; SINC_N] {
    let i0 = |x: f64| {
        let (mut s, mut t, mut k) = (1.0f64, 1.0f64, 1.0f64);
        while t > 1e-12 * s {
            t *= (x / (2.0 * k)).powi(2);
            s += t;
            k += 1.0;
        }
        s
    };
    let beta = 6.0;
    let den = i0(beta);
    let mut w = [0.0f32; SINC_N];
    let mut sum = 0.0f64;
    for (i, o) in w.iter_mut().enumerate() {
        // tap i sits at offset (i − 8) from m; the wanted point at −mu
        let u = (i as f64 - 8.0) + mu;
        let s = if u.abs() < 1e-12 { 1.0 } else { (PI * u).sin() / (PI * u) };
        let r = u / 8.0;
        let win = if r.abs() < 1.0 { i0(beta * (1.0 - r * r).sqrt()) / den } else { 0.0 };
        let v = s * win;
        *o = v as f32;
        sum += v;
    }
    // (unity at DC)
    for o in w.iter_mut() {
        *o = (*o as f64 / sum) as f32;
    }
    w
}

/// (v0.8.136, critic) An aircraft crossing the transmitter–receiver path (TX and receiver 30 km
/// apart; the aircraft flies square to the path over its midpoint at the height that gives the
/// set delay at the crossing): the extra path Δ(t) = 2·√((D/2)² + H² + (v·t)²) − D, its delay
/// Δ/c, its RF phase −2π·f·Δ/c (the Doppler −f/c·dΔ/dt: zero at the crossing, the fades slowest
/// and deepest there, up to 2v·f/c far off — 160 Hz at 200 MHz and 120 m/s), its level falling
/// off as 1/R² away from the crossing. One pass every `every` s, the crossing in its middle.
pub struct Flyover {
    pub d_m: f64,
    pub h_m: f64,
    pub v: f64,
    pub every: f64,
    pub f_rf: f64,
}

/// The TX–receiver distance of the flyover geometry (m).
pub const FLY_D: f64 = 30_000.0;
const C_LIGHT: f64 = 299_792_458.0;

impl Flyover {
    /// The geometry for a delay of `tau0` s at the crossing.
    pub fn new(tau0: f64, v: f64, every: f64, f_rf: f64) -> Self {
        let d = FLY_D;
        let h2 = (0.5 * (C_LIGHT * tau0 + d)).powi(2) - (0.5 * d).powi(2);
        Flyover { d_m: d, h_m: h2.max(1.0).sqrt(), v, every, f_rf }
    }
    /// At `t` s: (delay s, the RF phase rad, level re the crossing's).
    pub fn at(&self, t: f64) -> (f64, f64, f64) {
        let tp = (t / self.every).fract() * self.every - 0.5 * self.every;
        let r0 = (0.25 * self.d_m * self.d_m + self.h_m * self.h_m).sqrt();
        let x = self.v * tp;
        let r = (r0 * r0 + x * x).sqrt();
        let delta = 2.0 * r - self.d_m;
        let tau = delta / C_LIGHT;
        let ph = -2.0 * PI * (self.f_rf * tau).fract();
        (tau, ph, (r0 / r).powi(2))
    }
}

/// (v0.8.136, critic) Impulse noise as a spark makes it: each event a cluster of single-sample
/// impulses (random phase, the receiver's IF making each a 0.2 µs dot; their count geometric,
/// mean 3, at most 10; 0.5–10 µs apart), the events Poisson (traffic) or regular (one engine,
/// ±2 % jitter); a cluster crossing the frame's end is finished in the next.
pub struct Impulses {
    /// The next event's time (samples from the block's start), the impulses still to come
    /// (samples from the block's start, phase cycles, amplitude scale).
    wait: f64,
    pending: Vec<(f64, f32, f32)>,
}

impl Default for Impulses {
    fn default() -> Self {
        Impulses { wait: -1.0, pending: Vec::new() }
    }
}

impl Impulses {
    pub fn reset(&mut self) {
        self.wait = -1.0;
        self.pending.clear();
    }
    /// Impulses of a block of `n` samples at `fs`: rate (events a second), `engine` (regular),
    /// amplitude (×, the impulse's peak after the IF = this × the sync tip: `amp` / |h|max) →
    /// (sample, re, im) appended to `out`.
    pub fn block(&mut self, rng: &mut Rng, n: usize, fs: f64, rate: f64, engine: bool, amp: f32, out: &mut Vec<(usize, f32, f32)>) {
        if rate <= 0.0 || amp <= 0.0 {
            self.reset();
            return;
        }
        let gap = |rng: &mut Rng| if engine { fs / rate * (1.0 + 0.04 * (rng.uniform() as f64 - 0.5)) } else { -(rng.uniform().max(1e-7) as f64).ln() * fs / rate };
        if self.wait < 0.0 {
            self.wait = gap(rng);
        }
        while self.wait < n as f64 {
            // a cluster: geometric count (mean 3, at most 10)
            let mut t = self.wait;
            let mut k = 0;
            loop {
                let a = amp * (0.5 + 0.5 * rng.uniform());
                self.pending.push((t, rng.uniform(), a));
                k += 1;
                if k >= 10 || rng.uniform() < 1.0 / 3.0 {
                    break;
                }
                t += (0.5 + 9.5 * rng.uniform() as f64) * 1e-6 * fs;
            }
            self.wait += gap(rng);
        }
        self.wait -= n as f64;
        let mut keep = Vec::new();
        for &(t, ph, a) in &self.pending {
            if t < n as f64 {
                let (s, c) = (2.0 * PI * ph as f64).sin_cos();
                out.push((t as usize, a * c as f32, a * s as f32));
            } else {
                keep.push((t - n as f64, ph, a));
            }
        }
        self.pending = keep;
    }
}

/// (v0.8.136, critic) Slow fading: a log-normal level (rms `sigma_db`) whose dB value is a
/// Gauss–Markov process with correlation time `tau` s, stepped once a line.
#[derive(Default)]
pub struct Fading {
    x: f64,
}

impl Fading {
    /// The gain for the next `lines` lines of `dt` s each.
    pub fn lines(&mut self, rng: &mut Rng, sigma_db: f64, tau: f64, dt: f64, lines: usize, out: &mut Vec<f32>) {
        out.clear();
        if sigma_db <= 0.0 {
            self.x = 0.0;
            out.resize(lines, 1.0);
            return;
        }
        let a = (-dt / tau.max(1e-3)).exp();
        let b = (1.0 - a * a).sqrt();
        for _ in 0..lines {
            self.x = a * self.x + b * rng.gauss() as f64;
            out.push(10f64.powf(sigma_db * self.x / 20.0) as f32);
        }
    }
}

/// A phase-continuous oscillator (cycles): its phase carried across blocks whatever its frequency
/// does ((v0.8.136, critic) the tuner's absolute-time oscillator jumped its phase at every change
/// of the tuning — with the AFT, every frame).
#[derive(Default, Clone, Copy)]
pub struct PhaseAcc {
    pub ph: f64,
}

impl PhaseAcc {
    /// The phase (cycles) at sample `k` of a block at `freq` Hz (rate `fs`).
    #[inline]
    pub fn at(&self, k: usize, freq: f64, fs: f64) -> f64 {
        (self.ph + k as f64 * freq / fs).fract()
    }
    /// Advance by a block of `n` samples.
    pub fn advance(&mut self, n: usize, freq: f64, fs: f64) {
        self.ph = (self.ph + n as f64 * freq / fs).rem_euclid(1.0);
    }
}

/// x ← x·e^{j2π·φ(k)}, φ from `acc` at `freq` (per 512-sample block an exact phasor, a recurrence
/// within it), for a block starting at sample `k0` of the frame.
pub fn rotate_pc(acc: &PhaseAcc, k0: usize, freq: f64, fs: f64, xr: &mut [f32], xi: &mut [f32]) {
    let w = 2.0 * PI * freq / fs;
    let (sw, cw) = w.sin_cos();
    for (b, (rb, ib)) in xr.chunks_mut(512).zip(xi.chunks_mut(512)).enumerate() {
        let p = acc.at(k0 + b * 512, freq, fs);
        let (s0, c0) = (2.0 * PI * p).sin_cos();
        let (mut c, mut s) = (c0, s0);
        for (r, i) in rb.iter_mut().zip(ib.iter_mut()) {
            let (a, bb) = (*r, *i);
            *r = a * c as f32 - bb * s as f32;
            *i = a * s as f32 + bb * c as f32;
            let t = c * cw - s * sw;
            s = c * sw + s * cw;
            c = t;
        }
    }
}

/// d += g·s·e^{j2π·φ(k)}, φ from `acc` at `freq`, for a block starting at sample `k0` of the frame.
#[allow(clippy::too_many_arguments)]
pub fn mix_add_pc(acc: &PhaseAcc, k0: usize, freq: f64, fs: f64, sr: &[f32], si: &[f32], g: f32, dr: &mut [f32], di: &mut [f32]) {
    let w = 2.0 * PI * freq / fs;
    let (sw, cw) = w.sin_cos();
    let n = dr.len().min(sr.len());
    for b in (0..n).step_by(512) {
        let e = (b + 512).min(n);
        let p = acc.at(k0 + b, freq, fs);
        let (s0, c0) = (2.0 * PI * p).sin_cos();
        let (mut c, mut s) = (c0, s0);
        for k in b..e {
            let (gc, gs) = (g * c as f32, g * s as f32);
            dr[k] += gc * sr[k] - gs * si[k];
            di[k] += gc * si[k] + gs * sr[k];
            let t = c * cw - s * sw;
            s = c * sw + s * cw;
            c = t;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The fractional delay: a tone delayed by mu samples comes out at its level (±0.03 dB) and
    /// phase (±0.1°) up to 0.37 fs.
    #[test]
    fn frac_taps_delay_a_tone() {
        for mu in [0.0, 0.25, 0.5, 0.73] {
            let w = frac_taps(mu);
            for f in [0.01, 0.1, 0.25, 0.37] {
                let (mut re, mut im) = (0.0f64, 0.0f64);
                for (i, &h) in w.iter().enumerate() {
                    // response at m: Σ w[i] e^{j2πf (i − 8)}
                    let a = 2.0 * PI * f * (i as f64 - 8.0);
                    re += h as f64 * a.cos();
                    im += h as f64 * a.sin();
                }
                let mag = 20.0 * (re.hypot(im)).log10();
                let ph = im.atan2(re);
                let want = -2.0 * PI * f * mu;
                assert!(mag.abs() < 0.03, "mu {mu} f {f}: {mag} dB");
                assert!((ph - want).abs().to_degrees() < 0.1, "mu {mu} f {f}: {} vs {}", ph.to_degrees(), want.to_degrees());
            }
        }
    }

    /// The flyover: the set delay at the crossing, no Doppler there, ±2v·f/c far off.
    #[test]
    fn flyover_geometry() {
        let f = Flyover::new(12e-6, 120.0, 600.0, 200e6);
        let (t0, _, a0) = f.at(300.0);
        assert!((t0 - 12e-6).abs() < 1e-9 && (a0 - 1.0).abs() < 1e-9, "{t0} {a0}");
        let dop = |t: f64| {
            let dt = 1e-3;
            let (p1, p2) = (f.at(t).0, f.at(t + dt).0);
            -200e6 * (p2 - p1) / dt
        };
        assert!(dop(300.0).abs() < 1.0, "{}", dop(300.0));
        let far = dop(10.0).abs();
        let lim = 2.0 * 120.0 * 200e6 / C_LIGHT;
        assert!(far < lim && far > 0.9 * lim, "{far} vs {lim}");
    }
}
