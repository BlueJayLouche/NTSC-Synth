//! Player analog-audio receiver: recovers the two FM sound carriers from the
//! optical readout (they live in the pit duty cycle, i.e. the n = 0 term of
//! the pulse-width-modulated pit signal) and demodulates them.
//!
//! Input: the baseband part of the readout (n = 0 term of the main track:
//! sound carriers + EFM, dropouts included), which is band-limited to ~3 MHz
//! and therefore taken at the video sample rate. (The weak video-FM-sideband
//! → sound crosstalk is not modelled.)
//!
//!   baseband (fs) ─ × e^{-j2π f_c t} (exact periodic table) ─ CIC3 (10 taps)
//!   ↓4 ─ + RF noise (scaled for the MTF at f_c) ─ channel filter
//!   (Blackman, ±170 kHz) ↓4 ─ limiter/discriminator ─ 75 µs de-emphasis ─
//!   20 kHz low-pass ─ carrier-detect squelch ─ resample to 48 kHz.
//!
//! The CIC3 triple nulls fall exactly on the frequencies that alias onto the
//! channel after ↓4, the Blackman channel filter removes the other sound
//! carrier (511 kHz / 383 kHz away) and the video FM lower sideband.

use crate::filt::*;
use ntsc_base::dsp::{cubic_at, lowpass, Biquad, Rng};
use ntsc_base::stage::AUDIO_RATE;
use rayon::prelude::*;
use std::f64::consts::PI;

const D1: usize = 4;
/// table entry per block phase: 3 CIC3 pieces x (cos, -sin) x D1
const TW: usize = 6 * D1;
const D2: usize = 4;
const NZ_BITS: usize = 16;

fn gcd(a: u64, b: u64) -> u64 {
    if b == 0 { a } else { gcd(b, a % b) }
}

pub struct AudioRx {
    fs2: f64,
    dev: f64,
    nper: [usize; 2],
    /// per carrier, per D1-sample block phase: for each of the 3 CIC3 pieces k
    /// (block b-k contributes to output b): [W_k cos (D1) | -W_k sin (D1)]
    tab: [Vec<[f32; TW]>; 2],
    /// CIC3 white-noise gain per output component (rel. to the input noise sigma)
    ngain: f32,
    pend: Vec<f32>,
    /// absolute input sample index of pend[0] (multiple of D1)
    abs: u64,
    /// partial sums carried to the next blocks: [ch][re/im][piece 1 of b-1, piece 2 of b-1, piece 2 of b-2]
    carry: [[[f32; 3]; 2]; 2],
    st: Vec<[f32; 12]>,
    y1: [[Vec<f32>; 2]; 2],
    pd: [[PolyDec; 2]; 2],
    z2: [[Vec<f32>; 2]; 2],
    zprev: [(f32, f32); 2],
    de: [Biquad; 2],
    lp: [[Biquad; 2]; 2],
    buf: [Vec<f32>; 2],
    buf_base: u64,
    rpos: f64,
    lat: f64,
    nz: Vec<f32>,
    rng: Rng,
    /// carrier level (|z|^2, smoothed) per channel
    lvl: [f32; 2],
    gate: [f32; 2],
    /// (v0.8.127) the CX expanders (L, R): always tracking, applied when on
    cx: [super::cx::Cx; 2],
}

impl AudioRx {
    /// `fa` = carriers as rational multiples of fH; input rate fs = spl * fH.
    pub fn new(fa: [(u64, u64); 2], spl: usize, fs: f64, dev: f64, tau: f64, salt: u64) -> Self {
        let fs1 = fs / D1 as f64;
        let fs2 = fs1 / D2 as f64;
        // CIC3 weights (box * box * box, D1 each), 3 D1 - 2 taps, unity DC gain
        let mut w = [0f64; 3 * D1];
        let g3 = 1.0 / (D1 * D1 * D1) as f64;
        for i in 0..D1 {
            for j in 0..D1 {
                for k in 0..D1 {
                    w[i + j + k] += g3;
                }
            }
        }
        let ngain = (w.iter().map(|v| v * v).sum::<f64>() * 0.5).sqrt() as f32;
        let mut tab: [Vec<[f32; TW]>; 2] = [Vec::new(), Vec::new()];
        let mut nper = [0usize; 2];
        for c in 0..2 {
            let (num, den) = fa[c];
            let m = den * spl as u64; // f_c / fs = num / m
            let p = m / gcd(num, m);
            let peff = p * D1 as u64 / gcd(p, D1 as u64);
            nper[c] = (peff / D1 as u64) as usize;
            tab[c] = (0..nper[c])
                .map(|b| {
                    let mut e = [0f32; TW];
                    for i in 0..D1 {
                        let n = (b * D1 + i) as u64;
                        let ph = 2.0 * PI * ((n * num) % m) as f64 / m as f64;
                        let (s, co) = ph.sin_cos();
                        for k in 0..3 {
                            // output b = Σ_l w[l] u[D b + D-1 - l]; sample i of block b-k has l = D k + D-1 - i
                            let wk = w[D1 * k + D1 - 1 - i];
                            e[2 * D1 * k + i] = (wk * co) as f32;
                            e[2 * D1 * k + D1 + i] = (-wk * s) as f32;
                        }
                    }
                    e
                })
                .collect();
        }
        // Blackman: transition half-width 3 fs1 / N ≈ 160 kHz (rejects the other carrier)
        let nt = ((3.0 * fs1 / 160e3) as usize) | 1;
        let h2 = lowpass(170e3, fs1, nt);
        let mk = || PolyDec::new(h2.clone(), D2);
        let fz = 1.0 / (2.0 * PI * tau);
        let mut rng = Rng(ntsc_base::dsp::salted(0x000A_0D10_5EED, salt));
        AudioRx {
            fs2,
            dev,
            nper,
            tab,
            ngain,
            pend: Vec::new(),
            abs: 0,
            carry: [[[0.0; 3]; 2]; 2],
            st: Vec::new(),
            y1: Default::default(),
            pd: [[mk(), mk()], [mk(), mk()]],
            z2: Default::default(),
            zprev: [(1.0, 0.0); 2],
            de: [Biquad::lead_lag(21e3, fz, fs2), Biquad::lead_lag(21e3, fz, fs2)],
            // ((v0.8.127) 22 kHz: −1.7 dB at 20 kHz, inside the players' 20 Hz – 20 kHz ±2 dB
            // (critic: at 20 kHz it was −3 dB))
            lp: [[Biquad::lowpass(22e3, 0.541, fs2), Biquad::lowpass(22e3, 1.307, fs2)]; 2],
            buf: [Vec::new(), Vec::new()],
            buf_base: 0,
            rpos: -(3e-3 * fs2),
            lat: 3e-3 * fs2,
            nz: (0..1usize << NZ_BITS).map(|_| rng.gauss()).collect(),
            rng,
            lvl: [0.0; 2],
            gate: [0.0; 2],
            cx: [super::cx::Cx::new(AUDIO_RATE), super::cx::Cx::new(AUDIO_RATE)],
        }
    }

    /// Feed the baseband readout (video rate, continuous stream starting at
    /// absolute sample `abs0`). `sig` = the RF noise sigma at that rate at each carrier, against
    /// the raw readout ((v0.8.127) the noise model's: the raw RF is not MTF-filtered, the noise
    /// is lifted instead — `Player::noise_density_raw`); `a_exp` = expected baseband carrier |z|.
    pub fn feed(&mut self, bb: &[f32], abs0: u64, sig: [f32; 2], a_exp: f32) {
        if self.pend.is_empty() && !abs0.is_multiple_of(D1 as u64) {
            // start on a block boundary
            let skip = (D1 as u64 - abs0 % D1 as u64) as usize;
            if skip >= bb.len() {
                return;
            }
            self.abs = abs0 + skip as u64;
            return self.feed_aligned(&bb[skip..], sig, a_exp);
        }
        if self.pend.is_empty() {
            self.abs = abs0;
        }
        self.feed_aligned(bb, sig, a_exp);
    }

    fn feed_aligned(&mut self, x: &[f32], sig: [f32; 2], a_exp: f32) {
        // ---- stage 1: mix + CIC3 ↓D1 (three D1-tap pieces per block)
        let head = self.pend.len();
        let total = head + x.len();
        let nblk = total / D1;
        if nblk == 0 {
            self.pend.extend_from_slice(x);
            return;
        }
        let mut first = [0f32; D1];
        let need = D1 - head.min(D1);
        first[..head].copy_from_slice(&self.pend);
        first[head..head + need].copy_from_slice(&x[..need]);
        let b0 = self.abs / D1 as u64;
        self.st.resize(nblk, [0.0; 12]);
        let (tab, nper) = (&self.tab, self.nper);
        let ph = |b: u64| [(b % nper[0] as u64) as usize, (b % nper[1] as u64) as usize];
        self.st[0] = {
            let mut o = [[0f32; 12]; 1];
            cic_blocks(&first, &tab[0], &tab[1], ph(b0), &mut o);
            o[0]
        };
        let rest = &x[need..];
        self.st[1..].par_chunks_mut(2048).enumerate().for_each(|(ci, o)| {
            let bi = ci * 2048;
            let l = o.len() * D1;
            cic_blocks(&rest[bi * D1..bi * D1 + l], &tab[0], &tab[1], ph(b0 + 1 + bi as u64), o);
        });
        let used = need + (nblk - 1) * D1;
        self.pend.clear();
        self.pend.extend_from_slice(&x[used..]);
        self.abs += (nblk * D1) as u64;
        // y[b] = piece0(b) + piece1(b-1) + piece2(b-2), + RF noise, then the
        // channel filter ↓4. The four (carrier × re/im) streams are
        // independent: run them in parallel (noise offsets drawn first, in
        // a fixed order, so the result does not depend on scheduling).
        let nmask = (1usize << NZ_BITS) - 1;
        let mut offs = [[0usize; 2]; 2];
        for o in offs.iter_mut().flatten() {
            *o = self.rng.next_u64() as usize & nmask;
        }
        let s1: [f32; 2] = std::array::from_fn(|c| self.ngain * sig[c]);
        let (st, nz) = (&self.st, &self.nz);
        self.y1
            .par_iter_mut()
            .zip(self.carry.par_iter_mut())
            .zip(self.pd.par_iter_mut())
            .zip(self.z2.par_iter_mut())
            .enumerate()
            .for_each(|(c, (((y1, carry), pd), z2))| {
                y1.par_iter_mut()
                    .zip(carry.par_iter_mut())
                    .zip(pd.par_iter_mut())
                    .zip(z2.par_iter_mut())
                    .enumerate()
                    .for_each(|(ri, (((y, cy), pd), z))| {
                        y.resize(nblk, 0.0);
                        let o0 = 6 * c + 3 * ri;
                        let [p1, p2, pp2] = *cy;
                        let s1 = s1[c];
                        // y[b] = piece0(b) + piece1(b-1) + piece2(b-2), the carried pieces at the
                        // start; then the noise, in at most two runs of the table ((v0.8.127) one
                        // recurrence with the table's wrap a sample did not vectorise; the same
                        // sums in the same order)
                        for (b, v) in y.iter_mut().enumerate() {
                            let a1 = if b >= 1 { st[b - 1][o0 + 1] } else { p1 };
                            let a2 = if b >= 2 { st[b - 2][o0 + 2] } else if b == 1 { p2 } else { pp2 };
                            *v = st[b][o0] + a1 + a2;
                        }
                        let off = offs[c][ri];
                        let r1 = (nmask + 1 - off).min(nblk);
                        for (v, &w) in y[..r1].iter_mut().zip(&nz[off..off + r1]) {
                            *v += s1 * w;
                        }
                        for (v, &w) in y[r1..].iter_mut().zip(nz.iter().cycle()) {
                            *v += s1 * w;
                        }
                        *cy = if nblk >= 2 {
                            [st[nblk - 1][o0 + 1], st[nblk - 1][o0 + 2], st[nblk - 2][o0 + 2]]
                        } else {
                            [st[0][o0 + 1], st[0][o0 + 2], p2]
                        };
                        // ---- stage 2: channel filter ↓4
                        z.clear();
                        pd.run(y, z);
                    });
            });
        // ---- discriminator, de-emphasis, LPF, squelch (both carriers in parallel)
        let k = (self.fs2 / (2.0 * PI) / self.dev) as f32;
        let thr = (0.3 * a_exp) * (0.3 * a_exp);
        self.z2
            .par_iter()
            .zip(self.zprev.par_iter_mut())
            .zip(self.de.par_iter_mut())
            .zip(self.lp.par_iter_mut())
            .zip(self.buf.par_iter_mut())
            .zip(self.gate.par_iter_mut())
            .zip(self.lvl.par_iter_mut())
            .for_each(|((((((z2, zprev), de), lp), buf), gate), lvl)| {
                let (zr, zi) = (&z2[0], &z2[1]);
                let mut p = *zprev;
                let mut e = 0f32;
                buf.reserve(zr.len());
                // squelch gate follows the carrier detector smoothly
                let tgt = if *lvl > thr { 1.0 } else { 0.0 };
                for (&a, &b) in zr.iter().zip(zi) {
                    let cc = a * p.0 + b * p.1;
                    let ss = b * p.0 - a * p.1;
                    let m = ((a * a + b * b) * (p.0 * p.0 + p.1 * p.1)).sqrt();
                    let t = ss / (m + cc).max(1e-30);
                    e += a * a + b * b;
                    p = (a, b);
                    let mut v = k * 2.0 * atan_fast(t);
                    v = de.tick(v);
                    v = lp[0].tick(v);
                    v = lp[1].tick(v);
                    buf.push(v * *gate);
                    *gate += 0.0005 * (tgt - *gate);
                }
                *zprev = p;
                if !zr.is_empty() {
                    let m = e / zr.len() as f32;
                    *lvl += 0.5 * (m - *lvl);
                }
            });
    }

    /// Produce `na` output samples per channel at 48 kHz; `cx`: CX-expanded ((v0.8.127) the
    /// expanders follow the sound either way, so switching them on brings no transient).
    pub fn output(&mut self, na: usize, l: &mut Vec<f32>, r: &mut Vec<f32>, cx: bool) {
        let ratio = self.fs2 / AUDIO_RATE;
        l.clear();
        r.clear();
        let len = self.buf[0].len();
        let end = self.buf_base as f64 + len as f64;
        // keep the read point ~lat behind the newest sample (re-sync after gaps)
        let behind = end - (self.rpos + na as f64 * ratio);
        if !(0.2 * self.lat..=4.0 * self.lat).contains(&behind) && len > 0 {
            self.rpos = end - na as f64 * ratio - self.lat;
        }
        for _ in 0..na {
            let p = self.rpos - self.buf_base as f64;
            let ok = p >= 1.0 && p + 2.0 < len as f64;
            let (a, b) = if ok { (cubic_at(&self.buf[0], p), cubic_at(&self.buf[1], p)) } else { (0.0, 0.0) };
            let (da, db) = (self.cx[0].decode(a), self.cx[1].decode(b));
            l.push(if cx { da } else { a });
            r.push(if cx { db } else { b });
            self.rpos += ratio;
        }
        let drop = ((self.rpos - self.buf_base as f64).floor() as i64 - 4).clamp(0, len as i64) as usize;
        if drop > 0 {
            for b in &mut self.buf {
                b.drain(..drop);
            }
            self.buf_base += drop as u64;
        }
    }
}

simd_dispatch! {
    /// CIC3 partial sums for consecutive D1-sample blocks of a:
    /// o[k] = [ch][re/im][piece] dot products with the mixer x CIC tables,
    /// starting at table phases `p0` (incremented per block, no division).
    fn cic_blocks(a: &[f32], t0: &[[f32; TW]], t1: &[[f32; TW]], p0: [usize; 2], o: &mut [[f32; 12]]) {
        let (mut q0, mut q1) = (p0[0], p0[1]);
        for (k, ob) in o.iter_mut().enumerate() {
            let mut x = [0f32; D1];
            for i in 0..D1 {
                x[i] = a[k * D1 + i];
            }
            for (c, t) in [&t0[q0], &t1[q1]].into_iter().enumerate() {
                for p in 0..3 {
                    let (mut sr, mut si) = (0f32, 0f32);
                    for i in 0..D1 {
                        sr += x[i] * t[2 * D1 * p + i];
                        si += x[i] * t[2 * D1 * p + D1 + i];
                    }
                    ob[6 * c + p] = sr;
                    ob[6 * c + 3 + p] = si;
                }
            }
            q0 += 1;
            if q0 == t0.len() {
                q0 = 0;
            }
            q1 += 1;
            if q1 == t1.len() {
                q1 = 0;
            }
        }
    }
}
