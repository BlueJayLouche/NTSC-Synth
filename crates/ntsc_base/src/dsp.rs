//! Small DSP kit. Loops are written in "axpy" form over contiguous f32 slices
//! so LLVM auto-vectorises them (AVX2 / AVX-512 on Zen 4).

use std::f64::consts::PI;

/// Run `f` with subnormal floats flushed to zero (x86 MXCSR FTZ + DAZ),
/// restoring the previous mode afterwards (per thread). Only for code whose
/// result cannot show the difference (values below ~1e-38).
#[inline]
pub fn flush_denormals<R>(f: impl FnOnce() -> R) -> R {
    #[cfg(target_arch = "x86_64")]
    {
        let mut old: u32 = 0;
        // SAFETY: reads / writes this thread's MXCSR only
        unsafe {
            std::arch::asm!("stmxcsr [{}]", in(reg) &mut old as *mut u32, options(nostack));
            let new = old | 0x8040;
            std::arch::asm!("ldmxcsr [{}]", in(reg) &new as *const u32, options(nostack));
        }
        let r = f();
        unsafe {
            std::arch::asm!("ldmxcsr [{}]", in(reg) &old as *const u32, options(nostack));
        }
        r
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        f()
    }
}

/// Raised-cosine step: 0 -> 1, 50% point at t = 0, 10-90% time = `rise`.
#[inline]
pub fn rc_step(t: f64, rise: f64) -> f64 {
    let w = rise / 0.59; // full transition width
    if t <= -w * 0.5 {
        0.0
    } else if t >= w * 0.5 {
        1.0
    } else {
        0.5 + 0.5 * (PI * t / w).sin()
    }
}

/// Windowed-sinc (Blackman) low-pass, odd length, unity DC gain.
pub fn lowpass(fc: f64, fs: f64, taps: usize) -> Vec<f32> {
    assert!(taps % 2 == 1);
    let m = (taps / 2) as f64;
    let wc = fc / fs;
    let mut h: Vec<f64> = (0..taps)
        .map(|i| {
            let n = i as f64 - m;
            let sinc = if n == 0.0 { 2.0 * wc } else { (2.0 * PI * wc * n).sin() / (PI * n) };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (taps - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (taps - 1) as f64).cos();
            sinc * w
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Kaiser-windowed sinc low-pass (cut-off `fc` = −6 dB point), unity DC
/// gain: a steeper transition than the Blackman `lowpass` of the same
/// length (β 5: ≈ −57 dB stop band), for filters with a tight spec mask.
pub fn lowpass_kaiser(fc: f64, fs: f64, taps: usize, beta: f64) -> Vec<f32> {
    assert!(taps % 2 == 1);
    // modified Bessel function I0 (power series; converges fast for β ≤ 10)
    let i0 = |x: f64| {
        let (mut s, mut t, mut k) = (1.0f64, 1.0f64, 1.0f64);
        while t > 1e-12 * s {
            t *= (0.5 * x / k) * (0.5 * x / k);
            s += t;
            k += 1.0;
        }
        s
    };
    let m = (taps / 2) as f64;
    let wc = fc / fs;
    let mut h: Vec<f64> = (0..taps)
        .map(|i| {
            let n = i as f64 - m;
            let sinc = if n == 0.0 { 2.0 * wc } else { (2.0 * PI * wc * n).sin() / (PI * n) };
            let r = n / m;
            sinc * i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0(beta)
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Band-pass centred on `f0`, half-bandwidth `bw` (unity gain at f0).
pub fn bandpass(f0: f64, bw: f64, fs: f64, taps: usize) -> Vec<f32> {
    let lp = lowpass(bw, fs, taps);
    let m = (taps / 2) as f64;
    lp.iter()
        .enumerate()
        .map(|(i, &v)| (v as f64 * 2.0 * (2.0 * PI * f0 / fs * (i as f64 - m)).cos()) as f32)
        .collect()
}

/// |H(f)| of a linear-phase (symmetric, odd-length) FIR.
pub fn fir_mag(h: &[f32], f: f64, fs: f64) -> f64 {
    let m = (h.len() / 2) as f64;
    let w = 2.0 * PI * f / fs;
    h.iter().enumerate().map(|(i, &v)| v as f64 * (w * (i as f64 - m)).cos()).sum::<f64>().abs()
}

/// out[i] = sum_j h[j] * x[i + j];  x.len() must be >= out.len() + h.len() - 1.
///
/// Every output is summed in tap order starting from 0.0 (the reference
/// order of [`fir_ref`], so results are bit-identical), but blocks of
/// outputs are accumulated in registers across all taps instead of
/// streaming the output array once per tap.
#[inline]
pub fn fir(x: &[f32], h: &[f32], out: &mut [f32]) {
    let n = out.len();
    if h.is_empty() {
        out.fill(0.0);
        return;
    }
    assert!(x.len() + 1 >= n + h.len());
    // (v0.8.157) `FIR_B` outputs per block: 64 with AVX-512, whose 32 vector registers
    // hold the accumulators without spilling (8 ymm with x86-64-v4, 4 zmm with znver4 —
    // with 32 outputs Zen 4 has only two 512-bit accumulators, and each tap's adds wait on
    // the last tap's); 32 without it, where 64 spilled registers. What is left (n >= 32):
    // a block of 32, then one last block of 32 ending at n, overlapping outputs already
    // written — computed again with the same sums, they get the same bits (every output is
    // its own sum in tap order from 0.0, whatever block it is in). Before: a block of 8 and
    // a scalar tail.
    if n >= 32 {
        let mut i = fir_blocks::<FIR_B>(x, h, out, 0);
        if i < n {
            i = fir_blocks::<32>(x, h, out, i);
            if i < n {
                fir_blocks::<32>(x, h, out, n - 32);
            }
        }
        return;
    }
    let i = fir_blocks::<8>(x, h, out, 0);
    for (o, xs) in out[i..].iter_mut().zip(x[i..].windows(h.len())) {
        let mut a = 0.0f32;
        for (&hj, &xv) in h.iter().zip(xs) {
            a += hj * xv;
        }
        *o = a;
    }
}

/// (v0.8.157) Outputs per block of `fir` / `fir_sym` (see `fir`).
#[cfg(target_feature = "avx512f")]
const FIR_B: usize = 64;
#[cfg(not(target_feature = "avx512f"))]
const FIR_B: usize = 32;

/// Two FIRs with the same taps (e.g. the U and V demodulator low-passes);
/// the same as two `fir` calls (measured: interleaving them is no faster).
#[inline]
pub fn fir2(x1: &[f32], x2: &[f32], h: &[f32], o1: &mut [f32], o2: &mut [f32]) {
    fir(x1, h, o1);
    fir(x2, h, o2);
}

/// Outputs [i, …) in whole blocks of B; returns where it stopped.
#[inline(always)]
fn fir_blocks<const B: usize>(x: &[f32], h: &[f32], out: &mut [f32], mut i: usize) -> usize {
    while i + B <= out.len() {
        let mut acc = [0.0f32; B];
        for (j, &hj) in h.iter().enumerate() {
            let xs: &[f32; B] = x[i + j..i + j + B].try_into().unwrap();
            for q in 0..B {
                acc[q] += hj * xs[q];
            }
        }
        out[i..i + B].copy_from_slice(&acc);
        i += B;
    }
    i
}

/// (v0.8.131) A symmetric (odd-length) FIR in its paired form: out[i] = h[m]·x[i + m] + Σ over
/// j < m of h[j]·(x[i + j] + x[i + 2m − j]), m = h.len() / 2, summed in that order (the centre,
/// then the pairs from the outermost in) — the same sums as tap-major passes in that order, bit
/// for bit — with blocks of outputs kept in registers over all the taps; pairs whose tap is
/// (next to) zero are left out (a band-pass at a quarter of the sampling rate has every other
/// tap 1e-17 or so: they change no sum). x.len() must be >= out.len() + 2m.
#[inline]
pub fn fir_sym(x: &[f32], h: &[f32], out: &mut [f32]) {
    let n = out.len();
    let m = h.len() / 2;
    assert!(h.len() % 2 == 1 && x.len() >= n + 2 * m);
    let hm = h[m];
    let tiny = 1e-9 * h.iter().fold(0.0f32, |a, &v| a.max(v.abs()));
    // (v0.8.157) as `fir`: blocks of `FIR_B`, then of 32, the rest one last block of 32
    // ending at n (overlapping outputs computed again, the same sums: the same bits)
    if n >= 32 {
        let mut i = fir_sym_blocks::<FIR_B>(x, h, m, hm, tiny, out, 0);
        if i < n {
            i = fir_sym_blocks::<32>(x, h, m, hm, tiny, out, i);
            if i < n {
                fir_sym_blocks::<32>(x, h, m, hm, tiny, out, n - 32);
            }
        }
        return;
    }
    let i = fir_sym_blocks::<8>(x, h, m, hm, tiny, out, 0);
    for (k, o) in out.iter_mut().enumerate().skip(i) {
        let mut a = hm * x[k + m];
        for (j, &hj) in h[..m].iter().enumerate() {
            if hj.abs() > tiny {
                a += hj * (x[k + j] + x[k + 2 * m - j]);
            }
        }
        *o = a;
    }
}

#[inline(always)]
fn fir_sym_blocks<const B: usize>(x: &[f32], h: &[f32], m: usize, hm: f32, tiny: f32, out: &mut [f32], mut i: usize) -> usize {
    while i + B <= out.len() {
        let xc: &[f32; B] = x[i + m..i + m + B].try_into().unwrap();
        let mut acc = [0.0f32; B];
        for q in 0..B {
            acc[q] = hm * xc[q];
        }
        for (j, &hj) in h[..m].iter().enumerate() {
            if hj.abs() <= tiny {
                continue;
            }
            let xa: &[f32; B] = x[i + j..i + j + B].try_into().unwrap();
            let xb: &[f32; B] = x[i + 2 * m - j..i + 2 * m - j + B].try_into().unwrap();
            for q in 0..B {
                acc[q] += hj * (xa[q] + xb[q]);
            }
        }
        out[i..i + B].copy_from_slice(&acc);
        i += B;
    }
    i
}

/// Reference FIR (tap-major); `fir` gives bit-identical results.
pub fn fir_ref(x: &[f32], h: &[f32], out: &mut [f32]) {
    let n = out.len();
    out.fill(0.0);
    for (j, &hj) in h.iter().enumerate() {
        let xs = &x[j..j + n];
        for (o, &xv) in out.iter_mut().zip(xs) {
            *o += hj * xv;
        }
    }
}

/// Linear interpolation into `a` at fractional index `p` (clamped).
#[inline]
pub fn lerp_at(a: &[f32], p: f64) -> f32 {
    let last = a.len() - 1;
    if p <= 0.0 {
        return a[0];
    }
    // (p > 0 here: the signed conversions give the same numbers as the
    // unsigned ones and are single instructions)
    let i = p as i64 as usize;
    if i >= last {
        return a[last];
    }
    let f = (p - i as i64 as f64) as f32;
    // SAFETY: i + 1 <= last < a.len()
    let (a0, a1) = unsafe { (*a.get_unchecked(i), *a.get_unchecked(i + 1)) };
    a0 + (a1 - a0) * f
}

/// `out[k] = lerp_at(a, p[k])` for many positions (identical results).
/// A plain loop: the clamp branches predict perfectly along a line, and a
/// vectorised version needs gathers, which measured slower (1.6x here on
/// an Intel Xeon, where gathers are microcoded).
#[inline]
pub fn lerp_many(a: &[f32], p: &[f64], out: &mut [f32]) {
    let n = out.len().min(p.len());
    for (o, &q) in out[..n].iter_mut().zip(&p[..n]) {
        *o = lerp_at(a, q);
    }
}

/// Band-limited interpolator (`interp_at`): windowed sinc, `SINC_T` taps,
/// Kaiser β 4, cut-off at the source's Nyquist, `SINC_P` phases (nearest;
/// ≤ 1/1024 sample timing error). Flat within ±0.15 dB to 0.37 of the
/// source rate (5 MHz from the 13.5 MHz pixel grid, 5.3 MHz from 4fsc
/// NTSC), where a linear interpolation's sinc² response loses 1.3–3 dB at
/// 3–4.2 MHz (the luma's own detail). Integer positions give the samples
/// themselves (the sinc's zeros); each phase sums to 1 (DC exact).
pub const SINC_T: usize = 10; // (`dot10` is written for 10)
const SINC_P: usize = 512;

fn sinc_table() -> &'static [[f32; SINC_T]] {
    static T: std::sync::OnceLock<Vec<[f32; SINC_T]>> = std::sync::OnceLock::new();
    T.get_or_init(|| build_sinc(1.0))
}

/// The phase table of a `SINC_T`-tap Kaiser (β 4) windowed sinc cut off at
/// `c` × the source's Nyquist (`c` ≤ 1: a low-pass as well; each phase
/// normalised to sum 1).
fn build_sinc(c: f64) -> Vec<[f32; SINC_T]> {
    (0..=SINC_P).map(|p| sinc_row_c(c, p as f64 / SINC_P as f64)).collect()
}

/// One phase of the `SINC_T`-tap interpolator, exact at fraction `mu`
/// (0 ≤ mu < 1): tap j weighs the sample at i − (T/2 − 1) + j for the
/// value at i + mu. A fixed fractional delay (the comb's delay line).
pub fn sinc_row(mu: f64) -> [f32; SINC_T] {
    sinc_row_c(1.0, mu)
}

fn sinc_row_c(c: f64, mu: f64) -> [f32; SINC_T] {
    // modified Bessel I0 (series) for the Kaiser window
    let i0 = |x: f64| {
        let (mut s, mut t, mut k) = (1.0f64, 1.0f64, 1.0f64);
        while t > 1e-12 * s {
            t *= (x / (2.0 * k)).powi(2);
            s += t;
            k += 1.0;
        }
        s
    };
    let (beta, half) = (4.0, SINC_T as f64 / 2.0);
    let mut h = [0.0f64; SINC_T];
    for (j, v) in h.iter_mut().enumerate() {
        // tap j sits at index i − (T/2 − 1) + j, offset x from p
        let x = j as f64 - (SINC_T / 2 - 1) as f64 - mu;
        let w = i0(beta * (1.0 - (x / half).powi(2)).max(0.0).sqrt()) / i0(beta);
        let cx = c * x;
        *v = if cx.abs() < 1e-12 { 1.0 } else { (PI * cx).sin() / (PI * cx) } * w;
    }
    let s: f64 = h.iter().sum();
    let mut o = [0.0f32; SINC_T];
    for (o, v) in o.iter_mut().zip(h) {
        *o = (v / s) as f32;
    }
    o
}

/// A band-limited interpolator that is also the anti-alias low-pass of a
/// rate reduction: cut off at `c` × the source's Nyquist (`c` = output
/// rate / source rate; ≥ 1: `sinc()` itself). Going from 4fsc PAL (17.7
/// MHz) to the 13.5 MHz pixels, `sinc()` folds 6.75–8.9 MHz back into
/// the picture (8.5 MHz showed as 5 MHz at full amplitude); this one has
/// −6 dB at the pixels' Nyquist and is ≤ 0.5 dB down at 5 MHz (PAL;
/// NTSC 4fsc: 0.13 dB). Tables are built once per cut-off and kept.
pub fn sinc_cut(c: f64) -> Sinc {
    if !(c < 0.999) {
        return sinc();
    }
    type Tab = &'static [[f32; SINC_T]];
    static T: std::sync::Mutex<Vec<(u64, Tab)>> = std::sync::Mutex::new(Vec::new());
    let key = (c.max(0.05) * 1e6).round() as u64;
    let mut g = T.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(&(_, t)) = g.iter().find(|e| e.0 == key) {
        return Sinc(t);
    }
    let t: Tab = Box::leak(build_sinc(key as f64 * 1e-6).into_boxed_slice());
    g.push((key, t));
    Sinc(t)
}

/// Band-limited interpolation into `a` at fractional index `p` (see
/// `SINC_T`); outside the array the edge samples are repeated (so far
/// outside it gives the edge value, as `lerp_at`). In a loop, take the
/// table once (`sinc()`) and call `Sinc::at`.
#[inline]
pub fn interp_at(a: &[f32], p: f64) -> f32 {
    sinc().at(a, p)
}

/// 10-tap dot product of a phase row with the samples at `x` (four
/// partial sums: SIMD-friendly, short dependency chains).
///
/// SAFETY: `x` must point at 10 readable samples.
#[inline(always)]
unsafe fn dot10(w: &[f32; SINC_T], x: *const f32) -> f32 {
    let mut q = [0.0f32; 4];
    for k in 0..4 {
        q[k] = w[k] * *x.add(k) + w[k + 4] * *x.add(k + 4);
    }
    q[0] += w[8] * *x.add(8);
    q[1] += w[9] * *x.add(9);
    (q[0] + q[2]) + (q[1] + q[3])
}

/// The band-limited interpolator's phase table (see `SINC_T`).
#[derive(Clone, Copy)]
pub struct Sinc(&'static [[f32; SINC_T]]);

#[inline]
pub fn sinc() -> Sinc {
    Sinc(sinc_table())
}

impl Sinc {
    /// `interp_at` with this table.
    #[inline(always)]
    pub fn at(self, a: &[f32], p: f64) -> f32 {
        const B: usize = SINC_T / 2 - 1;
        // (p > 0: the signed truncation is the floor and a single
        // instruction; the table's last row is phase 1.0, so the rounded
        // phase needs no wrap)
        if p > 0.0 {
            let i = p as i64 as usize;
            let ph = ((p - i as i64 as f64) * SINC_P as f64 + 0.5) as i64 as usize;
            if i >= B && i - B + SINC_T <= a.len() && ph <= SINC_P {
                // SAFETY: i − B + SINC_T <= a.len(); ph <= SINC_P < table length
                unsafe {
                    let x = a.as_ptr().add(i - B);
                    let w = self.0.get_unchecked(ph);
                    return dot10(w, x);
                }
            }
        }
        self.at_edge(a, p)
    }

    /// `out[j] = at(a, p0 + j·step)`: a line of positions in one pass —
    /// the position kept in 32.32 fixed point (no float work per sample;
    /// the step's rounding, 2⁻³² sample, adds up to < 1e-6 sample over a
    /// line), rounded to the nearest of the `SINC_P` phases as `at`.
    #[inline]
    pub fn line(self, a: &[f32], p0: f64, step: f64, out: &mut [f32]) {
        const B: i64 = (SINC_T / 2 - 1) as i64;
        const SH: u32 = 32 - SINC_P.trailing_zeros();
        let fx = |p: f64| (p * 4_294_967_296.0).round() as i64;
        let n = a.len() as i64;
        // (+ half a phase: the truncation below then rounds to the nearest)
        let mut acc = fx(p0) + (1i64 << (SH - 1));
        let st = fx(step);
        let ok = p0.is_finite() && step.is_finite() && p0.abs() < 1e9 && (step * out.len() as f64).abs() < 1e9;
        for (j, o) in out.iter_mut().enumerate() {
            let i = acc >> 32;
            if ok && i >= B && i - B + SINC_T as i64 <= n {
                let ph = ((acc >> SH) as usize) & (SINC_P - 1);
                // SAFETY: B <= i and i − B + SINC_T <= a.len(); ph < SINC_P
                unsafe {
                    let x = a.as_ptr().add((i - B) as usize);
                    let w = self.0.get_unchecked(ph);
                    *o = dot10(w, x);
                }
            } else {
                *o = self.at_edge(a, p0 + j as f64 * step);
            }
            acc = acc.wrapping_add(st);
        }
    }

    /// (v0.8.157) `line` with step 1 (a whole row shifted): in `line`'s 32.32 fixed point
    /// the index then steps by exactly 1 and the phase stays the same, so the outputs whose
    /// ten samples lie inside `a` are one fixed 10-tap filter — computed side by side, each
    /// output with `dot10`'s products and sums in its order (the same bits); the others as
    /// `line` takes them (`at_edge` at p0 + j).
    pub fn line_unit(self, a: &[f32], p0: f64, out: &mut [f32]) {
        const B: i64 = (SINC_T / 2 - 1) as i64;
        const SH: u32 = 32 - SINC_P.trailing_zeros();
        let m = out.len();
        // (`line`'s own test with step 1; otherwise `line` itself)
        if !(p0.is_finite() && p0.abs() < 1e9 && (m as f64).abs() < 1e9) {
            return self.line(a, p0, 1.0, out);
        }
        let n = a.len() as i64;
        let acc = (p0 * 4_294_967_296.0).round() as i64 + (1i64 << (SH - 1));
        // output j: index i0 + j, phase ph (j·2³² moves no phase bit)
        let i0 = acc >> 32;
        let ph = ((acc >> SH) as usize) & (SINC_P - 1);
        // inside: B <= i0 + j and i0 + j − B + SINC_T <= n
        let lo = (B - i0).clamp(0, m as i64) as usize;
        let hi = (n - SINC_T as i64 + B - i0 + 1).clamp(lo as i64, m as i64) as usize;
        for (j, o) in out.iter_mut().enumerate().take(lo) {
            *o = self.at_edge(a, p0 + j as f64);
        }
        if hi > lo {
            let w = &self.0[ph];
            let c = hi - lo;
            let s0 = (i0 + lo as i64 - B) as usize;
            let x: [&[f32]; SINC_T] = std::array::from_fn(|k| &a[s0 + k..s0 + k + c]);
            for (t, o) in out[lo..hi].iter_mut().enumerate() {
                // (`dot10`, lane by lane)
                let q0 = w[0] * x[0][t] + w[4] * x[4][t];
                let q1 = w[1] * x[1][t] + w[5] * x[5][t];
                let q2 = w[2] * x[2][t] + w[6] * x[6][t];
                let q3 = w[3] * x[3][t] + w[7] * x[7][t];
                let q0 = q0 + w[8] * x[8][t];
                let q1 = q1 + w[9] * x[9][t];
                *o = (q0 + q2) + (q1 + q3);
            }
        }
        for (j, o) in out.iter_mut().enumerate().skip(hi) {
            *o = self.at_edge(a, p0 + j as f64);
        }
    }

    /// `line` on three arrays of the same length at the same positions
    /// (one index / phase computation and weight load for the three).
    #[inline]
    pub fn line3(self, a: [&[f32]; 3], p0: f64, step: f64, out: [&mut [f32]; 3]) {
        const B: i64 = (SINC_T / 2 - 1) as i64;
        const SH: u32 = 32 - SINC_P.trailing_zeros();
        let n = a[0].len() as i64;
        assert!(a[1].len() as i64 == n && a[2].len() as i64 == n);
        let [o0, o1, o2] = out;
        let m = o0.len().min(o1.len()).min(o2.len());
        let fx = |p: f64| (p * 4_294_967_296.0).round() as i64;
        let mut acc = fx(p0) + (1i64 << (SH - 1));
        let st = fx(step);
        let ok = p0.is_finite() && step.is_finite() && p0.abs() < 1e9 && (step * m as f64).abs() < 1e9;
        for j in 0..m {
            let i = acc >> 32;
            if ok && i >= B && i - B + SINC_T as i64 <= n {
                let ph = ((acc >> SH) as usize) & (SINC_P - 1);
                // SAFETY: B <= i and i − B + SINC_T <= len of all three; ph < SINC_P
                unsafe {
                    let w = self.0.get_unchecked(ph);
                    let k = (i - B) as usize;
                    o0[j] = dot10(w, a[0].as_ptr().add(k));
                    o1[j] = dot10(w, a[1].as_ptr().add(k));
                    o2[j] = dot10(w, a[2].as_ptr().add(k));
                }
            } else {
                let p = p0 + j as f64 * step;
                o0[j] = self.at_edge(a[0], p);
                o1[j] = self.at_edge(a[1], p);
                o2[j] = self.at_edge(a[2], p);
            }
            acc = acc.wrapping_add(st);
        }
    }

    /// `at` near / beyond the ends of `a` (edge samples repeated).
    #[cold]
    fn at_edge(self, a: &[f32], p: f64) -> f32 {
        const B: i64 = (SINC_T / 2 - 1) as i64;
        if a.is_empty() || !p.is_finite() {
            return a.first().copied().unwrap_or(0.0);
        }
        let n = a.len() as i64;
        // (wholly outside: the edge sample itself, each phase sums to 1)
        if p <= -((SINC_T / 2) as f64) {
            return a[0];
        }
        if p >= (n - 1 + (SINC_T / 2) as i64) as f64 {
            return a[(n - 1) as usize];
        }
        let fl = p.floor();
        let mut i = fl as i64;
        let mut ph = ((p - fl) * SINC_P as f64 + 0.5) as usize;
        if ph >= SINC_P {
            ph = 0;
            i += 1;
        }
        let w = &self.0[ph];
        let s = i - B;
        let mut acc = 0.0f32;
        for (k, &wk) in w.iter().enumerate() {
            acc += wk * a[(s + k as i64).clamp(0, n - 1) as usize];
        }
        acc
    }
}

/// `out[k] = interp_at(a, p[k])` for many positions.
#[inline]
pub fn interp_many(a: &[f32], p: &[f64], out: &mut [f32]) {
    let sc = sinc();
    let n = out.len().min(p.len());
    for (o, &q) in out[..n].iter_mut().zip(&p[..n]) {
        *o = sc.at(a, q);
    }
}

/// `lerp_at` into two arrays of the same length at the same position
/// (one index computation; identical results).
#[inline]
pub fn lerp2_at(a: &[f32], b: &[f32], p: f64) -> (f32, f32) {
    assert!(a.len() == b.len());
    let last = a.len() - 1;
    if p <= 0.0 {
        return (a[0], b[0]);
    }
    let i = p as i64 as usize;
    if i >= last {
        return (a[last], b[last]);
    }
    let f = (p - i as i64 as f64) as f32;
    // SAFETY: i + 1 <= last < len
    unsafe {
        let (a0, a1) = (*a.get_unchecked(i), *a.get_unchecked(i + 1));
        let (b0, b1) = (*b.get_unchecked(i), *b.get_unchecked(i + 1));
        (a0 + (a1 - a0) * f, b0 + (b1 - b0) * f)
    }
}

/// sin/cos(2*pi*k*cps) tables for k in 0..len (cps = cycles per sample).
pub fn carrier_tables(cps_num: u64, cps_den: u64, len: usize) -> (Vec<f32>, Vec<f32>) {
    let mut s = Vec::with_capacity(len);
    let mut c = Vec::with_capacity(len);
    for k in 0..len {
        let ph = ((k as u128 * cps_num as u128) % cps_den as u128) as f64 / cps_den as f64;
        let a = 2.0 * PI * ph;
        s.push(a.sin() as f32);
        c.push(a.cos() as f32);
    }
    (s, c)
}

/// cos(x) in f64 for |x| up to ~1e5 rad, within 1 ulp of libm: Cody-Waite
/// reduction by π/2 (three-part constant, fdlibm's) and fdlibm's sin/cos
/// kernels on |r| <= π/4, quadrant chosen with selects. Straight-line
/// arithmetic, so loops over it vectorise (libm's cos does not).
#[inline]
pub fn cos_acc(x: f64) -> f64 {
    const INVPIO2: f64 = 6.366_197_723_675_813_82e-1;
    const P1: f64 = 1.570_796_326_734_125_614_17; // first 33 bits of π/2
    const P2: f64 = 6.077_100_506_303_965_976_60e-11; // next 33 bits
    const P2T: f64 = 2.022_266_248_795_950_631_54e-21; // π/2 - P1 - P2
    const S1: f64 = -1.666_666_666_666_663_243_48e-1;
    const S2: f64 = 8.333_333_333_322_489_461_24e-3;
    const S3: f64 = -1.984_126_982_985_794_931_34e-4;
    const S4: f64 = 2.755_731_370_707_006_767_89e-6;
    const S5: f64 = -2.505_076_025_340_686_341_95e-8;
    const S6: f64 = 1.589_690_995_211_550_102_21e-10;
    const C1: f64 = 4.166_666_666_666_660_190_37e-2;
    const C2: f64 = -1.388_888_888_887_410_957_49e-3;
    const C3: f64 = 2.480_158_728_947_672_941_78e-5;
    const C4: f64 = -2.755_731_435_139_066_330_35e-7;
    const C5: f64 = 2.087_572_321_298_174_827_90e-9;
    const C6: f64 = -1.135_964_755_778_819_482_65e-11;
    // (ties-to-even rounding and the quadrant as a float: both vectorise)
    let q = (x * INVPIO2).round_ties_even();
    // r = x - q·π/2 as head + tail (q·P1, q·P2 exact for |q| < 2^20)
    let r1 = x - q * P1;
    let w = q * P2;
    let t = r1;
    let r2 = t - w;
    let w2 = q * P2T - ((t - r2) - w);
    let rh = r2 - w2;
    let rt = (r2 - rh) - w2;
    let z = rh * rh;
    // sin kernel (fdlibm __kernel_sin with tail)
    let v = z * rh;
    let sp = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
    let sn = rh - ((z * (0.5 * rt - v * sp) - rt) - v * S1);
    // cos kernel (fdlibm __kernel_cos with tail)
    let cp = z * (C1 + z * (C2 + z * (C3 + z * (C4 + z * (C5 + z * C6)))));
    let hz = 0.5 * z;
    let ww = 1.0 - hz;
    let cs = ww + (((1.0 - ww) - hz) + (z * cp - rh * rt));
    // quadrant q mod 4 (exact for |q| < 2^50): cos, -sin, -cos, sin
    let m = q - 4.0 * (q * 0.25).floor();
    let val = if m == 1.0 || m == 3.0 { sn } else { cs };
    if m == 1.0 || m == 2.0 { -val } else { val }
}

#[inline]
pub fn wrap_pi(a: f64) -> f64 {
    let mut x = (a + PI) % (2.0 * PI);
    if x < 0.0 {
        x += 2.0 * PI;
    }
    x - PI
}

/// A seed `c` for the device instance with noise salt `salt` (see
/// `Stage::set_salt`): `c` itself for salt 0 (the first instance: the
/// reference noise), otherwise mixed with the salt (never 0: xorshift
/// needs a non-zero state).
#[inline]
pub fn salted(c: u64, salt: u64) -> u64 {
    if salt == 0 {
        return c;
    }
    let v = c ^ salt;
    if v == 0 {
        c ^ 0x9E37_79B9_7F4A_7C15
    } else {
        v
    }
}

/// The noise salt of instance `id` of a kind, given the lowest id of that
/// kind in the patch: 0 for that one, a well-mixed value (splitmix64) for
/// the others.
pub fn instance_salt(id: u32, first_id: u32) -> u64 {
    if id == first_id {
        return 0;
    }
    let mut z = (id as u64).wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    (z ^ (z >> 31)) | 1
}

/// xorshift64* — fast deterministic noise.
#[derive(Clone)]
pub struct Rng(pub u64);
impl Rng {
    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545F4914F6CDD1D)
    }
    #[inline]
    pub fn uniform(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 * (1.0 / (1u64 << 24) as f32)
    }
    /// Approximate unit-variance Gaussian (Irwin-Hall, 4 terms).
    #[inline]
    pub fn gauss(&mut self) -> f32 {
        let s = self.uniform() + self.uniform() + self.uniform() + self.uniform();
        (s - 2.0) * 1.7320508
    }
}

// ---------------------------------------------------------------------------
// Parallel / complex filtering
// ---------------------------------------------------------------------------

use rayon::prelude::*;

/// Chunk size for parallel block processing (samples).
pub const PAR_CHUNK: usize = 16 * 1024;

/// Parallel FIR: out[i] = sum_j h[j] * x[i + j]  (same contract as `fir`).
pub fn par_fir(x: &[f32], h: &[f32], out: &mut [f32]) {
    if out.len() < PAR_CHUNK * 2 {
        return fir(x, h, out);
    }
    out.par_chunks_mut(PAR_CHUNK).enumerate().for_each(|(c, o)| {
        let a = c * PAR_CHUNK;
        fir(&x[a..a + o.len() + h.len() - 1], h, o);
    });
}

/// Causal streaming FIR with history kept across blocks.
/// Group delay = (taps-1)/2 samples for symmetric taps.
pub struct StreamFir {
    /// The taps (fixed after `new`: the reversed copy the convolution runs on is made there).
    pub h: Vec<f32>,
    h_rev: Vec<f32>,
    hist: Vec<f32>,
    tmp: Vec<f32>,
}

impl StreamFir {
    pub fn new(h: Vec<f32>) -> Self {
        let n = h.len();
        let h_rev = h.iter().rev().copied().collect();
        StreamFir { h, h_rev, hist: vec![0.0; n - 1], tmp: Vec::new() }
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = 0.0);
    }
    /// Causal FIR over a stream block (delay = (taps-1)/2 for symmetric taps).
    pub fn process(&mut self, x: &mut [f32]) {
        let m = self.h.len() - 1;
        self.tmp.clear();
        self.tmp.extend_from_slice(&self.hist);
        self.tmp.extend_from_slice(x);
        // causal convolution y[n] = sum h[j] x[n-j] ((v0.8.136) on the reversed taps made by
        // `new`: they were cloned and reversed every block)
        par_fir(&self.tmp, &self.h_rev, x);
        let n = self.tmp.len();
        self.hist.copy_from_slice(&self.tmp[n - m..]);
    }
}

/// Design an FIR from an arbitrary complex frequency response sampled at
/// 4096 points over [-fs/2, fs/2) via windowed IFFT. `resp(f_hz) -> (re, im)`.
/// Returns linear-phase-centred complex taps of length `taps` (odd).
pub fn design_from_response(resp: impl Fn(f64) -> (f64, f64), fs: f64, taps: usize) -> (Vec<f32>, Vec<f32>) {
    use rustfft::{num_complex::Complex, FftPlanner};
    let n = 4096usize;
    let mut buf: Vec<Complex<f64>> = (0..n)
        .map(|k| {
            let f = if k < n / 2 { k as f64 } else { k as f64 - n as f64 } * fs / n as f64;
            let (r, i) = resp(f);
            Complex::new(r, i)
        })
        .collect();
    FftPlanner::new().plan_fft_inverse(n).process(&mut buf);
    let m = taps / 2;
    let mut re = Vec::with_capacity(taps);
    let mut im = Vec::with_capacity(taps);
    for i in 0..taps {
        let k = (i as isize - m as isize).rem_euclid(n as isize) as usize;
        let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (taps - 1) as f64).cos()
            + 0.08 * (4.0 * PI * i as f64 / (taps - 1) as f64).cos();
        re.push((buf[k].re / n as f64 * w) as f32);
        im.push((buf[k].im / n as f64 * w) as f32);
    }
    (re, im)
}

/// Minimum-phase real FIR from a magnitude response |H(f)| (f >= 0, Hz),
/// via the real cepstrum. Models causal physical systems (cables, etc).
pub fn minimum_phase_fir(mag: impl Fn(f64) -> f64, fs: f64, taps: usize) -> Vec<f32> {
    use rustfft::{num_complex::Complex, FftPlanner};
    let n = 8192usize;
    let mut planner = FftPlanner::new();
    let mut c: Vec<Complex<f64>> = (0..n)
        .map(|k| {
            let f = (if k <= n / 2 { k } else { n - k }) as f64 * fs / n as f64;
            Complex::new(mag(f).max(1e-9).ln(), 0.0)
        })
        .collect();
    planner.plan_fft_inverse(n).process(&mut c);
    for v in c.iter_mut() {
        *v /= n as f64;
    }
    // fold cepstrum
    for k in 1..n / 2 {
        c[k] *= 2.0;
        c[n - k] = Complex::new(0.0, 0.0);
    }
    planner.plan_fft_forward(n).process(&mut c);
    for v in c.iter_mut() {
        *v = v.exp();
    }
    planner.plan_fft_inverse(n).process(&mut c);
    (0..taps)
        .map(|i| {
            // half-window (taper only the tail)
            let w = 0.5 + 0.5 * (PI * i as f64 / taps as f64).cos();
            (c[i].re / n as f64 * w) as f32
        })
        .collect()
}

/// Hilbert transformer (odd length, type III).
pub fn hilbert(taps: usize) -> Vec<f32> {
    let m = (taps / 2) as isize;
    (0..taps)
        .map(|i| {
            let n = i as isize - m;
            if n % 2 == 0 {
                0.0
            } else {
                let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (taps - 1) as f64).cos()
                    + 0.08 * (4.0 * PI * i as f64 / (taps - 1) as f64).cos();
                (2.0 / (PI * n as f64) * w) as f32
            }
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Recursive filters (sequential, state kept across blocks)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
pub struct Biquad {
    pub b0: f32,
    pub b1: f32,
    pub b2: f32,
    pub a1: f32,
    pub a2: f32,
    z1: f32,
    z2: f32,
}

impl Biquad {
    fn from(b0: f64, b1: f64, b2: f64, a0: f64, a1: f64, a2: f64) -> Self {
        Biquad {
            b0: (b0 / a0) as f32,
            b1: (b1 / a0) as f32,
            b2: (b2 / a0) as f32,
            a1: (a1 / a0) as f32,
            a2: (a2 / a0) as f32,
            z1: 0.0,
            z2: 0.0,
        }
    }
    // RBJ cookbook designs
    pub fn lowpass(f: f64, q: f64, fs: f64) -> Self {
        let w = 2.0 * PI * f / fs;
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q);
        Self::from((1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0, 1.0 + al, -2.0 * c, 1.0 - al)
    }
    /// `lowpass` of quality `q` whose −3 dB point is `f3` (its f0 found by
    /// bisection on the digital response; for q < 1/√2, f0 lies above f3:
    /// |H(f0)| = q, −4.4 dB at q 0.6).
    /// An analog 2nd-order low-pass (f0, quality q < 1) matched in
    /// magnitude (M. Vicanek, "Matched Second Order Digital Filters",
    /// 2016): poles by impulse invariance, the zeros fitted to the analog
    /// magnitude at DC, f0 and Nyquist — no bilinear zero at fs / 2, so it
    /// falls as the analog stage does up to the pixel grid's Nyquist.
    pub fn lowpass_matched(f0: f64, q: f64, fs: f64) -> Self {
        let w0 = 2.0 * PI * f0 / fs;
        let h = 0.5 / q;
        let a1 = -2.0 * (-h * w0).exp() * ((1.0 - h * h).max(0.0).sqrt() * w0).cos();
        let a2 = (-2.0 * h * w0).exp();
        let (a0s, a1s, a2s) = ((1.0 + a1 + a2).powi(2), (1.0 - a1 + a2).powi(2), -4.0 * a2);
        let p1 = (0.5 * w0).sin().powi(2);
        let p0 = 1.0 - p1;
        let r1 = (a0s * p0 + a1s * p1 + a2s * 4.0 * p0 * p1) * q * q;
        let bb1 = ((r1 - a0s * p0) / p1).max(0.0);
        let b0 = 0.5 * (a0s.sqrt() + bb1.sqrt());
        let b1 = a0s.sqrt() - b0;
        Self::from(b0, b1, 0.0, 1.0, a1, a2)
    }
    /// `lowpass_matched` whose −3 dB point is `f3` (f0 by bisection on the
    /// digital response); where the matched design cannot reach it (f3
    /// above ~0.39 fs: its magnitude near Nyquist is the analog one's) the
    /// bilinear `lowpass_3db`.
    pub fn lowpass_matched_3db(f3: f64, q: f64, fs: f64) -> Self {
        let target = 0.5f64.sqrt();
        let (mut lo, mut hi) = (0.8 * f3, (1.5 * f3).min(0.6 * fs));
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if Self::lowpass_matched(mid, q, fs).mag(f3, fs) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let m = Self::lowpass_matched(0.5 * (lo + hi), q, fs);
        if (m.mag(f3, fs) - target).abs() < 0.005 {
            m
        } else {
            Self::lowpass_3db(f3, q, fs)
        }
    }
    pub fn lowpass_3db(f3: f64, q: f64, fs: f64) -> Self {
        let (mut lo, mut hi) = (0.2 * f3, (5.0 * f3).min(0.49 * fs));
        let target = 0.5f64.sqrt();
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if Self::lowpass(mid, q, fs).mag(f3, fs) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Self::lowpass(0.5 * (lo + hi), q, fs)
    }
    pub fn highpass(f: f64, q: f64, fs: f64) -> Self {
        let w = 2.0 * PI * f / fs;
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q);
        Self::from((1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0, 1.0 + al, -2.0 * c, 1.0 - al)
    }
    pub fn bandpass(f: f64, q: f64, fs: f64) -> Self {
        let w = 2.0 * PI * f / fs;
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q);
        Self::from(al, 0.0, -al, 1.0 + al, -2.0 * c, 1.0 - al)
    }
    pub fn notch(f: f64, q: f64, fs: f64) -> Self {
        let w = 2.0 * PI * f / fs;
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q);
        Self::from(1.0, -2.0 * c, 1.0, 1.0 + al, -2.0 * c, 1.0 - al)
    }
    /// First-order shelf/lead-lag from s-domain (s + wz)/(s + wp) * wp/wz (unity DC) via bilinear.
    pub fn lead_lag(fz: f64, fp: f64, fs: f64) -> Self {
        let k = 2.0 * fs;
        let wz = 2.0 * PI * fz;
        let wp = 2.0 * PI * fp;
        let g = wp / wz;
        // H(s) = g (s + wz)/(s + wp)
        Self::from(g * (k + wz), g * (wz - k), 0.0, k + wp, wp - k, 0.0)
    }
    /// The bilinear transform (pre-warped at f0) stretches F = f/f0 − f0/f
    /// around f0 by ω0T / sin ω0T (1.52 at 4.286 MHz, fs 17.75 MHz: a Q-16
    /// bell would come out 176 kHz wide instead of 268): the SECAM bell and
    /// anti-bell divide their Q by it (F then within ~5 % over 3.9–4.76 MHz).
    pub fn bell_warp(f0: f64, fs: f64) -> f64 {
        let w = 2.0 * PI * f0 / fs;
        w / w.sin()
    }
    /// SECAM receiver bell (cloche) filter 1/(1 + jQ·F) (`bell_warp`).
    pub fn secam_bell(f0: f64, q: f64, fs: f64) -> Self {
        Self::bandpass(f0, q / Self::bell_warp(f0, fs), fs)
    }
    /// SECAM HF pre-emphasis of the chrominance subcarrier ("anti-bell",
    /// BT.470): G = (1 + j16F) / (1 + j1.26F), F = f/f0 − f0/f, a filter
    /// with its phase (the lead that cancels the receiver bell's delay),
    /// unity at f0. jF = (s² + ω0²)/(s·ω0), so
    /// G(s) = (16s² + ω0·s + 16ω0²) / (1.26s² + ω0·s + 1.26ω0²); bilinear,
    /// pre-warped at f0, the Q's corrected (`bell_warp`).
    pub fn secam_antibell(f0: f64, fs: f64) -> Self {
        let w0 = 2.0 * PI * f0;
        let k = w0 / (PI * f0 / fs).tan();
        let k2 = k * k;
        let w2 = w0 * w0;
        let c = Self::bell_warp(f0, fs);
        let (n2, d2) = (16.0 / c, 1.26 / c);
        Self::from(
            n2 * k2 + w0 * k + n2 * w2,
            2.0 * n2 * (w2 - k2),
            n2 * k2 - w0 * k + n2 * w2,
            d2 * k2 + w0 * k + d2 * w2,
            2.0 * d2 * (w2 - k2),
            d2 * k2 - w0 * k + d2 * w2,
        )
    }
    /// 4th-order Butterworth band-stop (an LC trap of two tuned sections),
    /// −3 dB at `f_lo` / `f_hi` (exact: bilinear with pre-warped edges), as
    /// two sections in cascade (each unity at DC; their product unity at
    /// Nyquist too). LP→BS: each prototype pole p (e^{±j3π/4}) gives the
    /// roots of s² − (B/p)s + ω0² = 0.
    pub fn bandstop4(f_lo: f64, f_hi: f64, fs: f64) -> [Biquad; 2] {
        let k = 2.0 * fs;
        let wl = k * (PI * f_lo / fs).tan();
        let wh = k * (PI * f_hi.max(f_lo * 1.001) / fs).tan();
        let w0s = wl * wh;
        let b = wh - wl;
        // B/p with p = (−1 + j)/√2: 1/p = (−1 − j)/√2
        let (qr, qi) = (-b / 2f64.sqrt(), -b / 2f64.sqrt());
        // discriminant (B/p)² − 4ω0², complex sqrt
        let (dr, di) = (qr * qr - qi * qi - 4.0 * w0s, 2.0 * qr * qi);
        let m = (dr * dr + di * di).sqrt();
        let sr = ((m + dr) * 0.5).max(0.0).sqrt();
        let si = ((m - dr) * 0.5).max(0.0).sqrt().copysign(di);
        let roots = [((qr + sr) * 0.5, (qi + si) * 0.5), ((qr - sr) * 0.5, (qi - si) * 0.5)];
        roots.map(|(rr, ri)| {
            // section (s² + ω0²)·g / (s² − 2 Re r s + |r|²), g = |r|² / ω0²
            let (a1, a0) = (-2.0 * rr, rr * rr + ri * ri);
            let g = a0 / w0s;
            Self::from(
                g * (k * k + w0s),
                g * (2.0 * w0s - 2.0 * k * k),
                g * (k * k + w0s),
                k * k + a1 * k + a0,
                2.0 * a0 - 2.0 * k * k,
                k * k - a1 * k + a0,
            )
        })
    }
    /// |H(f)| of this section (state ignored).
    pub fn mag(&self, f: f64, fs: f64) -> f64 {
        let w = 2.0 * PI * f / fs;
        let (c1, s1, c2, s2) = (w.cos(), -w.sin(), (2.0 * w).cos(), -(2.0 * w).sin());
        let (b0, b1, b2, a1, a2) = (self.b0 as f64, self.b1 as f64, self.b2 as f64, self.a1 as f64, self.a2 as f64);
        let (nr, ni) = (b0 + b1 * c1 + b2 * c2, b1 * s1 + b2 * s2);
        let (dr, di) = (1.0 + a1 * c1 + a2 * c2, a1 * s1 + a2 * s2);
        ((nr * nr + ni * ni) / (dr * dr + di * di)).sqrt()
    }
    #[inline]
    pub fn tick(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
    pub fn process(&mut self, x: &mut [f32]) {
        for v in x.iter_mut() {
            *v = self.tick(*v);
        }
    }
    pub fn clear(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

// ---------------------------------------------------------------------------
// Interpolation
// ---------------------------------------------------------------------------

/// 4-point cubic (Catmull-Rom) read at fractional position `p` in `a`.
#[inline]
pub fn cubic_at(a: &[f32], p: f64) -> f32 {
    let n = a.len() as isize;
    let i = p.floor() as isize;
    let t = (p - i as f64) as f32;
    let g = |k: isize| a[k.clamp(0, n - 1) as usize];
    let (y0, y1, y2, y3) = (g(i - 1), g(i), g(i + 1), g(i + 2));
    let c1 = 0.5 * (y2 - y0);
    let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
    let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
    ((c3 * t + c2) * t + c1) * t + y1
}

#[cfg(test)]
mod fir_tests {
    use super::*;

    /// Findings pass 2, item 32: going from 4fsc PAL (17.73 MHz) to the
    /// 13.5 MHz pixels, `sinc()` folds an 8.5 MHz luma into 5 MHz at
    /// 62 % of its amplitude; `sinc_cut` has its anti-alias cut at the
    /// pixels' Nyquist (−26 dB at 8.5 MHz) and keeps 4 MHz flat.
    #[test]
    fn sinc_cut_does_not_fold_above_the_output_nyquist() {
        let (fs, fo) = (17.734_475e6, 13.5e6);
        let amp = |f: f64, s: Sinc| {
            let a: Vec<f32> = (0..4000).map(|i| (2.0 * PI * f * i as f64 / fs).sin() as f32).collect();
            let step = fs / fo;
            let mut out = vec![0.0f32; 2800];
            s.line(&a, 20.0, step, &mut out);
            // least-squares amplitude at the input frequency (the samples
            // are those of its alias)
            let (mut ss, mut sc, mut cc, mut ys, mut yc) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for (j, &v) in out.iter().enumerate().skip(50).take(2700) {
                let t = (20.0 + j as f64 * step) / fs;
                let (sn, cs) = (2.0 * PI * f * t).sin_cos();
                ss += sn * sn;
                sc += sn * cs;
                cc += cs * cs;
                ys += v as f64 * sn;
                yc += v as f64 * cs;
            }
            let det = ss * cc - sc * sc;
            ((ys * cc - yc * sc) / det).hypot((yc * ss - ys * sc) / det)
        };
        let cut = sinc_cut(fo / fs);
        let (fold, kept, flat) = (amp(8.5e6, sinc()), amp(8.5e6, cut), amp(4.0e6, cut));
        assert!(fold > 0.5 && kept < 0.06 && (flat - 1.0).abs() < 0.02, "8.5 MHz: {fold} -> {kept}; 4 MHz {flat}");
    }

    #[test]
    fn cos_acc_matches_libm() {
        // within 1 ulp of libm over (beyond) the SECAM encoder's phase range
        let mut worst = 0i64;
        let mut x = -50.0f64;
        while x < 1.0e4 {
            let (a, b) = (cos_acc(x), x.cos());
            let d = (a.to_bits() as i64 - b.to_bits() as i64).abs();
            assert!(d <= 1 || (a - b).abs() < 1e-300, "x={x} {a} {b}");
            worst = worst.max(d);
            x += 0.000_123_456_7;
        }
        assert!(worst <= 1);
    }

    #[test]
    fn lerp_many_matches() {
        for len in [1usize, 2, 3, 50] {
            let a: Vec<f32> = (0..len).map(|i| (i as f32 * 0.77).sin() * 3.0 - 0.5).collect();
            let p: Vec<f64> = (0..400).map(|k| k as f64 * 0.137 - 3.3).chain([f64::NAN, -0.0, 0.0, 1e30, -1e30, (len - 1) as f64, len as f64 - 1.0001]).collect();
            let mut o = vec![0.0f32; p.len()];
            lerp_many(&a, &p, &mut o);
            for (k, &q) in p.iter().enumerate() {
                assert_eq!(o[k].to_bits(), lerp_at(&a, q).to_bits(), "len {len} p {q}");
            }
        }
    }

    /// The blocked FIR matches the reference bit for bit (all lengths).
    #[test]
    fn fir_bit_exact() {
        let mut r = 12345u64;
        let mut rnd = || {
            r = r.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((r >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
        };
        for taps in [1usize, 3, 15, 31, 41, 63] {
            let h: Vec<f32> = (0..taps).map(|_| rnd()).collect();
            // ((v0.8.157) the block sizes' edges: 32, 64 and the overlapping last block)
            for n in [0usize, 1, 15, 16, 17, 31, 32, 33, 63, 64, 65, 96, 97, 100, 127, 128, 129, 913] {
                let x: Vec<f32> = (0..n + taps - 1).map(|_| rnd() * 1e3).collect();
                let (mut a, mut b) = (vec![0.0; n], vec![0.0; n]);
                fir(&x, &h, &mut a);
                fir_ref(&x, &h, &mut b);
                assert!(a.iter().zip(&b).all(|(p, q)| p.to_bits() == q.to_bits()), "taps {taps} n {n}");
                let x2: Vec<f32> = x.iter().map(|v| v * 0.37 - 1.0).collect();
                let (mut c, mut d, mut e) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
                fir2(&x, &x2, &h, &mut c, &mut d);
                fir_ref(&x2, &h, &mut e);
                assert!(c.iter().zip(&b).all(|(p, q)| p.to_bits() == q.to_bits()), "fir2 a taps {taps} n {n}");
                assert!(d.iter().zip(&e).all(|(p, q)| p.to_bits() == q.to_bits()), "fir2 b taps {taps} n {n}");
            }
        }
    }

    /// (v0.8.131) The blocked symmetric FIR gives the paired tap-major passes' sums bit for bit,
    /// zero taps left out included.
    #[test]
    fn fir_sym_bit_exact() {
        let mut r = 777u64;
        let mut rnd = || {
            r = r.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((r >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
        };
        for taps in [1usize, 3, 15, 31, 41, 51] {
            let m = taps / 2;
            let mut h: Vec<f32> = (0..=m).map(|_| rnd()).collect();
            // (every other tap of a quarter-rate band-pass is ~1e-17)
            for (j, v) in h.iter_mut().enumerate() {
                if (m - j) % 2 == 1 && taps > 3 {
                    *v = 1e-17;
                }
            }
            let h: Vec<f32> = h.iter().chain(h[..m].iter().rev()).copied().collect();
            // ((v0.8.157) the block sizes' edges: 32, 64 and the overlapping last block)
            for n in [0usize, 1, 7, 8, 9, 31, 32, 33, 63, 64, 65, 96, 97, 100, 127, 128, 129, 913] {
                let x: Vec<f32> = (0..n + 2 * m).map(|_| rnd()).collect();
                let mut a = vec![0.0; n];
                fir_sym(&x, &h, &mut a);
                let mut b: Vec<f32> = (0..n).map(|i| h[m] * x[i + m]).collect();
                for j in 0..m {
                    for (i, o) in b.iter_mut().enumerate() {
                        *o += h[j] * (x[i + j] + x[i + 2 * m - j]);
                    }
                }
                assert!(a.iter().zip(&b).all(|(p, q)| p.to_bits() == q.to_bits()), "taps {taps} n {n}");
            }
        }
    }

    /// (v0.8.157) `line_unit` is `line` with step 1, bit for bit: shifts either way, inside
    /// and past the ends, short arrays, a non-finite position.
    #[test]
    fn line_unit_is_line() {
        let sc = sinc();
        for len in [1usize, 2, 5, 10, 11, 300] {
            let a: Vec<f32> = (0..len).map(|i| ((i * 37 % 11) as f32) * 0.1 - 0.3).collect();
            for p0 in [-40.0, -7.3, -3.25, -0.4, -0.0, 0.0, 0.017, 0.5, 2.9, 4.0, 7.77, 290.0, 310.0, 2e9, f64::NAN] {
                for m in [0usize, 1, 9, 10, 64, 300, 320] {
                    let (mut o1, mut o2) = (vec![0.0f32; m], vec![0.0f32; m]);
                    sc.line(&a, p0, 1.0, &mut o1);
                    sc.line_unit(&a, p0, &mut o2);
                    assert!(o1.iter().zip(&o2).all(|(x, y)| x.to_bits() == y.to_bits()), "len {len} p0 {p0} m {m}");
                }
            }
        }
    }

    /// The band-limited interpolator: integer positions give the samples
    /// themselves, `line` equals `at`, the edges repeat, and a sine up to
    /// 0.37 of the sample rate (5 MHz from 13.5 MHz) keeps its amplitude
    /// within ±0.2 dB at any phase (linear interpolation: −3 dB at 0.37).
    #[test]
    fn sinc_interpolator_is_flat_and_exact() {
        let sc = sinc();
        let a: Vec<f32> = (0..64).map(|i| ((i * 37 % 11) as f32) * 0.1).collect();
        for i in 0..64 {
            assert!((sc.at(&a, i as f64) - a[i]).abs() < 1e-6);
        }
        assert_eq!(sc.at(&a, -50.0), a[0]);
        assert_eq!(sc.at(&a, 500.0), a[63]);
        let mut o = vec![0.0f32; 300];
        sc.line(&a, -3.3, 0.237, &mut o);
        for (j, &v) in o.iter().enumerate() {
            assert!((v - sc.at(&a, -3.3 + j as f64 * 0.237)).abs() < 1e-5, "line {j}");
        }
        for f in [0.05, 0.2, 0.3, 0.37] {
            let x: Vec<f32> = (0..400).map(|i| (2.0 * PI * f * i as f64).sin() as f32).collect();
            for mu in [0.1, 0.25, 0.5, 0.77] {
                // amplitude at a fixed fractional offset: least squares
                let (mut ss, mut sc2, mut cc, mut ys, mut yc) = (0.0, 0.0, 0.0, 0.0, 0.0);
                for i in 100..300 {
                    let p = i as f64 + mu;
                    let v = sc.at(&x, p) as f64;
                    let (s, c) = (2.0 * PI * f * p).sin_cos();
                    ss += s * s;
                    sc2 += s * c;
                    cc += c * c;
                    ys += v * s;
                    yc += v * c;
                }
                let det = ss * cc - sc2 * sc2;
                let amp = ((ys * cc - yc * sc2) / det).hypot((yc * ss - ys * sc2) / det);
                let db = 20.0 * amp.log10();
                assert!(db.abs() < 0.2, "f {f} mu {mu}: {db:.3} dB");
            }
        }
    }

    /// The CRT driver's matched low-pass (findings pass 3, item 29): −3 dB
    /// at its setting, the analog stage's magnitude within 0.5 dB to 5.5 MHz
    /// (0.75 at 6) on the 13.5 MHz pixel grid (no bilinear zero at Nyquist), 2 % step
    /// overshoot at Q 0.64; past its reach the bilinear design.
    #[test]
    fn matched_lowpass_follows_the_analog_stage() {
        let (fs, q) = (13.5e6, 0.64);
        let f3 = 5.0e6;
        let b = Biquad::lowpass_matched_3db(f3, q, fs);
        assert!((b.mag(f3, fs) - 0.5f64.sqrt()).abs() < 0.005, "at f3 {}", b.mag(f3, fs));
        // the analog stage with the same −3 dB point
        let ana = |f: f64, f0: f64| {
            let (re, im) = (1.0 - (f / f0).powi(2), f / f0 / q);
            1.0 / re.hypot(im)
        };
        let (mut lo, mut hi) = (f3, 2.0 * f3);
        for _ in 0..60 {
            let m = 0.5 * (lo + hi);
            if ana(f3, m) < 0.5f64.sqrt() { lo = m } else { hi = m }
        }
        for (f, tol) in [(1.0e6, 0.5), (3.0e6, 0.5), (4.0e6, 0.5), (5.5e6, 0.5), (6.0e6, 0.75)] {
            let d = 20.0 * (b.mag(f, fs) / ana(f, lo)).log10();
            assert!(d.abs() < tol, "{f}: {d:.2} dB off the analog stage");
        }
        let mut s = b;
        let y: Vec<f32> = (0..100).map(|_| s.tick(1.0)).collect();
        let os = y.iter().cloned().fold(0.0f32, f32::max) - 1.0;
        assert!((0.01..0.03).contains(&os) && (y[99] - 1.0).abs() < 1e-4, "overshoot {os}, settles {}", y[99]);
        let hi = Biquad::lowpass_matched_3db(6.4e6, q, fs);
        assert!((hi.mag(6.4e6, fs) - 0.5f64.sqrt()).abs() < 0.01, "6.4 MHz: {}", hi.mag(6.4e6, fs));
    }
}
