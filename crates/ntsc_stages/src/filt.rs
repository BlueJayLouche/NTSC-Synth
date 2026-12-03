//! Shared streaming-filter kit for the FM recording models (VCR and
//! LaserDisc): linear-phase FIR design helpers, streaming real / complex FIRs
//! with history (any decimation), decimating analytic band-pass (`CDec`),
//! integer delays, parallel first-order IIRs, polyphase decimator.
//!
//! * causal streaming FIRs that keep their own input history across blocks
//!   (group delay `(taps-1)/2` for the linear-phase designs used here),
//! * a vectorisable axpy kernel with symmetric / antisymmetric tap folding,
//! * polyphase decimators (`SFir` / `CDec` for the oversampled FM path,
//!   `PolyDec` for any factor),
//! * first-order IIRs parallelised by chunk *pre-roll* (each chunk restarts
//!   from zero state a few hundred samples early; the poles used decay to
//!   < 1e-6 within the pre-roll, so the result equals the sequential filter),
//!   or exactly (`Iir1::exact`: the carried state added back per chunk),
//! * a fast polynomial atan for the FM discriminator.

use rayon::prelude::*;
use std::f64::consts::PI;

/// Compile a hot loop for AVX2 when the CPU has it (runtime-detected), with a
/// baseline (SSE2) fallback. The body is the same code, only the vector width
/// changes (no FMA contraction, so results are bit-identical). In builds that
/// already target a modern CPU (target-cpu=znver4) both versions get the full
/// native feature set. (AVX-512 was measured slower than AVX2 on the Xeon
/// used for development, so it is not dispatched separately.)
macro_rules! multiversion {
    ($(#[$m:meta])* $vis:vis fn $name:ident($($a:ident : $t:ty),* $(,)?) $body:block) => {
        $(#[$m])*
        $vis fn $name($($a: $t),*) {
            #[inline(always)]
            fn imp($($a: $t),*) $body
            #[cfg(target_arch = "x86_64")]
            {
                #[target_feature(enable = "avx2,fma")]
                unsafe fn v3($($a: $t),*) { imp($($a),*) }
                if std::arch::is_x86_feature_detected!("avx2") && std::arch::is_x86_feature_detected!("fma") {
                    // SAFETY: the CPU supports the enabled target features.
                    return unsafe { v3($($a),*) };
                }
            }
            imp($($a),*)
        }
    };
}

thread_local! {
    /// Per-thread scratch of the decimating FIR (phase input, partial sum).
    static SCR2: std::cell::RefCell<(Vec<f32>, Vec<f32>)> = const { std::cell::RefCell::new((Vec::new(), Vec::new())) };
}

thread_local! {
    /// Per-thread scratch of the fused chunk kernels.
    static SCR: std::cell::RefCell<Vec<f32>> = const { std::cell::RefCell::new(Vec::new()) };
}

thread_local! {
    /// (v0.8.158) Per-thread scratch of the decimating analytic FIR (`CDec`): a polyphase
    /// branch's partial outputs (re, im) — the 32 KB `Vec` a chunk allocated before.
    static SCR_CD: std::cell::RefCell<(Vec<f32>, Vec<f32>)> = const { std::cell::RefCell::new((Vec::new(), Vec::new())) };
    /// (v0.8.158) `CDec::run_chunks`' chunk outputs (re, im) handed to its consumer.
    static SCR_CZ: std::cell::RefCell<(Vec<f32>, Vec<f32>)> = const { std::cell::RefCell::new((Vec::new(), Vec::new())) };
}

/// Parallel chunk (samples at the processing rate).
pub const CHUNK: usize = 8192;
/// Inner block of the FIR kernel (keeps x/out in L1).
const SUB: usize = 1024;

#[inline]
pub fn floor_div(a: i64, b: i64) -> i64 {
    a.div_euclid(b)
}

fn hann(i: usize, n: usize) -> f64 {
    0.5 - 0.5 * (2.0 * PI * (i as f64 + 1.0) / (n as f64 + 1.0)).cos()
}

/// Hann-windowed sinc low-pass, odd length, unity DC gain.
pub fn lp_taps(fc: f64, fs: f64, taps: usize) -> Vec<f32> {
    assert!(taps % 2 == 1);
    let m = (taps / 2) as f64;
    let wc = fc / fs;
    let mut h: Vec<f64> = (0..taps)
        .map(|i| {
            let n = i as f64 - m;
            let s = if n == 0.0 { 2.0 * wc } else { (2.0 * PI * wc * n).sin() / (PI * n) };
            s * hann(i, taps)
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Band-pass: low-pass prototype of half-width `bw` shifted to `f0` (unity at f0).
pub fn bp_taps(f0: f64, bw: f64, fs: f64, taps: usize) -> Vec<f32> {
    let lp = lp_taps(bw, fs, taps);
    let m = (taps / 2) as f64;
    lp.iter()
        .enumerate()
        .map(|(i, &v)| (v as f64 * 2.0 * (2.0 * PI * f0 / fs * (i as f64 - m)).cos()) as f32)
        .collect()
}

/// (v0.8.117) Gaussian low-pass taps, unity DC gain, −3 dB at `f3`: no band edge, so filters
/// in series narrow (bandwidth / √n), as the analog filters of a dub chain do.
pub fn gauss_lp_taps(f3: f64, fs: f64, taps: usize) -> Vec<f32> {
    // |H(f)| = exp(−2π²σ²f²): −3 dB at f3 = √ln2 / (2πσ)
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * f3) * fs;
    let m = (taps / 2) as f64;
    let g: Vec<f64> = (0..taps).map(|i| (-((i as f64 - m) / sigma).powi(2) / 2.0).exp()).collect();
    let sum: f64 = g.iter().sum();
    g.iter().map(|&v| (v / sum) as f32).collect()
}

/// (v0.8.117) Gaussian band-pass around `f0` (the Gaussian low-pass shifted up), unity gain at f0.
pub fn gauss_bp_taps(f0: f64, f3: f64, fs: f64, taps: usize) -> Vec<f32> {
    let lp = gauss_lp_taps(f3, fs, taps);
    let m = (taps / 2) as f64;
    lp.iter()
        .enumerate()
        .map(|(i, &v)| (v as f64 * 2.0 * (2.0 * PI * f0 / fs * (i as f64 - m)).cos()) as f32)
        .collect()
}

/// Analytic (positive-frequency-only) band-pass with zero-phase magnitude
/// `mag(f)` for f > 0: returns (re, im) taps; re is symmetric, im antisymmetric.
/// The real input x then gives z = x*re + j x*im ~ (analytic) RF signal.
pub fn analytic_taps(mag: impl Fn(f64) -> f64, fs: f64, taps: usize) -> (Vec<f32>, Vec<f32>) {
    let m = (taps / 2) as isize;
    let nf = 2048usize;
    // h[n] = 2 * integral_0^{fs/2} mag(f) e^{j 2 pi f n / fs} df / fs   (numerical)
    let mut re = vec![0f32; taps];
    let mut im = vec![0f32; taps];
    let df = fs * 0.5 / nf as f64;
    // (v0.8.158) the magnitude at the nf frequency points, evaluated once (nf calls, not
    // taps × nf: a LaserDisc redesign took ~8–10 ms while a knob was dragged): `mag` is a
    // pure function and its argument the same expression, so every tap sums the same values
    let mags: Vec<f64> = (0..nf).map(|k| mag((k as f64 + 0.5) * df)).collect();
    for (i, (r, q)) in re.iter_mut().zip(im.iter_mut()).enumerate() {
        let n = (i as isize - m) as f64;
        let (mut sr, mut si) = (0.0, 0.0);
        for (k, &a) in mags.iter().enumerate() {
            let f = (k as f64 + 0.5) * df;
            let w = 2.0 * PI * f * n / fs;
            sr += a * w.cos();
            si += a * w.sin();
        }
        let w = hann(i, taps);
        *r = (2.0 * sr * df / fs * w) as f32;
        *q = (2.0 * si * df / fs * w) as f32;
    }
    (re, im)
}

/// Odd tap count spanning about `dur` seconds at `fs`, with (taps-1)/2
/// divisible by `m` (so the group delay is an integer number of base samples).
pub fn ntaps(dur: f64, fs: f64, m: usize) -> usize {
    let half = ((dur * fs * 0.5).round() as usize).max(m);
    let half = half.div_ceil(m) * m;
    2 * half + 1
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Sym {
    None,
    Even,
    Odd,
}

pub fn sym_of(h: &[f32]) -> Sym {
    let n = h.len();
    let tol = 1e-7 * h.iter().fold(0f32, |a, &v| a.max(v.abs())).max(1e-30);
    if (0..n / 2).all(|j| (h[j] - h[n - 1 - j]).abs() <= tol) {
        Sym::Even
    } else if (0..n / 2).all(|j| (h[j] + h[n - 1 - j]).abs() <= tol) && h[n / 2].abs() <= tol {
        Sym::Odd
    } else {
        Sym::None
    }
}

multiversion! {
    /// out[i] = sum_j h[j] x[i+j]   (x.len() >= out.len() + h.len() - 1).
    /// Taps are applied four at a time (one accumulator load/store per four
    /// taps); symmetric/antisymmetric taps are folded (x[i+j] +- x[i+t-1-j]).
    pub fn fir_kernel(x: &[f32], h: &[f32], sym: Sym, out: &mut [f32]) {
        match sym {
            Sym::Even => fir_sym::<true>(x, h, out),
            Sym::Odd => fir_sym::<false>(x, h, out),
            Sym::None => fir_plain(x, h, out),
        }
    }
}

#[inline(always)]
fn fir_sym<const EVEN: bool>(x: &[f32], h: &[f32], out: &mut [f32]) {
    let t = h.len();
    let n = out.len();
    debug_assert!(x.len() + 1 >= n + t);
    let m = t / 2;
    let mut a = 0;
    while a < n {
        let len = SUB.min(n - a);
        let o = &mut out[a..a + len];
        let xs = &x[a..a + len + t - 1];
        if EVEN {
            let hm = h[m];
            for (ov, &xv) in o.iter_mut().zip(&xs[m..m + len]) {
                *ov = hm * xv;
            }
        } else {
            o.fill(0.0);
        }
        let mut j = 0;
        while j + 4 <= m {
            let (h0, h1, h2, h3) = (h[j], h[j + 1], h[j + 2], h[j + 3]);
            let (p0, p1, p2, p3) = (&xs[j..j + len], &xs[j + 1..j + 1 + len], &xs[j + 2..j + 2 + len], &xs[j + 3..j + 3 + len]);
            let (q0, q1, q2, q3) = (
                &xs[t - 1 - j..t - 1 - j + len],
                &xs[t - 2 - j..t - 2 - j + len],
                &xs[t - 3 - j..t - 3 - j + len],
                &xs[t - 4 - j..t - 4 - j + len],
            );
            for k in 0..len {
                if EVEN {
                    o[k] += h0 * (p0[k] + q0[k]) + h1 * (p1[k] + q1[k]) + h2 * (p2[k] + q2[k]) + h3 * (p3[k] + q3[k]);
                } else {
                    o[k] += h0 * (p0[k] - q0[k]) + h1 * (p1[k] - q1[k]) + h2 * (p2[k] - q2[k]) + h3 * (p3[k] - q3[k]);
                }
            }
            j += 4;
        }
        while j < m {
            let hj = h[j];
            let p = &xs[j..j + len];
            let q = &xs[t - 1 - j..t - 1 - j + len];
            for k in 0..len {
                if EVEN {
                    o[k] += hj * (p[k] + q[k]);
                } else {
                    o[k] += hj * (p[k] - q[k]);
                }
            }
            j += 1;
        }
        a += len;
    }
}

#[inline(always)]
fn fir_plain(x: &[f32], h: &[f32], out: &mut [f32]) {
    let t = h.len();
    let n = out.len();
    debug_assert!(x.len() + 1 >= n + t);
    let mut a = 0;
    while a < n {
        let len = SUB.min(n - a);
        let o = &mut out[a..a + len];
        o.fill(0.0);
        let xs = &x[a..a + len + t - 1];
        let mut j = 0;
        while j + 4 <= t {
            let (h0, h1, h2, h3) = (h[j], h[j + 1], h[j + 2], h[j + 3]);
            let (p0, p1, p2, p3) = (&xs[j..j + len], &xs[j + 1..j + 1 + len], &xs[j + 2..j + 2 + len], &xs[j + 3..j + 3 + len]);
            for k in 0..len {
                o[k] += h0 * p0[k] + h1 * p1[k] + h2 * p2[k] + h3 * p3[k];
            }
            j += 4;
        }
        while j < t {
            let hj = h[j];
            for (ov, &xv) in o.iter_mut().zip(&xs[j..j + len]) {
                *ov += hj * xv;
            }
            j += 1;
        }
        a += len;
    }
}

multiversion! {
    /// (v0.8.158) Two plain FIRs of the same length (`h` into `o`, `g` into `p`) over the same
    /// input in one pass (each input loaded once, for both): every output is computed with
    /// exactly `fir_plain`'s operations in its order (the same SUB blocks, four taps a step
    /// summed left to right then added, the remaining taps one at a time), so `o` and `p` are
    /// bit-identical to `fir_kernel(x, h, Sym::None, o)` and `fir_kernel(x, g, Sym::None, p)`.
    fn fir_plain2(x: &[f32], h: &[f32], g: &[f32], o: &mut [f32], p: &mut [f32]) {
        let t = h.len();
        let n = o.len();
        debug_assert!(x.len() + 1 >= n + t && g.len() == t && p.len() == n);
        let mut a = 0;
        while a < n {
            let len = SUB.min(n - a);
            let oo = &mut o[a..a + len];
            let pp = &mut p[a..a + len];
            oo.fill(0.0);
            pp.fill(0.0);
            let xs = &x[a..a + len + t - 1];
            let mut j = 0;
            while j + 4 <= t {
                let (h0, h1, h2, h3) = (h[j], h[j + 1], h[j + 2], h[j + 3]);
                let (g0, g1, g2, g3) = (g[j], g[j + 1], g[j + 2], g[j + 3]);
                let (p0, p1, p2, p3) = (&xs[j..j + len], &xs[j + 1..j + 1 + len], &xs[j + 2..j + 2 + len], &xs[j + 3..j + 3 + len]);
                for k in 0..len {
                    let (x0, x1, x2, x3) = (p0[k], p1[k], p2[k], p3[k]);
                    oo[k] += h0 * x0 + h1 * x1 + h2 * x2 + h3 * x3;
                    pp[k] += g0 * x0 + g1 * x1 + g2 * x2 + g3 * x3;
                }
                j += 4;
            }
            while j < t {
                let (hj, gj) = (h[j], g[j]);
                for ((ov, pv), &xv) in oo.iter_mut().zip(pp.iter_mut()).zip(&xs[j..j + len]) {
                    *ov += hj * xv;
                    *pv += gj * xv;
                }
                j += 1;
            }
            a += len;
        }
    }
}

multiversion! {
    /// Complex FIR with a symmetric real part and an antisymmetric imaginary
    /// part (analytic band-pass) of the same length: both outputs from one
    /// pass over the input (each folded input pair is loaded once). Every
    /// output is computed with exactly the operations (and order) of
    /// `fir_kernel(.., Sym::Even, ..)` / `fir_kernel(.., Sym::Odd, ..)`.
    pub fn cfir_kernel(x: &[f32], hr: &[f32], hi: &[f32], or: &mut [f32], oi: &mut [f32]) {
        let t = hr.len();
        let n = or.len();
        debug_assert!(x.len() + 1 >= n + t && hi.len() == t && oi.len() == n);
        let m = t / 2;
        let mut a = 0;
        while a < n {
            let len = SUB.min(n - a);
            let o = &mut or[a..a + len];
            let p = &mut oi[a..a + len];
            let xs = &x[a..a + len + t - 1];
            let hm = hr[m];
            for (ov, &xv) in o.iter_mut().zip(&xs[m..m + len]) {
                *ov = hm * xv;
            }
            p.fill(0.0);
            let mut j = 0;
            while j + 4 <= m {
                let (h0, h1, h2, h3) = (hr[j], hr[j + 1], hr[j + 2], hr[j + 3]);
                let (g0, g1, g2, g3) = (hi[j], hi[j + 1], hi[j + 2], hi[j + 3]);
                let (p0, p1, p2, p3) = (&xs[j..j + len], &xs[j + 1..j + 1 + len], &xs[j + 2..j + 2 + len], &xs[j + 3..j + 3 + len]);
                let (q0, q1, q2, q3) = (
                    &xs[t - 1 - j..t - 1 - j + len],
                    &xs[t - 2 - j..t - 2 - j + len],
                    &xs[t - 3 - j..t - 3 - j + len],
                    &xs[t - 4 - j..t - 4 - j + len],
                );
                for k in 0..len {
                    let (a0, a1, a2, a3) = (p0[k], p1[k], p2[k], p3[k]);
                    let (b0, b1, b2, b3) = (q0[k], q1[k], q2[k], q3[k]);
                    o[k] += h0 * (a0 + b0) + h1 * (a1 + b1) + h2 * (a2 + b2) + h3 * (a3 + b3);
                    p[k] += g0 * (a0 - b0) + g1 * (a1 - b1) + g2 * (a2 - b2) + g3 * (a3 - b3);
                }
                j += 4;
            }
            while j < m {
                let (hj, gj) = (hr[j], hi[j]);
                let pp = &xs[j..j + len];
                let qq = &xs[t - 1 - j..t - 1 - j + len];
                for k in 0..len {
                    o[k] += hj * (pp[k] + qq[k]);
                    p[k] += gj * (pp[k] - qq[k]);
                }
                j += 1;
            }
            a += len;
        }
    }
}

pub fn par_fir(x: &[f32], h: &[f32], sym: Sym, out: &mut [f32], ch: usize) {
    let t = h.len();
    out.par_chunks_mut(ch).enumerate().for_each(|(c, o)| {
        let a = c * ch;
        fir_kernel(&x[a..a + o.len() + t - 1], h, sym, o);
    });
}

/// Input history for causal block filters: `feed` returns [last `keep` inputs | x].
#[derive(Default)]
pub struct Stream {
    hist: Vec<f32>,
    buf: Vec<f32>,
}

impl Stream {
    pub fn new(keep: usize) -> Self {
        Stream { hist: vec![0.0; keep], buf: Vec::new() }
    }
    /// [history | x[..k]]: the input needed by the first outputs of a block.
    pub fn head(&self, x: &[f32], k: usize) -> Vec<f32> {
        let mut v = Vec::with_capacity(self.hist.len() + k);
        v.extend_from_slice(&self.hist);
        v.extend_from_slice(&x[..k]);
        v
    }
    /// Remember the last samples of x (x.len() >= history length).
    pub fn update(&mut self, x: &[f32]) {
        let k = self.hist.len();
        self.hist.copy_from_slice(&x[x.len() - k..]);
    }
    pub fn feed(&mut self, x: &[f32]) -> &[f32] {
        let k = self.hist.len();
        self.buf.clear();
        self.buf.extend_from_slice(&self.hist);
        self.buf.extend_from_slice(x);
        let n = self.buf.len();
        self.hist.copy_from_slice(&self.buf[n - k..]);
        &self.buf
    }
}

/// Causal streaming FIR, optional polyphase decimation by `dec` (1 or 2).
/// Output i = sum_j h[j] x[dec*i - j].  Delay = (taps-1)/2 input samples.
pub struct SFir {
    hr: Vec<f32>,
    sym: Sym,
    dec: usize,
    s: Stream,
    /// polyphase branches of the reversed taps (decimating mode)
    hp: Vec<Vec<f32>>,
    /// Parallel chunk (output samples).
    ch: usize,
}

impl SFir {
    /// `dec` = decimation factor; for dec > 1, (taps - 1) must be a multiple of dec
    /// (`ntaps(.., m = dec)` guarantees it) so the input phase is preserved.
    pub fn new(h: Vec<f32>, dec: usize) -> Self {
        let t = h.len();
        assert!(t % 2 == 1 && dec >= 1 && (dec == 1 || (t - 1).is_multiple_of(dec)));
        let mut hr = h;
        hr.reverse();
        let sym = sym_of(&hr);
        let hp = (0..dec).map(|p| hr.iter().skip(p).step_by(dec).copied().collect()).collect();
        SFir { hr, sym, dec, s: Stream::new(t - 1), hp, ch: CHUNK }
    }
    /// Use parallel chunks of `ch` output samples (does not change the output).
    pub fn with_chunk(mut self, ch: usize) -> Self {
        self.ch = ch;
        self
    }
    /// Group delay in *input* samples.
    pub fn delay(&self) -> usize {
        (self.hr.len() - 1) / 2
    }
    /// Non-decimating `run` in output chunks of `ch` (`with_chunk`, default
    /// `CHUNK`) aligned at the block start, then `f(chunk index, chunk)` on each chunk while it is in
    /// cache. Outputs are computed exactly as `run` computes them.
    pub fn run_aligned_with(&mut self, x: &[f32], out: &mut [f32], f: impl Fn(usize, &mut [f32]) + Sync) {
        assert_eq!(self.dec, 1);
        debug_assert_eq!(x.len(), out.len());
        let h = self.hr.len() - 1;
        let n = x.len();
        let (hr, sym, ch) = (&self.hr, self.sym, self.ch);
        let head = self.s.head(x, ch.min(n));
        out.par_chunks_mut(ch).enumerate().for_each(|(c, o)| {
            let a = c * ch;
            let l = o.len();
            if c == 0 {
                fir_kernel(&head[..l + h], hr, sym, o);
            } else {
                fir_kernel(&x[a - h..a + l], hr, sym, o);
            }
            f(c, o);
        });
        if n >= h {
            self.s.update(x);
        } else {
            let _ = self.s.feed(x);
        }
    }
    /// Non-decimating `run` with a second output split like the first:
    /// `f(start, out chunk, out2 chunk)` runs on each output chunk right
    /// after it is computed (while it is in cache).
    pub fn run_pair(&mut self, x: &[f32], out: &mut [f32], out2: &mut [f32], f: impl Fn(usize, &mut [f32], &mut [f32]) + Sync) {
        assert_eq!(self.dec, 1);
        debug_assert!(x.len() == out.len() && out2.len() == out.len());
        let m = self.hr.len() - 1;
        let (hr, sym, ch) = (&self.hr, self.sym, self.ch);
        if x.len() < 2 * m {
            let b = self.s.feed(x);
            par_fir(b, hr, sym, out, ch);
            f(0, out, out2);
            return;
        }
        let head = self.s.head(x, m);
        let (o1, o2) = out.split_at_mut(m);
        let (p1, p2) = out2.split_at_mut(m);
        fir_kernel(&head, hr, sym, o1);
        f(0, o1, p1);
        o2.par_chunks_mut(ch).zip(p2.par_chunks_mut(ch)).enumerate().for_each(|(c, (o, p))| {
            let a = c * ch;
            fir_kernel(&x[a..a + o.len() + m], hr, sym, o);
            f(m + a, o, p);
        });
        self.s.update(x);
    }
    pub fn run(&mut self, x: &[f32], out: &mut [f32]) {
        if self.dec == 1 {
            debug_assert_eq!(x.len(), out.len());
            let m = self.hr.len() - 1;
            if x.len() < 2 * m {
                let b = self.s.feed(x);
                par_fir(b, &self.hr, self.sym, out, self.ch);
                return;
            }
            // first m outputs need the history; the rest read x directly (no block copy)
            let head = self.s.head(x, m);
            fir_kernel(&head, &self.hr, self.sym, &mut out[..m]);
            par_fir(x, &self.hr, self.sym, &mut out[m..], self.ch);
            self.s.update(x);
        } else {
            let d = self.dec;
            debug_assert_eq!(x.len(), d * out.len());
            let ch = self.ch;
            let hh = self.hr.len() - 1; // history length (a multiple of d)
            if x.len() < hh || d * ch < hh {
                // (a block shorter than the history, or chunks so short that more than the
                // first reach into it: [history | x] staged whole)
                let b = self.s.feed(x);
                let hp = &self.hp;
                out.par_chunks_mut(ch).enumerate().for_each(|(c, o)| sfir_dec_chunk(b, 0, hp, d, c * ch, o));
                return;
            }
            // (v0.8.158) only the first chunk reads the history: it reads [history | x's
            // head] (the reach of its outputs); the others index x directly (b[i] = x[i − hh]
            // for i ≥ hh) — the copy of the whole (doubled) block behind the history (~3.8 MB
            // a field) is gone. The same input values, so the same outputs.
            let hp = &self.hp;
            let l0 = ch.min(out.len());
            let k = (d * (l0 + hp[0].len() - 1)).saturating_sub(hh).min(x.len());
            let head = self.s.head(x, k);
            out.par_chunks_mut(ch).enumerate().for_each(|(c, o)| {
                if c == 0 {
                    sfir_dec_chunk(&head, 0, hp, d, 0, o);
                } else {
                    sfir_dec_chunk(x, hh, hp, d, c * ch, o);
                }
            });
            self.s.update(x);
        }
    }
}

/// One output chunk (from output `a`) of the decimating `SFir`: out[i] = Σ_p Σ_q hp[p][q]
/// b[d (i + q) + p], b = [history | x], read as `src[j − base]` (src = b with base 0, or x with
/// base = the history length). Per chunk, each phase is deinterleaved locally and run as a
/// contiguous FIR, the phases added in order.
fn sfir_dec_chunk(src: &[f32], base: usize, hp: &[Vec<f32>], d: usize, a: usize, o: &mut [f32]) {
    let l = o.len();
    SCR2.with(|sc| {
        let mut sc = sc.borrow_mut();
        let (e, tmp) = &mut *sc;
        tmp.resize(l, 0.0);
        for (p, h) in hp.iter().enumerate() {
            e.clear();
            e.extend((0..l + h.len() - 1).map(|k| src[d * (a + k) + p - base]));
            if p == 0 {
                fir_kernel(e, h, Sym::None, o);
            } else {
                fir_kernel(e, h, Sym::None, tmp);
                for (y, t) in o.iter_mut().zip(tmp.iter()) {
                    *y += *t;
                }
            }
        }
    });
}

/// Complex-tap causal FIR on a real input (analytic band-pass): two outputs.
pub struct CFir {
    hr: Vec<f32>,
    hi: Vec<f32>,
    sr: Sym,
    si: Sym,
    s: Stream,
    ch: usize,
}

impl CFir {
    pub fn new(re: Vec<f32>, im: Vec<f32>) -> Self {
        let t = re.len();
        let mut hr = re;
        let mut hi = im;
        hr.reverse();
        hi.reverse();
        let (sr, si) = (sym_of(&hr), sym_of(&hi));
        CFir { hr, hi, sr, si, s: Stream::new(t - 1), ch: CHUNK }
    }
    /// Use parallel chunks of `ch` output samples (does not change the output).
    pub fn with_chunk(mut self, ch: usize) -> Self {
        self.ch = ch;
        self
    }
    pub fn delay(&self) -> usize {
        (self.hr.len() - 1) / 2
    }
    /// Continue another filter's input stream (same length) with new taps.
    pub fn take_history(&mut self, o: &CFir) {
        if self.s.hist.len() == o.s.hist.len() {
            self.s.hist.clone_from(&o.s.hist);
        }
    }
    /// Streaming run in chunks of `cl` outputs aligned at the block start,
    /// fused with the consumer: for chunk ci, `f(ci, zr, zi, o1, o2)` gets
    /// the outputs z(jb − 1 .. jb + l) (one sample of overlap: z(−1) of the
    /// first chunk is `prev`, the previous block's last output) in
    /// thread-local scratch, plus chunk ci of `o1` (chunks of `cl`) and of
    /// `o2` (chunks of `cl2`). Every output is computed exactly as `run`
    /// computes it; the z arrays are never stored whole. Returns the last
    /// output.
    #[allow(clippy::too_many_arguments)]
    pub fn run_chunks(
        &mut self,
        x: &[f32],
        cl: usize,
        prev: (f32, f32),
        o1: &mut [f32],
        o2: &mut [f32],
        cl2: usize,
        f: impl Fn(usize, &[f32], &[f32], &mut [f32], &mut [f32]) + Sync,
    ) -> (f32, f32) {
        let t = self.hr.len();
        let h = t - 1;
        let n = x.len();
        assert!(cl > h && n > 0);
        let (hr, hi, sr, si) = (&self.hr, &self.hi, self.sr, self.si);
        let fused = sr == Sym::Even && si == Sym::Odd;
        let kern = |xs: &[f32], r: &mut [f32], i: &mut [f32]| {
            if fused {
                cfir_kernel(xs, hr, hi, r, i);
            } else {
                fir_kernel(xs, hr, sr, r);
                fir_kernel(xs, hi, si, i);
            }
        };
        // [history | first chunk of x]: input of the first chunk's outputs
        let head = self.s.head(x, cl.min(n));
        let last: Vec<(f32, f32)> = o1
            .par_chunks_mut(cl)
            .zip(o2.par_chunks_mut(cl2))
            .enumerate()
            .map(|(ci, (c1, c2))| {
                let jb = ci * cl;
                let l = cl.min(n - jb);
                SCR.with(|sc| {
                    let mut sc = sc.borrow_mut();
                    sc.resize(2 * (l + 1), 0.0);
                    let (zr, zi) = sc.split_at_mut(l + 1);
                    if ci == 0 {
                        zr[0] = prev.0;
                        zi[0] = prev.1;
                        kern(&head[..l + h], &mut zr[1..], &mut zi[1..]);
                    } else {
                        kern(&x[jb - 1 - h..jb + l], zr, zi);
                    }
                    f(ci, zr, zi, c1, c2);
                    (zr[l], zi[l])
                })
            })
            .collect();
        if n >= h {
            self.s.update(x);
        } else {
            let _ = self.s.feed(x);
        }
        *last.last().unwrap()
    }

    pub fn run(&mut self, x: &[f32], or: &mut [f32], oi: &mut [f32]) {
        let t = self.hr.len();
        let m = t - 1;
        let (hr, hi, sr, si, ch) = (&self.hr, &self.hi, self.sr, self.si, self.ch);
        let n = x.len();
        // analytic band-pass (even real / odd imaginary taps): fused kernel
        let fused = sr == Sym::Even && si == Sym::Odd;
        let kern = |xs: &[f32], r: &mut [f32], i: &mut [f32]| {
            if fused {
                cfir_kernel(xs, hr, hi, r, i);
            } else {
                fir_kernel(xs, hr, sr, r);
                fir_kernel(xs, hi, si, i);
            }
        };
        let both = |src: &[f32], r: &mut [f32], i: &mut [f32]| {
            r.par_chunks_mut(ch).zip(i.par_chunks_mut(ch)).enumerate().for_each(|(c, (r, i))| {
                let a = c * ch;
                let xs = &src[a..a + r.len() + t - 1];
                kern(xs, r, i);
            });
        };
        if n < 2 * m {
            let b = self.s.feed(x);
            both(b, or, oi);
            return;
        }
        let head = self.s.head(x, m);
        {
            let (r, i) = (&mut or[..m], &mut oi[..m]);
            kern(&head, r, i);
        }
        both(x, &mut or[m..], &mut oi[m..]);
        self.s.update(x);
    }
}

/// Complex-tap FIR on a real input, evaluated only at every `dec`-th input
/// sample (decimating analytic band-pass): or/oi[i] = Σ_j h[j] x[dec i - j].
/// For a band narrower than fs/dec the decimated analytic signal keeps all
/// the information (one Nyquist zone, no overlap).
pub struct CDec {
    hr: Vec<Vec<f32>>,
    hi: Vec<Vec<f32>>,
    t: usize,
    dec: usize,
    s: Stream,
    ph: Vec<Vec<f32>>,
}

impl CDec {
    pub fn new(re: Vec<f32>, im: Vec<f32>, dec: usize) -> Self {
        let t = re.len();
        assert!(t % 2 == 1 && (t - 1).is_multiple_of(dec));
        let (mut r, mut i) = (re, im);
        r.reverse();
        i.reverse();
        let br = |h: &Vec<f32>| (0..dec).map(|p| h.iter().skip(p).step_by(dec).copied().collect()).collect();
        CDec { hr: br(&r), hi: br(&i), t, dec, s: Stream::new(t - 1), ph: Vec::new() }
    }
    /// Group delay in input samples.
    pub fn delay(&self) -> usize {
        (self.t - 1) / 2
    }
    /// Continue another filter's input stream with new taps.
    pub fn take_history(&mut self, o: &CDec) {
        if self.s.hist.len() == o.s.hist.len() {
            self.s.hist.clone_from(&o.s.hist);
        }
    }
    pub fn run(&mut self, x: &[f32], or: &mut [f32], oi: &mut [f32]) {
        debug_assert_eq!(x.len(), self.dec * or.len());
        self.load(x, or.len());
        let (hr, hi, ph) = (&self.hr, &self.hi, &self.ph);
        or.par_chunks_mut(CHUNK).zip(oi.par_chunks_mut(CHUNK)).enumerate().for_each(|(c, (orc, oic))| {
            cdec_out(hr, hi, ph, c * CHUNK, orc, oic);
        });
    }

    /// (v0.8.158) `run` fused with its consumer, in chunks of `CHUNK` outputs aligned at the
    /// block start (as `CFir::run_chunks`): chunk ci's outputs z(jb − 1 .. jb + l) (one sample
    /// of overlap, recomputed with the same operations; z(−1) of the first chunk is `prev`, the
    /// previous block's last) go to `f(ci, zr, zi, o1 chunk, o2 chunk)` in thread-local
    /// scratch, never stored whole (`o1`, `o2`: `CHUNK`-sample chunks, as the outputs). `f` may
    /// change them: the chunk's last (zr[l], zi[l]) after `f` is the block's last when it is
    /// the last chunk. Every output is computed exactly as `run` computes it (`cdec_out`).
    /// Returns `f`'s results in chunk order and that last sample.
    pub fn run_chunks<R: Send>(
        &mut self,
        x: &[f32],
        prev: (f32, f32),
        o1: &mut [f32],
        o2: &mut [f32],
        f: impl Fn(usize, &mut [f32], &mut [f32], &mut [f32], &mut [f32]) -> R + Sync,
    ) -> (Vec<R>, (f32, f32)) {
        let n = o1.len();
        assert!(n > 0 && o2.len() == n && x.len() == self.dec * n);
        self.load(x, n);
        let (hr, hi, ph) = (&self.hr, &self.hi, &self.ph);
        let r: Vec<(R, (f32, f32))> = o1
            .par_chunks_mut(CHUNK)
            .zip(o2.par_chunks_mut(CHUNK))
            .enumerate()
            .map(|(ci, (c1, c2))| {
                let jb = ci * CHUNK;
                let l = c1.len();
                SCR_CZ.with(|sc| {
                    let mut sc = sc.borrow_mut();
                    let (zr, zi) = &mut *sc;
                    zr.resize(l + 1, 0.0);
                    zi.resize(l + 1, 0.0);
                    if ci == 0 {
                        zr[0] = prev.0;
                        zi[0] = prev.1;
                        cdec_out(hr, hi, ph, 0, &mut zr[1..], &mut zi[1..]);
                    } else {
                        cdec_out(hr, hi, ph, jb - 1, zr, zi);
                    }
                    let v = f(ci, zr, zi, c1, c2);
                    (v, (zr[l], zi[l]))
                })
            })
            .collect();
        let last = r.last().unwrap().1;
        (r.into_iter().map(|(v, _)| v).collect(), last)
    }

    /// Deinterleave [history | x] into the phase arrays (`ph`, n outputs) and keep the new
    /// history.
    fn load(&mut self, x: &[f32], n: usize) {
        let d = self.dec;
        let hl = self.t - 1; // history length, multiple of d
        let hk = hl / d;
        // deinterleave [history | x] into d phase arrays: e_p[k] = full[d k + p]
        if self.ph.len() != d {
            self.ph = vec![Vec::new(); d];
        }
        for (p, e) in self.ph.iter_mut().enumerate() {
            e.resize(hk + n, 0.0);
            for k in 0..hk {
                e[k] = self.s.hist[d * k + p];
            }
        }
        {
            let mut ph: Vec<&mut [f32]> = self.ph.iter_mut().map(|e| &mut e[hk..]).collect();
            deinterleave(x, d, &mut ph);
        }
        // new history = last hl inputs
        if x.len() >= hl {
            self.s.hist.copy_from_slice(&x[x.len() - hl..]);
        } else {
            let k = x.len();
            self.s.hist.rotate_left(k);
            self.s.hist[hl - k..].copy_from_slice(x);
        }
    }
}

/// Outputs s .. s + len of a `CDec` block (its branches `hr` / `hi`, phase arrays `ph`): or/oi =
/// Σ_p branch p's FIR on phase p. (v0.8.158) The real and imaginary branch FIRs in one pass
/// (`fir_plain2`: each exactly `fir_plain`'s operations, as the two `fir_kernel(.., Sym::None,
/// ..)` calls before) and the branches' partial outputs in thread-local scratch (a 32 KB `Vec`
/// a chunk before), added in the same order (branch 0, then += 1, += 2, …): bit-identical, and
/// each output's value does not depend on where its chunk starts.
fn cdec_out(hr: &[Vec<f32>], hi: &[Vec<f32>], ph: &[Vec<f32>], s: usize, or: &mut [f32], oi: &mut [f32]) {
    let l = or.len();
    SCR_CD.with(|sc| {
        let mut sc = sc.borrow_mut();
        let (tr, ti) = &mut *sc;
        for p in 0..hr.len() {
            let (h1, h2) = (&hr[p], &hi[p]);
            let e = &ph[p][s..s + l + h1.len() - 1];
            if p == 0 {
                fir_plain2(e, h1, h2, or, oi);
            } else {
                tr.resize(l, 0.0);
                ti.resize(l, 0.0);
                fir_plain2(e, h1, h2, tr, ti);
                or.iter_mut().zip(tr.iter()).for_each(|(y, t)| *y += *t);
                oi.iter_mut().zip(ti.iter()).for_each(|(y, t)| *y += *t);
            }
        }
    });
}

/// Split x into d phase arrays (out[p][k] = x[d k + p]).
fn deinterleave(x: &[f32], d: usize, out: &mut [&mut [f32]]) {
    match d {
        2 => {
            let (a, b) = out.split_at_mut(1);
            for ((c, o0), o1) in x.chunks_exact(2).zip(a[0].iter_mut()).zip(b[0].iter_mut()) {
                *o0 = c[0];
                *o1 = c[1];
            }
        }
        3 => {
            let (a, rest) = out.split_at_mut(1);
            let (b, c3) = rest.split_at_mut(1);
            for (((c, o0), o1), o2) in x.chunks_exact(3).zip(a[0].iter_mut()).zip(b[0].iter_mut()).zip(c3[0].iter_mut()) {
                *o0 = c[0];
                *o1 = c[1];
                *o2 = c[2];
            }
        }
        _ => {
            for (k, c) in x.chunks_exact(d).enumerate() {
                for p in 0..d {
                    out[p][k] = c[p];
                }
            }
        }
    }
}

/// Real linear-phase FIR from a zero-phase magnitude response (frequency
/// sampling + Hann window), odd length.
pub fn real_taps(mag: impl Fn(f64) -> f64, fs: f64, taps: usize) -> Vec<f32> {
    let m = (taps / 2) as isize;
    let nf = 2048usize;
    let df = fs * 0.5 / nf as f64;
    // (v0.8.158) `mag` evaluated once per frequency point (as `analytic_taps`; the same values)
    let mags: Vec<f64> = (0..nf).map(|k| mag((k as f64 + 0.5) * df)).collect();
    (0..taps)
        .map(|i| {
            let n = (i as isize - m) as f64;
            let mut s = 0.0;
            for (k, &a) in mags.iter().enumerate() {
                let f = (k as f64 + 0.5) * df;
                s += a * (2.0 * PI * f * n / fs).cos();
            }
            (2.0 * s * df / fs * hann(i, taps)) as f32
        })
        .collect()
}

/// Integer delay line with history.
pub struct Delay {
    d: usize,
    s: Stream,
}

impl Delay {
    pub fn new(d: usize) -> Self {
        Delay { d, s: Stream::new(d) }
    }
    /// Delay in samples.
    pub fn delay(&self) -> usize {
        self.d
    }
    /// Remember the history after a block read through `slices`.
    pub fn commit(&mut self, x: &[f32]) {
        if self.d > 0 {
            self.s.update(x);
        }
    }
    /// The delayed block as [history | x[..n - d]] (two slices).
    pub fn slices<'a>(&'a self, x: &'a [f32]) -> (&'a [f32], &'a [f32]) {
        (&self.s.hist, &x[..x.len() - self.d])
    }
    pub fn run(&mut self, x: &[f32], out: &mut [f32]) {
        let n = x.len();
        let d = self.d;
        if d == 0 {
            par_copy(x, out);
            return;
        }
        if n < d {
            let b = self.s.feed(x);
            out.copy_from_slice(&b[..n]);
            return;
        }
        // [history | x[..n-d]] straight into out (no staging buffer)
        out[..d].copy_from_slice(&self.s.hist);
        par_copy(&x[..n - d], &mut out[d..]);
        self.s.update(x);
    }

    /// out = delayed(x) − a (fused delay and subtraction, one pass).
    pub fn run_sub(&mut self, x: &[f32], a: &[f32], out: &mut [f32]) {
        let n = x.len();
        let d = self.d;
        if n < d {
            self.run(x, out);
            out.iter_mut().zip(a).for_each(|(y, c)| *y -= *c);
            return;
        }
        for ((o, &h), &c) in out[..d].iter_mut().zip(&self.s.hist).zip(&a[..d]) {
            *o = h - c;
        }
        out[d..].par_chunks_mut(CHUNK).zip(x[..n - d].par_chunks(CHUNK)).zip(a[d..].par_chunks(CHUNK)).for_each(|((o, x), a)| {
            for ((o, &x), &c) in o.iter_mut().zip(x).zip(a) {
                *o = x - c;
            }
        });
        if d > 0 {
            self.s.update(x);
        }
    }
}

/// Parallel copy (large blocks).
pub fn par_copy(x: &[f32], out: &mut [f32]) {
    out.par_chunks_mut(4 * CHUNK).zip(x.par_chunks(4 * CHUNK)).for_each(|(o, x)| o.copy_from_slice(x));
}

/// First-order IIR y = b0 x + b1 x[-1] - a1 y[-1], run in parallel chunks
/// with zero-state pre-roll (exact to < 1e-6 for |a1|^PRE ~ 0).
pub struct Iir1 {
    pub b0: f32,
    pub b1: f32,
    pub a1: f32,
    s: Stream,
    /// Exact chunking (`exact()`): zero-state chunks + the carried state of
    /// the previous chunk added back, instead of the pre-roll approximation.
    exact: bool,
    /// Last four outputs (exact mode).
    yh: [f32; 4],
    chunk: usize,
}

const PRE: usize = 384;

impl Iir1 {
    pub fn new(b0: f32, b1: f32, a1: f32) -> Self {
        Iir1 { b0, b1, a1, s: Stream::new(PRE), exact: false, yh: [0.0; 4], chunk: CHUNK }
    }
    /// Exact mode: the output is the sequential recursion's (to rounding),
    /// independent of the chunking; parallel chunks of `chunk` samples.
    pub fn exact(mut self, chunk: usize) -> Self {
        self.exact = true;
        self.s = Stream::new(4);
        self.chunk = chunk;
        self
    }
    /// Bilinear first-order shelf with unity DC gain: zero at fz, pole at fp.
    /// fz < fp boosts HF by fp/fz (pre-emphasis); fz > fp is the exact inverse.
    pub fn shelf(fz: f64, fp: f64, fs: f64) -> Self {
        let b = ntsc_base::dsp::Biquad::lead_lag(fz, fp, fs);
        Iir1::new(b.b0, b.b1, b.a1)
    }
    pub fn run(&mut self, x: &[f32], out: &mut [f32]) {
        self.run_with(x, out, |_, _| ());
    }

    /// `run`, then `f(chunk index, output chunk)` on each output chunk
    /// (`CHUNK` samples, or `exact`'s chunk, from 0) while it is still in
    /// cache; returns the
    /// per-chunk results in order.
    pub fn run_with<R: Send>(&mut self, x: &[f32], out: &mut [f32], f: impl Fn(usize, &mut [f32]) -> R + Sync) -> Vec<R> {
        if self.exact {
            return self.run_exact(x, out, f);
        }
        let n = x.len();
        let (b0, b1, p) = (self.b0, self.b1, -self.a1);
        // 4-step look-ahead form: y[n] = sum_{k<4} h[k] x[n-k] + p^3 b1 x[n-4] + p^4 y[n-4]
        // (h = impulse response), i.e. a 5-tap FIR followed by four independent
        // recursions, which vectorise (the plain recursion is latency-bound).
        let h = [b0, b1 + p * b0, p * (b1 + p * b0), p * p * (b1 + p * b0), p * p * p * b1];
        let p4 = p * p * p * p;
        // the pre-roll of the first chunk comes from the history
        let head = self.s.head(x, CHUNK.min(n));
        let r: Vec<R> = out
            .par_chunks_mut(CHUNK)
            .enumerate()
            .map(|(c, o)| {
                let a = c * CHUNK;
                let len = o.len();
                let src = if a == 0 { &head[..PRE + len] } else { &x[a - PRE..a + len] };
                iir1_chunk(src, &h, p4, o);
                f(c, o)
            })
            .collect();
        if n >= PRE {
            self.s.update(x);
        } else {
            let _ = self.s.feed(x);
        }
        r
    }

    /// Exact chunked run. Pass 1 (parallel): every chunk from zero state
    /// (4-step look-ahead form, inputs before the chunk are real). Then the
    /// true state entering each chunk (its last 4 outputs, needed only at
    /// the chunk ends) is carried sequentially, and pass 2 (parallel) adds
    /// each chunk's decaying zero-input response p4^(k/4+1) * y[k%4 - 4]
    /// until it is negligible, then calls `f`.
    fn run_exact<R: Send>(&mut self, x: &[f32], out: &mut [f32], f: impl Fn(usize, &mut [f32]) -> R + Sync) -> Vec<R> {
        let n = x.len();
        let cl = self.chunk;
        let (b0, b1, p) = (self.b0, self.b1, -self.a1);
        let h = [b0, b1 + p * b0, p * (b1 + p * b0), p * p * (b1 + p * b0), p * p * p * b1];
        let p4 = p * p * p * p;
        let head = self.s.head(x, cl.min(n));
        out.par_chunks_mut(cl).enumerate().for_each(|(c, o)| {
            let a = c * cl;
            let len = o.len();
            let src = if a == 0 { &head[..4 + len] } else { &x[a - 4..a + len] };
            iir1_chunk_zs(src, &h, p4, o);
        });
        // carried state: s[j] = y[start - 4 + j]
        let nc = n.div_ceil(cl);
        let mut states: Vec<[f32; 4]> = Vec::with_capacity(nc);
        let mut st = self.yh;
        for c in 0..nc {
            states.push(st);
            let (a, len) = (c * cl, cl.min(n - c * cl));
            // last 4 outputs of this chunk (true) = zero-state + response
            let mut nst = [0f32; 4];
            for (j, v) in nst.iter_mut().enumerate() {
                // position i = len - 4 + j (may be < 0 for tiny chunks)
                let i = len as i64 - 4 + j as i64;
                *v = if i >= 0 {
                    let i = i as usize;
                    out[a + i] + p4.powi((i / 4 + 1) as i32) * st[i % 4]
                } else {
                    st[(4 + i) as usize]
                };
            }
            st = nst;
        }
        self.yh = st;
        let r: Vec<R> = out
            .par_chunks_mut(cl)
            .zip(states.par_iter())
            .enumerate()
            .map(|(c, (o, s))| {
                let mut cr = [s[0] * p4, s[1] * p4, s[2] * p4, s[3] * p4];
                let mut i = 0;
                while i < o.len() {
                    if cr.iter().all(|v| v.abs() < 1e-30) {
                        break;
                    }
                    for (j, cv) in cr.iter_mut().enumerate() {
                        if i + j < o.len() {
                            o[i + j] += *cv;
                        }
                        *cv *= p4;
                    }
                    i += 4;
                }
                f(c, o)
            })
            .collect();
        if n >= 4 {
            self.s.update(x);
        } else {
            let _ = self.s.feed(x);
        }
        r
    }
}

multiversion! {
    /// Zero-state chunk of the look-ahead first-order IIR: src = 4 previous
    /// inputs + chunk input; o = chunk output.
    fn iir1_chunk_zs(src: &[f32], h: &[f32; 5], p4: f32, o: &mut [f32]) {
        let len = o.len();
        for (i, ov) in o.iter_mut().enumerate() {
            let w = &src[i..i + 5];
            *ov = h[0] * w[4] + h[1] * w[3] + h[2] * w[2] + h[3] * w[1] + h[4] * w[0];
        }
        for i in 4..len {
            o[i] += p4 * o[i - 4];
        }
    }
}

multiversion! {
    /// One chunk of the look-ahead first-order IIR: src = pre-roll (`PRE`) + chunk input.
    /// (v0.8.158) The 5-tap pass in one loop (each sample's sum 0 + h0 x[i] + h1 x[i−1] + … +
    /// h4 x[i−4] left to right: the order of the five passes over a zeroed buffer before,
    /// `0.0 +` first as their zero start was, so a −0 product still gives +0), the pre-roll's
    /// part in a stack array and the chunk's straight into `o` (no heap buffer, no copy), then
    /// the recursion over the pre-roll and on into `o` (each sample the same tap value plus
    /// p4 × the same recursed value 4 back): bit-identical.
    fn iir1_chunk(src: &[f32], h: &[f32; 5], p4: f32, o: &mut [f32]) {
        let len = o.len();
        let pre = src.len() - len;
        assert!(pre == PRE);
        let mut v = [0f32; PRE];
        // the pre-roll's first 4 samples: only the taps that reach its start
        for i in 0..4 {
            let mut s = 0.0;
            for k in 0..=i {
                s += h[k] * src[i - k];
            }
            v[i] = s;
        }
        for (i, vo) in v.iter_mut().enumerate().skip(4) {
            let w = &src[i - 4..i + 1];
            *vo = 0.0 + h[0] * w[4] + h[1] * w[3] + h[2] * w[2] + h[3] * w[1] + h[4] * w[0];
        }
        let sc = &src[pre - 4..];
        for (j, ov) in o.iter_mut().enumerate() {
            let w = &sc[j..j + 5];
            *ov = 0.0 + h[0] * w[4] + h[1] * w[3] + h[2] * w[2] + h[3] * w[1] + h[4] * w[0];
        }
        // recursion on 4 interleaved chains (dependence distance 4), zero state
        // at the start of the pre-roll
        for i in 4..PRE {
            v[i] += p4 * v[i - 4];
        }
        for j in 0..len.min(4) {
            o[j] += p4 * v[PRE - 4 + j];
        }
        for j in 4..len {
            o[j] += p4 * o[j - 4];
        }
    }
}

multiversion! {
    /// Discriminator pass 1: t = tan(dphi/2) = Im(z z'*) / (|z||z'| + Re(z z'*)),
    /// z = (ar, ai), z' = (br, bi) (previous sample).
    pub fn disc_half_tan(ar: &[f32], ai: &[f32], br: &[f32], bi: &[f32], out: &mut [f32]) {
        for ((o, (&a, &b)), (&pr, &pi)) in out.iter_mut().zip(ar.iter().zip(ai)).zip(br.iter().zip(bi)) {
            let c = a * pr + b * pi;
            let s = b * pr - a * pi;
            let mag = ((a * a + b * b) * (pr * pr + pi * pi)).sqrt();
            *o = s / (mag + c).max(1e-30);
        }
    }
}

multiversion! {
    /// Discriminator pass 1 for a decimated analytic signal: the phase step
    /// is first de-rotated by the constant θ = 2π fc/fs (cr = cos θ, sr = sin θ),
    /// so frequencies fc ± fs/2 map uniquely: t = tan((Δφ - θ)/2).
    pub fn disc_half_tan_rot(ar: &[f32], ai: &[f32], br: &[f32], bi: &[f32], cr: f32, sr: f32, out: &mut [f32]) {
        for ((o, (&a, &b)), (&pr, &pi)) in out.iter_mut().zip(ar.iter().zip(ai)).zip(br.iter().zip(bi)) {
            let c = a * pr + b * pi;
            let s = b * pr - a * pi;
            let c2 = c * cr + s * sr;
            let s2 = s * cr - c * sr;
            let mag = ((a * a + b * b) * (pr * pr + pi * pi)).sqrt();
            *o = s2 / (mag + c2).max(1e-30);
        }
    }
}

multiversion! {
    /// Discriminator pass 2: phase step -> instantaneous frequency -> video volts.
    pub fn disc_to_video(t: &[f32], out: &mut [f32], v0: f32, kv: f32, vlo: f32, vhi: f32) {
        for (o, &t) in out.iter_mut().zip(t) {
            *o = (v0 + kv * 2.0 * atan_fast(t)).max(vlo).min(vhi);
        }
    }
}

multiversion! {
    /// FM track read (fast path): out[j] += g cos(2 pi (pf[j] + (f0 + df j) d[j])),
    /// d[j] = wrapped phase increment pf[j+1] - pf[j] (pf has len(out) + 1 samples).
    pub fn fm_read_run(out: &mut [f32], pf: &[f32], f0: f32, df: f32, g: f32) {
        for (j, (o, w)) in out.iter_mut().zip(pf.windows(2)).enumerate() {
            let d = w[1] - w[0];
            let d = if d < 0.0 { d + 1.0 } else { d };
            *o += g * cos2pi(w[0] + (f0 + df * j as f32) * d);
        }
    }
}

multiversion! {
    /// fm_read_run into a fresh buffer: out[j] = g cos(2 pi (pf[j] + (f0 + df j) d[j])).
    pub fn fm_read_run_set(out: &mut [f32], pf: &[f32], f0: f32, df: f32, g: f32) {
        for (j, (o, w)) in out.iter_mut().zip(pf.windows(2)).enumerate() {
            let d = w[1] - w[0];
            let d = if d < 0.0 { d + 1.0 } else { d };
            *o = g * cos2pi(w[0] + (f0 + df * j as f32) * d);
        }
    }
}

multiversion! {
    /// fm_read_ff with per-sample gains: out[j] += g[j] cos(2 pi (pf[j] + ff[j] d[j])).
    pub fn fm_read_ffg(out: &mut [f32], pf: &[f32], ff: &[f32], g: &[f32]) {
        for (((o, w), &f), &g) in out.iter_mut().zip(pf.windows(2)).zip(ff).zip(g) {
            let d = w[1] - w[0];
            let d = if d < 0.0 { d + 1.0 } else { d };
            *o += g * cos2pi(w[0] + f * d);
        }
    }
}

multiversion! {
    /// fm_read_ffg into a fresh buffer.
    pub fn fm_read_ffg_set(out: &mut [f32], pf: &[f32], ff: &[f32], g: &[f32]) {
        for (((o, w), &f), &g) in out.iter_mut().zip(pf.windows(2)).zip(ff).zip(g) {
            let d = w[1] - w[0];
            let d = if d < 0.0 { d + 1.0 } else { d };
            *o = g * cos2pi(w[0] + f * d);
        }
    }
}

multiversion! {
    /// fm_read_ff into a fresh buffer: out[j] = g cos(2 pi (pf[j] + ff[j] d[j])).
    pub fn fm_read_ff_set(out: &mut [f32], pf: &[f32], ff: &[f32], g: f32) {
        for ((o, w), &f) in out.iter_mut().zip(pf.windows(2)).zip(ff) {
            let d = w[1] - w[0];
            let d = if d < 0.0 { d + 1.0 } else { d };
            *o = g * cos2pi(w[0] + f * d);
        }
    }
}

multiversion! {
    /// FM track read with a per-sample tape fraction:
    /// out[j] += g cos(2 pi (pf[j] + ff[j] d[j])).
    pub fn fm_read_ff(out: &mut [f32], pf: &[f32], ff: &[f32], g: f32) {
        for ((o, w), &f) in out.iter_mut().zip(pf.windows(2)).zip(ff) {
            let d = w[1] - w[0];
            let d = if d < 0.0 { d + 1.0 } else { d };
            *o += g * cos2pi(w[0] + f * d);
        }
    }
}

/// atan(t) for any t, max error ~1e-5 rad (odd minimax polynomial on [0,1]
/// with reciprocal range reduction). Branch-free friendly.
#[inline(always)]
pub fn atan_fast(t: f32) -> f32 {
    // branch-free: u = min(|t|, 1/|t|) in [0, 1], atan(|t|) = pi/2 - atan(1/|t|) for |t| > 1
    let at = t.abs();
    let u = at.min(1.0 / at.max(1e-30));
    let u2 = u * u;
    let p = u
        * (0.999_866
            + u2 * (-0.330_299_5 + u2 * (0.180_141 + u2 * (-0.085_133 + u2 * 0.020_835_1))));
    let r = if at > 1.0 { std::f32::consts::FRAC_PI_2 - p } else { p };
    r.copysign(t)
}

/// floor() without a libm call (baseline x86-64 has no SSE4.1 roundsd).
#[inline(always)]
pub fn ffloor(x: f64) -> f64 {
    let t = x as i64 as f64;
    if t > x {
        t - 1.0
    } else {
        t
    }
}

/// cos(2*pi*x) for |x| < 2^21 cycles, vectorisable (no table, no floor):
/// round-to-nearest by the 1.5*2^23 trick, then an even minimax polynomial
/// on [-0.5, 0.5] (max error 8e-7).
#[inline(always)]
pub fn cos2pi(x: f32) -> f32 {
    const M: f32 = 12_582_912.0; // 1.5 * 2^23
    let r = x - ((x + M) - M);
    let r2 = r * r;
    0.999_999_2
        + r2 * (-19.738_98 + r2 * (64.928_66 + r2 * (-85.271_6 + r2 * (58.790_38 + r2 * -21.070_905))))
}

/// Streaming polyphase decimating FIR (any factor `d`, any block length):
/// y[m] = sum_j h[j] x[m d - j] over the absolute input index, so outputs are
/// produced whenever an input with index divisible by `d` arrives. Each
/// polyphase branch is evaluated as contiguous axpy passes (vectorises).
pub struct PolyDec {
    h: Vec<f32>,
    d: usize,
    /// last h.len()-1 inputs
    hist: Vec<f32>,
    /// absolute index of the next input sample
    cnt: u64,
    buf: Vec<f32>,
    ph: Vec<f32>,
}

impl PolyDec {
    pub fn new(h: Vec<f32>, d: usize) -> Self {
        let t = h.len();
        PolyDec { h, d, hist: vec![0.0; t - 1], cnt: 0, buf: Vec::new(), ph: Vec::new() }
    }
    /// Group delay in input samples (linear-phase taps).
    pub fn delay(&self) -> usize {
        (self.h.len() - 1) / 2
    }
    /// Push `x`, append the outputs to `out`.
    pub fn run(&mut self, x: &[f32], out: &mut Vec<f32>) {
        let t = self.h.len();
        let d = self.d as u64;
        let n = x.len() as u64;
        self.buf.clear();
        self.buf.extend_from_slice(&self.hist);
        self.buf.extend_from_slice(x);
        // buf[k] has absolute index a0 + k
        let a0 = self.cnt as i64 - (t as i64 - 1);
        let m0 = self.cnt.div_ceil(d);
        let m1 = (self.cnt + n).div_ceil(d); // exclusive
        let nm = (m1 - m0) as usize;
        let base = out.len();
        out.resize(base + nm, 0.0);
        if nm > 0 {
            let o = &mut out[base..];
            // branch p: taps j = p + i d read x[(m - i) d - p]
            for p in 0..self.d {
                // e[k] = x[(m0 - imax + k) d - p] for k = 0 .. nm + imax
                let imax = (t - 1 - p.min(t - 1)) / self.d; // largest i with p + i d < t
                if p >= t {
                    break;
                }
                self.ph.clear();
                let first = (m0 as i64 - imax as i64) * d as i64 - p as i64 - a0;
                for k in 0..nm + imax {
                    let idx = first + (k as i64) * d as i64;
                    self.ph.push(if idx >= 0 { self.buf[idx as usize] } else { 0.0 });
                }
                for i in 0..=imax {
                    let c = self.h[p + i * self.d];
                    let e = &self.ph[imax - i..imax - i + nm];
                    for (y, &v) in o.iter_mut().zip(e) {
                        *y += c * v;
                    }
                }
            }
        }
        let l = self.buf.len();
        self.hist.copy_from_slice(&self.buf[l - (t - 1)..]);
        self.cnt += n;
    }
}

#[cfg(test)]
mod iir_tests {
    use super::*;

    /// Exact chunked IIR = the plain sequential recursion (to rounding),
    /// whatever the block and chunk sizes.
    #[test]
    fn iir1_exact_matches_sequential() {
        let n = 50_000;
        let x: Vec<f32> = (0..n).map(|i| ((i * 7919 % 1000) as f32 / 500.0 - 1.0) + if i % 3000 < 40 { 3.0 } else { 0.0 }).collect();
        let proto = Iir1::shelf(1.0 / (2.0 * PI * 1.3e-6), 1.0 / (2.0 * PI * 0.3e-6), 14.318e6);
        // reference
        let (b0, b1, a1) = (proto.b0 as f64, proto.b1 as f64, proto.a1 as f64);
        let (mut xp, mut yp) = (0f64, 0f64);
        let r: Vec<f64> = x.iter().map(|&v| { let y = b0 * v as f64 + b1 * xp - a1 * yp; xp = v as f64; yp = y; y }).collect();
        for (blk, ch) in [(50_000usize, 4096usize), (7_000, 1000), (12_345, 8192)] {
            let mut f = Iir1::shelf(1.0 / (2.0 * PI * 1.3e-6), 1.0 / (2.0 * PI * 0.3e-6), 14.318e6).exact(ch);
            let mut y = vec![0f32; n];
            let mut a = 0;
            while a < n {
                let e = (a + blk).min(n);
                f.run(&x[a..e], &mut y[a..e]);
                a = e;
            }
            let err = y.iter().zip(&r).fold(0f64, |m, (&a, &b)| m.max((a as f64 - b).abs()));
            assert!(err < 2e-5, "blk {blk} ch {ch}: {err}");
        }
    }
}

/// (v0.8.158) The optimised filter kit against its previous code (kept here as the
/// reference): bit-identical outputs, compared as bit patterns, over many designs and inputs.
#[cfg(test)]
mod v158_identity {
    use super::*;

    fn bits(v: &[f32]) -> Vec<u32> {
        v.iter().map(|x| x.to_bits()).collect()
    }

    /// Deterministic test input (Gaussian-ish, with spikes, ±0 and denormals).
    fn input(n: usize, seed: u64) -> Vec<f32> {
        let mut r = ntsc_base::dsp::Rng(seed | 1);
        (0..n)
            .map(|i| match i % 997 {
                3 => 0.0,
                5 => -0.0,
                7 => 1e-40,
                11 => 40.0,
                _ => r.gauss(),
            })
            .collect()
    }

    fn old_analytic_taps(mag: impl Fn(f64) -> f64, fs: f64, taps: usize) -> (Vec<f32>, Vec<f32>) {
        let m = (taps / 2) as isize;
        let nf = 2048usize;
        let mut re = vec![0f32; taps];
        let mut im = vec![0f32; taps];
        let df = fs * 0.5 / nf as f64;
        for (i, (r, q)) in re.iter_mut().zip(im.iter_mut()).enumerate() {
            let n = (i as isize - m) as f64;
            let (mut sr, mut si) = (0.0, 0.0);
            for k in 0..nf {
                let f = (k as f64 + 0.5) * df;
                let a = mag(f);
                let w = 2.0 * PI * f * n / fs;
                sr += a * w.cos();
                si += a * w.sin();
            }
            let w = hann(i, taps);
            *r = (2.0 * sr * df / fs * w) as f32;
            *q = (2.0 * si * df / fs * w) as f32;
        }
        (re, im)
    }

    fn old_real_taps(mag: impl Fn(f64) -> f64, fs: f64, taps: usize) -> Vec<f32> {
        let m = (taps / 2) as isize;
        let nf = 2048usize;
        let df = fs * 0.5 / nf as f64;
        (0..taps)
            .map(|i| {
                let n = (i as isize - m) as f64;
                let mut s = 0.0;
                for k in 0..nf {
                    let f = (k as f64 + 0.5) * df;
                    s += mag(f) * (2.0 * PI * f * n / fs).cos();
                }
                (2.0 * s * df / fs * hann(i, taps)) as f32
            })
            .collect()
    }

    /// The previous `CDec::run` (deinterleave, then per chunk two `fir_kernel` passes a branch
    /// and a fresh temp).
    fn old_cdec_run(c: &mut CDec, x: &[f32], or: &mut [f32], oi: &mut [f32]) {
        c.load(x, or.len());
        let (hr, hi, ph, d) = (&c.hr, &c.hi, &c.ph, c.dec);
        or.par_chunks_mut(CHUNK).zip(oi.par_chunks_mut(CHUNK)).enumerate().for_each(|(ci, (orc, oic))| {
            let a = ci * CHUNK;
            let l = orc.len();
            let mut tmp = vec![0f32; l];
            for p in 0..d {
                let (h1, h2) = (&hr[p], &hi[p]);
                let e = &ph[p][a..a + l + h1.len() - 1];
                if p == 0 {
                    fir_kernel(e, h1, Sym::None, orc);
                    fir_kernel(e, h2, Sym::None, oic);
                } else {
                    fir_kernel(e, h1, Sym::None, &mut tmp);
                    orc.iter_mut().zip(&tmp).for_each(|(y, t)| *y += *t);
                    fir_kernel(e, h2, Sym::None, &mut tmp);
                    oic.iter_mut().zip(&tmp).for_each(|(y, t)| *y += *t);
                }
            }
        });
    }

    fn old_iir1_chunk(src: &[f32], h: &[f32; 5], p4: f32, o: &mut [f32]) {
        let tot = src.len();
        let mut v = vec![0f32; tot];
        for (k, &hk) in h.iter().enumerate() {
            for (vo, &xv) in v[k..].iter_mut().zip(&src[..tot - k]) {
                *vo += hk * xv;
            }
        }
        for i in 4..tot {
            v[i] += p4 * v[i - 4];
        }
        o.copy_from_slice(&v[tot - o.len()..]);
    }

    #[test]
    fn taps_identical() {
        for (k, &(fs, taps)) in [(42.95e6, 31usize), (53.2e6, 37), (14.3e6, 21), (28.6e6, 69), (17.7e6, 27)].iter().enumerate() {
            let (lo, hi) = (2.0e6 + k as f64 * 1e5, 9.0e6 + k as f64 * 7e5);
            let mag = move |f: f64| {
                let h = 1.0 / (1.0 + (lo / f.max(1.0)).powi(12)).sqrt();
                let l = 1.0 / (1.0 + (f / hi).powi(16)).sqrt();
                h * l * (1.0 - (f / fs).min(0.9))
            };
            let (a, b) = (analytic_taps(mag, fs, taps), old_analytic_taps(mag, fs, taps));
            assert_eq!((bits(&a.0), bits(&a.1)), (bits(&b.0), bits(&b.1)), "analytic {k}");
            assert_eq!(bits(&real_taps(mag, fs, taps)), bits(&old_real_taps(mag, fs, taps)), "real {k}");
            // a band edge (step), as the VCR's chroma designs
            let step = move |f: f64| if (f - 0.3 * fs).abs() < 0.9e6 { 1.0 } else { 0.0 };
            let (a, b) = (analytic_taps(step, fs, taps), old_analytic_taps(step, fs, taps));
            assert_eq!((bits(&a.0), bits(&a.1)), (bits(&b.0), bits(&b.1)), "analytic step {k}");
        }
    }

    #[test]
    fn cdec_identical() {
        for &(d, taps, blocks) in &[(3usize, 31usize, &[30_000usize, 9, 50_001, 8192 * 3][..]), (2, 41, &[16_385, 7, 40_000][..]), (4, 33, &[20_000, 8193][..])] {
            let (re, im) = analytic_taps(|f| (f * 1e-7).sin().abs() + 0.1, 40e6, taps);
            let mut a = CDec::new(re.clone(), im.clone(), d);
            let mut b = CDec::new(re.clone(), im.clone(), d);
            let mut c = CDec::new(re, im, d);
            let mut prev = (0.25f32, -0.5f32);
            for (bi, &nb) in blocks.iter().enumerate() {
                let x = input(nb * d, 77 + bi as u64);
                let (mut ar, mut ai) = (vec![0f32; nb], vec![0f32; nb]);
                let (mut br, mut bi_) = (vec![0f32; nb], vec![0f32; nb]);
                a.run(&x, &mut ar, &mut ai);
                old_cdec_run(&mut b, &x, &mut br, &mut bi_);
                assert_eq!((bits(&ar), bits(&ai)), (bits(&br), bits(&bi_)), "cdec d {d} block {bi}");
                // run_chunks: each chunk sees z(jb − 1 .. jb + l) = (prev | the outputs)
                let (mut o1, mut o2) = (vec![0f32; nb], vec![0f32; nb]);
                let (_, last) = c.run_chunks(&x, prev, &mut o1, &mut o2, |ci, zr, zi, c1, c2| {
                    let jb = ci * CHUNK;
                    let (pr, pi) = if ci == 0 { prev } else { (br[jb - 1], bi_[jb - 1]) };
                    assert_eq!((zr[0].to_bits(), zi[0].to_bits()), (pr.to_bits(), pi.to_bits()));
                    assert_eq!((bits(&zr[1..]), bits(&zi[1..])), (bits(&br[jb..jb + c1.len()]), bits(&bi_[jb..jb + c1.len()])));
                    c1.copy_from_slice(&zr[1..]);
                    c2.copy_from_slice(&zi[1..]);
                });
                assert_eq!((bits(&o1), bits(&o2)), (bits(&br), bits(&bi_)));
                assert_eq!((last.0.to_bits(), last.1.to_bits()), (br[nb - 1].to_bits(), bi_[nb - 1].to_bits()));
                prev = last;
            }
        }
    }

    #[test]
    fn iir1_chunk_identical() {
        for (k, &(fz, fp)) in [(1.0 / (2.0 * PI * 0.4e-6), 1.0 / (2.0 * PI * 0.1e-6)), (1.0 / (2.0 * PI * 0.1e-6), 1.0 / (2.0 * PI * 0.4e-6)), (500e3, 30e3)].iter().enumerate() {
            let f = Iir1::shelf(fz, fp, 14.318e6);
            let (b0, b1, p) = (f.b0, f.b1, -f.a1);
            let h = [b0, b1 + p * b0, p * (b1 + p * b0), p * p * (b1 + p * b0), p * p * p * b1];
            let p4 = p * p * p * p;
            for &len in &[0usize, 1, 3, 4, 5, 100, 8192] {
                let mut src = input(PRE + len, 5 + k as u64 + len as u64);
                if len == 100 {
                    // signed zeros, so a −0 product is met at every tap position
                    src.iter_mut().take(PRE).for_each(|v| *v = -0.0);
                }
                let (mut a, mut b) = (vec![0f32; len], vec![0f32; len]);
                iir1_chunk(&src, &h, p4, &mut a);
                old_iir1_chunk(&src, &h, p4, &mut b);
                assert_eq!(bits(&a), bits(&b), "iir1 {k} len {len}");
            }
        }
    }

    #[test]
    fn sfir_dec_identical() {
        for &(d, dur) in &[(2usize, 2.2e-6), (3, 1.0e-6)] {
            let fs = 28.6e6;
            let t = ntaps(dur, fs, d);
            let h = lp_taps(5e6, fs, t);
            // the previous decimating run: [history | x] staged whole (`feed`), every chunk
            // reading it
            let mut a = SFir::new(h.clone(), d);
            let mut b = SFir::new(h.clone(), d);
            for (bi, &nb) in [20_000usize, 3, 8192 * 2 + 5, 1, 30_001].iter().enumerate() {
                let x = input(nb * d, 300 + bi as u64);
                let (mut oa, mut ob) = (vec![0f32; nb], vec![0f32; nb]);
                a.run(&x, &mut oa);
                let bb = b.s.feed(&x).to_vec();
                let (hp, ch) = (&b.hp, b.ch);
                ob.par_chunks_mut(ch).enumerate().for_each(|(c, o)| sfir_dec_chunk(&bb, 0, hp, d, c * ch, o));
                assert_eq!(bits(&oa), bits(&ob), "sfir d {d} block {bi}");
            }
        }
    }
}
