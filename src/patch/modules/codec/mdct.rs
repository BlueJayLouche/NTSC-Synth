//! (v0.8.140) MDCT / IMDCT of any length N (a multiple of 8) through an FFT of N / 4 points:
//! the window folded to a DCT-IV of N / 2 points, computed with pre- and post-twiddles.
//! X[k] = Σₙ x[n]·cos(π/M·(n + ½ + M/2)(k + ½)), M = N / 2; the inverse is the same kernel
//! (unscaled: windowed with a Princen-Bradley window and overlapped, the pair gives M / 2 × x).

use rustfft::num_complex::Complex32;
use std::sync::Arc;

#[derive(Clone)]
pub struct Mdct {
    m: usize,
    fft: Arc<dyn rustfft::Fft<f32>>,
    pre: Vec<Complex32>,
    post: Vec<Complex32>,
}

impl Mdct {
    /// For windows of `n` samples (n / 2 coefficients).
    pub fn new(n: usize) -> Self {
        let m = n / 2;
        let fft = rustfft::FftPlanner::new().plan_fft_forward(m / 2);
        let pi = std::f64::consts::PI;
        let pre = (0..m / 2).map(|i| Complex32::from_polar(1.0, (-pi * (i as f64 + 0.25) / m as f64) as f32)).collect();
        let post = (0..m / 2).map(|i| Complex32::from_polar(1.0, (-pi * i as f64 / m as f64) as f32)).collect();
        Mdct { m, fft, pre, post }
    }

    /// DCT-IV of `v` (M values) into `out`.
    fn dct4(&self, v: &[f32], out: &mut [f32]) {
        let m = self.m;
        let mut z: Vec<Complex32> = (0..m / 2).map(|i| Complex32::new(v[2 * i], v[m - 1 - 2 * i]) * self.pre[i]).collect();
        // (the FFT's scratch kept per thread: `process` would allocate it every call)
        thread_local! {
            static SCRATCH: std::cell::RefCell<Vec<Complex32>> = const { std::cell::RefCell::new(Vec::new()) };
        }
        SCRATCH.with(|sc| {
            let mut sc = sc.borrow_mut();
            let need = self.fft.get_inplace_scratch_len();
            if sc.len() < need {
                sc.resize(need, Complex32::new(0.0, 0.0));
            }
            self.fft.process_with_scratch(&mut z, &mut sc[..need]);
        });
        for i in 0..m / 2 {
            let y = z[i] * self.post[i];
            out[2 * i] = y.re;
            out[m - 1 - 2 * i] = -y.im;
        }
    }

    /// x: N windowed samples → M coefficients.
    pub fn forward(&self, x: &[f32], out: &mut [f32]) {
        let m = self.m;
        let h = m / 2;
        let mut v = vec![0.0f32; m];
        for i in 0..h {
            v[i] = -x[3 * h - 1 - i] - x[3 * h + i];
        }
        for i in h..m {
            v[i] = x[i - h] - x[3 * h - 1 - i];
        }
        self.dct4(&v, out);
    }

    /// M coefficients → N samples (to be windowed and overlapped).
    pub fn inverse(&self, x: &[f32], out: &mut [f32]) {
        let m = self.m;
        let h = m / 2;
        let mut u = vec![0.0f32; m];
        self.dct4(x, &mut u);
        for i in 0..2 * m {
            out[i] = if i < h {
                u[i + h]
            } else if i < 3 * h {
                -u[3 * h - 1 - i]
            } else {
                -u[i - 3 * h]
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_the_direct_transform_and_reconstructs() {
        let n = 64;
        let m = n / 2;
        let t = Mdct::new(n);
        let x: Vec<f32> = (0..n).map(|i| ((i * 37 % 17) as f32 - 8.0) / 8.0).collect();
        let mut a = vec![0.0f32; m];
        t.forward(&x, &mut a);
        for k in 0..m {
            let d: f64 = (0..n).map(|i| x[i] as f64 * (std::f64::consts::PI / m as f64 * (i as f64 + 0.5 + m as f64 / 2.0) * (k as f64 + 0.5)).cos()).sum();
            assert!((a[k] as f64 - d).abs() < 1e-3, "{k}: {} {d}", a[k]);
        }
        // sine window, 50 % overlap: M / 2 × the input
        let w: Vec<f32> = (0..n).map(|i| (std::f64::consts::PI / n as f64 * (i as f64 + 0.5)).sin() as f32).collect();
        let sig: Vec<f32> = (0..m * 8).map(|i| ((i * 7919 % 101) as f32 - 50.0) / 50.0).collect();
        let mut out = vec![0.0f32; sig.len() + n];
        let mut b = 0;
        while b + n <= sig.len() {
            let xw: Vec<f32> = (0..n).map(|i| sig[b + i] * w[i]).collect();
            let mut c = vec![0.0f32; m];
            t.forward(&xw, &mut c);
            let mut y = vec![0.0f32; n];
            t.inverse(&c, &mut y);
            for i in 0..n {
                out[b + i] += y[i] * w[i];
            }
            b += m;
        }
        for i in m..sig.len() - m {
            assert!((out[i] / (m as f32 / 2.0) - sig[i]).abs() < 1e-3, "{i}");
        }
    }
}
