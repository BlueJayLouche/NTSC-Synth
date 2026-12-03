//! (v0.8.140) The MPEG-1 audio polyphase filterbank (ISO/IEC 11172-3 Annex C analysis, Annex
//! B synthesis): 32 subbands, 512-tap prototype; analysis then synthesis returns the input
//! 481 samples later (near-perfect reconstruction, about −85 dB).

use super::mpegtab::PROTO32;
use std::sync::OnceLock;

/// The analysis window C[n] = h[n]·(−1)^⌊n/64⌋ (h the prototype: PROTO32 / 32, symmetric
/// about 256), the synthesis window D[n] = 32·C[n], and the matrices.
pub struct Tabs {
    pub c: [f32; 512],
    pub d: [f32; 512],
    /// Analysis matrixing M[k][r] = cos((2k + 1)(r − 16)π / 64), and transposed.
    pub m: [[f32; 64]; 32],
    pub mt: [[f32; 32]; 64],
    /// Synthesis matrixing N[i][k] = cos((16 + i)(2k + 1)π / 64), and transposed.
    pub nm: [[f32; 32]; 64],
    pub nmt: [[f32; 64]; 32],
}

pub fn tabs() -> &'static Tabs {
    static T: OnceLock<Tabs> = OnceLock::new();
    T.get_or_init(|| {
        let mut h = [0.0f64; 512];
        for n in 0..=256 {
            h[n] = PROTO32[n] as f64 / 32.0;
        }
        for n in 1..256 {
            h[512 - n] = h[n];
        }
        let mut c = [0.0f32; 512];
        let mut d = [0.0f32; 512];
        for n in 0..512 {
            let s = if (n / 64) % 2 == 0 { 1.0 } else { -1.0 };
            c[n] = (h[n] * s) as f32;
            d[n] = (32.0 * h[n] * s) as f32;
        }
        let pi = std::f64::consts::PI;
        let mut m = [[0.0f32; 64]; 32];
        for (k, row) in m.iter_mut().enumerate() {
            for (r, v) in row.iter_mut().enumerate() {
                *v = ((2 * k + 1) as f64 * (r as f64 - 16.0) * pi / 64.0).cos() as f32;
            }
        }
        let mut nm = [[0.0f32; 32]; 64];
        for (i, row) in nm.iter_mut().enumerate() {
            for (k, v) in row.iter_mut().enumerate() {
                *v = ((16 + i) as f64 * (2 * k + 1) as f64 * pi / 64.0).cos() as f32;
            }
        }
        let mt = std::array::from_fn(|r| std::array::from_fn(|k| m[k][r]));
        let nmt = std::array::from_fn(|k| std::array::from_fn(|i| nm[i][k]));
        Tabs { c, d, m, mt, nm, nmt }
    })
}

/// Analysis of one block: the 32 subband samples whose newest input sample is `x[t + 31]`
/// (`x` holds at least 480 samples before `t`). (The sums run across their outputs, each in
/// its own order: they vectorise.)
#[inline]
pub fn analyze(x: &[f32], t: usize, out: &mut [f32; 32]) {
    let tb = tabs();
    let mut y = [0.0f32; 64];
    // X[n] = x[t + 31 − n]; Y[r] = Σⱼ C[r + 64j]·X[r + 64j]
    let base = t + 31;
    for j in 0..8 {
        let c = &tb.c[64 * j..64 * j + 64];
        let xs = &x[base - 64 * j - 63..=base - 64 * j];
        for r in 0..64 {
            y[r] += c[r] * xs[63 - r];
        }
    }
    // Sₖ = Σᵣ M[k][r]·Y[r]
    let mut o = [0.0f32; 32];
    for (r, &v) in y.iter().enumerate() {
        let col = &tb.mt[r];
        for k in 0..32 {
            o[k] += col[k] * v;
        }
    }
    *out = o;
}

/// Synthesis state: the last 16 matrixed vectors.
#[derive(Clone)]
pub struct Synth {
    v: Vec<[f32; 64]>,
    /// Index of the newest vector in `v`.
    head: usize,
}

impl Default for Synth {
    fn default() -> Self {
        Synth { v: vec![[0.0; 64]; 16], head: 0 }
    }
}

impl Synth {
    /// One block: 32 subband samples in, 32 output samples out.
    #[inline]
    pub fn run(&mut self, s: &[f32; 32], out: &mut [f32]) {
        let tb = tabs();
        self.head = (self.head + 15) % 16;
        let mut v0 = [0.0f32; 64];
        for (k, &sk) in s.iter().enumerate() {
            let col = &tb.nmt[k];
            for i in 0..64 {
                v0[i] += col[i] * sk;
            }
        }
        self.v[self.head] = v0;
        // out[j] = Σᵢ V₂ᵢ[j]·D[64i + j] + V₂ᵢ₊₁[32 + j]·D[64i + 32 + j]
        let mut acc = [0.0f32; 32];
        for i in 0..8 {
            let va = &self.v[(self.head + 2 * i) % 16];
            let vb = &self.v[(self.head + 2 * i + 1) % 16];
            let da = &tb.d[64 * i..64 * i + 32];
            let db = &tb.d[64 * i + 32..64 * i + 64];
            for j in 0..32 {
                acc[j] += va[j] * da[j] + vb[32 + j] * db[j];
            }
        }
        out[..32].copy_from_slice(&acc);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analysis_then_synthesis_returns_the_input_481_samples_late() {
        let mut x = vec![0.0f32; 512];
        let mut s = 12345u32;
        for _ in 0..32 * 200 {
            s = s.wrapping_mul(1664525).wrapping_add(1013904223);
            x.push((s >> 8) as f32 / 16_777_216.0 - 0.5);
        }
        let mut syn = Synth::default();
        let mut y = Vec::new();
        let mut sb = [0.0f32; 32];
        let mut o = [0.0f32; 32];
        let mut t = 512;
        while t + 32 <= x.len() {
            analyze(&x, t, &mut sb);
            syn.run(&sb, &mut o);
            y.extend_from_slice(&o);
            t += 32;
        }
        let mut err = 0.0f64;
        let mut pow = 0.0f64;
        for i in 600..y.len() {
            let e = (y[i] - x[512 + i - 481]) as f64;
            err += e * e;
            pow += (x[512 + i - 481] as f64).powi(2);
        }
        let snr = 10.0 * (pow / err).log10();
        assert!(snr > 80.0, "{snr} dB");
    }
}
