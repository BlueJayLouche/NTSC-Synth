//! (v0.8.140) The psychoacoustic model shared by the perceptual codecs (MP2, MP3, AAC): the
//! ISO/IEC 11172-3 psychoacoustic model 2 (Annex D.2) — a Hann-windowed FFT, unpredictability
//! of each line from the two blocks before (tonality), energies in threshold partitions about
//! a third of a Bark wide, the spreading function, tone-masking-noise / noise-masking-tone
//! offsets, pre-echo control against the block before, the absolute threshold of hearing,
//! perceptual entropy. Samples in 16-bit units (±32768 = full scale); a full-scale sine is
//! taken as 96 dB SPL for the threshold in quiet.

use rustfft::num_complex::Complex32;
use std::sync::Arc;

/// Bark of a frequency (Zwicker & Terhardt).
pub fn bark(f: f64) -> f64 {
    13.0 * (0.00076 * f).atan() + 3.5 * ((f / 7500.0) * (f / 7500.0)).atan()
}

/// Threshold in quiet (dB SPL) at `f` Hz: Painter & Spanias as modified by G. Bouvigne (the
/// LAME encoder's curve), flattened below 100 Hz and above 20 kHz as there.
pub fn ath_db(f: f64) -> f64 {
    let f = (f / 1000.0).clamp(0.1, 24.0);
    3.64 * f.powf(-0.8) - 6.8 * (-0.6 * (f - 3.4) * (f - 3.4)).exp() + 6.0 * (-0.15 * (f - 8.7) * (f - 8.7)).exp() + 0.6e-3 * f.powi(4)
}

/// Spreading function of model 2 between partitions at `bi` (masker) and `bj` (maskee) Bark.
fn spread(bi: f64, bj: f64) -> f64 {
    let d = bj - bi;
    let tmpx = if d >= 0.0 { 3.0 * d } else { 1.5 * d };
    let x = if (0.5..=2.5).contains(&tmpx) { 8.0 * ((tmpx - 0.5) * (tmpx - 0.5) - 2.0 * (tmpx - 0.5)) } else { 0.0 };
    let tmpy = 15.811389 + 7.5 * (tmpx + 0.474) - 17.5 * (1.0 + (tmpx + 0.474) * (tmpx + 0.474)).sqrt();
    if tmpy < -100.0 {
        0.0
    } else {
        10f64.powf((x + tmpy) / 10.0)
    }
}

/// One FFT size's model (long or short blocks) with its state.
#[derive(Clone)]
pub struct Psy {
    pub n: usize,
    pub fs: f64,
    win: Vec<f32>,
    fft: Arc<dyn rustfft::Fft<f32>>,
    /// Partitions: first FFT line, end line.
    pub parts: Vec<(usize, usize)>,
    /// Spreading: per maskee partition, (first masker, weights).
    sp: Vec<(usize, Vec<f32>)>,
    /// Normalisation of the spreading per partition.
    rnorm: Vec<f32>,
    /// Threshold in quiet per partition (energy, FFT units).
    qthr: Vec<f32>,
    /// Tone masking noise / noise masking tone offsets (dB).
    tmn: f32,
    nmt: f32,
    /// Least signal-to-mask ratio per partition (dB; 0: none).
    minval: Vec<f32>,
    /// Threshold change per partition (dB; 0: none).
    lower: Vec<f32>,
    /// Bark of each partition's centre.
    bval: Vec<f32>,
    /// The two blocks before: magnitude and unit phasor per line.
    prev: [Vec<(f32, Complex32)>; 2],
    /// Thresholds of the block before (pre-echo control).
    nb_prev: Vec<f32>,
    buf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    /// Per partition energy and tonality-weighted energy (working buffers).
    e: Vec<f32>,
    cw: Vec<f32>,
}

/// Partitions to bands: per band the partitions it overlaps (in order) and the share of each
/// (`Psy::to_bands`, made once).
#[derive(Default)]
pub struct BandMap {
    bands: Vec<Vec<(usize, f32)>>,
}

impl BandMap {
    /// Partition energies / thresholds summed over the bands (as `Psy::to_bands`).
    pub fn apply(&self, en: &[f32], thr: &[f32], ben: &mut Vec<f32>, bthr: &mut Vec<f32>) {
        ben.clear();
        bthr.clear();
        for b in &self.bands {
            let (mut se, mut st) = (0.0f32, 0.0f32);
            for &(j, fr) in b {
                se += fr * en[j];
                st += fr * thr[j];
            }
            ben.push(se);
            bthr.push(st);
        }
    }
}

/// Energy (FFT units, Hann) of a full-scale sine: the 96 dB reference.
fn fs_energy(n: usize) -> f64 {
    // Σ|X|² of a Hann-windowed sine of amplitude A: A² n² · 3/32
    32768.0f64 * 32768.0 * (n * n) as f64 * 3.0 / 32.0
}

impl Psy {
    /// Model for FFT size `n` at `fs` Hz; `tmn` / `nmt` the masking offsets (dB).
    pub fn new(n: usize, fs: f64, tmn: f32, nmt: f32) -> Self {
        let win: Vec<f32> = (0..n).map(|i| (0.5 - 0.5 * (2.0 * std::f64::consts::PI * (i as f64 + 0.5) / n as f64).cos()) as f32).collect();
        let fft = rustfft::FftPlanner::new().plan_fft_forward(n);
        let nl = n / 2 + 1;
        let lf = |k: usize| k as f64 * fs / n as f64;
        // partitions about ⅓ Bark wide (at least one line)
        let mut parts = Vec::new();
        let mut k = 0;
        while k < nl {
            let z0 = bark(lf(k));
            let mut e = k + 1;
            while e < nl && bark(lf(e)) - z0 < 1.0 / 3.0 {
                e += 1;
            }
            parts.push((k, e));
            k = e;
        }
        let bv: Vec<f64> = parts.iter().map(|&(a, b)| bark(lf(a) * 0.5 + lf(b - 1) * 0.5)).collect();
        let np = parts.len();
        let mut sp = Vec::with_capacity(np);
        let mut rnorm = Vec::with_capacity(np);
        for j in 0..np {
            let w: Vec<f64> = (0..np).map(|i| spread(bv[i], bv[j])).collect();
            let first = w.iter().position(|&v| v > 0.0).unwrap_or(0);
            let last = w.iter().rposition(|&v| v > 0.0).unwrap_or(0);
            let s: f64 = w.iter().sum();
            rnorm.push((1.0 / s.max(1e-30)) as f32);
            sp.push((first, w[first..=last].iter().map(|&v| v as f32).collect()));
        }
        let e0 = fs_energy(n);
        let qthr = parts
            .iter()
            .map(|&(a, b)| {
                let m = (a..b).map(|k| ath_db(lf(k).max(1.0))).fold(f64::MAX, f64::min);
                ((b - a) as f64 * e0 * 10f64.powf((m - 96.0) / 10.0) / (n as f64 / 2.0)) as f32
            })
            .collect();
        Psy {
            n,
            fs,
            win,
            fft,
            parts,
            sp,
            rnorm,
            qthr,
            tmn,
            nmt,
            minval: vec![0.0; np],
            lower: vec![0.0; np],
            bval: bv.iter().map(|&b| b as f32).collect(),
            prev: [vec![(0.0, Complex32::new(1.0, 0.0)); nl], vec![(0.0, Complex32::new(1.0, 0.0)); nl]],
            nb_prev: vec![f32::MAX; np],
            buf: vec![Complex32::new(0.0, 0.0); n],
            scratch: Vec::new(),
            e: vec![0.0; np],
            cw: vec![0.0; np],
        }
    }

    /// LAME's low-frequency limit on masking ("minval", from model 2's): below 13 Bark the
    /// threshold stays at least 8 − max(20 (z / 10 − 1), −3) dB under the signal (11 dB low
    /// down, 8 dB at 10 Bark, 2 dB at 13).
    pub fn with_minval_lame(mut self) -> Self {
        self.minval = self.bval.iter().map(|&z| if z > 13.1 { 0.0 } else { 8.0 - (20.0 * (z / 10.0 - 1.0)).max(-3.0) }).collect();
        self
    }

    /// LAME's "masking_lower" across the partitions: the threshold lowered by `sk` dB at the
    /// lowest partition, by less up the spectrum (sk · (n − b) / n), nothing at the top (its
    /// default −7.4 dB).
    pub fn with_masking_lower(mut self, sk: f32) -> Self {
        let n = self.parts.len() as f32;
        self.lower = (0..self.parts.len()).map(|b| sk * (n - b as f32) / n).collect();
        self
    }

    /// The block's windowed FFT into `buf`.
    fn fft_block(&mut self, x: &[f32]) {
        for (i, b) in self.buf.iter_mut().enumerate() {
            *b = Complex32::new(x[i] * self.win[i], 0.0);
        }
        if self.scratch.len() < self.fft.get_inplace_scratch_len() {
            self.scratch.resize(self.fft.get_inplace_scratch_len(), Complex32::new(0.0, 0.0));
        }
        self.fft.process_with_scratch(&mut self.buf, &mut self.scratch);
    }

    /// Only the state of a block (its spectrum for the tonality of the next two): for a block
    /// whose thresholds are not needed (the short blocks of a long granule but the last two).
    pub fn spectrum(&mut self, x: &[f32]) {
        self.fft_block(x);
        let nl = self.n / 2 + 1;
        let [p1, p2] = &mut self.prev;
        for &(a, z) in self.parts.iter() {
            for k in a..z.min(nl) {
                let c = self.buf[k];
                let r = c.norm();
                p2[k] = p1[k];
                p1[k] = (r, if r > 0.0 { c / r } else { Complex32::new(1.0, 0.0) });
            }
        }
    }

    /// Analyse one block of `n` samples (16-bit units): per partition the energy and the
    /// masking threshold (both FFT units) into `en` / `thr`; returns the perceptual entropy.
    /// `preecho`: limit the threshold to twice the block before's (long blocks).
    pub fn block(&mut self, x: &[f32], en: &mut Vec<f32>, thr: &mut Vec<f32>, preecho: bool) -> f32 {
        self.fft_block(x);
        let n = self.n;
        let nl = n / 2 + 1;
        let np = self.parts.len();
        let (e, cw) = (&mut self.e, &mut self.cw);
        e.fill(0.0);
        cw.fill(0.0);
        let [p1, p2] = &mut self.prev;
        for (b, &(a, z)) in self.parts.iter().enumerate() {
            for k in a..z.min(nl) {
                let c = self.buf[k];
                let r = c.norm();
                // unpredictability: distance from the line predicted from the two blocks before
                // (magnitude 2r₁ − r₂, phase 2φ₁ − φ₂: the unit phasors u₁² ū₂)
                let rp = 2.0 * p1[k].0 - p2[k].0;
                let (u1, u2) = (p1[k].1, p2[k].1);
                let pred = u1 * u1 * u2.conj() * rp;
                let un = (c - pred).norm() / (r + rp.abs()).max(1e-9);
                p2[k] = p1[k];
                p1[k] = (r, if r > 0.0 { c / r } else { Complex32::new(1.0, 0.0) });
                let r2 = r * r;
                e[b] += r2;
                cw[b] += r2 * un.min(1.0);
            }
        }
        en.clear();
        thr.clear();
        let mut pe = 0.0f32;
        for j in 0..np {
            let (first, w) = &self.sp[j];
            let (mut ecb, mut ct) = (0.0f32, 0.0f32);
            for (i, &wi) in w.iter().enumerate() {
                ecb += e[first + i] * wi;
                ct += cw[first + i] * wi;
            }
            let cb = if ecb > 0.0 { ct / ecb } else { 1.0 };
            let tb = (-0.299 - 0.43 * cb.max(1e-9).ln()).clamp(0.0, 1.0);
            let snr = (tb * self.tmn + (1.0 - tb) * self.nmt).max(self.minval[j]) - self.lower[j];
            let nb = ecb * self.rnorm[j] * 10f32.powf(-snr / 10.0);
            let mut t = nb;
            if preecho {
                t = t.min(2.0 * self.nb_prev[j]);
            }
            self.nb_prev[j] = nb;
            let t = t.max(self.qthr[j]);
            let (a, z) = self.parts[j];
            if e[j] > t {
                pe += (z - a) as f32 * ((e[j] + 1.0) / (t + 1.0)).ln();
            }
            en.push(e[j]);
            thr.push(t);
        }
        pe
    }

    /// The map of `to_bands` for bands given by their edges in Hz, made once.
    pub fn band_map(&self, edges: &[f64]) -> BandMap {
        let per = self.fs / self.n as f64;
        let bands = edges
            .windows(2)
            .map(|w| {
                let (lo, hi) = (w[0] / per, w[1] / per);
                let mut v = Vec::new();
                for (j, &(a, z)) in self.parts.iter().enumerate() {
                    let (a, z) = (a as f64 - 0.5, z as f64 - 0.5);
                    let ov = (hi.min(z) - lo.max(a)).max(0.0);
                    if ov > 0.0 {
                        v.push((j, (ov / (z - a)) as f32));
                    }
                }
                v
            })
            .collect();
        BandMap { bands }
    }

    /// Partition energies / thresholds summed over bands given by their edges in Hz
    /// (`edges[i]`…`edges[i + 1]`), a partition shared by two bands split by its lines.
    pub fn to_bands(&self, en: &[f32], thr: &[f32], edges: &[f64], ben: &mut Vec<f32>, bthr: &mut Vec<f32>) {
        let per = self.fs / self.n as f64;
        ben.clear();
        bthr.clear();
        for w in edges.windows(2) {
            let (lo, hi) = (w[0] / per, w[1] / per);
            let (mut se, mut st) = (0.0f32, 0.0f32);
            for (j, &(a, z)) in self.parts.iter().enumerate() {
                let (a, z) = (a as f64 - 0.5, z as f64 - 0.5);
                let ov = (hi.min(z) - lo.max(a)).max(0.0);
                if ov > 0.0 {
                    let fr = (ov / (z - a)) as f32;
                    se += fr * en[j];
                    st += fr * thr[j];
                }
            }
            ben.push(se);
            bthr.push(st);
        }
    }

    /// Threshold in quiet over a band (Hz edges), FFT energy units.
    pub fn ath_band(&self, lo: f64, hi: f64) -> f32 {
        let per = self.fs / self.n as f64;
        let m = {
            let mut f = lo.max(1.0);
            let mut m = f64::MAX;
            while f <= hi.max(lo + 1.0) {
                m = m.min(ath_db(f));
                f += per * 0.5;
            }
            m
        };
        ((hi - lo) / per * fs_energy(self.n) * 10f64.powf((m - 96.0) / 10.0) / (self.n as f64 / 2.0)) as f32
    }
}
