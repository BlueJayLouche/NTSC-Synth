//! Long impulse responses in real time: uniformly partitioned overlap-save convolution
//! (Gardner 1995; Wefers 2015). Each ear's response is cut into blocks, and each block's
//! spectrum multiplies the matching block of past input.

use crate::PAIRS;
use realfft::num_complex::Complex32;
use realfft::{ComplexToReal, RealFftPlanner, RealToComplex};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::Arc;

/// Four impulse responses, ready to convolve.
pub struct Partitioned {
    pub blocks: usize,
    /// Blocks of delay before this part starts.
    pub first: usize,
    /// The early part changes many times a second, and the late part rarely.
    pub late: bool,
    /// How alike this is to the part it replaces, from 0 to 1, which sets how it fades in.
    pub like: f32,
    spectra: [Vec<Complex32>; PAIRS],
}

/// Cuts impulse responses into spectra. Slow: not for the audio thread.
pub struct Partitioner {
    block: usize,
    fft: Arc<dyn RealToComplex<f32>>,
}

impl Partitioner {
    pub fn new(block: usize) -> Self {
        Self { block, fft: RealFftPlanner::new().plan_fft_forward(block * 2) }
    }

    pub fn cut(&self, irs: &[Vec<f32>; PAIRS]) -> Partitioned {
        self.cut_part(irs, 0, false)
    }

    /// Cuts responses that start `first` blocks in. They hold nothing before that.
    pub fn cut_part(&self, irs: &[Vec<f32>; PAIRS], first: usize, late: bool) -> Partitioned {
        let b = self.block;
        let longest = irs.iter().map(|v| v.len()).max().unwrap_or(0);
        let blocks = longest.div_ceil(b).max(1).saturating_sub(first);
        let bins = b + 1;
        let mut time = vec![0.0f32; b * 2];
        let spectra = std::array::from_fn(|p| {
            let mut out = vec![Complex32::new(0.0, 0.0); blocks * bins];
            for k in 0..blocks {
                let from = (k + first) * b;
                let to = (from + b).min(irs[p].len());
                time.fill(0.0);
                if from < to {
                    time[..to - from].copy_from_slice(&irs[p][from..to]);
                }
                self.fft.process(&mut time, &mut out[k * bins..(k + 1) * bins]).unwrap();
            }
            out
        });
        Partitioned { blocks, first, late, like: 1.0, spectra }
    }
}

/// How many blocks a new response takes to fade in. A short fade between two responses for
/// slightly different places is heard as a swish, over and over while the head moves.
const FADE_BLOCKS: usize = 4;

/// Two inputs, two outputs, through an early and a late part of a response. A new part fades in,
/// and only that part costs double while it does.
pub struct Convolver {
    block: usize,
    bins: usize,
    depth: usize,
    head: usize,
    fwd: Arc<dyn RealToComplex<f32>>,
    inv: Arc<dyn ComplexToReal<f32>>,
    /// Spectra of past input, for each speaker.
    past: [Vec<Complex32>; 2],
    held: [Vec<f32>; 2],
    time: Vec<f32>,
    sum: Vec<Complex32>,
    out_new: [Vec<f32>; 2],
    out_old: [Vec<f32>; 2],
    out_steady: [Vec<f32>; 2],
    next: Option<Arc<Partitioned>>,
    waiting: [Option<Arc<Partitioned>>; 2],
    faded: usize,
    parts: [Arc<Partitioned>; 2],
    incoming: Receiver<Partitioned>,
    /// Old responses go back to be freed away from the audio thread.
    spent: Sender<Arc<Partitioned>>,
}

impl Convolver {
    /// `depth` is the most blocks a response may have.
    pub fn new(block: usize, depth: usize, incoming: Receiver<Partitioned>, spent: Sender<Arc<Partitioned>>) -> Self {
        let mut planner = RealFftPlanner::new();
        let bins = block + 1;
        Self {
            block,
            bins,
            depth,
            head: 0,
            fwd: planner.plan_fft_forward(block * 2),
            inv: planner.plan_fft_inverse(block * 2),
            past: std::array::from_fn(|_| vec![Complex32::new(0.0, 0.0); depth * bins]),
            held: std::array::from_fn(|_| vec![0.0; block]),
            time: vec![0.0; block * 2],
            sum: vec![Complex32::new(0.0, 0.0); bins],
            out_new: std::array::from_fn(|_| vec![0.0; block]),
            out_old: std::array::from_fn(|_| vec![0.0; block]),
            out_steady: std::array::from_fn(|_| vec![0.0; block]),
            next: None,
            waiting: [None, None],
            faded: 0,
            parts: std::array::from_fn(|k| Arc::new(Partitioned { blocks: 0, first: 0, late: k == 1, like: 1.0, spectra: std::array::from_fn(|_| Vec::new()) })),
            incoming,
            spent,
        }
    }

    fn render(&mut self, ir: &Partitioned, ear: usize) {
        self.sum.fill(Complex32::new(0.0, 0.0));
        let (bins, depth) = (self.bins, self.depth);
        if ir.blocks == 0 {
            self.time.fill(0.0);
            return;
        }
        for speaker in 0..2 {
            let response = &ir.spectra[speaker * 2 + ear];
            let past = &self.past[speaker];
            for k in 0..ir.blocks.min(depth - ir.first.min(depth)) {
                let at = (self.head + depth - k - ir.first) % depth;
                let (h, x) = (&response[k * bins..(k + 1) * bins], &past[at * bins..(at + 1) * bins]);
                for ((s, a), b) in self.sum.iter_mut().zip(h).zip(x) {
                    s.re += a.re * b.re - a.im * b.im;
                    s.im += a.re * b.im + a.im * b.re;
                }
            }
        }
        self.sum[0].im = 0.0;
        self.sum[bins - 1].im = 0.0;
        self.inv.process(&mut self.sum, &mut self.time).unwrap();
    }

    /// `left` and `right` are one block of speaker signal. Adds to the two ear outputs.
    pub fn process(&mut self, left: &[f32], right: &[f32], out_left: &mut [f32], out_right: &mut [f32]) {
        let b = self.block;
        self.head = (self.head + 1) % self.depth;
        for (s, input) in [left, right].into_iter().enumerate() {
            self.time[..b].copy_from_slice(&self.held[s]);
            self.time[b..].copy_from_slice(input);
            self.held[s].copy_from_slice(input);
            let at = self.head * self.bins;
            self.fwd.process(&mut self.time, &mut self.past[s][at..at + self.bins]).unwrap();
        }
        let scale = 1.0 / (2 * b) as f32;
        // Only the newest of each part matters. Older ones go back unused.
        while let Ok(n) = self.incoming.try_recv() {
            let slot = n.late as usize;
            if let Some(old) = self.waiting[slot].replace(Arc::new(n)) {
                let _ = self.spent.send(old);
            }
        }
        if self.next.is_none() {
            self.next = self.waiting[0].take().or_else(|| self.waiting[1].take());
            self.faded = 0;
        }
        let next = self.next.clone();
        let changing = next.as_ref().map_or(2, |n| n.late as usize);
        for ear in 0..2 {
            self.out_steady[ear].fill(0.0);
            for k in 0..2 {
                let ir = self.parts[k].clone();
                self.render(&ir, ear);
                let target = if k == changing { &mut self.out_old[ear] } else { &mut self.out_steady[ear] };
                if k == changing {
                    target.fill(0.0);
                }
                for (o, t) in target.iter_mut().zip(&self.time[b..]) {
                    *o += t * scale;
                }
            }
            if let Some(n) = &next {
                self.render(n, ear);
                for (o, t) in self.out_new[ear].iter_mut().zip(&self.time[b..]) {
                    *o = t * scale;
                }
            }
        }
        let fade = 1.0 / (b * FADE_BLOCKS) as f32;
        let like = next.as_ref().map_or(1.0, |n| n.like.clamp(0.0, 1.0));
        let done = self.faded * b;
        for (ear, out) in [out_left, out_right].into_iter().enumerate() {
            for i in 0..b {
                out[i] += self.out_steady[ear][i];
                if next.is_some() {
                    let w = (done + i) as f32 * fade + fade * 0.5;
                    // Two responses add by how alike they are: the same sound adds in amplitude,
                    // and different sound in power. Allowing for that keeps the level steady
                    // through every fade, whether the head is still or moving.
                    let v = 1.0 - w;
                    let keep = 1.0 / (v * v + w * w + 2.0 * like * v * w).sqrt();
                    out[i] += (self.out_old[ear][i] * v + self.out_new[ear][i] * w) * keep;
                }
            }
        }
        if let Some(n) = next {
            self.faded += 1;
            if self.faded >= FADE_BLOCKS {
                let old = std::mem::replace(&mut self.parts[n.late as usize], n);
                let _ = self.spent.send(old);
                self.next = None;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc::channel;

    /// The same response, sent again and again as the worker does, must not change the level.
    #[test]
    fn a_repeated_response_does_not_pulse() {
        const B: usize = 64;
        let (tx, rx) = channel();
        let (spent, _keep) = channel();
        let mut c = Convolver::new(B, 16, rx, spent);
        let ir: Vec<f32> = (0..B).map(|i| if i == 3 { 1.0 } else { 0.0 }).collect();
        let empty = Vec::new();
        let cut = Partitioner::new(B);
        let (mut most, mut least) = (0.0f32, f32::MAX);
        for block in 0..200 {
            if block % FADE_BLOCKS == 0 {
                tx.send(cut.cut(&[ir.clone(), empty.clone(), empty.clone(), ir.clone()])).unwrap();
            }
            let input: Vec<f32> = (0..B).map(|i| ((block * B + i) as f32 * 0.3).sin()).collect();
            let (mut a, mut b) = (vec![0.0; B], vec![0.0; B]);
            c.process(&input, &[0.0; B], &mut a, &mut b);
            if block > 20 {
                let rms = (a.iter().map(|v| v * v).sum::<f32>() / B as f32).sqrt();
                most = most.max(rms);
                least = least.min(rms);
            }
        }
        let db = 20.0 * (most / least).log10();
        println!("level swing {db:.2} dB");
        assert!(db < 0.3, "the level swings by {db:.2} dB");
    }

    /// Two quite different responses, swapping all the time as they do while the head moves.
    #[test]
    fn different_responses_do_not_pulse_either() {
        const B: usize = 64;
        let (tx, rx) = channel();
        let (spent, _keep) = channel();
        let mut c = Convolver::new(B, 16, rx, spent);
        let tap = |at: usize| -> Vec<f32> { (0..B * 2).map(|i| if i == at { 1.0 } else { 0.0 }).collect() };
        let empty = Vec::new();
        let cut = Partitioner::new(B);
        let mut seed = 1u32;
        let mut energy = [0.0f64; FADE_BLOCKS];
        for block in 0..FADE_BLOCKS * 800 {
            if block % FADE_BLOCKS == 0 {
                let ir = tap(if block % (2 * FADE_BLOCKS) == 0 { 3 } else { 90 });
                let mut p = cut.cut(&[ir.clone(), empty.clone(), empty.clone(), ir]);
                p.like = 0.0;
                tx.send(p).unwrap();
            }
            let input: Vec<f32> = (0..B)
                .map(|_| {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    seed as f32 / u32::MAX as f32 - 0.5
                })
                .collect();
            let (mut a, mut b) = (vec![0.0; B], vec![0.0; B]);
            c.process(&input, &[0.0; B], &mut a, &mut b);
            if block > 40 {
                energy[block % FADE_BLOCKS] += a.iter().map(|v| (*v as f64).powi(2)).sum::<f64>();
            }
        }
        let (most, least) = energy.iter().fold((0.0f64, f64::MAX), |m, e| (m.0.max(*e), m.1.min(*e)));
        let db = 10.0 * (most / least).log10();
        println!("level swing {db:.2} dB");
        assert!(db < 0.4, "the level swings by {db:.2} dB");
    }

    #[test]
    fn matches_plain_convolution() {
        const B: usize = 32;
        let (tx, rx) = channel();
        let (spent, _keep) = channel();
        let mut c = Convolver::new(B, 16, rx, spent);
        let ir: Vec<f32> = (0..100).map(|i| ((i * 7 % 13) as f32 - 6.0) / 6.0 * 0.97f32.powi(i)).collect();
        let empty = Vec::new();
        tx.send(Partitioner::new(B).cut(&[ir.clone(), empty.clone(), empty.clone(), ir.clone()])).unwrap();
        // Let it take over, with no input yet.
        let (mut a, mut b) = (vec![0.0; B], vec![0.0; B]);
        for _ in 0..FADE_BLOCKS {
            c.process(&[0.0; B], &[0.0; B], &mut a, &mut b);
        }
        let input: Vec<f32> = (0..B * 8).map(|i| ((i * 31 % 17) as f32 - 8.0) / 8.0).collect();
        let (mut got_l, mut got_r) = (Vec::new(), Vec::new());
        for chunk in input.chunks(B) {
            let (mut a, mut b) = (vec![0.0; B], vec![0.0; B]);
            c.process(chunk, &[0.0; B], &mut a, &mut b);
            got_l.extend(a);
            got_r.extend(b);
        }
        for n in 0..input.len() {
            let want: f32 = (0..=n.min(ir.len() - 1)).map(|k| ir[k] * input[n - k]).sum();
            assert!((got_l[n] - want).abs() < 1e-3, "{n}: {} {want}", got_l[n]);
            assert!(got_r[n].abs() < 1e-3, "left speaker to right ear was empty: {}", got_r[n]);
        }
    }
}
