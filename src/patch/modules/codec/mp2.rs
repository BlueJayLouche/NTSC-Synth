//! (v0.8.140) MPEG-1 Layer II (MP2), ISO/IEC 11172-3: frames of 1152 samples split by the
//! polyphase filterbank into 32 subbands of 36 samples (three parts of 12), a scalefactor per
//! part (with the scalefactor selection information choosing how many to send), the
//! psychoacoustic model's signal-to-mask ratio per subband, the iterative bit allocation by
//! the smallest mask-to-noise ratio within the frame's bits (allocation tables B.2a–d by rate
//! and bitrate; subbands past the table's limit get nothing), uniform quantisation in the
//! table's classes (3, 5, 9 levels grouped in threes), and the decoder's dequantisation and
//! synthesis. Stereo is coded as two channels sharing the frame's bits.
//!
//! Frames run in parallel groups: a group's psychoacoustic model is warmed on the two frames
//! before it and its synthesis on the frame before's last 16 blocks — exactly the state the
//! frames before would have left (no bit reservoir in Layer II).

use super::mpegtab::{ALLOC_0, ALLOC_1, ALLOC_2, ALLOC_3, CLASSES};
use super::pqmf::{self, Synth};
use super::psy::Psy;
use super::Engine;
use rayon::prelude::*;

/// SNR (dB) of each quantisation class (Table C.5).
const SNR: [f32; 17] = [7.00, 11.00, 16.00, 20.84, 25.28, 31.59, 37.75, 43.84, 49.89, 55.93, 61.96, 67.98, 74.01, 80.03, 86.05, 92.01, 98.01];

/// Allocation table by rate (44.1, 48, 32 kHz), channels (stereo, mono) and bitrate index.
const TRANSLATE: [[[u8; 16]; 2]; 3] = [
    [[0, 2, 2, 2, 2, 2, 2, 0, 0, 0, 1, 1, 1, 1, 1, 0], [0, 2, 2, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0]],
    [[0, 2, 2, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0], [0, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]],
    [[0, 3, 3, 3, 3, 3, 3, 0, 0, 0, 1, 1, 1, 1, 1, 0], [0, 3, 3, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0]],
];
const BITRATES: [u32; 15] = [0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384];

/// Scalefactor-selection transmission patterns by the classes of the two differences between
/// the three parts' scalefactor indices (ISO Table C.4): which scalefactor each part uses
/// (1–3, 4 = the largest of the three) and the scfsi code.
const PATTERN: [[(u16, u8); 5]; 5] = [
    [(0x123, 0), (0x122, 3), (0x122, 3), (0x133, 3), (0x123, 0)],
    [(0x113, 1), (0x111, 2), (0x111, 2), (0x444, 2), (0x113, 1)],
    [(0x111, 2), (0x111, 2), (0x111, 2), (0x333, 2), (0x113, 1)],
    [(0x222, 2), (0x222, 2), (0x222, 2), (0x333, 2), (0x123, 0)],
    [(0x123, 0), (0x122, 3), (0x122, 3), (0x133, 3), (0x123, 0)],
];

/// Scalefactor i: 2^(1 − i/3).
fn scf(i: usize) -> f32 {
    // (the 63 values made once, each as 2^(1 − i / 3))
    static T: std::sync::OnceLock<[f32; 64]> = std::sync::OnceLock::new();
    T.get_or_init(|| std::array::from_fn(|i| 2f32.powf(1.0 - i as f32 / 3.0)))[i]
}

/// Smallest scalefactor index whose value covers `m` (the largest |sample| of a part).
fn scf_index(m: f32) -> usize {
    if m <= 0.0 {
        return 62;
    }
    // scf(i) ≥ m ⇔ i ≤ 3 (1 − log2 m)
    let i = (3.0 * (1.0 - m.log2())).floor() as i64;
    let mut i = i.clamp(0, 62) as usize;
    while i > 0 && scf(i) < m {
        i -= 1;
    }
    i
}

fn diff_class(d: i32) -> usize {
    match d {
        d if d <= -3 => 0,
        d if d < 0 => 1,
        0 => 2,
        d if d < 3 => 3,
        _ => 4,
    }
}

/// One frame's coding of one channel, the dequantised subband samples kept.
type Blocks = Vec<[f32; 32]>;

#[derive(Clone)]
pub struct Mp2 {
    fs: f64,
    ch: usize,
    fsi: usize,
    /// Input per channel from stream index `base`.
    hist: Vec<Vec<f32>>,
    base: u64,
    /// Stream index of the next frame's first sample.
    next: u64,
    psy: Vec<Psy>,
    syn: Vec<Synth>,
    /// Decoded samples still to drop (the filterbank's 481-sample delay).
    skip: usize,
    slot_acc: f64,
}

impl Mp2 {
    pub fn new(fs: f64, ch: usize) -> Self {
        let fsi = if fs == 48000.0 {
            1
        } else if fs == 32000.0 {
            2
        } else {
            0
        };
        Mp2 {
            fs,
            ch,
            fsi,
            hist: vec![vec![0.0; 4096]; ch],
            base: 0,
            next: 4096,
            psy: vec![Psy::new(1024, fs, 29.0, 6.0); ch],
            syn: vec![Synth::default(); ch],
            skip: 481,
            slot_acc: 0.0,
        }
    }

    /// The allocation table and its subband limit for a total bitrate.
    fn table(&self, kbps: u32) -> &'static [(u32, &'static [u8])] {
        let bi = BITRATES.iter().position(|&b| b == kbps).unwrap_or(8);
        match TRANSLATE[self.fsi][if self.ch == 2 { 0 } else { 1 }][bi] {
            0 => ALLOC_0,
            1 => ALLOC_1,
            2 => ALLOC_2,
            _ => ALLOC_3,
        }
    }

    /// Psychoacoustic model on frame `t0` (stream index): SMR (dB) per subband.
    fn smr(&self, psy: &mut Psy, h: &[f32], t0: u64, out: &mut [f32; 32]) {
        // the FFT's 1024 samples centred on the frame's subband samples (the filterbank
        // delays them by 256): [t0 − 192, t0 + 832)
        let a = (t0 - 192 - self.base) as usize;
        let (mut en, mut th) = (Vec::new(), Vec::new());
        psy.block(&h[a..a + 1024], &mut en, &mut th, false);
        let edges: Vec<f64> = (0..=32).map(|k| k as f64 * self.fs / 64.0).collect();
        let (mut be, mut bt) = (Vec::new(), Vec::new());
        psy.to_bands(&en, &th, &edges, &mut be, &mut bt);
        for k in 0..32 {
            out[k] = 10.0 * (be[k].max(1e-12) / bt[k].max(1e-12)).log10();
        }
    }

    /// Code one frame (all channels): subband samples in, dequantised samples out.
    fn frame(&self, sb: &[Blocks], smr: &[[f32; 32]], bits: u32, kbps: u32, out: &mut [Blocks]) {
        let tab = self.table(kbps);
        let lim = tab.len();
        let nch = sb.len();
        // scalefactors per part and the transmission pattern per subband
        let mut sfi = vec![[[0usize; 3]; 32]; nch];
        let mut scf_bits = vec![[0u32; 32]; nch];
        for c in 0..nch {
            for s in 0..lim {
                let mut idx = [0usize; 3];
                for (p, ix) in idx.iter_mut().enumerate() {
                    let m = (0..12).map(|i| sb[c][p * 12 + i][s].abs()).fold(0.0f32, f32::max);
                    *ix = scf_index(m);
                }
                let (pat, code) = PATTERN[diff_class(idx[0] as i32 - idx[1] as i32)][diff_class(idx[1] as i32 - idx[2] as i32)];
                let mx = *idx.iter().min().unwrap();
                let mut used = [0usize; 3];
                for (p, u) in used.iter_mut().enumerate() {
                    let d = (pat >> (8 - 4 * p)) & 0xF;
                    *u = if d == 4 { mx } else { idx[d as usize - 1] };
                }
                sfi[c][s] = used;
                let nscf = match code {
                    0 => 3,
                    2 => 1,
                    _ => 2,
                };
                scf_bits[c][s] = 2 + 6 * nscf;
            }
        }
        // bits: header, allocation fields
        let mut left = bits as i64 - 32 - (nch as i64) * tab.iter().map(|t| t.0 as i64).sum::<i64>();
        let mut alloc = vec![[0usize; 32]; nch];
        let cost = |cl: usize| -> i64 {
            let (_, b, g) = CLASSES[cl];
            if g {
                12 * b as i64
            } else {
                36 * b as i64
            }
        };
        let mut mnr = vec![[0.0f32; 32]; nch];
        for c in 0..nch {
            for s in 0..lim {
                mnr[c][s] = -smr[c][s];
            }
        }
        loop {
            let mut best: Option<(usize, usize, i64)> = None;
            let mut bm = f32::MAX;
            for c in 0..nch {
                for s in 0..lim {
                    let a = alloc[c][s];
                    let opts = tab[s].1;
                    if a >= opts.len() {
                        continue;
                    }
                    let inc = cost(opts[a] as usize) - if a > 0 { cost(opts[a - 1] as usize) } else { -(scf_bits[c][s] as i64) };
                    if inc <= left && mnr[c][s] < bm {
                        bm = mnr[c][s];
                        best = Some((c, s, inc));
                    }
                }
            }
            let Some((c, s, inc)) = best else { break };
            left -= inc;
            alloc[c][s] += 1;
            mnr[c][s] = SNR[tab[s].1[alloc[c][s] - 1] as usize] - smr[c][s];
        }
        // quantise and dequantise
        for c in 0..nch {
            for (b, blk) in out[c].iter_mut().enumerate() {
                for s in 0..32 {
                    let a = if s < lim { alloc[c][s] } else { 0 };
                    blk[s] = if a == 0 {
                        0.0
                    } else {
                        let steps = CLASSES[tab[s].1[a - 1] as usize].0 as f32;
                        let f = scf(sfi[c][s][b / 12]);
                        let x = (sb[c][b][s] / f).clamp(-1.0, 1.0);
                        let q = (steps * (x + 1.0) * 0.5).floor().clamp(0.0, steps - 1.0);
                        (2.0 * q + 1.0 - steps) / steps * f
                    };
                }
            }
        }
    }
}

/// Parallel groups of `n` frames: contiguous ranges.
pub fn groups(n: usize, min_len: usize) -> Vec<std::ops::Range<usize>> {
    let g = (rayon::current_num_threads() * 2).min(n.div_ceil(min_len.max(1))).max(1);
    (0..g).map(|i| i * n / g..(i + 1) * n / g).filter(|r| !r.is_empty()).collect()
}

impl Engine for Mp2 {
    fn run(&mut self, x: &[Vec<f32>], kbps: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]) {
        let mut pm = crate::prof::start();
        let call0 = self.base + self.hist[0].len() as u64;
        for (h, c) in self.hist.iter_mut().zip(x) {
            h.extend_from_slice(c);
        }
        let end = self.base + self.hist[0].len() as u64;
        let mut starts = Vec::new();
        while self.next + 1152 <= end {
            starts.push(self.next);
            self.next += 1152;
        }
        let nf = starts.len();
        if nf > 0 {
            // frame bits (padding slots for 44.1 kHz) and bitrates, in order
            let stereo = self.ch == 2;
            let fr: Vec<(u32, u32)> = starts
                .iter()
                .map(|&t0| {
                    let k = super::snap_kbps(1, stereo, kbps(t0.saturating_sub(call0) as usize));
                    let slots = 144.0 * k as f64 * 1000.0 / self.fs;
                    let mut b = slots.floor();
                    self.slot_acc += slots - b;
                    if self.slot_acc >= 1.0 {
                        self.slot_acc -= 1.0;
                        b += 1.0;
                    }
                    ((b * 8.0) as u32, k)
                })
                .collect();
            let gs = groups(nf, 8);
            let me = &*self;
            // pass 1: analysis, model, allocation, quantisation
            let coded: Vec<(Vec<Vec<Blocks>>, Vec<Psy>)> = gs
                .par_iter()
                .enumerate()
                .map(|(gi, r)| {
                    let mut psy = me.psy.clone();
                    if gi > 0 {
                        // warm the model on the two frames before
                        for (c, p) in psy.iter_mut().enumerate() {
                            let mut tmp = [0.0f32; 32];
                            for w in [2u64, 1] {
                                me.smr(p, &me.hist[c], starts[r.start] - w * 1152, &mut tmp);
                            }
                        }
                    }
                    let mut res = Vec::with_capacity(r.len());
                    for f in r.clone() {
                        let t0 = starts[f];
                        let mut sbs: Vec<Blocks> = vec![vec![[0.0; 32]; 36]; me.ch];
                        let mut smr = vec![[0.0f32; 32]; me.ch];
                        for c in 0..me.ch {
                            let h = &me.hist[c];
                            for b in 0..36 {
                                let t = (t0 - me.base) as usize + 32 * b;
                                let mut o = [0.0f32; 32];
                                pqmf::analyze(h, t, &mut o);
                                for v in o.iter_mut() {
                                    *v /= 32768.0;
                                }
                                sbs[c][b] = o;
                            }
                            me.smr(&mut psy[c], h, t0, &mut smr[c]);
                        }
                        let mut q: Vec<Blocks> = vec![vec![[0.0; 32]; 36]; me.ch];
                        me.frame(&sbs, &smr, fr[f].0, fr[f].1, &mut q);
                        res.push(q);
                    }
                    (res, psy)
                })
                .collect();
            // pass 2: synthesis (a group's filterbank warmed on the frame before's last 16 blocks)
            let frames: Vec<&Vec<Blocks>> = coded.iter().flat_map(|g| g.0.iter()).collect();
            pm.lap(67, "codec analysis");
            let decoded: Vec<(Vec<Vec<f32>>, Vec<Synth>)> = gs
                .par_iter()
                .enumerate()
                .map(|(gi, r)| {
                    let mut syn = me.syn.clone();
                    let mut tmp = [0.0f32; 32];
                    if gi > 0 {
                        for (c, s) in syn.iter_mut().enumerate() {
                            *s = Synth::default();
                            for b in 20..36 {
                                let mut x = frames[r.start - 1][c][b];
                                for v in x.iter_mut() {
                                    *v *= 32768.0;
                                }
                                s.run(&x, &mut tmp);
                            }
                        }
                    }
                    let mut o = vec![Vec::with_capacity(r.len() * 1152); me.ch];
                    for f in r.clone() {
                        for c in 0..me.ch {
                            for b in 0..36 {
                                let mut s = frames[f][c][b];
                                for v in s.iter_mut() {
                                    *v *= 32768.0;
                                }
                                s_run(&mut syn[c], &s, &mut tmp);
                                o[c].extend_from_slice(&tmp);
                            }
                        }
                    }
                    (o, syn)
                })
                .collect();
            pm.lap(70, "codec decode");
            if let Some(last) = coded.last() {
                self.psy = last.1.clone();
            }
            if let Some(last) = decoded.last() {
                self.syn = last.1.clone();
            }
            for g in &decoded {
                for (c, o) in out.iter_mut().enumerate() {
                    let v = &g.0[c];
                    let s = self.skip.min(v.len());
                    o.extend_from_slice(&v[s..]);
                }
                let s = self.skip.min(g.0[0].len());
                self.skip -= s;
            }
        }
        // keep the input the next frames need: 2 frames and the FFT's reach before `next`
        let keep_from = self.next.saturating_sub(2 * 1152 + 1024).max(self.base);
        let d = (keep_from - self.base) as usize;
        for h in self.hist.iter_mut() {
            h.drain(..d);
        }
        self.base = keep_from;
    }
    fn lag(&self) -> usize {
        1152 + 481
    }
}

#[inline(always)]
fn s_run(s: &mut Synth, x: &[f32; 32], o: &mut [f32; 32]) {
    s.run(x, o);
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A test signal's SNR (dB) through the codec at `kbps`.
    pub fn snr_through(e: &mut dyn Engine, x: &[f32], kbps: f32, skip: usize) -> f64 {
        let mut out = vec![Vec::new()];
        let k = move |_: usize| kbps;
        for c in x.chunks(20000) {
            e.run(&[c.to_vec()], &k, &mut out);
        }
        let n = out[0].len().min(x.len());
        let (mut s, mut d) = (0.0f64, 0.0f64);
        for i in skip..n {
            s += (x[i] as f64).powi(2);
            d += ((x[i] - out[0][i]) as f64).powi(2);
        }
        10.0 * (s / d.max(1e-9)).log10()
    }

    pub fn music(n: usize) -> Vec<f32> {
        // tones with an envelope and a little noise
        let mut r = 1u32;
        (0..n)
            .map(|i| {
                r = r.wrapping_mul(1664525).wrapping_add(1013904223);
                let t = i as f32 / 44100.0;
                let env = 0.5 + 0.5 * (6.0 * t).sin();
                (8000.0 * env * ((2.0 * std::f32::consts::PI * 440.0 * t).sin() + 0.5 * (2.0 * std::f32::consts::PI * 1320.0 * t).sin()) + 300.0 * ((r >> 9) as f32 / 8_388_608.0 - 1.0)).round()
            })
            .collect()
    }

    /// Run `e` on `x` in calls of `chunk` samples; the decoded samples.
    fn run_chunks(mut e: Box<dyn Engine>, x: &[f32], chunk: usize, kbps: f32) -> Vec<f32> {
        let mut out = vec![Vec::new()];
        let k = move |_: usize| kbps;
        for c in x.chunks(chunk) {
            e.run(&[c.to_vec()], &k, &mut out);
        }
        out.swap_remove(0)
    }

    #[test]
    fn parallel_groups_decode_as_the_sequential_coder() {
        // different call sizes split the frames into different groups: the same samples
        // (three seconds: MP3 and AAC cross three reservoir chunks; run in debug, every frame
        // is also checked to keep to the reservoir model's floor)
        let x = music(3 * 44100);
        // ((v0.8.142) MPEG-2 / 2.5 Layer III too, one granule a frame; calls of 31 frames start
        // a group at a call's second frame)
        for (name, kb) in [("mp2", 96.0), ("mp3", 96.0), ("aac", 96.0), ("mp3 22.05 kHz", 32.0), ("mp3 8 kHz", 8.0)] {
            let mk = || -> Box<dyn Engine> {
                match name {
                    "mp2" => Box::new(Mp2::new(44100.0, 1)),
                    "mp3" => Box::new(super::super::mp3::Mp3::new(44100.0, 1, true)),
                    "mp3 22.05 kHz" => Box::new(super::super::mp3::Mp3::new(22050.0, 1, true)),
                    "mp3 8 kHz" => Box::new(super::super::mp3::Mp3::new(8000.0, 1, true)),
                    _ => Box::new(super::super::aac::Aac::new(44100.0, 1, true)),
                }
            };
            let a = run_chunks(mk(), &x, 131072, kb);
            for cut in [7777, 576 * 31] {
                let b = run_chunks(mk(), &x, cut, kb);
                let n = a.len().min(b.len());
                assert!(n > 100000, "{name}: {n}");
                let diff = (0..n).filter(|&i| a[i].to_bits() != b[i].to_bits()).count();
                assert_eq!(diff, 0, "{name}, calls of {cut}: {diff} of {n} samples differ");
            }
        }
    }

    /// (manual) `CODEC_IN=file.raw` (16-bit mono, 44.1 kHz): each codec's decoding of it to
    /// `file.raw.<codec>.raw`, aligned.
    #[test]
    #[ignore]
    fn codec_file() {
        let Ok(p) = std::env::var("CODEC_IN") else { return };
        let b = std::fs::read(&p).unwrap();
        let x: Vec<f32> = b.chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]]) as f32).collect();
        let kbps: f32 = std::env::var("CODEC_KBPS").ok().and_then(|v| v.parse().ok()).unwrap_or(128.0);
        let engines: Vec<(&str, Box<dyn Engine>)> = vec![
            ("mp3", Box::new(super::super::mp3::Mp3::new(44100.0, 1, true))),
            ("mp2", Box::new(Mp2::new(44100.0, 1))),
            ("aac", Box::new(super::super::aac::Aac::new(44100.0, 1, true))),
        ];
        for (name, mut e) in engines {
            let mut out = vec![Vec::new()];
            let k = move |_: usize| kbps;
            let t = std::time::Instant::now();
            for c in x.chunks(477750) {
                e.run(&[c.to_vec()], &k, &mut out);
            }
            eprintln!("{name}: {:.1} ms for {} samples", t.elapsed().as_secs_f64() * 1e3, x.len());
            let o: Vec<u8> = out[0].iter().flat_map(|v| (v.round().clamp(-32768.0, 32767.0) as i16).to_le_bytes()).collect();
            std::fs::write(format!("{p}.{name}.raw"), o).unwrap();
        }
    }

    #[test]
    fn codec_snr_debug() {
        let sine: Vec<f32> = (0..44100).map(|i| (10000.0 * (2.0 * std::f64::consts::PI * 1000.0 * i as f64 / 44100.0).sin()).round() as f32).collect();
        let mut r = 7u32;
        let noise: Vec<f32> = (0..44100).map(|_| { r = r.wrapping_mul(1664525).wrapping_add(1013904223); ((r >> 9) as f32 / 8_388_608.0 - 1.0) * 8000.0 }).collect();
        for k in [64.0f32, 128.0, 192.0] {
            let a = snr_through(&mut Mp2::new(44100.0, 1), &sine, k, 4000);
            let b = snr_through(&mut Mp2::new(44100.0, 1), &noise, k, 4000);
            let c = snr_through(&mut super::super::mp3::Mp3::new(44100.0, 1, true), &sine, k, 4000);
            let d = snr_through(&mut super::super::mp3::Mp3::new(44100.0, 1, true), &noise, k, 4000);
            eprintln!("{k} kbps: mp2 sine {a:.1} noise {b:.1} | mp3 sine {c:.1} noise {d:.1}");
        }
    }

    #[test]
    fn layer2_codes_better_with_more_bits() {
        let x = music(44100);
        let lo = snr_through(&mut Mp2::new(44100.0, 1), &x, 64.0, 4000);
        let hi = snr_through(&mut Mp2::new(44100.0, 1), &x, 192.0, 4000);
        assert!(hi > lo + 3.0 && hi > 18.0 && lo > 5.0, "64 kbps {lo:.1} dB, 192 kbps {hi:.1} dB");
    }
}
