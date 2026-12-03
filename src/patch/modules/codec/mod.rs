//! (v0.8.140) Audio codec: a composite signal (any signal) taken as an audio waveform and run
//! through a lossy audio coder and its decoder, and out again — owner: "make an analog module
//! that takes in a composite input then applies lossy audio encodings such as MP3 and others
//! and outputs back the results, still composite. You might have to write your own encoders if
//! ffmpeg can't do this live." The coders are written here (ffmpeg's are not in the program,
//! and a video signal is 14–18 million samples a second: they run in parallel, in groups of
//! codec frames — see each coder for how the groups join exactly).
//!
//! The wire's samples are taken as audio samples at the chosen rate (databending: what an
//! audio program does to raw picture data), at the Level (1 V × level = full scale), stored as
//! 16-bit PCM, coded and decoded. Optionally the programme audio (the sound, 48 kHz stereo)
//! goes through the same codec. Timing: the decoded signal 1 frame late, frame-aligned (as a
//! frame synchroniser would put it back on the house raster), or late by the codec's own
//! delay.
//!
//! (v0.8.142, owner: "audio codec module does not do as advertised, does not even do anything
//! on audio. despite the knob of bitrate it only seems to have two different effect. fis this
//! thing up") Time base "Real time": the wire heard as sound (an Audio source's wires) and
//! coded as such (`RtPath`). Frame-aligned timing: whole frames, as many as a path needs (the
//! sound through MP3 / AAC / MP2 two: a frame of 48 kHz sound is shorter than their delay).
//! MP3 below 64 kbps at the rate LAME codes it (MPEG-2 / 2.5 Layer III, `mp3::lame_out_rate`).
//!
//! Codecs: MP3 (MPEG-1 Layer III), MP2 (MPEG-1 Layer II), AAC-LC, NICAM-728 (near-instantaneous
//! companding), IMA ADPCM (4-bit, WAV blocks), G.711 μ-law and A-law.

pub mod aac;
pub mod aactab;
pub mod mdct;
pub mod mpegtab;
pub mod mp2;
pub mod mp3;
pub mod mp3tab;
pub mod pqmf;
pub mod psy;

use super::desc;
use crate::patch::{port, Category, Desc, Io, Module, PV};
use crate::stage::{Param, ParamSet, AUDIO_RATE};
use crate::standard::Standard;
use rayon::prelude::*;
use std::sync::OnceLock;

pub const CODECS: [&str; 7] = ["MP3 (MPEG-1 Layer III)", "MP2 (MPEG-1 Layer II)", "AAC-LC", "NICAM-728", "IMA ADPCM (4-bit)", "G.711 μ-law", "G.711 A-law"];
pub const RATES: [&str; 3] = ["44.1 kHz", "48 kHz", "32 kHz"];
const RATE_HZ: [f64; 3] = [44100.0, 48000.0, 32000.0];
pub const TIMINGS: [&str; 2] = ["Frame-aligned (whole frames late)", "Codec delay"];

/// A running codec on one stream (one or two channels).
pub trait Engine: Send {
    /// This call's input samples per channel (16-bit units, integers), `kbps(i)` the bitrate
    /// knob at input sample i: append the decoded samples per channel to `out`, aligned with
    /// the input (the codec's own delay taken out: decoded sample k is input sample k's).
    fn run(&mut self, x: &[Vec<f32>], kbps: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]);
    /// Most samples the decoded stream can lag the input after a call.
    fn lag(&self) -> usize;
}

/// (v0.8.158) The gain (1 V in 16-bit units) a call's samples are coded with: one for all of
/// them (the level not modulated), or one per sample.
#[derive(Clone, Copy)]
enum Gain<'a> {
    All(f32),
    Each(&'a [f32]),
}

/// A stream through an engine with its alignment: the decoded samples not yet given out.
struct Stream {
    eng: Box<dyn Engine>,
    /// Decoded samples per channel from position `off` (stream index `zpos`), and the gain
    /// (1 V in 16-bit units) each was coded with; what is before `off` is given out (dropped
    /// from time to time).
    z: Vec<Vec<f32>>,
    /// (v0.8.158) The gains as runs (length, gain) over the same positions as `z` — a run a
    /// call when the level is constant, instead of a frame-long copy of one value each call —
    /// and their total length (the length of the per-sample list they stand for).
    gq: Vec<(usize, f32)>,
    gq_len: usize,
    off: usize,
    zpos: u64,
    /// Samples fed so far.
    fed: u64,
}

impl Stream {
    fn new(eng: Box<dyn Engine>, ch: usize) -> Self {
        Stream { eng, z: vec![Vec::new(); ch], gq: Vec::new(), gq_len: 0, off: 0, zpos: 0, fed: 0 }
    }
    /// (v0.8.158) `len` more samples coded with gain `g` (a run joined to the last one when
    /// its gain has the same bits).
    fn push_gain(&mut self, len: usize, g: f32) {
        if len == 0 {
            return;
        }
        match self.gq.last_mut() {
            Some(l) if l.1.to_bits() == g.to_bits() => l.0 += len,
            _ => self.gq.push((len, g)),
        }
        self.gq_len += len;
    }
    /// (v0.8.158) The first `k` positions' gains dropped (with the samples).
    fn drop_gain(&mut self, mut k: usize) {
        self.gq_len -= k;
        let mut r = 0;
        while r < self.gq.len() && self.gq[r].0 <= k {
            k -= self.gq[r].0;
            r += 1;
        }
        self.gq.drain(..r);
        if k > 0 {
            self.gq[0].0 -= k;
        }
    }
    /// Feed `x` (per channel), give out `n` decoded samples per channel `delay` samples late:
    /// output sample i is the decoded input sample i − delay of this call (`delay` = n: the
    /// call before's samples; `delay` = lag: the codec's own delay).
    /// `x` in 16-bit units, coded with `gain` (1 V); the output back in volts with the gain
    /// its samples were coded with, written to `out` (n samples per channel: (v0.8.158) the
    /// caller's buffers, not vectors of this call copied over after).
    fn run(&mut self, x: &[Vec<f32>], gain: Gain, kbps: &(dyn Fn(usize) -> f32 + Sync), delay: u64, out: &mut [&mut [f32]]) {
        let n = x[0].len();
        // ((v0.8.158) the engine appends its decoded samples to what it is given: straight to
        // the store, where before they went to an emptied scratch and were copied over)
        self.eng.run(x, kbps, &mut self.z);
        match gain {
            Gain::All(g) => self.push_gain(n, g),
            Gain::Each(gs) => {
                for &g in &gs[..n] {
                    self.push_gain(1, g);
                }
            }
        }
        // give out [start, start + n): this call's first sample's index less the delay
        let start = self.fed as i64 - delay as i64;
        self.fed += n as u64;
        // the samples held (decoded, with their gain) from zpos
        let avail = self.z[0].len().min(self.gq_len) - self.off;
        // the outputs that have one: i from i0 to i1 (k = start + i − zpos within 0 … avail)
        let rel = start - self.zpos as i64;
        let i0 = (-rel).clamp(0, n as i64) as usize;
        let i1 = (avail as i64 - rel).clamp(i0 as i64, n as i64) as usize;
        for (q, o) in self.z.iter().zip(out.iter_mut()) {
            // (0 where no sample is held, as the zeroed vector gave before)
            let o = &mut o[..n];
            o[..i0].fill(0.0);
            o[i1..].fill(0.0);
            if i1 > i0 {
                let k0 = (self.off as i64 + rel + i0 as i64) as usize;
                // (v0.8.158) each held sample divided by its gain, run by run: the run holding
                // position k0 first
                let (mut r, mut rs) = (0, 0usize);
                while rs + self.gq[r].0 <= k0 {
                    rs += self.gq[r].0;
                    r += 1;
                }
                let mut i = i0;
                while i < i1 {
                    let (len, g) = self.gq[r];
                    let k = k0 + (i - i0);
                    let take = (rs + len - k).min(i1 - i);
                    for (y, &v) in o[i..i + take].iter_mut().zip(&q[k..k + take]) {
                        *y = v / g;
                    }
                    i += take;
                    rs += len;
                    r += 1;
                }
            }
        }
        // drop what is given out (what comes before the next call's start)
        let keep_from = (start + n as i64).max(self.zpos as i64) as u64;
        let drop = ((keep_from - self.zpos) as usize).min(avail);
        self.off += drop;
        self.zpos += drop as u64;
        if self.off > (1 << 16) && self.off * 2 > self.gq_len {
            for q in self.z.iter_mut() {
                q.drain(..self.off);
            }
            self.drop_gain(self.off);
            self.off = 0;
        }
    }
}

/// Bitrates (kbps) of each codec, for the knob to snap to: (mono, stereo) lists. MP3: LAME's
/// (v0.8.142: from 8 kbps — LAME codes those at a lower rate, MPEG-2 / 2.5 — the coder snaps
/// again to its version's list); MP2: Layer II's for one channel and for two; AAC: any bitrate
/// (FFmpeg's encoder takes any), in steps of about a sixth of an octave from 8 kbps (v0.8.140:
/// from 16).
pub(crate) fn bitrates(codec: usize) -> (&'static [u32], &'static [u32]) {
    const MP3: [u32; 17] = [8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320];
    match codec {
        0 => (&MP3, &MP3),
        1 => (&[32, 48, 56, 64, 80, 96, 112, 128, 160, 192], &[64, 96, 112, 128, 160, 192, 224, 256, 320, 384]),
        _ => (
            &[8, 9, 10, 11, 12, 14, 16, 18, 20, 22, 24, 28, 32, 36, 40, 44, 48, 56, 64, 72, 80, 88, 96, 112, 128, 144, 160, 176, 192, 224, 256],
            &[16, 18, 20, 22, 24, 28, 32, 36, 40, 44, 48, 56, 64, 72, 80, 88, 96, 112, 128, 144, 160, 176, 192, 224, 256, 288, 320],
        ),
    }
}

/// The bitrates the Bitrate knob stops at (v0.8.143): the codec's for one channel — the wire's
/// (MP3: LAME's table; MP2: Layer II's 32–192; AAC: its steps from 8). None: a codec whose rate
/// its format fixes (NICAM, IMA ADPCM, G.711).
pub fn kbps_steps(codec: usize) -> Option<&'static [u32]> {
    match codec {
        0..=2 => Some(bitrates(codec).0),
        _ => None,
    }
}

/// The knob's caption for a codec whose rate its format fixes (None: the knob's bitrate).
pub fn fixed_rate_text(codec: usize) -> Option<&'static str> {
    match codec {
        3 => Some("728 kbit/s"),
        4 => Some("4 bit"),
        5 | 6 => Some("8 bit"),
        _ => None,
    }
}

/// The codec's bitrate nearest the knob (log distance).
pub fn snap_kbps(codec: usize, stereo: bool, k: f32) -> u32 {
    let (m, s) = bitrates(codec);
    let l = if stereo { s } else { m };
    *l.iter().min_by(|a, b| ((**a as f32).ln() - k.max(1.0).ln()).abs().total_cmp(&((**b as f32).ln() - k.max(1.0).ln()).abs())).unwrap()
}

// ---------------------------------------------------------------------------
// Sample-wise codecs: G.711, IMA ADPCM, NICAM
// ---------------------------------------------------------------------------

/// G.711 segment ends (μ-law on 14-bit magnitudes + bias, A-law on 13-bit).
const SEG_UEND: [i32; 8] = [0x3F, 0x7F, 0xFF, 0x1FF, 0x3FF, 0x7FF, 0xFFF, 0x1FFF];
const SEG_AEND: [i32; 8] = [0x1F, 0x3F, 0x7F, 0xFF, 0x1FF, 0x3FF, 0x7FF, 0xFFF];

/// μ-law: 16-bit sample → 8-bit code (ITU-T G.711, the classic Sun reference).
pub fn ulaw_enc(pcm: i32) -> u8 {
    const BIAS: i32 = 0x84;
    let mut v = pcm >> 2;
    let mask: i32 = if v < 0 {
        v = -v;
        0x7F
    } else {
        0xFF
    };
    v = v.min(8159) + (BIAS >> 2);
    let seg = SEG_UEND.iter().position(|&e| v <= e).unwrap_or(8) as i32;
    if seg >= 8 {
        (0x7F ^ mask) as u8
    } else {
        (((seg << 4) | ((v >> (seg + 1)) & 0xF)) ^ mask) as u8
    }
}

pub fn ulaw_dec(u: u8) -> i32 {
    const BIAS: i32 = 0x84;
    let u = !u as i32 & 0xFF;
    let t = (((u & 0x0F) << 3) + BIAS) << ((u & 0x70) >> 4);
    if u & 0x80 != 0 {
        BIAS - t
    } else {
        t - BIAS
    }
}

/// A-law: 16-bit sample → 8-bit code.
pub fn alaw_enc(pcm: i32) -> u8 {
    let mut v = pcm >> 3;
    let mask: i32 = if v >= 0 {
        0xD5
    } else {
        v = -v - 1;
        0x55
    };
    let seg = SEG_AEND.iter().position(|&e| v <= e).unwrap_or(8) as i32;
    if seg >= 8 {
        (0x7F ^ mask) as u8
    } else {
        let mut a = seg << 4;
        a |= if seg < 2 { (v >> 1) & 0xF } else { (v >> seg) & 0xF };
        (a ^ mask) as u8
    }
}

pub fn alaw_dec(a: u8) -> i32 {
    let a = (a ^ 0x55) as i32;
    let mut t = (a & 0x0F) << 4;
    let seg = (a & 0x70) >> 4;
    match seg {
        0 => t += 8,
        1 => t += 0x108,
        _ => {
            t += 0x108;
            t <<= seg - 1;
        }
    }
    if a & 0x80 != 0 {
        t
    } else {
        -t
    }
}

struct G711 {
    alaw: bool,
}

/// Each 16-bit sample through the law's coder and decoder, by sample + 32768 (made once).
fn g711_table(alaw: bool) -> &'static [f32] {
    static T: OnceLock<[Vec<f32>; 2]> = OnceLock::new();
    &T.get_or_init(|| {
        let mk = |a: bool| (-32768i32..32768).map(|p| (if a { alaw_dec(alaw_enc(p)) } else { ulaw_dec(ulaw_enc(p)) }) as f32).collect();
        [mk(false), mk(true)]
    })[usize::from(alaw)]
}

impl Engine for G711 {
    fn run(&mut self, x: &[Vec<f32>], _k: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]) {
        let t = g711_table(self.alaw);
        for (c, o) in x.iter().zip(out.iter_mut()) {
            // (the samples are whole, within 16 bits)
            o.extend(c.iter().map(|&v| t[((v as i32).clamp(-32768, 32767) + 32768) as usize]));
        }
    }
    fn lag(&self) -> usize {
        0
    }
}

/// IMA ADPCM step sizes.
const IMA_STEP: [i32; 89] = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282,
    1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
];
const IMA_INDEX: [i32; 8] = [-1, -1, -1, -1, 2, 4, 6, 8];
/// Samples per block of a WAV IMA ADPCM stream with 1024-byte blocks per channel: the header's
/// sample and 2040 coded ones.
const IMA_BLOCK: usize = 2041;

/// One channel of IMA ADPCM: the predictor (also the decoder's output) and step index.
#[derive(Clone, Copy, Default)]
struct ImaCh {
    pred: i32,
    idx: i32,
    /// Position in the block.
    k: usize,
}

impl ImaCh {
    #[inline]
    fn step(&mut self, s: i32) -> i32 {
        if self.k == 0 {
            // block header: the sample itself (16 bits) and the step index carry on
            self.pred = s.clamp(-32768, 32767);
            self.k = 1;
            return self.pred;
        }
        self.k = if self.k + 1 == IMA_BLOCK { 0 } else { self.k + 1 };
        let mut step = IMA_STEP[self.idx as usize];
        let mut diff = s - self.pred;
        let mut code = 0;
        if diff < 0 {
            code = 8;
            diff = -diff;
        }
        let mut vp = step >> 3;
        if diff >= step {
            code |= 4;
            diff -= step;
            vp += step;
        }
        step >>= 1;
        if diff >= step {
            code |= 2;
            diff -= step;
            vp += step;
        }
        step >>= 1;
        if diff >= step {
            code |= 1;
            vp += step;
        }
        self.pred = if code & 8 != 0 { self.pred - vp } else { self.pred + vp }.clamp(-32768, 32767);
        self.idx = (self.idx + IMA_INDEX[(code & 7) as usize]).clamp(0, 88);
        self.pred
    }
}

struct Ima {
    ch: Vec<ImaCh>,
}

impl Engine for Ima {
    fn run(&mut self, x: &[Vec<f32>], _k: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]) {
        for ((c, o), st) in x.iter().zip(out.iter_mut()).zip(self.ch.iter_mut()) {
            o.extend(c.iter().map(|&v| st.step(v as i32) as f32));
        }
    }
    fn lag(&self) -> usize {
        0
    }
}

/// NICAM-728: the CCITT J.17 pre-emphasis, 14-bit samples in blocks of 32 (1 ms at 32 kHz),
/// each block sent as 10-bit samples with a 3-bit scale (the coding range: 0–4 leading bits
/// dropped, as many as the block's peak allows), the de-emphasis after.
struct Nicam {
    /// Input not yet in a whole block, per channel.
    pend: Vec<Vec<f32>>,
    /// Pre- and de-emphasis filter states per channel (x₁, y₁).
    pre: Vec<(f32, f32)>,
    de: Vec<(f32, f32)>,
}

/// J.17: a first-order shelf, zero at 477 Hz, pole at 4134 Hz (insertion loss
/// 10 log((75 + (ω/3000)²) / (1 + (ω/3000)²)) dB: 18.75 dB at low frequencies, 0 at high);
/// bilinear at 32 kHz with both corners prewarped: (b0, b1, a1) of y = b0 x + b1 x₁ − a1 y₁.
/// `de`: the inverse (de-emphasis).
fn j17(de: bool) -> (f32, f32, f32) {
    let k = 2.0 * 32000.0;
    let w = |f: f64| k * (std::f64::consts::PI * f / 32000.0).tan();
    let (mut a, mut b) = (w(3000.0 / (2.0 * std::f64::consts::PI)), w(3000.0 * 75f64.sqrt() / (2.0 * std::f64::consts::PI)));
    if de {
        std::mem::swap(&mut a, &mut b);
    }
    (((k + a) / (k + b)) as f32, ((a - k) / (k + b)) as f32, ((b - k) / (k + b)) as f32)
}

#[inline]
fn biquad1(c: (f32, f32, f32), st: &mut (f32, f32), x: f32) -> f32 {
    let y = c.0 * x + c.1 * st.0 - c.2 * st.1;
    *st = (x, y);
    y
}

/// A block of 14-bit samples through NICAM's companding.
pub fn nicam_block(b: &mut [i32]) {
    let peak = b.iter().map(|&v| if v < 0 { -v - 1 } else { v }).max().unwrap_or(0);
    // the most leading bits the block can lose: |v| < 512·2^(4 − s)
    let s = (0..=4).rev().find(|&s| peak < (512 << (4 - s))).unwrap_or(0);
    let sh = 4 - s;
    for v in b.iter_mut() {
        // 10 bits kept: rounded to the range's step, within its 10-bit codes
        let q = ((*v as f32) / (1 << sh) as f32).round() as i32;
        *v = q.clamp(-512, 511) << sh;
    }
}

impl Engine for Nicam {
    fn run(&mut self, x: &[Vec<f32>], _k: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]) {
        let (pc, dc) = (j17(false), j17(true));
        for (((c, o), p), (pr, de)) in x.iter().zip(out.iter_mut()).zip(self.pend.iter_mut()).zip(self.pre.iter_mut().zip(self.de.iter_mut())) {
            // pre-emphasised, as 14-bit samples (the filter's state held locally: the
            // recursion's chain stays in registers)
            let mut st = *pr;
            p.extend(c.iter().map(|&v| biquad1(pc, &mut st, v / 4.0)));
            *pr = st;
            let whole = p.len() / 32 * 32;
            // the blocks each on its own (in parallel, many blocks a task), then the
            // de-emphasis in order
            let mut q = vec![0i32; whole];
            q.par_chunks_mut(32 * 512).zip(p[..whole].par_chunks(32 * 512)).for_each(|(qs, ps)| {
                for (blk, ch) in qs.chunks_exact_mut(32).zip(ps.chunks_exact(32)) {
                    for (b, &v) in blk.iter_mut().zip(ch) {
                        *b = (v.round() as i32).clamp(-8192, 8191);
                    }
                    nicam_block(blk);
                }
            });
            let mut sd = *de;
            o.extend(q.iter().map(|&v| 4.0 * biquad1(dc, &mut sd, v as f32)));
            *de = sd;
            p.drain(..whole);
        }
    }
    fn lag(&self) -> usize {
        31
    }
}

// ---------------------------------------------------------------------------
// Rate changes: a codec at another rate than its stream's, the wire in real time
// ---------------------------------------------------------------------------

/// Dot product, eight running sums (it vectorises).
#[inline]
fn dot(a: &[f32], b: &[f32]) -> f32 {
    let mut acc = [0.0f32; 8];
    let (ca, cb) = (a.chunks_exact(8), b.chunks_exact(8));
    let (ra, rb) = (ca.remainder(), cb.remainder());
    for (x, y) in ca.zip(cb) {
        for i in 0..8 {
            acc[i] += x[i] * y[i];
        }
    }
    let mut s: f32 = acc.iter().sum();
    for (x, y) in ra.iter().zip(rb) {
        s += x * y;
    }
    s
}

/// A polyphase windowed-sinc resampler by a rational ratio up / down: a Blackman-windowed sinc
/// 64 samples of the lower rate long (v0.8.142; v0.8.140's spanned 64 input samples, too
/// short a filter going down by much), low-pass at `cut` of the lower Nyquist rate. Output j
/// is the up-sampled grid's sample j·down + phi: phase (j·down + phi) mod up over the input up
/// to sample ⌊(j·down + phi) / up⌋. The outputs of a call are each their own dot product: they
/// run in parallel.
#[derive(Clone)]
struct Resampler {
    up: usize,
    down: usize,
    /// Offset of the outputs on the up-sampled grid (0 … up − 1).
    phi: u64,
    /// Taps per phase (a multiple of 8); phase p's taps oldest input first at hp[p·k ..].
    k: usize,
    hp: Vec<f32>,
    /// The input from stream index `hpos` (k − 1 zeros before the first sample).
    hist: Vec<f32>,
    hpos: i64,
    /// Next output's index.
    j: u64,
}

impl Resampler {
    fn new(up: usize, down: usize, cut: f64) -> Self {
        let k = (64 * up.max(down)).div_ceil(up).div_ceil(8) * 8;
        let len = k * up;
        // cut-off (cycles per up-sampled sample): `cut` of the lower Nyquist rate
        let fc = cut / (2.0 * up.max(down) as f64);
        let pi = std::f64::consts::PI;
        let h: Vec<f64> = (0..len)
            .map(|i| {
                let x = i as f64 - (len - 1) as f64 / 2.0;
                let s = if x == 0.0 { 2.0 * fc } else { (2.0 * pi * fc * x).sin() / (pi * x) };
                let w = 0.42 - 0.5 * (2.0 * pi * i as f64 / (len - 1) as f64).cos() + 0.08 * (4.0 * pi * i as f64 / (len - 1) as f64).cos();
                s * w * up as f64
            })
            .collect();
        let mut hp = vec![0.0f32; up * k];
        for p in 0..up {
            for m in 0..k {
                hp[p * k + (k - 1 - m)] = h[p + up * m] as f32;
            }
        }
        Resampler { up, down, phi: 0, k, hp, hist: vec![0.0; k - 1], hpos: -(k as i64 - 1), j: 0 }
    }
    /// The filter's delay in up-sampled samples (linear phase).
    fn delay_up(&self) -> f64 {
        (self.k * self.up - 1) as f64 / 2.0
    }
    fn run(&mut self, x: &[f32], out: &mut Vec<f32>) {
        self.hist.extend_from_slice(x);
        // inputs so far; the outputs whose newest input has come
        let n_in = (self.hpos + self.hist.len() as i64) as u64;
        let (up, down, k, phi) = (self.up as u64, self.down as u64, self.k, self.phi);
        let j_end = (n_in * up).saturating_sub(phi).div_ceil(down).max(self.j);
        let (hist, hp, hpos, j0) = (&self.hist, &self.hp, self.hpos, self.j);
        let one = |j: u64| -> f32 {
            let t = j * down + phi;
            let (q, p) = (t / up, (t % up) as usize);
            let s = (q as i64 + 1 - k as i64 - hpos) as usize;
            dot(&hp[p * k..p * k + k], &hist[s..s + k])
        };
        let cnt = (j_end - j0) as usize;
        let at = out.len();
        out.resize(at + cnt, 0.0);
        out[at..].par_chunks_mut(4096).enumerate().for_each(|(c, o)| {
            for (i, v) in o.iter_mut().enumerate() {
                *v = one(j0 + (c * 4096 + i) as u64);
            }
        });
        self.j = j_end;
        // keep what the next outputs reach back to: from input ⌊(j_end·down + phi) / up⌋ − k + 1
        let need = (((j_end * down + phi) / up) as i64 + 1 - k as i64).max(self.hpos);
        let drop = (need - self.hpos) as usize;
        if drop > 4096 {
            self.hist.drain(..drop);
            self.hpos = need;
        }
    }
}

/// An engine run at another rate than its stream's, resampled in and out: the sound into
/// NICAM's 32 kHz, MP3 to the rate LAME codes a low bitrate at (and back, as an editor reading
/// the file into its project would).
struct Rerate {
    inner: Box<dyn Engine>,
    down: Vec<Resampler>,
    upr: Vec<Resampler>,
    /// Decoded samples still to drop (the two filters' delay), per channel.
    skip: Vec<usize>,
    lagv: usize,
    /// Stream rate over the coder's.
    ratio: f64,
}

impl Rerate {
    fn new(inner: Box<dyn Engine>, ch: usize, from: usize, to: usize, cut: f64) -> Self {
        let g = gcd(from, to);
        let (a, b) = (to / g, from / g);
        let d = Resampler::new(a, b, cut);
        let mut u = Resampler::new(b, a, cut);
        // the two filters' delays (half their lengths on the shared up-sampled grid, together
        // whole: their taps are multiples of 8) as whole stream samples: the way back's outputs
        // put `phi` along the grid so that output P is input P − skip exactly (v0.8.142: the
        // impulse's peak was taken, up to half a sample off — an error growing with frequency)
        let both = ((d.k * a - 1) + (u.k * b - 1)) / 2;
        let skip = both / a;
        u.phi = (both - skip * a) as u64;
        let lagv = inner.lag() * from / to + skip + 4;
        Rerate { inner, down: vec![d; ch], upr: vec![u; ch], skip: vec![skip; ch], lagv, ratio: from as f64 / to as f64 }
    }
}

fn gcd(a: usize, b: usize) -> usize {
    if b == 0 {
        a
    } else {
        gcd(b, a % b)
    }
}

impl Engine for Rerate {
    fn run(&mut self, x: &[Vec<f32>], kbps: &(dyn Fn(usize) -> f32 + Sync), out: &mut [Vec<f32>]) {
        let mut mid: Vec<Vec<f32>> = vec![Vec::new(); x.len()];
        for ((c, r), m) in x.iter().zip(self.down.iter_mut()).zip(mid.iter_mut()) {
            r.run(c, m);
        }
        let mut dec: Vec<Vec<f32>> = vec![Vec::new(); x.len()];
        // (the coder's sample i is about the stream's i · ratio of this call)
        let ratio = self.ratio;
        self.inner.run(&mid, &move |i| kbps((i as f64 * ratio) as usize), &mut dec);
        for (((d, r), o), sk) in dec.iter().zip(self.upr.iter_mut()).zip(out.iter_mut()).zip(self.skip.iter_mut()) {
            let mut v = Vec::new();
            r.run(d, &mut v);
            let s = (*sk).min(v.len());
            *sk -= s;
            o.extend_from_slice(&v[s..]);
        }
    }
    fn lag(&self) -> usize {
        self.lagv
    }
}

/// The intermediate rate of the wire in real time.
const RT_RATE: f64 = 4.0 * AUDIO_RATE;

/// The wire in real time (Time base "Real time", v0.8.142): its signal heard as sound — the
/// wire's samples averaged over each 192 kHz sample's span, a low-pass FIR to 48 kHz — through
/// the codec as a sound (a stream at 48 kHz, the codec at its rate), and back: a FIR to
/// 192 kHz, linear between those at the wire's samples. An audio codec on the sound a cable
/// carries (an Audio source's wires), or on a picture heard as sound.
struct RtPath {
    /// Wire samples not yet in a whole 192 kHz sample (from wire index `pend_pos`); 192 kHz
    /// samples made so far.
    pend: Vec<f32>,
    pend_pos: u64,
    m192: u64,
    down: Resampler,
    up: Resampler,
    st: Stream,
    /// The 192 kHz output from its index `y0`.
    y: Vec<f32>,
    y0: u64,
    /// Wire samples given out so far.
    wout: u64,
}

impl RtPath {
    fn new(eng: Box<dyn Engine>) -> Self {
        RtPath { pend: Vec::new(), pend_pos: 0, m192: 0, down: Resampler::new(1, 4, 0.92), up: Resampler::new(4, 1, 0.92), st: Stream::new(eng, 1), y: Vec::new(), y0: 0, wout: 0 }
    }
    /// The whole path's delay in 192 kHz samples (the filters' and the codec's).
    fn l192(&self) -> f64 {
        self.down.delay_up() + self.up.delay_up() + 4.0 * self.st.eng.lag() as f64
    }
    /// The least delay (wire samples) the wire can be given out with, at wire rate `fs`.
    fn min_delay(&self, fs: f64) -> u64 {
        (fs / RT_RATE * (self.l192() + 8.0)).ceil() as u64
    }
    /// One call: wire samples `x` (volts) at rate `fs`, coded with gain `g` (16-bit units a
    /// volt), out `dw` wire samples late.
    fn run(&mut self, x: &[f32], fs: f64, g: f32, kbps: &(dyn Fn(usize) -> f32 + Sync), dw: u64, out: &mut [f32]) {
        let r = fs / RT_RATE;
        let bnd = |j: u64| (j as f64 * r).round() as u64;
        // the 192 kHz samples whose spans have come: means of their wire samples
        self.pend.extend_from_slice(x);
        let end = self.pend_pos + self.pend.len() as u64;
        let mut j1 = self.m192;
        while bnd(j1 + 1) <= end {
            j1 += 1;
        }
        let (pend, pp, j0) = (&self.pend, self.pend_pos, self.m192);
        let m: Vec<f32> = (0..(j1 - j0) as usize)
            .into_par_iter()
            .with_min_len(256)
            .map(|t| {
                let j = j0 + t as u64;
                let (a, b) = ((bnd(j) - pp) as usize, (bnd(j + 1) - pp) as usize);
                let seg = &pend[a..b.max(a + 1).min(pend.len())];
                let mean = seg.iter().map(|&v| if v.is_finite() { v as f64 } else { 0.0 }).sum::<f64>() / seg.len() as f64;
                (mean as f32 * g).round().clamp(-32768.0, 32767.0)
            })
            .collect();
        let used = (bnd(j1) - self.pend_pos) as usize;
        self.pend.drain(..used.min(self.pend.len()));
        self.pend_pos += used as u64;
        self.m192 = j1;
        // to 48 kHz, through the codec (late by its own delay), back to 192 kHz
        let mut a = Vec::new();
        self.down.run(&m, &mut a);
        // ((v0.8.158) the gain one run, the decoded samples straight into `b`, `a` not copied)
        let mut b = vec![0.0f32; a.len()];
        let lag = self.st.eng.lag() as u64;
        self.st.run(std::slice::from_ref(&a), Gain::All(g), kbps, lag, &mut [&mut b[..]]);
        self.up.run(&b, &mut self.y);
        // the wire's samples: the 192 kHz output at P = (i − dw − (r − 1) / 2) / r + L, linear
        let l = self.l192();
        let (y, y0, w0) = (&self.y, self.y0, self.wout);
        let n = out.len();
        out.par_chunks_mut(16384).enumerate().for_each(|(c, o)| {
            for (k, v) in o.iter_mut().enumerate() {
                let i = (w0 + (c * 16384 + k) as u64) as f64;
                let p = (i - dw as f64 - (r - 1.0) / 2.0) / r + l;
                let pf = p.floor();
                let f = (p - pf) as f32;
                let at = |q: f64| -> f32 {
                    if q < y0 as f64 {
                        return 0.0;
                    }
                    y.get((q as u64 - y0) as usize).copied().unwrap_or(0.0)
                };
                *v = at(pf) * (1.0 - f) + at(pf + 1.0) * f;
            }
        });
        self.wout += n as u64;
        // drop the output the next call does not reach
        let p_next = ((self.wout as f64 - dw as f64 - (r - 1.0) / 2.0) / r + l).floor() - 2.0;
        if p_next > self.y0 as f64 + 65536.0 {
            let d = (p_next as u64 - self.y0) as usize;
            self.y.drain(..d.min(self.y.len()));
            self.y0 += d as u64;
        }
    }
}

/// A constant delay of the sound (samples, per channel): a FIFO started with silence.
#[derive(Default)]
struct Delay {
    q: [std::collections::VecDeque<f32>; 2],
}

impl Delay {
    fn run(&mut self, d: usize, l: &mut [f32], r: &mut [f32]) {
        for (q, x) in self.q.iter_mut().zip([l, r]) {
            // (a new delay: silence put in, or the oldest dropped)
            while q.len() < d {
                q.push_front(0.0);
            }
            while q.len() > d {
                q.pop_front();
            }
            for v in x.iter_mut() {
                q.push_back(*v);
                *v = q.pop_front().unwrap_or(0.0);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// The module
// ---------------------------------------------------------------------------

/// What an engine was built for: (codec, rate index, channels, lowpass, the coder's own rate
/// in Hz — NICAM's 32 kHz, MP3's where LAME codes the bitrate — when it is not the stream's).
type Key = (usize, usize, usize, bool, u32);

fn make_engine(k: Key, fs: f64) -> Box<dyn Engine> {
    let (codec, _, ch, lowpass, _) = k;
    match codec {
        0 => Box::new(mp3::Mp3::new(fs, ch, lowpass)),
        1 => Box::new(mp2::Mp2::new(fs, ch)),
        3 => Box::new(Nicam { pend: vec![Vec::new(); ch], pre: vec![(0.0, 0.0); ch], de: vec![(0.0, 0.0); ch] }),
        4 => Box::new(Ima { ch: vec![ImaCh::default(); ch] }),
        5 => Box::new(G711 { alaw: false }),
        6 => Box::new(G711 { alaw: true }),
        _ => Box::new(aac::Aac::new(fs, ch, lowpass)),
    }
}

/// The engine for a stream at `fs`: the coder at its own rate (key's last), resampled to it and
/// back when it is another (NICAM: a 15 kHz low-pass, as its J.17 channel; G.711: 3.6 kHz, the
/// telephone channel's band; else 0.95 of the lower Nyquist rate).
fn engine_at(k: Key, fs: f64) -> Box<dyn Engine> {
    if k.4 == 0 || k.4 as f64 == fs {
        return make_engine(k, fs);
    }
    let cut = match k.0 {
        3 => 0.94,
        5 | 6 => 0.9,
        _ => 0.95,
    };
    Box::new(Rerate::new(make_engine(k, k.4 as f64), k.2, fs as usize, k.4 as usize, cut))
}

/// The coder's own rate for a stream at `fs` (0: the stream's): NICAM 32 kHz; G.711 the
/// telephone's 8 kHz (heard as sound; in databend each sample is coded alone, the rate is
/// nothing to it); MP3 where LAME codes the knob's bitrate (its default: a low bitrate at a
/// lower rate, MPEG-2 / 2.5).
fn coder_rate(codec: usize, knob: f32, ch: usize, fs: f64) -> u32 {
    let r = match codec {
        3 => 32000.0,
        5 | 6 => 8000.0,
        0 => mp3::lame_out_rate(snap_kbps(0, ch == 2, knob), ch, fs),
        _ => fs,
    };
    if r == fs {
        0
    } else {
        r as u32
    }
}

pub struct ACodec {
    d: Desc,
    p: ParamSet,
    wire: Option<(Key, Stream)>,
    rt: Option<(Key, RtPath)>,
    snd: Option<(Key, Stream)>,
    /// Frame length the streams run with (a standard change restarts them).
    flen: usize,
    /// The sound's delay when it is not coded.
    snd_delay: Delay,
    xin: Vec<Vec<f32>>,
    /// The gain each sample is coded with (kept from call to call): (v0.8.158) one for the
    /// whole call (`gain_all`, the level not modulated), else per sample (`gain`).
    gain: Vec<f32>,
    gain_all: Option<f32>,
}

pub fn acodec() -> Box<dyn Module> {
    let d = Desc {
        frame_only: true,
        modulatable: true,
        ..desc(
            "acodec",
            // ((v0.8.156) placed out of "New, unclassified": with the coding artefacts)
            Category::Digital,
            "Audio codec: the signal taken as audio through a lossy audio coder and its decoder, out still as a signal. Time base: as audio (databend: the wire's samples are the audio samples at the chosen rate, 1 V × Level = full scale, 16-bit PCM — what an audio editor does to raw picture data) or real time (the wire heard as sound — an Audio source's wires, or a picture as sound — coded at the audio rate and put back at the video rate). MP3 (MPEG-1 Layer III; below 64 kbps where LAME codes it: 32 or 24 / 22.05 / 16 kHz, MPEG-2, or 8 kHz, MPEG-2.5, its low-pass by bitrate), MP2 (Layer II), AAC-LC, NICAM-728, IMA ADPCM, G.711 μ-law / A-law. Bitrate snaps to the codec's (NICAM, ADPCM and G.711 have their own). Code sound: the programme sound through the same codec (48 kHz stereo). Timing: frame-aligned (late by whole frames: the picture one — more only for a slow codec in real time — the sound with it, or as many frames as the codec's delay on the sound needs: MP3 two, behind the picture as a codec's uncompensated delay) or late by the codec's own delay.",
            &[port("video", "In")],
            &[port("video", "Out")],
            Some(0),
        )
    };
    let p = ParamSet::new(vec![
        Param::choice("codec", "Codec", &CODECS, 0),
        Param::log("kbps", "Bitrate", 8.0, 384.0, 128.0, "kbps"),
        Param::choice("srate", "Audio rate", &RATES, 0),
        Param::float("level", "Level", -40.0, 20.0, -6.0, "dB"),
        Param::choice("timing", "Timing", &TIMINGS, 0),
        Param::toggle("sound", "Code sound", true),
        Param::toggle("lowpass", "Low-pass", true),
        Param::choice("timebase", "Time base", &super::fx::TIMEBASES, 0),
    ]);
    Box::new(ACodec { d, p, wire: None, rt: None, snd: None, flen: 0, snd_delay: Delay::default(), xin: Vec::new(), gain: Vec::new(), gain_all: None })
}

impl Module for ACodec {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, _std: &Standard) {
        self.wire = None;
        self.rt = None;
        self.snd = None;
        self.flen = 0;
        self.snd_delay = Delay::default();
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        let fs_w = io.std.fs;
        if self.flen != io.r.frame_len {
            self.reset(io.std);
            self.flen = io.r.frame_len;
        }
        let codec = self.p.idx("codec").min(CODECS.len() - 1);
        let ri = self.p.idx("srate").min(2);
        let lowpass = self.p.on("lowpass");
        let frame_aligned = self.p.idx("timing") == 0;
        let real_time = self.p.idx("timebase") == 1;
        let knob = self.p.get("kbps");
        let pk: PV = io.pv(&self.p, 1);
        let lv: PV = io.pv(&self.p, 3);
        let na = io.audio.0.len();
        let sound = na > 0 && io.audio.1.len() == na;
        let code_sound = sound && self.p.on("sound");
        // the engines (a changed codec, rate or format starts its stream again)
        let wired = io.input(0).is_some();
        // the rate of the wire's samples as audio (databend; NICAM 32 kHz whatever the knob)
        let fs_db = if codec == 3 { 32000.0 } else { RATE_HZ[ri] };
        if wired && !real_time {
            // (G.711 codes each sample alone: the wire's samples as they are)
            let r = if matches!(codec, 5 | 6) { 0 } else { coder_rate(codec, knob, 1, fs_db) };
            let key: Key = (codec, ri, 1, lowpass, r);
            if self.wire.as_ref().is_none_or(|w| w.0 != key) {
                let mut st = Stream::new(engine_at(key, fs_db), 1);
                // a setting changed (another codec, MP3 crossing one of LAME's rates): the new
                // coder first takes the frame before, so that this frame gives it out decoded
                // (a stream started from nothing would give a frame of silence: no sync)
                let gain = match self.gain_all {
                    Some(g) => Some(Gain::All(g)),
                    None => (self.gain.len() == n).then_some(Gain::Each(&self.gain)),
                };
                if let (true, true, Some(gain)) = (self.wire.is_some(), self.xin.first().is_some_and(|v| v.len() == n), gain) {
                    let kb = |_: usize| knob;
                    let mut scratch = vec![0.0f32; n];
                    st.run(&self.xin, gain, &kb, n as u64, &mut [&mut scratch[..]]);
                }
                self.wire = Some((key, st));
            }
        } else {
            self.wire = None;
        }
        if wired && real_time {
            // (the audio rate of the coding: the knob's — NICAM's 32 kHz, G.711's 8 kHz)
            let fs_c = RATE_HZ[ri];
            let r = coder_rate(codec, knob, 1, fs_c);
            let key: Key = (codec, ri, 1, lowpass, if r == 0 { fs_c as u32 } else { r });
            if self.rt.as_ref().is_none_or(|w| w.0 != key) {
                self.rt = Some((key, RtPath::new(engine_at(key, AUDIO_RATE))));
            }
        } else {
            self.rt = None;
        }
        if code_sound {
            let key: Key = (codec, 1, 2, lowpass, coder_rate(codec, knob, 2, AUDIO_RATE));
            if self.snd.as_ref().is_none_or(|w| w.0 != key) {
                self.snd = Some((key, Stream::new(engine_at(key, AUDIO_RATE), 2)));
            }
        } else {
            self.snd = None;
        }
        // frames late (frame-aligned): the wire as many as its path needs (one, but for a
        // slow codec in real time); the sound with it, or later when its codec needs it (MP3
        // on the sound ≈ 1.6 frames: two; at 8 kbps, MPEG-2.5 at 8 kHz, eight) — behind the
        // picture then, as a codec's delay nothing makes up for (the picture's timing does not
        // move with the sound's codec)
        let f48 = AUDIO_RATE * n as f64 / fs_w;
        let mut frames = 1u64;
        if let Some((_, st)) = &self.wire {
            frames = frames.max((st.eng.lag() as u64 + 1).div_ceil(n as u64));
        }
        if let Some((_, rt)) = &self.rt {
            frames = frames.max(rt.min_delay(fs_w).div_ceil(n as u64));
        }
        let snd_frames = match &self.snd {
            Some((_, st)) => frames.max(((st.eng.lag() + 1) as f64 / f48).ceil() as u64),
            None => frames,
        };
        // the wire
        if !wired {
            self.xin.clear();
            if let Some(o) = io.outs.first_mut() {
                let m = o.len().min(n);
                o[..m].fill(0.0);
            }
        }
        if let (Some(x), Some(o)) = (io.input(0), io.outs.first_mut()) {
            if let Some((_, rt)) = self.rt.as_mut() {
                // (no databend input kept: nothing to start a databend coder on later)
                self.xin.clear();
                self.gain.clear();
                self.gain_all = None;
                let g = 32768.0 * 10f32.powf(lv.at(0) / 20.0);
                let dw = if frame_aligned { frames * n as u64 } else { rt.min_delay(fs_w) };
                // (the bitrate knob at the 48 kHz sample's place in the frame)
                let na48 = f48.ceil().max(1.0) as usize;
                let kb = |i: usize| pk.at((i * n / na48).min(n - 1));
                rt.run(&x[..n], fs_w, g, &kb, dw, &mut o[..n]);
            } else if let Some((_, st)) = self.wire.as_mut() {
                self.xin.resize(1, Vec::new());
                self.xin[0].clear();
                // 1 V × level = full scale, as 16-bit PCM ((v0.8.158) a constant level's gain
                // one value, not a frame of it; the decoded samples straight into the output —
                // the same values)
                self.gain.clear();
                self.gain_all = lv.is_const().then(|| 32768.0 * 10f32.powf(lv.at(0) / 20.0));
                if let Some(g) = self.gain_all {
                    self.xin[0].extend(x[..n].iter().map(|&v| (v * g).round().clamp(-32768.0, 32767.0)));
                } else {
                    self.gain.extend((0..n).map(|i| 32768.0 * 10f32.powf(lv.at(i) / 20.0)));
                    self.xin[0].extend(x[..n].iter().zip(self.gain.iter()).map(|(&v, &g)| (v * g).round().clamp(-32768.0, 32767.0)));
                }
                let back = if frame_aligned { frames * n as u64 } else { st.eng.lag() as u64 };
                let kb = |i: usize| pk.at(i.min(n - 1));
                let gain = match self.gain_all {
                    Some(g) => Gain::All(g),
                    None => Gain::Each(&self.gain),
                };
                st.run(&self.xin, gain, &kb, back, &mut [&mut o[..n]]);
            }
        }
        // the sound: coded, or late with the picture
        if !sound {
            return;
        }
        let d_snd = (snd_frames as f64 * f48).round() as u64;
        if let Some((_, st)) = self.snd.as_mut() {
            // (the uncoded sound's FIFO starts again from silence when coding stops)
            self.snd_delay = Delay::default();
            let g = 32768.0 * 10f32.powf(lv.at(0) / 20.0);
            let xin = vec![
                io.audio.0.iter().map(|&v| (v * g).round().clamp(-32768.0, 32767.0)).collect::<Vec<f32>>(),
                io.audio.1.iter().map(|&v| (v * g).round().clamp(-32768.0, 32767.0)).collect::<Vec<f32>>(),
            ];
            let back = if frame_aligned { d_snd } else { st.eng.lag() as u64 };
            let kb = |i: usize| pk.at((i * n / na).min(n - 1));
            // ((v0.8.158) the gain one run, the decoded sound straight into the sound's
            // buffers — `xin` holds what was read from them)
            let (l, r) = (&mut io.audio.0, &mut io.audio.1);
            st.run(&xin, Gain::All(g), &kb, back, &mut [&mut l[..na], &mut r[..na]]);
        } else if frame_aligned {
            // the picture is late by whole frames: the sound with it (a frame synchroniser's
            // audio delay), sample by sample
            let (l, r) = (&mut io.audio.0, &mut io.audio.1);
            self.snd_delay.run(d_snd as usize, l, r);
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn g711_round_trips_within_its_segments() {
        for &v in &[0, 1, 100, -100, 1000, -1000, 8000, -8000, 30000, -30000, 32767, -32768] {
            let u = ulaw_dec(ulaw_enc(v));
            let a = alaw_dec(alaw_enc(v));
            // the step of the segment: 1/16 of the magnitude at most (plus the smallest steps)
            let tol = (v.abs() / 16).max(16) + 8;
            assert!((u - v.clamp(-32124, 32124)).abs() <= tol, "μ {v} → {u}");
            assert!((a - v.clamp(-32256, 32256)).abs() <= tol, "A {v} → {a}");
        }
        // the code tables' known points: silence and full scale
        assert_eq!(ulaw_enc(0), 0xFF);
        assert_eq!(alaw_enc(0), 0xD5);
    }

    #[test]
    fn ima_adpcm_tracks_a_sine_with_4_bit_codes() {
        let mut st = ImaCh::default();
        let mut err = 0.0f64;
        let mut pow = 0.0f64;
        for i in 0..20000 {
            let v = (10000.0 * (i as f64 * 0.05).sin()) as i32;
            let y = st.step(v);
            if i > 100 {
                err += ((y - v) as f64).powi(2);
                pow += (v as f64).powi(2);
            }
        }
        let snr = 10.0 * (pow / err).log10();
        assert!(snr > 20.0, "{snr}");
    }

    #[test]
    fn nicam_keeps_ten_bits_of_each_block_range() {
        let mut b = [0i32; 32];
        b[0] = 8000;
        b[1] = 17;
        nicam_block(&mut b);
        // a loud block loses its 4 lowest bits
        assert_eq!(b[0], 8000);
        assert_eq!(b[1], 16);
        let mut q = [0i32; 32];
        q[0] = 300;
        q[1] = 17;
        nicam_block(&mut q);
        // a quiet one keeps every bit
        assert_eq!(q[0], 300);
        assert_eq!(q[1], 17);
    }

    use crate::patch::{PMod, Raster};
    use crate::standard::System;

    /// One frame of the module: the wire `x` (None: unpatched), the sound `audio` (changed in
    /// place); the wire out.
    fn frame(m: &mut Box<dyn Module>, std: &Standard, x: Option<&[f32]>, audio: &mut (Vec<f32>, Vec<f32>), f: u64) -> Vec<f32> {
        let r = Raster::new(std);
        let n = r.frame_len;
        let pm: Vec<PMod> = Vec::new();
        let used = [true];
        let ins = [x];
        let mut out = vec![0.0f32; n];
        let mut io = Io { std, r: &r, abs: f * n as u64, frame: f, n, ins: &ins, outs: vec![&mut out[..]], band_in: &[], band_out: Vec::new(), pm: &pm, audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
        out
    }

    /// The best match of `y` to `x` delayed by d (0 … dmax): (d, SNR dB) over `from` on.
    fn best_delay(x: &[f32], y: &[f32], dmax: usize, from: usize) -> (usize, f64) {
        (0..=dmax)
            .map(|d| {
                let (mut s, mut e) = (0.0f64, 0.0f64);
                for i in from.max(d)..y.len().min(x.len() + d) {
                    s += (x[i - d] as f64).powi(2);
                    e += ((x[i - d] - y[i]) as f64).powi(2);
                }
                (d, 10.0 * (s / e.max(1e-12)).log10())
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap()
    }

    /// (v0.8.142, owner: "audio codec module does not do as advertised, does not even do
    /// anything on audio") The sound through the codec, frame-aligned: late by whole frames
    /// (as many as the codec's delay needs — v0.8.141 gave one frame, before MP3 / AAC / MP2
    /// had decoded the end of it: a gap every frame, ~6 dB), and whole; not coded, late by a
    /// frame sample for sample (v0.8.141 dropped or added a sample where frames differ in
    /// length).
    #[test]
    fn the_sound_is_coded_late_by_whole_frames_without_gaps() {
        let std = Standard::new(System::NtscM);
        let n = Raster::new(&std).frame_len;
        let f48 = AUDIO_RATE * n as f64 / std.fs;
        let frames = 9u64;
        let total = (frames as f64 * f48) as usize + 2;
        let l = super::mp2::tests::music(total);
        let r: Vec<f32> = l.iter().enumerate().map(|(i, v)| 0.7 * v + 2000.0 * (i as f32 * 0.0371).sin()).collect();
        let (l, r): (Vec<f32>, Vec<f32>) = (l.iter().map(|v| v / 32768.0).collect(), r.iter().map(|v| v / 32768.0).collect());
        // (codec, bitrate, least SNR)
        for (codec, kb, want) in [(0usize, 128.0f32, 15.0f64), (1, 192.0, 15.0), (2, 128.0, 15.0), (5, 64.0, 20.0), (99, 128.0, 100.0)] {
            let mut m = acodec();
            let p = m.params_mut();
            p.set("codec", codec.min(6) as f32);
            p.set("kbps", kb);
            p.set("level", 0.0);
            p.set("sound", if codec == 99 { 0.0 } else { 1.0 });
            let (mut ol, mut or) = (Vec::new(), Vec::new());
            let (mut acc, mut at) = (0.0f64, 0usize);
            for f in 0..frames {
                // the engine's lengths: 1601 or 1602 samples a frame
                acc += f48;
                let na = acc.floor() as usize - at;
                let mut a = (l[at..at + na].to_vec(), r[at..at + na].to_vec());
                frame(&mut m, &std, None, &mut a, f);
                ol.extend_from_slice(&a.0);
                or.extend_from_slice(&a.1);
                at += na;
            }
            for (x, y, side) in [(&l, &ol, "L"), (&r, &or, "R")] {
                let (d, snr) = best_delay(x, y, (4.0 * f48) as usize, (4.0 * f48) as usize);
                let k = (d as f64 / f48).round();
                assert!(k >= 1.0 && (d as f64 - k * f48).abs() <= 1.0, "codec {codec} {side}: late by {d} samples, not whole frames");
                assert!(snr > want, "codec {codec} {side}: {snr:.1} dB at {d}");
                eprintln!("sound: codec {codec} {side}: {snr:.1} dB, {d} samples ({k} frames) late");
            }
        }
    }

    /// (v0.8.142) Time base "Real time": the wire heard as sound — a tone on it comes back the
    /// same tone, late by whole frames, coded (v0.8.141 took its samples as audio samples: a
    /// 1 kHz tone at the video rate became a 3 Hz one, untouched by any coder).
    #[test]
    fn real_time_codes_the_sound_a_wire_carries() {
        let std = Standard::new(System::NtscM);
        let n = Raster::new(&std).frame_len;
        let frames = 14u64;
        let x: Vec<f32> = (0..n * frames as usize).map(|i| 0.4 * (2.0 * std::f64::consts::PI * 1000.0 * i as f64 / std.fs).sin() as f32 + 0.2 * (2.0 * std::f64::consts::PI * 3100.0 * i as f64 / std.fs).sin() as f32).collect();
        for (codec, kb, want) in [(0usize, 128.0f32, 20.0f64), (0, 8.0, 3.0), (5, 64.0, 25.0)] {
            let mut m = acodec();
            let p = m.params_mut();
            p.set("codec", codec as f32);
            p.set("kbps", kb);
            p.set("level", 0.0);
            p.set("timebase", 1.0);
            let mut y = Vec::new();
            for f in 0..frames {
                let o = frame(&mut m, &std, Some(&x[f as usize * n..(f as usize + 1) * n]), &mut (Vec::new(), Vec::new()), f);
                y.extend_from_slice(&o);
            }
            // late by whole frames: compare at each
            let snr = |k: usize| {
                let (mut s, mut e) = (0.0f64, 0.0f64);
                for i in (k + 1) * n..y.len() {
                    s += (x[i - k * n] as f64).powi(2);
                    e += ((x[i - k * n] - y[i]) as f64).powi(2);
                }
                10.0 * (s / e.max(1e-12)).log10()
            };
            let (k, best) = (1..frames as usize - 2).map(|k| (k, snr(k))).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
            eprintln!("real time: codec {codec} {kb} kbps: {best:.1} dB, {k} frames late");
            assert!(best > want, "codec {codec} {kb} kbps: {best:.1} dB at {k} frames");
            // the 8 kbps MP3 (LAME: 8 kHz, a 3 kHz low-pass) loses the 3.1 kHz tone
            if kb == 8.0 {
                assert!(best < 12.0, "8 kbps kept too much: {best:.1} dB");
            }
        }
    }

    /// (v0.8.142) Turning the bitrate across one of LAME's rates (MP3 64 → 48 kbps: 44.1 → 32
    /// kHz) starts a new coder; the frame after it is the frame before decoded by the new one,
    /// not a frame of silence (no sync).
    #[test]
    fn a_new_coder_starts_on_the_frame_before() {
        let std = Standard::new(System::NtscM);
        let n = Raster::new(&std).frame_len;
        let x: Vec<f32> = (0..3 * n).map(|i| 0.3 * ((i as f32) * 0.0021).sin() + 0.1 * ((i as f32) * 0.31).sin()).collect();
        let mut m = acodec();
        m.params_mut().set("kbps", 64.0);
        let mut outs = Vec::new();
        for f in 0..3 {
            if f == 2 {
                m.params_mut().set("kbps", 48.0);
            }
            outs.push(frame(&mut m, &std, Some(&x[f * n..(f + 1) * n]), &mut (Vec::new(), Vec::new()), f as u64));
        }
        // frame 2 holds frame 1, coded at 48 kbps (32 kHz): close to it, nowhere silent
        let (mut s, mut e) = (0.0f64, 0.0f64);
        for i in 0..n {
            s += (x[n + i] as f64).powi(2);
            e += ((x[n + i] - outs[2][i]) as f64).powi(2);
        }
        let snr = 10.0 * (s / e).log10();
        assert!(snr > 10.0, "{snr:.1} dB");
    }

    /// (v0.8.142) Each engine's `lag` bounds how far its decoded stream trails the input after
    /// any call (the timing rests on it: a stream asked for samples it has not decoded gives
    /// silence).
    #[test]
    fn the_lag_bounds_the_decoded_stream() {
        let x = super::mp2::tests::music(48000 * 3);
        let cases: Vec<(&str, Key, f64)> = vec![
            ("mp3", (0, 0, 1, true, 0), 44100.0),
            ("mp3 stereo", (0, 1, 2, true, 0), 48000.0),
            ("mp3 16 kHz", (0, 0, 1, true, 16000), 44100.0),
            ("mp3 8 kHz", (0, 0, 1, true, 8000), 44100.0),
            ("mp2", (1, 0, 1, true, 0), 44100.0),
            ("aac", (2, 0, 1, true, 0), 44100.0),
            ("aac stereo", (2, 1, 2, true, 0), 48000.0),
            ("nicam", (3, 1, 2, true, 32000), 48000.0),
            ("ima", (4, 0, 1, true, 0), 44100.0),
        ];
        for (name, key, fs) in cases {
            let ch = key.2;
            let mut e = engine_at(key, fs);
            let lag = e.lag() as u64;
            let mut out = vec![Vec::new(); ch];
            let (mut fed, mut r, mut at) = (0u64, 7u32, 0usize);
            let kb = |_: usize| 64.0;
            while at < x.len() {
                r = r.wrapping_mul(1664525).wrapping_add(1013904223);
                let len = (1 + (r >> 8) as usize % 5000).min(x.len() - at);
                let c: Vec<Vec<f32>> = (0..ch).map(|_| x[at..at + len].to_vec()).collect();
                e.run(&c, &kb, &mut out);
                fed += len as u64;
                at += len;
                assert!(out[0].len() as u64 + lag >= fed, "{name}: {} decoded of {fed}, lag {lag}", out[0].len());
            }
        }
    }

    #[test]
    fn the_stream_gives_the_call_before_frame_aligned() {
        let mut s = Stream::new(Box::new(G711 { alaw: false }), 1);
        let mut out = vec![1.0f32; 10];
        let k = |_: usize| 128.0;
        // (gain 2: 1 V = 2 units; the output back in volts; (v0.8.158) one gain for the call,
        // then one per sample: each sample comes back with its own call's)
        s.run(&[vec![1000.0; 10]], Gain::All(2.0), &k, 10, &mut [&mut out[..]]);
        assert!(out.iter().all(|&v| v == 0.0));
        s.run(&[vec![-1000.0; 10]], Gain::Each(&[4.0; 10]), &k, 10, &mut [&mut out[..]]);
        assert!(out.iter().all(|&v| (v - 500.0).abs() < 20.0), "{out:?}");
    }

    /// (v0.8.141) Reference outputs for the optimisation work (ignored; run by hand):
    /// CODEC_REF=<dir> writes, per input (CODEC_REF_IN: 16-bit raw files, comma-separated,
    /// named by their stems; CODEC_REF_COMP: a composite in volts as f32, taken at Level
    /// −6 dB) and per engine and bitrate, the decoded output as f32 raw, run in calls of a
    /// frame (477,750 samples) and, as a check that the result does not depend on how the
    /// stream is cut, in calls of 100,003.
    #[test]
    #[ignore]
    fn codec_ref() {
        let Ok(dir) = std::env::var("CODEC_REF") else { return };
        let mut inputs: Vec<(String, Vec<f32>)> = Vec::new();
        for p in std::env::var("CODEC_REF_IN").unwrap_or_default().split(',').filter(|p| !p.is_empty()) {
            let b = std::fs::read(p).unwrap();
            let stem = std::path::Path::new(p).file_stem().unwrap().to_string_lossy().to_string();
            inputs.push((stem, b.chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]]) as f32).collect()));
        }
        if let Ok(p) = std::env::var("CODEC_REF_COMP") {
            let b = std::fs::read(&p).unwrap();
            let g = 32768.0 * 10f32.powf(-6.0 / 20.0);
            inputs.push(("comp".into(), b.chunks_exact(4).map(|c| (f32::from_le_bytes([c[0], c[1], c[2], c[3]]) * g).round().clamp(-32768.0, 32767.0)).collect()));
        }
        let only = std::env::var("CODEC_REF_ONLY").ok();
        let runs: [(&str, usize, &[f32]); 7] = [
            ("mp3", 0, &[32.0, 128.0, 320.0]),
            ("mp2", 1, &[64.0, 192.0]),
            ("aac", 2, &[32.0, 128.0]),
            ("nicam", 3, &[728.0]),
            ("ima", 4, &[128.0]),
            ("ulaw", 5, &[64.0]),
            ("alaw", 6, &[64.0]),
        ];
        for (iname, x) in &inputs {
            for &(name, codec, rates) in &runs {
                if only.as_deref().is_some_and(|o| !o.split(',').any(|s| s == name)) {
                    continue;
                }
                let kk: Option<f32> = std::env::var("CODEC_REF_KBPS").ok().and_then(|v| v.parse().ok());
                for &k in rates.iter().filter(|&&k| kk.is_none_or(|v| v == k)) {
                    let mut res = Vec::new();
                    let cuts: &[usize] = if std::env::var("CODEC_REF_ONECUT").is_ok() { &[477_750] } else { &[477_750, 100_003] };
                    for &chunk in cuts {
                        crate::prof::ON.store(true, std::sync::atomic::Ordering::Relaxed);
                        crate::prof::reset();
                        let mut e = make_engine((codec, 0, 1, true, 0), 44100.0);
                        let mut out = vec![Vec::new()];
                        let kf = move |_: usize| k;
                        let t = std::time::Instant::now();
                        for c in x.chunks(chunk) {
                            e.run(&[c.to_vec()], &kf, &mut out);
                        }
                        if chunk == 477_750 {
                            let calls = x.len().div_ceil(chunk) as f64;
                            let secs: String = crate::prof::snapshot().iter().filter(|s| (67..=71).contains(&s.0) && s.2 > 0).map(|s| format!(" {}={:.1}", s.1.trim_start_matches("codec "), s.2 as f64 * 1e-6 / calls)).collect();
                            eprintln!("{iname} {name} {k}: {:.1} ms ({:.1} a call:{secs})", t.elapsed().as_secs_f64() * 1e3, t.elapsed().as_secs_f64() * 1e3 / calls);
                        }
                        res.push(out.remove(0));
                    }
                    if res.len() > 1 {
                        let n = res[0].len().min(res[1].len());
                        let same = res[0][..n].iter().zip(&res[1][..n]).all(|(a, b)| a.to_bits() == b.to_bits());
                        eprintln!("  cut-independent: {same} ({} / {} samples)", res[0].len(), res[1].len());
                    }
                    let o: Vec<u8> = res[0].iter().flat_map(|v| v.to_le_bytes()).collect();
                    std::fs::write(format!("{dir}/{iname}.{name}.{k}.f32"), o).unwrap();
                }
            }
        }
    }
}
