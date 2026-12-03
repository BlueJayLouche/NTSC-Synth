//! From two speaker signals to two ears. Each straight path is a delay line through the head's
//! measured response at that direction, so it follows the head within a block. Everything after
//! that is convolution with the room responses built in [`crate::ir`].

use crate::conv::{Convolver, Partitioned};
use crate::head::DirectPath;
use crate::hrtf::Heads;
use std::sync::mpsc::{Receiver, Sender};
use std::sync::Arc;

/// Samples in one convolution block. This is the delay the sound adds, about 11 ms.
pub const BLOCK: usize = 512;
/// Most blocks in a response: 2.67 s at 48 kHz.
pub const MAX_BLOCKS: usize = 250;
const LINE: usize = 1 << 13;
const CROSSOVER_HZ: f32 = 800.0;

/// One straight path, running.
#[derive(Clone, Copy, Default)]
struct Voice {
    now: DirectPath,
    goal: DirectPath,
    low: f32,
}

/// The live sound path. Lives on the audio thread.
pub struct Binaural {
    rate: f32,
    heads: Arc<Heads>,
    voices: [Voice; 4],
    line: [Vec<f32>; 2],
    head: usize,
    /// Delayed signal for each path, with the taps of history the filters need.
    fed: [Vec<f32>; 4],
    wet: Vec<f32>,
    wet_new: Vec<f32>,
    mixed: Vec<f32>,
    mixed_new: Vec<f32>,
    conv: Convolver,
    paths: Receiver<[DirectPath; 4]>,
    held: Vec<[f32; 2]>,
    ready: Vec<[f32; 2]>,
    at: usize,
    buf: [Vec<f32>; 4],
    pub volume: f32,
    /// The whole path on. Off, the speakers go straight to the output.
    pub on: bool,
}

/// What the rest of the program holds to steer the sound.
pub struct Controls {
    pub paths: Sender<[DirectPath; 4]>,
    pub responses: Sender<Partitioned>,
    /// Old responses, to be dropped away from the audio thread.
    pub spent: Receiver<Arc<Partitioned>>,
}

/// One head filter from up to three measured ones.
fn shared(heads: &Heads, set: usize, blend: [(usize, f32); 3], ear: usize, taps: usize, out: &mut Vec<f32>) {
    out.clear();
    out.resize(taps, 0.0);
    for (d, w) in blend {
        if w > 0.0 {
            for (o, h) in out.iter_mut().zip(heads.sets[set].response(taps, d, ear)) {
                *o += h * w;
            }
        }
    }
}

/// Adds `x` through the filter `h` to `out`. The first `h.len()` samples of `x` are history.
fn filter(h: &[f32], x: &[f32], out: &mut [f32]) {
    let t = h.len();
    for (k, &g) in h.iter().enumerate() {
        for (o, v) in out.iter_mut().zip(&x[t - k..]) {
            *o += g * v;
        }
    }
}

impl Binaural {
    pub fn new(rate: f32, heads: Arc<Heads>) -> (Self, Controls) {
        let (paths_tx, paths_rx) = std::sync::mpsc::channel();
        let (ir_tx, ir_rx) = std::sync::mpsc::channel();
        let (spent_tx, spent_rx) = std::sync::mpsc::channel();
        let taps = heads.taps;
        let me = Self {
            rate,
            heads,
            voices: [Voice::default(); 4],
            line: std::array::from_fn(|_| vec![0.0; LINE]),
            head: 0,
            fed: std::array::from_fn(|_| vec![0.0; taps + BLOCK]),
            wet: vec![0.0; BLOCK],
            wet_new: vec![0.0; BLOCK],
            mixed: Vec::new(),
            mixed_new: Vec::new(),
            conv: Convolver::new(BLOCK, MAX_BLOCKS, ir_rx, spent_tx),
            paths: paths_rx,
            held: Vec::with_capacity(BLOCK),
            ready: vec![[0.0; 2]; BLOCK],
            at: 0,
            buf: std::array::from_fn(|_| vec![0.0; BLOCK]),
            volume: 1.0,
            on: true,
        };
        (me, Controls { paths: paths_tx, responses: ir_tx, spent: spent_rx })
    }

    fn block(&mut self) {
        while let Ok(p) = self.paths.try_recv() {
            for (v, g) in self.voices.iter_mut().zip(p) {
                if v.goal.gain == 0.0 {
                    v.now = g;
                }
                v.goal = g;
            }
        }
        for b in self.buf.iter_mut() {
            b.fill(0.0);
        }
        for i in 0..BLOCK {
            self.buf[0][i] = self.held[i][0];
            self.buf[1][i] = self.held[i][1];
        }
        let start = self.head;
        for s in 0..2 {
            for i in 0..BLOCK {
                self.line[s][(start + i) & (LINE - 1)] = self.held[i][s];
            }
        }
        self.head = (start + BLOCK) & (LINE - 1);
        let fade = 1.0 / BLOCK as f32;
        let crossover = 1.0 - (-std::f32::consts::TAU * CROSSOVER_HZ / self.rate).exp();
        let taps = self.heads.taps;
        let lead = self.heads.lead;
        for pair in 0..4 {
            let (speaker, ear) = (pair / 2, pair % 2);
            let v = &mut self.voices[pair];
            let (a, b) = (v.now, v.goal);
            if b.gain == 0.0 {
                continue;
            }
            let line = &self.line[speaker];
            let fed = &mut self.fed[pair];
            fed.copy_within(BLOCK.., 0);
            for i in 0..BLOCK {
                let t = (i as f32 + 0.5) * fade;
                let mix = |x: f32, y: f32| x + (y - x) * t;
                let at = (start + i) as f32 - (mix(a.delay, b.delay) * self.rate - lead).max(0.0);
                let n = at.floor();
                let (k, f) = (n as i64, at - n);
                let w = |k: i64| line[(k & (LINE as i64 - 1)) as usize];
                let x = w(k) + (w(k + 1) - w(k)) * f;
                // What gets past an obstacle: more of the lows than of the highs.
                v.low += (x - v.low) * crossover;
                let parted = v.low * mix(a.low, b.low) + (x - v.low) * mix(a.high, b.high);
                fed[taps + i] = parted * mix(a.gain, b.gain);
            }
            let output = &mut self.buf[2 + ear];
            shared(&self.heads, b.set, b.blend, ear, taps, &mut self.mixed_new);
            if a.blend == b.blend && a.set == b.set {
                filter(&self.mixed_new, fed, output);
            } else {
                // A new direction fades in over the block.
                self.wet.fill(0.0);
                shared(&self.heads, a.set, a.blend, ear, taps, &mut self.mixed);
                filter(&self.mixed, fed, &mut self.wet);
                self.wet_new.fill(0.0);
                filter(&self.mixed_new, fed, &mut self.wet_new);
                for i in 0..BLOCK {
                    let t = (i as f32 + 0.5) * fade;
                    output[i] += self.wet_new[i] * t + self.wet[i] * (1.0 - t);
                }
            }
            v.now = b;
        }
        let [left, right, out_l, out_r] = &mut self.buf;
        self.conv.process(left, right, out_l, out_r);
        for i in 0..BLOCK {
            self.ready[i] = [out_l[i], out_r[i]];
        }
        self.at = 0;
        self.held.clear();
    }

    /// Takes speaker samples and gives ear samples, one for one, a block late.
    pub fn process(&mut self, io: &mut [[f32; 2]]) {
        for s in io.iter_mut() {
            if !self.on {
                s[0] *= self.volume;
                s[1] *= self.volume;
                self.held.clear();
                self.at = 0;
                continue;
            }
            self.held.push(*s);
            let v = self.ready[self.at];
            self.at += 1;
            *s = [v[0] * self.volume, v[1] * self.volume];
            if self.held.len() == BLOCK {
                self.block();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::head::{direct_paths, Head};

    fn run(heads: &Arc<Heads>, head: Head, speakers: [[f32; 3]; 2], which: usize) -> Vec<[f32; 2]> {
        let (mut b, c) = Binaural::new(48_000.0, heads.clone());
        c.paths.send(direct_paths(&head, 0, &heads.sets[0], speakers, &[[1.0; 8]; 4], false, false)).unwrap();
        let mut out = vec![[0.0f32; 2]; 48_000 / 4];
        out[2000][which] = 0.4;
        for chunk in out.chunks_mut(100) {
            b.process(chunk);
        }
        out
    }

    fn onset(v: &[[f32; 2]], ear: usize) -> (usize, f32) {
        let peak = v.iter().fold(0.0f32, |m, s| m.max(s[ear].abs()));
        (v.iter().position(|s| s[ear].abs() > peak * 0.2).unwrap(), peak)
    }

    #[test]
    fn a_sound_on_the_right_reaches_the_right_ear_first_and_louder() {
        let heads = Arc::new(Heads::load(48_000.0));
        let out = run(&heads, Head::new([0.0; 3], 0.0, 0.0, 0.175), [[-2.0, 0.0, 0.0], [2.0, 0.0, 0.0]], 1);
        let (tl, al) = onset(&out, 0);
        let (tr, ar) = onset(&out, 1);
        let ms = (tl as f32 - tr as f32) / 48.0;
        println!("hard right: right ear {ms:.2} ms earlier, {:.1} dB louder", 20.0 * (ar / al).log10());
        assert!(tr < tl && ms > 0.5 && ms < 0.85, "{ms}");
        assert!(ar > al * 2.0);
    }

    #[test]
    fn behind_differs_from_ahead_at_high_frequencies() {
        let heads = Arc::new(Heads::load(48_000.0));
        let head = Head::new([0.0; 3], 0.0, 0.0, 0.175);
        let ahead = run(&heads, head, [[0.0, 0.0, -2.0], [0.0, 0.0, -2.0]], 0);
        let behind = run(&heads, head, [[0.0, 0.0, 2.0], [0.0, 0.0, 2.0]], 0);
        let e = |v: &[[f32; 2]]| v.windows(2).map(|w| (w[1][0] - w[0][0]).powi(2)).sum::<f32>();
        let d = 10.0 * (e(&ahead) / e(&behind)).log10();
        println!("ahead against behind, high frequency weighted: {d:.1} dB");
        assert!(d.abs() > 1.0);
    }
}
