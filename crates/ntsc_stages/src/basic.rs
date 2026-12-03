//! Basic line impairments: ghost, RC bandwidth, gain, DC offset, white noise.

use ntsc_base::dsp::Rng;
use ntsc_base::stage::{Block, Ctx, Param, ParamSet, Stage};
use ntsc_base::standard::Standard;

pub struct BasicLine {
    p: ParamSet,
    fs: f64,
    rng: Rng,
    lp: f32,
    hist: Vec<f32>,
}

impl BasicLine {
    pub fn new(std: &Standard) -> Self {
        BasicLine {
            p: ParamSet::new(vec![
                Param::float("gain", "Gain", 0.3, 2.0, 1.0, "x"),
                Param::float("dc", "DC offset", -0.3, 0.3, 0.0, "V"),
                Param::float("noise", "White noise", 0.0, 0.15, 0.0, "V rms"),
                Param::float("bw", "RC bandwidth (0 = off)", 0.0, 8.0, 0.0, "MHz"),
                Param::float("ghost_amp", "Ghost amplitude", -0.6, 0.6, 0.0, ""),
                Param::float("ghost_us", "Ghost delay", 0.1, 10.0, 2.0, "µs"),
            ]),
            fs: std.fs,
            rng: Rng(0x9E37_79B9_7F4A_7C15),
            lp: 0.0,
            hist: Vec::new(),
        }
    }
}

impl Stage for BasicLine {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.fs = std.fs;
        self.lp = 0.0;
        self.hist.clear();
    }
    fn set_salt(&mut self, salt: u64) {
        self.rng = Rng(ntsc_base::dsp::salted(0x9E37_79B9_7F4A_7C15, salt));
    }
    fn process(&mut self, _ctx: &Ctx, b: &mut Block) {
        let x = &mut b.video;
        let (ga, gd) = (self.p.get("ghost_amp"), self.p.get("ghost_us"));
        let d = ((gd as f64 * 1e-6) * self.fs).round().max(1.0) as usize;
        if ga != 0.0 && d < x.len() {
            let tail: Vec<f32> = x[x.len() - d..].to_vec();
            for n in (d..x.len()).rev() {
                x[n] += ga * x[n - d];
            }
            if self.hist.len() == d {
                for n in 0..d {
                    x[n] += ga * self.hist[n];
                }
            }
            self.hist = tail;
        } else {
            self.hist.clear();
        }
        let bw = self.p.get("bw");
        if bw > 0.0 {
            let a = 1.0 - (-2.0 * std::f64::consts::PI * bw as f64 * 1e6 / self.fs).exp() as f32;
            let mut s = self.lp;
            for v in x.iter_mut() {
                s += a * (*v - s);
                *v = s;
            }
            self.lp = s;
        }
        let (g, dc) = (self.p.get("gain"), self.p.get("dc"));
        if g != 1.0 || dc != 0.0 {
            for v in x.iter_mut() {
                *v = *v * g + dc;
            }
        }
        let n = self.p.get("noise");
        if n > 0.0 {
            for v in x.iter_mut() {
                *v += n * self.rng.gauss();
            }
        }
    }
}
