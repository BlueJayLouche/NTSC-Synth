//! Quad square fader: four RGB inputs at the corners of a square (or at
//! the points of a diamond, like a vector synth's joystick), mixed by the
//! position of a point inside it — X and Y knobs (modulation jacks), the
//! XY pad on the module face (drag the point), a glide, and an automatic
//! motion (circle, figure 8, square path, random walk). The four weights
//! are outputs too (a 4-way controller for anything else).

use super::{desc, Blk, Kernel, Simple};
use crate::patch::{port, Category, Module, Port, Raster, Tick, Viz};
use crate::standard::Standard;
use crate::stage::{Param, ParamSet};

const INS: [Port; 12] = [
    port("ar", "A R"),
    port("ag", "A G"),
    port("ab", "A B"),
    port("br", "B R"),
    port("bg", "B G"),
    port("bb", "B B"),
    port("cr", "C R"),
    port("cg", "C G"),
    port("cb", "C B"),
    port("dr", "D R"),
    port("dg", "D G"),
    port("db", "D B"),
];
const OUTS: [Port; 7] = [port("r", "R"), port("g", "G"), port("b", "B"), port("wa", "Weight A"), port("wb", "Weight B"), port("wc", "Weight C"), port("wd", "Weight D")];

pub const LAYOUTS: &[&str] = &["Corners (A top left, B top right, C bottom left, D bottom right)", "Diamond (A left, B top, C right, D bottom)"];
pub const LAWS: &[&str] = &["Linear", "Equal power", "Sharp", "Nearest (cut)"];
pub const MOTIONS: &[&str] = &["Off", "Circle", "Figure 8", "Square path", "Random walk"];

// parameter indices
const X: usize = 0;
const Y: usize = 1;
const LAYOUT: usize = 2;
const LAW: usize = 3;
const SHARP: usize = 4;
const GLIDE: usize = 5;
const MOTION: usize = 6;
const SPEED: usize = 7;
const SIZE: usize = 8;

/// Corner weights (A, B, C, D) of position (x, y) (0…1, y up) for a layout
/// and a law; `sharp` = the Sharp law's exponent.
#[inline(always)]
pub fn weights(x: f32, y: f32, layout: usize, law: usize, sharp: f32) -> [f32; 4] {
    let (x, y) = (x.clamp(0.0, 1.0), y.clamp(0.0, 1.0));
    // bilinear weights in the layout's own square
    let w = if layout == 1 {
        // the diamond turned into a square: A (0, ½) -> (0, 1), B (½, 1)
        // -> (1, 1), C (1, ½) -> (1, 0), D (½, 0) -> (0, 0)
        let (p, q) = (x - 0.5, y - 0.5);
        let (u, v) = ((p + q + 0.5).clamp(0.0, 1.0), (q - p + 0.5).clamp(0.0, 1.0));
        [(1.0 - u) * v, u * v, u * (1.0 - v), (1.0 - u) * (1.0 - v)]
    } else {
        [(1.0 - x) * y, x * y, (1.0 - x) * (1.0 - y), x * (1.0 - y)]
    };
    match law {
        // constant power: the squares sum to 1
        1 => w.map(|v| v.max(0.0).sqrt()),
        2 => {
            let p = w.map(|v| v.max(0.0).powf(sharp.max(1.0)));
            let s: f32 = p.iter().sum();
            if s > 0.0 {
                p.map(|v| v / s)
            } else {
                w
            }
        }
        3 => {
            let mut k = 0;
            for i in 1..4 {
                if w[i] > w[k] {
                    k = i;
                }
            }
            let mut o = [0.0; 4];
            o[k] = 1.0;
            o
        }
        _ => w,
    }
}

/// Smooth value noise in −1…1 at `t` (seeded): the random walk.
fn vnoise(t: f64, seed: u32) -> f32 {
    let h = |i: i64| -> f32 {
        let mut z = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ ((seed as u64) << 32);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        (z >> 40) as f32 / (1u64 << 23) as f32 - 1.0
    };
    let i = t.floor();
    let f = (t - i) as f32;
    let s = f * f * (3.0 - 2.0 * f);
    let (a, b) = (h(i as i64), h(i as i64 + 1));
    a + (b - a) * s
}

/// The automatic motion's offset (−1…1 per axis) at phase `ph` (cycles).
pub fn motion(kind: usize, ph: f64) -> (f32, f32) {
    use std::f64::consts::TAU;
    match kind {
        1 => (((TAU * ph).cos()) as f32, ((TAU * ph).sin()) as f32),
        2 => (((TAU * ph).sin()) as f32, ((2.0 * TAU * ph).sin()) as f32),
        3 => {
            // around the square's edge, one side per quarter cycle
            let t = ph.rem_euclid(1.0) * 4.0;
            let f = (t.fract() * 2.0 - 1.0) as f32;
            match t as usize {
                0 => (f, 1.0),
                1 => (1.0, -f),
                2 => (-f, -1.0),
                _ => (-1.0, f),
            }
        }
        4 => (vnoise(ph * 4.0, 1), vnoise(ph * 4.0, 2)),
        _ => (0.0, 0.0),
    }
}

#[derive(Clone, Default)]
struct Quad {
    /// Gliding knob position and the frame it was last stepped at.
    glide: Option<(f32, f32)>,
    gl_frame: u64,
    /// This frame's offset of the position from the knobs (glide lag; the
    /// motion is `mot`).
    off: (f32, f32),
    /// The motion's phase (cycles, integrated speed) and offset.
    mot_ph: f64,
    mot: (f32, f32),
    /// Last position computed (the face shows it).
    last: (f32, f32),
}

impl Quad {
    #[inline(always)]
    fn pos(&self, x: f32, y: f32) -> (f32, f32) {
        ((x + self.off.0 + self.mot.0).clamp(0.0, 1.0), (y + self.off.1 + self.mot.1).clamp(0.0, 1.0))
    }
}

impl Kernel for Quad {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, frame: u64, p: &ParamSet) {
        let (kx, ky) = (p.0[X].value, p.0[Y].value);
        let tau = p.0[GLIDE].value.max(0.0) as f64 / 1000.0;
        let g = match self.glide {
            Some(g) if tau > 0.0 => {
                if frame != self.gl_frame {
                    // one step covering the frames passed since the last one
                    let k = frame.saturating_sub(self.gl_frame).clamp(1, 600) as f64;
                    let c = 1.0 - (-k / (std.frame_rate * tau)).exp();
                    (g.0 + (kx - g.0) * c as f32, g.1 + (ky - g.1) * c as f32)
                } else {
                    g
                }
            }
            _ => (kx, ky),
        };
        self.glide = Some(g);
        self.gl_frame = frame;
        self.off = (g.0 - kx, g.1 - ky);
    }
    fn rates(&self) -> &[usize] {
        &[SPEED]
    }
    fn phases(&mut self, _fi: u64, ph: &[f64]) {
        // (the motion's kind and size are read in `sample` / `block`)
        self.mot_ph = ph[0];
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let p = &t.p;
        let (mx, my) = motion(p[MOTION].round() as usize, self.mot_ph);
        self.mot = (mx * p[SIZE] * 0.5, my * p[SIZE] * 0.5);
        let (x, y) = self.pos(p[X], p[Y]);
        self.last = (x, y);
        let w = weights(x, y, p[LAYOUT].round() as usize, p[LAW].round() as usize, p[SHARP]);
        let i = &t.ins;
        for c in 0..3 {
            t.outs[c] = w[0] * i[c] + w[1] * i[3 + c] + w[2] * i[6 + c] + w[3] * i[9 + c];
        }
        t.outs[3..7].copy_from_slice(&w);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (mx, my) = motion(p[MOTION].round() as usize, self.mot_ph);
        self.mot = (mx * p[SIZE] * 0.5, my * p[SIZE] * 0.5);
        let (x, y) = self.pos(p[X], p[Y]);
        self.last = (x, y);
        let w = weights(x, y, p[LAYOUT].round() as usize, p[LAW].round() as usize, p[SHARP]);
        for c in 0..3 {
            let (a, b, cc, d) = (i[c], i[3 + c], i[6 + c], i[9 + c]);
            let out = &mut o[c];
            // (unpatched inputs are zeros: skipped)
            let on = [h[c], h[3 + c], h[6 + c], h[9 + c]];
            if on == [true; 4] {
                for (j, v) in out.iter_mut().enumerate() {
                    *v = w[0] * a[j] + w[1] * b[j] + w[2] * cc[j] + w[3] * d[j];
                }
            } else {
                out.fill(0.0);
                for (k, s) in [a, b, cc, d].into_iter().enumerate() {
                    if on[k] && w[k] != 0.0 {
                        for (v, &x) in out.iter_mut().zip(s) {
                            *v += w[k] * x;
                        }
                    }
                }
            }
        }
        for k in 0..4 {
            o[3 + k].fill(w[k]);
        }
    }
    fn viz(&mut self) -> Option<Viz> {
        Some(Viz::Values(vec![self.last.0, self.last.1]))
    }
}

pub fn quadfade() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "quadfade",
            Category::Mix,
            "Quad square fader: four RGB inputs (A, B, C, D) at the corners of a square — or the points of a diamond, like a vector synth's joystick — mixed by where the point is. Drag the point on the face's pad (Shift: fine) or turn / modulate X and Y (video-rate modulation works: wipes, patterns). Law: linear, equal power (no dip in the middle), sharp (the nearest input dominates) or a cut. Glide smooths knob / pad moves; Motion moves the point by itself (Speed, Size). The four weights are outputs too.",
            &INS,
            &OUTS,
            None,
        ),
        ParamSet::new(vec![
            Param::float("x", "X", 0.0, 1.0, 0.5, ""),
            Param::float("y", "Y", 0.0, 1.0, 0.5, ""),
            Param::choice("layout", "Layout", LAYOUTS, 0),
            Param::choice("law", "Law", LAWS, 0),
            Param::float("sharp", "Sharpness", 1.0, 8.0, 3.0, ""),
            Param::float("glide", "Glide", 0.0, 5000.0, 0.0, "ms"),
            Param::choice("motion", "Motion", MOTIONS, 0),
            Param::float("speed", "Motion speed", -4.0, 4.0, 0.1, "Hz"),
            Param::float("size", "Motion size", 0.0, 1.0, 0.6, ""),
        ]),
        Quad::default(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn corners_give_their_input_and_weights_sum_to_one() {
        // corners: A top left (0, 1), B top right, C bottom left, D bottom right
        assert_eq!(weights(0.0, 1.0, 0, 0, 3.0), [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(weights(1.0, 1.0, 0, 0, 3.0), [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(weights(0.0, 0.0, 0, 0, 3.0), [0.0, 0.0, 1.0, 0.0]);
        assert_eq!(weights(1.0, 0.0, 0, 0, 3.0), [0.0, 0.0, 0.0, 1.0]);
        // diamond: A left, B top, C right, D bottom
        assert_eq!(weights(0.0, 0.5, 1, 0, 3.0), [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(weights(0.5, 1.0, 1, 0, 3.0), [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(weights(1.0, 0.5, 1, 0, 3.0), [0.0, 0.0, 1.0, 0.0]);
        assert_eq!(weights(0.5, 0.0, 1, 0, 3.0), [0.0, 0.0, 0.0, 1.0]);
        for &(x, y) in &[(0.3, 0.7), (0.5, 0.5), (0.9, 0.1)] {
            for layout in 0..2 {
                let s: f32 = weights(x, y, layout, 0, 3.0).iter().sum();
                assert!((s - 1.0).abs() < 1e-6);
                let s: f32 = weights(x, y, layout, 2, 3.0).iter().sum();
                assert!((s - 1.0).abs() < 1e-6);
                let s: f32 = weights(x, y, layout, 1, 3.0).iter().map(|w| w * w).sum();
                assert!((s - 1.0).abs() < 1e-5, "equal power");
            }
        }
        // centre: all four equally (linear)
        assert_eq!(weights(0.5, 0.5, 0, 0, 3.0), [0.25; 4]);
    }

    #[test]
    fn block_and_sample_paths_agree() {
        use crate::patch::Io;
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let mut m = quadfade();
        m.params_mut().set("x", 0.2);
        m.params_mut().set("y", 0.65);
        m.reset(&std);
        let n = 4 * r.spl;
        let ins_v: Vec<Vec<f32>> = (0..12).map(|k| (0..n).map(|j| ((j * (k + 3)) % 17) as f32 / 17.0).collect()).collect();
        let ins: Vec<Option<&[f32]>> = ins_v.iter().map(|v| Some(&v[..])).collect();
        let mut outs = vec![vec![0.0f32; n]; 7];
        let pm = Vec::new();
        let mut audio = (Vec::new(), Vec::new());
        let used = [true; 7];
        let mut io = Io { std: &std, r: &r, abs: 0, frame: 0, n, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
        drop(io);
        let w = weights(0.2, 0.65, 0, 0, 3.0);
        for j in [0, 7, n - 1] {
            let want = w[0] * ins_v[1][j] + w[1] * ins_v[4][j] + w[2] * ins_v[7][j] + w[3] * ins_v[10][j];
            assert!((outs[1][j] - want).abs() < 1e-6);
        }
        assert_eq!(outs[3][5], w[0]);
    }
}
