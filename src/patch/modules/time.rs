//! Time modules: frame stores that work across frames.
//!
//! * **Stop motion** — holds a captured frame (or field) for a number of
//!   frames, then grabs a new one: the stepped, low-frame-rate look of stop-
//!   motion animation (optionally irregular, or triggered by a signal).
//! * **Motion blur** — mixes each raster position with the same position in
//!   earlier frames: an exponential trail, or the average of the last N
//!   frames (a shutter-like blur).
//!
//! Both keep one value per raster sample, so they work on any signal
//! (picture R, G, B or composite). Note for composite: the NTSC colour
//! subcarrier inverts from frame to frame, so holding or averaging whole
//! composite frames shifts or cancels the colour (as a cheap frame store
//! would); feed RGB for clean results, or keep sync + blanking protected.

use super::{desc, hash01, Blk, Kernel, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;

const IN3T: [crate::patch::Port; 4] = [port("r", "In 1 (R)"), port("g", "In 2 (G)"), port("b", "In 3 (B)"), port("trig", "Trigger")];
const IN3: [crate::patch::Port; 3] = [port("r", "In 1 (R)"), port("g", "In 2 (G)"), port("b", "In 3 (B)")];
const OUT3: [crate::patch::Port; 3] = [port("r", "Out 1 (R)"), port("g", "Out 2 (G)"), port("b", "Out 3 (B)")];

// ---------------------------------------------------------------------------
// Stop motion
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct StopMotion {
    store: [Vec<f32>; 3],
    flen: usize,
    /// Period (frame or field number) of the last sample seen.
    period: u64,
    /// The current period is being captured (outputs follow the input).
    capturing: bool,
    /// Periods left before the next capture.
    left: u32,
    /// A trigger rising edge arrived (capture at the next period start).
    armed: bool,
    trig_prev: f32,
    /// Captures so far (seeds the irregular hold lengths).
    count: u64,
}

impl StopMotion {
    fn new() -> Self {
        StopMotion { store: Default::default(), flen: 0, period: u64::MAX, capturing: true, left: 0, armed: false, trig_prev: 0.0, count: 0 }
    }

    /// One sample at frame position `pos` (period id `per`). `p` = hold
    /// (periods), unit, jitter, freeze. `trig` = trigger input if patched.
    #[inline(always)]
    fn step(&mut self, per: u64, pos: usize, x: [f32; 3], trig: Option<f32>, p: &[f32]) -> [f32; 3] {
        self.period_start(per, trig.is_some(), p);
        if let Some(t) = trig {
            if self.trig_prev < 0.5 && t >= 0.5 {
                self.armed = true;
            }
            self.trig_prev = t;
        }
        if self.capturing {
            for c in 0..3 {
                self.store[c][pos] = x[c];
            }
            x
        } else {
            [self.store[0][pos], self.store[1][pos], self.store[2][pos]]
        }
    }

    /// (v0.8.158) `step`'s first part: a sample of a new period (`per` ≠ the last one) captures
    /// it or keeps holding. `triggered`: the Trigger input is patched.
    #[inline(always)]
    fn period_start(&mut self, per: u64, triggered: bool, p: &[f32]) {
        if per != self.period {
            // a new frame / field starts: capture it or keep holding
            self.period = per;
            let freeze = p[3] >= 0.5;
            let cap = if freeze {
                self.count == 0
            } else if triggered {
                std::mem::take(&mut self.armed)
            } else if self.left == 0 {
                true
            } else {
                self.left -= 1;
                false
            };
            if cap {
                self.count += 1;
                // next hold: base length plus a random extra (jitter)
                let hold = p[0].round().max(1.0);
                let extra = (hash01(self.count.wrapping_mul(0x9E37_79B9_7F4A_7C15)) * p[2].clamp(0.0, 1.0) * hold).floor();
                self.left = (hold + extra) as u32 - 1;
            }
            self.capturing = cap;
        }
    }

    /// Period id of a stream sample: frame number, or field number.
    #[inline(always)]
    fn period_of(r: &Raster, abs: u64, line: usize, fields: bool) -> u64 {
        Self::period_in(r, abs / r.frame_len as u64, line, fields)
    }

    /// (v0.8.158) Period id of a sample of stream frame `f` (`abs / frame_len`) on `line`.
    #[inline(always)]
    fn period_in(r: &Raster, f: u64, line: usize, fields: bool) -> u64 {
        if fields {
            let id = 2 * f + r.field_of_line[line] as u64;
            // in 525 the second field runs over the frame boundary: its last
            // lines (frame lines 1–3) belong to the previous frame's field
            if r.field_first[line] > line {
                id.saturating_sub(2)
            } else {
                id
            }
        } else {
            f
        }
    }
}

impl Kernel for StopMotion {
    fn begin(&mut self, _std: &Standard, r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        if self.flen != r.frame_len {
            self.flen = r.frame_len;
            for s in self.store.iter_mut() {
                *s = vec![0.0; r.frame_len];
            }
        }
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let per = Self::period_of(r, t.abs, t.line, t.p[1] >= 0.5);
        let trig = if t.has_in[3] { Some(t.ins[3]) } else { None };
        let o = self.step(per, t.line * r.spl + t.x, [t.ins[0], t.ins[1], t.ins[2]], trig, &t.p);
        t.outs[..3].copy_from_slice(&o);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    /// (v0.8.158) By stretches on one line within one stream frame (the stream frame number
    /// found once per stretch, from `abs`, not divided out per sample; the field once per
    /// line): a stretch has one period, so only its first sample can start one
    /// (`period_start`); then its trigger levels are noted in order and its samples copied —
    /// the input into the store and out (capturing) or the store out (holding), as `step` does
    /// sample by sample (the trigger's arming acts only at a period start). The same values.
    fn block(&mut self, b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let fields = p[1] >= 0.5;
        let n = o[0].len();
        let [o0, o1, o2] = o else { return };
        let (spl, flen) = (b.r.spl, b.r.frame_len);
        let fl = flen as u64;
        let (mut line, mut x) = b.lx;
        let mut j = 0;
        while j < n {
            let abs = b.abs + j as u64;
            let f = abs / fl;
            // to the line's end, the stream frame's end or the block's
            let run = (spl - x).min(((f + 1) * fl - abs) as usize).min(n - j);
            self.period_start(Self::period_in(b.r, f, line, fields), h[3], p);
            if h[3] {
                for &t in &i[3][j..j + run] {
                    if self.trig_prev < 0.5 && t >= 0.5 {
                        self.armed = true;
                    }
                    self.trig_prev = t;
                }
            }
            let pos = line * spl + x;
            for (c, out) in [&mut **o0, &mut **o1, &mut **o2].into_iter().enumerate() {
                let (st, out) = (&mut self.store[c][pos..pos + run], &mut out[j..j + run]);
                if self.capturing {
                    st.copy_from_slice(&i[c][j..j + run]);
                    out.copy_from_slice(&i[c][j..j + run]);
                } else {
                    out.copy_from_slice(st);
                }
            }
            j += run;
            x += run;
            if x == spl {
                x = 0;
                line += 1;
                if line * spl >= flen {
                    line = 0;
                }
            }
        }
    }
    fn reset(&mut self, _std: &Standard) {
        *self = StopMotion::new();
    }
}

pub fn stop_motion() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "stopmotion",
            Category::Time,
            "Stop motion: grabs a frame (or field) and holds it for N frames, then grabs the next — the stepped look of animation shot on twos / threes. Irregular adds random extra hold (hand-made timing); a Trigger input grabs on each rising edge instead; Freeze holds the first grab.",
            &IN3T,
            &OUT3,
            Some(0),
        ),
        ParamSet::new(vec![
            Param::int("hold", "Hold", 1, 60, 3),
            Param::choice("unit", "Unit", &["Frames", "Fields"], 0),
            Param::float("jitter", "Irregular", 0.0, 1.0, 0.0, ""),
            Param::toggle("freeze", "Freeze", false),
        ]),
        StopMotion::new(),
    ))
}

// ---------------------------------------------------------------------------
// Motion blur
// ---------------------------------------------------------------------------

const MB_MAX: usize = 8;

#[derive(Clone)]
struct MotionBlur {
    flen: usize,
    /// Trail memory per channel (one frame).
    mem: [Vec<f32>; 3],
    /// Last MB_MAX input frames per channel (ring by frame number).
    ring: [Vec<Vec<f32>>; 3],
}

impl MotionBlur {
    fn new() -> Self {
        MotionBlur { flen: 0, mem: Default::default(), ring: Default::default() }
    }

    /// One sample of channel c at frame position pos in stream frame f.
    #[allow(clippy::too_many_arguments)]
    #[inline(always)]
    fn step(&mut self, c: usize, f: u64, pos: usize, x: f32, mode: usize, k: f32, n: usize, mix: f32) -> f32 {
        let y = if mode == 0 {
            // exponential trail: y = x + k · (y_prev − x)
            let m = &mut self.mem[c][pos];
            let y = x + k * (*m - x);
            // a non-finite value would stay in the memory for good
            *m = if y.is_finite() { y } else { 0.0 };
            y
        } else {
            // average of this frame and the n − 1 before it
            let ring = &mut self.ring[c];
            ring[(f % MB_MAX as u64) as usize][pos] = x;
            let mut s = x;
            for d in 1..n as u64 {
                s += ring[((f + MB_MAX as u64 - d) % MB_MAX as u64) as usize][pos];
            }
            s / n as f32
        };
        x + mix * (y - x)
    }

    fn ensure(&mut self, flen: usize, mode: usize) {
        if self.flen != flen {
            self.flen = flen;
            self.mem = Default::default();
            self.ring = Default::default();
        }
        // buffers are allocated for the mode in use only
        if mode == 0 && self.mem[0].len() != flen {
            for m in self.mem.iter_mut() {
                *m = vec![0.0; flen];
            }
        }
        if mode == 1 && self.ring[0].len() != MB_MAX {
            for r in self.ring.iter_mut() {
                *r = vec![vec![0.0; flen]; MB_MAX];
            }
        }
    }
}

/// Motion blur settings from parameter values.
#[inline(always)]
fn mb_params(p: &[f32]) -> (usize, f32, usize, f32) {
    (p[0].round() as usize, p[1].clamp(0.0, 0.995), (p[2].round() as usize).clamp(2, MB_MAX), p[3])
}

impl Kernel for MotionBlur {
    fn begin(&mut self, _std: &Standard, r: &Raster, _abs: u64, _frame: u64, p: &ParamSet) {
        self.ensure(r.frame_len, p.0[0].value.round() as usize);
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let (mode, k, n, mix) = mb_params(&t.p);
        self.ensure(r.frame_len, mode);
        let f = t.abs / r.frame_len as u64;
        let pos = t.line * r.spl + t.x;
        for c in 0..3 {
            t.outs[c] = if t.has_in[c] { self.step(c, f, pos, t.ins[c], mode, k, n, mix) } else { 0.0 };
        }
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (mode, k, n, mix) = mb_params(p);
        let flen = b.r.frame_len;
        self.ensure(flen, mode);
        let len = o[0].len();
        // runs that stay inside one stream frame (contiguous positions)
        let mut j = 0;
        while j < len {
            let abs = b.abs + j as u64;
            let pos = ((b.pos + j) % flen) as usize;
            let run = (flen - pos).min(len - j);
            let f = abs / flen as u64;
            for c in 0..3 {
                let out = &mut o[c][j..j + run];
                if !h[c] {
                    out.fill(0.0);
                    continue;
                }
                let x = &i[c][j..j + run];
                for q in 0..run {
                    out[q] = self.step(c, f, pos + q, x[q], mode, k, n, mix);
                }
            }
            j += run;
        }
    }
    fn reset(&mut self, _std: &Standard) {
        *self = MotionBlur::new();
    }
}

pub fn motion_blur() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "motionblur",
            Category::Time,
            "Motion blur across frames: Trail = each position keeps a fading memory of earlier frames (amount = how long it lingers); Average = the mean of the last N frames, like a long shutter. Mix = dry / wet.",
            &IN3,
            &OUT3,
            Some(0),
        ),
        ParamSet::new(vec![
            Param::choice("mode", "Mode", &["Trail", "Average of N frames"], 0),
            Param::float("amount", "Trail amount", 0.0, 0.995, 0.7, ""),
            Param::int("frames", "Frames (average)", 2, MB_MAX as i32, 3),
            Param::float("mix", "Mix", 0.0, 1.0, 1.0, ""),
        ]),
        MotionBlur::new(),
    ))
}
