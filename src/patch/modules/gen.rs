//! Generators: sync / ramp generator, oscillator, LFO, noise, shape,
//! waveform and polarizer generators (pictures), constant. They run on the
//! raster: the Oscillator's Lock decides whether its pattern restarts with
//! every line (H), every field (V), both (diagonal), or runs free (drifts /
//! rolls through the picture).

use super::{desc, Blk, fract, hash01, Kernel, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use crate::stages::filt::cos2pi;

/// Bipolar waveform (−1…1) at phase u ∈ [0, 1).
#[inline(always)]
fn wave(kind: usize, u: f64, pw: f32) -> f32 {
    let u = u as f32;
    match kind {
        0 => cos2pi(u - 0.25),               // sine
        1 => 1.0 - 4.0 * (u - 0.5).abs(),   // triangle
        2 => 2.0 * u - 1.0,                 // saw up
        3 => 1.0 - 2.0 * u,                 // saw down
        _ => if u < pw { 1.0 } else { -1.0 }, // square / pulse
    }
}

const WAVES: &[&str] = &["Sine", "Triangle", "Saw up", "Saw down", "Square / pulse"];
const LOCKS: &[&str] = &["Free", "H (every line)", "V (every field)", "H + V (diagonal)", "H − V (diagonal)"];

/// (v0.8.137) What the H sync / V sync outputs of the Sync / ramp generator
/// and the Sync splitter are: gates rising from 0 to +1 V (as a video synth's
/// sync generator gives them for triggering — LZX Cadet I: "positive-going
/// pulse, 0-1V DC" — the patch's gate convention), or sync pulses falling
/// from 0 V to the standard's sync level (as a studio sync generator's pulse
/// outputs, negative-going, at the level of video sync): below a picture's
/// black, so mixed into a picture they are sync a TV locks to. (Owner: "if I
/// combine their H and V sync in a blender and then blend that with a circle
/// from the shapes module it's never well V or H synced at all": positive
/// gates mixed in go up toward white, and a TV slices sync below black.)
pub const SYNC_PULSES: &[&str] = &["Gates (0 / +1 V)", "Sync pulses (below black)"];

// ---------------------------------------------------------------------------
// Sync / ramp generator
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct SyncGen {
    /// Sync-separator outputs of the ideal raster per frame sample (bit 0 H
    /// sync, 1 V sync, 2 field, 3 burst gate) — the same separator logic as
    /// the Sync splitter's, run on the standard's composite sync (`csync`)
    /// sliced at half its depth: an ideal, undelayed separator.
    sep: std::sync::Arc<Vec<u8>>,
    /// (v0.8.137) The standard's composite sync at video level per frame
    /// sample (`syncsep::csync_table`): the Comp. sync output.
    csync: std::sync::Arc<Vec<f32>>,
    /// The standard's sync level (V, negative): the depth of the H / V sync
    /// pulses set to "Sync pulses".
    sync_lv: f32,
    /// (v0.8.158) The outputs taken (`outputs_used`; all when not told): the block path writes
    /// only those (an output nobody takes is not read). The 1-sample loop path (`sample`)
    /// writes all ten whatever this says.
    used: [bool; 10],
}

/// (v0.8.158) The Ramp output at (line, x) — `syncgen_at`'s first value, alone (the same
/// operations), for the block path when the other outputs are not all taken.
#[inline(always)]
fn syncgen_ramp(r: &Raster, line: usize, x: usize, mode: usize, rep: f64, ph: f64, inv: bool) -> f32 {
    let h = r.x_of(x) as f64;
    let v = r.y_of_line[line] as f64;
    let base = match mode {
        0 => h,
        1 => v,
        2 => 0.5 * (h + v),
        3 => 1.0 - 0.5 * (h + v),
        4 => (((h - 0.5) * 4.0 / 3.0).powi(2) + (v - 0.5).powi(2)).sqrt() * 1.2,
        _ => (((h - 0.5) * 4.0 / 3.0).abs() + (v - 0.5).abs()) * 1.2,
    };
    let mut ramp = fract(base * rep + ph) as f32;
    if inv {
        ramp = 1.0 - ramp;
    }
    ramp
}

/// Sync / ramp generator outputs at (line, x). `lv`: the H / V sync pulses'
/// height (1 = gates 0 → +1 V; the standard's sync level, negative = sync
/// pulses below black).
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn syncgen_at(r: &Raster, sep: &[u8], csync: &[f32], line: usize, x: usize, mode: usize, rep: f64, ph: f64, inv: bool, lv: f32) -> [f32; 10] {
    let h = r.x_of(x) as f64;
    let v = r.y_of_line[line] as f64;
    // ((v0.8.158) the ramp in its own function, shared with the block path's single outputs)
    let ramp = syncgen_ramp(r, line, x, mode, rep, ph, inv);
    let pos = line * r.spl + x;
    let s = sep.get(pos).copied().unwrap_or(0);
    [
        ramp,
        h as f32,
        v as f32,
        if r.blank[pos] == 0 { 1.0 } else { 0.0 },
        r.sync[pos] as f32,
        r.field_of_line[line] as f32,
        (s & 1) as f32 * lv,
        ((s >> 1) & 1) as f32 * lv,
        ((s >> 3) & 1) as f32,
        csync.get(pos).copied().unwrap_or(0.0),
    ]
}

impl Kernel for SyncGen {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn reset(&mut self, std: &Standard) {
        // standards with the same frame length differ in burst and sync timing
        self.sep = std::sync::Arc::new(Vec::new());
        self.csync = std::sync::Arc::new(Vec::new());
        self.sync_lv = std.v_sync as f32;
    }
    fn begin(&mut self, std: &Standard, r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        if self.csync.len() != r.frame_len || self.sep.len() != r.frame_len {
            let cs = super::syncsep::csync_table(std);
            // the separator on the composite sync sliced at half its depth:
            // its H edges at 0H, as a separator gives them for a clean
            // signal (before v0.8.137 it ran on the raster's sync gate, a
            // window 2 × the rise time wider than the pulses: its H sync and
            // burst gate came 0.28 µs early — 4 pixels, seen once H / V sync
            // can be a picture's sync)
            let half = 0.5 * std.v_sync as f32;
            let gate: Vec<u8> = cs.iter().map(|&v| (v < half) as u8).collect();
            self.sep = std::sync::Arc::new(super::syncsep::raster_table(std, &gate));
            self.csync = std::sync::Arc::new(cs);
        }
        self.sync_lv = std.v_sync as f32;
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let (mode, rep, ph, inv) = (t.p[0].round() as usize, t.p[1] as f64, t.p[2] as f64, t.p[3] >= 0.5);
        let lv = if t.p[4] >= 0.5 { self.sync_lv } else { 1.0 };
        let o = syncgen_at(r, &self.sep, &self.csync, t.line, t.x, mode, rep, ph, inv, lv);
        t.outs[..10].copy_from_slice(&o);
    }
    fn outputs_used(&mut self, used: &[bool]) {
        self.used = std::array::from_fn(|k| used.get(k).copied().unwrap_or(true));
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], _i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (mode, rep, ph, inv) = (p[0].round() as usize, p[1] as f64, p[2] as f64, p[3] >= 0.5);
        let lv = if p[4] >= 0.5 { self.sync_lv } else { 1.0 };
        let n = o[0].len();
        let (sep, csync) = (self.sep.clone(), self.csync.clone());
        if self.used.iter().all(|&u| u) {
            b.each(n, |j, line, x| {
                let v = syncgen_at(b.r, &sep, &csync, line, x, mode, rep, ph, inv, lv);
                for (k, out) in o.iter_mut().enumerate().take(10) {
                    out[j] = v[k];
                }
            });
            return;
        }
        // (v0.8.158) Not every output taken: each taken one in its own pass, with the
        // expression `syncgen_at` gives it (the ramp's `fract` only when Ramp is taken), the
        // others not written (nobody reads them). The same values at the same positions.
        let r = b.r;
        for (k, out) in o.iter_mut().enumerate().take(10) {
            if !self.used[k] {
                continue;
            }
            let out = &mut out[..n];
            let at = |line: usize, x: usize| line * r.spl + x;
            match k {
                0 => b.each(n, |j, line, x| out[j] = syncgen_ramp(r, line, x, mode, rep, ph, inv)),
                1 => b.each(n, |j, _, x| out[j] = r.x_of(x) as f64 as f32),
                2 => b.each(n, |j, line, _| out[j] = r.y_of_line[line] as f64 as f32),
                3 => b.each(n, |j, line, x| out[j] = if r.blank[at(line, x)] == 0 { 1.0 } else { 0.0 }),
                4 => b.each(n, |j, line, x| out[j] = r.sync[at(line, x)] as f32),
                5 => b.each(n, |j, line, _| out[j] = r.field_of_line[line] as f32),
                6 => b.each(n, |j, line, x| out[j] = (sep.get(at(line, x)).copied().unwrap_or(0) & 1) as f32 * lv),
                7 => b.each(n, |j, line, x| out[j] = ((sep.get(at(line, x)).copied().unwrap_or(0) >> 1) & 1) as f32 * lv),
                8 => b.each(n, |j, line, x| out[j] = ((sep.get(at(line, x)).copied().unwrap_or(0) >> 3) & 1) as f32),
                _ => b.each(n, |j, line, x| out[j] = csync.get(at(line, x)).copied().unwrap_or(0.0)),
            }
        }
    }
}

pub fn syncgen() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "syncgen",
            Category::Generator,
            "Raster timing as signals: a ramp (H, V, diagonal, radial…) repeated N times, the plain H and V ramps (0…1 across the picture), the active-picture gate, the composite sync gate, the field (0/1), and — as from a sync separator — H sync (one pulse per line), V sync (the vertical sync interval) and the burst gate. Comp. sync: the composite sync a sync generator gives for a picture (video level: 0 V blanking, tips at −40 IRE / −300 mV, equalising pulses and serrations, the standard's edges) — blend or add a generated picture with it and a TV locks to it. H / V sync: gates from 0 to +1 V (triggers: an Oscillator's sync inputs, S&H…), or sync pulses from 0 V down to the sync level, below black — mixed into a picture they are its sync (no equalising pulses or serrations: Comp. sync is the proper one).",
            &[],
            &[
                port("ramp", "Ramp"),
                port("h", "H ramp"),
                port("v", "V ramp"),
                port("active", "Active gate"),
                port("sync", "Sync gate"),
                port("field", "Field"),
                port("hsync", "H sync"),
                port("vsync", "V sync"),
                port("burst", "Burst gate"),
                port("csync", "Comp. sync"),
            ],
            None,
        ),
        ParamSet::new(vec![
            Param::choice("mode", "Ramp", &["H", "V", "H + V", "−(H + V)", "Radial", "Diamond"], 2),
            Param::log("rep", "Repeat", 0.1, 64.0, 1.0, "×"),
            Param::float("phase", "Phase", 0.0, 1.0, 0.0, ""),
            Param::toggle("inv", "Invert", false),
            Param::choice("pulses", "H / V sync", SYNC_PULSES, 0),
        ]),
        SyncGen { sep: std::sync::Arc::new(Vec::new()), csync: std::sync::Arc::new(Vec::new()), sync_lv: -0.3, used: [true; 10] },
    ))
}

// ---------------------------------------------------------------------------
// Oscillator
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Osc {
    inv_fs: f64,
    phase: f64,
    sync_prev: f32,
    /// V sync input: last value, and lines (H sync edges) counted since it.
    vsync_prev: f32,
    count: f64,
}

/// Oscillator settings (from the parameter values).
#[derive(Clone, Copy)]
struct OscC {
    kind: usize,
    freq: f64,
    lock: usize,
    slant: f64,
    ph0: f64,
    pw: f32,
    amp: f32,
    off: f32,
    fm_amt: f64,
    pm_amt: f64,
    /// Hard sync on video sync pulses (falling through −0.1 V) instead of a
    /// gate (rising through +0.5 V).
    sync_video: bool,
}

impl OscC {
    #[inline(always)]
    fn new(p: &[f32]) -> Self {
        OscC {
            kind: p[0].round() as usize,
            freq: p[1] as f64,
            lock: p[2].round() as usize,
            slant: p[3] as f64,
            ph0: p[4] as f64,
            pw: p[5],
            amp: p[6],
            off: p[7],
            fm_amt: p[8] as f64,
            pm_amt: p[9] as f64,
            sync_video: p[10] >= 0.5,
        }
    }
}

/// (v0.8.158) The oscillator's next phase from `np` = phase + step (`Osc::step`'s wrap, shared
/// with the block path's first pass).
#[inline(always)]
fn osc_wrap(np: f64) -> f64 {
    if (0.0..1.0).contains(&np) {
        np
    } else if np.is_finite() {
        fract(np)
    } else {
        // a non-finite FM input must not stop the oscillator for good
        0.0
    }
}

/// (v0.8.158) Samples per pass of the two-pass block paths (Oscillator, LFO): the phases of a
/// chunk are stored in order, then its waveform is made from them (on the stack: 4 KB).
const PH_CHUNK: usize = 256;

impl Osc {
    /// (v0.8.158) The raster lock's restart at a line's first sample (x = 0), from `step`.
    #[inline(always)]
    fn line_start(&mut self, c: &OscC, r: &Raster, line: usize) {
        // H ± V: the vertical position of the line on the screen, in
        // field lines (the two fields' lines interleave by half a step),
        // so the diagonal runs straight through both fields
        let lf = r.y_of_line[line] as f64 * r.height as f64 * 0.5;
        match c.lock {
            1 => self.phase = 0.0,
            2 if line == r.field_first[line] => self.phase = 0.0,
            3 => self.phase = fract(c.slant * lf),
            4 => self.phase = fract(-c.slant * lf),
            _ => {}
        }
    }
    /// One sample: (out, inverted). `sync` = the hard-sync input if patched.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn step(&mut self, c: &OscC, r: &Raster, line: usize, x: usize, fm: f32, pm: f32, sync: Option<f32>, vsync: Option<f32>) -> (f32, f32) {
        // phase restarts (raster lock, hard sync input)
        if x == 0 {
            self.line_start(c, r, line);
        }
        // external V sync (a gate): restart, and count lines from here
        if let Some(v) = vsync {
            if self.vsync_prev < 0.5 && v >= 0.5 {
                self.phase = 0.0;
                self.count = 0.0;
            }
            self.vsync_prev = v;
        }
        if let Some(s) = sync {
            let edge = if c.sync_video {
                // leading edge of a sync pulse (composite, or the Sync splitter's Sync output)
                self.sync_prev >= -0.1 && s < -0.1
            } else {
                // a gate / logic signal (e.g. the Sync splitter's Sync gate)
                self.sync_prev < 0.5 && s >= 0.5
            };
            if edge {
                // external H sync: restart the line; with an H ± V lock the
                // start moves by the slant per line counted since V sync
                self.phase = match c.lock {
                    3 => fract(c.slant * self.count),
                    4 => fract(-c.slant * self.count),
                    _ => 0.0,
                };
                self.count += 1.0;
            }
            self.sync_prev = s;
        }
        let u = fract(self.phase + c.ph0 + c.pm_amt * pm as f64);
        let w = wave(c.kind, u, c.pw);
        let f = c.freq + c.fm_amt * fm as f64;
        let np = self.phase + f * self.inv_fs;
        self.phase = osc_wrap(np);
        (c.off + 0.5 * c.amp * w, c.off - 0.5 * c.amp * w)
    }
    /// (v0.8.158) The block without sync inputs, in two passes per chunk: (1) the phase in
    /// order — the lock's restart once per line, FM, the wrap — each sample's phase stored as
    /// `step` reads it; (2) the waveform from the stored phases (PM, wave, offset and
    /// amplitude), the wave's kind fixed for the loop (`K`), which vectorises. The same
    /// operations in the same order as `step` per sample, so the same bits.
    #[allow(clippy::too_many_arguments)]
    fn block_free<const K: usize>(&mut self, c: &OscC, b: &Blk, fm: &[f32], pm: &[f32], o0: &mut [f32], o1: &mut [f32]) {
        let (spl, flen) = (b.r.spl, b.r.frame_len);
        let (mut line, mut x) = b.lx;
        let n = o0.len();
        let mut ph = [0.0f64; PH_CHUNK];
        let mut j0 = 0;
        while j0 < n {
            let m = PH_CHUNK.min(n - j0);
            // pass 1: line by line (a line's first sample restarts as the lock says)
            let mut q = 0;
            while q < m {
                let seg = (spl - x).min(m - q);
                if x == 0 {
                    self.line_start(c, b.r, line);
                }
                let mut phase = self.phase;
                for s in q..q + seg {
                    ph[s] = phase;
                    let f = c.freq + c.fm_amt * fm[j0 + s] as f64;
                    phase = osc_wrap(phase + f * self.inv_fs);
                }
                self.phase = phase;
                q += seg;
                x += seg;
                if x == spl {
                    x = 0;
                    line += 1;
                    if line * spl >= flen {
                        line = 0;
                    }
                }
            }
            // pass 2: the waveform
            let (a0, a1, pmc) = (&mut o0[j0..j0 + m], &mut o1[j0..j0 + m], &pm[j0..j0 + m]);
            for s in 0..m {
                let u = fract(ph[s] + c.ph0 + c.pm_amt * pmc[s] as f64);
                let w = wave(K, u, c.pw);
                a0[s] = c.off + 0.5 * c.amp * w;
                a1[s] = c.off - 0.5 * c.amp * w;
            }
            j0 += m;
        }
    }
}

impl Kernel for Osc {
    /// Line-locked modes (H, H ± V) restart the phase on every line, so
    /// lines are independent unless a sync input (H or V) is patched or the
    /// lock itself is modulated.
    fn line_parallel(&self, p: &ParamSet, h: &[bool], m: &[usize]) -> bool {
        matches!(p.0[2].value.round() as usize, 1 | 3 | 4) && !h.get(2).copied().unwrap_or(false) && !h.get(3).copied().unwrap_or(false) && !m.contains(&2)
    }
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        self.inv_fs = 1.0 / std.fs;
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let c = OscC::new(&t.p);
        let sync = if t.has_in[2] { Some(t.ins[2]) } else { None };
        let vsync = if t.has_in[3] { Some(t.ins[3]) } else { None };
        let (a, b) = self.step(&c, r, t.line, t.x, t.ins[0], t.ins[1], sync, vsync);
        t.outs[0] = a;
        t.outs[1] = b;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let c = OscC::new(p);
        let (fm, pm, sy, hs) = (i[0], i[1], i[2], h[2]);
        let (vy, vs) = (i[3], h[3]);
        let (o0, o1) = o.split_at_mut(1);
        let (o0, o1) = (&mut *o0[0], &mut *o1[0]);
        if !hs && !vs {
            // (v0.8.158) no sync input: the two-pass path, the wave's kind fixed per loop
            // (`wave` takes any kind past 3 as the square, as kind 4)
            match c.kind {
                0 => self.block_free::<0>(&c, b, fm, pm, o0, o1),
                1 => self.block_free::<1>(&c, b, fm, pm, o0, o1),
                2 => self.block_free::<2>(&c, b, fm, pm, o0, o1),
                3 => self.block_free::<3>(&c, b, fm, pm, o0, o1),
                _ => self.block_free::<4>(&c, b, fm, pm, o0, o1),
            }
            return;
        }
        b.each(o0.len(), |j, line, x| {
            let (a, bb) = self.step(&c, b.r, line, x, fm[j], pm[j], if hs { Some(sy[j]) } else { None }, if vs { Some(vy[j]) } else { None });
            o0[j] = a;
            o1[j] = bb;
        });
    }
    fn reset(&mut self, std: &Standard) {
        self.inv_fs = 1.0 / std.fs;
        self.phase = 0.0;
        self.sync_prev = 0.0;
        self.vsync_prev = 0.0;
        self.count = 0.0;
    }
}

pub fn osc() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "osc",
            Category::Generator,
            "Video-rate waveform generator. Lock: H restarts the wave on every line (vertical bars), V on every field, H ± V shifts each line by the slant (diagonals), Free drifts. Inputs: linear FM (Hz/V), phase mod (cycles/V), H sync (hard sync: restarts the line; a gate rising through +0.5 V such as the Sync splitter's H sync, or — setting — a video sync pulse falling through −0.1 V: composite or the Sync splitter's Sync output) and V sync (a gate: restarts the field and the line count — with an H ± V lock the line starts follow the slant counted from it, so diagonals lock to an external source). The frequency jack is exponential FM. Its output has no sync: send it through an Encoder (or mix sync back in) before a TV.",
            &[port("fm", "FM"), port("pm", "PM"), port("sync", "H sync"), port("vsync", "V sync")],
            &[port("out", "Out"), port("inv", "Inverted")],
            None,
        ),
        ParamSet::new(vec![
            Param::choice("wave", "Wave", WAVES, 0),
            Param::log("freq", "Frequency", 1.0, 7.0e6, 150.0e3, "Hz"),
            Param::choice("lock", "Lock", LOCKS, 1),
            Param::float("slant", "Slant", -1.0, 1.0, 0.1, "cyc/line"),
            Param::float("phase", "Phase", 0.0, 1.0, 0.0, ""),
            Param::float("pw", "Pulse width", 0.02, 0.98, 0.5, ""),
            Param::float("amp", "Amplitude", 0.0, 2.0, 1.0, "V"),
            Param::float("offset", "Offset", -1.0, 1.5, 0.5, "V"),
            Param::float("fm_amt", "FM depth", 0.0, 2.0e6, 0.0, "Hz/V"),
            Param::float("pm_amt", "PM depth", 0.0, 4.0, 0.25, "cyc/V"),
            Param::choice("sync_in", "Sync input reacts to", &["Gate: rising through +0.5 V", "Video sync: falling through −0.1 V"], 0),
        ]),
        Osc { inv_fs: 1.0 / 14.3e6, phase: 0.0, sync_prev: 0.0, vsync_prev: 0.0, count: 0.0 },
    ))
}

// ---------------------------------------------------------------------------
// LFO
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Lfo {
    fs: f64,
    phase: f64,
    cycle: u64,
    reset_prev: f32,
}

/// (v0.8.158) The LFO's wave (−1…1) at phase `u` in cycle `cycle` (`Lfo::step`'s, shared with
/// the block path's second pass).
#[inline(always)]
fn lfo_wave(kind: usize, cycle: u64, u: f64) -> f32 {
    match kind {
        5 => 2.0 * hash01(cycle.wrapping_mul(0x9E37_79B9)) - 1.0,
        6 => {
            let a = 2.0 * hash01(cycle.wrapping_mul(0x9E37_79B9)) - 1.0;
            let b = 2.0 * hash01((cycle + 1).wrapping_mul(0x9E37_79B9)) - 1.0;
            let s = (0.5 - 0.5 * cos2pi(0.5 * u as f32)) as f32;
            a + (b - a) * s
        }
        k => wave(k, u, 0.5),
    }
}

impl Lfo {
    /// (v0.8.158) The restart at a field's / frame's first sample (`step`'s test).
    #[inline(always)]
    fn restarts(r: &Raster, line: usize, x: usize, retrig: usize) -> bool {
        x == 0 && line == r.field_first[line] && (retrig == 1 || (retrig == 2 && r.field_of_line[line] == 0))
    }
    /// One sample. `reset` = the reset input if patched.
    #[allow(clippy::too_many_arguments)]
    #[inline(always)]
    fn step(&mut self, r: &Raster, line: usize, x: usize, p: &[f32], reset: Option<f32>) -> f32 {
        let (kind, rate, amp, off, ph0, retrig) = (p[0].round() as usize, p[1] as f64, p[2], p[3], p[4] as f64, p[5].round() as usize);
        if Self::restarts(r, line, x, retrig) {
            self.phase = 0.0;
        }
        if let Some(s) = reset {
            if self.reset_prev < 0.5 && s >= 0.5 {
                self.phase = 0.0;
            }
            self.reset_prev = s;
        }
        let u = fract(self.phase + ph0);
        let w = lfo_wave(kind, self.cycle, u);
        let np = self.phase + rate * (1.0 / self.fs);
        if np >= 1.0 {
            self.cycle += 1;
            self.phase = fract(np);
        } else {
            self.phase = np;
        }
        off + amp * w
    }
    /// (v0.8.158) The block in two passes per chunk: (1) the phase in order — the restart
    /// tested once per line, the reset input if patched, the step and wrap — each sample's
    /// phase and cycle stored as `step` reads them; (2) `off + amp · wave` from the stored
    /// values, the kind fixed for the loop (`K`), which vectorises. The same operations in
    /// the same order as `step` per sample (the step `rate · (1 / fs)` is the same value for
    /// every sample of a block), so the same bits.
    fn block_k<const K: usize>(&mut self, b: &Blk, reset: Option<&[f32]>, p: &[f32], o0: &mut [f32]) {
        let (rate, amp, off, ph0, retrig) = (p[1] as f64, p[2], p[3], p[4] as f64, p[5].round() as usize);
        let inc = rate * (1.0 / self.fs);
        let (spl, flen) = (b.r.spl, b.r.frame_len);
        let (mut line, mut x) = b.lx;
        let n = o0.len();
        let mut ph = [0.0f64; PH_CHUNK];
        let mut cy = [0u64; PH_CHUNK];
        let mut j0 = 0;
        while j0 < n {
            let m = PH_CHUNK.min(n - j0);
            // pass 1: line by line
            let mut q = 0;
            while q < m {
                let seg = (spl - x).min(m - q);
                if Self::restarts(b.r, line, x, retrig) {
                    self.phase = 0.0;
                }
                let (mut phase, mut cycle) = (self.phase, self.cycle);
                for s in q..q + seg {
                    if let Some(rs) = reset {
                        let v = rs[j0 + s];
                        if self.reset_prev < 0.5 && v >= 0.5 {
                            phase = 0.0;
                        }
                        self.reset_prev = v;
                    }
                    ph[s] = phase;
                    cy[s] = cycle;
                    let np = phase + inc;
                    if np >= 1.0 {
                        cycle += 1;
                        phase = fract(np);
                    } else {
                        phase = np;
                    }
                }
                (self.phase, self.cycle) = (phase, cycle);
                q += seg;
                x += seg;
                if x == spl {
                    x = 0;
                    line += 1;
                    if line * spl >= flen {
                        line = 0;
                    }
                }
            }
            // pass 2: the waveform
            for (s, out) in o0[j0..j0 + m].iter_mut().enumerate() {
                *out = off + amp * lfo_wave(K, cy[s], fract(ph[s] + ph0));
            }
            j0 += m;
        }
    }
}

impl Kernel for Lfo {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        self.fs = std.fs;
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let reset = if t.has_in[0] { Some(t.ins[0]) } else { None };
        t.outs[0] = self.step(r, t.line, t.x, &t.p, reset);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let reset = if h[0] { Some(i[0]) } else { None };
        let o0 = &mut *o[0];
        // (v0.8.158) the two-pass path (`block_k`), the kind fixed per loop (`lfo_wave` takes
        // any kind but 0–3, 5, 6 as the square, as kind 4)
        match p[0].round() as usize {
            0 => self.block_k::<0>(b, reset, p, o0),
            1 => self.block_k::<1>(b, reset, p, o0),
            2 => self.block_k::<2>(b, reset, p, o0),
            3 => self.block_k::<3>(b, reset, p, o0),
            5 => self.block_k::<5>(b, reset, p, o0),
            6 => self.block_k::<6>(b, reset, p, o0),
            _ => self.block_k::<4>(b, reset, p, o0),
        }
    }
    fn reset(&mut self, std: &Standard) {
        self.fs = std.fs;
        self.phase = 0.0;
        self.cycle = 0;
        self.reset_prev = 0.0;
    }
}

pub fn lfo() -> Box<dyn Module> {
    let mut w: Vec<&'static str> = WAVES.to_vec();
    w.extend(["Random steps", "Smooth random"]);
    let waves: &'static [&'static str] = Box::leak(w.into_boxed_slice());
    Box::new(Simple::new(
        desc(
            "lfo",
            Category::Generator,
            "Slow modulation source (bipolar: offset ± amplitude). Patch it into any parameter jack. Reset input restarts it (rising edge).",
            &[port("reset", "Reset")],
            &[port("out", "Out")],
            None,
        ),
        ParamSet::new(vec![
            Param::choice("wave", "Wave", waves, 0),
            Param::log("rate", "Rate", 0.01, 500.0, 0.5, "Hz"),
            Param::float("amp", "Amplitude", 0.0, 2.0, 1.0, "V"),
            Param::float("offset", "Offset", -1.0, 1.0, 0.0, "V"),
            Param::float("phase", "Phase", 0.0, 1.0, 0.0, ""),
            Param::choice("retrig", "Restart", &["Free", "Every field", "Every frame"], 0),
        ]),
        Lfo { fs: 14.3e6, phase: 0.0, cycle: 0, reset_prev: 0.0 },
    ))
}

// ---------------------------------------------------------------------------
// Noise
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Noise {
    frame: u64,
    lp: f32,
}

impl Noise {
    #[inline(always)]
    fn step(&mut self, r: &Raster, line: usize, x: usize, abs: u64, p: &[f32]) -> f32 {
        let (kind, sx, sy, amp, off, anim, seed, smooth) = (p[0].round() as usize, p[1].max(1.0), p[2].max(1.0), p[3], p[4], p[5] >= 0.5, p[6] as u64, p[7]);
        let fr = if anim { self.frame } else { 0 };
        let row = (r.y_of_line[line] * r.height as f32).floor() as i64;
        let key = match kind {
            0 if anim => abs,
            0 => (line * r.spl + x) as u64,
            1 => (fr << 40) ^ (((row as f32 / sy).floor() as i64 as u64) << 20) ^ ((x as f32 / sx).floor() as u64),
            2 => (fr << 40) ^ (line as u64),
            _ => (fr << 40) ^ r.field_of_line[line] as u64,
        };
        let key = key ^ (seed << 52);
        let u = hash01(key.wrapping_mul(0x2545_F491_4F6C_DD1D));
        // optional smoothing (one-pole along the line): analog "snow" grain
        let a = smooth.clamp(0.0, 0.99);
        self.lp = u + a * (self.lp - u);
        off + amp * self.lp
    }
}

impl Kernel for Noise {
    /// Without smoothing the one-pole state never reaches the output
    /// (lp = u + 0 · (…) = u), so lines are independent.
    fn line_parallel(&self, p: &ParamSet, _h: &[bool], m: &[usize]) -> bool {
        p.0[7].value.clamp(0.0, 0.99) == 0.0 && !m.contains(&7)
    }
    fn begin(&mut self, _std: &Standard, _r: &Raster, _abs: u64, frame: u64, _p: &ParamSet) {
        self.frame = frame;
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        t.outs[0] = self.step(r, t.line, t.x, t.abs, &t.p);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], _i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let o0 = &mut *o[0];
        b.each(o0.len(), |j, line, x| {
            o0[j] = self.step(b.r, line, x, b.abs + j as u64, p);
        });
    }
}

pub fn noise() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "noise",
            Category::Generator,
            "Noise (0…1 × amplitude + offset): white per sample, blocks (size in samples × rows), per line, or per field; animated or frozen. Smoothing softens it along the line (analog snow).",
            &[],
            &[port("out", "Out")],
            None,
        ),
        ParamSet::new(vec![
            Param::choice("type", "Type", &["White", "Blocks", "Per line", "Per field"], 0),
            Param::log("sx", "Block width", 1.0, 256.0, 8.0, "smp"),
            Param::log("sy", "Block height", 1.0, 128.0, 8.0, "rows"),
            Param::float("amp", "Amplitude", 0.0, 2.0, 1.0, "V"),
            Param::float("offset", "Offset", -1.0, 1.0, 0.0, "V"),
            Param::toggle("anim", "Animate", true),
            Param::int("seed", "Seed", 0, 99, 0),
            Param::float("smooth", "Smoothing", 0.0, 0.99, 0.0, ""),
        ]),
        Noise { frame: 0, lp: 0.0 },
    ))
}

// ---------------------------------------------------------------------------
// Shape
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Shape;

/// Shape settings, with the rotation's sin / cos and √aspect precomputed
/// (the same values `sample` computes per sample).
#[derive(Clone, Copy)]
struct ShapeC {
    kind: usize,
    cx: f32,
    cy: f32,
    size: f32,
    sa: f32,
    soft: f32,
    s: f32,
    c: f32,
    inv: bool,
    level: f32,
}

impl ShapeC {
    #[inline(always)]
    fn new(p: &[f32]) -> Self {
        let (s, c) = (p[6].to_radians()).sin_cos();
        ShapeC { kind: p[0].round() as usize, cx: p[1], cy: p[2], size: p[3].max(1e-4), sa: p[4].sqrt(), soft: p[5].max(1e-4), s, c, inv: p[7] >= 0.5, level: p[8] }
    }
    #[inline(always)]
    fn at(&self, r: &Raster, line: usize, x: usize) -> f32 {
        let (kind, size, soft) = (self.kind, self.size, self.soft);
        // picture coordinates, square units (picture height = 1)
        let u = (r.x_of(x) - self.cx) * (4.0 / 3.0);
        let v = r.y_of_line[line] - self.cy;
        let (s, c) = (self.s, self.c);
        let (u, v) = (c * u + s * v, -s * u + c * v);
        let (u, v) = (u / self.sa, v * self.sa);
        let d = match kind {
            0 => (u * u + v * v).sqrt(),
            1 => u.abs().max(v.abs()),
            2 => u.abs() + v.abs(),
            3 => ((u * u + v * v).sqrt() - size * 0.75).abs(), // ring of radius 0.75·size
            4 => u.abs().min(v.abs()) * 3.0 + (u.abs().max(v.abs()) - size).max(0.0) * 3.0,
            _ => {
                // 5-point star
                let a = v.atan2(u);
                let rr = (u * u + v * v).sqrt();
                let k = (a * 5.0 / 2.0).cos().abs();
                rr * (0.6 + 0.4 * k)
            }
        };
        let edge = if kind == 3 { size * 0.25 } else { size };
        let mut g = ((edge - d) / soft + 0.5).clamp(0.0, 1.0);
        if self.inv {
            g = 1.0 - g;
        }
        self.level * g
    }
}

impl Kernel for Shape {
    fn pure(&self) -> bool {
        true
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        t.outs[0] = ShapeC::new(&t.p).at(r, t.line, t.x);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], _i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let c = ShapeC::new(p);
        let o0 = &mut *o[0];
        b.each(o0.len(), |j, line, x| o0[j] = c.at(b.r, line, x));
    }
}

pub fn shape() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "shape",
            Category::Generator,
            "A shape gate (0…level) on the picture: position, size, aspect, softness, rotation. Patch an LFO into X / Y / size to move it.",
            &[],
            &[port("out", "Out")],
            None,
        ),
        ParamSet::new(vec![
            Param::choice("shape", "Shape", &["Circle", "Rectangle", "Diamond", "Ring", "Cross", "Star"], 0),
            Param::float("x", "X", -0.5, 1.5, 0.5, ""),
            Param::float("y", "Y", -0.5, 1.5, 0.5, ""),
            Param::float("size", "Size", 0.0, 1.5, 0.3, ""),
            Param::log("aspect", "Aspect", 0.1, 10.0, 1.0, ""),
            Param::float("soft", "Softness", 0.001, 0.5, 0.01, ""),
            Param::float("rot", "Rotation", -180.0, 180.0, 0.0, "°"),
            Param::toggle("inv", "Invert", false),
            Param::float("level", "Level", 0.0, 2.0, 1.0, "V"),
        ]),
        Shape,
    ))
}

// ---------------------------------------------------------------------------
// Waveform generator (picture, RGB out — as Vsynth's "Waveform Generator 2")
// ---------------------------------------------------------------------------

/// Draws a waveform on the picture and outputs it as an RGB image (R = G = B,
/// 0…1), the way the waveform generators of image-based video synths
/// (Vsynth's WFG 2) do: every pixel's phase is computed from its position, so
/// the wave lies across the screen as bars / stripes / diagonals at any
/// frequency, with no chroma (unlike the Oscillator, which is a real
/// oscillator in the signal). Direction V: the wave runs across the picture
/// (vertical bars); H: down the picture (horizontal bars); V+H and −H+V:
/// diagonals. Frequency: 60 Hz = one cycle across the picture (width for V,
/// height for H). Time scrolls the wave (×1 = one cycle per second), once per
/// field. FM / PM / PWM inputs (any signal, e.g. another generator or a
/// picture's luma) change frequency, phase and pulse width per pixel by the
/// FM / PM / PWM knobs.
#[derive(Clone)]
struct Wfg {
    /// Field period (s) and the frame being run (for the field time).
    t_field: f64,
    frame: u64,
}

/// Per-block constants of the waveform generator (parameter order of `wfg()`).
struct WfgC {
    dir: usize,
    time: f64,
    cyc: f64,
    fm: f64,
    pm: f64,
    pw: f32,
    pwm: f32,
    wave: usize,
}

impl WfgC {
    #[inline(always)]
    fn new(p: &[f32]) -> Self {
        WfgC {
            dir: p[0].round().max(0.0) as usize,
            time: p[1] as f64,
            cyc: p[2] as f64 / 60.0,
            fm: p[3] as f64,
            pm: p[4] as f64,
            pw: p[5] * 0.01,
            pwm: p[6],
            wave: p[7].round().max(0.0) as usize,
        }
    }
    /// Value (0…1) at (line, x) with the FM / PM / PWM input samples.
    #[inline(always)]
    fn at(&self, r: &Raster, line: usize, x: usize, t_field: f64, frame: u64, fm_in: f32, pm_in: f32, pwm_in: f32) -> f32 {
        // picture position: u across (0 left … 1 right), v down (0 top … 1 bottom)
        let u = r.x_of(x) as f64;
        let v = r.y_of_line[line] as f64;
        let base = match self.dir {
            0 => u,     // V: across the picture (vertical bars)
            1 => u + v, // V + H
            2 => v,     // H: down the picture (horizontal bars)
            _ => u - v, // −H + V
        };
        // time of this line's field (a field that runs over the frame
        // boundary — 525's lines 1–3 — belongs to the frame before)
        let wrapped = line < r.field_first[line];
        let fi = (2 * frame + r.field_of_line[line] as u64).saturating_sub(if wrapped { 2 } else { 0 });
        let total = base * self.cyc * (1.0 + self.fm * fm_in as f64) + self.pm * pm_in as f64 + self.time * fi as f64 * t_field;
        let ph = fract(total) as f32;
        let pw = if self.wave == 4 { (self.pw + self.pwm * pwm_in).clamp(0.01, 0.99) } else { 0.5 };
        wave01(self.wave, ph, pw, total)
    }
}

/// Picture waveform (0…1) at phase `ph` ∈ [0, 1) (`total` = the unwrapped
/// phase, for the noise): sine, triangle, ramp down, ramp up, square
/// (high below `pw`), noise (64 random steps per cycle).
#[inline(always)]
fn wave01(kind: usize, ph: f32, pw: f32, total: f64) -> f32 {
    match kind {
        0 => 0.5 - 0.5 * cos2pi(ph),          // sine (0 at phase 0)
        1 => 1.0 - (2.0 * ph - 1.0).abs(),    // triangle
        2 => 1.0 - ph,                        // ramp down
        3 => ph,                              // ramp up
        4 => if ph < pw { 1.0 } else { 0.0 }, // square / pulse
        _ => hash01((total * 64.0).floor() as i64 as u64),
    }
}

/// Picture waveform names (`wave01` order).
const PIC_WAVES: &[&str] = &["Sine", "Triangle", "Ramp down", "Ramp up", "Square", "Noise"];

impl Kernel for Wfg {
    fn pure(&self) -> bool {
        true
    }
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, frame: u64, _p: &ParamSet) {
        self.t_field = 1.0 / std.field_rate;
        self.frame = frame;
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let y = WfgC::new(&t.p).at(r, t.line, t.x, self.t_field, self.frame, t.ins[0], t.ins[1], t.ins[2]);
        t.outs[0] = y;
        t.outs[1] = y;
        t.outs[2] = y;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let c = WfgC::new(p);
        let (tf, fr) = (self.t_field, self.frame);
        let [o0, o1, o2] = o else { return };
        b.each(o0.len(), |j, line, x| {
            let y = c.at(b.r, line, x, tf, fr, i[0][j], i[1][j], i[2][j]);
            o0[j] = y;
            o1[j] = y;
            o2[j] = y;
        });
    }
}

pub fn wfg() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "wfg",
            Category::Generator,
            "Waveform generator (as Vsynth's Waveform Generator 2): draws a wave on the picture and outputs it as RGB (grey, 0…1) — V: across (vertical bars), H: down (horizontal bars), V+H / −H+V: diagonals. 60 Hz = one cycle across the picture. Time scrolls it (×1 = one cycle per second). FM / PM / PWM inputs bend frequency, phase and pulse width per pixel by their knobs.",
            &[port("fm", "FM"), port("pm", "PM"), port("pwm", "PWM")],
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            None,
        ),
        ParamSet::new(vec![
            Param::choice("dir", "Direction", &["V", "V+H", "H", "−H+V"], 0),
            Param::float("time", "Time", -8.0, 8.0, 1.0, "×"),
            Param::log("freq", "Freq", 1.0, 20000.0, 60.0, "Hz"),
            Param::float("fm", "FM", -4.0, 4.0, 0.0, ""),
            Param::float("pm", "PM", -4.0, 4.0, 0.0, ""),
            Param::float("pw", "PW", 1.0, 99.0, 50.0, "%"),
            Param::float("pwm", "PWM", -1.0, 1.0, 0.0, ""),
            Param::choice("wave", "Wave", PIC_WAVES, 0),
        ]),
        Wfg { t_field: 1.0 / 59.94, frame: 0 },
    ))
}

// ---------------------------------------------------------------------------
// Polarizer waveform generator (picture, RGB out — as Vsynth's)
// ---------------------------------------------------------------------------

/// A picture waveform generator on polar coordinates (as Vsynth's Polarizer
/// Waveform Generator): the wave runs along a coordinate that the Polarizer
/// slider blends from straight across the picture (0: vertical bars) to the
/// distance from the centre (1: rings). Morph shapes the rings (−1 diamond,
/// 0 circle, +1 square); Angle adds a turn of phase around the centre
/// (360° = one spiral arm; other values leave a seam to the left of the
/// centre); Bias skews the wave (the pulse width of the square). Freq: 60 Hz
/// = one cycle per picture height. Speed scrolls it (cycles per second,
/// once per field). PM / BM inputs move phase and bias per pixel by the
/// PM / BM knobs. RGB out (grey, 0…1).
#[derive(Clone)]
struct Polarizer {
    t_field: f64,
    frame: u64,
}

/// Per-block constants (parameter order of `polarizer()`).
struct PolC {
    cyc: f64,
    wave: usize,
    bias: f32,
    twist: f64,
    morph: f32,
    speed: f64,
    pm: f64,
    bm: f32,
    pol: f32,
    cx: f32,
    cy: f32,
}

impl PolC {
    #[inline(always)]
    fn new(p: &[f32]) -> Self {
        PolC {
            cyc: p[0] as f64 / 60.0,
            wave: p[1].round().max(0.0) as usize,
            bias: p[2] * 0.01,
            twist: p[3] as f64 / 360.0,
            morph: p[4].clamp(-1.0, 1.0),
            speed: p[5] as f64,
            pm: p[6] as f64,
            bm: p[7],
            pol: p[8].clamp(0.0, 1.0),
            cx: p[9],
            cy: p[10],
        }
    }
    #[inline(always)]
    fn at(&self, r: &Raster, line: usize, x: usize, t_field: f64, frame: u64, pm_in: f32, bm_in: f32) -> f32 {
        // square units about the centre (picture height = 1)
        let u = (r.x_of(x) - self.cx) * (4.0 / 3.0);
        let v = r.y_of_line[line] - self.cy;
        // distance from the centre: circle, morphed towards a diamond (L1)
        // or a square (L∞)
        let e = (u * u + v * v).sqrt();
        let d = if self.morph < 0.0 { e + (u.abs() + v.abs() - e) * -self.morph } else { e + (u.abs().max(v.abs()) - e) * self.morph };
        let c = u + (d - u) * self.pol;
        // angle around the centre in turns (−½ … ½: the seam is to the left)
        let a = (v as f64).atan2(u as f64) * (0.5 / std::f64::consts::PI);
        let wrapped = line < r.field_first[line];
        let fi = (2 * frame + r.field_of_line[line] as u64).saturating_sub(if wrapped { 2 } else { 0 });
        let total = c as f64 * self.cyc + self.pol as f64 * self.twist * a + self.pm * pm_in as f64 + self.speed * fi as f64 * t_field;
        let ph = fract(total) as f32;
        // bias: the first half of the wave takes `b` of the cycle
        let b = (self.bias + self.bm * bm_in).clamp(0.01, 0.99);
        let ph = if ph < b { 0.5 * ph / b } else { 0.5 + 0.5 * (ph - b) / (1.0 - b) };
        wave01(self.wave, ph, 0.5, total)
    }
}

impl Kernel for Polarizer {
    fn pure(&self) -> bool {
        true
    }
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, frame: u64, _p: &ParamSet) {
        self.t_field = 1.0 / std.field_rate;
        self.frame = frame;
    }
    fn line_parallel(&self, _p: &ParamSet, _h: &[bool], _m: &[usize]) -> bool {
        true
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        let y = PolC::new(&t.p).at(r, t.line, t.x, self.t_field, self.frame, t.ins[0], t.ins[1]);
        t.outs[0] = y;
        t.outs[1] = y;
        t.outs[2] = y;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let c = PolC::new(p);
        let (tf, fr) = (self.t_field, self.frame);
        let [o0, o1, o2] = o else { return };
        b.each(o0.len(), |j, line, x| {
            let y = c.at(b.r, line, x, tf, fr, i[0][j], i[1][j]);
            o0[j] = y;
            o1[j] = y;
            o2[j] = y;
        });
    }
}

pub fn polarizer() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "polarizer",
            Category::Generator,
            "Polarizer waveform generator (as Vsynth's): a wave on a coordinate blended by Polarizer from straight across (bars) to the distance from the centre (rings). Morph: diamond … circle … square rings. Angle: phase around the centre (spirals; 360° = one seamless arm). Bias skews the wave. 60 Hz = one cycle per picture height. PM / BM inputs move phase and bias per pixel. RGB out.",
            &[port("pm", "PM"), port("bm", "BM")],
            &[port("r", "R"), port("g", "G"), port("b", "B")],
            None,
        ),
        ParamSet::new(vec![
            Param::log("freq", "Freq", 1.0, 20000.0, 265.0, "Hz"),
            Param::choice("shape", "Shape", PIC_WAVES, 0),
            Param::float("bias", "Bias", 1.0, 99.0, 50.0, "%"),
            Param::float("angle", "Angle", -720.0, 720.0, 0.0, "°"),
            Param::float("morph", "Morph", -1.0, 1.0, 0.0, ""),
            Param::float("speed", "Speed", -30.0, 30.0, 0.0, "cyc/s"),
            Param::float("pm", "PM", -4.0, 4.0, 0.0, ""),
            Param::float("bm", "BM", -1.0, 1.0, 0.0, ""),
            Param::float("pol", "Polarizer", 0.0, 1.0, 1.0, ""),
            Param::float("cx", "Centre X", -0.5, 1.5, 0.5, ""),
            Param::float("cy", "Centre Y", -0.5, 1.5, 0.5, ""),
        ]),
        Polarizer { t_field: 1.0 / 59.94, frame: 0 },
    ))
}

// ---------------------------------------------------------------------------
// Constant
// ---------------------------------------------------------------------------

/// Constant: a fixed value, or a random one (Mode: Random) drawn anew on
/// each rising edge of the Sync in input (through +0.5 V: a beat / onset
/// pulse, an LFO square…) and / or at an automatic rate. Each new value is
/// uniform between Min and Max (Steps ≥ 2: one of that many evenly
/// spaced levels, a new one different from the last), from a hash of the
/// seed and the draw count (the same seed gives the same sequence); Glide
/// slides to it (one-pole, time constant in ms).
#[derive(Clone)]
struct Constant {
    fs: f64,
    /// Values drawn so far (the next draw's index).
    n: u64,
    /// The current target and the glided output.
    target: f64,
    y: f64,
    /// Sync in was above +0.5 V; the automatic-rate slot of the last sample.
    above: bool,
    slot: Option<u64>,
    /// Glide coefficient and the (glide ms, fs) it was made for.
    c: f64,
    c_key: (f32, f64),
    started: bool,
}

/// Constant parameter indices.
mod cix {
    pub const VALUE: usize = 0;
    pub const MODE: usize = 1;
    pub const MIN: usize = 2;
    pub const MAX: usize = 3;
    pub const STEPS: usize = 4;
    pub const GLIDE: usize = 5;
    pub const RATE: usize = 6;
    pub const SEED: usize = 7;
}

impl Constant {
    fn new() -> Self {
        Constant { fs: 14.3e6, n: 0, target: 0.0, y: 0.0, above: false, slot: None, c: 1.0, c_key: (f32::NAN, 0.0), started: false }
    }

    /// The next random value (draw `self.n`).
    fn draw(&mut self, p: &[f32]) -> f64 {
        let (lo, hi) = (p[cix::MIN] as f64, p[cix::MAX] as f64);
        let steps = p[cix::STEPS].round().max(0.0) as u64;
        let seed = p[cix::SEED].round().max(0.0) as u64;
        let u = |k: u64| hash01((seed << 40) ^ k.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x5bd1_e995) as f64;
        let v = if steps >= 2 {
            // one of `steps` levels, not the one showing now
            let cur = if self.started && hi != lo { (((self.target - lo) / (hi - lo)) * (steps - 1) as f64).round() as u64 } else { u64::MAX };
            let mut i = ((u(self.n) * steps as f64) as u64).min(steps - 1);
            if i == cur {
                i = (i + 1 + ((u(self.n ^ 0xABCD) * (steps - 1) as f64) as u64).min(steps - 2)) % steps;
            }
            lo + (hi - lo) * i as f64 / (steps - 1) as f64
        } else {
            lo + (hi - lo) * u(self.n)
        };
        self.n += 1;
        v
    }

    /// One sample: `sync` = the Sync in input, `abs` = stream sample.
    #[inline(always)]
    fn step(&mut self, sync: f32, abs: u64, p: &[f32]) -> f32 {
        if p[cix::MODE] < 0.5 {
            return p[cix::VALUE];
        }
        let mut new = !self.started;
        let above = sync >= 0.5;
        if above && !self.above {
            new = true;
        }
        self.above = above;
        let rate = p[cix::RATE] as f64;
        if rate > 0.0 {
            let slot = (abs as f64 * rate / self.fs) as u64;
            if self.slot.is_some_and(|s| s != slot) {
                new = true;
            }
            self.slot = Some(slot);
        } else {
            self.slot = None;
        }
        if new {
            self.target = self.draw(p);
            if !self.started {
                self.y = self.target;
                self.started = true;
            }
        }
        let g = p[cix::GLIDE];
        if g <= 0.0 {
            self.y = self.target;
        } else {
            if self.c_key != (g, self.fs) {
                self.c = 1.0 - (-1.0 / (g as f64 * self.fs / 1000.0)).exp();
                self.c_key = (g, self.fs);
            }
            self.y += (self.target - self.y) * self.c;
        }
        self.y as f32
    }
}

impl Kernel for Constant {
    /// A fixed value: lines are independent (random: the draws run in order).
    fn line_parallel(&self, p: &ParamSet, _h: &[bool], m: &[usize]) -> bool {
        p.0[cix::MODE].value < 0.5 && !m.contains(&cix::MODE)
    }
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        self.fs = std.fs;
    }
    fn reset(&mut self, std: &Standard) {
        *self = Constant::new();
        self.fs = std.fs;
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        t.outs[0] = self.step(t.ins[0], t.abs, &t.p);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        if p[cix::MODE] < 0.5 {
            o[0].fill(p[cix::VALUE]);
            return;
        }
        let s = i[0];
        for (j, v) in o[0].iter_mut().enumerate() {
            *v = self.step(s[j], b.abs + j as u64, p);
        }
    }
}

pub fn constant() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "const",
            Category::Generator,
            "A steady voltage (also handy as an offset to modulate a jack around) — or, Mode Random, a random one: a new value on each rising edge of Sync in (through +0.5 V: a beat, onset or bar pulse, an LFO square…) and / or at the Auto rate, between Min and Max (Steps ≥ 2: one of that many levels, never the same twice running; 0 = any value), gliding to it if Glide is set; Auto rate 0 = on Sync in only. The Seed picks the sequence (the same seed repeats it).",
            &[port("sync", "Sync in (trigger)")],
            &[port("out", "Out")],
            None,
        ),
        ParamSet::new(vec![
            Param::float("value", "Value", -2.0, 2.0, 0.5, "V"),
            Param::choice("mode", "Mode", &["Fixed value", "Random (new value on each trigger)"], 0),
            Param::float("r_min", "Min", -2.0, 2.0, 0.0, "V"),
            Param::float("r_max", "Max", -2.0, 2.0, 1.0, "V"),
            Param::int("steps", "Steps", 0, 64, 0),
            Param::float("glide", "Glide", 0.0, 2000.0, 0.0, "ms"),
            Param::float("rate", "Auto rate", 0.0, 30.0, 0.0, "Hz"),
            Param::int("seed", "Seed", 0, 9999, 1),
        ]),
        Constant::new(),
    ))
}

#[cfg(test)]
mod constant_tests {
    use super::*;

    fn params() -> Vec<f32> {
        constant().params().0.iter().map(|q| q.value).collect()
    }

    /// Random mode: a new value on each rising edge of Sync in (none
    /// between), within the range, the same sequence for the same seed.
    #[test]
    fn random_value_on_each_trigger() {
        let mut p = params();
        p[cix::MODE] = 1.0;
        p[cix::MIN] = -0.5;
        p[cix::MAX] = 1.5;
        let run = |p: &[f32]| {
            let mut c = Constant::new();
            let mut vals = Vec::new();
            let mut last = f32::NAN;
            for i in 0..100_000u64 {
                // 10 pulses, 200 samples wide
                let sync = if i % 10_000 < 200 { 1.0 } else { 0.0 };
                let y = c.step(sync, i, p);
                if y != last {
                    vals.push(y);
                    last = y;
                }
            }
            vals
        };
        let v = run(&p);
        assert_eq!(v.len(), 10, "{v:?}");
        assert!(v.iter().all(|&x| (-0.5..=1.5).contains(&x)));
        assert_eq!(v, run(&p));
        p[cix::SEED] = 2.0;
        assert_ne!(v, run(&p));
        // steps: only those levels, never the same twice running
        p[cix::STEPS] = 3.0;
        let v = run(&p);
        assert!(v.iter().all(|&x| [-0.5f32, 0.5, 1.5].contains(&x)), "{v:?}");
        assert_eq!(v.len(), 10);
        // fixed mode ignores Sync in
        p[cix::MODE] = 0.0;
        assert_eq!(run(&p), vec![0.5]);
    }

    /// Auto rate draws without a trigger; glide slides to the new value.
    #[test]
    fn auto_rate_and_glide() {
        let mut p = params();
        p[cix::MODE] = 1.0;
        p[cix::RATE] = 10.0;
        let mut c = Constant::new();
        c.fs = 10_000.0;
        let mut changes = 0;
        let mut last = c.step(0.0, 0, &p);
        for i in 1..10_000u64 {
            let y = c.step(0.0, i, &p);
            if y != last {
                changes += 1;
            }
            last = y;
        }
        assert_eq!(changes, 9);
        p[cix::GLIDE] = 50.0;
        p[cix::RATE] = 0.0;
        let mut c = Constant::new();
        c.fs = 10_000.0;
        let y0 = c.step(0.0, 0, &p);
        let y1 = c.step(1.0, 1, &p);
        // (a new target: the output only starts towards it)
        assert!((y1 - y0).abs() < 0.01);
        let mut y = y1;
        for i in 2..5_000u64 {
            y = c.step(1.0, i, &p);
        }
        assert!((y as f64 - c.target).abs() < 1e-3);
    }
}
