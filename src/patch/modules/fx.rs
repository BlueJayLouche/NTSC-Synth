//! (v0.8.140) Audio effects for every signal: flanger, chorus, phaser, echo ((v0.8.160) the
//! reverb, rebuilt, is in `reverb.rs`; this file keeps the parts it shares: the ports, the time
//! base, the wires).
//! ((v0.8.156) Placed out of "New, unclassified" — owner: "You can classify does unclassified
//! modules.": the reverb, the flanger, the chorus and the echo in Time (delay lines), the phaser
//! in Processors (all-pass filters).)
//! Owner: "make these modules that will take all inputs (so composite-svideo-audio etc..):
//! Reverb Flanger Chorus Phaser Echo So we can apply these cool sound effects but to video
//! waveform .. but also audio".
//!
//! Each module takes up to three signals (In 1–3: a composite signal, S-Video Y and C,
//! component Y / Pb / Pr, R / G / B, the audio source's L / R wires…), runs each through
//! its own copy of the effect with the same knobs and the same LFO (Y and C stay aligned),
//! and gives them out on Out 1–3 (same port keys: bypass and sync protection pair them). The
//! programme audio riding with In 1 (the sound at 48 kHz) goes through the effect too, in
//! stereo where the unit is stereo.
//!
//! Time base of the wires: "As audio (databend)" takes their samples as audio samples at the
//! "Audio rate" (an audio editor applying the effect to raw picture data: a 5 ms delay
//! at 44.1 kHz is 220 samples, a quarter of a line); "Real time" takes them at the video
//! rate (a 5 ms delay is 5 ms of picture, 78 lines). The sound is always real time.
//!
//! The units (researched before modelling; DECISIONS 373):
//! - Reverb: (v0.8.160) see `reverb.rs`.
//! - Flanger: MXR M-117R (Manual, Width, Speed, Regen): a BBD (SAD1024, 1024 stages) whose
//!   clock a triangle LFO sweeps; regeneration from the delayed signal to its input.
//! - Chorus: Roland Juno-60 (MN3009 BBD): I = 0.513 Hz, II = 0.863 Hz triangle sweeping the
//!   delay 1.66–5.35 ms; I+II = 9.75 Hz sine, 3.3–3.7 ms; L and R swept in opposite phase;
//!   dry 1.0 + wet 0.83. Custom: own rate, delay, depth.
//! - Phaser: MXR Phase 90: four identical first-order all-pass stages (47 nF, 24 kΩ in
//!   parallel with a JFET) swept by a triangle LFO, 50/50 mix (two notches); the Block logo's
//!   feedback (R28) as the Feedback knob.
//! - Echo: Roland RE-201 Space Echo tape echo (three playback heads, head 1 69–177 ms, head 2
//!   1.90 ×, head 3 2.75 × it; Repeat rate, Intensity, Echo volume, Bass, Treble; wow and
//!   flutter, record saturation, tape bandwidth, hiss) or a clean digital delay (Boss DD-3
//!   range 12.5–800 ms).

use super::desc;
use crate::patch::{port, Category, Desc, Io, Module, Port, PV};
use crate::stage::{Param, ParamSet, AUDIO_RATE};
use crate::standard::Standard;
use rayon::prelude::*;
use std::f64::consts::PI;

/// In 1–3 / Out 1–3: the same keys pair each output with its input (bypass, sync protection).
const INS: [Port; 3] = [port("ch1", "In 1"), port("ch2", "In 2"), port("ch3", "In 3")];
const OUTS: [Port; 3] = [port("ch1", "Out 1"), port("ch2", "Out 2"), port("ch3", "Out 3")];

/// How the wires' samples are timed (`timebase`).
pub const TIMEBASES: [&str; 2] = ["As audio (databend)", "Real time"];

/// The knobs every effect ends with: time base of the wires, the audio rate they are taken
/// at, whether the programme audio goes through the effect.
fn common_params(v: &mut Vec<Param>) {
    v.push(Param::choice("timebase", "Time base", &TIMEBASES, 0));
    v.push(Param::log("arate", "Audio rate", 8000.0, 96000.0, 44100.0, "Hz"));
    v.push(Param::toggle("sound", "On sound", true));
}

pub(super) fn fx_desc(id: &'static str, cat: Category, help: &'static str) -> Desc {
    Desc { frame_only: true, modulatable: true, ..desc(id, cat, help, &INS, &OUTS, Some(0)) }
}

/// Per-frame setup shared by the effects: the wires' rate (Hz) and whether the sound is
/// processed.
fn frame_setup(io: &Io, p: &ParamSet) -> (f64, bool) {
    let n = p.0.len();
    // (the common knobs are the last three)
    let tb = p.0[n - 3].value.round() as usize;
    let sr = if tb == 1 { io.std.fs } else { (io.pv(p, n - 2).at(0) as f64).clamp(8000.0, 96000.0) };
    (sr, p.0[n - 1].value >= 0.5)
}

// ---------------------------------------------------------------------------
// Building blocks
// ---------------------------------------------------------------------------

/// A delay line: the last `len` samples pushed, read back by age (0 = the newest).
#[derive(Default, Clone)]
struct Ring {
    b: Vec<f32>,
    /// Next write index.
    w: usize,
}

impl Ring {
    fn new(len: usize) -> Self {
        Ring { b: vec![0.0; len.max(8)], w: 0 }
    }
    #[inline(always)]
    fn push(&mut self, x: f32) {
        // SAFETY: w < len always (it wraps to 0 at len).
        unsafe { *self.b.get_unchecked_mut(self.w) = x };
        self.w += 1;
        if self.w == self.b.len() {
            self.w = 0;
        }
    }
    /// Push a run of samples in order (as `push` each).
    #[inline]
    fn push_all(&mut self, xs: &[f32]) {
        let l = self.b.len();
        let mut xs = xs;
        while !xs.is_empty() {
            let m = xs.len().min(l - self.w);
            self.b[self.w..self.w + m].copy_from_slice(&xs[..m]);
            self.w += m;
            if self.w == l {
                self.w = 0;
            }
            xs = &xs[m..];
        }
    }
    /// Fractional age (1 ≤ a ≤ len − 3): 4-point cubic (Catmull-Rom) between the samples
    /// around it.
    #[inline(always)]
    fn tap_frac(&self, a: f64) -> f32 {
        let l = self.b.len();
        // (max then min: a NaN age reads the newest samples)
        let a = a.max(1.0).min((l - 3) as f64);
        let ai = a.floor();
        let t = (a - ai) as f32;
        // SAFETY: 1 ≤ ai ≤ l − 3, a whole number.
        let ai: usize = unsafe { ai.to_int_unchecked() };
        // the four samples ages ai + 2 … ai − 1 lie in a row, oldest first
        let mut p = self.w + l - 3 - ai;
        if p >= l {
            p -= l;
        }
        let (p3, p2, p1, p0) = if p + 3 < l {
            (self.b[p], self.b[p + 1], self.b[p + 2], self.b[p + 3])
        } else {
            let at = |k: usize| self.b[if p + k >= l { p + k - l } else { p + k }];
            (at(0), at(1), at(2), at(3))
        };
        p1 + 0.5 * t * (p2 - p0 + t * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + t * (3.0 * (p1 - p2) + p3 - p0)))
    }
}

/// One-pole low-pass, y += a (x − y).
#[derive(Default, Clone, Copy)]
struct Lp1 {
    y: f32,
}

impl Lp1 {
    #[inline(always)]
    fn run(&mut self, x: f32, a: f32) -> f32 {
        self.y += a * (x - self.y);
        self.y
    }
}

/// Coefficient of a one-pole low-pass at `fc` Hz for rate `sr` (impulse-invariant).
fn lp_coef(fc: f64, sr: f64) -> f32 {
    (1.0 - (-2.0 * PI * (fc / sr).min(0.49)).exp()) as f32
}

/// First-order DC blocker (high-pass), y = x − x₁ + R y₁: the coupling of an AC path.
#[derive(Default, Clone, Copy)]
struct Dc {
    x1: f32,
    y1: f32,
}

impl Dc {
    #[inline(always)]
    fn run(&mut self, x: f32, r: f32) -> f32 {
        let y = x - self.x1 + r * self.y1;
        self.x1 = x;
        self.y1 = y;
        y
    }
}

/// Pole of a DC blocker at `fc` Hz for rate `sr`.
fn dc_coef(fc: f64, sr: f64) -> f32 {
    (-2.0 * PI * fc / sr).exp() as f32
}

/// Triangle −1 … 1 of a phase in cycles (−1 at 0, 1 at ½).
#[inline(always)]
fn tri(ph: f64) -> f32 {
    let x = ph - ph.floor();
    (if x < 0.5 { 4.0 * x - 1.0 } else { 3.0 - 4.0 * x }) as f32
}

/// The LFO's phase (cycles) at each of `n` samples from `ph` (the rate at sample i being
/// `rate(i)` Hz, at sample rate `sr`), into `out` — a cheap pass in order; returns the phase
/// after. (The values are then taken in parallel: see `par_fill`.)
fn lfo_phases(out: &mut Vec<f64>, n: usize, mut ph: f64, sr: f64, rate: impl Fn(usize) -> f64) -> f64 {
    out.clear();
    out.reserve(n);
    for i in 0..n {
        out.push(ph);
        ph += rate(i) / sr;
        if ph >= 1.0 {
            ph -= ph.floor();
        }
    }
    ph
}

/// `out[i] = f(i)` for i < n, in parallel chunks (each value computed on its own: as in order).
fn par_fill<T: Send + Copy + Default>(out: &mut Vec<T>, n: usize, f: impl Fn(usize) -> T + Sync) {
    const CH: usize = 8192;
    out.clear();
    out.resize(n, T::default());
    out.par_chunks_mut(CH).enumerate().for_each(|(c, ch)| {
        for (k, v) in ch.iter_mut().enumerate() {
            *v = f(c * CH + k);
        }
    });
}

/// Index of the video sample whose knob values audio sample k uses.
#[inline(always)]
pub(super) fn jx(k: usize, n: usize, na: usize) -> usize {
    (k * n).checked_div(na).map_or(0, |v| v.min(n.saturating_sub(1)))
}

/// The wires to run this frame: (channel, input, output) for patched inputs whose output is
/// taken; outputs whose input is open are silent.
pub(super) fn wires<'a, 'b>(io: &'b mut Io<'a>) -> Vec<(usize, &'a [f32], &'b mut [f32])> {
    let n = io.n;
    let ins: Vec<Option<&'a [f32]>> = (0..3).map(|c| io.input(c)).collect();
    let used: Vec<bool> = (0..3).map(|c| io.used.get(c).copied().unwrap_or(false)).collect();
    let mut v = Vec::new();
    for (c, out) in io.outs.iter_mut().enumerate().take(3) {
        if out.len() < n {
            continue;
        }
        match ins[c] {
            Some(x) if used[c] => v.push((c, x, &mut out[..n])),
            Some(_) => {}
            None => out[..n].fill(0.0),
        }
    }
    v
}

/// Run `f` on each wire with its state (in parallel: the wires are independent).
fn run_wires<S: Send, F>(jobs: Vec<(usize, &[f32], &mut [f32])>, states: &mut [Option<S>; 3], make: impl Fn(usize) -> S, f: F)
where
    F: Fn(&mut S, &[f32], &mut [f32]) + Sync,
{
    for (c, _, _) in &jobs {
        if states[*c].is_none() {
            states[*c] = Some(make(*c));
        }
    }
    let mut work: Vec<(&mut S, &[f32], &mut [f32])> = Vec::new();
    let mut st: Vec<Option<&mut S>> = states.iter_mut().map(|s| s.as_mut()).collect();
    for (c, x, o) in jobs {
        if let Some(s) = st[c].take() {
            work.push((s, x, o));
        }
    }
    if work.len() == 1 {
        let (s, x, o) = work.pop().unwrap();
        f(s, x, o);
    } else {
        work.into_par_iter().for_each(|(s, x, o)| f(s, x, o));
    }
}

/// Both channels of the programme audio (L, R) with their states, in parallel.
fn run_sound<S: Send>(audio: &mut (Vec<f32>, Vec<f32>), st: &mut [Option<S>; 2], make: impl Fn(usize) -> S, f: impl Fn(usize, &mut S, &mut [f32]) + Sync) {
    if audio.0.is_empty() || audio.0.len() != audio.1.len() {
        return;
    }
    for (c, s) in st.iter_mut().enumerate() {
        if s.is_none() {
            *s = Some(make(c));
        }
    }
    let [a, b] = st;
    let (l, r) = (&mut audio.0, &mut audio.1);
    rayon::join(|| f(0, a.as_mut().unwrap(), l), || f(1, b.as_mut().unwrap(), r));
}

// ---------------------------------------------------------------------------
// Delay-line effects (flanger, chorus)
// ---------------------------------------------------------------------------

/// A modulated delay with optional BBD band limiting (the anti-aliasing and reconstruction
/// filters: two poles each, at 6.6 and 6.9 kHz — Boss CE-2, Electrosmash) and the
/// regeneration path's coupling.
#[derive(Clone)]
struct ModDelay {
    r: Ring,
    lp: [Lp1; 4],
    dc: Dc,
    fb: f32,
}

impl ModDelay {
    fn new(max_s: f64) -> Self {
        ModDelay { r: Ring::new(max_s as usize + 8), lp: [Lp1::default(); 4], dc: Dc::default(), fb: 0.0 }
    }
    /// x in (with `regen` of the last delayed sample fed back through the AC coupling `dcr`),
    /// delayed by `d` samples out; `bbd`: the band-limiting coefficients (6.6 / 6.9 kHz).
    #[inline(always)]
    fn tick(&mut self, x: f32, d: f64, regen: f32, dcr: f32, bbd: Option<[f32; 2]>) -> f32 {
        let mut w = x;
        if regen != 0.0 {
            w += regen * self.dc.run(self.fb, dcr);
        }
        if let Some(c) = bbd {
            w = self.lp[0].run(w, c[0]);
            w = self.lp[1].run(w, c[1]);
        }
        self.r.push(w);
        let mut y = self.r.tap_frac(d);
        if let Some(c) = bbd {
            y = self.lp[2].run(y, c[0]);
            y = self.lp[3].run(y, c[1]);
        }
        self.fb = y;
        y
    }
}

/// "Character" of the delay effects.
pub const CHARACTERS: [&str; 2] = ["Clean (digital)", "BBD band limit (6.6 kHz)"];

/// Run a modulated delay over a block: delays `dl` (samples), regeneration and mix per sample
/// from `regen(i)` / `mix(i)`.
fn run_moddelay(st: &mut ModDelay, x: &[f32], o: &mut [f32], dl: &[f64], sr: f64, bbd: bool, regen: impl Fn(usize) -> f32, mix: impl Fn(usize) -> f32) {
    let dcr = dc_coef(10.0, sr);
    let bb = bbd.then(|| [lp_coef(6600.0, sr), lp_coef(6900.0, sr)]);
    for k in 0..x.len() {
        let y = st.tick(x[k], dl[k], regen(k), dcr, bb);
        o[k] = x[k] + mix(k) * (y - x[k]);
    }
}

// ---------------------------------------------------------------------------
// Flanger (MXR M-117R)
// ---------------------------------------------------------------------------

pub struct Flanger {
    d: Desc,
    p: ParamSet,
    built: f64,
    wire: [Option<ModDelay>; 3],
    snd: [Option<ModDelay>; 2],
    ph: f64,
    ph_a: f64,
    dl: Vec<f64>,
}

/// Longest flanger delay (ms): Manual 10 ms swept up by √10.
const FL_MAX_MS: f64 = 10.0 * 3.17;

pub fn flanger() -> Box<dyn Module> {
    let d = fx_desc(
        "fx_flanger",
        Category::Time,
        "Flanger after the MXR M-117R: a bucket-brigade delay whose clock a triangle LFO sweeps, mixed with the dry signal (comb filter). Manual: the delay at the sweep's centre; Width: how far the sweep goes (up to 10 : 1); Speed: the LFO; Regen: the delayed signal fed back to the delay's input (AC coupled). Character: clean, or band-limited as a BBD's filters. Works on up to three signals and on the sound. Time base: the wires' samples as audio at the set rate (databend) or in real time.",
    );
    let mut v = vec![
        Param::log("manual", "Manual", 0.1, 10.0, 1.0, "ms"),
        Param::float("width", "Width", 0.0, 1.0, 0.5, ""),
        Param::log("speed", "Speed", 0.02, 10.0, 0.3, "Hz"),
        Param::float("regen", "Regen", 0.0, 0.95, 0.5, ""),
        Param::float("mix", "Mix", 0.0, 1.0, 0.5, ""),
        Param::choice("character", "Character", &CHARACTERS, 0),
    ];
    common_params(&mut v);
    Box::new(Flanger { d, p: ParamSet::new(v), built: 0.0, wire: [None, None, None], snd: [None, None], ph: 0.0, ph_a: 0.0, dl: Vec::new() })
}

/// The flanger's delays (samples) for a block of `n` samples at rate `sr` from LFO phase
/// `ph`; knob values of sample i at `j(i)`. Returns the phase after.
fn fl_delays(dl: &mut Vec<f64>, n: usize, ph: f64, sr: f64, pv: &[PV; 5], j: impl Fn(usize) -> usize + Sync) -> f64 {
    let mut phs = Vec::new();
    let ph = lfo_phases(&mut phs, n, ph, sr, |i| pv[2].at(j(i)) as f64);
    // (Width's logarithm once when it does not move)
    let wr = |jj: usize| (1.0 + 9.0 * pv[1].at(jj).clamp(0.0, 1.0) as f64).ln();
    let r0 = wr(0);
    let wc = pv[1].is_const();
    par_fill(dl, n, |i| {
        let jj = j(i);
        // the BBD clock swept exponentially around Manual: delay × (1 + 9·width)^(±½)
        let lr = if wc { r0 } else { wr(jj) };
        pv[0].at(jj) as f64 * 1e-3 * sr * (0.5 * tri(phs[i]) as f64 * lr).exp()
    });
    ph
}

impl Module for Flanger {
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
        self.wire = [None, None, None];
        self.snd = [None, None];
        self.built = 0.0;
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        let (sr, sound) = frame_setup(io, &self.p);
        let pv: [PV; 5] = std::array::from_fn(|i| io.pv(&self.p, i));
        let bbd = self.p.idx("character") == 1;
        if self.built != sr {
            self.wire = [None, None, None];
            self.built = sr;
        }
        self.ph = fl_delays(&mut self.dl, n, self.ph, sr, &pv, |i| i);
        let dl = &self.dl;
        let jobs = wires(io);
        run_wires(jobs, &mut self.wire, |_| ModDelay::new(FL_MAX_MS * 1e-3 * sr), |st, x, o| {
            run_moddelay(st, x, o, dl, sr, bbd, |k| pv[3].at(k), |k| pv[4].at(k));
        });
        if sound && !io.audio.0.is_empty() {
            let na = io.audio.0.len();
            let mut da = Vec::new();
            self.ph_a = fl_delays(&mut da, na, self.ph_a, AUDIO_RATE, &pv, |k| jx(k, n, na));
            run_sound(io.audio, &mut self.snd, |_| ModDelay::new(FL_MAX_MS * 1e-3 * AUDIO_RATE), |_, st, a| {
                let x = a.to_vec();
                run_moddelay(st, &x, a, &da, AUDIO_RATE, bbd, |k| pv[3].at(jx(k, n, na)), |k| pv[4].at(jx(k, n, na)));
            });
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

// ---------------------------------------------------------------------------
// Chorus (Roland Juno-60)
// ---------------------------------------------------------------------------

pub const CHORUS_MODES: [&str; 4] = ["I (Juno-60)", "II (Juno-60)", "I + II (Juno-60)", "Custom"];

/// Juno-60 modes: (rate Hz, delay min ms, max ms, sine LFO).
const JUNO: [(f64, f64, f64, bool); 3] = [(0.513, 1.66, 5.35, false), (0.863, 1.66, 5.35, false), (9.75, 3.3, 3.7, true)];

pub struct Chorus {
    d: Desc,
    p: ParamSet,
    built: f64,
    wire: [Option<ModDelay>; 3],
    snd: [Option<ModDelay>; 2],
    ph: f64,
    ph_a: f64,
    dl: Vec<f64>,
}

/// Longest chorus delay (ms): Custom's 30 ms centre with full depth.
const CH_MAX_MS: f64 = 60.0;

pub fn chorus() -> Box<dyn Module> {
    let d = fx_desc(
        "fx_chorus",
        Category::Time,
        "Chorus after the Roland Juno-60: a bucket-brigade delay swept by an LFO, mixed with the dry signal. Mode I: 0.513 Hz triangle, delay 1.66–5.35 ms; II: 0.863 Hz; I + II: 9.75 Hz sine, 3.3–3.7 ms; Custom: Rate, Delay (centre) and Depth (the swing, a fraction of the delay). The sound is chorused in stereo (L and R swept in opposite phase, as the Juno). Mix 0.454 = the Juno's dry 1.0 + wet 0.83. Character: clean, or band-limited as a BBD's filters. Works on up to three signals. Time base: the wires' samples as audio at the set rate (databend) or in real time.",
    );
    let mut v = vec![
        Param::choice("mode", "Mode", &CHORUS_MODES, 0),
        Param::log("rate", "Rate", 0.05, 20.0, 0.5, "Hz"),
        Param::log("delay", "Delay", 0.5, 30.0, 3.5, "ms"),
        Param::float("depth", "Depth", 0.0, 1.0, 0.5, ""),
        Param::float("mix", "Mix", 0.0, 1.0, 0.454, ""),
        Param::choice("character", "Character", &CHARACTERS, 0),
    ];
    common_params(&mut v);
    Box::new(Chorus { d, p: ParamSet::new(v), built: 0.0, wire: [None, None, None], snd: [None, None], ph: 0.0, ph_a: 0.0, dl: Vec::new() })
}

/// The chorus's (centre ms, swing ms, LFO rate Hz, sine?) at sample j.
#[inline(always)]
fn ch_shape(mode: usize, pv: &[PV; 6], j: usize) -> (f64, f64, f64, bool) {
    match JUNO.get(mode) {
        Some(&(rate, lo, hi, sine)) => (0.5 * (lo + hi), 0.5 * (hi - lo), rate, sine),
        None => {
            let c = pv[2].at(j) as f64;
            (c, c * pv[3].at(j).clamp(0.0, 1.0) as f64 * 0.95, pv[1].at(j) as f64, false)
        }
    }
}

/// The chorus's delays (samples) for `n` samples at rate `sr`, LFO times `sg` (+1 / −1: the
/// Juno's two outputs swept in opposite phase); returns the phase after.
fn ch_delays(dl: &mut Vec<f64>, n: usize, ph: f64, sr: f64, mode: usize, pv: &[PV; 6], sg: f64, j: impl Fn(usize) -> usize + Sync) -> f64 {
    let sine = JUNO.get(mode).is_some_and(|m| m.3);
    let mut phs = Vec::new();
    let ph = lfo_phases(&mut phs, n, ph, sr, |i| ch_shape(mode, pv, j(i)).2);
    par_fill(dl, n, |i| {
        let lf = if sine { (2.0 * PI * phs[i]).sin() as f32 } else { tri(phs[i]) };
        let (c, w, _, _) = ch_shape(mode, pv, j(i));
        (c + w * sg * lf as f64) * 1e-3 * sr
    });
    ph
}

impl Module for Chorus {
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
        self.wire = [None, None, None];
        self.snd = [None, None];
        self.built = 0.0;
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        let (sr, sound) = frame_setup(io, &self.p);
        let pv: [PV; 6] = std::array::from_fn(|i| io.pv(&self.p, i));
        let mode = self.p.idx("mode").min(3);
        let bbd = self.p.idx("character") == 1;
        if self.built != sr {
            self.wire = [None, None, None];
            self.built = sr;
        }
        self.ph = ch_delays(&mut self.dl, n, self.ph, sr, mode, &pv, 1.0, |i| i);
        let dl = &self.dl;
        let jobs = wires(io);
        run_wires(jobs, &mut self.wire, |_| ModDelay::new(CH_MAX_MS * 1e-3 * sr), |st, x, o| {
            run_moddelay(st, x, o, dl, sr, bbd, |_| 0.0, |k| pv[4].at(k));
        });
        if sound && !io.audio.0.is_empty() {
            let na = io.audio.0.len();
            let (mut dl_l, mut dl_r) = (Vec::new(), Vec::new());
            let ph = ch_delays(&mut dl_l, na, self.ph_a, AUDIO_RATE, mode, &pv, 1.0, |k| jx(k, n, na));
            ch_delays(&mut dl_r, na, self.ph_a, AUDIO_RATE, mode, &pv, -1.0, |k| jx(k, n, na));
            self.ph_a = ph;
            run_sound(io.audio, &mut self.snd, |_| ModDelay::new(CH_MAX_MS * 1e-3 * AUDIO_RATE), |c, st, a| {
                let x = a.to_vec();
                run_moddelay(st, &x, a, if c == 0 { &dl_l } else { &dl_r }, AUDIO_RATE, bbd, |_| 0.0, |k| pv[4].at(jx(k, n, na)));
            });
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

// ---------------------------------------------------------------------------
// Phaser (MXR Phase 90)
// ---------------------------------------------------------------------------

pub const PHASER_STAGES: [&str; 5] = ["4 (Phase 90)", "2 (Phase 45)", "6", "8", "12"];
const STAGE_N: [usize; 5] = [4, 2, 6, 8, 12];

#[derive(Clone, Default)]
struct PhaseSt {
    z: [f32; 12],
    last: f32,
}

pub struct Phaser {
    d: Desc,
    p: ParamSet,
    wire: [Option<PhaseSt>; 3],
    snd: [Option<PhaseSt>; 2],
    ph: f64,
    ph_a: f64,
    cf: Vec<f32>,
}

pub fn phaser() -> Box<dyn Module> {
    let d = fx_desc(
        "fx_phaser",
        Category::Process,
        "Phaser after the MXR Phase 90: identical first-order all-pass stages (47 nF with 24 kΩ in parallel with a JFET) whose corner a triangle LFO sweeps, mixed 50 / 50 with the dry signal (two notches with four stages). Speed: the LFO; Stages: 4 (Phase 90), 2 (Phase 45) or more; Feedback: the last stage back to the first (the Block logo's R28; 0 = the Script logo); Sweep from / to: the stages' corner range (141 Hz: 24 kΩ alone). Works on up to three signals and on the sound. Time base: the wires' samples as audio at the set rate (databend) or in real time.",
    );
    let mut v = vec![
        Param::log("speed", "Speed", 0.05, 10.0, 0.5, "Hz"),
        Param::choice("stages", "Stages", &PHASER_STAGES, 0),
        Param::float("feedback", "Feedback", 0.0, 0.9, 0.0, ""),
        Param::log("sweep_lo", "Sweep from", 20.0, 20000.0, 141.0, "Hz"),
        Param::log("sweep_hi", "Sweep to", 20.0, 20000.0, 3500.0, "Hz"),
        Param::float("mix", "Mix", 0.0, 1.0, 0.5, ""),
    ];
    common_params(&mut v);
    Box::new(Phaser { d, p: ParamSet::new(v), wire: [None, None, None], snd: [None, None], ph: 0.0, ph_a: 0.0, cf: Vec::new() })
}

/// The stages' all-pass coefficient per sample: the JFETs' conductance follows the LFO's
/// control voltage, so the corner moves linearly between the sweep's ends; bilinear with
/// prewarping, c = (tan(π f / sr) − 1) / (tan(π f / sr) + 1). Returns the phase after.
fn ph_coefs(cf: &mut Vec<f32>, n: usize, ph: f64, sr: f64, pv: &[PV; 6], j: impl Fn(usize) -> usize + Sync) -> f64 {
    let mut phs = Vec::new();
    let ph = lfo_phases(&mut phs, n, ph, sr, |i| pv[0].at(j(i)) as f64);
    let k0 = PI / sr;
    let top = 0.49 * sr;
    par_fill(cf, n, |i| {
        let jj = j(i);
        let (lo, hi) = (pv[3].at(jj) as f64, pv[4].at(jj) as f64);
        let fc = (lo + (hi - lo) * 0.5 * (tri(phs[i]) as f64 + 1.0)).clamp(1.0, top);
        let t = (k0 * fc).tan();
        ((t - 1.0) / (t + 1.0)) as f32
    });
    ph
}

fn run_phaser(st: &mut PhaseSt, x: &[f32], o: &mut [f32], cf: &[f32], ns: usize, fb: &PV, mix: &PV, j: impl Fn(usize) -> usize) {
    // (the stage count fixed at compile time, each its own loop)
    match ns {
        2 => phaser_n::<2>(st, x, o, cf, fb, mix, j),
        4 => phaser_n::<4>(st, x, o, cf, fb, mix, j),
        6 => phaser_n::<6>(st, x, o, cf, fb, mix, j),
        8 => phaser_n::<8>(st, x, o, cf, fb, mix, j),
        _ => phaser_n::<12>(st, x, o, cf, fb, mix, j),
    }
}

fn phaser_n<const N: usize>(st: &mut PhaseSt, x: &[f32], o: &mut [f32], cf: &[f32], fb: &PV, mix: &PV, j: impl Fn(usize) -> usize) {
    let mut zs = [0.0f32; N];
    zs.copy_from_slice(&st.z[..N]);
    let mut last = st.last;
    // without feedback the samples do not wait on each other's last stage (the sum with 0 ·
    // the last output dropped: the same but for the sign of a zero)
    let nofb = fb.is_const() && fb.at(0) == 0.0;
    let (mc, m0) = (mix.is_const(), mix.at(0));
    for k in 0..x.len() {
        let c = cf[k];
        let mut s = if nofb { x[k] } else { x[k] + fb.at(j(k)) * last };
        for z in zs.iter_mut() {
            // first-order all-pass (c + z⁻¹) / (1 + c z⁻¹), transposed direct form II
            let y = c * s + *z;
            *z = s - c * y;
            s = y;
        }
        last = s;
        let m = if mc { m0 } else { mix.at(j(k)) };
        o[k] = x[k] + m * (s - x[k]);
    }
    st.z[..N].copy_from_slice(&zs);
    st.last = last;
}

impl Module for Phaser {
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
        self.wire = [None, None, None];
        self.snd = [None, None];
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        let (sr, sound) = frame_setup(io, &self.p);
        let pv: [PV; 6] = std::array::from_fn(|i| io.pv(&self.p, i));
        let ns = STAGE_N[self.p.idx("stages").min(4)];
        self.ph = ph_coefs(&mut self.cf, n, self.ph, sr, &pv, |i| i);
        let cf = &self.cf;
        let jobs = wires(io);
        run_wires(jobs, &mut self.wire, |_| PhaseSt::default(), |st, x, o| run_phaser(st, x, o, cf, ns, &pv[2], &pv[5], |k| k));
        if sound && !io.audio.0.is_empty() {
            let na = io.audio.0.len();
            let mut ca = Vec::new();
            self.ph_a = ph_coefs(&mut ca, na, self.ph_a, AUDIO_RATE, &pv, |k| jx(k, n, na));
            run_sound(io.audio, &mut self.snd, |_| PhaseSt::default(), |_, st, a| {
                let x = a.to_vec();
                run_phaser(st, &x, a, &ca, ns, &pv[2], &pv[5], |k| jx(k, n, na));
            });
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

// ---------------------------------------------------------------------------
// Echo (Roland RE-201 tape echo / digital delay)
// ---------------------------------------------------------------------------

pub const ECHO_TYPES: [&str; 2] = ["Tape echo (RE-201)", "Digital delay"];
/// RE-201 playback head sets: the mode selector's echo positions 1, 2, 3, 4 and the head sets
/// of 8, 10, 11 (on the unit those three add its spring reverb, not modelled here).
pub const ECHO_HEADS: [&str; 7] = ["1", "2", "3", "2 + 3", "1 + 2", "1 + 3", "1 + 2 + 3"];
const HEAD_SETS: [[bool; 3]; 7] = [[true, false, false], [false, true, false], [false, false, true], [false, true, true], [true, true, false], [true, false, true], [true, true, true]];
/// Head 2 and 3 delays as multiples of head 1's (RE-201: 69 / 131 / 189 ms to 177 / 337 / 489 ms).
const HEAD_RATIO: [f64; 3] = [1.0, 1.90, 2.75];
/// Longest delays (s): tape head 3 at the slowest speed with wow margin; the digital delay.
const TAPE_MAX: f64 = 0.177 * 2.75 * 1.02;
const DIG_MAX: f64 = 0.8;
/// Shelving split frequencies of the echo's tone controls (Hz): bass below, treble above.
const BASS_HZ: f64 = 150.0;
const TREBLE_HZ: f64 = 3000.0;

/// One channel (tape track) of the echo.
#[derive(Clone)]
struct EchoSt {
    r: Ring,
    /// Record: AC coupling, tape bandwidth; return: the bass / treble shelves' low-passes.
    dc: Dc,
    tape: Lp1,
    bass: Lp1,
    treb: Lp1,
    rng: u64,
}

impl EchoSt {
    fn new(max_s: f64, seed: u64) -> Self {
        EchoSt { r: Ring::new(max_s as usize + 8), dc: Dc::default(), tape: Lp1::default(), bass: Lp1::default(), treb: Lp1::default(), rng: seed | 1 }
    }
}

/// xorshift64*: uniform −1…1.
#[inline(always)]
fn noise(s: &mut u64) -> f32 {
    *s ^= *s >> 12;
    *s ^= *s << 25;
    *s ^= *s >> 27;
    ((s.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f32) * (2.0 / 16_777_216.0) - 1.0
}

/// splitmix64 (seeds).
fn mix64(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// The tape transport, shared by every track (the wires stay aligned): wow (0.5 Hz), flutter
/// (7.5 Hz) and a slow random drift of the speed.
#[derive(Clone)]
struct Transport {
    ph: [f64; 2],
    drift: f64,
    rng: u64,
}

/// Soft clip of the tape's record level (Padé tanh, exact enough below ±3, flat beyond).
#[inline(always)]
fn tape_clip(x: f32) -> f32 {
    let x = x.clamp(-3.0, 3.0);
    x * (27.0 + x * x) / (27.0 + 9.0 * x * x)
}

pub struct Echo {
    d: Desc,
    p: ParamSet,
    built: (f64, usize),
    salt: u64,
    wire: [Option<EchoSt>; 3],
    snd: [Option<EchoSt>; 2],
    tr: Transport,
    tr_a: Transport,
    /// Per sample: head 1's delay (samples), the tape bandwidth coefficient.
    d1: Vec<f64>,
    tb: Vec<f32>,
}

pub fn echo() -> Box<dyn Module> {
    let d = fx_desc(
        "fx_echo",
        Category::Time,
        "Echo: a Roland RE-201 Space Echo tape loop — three playback heads (head 1 at 69–177 ms by the Repeat rate, head 2 at 1.90 ×, head 3 at 2.75 ×; the mode selector's head sets), Intensity (repeats; self-oscillation near the top), Echo volume, Bass and Treble on the echoes, wow and flutter, record saturation, the tape's bandwidth and hiss — or a clean digital delay (12.5–800 ms, Intensity = feedback). The echoes are AC coupled (tape records no DC). Works on up to three signals (one tape, a track each) and on the sound. Time base: the wires' samples as audio at the set rate (databend) or in real time.",
    );
    let mut v = vec![
        Param::choice("type", "Type", &ECHO_TYPES, 0),
        Param::float("delay1", "Head 1 delay", 69.0, 177.0, 120.0, "ms"),
        Param::choice("heads", "Heads", &ECHO_HEADS, 0),
        Param::float("intensity", "Intensity", 0.0, 1.2, 0.45, ""),
        Param::float("echo_vol", "Echo volume", 0.0, 1.5, 0.7, ""),
        Param::float("bass", "Bass", -12.0, 12.0, 0.0, "dB"),
        Param::float("treble", "Treble", -12.0, 12.0, 0.0, "dB"),
        Param::float("wow", "Wow/flutter", 0.0, 1.0, 0.3, ""),
        Param::float("sat", "Saturation", 0.0, 1.0, 0.3, ""),
        Param::float("hiss", "Tape hiss", 0.0, 1.0, 0.0, ""),
        Param::log("dtime", "Digital time", 12.5, 800.0, 300.0, "ms"),
    ];
    common_params(&mut v);
    let tr = Transport { ph: [0.0, 0.37], drift: 0.0, rng: 1 };
    Box::new(Echo { d, p: ParamSet::new(v), built: (0.0, 9), salt: 0, wire: [None, None, None], snd: [None, None], tr: tr.clone(), tr_a: tr, d1: Vec::new(), tb: Vec::new() })
}

/// Head 1's delay (samples) and the tape bandwidth coefficient per sample for `n` samples at
/// rate `sr` (tape: speed with wow and flutter; digital: the delay time).
fn echo_ctl(d1: &mut Vec<f64>, tb: &mut Vec<f32>, n: usize, sr: f64, tape: bool, tr: &mut Transport, pv: &[PV; 11], j: impl Fn(usize) -> usize + Sync) {
    if !tape {
        par_fill(d1, n, |i| pv[10].at(j(i)) as f64 * 1e-3 * sr);
        tb.clear();
        tb.resize(n, 1.0);
        return;
    }
    // the transport in order (wow and flutter phases, the random drift), the speeds and the
    // bandwidth from them in parallel
    let a_drift = 2.0 * PI * 0.2 / sr;
    // (v0.8.158) Wow/flutter a constant 0 (not modulated): the deviation is 0 × (a finite
    // sum: sines, the drift kept within ±1) = ±0, and 1 − (±0) = 1 exactly, so the speed is
    // `base · 1 · sr` = `base · sr` (× 1 changes no value) — without the two sines per sample
    // nor the stored transport states; the transport still runs below, exactly as before.
    let still = pv[7].is_const() && pv[7].at(0) == 0.0;
    let mut st: Vec<[f64; 3]> = Vec::with_capacity(if still { 0 } else { n });
    for _ in 0..n {
        if !still {
            st.push([tr.ph[0], tr.ph[1], tr.drift]);
        }
        tr.ph[0] += 0.5 / sr;
        tr.ph[1] += 7.5 / sr;
        for p in tr.ph.iter_mut() {
            if *p >= 1.0 {
                *p -= 1.0;
            }
        }
        tr.drift += (noise(&mut tr.rng) as f64 - tr.drift) * a_drift;
    }
    if still {
        par_fill(d1, n, |i| pv[1].at(j(i)) as f64 * 1e-3 * sr);
    } else {
        par_fill(d1, n, |i| {
            let jj = j(i);
            let base = pv[1].at(jj) as f64 * 1e-3;
            let w = pv[7].at(jj) as f64;
            let [p0, p1, drift] = st[i];
            // peak speed deviation at full Wow & flutter: 0.3 % wow + 0.1 % flutter + 0.2 %
            // drift (a worn transport)
            let dev = w * (0.003 * (2.0 * PI * p0).sin() + 0.001 * (2.0 * PI * p1).sin() + 0.002 * drift);
            base * (1.0 - dev) * sr
        });
    }
    // tape bandwidth: 8 kHz at the fastest speed, falling with it (Head 1 delay's, not the
    // wow's: once when the knob does not move)
    let bw = |jj: usize| lp_coef(8000.0 * 0.069 / (pv[1].at(jj) as f64 * 1e-3), sr);
    if pv[1].is_const() {
        tb.clear();
        tb.resize(n, bw(0));
    } else {
        par_fill(tb, n, |i| bw(j(i)));
    }
}

#[allow(clippy::too_many_arguments)]
fn run_echo(st: &mut EchoSt, x: &[f32], o: &mut [f32], d1: &[f64], tb: &[f32], sr: f64, tape: bool, heads: [bool; 3], pv: &[PV; 11], j: impl Fn(usize) -> usize) {
    let dcr = dc_coef(if tape { 40.0 } else { 10.0 }, sr);
    let (cb, ct) = (lp_coef(BASS_HZ, sr), lp_coef(TREBLE_HZ, sr));
    let top = (st.r.b.len() - 4) as f64;
    let consts = [pv[5].is_const(), pv[6].is_const()];
    let g0 = [10f32.powf(pv[5].at(0) / 20.0) - 1.0, 10f32.powf(pv[6].at(0) / 20.0) - 1.0];
    // each head's age (read before the sample's write: age d − 1 is d samples ago)
    let age = |k: usize, h: usize| if tape { (d1[k] * HEAD_RATIO[h] - 1.0).clamp(2.0, top) } else { (d1[k] - 1.0).clamp(2.0, top) };
    let hs_on: Vec<usize> = if tape { (0..3).filter(|&h| heads[h]).collect() } else { vec![0] };
    // blocks no longer than the shortest echo: every read of a block lies before it (the
    // ages read back by i within the block keep their samples and fractions exactly)
    // (a lower bound of every age: the shortest delay with the shortest head)
    let rmin = if tape { hs_on.iter().map(|&h| HEAD_RATIO[h]).fold(f64::MAX, f64::min) } else { 1.0 };
    let amin = (d1.iter().fold(f64::MAX, |m, &d| m.min(d)) * rmin - 1.0).clamp(2.0, top);
    let bmax = ((amin.floor() as usize).saturating_sub(1)).max(1);
    let (mut e, mut rec) = (vec![0.0f32; bmax.min(x.len())], vec![0.0f32; bmax.min(x.len())]);
    let mut k0 = 0;
    while k0 < x.len() {
        let n = bmax.min(x.len() - k0);
        // the playback heads, and the hiss on playback (−50 dB re 1 V at full)
        for i in 0..n {
            let k = k0 + i;
            let mut v = 0.0;
            for &h in &hs_on {
                v += st.r.tap_frac(age(k, h) - i as f64);
            }
            if tape {
                let hs = pv[9].at(j(k));
                if hs > 0.0 {
                    v += hs * 0.003 * noise(&mut st.rng);
                }
            }
            e[i] = v;
        }
        // record: input + repeats, AC coupled; on tape it saturates (soft clip by the record
        // level) and loses its highs
        for i in 0..n {
            let k = k0 + i;
            let jj = j(k);
            let mut r = st.dc.run(x[k] + pv[3].at(jj) * e[i], dcr);
            if tape {
                let g = 1.0 + 6.0 * pv[8].at(jj);
                r = st.tape.run(tape_clip(g * r) / g, tb[k]);
            }
            rec[i] = r;
        }
        st.r.push_all(&rec[..n]);
        // tone controls on the echo: low and high shelves around 150 Hz and 3 kHz
        for i in 0..n {
            let k = k0 + i;
            let jj = j(k);
            let ei = e[i];
            let lo = st.bass.run(ei, cb);
            let hi = ei - st.treb.run(ei, ct);
            let gb = if consts[0] { g0[0] } else { 10f32.powf(pv[5].at(jj) / 20.0) - 1.0 };
            let gt = if consts[1] { g0[1] } else { 10f32.powf(pv[6].at(jj) / 20.0) - 1.0 };
            o[k] = x[k] + pv[4].at(jj) * (ei + gb * lo + gt * hi);
        }
        k0 += n;
    }
}

impl Module for Echo {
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
        self.wire = [None, None, None];
        self.snd = [None, None];
        self.built = (0.0, 9);
    }
    fn set_salt(&mut self, salt: u64) {
        // (each copy's hiss and drift its own)
        if salt != self.salt {
            self.salt = salt;
            self.wire = [None, None, None];
            self.snd = [None, None];
            self.tr.rng = mix64(salt ^ 0x51) | 1;
            self.tr_a.rng = mix64(salt ^ 0x52) | 1;
        }
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        let (sr, sound) = frame_setup(io, &self.p);
        let pv: [PV; 11] = std::array::from_fn(|i| io.pv(&self.p, i));
        let tape = self.p.idx("type") == 0;
        let heads = HEAD_SETS[self.p.idx("heads").min(6)];
        let ty = usize::from(!tape);
        if self.built != (sr, ty) {
            self.wire = [None, None, None];
            self.snd = [None, None];
            self.built = (sr, ty);
        }
        let max_s = if tape { TAPE_MAX } else { DIG_MAX };
        echo_ctl(&mut self.d1, &mut self.tb, n, sr, tape, &mut self.tr, &pv, |i| i);
        let (d1, tb) = (&self.d1, &self.tb);
        let salt = self.salt;
        let jobs = wires(io);
        run_wires(jobs, &mut self.wire, |c| EchoSt::new(max_s * sr, mix64(salt.wrapping_mul(7) ^ c as u64)), |st, x, o| {
            run_echo(st, x, o, d1, tb, sr, tape, heads, &pv, |k| k);
        });
        if sound && !io.audio.0.is_empty() {
            let na = io.audio.0.len();
            let (mut da, mut ta) = (Vec::new(), Vec::new());
            echo_ctl(&mut da, &mut ta, na, AUDIO_RATE, tape, &mut self.tr_a, &pv, |k| jx(k, n, na));
            run_sound(io.audio, &mut self.snd, |c| EchoSt::new(max_s * AUDIO_RATE, mix64(salt.wrapping_mul(7) ^ (10 + c as u64))), |_, st, a| {
                let x = a.to_vec();
                run_echo(st, &x, a, &da, &ta, AUDIO_RATE, tape, heads, &pv, |k| jx(k, n, na));
            });
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patch::{PMod, Raster};
    use crate::standard::System;

    /// One call of `m` on `n` samples of inputs `ins` (In 1–3) with programme audio `audio`.
    fn run(m: &mut Box<dyn Module>, std: &Standard, ins: [Option<&[f32]>; 3], n: usize, audio: &mut (Vec<f32>, Vec<f32>), frame: u64) -> Vec<Vec<f32>> {
        let r = Raster::new(std);
        let pm: Vec<PMod> = Vec::new();
        let used = [true; 3];
        let mut outs: Vec<Vec<f32>> = (0..3).map(|_| vec![0.0; n]).collect();
        let mut io = Io { std, r: &r, abs: frame * n as u64, frame, n, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
        outs
    }

    fn ntsc() -> Standard {
        Standard::new(System::NtscM)
    }

    fn impulse(n: usize, at: usize) -> Vec<f32> {
        let mut v = vec![0.0; n];
        v[at] = 1.0;
        v
    }

    #[test]
    fn chorus_delays_by_its_setting_in_both_time_bases() {
        let std = ntsc();
        for (tb, rate, want) in [(0.0, 48000.0, 96usize), (1.0, 48000.0, (2e-3 * std.fs).round() as usize)] {
            let mut m = chorus();
            let p = m.params_mut();
            p.set("mode", 3.0);
            p.set("delay", 2.0);
            p.set("depth", 0.0);
            p.set("mix", 1.0);
            p.set("timebase", tb);
            p.set("arate", rate);
            let n = want + 200;
            let x = impulse(n, 10);
            let o = run(&mut m, &std, [Some(&x), None, None], n, &mut (Vec::new(), Vec::new()), 0);
            // (the real-time delay is 28 636.4 samples: its impulse falls between two)
            let pk = o[0].iter().enumerate().max_by(|a, b| a.1.abs().total_cmp(&b.1.abs())).unwrap();
            assert!(pk.0.abs_diff(10 + want) <= 1, "time base {tb}: peak at {} (value {})", pk.0, pk.1);
            let sum: f32 = o[0].iter().sum();
            assert!((sum - 1.0).abs() < 1e-3 && *pk.1 > 0.5, "{} {}", pk.1, sum);
            // an open input's output is silent
            assert!(o[1].iter().all(|&v| v == 0.0));
        }
    }

    #[test]
    fn delay_effects_keep_dc() {
        // a constant passes at unity gain once the delays have filled (the flanger's
        // regeneration is AC coupled; the phaser's stages are all-passes)
        let std = ntsc();
        for (name, mut m) in [("chorus", chorus()), ("flanger", flanger()), ("phaser", phaser())] {
            let n = 40000;
            let x = vec![0.3f32; n];
            let mut out = Vec::new();
            for f in 0..4 {
                out = run(&mut m, &std, [Some(&x), None, None], n, &mut (Vec::new(), Vec::new()), f)[0].clone();
            }
            let e = out[n - 1000..].iter().map(|v| (v - 0.3).abs()).fold(0.0f32, f32::max);
            assert!(e < 2e-3, "{name}: {e}");
        }
    }

    #[test]
    fn phaser_notches_where_four_stages_make_180_degrees() {
        // four stages at corner fc: −180° (a notch with the 50 / 50 mix) at fc · tan(22.5°)
        let std = ntsc();
        let sr = 48000.0;
        let fc = 1000.0;
        let gain = |f: f64| {
            let mut m = phaser();
            let p = m.params_mut();
            p.set("sweep_lo", fc as f32);
            p.set("sweep_hi", fc as f32);
            p.set("arate", sr as f32);
            let n = 48000;
            let x: Vec<f32> = (0..n).map(|i| (2.0 * PI * f * i as f64 / sr).sin() as f32).collect();
            let o = run(&mut m, &std, [Some(&x), None, None], n, &mut (Vec::new(), Vec::new()), 0);
            (o[0][n / 2..].iter().map(|v| v * v).sum::<f32>() / (n / 2) as f32 * 2.0).sqrt()
        };
        let notch = fc * (PI / 8.0).tan();
        assert!(gain(notch) < 0.01, "notch {}", gain(notch));
        assert!(gain(fc) > 0.6, "corner {}", gain(fc));
        let notch2 = fc * (3.0 * PI / 8.0).tan();
        assert!(gain(notch2) < 0.01, "second notch {}", gain(notch2));
    }

    #[test]
    fn tape_echo_heads_sit_at_the_re201_ratios() {
        let std = ntsc();
        let mut m = echo();
        let p = m.params_mut();
        p.set("heads", 6.0);
        p.set("delay1", 100.0);
        p.set("wow", 0.0);
        p.set("sat", 0.0);
        p.set("intensity", 0.0);
        p.set("arate", 20000.0);
        p.set("echo_vol", 1.0);
        let n = 8000;
        let x = impulse(n, 0);
        let o = run(&mut m, &std, [Some(&x), None, None], n, &mut (Vec::new(), Vec::new()), 0);
        // the tape's bandwidth smears each echo over a few samples: its peak sits at the head
        for want in [2000usize, 3800, 5500] {
            let pk = (want - 20..want + 20).max_by(|&a, &b| o[0][a].total_cmp(&o[0][b])).unwrap();
            assert!(pk.abs_diff(want) <= 3, "echo near {want} peaks at {pk}");
            assert!(o[0][pk] > 0.05, "{}", o[0][pk]);
        }
    }

    #[test]
    fn digital_echo_repeats_decay_by_the_feedback() {
        let std = ntsc();
        let mut m = echo();
        let p = m.params_mut();
        p.set("type", 1.0);
        p.set("dtime", 50.0);
        p.set("intensity", 0.5);
        p.set("echo_vol", 1.0);
        p.set("arate", 20000.0);
        let n = 4000;
        let x = impulse(n, 0);
        let o = run(&mut m, &std, [Some(&x), None, None], n, &mut (Vec::new(), Vec::new()), 0);
        let (a, b) = (o[0][1000], o[0][2000]);
        assert!((a - 1.0).abs() < 0.01 && (b / a - 0.5).abs() < 0.01, "{a} {b}");
    }

    #[test]
    fn juno_sweeps_its_two_sides_in_opposite_phase() {
        let std = ntsc();
        let mut m = chorus();
        m.params_mut().set("mix", 1.0);
        let na = 48000;
        let tone: Vec<f32> = (0..na).map(|i| (2.0 * PI * 1000.0 * i as f64 / 48000.0).sin() as f32).collect();
        let mut audio = (tone.clone(), tone);
        let n = 1000;
        let x = vec![0.0; n];
        run(&mut m, &std, [Some(&x), None, None], n, &mut audio, 0);
        // the delays move apart: the sides differ, by up to the swing's 3.7 ms
        let diff: f32 = audio.0.iter().zip(&audio.1).skip(1000).map(|(a, b)| (a - b).abs()).sum::<f32>() / (na - 1000) as f32;
        assert!(diff > 0.1, "{diff}");
    }

    /// The echo as it ran sample by sample (v0.8.140), for the block version to be held to.
    #[allow(clippy::too_many_arguments)]
    fn run_echo_ref(st: &mut EchoSt, x: &[f32], o: &mut [f32], d1: &[f64], tb: &[f32], sr: f64, tape: bool, heads: [bool; 3], pv: &[PV; 11]) {
        let dcr = dc_coef(if tape { 40.0 } else { 10.0 }, sr);
        let (cb, ct) = (lp_coef(BASS_HZ, sr), lp_coef(TREBLE_HZ, sr));
        let top = (st.r.b.len() - 4) as f64;
        for k in 0..x.len() {
            let mut e = 0.0;
            if tape {
                for h in 0..3 {
                    if heads[h] {
                        e += st.r.tap_frac((d1[k] * HEAD_RATIO[h] - 1.0).clamp(2.0, top));
                    }
                }
                let hs = pv[9].at(k);
                if hs > 0.0 {
                    e += hs * 0.003 * noise(&mut st.rng);
                }
            } else {
                e = st.r.tap_frac((d1[k] - 1.0).clamp(2.0, top));
            }
            let mut rec = st.dc.run(x[k] + pv[3].at(k) * e, dcr);
            if tape {
                let g = 1.0 + 6.0 * pv[8].at(k);
                rec = st.tape.run(tape_clip(g * rec) / g, tb[k]);
            }
            st.r.push(rec);
            let lo = st.bass.run(e, cb);
            let hi = e - st.treb.run(e, ct);
            let gb = 10f32.powf(pv[5].at(k) / 20.0) - 1.0;
            let gt = 10f32.powf(pv[6].at(k) / 20.0) - 1.0;
            o[k] = x[k] + pv[4].at(k) * (e + gb * lo + gt * hi);
        }
    }


    #[test]
    fn echo_blocks_are_its_samples_bit_for_bit() {
        let vals = [0.0f32, 120.0, 6.0, 0.9, 0.7, 3.0, -4.0, 0.6, 0.5, 0.4, 40.0];
        let pv: [PV; 11] = std::array::from_fn(|i| PV::constant(vals[i]));
        for (sr, tape) in [(44100.0, true), (8000.0, true), (44100.0, false)] {
            let n = 30000;
            let mut tr = Transport { ph: [0.0, 0.37], drift: 0.0, rng: 7 };
            let (mut d1, mut tb) = (Vec::new(), Vec::new());
            echo_ctl(&mut d1, &mut tb, n, sr, tape, &mut tr, &pv, |i| i);
            let x: Vec<f32> = (0..n).map(|i| if i % 5000 < 30 { 0.8 } else { 0.1 * (i as f32 * 0.05).sin() }).collect();
            let max_s = if tape { TAPE_MAX } else { DIG_MAX };
            let mut a = EchoSt::new(max_s * sr, 11);
            let mut b = EchoSt::new(max_s * sr, 11);
            let (mut oa, mut ob) = (vec![0.0f32; n], vec![0.0f32; n]);
            run_echo_ref(&mut a, &x, &mut oa, &d1, &tb, sr, tape, [true, true, true], &pv);
            run_echo(&mut b, &x, &mut ob, &d1, &tb, sr, tape, [true, true, true], &pv, |k| k);
            assert!(oa.iter().zip(&ob).all(|(p, q)| p.to_bits() == q.to_bits()), "rate {sr}, tape {tape}");
        }
    }

    /// (v0.8.141) Reference outputs for the optimisation work (ignored; run by hand):
    /// FX_REF=<dir>, FX_REF_IN=<composite f32 volts>: each effect (its defaults, and the
    /// variants listed) on three wires (the composite, half of it, its negative) for three
    /// frames with a stereo sound, every output written as f32 raw.
    #[test]
    #[ignore]
    fn fx_ref() {
        let (Ok(dir), Ok(inp)) = (std::env::var("FX_REF"), std::env::var("FX_REF_IN")) else { return };
        let b = std::fs::read(inp).unwrap();
        let x: Vec<f32> = b.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
        let std = ntsc();
        let n = 477_750;
        let na = 1602;
        type Mk = fn() -> Box<dyn Module>;
        let runs: [(&str, Mk, &[(&str, f32)]); 7] = [
            ("flanger", flanger, &[("character", 1.0)]),
            ("chorus", chorus, &[]),
            ("chorus3", chorus, &[("mode", 2.0)]),
            ("phaser", phaser, &[("feedback", 0.5), ("stages", 4.0)]),
            ("phaser0", phaser, &[]),
            ("echo", echo, &[("hiss", 0.3), ("heads", 6.0)]),
            ("echo_dig", echo, &[("type", 1.0)]),
        ];
        let only = std::env::var("FX_REF_ONLY").ok();
        for (name, mk, set) in runs {
            if only.as_deref().is_some_and(|o| !o.split(',').any(|s| s == name)) {
                continue;
            }
            let mut m = mk();
            for &(k, v) in set {
                m.params_mut().set(k, v);
            }
            let mut out: Vec<Vec<f32>> = vec![Vec::new(); 5];
            let t = std::time::Instant::now();
            for f in 0..(x.len() / n) as u64 {
                let a = &x[f as usize * n..(f as usize + 1) * n];
                let half: Vec<f32> = a.iter().map(|v| 0.5 * v).collect();
                let neg: Vec<f32> = a.iter().map(|v| -v).collect();
                let mut au: (Vec<f32>, Vec<f32>) = ((0..na).map(|i| (0.01 * (i as f32 + f as f32 * na as f32)).sin() * 0.5).collect(), (0..na).map(|i| (0.013 * (i as f32 + f as f32 * na as f32)).cos() * 0.4).collect());
                let o = run(&mut m, &std, [Some(a), Some(&half), Some(&neg)], n, &mut au, f);
                for c in 0..3 {
                    out[c].extend_from_slice(&o[c]);
                }
                out[3].extend_from_slice(&au.0);
                out[4].extend_from_slice(&au.1);
            }
            eprintln!("{name}: {:.1} ms a frame", t.elapsed().as_secs_f64() * 1e3 / (x.len() / n) as f64);
            for (c, v) in out.iter().enumerate() {
                let o: Vec<u8> = v.iter().flat_map(|v| v.to_le_bytes()).collect();
                std::fs::write(format!("{dir}/{name}.{c}.f32"), o).unwrap();
            }
        }
    }
}
