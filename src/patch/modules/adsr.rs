//! ADSR envelope generator (module): a trigger pulse (or a held gate)
//! starts an attack / decay / sustain / release envelope.
//!
//! The envelope core (`Adsr`, `AdsrK`) is shared with the Envelope
//! follower's ADSR output. Here it runs at the video sample rate: the
//! trigger input is read every sample (a rising edge through the threshold
//! starts the envelope), so any pulse — a beat, an onset, an LFO square, a
//! sync pulse — triggers it however short. Trigger mode holds the gate for
//! the Gate time (the pulse's own length does not matter); Gate mode holds
//! it while the input stays above the threshold (release when it falls).
//! Velocity (if patched): the envelope's peak is that input's level at the
//! trigger (0…1). Outputs: Env (Output min → max) and Inverted (max → min).

use super::{desc, Kernel, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Stage {
    Idle,
    Attack,
    Decay,
    Sustain,
    Release,
}

/// Attack / decay / sustain / release.
#[derive(Clone)]
pub(crate) struct Adsr {
    pub(crate) st: Stage,
    pub(crate) y: f64,
    pub(crate) peak: f64,
    /// Linear release: the step per sample (from the level it started at).
    rel_step: f64,
}

impl Default for Adsr {
    fn default() -> Self {
        Adsr { st: Stage::Idle, y: 0.0, peak: 1.0, rel_step: 0.0 }
    }
}

/// Envelope settings (times in samples) and the per-sample coefficients
/// of the exponential curves (made once, not every sample).
#[derive(Clone, Copy)]
pub(crate) struct AdsrK {
    a: f64,
    d: f64,
    s: f64,
    r: f64,
    exp: bool,
    from_zero: bool,
    /// Exponential attack / decay steps, release factor.
    ca: f64,
    cd: f64,
    mr: f64,
}

impl AdsrK {
    /// Attack, decay, release in samples; sustain 0…1; exponential curves;
    /// a retrigger starts from zero (else from the current level).
    pub(crate) fn new(a: f64, d: f64, s: f64, r: f64, exp: bool, from_zero: bool) -> Self {
        AdsrK {
            a,
            d,
            s,
            r,
            exp,
            from_zero,
            ca: 1.0 - (-(6.0f64.ln()) / a.max(1.0)).exp(),
            cd: 1.0 - (-4.0 / d.max(1.0)).exp(),
            mr: (-4.0 / r.max(1.0)).exp(),
        }
    }
}

impl Adsr {
    pub(crate) fn gate_on(&mut self, vel: f64, k: &AdsrK) {
        self.peak = vel.clamp(0.0, 1.0);
        if k.from_zero {
            self.y = 0.0;
        }
        self.st = Stage::Attack;
    }
    pub(crate) fn gate_off(&mut self, k: &AdsrK) {
        if self.st != Stage::Idle && self.st != Stage::Release {
            self.st = Stage::Release;
            self.rel_step = self.y / k.r.max(1.0);
        }
    }
    /// One sample (times in samples).
    pub(crate) fn step(&mut self, k: &AdsrK) -> f64 {
        let sus = k.s * self.peak;
        match self.st {
            Stage::Idle => self.y = 0.0,
            Stage::Attack => {
                if k.exp {
                    // towards 1.2 × peak (analog style), reaching the peak at A
                    self.y += (1.2 * self.peak - self.y) * k.ca;
                } else {
                    self.y += self.peak / k.a.max(1.0);
                }
                if self.y >= self.peak {
                    self.y = self.peak;
                    self.st = Stage::Decay;
                }
            }
            Stage::Decay => {
                if k.exp {
                    self.y += (sus - self.y) * k.cd;
                    if (self.y - sus).abs() < 1e-4 {
                        self.y = sus;
                        self.st = Stage::Sustain;
                    }
                } else {
                    self.y -= (self.peak - sus) / k.d.max(1.0);
                    if self.y <= sus {
                        self.y = sus;
                        self.st = Stage::Sustain;
                    }
                }
            }
            Stage::Sustain => self.y = sus,
            Stage::Release => {
                if k.exp {
                    self.y *= k.mr;
                } else {
                    self.y -= self.rel_step;
                }
                if self.y <= 1e-4 {
                    self.y = 0.0;
                    self.st = Stage::Idle;
                }
            }
        }
        self.y
    }
}


pub const MODES: &[&str] = &["Trigger (gate time)", "Gate (held while the input is high)"];

/// Parameter indices.
mod ix {
    pub const MODE: usize = 0;
    pub const A: usize = 1;
    pub const D: usize = 2;
    pub const S: usize = 3;
    pub const R: usize = 4;
    pub const GATE: usize = 5;
    pub const CURVE: usize = 6;
    pub const RETRIG: usize = 7;
    pub const THRESH: usize = 8;
    pub const OUT_MIN: usize = 9;
    pub const OUT_MAX: usize = 10;
}

#[derive(Clone)]
struct AdsrGen {
    fs: f64,
    env: Adsr,
    k: AdsrK,
    /// The settings `k` was made from (A, D, S, R, curve, retrigger, fs).
    key: [f64; 7],
    /// The trigger input was above the threshold.
    above: bool,
    /// Trigger mode: gate samples left.
    left: u64,
    /// Mode of the last sample (a change lets go of a held gate).
    mode: bool,
}

impl AdsrGen {
    fn new() -> Self {
        AdsrGen { fs: 14.3e6, env: Adsr::default(), k: AdsrK::new(1.0, 1.0, 0.5, 1.0, true, false), key: [f64::NAN; 7], above: false, left: 0, mode: false }
    }

    /// One sample: `trig` = the trigger input, `vel` = the velocity input if
    /// patched, `p` = parameter values. Returns (Env, Inverted).
    #[inline(always)]
    fn step(&mut self, trig: f32, vel: Option<f32>, p: &[f32]) -> (f32, f32) {
        let (ms, gate_mode) = self.settings(p);
        self.tick(trig, vel, p, ms, gate_mode)
    }
    /// (v0.8.158) `step`'s settings part (the curves remade when a setting changed, a mode
    /// change letting go of the gate) → (samples per ms, Gate mode). Within a block the
    /// settings are constant: once at its start does what every sample did (the samples after
    /// the first found nothing changed — or, with a NaN in the key, made the same curves again).
    #[inline(always)]
    fn settings(&mut self, p: &[f32]) -> (f64, bool) {
        let ms = self.fs / 1000.0;
        let key = [p[ix::A] as f64, p[ix::D] as f64, p[ix::S] as f64, p[ix::R] as f64, p[ix::CURVE] as f64, p[ix::RETRIG] as f64, self.fs];
        if key != self.key {
            // (only when a setting changes: the exponentials are not made
            // every sample)
            self.k = AdsrK::new(key[0] * ms, key[1] * ms, key[2].clamp(0.0, 1.0), key[3] * ms, key[4] >= 0.5, key[5] >= 0.5);
            self.key = key;
        }
        let gate_mode = p[ix::MODE] >= 0.5;
        if gate_mode != self.mode {
            self.env.gate_off(&self.k);
            self.left = 0;
            self.mode = gate_mode;
        }
        (ms, gate_mode)
    }
    /// (v0.8.158) `step`'s per-sample part (after `settings`).
    #[inline(always)]
    fn tick(&mut self, trig: f32, vel: Option<f32>, p: &[f32], ms: f64, gate_mode: bool) -> (f32, f32) {
        let above = trig >= p[ix::THRESH];
        let (rise, fall) = (above && !self.above, !above && self.above);
        self.above = above;
        if rise {
            let v = vel.map_or(1.0, |v| v as f64);
            self.env.gate_on(v, &self.k);
            if !gate_mode {
                self.left = ((p[ix::GATE] as f64).max(0.001) * ms).max(1.0) as u64;
            }
        } else if gate_mode {
            if fall {
                self.env.gate_off(&self.k);
            }
        } else if self.left > 0 {
            self.left -= 1;
            if self.left == 0 {
                self.env.gate_off(&self.k);
            }
        }
        let y = self.env.step(&self.k) as f32;
        let (lo, hi) = (p[ix::OUT_MIN], p[ix::OUT_MAX]);
        (lo + (hi - lo) * y, lo + (hi - lo) * (1.0 - y))
    }
}

impl Kernel for AdsrGen {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        self.fs = std.fs;
    }
    fn reset(&mut self, std: &Standard) {
        *self = AdsrGen::new();
        self.fs = std.fs;
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let vel = if t.has_in[1] { Some(t.ins[1]) } else { None };
        let (a, b) = self.step(t.ins[0], vel, &t.p);
        t.outs[0] = a;
        t.outs[1] = b;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    /// (v0.8.158) The settings once per block (`settings`), then sample by sample (`tick`) —
    /// but where nothing can happen but the trigger input's level being noted, the stretch at
    /// once: Idle until a rising trigger (the envelope stays 0), Sustain until a rising
    /// trigger, the gate falling (Gate mode) or the gate time's last sample (Trigger mode; its
    /// count taken down meanwhile) — the output there the same value every sample. That
    /// stretch's samples are what `tick` gives them (the same expressions on the same values),
    /// and the state after it the same (trigger level, gate count, the envelope's level).
    fn block(&mut self, _b: &super::Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (tr, ve, hv) = (i[0], i[1], h[1]);
        let [o0, o1] = o else { return };
        let n = o0.len();
        let (ms, gate_mode) = self.settings(p);
        let thr = p[ix::THRESH];
        let (lo, hi) = (p[ix::OUT_MIN], p[ix::OUT_MAX]);
        let mut j = 0;
        while j < n {
            // (Idle with a gate count left cannot happen; it would go sample by sample)
            let idle = self.env.st == Stage::Idle && (gate_mode || self.left == 0);
            if idle || self.env.st == Stage::Sustain {
                let mut above = self.above;
                let mut left = self.left;
                let mut e = j;
                while e < n {
                    let a = tr[e] >= thr;
                    // a rising trigger; in Sustain the gate falling (Gate mode) or its time's
                    // last sample (Trigger mode): that sample goes through `tick`
                    if (a && !above) || (!idle && if gate_mode { !a && above } else { left == 1 }) {
                        break;
                    }
                    above = a;
                    if !gate_mode && left > 0 {
                        left -= 1;
                    }
                    e += 1;
                }
                if e > j {
                    (self.above, self.left) = (above, left);
                    // the envelope's step there: Idle 0, Sustain the sustain level
                    let yv = if idle { 0.0 } else { self.k.s * self.env.peak };
                    self.env.y = yv;
                    let y = yv as f32;
                    o0[j..e].fill(lo + (hi - lo) * y);
                    o1[j..e].fill(lo + (hi - lo) * (1.0 - y));
                    j = e;
                    continue;
                }
            }
            let (a, b) = self.tick(tr[j], if hv { Some(ve[j]) } else { None }, p, ms, gate_mode);
            o0[j] = a;
            o1[j] = b;
            j += 1;
        }
    }
}

pub fn adsr() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "adsr",
            Category::Generator,
            "ADSR envelope: a trigger pulse (rising through the threshold) starts an attack / decay / sustain / release envelope — from a beat, onset or bar pulse, an LFO, a sync pulse… Trigger mode holds the gate for the Gate time, whatever the pulse's length; Gate mode holds it while the input stays high and releases when it falls. A new trigger restarts the attack (from the current level, or from zero). Velocity (if patched): the peak is that input's level at the trigger (0…1). Env goes Output min → max, Inverted max → min.",
            &[port("trig", "Trigger / gate"), port("vel", "Velocity")],
            &[port("env", "Env"), port("inv", "Inverted")],
            None,
        ),
        ParamSet::new(vec![
            Param::choice("mode", "Mode", MODES, 0),
            Param::log("attack", "Attack", 0.1, 10000.0, 10.0, "ms"),
            Param::log("decay", "Decay", 1.0, 10000.0, 200.0, "ms"),
            Param::float("sustain", "Sustain", 0.0, 1.0, 0.5, ""),
            Param::log("release", "Release", 1.0, 20000.0, 300.0, "ms"),
            Param::log("gate", "Gate time", 1.0, 10000.0, 100.0, "ms"),
            Param::choice("curve", "Curve", &["Linear", "Exponential"], 1),
            Param::choice("retrig", "Retrigger", &["From current level", "From zero"], 0),
            Param::float("thresh", "Trigger threshold", -1.0, 2.0, 0.5, "V"),
            Param::float("out_min", "Output min", -2.0, 2.0, 0.0, "V"),
            Param::float("out_max", "Output max", -2.0, 2.0, 1.0, "V"),
        ]),
        AdsrGen::new(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 1.0e6;

    fn gen() -> (AdsrGen, Vec<f32>) {
        let mut g = AdsrGen::new();
        g.fs = FS;
        let m = adsr();
        let p: Vec<f32> = m.params().0.iter().map(|q| q.value).collect();
        (g, p)
    }

    /// Trigger mode: a 1-sample pulse gives the whole envelope — attack to
    /// the peak, decay to the sustain, held for the gate time, release to 0.
    #[test]
    fn a_short_pulse_runs_the_whole_envelope() {
        let (mut g, mut p) = gen();
        p[ix::CURVE] = 0.0; // linear: exact times
        let ms = (FS / 1000.0) as usize;
        let mut y = Vec::new();
        for i in 0..800 * ms {
            y.push(g.step(if i == 10 { 1.0 } else { 0.0 }, None, &p).0);
        }
        // attack 10 ms to 1, then decay (200 ms to 0.5: 0.875 after 50 ms);
        // the 100 ms gate ends during the decay (at 0.775): release 300 ms
        assert_eq!(y[5], 0.0);
        assert!((y[10 + 10 * ms] - 1.0).abs() < 1e-3, "{}", y[10 + 10 * ms]);
        assert!((y[10 + 60 * ms] - 0.875).abs() < 0.01, "{}", y[10 + 60 * ms]);
        assert!((y[10 + 100 * ms] - 0.775).abs() < 0.01, "{}", y[10 + 100 * ms]);
        assert!((y[10 + 250 * ms] - 0.775 * 0.5).abs() < 0.01, "{}", y[10 + 250 * ms]);
        assert!(y[10 + 100 * ms] < y[10 + 99 * ms]);
        assert_eq!(*y.last().unwrap(), 0.0);
    }

    /// Gate mode: the level holds at the sustain while the input is high,
    /// releases when it falls; Inverted mirrors Env.
    #[test]
    fn gate_mode_sustains_while_high() {
        let (mut g, mut p) = gen();
        p[ix::MODE] = 1.0;
        let ms = (FS / 1000.0) as usize;
        let mut last = (0.0, 0.0);
        for i in 0..1500 * ms {
            last = g.step(if i < 1000 * ms { 1.0 } else { 0.0 }, None, &p);
            if i == 999 * ms {
                assert!((last.0 - 0.5).abs() < 1e-3, "sustain {}", last.0);
                assert!((last.1 - 0.5).abs() < 1e-3);
            }
        }
        assert!(last.0 < 0.01, "released {}", last.0);
    }

    /// Every pulse retriggers (a pulse train at 4 Hz gives 4 attacks a
    /// second); velocity sets the peak; the threshold is respected.
    #[test]
    fn every_pulse_triggers() {
        let (mut g, mut p) = gen();
        p[ix::A] = 1.0;
        let ms = (FS / 1000.0) as usize;
        let mut peaks = 0;
        let mut prev = 0.0;
        let mut rising = false;
        let mut top = 0.0f32;
        for i in 0..2000 * ms {
            let pulse = if i % (250 * ms) < 20 * ms { 0.8 } else { 0.0 };
            let y = g.step(pulse, Some(0.6), &p).0;
            if y > prev {
                rising = true;
            } else if rising && y < prev {
                peaks += 1;
                rising = false;
            }
            top = top.max(y);
            prev = y;
        }
        assert_eq!(peaks, 8);
        assert!((top - 0.6).abs() < 0.01, "peak {top}");
        // below the threshold: nothing
        p[ix::THRESH] = 0.9;
        let (mut g2, _) = gen();
        let mut mx = 0.0f32;
        for i in 0..500 * ms {
            mx = mx.max(g2.step(if i % (250 * ms) < 20 * ms { 0.8 } else { 0.0 }, None, &p).0);
        }
        assert_eq!(mx, 0.0);
    }
}
