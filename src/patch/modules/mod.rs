//! Module registry and the per-sample kernel helper.
//!
//! Most synth modules are written as a [`Kernel`]: one function that turns
//! one sample of inputs + parameter values into one sample of outputs. The
//! [`Simple`] wrapper runs it over blocks (with per-sample parameter
//! modulation) and also exposes it as `tick` for 1-sample feedback loops,
//! so each module is written once.

pub mod audiosrc;
pub mod crtx_cam;
pub mod color;
pub mod colorgen;
pub mod sdr;
pub mod rf_tx;
pub mod convert;
pub mod gen;
pub mod io;
pub mod mix;
pub mod process;
pub mod spatial;
pub mod syncsep;
pub mod newproc;
pub mod newfreq;
pub mod newchroma;
pub mod ccd;
pub mod fx;
pub mod reverb;
pub mod codec;
pub mod text;
pub mod digital;
pub mod sampler;
pub mod stat;
pub mod eq;
pub mod time;
pub mod viz;
// analog motion graphics: lumafx, mograph, phosphor, scanproc, vfeedback
// (one file per group; each has list / make / rgb_io)
pub mod lumafx;
pub mod mograph;
pub mod phosphor;
pub mod scanproc;
pub mod vfeedback;
pub mod compsim;
pub mod envf;
pub mod spectrum;
pub mod adsr;
pub mod cornerpin;
pub mod shape3d;
pub mod quadfade;

use super::{wrap, Category, Desc, Io, Module, Raster, Tick};
use crate::stage::ParamSet;
use crate::standard::Standard;

/// A per-sample module body.
pub trait Kernel: Send + Sync + Clone + 'static {
    /// Called before each block / tick run (precompute from base params).
    fn begin(&mut self, _std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {}
    /// Which outputs are patched (called before each block run): a kernel
    /// may skip work for unpatched outputs (their values are not read).
    fn outputs_used(&mut self, _used: &[bool]) {}
    /// One sample: `t.ins` (0 when unpatched; see `t.has_in`), `t.p`
    /// (current parameter values), raster position -> `t.outs`.
    fn sample(&mut self, t: &mut Tick, r: &Raster);
    /// (v0.8.123) `sample` keeps nothing from one sample to the next: its
    /// outputs follow from `t` and the position alone (what it reads of
    /// `self` was set by `begin` / `phases`, or is a cache of values prepared
    /// from the knobs). A 1-sample feedback loop of such kernels then runs
    /// clones of them on pieces of the frame in parallel (`Module::tick_fork`).
    /// A kernel that says so wrongly gives wrong pictures in such loops.
    fn pure(&self) -> bool {
        false
    }
    fn reset(&mut self, _std: &Standard) {}
    /// (v0.8.139) In a 1-sample loop, before `pure` is asked: the modulated knobs (bit i:
    /// parameter i; see `Module::tick_modded`).
    fn tick_modded(&mut self, _modded: u64) {}
    /// (v0.8.139) This instance's noise salt (`Module::set_salt`): a kernel with a random
    /// source seeds it from this, so two instances' noises differ.
    fn set_salt(&mut self, _salt: u64) {}
    /// True when whole lines can be computed independently with clones of
    /// the kernel (no state carried from one line to the next for these
    /// settings), so a block can be split across threads with bit-identical
    /// results. `modded` = indices of parameters modulated per sample.
    fn line_parallel(&self, _p: &ParamSet, _has_in: &[bool], _modded: &[usize]) -> bool {
        false
    }
    /// True when the kernel has a whole-block fast path ([`Kernel::block`])
    /// for these parameter values / patched inputs.
    fn has_block(&self, _p: &[f32], _has: &[bool]) -> bool {
        false
    }
    /// Whole-block fast path, used when no parameter is modulated (and on
    /// each hold group when modulation is held, see `run_groups`): exactly
    /// the arithmetic of `sample`, in the same order, with the per-sample
    /// constants hoisted out (results are bit-identical; the loops are
    /// tight and often vectorised). `ins` = every input (unpatched ones are
    /// zeros, as `sample` sees them), `has` = which are patched, `p` =
    /// parameter values. Chunks start on line boundaries when `line_parallel`.
    fn block(&mut self, _b: &Blk, _has: &[bool], _ins: &[&[f32]], _p: &[f32], _outs: &mut [&mut [f32]]) {}
    /// Parameters that are speeds of a motion (spin °/s, drift /s, wobble
    /// Hz…). [`Simple`] integrates them frame by frame (their value at each
    /// frame's first sample, modulation included) and hands the kernel the
    /// travelled amounts through [`Kernel::phases`]: the kernel uses those
    /// instead of "speed × stream time", which leapt by Δspeed × time (a
    /// huge jump after a few minutes) whenever the speed changed.
    fn rates(&self) -> &[usize] {
        &[]
    }
    /// Travelled amounts (speed unit × s, f64) of [`Kernel::rates`] at frame
    /// `fi` (stream sample / frame length); called before the samples of
    /// every frame a block touches.
    fn phases(&mut self, _fi: u64, _ph: &[f64]) {}
    /// Live values for the module face (see `Module::take_viz`), taken
    /// after each frame.
    fn viz(&mut self) -> Option<crate::patch::Viz> {
        None
    }
}

/// A speed integrated once per frame (see [`Kernel::rates`]): the amount
/// travelled so far. A new frame adds speed × frame period (× frames
/// passed); the same frame again adds nothing; a frame number going back
/// (stream restart) restarts the count from where it is.
#[derive(Clone, Debug, Default)]
pub struct Phase {
    v: f64,
    frame: Option<u64>,
}

impl Phase {
    /// Amount travelled at `frame` with `speed` (per s) over `dt` s frames.
    pub fn at(&mut self, frame: u64, speed: f32, dt: f64) -> f64 {
        match self.frame {
            Some(f) if frame > f => self.v += speed as f64 * dt * (frame - f).min(1 << 20) as f64,
            Some(f) if frame == f => {}
            _ => {}
        }
        self.frame = Some(frame);
        self.v
    }
    pub fn reset(&mut self) {
        *self = Phase::default();
    }
}

/// A kernel's phases for the last two frames (a block may straddle a frame
/// start; samples of the older frame keep its values).
#[derive(Clone, Debug, Default)]
pub struct Phases {
    cur: (u64, Vec<f64>),
    prev: (u64, Vec<f64>),
}

impl Phases {
    pub fn set(&mut self, fi: u64, ph: &[f64]) {
        if fi != self.cur.0 || self.cur.1.is_empty() {
            self.prev = std::mem::take(&mut self.cur);
        }
        self.cur = (fi, ph.to_vec());
    }
    /// Phase k at frame `fi` (0 before any).
    #[inline(always)]
    pub fn get(&self, fi: u64, k: usize) -> f64 {
        let v = if fi == self.prev.0 && fi != self.cur.0 { &self.prev.1 } else { &self.cur.1 };
        v.get(k).copied().unwrap_or(0.0)
    }
}

/// A travelled angle (°) as radians in −2π…2π (exact for any amount: the
/// whole turns are dropped in f64).
#[inline(always)]
pub fn turn_rad(deg: f64) -> f32 {
    ((deg % 360.0) as f32).to_radians()
}

/// Where a block starts.
pub struct Blk<'a> {
    pub r: &'a Raster,
    /// Frame position (line · spl + x) of the block's first sample.
    pub pos: usize,
    /// Stream sample index of the first sample.
    pub abs: u64,
    /// (v0.8.157) The (line, x) of `pos` in the frame (`pos % frame_len` split by `spl`),
    /// given by the caller where it has it (`run_groups` carries it from group to group): `each`
    /// does not divide (it did three divisions per call, a call per hold group).
    pub lx: (usize, usize),
}

impl<'a> Blk<'a> {
    /// (v0.8.157) A block at frame position `pos` (its line and x worked out here).
    pub fn new(r: &'a Raster, pos: usize, abs: u64) -> Self {
        let p = pos % r.frame_len;
        Blk { r, pos, abs, lx: (p / r.spl, p % r.spl) }
    }
    /// Calls `f(j, line, x)` for the n samples of the block (raster position
    /// stepped incrementally, wrapping at the frame end like `Simple`).
    #[inline(always)]
    pub fn each(&self, n: usize, mut f: impl FnMut(usize, usize, usize)) {
        let (spl, flen) = (self.r.spl, self.r.frame_len);
        let (mut line, mut x) = self.lx;
        for j in 0..n {
            f(j, line, x);
            x += 1;
            if x == spl {
                x = 0;
                line += 1;
                if line * spl >= flen {
                    line = 0;
                }
            }
        }
    }
}

/// Run `k` over samples `j0..j1` of the block (outputs indexed from j0).
/// Hot loop: only the patched inputs and the modulated parameters are
/// touched per sample, on slices pre-cut to the range (no bounds checks).
#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn run_range<K: Kernel>(
    k: &mut K,
    mut t: Tick,
    ins: &[Option<&[f32]>],
    pvs: &[super::PV],
    modded: &[usize],
    abs: u64,
    j0: usize,
    j1: usize,
    pos: usize,
    r: &Raster,
    outs: &mut [&mut [f32]],
) {
    let n = j1 - j0;
    let (spl, flen) = (r.spl, r.frame_len);
    let p = (pos + j0) % flen;
    let (mut line, mut x) = (p / spl, p % spl);
    // (fixed arrays, no allocation: `run_groups` calls this per hold group)
    let mut act: [(usize, &[f32]); super::TICK_IN] = [(0, &[][..]); super::TICK_IN];
    let mut na = 0;
    for (i, s) in ins.iter().enumerate().take(super::TICK_IN) {
        if let Some(s) = s {
            act[na] = (i, &s[j0..j1]);
            na += 1;
        }
    }
    let act = &act[..na];
    // ((v0.8.158) with each one's memo of its last modulator value: `PV::at_memo`)
    let mut mods: [(usize, Option<super::PV>, (u32, f32)); super::TICK_P] = [(0, None, (0, 0.0)); super::TICK_P];
    let nm = modded.len().min(super::TICK_P);
    for (m, &i) in mods.iter_mut().zip(modded) {
        let pv = pvs[i].sub(j0, j1);
        *m = (i, Some(pv), pv.memo());
    }
    let mods = &mut mods[..nm];
    let mut ob: [&mut [f32]; super::TICK_OUT] = Default::default();
    let no = outs.len().min(super::TICK_OUT);
    for (d, o) in ob.iter_mut().zip(outs.iter_mut()) {
        *d = &mut o[..n];
    }
    let outs = &mut ob[..no];
    for jj in 0..n {
        for &(i, s) in act {
            // SAFETY: every slice in `act` has length n
            t.ins[i] = unsafe { *s.get_unchecked(jj) };
        }
        for (i, pv, memo) in mods.iter_mut() {
            // (the first nm entries are all set)
            t.p[*i] = pv.as_ref().unwrap().at_memo(jj, memo);
        }
        t.abs = abs + (j0 + jj) as u64;
        t.line = line;
        t.x = x;
        k.sample(&mut t, r);
        for (o, out) in outs.iter_mut().enumerate() {
            // SAFETY: every output slice was cut to length n above
            unsafe { *out.get_unchecked_mut(jj) = t.outs[o] };
        }
        x += 1;
        if x == spl {
            x = 0;
            line += 1;
            if line * spl >= flen {
                line = 0;
            }
        }
    }
}

/// Run `k` over samples `j0..j1` with the modulation held for `hold`
/// samples (`Patch::mod_rate`): within a hold group every parameter is
/// constant, so a kernel with a block fast path runs it on the group (the
/// per-sample constants are computed once per group instead of per sample);
/// others run per sample with the held values. `outs` indexed from j0.
#[allow(clippy::too_many_arguments)]
fn run_groups<K: Kernel>(
    k: &mut K,
    mut t: Tick,
    ins: &[Option<&[f32]>],
    pvs: &[super::PV],
    modded: &[usize],
    abs: u64,
    j0: usize,
    j1: usize,
    pos: usize,
    r: &Raster,
    outs: &mut [&mut [f32]],
    hold: usize,
    zero: &[f32],
) {
    use super::{TICK_IN, TICK_OUT};
    let (spl, flen) = (r.spl, r.frame_len);
    let (ni, np, no) = (ins.len(), pvs.len(), outs.len());
    // (v0.8.157) the raster position carried from group to group (a group never crosses a
    // line: it ends at the line's end at the latest), found once here — before, `(pos + j) %
    // spl` per group and, in `run_range` / `Blk::each`, three more divisions per group. The
    // same positions as before.
    let p = (pos + j0) % flen;
    let (mut line, mut x) = (p / spl, p % spl);
    // (v0.8.157) the patched inputs once (were gathered again per group by `run_range`)
    let mut act: [(usize, &[f32]); TICK_IN] = [(0, &[][..]); TICK_IN];
    let mut na = 0;
    for (i, s) in ins.iter().enumerate().take(TICK_IN) {
        if let Some(s) = s {
            act[na] = (i, s);
            na += 1;
        }
    }
    let act = &act[..na];
    let mut j = j0;
    while j < j1 {
        let len = (hold - x % hold).min(spl - x).min(j1 - j);
        for &i in modded {
            t.p[i] = pvs[i].at(j);
        }
        if k.has_block(&t.p[..np], &t.has_in[..ni]) {
            let mut ob: [&mut [f32]; TICK_OUT] = Default::default();
            for (o, out) in outs.iter_mut().enumerate() {
                ob[o] = &mut out[j - j0..j - j0 + len];
            }
            let ic: [&[f32]; TICK_IN] = std::array::from_fn(|q| if q < ni { ins[q].map_or(&zero[..len], |s| &s[j..j + len]) } else { &[][..] });
            let b = Blk { r, pos: pos + j, abs: abs + j as u64, lx: (line, x) };
            k.block(&b, &t.has_in[..ni], &ic[..ni], &t.p[..np], &mut ob[..no]);
        } else {
            // t.p holds the group's values: nothing to update per sample. (v0.8.157) The
            // group's samples here, as `run_range` ran them (a copy of `t` per group, the
            // patched inputs, the raster position stepped, every output written from
            // `tt.outs`), without its per-group setup.
            let mut tt = t;
            for jj in j..j + len {
                for &(i, s) in act {
                    tt.ins[i] = s[jj];
                }
                tt.abs = abs + jj as u64;
                tt.line = line;
                tt.x = x + (jj - j);
                k.sample(&mut tt, r);
                for (o, out) in outs.iter_mut().enumerate().take(TICK_OUT) {
                    out[jj - j0] = tt.outs[o];
                }
            }
        }
        j += len;
        // (the group ended at its line's end at the latest)
        x += len;
        if x == spl {
            x = 0;
            line += 1;
            if line * spl >= flen {
                line = 0;
            }
        }
    }
}

/// Module made of a [`Kernel`].
pub struct Simple<K: Kernel> {
    pub d: Desc,
    pub p: ParamSet,
    pub k: K,
    /// Integrated speeds of `k.rates()` (same order).
    ph: Vec<Phase>,
}

impl<K: Kernel> Simple<K> {
    pub fn new(d: Desc, p: ParamSet, k: K) -> Self {
        Simple { d, p, k, ph: Vec::new() }
    }
}

impl<K: Kernel> Module for Simple<K> {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.k.reset(std);
        self.ph.clear();
    }
    fn process(&mut self, io: &mut Io) {
        self.k.begin(io.std, io.r, io.abs, io.frame, &self.p);
        self.k.outputs_used(io.used);
        let np = self.p.0.len().min(super::TICK_P);
        let ni = io.ins.len().min(super::TICK_IN);
        let no = io.outs.len().min(super::TICK_OUT);
        let pvs: Vec<super::PV> = (0..np).map(|i| io.pv(&self.p, i)).collect();
        // speeds: integrated at each frame start the block touches (the
        // value there, modulation included)
        if !self.k.rates().is_empty() && io.n > 0 {
            let rates = self.k.rates().to_vec();
            self.ph.resize(rates.len(), Phase::default());
            let fl = io.r.frame_len.max(1) as u64;
            let dt = fl as f64 / io.std.fs;
            let (f0, f1) = (io.abs / fl, (io.abs + io.n as u64 - 1) / fl);
            let mut v = vec![0.0f64; rates.len()];
            for fi in f0..=f1 {
                let j = (fi * fl).saturating_sub(io.abs) as usize;
                for (k, &i) in rates.iter().enumerate() {
                    let sp = pvs.get(i).map_or(0.0, |pv| pv.at(j));
                    v[k] = self.ph[k].at(fi, if sp.is_finite() { sp } else { 0.0 }, dt);
                }
                self.k.phases(fi, &v);
            }
        }
        let mut t = Tick::default();
        for i in 0..ni {
            t.has_in[i] = io.ins[i].is_some();
        }
        for (i, pv) in pvs.iter().enumerate() {
            t.p[i] = pv.base;
        }
        let modded: Vec<usize> = (0..np).filter(|&i| !pvs[i].is_const()).collect();
        let r = io.r;
        let spl = r.spl;
        let pos = io.pos0();
        let ins: Vec<Option<&[f32]>> = (0..ni).map(|i| io.ins[i]).collect();
        let n = io.n;
        let abs = io.abs;
        let threads = rayon::current_num_threads();
        let line_par = threads > 1 && n >= 8 * spl && pos % spl == 0 && self.k.line_parallel(&self.p, &t.has_in[..ni], &modded);
        // Block fast path (nothing modulated): whole lines across threads
        // when the kernel allows it, else one sequential call.
        if modded.is_empty() && self.k.has_block(&t.p[..np], &t.has_in[..ni]) {
            use rayon::prelude::*;
            let cl = if line_par { n.div_ceil(spl).div_ceil(threads * 4).max(2) * spl } else { n };
            // (zeros stand in for unpatched inputs: only if any; (v0.8.157) a slice of the
            // shared frame of zeros, `patch::zeros`, not a new zeroed buffer each frame — the
            // same values)
            let zero = crate::patch::zeros(if ins.iter().any(|s| s.is_none()) { cl.min(n) } else { 0 });
            let mut per: Vec<Vec<&mut [f32]>> = (0..n.div_ceil(cl)).map(|_| Vec::with_capacity(no)).collect();
            for o in io.outs.iter_mut().take(no) {
                for (c, part) in o[..n].chunks_mut(cl).enumerate() {
                    per[c].push(part);
                }
            }
            let (has, p) = (&t.has_in[..ni], &t.p[..np]);
            let run = |k: &mut K, c: usize, outs: &mut Vec<&mut [f32]>| {
                let j0 = c * cl;
                let j1 = (j0 + cl).min(n);
                let ic: Vec<&[f32]> = ins.iter().map(|s| s.map_or_else(|| &zero[..j1 - j0], |s| &s[j0..j1])).collect();
                let b = Blk::new(r, pos + j0, abs + j0 as u64);
                k.block(&b, has, &ic, p, outs);
            };
            if per.len() > 1 {
                // a clone per chunk; the last chunk's clone carries the state on
                let k0 = &self.k;
                let last = per.len() - 1;
                let ks: Vec<Option<K>> = per
                    .par_iter_mut()
                    .enumerate()
                    .map(|(c, outs)| {
                        let mut k = k0.clone();
                        run(&mut k, c, outs);
                        (c == last).then_some(k)
                    })
                    .collect();
                if let Some(k) = ks.into_iter().flatten().next() {
                    self.k = k;
                }
            } else {
                run(&mut self.k, 0, &mut per[0]);
            }
            return;
        }
        // Modulation held for several samples (patch setting): whole hold
        // groups at a time (block fast path where the kernel has one).
        let hold = io.hold.clamp(1, spl);
        if hold > 1 && !modded.is_empty() {
            // ((v0.8.157) the shared zeros, as above)
            let zero = crate::patch::zeros(spl);
            if line_par {
                use rayon::prelude::*;
                let lines = n.div_ceil(spl);
                let cl = lines.div_ceil(threads * 4).max(2) * spl;
                let mut per: Vec<Vec<&mut [f32]>> = (0..n.div_ceil(cl)).map(|_| Vec::with_capacity(no)).collect();
                for o in io.outs.iter_mut().take(no) {
                    for (c, part) in o[..n].chunks_mut(cl).enumerate() {
                        per[c].push(part);
                    }
                }
                let k0 = &self.k;
                let last = per.len() - 1;
                let ks: Vec<Option<K>> = per
                    .into_par_iter()
                    .enumerate()
                    .map(|(c, mut outs)| {
                        let mut k = k0.clone();
                        let j0 = c * cl;
                        run_groups(&mut k, t, &ins, &pvs, &modded, abs, j0, (j0 + cl).min(n), pos, r, &mut outs, hold, &zero);
                        (c == last).then_some(k)
                    })
                    .collect();
                if let Some(k) = ks.into_iter().flatten().next() {
                    self.k = k;
                }
            } else {
                let mut outs: Vec<&mut [f32]> = io.outs.iter_mut().take(no).map(|o| &mut o[..]).collect();
                run_groups(&mut self.k, t, &ins, &pvs, &modded, abs, 0, n, pos, r, &mut outs, hold, &zero);
            }
            return;
        }
        // Line-parallel path: chunks start on line boundaries, each with a
        // clone of the kernel (taken after `begin`).
        if line_par {
            use rayon::prelude::*;
            let lines = n.div_ceil(spl);
            let cl = lines.div_ceil(threads * 4).max(2) * spl;
            let mut per: Vec<Vec<&mut [f32]>> = (0..n.div_ceil(cl)).map(|_| Vec::with_capacity(no)).collect();
            for o in io.outs.iter_mut().take(no) {
                for (c, part) in o[..n].chunks_mut(cl).enumerate() {
                    per[c].push(part);
                }
            }
            let k0 = &self.k;
            let last = per.len() - 1;
            let ks: Vec<Option<K>> = per
                .into_par_iter()
                .enumerate()
                .map(|(c, mut outs)| {
                    let mut k = k0.clone();
                    let j0 = c * cl;
                    run_range(&mut k, t, &ins, &pvs, &modded, abs, j0, (j0 + cl).min(n), pos, r, &mut outs);
                    (c == last).then_some(k)
                })
                .collect();
            // the last chunk's clone carries the kernel state into the next block
            if let Some(k) = ks.into_iter().flatten().next() {
                self.k = k;
            }
            return;
        }
        let mut outs: Vec<&mut [f32]> = io.outs.iter_mut().take(no).map(|o| &mut o[..]).collect();
        run_range(&mut self.k, t, &ins, &pvs, &modded, abs, 0, n, pos, r, &mut outs);
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
    fn can_tick(&self) -> bool {
        true
    }
    fn take_viz(&mut self) -> Option<crate::patch::Viz> {
        self.k.viz()
    }
    fn tick_begin(&mut self, std: &Standard, r: &Raster, abs: u64, frame: u64) {
        self.k.begin(std, r, abs, frame, &self.p);
    }
    fn tick(&mut self, t: &mut Tick, r: &Raster) {
        self.k.sample(t, r);
    }
    fn tick_fork(&self) -> Option<Box<dyn crate::patch::TickFork>> {
        self.k.pure().then(|| Box::new(KFork(self.k.clone())) as Box<dyn crate::patch::TickFork>)
    }
    fn tick_modded(&mut self, modded: u64) {
        self.k.tick_modded(modded);
    }
    fn set_salt(&mut self, salt: u64) {
        self.k.set_salt(salt);
    }
}

/// (v0.8.123) A pure kernel's copy for a parallel run of samples (see
/// `Module::tick_fork`).
struct KFork<K: Kernel>(K);

impl<K: Kernel> crate::patch::TickFork for KFork<K> {
    fn tick(&mut self, t: &mut Tick, r: &Raster) {
        self.0.sample(t, r);
    }
}

/// Whether a module type works on the picture side (R, G, B: before the
/// Encoder / after a Decoder) — (RGB in, RGB out) — for the browser's RGB
/// badges. The analog interface wires (the Encoder's RGB outputs, the TV's
/// and Decoder's RGB inputs) are composite-side signals, not picture RGB.
pub fn rgb_io(id: &str) -> (bool, bool) {
    if let Some(x) = scanproc::rgb_io(id).or_else(|| phosphor::rgb_io(id)).or_else(|| lumafx::rgb_io(id)).or_else(|| vfeedback::rgb_io(id)).or_else(|| mograph::rgb_io(id)) {
        return x;
    }
    match id {
        // RGB in and out (v0.8.138: + the pixel sort, a frame-store effect on R, G, B)
        "rgb_colorizer" | "cospal" | "conv3" | "edges" | "degrader" | "dither" | "tfilter" | "rgb_levels" | "keyer_rgb" | "transform" | "mirror" | "scroll" | "displace" | "stopmotion" | "motionblur" | "blur" | "mosaic" | "jpeg"
        | "datamosh" | "text" | "ascii" | "telecine" | "camera" | "cornerpin" | "shape3d" | "quadfade" | "sort" => (true, true),
        // RGB out only (v0.8.138: + the CRTX camera's picture, which goes into an Encoder)
        "source" | "decoder" | "convert" | "wfg" | "polarizer" | "chem" | "colorizer" | "hsv2rgb" | "crtx_cam" => (false, true),
        // RGB in only
        "encoder" | "rgb2hsv" => (true, false),
        _ => (false, false),
    }
}

/// (v0.8.138) The module browser's tabs a module type is listed under, (Digital, Analog), by
/// what comes out of it — whatever goes in (owner: "Digital TAB will have all modules that have
/// a digital output. regardless of if the input is analog or digital. Same concept for the
/// analog section."): the picture side's R, G, B and the keys and masks made with them
/// (`rgb_io`'s "out") are digital; composite, component, sound, control voltages and radio
/// bands are analog. Both when it gives both: the Source (picture and sound), the Standards
/// converter (picture and composite). A module without outputs goes by its input.
pub fn domains(id: &str, d: &crate::patch::Desc) -> (bool, bool) {
    let (rin, rout) = rgb_io(id);
    if d.outs.is_empty() {
        return (rin, !rin);
    }
    if !rout {
        return (false, true);
    }
    (true, d.outs.iter().any(|p| p.key.starts_with("audio") || p.key == "video"))
}

/// Every module type: (id, name, category). Browser order.
pub fn list() -> Vec<(&'static str, &'static str, Category)> {
    let mut v = vec![
        ("source", "Source (file / bars)", Category::Io),
        ("encoder", "Encoder (RGB -> composite)", Category::Io),
        ("tv", "TV (receiver + screen)", Category::Io),
        ("decoder", "Decoder (composite -> RGB)", Category::Io),
        ("convert", "Standards converter", Category::Io),
        ("sync_split", "Sync splitter", Category::Io),
        ("audio_src", "Audio source (file / desktop)", Category::Io),
        ("crtx_cam", "CRTX camera (virtual camera)", Category::Io),
        // (v0.8.139 modules, placed by the owner in v0.8.140)
        ("chromademod", "Chroma demodulator", Category::Io),
        ("envf", "Envelope follower / beat", Category::Process),
        ("spectrum", "Spectrum bands", Category::Process),
        ("pitch", "Pitch follower", Category::Process),
        ("syncgen", "Sync / ramp generator", Category::Generator),
        ("colorgen", "Color generator (subcarrier)", Category::Generator),
        ("osc", "Oscillator", Category::Generator),
        ("lfo", "LFO", Category::Generator),
        ("adsr", "ADSR envelope", Category::Generator),
        ("noise", "Noise", Category::Generator),
        ("shape", "Shape", Category::Generator),
        ("wfg", "Waveform generator", Category::Generator),
        ("polarizer", "Polarizer waveform generator", Category::Generator),
        ("chem", "Chemical oscillator", Category::Generator),
        ("const", "Constant", Category::Generator),
        ("pll", "Phase-locked loop", Category::Generator),
        ("colorizer", "Colorizer", Category::Color),
        ("rgb_colorizer", "RGB colorizer", Category::Color),
        ("cospal", "Cosine palettes", Category::Color),
        ("hsv2rgb", "HSV -> RGB", Category::Color),
        ("rgb2hsv", "RGB -> HSV / luma", Category::Color),
        ("rgb_levels", "RGB levels", Category::Color),
        ("mixer", "Mixer (4 ch)", Category::Mix),
        ("blend", "Blend (A/B)", Category::Mix),
        ("vca", "VCA / ring mod", Category::Mix),
        ("keyer", "Keyer", Category::Mix),
        ("keyer_rgb", "Keyer (RGB)", Category::Mix),
        ("pip", "Picture in picture", Category::Mix),
        ("quadfade", "Quad square fader (XY)", Category::Mix),
        ("seqswitch", "Sequential switch", Category::Mix),
        ("shaper", "Shaper (functions)", Category::Process),
        ("math", "Math (A op B)", Category::Process),
        ("filter", "Filter", Category::Process),
        ("sh", "Sample & hold", Category::Process),
        ("eq", "Graphical EQ (5 bands)", Category::Process),
        ("sampler", "Sampler (line cut / paste)", Category::Process),
        ("slew", "Slew limiter", Category::Process),
        ("diffint", "Differentiator / integrator", Category::Process),
        ("logic", "Divider / logic", Category::Process),
        ("fshift", "Frequency shifter", Category::Process),
        // ((v0.8.156) placed — owner: "You can classify does unclassified modules." — out of
        // "New, unclassified": the phaser is all-pass filter stages)
        ("fx_phaser", "Phaser", Category::Process),

        ("transform", "Transform (rotate / zoom)", Category::Spatial),
        ("mirror", "Mirror / kaleidoscope", Category::Spatial),
        ("scroll", "Scroll / RGB offset", Category::Spatial),
        ("displace", "Displace", Category::Spatial),
        ("cornerpin", "Corner pin", Category::Spatial),
        ("shape3d", "3D shape", Category::Spatial),
        ("delay", "Delay", Category::Time),
        ("ccd", "CCD / BBD delay line", Category::Time),
        ("stopmotion", "Stop motion", Category::Time),
        ("motionblur", "Motion blur", Category::Time),
        ("tfilter", "Temporal filter", Category::Time),
        // ((v0.8.156) placed: delay lines — the BBD of the flanger and the chorus, the plate's
        // tank, the tape loop — beside the Delay and the CCD / BBD delay line)
        ("fx_reverb", "Reverb (hall, room, plate, spring, convolution)", Category::Time),
        ("fx_flanger", "Flanger", Category::Time),
        ("fx_chorus", "Chorus", Category::Time),
        ("fx_echo", "Echo (tape / digital)", Category::Time),
        ("blur", "Blur", Category::Digital),
        ("mosaic", "Mosaic", Category::Digital),
        ("jpeg", "JPEG artefacts", Category::Digital),
        ("datamosh", "Datamosh", Category::Digital),
        ("conv3", "3×3 convolution", Category::Digital),
        ("edges", "Edges", Category::Digital),
        ("degrader", "Degrader (bit depth)", Category::Digital),
        ("dither", "Dithering", Category::Digital),
        ("sort", "Statistics / sort", Category::Digital),
        // ((v0.8.156) placed: lossy coding, beside the JPEG artefacts and the datamosh)
        ("acodec", "Audio codec (MP3, AAC…)", Category::Digital),
        ("text", "Text", Category::Text),
        ("ascii", "ASCII art", Category::Text),
        ("scope", "Oscilloscope", Category::Visual),
        ("waterfall", "Waterfall (spectrum)", Category::Visual),
    ];
    for (id, name) in wrap::picture_list() {
        v.push((id, name, Category::Picture));
    }
    for (id, name) in wrap::device_list() {
        v.push((id, name, Category::Device));
    }
    v.push(("sdr", "SDR (radio band, waterfall)", Category::Device));
    v.push(("rf_field", "RF field (radio waves)", Category::Device));
    for (id, name) in scanproc::list().into_iter().chain(phosphor::list()).chain(lumafx::list()).chain(vfeedback::list()).chain(mograph::list()) {
        v.push((id, name, Category::Motion));
    }
    v
}

/// (v0.8.116) Module types kept for old patches but no longer offered in the menus: the image
/// stage "Camera (tube / CCD)" (the CRTX tube camera films a real scene now); (v0.8.136, owner:
/// "Archive/remove AC Coupling/tilt module / ... Mains hum / ground loop module / ... Group
/// delay module / ... Amplifier nonlinearity module") the four single-impairment line devices.
/// Old patches that use them still load and run unchanged.
pub const ARCHIVED: &[&str] = &["camera", "ac_coupling", "hum", "group_delay", "nonlinear"];

/// (v0.8.117) Modules the owner marked mastered: done for the release, no more work planned for
/// now. The browser and the add menu put a green dot before their names (owner: "this green dot
/// signifies the module has been mastered ... I need to keep track of which modules are done
/// for release") — (v0.8.156) no longer (owner: "you can remove the green blips from the
/// "mastered" modules"): the list stays as the record of what is done; (v0.8.129) the VCR and the LaserDisc; (v0.8.130) the satellite link;
/// (v0.8.131) the time-base corrector; (v0.8.132) the proc amp (kept as it is: owner, "we'll
/// keep the proc amp module but we won't do much with it"); (v0.8.133) the vision mixer; (v0.8.135)
/// the coax cable; (v0.8.136) the SDR ("mark that module as mastered for now": its face holds the
/// band's degradation knobs) and the RF field.
pub const MASTERED: &[&str] = &["catv", "vcr", "laserdisc", "satellite", "tbc", "procamp", "switcher", "coax", "sdr", "rf_field", "rf"];

/// The modules the browser and the add menu offer: `list()` without the archived ones.
pub fn menu_list() -> Vec<(&'static str, &'static str, Category)> {
    list().into_iter().filter(|m| !ARCHIVED.contains(&m.0)).collect()
}

/// Display name of a module type.
pub fn name_of(kind: &str) -> &'static str {
    list().into_iter().find(|m| m.0 == kind).map(|m| m.1).unwrap_or("?")
}

/// Create a module by type id (reset for `std`).
/// (v0.8.143, owner: "There is a discrepency where the knob allows you to chose a bitrate but
/// the bitrates are fixed values. either fix this or make it a knob that snaps to said bitrate
/// values") A knob that stops at a set of values, by the module's other settings: the audio
/// codec's Bitrate at its codec's bitrates. None: a free knob.
pub fn knob_steps(kind: &str, ps: &ParamSet, key: &str) -> Option<&'static [u32]> {
    match (kind, key) {
        ("acodec", "kbps") => codec::kbps_steps(ps.idx("codec")),
        _ => None,
    }
}

/// The step nearest `v` (log distance — the coders' own rule).
pub fn snap_to(steps: &[u32], v: f32) -> f32 {
    let l = v.max(1e-6).ln();
    steps.iter().map(|&s| s as f32).min_by(|a, b| (a.ln() - l).abs().total_cmp(&(b.ln() - l).abs())).unwrap_or(v)
}

/// Every stepped knob of a module put on its nearest step (after an edit: another codec moves
/// the bitrate to its nearest bitrate; on loading a patch).
pub fn snap_params(kind: &str, ps: &mut ParamSet) {
    for i in 0..ps.0.len() {
        if let Some(st) = knob_steps(kind, ps, ps.0[i].key) {
            ps.0[i].value = snap_to(st, ps.0[i].value);
        }
    }
}

/// What a knob shows instead of its number (None: its number): the audio codec's Bitrate for
/// a codec whose rate its format fixes (NICAM-728, IMA ADPCM, G.711 — the knob does nothing).
pub fn knob_text(kind: &str, ps: &ParamSet, key: &str) -> Option<String> {
    match (kind, key) {
        ("acodec", "kbps") => codec::fixed_rate_text(ps.idx("codec")).map(String::from),
        _ => None,
    }
}

pub fn make(kind: &str, std: &Standard) -> Option<Box<dyn Module>> {
    let mut m: Box<dyn Module> = match kind {
        "source" => Box::new(io::Source::new(std)),
        "encoder" => Box::new(io::EncoderM::new(std)),
        "tv" => Box::new(io::Tv::new()),
        "decoder" => Box::new(io::DecoderM::new(std)),
        "convert" => Box::new(convert::Converter::new()),
        "scope" => Box::new(viz::Scope::new()),
        "eq" => Box::new(eq::Eq::new()),
        "waterfall" => Box::new(viz::Waterfall::new()),
        "sync_split" => io::sync_split(),
        "syncgen" => gen::syncgen(),
        "colorgen" => colorgen::colorgen(),
        "slew" => newproc::slew(),
        "diffint" => newproc::diffint(),
        "logic" => newproc::logic(),
        "seqswitch" => newproc::seqswitch(),
        "pll" => newfreq::pll(),
        "fshift" => newfreq::fshift(),
        "chromademod" => newchroma::chromademod(),
        "ccd" => ccd::ccd(),
        "fx_reverb" => reverb::reverb(),
        "fx_flanger" => fx::flanger(),
        "fx_chorus" => fx::chorus(),
        "fx_phaser" => fx::phaser(),
        "fx_echo" => fx::echo(),
        "acodec" => codec::acodec(),
        "osc" => gen::osc(),
        "lfo" => gen::lfo(),
        "adsr" => adsr::adsr(),
        "noise" => gen::noise(),
        "shape" => gen::shape(),
        "wfg" => gen::wfg(),
        "audio_src" => Box::new(audiosrc::AudioSrc::new(std)),
        "crtx_cam" => Box::new(crtx_cam::CrtxCam::new(std)),
        "envf" => Box::new(envf::EnvF::new()),
        "spectrum" => Box::new(spectrum::Spectrum::new()),
        "pitch" => Box::new(spectrum::Pitch::new()),
        "quadfade" => quadfade::quadfade(),
        "cornerpin" => cornerpin::cornerpin(),
        "shape3d" => shape3d::shape3d(),
        "sdr" => Box::new(sdr::Sdr::new(std)),
        "rf_field" => Box::new(crate::rf::module::Rf::new(std)),
        "polarizer" => gen::polarizer(),
        "chem" => digital::chemical(),
        "cospal" => color::cos_palettes(),
        "conv3" => digital::conv3(),
        "edges" => digital::edges(),
        "degrader" => digital::degrader(),
        "dither" => digital::dither(),
        "sort" => stat::sort(),
        "sampler" => Box::new(sampler::Sampler::new()),
        "tfilter" => digital::temporal(),
        "const" => gen::constant(),
        "rgb_colorizer" => color::rgb_colorizer(),
        "colorizer" => color::colorizer(),
        "hsv2rgb" => color::hsv2rgb(),
        "rgb2hsv" => color::rgb2hsv(),
        "rgb_levels" => color::rgb_levels(),
        "mixer" => mix::mixer(),
        "blend" => mix::blend(),
        "vca" => mix::vca(),
        "keyer" => mix::keyer(),
        "keyer_rgb" => mix::keyer_rgb(),
        "shaper" => process::shaper(),
        "filter" => process::filter(),
        "sh" => process::sample_hold(),
        "delay" => process::delay(),
        "math" => process::math(),
        "stopmotion" => time::stop_motion(),
        "motionblur" => time::motion_blur(),
        "blur" => digital::blur(),
        "mosaic" => digital::mosaic(),
        "jpeg" => digital::jpeg(),
        "datamosh" => digital::datamosh(),
        "text" => text::text(),
        "ascii" => text::ascii(),
        "transform" => Box::new(spatial::Spatial::new(spatial::Kind::Transform)),
        "mirror" => Box::new(spatial::Spatial::new(spatial::Kind::Mirror)),
        "scroll" => Box::new(spatial::Spatial::new(spatial::Kind::Scroll)),
        "displace" => Box::new(spatial::Spatial::new(spatial::Kind::Displace)),
        k => match scanproc::make(k, std).or_else(|| phosphor::make(k, std)).or_else(|| lumafx::make(k, std)).or_else(|| vfeedback::make(k, std)).or_else(|| mograph::make(k, std)) {
            Some(m) => m,
            None => wrap::make(k, std)?,
        },
    };
    m.reset(std);
    Some(m)
}

/// The port kinds of a module type (inputs, outputs), made once per type
/// and kept (`Patch::connect` checks every cable it makes; a module is
/// costly to make). None: unknown type.
pub fn port_kinds(kind: &str) -> Option<std::sync::Arc<(Vec<super::PortKind>, Vec<super::PortKind>)>> {
    type Kinds = std::sync::Arc<(Vec<super::PortKind>, Vec<super::PortKind>)>;
    static CACHE: std::sync::OnceLock<std::sync::Mutex<std::collections::HashMap<String, Option<Kinds>>>> = std::sync::OnceLock::new();
    let cache = CACHE.get_or_init(|| std::sync::Mutex::new(std::collections::HashMap::new()));
    if let Some(k) = cache.lock().unwrap().get(kind) {
        return k.clone();
    }
    // (made outside the lock: making a module may take a while)
    let k = make(kind, &Standard::new(crate::standard::System::NtscM)).map(|m| {
        let d = m.desc();
        std::sync::Arc::new((d.ins.iter().map(|p| p.kind).collect(), d.outs.iter().map(|p| p.kind).collect()))
    });
    cache.lock().unwrap().insert(kind.to_string(), k.clone());
    k
}

/// Desc builder.
pub fn desc(id: &'static str, cat: Category, help: &'static str, ins: &[super::Port], outs: &[super::Port], main_in: Option<usize>) -> Desc {
    Desc { id, name: name_of_static(id), cat, help, ins: ins.to_vec(), outs: outs.to_vec(), main_in, frame_only: false, modulatable: true, native_in: false, audio_in: None, audio_in2: None, viz: false }
}

fn name_of_static(id: &'static str) -> &'static str {
    // list() owns the names; looked up once per module creation
    name_of(id)
}

/// Fractional part in [0, 1).
#[inline(always)]
pub fn fract(x: f64) -> f64 {
    x - x.floor()
}

/// Cheap deterministic hash -> [0, 1).
#[inline(always)]
pub fn hash01(mut x: u64) -> f32 {
    x ^= x >> 33;
    x = x.wrapping_mul(0xff51_afd7_ed55_8ccd);
    x ^= x >> 33;
    x = x.wrapping_mul(0xc4ce_b9fe_1a85_ec53);
    x ^= x >> 33;
    (x >> 40) as f32 * (1.0 / 16_777_216.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (v0.8.138) The browser's tabs: every module is under one at least; the ones with picture
    /// R, G, B out under Digital, with anything else out under Analog, with both under both.
    #[test]
    fn browser_tabs_by_output() {
        let std = Standard::new(crate::standard::System::NtscM);
        let tab = |id: &str| domains(id, make(id, &std).expect(id).desc());
        for (id, _, _) in menu_list() {
            let (d, a) = tab(id);
            assert!(d || a, "{id} is under no tab");
        }
        for id in ["source", "convert"] {
            assert_eq!(tab(id), (true, true), "{id}");
        }
        for id in ["encoder", "tv", "syncgen", "colorgen", "osc", "vcr", "scope", "rgb2hsv", "sync_split"] {
            assert_eq!(tab(id), (false, true), "{id}");
        }
        for id in ["decoder", "blur", "colorizer", "matte", "sort", "crtx_cam", "keyer_rgb"] {
            assert_eq!(tab(id), (true, false), "{id}");
        }
    }

    /// (v0.8.156) Each module's section in the browser is its descriptor's (its title bar's
    /// colour), and none is left in "New, unclassified" (owner: "You can classify does
    /// unclassified modules.").
    #[test]
    fn sections_match_descriptors() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut bad = Vec::new();
        for (id, _, cat) in menu_list() {
            let d = make(id, &std).expect(id).desc().cat;
            if d != cat || cat == Category::New {
                bad.push(format!("{id}: list {cat:?}, descriptor {d:?}"));
            }
        }
        assert!(bad.is_empty(), "{bad:#?}");
    }

    /// Records the phase its `Simple` hands it for each frame.
    #[derive(Clone, Default)]
    struct Rec {
        ph: Phases,
        seen: std::collections::BTreeMap<u64, f64>,
    }
    impl Kernel for Rec {
        fn sample(&mut self, t: &mut Tick, r: &Raster) {
            let fi = t.abs / r.frame_len as u64;
            self.seen.insert(fi, self.ph.get(fi, 0));
        }
        fn rates(&self) -> &[usize] {
            &[0]
        }
        fn phases(&mut self, fi: u64, ph: &[f64]) {
            self.ph.set(fi, ph);
        }
    }

    /// A speed setting is integrated frame by frame: changing it changes the
    /// speed from where the motion is (it used to be speed × stream time,
    /// so a knob turn after a while leapt by Δspeed × time).
    #[test]
    fn speeds_are_integrated_frame_by_frame() {
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let ps = ParamSet::new(vec![crate::stage::Param::float("spin", "Spin", -360.0, 360.0, 90.0, "°/s")]);
        let mut m = Simple::new(desc("rec", super::super::Category::Motion, "", &[], &[], None), ps, Rec::default());
        let fl = r.frame_len;
        let dt = fl as f64 / std.fs;
        // blocks that straddle frame starts (0.7 frame each)
        let n = fl * 7 / 10;
        let pm: Vec<super::super::PMod> = Vec::new();
        let mut audio = (Vec::new(), Vec::new());
        let used: [bool; 0] = [];
        let ins: [Option<&[f32]>; 0] = [];
        let mut abs = 0u64;
        while abs < 40 * fl as u64 {
            // the knob turned down after 20 frames
            if abs >= 20 * fl as u64 {
                m.p.set("spin", 10.0);
            }
            let mut io = super::super::Io { std: &std, r: &r, abs, frame: abs / fl as u64, n, ins: &ins, outs: vec![], band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            m.process(&mut io);
            abs += n as u64;
        }
        let seen = &m.k.seen;
        // every frame moves by speed × frame period: 90 °/s, then 10 °/s
        for f in 1..39u64 {
            let step = seen[&f] - seen[&(f - 1)];
            assert!(step > 0.0 && step <= 90.0 * dt + 1e-9, "frame {f}: step {step}");
        }
        assert!((seen[&5] - seen[&4] - 90.0 * dt).abs() < 1e-9);
        assert!((seen[&35] - seen[&34] - 10.0 * dt).abs() < 1e-9);
    }

    #[test]
    fn phase_carries_on_at_a_new_speed() {
        let mut p = Phase::default();
        assert_eq!(p.at(100, 90.0, 0.1), 0.0);
        assert!((p.at(101, 90.0, 0.1) - 9.0).abs() < 1e-9);
        // the same frame again: no step
        assert!((p.at(101, 90.0, 0.1) - 9.0).abs() < 1e-9);
        // slower: one small step on from where it was
        assert!((p.at(102, 10.0, 0.1) - 10.0).abs() < 1e-9);
    }

    /// (v0.8.143) The audio codec's Bitrate knob stops at its codec's bitrates (the knob shows
    /// what the coder takes); for a codec whose format fixes the rate it is left alone and shows
    /// that rate.
    #[test]
    fn the_codec_bitrate_knob_stops_at_the_codecs_bitrates() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut ps = make("acodec", &std).unwrap().params().clone();
        for (codec, v, want) in [(0, 70.0, 64.0), (0, 10.0, 8.0), (0, 384.0, 320.0), (1, 10.0, 32.0), (1, 300.0, 192.0), (2, 9.4, 9.0), (2, 128.0, 128.0)] {
            ps.set("codec", codec as f32);
            ps.set("kbps", v);
            snap_params("acodec", &mut ps);
            assert_eq!(ps.get("kbps"), want, "codec {codec}, knob {v}");
            assert_eq!(knob_text("acodec", &ps, "kbps"), None);
        }
        ps.set("codec", 3.0);
        ps.set("kbps", 100.0);
        snap_params("acodec", &mut ps);
        assert_eq!(ps.get("kbps"), 100.0);
        assert_eq!(knob_text("acodec", &ps, "kbps").as_deref(), Some("728 kbit/s"));
        // other modules' knobs are free
        assert!(knob_steps("echo", &ps, "kbps").is_none());
    }

    /// Modules that run per sample (`can_tick`) fit the fixed-size Tick
    /// arrays: every input, output and parameter has a slot.
    #[test]
    fn tick_modules_fit_the_tick_arrays() {
        let std = Standard::new(crate::standard::System::NtscM);
        for (kind, _, _) in list() {
            let m = make(kind, &std).unwrap();
            if !m.can_tick() {
                continue;
            }
            let d = m.desc();
            assert!(d.ins.len() <= super::super::TICK_IN, "{kind}: {} inputs", d.ins.len());
            assert!(d.outs.len() <= super::super::TICK_OUT, "{kind}: {} outputs", d.outs.len());
            assert!(m.params().0.len() <= super::super::TICK_P, "{kind}: {} params", m.params().0.len());
        }
    }
}


