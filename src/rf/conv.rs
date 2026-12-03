//! Overlap-save convolution of the feeds through the channels (design C6.4, CPU): per block of
//! `hop` = 3L new samples one forward FFT (N = 4L) per feed, per probe jack Y = Σ_feeds H ⊙ X
//! (+ environmental noise bins), one inverse FFT. Blocks are independent (history carried from
//! frame to frame per feed), so they run in parallel and the module adds no latency beyond the
//! channel's own: the physical delays, plus the FIR's `pre`-sample bulk delay common to every
//! pair (DECISIONS 209 / 218).
//!
//! A new channel set crossfades from the old one linearly over the whole frame (both run for
//! that frame): an edit or a drag step changes the channel smoothly, no click (owner I.7).

use super::worker::{ChannelSet, N_FEEDS, N_OUT};
use rayon::prelude::*;
use rustfft::num_complex::Complex32 as C;
use rustfft::{Fft, FftPlanner};
use std::sync::{Arc, OnceLock};

/// Unit-variance complex Gaussian table (2^18; read at a random place per block and jack).
pub(crate) fn noise_table() -> &'static [C] {
    static T: OnceLock<Vec<C>> = OnceLock::new();
    T.get_or_init(|| {
        let mut rng = crate::dsp::Rng(0x0BF_5EED_2D07);
        let s = std::f32::consts::FRAC_1_SQRT_2;
        (0..1 << 18).map(|_| C::new(rng.gauss() * s, rng.gauss() * s)).collect()
    })
}

thread_local! {
    static SCR: std::cell::RefCell<Vec<C>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// The convolution state (FFT plans for the current size, the feeds' last L − 1 samples).
pub struct Conv {
    n: usize,
    l: usize,
    fwd: Option<Arc<dyn Fft<f32>>>,
    inv: Option<Arc<dyn Fft<f32>>>,
    hist: Vec<Vec<C>>,
    /// noise salt (instance) and block counter (stream position)
    pub salt: u64,
    blocks: u64,
    /// (P7) the last frame's convolution time (Σ blocks, ns): `conv` Auto's measured cost
    pub last_ns: u64,
}

// (the plans are shared: `state` copies)

impl Default for Conv {
    fn default() -> Self {
        Conv { n: 0, l: 0, fwd: None, inv: None, hist: vec![Vec::new(); N_FEEDS], salt: 0, blocks: 0, last_ns: 0 }
    }
}

/// The noise table's offset for block `block` (stream position) and jack `out` (the GPU's
/// convolution uses the same: P7).
pub(crate) fn noise_offset(salt: u64, block: u64, out: usize, tl: usize) -> usize {
    (h01(salt ^ block.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ ((out as u64 + 1) << 56)) * tl as f64) as usize
}

/// Uniform [0, 1) from a hash.
fn h01(mut x: u64) -> f64 {
    x ^= x >> 33;
    x = x.wrapping_mul(0xff51_afd7_ed55_8ccd);
    x ^= x >> 33;
    x = x.wrapping_mul(0xc4ce_b9fe_1a85_ec53);
    x ^= x >> 33;
    (x >> 11) as f64 / (1u64 << 53) as f64
}

impl Conv {
    /// (P7) A copy of the state (plans shared): the GPU path keeps the state before each frame
    /// so the CPU can compute a frame the GPU did not finish in time.
    pub fn state(&self) -> Conv {
        Conv { n: self.n, l: self.l, fwd: self.fwd.clone(), inv: self.inv.clone(), hist: self.hist.clone(), salt: self.salt, blocks: self.blocks, last_ns: 0 }
    }
    /// The block counter (the noise offsets' stream position) and the feeds' histories.
    pub fn blocks(&self) -> u64 {
        self.blocks
    }
    pub fn hist(&self) -> &[Vec<C>] {
        &self.hist
    }
    /// (P7) Move the state over one frame as `run` would (plans, history, block counter) without
    /// computing it (the GPU computes it).
    pub fn advance(&mut self, feeds: &[Option<&[C]>], nb: usize, set: &ChannelSet, old: Option<&ChannelSet>, want: &[bool; N_OUT]) {
        self.plan(set.n, set.l);
        let hl = self.l - 1;
        let hop = self.n - hl;
        for h in self.hist.iter_mut() {
            h.resize(hl, C::new(0.0, 0.0));
        }
        let owned: Vec<Option<Vec<C>>> = feeds.iter().map(|f| f.map(|x| x.to_vec())).collect();
        let (_, _, quiet) = super::gpu::conv::plan(&owned, set, old, want);
        if !quiet {
            self.blocks += nb.div_ceil(hop) as u64;
        }
        self.push_hist(feeds);
    }

    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|h| h.clear());
        self.blocks = 0;
    }

    /// Size the plans for `set` (a new FFT size restarts the history).
    fn plan(&mut self, n: usize, l: usize) {
        if self.n == n && self.fwd.is_some() {
            return;
        }
        let mut p = FftPlanner::<f32>::new();
        self.fwd = Some(p.plan_fft_forward(n));
        self.inv = Some(p.plan_fft_inverse(n));
        self.n = n;
        self.l = l;
        self.reset();
    }

    /// One frame: `feeds[f]` (nb samples each, None = silent), the channel `set` (and `old`, the
    /// one it replaces this frame: crossfade), into the patched probe jacks `outs` (nb samples
    /// each; empty = silence when nothing reaches any jack).
    pub fn run(&mut self, feeds: &[Option<&[C]>], nb: usize, set: &ChannelSet, old: Option<&ChannelSet>, outs: &mut [Option<&mut Vec<C>>]) {
        self.plan(set.n, set.l);
        let (n, l) = (self.n, self.l);
        let hl = l - 1;
        let hop = n - hl;
        // a set of another size cannot run on these blocks: switched without a crossfade (only a
        // band or `ir_us` change does that)
        let old = old.filter(|o| o.n == n);
        let want: Vec<bool> = (0..N_OUT).map(|o| outs.get(o).is_some_and(|x| x.is_some())).collect();
        // the feeds the patched jacks need (and that carry a signal), in a compact order
        let used = |s: &ChannelSet, f: usize| s.pairs.iter().any(|p| p.feed == f && p.out < N_OUT && want[p.out]);
        let act: Vec<usize> = (0..N_FEEDS).filter(|&f| feeds.get(f).is_some_and(|x| x.is_some()) && (used(set, f) || old.is_some_and(|o| used(o, f)))).collect();
        let jobs: Vec<Job> = (0..N_OUT)
            .filter(|&o| want[o])
            .map(|o| Job { out: o, hn: pairs_of(set, o, &act), ho: old.map(|s| pairs_of(s, o, &act)), nz: set.noise.get(o).and_then(|v| v.as_deref()) })
            .collect();
        for h in self.hist.iter_mut() {
            h.resize(hl, C::new(0.0, 0.0));
        }
        let quiet = jobs.iter().all(|j| j.hn.is_empty() && j.ho.as_ref().is_none_or(|h| h.is_empty()) && j.nz.is_none());
        // the outputs, split into the blocks' segments (one list of segments per block)
        let mut segs: Vec<Vec<&mut [C]>> = (0..nb.div_ceil(hop)).map(|_| Vec::with_capacity(jobs.len())).collect();
        {
            // (jobs are the patched jacks in order: the same order as here)
            for v in outs.iter_mut().flatten() {
                // (an empty frame is silence; otherwise every sample is written below)
                if quiet {
                    v.clear();
                    continue;
                }
                v.resize(nb, C::new(0.0, 0.0));
                for (b, c) in v.chunks_mut(hop).enumerate() {
                    segs[b].push(c);
                }
            }
        }
        if !quiet {
            let fwd = self.fwd.clone().unwrap();
            let inv = self.inv.clone().unwrap();
            let scr = fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len());
            let hist = &self.hist;
            let nf = act.len();
            let table = noise_table();
            let (salt, b0) = (self.salt, self.blocks);
            let nbf = nb as f32;
            let (jobs, act) = (&jobs, &act);
            // (P7) every block's wall time: the engine side of the RF budget
            let spent = std::sync::atomic::AtomicU64::new(0);
            let spent = &spent;
            segs.par_iter_mut().enumerate().for_each(|(b, outs_b)| {
                let t_blk = std::time::Instant::now();
                let s0 = b * hop; // first new sample of the block
                let m = hop.min(nb - s0);
                SCR.with(|cell| {
                    let mut sc = cell.borrow_mut();
                    let need = (nf + 2) * n + scr;
                    if sc.len() < need {
                        sc.resize(need, C::new(0.0, 0.0));
                    }
                    let (xs, rest) = sc.split_at_mut(nf * n);
                    let (y, rest) = rest.split_at_mut(n);
                    let (yo, fs) = rest.split_at_mut(n);
                    let fs = &mut fs[..scr];
                    // forward FFTs of the feeds: [hist | x] from s0 − (L − 1)
                    for (k, &f) in act.iter().enumerate() {
                        let x = feeds[f].unwrap();
                        let bx = &mut xs[k * n..(k + 1) * n];
                        let mut w = 0;
                        if s0 < hl {
                            let src = &hist[f][s0..hl];
                            bx[..src.len()].copy_from_slice(src);
                            w = src.len();
                        }
                        let xs0 = s0.saturating_sub(hl);
                        let xe = s0 + m;
                        bx[w..w + xe - xs0].copy_from_slice(&x[xs0..xe]);
                        w += xe - xs0;
                        bx[w..].fill(C::new(0.0, 0.0));
                        fwd.process_with_scratch(bx, fs);
                    }
                    let xs: &[C] = xs;
                    for (j, seg) in jobs.iter().zip(outs_b.iter_mut()) {
                        // Σ H ⊙ X (+ noise bins: the same in both sets, so the crossfade
                        // keeps the noise whole)
                        let mac = |hs: &[(usize, &[C])], y: &mut [C]| {
                            y.fill(C::new(0.0, 0.0));
                            for &(k, h) in hs {
                                let x = &xs[k * n..(k + 1) * n];
                                for ((v, a), bb) in y.iter_mut().zip(h).zip(x) {
                                    *v += a * bb;
                                }
                            }
                            if let Some(a) = j.nz {
                                let tl = table.len();
                                let off = noise_offset(salt, b0 + b as u64, j.out, tl);
                                for (k, (v, &g)) in y.iter_mut().zip(a.iter()).enumerate() {
                                    *v += table[(off + k) & (tl - 1)] * g;
                                }
                            }
                        };
                        mac(&j.hn, y);
                        inv.process_with_scratch(y, fs);
                        seg.copy_from_slice(&y[hl..hl + m]);
                        if let Some(ho) = &j.ho {
                            mac(ho, yo);
                            inv.process_with_scratch(yo, fs);
                            // old → new over the frame
                            for (i, (v, &q)) in seg.iter_mut().zip(&yo[hl..hl + m]).enumerate() {
                                let u = (s0 + i + 1) as f32 / nbf;
                                *v = q + (*v - q) * u;
                            }
                        }
                    }
                });
                spent.fetch_add(t_blk.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
            });
            self.blocks += segs.len() as u64;
            let ns = spent.load(std::sync::atomic::Ordering::Relaxed);
            self.last_ns = ns;
            super::budget::gov().add_engine_ns(ns);
        }
        self.push_hist(feeds);
    }

    /// The feeds' histories: the last L − 1 samples of [hist | x].
    fn push_hist(&mut self, feeds: &[Option<&[C]>]) {
        let hl = self.l - 1;
        for f in 0..N_FEEDS {
            match feeds.get(f).copied().flatten() {
                Some(x) if x.len() >= hl => self.hist[f].copy_from_slice(&x[x.len() - hl..]),
                Some(x) => {
                    let mut h = self.hist[f][x.len()..].to_vec();
                    h.extend_from_slice(x);
                    self.hist[f] = h;
                }
                None => self.hist[f].fill(C::new(0.0, 0.0)),
            }
        }
    }
}

/// One probe jack's work: its (feed slot, H) pairs in the new and the old set, its noise.
struct Job<'a> {
    out: usize,
    hn: Vec<(usize, &'a [C])>,
    ho: Option<Vec<(usize, &'a [C])>>,
    nz: Option<&'a [f32]>,
}

fn pairs_of<'a>(s: &'a ChannelSet, o: usize, act: &[usize]) -> Vec<(usize, &'a [C])> {
    s.pairs.iter().filter(|p| p.out == o).filter_map(|p| act.iter().position(|&a| a == p.feed).map(|k| (k, &p.h[..]))).collect()
}

// ------------------------------------------------------------------------------------------------
// (P7) the convolution on the GPU, one frame behind (design C6.5, owner I.5)

/// One frame for the GPU: the feeds' samples (copies: the module reuses its buffers), the
/// convolution state before the frame, the sets, the patched jacks.
pub struct GcJob {
    pub frame: u64,
    pub feeds: Vec<Option<Vec<C>>>,
    pub state: Conv,
    pub nb: usize,
    pub set: Arc<ChannelSet>,
    pub old: Option<Arc<ChannelSet>>,
    pub want: [bool; N_OUT],
    /// the frame's output, when the CPU already computed it (the switch to the GPU: that frame
    /// is handed out once more, the one frame of latency the GPU path adds)
    pub done: Option<Vec<Option<Vec<C>>>>,
}

#[derive(Default)]
struct GcShared {
    job: std::sync::Mutex<Option<Arc<GcJob>>>,
    cv: std::sync::Condvar,
    out: std::sync::Mutex<Option<(u64, Vec<Option<Vec<C>>>)>>,
    stop: std::sync::atomic::AtomicBool,
    err: std::sync::Mutex<Option<String>>,
}

/// The GPU convolution's thread (`rf-conv`, one per module while the GPU path is in use): it
/// takes the newest frame, runs `gpu::conv::run` on the shared device (`soft`: software
/// adapters allowed — a forced `conv` GPU; Auto only uses a hardware device that exists), and
/// posts the result. The module hands out frame n − 1 at frame n: the GPU's result when it is
/// there, else the CPU computes it then from the kept state and feeds (the probes never wait and
/// never miss a frame; `late` counts those).
pub struct GpuConv {
    sh: Arc<GcShared>,
    prev: Option<Arc<GcJob>>,
    pub frames: u64,
    pub late: u64,
    /// the engine side's cost of the GPU path (copies, late frames), ns per frame (EMA)
    pub host_ns: f64,
}

impl GpuConv {
    pub fn new(soft: bool) -> GpuConv {
        let sh = Arc::new(GcShared::default());
        let s2 = sh.clone();
        let _ = std::thread::Builder::new().name("rf-conv".into()).spawn(move || {
            let mut cache_ctx: Option<Arc<super::gpu::Ctx>> = None;
            // (the first frame on a device is also computed on the CPU and compared: a pipeline
            // that runs but computes wrong, as naga's ray-query bug once did, is caught)
            let mut checked = false;
            loop {
                let job = {
                    let mut j = s2.job.lock().unwrap_or_else(|e| e.into_inner());
                    loop {
                        if s2.stop.load(std::sync::atomic::Ordering::Relaxed) {
                            return;
                        }
                        if let Some(job) = j.take() {
                            break job;
                        }
                        j = s2.cv.wait(j).unwrap_or_else(|e| e.into_inner());
                    }
                };
                if job.done.is_some() {
                    continue;
                }
                let c0 = super::budget::thread_cpu_ns();
                // (P8) tracked: a frame stuck in a GPU wait past the limit is abandoned — its
                // device marked lost, the module back on the CPU convolution
                let track = super::diag::begin("conv", format!("frame {}", job.frame), super::diag::JOB_LIMIT_S);
                {
                    let w = Arc::downgrade(&s2);
                    track.on_abandon(Box::new(move |m| {
                        if let Some(s) = w.upgrade() {
                            *s.err.lock().unwrap_or_else(|e| e.into_inner()) = Some(m);
                        }
                    }));
                }
                track.stage("device", false);
                if cache_ctx.as_ref().is_none_or(|c| c.is_lost()) {
                    cache_ctx = if soft { super::gpu::context(true).ok() } else { super::gpu::existing(false) };
                }
                let r = match &cache_ctx {
                    None => Err("no GPU device".to_string()),
                    Some(c) => c.conv_usable().and_then(|pipe| {
                        track.device(c);
                        track.stage("GPU convolution", false);
                        // (not under the device's run lock: the tracer and the heatmap hold it
                        // for a whole job, and their ≤ 2 ms parts are there so that this frame's
                        // parts interleave — design D6.5; wgpu's queue takes submissions from any
                        // thread, and this job's errors go to its own error scopes)
                        let tl = std::time::Instant::now();
                        let feeds = &job.feeds;
                        let fi = super::gpu::conv::FrameIn { feeds, hist: job.state.hist(), blocks0: job.state.blocks(), salt: job.state.salt, nb: job.nb, set: &job.set, old: job.old.as_deref(), want: job.want };
                        let r = c.scoped_job(|| super::gpu::conv::run(c, pipe, &c.conv_cache, &fi));
                        if std::env::var_os("RF_GPU_DEBUG").is_some() {
                            use std::io::Write;
                            let _ = writeln!(std::io::stderr(), "[gpu] conv frame {}: GPU run {:.0} ms ({})", job.frame, 1e3 * tl.elapsed().as_secs_f64(), match &r { Ok(_) => "ok".to_string(), Err(e) => e.clone() });
                        }
                        if let Err(e) = &r {
                            if !c.is_lost() {
                                c.disable_conv(&format!("convolution failed: {e}"));
                            }
                        }
                        r
                    }),
                };
                let r = match r {
                    Ok((outs, ns)) if !checked => {
                        checked = true;
                        let mut c = job.state.state();
                        let feeds: Vec<Option<&[C]>> = job.feeds.iter().map(|f| f.as_deref()).collect();
                        let mut cpu: Vec<Vec<C>> = vec![Vec::new(); N_OUT];
                        {
                            let mut o: Vec<Option<&mut Vec<C>>> = cpu.iter_mut().zip(job.want).map(|(v, w)| w.then_some(v)).collect();
                            c.run(&feeds, job.nb, &job.set, job.old.as_deref(), &mut o);
                        }
                        let (mut se, mut ss) = (0.0f64, 0.0f64);
                        for (a, b) in cpu.iter().zip(&outs) {
                            if let Some(b) = b {
                                for (u, v) in a.iter().zip(b) {
                                    se += (*u - *v).norm_sqr() as f64;
                                    ss += u.norm_sqr() as f64;
                                }
                            }
                        }
                        let rel = (se / ss.max(1e-300)).sqrt();
                        if rel > 1e-4 {
                            let m = format!("self-test: the GPU's frame differs from the CPU's by {rel:.1e} (rms)");
                            if let Some(c) = &cache_ctx {
                                c.disable_conv(&m);
                            }
                            Err(m)
                        } else {
                            Ok((outs, ns))
                        }
                    }
                    other => other,
                };
                // (this thread's CPU: copies, the driver — RF work the engine side cannot slow)
                if let (Some(a), Some(b)) = (c0, super::budget::thread_cpu_ns()) {
                    super::budget::gov().add_engine_ns(b.saturating_sub(a));
                }
                if track.abandoned() {
                    track.end(Some("finished after it was abandoned"));
                    return;
                }
                // (a frame is only logged when it failed: 30 a second would flood the log)
                track.forget();
                match r {
                    Ok((outs, _ns)) => *s2.out.lock().unwrap_or_else(|e| e.into_inner()) = Some((job.frame, outs)),
                    Err(e) => {
                        super::diag::event("error", &format!("GPU convolution frame {}: {e}", job.frame), true);
                        *s2.err.lock().unwrap_or_else(|e| e.into_inner()) = Some(e)
                    }
                }
            }
        });
        GpuConv { sh, prev: None, frames: 0, late: 0, host_ns: 0.0 }
    }

    /// The GPU path failed (no device, a GPU error): why.
    pub fn error(&self) -> Option<String> {
        self.sh.err.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    /// Frame `job.frame` to the GPU; frame `job.frame − 1` into `outs` (the GPU's, else the CPU
    /// computes it now). The first frame after the switch hands out the CPU's frame again
    /// (`job.done` of the previous one).
    pub fn frame(&mut self, job: GcJob, outs: &mut [Option<&mut Vec<C>>]) {
        let t0 = std::time::Instant::now();
        let job = Arc::new(job);
        *self.sh.job.lock().unwrap_or_else(|e| e.into_inner()) = Some(job.clone());
        self.sh.cv.notify_all();
        let prev = self.prev.replace(job);
        self.frames += 1;
        let Some(p) = prev else { return };
        let write = |outs: &mut [Option<&mut Vec<C>>], res: &[Option<Vec<C>>]| {
            for (o, r) in outs.iter_mut().zip(res) {
                if let (Some(o), Some(r)) = (o.as_deref_mut(), r) {
                    o.clear();
                    o.extend_from_slice(r);
                }
            }
        };
        if let Some(d) = &p.done {
            write(outs, d);
        } else {
            let got = {
                let mut o = self.sh.out.lock().unwrap_or_else(|e| e.into_inner());
                match o.take() {
                    Some((f, r)) if f == p.frame => Some(r),
                    other => {
                        *o = other;
                        None
                    }
                }
            };
            match got {
                Some(r) => write(outs, &r),
                None => {
                    // (late: the CPU computes the frame from the state and feeds kept)
                    self.late += 1;
                    let mut c = p.state.state();
                    let feeds: Vec<Option<&[C]>> = p.feeds.iter().map(|f| f.as_deref()).collect();
                    c.run(&feeds, p.nb, &p.set, p.old.as_deref(), outs);
                }
            }
        }
        let ns = t0.elapsed().as_nanos() as f64;
        self.host_ns = if self.host_ns > 0.0 { 0.9 * self.host_ns + 0.1 * ns } else { ns };
    }
}

impl Drop for GpuConv {
    fn drop(&mut self) {
        self.sh.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        self.sh.cv.notify_all();
    }
}
